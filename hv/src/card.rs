//! A radio started by the picker from board 1's card (the `card` feature):
//! it saves its settings EEPROM back to the card, answers `radio` lines on
//! the fpctl port, and goes back to the picker when asked.
//!
//! The picker tells the radio where its saves go by appending a `SAVE`
//! record to the image it starts (crates/cardstore handoff.rs), and what
//! else is on the card with a `DIRY` record (the store's directory), so
//! the radio never has to find the store itself. An image RAM-booted
//! without them (tools/send.sh) runs as it always has: nothing is saved
//! and `radio pick` resets to whatever zboot starts.
//!
//! **When a save happens.** The firmware writes its EEPROM in bursts (a
//! settings change, a memory written, the band stack on a band change).
//! Bursts settle for two seconds. Normal submissions are at least 30 seconds
//! apart; sustained edits are submitted within 30 seconds of becoming dirty.
//! Failed snapshots stay queued and retry after 30 seconds. Deliberate resets
//! force a submission and wait up to three seconds; failed I/O can outlast that
//! deadline. The normal power-cut loss window is 30 seconds plus I/O latency.
//!
//! **Where a save runs.** On core 3, the network core, from its loop
//! (bcm2710_net::links::set_idle): core 0 only copies the 16 KiB into a
//! buffer and hands it over. The first board run saved from core 0's
//! housekeeping tick and each save held the guest for 87 ms - the card
//! programming, mostly - where a 250 ms stall has been seen to overflow
//! RTX's ISR queue (notes/milestone2.md). On core 3 it costs packets a
//! delay, nothing else. The time is logged per save (`card: EEPROM saved`).
//!
//! **Becoming the default.** A radio the picker started makes itself the
//! card's default only once it has run for `DEFAULT_AFTER_S`, from core 3
//! like a save. The picker used to set the default as it launched, so a
//! radio that never came up (the IC-705 on 23 Nov 2026, faulting at EL2 a
//! moment after its start) became the default, and the picker's unattended
//! countdown started it again and again until somebody picked another. A
//! radio that dies in its first seconds now leaves the default as it was.

use crate::Vm;
use bcm2710::{sdhost, uart, watchdog};
use cardstore::command::{self, Command};
use cardstore::handoff::{PICK_NOTE, Pick, SaveTo};
use cardstore::ops::{self, Disk};
use cardstore::picker::{Line, list_reply};
use cardstore::store::{Directory, NAME, Text};
use core::sync::atomic::{AtomicBool, Ordering};
use hv_core::arch;

/// How long a radio must have run before it makes itself the default:
/// longer than any start-up fault takes to reset the board (an EL2 fault
/// resets in 2 s), short enough that a radio somebody picked and is using
/// is the default well before they would pull the power.
const DEFAULT_AFTER_S: u64 = 20;
/// Between a `radio pick` reply and the reset: time for the reply to
/// leave on the network core.
const REPLY_MS: u64 = 300;

/// The card through bcm2710's SDHOST driver.
pub struct Sd(pub sdhost::Card);

impl Disk for Sd {
    fn sectors(&self) -> u64 {
        self.0.sectors
    }
    fn read(&mut self, sector: u64, buf: &mut [u8]) -> Result<(), &'static str> {
        self.0.read(sector, buf)
    }
    fn write(&mut self, sector: u64, buf: &[u8]) -> Result<(), &'static str> {
        self.0.write(sector, buf)
    }
    fn pet(&mut self) {
        watchdog::arm(15);
    }
}

pub struct Persist {
    pub dir: Option<(Directory, bool)>,
    /// The radio's name in the store, if the picker started it.
    pub name: Option<Text<NAME>>,
    /// Host ticks: the first unsaved write, and the latest.
    batch: cardstore::cadence::Batch,
    /// A `radio pick` answered, and the reset it asked for (host ticks).
    pending: Option<(Pick, u64)>,
    /// Host ticks at start, and whether this radio has asked to be made
    /// the default yet.
    started: u64,
    default_asked: bool,
}

/// The save in flight, between core 0 (which fills `buf` while `handed`
/// is false) and core 3 (which writes it while it is true).
pub struct Writer {
    to: Option<SaveTo>,
    card: Option<Sd>,
    buf: [u8; cardstore::store::SAVE_MAX],
    len: usize,
    retry: cardstore::cadence::Retry,
    pub saves: u32,
    pub failures: u32,
    pub longest_us: u64,
}

pub fn persist() -> &'static mut Persist {
    unsafe { storage().persist.get() }
}

/// From hv_main, with the image's records, before core 3 starts.
pub fn start(to: Option<SaveTo>, dir: Option<(Directory, bool)>) {
    unsafe {
        storage().persist.ptr().write(Persist {
            dir,
            name: to.map(|t| t.name),
            batch: cardstore::cadence::Batch::new(),
            pending: None,
            started: arch::cntpct_el0(),
            default_asked: false,
        });
        storage().writer.ptr().write(Writer {
            to,
            card: None,
            buf: [0; cardstore::store::SAVE_MAX],
            len: 0,
            retry: cardstore::cadence::Retry::new(),
            saves: 0,
            failures: 0,
            longest_us: 0,
        });
    }
    bcm2710_net::links::set_idle(write_on_core3);
    match to {
        Some(t) => println!("card: started by the picker as {}; EEPROM saves to sectors {} and {} (newest save {})",
                            t.name.as_str(), t.copies[0], t.copies[1], t.sequence),
        None => println!("card: not started by the picker; the EEPROM is not saved"),
    }
}

/// From the housekeeping tick: notice EEPROM writes, hand a save over
/// when due, and carry out an answered `radio pick`.
pub fn tick(vm: &mut Vm, t: u64) {
    let p = persist();
    if !p.default_asked && p.name.is_some() && t.saturating_sub(p.started) >= DEFAULT_AFTER_S * vm.freq {
        p.default_asked = true;
        storage().make_default.store(true, Ordering::Release);
    }
    if vm.board.parts.eeprom.take_dirty() { p.batch.dirty(t); }
    if p.batch.due(t, vm.freq) { hand_over(vm); }
    if let Some((pick, at)) = p.pending {
        if t >= at {
            leave(vm, pick);
        }
    }
}

/// Give core 3 the EEPROM as it is now, if anything is unsaved and the
/// last save has finished (if not, the next tick tries again).
fn hand_over(vm: &mut Vm) {
    let p = persist();
    if !p.batch.pending() || p.name.is_none() || storage().handed.load(Ordering::Acquire) {
        return;
    }
    p.batch.submitted(arch::cntpct_el0(), vm.freq);
    let w = unsafe { storage().writer.get() };
    let image = vm.board.parts.eeprom.contents();
    let n = image.len().min(w.buf.len());
    w.buf[..n].copy_from_slice(&image[..n]);
    w.len = n;
    storage().handed.store(true, Ordering::Release);
}

/// Core 3's side, once per network loop pass.
fn write_on_core3() {
    crate::context::service_core();
    bcm2710_net::boots::poll();
    if storage().make_default.load(Ordering::Acquire) {
        make_default();
        storage().make_default.store(false, Ordering::Release);
    }
    if !storage().handed.load(Ordering::Acquire) {
        return;
    }
    let w = unsafe { storage().writer.get() };
    let freq = arch::cntfrq_el0();
    let t0 = arch::cntpct_el0();
    if !w.retry.ready(t0) { return; }
    let mut saved = w.to.is_none();
    if let Some(to) = w.to.as_mut() {
        if w.card.is_none() {
            match sdhost::open() {
                Ok(c) => w.card = Some(Sd(c)),
                Err(e) => {
                    w.failures += 1;
                    println!("card: EEPROM not saved: {e}");
                }
            }
        }
        if let Some(card) = w.card.as_mut() {
            match ops::save_eeprom(card, to, &w.buf[..w.len]) {
                Ok(()) => {
                    let us = (arch::cntpct_el0() - t0) * 1_000_000 / freq;
                    saved = true;
                    w.saves += 1;
                    w.longest_us = w.longest_us.max(us);
                    println!("card: EEPROM saved on core 3 ({} bytes, save {} in copy {}) in {} us", w.len, to.sequence, to.newest, us);
                }
                Err(e) => {
                    w.failures += 1;
                    // Opened afresh next time: a driver error leaves the
                    // controller in an unknown state.
                    w.card = None;
                    println!("card: EEPROM not saved: {e}");
                }
            }
        }
    }
    if saved {
        w.retry.succeeded();
        storage().handed.store(false, Ordering::Release);
    } else {
        w.retry.failed(t0, freq);
    }
}

/// On core 3: this radio, having run `DEFAULT_AFTER_S`, becomes the card's
/// default. Through the writer's card handle, which only core 3 touches;
/// a failure is logged and left (the old default stands, as before a pick).
fn make_default() {
    let w = unsafe { storage().writer.get() };
    let Some(name) = w.to.map(|t| t.name) else { return };
    if w.card.is_none() {
        match sdhost::open() {
            Ok(c) => w.card = Some(Sd(c)),
            Err(e) => {
                println!("card: not made the default: {e}");
                return;
            }
        }
    }
    let Some(sd) = w.card.as_mut() else { return };
    let r = ops::locate(sd).and_then(|mut c| {
        let i = c.directory.and_then(|(_, d)| d.find(name.as_str())).ok_or("not in the card's directory")?;
        ops::set_default(sd, &mut c, i).map(|()| i)
    });
    match r {
        Ok(i) => {
            // `radio list` answers from the directory the picker passed.
            if let Some((d, _)) = persist().dir.as_mut() {
                d.default = i as u8;
            }
            println!("card: {} is the default now, after {DEFAULT_AFTER_S} s running", name.as_str());
        }
        Err(e) => {
            w.card = None;
            println!("card: not made the default: {e}");
        }
    }
}

/// Save now and wait for it: before a deliberate reset. Up to 3 s, the
/// watchdog fed meanwhile; a save that has not finished by then (core 3
/// not running) is given up rather than holding the reset.
pub fn save(vm: &mut Vm) {
    if vm.board.parts.eeprom.take_dirty() { persist().batch.dirty(arch::cntpct_el0()); }
    let freq = vm.freq;
    let until = arch::cntpct_el0() + 3 * freq;
    // A save already in flight first, then this one.
    while storage().handed.load(Ordering::Acquire) && arch::cntpct_el0() < until {
        watchdog::arm(15);
    }
    hand_over(vm);
    while storage().handed.load(Ordering::Acquire) && arch::cntpct_el0() < until {
        watchdog::arm(15);
    }
    if storage().handed.load(Ordering::Acquire) {
        println!("card: the last EEPROM save did not finish before the reset");
    }
}

/// Save, leave the picker its note, and reset into zboot, which starts
/// the picker from the card (or, for a RAM-booted image, whatever the
/// card holds).
pub fn leave(vm: &mut Vm, pick: Pick) -> ! {
    save(vm);
    unsafe {
        core::ptr::copy_nonoverlapping(pick.encode().as_ptr(), PICK_NOTE as *mut u8, 16);
    }
    // In RAM, not only in the cache, when the watchdog resets the chip.
    arch::dc_civac_range(PICK_NOTE as u64, 16);
    arch::dsb_sy();
    println!("card: back to the picker ({pick:?})");
    uart::flush();
    watchdog::reset()
}

/// Before a reset someone else asked for (ZRST): save.
pub fn before_reset(vm: &mut Vm) {
    save(vm);
}

/// The run stopped by itself: back through the picker to this same radio.
/// Only for a radio the picker started; a RAM-booted one returns.
pub fn restart(vm: &mut Vm) {
    let p = persist();
    let Some(name) = p.name else { return };
    let pick = p.dir.and_then(|(d, _)| d.find(name.as_str())).map_or(Pick::Wait, |i| Pick::Start(i as u8));
    leave(vm, pick)
}

/// A `radio` or `card` line from the fpctl port; the reply goes to
/// `reply`. A pick is answered now and carried out at a later tick.
pub fn line(line: &str, reply: &mut Line) {
    let p = persist();
    let (now, freq) = (arch::cntpct_el0(), arch::cntfrq_el0());
    let short = short_name();
    let name = short.as_str();
    match command::parse(line) {
        Ok(Command::List) => {
            let (dir, nc) = p.dir.unwrap_or((Directory::EMPTY, false));
            let _ = list_reply(reply, name, &dir, nc);
        }
        Ok(Command::Pick(target)) => {
            let pick = match target {
                None => Some(Pick::Wait),
                Some("hostos") => Some(Pick::HostOs),
                Some(n) => p.dir.and_then(|(d, _)| d.find(n)).map(|i| Pick::Start(i as u8)),
            };
            match pick {
                Some(pick) => {
                    let _ = core::fmt::write(reply, format_args!("ok leaving {name} for the picker"));
                    p.pending = Some((pick, now + REPLY_MS * freq / 1000));
                }
                None => {
                    let _ = core::fmt::write(reply, format_args!("err no such radio"));
                }
            }
        }
        Ok(Command::Stay) => {
            let _ = core::fmt::write(reply, format_args!("ok {name} running"));
        }
        Ok(Command::Revert) => {
            let _ = core::fmt::write(reply, format_args!("err card revert is the picker's: radio pick first"));
        }
        Err(e) => {
            let _ = core::fmt::write(reply, format_args!("err {e}"));
        }
    }
}

/// The radio's short name, as the store knows it: `IC-7300` is `ic7300`.
fn short_name() -> Text<NAME> {
    let mut t = Text::<NAME>::default();
    let mut n = 0;
    for b in crate::radio::NAME.bytes().filter(|b| b.is_ascii_alphanumeric()) {
        if n < NAME {
            t.0[n] = b.to_ascii_lowercase();
            n += 1;
        }
    }
    t
}

pub fn report() {
    let w = unsafe { storage().writer.get() };
    println!("card: {} EEPROM saves, {} failed, longest {} us", w.saves, w.failures, w.longest_us);
}

pub(super) struct State {
    persist: crate::Global<Persist>,
    writer: crate::Global<Writer>,
    handed: AtomicBool,
    /// Core 0 asks core 3 to make this radio the default once.
    make_default: AtomicBool,
}
impl State {
    pub(super) const fn new() -> Self { Self { persist: crate::Global::new(), writer: crate::Global::new(), handed: AtomicBool::new(false), make_default: AtomicBool::new(false) } }
}
fn storage() -> &'static State { &crate::guest().card }

/// Timing backend: core 3 owns the same card handle as EEPROM persistence.
pub fn boot_load(name:&str)->Result<cardstore::boots::History,&'static str> {
    let w=unsafe {storage().writer.get()};
    if w.card.is_none() {w.card=Some(Sd(sdhost::open()?));}
    let sd=w.card.as_mut().ok_or("boot card unavailable")?;
    let c=ops::locate(sd)?;
    let index=c.directory.and_then(|(_,d)|d.find(name)).ok_or("boot radio not installed")?;
    cardstore::boots::read(sd,c.at(cardstore::boots::BASE+index as u64*cardstore::boots::SECTORS as u64))
}
pub fn boot_store(r:&cardstore::boots::Record)->Result<(),&'static str> {
    let w=unsafe {storage().writer.get()};
    if w.card.is_none() {w.card=Some(Sd(sdhost::open()?));}
    let sd=w.card.as_mut().ok_or("boot card unavailable")?;
    let c=ops::locate(sd)?;
    let index=c.directory.and_then(|(_,d)|d.find(r.radio.as_str())).ok_or("boot radio not installed")?;
    cardstore::boots::write(sd,c.at(cardstore::boots::BASE+index as u64*cardstore::boots::SECTORS as u64),r)
}
