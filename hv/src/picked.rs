//! A radio the Pi 4's picker started (the `picked` feature): it saves its
//! settings (its EEPROM) to the card as they change, and goes back to the
//! picker when the back key on its screen is tapped twice (panel2d.rs).
//!
//! Board 1's card.rs uses the same batching: two seconds quiet, at most 30
//! seconds dirty, and at least 30 seconds between normal submissions. Failed
//! snapshots stay queued, retrying after 30 seconds. A deliberate reset forces
//! the latest EEPROM snapshot and waits up to five seconds. Core 0 only copies
//! the EEPROM; card writes run on core 3, away from guest interrupt handling.
//!
//! **Its flash, too** (24 Nov 2026): when the radio's own SD-card updater
//! has rewritten the flash - seen at the watchdog restart it ends with
//! (fwup.rs), and again before the back key's reset - the whole part is
//! saved as `radios/NAME.flash`, the one before kept as `.flash.prev`
//! (bcm2710_net::radios `save_flash`), and the picker starts the radio on
//! it from then on. Core 3 snapshots the flash and writes it; core 0 only
//! asks. A save is 8 or 16 MiB less its erased blocks at the card's
//! 0.6 MB/s: about 5 s for the IC-7300, up to 20 s for the others.
//!
//! What differs from board 1: the card is the Pi's one FAT partition, so
//! a save is the file `radios/NAME.eep` replaced copy-on-write
//! (bcm2710_net::radios), and the picker says which radio this is with a
//! `PICK` record rather than sector numbers. An image booted any other
//! way (tools/net_boot.py) has no `PICK` and never writes the card; its
//! back key still resets into whatever the card's program is.

use crate::Vm;
use crate::host::{uart, watchdog};
use bcm2710_net::radios;
use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use hv_core::arch;

/// How long core 0 waits for core 3 to finish a save before a reset, and
/// then for core 3 to reset the board.
const WAIT_S: u64 = 5;

struct Persist {
    name: [u8; 16],
    len: usize,
    batch: cardstore::cadence::Batch,
    leaving: bool,
    pick_sequence: u32,
}

/// How long core 0 waits for a flash save before the back key's reset,
/// the watchdog fed: the IC-705's is the longest, about 20 s.
const FLASH_WAIT_S: u64 = 90;

fn state() -> &'static mut Persist {
    unsafe { storage().state.get() }
}

fn name() -> Option<&'static str> {
    let s = state();
    (s.len > 0).then(|| core::str::from_utf8(&s.name[..s.len]).unwrap_or(""))
}

/// From hv_main, with the image's `PICK` record (empty if none), before
/// core 3 starts.
pub fn start(pick: &[u8]) {
    let ok = !cfg!(feature="netboot") && core::str::from_utf8(pick).is_ok_and(radios::valid_name);
    let mut name = [0u8; 16];
    let len = if ok { pick.len() } else { 0 };
    name[..len].copy_from_slice(&pick[..len]);
    unsafe { storage().state.ptr().write(Persist { name, len, batch: cardstore::cadence::Batch::new(), leaving: false, pick_sequence: 0 }) };
    bcm2710_net::links::set_idle(write_on_core3);
    storage().flash_saved.store(hv_core::crc32::update(0, flash()), Ordering::Release);
    match name_str(&name[..len]) {
        Some(n) => println!("picked: started by the picker as {n}; settings saved to {}", radios::save_path(n)),
        None if cfg!(feature="netboot") => println!("picked: netboot read-only; export settings explicitly to the build host"),
        None => println!("picked: not started by the picker; settings are not saved"),
    }
}

fn name_str(b: &[u8]) -> Option<&str> {
    (!b.is_empty()).then(|| core::str::from_utf8(b).unwrap_or(""))
}

/// From the housekeeping tick: notice EEPROM writes, hand a save over
/// when due, and go back when the back key asked.
pub fn tick(vm: &mut Vm, t: u64) {
    let s = state();
    if vm.board.parts.eeprom.take_dirty() { s.batch.dirty(t); }
    if s.batch.due(t, vm.freq) { hand_over(vm); }
    // `pick picker` on the control port goes back as the back key does.
    let mut remote = false;
    let mut b = [0u8; 64];
    if let Some((seq, n)) = bcm2710_net::pick::CONTROL.take(&mut s.pick_sequence, &mut b) {
        let result = if &b[..n] != b"picker" {
            Err("return to the picker first with pick picker")
        } else if s.leaving {
            Err("return to the picker is already underway")
        } else { remote = true; Ok(()) };
        bcm2710_net::pick::CONTROL.complete(seq, result);
    }
    if (crate::panel2d::BACK.load(Ordering::Acquire) || remote) && !s.leaving {
        s.leaving = true;
        leave(vm);
    }
}

fn hand_over(vm: &mut Vm) {
    let s = state();
    if !s.batch.pending() || name().is_none() || storage().handed.load(Ordering::Acquire) {
        return;
    }
    s.batch.submitted(arch::cntpct_el0(), vm.freq);
    let image = vm.board.parts.eeprom.contents();
    let n = image.len().min(radios::SAVE_MAX);
    if image.len() > n {
        println!("picked: the EEPROM is {} bytes, more than a save holds ({n}); saving its first {n}", image.len());
    }
    unsafe {
        (&mut *storage().buf.get())[..n].copy_from_slice(&image[..n]);
        (*storage().buf_len.get()) = n;
    }
    storage().handed.store(true, Ordering::Release);
}

fn flash() -> &'static [u8] {
    unsafe { core::slice::from_raw_parts(crate::flash_pa() as *const u8, crate::radio::SOC.flash_size as usize) }
}

/// The flash may have changed (the guest's watchdog restart after its
/// updater, or the back key): ask core 3 to save it if it has.
pub fn flash_check(unix: i64) {
    if name().is_none() || storage().flash_want.load(Ordering::Acquire) != 0 {
        return;
    }
    let crc = hv_core::crc32::update(0, flash());
    if crc == storage().flash_saved.load(Ordering::Acquire) {
        return;
    }
    println!("picked: the flash has changed (CRC {crc:08x}); saving it to the card");
    storage().flash_unix.store(unix, Ordering::Relaxed);
    storage().flash_want.store(crc.max(1), Ordering::Release);
}

/// Core 3: snapshot the flash (the guest may still write it) and save it.
fn flash_on_core3() {
    let want = storage().flash_want.load(Ordering::Acquire);
    let Some(n) = name() else { return };
    if want == 0 {
        return;
    }
    let retry = unsafe { &mut *storage().flash_retry.get() };
    let now = arch::cntpct_el0();
    if !retry.ready(now) { return; }
    let st = crate::host::memmap::FLASH_STAGING;
    let f = flash();
    let snap = unsafe { core::slice::from_raw_parts_mut(st.start as *mut u8, f.len()) };
    snap.copy_from_slice(f);
    let crc = hv_core::crc32::update(0, snap);
    let what = source_text();
    match bcm2710_net::save_flash(n, snap, what, storage().flash_unix.load(Ordering::Relaxed)) {
        Ok(us) => {
            storage().flash_saved.store(crc, Ordering::Release);
            println!("picked: flash saved on core 3 to {} (CRC {crc:08x}) in {} ms; the previous one kept as {}", radios::flash_path(n), us / 1000, radios::prev_path(n));
        }
        Err(e) => {
            println!("picked: flash not saved: {e}");
            retry.failed(now, arch::cntfrq_el0());
            return;
        }
    }
    retry.succeeded();
    storage().flash_want.store(0, Ordering::Release);
}

/// What a save says it came from: the only way this radio's flash
/// changes is its own updater (a raw image is loaded by the picker).
fn source_text() -> &'static str {
    "the radio's own SD-card update"
}

/// Core 3's side, once per network loop pass.
fn write_on_core3() {
    crate::context::service_core();
    bcm2710_net::boots::poll();
    flash_on_core3();
    if !storage().handed.load(Ordering::Acquire) {
        return;
    }
    let retry = unsafe { &mut *storage().retry.get() };
    let now = arch::cntpct_el0();
    if !retry.ready(now) { return; }
    if let Some(n) = name() {
        let data = unsafe { &(&*storage().buf.get())[..(*storage().buf_len.get())] };
        let saves = unsafe { &mut *storage().saves.get() };
        match bcm2710_net::save_eeprom(n, data) {
            Ok(us) => {
                saves.0 += 1;
                saves.2 = saves.2.max(us);
                println!("picked: EEPROM saved on core 3 to {} ({} bytes) in {} us", radios::save_path(n), data.len(), us);
            }
            Err(e) => {
                saves.1 += 1;
                println!("picked: EEPROM not saved: {e}");
                retry.failed(now, arch::cntfrq_el0());
                return;
            }
        }
    }
    retry.succeeded();
    storage().handed.store(false, Ordering::Release);
}

/// Save now and wait for it (up to WAIT_S, the watchdog fed): before a
/// deliberate reset. The flash too, if it changed, for up to FLASH_WAIT_S.
pub fn save(vm: &mut Vm) {
    // Include the final transfer even when reset precedes housekeeping.
    if vm.board.parts.eeprom.take_dirty() { state().batch.dirty(arch::cntpct_el0()); }
    flash_check(crate::fwup::unix_now(vm));
    let until = arch::cntpct_el0() + FLASH_WAIT_S * vm.freq;
    while storage().flash_want.load(Ordering::Acquire) != 0 && arch::cntpct_el0() < until {
        watchdog::arm(15);
    }
    if storage().flash_want.load(Ordering::Acquire) != 0 {
        println!("picked: the flash save did not finish before the reset");
    }
    let until = arch::cntpct_el0() + WAIT_S * vm.freq;
    while storage().handed.load(Ordering::Acquire) && arch::cntpct_el0() < until {
        watchdog::arm(15);
    }
    hand_over(vm);
    while storage().handed.load(Ordering::Acquire) && arch::cntpct_el0() < until {
        watchdog::arm(15);
    }
    if storage().handed.load(Ordering::Acquire) {
        println!("picked: the last EEPROM save did not finish before the reset");
    }
}

/// Before a reset someone else asked for (ZRST): save.
pub fn before_reset(vm: &mut Vm) {
    save(vm);
}

/// The back key: save, then have core 3 reset the board as it does for a
/// network boot (its DMA stopped first), so zboot starts the card's
/// program - the picker. If core 3 never does, reset from here.
fn leave(vm: &mut Vm) -> ! {
    println!("picked: back to the radios: saving, then a reset into the card's program");
    save(vm);
    radios::RESET.store(true, Ordering::Release);
    // Not one more arm of the watchdog from here: core 3's reset *is* the
    // watchdog, set to fire in a few ticks, and an arm for 15 s landing
    // after it puts the reset off. That happened on the first board run
    // (23 Nov), this loop arming as it waited: the board reset only when
    // the fallback below gave up. The last arm (this tick's) is the
    // backstop.
    let until = arch::cntpct_el0() + WAIT_S * vm.freq;
    while arch::cntpct_el0() < until {
        core::hint::spin_loop();
    }
    println!("picked: the network core did not reset the board; resetting from core 0");
    uart::flush();
    watchdog::reset()
}

pub fn report() {
    let s = unsafe { *(&raw const (*storage().saves.get())) };
    println!("picked: {} EEPROM saves, {} failed, longest {} us", s.0, s.1, s.2);
}

pub(super) struct State {
    state: crate::Global<Persist>,
    /// Core 0 fills this while handed is false; core 3 saves it otherwise.
    buf: core::cell::UnsafeCell<[u8; radios::SAVE_MAX]>,
    buf_len: core::cell::UnsafeCell<usize>,
    handed: AtomicBool,
    retry: core::cell::UnsafeCell<cardstore::cadence::Retry>,
    saves: core::cell::UnsafeCell<(u32, u32, u64)>,
    /// CRC last saved and the next save's CRC/time.
    flash_retry: core::cell::UnsafeCell<cardstore::cadence::Retry>,
    flash_saved: AtomicU32,
    flash_want: AtomicU32,
    flash_unix: core::sync::atomic::AtomicI64,
}
impl State {
    pub(super) const fn new() -> Self { Self { state: crate::Global::new(), buf: core::cell::UnsafeCell::new([0; radios::SAVE_MAX]), buf_len: core::cell::UnsafeCell::new(0), handed: AtomicBool::new(false), retry: core::cell::UnsafeCell::new(cardstore::cadence::Retry::new()), saves: core::cell::UnsafeCell::new((0, 0, 0)), flash_retry: core::cell::UnsafeCell::new(cardstore::cadence::Retry::new()), flash_saved: AtomicU32::new(0), flash_want: AtomicU32::new(0), flash_unix: core::sync::atomic::AtomicI64::new(0) } }
}
fn storage() -> &'static State { &crate::guest().picked }
