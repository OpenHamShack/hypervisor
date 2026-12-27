//! TEST ONLY (fw_try --test-periph-window, RAM tries): every trapped guest
//! peripheral access - every store, and every read - in a time window around
//! each key-up and unkey, on hv's UART as `pw:` lines. Observes only: it
//! sits beside txcheck in bus_read/bus_write, before the board model and its
//! TX refusals, so a refused TX-class store is still logged as attempted.
//!
//! Why (9 Dec 2026): the replacement firmware's r9 keyed on silicon with no carrier
//! while its key-up matched stock's in txcheck register for register. But
//! txcheck only projects CS1 +400..+7ff, CS2, GPIO, the SUB link, DAC6/7 and
//! SCIF4. Anything else stock does at key-up - a DSP command over RSPI, the
//! SSIF0/DMA modulation feed, a timer, a CS3..CS5 access - was invisible.
//! This logs everything that leaves RAM, so a diff can name what is missing.
//!
//! Volume. Everything is recorded all the time into a pre-history ring; a
//! trigger copies the last PRE ms of it into the output and records straight
//! to the output for POST ms more. Within each 20 ms epoch every repeat of
//! an access (same direction, PC, address and size; for a store also the
//! same value) is folded into one entry with a count and first/last time, so
//! a poll loop costs one line per distinct access per epoch. Reads fold
//! whatever value they returned (a timer count never repeats) and keep the
//! first and last value. Lines are in order of each entry's first access.
//!
//! Triggers: a console chunk carrying a key or unkey (CI-V 1C 00 01/00, or
//! `tx.key on|off` / `ptt on|off`), and either edge of CS1 +0x400 bit 23
//! (operating TX: transmit-sequence.md), which both stock and r9 store at
//! key-up and unkey, so the window is anchored on the same event in both
//! whichever way the over started or ended. A trigger inside an open window
//! extends it. While the window's bit 23 is high hv also samples the guest PC
//! at its 10 Hz housekeeping tick (`pw: S` lines), to see what holds a CPU
//! that does not answer its console while keyed.
//!
//! Not seen: Board::fast_access's GPIO EEPROM bit-bang reads (they never
//! reach bus_read), and DMA transfers themselves (not CPU accesses; the
//! channel programming that starts them is). Printing is paced like
//! bandtrace's (a QEMU UART ring has no backpressure).
use super::*;
use core::sync::atomic::{AtomicU64, Ordering::Relaxed};

const fn ms_env(v: Option<&str>, default: u64) -> u64 {
    let Some(s) = v else { return default };
    let b = s.as_bytes();
    let mut i = 0; let mut n = 0u64;
    while i < b.len() { n = n * 10 + (b[i] - b'0') as u64; i += 1; }
    n
}
const PRE_NS: u64 = ms_env(option_env!("ICOM_HV_PW_PRE_MS"), 300) * 1_000_000;
const POST_NS: u64 = ms_env(option_env!("ICOM_HV_PW_POST_MS"), 400) * 1_000_000;

#[derive(Clone, Copy, PartialEq)]
#[repr(u8)]
enum Kind { Read, Write, Begin, End, Sample }

#[derive(Clone, Copy)]
struct Entry { kind: Kind, size: u8, pc: u32, ipa: u32, v: u32, v_last: u32, count: u32, first: u64, last: u64 }
const ZERO: Entry = Entry { kind: Kind::Read, size: 0, pc: 0, ipa: 0, v: 0, v_last: 0, count: 0, first: 0, last: 0 };

const RING: usize = 16384;
const OUT: usize = 131072;
// Folding. A first version folded a repeat into one of the last 6, then 32,
// entries: stock's interrupt traffic (GIC enable masks around every critical
// section, the DMA and CS2 status polls) cycles through more distinct
// accesses than that, and one 700 ms window still came to over 131,000 lines
// (9 Dec, txfeed-stock2). Now every access folds into the entry with the same
// key (direction, PC, address, size; a store's value too) made in the same
// 20 ms epoch, found through a hash table: one line per distinct access per
// epoch, with its count and first/last time. 20 ms keeps the timing a
// -50..+100 ms key-up comparison needs; the ring then holds well over the
// 300 ms of history a trigger copies.
const EPOCH_NS: u64 = 20_000_000;
const HN: usize = 65536;
const PROBES: usize = 8;
/// Lines per 50 ms drain: QEMU's 1 MiB ring is sampled several times a
/// second; the Pi's is 64 KiB read once a second.
#[cfg(feature = "qemu-sd")] const DRAIN_LINES: usize = 128;
#[cfg(not(feature = "qemu-sd"))] const DRAIN_LINES: usize = 24;
static mut PRE: [Entry; RING] = [ZERO; RING];
static mut PRE_SEQ: u64 = 0; // pushes ever; slot = seq % RING
static mut PRE_FROM: u64 = 0; // oldest seq still wanted (moved up by a trigger)
static mut LOG: [Entry; OUT] = [ZERO; OUT];
static mut LEN: usize = 0;
static mut DRAIN: usize = 0;
static mut DROPPED: u32 = 0;
static mut ACTIVE: bool = false;
static mut END: u64 = 0;
static mut WINDOWS: u32 = 0;
static mut TX_BIT: bool = false;
static NS: AtomicU64 = AtomicU64::new(0);
static mut LAST_DRAIN: u64 = 0;
static mut TICKS: u32 = 0;
static mut HT_GEN: [u32; HN] = [0; HN];
static mut HT_IDX: [u64; HN] = [0; HN];
static mut GEN: u32 = 1;
static mut EPOCH: u64 = 0;
/// LOG length when the current generation began: entries before it can no
/// longer be folded into and may be printed while a window is open.
static mut GEN_LEN: usize = 0;

fn same(e: &Entry, kind: Kind, pc: u32, ipa: u32, size: u8, v: u32) -> bool {
    e.kind == kind && e.pc == pc && e.ipa == ipa && e.size == size && (kind == Kind::Read || e.v == v)
}

fn new_gen() {
    unsafe { GEN = GEN.wrapping_add(1).max(1); GEN_LEN = LEN; }
}

fn record(kind: Kind, pc: u32, ipa: u32, size: u8, v: u32, ns: u64) {
    unsafe {
        let epoch = ns / EPOCH_NS;
        if epoch != EPOCH { EPOCH = epoch; new_gen(); }
        let key = (ipa as u64) ^ ((pc as u64) << 17) ^ ((kind as u64) << 40) ^ ((size as u64) << 44)
            ^ if kind == Kind::Write { (v as u64).wrapping_mul(0x9e37_79b9) << 8 } else { 0 };
        let mut h = (key.wrapping_mul(0x9e37_79b9_7f4a_7c15) >> 40) as usize & (HN - 1);
        let mut free = None;
        for _ in 0..PROBES {
            if HT_GEN[h] != GEN { free = Some(h); break; }
            let i = HT_IDX[h];
            let e = if ACTIVE { &mut (*(&raw mut LOG))[i as usize] }
                    else if i >= PRE_FROM && PRE_SEQ - i <= RING as u64 { &mut (*(&raw mut PRE))[i as usize % RING] }
                    else { free = Some(h); break; };
            if same(e, kind, pc, ipa, size, v) { e.count += 1; e.last = ns; e.v_last = v; return; }
            h = (h + 1) & (HN - 1);
        }
        let e = Entry { kind, size, pc, ipa, v, v_last: v, count: 1, first: ns, last: ns };
        let idx = if ACTIVE {
            if LEN == OUT { DROPPED += 1; return; }
            push_out(e); (LEN - 1) as u64
        } else {
            (*(&raw mut PRE))[PRE_SEQ as usize % RING] = e;
            PRE_SEQ += 1; PRE_SEQ - 1
        };
        if let Some(h) = free { HT_GEN[h] = GEN; HT_IDX[h] = idx; }
    }
}

fn push_out(e: Entry) {
    unsafe {
        if LEN == OUT { DROPPED += 1; return; }
        (*(&raw mut LOG))[LEN] = e; LEN += 1;
    }
}

/// Reason codes, printed by name.
const KEY_CONSOLE: u32 = 1; const UNKEY_CONSOLE: u32 = 2; const TX_RISE: u32 = 3; const TX_FALL: u32 = 4;
fn reason(r: u32) -> &'static str {
    match r { KEY_CONSOLE => "console-key", UNKEY_CONSOLE => "console-unkey", TX_RISE => "cs1-400-b23-rise", TX_FALL => "cs1-400-b23-fall", _ => "?" }
}

fn trigger(why: u32, ns: u64) {
    unsafe {
        if !ACTIVE {
            WINDOWS += 1;
            ACTIVE = true;
            // The history: everything in the ring still being touched within
            // PRE of the trigger, oldest first (by when it was first folded).
            push_out(Entry { kind: Kind::Begin, v: why, count: WINDOWS, first: ns, last: ns, ..ZERO });
            let from = PRE_FROM.max(PRE_SEQ.saturating_sub(RING as u64));
            for i in from..PRE_SEQ {
                let e = (*(&raw mut PRE))[i as usize % RING];
                if e.last + PRE_NS >= ns { push_out(e); }
            }
            PRE_FROM = PRE_SEQ;
            new_gen();
        } else {
            push_out(Entry { kind: Kind::Begin, v: why | 0x100, count: WINDOWS, first: ns, last: ns, ..ZERO });
        }
        END = END.max(ns + POST_NS);
    }
}

fn close_if_due(ns: u64) {
    unsafe {
        if ACTIVE && ns > END {
            ACTIVE = false;
            push_out(Entry { kind: Kind::End, count: WINDOWS, first: ns, last: ns, ..ZERO });
            new_gen();
        }
    }
}

pub fn access(ns: u64, pc: u32, ipa: u32, size: u8, v: u32, write: bool) {
    // SDHI is skipped outright: the slot-B hook reads the whole OHS image
    // through it, and nothing on the card path bears on TX. (Added while
    // chasing the hook's rc -5 on QEMU, 9 Dec; that turned out to be the
    // extra card files, not this observer.)
    if (0xe804_e000..0xe804_f000).contains(&ipa) { return; }
    NS.store(ns, Relaxed);
    close_if_due(ns);
    if write && ipa == 0x0400_0400 && size == 4 {
        let bit = v & (1 << 23) != 0;
        unsafe {
            if bit != TX_BIT {
                TX_BIT = bit;
                // The trigger first, so its own store lands inside the window.
                trigger(if bit { TX_RISE } else { TX_FALL }, ns);
            }
        }
    }
    record(if write { Kind::Write } else { Kind::Read }, pc, ipa, size, v, ns);
    unsafe {
        TICKS = TICKS.wrapping_add(1);
        if TICKS & 63 == 0 { poll(); }
    }
}

/// Console bytes as they reach SCIF0 (netlink_ohs), whole chunks.
pub fn input(bytes: &[u8]) {
    let has = |pat: &[u8]| bytes.windows(pat.len()).any(|w| w == pat);
    let ns = NS.load(Relaxed);
    if has(&[0x1c, 0x00, 0x01, 0xfd]) || has(b"tx.key on") || has(b"ptt on") { trigger(KEY_CONSOLE, ns); }
    if has(&[0x1c, 0x00, 0x00, 0xfd]) || has(b"tx.key off") || has(b"ptt off") { trigger(UNKEY_CONSOLE, ns); }
}

/// hv's 10 Hz housekeeping sample of the guest's interrupted PC/mode, and of
/// the DR_MOD feed (SSIF0 TX words so far, how many were not zero, the last
/// one): every sample while keyed, once a second otherwise. Printed at once,
/// not queued: a few lines a second.
pub fn sample(pc: u32, spsr: u32, ns: u64, dr_mod: (u64, u64, u32)) {
    static mut N: u32 = 0;
    unsafe {
        close_if_due(ns);
        if TX_BIT { push_out(Entry { kind: Kind::Sample, pc, v: spsr, count: 1, first: ns, last: ns, ..ZERO }); }
        N = N.wrapping_add(1);
        if TX_BIT || N % 10 == 0 {
            println!("pw: M {} keyed={} drmod_words={} drmod_nonzero={} drmod_last={:08x}", ns, TX_BIT as u8, dr_mod.0, dr_mod.1, dr_mod.2);
        }
    }
}

/// At most DRAIN_LINES lines per 50 ms of host time; called from every net service
/// pass and every 64th access.
pub fn poll() {
    let t = now();
    unsafe {
        if t.wrapping_sub(LAST_DRAIN) < arch::cntfrq_el0() / 20 { return; }
        LAST_DRAIN = t;
        for _ in 0..DRAIN_LINES {
            if DRAIN == LEN {
                if DROPPED != 0 { let d = DROPPED; println!("pw-overflow: {d}"); DROPPED = 0; }
                return;
            }
            // An entry of the open window's current epoch may yet gain
            // counts; hold those back until the epoch ends.
            if ACTIVE && DRAIN >= GEN_LEN { return; }
            print(&(*(&raw mut LOG))[DRAIN]);
            DRAIN += 1;
        }
    }
}

fn print(e: &Entry) {
    match e.kind {
        Kind::Read | Kind::Write => println!("pw: {} {} {} {:08x} {:08x} {} {:08x} {:08x} n={}",
            if e.kind == Kind::Write { 'W' } else { 'R' }, e.first, e.last, e.pc, e.ipa, e.size, e.v, e.v_last, e.count),
        Kind::Begin => println!("pw: B {} window={} reason={}{} pre_ms={} post_ms={}", e.first, e.count,
            reason(e.v & 0xff), if e.v & 0x100 != 0 { " extend" } else { "" }, PRE_NS / 1_000_000, POST_NS / 1_000_000),
        Kind::End => println!("pw: E {} window={}", e.first, e.count),
        Kind::Sample => println!("pw: S {} pc={:08x} spsr={:08x}", e.first, e.pc, e.v),
    }
}

pub fn install() {
    println!("pw: armed pre_ms={} post_ms={} ring={} out={}", PRE_NS / 1_000_000, POST_NS / 1_000_000, RING, OUT);
}
