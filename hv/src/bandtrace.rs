//! TEST ONLY: the IC-9700's band-change control writes on hv's UART, for a
//! RAM-only Pi 4 or QEMU run (fw_try --test-bandtrace). Observes; changes nothing.
//!
//! The QEMU mode-change trace buffers every CPU store and needs the
//! standalone sat-test console; neither exists on the Pi, whose UART is a
//! 64 KiB ring read once a second. So this keeps only what a band change
//! is judged on, and only when it changes: a CS1 (+0x000..+0xfff), CS2
//! (+0x0..+0xf) or port-10 GPIO register store is printed when its value
//! differs from the last one stored to that address (stock rewrites CS2 +0
//! thousands of times a second with the same byte). Each line carries a
//! running count of all stores to that address, so a suppressed repeat is
//! still visible; the never-write addresses (`always`) print every store.
//! Decoded port-10 words, sub-CPU frames and DSP frames come
//! from the radio's control_trace. Lines are numbered so a lost line shows.
//!
//! Printing used to happen inline, at the moment of the write: fine on the
//! Pi, whose real UART FIFO paces it, but QEMU's ring (hv/src writes a
//! plain host-accessible buffer, not a modelled serial port) has no such
//! backpressure, and an in-window burst - CS2 +0 "thousands of times a
//! second", kept in full while the window is open - overran even the 1 MiB
//! ring faster than the host sampler could drain it (task 778, 8 Dec).
//! Every qualifying event is still decided and counted immediately, in the
//! same real-time order as before (`next()`'s single shared counter), but
//! the actual print is now queued and drained at dstargate's own rate (8
//! records per 50 ms: hv/src/dstargate.rs). `poll()` must be ticked
//! regardless of bandtrace activity, or a backlog queued just before the
//! last write never finishes draining; `netlink::service` already runs
//! every main-loop iteration for any radio, so it ticks it there.
use super::*;
use core::sync::atomic::{AtomicBool, AtomicU64, Ordering::Relaxed};

static SEQ: AtomicU64 = AtomicU64::new(0);
static TIME: AtomicU64 = AtomicU64::new(0);
static WINDOW: AtomicBool = AtomicBool::new(false);

fn next() -> u64 { SEQ.fetch_add(1, Relaxed) + 1 }

#[derive(Clone, Copy, PartialEq)]
enum WireTag { Serial, Sub, Dsp, SubOverflow, LoModel, SubLo }
impl WireTag {
    fn parse(kind: &str) -> Option<Self> {
        Some(match kind {
            "serial" => Self::Serial, "sub" => Self::Sub, "dsp" => Self::Dsp,
            "sub-overflow" => Self::SubOverflow, "lo-model" => Self::LoModel, "sub-lo" => Self::SubLo,
            _ => return None,
        })
    }
    fn as_str(self) -> &'static str {
        match self {
            Self::Serial => "serial", Self::Sub => "sub", Self::Dsp => "dsp",
            Self::SubOverflow => "sub-overflow", Self::LoModel => "lo-model", Self::SubLo => "sub-lo",
        }
    }
}

#[derive(Clone, Copy)]
enum Kind { Row, Wire(WireTag), MarkBegin, MarkEnd, Truncated(WireTag) }

/// One not-yet-printed line, in call order. `data` carries the wire bytes or
/// the mark's label text (ASCII, never both at once); `v` doubles as the
/// oversized length for `Truncated`, which otherwise needs no row fields.
#[derive(Clone, Copy)]
struct Entry { kind: Kind, seq: u64, ns: u64, pc: u32, ipa: u32, size: u8, v: u32, count: u32, data: [u8; 128], data_len: u8 }
const ENTRY_ZERO: Entry = Entry { kind: Kind::Row, seq: 0, ns: 0, pc: 0, ipa: 0, size: 0, v: 0, count: 0, data: [0; 128], data_len: 0 };

// Sized well past any single bandgate run observed so far (dstargate's own
// per-window capture is 131072; this queue spans a whole run, continuously
// drained, not reset per window, so a smaller cap is enough - see poll()).
const CAP: usize = 32768;
static mut BUF: [Entry; CAP] = [ENTRY_ZERO; CAP];
static mut LEN: usize = 0;
static mut DRAIN: usize = 0;
static mut OVERFLOW: bool = false;
static mut LAST_DRAIN: u64 = 0;

fn push(e: Entry) {
    unsafe {
        if LEN == CAP { OVERFLOW = true; return; }
        BUF[LEN] = e; LEN += 1;
    }
}

static mut WRITE_TICKS: u32 = 0;

/// poll() reads the physical counter (now(), below); under QEMU's -icount
/// that forces a timing resync on every read, breaking up normal
/// block-at-a-time execution. Stock rewrites CS2 +0 thousands of times a
/// second with nothing else between writes, so calling poll() from every
/// write() - needed so a dense storm drains promptly - paid that resync at
/// write()'s own tight-loop rate and stalled a run to a crawl at that one
/// address (778, 8 Dec: the pacing fix moved *printing* off this hot path;
/// this moves the *time check* off it too, by only taking it every 64th
/// write - still many times a second during a storm, not every iteration).
fn tick() {
    unsafe {
        WRITE_TICKS = WRITE_TICKS.wrapping_add(1);
        if WRITE_TICKS & 63 != 0 { return; }
    }
    poll();
}

/// Drain at most 8 queued lines, at most once per 50 ms - dstargate's own
/// pacing (hv/src/dstargate.rs), chosen there against the same UART ring.
/// Called liberally (every write/mark/wire event, and every main-loop
/// net-service tick regardless); cheap to call when not yet due.
pub fn poll() {
    let t = now();
    if t.wrapping_sub(unsafe { LAST_DRAIN }) < arch::cntfrq_el0() / 20 { return; }
    unsafe { LAST_DRAIN = t; }
    for _ in 0..8 {
        let (drain, len) = unsafe { (DRAIN, LEN) };
        if drain == len {
            if unsafe { OVERFLOW } {
                println!("bt-overflow: {len}");
                unsafe { OVERFLOW = false; }
            }
            return;
        }
        print_entry(&unsafe { BUF[drain] });
        unsafe { DRAIN += 1; }
    }
}

fn print_entry(e: &Entry) {
    match e.kind {
        Kind::Row => println!("bt: {} {} {:08x} {:08x} {} {:08x} n={}", e.seq, e.ns, e.pc, e.ipa, e.size, e.v, e.count),
        Kind::Wire(tag) => {
            let mut hex = [0u8; 256];
            let n = e.data_len as usize;
            for (i, &b) in e.data[..n].iter().enumerate() {
                hex[2 * i] = b"0123456789abcdef"[(b >> 4) as usize];
                hex[2 * i + 1] = b"0123456789abcdef"[(b & 15) as usize];
            }
            println!("bt-wire: {} {} {} {}", e.seq, e.ns, tag.as_str(),
                     core::str::from_utf8(&hex[..n * 2]).unwrap());
        }
        Kind::MarkBegin => println!("bt-mark: {} {} begin {}", e.seq, e.ns,
                                     core::str::from_utf8(&e.data[..e.data_len as usize]).unwrap()),
        Kind::MarkEnd => println!("bt-mark: {} {} end {}", e.seq, e.ns,
                                   core::str::from_utf8(&e.data[..e.data_len as usize]).unwrap()),
        // No seq: a warning beside the (still queued, still numbered) wire
        // line for the same event, exactly as the inline version printed it
        // immediately before that line.
        Kind::Truncated(tag) => println!("bt-truncated: {} {}", tag.as_str(), e.v),
    }
}

fn push_label(kind: Kind, name: &str) {
    let mut data = [0u8; 128];
    let n = name.len().min(data.len());
    data[..n].copy_from_slice(&name.as_bytes()[..n]);
    push(Entry { kind, seq: next(), ns: TIME.load(Relaxed), data, data_len: n as u8, ..ENTRY_ZERO });
}

// Explicit capture windows retain repeated writes, including unchanged C2.
// Outside them the original low-volume trace remains available to old tools.
fn mark(label: &str) {
    if let Some(name) = label.strip_prefix("bandgate begin ") {
        WINDOW.store(true, Relaxed);
        push_label(Kind::MarkBegin, name);
    } else if let Some(name) = label.strip_prefix("bandgate end ") {
        push_label(Kind::MarkEnd, name);
        WINDOW.store(false, Relaxed);
    }
    poll();
}

#[derive(Clone, Copy)]
struct Row { address: u32, last: u32, count: u32 }
const SLOTS: usize = 1024;
static mut ROWS: [Row; SLOTS] = [Row { address: 0, last: 0, count: 0 }; SLOTS];

/// GPIO port 10's registers (P, PSR, PM, PMC, PFC/E, PIPC...), byte offsets
/// 0x28/0x128/... from 0xfcfe3000 by the RZ/A1 map: every 0x100 page at +0x28.
fn port10(ipa: u32) -> bool {
    (0xfcfe3000..0xfcfe8000).contains(&ipa) && ipa & 0xfc == 0x28
}

fn watched(ipa: u32) -> bool {
    (0x0400_0000..0x0400_1000).contains(&ipa) || (0x0800_0000..0x0800_0010).contains(&ipa) || port10(ipa)
        || (0xe820_b000..0xe820_b800).contains(&ipa) || (0xe820_0100..0xe820_0140).contains(&ipa)
}

/// Never-write addresses for the replacement firmware: every store printed, repeats too.
fn always(ipa: u32) -> bool {
    matches!(ipa, 0x0400_0404 | 0x0400_0504 | 0x0400_0704 | 0x0800_0002) || (0x0400_0600..=0x0400_0648).contains(&ipa)
}

pub fn write(ns: u64, pc: u32, ipa: u32, size: u8, v: u32) {
    tick();
    TIME.store(ns, Relaxed);
    if !watched(ipa) { return; }
    let rows = unsafe { &mut *(&raw mut ROWS) };
    let mut slot = ((ipa ^ (ipa >> 12)) as usize) % SLOTS;
    for _ in 0..SLOTS {
        let r = &mut rows[slot];
        if r.count == 0 || r.address == ipa {
            let first = r.count == 0;
            r.address = ipa;
            r.count = r.count.wrapping_add(1);
            if WINDOW.load(Relaxed) || first || r.last != v || always(ipa) {
                r.last = v;
                push(Entry { kind: Kind::Row, seq: next(), ns, pc, ipa, size, v, count: r.count, ..ENTRY_ZERO });
            }
            return;
        }
        slot = (slot + 1) % SLOTS;
    }
    // Rare (1024 distinct watched addresses in one run) and not sequence-numbered,
    // same as before: an immediate line, not queued.
    println!("bt-full: {ipa:08x}");
}

pub fn install() {
    #[cfg(feature = "fwtrace")]
    bcm2710_net::ctl::TRACE.observe_marks(mark);
    radio::control_trace::install(|kind, bytes| {
        let Some(tag) = WireTag::parse(kind) else { return; };
        if bytes.len() > 128 {
            push(Entry { kind: Kind::Truncated(tag), seq: next(), ns: TIME.load(Relaxed), v: bytes.len() as u32, ..ENTRY_ZERO });
        }
        let n = bytes.len().min(128);
        let mut data = [0u8; 128];
        data[..n].copy_from_slice(&bytes[..n]);
        push(Entry { kind: Kind::Wire(tag), seq: next(), ns: TIME.load(Relaxed), data, data_len: n as u8, ..ENTRY_ZERO });
        poll();
    });
}
