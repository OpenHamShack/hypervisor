//! Where the main image's MMIO traps go, by guest address and direction
//! (the `mmio-profile` feature): for each, how many, the host ticks in
//! the handler (`mmio`, as the "board time" lines count it), and the
//! ticks of the whole exit from hv_trap's entry to its return (the
//! handler plus everything an exit does after it: re-arming the timer,
//! the IRQ line or the list registers). The exception entry and ERET
//! themselves are outside both; `trap benchmark` measures those.
//!
//! Written to choose the fast path's registers from a board's numbers
//! rather than from reading the models (notes/fastpath.md). The table is
//! fixed, open-addressed and never cleared: the IC-7300 touches more than
//! a thousand distinct registers (the GIC's per-interrupt banks alone are
//! hundreds), and anything past the table's size is counted in
//! `lost`. Core 0 alone takes traps, so plain statics are enough.

use core::cell::UnsafeCell;

const SLOTS: usize = 8192;
/// Probes before an access is counted as lost: a full table must not turn
/// every trap into a scan of it (the first try, 1,024 slots scanned to the
/// end, slowed the IC-7300 to a quarter of its traps).
const PROBES: usize = 64;

#[derive(Clone, Copy)]
struct Slot {
    /// The address, with bit 0 of `kind` the direction (1: write) and bit
    /// 1 "answered on the board's short path"; 0 for an empty slot (no
    /// device sits at guest address 0).
    addr: u32,
    kind: u8,
    n: u64,
    handler: u64,
    exit: u64,
}

const EMPTY: Slot = Slot { addr: 0, kind: 0, n: 0, handler: 0, exit: 0 };

struct Table {
    slots: [Slot; SLOTS],
    lost: u64,
    /// The slot of the access this exit is handling, for `exit_done`, and
    /// when its handler began and ended.
    current: Option<usize>,
    span: (u64, u64),
    /// Over MMIO exits: ticks before the handler (decode) and after it
    /// (the exit's epilogue), and how many.
    pre_post: (u64, u64, u64),
    /// Every exit by kind (0-63: a guest sync exit's EC; 64: an IRQ):
    /// count and ticks.
    by_ec: [(u64, u64); 65],
    /// Named parts of the epilogue: count and ticks.
    parts: [(u64, u64); PARTS],
}

/// The epilogue's parts `part` times.
pub const PARTS: usize = 5;
const PART_NAMES: [&str; PARTS] = ["lr observe", "steal", "lr flush or VI", "next_event_ns", "arm_timer"];

struct Shared(UnsafeCell<Table>);
unsafe impl Sync for Shared {}

fn table() -> &'static mut Table {
    unsafe { &mut *crate::guest().profile.table.0.get() }
}

fn slot(addr: u32, kind: u8) -> Option<usize> {
    let t = table();
    let mut i = (addr.wrapping_mul(0x9e37_79b1) >> 19) as usize ^ kind as usize;
    for _ in 0..PROBES {
        i %= SLOTS;
        let s = &mut t.slots[i];
        if s.addr == addr && s.kind == kind {
            return Some(i);
        }
        if s.n == 0 {
            s.addr = addr;
            s.kind = kind;
            return Some(i);
        }
        i += 1;
    }
    t.lost += 1;
    None
}

/// One access handled by `mmio` (or by the short path, `fast`), with the
/// handler's ticks. The exit's own total follows in `exit_done`.
pub fn access(addr: u32, write: bool, fast: bool, start: u64, end: u64) {
    let i = slot(addr, write as u8 | (fast as u8) << 1);
    let t = table();
    if let Some(i) = i {
        let s = &mut t.slots[i];
        s.n += 1;
        s.handler += end - start;
    }
    t.current = i;
    t.span = (start, end);
}

/// One timed part of the epilogue.
pub fn part(i: usize, ticks: u64) {
    let p = &mut table().parts[i];
    p.0 += 1;
    p.1 += ticks;
}

/// The end of an exit that began at `t0`: its ticks go to the access it
/// handled, if any, and to its kind (`ec`, or 64 for an interrupt).
pub fn exit_done(ec: usize, t0: u64, end: u64) {
    let t = table();
    let e = &mut t.by_ec[ec.min(64)];
    e.0 += 1;
    e.1 += end - t0;
    if let Some(i) = t.current.take() {
        t.slots[i].exit += end - t0;
        t.pre_post.0 += t.span.0.saturating_sub(t0);
        t.pre_post.1 += end.saturating_sub(t.span.1);
        t.pre_post.2 += 1;
    }
}

/// The top `n` by count and by exit time, and the totals, as report lines.
pub fn report(n: usize, freq: u64, mut line: impl FnMut(core::fmt::Arguments)) {
    let t = table();
    let used = t.slots.iter().filter(|s| s.n != 0).count();
    let (count, handler, exit) = t.slots.iter().fold((0, 0, 0), |a, s| (a.0 + s.n, a.1 + s.handler, a.2 + s.exit));
    let ns = |ticks: u64| ticks * 1_000_000_000 / freq;
    line(format_args!("mmio profile: {used} addresses, {count} accesses, handler {} us, exits {} us, {} lost",
                      ns(handler) / 1000, ns(exit) / 1000, t.lost));
    let (pre, post, m) = t.pre_post;
    line(format_args!("mmio profile: per MMIO exit {} ns before the handler, {} ns after it ({m} exits)",
                      ns(pre) / m.max(1), ns(post) / m.max(1)));
    for (ec, &(n, ticks)) in t.by_ec.iter().enumerate().filter(|e| e.1.0 != 0) {
        line(format_args!("mmio profile: exits {}: {n}, {} ns each, {} us", Kind(ec),
                          ns(ticks) / n, ns(ticks) / 1000));
    }
    for (name, &(n, ticks)) in PART_NAMES.iter().zip(&t.parts).filter(|e| e.1.0 != 0) {
        line(format_args!("mmio profile: {name}: {n}, {} ns each, {} us", ns(ticks) / n, ns(ticks) / 1000));
    }
    for (what, by_time) in [("count", false), ("exit time", true)] {
        let mut shown = [usize::MAX; 32];
        for k in 0..n.min(32) {
            let key = |s: &Slot| if by_time { s.exit } else { s.n };
            let best = (0..SLOTS).filter(|i| t.slots[*i].n != 0 && !shown[..k].contains(i)).max_by_key(|&i| key(&t.slots[i]));
            let Some(i) = best else { break };
            shown[k] = i;
            let s = &t.slots[i];
            line(format_args!("mmio profile by {what}: {:>2} {} {:08x}{} n {} ({}%) handler {} ns exit {} ns total {} us ({}% of exits)",
                              k + 1, if s.kind & 1 != 0 { "W" } else { "R" }, s.addr, if s.kind & 2 != 0 { " short" } else { "" },
                              s.n, s.n * 100 / count.max(1), ns(s.handler) / s.n, ns(s.exit) / s.n, ns(s.exit) / 1000,
                              s.exit * 100 / exit.max(1)));
        }
    }
}

/// An exit kind as the trap counts print it.
struct Kind(usize);
impl core::fmt::Display for Kind {
    fn fmt(&self, f: &mut core::fmt::Formatter) -> core::fmt::Result {
        if self.0 == 64 { write!(f, "IRQ") } else { write!(f, "EC {:#04x}", self.0) }
    }
}

pub(super) struct State { table: Shared }
impl State { pub(super) const fn new() -> Self { Self { table: Shared(UnsafeCell::new(Table { slots: [EMPTY; SLOTS], lost: 0, current: None, span: (0, 0), pre_post: (0, 0, 0), by_ec: [(0, 0); 65], parts: [(0, 0); PARTS] })) } } }
