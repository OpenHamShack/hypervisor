//! TEST ONLY (fw_try --test-ramwatch): every write to a few small ranges of
//! guest RAM, by whom, from power-on to the end of the run, as `rw:` lines.
//!
//! Why (12 Dec 2026): OHS's j1dsnap image took a data abort on silicon at
//! PC 0x4 in its first scheduler turn after the f9a loader handed over to
//! it. The word at 0x2006be74, a function pointer in j1dsnap's EXEC tail,
//! held 4 just before. Nothing in j1dsnap's own source writes 4 there, and
//! the boot chain that precedes it (stock E1.50, the OHS hook, f9a's card
//! loader and its trampoline copy) has many writers that could. Rather than
//! guess which, this watches the bytes.
//!
//! What is watched: ICOM_HV_RAMWATCH (fw_try passes it through), up to four
//! inclusive hex ranges "a-b,c-d", 1 KiB in all; by default j1dsnap's EXEC
//! tail 0x2006be40-0x2006bebf and its SVC stack top 0x200ddd00-0x200ddde7.
//!
//! Three writers, three ways of seeing them:
//! - The guest CPU: the A72's own watchpoints (store only, EL1 and EL0),
//!   which MDCR_EL2.TDE already routes here for the probes. A range is
//!   covered by naturally aligned power-of-two blocks (DBGWCR.MASK), split
//!   where four watchpoints allow it, otherwise one covering block whose
//!   extra bytes are filtered out. A watchpoint fires before the store, so
//!   on a hit the watchpoints are turned off and the guest is single-stepped
//!   one instruction (IRQs held, as debug.rs's persistent watches do); the
//!   step exception compares the ranges with their shadow copy and logs
//!   every word that changed - an STM covers several - with the old and new
//!   value, so no store decode is needed and what is logged is what landed.
//! - hv's device models (DMAC, E-DMAC, 2D engine...): they write through
//!   `GuestRam`, which under hv-core's write-watch feature reports each
//!   write with its caller's return address (symbolise against hv's ELF)
//!   and the DMAC channel when the DMAC is the writer.
//! - Anything else (hv's own loaders writing RAM by pointer, a CPU store
//!   through an alias the watchpoints' VA does not cover): the shadow is
//!   compared with RAM at every netlink pass and before every CPU hit, and
//!   a difference no writer claimed is logged as unattributed.
//!
//! Addresses are watched by VA and read back by IPA, assuming the guest
//! maps these ranges flat (E1.50, the hook and f9a's loader do; the loader's
//! trampoline runs with the MMU off). An alias would show up as `U` lines.
//!
//! Lines are queued (4096) and drained a couple of dozen per 50 ms from
//! netlink's service pass, as f9aleave does, so the UART never stalls the
//! guest. A writer seen more than CAP times streams no more lines (the
//! first range, the one the question is about, gets a larger cap) but is
//! counted, and `S` lines every 10 s give every writer's running count.
//!   rw: A ...                                   armed: ranges, watchpoints
//!   rw: C n t_us pc cpsr insn far word old new  a CPU store (one per word changed; `=` if none did)
//!   rw: D n t_us lr tag word old new            a model's write (tag 1cc = DMAC ch cc)
//!   rw: U n t_us pc word old new                a change nobody claimed (pc~ = the last CPU hit's)
//!   rw: S kind who word count first_us last_us last_value
//!   rw: dropped n / rw: livelock ...
use super::*;

const DEFAULT: &str = "0x2006be40-0x2006bebf,0x200ddd00-0x200ddde7";
const SPEC: &str = match option_env!("ICOM_HV_RAMWATCH") { Some(s) => s, None => DEFAULT };
const MAX_RANGES: usize = 4;
const SHADOW: usize = 1024;
/// Lines per writer and word before a writer is only counted.
const CAP: u32 = cap_or(option_env!("ICOM_HV_RAMWATCH_CAP"), 16);
const CAP_FIRST: u32 = if CAP > 256 { CAP } else { 256 };

/// ICOM_HV_RAMWATCH_CAP (fw_try --ramwatch-cap N): a larger per-writer cap for a run that
/// watches a buffer one memcpy refills many times, e.g. the DV-DSP MOSI buffer during a
/// D-STAR over (16 Dec 2026), where 16 lines per word would lose every frame after the
/// first few. Decimal; anything unparsable keeps the default.
const fn cap_or(v: Option<&str>, default: u32) -> u32 {
    let Some(s) = v else { return default };
    let b = s.as_bytes();
    if b.is_empty() || b.len() > 6 { return default; }
    let mut n = 0u32;
    let mut i = 0;
    while i < b.len() {
        if b[i] < b'0' || b[i] > b'9' { return default; }
        n = n * 10 + (b[i] - b'0') as u32;
        i += 1;
    }
    if n == 0 { default } else { n }
}
const SPSR_SS: u64 = 1 << 21;
const MDSCR_SS: u64 = 1;

#[derive(Clone, Copy)]
struct Range { start: u32, end: u32, off: usize }
#[derive(Clone, Copy)]
struct Wp { base: u32, size: u32 }

#[derive(Clone, Copy)]
struct Line { kind: u8, n: u32, t: u64, who: u64, cpsr: u32, insn: u32, far: u32, word: u32, old: u32, new: u32 }
const Z: Line = Line { kind: 0, n: 0, t: 0, who: 0, cpsr: 0, insn: 0, far: 0, word: 0, old: 0, new: 0 };
#[derive(Clone, Copy)]
struct Key { kind: u8, who: u64, word: u32, count: u32, first: u64, last: u64, value: u32, printed: u32 }
const KZ: Key = Key { kind: 0, who: 0, word: 0, count: 0, first: 0, last: 0, value: 0, printed: 0 };
const KEYS: usize = 512;
const OUT: usize = 4096;

struct St {
    ranges: [Range; MAX_RANGES],
    nr: usize,
    wps: [Wp; 4],
    nw: usize,
    shadow: [u8; SHADOW],
    len: usize,
    step: Option<(u32, u32, u32, u32)>, // pc, cpsr, insn, far
    last_pc: u32,
    same_pc: u32,
    dead: bool,
    t0: u64,
    seq: u32,
    log: [Line; OUT],
    head: usize,
    tail: usize,
    dropped: u32,
    keys: [Key; KEYS],
    nk: usize,
    keys_full: u32,
    last_drain: u64,
    last_summary: u64,
    dirty: bool,
}
static mut S: St = St {
    ranges: [Range { start: 0, end: 0, off: 0 }; MAX_RANGES], nr: 0,
    wps: [Wp { base: 0, size: 0 }; 4], nw: 0,
    shadow: [0; SHADOW], len: 0, step: None, last_pc: 0, same_pc: 0, dead: false,
    t0: 0, seq: 0, log: [Z; OUT], head: 0, tail: 0, dropped: 0,
    keys: [KZ; KEYS], nk: 0, keys_full: 0, last_drain: 0, last_summary: 0, dirty: false,
};
fn st() -> &'static mut St { unsafe { &mut *(&raw mut S) } }

fn hex(s: &str) -> Option<u32> {
    let s = s.trim();
    let s = s.strip_prefix("0x").or(s.strip_prefix("0X")).unwrap_or(s);
    u32::from_str_radix(s, 16).ok()
}

/// Naturally aligned power-of-two blocks (8 bytes up) exactly covering
/// [s, e) rounded to doublewords.
fn split(s: u32, e: u32, out: &mut [Wp; 8]) -> usize {
    let (mut a, e) = (s & !7, (e + 7) & !7);
    let mut n = 0;
    while a < e && n < out.len() {
        let mut size = 8u32;
        while a.is_multiple_of(size * 2) && a as u64 + size as u64 * 2 <= e as u64 { size *= 2; }
        out[n] = Wp { base: a, size };
        n += 1;
        a += size;
    }
    if a < e { usize::MAX } else { n }
}
/// The smallest naturally aligned power-of-two block holding [s, e).
fn cover(s: u32, e: u32) -> Wp {
    let mut size = 8u32;
    loop {
        let base = s & !(size - 1);
        if base as u64 + size as u64 >= e as u64 { return Wp { base, size }; }
        size *= 2;
    }
}

fn plan(s: &mut St) {
    let mut parts = [[Wp { base: 0, size: 0 }; 8]; MAX_RANGES];
    let mut count = [0usize; MAX_RANGES];
    for i in 0..s.nr {
        let n = split(s.ranges[i].start, s.ranges[i].end, &mut parts[i]);
        if n == usize::MAX { parts[i][0] = cover(s.ranges[i].start, s.ranges[i].end); count[i] = 1; } else { count[i] = n; }
    }
    // Merge the most-split range into one covering block until four do.
    while count[..s.nr].iter().sum::<usize>() > 4 {
        let i = (0..s.nr).max_by_key(|&i| count[i]).unwrap();
        parts[i][0] = cover(s.ranges[i].start, s.ranges[i].end);
        count[i] = 1;
    }
    s.nw = 0;
    for i in 0..s.nr {
        for w in &parts[i][..count[i]] { s.wps[s.nw] = *w; s.nw += 1; }
    }
}

fn arm_wps(s: &St) {
    for (i, w) in s.wps[..s.nw].iter().enumerate() {
        let (bas, mask) = if w.size == 8 { (0xffu64, 0u64) } else { (0xff, w.size.trailing_zeros() as u64) };
        // LSC 0b10 store, PAC 0b11 EL1 and EL0, enabled.
        arch::set_watchpoint(i, w.base as u64, (mask << 24) | (bas << 5) | (2 << 3) | (3 << 1) | 1);
    }
    arch::isb();
}
fn disarm_wps(s: &St) {
    for i in 0..s.nw { arch::set_watchpoint(i, 0, 0); }
    arch::isb();
}

fn read_ranges(buf: &mut [u8; SHADOW]) {
    let s = st();
    for r in &s.ranges[..s.nr] {
        let n = (r.end - r.start) as usize;
        if guest_ram().read(r.start, &mut buf[r.off..r.off + n]).is_err() {
            buf[r.off..r.off + n].fill(0);
        }
    }
}

/// From hv_main once MDE is on, on the guest's core.
pub fn arm() {
    let s = st();
    let mut off = 0;
    for part in SPEC.split(',') {
        let Some((a, b)) = part.split_once('-') else { continue };
        let (Some(a), Some(b)) = (hex(a), hex(b)) else { continue };
        let (a, e) = (a & !3, (b | 3).wrapping_add(1));
        if e <= a || s.nr == MAX_RANGES || off + (e - a) as usize > SHADOW { println!("rw: range {part} skipped"); continue; }
        s.ranges[s.nr] = Range { start: a, end: e, off };
        off += (e - a) as usize;
        s.nr += 1;
    }
    s.len = off;
    let wrps = (((arch::id_aa64dfr0_el1() >> 20) & 15) + 1) as usize;
    plan(s);
    if s.nw > wrps { s.nw = wrps; println!("rw: only {wrps} watchpoints; some ranges uncovered by CPU watch"); }
    let mut buf = [0u8; SHADOW];
    read_ranges(&mut buf);
    s.shadow = buf;
    s.t0 = now();
    s.last_summary = s.t0;
    hv_core::mmio::bus_watch::set_hook(dma_hook);
    for r in &s.ranges[..s.nr] { println!("rw: A range {:08x}-{:08x}", r.start, r.end - 1); }
    for (i, w) in s.wps[..s.nw].iter().enumerate() { println!("rw: A wp{i} {:08x}/{}", w.base, w.size); }
    arm_wps(s);
}

fn t_us(t: u64) -> u64 { (t.wrapping_sub(st().t0)) * 1_000_000 / arch::cntfrq_el0() }

/// The first range is the one asked about: a bigger cap there.
fn in_first(word: u32) -> bool {
    let r = st().ranges[0];
    (r.start..r.end).contains(&word)
}

fn record(l: Line) {
    let s = st();
    s.dirty = true;
    let k = match s.keys[..s.nk].iter().position(|k| k.kind == l.kind && k.who == l.who && k.word == l.word) {
        Some(i) => i,
        None if s.nk < KEYS => {
            s.keys[s.nk] = Key { kind: l.kind, who: l.who, word: l.word, first: l.t, ..KZ };
            s.nk += 1;
            s.nk - 1
        }
        None => { s.keys_full += 1; usize::MAX }
    };
    let print = if k == usize::MAX { true } else {
        let key = &mut s.keys[k];
        key.count += 1;
        key.last = l.t;
        key.value = l.new;
        let cap = if in_first(l.word) { CAP_FIRST } else { CAP };
        if key.printed < cap { key.printed += 1; true } else { false }
    };
    if !print { return; }
    if s.head.wrapping_sub(s.tail) >= OUT { s.dropped += 1; return; }
    s.seq += 1;
    s.log[s.head % OUT] = Line { n: s.seq, ..l };
    s.head += 1;
}

/// Every word of [a, e) in the ranges whose RAM differs from the shadow:
/// logged as `kind` and the shadow brought up to date.
fn diff(kind: u8, t: u64, who: u64, cpsr: u32, insn: u32, far: u32, cur: &[u8; SHADOW], a: u32, e: u32) -> bool {
    let s = st();
    let mut any = false;
    for ri in 0..s.nr {
        let r = s.ranges[ri];
        let (lo, hi) = (a.max(r.start) & !3, e.min(r.end));
        let mut w = lo;
        while w < hi {
            let o = r.off + (w - r.start) as usize;
            let old = u32::from_le_bytes(s.shadow[o..o + 4].try_into().unwrap());
            let new = u32::from_le_bytes(cur[o..o + 4].try_into().unwrap());
            if old != new {
                s.shadow[o..o + 4].copy_from_slice(&cur[o..o + 4]);
                record(Line { kind, n: 0, t, who, cpsr, insn, far, word: w, old, new });
                any = true;
            }
            w += 4;
        }
    }
    any
}
fn diff_all(kind: u8, t: u64, who: u64, cpsr: u32, insn: u32, far: u32, cur: &[u8; SHADOW]) -> bool {
    diff(kind, t, who, cpsr, insn, far, cur, 0, u32::MAX)
}

fn dma_hook(addr: u32, len: usize, caller: usize, tag: u32) {
    let s = st();
    let e = addr.saturating_add(len as u32);
    if !s.ranges[..s.nr].iter().any(|r| addr < r.end && e > r.start) { return; }
    let t = now();
    let mut cur = [0u8; SHADOW];
    read_ranges(&mut cur);
    // Anything outside this write that changed since the shadow was last
    // right is somebody else's.
    let mut before = s.shadow;
    for r in &s.ranges[..s.nr] {
        let (lo, hi) = (addr.max(r.start) & !3, e.min(r.end));
        if lo < hi {
            let (o, n) = (r.off + (lo - r.start) as usize, ((hi - lo + 3) & !3) as usize);
            before[o..o + n].copy_from_slice(&cur[o..o + n]);
        }
    }
    diff_all(b'U', t, s.last_pc as u64, 0, 0, 0, &before);
    if !diff(b'D', t, caller as u64, tag, 0, addr, &cur, addr, e) {
        // The same bytes written again: still a writer worth knowing.
        if let Some((w, o)) = first_word(addr, e) {
            let v = u32::from_le_bytes(cur[o..o + 4].try_into().unwrap());
            record(Line { kind: b'D', n: 0, t, who: caller as u64, cpsr: tag, insn: 0, far: addr, word: w, old: v, new: v });
        }
    }
}

/// The first watched word in [a, e) and its shadow offset.
fn first_word(a: u32, e: u32) -> Option<(u32, usize)> {
    let s = st();
    s.ranges[..s.nr].iter().filter(|r| a < r.end && e > r.start).map(|r| {
        let w = a.max(r.start) & !3;
        (w, r.off + (w - r.start) as usize)
    }).min_by_key(|x| x.0)
}

fn insn_at(pc: u32) -> u32 {
    let mut b = [0u8; 4];
    if guest_ram().read(pc & !1, &mut b).is_err() { return 0; }
    u32::from_le_bytes(b)
}

/// STREX/STREXB/STREXH/STREXD, ARM or Thumb (the first halfword of a
/// Thumb pair is the low half of the little-endian word).
fn strex(insn: u32, thumb: bool) -> bool {
    if thumb { matches!(insn & 0xfff0, 0xe840 | 0xe8c0) } else { insn & 0x0f90_0ff0 == 0x0180_0f90 }
}

fn hold_irqs(vm: &mut Vm) {
    vm.hcr &= !hcr::VI;
    arch::set_hcr_el2(vm.hcr);
    #[cfg(all(feature = "pi400", not(feature = "soft-vgic")))]
    {
        let p = (crate::host::gic::GICH + crate::host::gic::gich::HCR) as *const u32;
        let value = unsafe { p.read_volatile() };
        crate::host::gic::Gich::set_hcr(value & !1);
        arch::isb();
    }
}
fn release_irqs(vm: &mut Vm) {
    #[cfg(all(feature = "pi400", not(feature = "soft-vgic")))]
    {
        let p = (crate::host::gic::GICH + crate::host::gic::gich::HCR) as *const u32;
        let value = unsafe { p.read_volatile() };
        crate::host::gic::Gich::set_hcr(value | 1);
        arch::isb();
    }
    sync_vi(vm);
}

/// From guest_sync, first: a watchpoint hit or the step that follows one.
pub fn exception(vm: &mut Vm, f: &mut Frame, syndrome: u64) -> bool {
    let s = st();
    let ec = esr::class(syndrome);
    if ec == esr::ec::STEP_LOW {
        let Some((pc, cpsr, insn, far)) = s.step.take() else { return false };
        let t = now();
        let mut cur = [0u8; SHADOW];
        read_ranges(&mut cur);
        if !diff_all(b'C', t, pc as u64, cpsr, insn, far, &cur) {
            if let Some((w, o)) = first_word(far, far.saturating_add(1)) {
                let v = u32::from_le_bytes(cur[o..o + 4].try_into().unwrap());
                record(Line { kind: b'C', n: 0, t, who: pc as u64, cpsr, insn, far, word: w, old: v, new: v });
            }
        }
        f.spsr &= !SPSR_SS;
        arch::set_mdscr_el1(arch::mdscr_el1() & !MDSCR_SS);
        release_irqs(vm);
        if !s.dead { arm_wps(s); } else { arch::isb(); }
        return true;
    }
    if ec != esr::ec::WATCH_LOW { return false; }
    let far = arch::far_el2() as u32;
    if !s.wps[..s.nw].iter().any(|w| far.wrapping_sub(w.base) < w.size) { return false; }
    let pc = f.pc();
    let t = now();
    let insn = insn_at(pc);
    // Whatever changed before this store was not this store.
    let mut cur = [0u8; SHADOW];
    read_ranges(&mut cur);
    diff_all(b'U', t, s.last_pc as u64, 0, 0, 0, &cur);
    // A STREX on a watched word could fail for ever under stepping (an
    // exception return may clear the exclusive monitor): give up the CPU
    // watch rather than hang the guest. Other repeats (a loop's push) are
    // legitimate however many there are.
    if pc == s.last_pc && strex(insn, f.spsr & vcpu::SPSR_T != 0) { s.same_pc += 1; } else { s.same_pc = 0; }
    s.last_pc = pc;
    if s.same_pc > 1000 && !s.dead {
        s.dead = true;
        println!("rw: livelock STREX pc={pc:08x} far={far:08x}: CPU watch off");
    }
    disarm_wps(s);
    s.step = Some((pc, f.spsr as u32, insn, far));
    f.spsr |= SPSR_SS;
    hold_irqs(vm);
    arch::set_mdscr_el1(arch::mdscr_el1() | MDSCR_SS);
    arch::isb();
    true
}

/// From netlink's service pass: catch unclaimed changes, drain lines.
pub fn poll() {
    let s = st();
    if s.nr == 0 { return; }
    let t = now();
    let freq = arch::cntfrq_el0();
    if t.wrapping_sub(s.last_drain) < freq / 20 { return; }
    s.last_drain = t;
    if s.step.is_none() {
        let mut cur = [0u8; SHADOW];
        read_ranges(&mut cur);
        diff_all(b'U', t, s.last_pc as u64, 0, 0, 0, &cur);
    }
    #[cfg(feature = "qemu-sd")] const LINES: usize = 128;
    #[cfg(not(feature = "qemu-sd"))] const LINES: usize = 24;
    for _ in 0..LINES {
        if s.tail == s.head { break; }
        let l = s.log[s.tail % OUT];
        s.tail += 1;
        match l.kind {
            b'C' => println!("rw: C {} {} pc={:08x} cpsr={:08x} insn={:08x} far={:08x} w={:08x} {:08x}{}{:08x}",
                             l.n, t_us(l.t), l.who as u32, l.cpsr, l.insn, l.far, l.word, l.old,
                             if l.old == l.new { "=" } else { ">" }, l.new),
            b'D' => println!("rw: D {} {} lr={:x} tag={:x} at={:08x} w={:08x} {:08x}{}{:08x}",
                             l.n, t_us(l.t), l.who, l.cpsr, l.far, l.word, l.old,
                             if l.old == l.new { "=" } else { ">" }, l.new),
            _ => println!("rw: U {} {} pc~{:08x} w={:08x} {:08x}>{:08x}", l.n, t_us(l.t), l.who as u32, l.word, l.old, l.new),
        }
    }
    if s.tail == s.head && s.dropped != 0 { let d = s.dropped; println!("rw: dropped {d}"); s.dropped = 0; }
    // Every writer's running count, every 10 s while anything changes.
    if s.dirty && s.tail == s.head && t.wrapping_sub(s.last_summary) >= 10 * freq {
        s.dirty = false;
        s.last_summary = t;
        println!("rw: S begin writers={} untracked={}", s.nk, s.keys_full);
        for k in &s.keys[..s.nk] {
            println!("rw: S {} {:x} {:08x} {} {} {} {:08x}", k.kind as char, k.who, k.word, k.count,
                     t_us(k.first), t_us(k.last), k.value);
        }
        println!("rw: S end");
    }
}
