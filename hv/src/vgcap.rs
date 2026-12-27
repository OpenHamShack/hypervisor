//! TEST ONLY (fw_try --test-vgcap, QEMU RAM tries): every access the guest
//! makes to the 2D/OpenVG engine and to what surrounds it - its clock gate
//! and standby handshake, its GIC lines, the VDC5 it draws for - unfolded
//! and in order, on hv's UART as `vg:` lines, for tools/vgcap.py.
//!
//! Why (12 Dec 2026): OHS is writing its own graphics driver clean-room and
//! needs the register behaviour of a working one: the init order, what one
//! frame puts through the FIFO, how the driver learns an operation is done,
//! and when the display base flips relative to that. regcat (regcat.rs)
//! answers "what is set" and so folds repeats and caps each register at 512
//! runs a step: the FIFO's 20,000 words in a run come out as 500 values and
//! a count, and a status poll as one line. Here order and every word are
//! the point, and the volume allows it - the engine sees ~50,000 stores in
//! four minutes of stock, against ~180,000 trapped accesses a second for
//! the whole SoC - so nothing in the OpenVG window is folded or capped.
//!
//! What is kept, and how much:
//!   * 0xE8100000..0xE8140000 (tessellator, FIFO/interrupt block, the
//!     0xE8120000 state window): every store and every read.
//!   * CPG STBCR10, STBREQ1/2, STBACK1/2: every store and read.
//!   * VDC50 (0xFCFF7400..): every store; reads capped per register per
//!     window (the line ISR reads its status every line interrupt).
//!   * GICD words that carry the watched IDs (OpenVG INT0-3 = 130-133,
//!     VDC5 ch0/ch1 = 75-121): priority, target and config words always;
//!     set/clear-enable and set/clear-pending only when the value touches a
//!     watched bit, capped per window, because the firmware's critical
//!     sections rewrite the enable masks constantly.
//!   * GICC: an IAR read that returns a watched ID (`I`: the IRQ taken) and
//!     the EOIR store that ends it (`E`) - only where the CPU interface
//!     traps (soft-vgic). On QEMU and the Pi the guest acknowledges through
//!     the hardware GICV, which hv never sees, so instead:
//!   * every level change and pulse of a watched line as the device drives
//!     it (`A`, through hv_core::vgic::LEVEL_HOOK), timed at the last
//!     trapped access (a few microseconds' resolution at stock's trap rate);
//!   * with each access, the guest's current-mode LR and CPSR mode, so an
//!     interrupt handler's read is told from a task's poll even when both
//!     go through one register accessor.
//!   * At each tessellator kick (+0x000 = 7) the RAM command list at the
//!     address in +0x070, up to its end word or LIST_WORDS (`L`), for the
//!     first LIST_KICKS kicks of each window.
//!
//! Windows are the same `RS regcat.mark NAME` console lines regcat uses, so
//! one script drives either observer; a mark resets the caps.
//!
//! Lines (ns is hv's guest time, seq the order across all kinds):
//!   vg: W seq ns ipa size value pc lr mode   a store
//!   vg: R seq ns ipa size value pc lr mode   a load
//!   vg: A seq ns id level                    a watched line changed (1 high or a pulse, 0 low)
//!   vg: I seq ns id pc                   GICC IAR returned a watched ID
//!   vg: E seq ns id pc                   GICC EOIR of a watched ID
//!   vg: L seq ns addr index value        command-list word at a kick
//!   vg: M seq ns name                    a mark
//!   vg: Q mark ipa hidden                a capped register's hidden count for the window
//!   vg: X dropped=N                      output ring overflow (should stay 0)
//!
//! Not seen: RAM stores (the framebuffers, the command lists between
//! kicks), DMA transfers, and anything on the Pi's GIC short path - a QEMU
//! tool, like regcat.
use super::*;
use core::sync::atomic::{AtomicU64, Ordering::Relaxed};

const OPENVG: core::ops::Range<u32> = 0xe810_0000..0xe814_0000;
const CPG_SET: [u32; 5] = [0xfcfe_043c, 0xfcfe_0030, 0xfcfe_0034, 0xfcfe_0040, 0xfcfe_0044];
const VDC50: core::ops::Range<u32> = 0xfcff_7400..0xfcff_9400;
const GICD: u32 = rza1::map::GIC_DIST_BASE;
const GICC: u32 = rza1::map::GIC_CPU_BASE;
/// Capped classes: reads of one VDC5 register, and the GIC enable/pending
/// words, per window.
const CAP_VDC_READ: u32 = 4000;
const CAP_GIC_MASK: u32 = 400;
const LIST_WORDS: u32 = 160;
const LIST_KICKS: u32 = 40;

fn watched_id(id: u32) -> bool { (75..=121).contains(&id) || (130..=133).contains(&id) }

/// The watched bits of GICD bitmap word `w` (one bit per ID).
fn id_mask(w: u32) -> u32 {
    let mut m = 0;
    for b in 0..32 { if watched_id(w * 32 + b) { m |= 1 << b; } }
    m
}

#[derive(Clone, Copy, PartialEq)]
#[repr(u8)]
enum Kind { W, R, I, E, L, M, Q, A }

#[derive(Clone, Copy)]
struct Rec { kind: Kind, size: u8, mode: u8, ipa: u32, v: u32, pc: u32, lr: u32, seq: u64, ns: u64 }
const ZREC: Rec = Rec { kind: Kind::W, size: 0, mode: 0, ipa: 0, v: 0, pc: 0, lr: 0, seq: 0, ns: 0 };

const OUT: usize = 393_216; // 40 B each: 15 MiB of .bss, as regcat's ring
static mut LOG: [Rec; OUT] = [ZREC; OUT];
static mut HEAD: usize = 0;
static mut TAIL: usize = 0;
static mut DROPPED: u64 = 0;
static mut SEQ: u64 = 0;
static mut MARK: u32 = 0;
static NS: AtomicU64 = AtomicU64::new(0);
static mut LAST_DRAIN: u64 = 0;
static mut TICKS: u32 = 0;
static mut LIST_ADDR: u32 = 0;
/// The trapping instruction's LR and CPSR mode (`frame`), for the next record.
static mut CPU: (u32, u8) = (0, 0);
static mut KICKS: u32 = 0;
/// Per-window counts of capped registers: (ipa, shown, hidden).
const CAPN: usize = 1024;
static mut CAPS: [(u32, u32, u32); CAPN] = [(0, 0, 0); CAPN];
static mut LINE: ([u8; 48], usize, bool) = ([0; 48], 0, false);
const NAMES_N: usize = 256;
static mut NAMES: [([u8; 40], u8); NAMES_N] = [([0; 40], 0); NAMES_N];
const DRAIN_LINES: usize = 1024;

fn push(kind: Kind, ns: u64, ipa: u32, size: u8, v: u32, pc: u32) {
    unsafe {
        SEQ += 1;
        if TAIL - HEAD >= OUT { DROPPED += 1; return; }
        let (lr, mode) = CPU;
        (*(&raw mut LOG))[TAIL % OUT] = Rec { kind, size, mode, ipa, v, pc, lr, seq: SEQ, ns };
        TAIL += 1;
    }
}

/// Whether a capped register still has room this window (counting it either way).
fn room(ipa: u32, cap: u32) -> bool {
    let caps = unsafe { &mut *(&raw mut CAPS) };
    let mut h = (ipa.wrapping_mul(0x9e37_79b9) >> 22) as usize & (CAPN - 1);
    for _ in 0..CAPN {
        if caps[h].0 == 0 { caps[h].0 = ipa; }
        if caps[h].0 == ipa {
            if caps[h].1 < cap { caps[h].1 += 1; return true; }
            caps[h].2 += 1;
            return false;
        }
        h = (h + 1) & (CAPN - 1);
    }
    false
}

/// GICD: which words are kept, and under what condition.
fn gicd_keep(off: u32, v: u32, write: bool) -> bool {
    match off {
        // ISER, ICER, ISPR, ICPR: the bitmap words holding watched IDs.
        0x100..=0x2ff => {
            let w = (off & 0x7f) / 4;
            let m = id_mask(w);
            m != 0 && (!write || v & m != 0) && room(GICD + off, CAP_GIC_MASK)
        }
        // IPR and IPTR: a byte per ID.
        0x400..=0x5ff | 0x800..=0x9ff => (0..4).any(|k| watched_id((off & 0x3fc) + k)),
        // ICFR: two bits per ID.
        0xc00..=0xc7f => (0..16).any(|k| watched_id((off - 0xc00) / 4 * 16 + k)),
        _ => false,
    }
}

/// From mmio(), before the access is carried out: who is making it.
pub fn frame(lr: u32, cpsr: u32) {
    unsafe { CPU = (lr, (cpsr & 0x1f) as u8); }
}

/// hv_core::vgic::LEVEL_HOOK: a device moved a line.
fn level(irq: u32, high: bool) {
    if watched_id(irq) {
        // A device moves its line inside some access's update; that
        // access's own record, pushed after this, keeps its LR and mode.
        unsafe {
            let cpu = CPU;
            CPU = (0, 0);
            push(Kind::A, NS.load(Relaxed), irq, 0, high as u32, 0);
            CPU = cpu;
        }
    }
}

pub fn write(ns: u64, pc: u32, ipa: u32, size: u8, v: u32) {
    NS.store(ns, Relaxed);
    if OPENVG.contains(&ipa) {
        push(Kind::W, ns, ipa, size, v, pc);
        unsafe {
            if ipa == 0xe810_2070 { LIST_ADDR = v; }
            if ipa == 0xe810_2000 && v == 7 && KICKS < LIST_KICKS {
                KICKS += 1;
                dump_list(ns);
            }
        }
    } else if CPG_SET.contains(&ipa) || VDC50.contains(&ipa) {
        push(Kind::W, ns, ipa, size, v, pc);
    } else if ipa == GICC + 0x10 {
        if watched_id(v & 0x3ff) { push(Kind::E, ns, v & 0x3ff, size, v, pc); }
    } else if (GICD..GICD + 0x1000).contains(&ipa) {
        if gicd_keep(ipa - GICD, v, true) { push(Kind::W, ns, ipa, size, v, pc); }
    } else {
        return;
    }
    tick();
}

pub fn read(ns: u64, pc: u32, ipa: u32, size: u8, v: u32) {
    NS.store(ns, Relaxed);
    if OPENVG.contains(&ipa) || CPG_SET.contains(&ipa) {
        push(Kind::R, ns, ipa, size, v, pc);
    } else if VDC50.contains(&ipa) {
        if room(ipa, CAP_VDC_READ) { push(Kind::R, ns, ipa, size, v, pc); }
    } else if ipa == GICC + 0x0c {
        if watched_id(v & 0x3ff) { push(Kind::I, ns, v & 0x3ff, size, v, pc); }
    } else if (GICD..GICD + 0x1000).contains(&ipa) {
        if gicd_keep(ipa - GICD, v, false) { push(Kind::R, ns, ipa, size, v, pc); }
    } else {
        return;
    }
    tick();
}

/// The command list the tessellator is about to read, as the model reads
/// it (crates/rza1/src/openvg.rs tess_kick): words up to the end word.
fn dump_list(ns: u64) {
    let addr = unsafe { LIST_ADDR };
    let mut mem = guest_ram();
    for i in 0..LIST_WORDS {
        let mut b = [0u8; 4];
        if mem.read(addr + 4 * i, &mut b).is_err() { break; }
        let w = u32::from_le_bytes(b);
        push(Kind::L, ns, addr, 4, w, i);
        if w == 0x1400_0001 { break; }
    }
}

fn tick() {
    unsafe {
        TICKS = TICKS.wrapping_add(1);
        if TICKS & 255 == 0 { poll(); }
    }
}

fn mark(name: &[u8]) {
    let ns = NS.load(Relaxed);
    unsafe {
        MARK += 1;
        let m = MARK;
        let slot = &mut (*(&raw mut NAMES))[m as usize % NAMES_N];
        let n = name.len().min(slot.0.len());
        slot.0[..n].copy_from_slice(&name[..n]);
        slot.1 = n as u8;
        for c in (*(&raw mut CAPS)).iter_mut() {
            if c.0 != 0 && c.2 != 0 { push(Kind::Q, ns, c.0, 0, c.2, m); }
            *c = (0, 0, 0);
        }
        KICKS = 0;
        push(Kind::M, ns, m, 0, 0, 0);
    }
}

/// Console bytes (netlink_ohs): only `RS regcat.mark NAME LF` matters here.
pub fn input(bytes: &[u8]) {
    unsafe {
        let (line, used, on) = &mut *(&raw mut LINE);
        for &b in bytes {
            if b == 0x1e { *on = true; *used = 0; continue; }
            if !*on { continue; }
            if b == b'\n' || b == b'\r' {
                *on = false;
                const P: &[u8] = b"regcat.mark ";
                if *used > P.len() && &line[..P.len()] == P {
                    let mut name = [0u8; 48];
                    let k = *used - P.len();
                    name[..k].copy_from_slice(&line[P.len()..*used]);
                    mark(&name[..k]);
                }
            } else if *used < line.len() { line[*used] = b; *used += 1; }
        }
    }
}

/// At most DRAIN_LINES lines per 50 ms of host time (regcat's pacing).
pub fn poll() {
    let t = now();
    unsafe {
        if t.wrapping_sub(LAST_DRAIN) < arch::cntfrq_el0() / 20 { return; }
        LAST_DRAIN = t;
        for _ in 0..DRAIN_LINES {
            if HEAD == TAIL {
                if DROPPED != 0 { let d = DROPPED; println!("vg: X dropped={d}"); DROPPED = 0; }
                return;
            }
            let r = (*(&raw mut LOG))[HEAD % OUT];
            HEAD += 1;
            print(&r);
        }
    }
}

fn print(r: &Rec) {
    match r.kind {
        Kind::W | Kind::R => println!("vg: {} {} {} {:08x} {} {:08x} {:08x} {:08x} {:02x}",
            if r.kind == Kind::W { 'W' } else { 'R' }, r.seq, r.ns, r.ipa, r.size, r.v, r.pc, r.lr, r.mode),
        Kind::A => println!("vg: A {} {} {} {}", r.seq, r.ns, r.ipa, r.v),
        Kind::I | Kind::E => println!("vg: {} {} {} {} {:08x}",
            if r.kind == Kind::I { 'I' } else { 'E' }, r.seq, r.ns, r.ipa, r.pc),
        Kind::L => println!("vg: L {} {} {:08x} {} {:08x}", r.seq, r.ns, r.ipa, r.pc, r.v),
        Kind::Q => println!("vg: Q {} {:08x} {}", r.pc, r.ipa, r.v),
        Kind::M => {
            let (b, n) = unsafe { &(*(&raw const NAMES))[r.ipa as usize % NAMES_N] };
            let name = &b[..*n as usize];
            let ok = !name.is_empty() && name.iter().all(|c| c.is_ascii_graphic());
            println!("vg: M {} {} {}", r.seq, r.ns, if ok { core::str::from_utf8(name).unwrap_or("?") } else { "?" });
        }
    }
}

pub fn install() {
    // SAFETY: start-up, before any device drives a line.
    unsafe { hv_core::vgic::LEVEL_HOOK = Some(level); }
    println!("vg: armed out={OUT} vdc_read_cap={CAP_VDC_READ} gic_mask_cap={CAP_GIC_MASK} list={LIST_KICKS}x{LIST_WORDS}");
}
