//! TEST ONLY (fw_try --test-regcat, RAM tries): a register catalogue of
//! whatever the guest firmware does to the SoC and the board - every CPU
//! store that leaves RAM (on-chip peripherals, CS0..CS5 board devices: the
//! CPLD on CS2, the FPGA on CS1), from reset, plus the first read of each
//! register - on hv's UART as `rc:` lines, for tools/regcat.py.
//!
//! Why (11 Dec 2026): the aim is one table of everything stock E1.50 sets,
//! from reset to idle receive and then per mode, band, DATA, dual-watch and
//! DV change. The existing observers each answer a narrower question:
//! txcheck watches the TX words and dedups by value, periph_window only opens
//! around key-up, dsplink_trace only the DSP link. None sees every register
//! for the whole run.
//!
//! Volume decides the shape. A stock QEMU run traps ~180,000 accesses a
//! second (GPIO bit-banging the EEPROM at boot, the GIC enable masks around
//! every critical section, CS1/CS2 status traffic), so one text line per
//! store would be ~0.5 GB of UART per run and every line costs EL2
//! instructions the -icount clock charges to the guest. So:
//!   * Stores fold into per-register runs: consecutive stores to one address
//!     with the same size, value and PC are one `W` record with a count and
//!     first/last time. A different value or PC closes the run. Interleaving
//!     with other registers does not, so a "clear mask, set mask" pair on two
//!     GIC registers is two runs, not millions of lines. Nothing is dropped
//!     by value: a register written A,B,A is three runs.
//!   * Each register may emit BUDGET runs per step window (reset to the
//!     first mark, then mark to mark). Past that it is counted only, and one
//!     `Q` line at the window's end gives how many runs and stores were not
//!     listed and the last value - a streaming data register (SCIF TDR, an
//!     FPGA meter word) would otherwise fill the buffer with values the
//!     catalogue only needs as a rate.
//!   * At each mark every register's current (last written) value is printed
//!     as `S` lines, so a step's before/after is exact whatever the budget
//!     hid.
//!   * Reads: only the first read of each address, as an `R` line. Reads are
//!     two thirds of the traffic (timer and status polls) and the catalogue
//!     asks only what the register held when Icom first looked.
//!
//! Lines (ns is hv's guest time; seq orders stores exactly - the store
//! ordinal of a run's first store):
//!   rc: W seq first_ns last_ns ipa size value pc n
//!   rc: R ns ipa size value pc
//!   rc: Q mark ipa runs stores last_value
//!   rc: M mark ns name                    a step: `regcat.mark NAME` behind RS on the console
//!   rc: S mark ipa size value writes      every register's value as the mark is taken
//!   rc: C ns hex                          a CI-V frame that reached SCIF0 from the console
//!   rc: X dropped=N untracked=N           output or table overflow (should stay 0)
//!
//! Not seen, by construction: RAM (internal 10 MiB, CS3 SDRAM) - not
//! trapped; DMA transfers (not CPU accesses; their programming is). On QEMU
//! guest-ohs builds both short paths (fast_access, fast_gic) are off, so
//! every trapped access, GIC included, reaches bus_read/bus_write here. On
//! the Pi the GIC and EEPROM-GPIO short paths bypass this observer; the
//! catalogue is a QEMU tool.
use super::*;
use core::sync::atomic::{AtomicU64, Ordering::Relaxed};

const fn num_env(v: Option<&str>, default: u32) -> u32 {
    let Some(s) = v else { return default };
    let b = s.as_bytes();
    let mut i = 0; let mut n = 0u32;
    while i < b.len() { n = n * 10 + (b[i] - b'0') as u32; i += 1; }
    n
}
const BUDGET: u32 = num_env(option_env!("ICOM_HV_REGCAT_BUDGET"), 512);
// TEST ONLY (ICOM_HV_REGCAT_EVERY=1, build-time like BUDGET): emit one `W`
// line per store, in seq order, with no run folding and no per-register
// BUDGET cap. A store that rewrites an unchanged value (a PWRS pin
// re-asserted, a P1 bit held across a poll) folds into a run by default
// and shows only as that run's count, which hides it from a straight
// coldboot_ref.py per-store diff. Off (the default) this const-folds away
// and the folded trace is byte-identical to before. Only the output volume
// changes, never what is observed; the OUT ring's `DROPPED`/`X` guard still
// bounds a runaway.
const EVERY: bool = num_env(option_env!("ICOM_HV_REGCAT_EVERY"), 0) != 0;

#[derive(Clone, Copy, PartialEq)]
#[repr(u8)]
enum Kind { W, R, Q, M, S, C }

/// One output record; `seq`/`n`/`last` mean what the kind's line says.
#[derive(Clone, Copy)]
struct Rec { kind: Kind, size: u8, ipa: u32, v: u32, pc: u32, n: u32, seq: u64, first: u64, last: u64 }
const ZREC: Rec = Rec { kind: Kind::W, size: 0, ipa: 0, v: 0, pc: 0, n: 0, seq: 0, first: 0, last: 0 };

/// One register (by address). `run_*` is the open run of identical stores.
#[derive(Clone, Copy)]
struct Reg {
    ipa: u32, used: bool, read: bool, size: u8,
    last: u32, writes: u64,
    run_v: u32, run_pc: u32, run_n: u32, run_size: u8, run_seq: u64, run_first: u64, run_last: u64,
    emitted: u32, hidden_runs: u32, hidden_stores: u32,
}
const ZREG: Reg = Reg { ipa: 0, used: false, read: false, size: 0, last: 0, writes: 0,
    run_v: 0, run_pc: 0, run_n: 0, run_size: 0, run_seq: 0, run_first: 0, run_last: 0,
    emitted: 0, hidden_runs: 0, hidden_stores: 0 };

const HN: usize = 16384;
static mut REGS: [Reg; HN] = [ZREG; HN];
const OUT: usize = 393_216; // 40 B each: 15 MiB of .bss, well inside the space below the stack
static mut LOG: [Rec; OUT] = [ZREC; OUT];
static mut HEAD: usize = 0; // next to print
static mut TAIL: usize = 0; // next free (ring; TAIL - HEAD records pending)
static mut DROPPED: u64 = 0;
static mut UNTRACKED: u64 = 0;
static mut SEQ: u64 = 0;
static mut MARK: u32 = 0;
static NS: AtomicU64 = AtomicU64::new(0);
static mut LAST_DRAIN: u64 = 0;
static mut TICKS: u32 = 0;
/// Console bytes of a `RS regcat.mark NAME LF` line, and of a CI-V frame.
static mut LINE: ([u8; 48], usize, bool) = ([0; 48], 0, false);
static mut CIV: ([u8; 32], usize) = ([0; 32], 0);
/// Step names by mark number (a runner uses a few dozen).
const NAMES_N: usize = 1024;
static mut NAMES: [([u8; 40], u8); NAMES_N] = [([0; 40], 0); NAMES_N];

/// Lines per 50 ms drain. QEMU's evidence ring is 1 MiB and fw_qemu samples
/// it at once when a quarter full; 1024 lines of ~60 B every 50 ms is about
/// 1.2 MB/s, which a 0.1 s sample keeps well inside the ring.
const DRAIN_LINES: usize = 1024;

fn excluded(ipa: u32) -> bool {
    // Guest RAM never traps; this keeps a debugging guard page (txcheck's)
    // or any future RAM trap out of a register table.
    (0x0c00_0000..0x0c80_0000).contains(&ipa) || (0x2000_0000..0x20a0_0000).contains(&ipa)
}

fn push(r: Rec) {
    unsafe {
        if TAIL - HEAD >= OUT { DROPPED += 1; return; }
        (*(&raw mut LOG))[TAIL % OUT] = r;
        TAIL += 1;
    }
}

fn find(ipa: u32) -> Option<&'static mut Reg> {
    let regs = unsafe { &mut *(&raw mut REGS) };
    let mut h = (ipa.wrapping_mul(0x9e37_79b9) >> 18) as usize & (HN - 1);
    for _ in 0..64 {
        if !regs[h].used { regs[h].used = true; regs[h].ipa = ipa; return Some(&mut regs[h]); }
        if regs[h].ipa == ipa { return Some(&mut regs[h]); }
        h = (h + 1) & (HN - 1);
    }
    None
}

fn close_run(r: &mut Reg) {
    if r.run_n == 0 { return; }
    if r.emitted < BUDGET {
        r.emitted += 1;
        push(Rec { kind: Kind::W, size: r.run_size, ipa: r.ipa, v: r.run_v, pc: r.run_pc, n: r.run_n,
                   seq: r.run_seq, first: r.run_first, last: r.run_last });
    } else {
        r.hidden_runs += 1;
        r.hidden_stores = r.hidden_stores.saturating_add(r.run_n);
    }
    r.run_n = 0;
}

pub fn write(ns: u64, pc: u32, ipa: u32, size: u8, v: u32) {
    if excluded(ipa) { return; }
    NS.store(ns, Relaxed);
    let seq = unsafe { SEQ += 1; SEQ };
    let Some(r) = find(ipa) else { unsafe { UNTRACKED += 1 }; return };
    r.writes += 1;
    r.last = v;
    r.size = size;
    if EVERY {
        // Every store its own line, no folding and no budget cap, so an
        // unchanged-value rewrite is as visible as a changing one.
        push(Rec { kind: Kind::W, size, ipa, v, pc, n: 1, seq, first: ns, last: ns });
    } else if r.run_n != 0 && r.run_v == v && r.run_pc == pc && r.run_size == size {
        r.run_n += 1;
        r.run_last = ns;
    } else {
        close_run(r);
        r.run_v = v; r.run_pc = pc; r.run_size = size; r.run_n = 1;
        r.run_seq = seq; r.run_first = ns; r.run_last = ns;
    }
    tick();
}

pub fn read(ns: u64, pc: u32, ipa: u32, size: u8, v: u32) {
    if excluded(ipa) { return; }
    NS.store(ns, Relaxed);
    if let Some(r) = find(ipa) {
        if !r.read {
            r.read = true;
            push(Rec { kind: Kind::R, size, ipa, v, pc, first: ns, ..ZREC });
        }
    } else { unsafe { UNTRACKED += 1 } }
    tick();
}

fn tick() {
    unsafe {
        TICKS = TICKS.wrapping_add(1);
        if TICKS & 255 == 0 { poll(); }
    }
}

/// Closes every open run, reports what each register's budget hid in the
/// window just ended, and snapshots every register, under mark number MARK.
fn mark(name: &[u8]) {
    let ns = NS.load(Relaxed);
    unsafe {
        MARK += 1;
        let m = MARK;
        let slot = &mut (*(&raw mut NAMES))[m as usize % NAMES_N];
        let n = name.len().min(slot.0.len());
        slot.0[..n].copy_from_slice(&name[..n]);
        slot.1 = n as u8;
        push(Rec { kind: Kind::M, ipa: m, first: ns, ..ZREC });
        let regs = &mut *(&raw mut REGS);
        for r in regs.iter_mut().filter(|r| r.used) {
            close_run(r);
            if r.hidden_runs != 0 {
                push(Rec { kind: Kind::Q, ipa: r.ipa, v: r.last, n: r.hidden_stores, seq: r.hidden_runs as u64, pc: m, ..ZREC });
            }
            r.emitted = 0; r.hidden_runs = 0; r.hidden_stores = 0;
            if r.writes != 0 {
                push(Rec { kind: Kind::S, size: r.size, ipa: r.ipa, v: r.last, seq: r.writes, pc: m, ..ZREC });
            }
        }
    }
}

/// Console bytes as they reach SCIF0's model (netlink_ohs), whole chunks.
pub fn input(bytes: &[u8]) {
    unsafe {
        let (line, used, on) = &mut *(&raw mut LINE);
        let (civ, cn) = &mut *(&raw mut CIV);
        for &b in bytes {
            // RS-prefixed host lines never reach the guest (ConsoleControl).
            if b == 0x1e { *on = true; *used = 0; continue; }
            if *on {
                if b == b'\n' || b == b'\r' {
                    *on = false;
                    const P: &[u8] = b"regcat.mark ";
                    if *used > P.len() && &line[..P.len()] == P {
                        let name = &line[P.len()..*used];
                        let name: &[u8] = &*(name as *const [u8]);
                        mark(name);
                    }
                } else if *used < line.len() { line[*used] = b; *used += 1; }
                continue;
            }
            if b == 0xfe && *cn == 0 || *cn > 0 {
                if *cn < civ.len() { civ[*cn] = b; *cn += 1; }
                if b == 0xfd {
                    // Up to 16 bytes as two u64s; enough for every runner command.
                    let mut f = [0u8; 16];
                    let k = (*cn).min(16);
                    f[..k].copy_from_slice(&civ[..k]);
                    push(Rec { kind: Kind::C, size: k as u8, first: NS.load(Relaxed),
                               seq: u64::from_le_bytes(f[..8].try_into().unwrap()),
                               last: u64::from_le_bytes(f[8..].try_into().unwrap()), ..ZREC });
                    *cn = 0;
                }
            }
        }
    }
}

/// At most DRAIN_LINES lines per 50 ms of host time; called from every net
/// service pass and every 256th access.
pub fn poll() {
    let t = now();
    unsafe {
        if t.wrapping_sub(LAST_DRAIN) < arch::cntfrq_el0() / 20 { return; }
        LAST_DRAIN = t;
        for _ in 0..DRAIN_LINES {
            if HEAD == TAIL {
                if DROPPED != 0 || UNTRACKED != 0 {
                    let (d, u) = (DROPPED, UNTRACKED);
                    println!("rc: X dropped={d} untracked={u}");
                    DROPPED = 0; UNTRACKED = 0;
                }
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
        Kind::W => println!("rc: W {} {} {} {:08x} {} {:08x} {:08x} {}", r.seq, r.first, r.last, r.ipa, r.size, r.v, r.pc, r.n),
        Kind::R => println!("rc: R {} {:08x} {} {:08x} {:08x}", r.first, r.ipa, r.size, r.v, r.pc),
        Kind::Q => println!("rc: Q {} {:08x} {} {} {:08x}", r.pc, r.ipa, r.seq, r.n, r.v),
        Kind::S => println!("rc: S {} {:08x} {} {:08x} {}", r.pc, r.ipa, r.size, r.v, r.seq),
        Kind::C => {
            let mut b = [0u8; 16];
            b[..8].copy_from_slice(&r.seq.to_le_bytes());
            b[8..].copy_from_slice(&r.last.to_le_bytes());
            let mut hex = [0u8; 32];
            const H: &[u8; 16] = b"0123456789abcdef";
            for (i, x) in b[..r.size as usize].iter().enumerate() { hex[2 * i] = H[(x >> 4) as usize]; hex[2 * i + 1] = H[(x & 15) as usize]; }
            println!("rc: C {} {}", r.first, core::str::from_utf8(&hex[..2 * r.size as usize]).unwrap_or("?"));
        }
        Kind::M => {
            let (b, n) = unsafe { &(*(&raw const NAMES))[r.ipa as usize % NAMES_N] };
            let name = &b[..*n as usize];
            let ok = !name.is_empty() && name.iter().all(|c| c.is_ascii_graphic());
            println!("rc: M {} {} {}", r.ipa, r.first, if ok { core::str::from_utf8(name).unwrap_or("?") } else { "?" });
        }
    }
}

pub fn install() {
    println!("rc: armed budget={} out={} regs={}", BUDGET, OUT, HN);
}
