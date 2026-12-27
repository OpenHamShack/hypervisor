//! Native (Pi 4 RAM-boot) soak for a returning RAM patch in stock E1.50:
//! the replacement firmware's sub-link observer, installed by EL2 the way its loader
//! would, then left running for thousands of SUB polls while EL2 watches.
//!
//! Why not the QEMU harness (observer_hv.rs): its SUB interpreter runs about
//! sixty times slower than the radio, so 10,000 polls would take days, and
//! QEMU has no timing worth measuring. Here Main runs natively and the
//! guest clock is real time, so reply-collection durations and the share of
//! time spent in the observer's trampolines mean something (for an A72
//! guest, not the radio's A9: the comparison with a run without the
//! observer is the result, not the absolute numbers).
//!
//! What it does, all behind `observer-pi`:
//! - Once E1.50's main loop is running (the SUB has been polled a few
//!   times) and an exit is taken from main-thread code, EL2 copies the
//!   image (build.rs: ICOM_HV_OBSERVER_IMAGE) to the code window, writes a
//!   two-word stand-in loader (BL entry; HVC #0x4f4f) and runs it from the
//!   interrupted context, IRQs as they were. At the HVC it checks every
//!   register against the interrupted context, that the six sites now
//!   branch and that 201045c8/2010453c are unchanged, then restores the
//!   frame exactly. An empty image skips this: the baseline.
//! - Every guest IRQ exit samples the guest PC: samples inside each
//!   trampoline, and any taken in IRQ/FIQ mode (re-entry).
//! - Each second it reads the ring's new records: kinds, and each send
//!   record (kind 3) against the bytes SCIF3 really clocked (LinkTiming).
//! - From ICOM_HV_OBSERVER_FETCH_AT polls on, it fetches the ring through
//!   civ_poll_mailboxes' first slot, as a CI-V host would, and checks each
//!   reply's framing, status and echo.
//! - A summary line every 1,000 polls and every guest minute (`obspi:`).
//!
//! Nothing here writes a device register or touches a TX refusal; the only
//! guest RAM it writes is the code window and, when fetching, one mailbox.
use super::*;

const IMAGE: &[u8] = include_bytes!(concat!(env!("OUT_DIR"), "/observer.bin"));
const CODE: u32 = 0x207f_2000;
const SHIM: u32 = CODE + 0x4ff0;
const TRAMPS: u32 = CODE + 0xa000;
const SLOT: u32 = 1024;
const HEADER: u32 = 0x209c_8000;
const RING_BYTES: u32 = 32 + 64 * 96;
const SITES: [u32; 6] = [0x2010_42ec, 0x2010_43c4, 0x2010_43ec, 0x2010_4d98, 0x2000_fa58, 0x2010_4364];
const NOPATCH: [u32; 3] = [0x2010_45c8, 0x2010_453c, 0x2010_4f14];
const MAILBOX: u32 = 0x2041_70b0;
const HVC_RETURN: u16 = 0x4f4f;
const SETTLE_POLLS: u32 = 5;
const FETCH_AT: Option<&str> = option_env!("ICOM_HV_OBSERVER_FETCH_AT");

#[derive(PartialEq, Eq, Clone, Copy)]
enum Phase { Waiting, Calling, Running }

pub struct State {
    phase: Phase,
    saved: Option<(Frame, [u64; 6])>,
    call_t: u64,
    nopatch: [u32; 3],
    polls_at_install: u32,
    samples: u64,
    in_slot: [u64; 6],
    reentry: u64,
    last_index: u32,
    kinds: [u32; 8],
    k3_match: u32,
    k3_miss: u32,
    lost: u32,
    bad_len: u32,
    last_scan: u64,
    next_report: u32,
    fetch_seq: u16,
    fetch_off: u32,
    fetch_busy: bool,
    fetch_ok: u32,
    fetch_bad: u32,
    fetch_status: [u32; 4],
    last_fetch: u64,
    install: Option<(u32, u32, u64)>,
    last_report: u64,
    pending: Option<&'static str>,
}
impl State {
    pub const fn new() -> Self {
        Self { phase: Phase::Waiting, saved: None, call_t: 0, nopatch: [0; 3], polls_at_install: 0,
               samples: 0, in_slot: [0; 6], reentry: 0, last_index: 0, kinds: [0; 8], k3_match: 0,
               k3_miss: 0, lost: 0, bad_len: 0, last_scan: 0, next_report: 1000, fetch_seq: 0, fetch_off: 0,
               fetch_busy: false, fetch_ok: 0, fetch_bad: 0, fetch_status: [0; 4], last_fetch: 0, install: None, last_report: 0, pending: None }
    }
}

fn ptr(ipa: u32, len: usize) -> Option<*mut u8> {
    guest_ram().pa(ipa, len, true).ok().map(|pa| pa as *mut u8)
}
fn rd32(ipa: u32) -> u32 { ptr(ipa, 4).map_or(0, |p| unsafe { (p as *const u32).read_volatile() }) }
fn rd8(ipa: u32) -> u8 { ptr(ipa, 1).map_or(0, |p| unsafe { p.read_volatile() }) }
fn wr8(ipa: u32, v: u8) { if let Some(p) = ptr(ipa, 1) { unsafe { p.write_volatile(v) } } }
fn wr32(ipa: u32, v: u32) { if let Some(p) = ptr(ipa, 4) { unsafe { (p as *mut u32).write_volatile(v) } } }

fn el1() -> [u64; 6] {
    [arch::sctlr_el1(), arch::ttbr0_el1(), arch::ttbr1_el1(), arch::tcr_el1(), arch::dacr32_el2(), arch::vbar_el1()]
}

fn eligible(f: &Frame) -> bool {
    let m = f.spsr & 0x1f;
    // SYS only: E1.50's tasks run in SYS mode, and its IRQ handlers drop to
    // SVC with IRQs re-enabled, so an SVC-mode exit can be an interrupt in
    // progress (on the Pi an install from one, inside the SUB receive
    // callback, ended executing the SVC stack).
    m == vcpu::mode::SYS && f.spsr & (1 << 7) == 0
        && f.spsr & vcpu::SPSR_T == 0 && (0x2000_0000..0x20a0_0000).contains(&f.pc())
}

/// End of every exit, with the frame the guest resumes from.
pub fn exit(vm: &mut Vm, f: &mut Frame, irq: bool, t: u64) {
    let polls = vm.board.parts.sub.polls;
    match vm.observer_pi.phase {
        Phase::Waiting if polls >= SETTLE_POLLS && irq && eligible(f) => {
            let s = &mut vm.observer_pi;
            s.nopatch = NOPATCH.map(rd32);
            s.polls_at_install = polls;
            if IMAGE.is_empty() {
                println!("obspi: baseline (no image) at poll {polls}");
                s.phase = Phase::Running;
                return;
            }
            s.saved = Some((*f, el1()));
            let Some(p) = ptr(CODE, IMAGE.len()) else { return };
            unsafe { core::ptr::copy_nonoverlapping(IMAGE.as_ptr(), p, IMAGE.len()) };
            let delta = (CODE as i64 - SHIM as i64 - 8) >> 2;
            wr32(SHIM, 0xeb00_0000 | (delta as u32 & 0x00ff_ffff));
            wr32(SHIM + 4, 0xe140_0070 | ((HVC_RETURN as u32 >> 4) << 8) | (HVC_RETURN as u32 & 15));
            arch::ic_iallu();
            f.elr = SHIM as u64;
            f.spsr &= !(vcpu::SPSR_T | 0x0600_fc00);
            s.call_t = t;
            s.phase = Phase::Calling;
            println!("obspi: installing {} bytes at {CODE:08x} from pc {:08x} at poll {polls}", IMAGE.len(),
                     s.saved.unwrap().0.pc());
        }
        Phase::Running => running(vm, f, irq, t),
        _ => {}
    }
}

/// HVC from guest code: true when it was the stand-in loader returning.
pub fn hvc(vm: &mut Vm, f: &mut Frame, imm: u16, t: u64) -> bool {
    let s = &mut vm.observer_pi;
    if imm != HVC_RETURN || s.phase != Phase::Calling { return false; }
    let Some((frame, regs)) = s.saved.take() else { return false };
    // The calling mode's r0-r13 must come back exactly; its LR is the one
    // register the call may change (BL wrote it). Other modes' banked
    // registers are not compared: IRQs stay enabled through the call, as
    // under the real loader, and an IRQ taken meanwhile rewrites LR_irq.
    let lr = vcpu::x_index(frame.spsr, 14);
    let mut ctx = 0u32;
    for r in 0..14u8 {
        let i = vcpu::x_index(frame.spsr, r);
        if f.x[i] as u32 != frame.x[i] as u32 { ctx += 1; }
    }
    if (f.spsr ^ frame.spsr) & 0xf800_01df != 0 { ctx += 1; }
    if el1() != regs { ctx += 1; }
    if f.x[lr] as u32 != SHIM + 4 || f.pc() != SHIM + 8 { ctx += 1; }
    let patched = SITES.iter().filter(|&&a| rd32(a) >> 24 == 0xea).count() as u32;
    let nopatch_ok = NOPATCH.map(rd32) == s.nopatch;
    *f = frame;
    let us = (t - s.call_t) * 1_000_000 / vm.freq;
    s.install = Some((patched, ctx, us));
    s.last_index = rd32(HEADER + 16);
    s.phase = Phase::Running;
    println!("obspi: installed patched={patched}/6 ctx_diffs={ctx} nopatch_ok={} magic={:08x} call_us={us}",
             nopatch_ok as u8, rd32(HEADER));
    true
}

fn running(vm: &mut Vm, f: &Frame, irq: bool, t: u64) {
    if irq {
        let s = &mut vm.observer_pi;
        s.samples += 1;
        let pc = f.pc();
        if (TRAMPS..TRAMPS + 6 * SLOT).contains(&pc) {
            s.in_slot[((pc - TRAMPS) / SLOT) as usize] += 1;
            let m = f.spsr & 0x1f;
            if m == vcpu::mode::IRQ || m == vcpu::mode::FIQ { s.reentry += 1; }
        }
    }
    // Host time, not guest_ns: under subcpu-real guest_ns samples the
    // clock (stolen-time accounting), and doing that on every exit starved
    // the guest within seconds on the Pi.
    let ns = t / (vm.freq / 1_000_000).max(1) * 1000;
    if ns.saturating_sub(vm.observer_pi.last_scan) >= 1_000_000_000 {
        vm.observer_pi.last_scan = ns;
        scan(vm);
    }
    fetch(vm, ns);
    let polls = vm.board.parts.sub.polls;
    if polls >= vm.observer_pi.next_report {
        vm.observer_pi.next_report = polls + 1000;
        vm.observer_pi.last_report = ns;
        vm.observer_pi.pending = Some("every-1000");
    } else if ns.saturating_sub(vm.observer_pi.last_report) >= 60_000_000_000 {
        // A heartbeat between the 1,000-poll lines, so a run that stops
        // early still leaves its latest counters in the log.
        vm.observer_pi.last_report = ns;
        vm.observer_pi.pending = vm.observer_pi.pending.or(Some("minute"));
    }
}

fn scan(vm: &mut Vm) {
    if IMAGE.is_empty() { return; }
    let s = &mut vm.observer_pi;
    let index = rd32(HEADER + 16);
    let new = index.wrapping_sub(s.last_index);
    if new > 64 { s.lost += new - 64; }
    let first = index.saturating_sub(new.min(64));
    let sends = &vm.board.parts.sub.timing;
    for i in first..index {
        let r = HEADER + 32 + (i % 64) * 96;
        let (seq, kind, len) = (rd32(r), rd32(r + 8), rd32(r + 12));
        if seq != i + 1 { continue; } // overwritten since
        s.kinds[(kind as usize).min(7)] += 1;
        if len > 64 { s.bad_len += 1; continue; }
        if kind == 3 && len > 0 {
            let matched = sends.sends.iter().any(|(b, n)| *n as u32 == len
                && (0..len).all(|k| b[k as usize] == rd8(r + 32 + k)));
            if matched { s.k3_match += 1; } else { s.k3_miss += 1; }
        }
    }
    s.last_index = index;
}

fn fetch(vm: &mut Vm, ns: u64) {
    let Some(at) = FETCH_AT.and_then(|v| v.parse::<u32>().ok()).filter(|&v| v > 0) else { return };
    let s = &mut vm.observer_pi;
    if vm.board.parts.sub.polls < s.polls_at_install + at { return; }
    let b = MAILBOX;
    if s.fetch_busy {
        if rd8(b) != 0 { return; }
        s.fetch_busy = false;
        // Reply: E0 A2 7F 4F, hex envelope, FD; copied back only when marked ready.
        let mut ok = rd8(b + 0x102) == 1;
        let mut raw = [0u8; 128];
        let mut n = 0;
        for i in 0..128 { raw[i] = rd8(b + 0x82 + i as u32); if raw[i] == 0xfd { n = i; break; } }
        ok &= n > 4 && raw[..4] == [0xe0, 0xa2, 0x7f, 0x4f] && (n - 4) % 2 == 0 && n - 3 <= 0x74;
        let mut env = [0u8; 56];
        let mut m = 0;
        if ok {
            for k in (4..n).step_by(2) {
                let h = |c: u8| (c as char).to_digit(16);
                match (h(raw[k]), h(raw[k + 1])) {
                    (Some(x), Some(y)) if m < 56 => { env[m] = (x * 16 + y) as u8; m += 1; }
                    _ => { ok = false; break; }
                }
            }
        }
        if ok && m >= 8 {
            let status = env[1];
            s.fetch_status[(status as usize).min(3)] += 1;
            let seq = u16::from_le_bytes([env[2], env[3]]);
            let off = u32::from_le_bytes([env[4], env[5], env[6], env[7]]);
            ok = status == 0 && seq == s.fetch_seq && off == s.fetch_off && m >= 40 && &env[8..16] == b"OHSOBS01";
        } else { ok = false; }
        if ok { s.fetch_ok += 1; } else { s.fetch_bad += 1; }
        s.fetch_seq = s.fetch_seq.wrapping_add(1);
        s.fetch_off = (s.fetch_off + 16) % RING_BYTES;
        return;
    }
    // About a LAN client's pace; and never into a slot stock is using.
    if ns.saturating_sub(s.last_fetch) < 10_000_000 || rd8(b) != 0 { return; }
    s.last_fetch = ns;
    let mut frame = [0u8; 16];
    frame[..3].copy_from_slice(&[0xe0, 0x7f, 0x4f]);
    let hex = b"0123456789abcdef";
    for k in 0..4 { frame[3 + k] = hex[((s.fetch_seq >> (12 - 4 * k)) & 15) as usize]; }
    for k in 0..8 { frame[7 + k] = hex[((s.fetch_off >> (28 - 4 * k)) & 15) as usize]; }
    frame[15] = 0xfd;
    for (k, &c) in frame.iter().enumerate() { wr8(b + 1 + k as u32, c); }
    wr8(b + 129, 16);
    wr8(b + 0x102, 0);
    wr8(b, 1);
    s.fetch_busy = true;
}

/// Housekeeping (hv's own report site): print what the exits asked for.
/// Printing these lines from the exit path itself reset the Pi within
/// seconds of the first report, while the same lines here are harmless.
pub fn tick(vm: &mut Vm) {
    if let Some(why) = vm.observer_pi.pending.take() { report(vm, why); }
}

pub fn report(vm: &Vm, why: &str) {
    let s = &vm.observer_pi;
    let sub = &vm.board.parts.sub;
    let l = &sub.timing;
    println!("obspi: {why} polls={} frames={} replies={} sends={} since_install={} coll={} pb5_us min={} p50={} p99={} max_ns={} margin_min_ns={} over_budget={} tim14={}",
             sub.polls, sub.frames, sub.replies, l.n_sends, sub.polls.saturating_sub(s.polls_at_install),
             l.collections, l.hist.iter().position(|&n| n > 0).unwrap_or(0), l.percentile(50), l.percentile(99),
             l.max_ns, if l.margin_min_ns == i64::MAX { 0 } else { l.margin_min_ns }, l.over_budget, l.tim14);
    let patched = SITES.iter().filter(|&&a| rd32(a) >> 24 == 0xea).count();
    println!("obspi: {why} samples={} slots={:?} reentry={} ring_index={} overwritten={} kinds={:?} k3_match={} k3_miss={} lost={} bad_len={} patched_now={} nopatch_ok={} fetch_ok={} fetch_bad={} fetch_status={:?} install={:?}",
             s.samples, s.in_slot, s.reentry, rd32(HEADER + 16), rd32(HEADER + 20), &s.kinds[..6], s.k3_match,
             s.k3_miss, s.lost, s.bad_len, patched, (NOPATCH.map(rd32) == s.nopatch) as u8, s.fetch_ok,
             s.fetch_bad, s.fetch_status, s.install);
}
