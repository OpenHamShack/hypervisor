//! Bounded, passive Main capture for the dual Pi profile (Main 1.45).
//! All reads run on the owning guest core. No guest flags are acknowledged.
use super::*;
macro_rules! println { ($($a:tt)*) => { line(format_args!($($a)*)) }; }

pub fn line(args: core::fmt::Arguments) {
    // Keep QEMU UART capture usable; the Pi coordinator reads the log ring.
    #[cfg(feature = "qemu")] host::uart::print_line(args);
    #[cfg(not(feature = "qemu"))] host::uart::log_line(args);
}

struct Monitor {
    sample_at: u64,
    report_at: u64,
    detail_at: u64,
    pcs: [u32; 64],
    count: usize,
    halted: bool,
}
static MAIN: Global<Monitor> = Global::new();
#[cfg(feature = "ic7610-gate-trace")]
static TRACE: [Global<radio::gate_trace::Trace>; 2] = [const { Global::new() }; 2];
#[cfg(feature = "ic7610-gate-trace")]
static SCOPE: [Global<radio::gate_trace::ScopeTrace>; 2] = [const { Global::new() }; 2];
// SUB owns completions. One atomic snapshot keeps its count and PC together
// without borrowing core 1's Trace from core 0. Both reports show that owner.
#[cfg(feature = "ic7610-gate-trace")]
static SUB_COMPLETION: core::sync::atomic::AtomicU64 = core::sync::atomic::AtomicU64::new(0);

pub fn init() {
    #[cfg(feature = "ic7610-gate-trace")]
    SUB_COMPLETION.store(0, core::sync::atomic::Ordering::Release);
    #[cfg(feature = "ic7610-gate-trace")]
    for trace in &TRACE { unsafe { trace.init(radio::gate_trace::Trace::default()) }; }
    #[cfg(feature = "ic7610-gate-trace")]
    for trace in &SCOPE { unsafe { trace.init(radio::gate_trace::ScopeTrace::default()) }; }
    unsafe {
        MAIN.init(Monitor {
            sample_at: 0, report_at: 0, detail_at: 0,
            pcs: [0; 64], count: 0, halted: false,
        });
    }
}

// Translate through the current guest, then use volatile RAM reads: CS2's
// other writer is a native CPU, not a Rust reference. Never read MMIO here.
fn bytes<const N: usize>(addr: u32) -> [u8; N] {
    let pa = guest().memory.pa(addr, N, false).expect("7610 diagnostic RAM");
    core::array::from_fn(|i| unsafe { ((pa as usize + i) as *const u8).read_volatile() })
}

pub fn core_id() -> u8 {
    let mpidr: u64;
    unsafe { core::arch::asm!("mrs {}, mpidr_el1", out(reg) mpidr, options(nostack, preserves_flags)); }
    mpidr as u8
}

/// Existing timer exits, including Main's EL2 idle loop. At most 64 PC
/// samples/second, one compact report/second, details every five seconds.
pub fn sample(vm: &mut Vm, f: &Frame, t: u64) {
    let m = unsafe { MAIN.get() };
    if t >= m.sample_at {
        m.pcs[m.count % 64] = f.pc();
        m.count += 1;
        m.sample_at = t + (vm.freq / 64).max(1);
    }
    let halt = f.pc() == 0x200abaa0;
    let new_halt = halt && !m.halted;
    m.halted |= halt;
    if t < m.report_at && !new_halt { return; }
    let ns = guest_ns(vm, t);
    let ring = bytes::<4>(0x20711350);
    println!("icom-hv: Main core {} guest {} VMID {} t {} ms PC {:#x} CPSR {:#x} asleep {} halt-leaf {}",
        core_id(), guest().id.0, guest().vmid.0, ns / 1_000_000,
        f.pc(), f.spsr, vm.asleep, halt);
    let n = m.count.min(64);
    let idle = m.pcs[..n].iter().filter(|&&pc| (0x200aba40..=0x200aba50).contains(&pc)).count();
    let recent: [u32; 8] = core::array::from_fn(|i| m.pcs[(m.count.saturating_sub(8) + i) % 64]);
    println!("icom-hv: Main PC samples {n} idle {idle} recent {:x?}", &recent[..n.min(8)]);
    m.count = 0;
    println!("icom-hv: Main ring 0x20711350 bytes {:02x} {:02x} {:02x} {:02x} (head, tail, count, capacity)",
        ring[0], ring[1], ring[2], ring[3]);
    println!("icom-hv: Main tick134 {}, ring count {}/{}", acks(vm, 134), ring[2], ring[3]);
    println!("icom-hv: Main gates G {:#04x} inhibit {:#04x} busy {:02x?} AF {:02x?} selected {} listening {} PCM {} dropped {}",
        bytes::<1>(0x202014b8)[0], bytes::<1>(0x202014b9)[0], bytes::<2>(0x20200698),
        bytes::<2>(radio::settings::LIVE_AF), vm.board.parts.audio.selected,
        vm.board.listening(), vm.board.parts.audio.samples, vm.board.parts.audio.dropped);
    handshake("Main");
    #[cfg(feature = "ic7610-gate-trace")] scope_report(vm, "Main", ns);
    #[cfg(feature = "ic7610-gate-trace")] trace_report("Main");
    if new_halt {
        let far = arch::far_el1();
        println!("icom-hv: Main halt PC {:#x} CPSR {:#x} LR {:#x} r0 {:#x} r4 {:#x} SCTLR {:#x}",
            f.pc(), f.spsr, f.reg(vcpu::x_index(f.spsr, 14) as u8), f.reg(0), f.reg(4), arch::sctlr_el1());
        println!("icom-hv: Main DFSR {:#x} DFAR {:#x} IFSR {:#x} IFAR {:#x} LR_abt {:#x} SPSR_abt {:#x}",
            arch::esr_el1(), far as u32, arch::ifsr32_el2(), far >> 32, f.reg(20), arch::spsr_abt());
    }
    if t >= m.detail_at || new_halt {
        interrupts(vm, "Main");
        // Inputs to maintenance 0x2005639c/0x2005663c, before admission.
        let mode = bytes::<1>(0x20868d6c)[0];
        let timer = u16::from_le_bytes(bytes::<2>(0x202cc786));
        let threshold = u16::from_le_bytes(bytes::<2>(0x20123f52 + 2 * u32::from(mode)));
        println!("icom-hv: Main refresh power {:#x} lock {} mode {} timer {} threshold {} latch {:02x?} peer {:02x?} inhibit-flags {:02x?} activity {:?}",
            bytes::<1>(0x202014f0)[0], bytes::<1>(0x202002b6)[0], mode, timer, threshold,
            bytes::<2>(0x202014e8), bytes::<4>(0x202002f7),
            [bytes::<1>(0x202014b5)[0], bytes::<1>(0x2020046f)[0], bytes::<1>(0x20200576)[0],
             bytes::<1>(0x202014b9)[0], bytes::<1>(0x20200558)[0]],
            [u32::from_le_bytes(bytes::<4>(0x2071226c)), u32::from_le_bytes(bytes::<4>(0x20712274))]);
        use hv_core::mmio::Device;
        let ctx = Ctx { now_ns: ns };
        for ch in 0..2 {
            let b = ch * rza1::ostm::CHANNEL_STRIDE;
            let timer = &mut vm.board.soc.dev.ostm;
            println!("icom-hv: Main OSTM{ch} CMP {:#x} CNT {:#x} TE {} CTL {:#x}",
                timer.read(&ctx, b, 4), timer.read(&ctx, b + 4, 4),
                timer.read(&ctx, b + 0x10, 1), timer.read(&ctx, b + 0x20, 1));
        }
        let d = vm.board.rf_diagnostic();
        println!("icom-hv: Main RF link sessions {} bytes {} iq {} live {} bad {} source {:?} levels {:?} rows {}",
            d.sessions, d.bytes, d.iq_frames, d.live, d.bad, d.source, d.levels, d.rows);
        let audio = &vm.board.parts.audio;
        println!("icom-hv: Main demod tuning {:?} IQ samples {} rms {} demod samples {:?} rms {:?} AGC rms {:?} speaker samples {} rms {} (Q15/PCM16)",
            d.tuning.map(|t| t.map(|t| (t.hz, t.mode))), d.input.samples, d.input.rms,
            audio.demod.map(|s| s.samples), audio.demod.map(|s| s.rms),
            audio.agc.map(|s| s.rms), audio.speaker_signal.samples, audio.speaker_signal.rms);
        println!("icom-hv: Main VFO records {:02x?}/{:02x?}",
            bytes::<16>(radio::settings::LIVE_VFO), bytes::<16>(radio::settings::LIVE_VFO + 16));
        println!("icom-hv: Main meter raw {:?} ready/type {:?} imported {:?} calibrated {:?} smoothed {:?} display {:?} timer {} views {:02x?} curves {:02x?}",
            [u16::from_le_bytes(bytes::<2>(0x206d5cd2)) & 0x3ff, u16::from_le_bytes(bytes::<2>(0x206d5d16)) & 0x3ff],
            [bytes::<2>(0x206d5d0c), bytes::<2>(0x206d5d50)],
            [u16::from_le_bytes(bytes::<2>(0x2086746c)), u16::from_le_bytes(bytes::<2>(0x2086750c))],
            [u16::from_le_bytes(bytes::<2>(0x2020037a)), u16::from_le_bytes(bytes::<2>(0x2020037c))],
            [u16::from_le_bytes(bytes::<2>(0x20200382)), u16::from_le_bytes(bytes::<2>(0x20200384))],
            [u16::from_le_bytes(bytes::<2>(0x20200362)), u16::from_le_bytes(bytes::<2>(0x20200364))],
            bytes::<1>(0x202cc6e4)[0], bytes::<2>(0x20868d67), bytes::<12>(0x20869a64));
        #[cfg(feature = "net")]
        {
            use core::sync::atomic::Ordering::Relaxed;
            let link = &bcm2710_net::links::RF;
            println!("icom-hv: Main RF TCP connected {} clients {} ingress {} egress {}",
                link.is_connected(), link.clients.load(Relaxed), link.bytes_in.load(Relaxed), link.bytes_out.load(Relaxed));
        }
        let rf = &vm.board.parts.rf_version;
        println!("icom-hv: Main RF queries {} words {} reads {} last-tx {:#x} first-reply {:#x}; SCIF0/1 backlog {}/{} byte-ns {}/{}",
            rf.queries, rf.words, rf.reads, rf.last_word, rf.first_reply,
            vm.board.soc.dev.scif[0].rx_backlog(), vm.board.soc.dev.scif[1].rx_backlog(),
            vm.board.soc.dev.scif[0].byte_time_ns(), vm.board.soc.dev.scif[1].byte_time_ns());
        println!("icom-hv: Main capture complete");
        m.detail_at = t + vm.freq * 5;
    }
    m.report_at = t + vm.freq;
}

fn acks(vm: &Vm, id: u32) -> u32 {
    vm.acks.iter().find(|e| e.0 == id).map_or(0, |e| e.1)
}

pub fn handshake(label: &str) {
    println!("icom-hv: {label} CS2 ready {} paint {} meter {} cmd {:02x?} frame {:02x?} events {:02x?}/{:02x?} adc {:02x?} scope {:02x?}",
        bytes::<1>(0x08000054)[0], bytes::<1>(0x08000a20)[0], bytes::<1>(0x080009cc)[0],
        bytes::<8>(0x08000048), bytes::<2>(0x0800008a), bytes::<4>(0x0800008c), bytes::<2>(0x0800009c),
        bytes::<2>(0x08000076), bytes::<2>(0x080000b8));
}

pub fn interrupts(vm: &mut Vm, label: &str) {
    println!("icom-hv: {label} GIC {}", vm.board.soc.gic.state());
    println!("icom-hv: {label} IRQ acks {:?}", vm.acks);
    for id in [0, 134, 135, 154, 159, 161, 162, 170, 223, 224, 227, 228, 247, 248, 497] {
        let g = &mut vm.board.soc.gic;
        let bit = 1 << (id % 32);
        let word = id / 32 * 4;
        let enabled = g.dist_read(0x100 + word, 4) & bit != 0;
        let pending = g.dist_read(0x200 + word, 4) & bit != 0;
        let active = g.dist_read(0x300 + word, 4) & bit != 0;
        let priority = g.dist_read(0x400 + id, 1);
        // As in SUB's existing lines, delivered counts are observed IAR
        // acknowledgments, not LR writes (which can be evicted/reinserted).
        println!("icom-hv: {label} IRQ {id} delivered {} core {} enabled {enabled} pending {pending} active {active} priority {priority:#x}",
            acks(vm, id), core_id());
    }
    lr::report(vm);
}


/// Read-only stage-2 pages trap stores while leaving guest reads native.
/// The normal decoder commits the original store once, without changing
/// guest instructions, IRQ masks, timers, or any protocol flag.
#[cfg(feature = "ic7610-gate-trace")]
pub fn protect() {
    let s2 = unsafe { guest().s2.get() };
    let main = guest().id.0 == 0;
    let cs2 = guest_ram().pa(0x0800_0000, 4096, false).expect("gate trace CS2");
    let gate = if main { Some(guest_ram().pa(0x2020_1000, 4096, false).expect("gate trace Main RAM")) } else { None };
    radio::gate_trace::protect(s2, cs2, gate).unwrap_or_else(|e| halt(e));
    #[cfg(feature = "pidebug")]
    if main {
        let pa = guest_ram().pa(0x2086_7000, 4096, false).expect("scope RF input RAM");
        radio::gate_trace::protect_rf(s2, pa).unwrap_or_else(|e| halt(e));
    }
    arch::dc_civac_range(s2.l1_addr(), core::mem::size_of::<stage2::Tables>() as u64);
    arch::tlbi_guest_all();
    println!("icom-hv: {} gate trace armed (stage-2 stores)", if main { "Main" } else { "SUB" });
}

#[cfg(feature = "ic7610-gate-trace")]
pub fn ram_store(pc: u32, addr: u32, size: u8, value: u32, ns: u64) -> bool {
    let page = addr & !0xfff;
    if page != 0x0800_0000 && !(guest().id.0 == 0 && matches!(page, 0x2020_1000 | 0x2086_7000)) { return false; }
    let mut old = [0; 4];
    guest_ram().read(addr, &mut old[..size as usize]).expect("gate trace read");
    let paint = bytes::<1>(radio::gate_trace::PAINT)[0];
    let trace = unsafe { TRACE[guest().id.0 as usize].get() };
    let previous_acks = trace.acks;
    trace.store(pc, addr, size, u32::from_le_bytes(old), value, paint);
    unsafe { SCOPE[guest().id.0 as usize].get() }.store(pc, addr, size, u32::from_le_bytes(old), value, ns);
    guest_ram().write(addr, &value.to_le_bytes()[..size as usize]).expect("gate trace store");
    if guest().id.0 == 1 && trace.acks != previous_acks {
        SUB_COMPLETION.store((u64::from(trace.last_ack) << 32) | trace.acks.min(u32::MAX as u64),
            core::sync::atomic::Ordering::Release);
    }
    true
}

#[cfg(feature = "ic7610-gate-trace")]
pub fn scope_report(vm: &Vm, label: &str, ns: u64) {
    let s = unsafe { SCOPE[guest().id.0 as usize].get() };
    let row = bytes::<689>(0x0800_00ba);
    println!("icom-hv: {label} scope-path ns {ns} imported {:?} dirty {} published {} consumed {} first {:?} last {} PC {:#x} ready/selector {:02x?} bins-crc {:08x} bins-min/max {}/{} metadata {:02x?} tick134 {} tick154 {} irq170 {}",
        s.imported, s.dirty, s.published, s.consumed, s.first_ns, s.last_ns, s.last_pc,
        bytes::<2>(0x0800_00b8), crc32::update(0, &row), row.iter().min().unwrap(), row.iter().max().unwrap(),
        bytes::<24>(0x0800_036b), acks(vm, 134), acks(vm, 154), acks(vm, 170));
    if guest().id.0 == 0 {
        println!("icom-hv: Main RF completion ready {:?} G {:#04x}",
            radio::gate_trace::RF_READY.map(|a| bytes::<1>(a)[0]), bytes::<1>(radio::gate_trace::GATE)[0]);
    } else {
        println!("icom-hv: SUB scope worker head {:02x?} history-state {:02x?}",
            bytes::<16>(0x201e_75e4), bytes::<26>(0x201e_7de4));
    }
}

#[cfg(feature = "ic7610-gate-trace")]
pub fn trace_report(label: &str) {
    let t = unsafe { TRACE[guest().id.0 as usize].get() };
    let completion = SUB_COMPLETION.load(core::sync::atomic::Ordering::Acquire);
    println!("icom-hv: {label} gate trace stores {} gate-writes {} rises {} clears {} checks {} eligible {} wait-paint {} paints {} acks {} set-PC {:#x} clear-PC {:#x} paint-PC {:#x} ack-PC {:#x} ack-core 1 local-acks {}",
        t.stores, t.gate_writes, t.rises, t.clears, t.checks, t.eligible, t.waiting_paint,
        t.paints, completion as u32, t.last_set, t.last_clear, t.last_paint, completion >> 32, t.acks);
}
