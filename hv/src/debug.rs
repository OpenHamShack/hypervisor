//! Owner-core diagnostics. Only the owner touches Own, CP15, stage 2, and
//! debug registers. Card I/O and log formatting run on core 3.
use super::*;
use bcm2710_net::debug as wire;
use core::sync::atomic::Ordering::*;
use hv_core::diagnostics::{Catcher, Record, Snapshot};
use hv_core::crashreport as report;
include!(concat!(env!("OUT_DIR"), "/known_symbols.rs"));
struct Own {
    last: u64,
    exits: u64,
    injected: u64,
    rate_at: u64,
    rate_exits: u64,
    rate_irq: u64,
    trap: u32,
    catcher: Catcher,
    watch_generation: u32,
    step: Option<(u32, u64, bool)>,
    cs2: bool,
    armed: [u64; 4],
    trigger_armed: bool,
    leaf_seen: bool,
    vectors: u32,
    fault_mode: u64,
    last_cpsr: u32,
    dialogs: [hv_core::errwatch::Entry; hv_core::errwatch::ACTIVE],
    dialog_count: usize,
}
struct Cell(UnsafeCell<Own>);
unsafe impl Sync for Cell {}
static OWN: [Cell; 2] = [const {
    Cell(UnsafeCell::new(Own {
        last: 0,
        exits: 0,
        injected: 0,
        rate_at: 0,
        rate_exits: 0,
        rate_irq: 0,
        trap: 0,
        catcher: Catcher::new(),
        watch_generation: u32::MAX,
        step: None,
        cs2: false,
        armed: [0; 4],
        trigger_armed: false,
        leaf_seen: false,
        vectors: u32::MAX,
        fault_mode: 0,
        last_cpsr: 0x13,
        dialogs: [hv_core::errwatch::Entry {
            guest: 0,
            hash: [0; 32],
            pc: 0,
            variable: 0,
            width: 0,
        }; hv_core::errwatch::ACTIVE],
        dialog_count: 0,
    }))
}; 2];
fn own() -> &'static mut Own {
    unsafe { &mut *OWN[guest().id.0 as usize].0.get() }
}
static IMAGE: [Global<[u8; 32]>; 2] = [const { Global::new() }; 2];
static BOOT: core::sync::atomic::AtomicU64 = core::sync::atomic::AtomicU64::new(0);
pub fn image(guest: usize, bytes: &[u8]) {
    // Once at load time, before either owner starts; image bytes stay private.
    unsafe { IMAGE[guest].init(hv_core::sha256::digest(bytes)) };
}
fn slot() -> &'static wire::Guest {
    &wire::GUESTS[guest().id.0 as usize]
}
fn core_id() -> u8 {
    let mpidr: u64;
    unsafe {
        core::arch::asm!("mrs {}, mpidr_el1",out(reg)mpidr,options(nostack,preserves_flags));
    }
    mpidr as u8
}
pub fn init(freq: u64) {
    BOOT.store(now(), Release);
    // Keep large rings in BSS: all static fields start at zero.
    for g in &wire::GUESTS {
        g.trace_seconds.store(10, Relaxed);
        g.sample.store(true, Relaxed);
        g.hang_seconds.store(5, Relaxed);
        g.hang_range.store(256, Relaxed);
    }
    let count = if cfg!(feature = "ic7610-dual") { 2 } else { 1 };
    wire::FREQ.store(freq, Release);
    wire::COUNT.store(count, Release);
    let mem = &guest().memory.map;
    wire::RAM[0].set(mem.ram.2 as usize, mem.ram.1 as usize);
    wire::region(0, mem.ram.2, mem.ram.2, mem.ram.1 as u64);
    wire::region(1, mem.flash.2, mem.flash.2, mem.flash.1 as u64);
    #[cfg(feature = "ic7610-dual")]
    {
        let peer = unsafe { context::GUEST1.shared() };
        wire::RAM[1].set(
            peer.memory.map.ram.2 as usize,
            peer.memory.map.ram.1 as usize,
        );
        wire::region(
            2,
            peer.memory.map.ram.2,
            peer.memory.map.ram.2,
            peer.memory.map.ram.1 as u64,
        );
        for page in 0..16 {
            let ipa = 0x08000000 + page * 4096;
            let pa = guest().memory.pa(ipa, 4096, false).unwrap();
            wire::region(4 + page as usize, ipa as u64, pa, 4096);
            wire::region(20 + page as usize, pa, pa, 4096);
        }
    }
    // Radio-owned descriptors identify queue/diagnostic data without putting
    // firmware data in the generic debugger.
    #[cfg(feature = "ic7610")]
    {
        for &(radio, version, guest, name, address) in KNOWN_SYMBOLS {
            if radio == "ic7610" && version == "v145" && matches!(name, "main_halt_leaf" | "d2_halt_leaf") {
                wire::GUESTS[guest as usize].halt_leaf.store(address, Release);
            }
        }
    }
    hv_core::diagnostics::set_irq_hook(irq_event);
}
pub fn boot_wait(vm: &Vm) {
    let until = now() + vm.freq * 15;
    while !wire::READY.load(Acquire) {
        watchdog::arm(15);
        if now() >= until {
            host::uart::print_line(format_args!(
                "icom-hv: debug: card configuration not ready; guest not started"
            ));
            halt("debug configuration timeout");
        }
        core::hint::spin_loop();
    }
}
pub fn entered(f: &Frame, k: u64) {
    let leaf = slot().halt_leaf.load(Relaxed);
    if leaf != 0 && f.pc() == leaf && !own().leaf_seen {
        own().leaf_seen = true;
        capture(unsafe { guest().vm.shared() }, f, 3);
    }
    let mode = f.spsr & 31;
    if mode != vcpu::mode::ABT && mode != vcpu::mode::UND {
        own().fault_mode = 0;
        own().last_cpsr = f.spsr as u32;
    }
    if matches!(mode, vcpu::mode::ABT | vcpu::mode::UND) && own().fault_mode != mode
        && vector_hit(f).is_none() {
        own().fault_mode = mode;
        if mode != vcpu::mode::UND || !expected_vfp(f) {
            capture(unsafe { guest().vm.shared() }, f, if mode == vcpu::mode::UND { report::UNDEFINED } else { 10 });
        }
    }
    let o = own();
    o.exits += 1;
    o.trap = if k == kind::GUEST_SYNC {
        arch::esr_el2() as u32
    } else {
        0x80000000 | k as u32
    };
    if slot().trace_until.load(Relaxed) != 0 {
        event(7, f.pc(), arch::esr_el2() as u32, k as u32, 0);
    }
}
pub fn event(kind: u8, pc: u32, addr: u32, value: u32, width: u8) {
    if slot().trace_until.load(Relaxed) == 0 && matches!(kind, 1 | 2 | 7 | 8) {
        return;
    }
    let id = guest().id.0;
    wire::event(
        id as usize,
        Record {
            ticks: now(),
            pc,
            addr,
            value,
            kind,
            guest: id,
            core: core_id(),
            width,
            extra: 0,
        },
    );
}
fn irq_event(kind: u8, id: u32, value: u32) {
    if kind == 4 {
        own().injected += 1;
    }
    interrupt(kind, arch::elr_el2() as u32, id, value);
    event(kind, arch::elr_el2() as u32, id, value, 0);
}
pub fn interrupt(kind: u8, pc: u32, id: u32, value: u32) {
    slot().interrupts.push(Record { ticks: now(), pc, addr: id, value, kind,
        guest: guest().id.0, core: core_id(), ..Record::default() });
}
pub fn mmio(pc: u32, addr: u32, value: u32, width: u8, write: bool) {
    #[cfg(feature="itrace")] crate::itrace::mmio(pc,addr,value,width,write);
    let g = slot();
    let packed = g.trigger.load(Acquire);
    if g.trigger_kind.load(Acquire) == 2
        && (hv_core::diagnostics::Filter {
            start: packed as u32,
            len: (packed >> 32) as u32,
        })
        .contains(addr, width)
    {
        action(g.trigger_action.load(Acquire), 7);
    }
    event(if write { 2 } else { 1 }, pc, addr, value, width);
    #[cfg(feature = "ic7610-dual")]
    if write && addr.wrapping_sub(0x08000000) < 0x10000 {
        event(8, pc, addr - 0x08000000, value, width);
    }
}
fn action(action: u32, reason: u32) {
    let g = slot();
    match action {
        1 => wire::trace_action(true, now()),
        2 => wire::trace_action(false, now()),
        _ => {
            g.capture.store(reason, Release);
        }
    }
}
fn execution_time(vm: &Vm, t: u64) -> u64 {
    #[cfg(all(feature = "ic7610-dual", feature = "qemu"))]
    { (guest_ns(vm, t) as u128 * vm.freq as u128 / 1_000_000_000) as u64 }
    #[cfg(not(all(feature = "ic7610-dual", feature = "qemu")))]
    { let _ = vm; t }
}
fn publish(vm: &Vm, f: &Frame, state: u32, t: u64) {
    let o = own();
    let mut s = Snapshot::frame(f);
    s.ticks = t;
    s.state = state;
    s.trap = o.trap;
    let elapsed = t.saturating_sub(o.rate_at);
    if elapsed >= vm.freq {
        o.rate_exits = o.exits.saturating_mul(vm.freq) / elapsed;
        o.rate_irq = o.injected.saturating_mul(vm.freq) / elapsed;
        o.exits = 0;
        o.injected = 0;
        o.rate_at = t;
    }
    s.exits = o.rate_exits;
    s.injected = o.rate_irq;
    let (p, d) = o.catcher.range(execution_time(vm, t));
    s.stuck_pc = p;
    s.stuck_ticks = d;
    slot().snapshot.store(s);
}
pub fn poll(vm: &mut Vm, f: &mut Frame, sleeping: bool) {
    let t = now();
    let g = slot();
    finish_step(f);
    arm_vectors();
    if own().step.is_some() {
        gdb::hold_irqs(vm);
    }
    let until = g.trace_until.load(Acquire);
    if until != 0 && t >= until {
        let _ = g.trace_until.compare_exchange(until, 0, AcqRel, Acquire);
    }
    let last = own().last;
    if t.saturating_sub(last) < vm.freq / 1000 {
        return;
    }
    own().last = t;
    let state = if sleeping { 1 } else { 0 };
    if g.sample.load(Relaxed) {
        g.pcs.push(Record {
            ticks: t,
            pc: f.pc(),
            value: f.spsr as u32,
            guest: guest().id.0,
            core: core_id(),
            kind: 0,
            ..Record::default()
        });
    }
    let hang = g.hang_seconds.load(Relaxed) as u64 * vm.freq;
    if own()
        .catcher
        .sample(
            execution_time(vm, t),
            f.pc(),
            g.hang_range.load(Relaxed),
            hang,
            sleeping,
            last != 0 && t - last > vm.freq / 10,
        )
        .is_some()
    {
        capture(vm, f, 1);
        #[cfg(feature = "ic7300")] gdb::hang_stop();
    }
    publish(vm, f, state, t);
    let reason = g.capture.swap(0, AcqRel);
    if reason != 0 {
        capture(vm, f, reason);
    }
    let generation = g.watch_generation.load(Acquire);
    if generation != own().watch_generation {
        arm_watches();
        own().watch_generation = generation;
    }
    #[cfg(feature = "ic7610-dual")]
    cs2_permissions(t);
}
pub fn halted(vm: &Vm, f: &Frame) {
    if now().saturating_sub(own().last) > vm.freq / 1000 {
        own().last = now();
        publish(vm, f, 3, now());
    }
}
pub fn sleeping(vm: &mut Vm, f: &mut Frame) {
    poll(vm, f, true);
}
/// Bounded, owner-published evidence for the UART-only stock-QEMU run.
/// No RAM, register contents or trace payloads are logged here.
#[cfg(feature = "qemu")]
pub fn status(ns: u64) {
    if let Some(s) = slot().snapshot.load() {
        host::uart::print_line(format_args!(
            "icom-hv: debug guest {} ns {ns}, samples {}, snapshot {}, state {}",
            guest().id.0, slot().pcs.head(), s.ticks, s.state));
    }
}
#[cfg(feature = "ic7610-dual")]
fn cs2_permissions(t: u64) {
    let g = slot();
    let enabled = g.trace_until.load(Relaxed) > t && g.mask.load(Relaxed) & (1 << 8) != 0;
    if own().cs2 == enabled {
        return;
    }
    let s2 = unsafe { guest().s2.get() };
    for page in 0..16 {
        let ipa = 0x08000000 + page * 4096;
        let pa = guest_ram().pa(ipa, 4096, false).unwrap();
        s2.map_page(
            ipa as u64,
            pa,
            Attr {
                mem: Mem::Normal,
                // The permanent paint/scope observer also owns page zero.
                // Expiring a temporary CS2 trace must retain that observer.
                write: !(enabled || (cfg!(feature = "ic7610-gate-trace") && page == 0)),
                no_exec: true,
            },
        )
        .unwrap();
    }
    arch::dc_civac_range(s2.l1_addr(), core::mem::size_of::<stage2::Tables>() as u64);
    arch::tlbi_guest_all();
    own().cs2 = enabled;
}
pub fn watch_reserved(index: usize) -> bool {
    slot()
        .watches
        .get(index)
        .is_some_and(|w| w.load(Acquire) != 0)
}
pub fn bp_reserved(index: usize) -> bool {
    let n = bp_count();
    index < own().dialog_count || (n >= 4 && (n-4..n-1).contains(&index)) || (index == n - 1 && slot().trigger_kind.load(Acquire) == 1)
}
fn bp_count() -> usize { ((((arch::id_aa64dfr0_el1() >> 12) & 15) + 1) as usize).min(6) }
fn vector_base() -> u32 {
    if arch::sctlr_el1() & (1<<13) != 0 { 0xffff0000 } else { arch::vbar_el1() as u32 & !31 }
}
fn vector_hit(f: &Frame) -> Option<(usize, u32)> {
    if esr::class(arch::esr_el2()) != esr::ec::BRK_LOW || bp_count() < 4 { return None; }
    [(4,report::UNDEFINED,vcpu::mode::UND), (12,report::PREFETCH,vcpu::mode::ABT), (16,report::DATA,vcpu::mode::ABT)]
        .iter().enumerate().find_map(|(i,&(offset,reason,mode))|
            (f.pc() == vector_base()+offset && f.spsr & 31 == mode).then_some((bp_count()-4+i,reason)))
}
fn arm_vectors() {
    if own().step.is_some() || bp_count() < 4 { return; }
    let base = vector_base();
    if own().vectors == base { return; }
    for (i,offset) in [4,12,16].into_iter().enumerate() {
        arch::set_breakpoint(bp_count()-4+i, (base+offset) as u64, (15<<5)|(3<<1)|1);
    }
    arch::isb();
    own().vectors = base;
}
pub fn arm_watches() {
    if own().step.is_some() {
        return;
    }
    let g = slot();
    own().vectors = u32::MAX;
    arm_vectors();
    let n = (((arch::id_aa64dfr0_el1() >> 20) & 15) + 1) as usize;
    for i in 0..n.min(4) {
        let w = g.watches[i].load(Acquire);
        if w == 0 {
            if !gdb::attached() || own().armed[i] != 0 {
                arch::set_watchpoint(i, 0, 0);
            }
            own().armed[i] = 0;
            continue;
        }
        own().armed[i] = w;
        let a = w as u32;
        let len = (w >> 32) as u8;
        let kind = (w >> 40) as u8;
        let bas = ((1u64 << len) - 1) << (a & 7);
        arch::set_watchpoint(
            i,
            (a & !7) as u64,
            (bas << 5) | ((kind as u64) << 3) | (3 << 1) | 1,
        );
    }
    let n = (((arch::id_aa64dfr0_el1() >> 12) & 15) + 1) as usize;
    if g.trigger_kind.load(Acquire) == 1 {
        let pc = g.trigger.load(Acquire) as u32;
        let thumb = pc & 1 != 0;
        let bas = if thumb { 3u64 << (pc & 2) } else { 15 };
        arch::set_breakpoint(n - 1, (pc & !3) as u64, (bas << 5) | (3 << 1) | 1);
        own().trigger_armed = true;
    } else if own().trigger_armed {
        arch::set_breakpoint(n - 1, 0, 0);
        own().trigger_armed = false;
    }
    arm_dialogs();
    arch::isb();
}
/// Persistent actions are pre-access. Disable matching watch registers, step
/// exactly one instruction with guest IRQs masked, restore and re-arm. No GDB
/// session or code modification is involved.
pub fn exception(vm: &mut Vm, f: &mut Frame, syndrome: u64) -> bool {
    let ec = esr::class(syndrome);
    if ec == esr::ec::STEP_LOW && own().step.is_some() {
        let was_gdb = own().step.unwrap().2;
        finish_step(f);
        return !was_gdb;
    }
    let g = slot();
    let vector = vector_hit(f);
    if let Some((_, reason)) = vector {
        own().fault_mode = f.spsr & 31;
        // Lazy VFP enable uses UND on these A9 firmwares; it is expected.
        if reason != report::UNDEFINED || !expected_vfp(f) { capture(vm, f, reason); }
    }
    let dialog_count = own().dialog_count;
    let dialog = if ec == esr::ec::BRK_LOW {
        own().dialogs[..dialog_count]
            .iter()
            .copied()
            .find(|e| e.pc & !1 == f.pc())
    } else {
        None
    };
    if let Some(e) = dialog {
        dialog_hit(vm, f, e);
    }
    let mut hit = dialog.map(|_| (3, 11));
    if ec == esr::ec::WATCH_LOW {
        let far = arch::far_el2() as u32;
        for i in 0..4 {
            let w = g.watches[i].load(Acquire);
            if w != 0 && far.wrapping_sub(w as u32) < ((w >> 32) as u8) as u32 {
                hit = Some(((w >> 48) as u32, 4));
            }
        }
    } else if ec == esr::ec::BRK_LOW
        && g.trigger_kind.load(Acquire) == 1
        && f.pc() == g.trigger.load(Acquire) as u32 & !1
    {
        hit = Some((g.trigger_action.load(Acquire), 6));
    }
    let Some((act, reason)) = hit.or(vector.map(|(_,r)| (3,r))) else {
        return false;
    };
    event(9, f.pc(), arch::far_el2() as u32, reason, 0);
    if act == 0 {
        capture(vm, f, reason);
    } else if act != 3 {
        action(act, reason);
    }
    for i in 0..own().dialog_count {
        arch::set_breakpoint(i, 0, 0);
    }
    for i in 0..4 {
        if g.watches[i].load(Acquire) != 0 {
            arch::set_watchpoint(i, 0, 0);
        }
    }
    if g.trigger_kind.load(Acquire) == 1 {
        let n = (((arch::id_aa64dfr0_el1() >> 12) & 15) + 1) as usize;
        arch::set_breakpoint(n - 1, 0, 0);
    }
    if let Some((index,_)) = vector { arch::set_breakpoint(index, 0, 0); }
    own().step = Some((f.pc(), 0, gdb::stepping()));
    f.spsr |= 1 << 21;
    gdb::hold_irqs(vm);
    arch::set_mdscr_el1(arch::mdscr_el1() | 1);
    arch::isb();
    true
}
fn finish_step(f: &mut Frame) {
    if let Some((pc, flags, was_gdb)) = own().step {
        if f.pc() != pc || esr::class(arch::esr_el2()) == esr::ec::STEP_LOW {
            own().step = None;
            let _ = flags;
            if !was_gdb {
                gdb::release_irqs();
                f.spsr &= !(1 << 21);
                arch::set_mdscr_el1(arch::mdscr_el1() & !1);
            }
            arm_watches();
        }
    }
}
fn va_pa(addr: u32) -> Option<u64> {
    let mmu = gdbstub::walk::Mmu {
        sctlr: arch::sctlr_el1() as u32,
        ttbcr: arch::tcr_el1() as u32,
        ttbr0: arch::ttbr0_el1() as u32,
        ttbr1: arch::ttbr1_el1() as u32,
    };
    let ipa = mmu
        .translate(addr, &mut |a| {
            guest_ram()
                .pa(a, 4, false)
                .ok()
                .map(|p| unsafe { (p as *const u32).read_volatile() })
        })
        .ok()?;
    guest_ram().pa(ipa, 1, false).ok()
}
fn word(addr: u32) -> Option<u32> {
    let mut bytes = [0;4];
    for (i,b) in bytes.iter_mut().enumerate() { *b = unsafe { (va_pa(addr.checked_add(i as u32)?)? as *const u8).read_volatile() }; }
    Some(u32::from_le_bytes(bytes))
}
fn undefined_pc(f: &Frame) -> u32 {
    let raw = arch::spsr_und() as u32;
    let saved = if matches!(raw & 31,0x10|0x11|0x12|0x13|0x17|0x1b|0x1f) {raw} else {own().last_cpsr};
    let pc = report::fault_pc(f, report::UNDEFINED, saved);
    if saved & 32 != 0 {
        let wide = pc.checked_sub(2).and_then(word).is_some_and(|v| (v & 0xf800) >= 0xe800);
        if wide { return pc.wrapping_sub(2); }
    }
    pc
}
fn expected_vfp(f: &Frame) -> bool {
    let Some(mut insn) = word(undefined_pc(f)) else { return false };
    let raw = arch::spsr_und() as u32;
    if (if raw & 31 == 0 { own().last_cpsr } else { raw }) & 32 != 0 { insn = insn.rotate_left(16); }
    // Only coprocessor 10/11 instructions with FP actually disabled qualify.
    insn & 0x0c000000 == 0x0c000000 && matches!((insn>>8)&15, 10|11)
        && (arch::cpacr_el1() & (15<<20) != 15<<20 || arch::fpexc32_el2() & (1<<30) == 0)
}
pub fn capture(vm: &Vm, f: &Frame, reason: u32) {
    let d = &slot().dump;
    if d.state.compare_exchange(0, 1, AcqRel, Acquire).is_err() {
        d.missed.fetch_add(1, Relaxed);
        return;
    }
    let b = unsafe { &mut *d.bytes.get() };
    let ticks = now();
    let mut out = report::Writer::new(b, vm.freq, ticks, guest().id.0 as u32, reason);
    let s = Snapshot::frame(f);
    let mut regs = [0u8; 244];
    for (chunk, v) in regs.chunks_exact_mut(4).zip(
        s.r.into_iter()
            .chain([s.cpsr])
            .chain(f.x.map(|v| v as u32))
            .chain([
                arch::sctlr_el1() as u32,
                arch::tcr_el1() as u32,
                arch::ttbr0_el1() as u32,
                arch::ttbr1_el1() as u32,
                arch::dacr32_el2() as u32,
                arch::vbar_el1() as u32,
                arch::esr_el1() as u32,
                arch::far_el1() as u32,
                arch::ifsr32_el2() as u32,
                (arch::far_el1() >> 32) as u32,
                arch::spsr_abt() as u32,
                arch::spsr_irq() as u32,
                arch::spsr_fiq() as u32,
            ]),
    ) {
        chunk.copy_from_slice(&v.to_le_bytes());
    }
    out.section(1, &regs);
    let mut range = [0u8; 264];
    let sp = s.r[13];
    range[..4].copy_from_slice(&sp.to_le_bytes());
    let mut n = 0;
    for i in 0..256 {
        if let Some(pa) = sp.checked_add(i as u32).and_then(va_pa) {
            range[8 + i] = unsafe { (pa as *const u8).read_volatile() };
            n += 1;
        } else {
            break;
        }
    }
    range[4..8].copy_from_slice(&(n as u32).to_le_bytes());
    out.section(2, &range[..8 + n]);
    // Preserve the operator's frozen trace as well as the live flight
    // recorder. Halving the PC tail keeps the worst-case report under 16 KiB.
    for (kind, head, capacity) in [(3, slot().events.head(), report::TRACE_TAIL), (4, slot().pcs.head(), 64), (11, slot().history.head(), report::TRACE_TAIL)] {
        for n in head.saturating_sub(capacity)..head {
            let r = match kind {
                3 => slot().events.get(n),
                4 => slot().pcs.get(n),
                _ => slot().history.get(n),
            };
            if let Some(r) = r {
                let mut bytes = [0; 32];
                r.encode(&mut bytes);
                out.section(kind, &bytes);
            }
        }
    }
    let mut ranges = [0u64; 6];
    for (out, r) in ranges[..4].iter_mut().zip(&slot().ranges) {
        *out = r.load(Acquire);
    }
    #[cfg(feature = "ic7610")]
    for (i, &(g, a, n)) in radio::DEBUG_RANGES.iter().enumerate() {
        if g == guest().id.0 as usize {
            ranges[4 + i] = a as u64 | ((n as u64) << 32);
        }
    }
    for packed in ranges {
        let addr = packed as u32;
        let len = ((packed >> 32) as usize).min(256);
        if len == 0 {
            continue;
        }
        range[..4].copy_from_slice(&addr.to_le_bytes());
        let mut n = 0;
        for i in 0..len {
            if let Some(pa) = addr.checked_add(i as u32).and_then(va_pa) {
                range[8 + i] = unsafe { (pa as *const u8).read_volatile() };
                n += 1;
            } else {
                break;
            }
        }
        range[4..8].copy_from_slice(&(n as u32).to_le_bytes());
        out.section(5, &range[..8 + n]);
    }
    // All saved program-status registers, native and EL2 fault equivalents.
    let saved = match f.spsr & 31 {
        vcpu::mode::UND => arch::spsr_und() as u32,
        vcpu::mode::ABT => arch::spsr_abt() as u32,
        _ => f.spsr as u32,
    };
    let fault_pc = if reason == report::UNDEFINED { undefined_pc(f) }
        else if reason == 10 { f.pc() } else { report::fault_pc(f, reason, saved) };
    out.words(7, &[arch::spsr_el1() as u32, arch::spsr_und() as u32,
        arch::esr_el2() as u32, arch::far_el2() as u32,
        arch::hpfar_el2() as u32, (arch::hpfar_el2() >> 32) as u32,
        fault_pc, saved]);
    let mut identity = [0;72];
    identity[..4].copy_from_slice(&1u32.to_le_bytes());
    let name = radio::NAME.as_bytes();
    identity[4..4+name.len().min(16)].copy_from_slice(&name[..name.len().min(16)]);
    identity[20..52].copy_from_slice(unsafe { IMAGE[guest().id.0 as usize].shared() });
    identity[52..60].copy_from_slice(&ticks.saturating_sub(BOOT.load(Acquire)).to_le_bytes());
    identity[60..68].copy_from_slice(&BOOT.load(Acquire).to_le_bytes());
    identity[68..72].copy_from_slice(&(core_id() as u32).to_le_bytes());
    out.section(8, &identity);
    // Unwind the interrupted mode too: ABT/UND stacks are often empty.
    // Some QEMU CPU models expose zero in SPSR_abt. Preserve that raw
    // value above; mark a stack selected from the last observed mode as
    // inferred (method bit 2) rather than inventing a saved status.
    let inferred = !matches!(saved & 31, 0x10|0x11|0x12|0x13|0x17|0x1b|0x1f);
    let stack_mode = if inferred { own().last_cpsr } else { saved };
    for mode in [f.spsr as u32, stack_mode].into_iter().take(if stack_mode & 31 == f.spsr as u32 & 31 { 1 } else { 2 }) {
        let sp = f.x[vcpu::x_index(mode as u64,13)] as u32;
        let fp = f.x[vcpu::x_index(mode as u64,if mode & 32 != 0 {7} else {11})] as u32;
        report::walk(sp, fp, word, |ret| {
            let addr = ret & !1;
            addr != 0 && va_pa(addr).is_some()
                && if ret & 1 != 0 {
                    addr.checked_sub(4).and_then(word).is_some_and(|v|
                        v & 0xf800 == 0xf000 && (v>>16)&0xc000 == 0xc000)
                } else { addr.checked_sub(4).and_then(word).is_some_and(|v|
                    v & 0x0f000000 == 0x0b000000 || v & 0xfe000000 == 0xfa000000 || v & 0x0ffffff0 == 0x012fff30) }
        }, |method,slot,ret| out.words(6, &[method | if inferred && mode == stack_mode { 4 } else { 0 },mode&31,slot,ret]));
    }
    // Freeze recent interrupt history from both owner cores into this report.
    // Ring reads tolerate an independently running peer and count omissions.
    let mut missing = 0u32;
    for peer in &wire::GUESTS[..wire::COUNT.load(Acquire)] {
        let head = peer.interrupts.head();
        for i in head.saturating_sub(report::IRQ_TAIL)..head {
            if let Some(r) = peer.interrupts.get(i) {
                let mut bytes = [0;32]; r.encode(&mut bytes); out.section(9, &bytes);
            } else { missing += 1; }
        }
    }
    out.words(10, &[report::TRACE_TAIL as u32, report::IRQ_TAIL as u32, missing]);
    d.len.store(out.bytes().len(), Relaxed);
    let id = guest().id.0 as usize;
    let seq = wire::crashes::next_sequence(id);
    d.sequence.store(seq, Relaxed);
    d.retained.store(wire::crashes::retain(id, seq, out.bytes()).is_ok(), Relaxed);
    d.state.store(2, Release);
    #[cfg(feature = "qemu")]
    unsafe { core::arch::asm!("dsb ishst", "sev", options(nostack, preserves_flags)); }
}

pub fn fatal(vm: &Vm, f: &Frame) {
    if own().fault_mode == 0 {
        capture(vm, f, if esr::class(arch::esr_el2()) == esr::ec::IABT_LOW { report::PREFETCH } else { report::DATA });
    }
    let until = now() + vm.freq * 5;
    while slot().dump.state.load(Acquire) != 0 && now() < until {
        watchdog::arm(15);
        core::hint::spin_loop();
    }
}

#[cfg(feature="crash-selftest")]
pub fn selftest_hvc(vm: &mut Vm, f: &mut Frame, syndrome: u64) -> bool {
    macro_rules! println { ($($a:tt)*) => { host::uart::print_line(format_args!($($a)*)) }; }
    let Trap::Hvc(imm) = esr::decode(syndrome) else { return false };
    match imm {
        0xcafe => {
            // An EL2 boundary after the tiny guest sets VBAR: use the same
            // vector arming as a normal exit, before the forced abort.
            arm_watches();
            wire::configure(wire::Command::Trace { range: None, seconds: 1, mask: (1<<6)|(1<<7) }, now()).unwrap();
            println!("crash-selftest: ready recovered={}", (0..2).filter(|&id| wire::crashes::with_retained(id, |_| ()).is_ok()).count());
            // HVC's preferred return address already follows the instruction.
        }
        0xcaff => {
            finish_step(f);
            let id = wire::crashes::LATEST.load(Acquire) as u64;
            wire::crashes::with_retained(id, |bytes| {
                assert_eq!(u32::from_le_bytes(bytes[28..32].try_into().unwrap()), report::DATA);
                println!("crash-selftest: report bytes={} crc={:08x}", bytes.len(), crc32::update(0,&bytes));
                for chunk in bytes.chunks(32) {
                    let mut line = heapless_line(); for b in chunk { let _ = write!(line,"{b:02x}"); }
                    println!("crash-selftest: data {}",line.as_str());
                }
                println!("crash-selftest: PASS");
            }).expect("selftest retained report"); loop { watchdog::arm(15); core::hint::spin_loop(); }
        }
        _ => return false,
    }
    let _ = vm;
    true
}

/// Hash the exact decompressed CPU program at handover, never a version name
/// or a container CRC. No private addresses exist in this binary.
pub fn dialog_image(image: &[u8], base: u32) {
    let hash = hv_core::sha256::digest(image);
    let (entries, mut count) = wire::dialog_table().select(guest().id.0, hash);
    // Three vector breakpoints and one PC trigger share the bank with dialogs.
    let available = bp_count().saturating_sub(4);
    for i in 0..own().dialog_count {
        arch::set_breakpoint(i, 0, 0);
    }
    let invalid = count > available
        || (count != 0 && gdb::attached())
        || entries[..count]
            .iter()
            .any(|e| (e.pc & !1).wrapping_sub(base) as usize >= image.len());
    if invalid {
        wire::CONFIG_ERROR.store(true, Release);
        count = 0;
    }
    own().dialogs = entries;
    own().dialog_count = count;
    arm_dialogs();
    // Always visible even if trace collection is disabled. An invalid table
    // reports UINT_MAX rather than an apparent successful zero-watch match.
    let status = if invalid { u32::MAX } else { count as u32 };
    for (i, bytes) in hash.chunks_exact(4).enumerate() {
        dialog_event(
            now(),
            23,
            0,
            i as u32,
            u32::from_le_bytes(bytes.try_into().unwrap()),
            status,
            0,
        );
    }
}
pub fn dialog_active() -> bool {
    own().dialog_count != 0
}
fn arm_dialogs() {
    if own().step.is_some() {
        return;
    }
    let count = own().dialog_count;
    for (i, e) in own().dialogs[..count].iter().enumerate() {
        let bas = if e.pc & 1 != 0 {
            3u64 << (e.pc & 2)
        } else {
            15
        };
        arch::set_breakpoint(i, (e.pc & !3) as u64, (bas << 5) | (3 << 1) | 1);
    }
    arch::isb();
}
fn dialog_event(ticks: u64, kind: u8, pc: u32, addr: u32, value: u32, extra: u32, width: u8) {
    slot().events.push(Record {
        ticks,
        kind,
        pc,
        addr,
        value,
        extra,
        width,
        guest: guest().id.0,
        core: core_id(),
    });
}
fn read_dialog_word(addr: u32, width: u8) -> Option<u32> {
    let mut value = 0;
    for i in 0..width {
        let a = addr.checked_add(i as u32)?;
        // Walk stage 1, then require normal backed memory through GuestRam.
        let pa = va_pa(a)?;
        value |= (unsafe { (pa as *const u8).read_volatile() } as u32) << (8 * i);
    }
    Some(value)
}
fn dialog_hit(vm: &Vm, f: &Frame, e: hv_core::errwatch::Entry) {
    let t = now();
    let s = Snapshot::frame(f);
    dialog_event(t, 20, f.pc(), s.r[14], s.cpsr, 0, 0);
    for (i, v) in s.r.into_iter().enumerate() {
        dialog_event(t, 21, f.pc(), i as u32, v, 0, 4);
    }
    let (chain, n) = hv_core::errwatch::callers_arm(s.r[14], s.r[13], |a| read_dialog_word(a, 4));
    for (i, v) in chain[..n].iter().enumerate() {
        dialog_event(t, 22, f.pc(), i as u32, *v, 0, 4);
    }
    if e.width != 0 {
        let v = read_dialog_word(e.variable, e.width);
        dialog_event(
            t,
            24,
            f.pc(),
            e.variable,
            v.unwrap_or(0),
            v.is_some() as u32,
            e.width,
        );
    }
    capture(vm, f, 11);
}

/// Instruction capture yields to the diagnostic single-step owner.
pub fn stepping() -> bool { own().step.is_some() }
