//! IC-7610 option B. No shared host endpoints: SUB owns only its machine,
//! trap stack and LCD producer. Main owns controls/network/storage/watchdog.
use super::*;
macro_rules! println { ($($a:tt)*) => { host::uart::print_line(format_args!($($a)*)) }; }
use hv_core::stage2::SharedPages;
use hv_core::guestclock::CpuTime;
#[cfg(all(feature = "qemu", not(feature = "snapshot")))]
mod execution {
    use super::*;
    use hv_core::guestclock::CycleCredit;
    static HZ: core::sync::atomic::AtomicU64 = core::sync::atomic::AtomicU64::new(0);
    struct Counter(UnsafeCell<Option<CycleCredit>>);
    // Each element is touched exclusively by its guest's owner core.
    unsafe impl Sync for Counter {}
    static COUNTERS: [Counter; 2] = [const { Counter(UnsafeCell::new(None)) }; 2];
    fn cycles() -> u64 {
        let c;
        unsafe { core::arch::asm!("isb", "mrs {}, pmccntr_el0", out(reg) c, options(nostack)); }
        c
    }
    pub fn rate(hz: u64) { HZ.store(hz, core::sync::atomic::Ordering::Release); }
    pub fn prepare() {
        let counter = unsafe { &mut *COUNTERS[guest().id.0 as usize].0.get() };
        if counter.is_some() { return; }
        arch::set_pmcr_el0(arch::pmcr_el0() | 1 | (1 << 2) | (1 << 6));
        // NSH clear excludes EL2, including the entire exception entry/exit.
        unsafe { core::arch::asm!("msr pmccfiltr_el0, xzr", "msr pmcntenset_el0, {}", "isb",
            in(reg) 1u64 << 31, options(nostack)); }
        *counter = Some(CycleCredit::new(cycles(), arch::cntfrq_el0(),
            HZ.load(core::sync::atomic::Ordering::Acquire)));
    }
    pub fn sample() -> u64 {
        unsafe { (&mut *COUNTERS[guest().id.0 as usize].0.get()).as_mut().map_or(0, |c| c.sample(cycles())) }
    }
}
#[cfg(all(feature = "qemu", not(feature = "snapshot")))]
pub fn execution_rate(hz: u64) { execution::rate(hz); }
#[cfg(all(feature = "qemu", not(feature = "snapshot")))]
pub fn debugging() -> bool {
    #[cfg(feature = "gdb")] { gdb::attached() }
    #[cfg(not(feature = "gdb"))] { false }
}

/// An attached debugger must be able to reach both owner-core RPC loops,
/// including when one CPU alone is being stepped. Its stopped owner remains
/// Emulating, freezing the shared clock until both guests continue.
#[cfg(all(feature = "qemu", feature = "gdb", not(feature = "snapshot")))]
pub fn debugger_changed() {
    unsafe { core::arch::asm!("dsb ishst", "sev", options(nostack, preserves_flags)); }
}

pub fn cpu_time(state: CpuTime) {
    #[cfg(all(feature = "qemu", not(feature = "snapshot")))]
    unsafe {
        let clock = context::RADIO_CLOCK.shared();
        if state == CpuTime::Emulating {
            clock.exit(guest().id.0 as usize, execution::sample(), now());
        } else { clock.cpu(guest().id.0 as usize, state, now()); }
    }
    #[cfg(any(not(feature = "qemu"), feature = "snapshot"))] let _ = state;
}
pub fn idle_cpu(vm: &Vm) {
    #[cfg(all(feature = "qemu", not(feature = "snapshot")))]
    unsafe {
        context::RADIO_CLOCK.shared().idle(guest().id.0 as usize,
            vm.board.next_event_ns().unwrap_or(u64::MAX), now());
    }
    #[cfg(any(not(feature = "qemu"), feature = "snapshot"))]
    { let _ = vm; cpu_time(CpuTime::Idle); }
}
pub struct Emulation;
impl Emulation {
    pub fn enter() -> Self {
        emulate();
        Self
    }
}
// Each board callback owns private device state. Shared CS2 remains ordinary
// coherent guest RAM, with the firmware's own mailbox publication protocol.
// Each CPU excludes its own host work; their minimum supplies radio time.
// No host SGI or event broadcast is needed per access.
pub fn emulate() { cpu_time(CpuTime::Emulating); }
pub fn resume_cpu() {
    #[cfg(all(feature = "qemu", not(feature = "snapshot")))] execution::prepare();
    cpu_time(CpuTime::Running);
}
impl Drop for Emulation {
    fn drop(&mut self) {
        resume_cpu();
        #[cfg(all(feature = "qemu", not(feature = "snapshot")))]
        {
            let vm = unsafe { guest().vm.get() };
            arm_timer(vm);
            vm.checkpoint.resumed();
        }
    }
}

#[cfg(feature = "stolen-time")]
compile_error!(
    "ic7610-dual needs standalone Pi 4 and a common clock without per-CPU stolen time"
);
#[cfg(all(feature = "rendering", not(feature = "panel2d")))]
compile_error!("ic7610-dual currently supports flat output/panel2d only");

// The Pi 4's free 0x0c000000..0x10000000 region; no other radio uses it.
// EL2 maps it Normal WB/inner-shareable, as both stage-2 roots do for CS2.
pub const RAM: usize = 0x0c00_0000;
pub const FLASH: usize = 0x0d00_0000;
pub const CS3: usize = 0x0e00_0000;
const HIGH: usize = CS3 + (8 << 20);
const MAILBOX: usize = HIGH + (64 << 10);
pub const EXT: &[(u32, u32)] = &[(0x0c00_0000, 8 << 20), (0xffff_0000, 64 << 10)];
const _: () = assert!(RAM + (10 << 20) <= FLASH && FLASH + (16 << 20) <= CS3);
const _: () = assert!(MAILBOX + (64 << 10) <= 0x1000_0000);
const _: () = {
    // Check the new allocation against every existing Pi 4 owner, without
    // changing any other profile's host map or linked data.
    let start = RAM;
    let end = MAILBOX + (64 << 10);
    let mut i = 0;
    while i < host::memmap::REGIONS.len() {
        let r = &host::memmap::REGIONS[i].1;
        assert!(end <= r.start || r.end <= start);
        i += 1;
    }
};
const PAGES: [u64; 16] = {
    let mut p = [0; 16];
    let mut i = 0;
    while i < 16 {
        p[i] = (MAILBOX + i * 4096) as u64;
        i += 1;
    }
    p
};
static SHARED: Global<[SharedPages<'static>; 1]> = Global::new();
struct Monitor {
    next: u64,
    paint: u8,
    acks: u32,
    halted: bool,
    parked_since: Option<u64>,
    parked_reported: bool,
}
static MONITOR: Global<Monitor> = Global::new();
#[cfg(all(feature = "qemu", not(feature = "snapshot")))]
static MAIN_STATUS_NEXT: core::sync::atomic::AtomicU64 = core::sync::atomic::AtomicU64::new(0);
#[repr(C, align(16))]
struct Stack([u8; 256 << 10]);
static mut STACK: Stack = Stack([0; 256 << 10]);

pub unsafe fn init_shared() {
    unsafe { SHARED.init([SharedPages::new(0x0800_0000, &PAGES).unwrap()]) };
}
pub fn shared() -> &'static [SharedPages<'static>] {
    unsafe { SHARED.shared() }
}

pub fn prepare(aux: &[&'static [u8]], freq: u64) {
    // AUXF expands into erased 16 MiB slots; its slices deliberately keep
    // that part size for existing radios. D2 1.44/1.45 is 1,908,076 bytes.
    const PROGRAM_LEN: usize = 1_908_076;
    let Some(program) = aux[0].get(..PROGRAM_LEN) else {
        halt("ic7610-dual needs AUXF 0=domain2_main.bin");
    };
    if aux[0][PROGRAM_LEN..].iter().any(|&b| b != 0xff) || aux[1].len() < 8 << 20 {
        halt("ic7610-dual needs AUXF 0=domain2_main.bin, 1=8 MiB fallback resource flash");
    }
    #[cfg(feature="pidebug")] debug::image(1, program);
    #[cfg(feature="net")]
    {
        bcm2710_net::rtos::register(1,0x2000_0000,RAM as usize,10 << 20);
        bcm2710_net::rtos::verify(1,0x2000_5000,program);
    }
    unsafe {
        MONITOR.init(Monitor {
            next: 0,
            paint: 0,
            acks: 0,
            halted: false,
            parked_since: None,
            parked_reported: false,
        });
        context::init_guest1();
        context::install(&context::CORE1);
        let bottom = &raw const STACK as usize;
        *context::current().stack.get() = Some(context::StackBounds {
            bottom,
            top: bottom + core::mem::size_of::<Stack>(),
        });
        core::ptr::write_bytes(RAM as *mut u8, 0, 10 << 20);
        core::ptr::copy_nonoverlapping(program.as_ptr(), (RAM + 0x5000) as *mut u8, program.len());
        core::ptr::write_bytes(FLASH as *mut u8, 0xff, 16 << 20);
        core::ptr::copy_nonoverlapping(aux[1].as_ptr(), FLASH as *mut u8, 8 << 20);
        core::ptr::write_bytes(CS3 as *mut u8, 0, (8 << 20) + (128 << 10));
        guest().s2.init(stage2::Tables::new());
    }
    let s2 = unsafe { guest().s2.get() };
    let rw = Attr {
        mem: Mem::Normal,
        write: true,
        no_exec: false,
    };
    let nx = Attr {
        no_exec: true,
        ..rw
    };
    let ro = Attr { write: false, ..nx };
    s2.map(0x2000_0000, RAM as u64, 10 << 20, rw)
        .unwrap_or_else(|e| halt(e));
    s2.map(0x1800_0000, FLASH as u64, 16 << 20, ro)
        .unwrap_or_else(|e| halt(e));
    s2.map(0x0c00_0000, CS3 as u64, 8 << 20, nx)
        .unwrap_or_else(|e| halt(e));
    for i in 0..16 {
        s2.map_page(0xffff_0000 + i * 4096, HIGH as u64 + i * 4096, nx)
            .unwrap_or_else(|e| halt(e));
    }
    lr::map(s2).unwrap_or_else(|e| halt(e));
    shared()[0]
        .map_into(unsafe { context::GUEST0.shared().s2.get() }, s2)
        .unwrap_or_else(|e| halt(e));
    for (pa, len) in [
        (RAM, 10 << 20),
        (FLASH, 16 << 20),
        (CS3, (8 << 20) + (128 << 10)),
    ] {
        arch::dc_civac_range(pa as u64, len);
    }
    arch::dc_civac_range(s2.l1_addr(), core::mem::size_of::<stage2::Tables>() as u64);
    unsafe {
        guest().vm.init(Vm {
            board: radio::board::Board::new_display(),
            cp15: Cp15::new(rza1::CORTEX_A9_R3P0),
            stats: Stats::new(),
            phase: Phase::Main,
            freq,
            t_entry: 0,
            t_main: 0,
            traps_base: 0,
            base_logged: 0,
            t_last_mmio: 0,
            unknown: [Unknown {
                page: 0,
                first: 0,
                reads: 0,
                writes: 0,
                first_pc: 0,
                last_t: 0,
                last_pc: 0,
                last: 0,
            }; 64],
            n_unknown: 0,
            ext_abort: None,
            ext_aborts: 0,
            pcs: [0; 64],
            n_pcs: 0,
            zrst: 0,
            first_gic: None,
            first_timer: None,
            body_len: program.len() as u32,
            clock: GuestClock::new(
                freq,
                if cfg!(feature = "stolen-time") {
                    freq * MAX_DEBT_MS / 1000
                } else {
                    0
                },
            ),
            vg_charged: 0,
            compose_ticks: 0,
            asleep: false,
            next_tick: 0,
            #[cfg(all(feature = "qemu", not(feature = "snapshot")))]
            checkpoint: hv_core::guestclock::Checkpoint::new(),
            dev_ns: u64::MAX,
            hcr: 0,
            mmio_n: 0,
            mmio_ticks: 0,
            idles: 0,
            idle_ticks: 0,
            acks: [(0, 0, 0); 32],
            first_ack: None,
            probes: [Probe {
                addr: 0,
                name: "",
                first: 0,
                last: 0,
                hits: 0,
                armed: false,
            }; 6],
            n_probes: 0,
            emulated: 0,
            fast_n: 0,
            fast_gic: [(0, 0); 2],
            #[cfg(feature = "fast-check")]
            check: (0, 0, 0),
            #[cfg(feature = "fast-check")]
            check_rng: 1,
            #[cfg(feature = "fast-check")]
            cpacr_check: (0, 0, 0),
            #[cfg(feature = "fast-check")]
            cpacr_checked: 0,
            fast_ticks: 0,
            by_dev: [("", 0, 0); 24],
            by_dev_last: [0; 2],
            lcd: None,
            lcd_ticks: 0,
            lcd_first_drawn: None,
            lcd_dumps: 0,
            lcd_hash: [0; LCD_STRIPES],
            lcd_stripe: 0,
            lcd_row: 0,
            lcd_composed: 0,
            lcd_slice_max: 0,
            lcd_changed: None,
            lcd_changes: 0,
            ticks_per_s: [(0, 0); SECONDS_LOGGED],
            el2_per_s: [(0, 0, 0); SECONDS_LOGGED],
            vg_per_s: [0; SECONDS_LOGGED],
            debt_per_s: [0; SECONDS_LOGGED],
            recent: [(0, 0); 64],
            n_recent: 0,
            timer_n: 0,
            timer_ticks: 0,
            maintenance: 0,
            ram_code: true,
            bench_t0: 0,
            bench_ns: 0,
            timer_max: 0,
            access_max: (0, ""),
            long: [[0; 2]; 3],
            long_access_dev: "",
            culprits: [("", 0, 0, 0, 0); 12],
            hk_worst: (0, ""),
            hk_last: 0,
            vg_n: 0,
            vg_ticks: 0,
            fpctl: Fpctl::receive_only(),
            #[cfg(feature = "qemu-civ")]
            civ_console: crate::qemu_civ::Console::new(),
            input_lines: 0,
            input_errors: 0,
            input_log: [(0, [0; input::spsc::LINE], 0, false); INPUT_LOG],
            vg_max: 0,
            crash_watch: hv_core::crash::Watch::default(), #[cfg(feature = "ic9700")] ohs_handover: Default::default(), #[cfg(feature = "ic9700")] ohs_dma_reported: false,
        })
    };
    #[cfg(feature = "snapshot")] crate::snapshot::bind_peer_flash();
    let vm = unsafe { guest().vm.get() };
    vm.board.set_command_tick(cfg!(feature = "ic7610-command-tick"), 0);
    board_setup(vm);
    let mut frame = Frame::reset(0x2000_5040, vcpu::mode::SVC);
    frame.x[19] = 0xffff_fff0;
    unsafe {
        guest().entry.init(frame);
        context::install(&context::CORE0);
    }
    arch::dc_civac_range(
        unsafe { guest().s2.shared() }.l1_addr(),
        core::mem::size_of::<stage2::Tables>() as u64,
    );
    println!("icom-hv: SUB private RAM/flash/CS3/high RAM; VMID 2; 16 shared CS2 pages RW/XN");
}

pub fn start() {
    let top = &raw const STACK as usize + core::mem::size_of::<Stack>();
    // Main has finished programming the distributor before core 1 touches
    // its banked CPU/vGIC interfaces. smp::start cleans the spin-table and
    // start record before SEV; both cores then use one coherent EL2 map.
    unsafe { host::smp::start(1, top, core_main, 0) }
        .unwrap_or_else(|_| halt("SUB core 1 did not start"));
    #[cfg(feature = "ic7610-seeded")]
    seeded();
}

extern "C" fn core_main(_: u64) -> ! {
    unsafe {
        context::install(&context::CORE1);
        unsafe extern "C" {
            static el2_vectors: u8;
        }
        core::arch::asm!("msr vbar_el2, {}", "isb", in(reg) &raw const el2_vectors, options(nostack));
    }
    let vm = unsafe { guest().vm.get() };
    reset_cpu(vm);
    arch::set_vbar_el1(0x2000_5000);
    arch::set_vpidr_el2(vm.cp15.id.midr as u64);
    arch::set_vmpidr_el2(vm.cp15.id.mpidr as u64); // independent uniprocessor
    arch::set_hstr_el2(0);
    arch::set_cptr_el2(0x33ff | 1 << 31); // native VFP, synchronized CPACR
    let mdcr = (1 << 11) | (1 << 10) | (1 << 9) | (1 << 8);
    #[cfg(all(feature = "qemu", not(feature = "snapshot")))]
    let mdcr = mdcr | (1 << 6) | (1 << 5); // keep the owner's timing PMU private
    arch::set_mdcr_el2(mdcr);
    arch::debug_unlock();
    arch::set_mdscr_el1(if cfg!(feature="gdb"){1<<15}else{0});
    arch::set_cnthctl_el2(0);
    arch::set_vtcr_el2(stage2::VTCR);
    arch::set_vttbr_el2(guest().vmid.vttbr(unsafe { guest().s2.shared() }));
    vm.hcr = hcr::VM
        | hcr::SWIO
        | hcr::DC
        | hcr::FMO
        | hcr::IMO
        | hcr::AMO
        | hcr::TWI
        | hcr::TWE
        | hcr::TID0
        | hcr::TID1
        | hcr::TID3
        | hcr::TSC
        | hcr::TIDCP
        | hcr::TACR
        | hcr::BSU_IS
        | hcr::FB;
    arch::set_hcr_el2(vm.hcr);
    arch::isb();
    arch::tlbi_guest_all();
    arch::ic_iallu();
    irq::init(); // core 1's banked PPIs + CPU interface; distributor already on
    lr::start(vm); // core 1's GICH and software LR bookkeeping
    vm.t_entry = unsafe { context::EPOCH.shared().ticks() };
    vm.t_main = now();
    vm.clock = GuestClock::from_epoch(unsafe { *context::EPOCH.shared() }, 0);
    vm.next_tick = now() + vm.freq / TICK_HZ;
    #[cfg(feature = "snapshot")] crate::snapshot::start_peer(vm);
    arm_timer(vm);
    #[cfg(feature = "ic7610-gate-trace")] ic7610_diag::protect();
    #[cfg(feature="pidebug")]
    {
        debug::boot_wait(vm);
        let image = unsafe { core::slice::from_raw_parts((RAM + 0x5000) as *const u8, vm.body_len as usize) };
        debug::dialog_image(image, rza1::map::RAM_BASE + 0x5000);
        debug::arm_watches();
    }
    #[cfg(feature="itrace")] itrace::resume(unsafe {guest().entry.get()},true);
    arch::set_cnthp_ctl_el2(1);
    crate::boottimes::mark(cardstore::boots::GUEST,now());
    println!("icom-hv: SUB entering core 1 at 0x20005040, VBAR 0x20005000");
    resume_cpu();
    #[cfg(all(feature = "qemu", not(feature = "snapshot")))]
    arm_timer(vm);
    unsafe {
        enter_guest(
            guest().entry.ptr(),
            (*context::current().stack.get()).unwrap().top,
        )
    }
}

pub fn trap(f: &mut Frame, k: u64, physical: Option<(irq::Irq, u32)>) {
    let vm = unsafe { guest().vm.get() };
    // As on Main, a GIC access changes no device deadline. Keep the
    // observe/flush handshake but avoid a board service pass per access.
    if !cfg!(feature="pidebug") && k == kind::GUEST_SYNC && fast_gic(vm, f) {
        return;
    }
    lr::observe(vm);
    if f.pc() == 0x20061268 && !unsafe { MONITOR.get() }.halted {
        unsafe { MONITOR.get() }.halted = true;
        let far = arch::far_el1();
        println!(
            "icom-hv: SUB halt PC {:#x} CPSR {:#x} LR {:#x} r0 {:#x} r4 {:#x} SCTLR {:#x}",
            f.pc(),
            f.spsr,
            f.reg(vcpu::x_index(f.spsr, 14) as u8),
            f.reg(0),
            f.reg(4),
            arch::sctlr_el1()
        );
        println!(
            "icom-hv: SUB DFSR {:#x} DFAR {:#x} IFSR {:#x} IFAR {:#x} LR_abt {:#x} SPSR_abt {:#x}",
            arch::esr_el1(),
            far as u32,
            arch::ifsr32_el2(),
            far >> 32,
            f.reg(20),
            arch::spsr_abt()
        );
        queue_report(vm);
    }
    match k {
        kind::GUEST_SYNC => match esr::decode(arch::esr_el2()) {
            Trap::Wfi | Trap::Wfe => {
                f.skip(esr::il32(arch::esr_el2()));
                while !lr::flush(vm) {
                    // Return through hv_trap so no VM borrow survives the
                    // snapshot rendezvous. WFI/WFE may wake spuriously.
                    #[cfg(feature = "snapshot")]
                    if crate::snapshot::peer_requested() { break; }
                    #[cfg(feature="pidebug")] debug::sleeping(vm,f);
                    #[cfg(feature="itrace")] itrace::waiting(f);
                    #[cfg(feature="gdb")] gdb::exit(vm,f,true);
                    idle_cpu(vm);
                    arm_timer(vm);
                    arch::wfi();
                    #[cfg(all(feature = "qemu", not(feature = "snapshot")))]
                    { let (_, raw) = irq::take(); irq::done(raw); vm.checkpoint.serviced(); }
                    emulate();
                    service(vm);
                }
            }
            _ => guest_sync(vm, f),
        },
        kind::GUEST_IRQ | kind::GUEST_FIQ => {
            let (what, raw) = physical.unwrap_or_else(irq::take);
            if matches!(what, irq::Irq::Timer) { hv_core::perf::timer(); }
            #[cfg(feature="pidebug")] debug::interrupt(12, f.pc(), raw as u32 & 1023, raw as u32);
            #[cfg(feature="pidebug")] if let irq::Irq::Other(src)=what{debug::event(11,f.pc(),src,0,0);}
            if matches!(what, irq::Irq::Maintenance) { vm.maintenance += 1; }
            service(vm);
            irq::done(raw);
        }
        _ => halt("SUB exception outside guest sync/IRQ"),
    }
    service(vm);
    lr::flush(vm);
    #[cfg(feature="pidebug")] debug::poll(vm,f,false);
    #[cfg(feature="itrace")] itrace::resume(f,false);
    #[cfg(feature="gdb")] gdb::exit(vm,f,matches!(k,kind::GUEST_IRQ|kind::GUEST_FIQ));
}
/// D2 1.44/1.45 diagnostics only; never change queue or peer-owned RAM.
fn queue_report(vm: &mut Vm) {
    let header = unsafe { ((RAM + 0x269f48) as *const u32).read_volatile() };
    let bytes = header.to_le_bytes();
    println!(
        "icom-hv: SUB ring 0x20269f48 bytes {:02x} {:02x} {:02x} {:02x} (head, tail, count, capacity)",
        bytes[0], bytes[1], bytes[2], bytes[3]
    );
    println!("icom-hv: SUB GIC {}", vm.board.soc.gic.state());
    ic7610_diag::interrupts(vm, "SUB");
    ic7610_diag::handshake("SUB");
    #[cfg(feature = "ic7610-gate-trace")] ic7610_diag::trace_report("SUB");
    // Full distributor bitmaps, including disabled pending lines. GICV's
    // CPU mask/active state lives in hardware, not the model's CPU fields.
    for word in 0..19 {
        let gic = &mut vm.board.soc.gic;
        let enabled = gic.dist_read(0x100 + word * 4, 4);
        let pending = gic.dist_read(0x200 + word * 4, 4);
        let active = gic.dist_read(0x300 + word * 4, 4);
        if enabled | pending | active != 0 {
            println!(
                "icom-hv: SUB GIC IDs {}..{} enabled {enabled:#010x} pending {pending:#010x} active {active:#010x}",
                word * 32,
                word * 32 + 31
            );
        }
    }
    let ctx = Ctx {
        now_ns: guest_ns(vm, now()),
    };
    let mtu = &mut vm.board.soc.dev.mtu2;
    use hv_core::mmio::Device;
    for ch in 0..2 {
        let timer = &mut vm.board.soc.dev.ostm;
        let b = ch * rza1::ostm::CHANNEL_STRIDE;
        println!("icom-hv: SUB OSTM{ch} CMP {:#x} CNT {:#x} TE {} CTL {:#x}",
            timer.read(&ctx, b, 4), timer.read(&ctx, b + 4, 4),
            timer.read(&ctx, b + 0x10, 1), timer.read(&ctx, b + 0x20, 1));
    }
    let start = mtu.read(&ctx, 0x280, 1);
    let control = mtu.read(&ctx, 0x200, 1);
    let enable = mtu.read(&ctx, 0x208, 1);
    let status = mtu.read(&ctx, 0x22c, 1);
    let count = mtu.read(&ctx, 0x210, 2);
    let compare = mtu.read(&ctx, 0x218, 2);
    println!(
        "icom-hv: SUB MTU2 ch3 TSTR {start:#x} TCR {control:#x} TIER {enable:#x} TSR {status:#x} TCNT {count:#x} TGRA {compare:#x}"
    );
    // Retain the marker used by the smoke runner, after the complete report.
    println!("icom-hv: SUB ISR FIFO header {header:#010x}");
}

/// Owner-core samples for the native paired regression. Never modify RTOS
/// memory; an empty ring without advancing scheduler ticks is not progress.
#[cfg(all(feature = "qemu", not(feature = "snapshot")))]
pub fn main_status(vm: &Vm, f: &Frame, t: u64) {
    use core::sync::atomic::Ordering::Relaxed;
    let ns = guest_ns(vm, t);
    if ns < MAIN_STATUS_NEXT.load(Relaxed) { return; }
    MAIN_STATUS_NEXT.store(ns + 1_000_000_000, Relaxed);
    let mut ring = [0; 4];
    if guest_ram().read(0x20711350, &mut ring).is_ok() {
        let ticks = vm.acks.iter().find(|e| e.0 == 134).map_or(0, |e| e.1);
        let sgi = vm.acks.iter().find(|e| e.0 == 0).map_or(0, |e| e.1);
        println!("icom-hv: Main progress ns {ns}, PC {:#x}, tick134 {ticks}, ring {}/{}/{}/{}, sgi0 {sgi}",
                 f.pc(), ring[0], ring[1], ring[2], ring[3]);
        #[cfg(feature = "pidebug")] debug::status(ns);
    }
}
fn service(vm: &mut Vm) {
    hv_core::perf::timer_service();
    let t = now();
    let ctx = Ctx {
        now_ns: guest_ns(vm, t),
    };
    if vm.board.next_event_ns().is_some_and(|d| d <= ctx.now_ns) {
        #[cfg(feature="pidebug")] debug::event(6,arch::elr_el2() as u32,0,0,0);
        vm.board.run_due(&ctx, &mut guest_ram());
    }
    if vm.board.take_reset_request() {
        watchdog::reset();
    }
    let monitor = unsafe { MONITOR.get() };
    let paint = unsafe { ((MAILBOX + 0xa20) as *const u8).read_volatile() };
    if monitor.paint == 2 && paint == 0 {
        monitor.acks += 1;
        println!("icom-hv: SUB sampled paint ack {}", monitor.acks);
    }
    monitor.paint = paint;
    if ctx.now_ns >= monitor.next {
        // Sample alongside the one-second status line. A normally idle D2
        // services IRQs between WFE visits, so resetting at every ISR MMIO
        // exit would prevent the requested Pi diagnostic from ever firing.
        if (0x20061200..=0x20061270).contains(&arch::elr_el2()) {
            let since = *monitor.parked_since.get_or_insert(ctx.now_ns);
            if !monitor.parked_reported && ctx.now_ns.saturating_sub(since) > 1_000_000_000 {
                monitor.parked_reported = true;
                println!(
                    "icom-hv: SUB idle-range samples over 1 s PC {:#x}",
                    arch::elr_el2()
                );
                queue_report(vm);
            }
        } else {
            monitor.parked_since = None;
            monitor.parked_reported = false;
        }
        let ready = unsafe { ((MAILBOX + 0x54) as *const u8).read_volatile() };
        println!(
            "icom-hv: SUB ready {ready}, paint {paint}, sampled acks {}, PC {:#x}",
            monitor.acks,
            arch::elr_el2()
        );
        let ticks = vm.acks.iter().find(|e| e.0 == 134).map_or(0, |e| e.1);
        let ring = unsafe { ((RAM + 0x269f48) as *const u32).read_volatile() }.to_le_bytes();
        #[cfg(all(feature = "qemu", not(feature = "snapshot")))]
        let sgi = vm.acks.iter().find(|e| e.0 == 0).map_or(0, |e| e.1);
        println!("icom-hv: SUB tick134 {ticks}, ring count {}/{}", ring[2], ring[3]);
        #[cfg(feature = "ic7610-gate-trace")]
        ic7610_diag::scope_report(vm, "SUB", ctx.now_ns);
        #[cfg(all(feature = "qemu", not(feature = "snapshot")))]
        println!("icom-hv: SUB progress ns {}, PC {:#x}, tick134 {ticks}, ring {}/{}/{}/{}, sgi0 {sgi}",
                 ctx.now_ns, arch::elr_el2(), ring[0], ring[1], ring[2], ring[3]);
        #[cfg(all(feature = "qemu", feature = "pidebug"))] debug::status(ctx.now_ns);
        monitor.next = ctx.now_ns + 1_000_000_000;
    }
    if t >= vm.next_tick {
        #[cfg(feature = "rendering")]
        publish_lcd(vm);
        crate::boottimes::sample(vm,t);
        #[cfg(not(feature = "rendering"))]
        present_lcd(vm, t);
        vm.next_tick = t + vm.freq / TICK_HZ;
    }
    arm_timer(vm);
}

// Deliberately separate diagnostic profile: no Main guest runs and no peer
// writer is allowed when the paired profile is selected.
#[cfg(feature = "ic7610-seeded")]
fn seeded() -> ! {
    arch::set_cnthp_ctl_el2(0);
    // This producer is a host fixture, not a running Main CPU.
    cpu_time(CpuTime::Idle);
    use core::ptr::{read_volatile as rd, write_volatile as wr};
    let at = |off: usize| (MAILBOX + off) as *mut u8;
    let scope_config = || unsafe {
        // Fixture step 6: consumed rows alone do not enable mapping.
        for (off, value) in [
            (0xa28, 1),
            (0x1868, 1),
            (0x1869, 1),
            (0x187d, 1),
            (0x1882, 0),
        ] {
            wr(at(off), value);
        }
        // D2 1.44/1.45 previous scope-config snapshot. Match the
        // current packet before publish, avoiding config-changed
        // 0x8000/out-of-range. Do not seed history or task state.
        for off in [
            4, 0xe44, 0xe45, 0xe46, 0xe56, 0xe57, 0xe58, 0xe59, 0xe5a, 0xe5b, 0xe5c, 0xe90,
        ] {
            // Handoff copies current -> previous before importing CS2.
            wr((RAM + 0x240f4c + off) as *mut u8, rd(at(0xa24 + off)));
            wr((RAM + 0x241f18 + off) as *mut u8, rd(at(0xa24 + off)));
        }
    };
    let mut last_stage = 255;
    let mut bootstrap = false;
    let mut stage = 0;
    let mut ui = 0;
    let mut rows = 0;
    let mut next_row = 0;
    let mut next_ui = 1_000_000_000;
    loop {
        watchdog::arm(15);
        let ns = guest_ns(unsafe { guest().vm.shared() }, now());
        unsafe {
            match stage {
                0 => {
                    wr(at(0x48), 1);
                    stage = 1;
                }
                1 if rd(at(0x48)) == 0 => {
                    wr(at(0x48), 2);
                    stage = 2;
                }
                2 if rd(at(0x48)) == 0 => {
                    for (o, v) in [(0x4a, 1), (0x4b, 1), (0x50, 1)] {
                        wr(at(o), v);
                    }
                    wr(at(0x8c).cast::<u32>(), 0x7f);
                    stage = 3;
                }
                3 if rd(at(0x8c)) == 0 => {
                    wr(at(0x8c).cast::<u32>(), 0x40);
                    wr(at(0x9c).cast::<u16>(), 1);
                    stage = 4;
                }
                _ => {}
            }
            if stage == 4 && ns >= next_ui && rd(at(0xa20)) == 0 {
                let freq = if ui % 2 == 0 {
                    b"14074000"
                } else {
                    b"28555000"
                };
                for (i, &v) in freq.iter().enumerate() {
                    wr(at(0xbe8 + i), v);
                }
                wr(at(0xa24), 2);
                wr(at(0xa25), 3);
                for (i, &v) in b"07074000".iter().enumerate() {
                    wr(at(0xcac + i), v);
                }
                scope_config();
                core::arch::asm!("dsb ishst", options(nostack));
                wr(at(0xa20), if ui == 0 { 1 } else { 2 });
                bootstrap = ui == 0;
                wr(at(0x4c), 1);
                wr(at(0x4d), 1);
                ui += 1;
                next_ui = ns + 2_000_000_000;
                println!("icom-hv: seeded SUB UI publish {ui}");
            }
            if bootstrap && rd(at(0xa20)) == 0 {
                // Paint 1 initializes the UI snapshots; sync after that clear.
                scope_config();
                core::arch::asm!("dsb ishst", options(nostack));
                wr(at(0xa20), 2);
                wr(at(0x4c), 1);
                wr(at(0x4d), 1);
                bootstrap = false;
                println!("icom-hv: seeded initial paint 1 consumed; publish paint 2");
            }
            if ui != 0 && ns >= next_row && rd(at(0xb8)) == 0 {
                for i in 0..689 {
                    wr(at(0xba + i), (i + rows * 7) as u8);
                }
                for off in [0x36b, 0x373] {
                    wr(at(off), 1);
                    wr(at(off + 2), 0); // nonzero takes D2's history-reset branch
                }
                wr(at(0x37c), 1); // scope snapshot +0x2c4 enables processing
                wr(at(0x1882), 0);
                wr(at(0xb9), 1);
                core::arch::asm!("dsb ishst", options(nostack));
                wr(at(0xb8), 1);
                wr(at(0x4c), 1);
                wr(at(0x4d), 1);
                rows += 1;
                next_row = ns + 20_000_000;
            }
        }
        if stage != last_stage {
            println!("icom-hv: seeded CS2 stage {stage}");
            last_stage = stage;
        }
        core::hint::spin_loop();
    }
}

// A one-guest warm reset would invalidate the peer protocol and epoch.
pub fn reset_together() -> bool {
    true
}

/// Translate every live VDC5 plane through SUB's descriptor, including CS3.
#[cfg(feature = "rendering")]
pub fn publish_lcd(vm: &Vm) {
    let layers = gfx::compose::from_vdc5_mapped(
        &vm.board.soc.dev.vdc5.scanout(), (radio::LCD_WIDTH, radio::LCD_HEIGHT),
        |addr, len| guest().memory.pa(addr, len, false).ok().map(|p| p as usize),
        |plane| vm.board.soc.dev.vdc5_clut.colors(plane, vm.board.soc.dev.vdc5.clut_banks()[plane as usize]).as_ptr() as usize);
    gfx::share::LCD.publish(&layers);
}

#[cfg(all(feature = "panel2d", feature = "net"))]
pub fn headless() {
    if let Err(e) = crate::panel2d::start_headless() {
        println!("icom-hv: SUB readback worker not started: {e:?}");
    }
}

/// One producer owns all receive samples. HDMI, USB and TCP keep separate
/// consumers; backpressure on one cannot stall the other sinks.
struct ReceiveSpeaker;
static RECEIVE_SPEAKER: ReceiveSpeaker = ReceiveSpeaker;
impl hv_core::pcm::PcmSink for ReceiveSpeaker {
    fn push(&self, pcm: &[i16]) -> usize {
        if !pcm.is_empty() {crate::boottimes::mark(cardstore::boots::AUDIO,now());}
        use hv_core::pcm::PcmSink;
        #[cfg(feature = "usb-gadget")]
        { bcm2710_net::usb_gadget::BRIDGE.push(pcm); }
        { speaker().push(pcm); }
        #[cfg(feature = "rsba1")]
        { bcm2710_net::rsba1::AUDIO_RX.push(pcm); }
        pcm.len()
    }
}
/// Codec receive output has its own cursor, upstream of speaker AF/mixing.
struct ReceiveUsbAf;
static RECEIVE_USB_AF: ReceiveUsbAf = ReceiveUsbAf;
impl hv_core::pcm::PcmSink for ReceiveUsbAf {
    fn push(&self, pcm: &[i16]) -> usize {
        use hv_core::pcm::PcmSink;
        #[cfg(feature = "usb-audio")]
        { bcm2710_net::usb_audio::CodecSink.push(pcm); }
        #[cfg(feature = "net")]
        { crate::NETWORK_STREAM.push(pcm); }
        pcm.len()
    }
}
pub fn speaker_setup(vm: &mut Vm) {
    if vm.board.is_display() { return; }
    #[cfg(feature = "net")]
    bcm2710_net::links::AUDIO.configure(2);
    #[cfg(feature = "usb-audio")]
    bcm2710_net::usb_audio::STEREO.store(true, core::sync::atomic::Ordering::Relaxed);
    vm.board.set_speaker(&RECEIVE_SPEAKER);
    vm.board.set_usb_af(&RECEIVE_USB_AF);
}

/// Only before core 1 starts, or after its snapshot rendezvous has
/// acknowledged that no guest, DMA or borrowed model can touch CS2.
#[cfg(feature = "snapshot")]
pub fn snapshot_cs2() -> &'static mut [u8] {
    unsafe { core::slice::from_raw_parts_mut(MAILBOX as *mut u8, radio::board::CS2_SIZE) }
}
#[cfg(feature = "snapshot")]
pub fn snapshot_clean_cs2() {
    arch::dc_civac_range(MAILBOX as u64, radio::board::CS2_SIZE as u64);
}
