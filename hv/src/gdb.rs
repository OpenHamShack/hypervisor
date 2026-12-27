//! Multi-guest GDB. Core 0 owns the session and transport. Every Target
//! operation runs on the selected guest's owner core via a release/acquire
//! mailbox. Peer VM/CP15/FP state is never accessed from another core.
use crate::host::{uart, watchdog};
use crate::{Phase, Vm, now, us};
use bcm2710_net::links::{GDB, GDB_ATTN};
use core::{
    cell::UnsafeCell,
    fmt::Write,
    sync::atomic::{AtomicBool, AtomicU8, Ordering},
};
use gdbstub::{
    packet::Out,
    regs::Regs,
    stub::{Action, Kind, Session, Stop, Target},
    walk::{self, Mmu},
};
use hv_core::{
    arch::{self, hcr},
    esr,
    mmio::Ctx,
    vcpu::{self, Frame},
};
const SPSR_SS: u64 = 1 << 21;
const SPSR_IL: u64 = 1 << 20;
const MDSCR_SS: u64 = 1;
const MAX_BP: usize = 16;
const WAIT: bool = option_env!("ICOM_HV_GDB_WAIT").is_some();
const COUNT: usize = if cfg!(feature = "ic7610-dual") { 2 } else { 1 };
#[derive(Clone, Copy, PartialEq, Eq)]
enum Mode {
    Va,
    Pa,
}

#[derive(Clone, Copy)]
struct Slot {
    kind: Kind,
    addr: u32,
    size: u32,
}

/// What the debugger holds of the CPU and how it reads memory.
struct Hw {
    bps: [Option<Slot>; MAX_BP],
    wps: [Option<Slot>; MAX_BP],
    nbp: usize,
    nwp: usize,
    mode: Mode,
    mmio: bool,
    /// Halts, and the host time spent halted (the guest's clock stood
    /// still for all of it).
    halts: u32,
    halted_ticks: u64,
    longest_halt: u64,
}

struct Wire {
    gone: bool,
}

impl Out for Wire {
    fn put(&mut self, mut b: &[u8]) {
        let mut spins = 0u32;
        while !b.is_empty() && !self.gone {
            let n = GDB.from_radio.push(b);
            b = &b[n..];
            if n == 0 {
                if !GDB.is_connected() {
                    self.gone = true;
                }
                spins += 1;
                if spins.is_multiple_of(100_000) {
                    watchdog::arm(15);
                }
                core::hint::spin_loop();
            }
        }
    }
}

struct Local {
    hw: Hw,
    stepping: bool,
    step_from: u32,
    pet: u64,
    pending: Option<Stop>,
    paused: Option<u64>,
    initialized: bool,
    waited: bool,
}
#[derive(Clone, Copy)]
enum Request {
    None,
    Regs,
    SetRegs(Regs),
    Read(u32, usize),
    Write(u32, usize),
    Insert(Kind, u32, u32),
    Remove(Kind, u32, u32),
    Monitor(usize),
}
struct Payload {
    request: Request,
    regs: Regs,
    bytes: [u8; 4096],
    len: usize,
    ok: bool,
}
pub(super) struct State {
    // 0 idle, 1 request, 2 response. Only core 0 submits; owner executes.
    rpc: AtomicU8,
    payload: UnsafeCell<Payload>,
    // 0 detached, 1 run, 2 halt, 3 single step
    command: AtomicU8,
    stopped: AtomicBool,
    event: AtomicBool,
    reason: UnsafeCell<Stop>,
    local: UnsafeCell<Local>,
}
unsafe impl Sync for State {}
impl State {
    pub(super) const fn new() -> Self {
        Self {
            rpc: AtomicU8::new(0),
            payload: UnsafeCell::new(Payload {
                request: Request::None,
                regs: Regs {
                    r: [0; 16],
                    cpsr: 0,
                    d: [0; 32],
                    fpscr: 0,
                },
                bytes: [0; 4096],
                len: 0,
                ok: false,
            }),
            command: AtomicU8::new(0),
            stopped: AtomicBool::new(false),
            event: AtomicBool::new(false),
            reason: UnsafeCell::new(Stop::Attached),
            local: UnsafeCell::new(Local {
                hw: Hw {
                    bps: [None; MAX_BP],
                    wps: [None; MAX_BP],
                    nbp: 0,
                    nwp: 0,
                    mode: Mode::Va,
                    mmio: false,
                    halts: 0,
                    halted_ticks: 0,
                    longest_halt: 0,
                },
                stepping: false,
                step_from: 0,
                pet: 0,
                pending: None,
                paused: None,
                initialized: false,
                waited: false,
            }),
        }
    }
}
fn state(id: usize) -> &'static State {
    match id {
        0 => unsafe { &crate::context::GUEST0.shared().gdb },
        #[cfg(feature = "ic7610-dual")]
        1 => unsafe { &crate::context::GUEST1.shared().gdb },
        _ => unreachable!(),
    }
}
fn storage() -> &'static State {
    &crate::guest().gdb
}
static ACTIVE: AtomicBool = AtomicBool::new(false);
struct Coordinator {
    session: Session,
    selected: u32,
    resume: i64,
    seen: u32,
    interrupt: bool,
    awaiting: bool,
}
struct CoordinatorCell(UnsafeCell<Coordinator>);
unsafe impl Sync for CoordinatorCell {}
static COORD: CoordinatorCell = CoordinatorCell(UnsafeCell::new(Coordinator {
    session: Session::new(),
    selected: 1,
    resume: -1,
    seen: 0,
    interrupt: false,
    awaiting: false,
}));
pub fn attached() -> bool {
    ACTIVE.load(Ordering::Relaxed)
}
/// A caught IC-7300 hang waits for an ordinary GDB continue/detach.
/// The control/network worker remains live while the owner stops its clock.
#[cfg(feature = "ic7300")]
pub fn hang_stop() {
    ACTIVE.store(true, Ordering::Relaxed);
    storage().command.store(2, Ordering::Release);
    unsafe { (*storage().local.get()).pending = Some(Stop::Bkpt); }
}
pub fn stepping() -> bool {
    unsafe { (*storage().local.get()).stepping }
}

pub fn debug_exception(f: &Frame, syndrome: u64) {
    let l = unsafe { &mut *storage().local.get() };
    let stop = match esr::class(syndrome) {
        esr::ec::STEP_LOW => Stop::Step,
        esr::ec::WATCH_LOW => {
            let far = arch::far_el2() as u32;
            let w =
                l.hw.wps
                    .iter()
                    .flatten()
                    .find(|w| far.wrapping_sub(w.addr) < w.size);
            Stop::Watch {
                kind: w.map_or(Kind::Access, |w| w.kind),
                addr: w.map_or(far, |w| w.addr),
            }
        }
        esr::ec::BRK_LOW => Stop::Break {
            hw: l
                .hw
                .bps
                .iter()
                .flatten()
                .any(|b| b.addr & !1 == f.pc() && b.kind == Kind::Hw),
        },
        _ => Stop::Bkpt,
    };
    l.pending = Some(stop);
}
pub fn hold_irqs(vm: &mut Vm) {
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
pub fn release_irqs() {
    #[cfg(all(feature = "pi400", not(feature = "soft-vgic")))]
    {
        let p = (crate::host::gic::GICH + crate::host::gic::gich::HCR) as *const u32;
        let value = unsafe { p.read_volatile() };
        crate::host::gic::Gich::set_hcr(value | 1);
        arch::isb();
    }
}
fn clear_step(l: &mut Local, f: &mut Frame) {
    if l.stepping {
        release_irqs();
        arch::set_mdscr_el1(arch::mdscr_el1() & !MDSCR_SS);
        arch::isb();
    }
    f.spsr &= !SPSR_SS;
    l.stepping = false;
}
fn initialize(l: &mut Local) {
    arch::set_mdscr_el1(arch::mdscr_el1() | (1 << 15));
    let dfr = arch::id_aa64dfr0_el1();
    l.hw.nbp = (((dfr >> 12) & 15) as usize + 1).min(MAX_BP);
    l.hw.nwp = (((dfr >> 20) & 15) as usize + 1).min(MAX_BP);
    for i in 0..l.hw.nbp {
        arch::set_breakpoint(i, 0, 0);
    }
    for i in 0..l.hw.nwp {
        arch::set_watchpoint(i, 0, 0);
    }
    arch::isb();
    #[cfg(feature = "pidebug")]
    crate::debug::arm_watches();
    l.initialized = true;
}
fn unpause(vm: &mut Vm, l: &mut Local) {
    if let Some(t) = l.paused.take() {
        let dt = now() - t;
        #[cfg(not(all(feature = "ic7610-dual", feature = "qemu")))]
        { vm.clock.resume(now()); vm.crash_watch.pause(dt); }
        vm.t_entry += dt;
        if vm.phase == Phase::Main {
            vm.t_main += dt;
        }
        #[cfg(feature = "ic7300")] crate::timing::resume();
        l.hw.halted_ticks += dt;
        l.hw.longest_halt = l.hw.longest_halt.max(dt);
        crate::arm_timer(vm);
        crate::sync_vi(vm);
    }
}
/// Called in idle loops too: a guest blocked in WFE must still answer.
pub fn exit(vm: &mut Vm, f: &mut Frame, timer: bool) {
    let id = crate::guest().id.0 as usize;
    if !ACTIVE.load(Ordering::Relaxed) && !WAIT && storage().command.load(Ordering::Relaxed) == 0 {
        if id != 0 || !timer || !GDB_ATTN.load(Ordering::Relaxed) {
            return;
        }
    }
    loop {
        if id == 0 {
            coordinator(vm, f);
        }
        let s = storage();
        let l = unsafe { &mut *s.local.get() };
        let command = s.command.load(Ordering::Acquire);
        if command == 0 {
            if l.initialized {
                clear_step(l, f);
                for i in 0..l.hw.nbp {
                    arch::set_breakpoint(i, 0, 0);
                }
                for i in 0..l.hw.nwp {
                    arch::set_watchpoint(i, 0, 0);
                }
                l.hw.bps.fill(None);
                l.hw.wps.fill(None);
                l.initialized = false;
                #[cfg(feature = "pidebug")]
                crate::debug::arm_watches();
                for p in vm.probes[..vm.n_probes].iter_mut() {
                    p.armed = false;
                }
            }
            unpause(vm, l);
            s.stopped.store(false, Ordering::Release);
            if !(WAIT && !l.waited && vm.phase == Phase::Main) {
                break;
            }
            l.waited = true;
            s.command.store(2, Ordering::Release);
        } else if !l.initialized {
            initialize(l);
        }
        if let Some(stop) = l.pending.take() {
            clear_step(l, f);
            unsafe {
                *s.reason.get() = stop;
            }
            s.event.store(true, Ordering::Release);
            s.command.store(2, Ordering::Release);
        }
        if s.command.load(Ordering::Acquire) == 2 {
            if l.paused.is_none() {
                vm.clock.pause(now());
                #[cfg(feature = "ic7300")] crate::timing::pause(vm);
                l.paused = Some(now());
                l.hw.halts += 1;
                clear_step(l, f);
            }
            s.stopped.store(true, Ordering::Release);
            #[cfg(feature = "ic7300")] crate::timing::sample(vm);
        }
        if s.rpc.load(Ordering::Acquire) == 1 {
            execute(vm, f, l, unsafe { &mut *s.payload.get() });
            s.rpc.store(2, Ordering::Release);
        }
        match s.command.load(Ordering::Acquire) {
            1 | 3 => {
                unpause(vm, l);
                s.stopped.store(false, Ordering::Release);
                if s.command.swap(1, Ordering::AcqRel) == 3 {
                    arch::set_mdscr_el1(arch::mdscr_el1() | MDSCR_SS);
                    arch::isb();
                    f.spsr |= SPSR_SS;
                    l.stepping = true;
                    l.step_from = f.pc();
                } else if l.stepping && f.pc() != l.step_from {
                    f.spsr &= !SPSR_SS;
                }
                if l.stepping {
                    hold_irqs(vm);
                }
                break;
            }
            0 => continue,
            _ => {
                let t = now();
                if id == 0 && t >= l.pet {
                    l.pet = t + vm.freq / 10;
                    watchdog::arm(15);
                    while let Some(c) = uart::try_getc() {
                        vm.zrst = (vm.zrst << 8) | c as u32;
                        if vm.zrst == u32::from_be_bytes(*b"ZRST") {
                            watchdog::reset();
                        }
                    }
                }
                #[cfg(feature = "pidebug")]
                crate::debug::halted(vm, f);
                core::hint::spin_loop();
            }
        }
    }
}
fn execute(vm: &mut Vm, f: &mut Frame, l: &mut Local, p: &mut Payload) {
    let mut g = Guest {
        vm,
        f,
        hw: &mut l.hw,
    };
    p.ok = true;
    p.len = 0;
    match p.request {
        Request::Regs => p.regs = g.regs(),
        Request::SetRegs(r) => g.set_regs(&r),
        Request::Read(a, n) => {
            p.ok = g.read_mem(a, &mut p.bytes[..n]).is_ok();
            p.len = n;
        }
        Request::Write(a, n) => p.ok = g.write_mem(a, &p.bytes[..n]).is_ok(),
        Request::Insert(k, a, n) => p.ok = g.insert(k, a, n).is_ok(),
        Request::Remove(k, a, n) => p.ok = g.remove(k, a, n).is_ok(),
        Request::Monitor(n) => {
            let mut text = [0u8; 4096];
            text[..n].copy_from_slice(&p.bytes[..n]);
            struct Text<'a>(&'a mut [u8], usize);
            impl Write for Text<'_> {
                fn write_str(&mut self, s: &str) -> core::fmt::Result {
                    let n = s.len().min(self.0.len() - self.1);
                    self.0[self.1..self.1 + n].copy_from_slice(&s.as_bytes()[..n]);
                    self.1 += n;
                    Ok(())
                }
            }
            let mut out = Text(&mut p.bytes, 0);
            g.monitor(core::str::from_utf8(&text[..n]).unwrap_or("help"), &mut out);
            p.len = out.1;
        }
        Request::None => p.ok = false,
    }
}
struct Bridge<'a> {
    vm: &'a mut Vm,
    f: &'a mut Frame,
    selected: &'a mut u32,
    resume: &'a mut i64,
}
impl Bridge<'_> {
    fn rpc(&mut self, request: Request, input: &[u8]) -> Result<&'static Payload, ()> {
        let id = (*self.selected - 1) as usize;
        let s = state(id);
        if s.rpc.load(Ordering::Acquire) != 0
            || input.len() > 4096
            || matches!(request,Request::Read(_,n)|Request::Write(_,n)|Request::Monitor(n) if n>4096)
        {
            return Err(());
        }
        // Debugger register/memory mutations require an explicitly halted guest.
        if id != 0 && !s.stopped.load(Ordering::Acquire) {
            return Err(());
        }
        {
            let p = unsafe { &mut *s.payload.get() };
            p.request = request;
            p.bytes[..input.len()].copy_from_slice(input);
        }
        if id == 0 {
            execute(self.vm, self.f, unsafe { &mut *s.local.get() }, unsafe {
                &mut *s.payload.get()
            });
        } else {
            s.rpc.store(1, Ordering::Release);
            // The peer is already parked and polls the mailbox. No VM references
            // cross this boundary. A departed core cannot be safely timed out and
            // have its in-flight buffer reused, so retain it and report failure.
            let until = now() + self.vm.freq;
            while s.rpc.load(Ordering::Acquire) != 2 {
                if now() >= until {
                    return Err(());
                }
                core::hint::spin_loop();
            }
        }
        let p = unsafe { &*s.payload.get() };
        let ok = p.ok;
        s.rpc.store(0, Ordering::Release);
        if ok { Ok(p) } else { Err(()) }
    }
}
impl Target for Bridge<'_> {
    fn stopped(&self) -> bool {
        let id = (*self.selected - 1) as usize;
        state(id).command.load(Ordering::Acquire) == 2
            && (id == 0 || state(id).stopped.load(Ordering::Acquire))
    }
    fn thread_count(&self) -> u32 {
        COUNT as u32
    }
    fn thread(&self) -> u32 {
        *self.selected
    }
    fn select_thread(&mut self, id: u32) -> Result<(), ()> {
        if id == 0 || id > COUNT as u32 {
            Err(())
        } else {
            *self.selected = id;
            Ok(())
        }
    }
    fn resume_thread(&mut self, id: i64) -> Result<(), ()> {
        if id < -1 || id > COUNT as i64 {
            Err(())
        } else {
            *self.resume = id;
            Ok(())
        }
    }
    fn resume_mask(&self, step: bool) -> u64 {
        if *self.resume > 0 {
            1 << (*self.resume - 1)
        } else if step {
            1 << (*self.selected - 1)
        } else {
            (1 << COUNT) - 1
        }
    }
    fn regs(&mut self) -> Regs {
        self.rpc(Request::Regs, &[])
            .map_or(Regs::default(), |p| p.regs)
    }
    fn set_regs(&mut self, r: &Regs) {
        if !self.writable() { return; }
        let _ = self.rpc(Request::SetRegs(*r), &[]);
    }
    fn read_mem(&mut self, a: u32, b: &mut [u8]) -> Result<(), ()> {
        let p = self.rpc(Request::Read(a, b.len()), &[])?;
        b.copy_from_slice(&p.bytes[..b.len()]);
        Ok(())
    }
    fn write_mem(&mut self, a: u32, b: &[u8]) -> Result<(), ()> {
        if !self.writable() { return Err(()); }
        self.rpc(Request::Write(a, b.len()), b).map(|_| ())
    }
    fn insert(&mut self, k: Kind, a: u32, n: u32) -> Result<(), ()> {
        self.rpc(Request::Insert(k, a, n), &[]).map(|_| ())
    }
    fn remove(&mut self, k: Kind, a: u32, n: u32) -> Result<(), ()> {
        self.rpc(Request::Remove(k, a, n), &[]).map(|_| ())
    }
    fn monitor(&mut self, cmd: &str, out: &mut dyn Write) {
        let mut w = cmd.split_ascii_whitespace();
        match w.next() {
            Some("tasks") => {
                // Read the registered RAM directly so large task reports do not
                // truncate at the owner RPC's 4096-byte response buffer.
                let selection=if cmd.trim()=="tasks" {
                    Ok(bcm2710_net::rtos::Selection::Guest((*self.selected-1) as usize))
                } else {bcm2710_net::rtos::parse(cmd)};
                match selection.and_then(|s|bcm2710_net::rtos::report(s,out)) {
                    Ok(())=>{},Err(why)=>{let _=writeln!(out,"{why}");}
                }
            }
            Some(verb @ ("halt" | "resume")) => {
                let arg = w.next().unwrap_or("all");
                let mask = if arg == "all" {
                    (1 << COUNT) - 1
                } else {
                    match arg.parse::<usize>() {
                        Ok(g) if g < COUNT => 1 << g,
                        _ => {
                            let _ = writeln!(out, "guest ID or all required");
                            return;
                        }
                    }
                };
                for id in 0..COUNT {
                    if mask & (1 << id) != 0 {
                        state(id)
                            .command
                            .store(if verb == "halt" { 2 } else { 1 }, Ordering::Release);
                    }
                }
                let _ = writeln!(out, "{verb} requested mask={mask:x}");
            }
            _ => match self.rpc(Request::Monitor(cmd.len()), cmd.as_bytes()) {
                Ok(p) => {
                    let _ = out.write_str(
                        core::str::from_utf8(&p.bytes[..p.len]).unwrap_or("invalid output"),
                    );
                }
                Err(_) => {
                    let _ = out.write_str("guest must be halted and responsive\n");
                }
            },
        }
    }
}
fn all(command: u8) {
    for id in 0..COUNT {
        state(id).command.store(command, Ordering::Release);
    }
}
fn active(value: bool) {
    ACTIVE.store(value, Ordering::Release);
    #[cfg(all(feature = "ic7610-dual", feature = "qemu"))]
    crate::display::debugger_changed();
}
fn coordinator(vm: &mut Vm, f: &mut Frame) {
    let c = unsafe { &mut *COORD.0.get() };
    if GDB_ATTN.swap(false, Ordering::Acquire) {
        let change = GDB.change(&mut c.seen);
        if change.gone {
            active(false);
            all(0);
        }
        if change.came {
            c.session.reset();
            c.awaiting = false;
            c.interrupt = false;
            c.selected = 1;
            c.resume = -1;
            all(2);
            active(true);
        }
    }
    if !ACTIVE.load(Ordering::Acquire) {
        return;
    }
    let mut out = Wire { gone: false };
    for id in 0..COUNT {
        if state(id).event.swap(false, Ordering::Acquire) {
            all(2);
            if !c.awaiting {
                continue;
            }
            c.awaiting = false;
            c.interrupt = false;
            c.selected = id as u32 + 1;
            // Before reporting a peer stop, wait for its parked frame.
            let until = now() + vm.freq;
            while id != 0 && !state(id).stopped.load(Ordering::Acquire) && now() < until {
                core::hint::spin_loop();
            }
            let reason = unsafe { *state(id).reason.get() };
            let mut target = Bridge {
                vm,
                f,
                selected: &mut c.selected,
                resume: &mut c.resume,
            };
            c.session.report(reason, &mut target, &mut out);
        }
    }
    // Attaching is acknowledged only after every owner is parked.
    if (1..COUNT).any(|id| {
        state(id).command.load(Ordering::Acquire) == 2 && !state(id).stopped.load(Ordering::Acquire)
    }) {
        return;
    }
    if c.interrupt {
        c.interrupt = false;
        c.awaiting = false;
        let mut target = Bridge {
            vm,
            f,
            selected: &mut c.selected,
            resume: &mut c.resume,
        };
        c.session.report(Stop::Interrupt, &mut target, &mut out);
    }
    let mut bytes = [0; 256];
    let n = GDB.to_radio.pop(&mut bytes);
    for &b in &bytes[..n] {
        let mut target = Bridge {
            vm,
            f,
            selected: &mut c.selected,
            resume: &mut c.resume,
        };
        let action = c.session.byte(b, &mut target, &mut out);
        match action {
            Action::Continue => {
                for id in 0..COUNT {
                    state(id).event.store(false, Ordering::Release);
                }
                c.awaiting = true;
                all(1);
            }
            Action::Step => {
                for id in 0..COUNT {
                    state(id).event.store(false, Ordering::Release);
                }
                c.awaiting = true;
                all(2);
                state((c.selected - 1) as usize)
                    .command
                    .store(3, Ordering::Release);
            }
            Action::Run { run, step, halt } => {
                if run | step != 0 {
                    for id in 0..COUNT {
                        state(id).event.store(false, Ordering::Release);
                    }
                    c.awaiting = true;
                }
                if halt != 0 && run | step == 0 {
                    c.selected = halt.trailing_zeros() + 1;
                    c.interrupt = true;
                    c.awaiting = false;
                }
                for id in 0..COUNT {
                    let bit = 1 << id;
                    let cmd = if step & bit != 0 {
                        3
                    } else if run & bit != 0 {
                        1
                    } else if halt & bit != 0 {
                        2
                    } else {
                        continue;
                    };
                    state(id).command.store(cmd, Ordering::Release);
                }
            }
            Action::Interrupt => {
                all(2);
                c.interrupt = true;
            }
            Action::Detach => {
                all(0);
                active(false);
            }
            Action::None => {}
        }
    }
    if out.gone {
        all(0);
        active(false);
    }
}
pub fn report(freq: u64) {
    let l = unsafe { &*storage().local.get() };
    println!(
        "icom-hv: gdb guest {}: {} halts, {} ms halted",
        crate::guest().id.0,
        l.hw.halts,
        us(l.hw.halted_ticks, freq) / 1000
    );
}
/// The guest as GDB sees it, for the length of one packet.
struct Guest<'a> {
    vm: &'a mut Vm,
    f: &'a mut Frame,
    hw: &'a mut Hw,
}

/// Where guest physical `ipa`..+len is in our memory: RAM, flash (its
/// backing, writable from here), or the radio's external RAM.
fn host_pa(ipa: u32, len: usize) -> Option<u64> {
    crate::guest_ram().pa(ipa, len, false).ok()
}

fn phys_u32(ipa: u32) -> Option<u32> {
    let pa = host_pa(ipa, 4)?;
    Some(unsafe { (pa as *const u32).read_volatile() })
}

impl Guest<'_> {
    fn mmu() -> Mmu {
        Mmu {
            sctlr: arch::sctlr_el1() as u32,
            ttbcr: arch::tcr_el1() as u32,
            ttbr0: arch::ttbr0_el1() as u32,
            ttbr1: arch::ttbr1_el1() as u32,
        }
    }

    /// GDB's address to guest physical (module comment, "Addresses").
    fn ipa(&self, addr: u32) -> Result<u32, walk::Error> {
        if self.hw.mode == Mode::Pa {
            return Ok(addr);
        }
        match Self::mmu().translate(addr, &mut phys_u32) {
            Err(walk::Error::LongDescriptor) => arch::guest_va_to_ipa(addr)
                .map(|a| a as u32)
                .ok_or(walk::Error::Fault { level: 0, desc: 0 }),
            r => r,
        }
    }

    /// One piece inside a page: memory directly, or a device if allowed.
    fn phys(&mut self, ipa: u32, buf: &mut [u8], write: Option<&[u8]>) -> Result<(), ()> {
        if let Some(pa) = host_pa(ipa, buf.len().max(write.map_or(0, |w| w.len()))) {
            unsafe {
                match write {
                    Some(w) => {
                        core::ptr::copy_nonoverlapping(w.as_ptr(), pa as *mut u8, w.len());
                        // The guest may run what was written (a patch):
                        // to the point of coherency, and no stale lines in
                        // the instruction cache.
                        arch::dc_civac_range(pa, w.len() as u64);
                        arch::ic_iallu();
                    }
                    None => {
                        core::ptr::copy_nonoverlapping(pa as *const u8, buf.as_mut_ptr(), buf.len())
                    }
                }
            }
            return Ok(());
        }
        if !self.hw.mmio {
            return Err(());
        }
        let ctx = Ctx {
            now_ns: crate::guest_ns(self.vm, now()),
        };
        let len = write.map_or(buf.len(), |w| w.len());
        // A register access of its own size where GDB asks for one
        // (x/w, x/h), byte by byte otherwise.
        let step = if matches!(len, 1 | 2 | 4) && (ipa as usize).is_multiple_of(len) {
            len
        } else {
            1
        };
        for k in (0..len).step_by(step) {
            let a = ipa + k as u32;
            match write {
                Some(w) => {
                    let mut v = [0u8; 4];
                    v[..step].copy_from_slice(&w[k..k + step]);
                    self.vm
                        .board
                        .write(
                            &ctx,
                            a,
                            step as u8,
                            u32::from_le_bytes(v),
                            &mut crate::guest_ram(),
                        )
                        .ok_or(())?;
                }
                None => {
                    let (v, _) = self
                        .vm
                        .board
                        .read(&ctx, a, step as u8, &mut crate::guest_ram())
                        .ok_or(())?;
                    buf[k..k + step].copy_from_slice(&v.to_le_bytes()[..step]);
                }
            }
        }
        Ok(())
    }

    /// Read or write, a page at a time (each page translated).
    fn access(&mut self, addr: u32, buf: &mut [u8], write: Option<&[u8]>) -> Result<(), ()> {
        let len = write.map_or(buf.len(), |w| w.len());
        let mut k = 0;
        while k < len {
            let a = addr.wrapping_add(k as u32);
            let n = ((0x1000 - (a & 0xfff)) as usize).min(len - k);
            let ipa = self.ipa(a).map_err(|_| ())?;
            match write {
                Some(w) => self.phys(ipa, &mut [], Some(&w[k..k + n]))?,
                None => self.phys(ipa, &mut buf[k..k + n], None)?,
            }
            k += n;
        }
        Ok(())
    }
}

/// DBGBCR for an unlinked address match at EL1 and EL0 (PMC 0b11), the
/// byte-address select for the instruction's size: ARM a word, Thumb the
/// halfword it starts at.
fn bcr(addr: u32, kind_size: u32) -> Option<(u64, u64)> {
    let bas = match (kind_size, addr & 3) {
        (4, 0) => 0b1111,
        (2 | 3, 0) => 0b0011,
        (2 | 3, 2) => 0b1100,
        _ => return None,
    };
    Some(((addr & !3) as u64, (bas << 5) | (3 << 1) | 1))
}

/// DBGWCR for `len` bytes at `addr`: inside one doubleword by byte
/// select, or a naturally aligned power of two up to 2 GB by MASK.
fn wcr(kind: Kind, addr: u32, len: u32) -> Option<(u64, u64)> {
    let lsc: u64 = match kind {
        Kind::Read => 1,
        Kind::Write => 2,
        _ => 3,
    };
    let off = addr & 7;
    let (wvr, bas, mask) = if (1..=8).contains(&len) && off + len <= 8 {
        (addr & !7, ((1u64 << len) - 1) << off, 0)
    } else if len.is_power_of_two() && len >= 8 && addr.is_multiple_of(len) {
        (addr, 0xff, len.trailing_zeros() as u64)
    } else {
        return None;
    };
    Some((
        wvr as u64,
        (mask << 24) | (bas << 5) | (lsc << 3) | (3 << 1) | 1,
    ))
}

impl Target for Guest<'_> {
    fn regs(&mut self) -> Regs {
        let f = &*self.f;
        let mut r = Regs::default();
        for i in 0..15u8 {
            r.r[i as usize] = f.x[vcpu::x_index(f.spsr, i)] as u32;
        }
        r.r[15] = f.pc();
        r.cpsr = (f.spsr & !(SPSR_SS | SPSR_IL)) as u32;
        let mut v = [0u128; 16];
        arch::fp_save(&mut v);
        for (n, q) in v.iter().enumerate() {
            r.d[2 * n] = *q as u64;
            r.d[2 * n + 1] = (*q >> 64) as u64;
        }
        r.fpscr = (arch::fpsr() as u32 & arch::FPSR_BITS) | (arch::fpcr() as u32 & arch::FPCR_BITS);
        r
    }

    fn set_regs(&mut self, r: &Regs) {
        if !self.writable() { return; }
        let f = &mut *self.f;
        // The mode first: r13 and r14 are the new mode's.
        f.spsr = (f.spsr & SPSR_SS) | (r.cpsr as u64 & !(SPSR_SS | SPSR_IL));
        for i in 0..15u8 {
            f.x[vcpu::x_index(f.spsr, i)] = r.r[i as usize] as u64;
        }
        f.elr = r.r[15] as u64;
        let mut v = [0u128; 16];
        for (n, q) in v.iter_mut().enumerate() {
            *q = r.d[2 * n] as u128 | (r.d[2 * n + 1] as u128) << 64;
        }
        arch::fp_load(&v);
        arch::set_fpsr((r.fpscr & arch::FPSR_BITS) as u64);
        arch::set_fpcr((r.fpscr & arch::FPCR_BITS) as u64);
    }

    fn read_mem(&mut self, addr: u32, buf: &mut [u8]) -> Result<(), ()> {
        self.access(addr, buf, None)
    }

    fn write_mem(&mut self, addr: u32, data: &[u8]) -> Result<(), ()> {
        if !self.writable() { return Err(()); }
        self.access(addr, &mut [], Some(data))
    }

    fn insert(&mut self, kind: Kind, addr: u32, size: u32) -> Result<(), ()> {
        let bp = matches!(kind, Kind::Sw | Kind::Hw);
        let (slots, n) = if bp {
            (&mut self.hw.bps, self.hw.nbp)
        } else {
            (&mut self.hw.wps, self.hw.nwp)
        };
        let (vr, cr) = if bp {
            bcr(addr, size)
        } else {
            wcr(kind, addr, size)
        }
        .ok_or(())?;
        let i = slots[..n]
            .iter()
            .enumerate()
            .position(|(i, s)| {
                #[cfg(feature = "pidebug")]
                if (!bp && crate::debug::watch_reserved(i)) || (bp && crate::debug::bp_reserved(i))
                {
                    return false;
                }
                let _ = i;
                s.is_none()
            })
            .ok_or(())?;
        slots[i] = Some(Slot { kind, addr, size });
        if bp {
            arch::set_breakpoint(i, vr, cr)
        } else {
            arch::set_watchpoint(i, vr, cr)
        }
        arch::isb();
        Ok(())
    }

    fn remove(&mut self, kind: Kind, addr: u32, size: u32) -> Result<(), ()> {
        let bp = matches!(kind, Kind::Sw | Kind::Hw);
        let slots = if bp {
            &mut self.hw.bps
        } else {
            &mut self.hw.wps
        };
        let i = slots
            .iter()
            .position(|s| s.is_some_and(|s| s.kind == kind && s.addr == addr && s.size == size))
            .ok_or(())?;
        slots[i] = None;
        if bp {
            arch::set_breakpoint(i, 0, 0)
        } else {
            arch::set_watchpoint(i, 0, 0)
        }
        arch::isb();
        Ok(())
    }

    fn monitor(&mut self, cmd: &str, out: &mut dyn Write) {
        let mut words = cmd.split_ascii_whitespace();
        let verb = words.next().unwrap_or("help");
        let arg = words.next();
        let _ = match verb {
            "addr" => {
                match arg {
                    Some("va") => self.hw.mode = Mode::Va,
                    Some("pa") => self.hw.mode = Mode::Pa,
                    _ => {}
                }
                writeln!(
                    out,
                    "addresses are guest {} (guest MMU {})",
                    if self.hw.mode == Mode::Va {
                        "virtual: translated through the guest's tables"
                    } else {
                        "physical"
                    },
                    if Self::mmu().on() { "on" } else { "off" }
                )
            }
            "mmio" => {
                match arg {
                    Some("on") => self.hw.mmio = true,
                    Some("off") => self.hw.mmio = false,
                    _ => {}
                }
                writeln!(
                    out,
                    "device register reads {}; writes refused by TX safety",
                    if self.hw.mmio {
                        "reachable"
                    } else {
                        "not reachable"
                    }
                )
            }
            "translate" => {
                match arg.and_then(|a| u32::from_str_radix(a.trim_start_matches("0x"), 16).ok()) {
                    Some(va) => match Self::mmu().translate(va, &mut phys_u32) {
                        Ok(pa) => writeln!(out, "{va:#010x} -> {pa:#010x}"),
                        Err(e) => writeln!(out, "{va:#010x}: {e:?}"),
                    },
                    None => writeln!(out, "monitor translate VA (hex)"),
                }
            }
            "regs" => self.banked(out),
            "gic" => self.gic(out),
            "timers" => self.timers(out),
            "probes" => self.probes(out),
            "stats" => self.stats(out),
            "lcd" => {
                let ms = us(now().saturating_sub(self.vm.t_main), self.vm.freq) / 1000;
                crate::dump_lcd_to(self.vm, ms, &mut |a| {
                    let _ = out.write_fmt(a);
                    let _ = out.write_str("\n");
                });
                Ok(())
            }
            "reset" => {
                println!("icom-hv: gdb: monitor reset");
                #[cfg(feature = "card")]
                {
                    crate::card::before_reset(self.vm);
                    crate::card::restart(self.vm);
                }
                // A RAM-booted run has no image to restart from: the
                // board goes back to zboot, as after ZRST.
                crate::halt("reset asked for by gdb")
            }
            _ => out.write_str(HELP),
        };
    }
}

const HELP: &str = "icom-hv monitor commands:
  addr [va|pa]      GDB's memory addresses: guest virtual (default) or physical
  mmio [on|off]     let memory reads reach device registers (writes refused)
  translate VA      the guest's own page tables, for one address
  regs              every mode's banked registers, the SPSRs, the CP15 state
  gic               the virtual GIC: pending, enabled and active interrupts
  timers            guest time, the next device deadline, OSTM and MTU2 ch3
  tasks [G|all]     RTX tasks, blocked objects, stacks, queues and software timers
  probes            the radio's landmark probes (stood down while attached)
  stats             traps by class, MMIO and timer costs, interrupts taken
  lcd               the LCD as fb lines (tools/fb_serial.py makes a PNG)
  reset             reset the radio (a RAM-booted run: the board, to zboot)
";

impl Guest<'_> {
    fn banked(&mut self, out: &mut dyn Write) -> core::fmt::Result {
        let x = &self.f.x;
        let w = |i: usize| x[i] as u32;
        writeln!(
            out,
            "pc {:#010x} cpsr {:#010x} mode {:#x}{}",
            self.f.pc(),
            self.f.spsr as u32 & !(1 << 21),
            self.f.spsr & 0x1f,
            if self.f.spsr & vcpu::SPSR_T != 0 {
                " Thumb"
            } else {
                ""
            }
        )?;
        writeln!(
            out,
            "r0-r7   {:08x} {:08x} {:08x} {:08x} {:08x} {:08x} {:08x} {:08x}",
            w(0),
            w(1),
            w(2),
            w(3),
            w(4),
            w(5),
            w(6),
            w(7)
        )?;
        writeln!(
            out,
            "usr/sys r8-r12 {:08x} {:08x} {:08x} {:08x} {:08x} sp {:08x} lr {:08x}",
            w(8),
            w(9),
            w(10),
            w(11),
            w(12),
            w(13),
            w(14)
        )?;
        writeln!(
            out,
            "fiq     r8-r12 {:08x} {:08x} {:08x} {:08x} {:08x} sp {:08x} lr {:08x} spsr {:08x}",
            w(24),
            w(25),
            w(26),
            w(27),
            w(28),
            w(29),
            w(30),
            arch::spsr_fiq() as u32
        )?;
        writeln!(
            out,
            "irq sp {:08x} lr {:08x} spsr {:08x}",
            w(17),
            w(16),
            arch::spsr_irq() as u32
        )?;
        writeln!(
            out,
            "svc sp {:08x} lr {:08x} spsr {:08x}",
            w(19),
            w(18),
            arch::spsr_el1() as u32
        )?;
        writeln!(
            out,
            "abt sp {:08x} lr {:08x} spsr {:08x}",
            w(21),
            w(20),
            arch::spsr_abt() as u32
        )?;
        writeln!(
            out,
            "und sp {:08x} lr {:08x} spsr {:08x}",
            w(23),
            w(22),
            arch::spsr_und() as u32
        )?;
        let m = Self::mmu();
        let far = arch::far_el1();
        writeln!(
            out,
            "SCTLR {:08x} TTBCR {:08x} TTBR0 {:08x} TTBR1 {:08x} DACR {:08x} VBAR {:08x} CONTEXTIDR {:08x}",
            m.sctlr,
            m.ttbcr,
            m.ttbr0,
            m.ttbr1,
            arch::dacr32_el2() as u32,
            arch::vbar_el1() as u32,
            arch::contextidr_el1() as u32
        )?;
        writeln!(
            out,
            "DFSR {:08x} DFAR {:08x} IFSR {:08x} IFAR {:08x} FPEXC {:08x}",
            arch::esr_el1() as u32,
            far as u32,
            arch::ifsr32_el2() as u32,
            far >> 32,
            arch::fpexc32_el2() as u32
        )
    }

    fn gic(&mut self, out: &mut dyn Write) -> core::fmt::Result {
        use hv_core::vgic::reg::*;
        let g = &mut self.vm.board.soc.gic;
        let lines = ((g.dist_read(ICDICTR, 4) & 0x1f) + 1) * 32;
        writeln!(
            out,
            "distributor {}, CPU interface {}; PMR {:#04x} running priority {:#04x} highest pending {}; IRQ line {} (VI {})",
            if g.dist_read(ICDDCR, 4) & 1 != 0 {
                "on"
            } else {
                "off"
            },
            if g.cpu_read(ICCICR, 4) & 1 != 0 {
                "on"
            } else {
                "off"
            },
            g.cpu_read(ICCPMR, 4),
            g.cpu_read(ICCRPR, 4),
            g.cpu_read(ICCHPIR, 4) & 0x3ff,
            g.irq_line() as u8,
            (self.vm.hcr & hcr::VI != 0) as u8
        )?;
        for (name, reg) in [
            ("pending", ICDISPR),
            ("enabled", ICDISER),
            ("active", ICDABR),
        ] {
            write!(out, "{name}:")?;
            let mut n = 0;
            for word in 0..lines / 32 {
                let mut bits = g.dist_read(reg + 4 * word, 4);
                while bits != 0 {
                    let b = bits.trailing_zeros();
                    bits &= bits - 1;
                    write!(out, " {}", word * 32 + b)?;
                    n += 1;
                }
            }
            writeln!(out, "{}", if n == 0 { " none" } else { "" })?;
        }
        Ok(())
    }

    fn timers(&mut self, out: &mut dyn Write) -> core::fmt::Result {
        let t = now();
        let ns = crate::guest_ns(self.vm, t);
        let ctx = Ctx { now_ns: ns };
        let next = self.vm.board.next_event_ns();
        writeln!(
            out,
            "guest time {}.{:06} s (halted {} times, {} ms in all); next device deadline {}",
            ns / 1_000_000_000,
            ns / 1000 % 1_000_000,
            self.hw.halts,
            us(self.hw.halted_ticks, self.vm.freq) / 1000,
            next.map_or(-1i64, |n| n.saturating_sub(ns) as i64)
        )?;
        let mut rd = |a: u32, size: u8| {
            self.vm
                .board
                .read(&ctx, a, size, &mut crate::guest_ram())
                .map_or(0, |v| v.0)
        };
        for ch in 0..2u32 {
            let b = rza1::map::OSTM0_BASE + ch * rza1::ostm::CHANNEL_STRIDE;
            writeln!(
                out,
                "OSTM{ch}: CMP {:#010x} CNT {:#010x} TE {} CTL {:#04x}",
                rd(b, 4),
                rd(b + 4, 4),
                rd(b + 0x10, 1),
                rd(b + 0x20, 1)
            )?;
        }
        let m = rza1::map::MTU2_BASE;
        writeln!(
            out,
            "MTU2 ch3 (the UI tick): TCNT {:#06x} TGRA {:#06x} TIER {:#04x}",
            rd(m + 0x210, 2),
            rd(m + 0x218, 2),
            rd(m + 0x208, 1)
        )
    }

    fn probes(&mut self, out: &mut dyn Write) -> core::fmt::Result {
        let vm = &*self.vm;
        for p in &vm.probes[..vm.n_probes] {
            if p.first == 0 {
                writeln!(out, "{:#010x} {}: not reached", p.addr, p.name)?;
            } else {
                writeln!(
                    out,
                    "{:#010x} {}: first at {} us, reached in {} timer periods",
                    p.addr,
                    p.name,
                    us(p.first.saturating_sub(vm.t_main), vm.freq),
                    p.hits
                )?;
            }
        }
        Ok(())
    }

    fn stats(&mut self, out: &mut dyn Write) -> core::fmt::Result {
        let vm = &*self.vm;
        for (ec, &n) in vm.stats.by_class.iter().enumerate().filter(|e| *e.1 != 0) {
            writeln!(out, "traps EC {ec:#04x}: {n}")?;
        }
        writeln!(
            out,
            "MMIO traps {} ({} ns each); timer events {} ({} us); sleeps {} ({} ms asleep); emulated {}",
            vm.mmio_n,
            (vm.mmio_ticks * 1_000_000_000 / vm.freq)
                .checked_div(vm.mmio_n)
                .unwrap_or(0),
            vm.timer_n,
            us(vm.timer_ticks, vm.freq),
            vm.idles,
            us(vm.idle_ticks, vm.freq) / 1000,
            vm.emulated
        )?;
        for &(name, n, ticks) in vm.by_dev.iter().filter(|e| e.1 != 0) {
            writeln!(
                out,
                "board time: {name}: {n} accesses, {} us",
                us(ticks, vm.freq)
            )?;
        }
        for &(id, n, _) in vm.acks.iter().filter(|a| a.1 != 0) {
            write!(out, "GIC {id}: {n}; ")?;
        }
        writeln!(out)?;
        let sec = (now().saturating_sub(vm.t_main) / vm.freq) as usize;
        write!(out, "UI/OSTM ticks in the last seconds:")?;
        for s in sec.saturating_sub(4)..sec {
            if let Some((ui, os)) = vm.ticks_per_s.get(s) {
                write!(out, " {ui}/{os}")?;
            }
        }
        writeln!(out)
    }
}
