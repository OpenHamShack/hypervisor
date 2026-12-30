//! Runs an ARMv7-A guest on a PC CPU engine against a machine model.
//!
//! Why this exists: a PC loop driven from a scripting language, with a
//! per-instruction counting hook, spends most of its wall time in the
//! interpreter and the hook rather than the guest. Here the loop, the guest
//! clock and exception entry are Rust, and the engine is only asked to run
//! until something needs the machine: an interrupt it can take, a board
//! event falling due, an SVC/undefined trap, or WFI.
//!
//! The engine sits behind [`Engine`] so it can be replaced; [`armv7a`] is our
//! own interpreter and the one a shipped binary uses. An engine may take
//! interrupts and traps itself (ours does, which is most of its speed) or
//! return them as exits for the runner to enter.
//!
//! Guest time is a model, not a measurement: a fixed number of nanoseconds per
//! estimated instruction, plus a jump to the next board event when the guest
//! waits. Wall-clock figures are the ones to publish.

pub mod armv7a;
pub mod speaker;
pub mod startup;

/// The radio side: every device access, and the board's own schedule.
pub trait Machine {
    fn read(&mut self, now_ns: u64, addr: u32, size: u8) -> u32;
    fn write(&mut self, now_ns: u64, addr: u32, size: u8, value: u32);
    /// The value `read` would give, for a read the machine knows changes
    /// nothing else: not the IRQ line, the next event, memory or a fault,
    /// so an engine need not read them back. None (the default) means take
    /// `read`. A timer's count polled in a busy-wait is the case for it.
    fn read_quiet(&mut self, _now_ns: u64, _addr: u32, _size: u8) -> Option<u32> { None }
    /// The value `read` would give, for a read the machine knows can move
    /// the IRQ line but nothing else: not the next event, memory or a
    /// fault, so an engine reads back only the line. None (the default)
    /// means take `read`. The interrupt controller's own registers are the
    /// case for it: acknowledging an interrupt (GIC IAR) drops the line,
    /// and no device's schedule follows the controller. They are a quarter
    /// to a third of every device access the radios make, and the next
    /// event, which is the minimum over every part's deadline, is the
    /// costly half of reading both back.
    fn read_irq_only(&mut self, _now_ns: u64, _addr: u32, _size: u8) -> Option<u32> { None }
    /// `read_irq_only`'s write (a priority mask or end of interrupt):
    /// true if it was taken, false (the default) to take `write`.
    fn write_irq_only(&mut self, _now_ns: u64, _addr: u32, _size: u8, _value: u32) -> bool { false }
    /// Run every board event due at `now_ns`.
    fn tick(&mut self, now_ns: u64);
    fn irq_line(&self) -> bool;
    /// A wake that ends a WFI without the interrupt controller. On the
    /// RZ/A1 a pending IRQn pin flag ends software standby whether or not
    /// the GIC has that line enabled, and the IC-7610 parks there with its
    /// POWER key's line armed but masked. Never true outside standby.
    fn standby_wake(&self) -> bool { false }
    /// The next board event, or `u64::MAX` if none is scheduled.
    fn next_event_ns(&self) -> u64;
    /// A sticky device fault. Engines stop promptly after rejected MMIO.
    fn fault(&self) -> Option<String> { None }
}

/// Why the engine returned control.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Exit {
    /// The IRQ line is high and CPSR.I is clear; PC is the next instruction.
    Interrupt,
    /// SVC executed; PC is already past it.
    Svc,
    /// Undefined instruction (the RTOS's lazy VFP trap among them).
    Undefined { pc: u32 },
    /// WFI or WFE at `pc`; PC is already past it.
    Wait { pc: u32 },
    /// Guest time reached the slice end the runner asked for.
    Slice,
    /// A failure mark was executed.
    Failed { pc: u32 },
}

/// The guest clock and the stop conditions shared with the engine's hooks.
#[derive(Default, Debug)]
pub struct Clock {
    pub ns: u64,
    pub next_ns: u64,
    pub slice_end_ns: u64,
    pub instruction_ns: u64,
    pub instructions: u64,
    pub irq_count: u64,
}

pub trait Engine {
    /// Run until one of the [`Exit`] conditions. Device accesses, the clock
    /// and board events go through `machine` and `clock` while it runs.
    fn run(&mut self, clock: &mut Clock, machine: &mut dyn Machine) -> Result<Exit, String>;
    fn pc(&mut self) -> u32;
    fn set_pc(&mut self, pc: u32);
    /// UND saves fault PC + 4 in ARM state, + 2 in Thumb even for a
    /// 32-bit instruction. Engines reporting UND supply their current state.
    fn undefined_lr(&mut self, pc: u32) -> u32 { pc.wrapping_add(4) }
    /// Take an exception: mode switch (the engine banks registers), SPSR,
    /// LR, I set, Thumb cleared, PC to the vector through SCTLR.V/VBAR.
    fn exception(&mut self, vector: u32, mode: u32, lr: u32);
    /// Marks executed since the last call, with the guest time of each.
    fn marks_hit(&mut self) -> Vec<(u32, u64)>;
}

/// Exception-entry vectors and modes (ARM DDI 0406C B1.8).
const UNDEFINED: (u32, u32) = (0x04, 0x1b);
const SVC: (u32, u32) = (0x08, 0x13);
const IRQ: (u32, u32) = (0x18, 0x12);

/// Longest a WFI may skip ahead when no board event is nearer; matches the
/// reference harness so boot timing stays comparable.
const IDLE_STEP_NS: u64 = 100_000;

/// Runs until guest time `until_ns`, returning control every `slice_ns` of
/// guest time so a caller can feed input, pace or draw.
pub struct Runner {
    pub clock: Clock,
    undefined: u32,
    /// The CPU executed WFI/WFE and no interrupt has woken it yet. Kept
    /// across slices: a slice ending mid-sleep must not wake the CPU.
    waiting: bool,
}

impl Runner {
    pub fn new(instruction_ns: u64) -> Self {
        Self { clock: Clock { instruction_ns, ..Clock::default() }, undefined: 0, waiting: false }
    }

    /// Run one slice. Returns any marks hit during it.
    pub fn step(
        &mut self,
        engine: &mut dyn Engine,
        machine: &mut dyn Machine,
        slice_ns: u64,
    ) -> Result<Vec<(u32, u64)>, String> {
        self.step_inner(engine, machine, slice_ns, false).map(|(marks, _)| marks)
    }

    /// A peer shares this clock: return on WFI/WFE without advancing past
    /// work that peer may need to do. The caller advances both clocks only
    /// when both CPUs are waiting, to their earliest device deadline.
    pub fn step_cooperative(
        &mut self,
        engine: &mut dyn Engine,
        machine: &mut dyn Machine,
        slice_ns: u64,
    ) -> Result<(Vec<(u32, u64)>, bool), String> {
        self.step_inner(engine, machine, slice_ns, true)
    }

    fn step_inner(
        &mut self,
        engine: &mut dyn Engine,
        machine: &mut dyn Machine,
        slice_ns: u64,
        cooperative: bool,
    ) -> Result<(Vec<(u32, u64)>, bool), String> {
        let end = self.clock.ns.saturating_add(slice_ns);
        let mut marks = Vec::new();
        while self.clock.ns < end {
            // A waiting CPU sleeps until the interrupt controller's line
            // rises (masked or not: WFI wakes either way, and with I set it
            // simply carries on). Until 29 Dec 2026 a wait only moved time
            // on by one idle step and then ran the CPU again. An RTOS idle
            // loop never notices, but the IC-9700's power-off does: it
            // stops OSTM1, writes STBCR1.STBY and executes WFI expecting to
            // come back only through POWER's interrupt, which restarts the
            // timer. Resumed early, it went round its 10 ms key-release
            // wait on a stopped timer for ever, so a radio started from a
            // blank EEPROM (which powers up "off") could never be switched on.
            if self.waiting {
                if self.clock.ns >= machine.next_event_ns() {
                    machine.tick(self.clock.ns);
                }
                if machine.irq_line() || machine.standby_wake() {
                    self.waiting = false;
                } else if cooperative {
                    return Ok((marks, true));
                } else {
                    let next = machine.next_event_ns();
                    self.clock.ns = self.clock.ns.max((self.clock.ns + IDLE_STEP_NS).min(next));
                    continue;
                }
            }
            self.clock.slice_end_ns = end;
            self.clock.next_ns = machine.next_event_ns();
            let exit = engine.run(&mut self.clock, machine)?;
            if let Some(fault) = machine.fault() {
                return Err(format!("{fault} at pc {:08x}", engine.pc()));
            }
            marks.extend(engine.marks_hit());
            match exit {
                Exit::Interrupt => {
                    self.clock.irq_count += 1;
                    let pc = engine.pc();
                    engine.exception(IRQ.0, IRQ.1, pc + 4);
                }
                Exit::Svc => {
                    let pc = engine.pc();
                    engine.exception(SVC.0, SVC.1, pc);
                }
                Exit::Undefined { pc } => {
                    self.undefined += 1;
                    if self.undefined > 100 {
                        return Err(format!("repeated undefined instruction traps, last at {pc:08x}"));
                    }
                    let lr = engine.undefined_lr(pc);
                    engine.exception(UNDEFINED.0, UNDEFINED.1, lr);
                }
                Exit::Wait { .. } => {
                    // The architectural wait, never a guest patch: the engine
                    // has stepped over it (it knows the instruction's length);
                    // let time run to the next thing that can wake it. A
                    // cooperative (paired) guest yields instead, so idle time
                    // only advances once its peer is idle too.
                    self.waiting = true;
                    if cooperative {
                        if self.clock.ns >= machine.next_event_ns() {
                            machine.tick(self.clock.ns);
                        }
                        return Ok((marks, true));
                    }
                    let next = machine.next_event_ns();
                    self.clock.ns = self.clock.ns.max((self.clock.ns + IDLE_STEP_NS).min(next));
                }
                Exit::Slice => {}
                Exit::Failed { pc } => return Err(format!("failure mark {pc:08x} executed")),
            }
            if self.clock.ns >= machine.next_event_ns() {
                machine.tick(self.clock.ns);
            }
        }
        Ok((marks, false))
    }
}
