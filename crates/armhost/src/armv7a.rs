//! Our own interpreter (crates/armv7a) as an [`Engine`].
//!
//! It owns its loop, so everything a hook-driven engine has to stop for
//! happens between two instructions without returning: the guest
//! clock, board events, IRQ entry, SVC, undefined-instruction traps and
//! aborts. It returns only for the slice end, WFI/WFE and failure marks.
use crate::{Clock, Engine, Exit, Machine};
use armv7a::{Bus, Cpu, Step};

pub struct Armv7a {
    pub cpu: Box<Cpu>,
    fail: Vec<u32>,
    hits: Vec<(u32, u64)>,
}

/// Device accesses go to the machine at the current guest time; each one can
/// raise the line or bring an event forward, so both are re-read.
struct Io<'a> {
    machine: &'a mut dyn Machine,
    clock: &'a mut Clock,
    irq: bool,
    offset: u32,
    /// The last instruction boundary before the current run call's budget
    /// runs out; an event due after it is serviced at the budget's end.
    last: u64,
}

impl Bus for Io<'_> {
    fn read(&mut self, addr: u32, size: u8) -> u32 {
        let ns = self.clock.ns + self.offset as u64 * self.clock.instruction_ns;
        if let Some(v) = self.machine.read_quiet(ns, addr, size) {
            return v;
        }
        // The deadline is left as it was only on the machine's word that
        // this access cannot move it (Machine::read_irq_only). Nothing here
        // tries to infer that from the address or from what came back: a
        // missed recompute would be a silent timing bug, an event serviced
        // late with nothing to show for it but a different boot.
        if let Some(v) = self.machine.read_irq_only(ns, addr, size) {
            self.irq = self.machine.irq_line();
            return v;
        }
        let v = self.machine.read(ns, addr, size);
        self.irq = self.machine.irq_line();
        self.clock.next_ns = self.machine.next_event_ns();
        v
    }
    fn write(&mut self, addr: u32, size: u8, value: u32) {
        let ns = self.clock.ns + self.offset as u64 * self.clock.instruction_ns;
        if self.machine.write_irq_only(ns, addr, size, value) {
            self.irq = self.machine.irq_line();
            return;
        }
        self.machine.write(ns, addr, size, value);
        self.irq = self.machine.irq_line();
        self.clock.next_ns = self.machine.next_event_ns();
    }
    fn instruction_offset(&mut self, offset: u32) {
        self.offset = offset;
    }
    // Most device accesses change nothing this loop acts on: a status poll
    // or a FIFO write leaves the IRQ line low and the next event where it
    // was. Returning anyway cost the IC-705 one trip round `run` per 58
    // guest instructions (67 M in a 40 s boot at 2 ns). The run only has to
    // end when the loop would now act before the budgeted deadline: an
    // interrupt (even a masked one: the loop decides), an event brought
    // forward, or a device fault. A later event needs no stop; the loop
    // finds it not yet due at the old deadline and runs on, exactly as it
    // did.
    fn stop_after_access(&mut self) -> bool {
        self.irq || self.clock.next_ns <= self.last || self.machine.fault().is_some()
    }
}

impl Default for Armv7a {
    fn default() -> Self {
        Self::new()
    }
}

impl Armv7a {
    pub fn new() -> Self {
        Self { cpu: Box::new(Cpu::new()), fail: Vec::new(), hits: Vec::new() }
    }

    /// Guest memory backed directly by host memory the machine also sees.
    ///
    /// # Safety
    /// `ptr` must stay valid for `size` bytes while the engine lives.
    pub unsafe fn map_memory(&mut self, base: u32, ptr: *mut u8, size: usize) {
        unsafe { self.cpu.map(base, size as u32, ptr) };
    }

    /// Record the guest time at which `pc` executes; with `fail`, stop the
    /// run there as an error.
    pub fn mark(&mut self, pc: u32, fail: bool) {
        if fail {
            self.fail.push(pc);
        }
        self.cpu.watch(pc);
    }

    pub fn set_cpsr(&mut self, cpsr: u32) {
        self.cpu.set_cpsr(cpsr);
    }
}

impl Engine for Armv7a {
    fn run(&mut self, clock: &mut Clock, machine: &mut dyn Machine) -> Result<Exit, String> {
        let irq = machine.irq_line();
        let mut io = Io { machine, clock, irq, offset: 0, last: 0 };
        let cpu = &mut *self.cpu;
        loop {
            let c = &*io.clock;
            let deadline = c.next_ns.min(c.slice_end_ns);
            // Stop at the exact instruction at which the old single-step
            // loop serviced an event. A newly asserted MMIO IRQ also ends
            // the block immediately; an unmasking instruction ends its block.
            // Direct dispatch takes the same budget: nothing this loop does
            // between instructions can change before the deadline unless the
            // CPU stops early (MMIO, a CPSR.I/mode write, an exception), and
            // every one of those ends `run_interpreted`. A budget of one here
            // cost a full trip round this loop per guest instruction.
            let budget = if io.irq && cpu.irq_enabled() { 1 } else if c.instruction_ns == 0 { 32 } else {
                deadline.saturating_sub(c.ns).div_ceil(c.instruction_ns).clamp(1, 65536) as u32
            };
            // From what the budget actually reaches (it is clamped), so that
            // stop_after_access compares against the real end of this call.
            io.last = c.ns.saturating_add((budget as u64 - 1) * c.instruction_ns);
            let (count, step) = cpu.run_interpreted(&mut io, budget);
            let c = &mut *io.clock;
            c.instructions += count as u64;
            c.ns += count as u64 * c.instruction_ns;
            if cpu.stopped_block() {
                if let Some(fault) = io.machine.fault() {
                    return Err(format!("{fault} at pc {:08x}", cpu.pc()));
                }
            }
            match step {
                Step::Ran => {}
                Step::Wait => return Ok(Exit::Wait { pc: cpu.pc() }),
                Step::Watch(pc) => {
                    self.hits.push((pc, c.ns));
                    if self.fail.contains(&pc) {
                        return Ok(Exit::Failed { pc });
                    }
                }
            }
            if c.ns >= c.next_ns {
                io.machine.tick(c.ns);
                c.next_ns = io.machine.next_event_ns();
                io.irq = io.machine.irq_line();
            }
            if io.irq && cpu.irq_enabled() {
                cpu.take_irq();
                io.clock.irq_count += 1;
            }
            if io.clock.ns >= io.clock.slice_end_ns {
                return Ok(Exit::Slice);
            }
        }
    }

    fn pc(&mut self) -> u32 {
        self.cpu.pc()
    }
    fn set_pc(&mut self, pc: u32) {
        self.cpu.set_pc(pc);
    }
    fn exception(&mut self, vector: u32, mode: u32, lr: u32) {
        // Only reached if a caller injects one; the engine takes its own.
        let spsr = self.cpu.cpsr();
        let cpsr = (spsr & !0x0600_fc3f) | mode | 0x80 | if matches!(mode, 0x11 | 0x12 | 0x17) { 0x100 } else { 0 };
        self.cpu.set_cpsr(cpsr);
        self.cpu.set_spsr(spsr);
        self.cpu.r[14] = lr;
        let sctlr = self.cpu.cp15.sctlr;
        let base = if sctlr & (1 << 13) != 0 { 0xffff_0000 } else { self.cpu.cp15.vbar };
        self.cpu.set_pc(base + vector);
    }
    fn marks_hit(&mut self) -> Vec<(u32, u64)> {
        std::mem::take(&mut self.hits)
    }
}
