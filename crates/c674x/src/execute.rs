//! Packet interpreter derived only from TI SPRUFE8B. Unsupported forms trap.
use crate::{
    BranchTarget, BranchTest, Condition, DecodeError, FetchPacket, Instruction, Unit, sign_extend,
};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BusError {
    Unmapped(u32),
    ReadOnly(u32),
    Alignment(u32),
    Opaque(u32),
    Device(u32),
}
/// Instruction reads must be side-effect free and must reject opaque regions.
pub trait Bus {
    fn fetch(&self, address: u32) -> Result<u32, BusError>;
    fn fetch_packet(&self, address: u32) -> Result<[u32; 8], BusError> {
        let mut words = [0; 8];
        for (n, w) in words.iter_mut().enumerate() {
            *w = self.fetch(address.wrapping_add(n as u32 * 4))?;
        }
        Ok(words)
    }
    fn load(&mut self, address: u32, bytes: u8) -> Result<u64, BusError>;
    fn store(&mut self, address: u32, bytes: u8, value: u64) -> Result<(), BusError>;
    fn tick(&mut self) -> Result<(), BusError> {
        Ok(())
    }
    fn interrupts(&self) -> u16 {
        0
    }
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FaultKind {
    Decode(DecodeError),
    Bus(BusError),
    Unsupported { mnemonic: &'static str, page: u16 },
    Operand,
    WriteConflict,
    UnitConflict,
    PipelineFull,
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Fault {
    pub pc: u32,
    pub kind: FaultKind,
    pub instruction: Option<(&'static str, u16)>,
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Event {
    Packet,
    Branch,
    Interrupt,
    Idle,
    Fault,
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct TraceEntry {
    pub cycle: u64,
    pub pc: u32,
    pub event: Event,
}
/// Ring with no opcode, memory contents or register values. N=0 disables it.
pub struct Trace<const N: usize> {
    entries: [Option<TraceEntry>; N],
    next: usize,
    count: usize,
}
impl<const N: usize> Default for Trace<N> {
    fn default() -> Self {
        Self {
            entries: [None; N],
            next: 0,
            count: 0,
        }
    }
}
impl<const N: usize> Trace<N> {
    fn push(&mut self, entry: TraceEntry) {
        if N != 0 {
            self.entries[self.next] = Some(entry);
            self.next = (self.next + 1) % N;
            self.count = self.count.saturating_add(1).min(N);
        }
    }
    pub fn entries(&self) -> impl Iterator<Item = &TraceEntry> {
        (0..self.count)
            .filter_map(move |i| self.entries[(self.next + N - self.count + i) % N].as_ref())
    }
}
#[derive(Clone, Copy)]
enum Effect {
    Register(u8, u32),
    Control(u8, u32),
    Branch(u32, bool),
    Store(u32, u8, u64),
    Load(u32, u8, usize, bool),
    Flags(u32, bool),
    FloatFlags(u8, u32),
    FloatRead(FloatRead),
}
#[derive(Clone, Copy)]
struct FloatRead {
    i: Instruction,
    d: usize,
    a: usize,
    b: usize,
    lo_a: u32,
    lo_b: u32,
    hi_a: u32,
    hi_b: u32,
    stage: u8,
}
#[derive(Clone, Copy)]
struct Pending {
    due: u64,
    effect: Effect,
    origin: u32,
    instruction: Option<(&'static str, u16)>,
}

pub const AMR: usize = 0;
pub const CSR: usize = 1;
pub const IFR: usize = 2;
pub const ISR: usize = 2;
pub const ICR: usize = 3;
pub const IER: usize = 4;
pub const ISTP: usize = 5;
pub const IRP: usize = 6;
pub const NRP: usize = 7;
pub const ILC: usize = 13;
pub const RILC: usize = 14;
pub const FADCR: usize = 18;
pub const FAUCR: usize = 19;
pub const FMCR: usize = 20;
pub const TSR: usize = 26;

#[derive(Clone, Copy)]
struct LoopPacket {
    instructions: [(Option<Instruction>, u32); 8],
    count: usize,
    offset: u8,
    mask: u8,
}
#[derive(Clone, Copy)]
struct LoopState {
    // Logical source packets, not the 14 physical kernel rows. Loading
    // overlays units by II residue; a legal body can span up to 48 cycles
    // (SPRUFE8B 7.6, 7.8.1). Unit checks below still reject row conflicts.
    count: usize,
    elapsed: u64,
    ii: u8,
    delayed: bool,
    started: u64,
    loaded: bool,
    dynlen: u8,
    drain: Option<u64>,
    delay: u8,
    skip: bool,
    address: u32,
    restart: bool,
    interrupt: bool,
}

// Cache decoding only: every lookup re-reads and checks the entire fetch
// packet, including its compact header. Writes, aliases and exclusions remain
// immediately visible; this does not emulate or assume an enabled I-cache.
#[derive(Clone, Copy)]
struct DecodedFetch {
    address: u32,
    words: [u32; 8],
    slots: [Option<crate::Slot>; 16],
}

pub struct Cpu<const N: usize = 256> {
    pub pc: u32,
    pub cycles: u64,
    regs: [u32; 64],
    control: [u32; 32],
    pending: [Option<Pending>; 128],
    pending_mask: u128,
    loop_packets: [Option<LoopPacket>; 48],
    decoded: [Option<DecodedFetch>; 16],
    pub trace: Trace<N>,
    fault: Option<Fault>,
    idle: bool,
    loop_state: Option<LoopState>,
    instruction: Option<(&'static str, u16)>,
    instruction_pc: u32,
    interrupt_block_until: u64,
    interrupt_lines: u16,
    interrupt_delay: [u16; 2],
    loop_interrupt: Option<u32>,
    loop_restart: bool,
}
impl<const N: usize> Cpu<N> {
    /// Entry after AIS loading, in supervisor mode. No runtime initializer is
    /// applied by the host: the guest executes its own C runtime.
    pub fn new(entry: u32) -> Self {
        let mut control = [0; 32];
        control[CSR] = 0x14000100; // CPU ID/revision; GIE=0, little endian.
        control[IER] = 3;
        Self {
            pc: entry,
            cycles: 0,
            regs: [0; 64],
            control,
            pending: [None; 128],
            pending_mask: 0,
            loop_packets: [None; 48],
            decoded: [None; 16],
            trace: Trace::default(),
            fault: None,
            idle: false,
            loop_state: None,
            instruction: None,
            instruction_pc: entry,
            interrupt_block_until: 0,
            interrupt_lines: 0,
            interrupt_delay: [0; 2],
            loop_interrupt: None,
            loop_restart: false,
        }
    }
    pub fn register(&self, n: u8) -> Option<u32> {
        self.regs.get(n as usize).copied()
    }
    pub fn set_register(&mut self, n: u8, value: u32) -> Result<(), FaultKind> {
        *self.regs.get_mut(n as usize).ok_or(FaultKind::Operand)? = value;
        Ok(())
    }
    pub fn control(&self, n: usize) -> Option<u32> {
        self.control.get(n).copied()
    }
    pub fn stopped(&self) -> Option<Fault> {
        self.fault
    }
    pub fn is_idle(&self) -> bool {
        self.idle
    }
    fn event(&mut self, event: Event) {
        self.trace.push(TraceEntry {
            cycle: self.cycles,
            pc: self.pc,
            event,
        });
    }
    fn enqueue(&mut self, effect: Effect, latency: u8) -> Result<(), FaultKind> {
        let due = self.cycles + latency as u64;
        if let Effect::Register(n, _) = effect {
            let mut occupied = self.pending_mask;
            while occupied != 0 {
                let k = occupied.trailing_zeros() as usize;
                occupied &= occupied - 1;
                let p = self.pending[k].unwrap();
                if p.due == due && matches!(p.effect, Effect::Register(m, _) if n == m) {
                    return Err(FaultKind::WriteConflict);
                }
            }
        }
        let k = (!self.pending_mask).trailing_zeros() as usize;
        if k == 128 {
            return Err(FaultKind::PipelineFull);
        }
        self.pending[k] = Some(Pending {
            due,
            effect,
            origin: self.instruction_pc,
            instruction: self.instruction,
        });
        self.pending_mask |= 1u128 << k;
        Ok(())
    }
    fn put(&mut self, n: usize, value: u32, latency: u8) -> Result<(), FaultKind> {
        if n >= 64 {
            return Err(FaultKind::Operand);
        }
        self.enqueue(Effect::Register(n as u8, value), latency)
    }
    fn put_pair(&mut self, n: usize, value: u64, low: u8, high: u8) -> Result<(), FaultKind> {
        if n & 1 != 0 || n >= 63 {
            return Err(FaultKind::Operand);
        }
        self.put(n, value as u32, low)?;
        self.put(n + 1, (value >> 32) as u32, high)
    }
    fn pair(&self, n: usize) -> Result<u64, FaultKind> {
        if n & 1 != 0 || n >= 63 {
            return Err(FaultKind::Operand);
        }
        Ok(self.regs[n] as u64 | ((self.regs[n + 1] as u64) << 32))
    }
    fn condition(&self, c: Condition) -> bool {
        match c {
            Condition::Always => true,
            Condition::Register { register, zero } => (self.regs[register as usize] == 0) == zero,
        }
    }
    fn clock(&mut self, bus: &mut impl Bus) -> Result<(), FaultKind> {
        self.cycles += 1;
        let mut float_mask = 0u128;
        let mut occupied = self.pending_mask;
        while occupied != 0 {
            let k = occupied.trailing_zeros() as usize;
            occupied &= occupied - 1;
            if let Some(p) = self.pending[k]
                && p.due <= self.cycles {
                if matches!(p.effect, Effect::FloatRead(_)) {
                    // Keep the job in its occupied slot until all E-stage
                    // writebacks finish; no large temporary is zeroed on
                    // every simulated cycle.
                    float_mask |= 1u128 << k;
                    continue;
                }
                self.pending[k] = None;
                self.pending_mask &= !(1u128 << k);
                match p.effect {
                    Effect::FloatRead(_) => unreachable!(),
                    Effect::FloatFlags(n, v) => self.control[n as usize] |= v,
                    Effect::Register(n, v) => self.regs[n as usize] = v,
                    Effect::Control(n, v) => match n as usize {
                        CSR => {
                            self.control[CSR] = (self.control[CSR] & 0xffff0100) | (v & 0xfeff);
                            self.control[TSR] = (self.control[TSR] & !1) | (v & 1);
                        }
                        TSR => {
                            self.control[TSR] = v;
                            self.control[CSR] = (self.control[CSR] & !1) | (v & 1);
                        }
                        FADCR | FAUCR | FMCR => self.control[n as usize] = v & 0x07ff07ff,
                        ISR => {
                            self.enqueue(Effect::Flags(v & 0xfff0, true), 1)?;
                        }
                        ICR => {
                            self.enqueue(Effect::Flags(v & 0xfff0, false), 1)?;
                        }
                        ISTP => self.control[ISTP] = v & !0x3ff,
                        IER => self.control[IER] = v & 0xfff3,
                        _ => self.control[n as usize] = v,
                    },
                    Effect::Flags(v, set) => {
                        if set {
                            self.control[IFR] |= v;
                        } else {
                            self.control[IFR] &= !v;
                        }
                    }
                    Effect::Branch(target, returning) => {
                        self.loop_state = None;
                        if !returning {
                            self.control[TSR] &= !(1 << 14);
                            self.loop_restart = false;
                        }
                        self.pc = target;
                        self.event(Event::Branch);
                    }
                    Effect::Load(a, n, d, signed) => {
                        let value = match bus.load(a, n) {
                            Ok(v) => v,
                            Err(e) => {
                                self.instruction_pc = p.origin;
                                self.instruction = p.instruction;
                                return Err(FaultKind::Bus(e));
                            }
                        };
                        if n == 8 {
                            self.put_pair(d, value, 2, 2)?;
                        } else {
                            let value = if signed && n == 1 {
                                value as i8 as i32 as u32
                            } else if signed && n == 2 {
                                value as i16 as i32 as u32
                            } else {
                                value as u32
                            };
                            self.put(d, value, 2)?;
                        }
                    }
                    Effect::Store(a, n, v) => {
                        if let Err(e) = bus.store(a, n, v) {
                            self.instruction_pc = p.origin;
                            self.instruction = p.instruction;
                            return Err(FaultKind::Bus(e));
                        }
                    }
                }
            }
        }
        while float_mask != 0 {
            let k = float_mask.trailing_zeros() as usize;
            float_mask &= float_mask - 1;
            let Effect::FloatRead(job) = self.pending[k].take().unwrap().effect else {
                unreachable!()
            };
            self.pending_mask &= !(1u128 << k);
            self.read_float(job)?;
        }
        bus.tick().map_err(FaultKind::Bus)?;
        // SPRUFE8B 5.4.1: detect low-to-high transitions, then latch IFR
        // two cycles later. A held input must not reenter after B IRP.
        self.control[IFR] |= self.interrupt_delay[0] as u32;
        self.interrupt_delay[0] = self.interrupt_delay[1];
        let lines = bus.interrupts();
        self.interrupt_delay[1] = lines & !self.interrupt_lines;
        self.interrupt_lines = lines;
        Ok(())
    }
    fn slot(&mut self, bus: &impl Bus, address: u32) -> Result<crate::Slot, FaultKind> {
        if address & 1 != 0 {
            return Err(FaultKind::Decode(DecodeError::NotInstruction));
        }
        let base = address & !31;
        let words = bus.fetch_packet(base).map_err(FaultKind::Bus)?;
        let index = (base >> 5) as usize % self.decoded.len();
        if self.decoded[index]
            .as_ref()
            .is_none_or(|c| c.address != base || c.words != words)
        {
            // Check the header before retaining a packet.
            FetchPacket::from_words(base, words).map_err(FaultKind::Decode)?;
            self.decoded[index] = Some(DecodedFetch {
                address: base,
                words,
                slots: [None; 16],
            });
        }
        let cached = self.decoded[index].as_mut().unwrap();
        let offset = ((address & 31) / 2) as usize;
        if cached.slots[offset].is_none() {
            cached.slots[offset] = Some(
                FetchPacket::from_words(base, words)
                    .map_err(FaultKind::Decode)?
                    .at(address)
                    .map_err(FaultKind::Decode)?,
            );
        }
        Ok(cached.slots[offset].unwrap())
    }
    fn loop_start_nearby(&mut self, bus: &impl Bus) -> bool {
        // 5.4.2: the current and preceding two pipeline packets cannot
        // contain SPLOOP. In this issue-only model these are the next two
        // cycles of program issue. Lookahead has no bus side effects and
        // does not turn an error in unissued code into an architectural fault.
        let mut address = self.pc;
        let mut cycles = 0;
        while cycles <= 2 {
            let mut duration = 1;
            for count in 0..8 {
                let Ok(slot) = self.slot(bus, address) else {
                    return false;
                };
                let Ok(i) = slot.instruction else {
                    return false;
                };
                if matches!(i.form.mnemonic, "SPLOOP" | "SPLOOPD" | "SPLOOPW") {
                    return true;
                }
                duration = duration.max(i.cycles());
                address = slot.next_address;
                if !slot.parallel {
                    break;
                }
                if count == 7 {
                    return false;
                }
            }
            cycles += duration;
        }
        false
    }
    fn interrupt_ready(&self) -> bool {
        self.cycles >= self.interrupt_block_until
            && self.control[CSR] & 1 != 0
            && self.control[IER] & 2 != 0 // NMIE (SPRUFE8B 5.4.2).
            && self.control[IFR] & self.control[IER] & 0xfff0 != 0
    }
    fn interrupt(&mut self) {
        let pending = self.control[IFR] & self.control[IER] & 0xfff0;
        let n = pending.trailing_zeros();
        let loop_address = self.loop_interrupt.take();
        self.control[IRP] = loop_address.unwrap_or(self.pc);
        self.control[CSR] = (self.control[CSR] & !3) | ((self.control[CSR] & 1) << 1);
        self.control[IFR] &= !(1 << n);
        self.control[27] = self.control[TSR] | if loop_address.is_some() { 1 << 14 } else { 0 };
        self.control[TSR] = (self.control[TSR] & !((1 << 14) | (1 << 10) | 1)) | (1 << 9);
        self.loop_restart = false;
        self.pc = (self.control[ISTP] & !0x3ff) + n * 32;
        self.idle = false;
        self.event(Event::Interrupt);
    }
    /// Issue one execute packet and its architecturally inserted NOP cycles.
    /// Any error latches a stop; callers cannot resume a partially issued packet.
    pub fn step(&mut self, bus: &mut impl Bus) -> Result<(), Fault> {
        if let Some(f) = self.fault {
            return Err(f);
        }
        let result = self.issue(bus);
        result.map_err(|kind| {
            let f = Fault {
                pc: self.instruction_pc,
                kind,
                instruction: self.instruction,
            };
            self.event(Event::Fault);
            self.fault = Some(f);
            f
        })
    }
    fn issue(&mut self, bus: &mut impl Bus) -> Result<(), FaultKind> {
        self.instruction = None;
        self.instruction_pc = self.pc;
        // SPRUFE8B 7.9.2, 7.13: finish launched iterations, stop fetching
        // the post-kernel stream, then vector with the SPLOOP packet in IRP.
        if self.interrupt_ready()
            && self.loop_state.is_some_and(|l| {
                l.loaded
                    && !l.skip
                    && l.drain.is_none()
                    && l.elapsed >= 4
                    && l.elapsed % l.ii as u64 == 0
                    && self.control[ILC] >= (l.dynlen as u32).div_ceil(l.ii as u32)
            })
        {
            let l = self.loop_state.as_mut().unwrap();
            l.drain = Some(l.elapsed);
            l.interrupt = true;
            self.loop_interrupt = Some(l.address);
            // The preceding stage boundary already decremented ILC. On the
            // boundary selecting interrupt drain it must retain that count:
            // after the epilog ILC is the number of unlaunched iterations.
            self.control[ILC] += 1;
        }
        if self.loop_state.is_none() && self.interrupt_ready() && !self.loop_start_nearby(bus) {
            // Stop issuing at the first annulled packet while older issued
            // results complete (SPRUFE8B 5.4.4). Waiting for a naturally empty
            // pipeline can starve an IRQ in a continuously loaded poll loop.
            // No branch may remain outstanding at this boundary.
            if self.pending_mask != 0 {
                return self.clock(bus);
            }
            self.interrupt();
            self.instruction_pc = self.pc;
        }
        if self.idle {
            self.event(Event::Idle);
            return self.clock(bus);
        }
        let mut instructions = [(None, 0); 8];
        let mut next = self.pc;
        let mut header = false;
        let mut count = 0;
        let fetch_enabled = self.loop_state.is_none_or(|l| {
            !l.loaded || (!l.interrupt && l.drain.is_some_and(|d| l.elapsed >= d + l.delay as u64))
        });
        // Decode the whole packet before issuing any part of it. The loop
        // ends at the first non-parallel slot (or a decode fault); the guard
        // only decides whether a packet is fetched at all this cycle.
        if fetch_enabled {
            loop {
                if count >= 8 || (count == 7 && header) {
                    return Err(FaultKind::Decode(DecodeError::TooManyParallel));
                }
                let slot = self.slot(bus, next)?;
                header |= slot.header.is_some();
                if count == 7 && header {
                    return Err(FaultKind::Decode(DecodeError::TooManyParallel));
                }
                instructions[count] = (
                    Some(slot.instruction.map_err(FaultKind::Decode)?),
                    slot.address,
                );
                count += 1;
                next = slot.next_address;
                if !slot.parallel {
                    break;
                }
            }
        }
        let restart_packet = self.loop_restart
            && instructions[..count]
                .iter()
                .any(|(i, _)| matches!(i.unwrap().form.mnemonic, "SPLOOP" | "SPLOOPD"));
        self.event(Event::Packet);
        let mut cycles = 1;
        let mask = instructions[..count]
            .iter()
            .find_map(|(i, _)| i.filter(|i| i.form.mnemonic == "SPMASK"))
            .map(unit_mask)
            .unwrap_or(0);
        for (i, _) in instructions[..count].iter().copied() {
            cycles = cycles.max(i.unwrap().cycles());
        }
        let mut units = 0;
        for (i, _) in instructions[..count].iter().copied() {
            let unit = unit_bit(i.unwrap());
            if units & unit != 0 {
                return Err(FaultKind::UnitConflict);
            }
            units |= unit;
        }
        let before = self.loop_state;
        if let Some(l) = before
            && !l.loaded && self.cycles >= l.started {
            if l.count >= self.loop_packets.len() || l.elapsed >= 48 {
                return Err(FaultKind::Operand);
            }
            self.loop_packets[l.count] = Some(LoopPacket {
                instructions,
                count,
                offset: l.elapsed as u8,
                mask,
            });
            self.loop_state.as_mut().unwrap().count += 1;
        }
        let mut issued_units = 0;
        for (i, a) in instructions[..count].iter().copied() {
            let i = i.unwrap();
            let restarting = before.is_some_and(|l| !l.loaded && l.restart);
            let restart_suppressed = (restart_packet
                && !matches!(i.form.mnemonic, "SPLOOP" | "SPLOOPD"))
                || (restarting && (unit_bit(i) & mask != 0 || i.form.mnemonic == "BNOP"));
            if restart_suppressed {
                continue;
            }
            issued_units |= unit_bit(i);
            if i.branch(a).is_some() {
                self.interrupt_block_until = self.cycles + 6;
            }
            let masked = unit_bit(i) & mask != 0;
            let suppressed = before.is_some_and(|l| !l.loaded && l.skip)
                && !masked
                && !matches!(i.form.mnemonic, "SPKERNEL" | "SPMASK");
            if !suppressed
                && (self.condition(i.condition())
                    || matches!(i.form.mnemonic, "SPLOOP" | "SPLOOPD" | "SPLOOPW"))
            {
                self.execute(i, a, next, bus)?;
            }
        }
        self.pc = next;
        for cycle in 0..cycles {
            let current_mask = if cycle == 0 && !before.is_some_and(|l| l.restart) {
                mask
            } else {
                0
            };
            let mut used_units = if cycle == 0 { issued_units } else { 0 };
            if let Some(l) = self.loop_state
                && self.cycles >= l.started {
                    // Each buffered packet is replayed at the same ii residue.
                    // Operands for every overlaid packet see the same registers.
                    for index in 0..l.count {
                        let packet = self.loop_packets[index].unwrap();
                        let offset = packet.offset as u64;
                        if l.skip
                            || l.elapsed <= offset
                            || !(l.elapsed - offset).is_multiple_of(l.ii as u64)
                            || l.drain.is_some_and(|d| l.elapsed >= d + offset)
                        {
                            continue;
                        }
                        for (i, a) in packet.instructions[..packet.count].iter().copied() {
                            let i = i.unwrap();
                            if unit_bit(i) == 0 || unit_bit(i) & (packet.mask | current_mask) != 0 {
                                continue;
                            }
                            let unit = unit_bit(i);
                            if used_units & unit != 0 {
                                return Err(FaultKind::UnitConflict);
                            }
                            used_units |= unit;
                            if self.condition(i.condition()) {
                                self.execute(i, a, next, bus)?;
                            }
                        }
                    }
                    let mut updated = self.loop_state.unwrap();
                    updated.elapsed += 1;
                    if updated.elapsed.is_multiple_of(updated.ii as u64)
                        && updated.drain.is_none()
                        && (!updated.delayed || updated.elapsed >= 4)
                    {
                        if self.control[ILC] == 0 {
                            updated.drain = Some(updated.elapsed);
                        } else {
                            self.control[ILC] -= 1;
                        }
                    }
                    if updated.loaded
                        && updated.elapsed.is_multiple_of(updated.ii as u64)
                        && (updated.skip
                        || updated
                            .drain
                            .is_some_and(|d| updated.elapsed >= d + updated.dynlen as u64))
                {
                    self.loop_state = None;
                    self.control[TSR] &= !(1 << 14);
                } else {
                    self.loop_state = Some(updated);
                }
            }
            self.clock(bus)?;
        }
        Ok(())
    }
    fn execute(
        &mut self,
        i: Instruction,
        address: u32,
        next: u32,
        bus: &mut impl Bus,
    ) -> Result<(), FaultKind> {
        self.instruction = Some((i.form.mnemonic, i.form.manual_page));
        self.instruction_pc = address;
        let unsupported = || FaultKind::Unsupported {
            mnemonic: i.form.mnemonic,
            page: i.form.manual_page,
        };
        if let Some(b) = i.branch(address) {
            let taken = match b.test {
                BranchTest::Predicate => true,
                BranchTest::Bpos { register } => (self.regs[register as usize] as i32) >= 0,
                BranchTest::Bdec { register } => {
                    let v = self.regs[register as usize];
                    if (v as i32) >= 0 {
                        self.put(register as usize, v.wrapping_sub(1), 1)?;
                        true
                    } else {
                        false
                    }
                }
            };
            if taken {
                let target = match b.target {
                    BranchTarget::Address(a) => a,
                    BranchTarget::Register(r) => self.regs[r as usize],
                    BranchTarget::Irp => {
                        self.loop_restart = self.control[27] & (1 << 14) != 0;
                        self.enqueue(
                            Effect::Control(
                                TSR as u8,
                                (self.control[27] & !1) | ((self.control[CSR] >> 1) & 1),
                            ),
                            1,
                        )?;
                        self.control[IRP]
                    }
                    BranchTarget::Nrp => return Err(unsupported()),
                };
                if b.call {
                    self.put(3 + side(i), next, 1)?;
                }
                self.enqueue(
                    Effect::Branch(target, matches!(b.target, BranchTarget::Irp)),
                    6,
                )?;
            }
            return Ok(());
        }
        match i.form.mnemonic {
            "SPLOOP" | "SPLOOPD" => {
                // Predicated loops select nested reload, not packet predication.
                // Conditional nested reload remains an explicit stop.
                if self.loop_state.is_some() || i.condition() != Condition::Always {
                    return Err(unsupported());
                }
                let ii = if i.len == 4 {
                    i.field("ii_minus_1").unwrap()
                } else {
                    (i.opcode >> 7 & 7) | (i.opcode >> 11 & 8)
                } + 1;
                if ii > 14 {
                    return Err(FaultKind::Operand);
                }
                let restart = self.loop_restart;
                self.loop_restart = false;
                let delayed = i.form.mnemonic == "SPLOOPD" && !restart;
                let skip = !delayed && self.control[ILC] == 0;
                if !delayed && !skip {
                    self.control[ILC] -= 1;
                }
                self.loop_state = Some(LoopState {
                    count: 0,
                    elapsed: 0,
                    ii: ii as u8,
                    delayed,
                    started: self.cycles + 1,
                    loaded: false,
                    dynlen: 0,
                    drain: None,
                    delay: 0,
                    skip,
                    address: self.pc,
                    restart,
                    interrupt: false,
                });
                self.control[TSR] |= 1 << 14;
                return Ok(());
            }
            "SPKERNEL" => {
                let l = self.loop_state.as_mut().ok_or(FaultKind::Operand)?;
                if l.loaded {
                    return Err(FaultKind::Operand);
                }
                let field = if i.len == 4 {
                    i.field("fstg/fcyc").unwrap()
                } else {
                    (i.opcode & 1) << 5 | (i.opcode >> 7 & 7) | (i.opcode >> 11 & 24)
                };
                let bits = if l.ii == 1 {
                    0
                } else {
                    8 - (l.ii - 1).leading_zeros() as u8
                };
                // SPRUFE8B table 3-29: cycle grows from the low end,
                // stage grows in reverse order from the high end. Remove
                // cycle bits before reversing the remaining stage field.
                let stage = (field as u8 >> bits).reverse_bits() >> (2 + bits);
                l.delay = stage * l.ii + (field as u8 & ((1 << bits) - 1));
                l.loaded = true;
                l.dynlen = l.elapsed as u8 + 1;
                return Ok(());
            }
            "SPMASK" => return Ok(()),
            "NOP" => return Ok(()),
            "IDLE" => {
                self.idle = true;
                return Ok(());
            }
            "DINT" => {
                self.enqueue(
                    Effect::Control(
                        TSR as u8,
                        (self.control[TSR] & !3) | ((self.control[CSR] & 1) << 1),
                    ),
                    1,
                )?;
                return Ok(());
            }
            "RINT" => {
                self.enqueue(
                    Effect::Control(
                        TSR as u8,
                        (self.control[TSR] & !3) | ((self.control[TSR] >> 1) & 1),
                    ),
                    1,
                )?;
                return Ok(());
            }
            "MVC" => {
                if i.len == 2 {
                    if i.form.layout != "Sx1" || side(i) != 32 {
                        return Err(unsupported());
                    }
                    return self.enqueue(
                        Effect::Control(ILC as u8, self.regs[compact_reg(i, "src2/dst")?]),
                        4,
                    );
                }
                let crhi = i.field("crhi").unwrap();
                let crlo = i.field("crlo").unwrap();
                if crhi != 0 && !(crhi < 16 && matches!(crlo, 0..=4 | 6..=7)) {
                    return Err(unsupported());
                }
                let cr = i.field("crlo").ok_or(FaultKind::Operand)? as usize;
                if !matches!(cr, 0..=7 | 13..=14 | 16..=20 | 26..=28) {
                    return Err(unsupported());
                }
                if let Some(d) = i.field("dst") {
                    let value = if cr == 16 {
                        address & !31
                    } else {
                        self.control[cr]
                    };
                    return self.put(32 + d as usize, value, 1);
                }
                let r = i.field("src2").ok_or(FaultKind::Operand)? as usize
                    + (32 ^ if i.field("x") == Some(1) { 32 } else { 0 });
                return self.enqueue(
                    Effect::Control(cr as u8, self.regs[r]),
                    if matches!(cr, ILC | RILC) { 4 } else { 1 },
                );
            }
            m if m.starts_with("LD") || m.starts_with("ST") => return self.memory(i, bus),
            _ => {}
        }
        if i.len == 2 {
            return self.compact(i);
        }
        let d = i.field("dst").ok_or_else(unsupported)? as usize + side(i);
        // SUB .L op=0010111 crosses src1, unlike the usual src2 cross path
        // (SPRUFE8B p.528). Keep the operand order for subtraction.
        let cross_first = i.form.mnemonic == "SUB" && matches!(i.form.value, 0x2f8 | 0x6f8)
            || i.form.mnemonic == "ADDU" && i.form.value == 0x538
            || i.form.mnemonic == "CMPLTU" && i.form.value == 0xbb8
            // SPRUFE8B pp.541/544: .L SUBSP/SUBDP cross src1.
            // Only the .S alternative reverses encoded subtraction order.
            || matches!(i.form.value, 0x2b8 | 0x3b8) && matches!(i.form.mnemonic, "SUBSP" | "SUBDP");
        let cross = if i.field("x") == Some(1) { 32 } else { 0 };
        let r2 = i.field("src2").or(i.field("src")).unwrap_or(0) as usize
            + (side(i) ^ if cross_first { 0 } else { cross });
        let b = self.regs[r2];
        let r1 = i.field("src1").or(i.field("src1/cst5")).unwrap_or(0);
        let r1_index = (side(i) ^ if cross_first { cross } else { 0 }) + (r1 as usize & 31);
        let a = self.regs[r1_index];
        let op = i.field("op").unwrap_or(0);
        let m = i.form.mnemonic;
        let signed_imm = sign_extend(r1, 5) as u32;
        let scalar = |v| self.scalar_form(i).then_some(v).ok_or_else(unsupported);
        let v = match m {
            "MVK" => sign_extend(
                i.field("cst16")
                    .or(i.field("cst5"))
                    .ok_or_else(unsupported)?,
                if i.field("cst16").is_some() { 16 } else { 5 },
            ) as u32,
            "MVKH" => (self.regs[d] & 0xffff) | (i.field("cst16").unwrap() << 16),
            "MV" => scalar(b)?,
            "MVD" => return self.put(d, b, 4),
            "ADDK" => self.regs[d].wrapping_add(sign_extend(i.field("cst16").unwrap(), 16) as u32),
            "ADDKPC" => (address & !31).wrapping_add((sign_extend(r1, 7) << 2) as u32),
            "ADD" | "SUB" | "AND" | "OR" | "XOR" | "CMPEQ" | "CMPGT" | "CMPLT" | "CMPGTU"
            | "CMPLTU" => {
                if m == "CMPLTU" && matches!(i.form.value, 0xb98 | 0xbb8) {
                    // SPRUFE8B p.211: ucst5/uint against a local ulong.
                    let lhs = if i.form.value == 0xb98 { r1 } else { a };
                    return self.put(
                        d,
                        ((lhs as u64) < (self.pair(r2)? & 0xff_ffff_ffff)) as u32,
                        1,
                    );
                }
                if m == "SUB" && matches!(i.form.value, 0x498 | 0x4f8 | 0x6f8) {
                    // SPRUFE8B p.528: signed immediate minus slong, or
                    // two signed words with a 40-bit result. Only eight
                    // high bits belong to a long destination register.
                    let (lhs, rhs) = if i.form.value == 0x498 {
                        (
                            signed_imm as i32 as i64,
                            ((self.pair(r2)? << 24) as i64) >> 24,
                        )
                    } else {
                        (a as i32 as i64, b as i32 as i64)
                    };
                    return self.put_pair(d, lhs.wrapping_sub(rhs) as u64 & 0xff_ffff_ffff, 1, 1);
                }
                scalar(0)?;
                let imm = match i.form.unit {
                    Unit::L => i.form.value & 0x20 == 0,
                    Unit::S => i.form.value & 0x40 == 0,
                    Unit::D => {
                        if i.field("x").is_some() {
                            i.form.value & 0x40 != 0
                        } else {
                            i.form.value & 0x100 != 0
                        }
                    }
                    _ => false,
                };
                let a = if imm {
                    if m.ends_with('U') || i.form.unit == Unit::D && i.field("x").is_none() {
                        r1
                    } else {
                        signed_imm
                    }
                } else {
                    a
                };
                match m {
                    "ADD" => a.wrapping_add(b),
                    "SUB" => {
                        if i.form.unit == Unit::D && i.field("x").is_none() || i.form.value == 0xd70
                        {
                            b.wrapping_sub(a)
                        } else {
                            a.wrapping_sub(b)
                        }
                    }
                    "AND" => a & b,
                    "OR" => a | b,
                    "XOR" => a ^ b,
                    "CMPEQ" => (a == b) as u32,
                    "CMPGT" => ((a as i32) > (b as i32)) as u32,
                    "CMPLT" => ((a as i32) < (b as i32)) as u32,
                    "CMPGTU" => (a > b) as u32,
                    _ => (a < b) as u32,
                }
            }
            "ADDAB" | "ADDAH" | "ADDAW" | "ADDAD" | "SUBAB" | "SUBAH" | "SUBAW" => {
                let shift = match m.as_bytes()[4] {
                    b'H' => 1,
                    b'W' => 2,
                    b'D' => 3,
                    _ => 0,
                };
                let (b, a) = if let Some(v) = i.field("ucst15") {
                    (self.regs[46 + i.field("y").unwrap() as usize], v)
                } else {
                    (
                        b,
                        if i.form.value & if m == "ADDAD" { 0x80 } else { 0x100 } != 0 {
                            r1
                        } else {
                            a
                        },
                    )
                };
                if m.starts_with("SUB") {
                    b.wrapping_sub(a << shift)
                } else {
                    b.wrapping_add(a << shift)
                }
            }
            "ADDU" => {
                // SPRUFE8B p.135: uint+xuint or xuint+ulong, both to ulong.
                let rhs = if i.form.value == 0x538 {
                    self.pair(r2)? & 0xff_ffff_ffff
                } else {
                    b as u64
                };
                return self.put_pair(d, (a as u64 + rhs) & 0xff_ffff_ffff, 1, 1);
            }
            "NEG" => scalar(b.wrapping_neg())?,
            "SUBC" => {
                // SPRUFE8B p.539: compare the unsigned operands before
                // truncating the conditional subtraction and left shift.
                if a >= b {
                    a.wrapping_sub(b).wrapping_shl(1) | 1
                } else {
                    a.wrapping_shl(1)
                }
            }
            "NOT" => !b,
            "ANDN" => a & !b,
            "SHL" | "SHR" | "SHRU" => {
                if m == "SHRU" && matches!(i.form.value, 0x920 | 0x960) {
                    // Unsigned 40-bit pair form, SPRUFE8B pp.457-458.
                    if i.field("x") != Some(0) {
                        return Err(FaultKind::Operand);
                    }
                    let n = if op & 1 == 0 { r1 } else { a & 63 };
                    let source = self.pair(r2)? & 0xff_ffff_ffff;
                    let value = if n >= 40 { 0 } else { source >> n };
                    return self.put_pair(d, value, 1, 1);
                }
                if !matches!(i.form.value, 0xca0 | 0xce0 | 0xda0 | 0xde0 | 0x9a0 | 0x9e0) {
                    return Err(unsupported());
                }
                let n = if op & 1 == 0 { r1 } else { a & 63 };
                match m {
                    "SHL" => {
                        if n > 31 {
                            0
                        } else {
                            b << n
                        }
                    }
                    "SHRU" => {
                        if n > 31 {
                            0
                        } else {
                            b >> n
                        }
                    }
                    _ => (b as i32 >> n.min(31)) as u32,
                }
            }
            "ROTL" => {
                // SPRUFE8B pp.414-415: only the low five count bits
                // participate; register and ucst5 forms both write in E2.
                let n = if op == 30 { r1 } else { a & 31 };
                return self.put(d, b.rotate_left(n), 2);
            }
            "EXT" | "EXTU" | "SET" | "CLR" => {
                let (l, r) = if let Some(c) = i.field("csta") {
                    (c, i.field("cstb").unwrap())
                } else {
                    (a >> 5 & 31, a & 31)
                };
                match m {
                    "EXT" => ((b << l) as i32 >> r) as u32,
                    "EXTU" => (b << l) >> r,
                    _ => {
                        let mask = if l <= r {
                            (u32::MAX << l) & (u32::MAX >> (31 - r))
                        } else {
                            0
                        };
                        if m == "SET" { b | mask } else { b & !mask }
                    }
                }
            }
            "NORM" => {
                scalar(0)?;
                (if b & 0x80000000 != 0 { !b } else { b })
                    .leading_zeros()
                    .saturating_sub(1)
            }
            "LMBD" => {
                let test = if i.form.value & 0x20 != 0 { r1 } else { a };
                (if test & 1 == 0 { !b } else { b }).leading_zeros()
            }
            "PACK2" => (a << 16) | (b & 0xffff),
            "PACKH2" => (a & 0xffff0000) | (b >> 16),
            "PACKHL2" => (a & 0xffff0000) | (b & 0xffff),
            "PACKLH2" => (a << 16) | (b >> 16),
            "PACKL4" => (a & 0xff0000) << 8 | (a & 255) << 16 | (b & 0xff0000) >> 8 | (b & 255),
            "PACKH4" => {
                (a & 0xff000000) | (a & 0xff00) << 8 | (b & 0xff000000) >> 16 | (b & 0xff00) >> 8
            }
            "ADD2" | "SUB2" => {
                let lo = if m == "ADD2" {
                    (a as u16).wrapping_add(b as u16)
                } else {
                    (a as u16).wrapping_sub(b as u16)
                };
                let hi = if m == "ADD2" {
                    (a >> 16).wrapping_add(b >> 16)
                } else {
                    (a >> 16).wrapping_sub(b >> 16)
                };
                (hi << 16) | lo as u32
            }
            "SWAP2" => b.rotate_left(16),
            "SWAP4" => (b & 0xff00ff) << 8 | (b >> 8 & 0xff00ff),
            "BITR" => return self.put(d, b.reverse_bits(), 4),
            "MPY32" => {
                // SPRUFE8B pp.369-370: low word or signed register pair,
                // both operands captured at issue, E4 writeback.
                let product = (a as i32 as i64) * (b as i32 as i64);
                if i.form.value == 0xa00 {
                    return self.put_pair(d, product as u64, 4, 4);
                }
                return self.put(d, product as u32, 4);
            }
            "MPYIL" => {
                // SPRUFE8B p.339: signed low half of src1 times signed
                // src2, sign extended to 64 bits. Both words write in E4.
                let value = (a as i16 as i64) * (b as i32 as i64);
                return self.put_pair(d, value as u64, 4, 4);
            }
            "MPY" | "MPYH" | "MPYHL" | "MPYLH" | "MPYU" | "MPYUS" | "MPYSU" => {
                let aa = if m == "MPY" && op == 24 {
                    signed_imm as i32
                } else if m == "MPYH" || m == "MPYHL" {
                    (a as i32) >> 16
                } else if m == "MPYU" || m == "MPYUS" {
                    (a & 0xffff) as i32
                } else {
                    a as i16 as i32
                };
                let bb = if m == "MPYH" || m == "MPYLH" {
                    (b as i32) >> 16
                } else if m == "MPYU" || m == "MPYSU" {
                    (b & 0xffff) as i32
                } else {
                    b as i16 as i32
                };
                return self.put(d, aa.wrapping_mul(bb) as u32, 2);
            }
            _ => return self.floating(i, d, r1_index, r2),
        };
        self.put(d, v, 1)
    }
    fn scalar_form(&self, i: Instruction) -> bool {
        // Only 32-bit register variants; long operands need separate ports.
        match i.form.mnemonic {
            "ADD" => matches!(
                i.form.value,
                0x58 | 0x78 | 0x1a0 | 0x1e0 | 0x840 | 0x940 | 0xab0 | 0xaf0
            ),
            "SUB" => matches!(
                i.form.value,
                0xd8 | 0xf8 | 0x2f8 | 0x5a0 | 0x5e0 | 0x8c0 | 0x9c0 | 0xb30 | 0xd70
            ),
            "MV" => matches!(i.form.value, 0x58 | 0xfd8 | 0x940 | 0x1a0 | 0x8f0),
            "NEG" => matches!(i.form.value, 0xd8 | 0x5a0),
            "NORM" => i.form.value == 0xc78,
            m if m.starts_with("CMP") => i.form.value & 0x40 != 0,
            _ => true,
        }
    }
    fn compact(&mut self, i: Instruction) -> Result<(), FaultKind> {
        let unsupported = || FaultKind::Unsupported {
            mnemonic: i.form.mnemonic,
            page: i.form.manual_page,
        };
        let layout = i.form.layout;
        let bank = side(i);
        let cross = bank ^ if i.field("x") == Some(1) { 32 } else { 0 };
        let high = if i.header.unwrap().high_registers() {
            16
        } else {
            0
        };
        let f = |n| i.field(n).ok_or(FaultKind::Operand).map(|v| v as usize);
        let imm5 = (i.opcode >> 13 & 7) | (i.opcode >> 8 & 24);
        let mut d = if layout == "Dx5p" {
            47
        } else if i.field("dst").is_some() {
            compact_reg(i, "dst")?
        } else if i.field("src/dst").is_some() {
            compact_reg(i, "src/dst")?
        } else if i.field("src1/dst").is_some() {
            compact_reg(i, "src1/dst")?
        } else {
            compact_reg(i, "src2/dst")?
        };
        let mut a = if i.field("src1").is_some() {
            self.regs[compact_reg(i, "src1")?]
        } else if i.field("src1/dst").is_some() {
            self.regs[d]
        } else {
            0
        };
        let mut b = if i.field("src2").is_some() {
            self.regs[cross + high + f("src2")?]
        } else {
            self.regs[d]
        };
        let m = i.form.mnemonic;
        if layout == "L2c" || layout == "Lx3c" || layout == "Lx1c" {
            d = bank + f("dst")?;
        }
        if layout == "LSDmvto" {
            b = self.regs[cross + f("srcms")? * 8 + f("src2")?];
        }
        if layout == "LSDmvfr" {
            d = bank + f("dstms")? * 8 + f("dst")?;
        }
        let v = match m {
            "MV" => b,
            "MVK" => match layout {
                "Lx5" => sign_extend(imm5, 5) as u32,
                "Smvk8" => imm5 | (i.opcode & 96) | (i.opcode >> 3 & 128),
                "LSDx1" => i.field("op").unwrap() & 1,
                "LSDx1c" => i.field("ucst1").unwrap(),
                _ => return Err(unsupported()),
            },
            "ADDK" => self.regs[d].wrapping_add(imm5),
            "ADDAW" | "SUBAW" => {
                let v = if layout == "Dx5p" {
                    d = 47;
                    (i.opcode >> 13 & 7) | (i.opcode >> 5 & 24)
                } else if layout == "Dx5" {
                    imm5
                } else {
                    return Err(unsupported());
                };
                if m == "SUBAW" {
                    self.regs[47].wrapping_sub(v * 4)
                } else {
                    self.regs[47].wrapping_add(v * 4)
                }
            }
            "ADD" | "SUB" | "SADD" | "SSUB" => {
                if layout == "L3i" {
                    let v = i.field("cst3").unwrap();
                    a = if i.field("sn") == Some(1) {
                        v.wrapping_sub(8)
                    } else if v == 0 {
                        8
                    } else {
                        v
                    };
                }
                if matches!(layout, "Lx1" | "Sx1") {
                    a = if m == "SUB" { 0 } else { u32::MAX };
                }
                if layout == "Dx1" {
                    a = b;
                    b = 1;
                }
                if layout == "LSDx1" {
                    a = b;
                    b = 1;
                }
                if matches!(m, "SADD" | "SSUB") {
                    return Err(unsupported());
                }
                if m == "ADD" {
                    a.wrapping_add(b)
                } else {
                    a.wrapping_sub(b)
                }
            }
            "AND" => a & b,
            "OR" => a | b,
            "XOR" => {
                if layout == "LSDx1" {
                    b ^ 1
                } else {
                    a ^ b
                }
            }
            "CMPEQ" | "CMPGT" | "CMPLT" | "CMPGTU" | "CMPLTU" => {
                if layout == "Lx3c" {
                    a = i.field("ucst3").unwrap();
                }
                if layout == "Lx1c" {
                    a = i.field("ucst1").unwrap();
                }
                match m {
                    "CMPEQ" => (a == b) as u32,
                    "CMPGT" => ((a as i32) > (b as i32)) as u32,
                    "CMPLT" => ((a as i32) < (b as i32)) as u32,
                    "CMPGTU" => (a > b) as u32,
                    _ => (a < b) as u32,
                }
            }
            "SHL" | "SHR" | "SHRU" => {
                let n = match layout {
                    "Ssh5" => imm5,
                    "S3i" => {
                        let v = i.field("cst3").unwrap();
                        match v {
                            0 => 16,
                            7 => 8,
                            _ => v,
                        }
                    }
                    "S2sh" => a & 63,
                    _ => return Err(unsupported()),
                };
                match m {
                    "SHL" => {
                        if n > 31 {
                            0
                        } else {
                            b << n
                        }
                    }
                    "SHRU" => {
                        if n > 31 {
                            0
                        } else {
                            b >> n
                        }
                    }
                    _ => (b as i32 >> n.min(31)) as u32,
                }
            }
            "EXT" | "EXTU" if layout == "S2ext" => {
                let n = if i.field("op").unwrap() & 1 == 0 {
                    16
                } else {
                    24
                };
                if m == "EXT" {
                    ((b << n) as i32 >> n) as u32
                } else {
                    (b << n) >> n
                }
            }
            "EXTU" if layout == "Sc5" => {
                d = bank;
                (b << imm5) >> 31
            }
            "CLR" if layout == "Sc5" => b & !(1 << imm5),
            "SET" if layout == "Sc5" => b | (1 << imm5),
            _ => return Err(unsupported()),
        };
        self.put(d, v, 1)
    }
    fn memory(&mut self, i: Instruction, _bus: &mut impl Bus) -> Result<(), FaultKind> {
        let m = i.form.mnemonic;
        let load = m.starts_with("LD");
        let bytes = match m {
            "LDB" | "LDBU" | "STB" => 1,
            "LDH" | "LDHU" | "STH" => 2,
            "LDW" | "LDNW" | "STW" | "STNW" => 4,
            "LDDW" | "LDNDW" | "STDW" | "STNDW" => 8,
            _ => return Err(FaultKind::Operand),
        };
        let unaligned = m.contains('N');
        let (base, offset, mode, data) = if i.len == 4 {
            let data = i
                .field(if load { "dst" } else { "src" })
                .ok_or(FaultKind::Operand)? as usize
                * if bytes == 8 && unaligned { 2 } else { 1 }
                + side(i);
            if let Some(v) = i.field("ucst15") {
                (
                    46 + i.field("y").unwrap() as usize,
                    v * bytes as u32,
                    1,
                    data,
                )
            } else {
                let bank = i.field("y").unwrap() as usize * 32;
                let base = bank + i.field("baseR").unwrap() as usize;
                let mode = i.field("mode").unwrap();
                if !matches!(mode, 0 | 1 | 4 | 5 | 8..=15) {
                    return Err(FaultKind::Operand);
                }
                let off = i.field("offsetR/ucst5").unwrap();
                let off = if mode & 4 != 0 {
                    self.regs[bank + off as usize]
                } else {
                    off
                };
                let scale = if m == "LDNDW" || m == "STNDW" {
                    if i.field("sc") == Some(1) { 8 } else { 1 }
                } else {
                    bytes as u32
                };
                (base, off.wrapping_mul(scale), mode, data)
            }
        } else {
            let layout = i.form.layout;
            let high = if i.header.unwrap().high_registers() {
                16
            } else {
                0
            };
            let data = i.field("src/dst").unwrap() as usize
                * if bytes == 8 && layout != "Dpp" { 2 } else { 1 }
                + i.field("t").unwrap() as usize * 32
                + if layout == "Dpp" { 0 } else { high };
            if layout == "Dpp" {
                (
                    47,
                    (i.field("ucst").unwrap() + 1) * bytes as u32,
                    if load { 9 } else { 10 },
                    data,
                )
            } else if layout == "Dstk" {
                (
                    47,
                    ((i.opcode >> 13 & 3) | (i.opcode >> 5 & 28)) * 4,
                    1,
                    data,
                )
            } else {
                let base = side(i) + 4 + i.field("ptr").unwrap() as usize;
                let (offset, mode) = match layout {
                    "Doff4" | "Doff4DW" => ((i.opcode >> 13 & 7) | (i.opcode >> 8 & 8), 1),
                    "Dind" | "DindDW" => (
                        self.regs[side(i) + high + i.field("src1").unwrap() as usize],
                        1,
                    ),
                    "Dinc" | "DincDW" => (i.field("ucst").unwrap() + 1, 11),
                    "Ddec" | "DdecDW" => (i.field("ucst").unwrap() + 1, 8),
                    _ => {
                        return Err(FaultKind::Unsupported {
                            mnemonic: m,
                            page: i.form.manual_page,
                        });
                    }
                };
                let scale = if bytes == 8 && unaligned && matches!(layout, "Doff4DW" | "DindDW") {
                    1
                } else {
                    bytes as u32
                };
                (base, offset.wrapping_mul(scale), mode, data)
            }
        };
        let old = self.regs[base];
        let delta = if mode & 1 == 0 {
            offset.wrapping_neg()
        } else {
            offset
        };
        let mut updated = old.wrapping_add(delta);
        let n = base & 31;
        if (4..8).contains(&n) {
            let mode = self.control[AMR] >> ((n - 4) * 2 + if base >= 32 { 8 } else { 0 }) & 3;
            if mode == 3 {
                return Err(FaultKind::Operand);
            }
            if mode != 0 {
                let bk = self.control[AMR] >> (if mode == 1 { 16 } else { 21 }) & 31;
                let mask = u32::MAX >> (31 - bk);
                updated = (old & !mask) | (updated & mask);
            }
        }
        let addr = if mode & 10 == 10 { old } else { updated };
        if !unaligned && addr & (bytes as u32 - 1) != 0 {
            return Err(FaultKind::Bus(BusError::Alignment(addr)));
        }
        if mode & 8 != 0 {
            self.put(base, updated, 1)?;
        }
        if load {
            self.enqueue(Effect::Load(addr, bytes, data, m == "LDB" || m == "LDH"), 3)
        } else {
            let value = if bytes == 8 {
                self.pair(data)?
            } else {
                self.regs[data] as u64
            };
            self.enqueue(Effect::Store(addr, bytes, value), 3)
        }
    }
    fn floating(&mut self, i: Instruction, d: usize, a: usize, b: usize) -> Result<(), FaultKind> {
        let m = i.form.mnemonic;
        if matches!(
            m,
            "ADDDP" | "SUBDP" | "MPYDP" | "CMPEQDP" | "CMPLTDP" | "CMPGTDP" | "MPYSPDP"
        ) {
            let a = if m == "MPYSPDP" { a } else { a & !1 };
            let b = b & !1;
            let job = FloatRead {
                i,
                d,
                a,
                b,
                lo_a: self.regs[a],
                lo_b: self.regs[b],
                hi_a: 0,
                hi_b: 0,
                stage: 1,
            };
            return self.enqueue(Effect::FloatRead(job), 1);
        }
        let av = self.regs[a] as u64;
        let bv = if matches!(m, "ABSDP" | "DPINT" | "DPTRUNC" | "DPSP" | "RCPDP") {
            self.pair(b & !1)?
        } else {
            self.regs[b] as u64
        };
        self.float_result(i, d, av, bv, 0)
    }
    fn read_float(&mut self, mut j: FloatRead) -> Result<(), FaultKind> {
        let m = j.i.form.mnemonic;
        if m == "MPYDP" {
            if j.stage == 1 {
                if self.regs[j.a] != j.lo_a {
                    return Err(FaultKind::Operand);
                }
                j.hi_b = self.regs[j.b + 1];
                j.stage = 2;
                return self.enqueue(Effect::FloatRead(j), 1);
            }
            if j.stage == 2 {
                if self.regs[j.b] != j.lo_b {
                    return Err(FaultKind::Operand);
                }
                j.hi_a = self.regs[j.a + 1];
                j.stage = 3;
                return self.enqueue(Effect::FloatRead(j), 1);
            }
            if self.regs[j.a + 1] != j.hi_a || self.regs[j.b + 1] != j.hi_b {
                return Err(FaultKind::Operand);
            }
        } else {
            j.hi_b = self.regs[j.b + 1];
            if m != "MPYSPDP" {
                j.hi_a = self.regs[j.a + 1];
            } else if self.regs[j.a] != j.lo_a {
                return Err(FaultKind::Operand);
            }
        }
        self.float_result(
            j.i,
            j.d,
            j.lo_a as u64 | ((j.hi_a as u64) << 32),
            j.lo_b as u64 | ((j.hi_b as u64) << 32),
            j.stage,
        )
    }
    fn float_result(
        &mut self,
        i: Instruction,
        d: usize,
        a: u64,
        b: u64,
        elapsed: u8,
    ) -> Result<(), FaultKind> {
        use crate::float::{self, DP, SP};
        let m = i.form.mnemonic;
        let shift = if side(i) == 0 { 0 } else { 16 };
        let cr = if matches!(m, "ADDSP" | "SUBSP" | "ADDDP" | "SUBDP") || i.form.unit == Unit::L {
            FADCR
        } else if i.form.unit == Unit::M {
            FMCR
        } else {
            FAUCR
        };
        let mode = self.control[cr] >> (shift + 9) & 3;
        let unsupported = || FaultKind::Unsupported {
            mnemonic: m,
            page: i.form.manual_page,
        };
        let (bits, flags, low, high) = match m {
            "ADDSP" | "SUBSP" => {
                let (a, b) = if i.form.value == 0xeb8 {
                    (b, a)
                } else {
                    (a, b)
                };
                let (r, f) = float::binary(SP, a, b, m == "SUBSP", false, mode);
                let f = if i.form.value == 0xeb8 {
                    (f & !15) | ((f & 5) << 1) | ((f & 10) >> 1)
                } else {
                    f
                };
                (r, f, 4, 0)
            }
            "ADDDP" | "SUBDP" => {
                let reverse = i.form.value == 0xef8;
                let (a, b) = if reverse { (b, a) } else { (a, b) };
                let (r, f) = float::binary(DP, a, b, m == "SUBDP", false, mode);
                let f = if reverse {
                    (f & !15) | ((f & 5) << 1) | ((f & 10) >> 1)
                } else {
                    f
                };
                (r, f, 6, 7)
            }
            "MPYSP" => {
                let (r, f) = float::binary(SP, a, b, false, true, mode);
                (r, f, 4, 0)
            }
            "MPYDP" => {
                let (r, f) = float::binary(DP, a, b, false, true, mode);
                (r, f, 9, 10)
            }
            "MPYSP2DP" => {
                let (a, af) = float::convert(SP, DP, a, 0);
                let (b, bf) = float::convert(SP, DP, b, 0);
                let (r, f) = float::binary(DP, a, b, false, true, mode);
                (r, f | ((af & 10) >> 1) | (bf & 10), 4, 5)
            }
            "MPYSPDP" => {
                let (a, af) = float::convert(SP, DP, a, 0);
                let (r, f) = float::binary(DP, a, b, false, true, mode);
                (r, f | ((af & 10) >> 1), 6, 7)
            }
            "INTSP" | "INTSPU" | "INTDP" | "INTDPU" => {
                let dp = m.starts_with("INTDP");
                let (r, f) =
                    float::from_int(if dp { DP } else { SP }, b as u32, m.ends_with('U'), mode);
                (r, f, 4, if dp { 5 } else { 0 })
            }
            "SPDP" => {
                let (r, f) = float::convert(SP, DP, b, 0);
                (r, f, 1, 2)
            }
            "DPSP" => {
                let (r, f) = float::convert(DP, SP, b, mode);
                (r, f, 4, 0)
            }
            "RCPDP" | "RCPSP" => {
                let dp = m == "RCPDP";
                let (r, f) = float::reciprocal(if dp { DP } else { SP }, b);
                (r, f, 1, if dp { 2 } else { 0 })
            }
            "RSQRSP" => {
                let (r, f) = float::reciprocal_sqrt(SP, b);
                (r, f, 1, 0)
            }
            "ABSSP" | "ABSDP" => {
                let dp = m == "ABSDP";
                let (r, f) = float::absolute(if dp { DP } else { SP }, b);
                (r, f, 1, if dp { 2 } else { 0 })
            }
            "SPINT" | "SPTRUNC" | "DPINT" | "DPTRUNC" => {
                let (r, f) = float::to_int(
                    if m.starts_with("DP") { DP } else { SP },
                    b,
                    if m.ends_with("TRUNC") { 1 } else { mode },
                );
                (r as u64, f, 4, 0)
            }
            "CMPEQSP" | "CMPLTSP" | "CMPGTSP" | "CMPEQDP" | "CMPLTDP" | "CMPGTDP" => {
                let dp = m.ends_with("DP");
                let kind = if m.starts_with("CMPEQ") {
                    0
                } else if m.starts_with("CMPLT") {
                    1
                } else {
                    2
                };
                let (r, f) = float::compare(if dp { DP } else { SP }, a, b, kind);
                (r as u64, f, if dp { 2 } else { 1 }, 0)
            }
            _ => return Err(unsupported()),
        };
        if high == 0 {
            self.put(d, bits as u32, low - elapsed)?;
        } else {
            self.put_pair(d & !1, bits, low - elapsed, high - elapsed)?;
        }
        if flags != 0 {
            self.enqueue(Effect::FloatFlags(cr as u8, flags << shift), low - elapsed)?;
        }
        Ok(())
    }
}
fn side(i: Instruction) -> usize {
    i.field("s").unwrap_or(0) as usize * 32
}
fn compact_reg(i: Instruction, field: &str) -> Result<usize, FaultKind> {
    Ok(side(i)
        + i.field(field).ok_or(FaultKind::Operand)? as usize
        + if i.header.is_some_and(|h| h.high_registers()) {
            16
        } else {
            0
        })
}

fn unit_bit(i: Instruction) -> u8 {
    let unit = if i.form.unit == Unit::None {
        match i.field("unit") {
            Some(0) => Unit::L,
            Some(1) => Unit::S,
            Some(2) => Unit::D,
            _ => Unit::None,
        }
    } else {
        i.form.unit
    };
    let n = match unit {
        Unit::L => 0,
        Unit::S => 2,
        Unit::D => 4,
        Unit::M => 6,
        _ => return 0,
    };
    let side = if i.len == 2 && matches!(i.form.layout, "Dpp" | "Dstk" | "Dx5p") {
        true
    } else if i.len == 4 && (i.form.mnemonic.starts_with("LD") || i.form.mnemonic.starts_with("ST"))
    {
        // The 15-bit displacement forms always execute on .D2; y chooses
        // B14/B15, while s chooses the load/store data register file.
        i.field("ucst15").is_some() || i.field("y").unwrap_or(0) != 0
    } else {
        side(i) != 0 || i.form.unit == Unit::S && i.field("s").is_none()
    };
    1 << (n + u8::from(side))
}
fn unit_mask(i: Instruction) -> u8 {
    let mut mask = 0;
    for (n, name) in ["L1", "L2", "S1", "S2", "D1", "D2", "M1", "M2"]
        .iter()
        .enumerate()
    {
        if i.field(name) == Some(1) {
            mask |= 1 << n;
        }
    }
    mask
}
