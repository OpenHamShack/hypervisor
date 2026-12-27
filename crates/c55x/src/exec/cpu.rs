use super::registers::{AC, COUNT, ST, TA, XA};
use super::{Bus, BusError, Event, Memory, Reg, Registers, Trace, opaque};
use crate::{Address, DecodeError, Flow, Instruction, Qualifier, decode, decode_packet};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum StackMode {
    DualFast,
    DualSlow,
    UnifiedSlow,
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FaultKind {
    Decode(DecodeError),
    UnsupportedInstruction,
    UnsupportedMode,
    AddressMode,
    Memory(BusError),
    Io {
        port: u16,
        error: BusError,
    },
    ParallelConflict,
    LoopContext,
    InvalidRepeat,
    /// Debug/simulator service marker; no host service is inferred.
    SimulationTrigger,
}
/// Contains no private operands or opcode bytes, including in opaque ranges.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Fault {
    pub pc: u32,
    pub kind: FaultKind,
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Step {
    Executed,
    Idle,
    Interrupt(u8),
}

pub struct Cpu {
    pub registers: Registers,
    pub pc: u32,
    pub stack_mode: StackMode,
    pub packets: u64,
    single: Option<u32>,
    blocks: u8,
    local_blocks: u8,
    idle: bool,
    conditional: Option<(bool, bool)>,
    last_packet: Option<(u32, u8)>,
}
impl Cpu {
    pub fn new(entry: u32, stack_mode: StackMode) -> Self {
        Self {
            registers: Registers::default(),
            pc: entry & 0xffffff,
            stack_mode,
            packets: 0,
            single: None,
            blocks: 0,
            local_blocks: 0,
            idle: false,
            conditional: None,
            last_packet: None,
        }
    }
    /// Reset-vector bits 29:28 select the stack convention (SPRU371F 4.2).
    pub fn from_vector(vector: u32) -> Result<Self, FaultKind> {
        let mode = match (vector >> 28) & 3 {
            0 => StackMode::DualFast,
            1 => StackMode::DualSlow,
            2 => StackMode::UnifiedSlow,
            _ => return Err(FaultKind::UnsupportedMode),
        };
        Ok(Self::new(vector, mode))
    }
    pub fn is_idle(&self) -> bool {
        self.idle
    }
    /// Byte span of the last successfully committed, nonopaque packet.
    /// Includes packed companions and conditional trailers. Interrupt entry,
    /// idle ticks and faults have no executed instruction span.
    pub fn last_packet_span(&self) -> Option<(u32, u8)> {
        self.last_packet
    }

    pub fn step<const N: usize>(
        &mut self,
        memory: &mut impl Memory,
        bus: &mut impl Bus,
        trace: &mut Trace<N>,
    ) -> Result<Step, Fault> {
        let pc = self.pc;
        self.last_packet = None;
        self.step_inner(memory, bus, trace)
            .map_err(|kind| Fault { pc, kind })
    }
    fn step_inner<const N: usize>(
        &mut self,
        memory: &mut impl Memory,
        bus: &mut impl Bus,
        trace: &mut Trace<N>,
    ) -> Result<Step, FaultKind> {
        let pending = bus.interrupts();
        self.registers.write(
            Reg::Ifr0,
            self.registers.read(Reg::Ifr0) | u64::from(pending & 0xffff),
        );
        self.registers.write(
            Reg::Ifr1,
            self.registers.read(Reg::Ifr1) | u64::from(pending >> 16),
        );
        let enabled = (self.registers.read(Reg::Ifr0) & self.registers.read(Reg::Ier0)) as u32
            | ((self.registers.read(Reg::Ifr1) & self.registers.read(Reg::Ier1)) as u32) << 16;
        if self.conditional.is_none() && !self.registers.flag(Reg::St1, 11) && enabled != 0 {
            // C5517 priorities and IFR layout: SPRUH16B table 1-35.
            let vector = [
                24, 2, 16, 3, 4, 5, 17, 6, 7, 8, 18, 9, 10, 11, 19, 12, 13, 20, 21, 14, 15, 22, 23,
                25, 26,
            ]
            .into_iter()
            .find(|v| enabled & (1 << v) != 0)
            .ok_or(FaultKind::UnsupportedMode)?;
            let bit = u32::from(vector);
            if self.single.is_some() || self.blocks != 0 {
                return Err(FaultKind::LoopContext);
            }
            let vp = if (16..24).contains(&vector) {
                Reg::Ivph
            } else {
                Reg::Ivpd
            };
            let address = ((self.registers.read(vp) as u32) << 8) + u32::from(vector) * 8;
            let target = (u32::from(memory.read_byte(address + 1).map_err(FaultKind::Memory)?)
                << 16)
                | (u32::from(memory.read_byte(address + 2).map_err(FaultKind::Memory)?) << 8)
                | u32::from(memory.read_byte(address + 3).map_err(FaultKind::Memory)?);
            let mut e = Effects::new(&self.registers);
            e.interrupt(self.pc, self.stack_mode, memory)?;
            let fr = if bit < 16 { Reg::Ifr0 } else { Reg::Ifr1 };
            e.set(fr, e.regs.read(fr) & !(1 << (bit % 16)));
            e.set(Reg::St1, e.regs.read(Reg::St1) | (1 << 11));
            e.commit(memory, bus, trace, self.pc, !opaque(self.pc))?;
            self.registers = e.regs;
            if !opaque(self.pc) {
                trace.push(Event::Interrupt {
                    pc: self.pc,
                    vector,
                });
            }
            self.pc = target;
            self.idle = false;
            bus.tick(1);
            return Ok(Step::Interrupt(vector));
        }
        if self.idle {
            bus.tick(1);
            return Ok(Step::Idle);
        }
        let mut bytes = [0; 16];
        let mut length = 0;
        for (n, b) in bytes.iter_mut().enumerate() {
            match memory.read_byte((self.pc + n as u32) & 0xffffff) {
                Ok(v) => {
                    *b = v;
                    length += 1;
                }
                Err(_) => break,
            }
        }
        let p = decode_packet(&bytes[..length]).map_err(FaultKind::Decode)?;
        // XCC has special opcode placements outside the ordinary E-bit pair.
        // 96 introduces a group; 9E trails the affected group. The manuals
        // enumerate 9F but do not establish its framing here; reject it.
        let trailer = decode(&bytes[p.len as usize..length]).ok().filter(|i| {
            matches!(i.opcode_bits() >> 8, 0x9e | 0x9f)
                && matches!(i.mnemonic().as_str(), "XCC" | "XCCPART")
        });
        let packet_len = u32::from(p.len) + trailer.map_or(0, |i| u32::from(i.len));
        if trailer.is_some_and(|i| i.opcode_bits() >> 8 == 0x9f) {
            return Err(FaultKind::UnsupportedInstruction);
        }
        if packet_len > crate::MAX_PACKET_BYTES as u32 {
            return Err(FaultKind::Decode(DecodeError::TooLong));
        }
        // Include the conditional trailer in licensed-boundary suppression.
        let observe = !(0..packet_len).any(|n| opaque((self.pc + n) & 0xffffff));
        let following = (self.pc + packet_len) & 0xffffff;
        if p.second.is_some() {
            // I/O reads can consume device state. Until dual-bus arbitration is
            // modelled, reject I/O pairs before either side accesses a device.
            for i in [Some(p.first), p.second].into_iter().flatten() {
                if matches!(i.address(), Some(Address::Port16(_)))
                    || matches!(i.qualifier, Qualifier::ReadPort | Qualifier::WritePort)
                {
                    return Err(FaultKind::ParallelConflict);
                }
            }
        }
        let mut e = Effects::new(&self.registers);
        e.loop_context = encode_loops(self.blocks, self.local_blocks)?;
        let guard = trailer.filter(|i| i.opcode_bits() >> 8 == 0x9e);
        let mut conditional = if let Some(i) = guard {
            if self.conditional.is_some() {
                return Err(FaultKind::UnsupportedMode);
            }
            Some((
                e.condition(f(i, "CCCCCCC").unwrap())?,
                i.mnemonic().as_str() == "XCCPART",
            ))
        } else {
            self.conditional
        };
        let control = p.first.mnemonic();
        let control = matches!(control.as_str(), "XCC" | "XCCPART");
        let introduction = control.then_some(p.first);
        if (introduction.is_some() || guard.is_some())
            && (self.single.is_some()
                || (0..2).any(|n| {
                    self.blocks & (1 << n) != 0
                        && self.registers.read(loop_regs(n).1) as u32 == self.pc
                }))
        {
            return Err(FaultKind::InvalidRepeat);
        }
        // Evaluate against the incoming state, before a parallel companion
        // can update a tested register. Conditions on stores have additional
        // pipeline latency on silicon; this is a functional packet model.
        let introduced = introduction
            .map(|i| {
                e.condition(f(i, "CCCCCCC").unwrap())
                    .map(|value| (value, i.mnemonic().as_str() == "XCCPART"))
            })
            .transpose()?;
        if control {
            if conditional.is_some() || self.single.is_some() {
                return Err(FaultKind::InvalidRepeat);
            }
            // A trailing placement is not a standalone entry point.
            if p.first.opcode_bits() >> 8 != 0x96 {
                return Err(FaultKind::UnsupportedInstruction);
            }
            if p.second.is_some() {
                conditional = introduced;
            }
        }
        if conditional.is_some() {
            for i in [(!control).then_some(p.first), p.second]
                .into_iter()
                .flatten()
            {
                validate_conditional(i)?;
            }
        }
        if !control && let Some((false, partial)) = conditional {
            e.annul(p.first, partial, memory)?;
        }
        if !control && !matches!(conditional, Some((false, _))) {
            e.execute(
                p.first,
                self.pc,
                following,
                self.stack_mode,
                memory,
                bus,
                trace,
                observe,
            )?;
        }
        if let Some(i) = p.second {
            let mut second = Effects::new(&self.registers);
            second.loop_context = e.loop_context;
            if let Some((false, partial)) = conditional {
                second.annul(i, partial, memory)?;
            } else {
                second.execute(
                    i,
                    self.pc,
                    following,
                    self.stack_mode,
                    memory,
                    bus,
                    trace,
                    observe,
                )?;
            }
            e.merge(second)?;
        }
        if self.single == Some(self.pc)
            && (e.next.is_some() || e.repeat.is_some() || e.block.is_some() || e.idle)
        {
            return Err(FaultKind::InvalidRepeat);
        }
        if self.single.is_some() && e.context {
            return Err(FaultKind::LoopContext);
        }
        if e.context
            && e.restore_loops == Some(0)
            && (0..2).any(|n| {
                self.blocks & (1 << n) != 0 && self.pc == self.registers.read(loop_regs(n).1) as u32
            })
        {
            // Calls at repeat endpoints need additional return-time handling.
            return Err(FaultKind::LoopContext);
        }
        let restored = e.restore_loops.map(decode_loops).transpose()?;
        if e.block.is_some() && self.blocks != 0 && self.blocks != 1 {
            return Err(FaultKind::InvalidRepeat);
        }
        // All register/RAM effects of a pair are committed after both members
        // have been evaluated against the incoming state.
        e.commit(memory, bus, trace, self.pc, observe)?;
        self.conditional = if control && p.second.is_some() {
            None
        } else {
            introduced
        };
        if observe {
            trace.push(Event::Instruction {
                pc: self.pc,
                syntax: p.first.form.syntax(),
            });
            if let Some(i) = p.second {
                trace.push(Event::Instruction {
                    pc: self.pc
                        + if p.soft_dual {
                            0
                        } else {
                            u32::from(p.first.len)
                        },
                    syntax: i.form.syntax(),
                });
            }
            if let Some(i) = trailer {
                trace.push(Event::Instruction {
                    pc: self.pc + u32::from(p.len),
                    syntax: i.form.syntax(),
                });
            }
        }
        self.registers = e.regs;
        let mut next = e.next.unwrap_or(following);
        if self.single == Some(self.pc) {
            let count = self.registers.read(Reg::Rptc);
            if count != 0 {
                self.registers.write(Reg::Rptc, count - 1);
                next = self.pc;
            } else {
                self.single = None;
            }
        }
        // REAx holds the address of the final instruction (packet start).
        if let Some((blocks, local)) = restored {
            self.blocks = blocks;
            self.local_blocks = local;
        }
        for level in (0..2).rev().filter(|_| restored.is_none()) {
            if self.blocks & (1 << level) == 0 {
                continue;
            }
            let (rsa, rea, brc) = loop_regs(level);
            if self.pc == self.registers.read(rea) as u32 {
                let count = self.registers.read(brc);
                if count > 0 {
                    // Hardware decrements BRC1 without changing BRS1.
                    self.registers.values[brc as usize] = count - 1;
                    next = self.registers.read(rsa) as u32;
                    break;
                } else {
                    self.blocks &= !(1 << level);
                }
            } else if e.next.is_some()
                && (next < self.registers.read(rsa) as u32
                    || next > self.registers.read(rea) as u32)
            {
                self.blocks &= !(1 << level);
            }
        }
        if let Some(count) = e.repeat {
            self.registers.write(Reg::Rptc, u64::from(count));
            self.single = Some(following);
        }
        if let Some(end) = e.block {
            let level = if self.blocks == 0 {
                0
            } else if self.blocks == 1 {
                1
            } else {
                return Err(FaultKind::InvalidRepeat);
            };
            let (rsa, rea, brc) = loop_regs(level);
            self.registers.write(rsa, u64::from(following));
            self.registers.write(rea, u64::from(end));
            if level == 1 {
                self.registers.values[brc as usize] = self.registers.read(Reg::Brs1);
            }
            self.blocks |= 1 << level;
            if e.block_local {
                self.local_blocks |= 1 << level;
            } else {
                self.local_blocks &= !(1 << level);
            }
        }
        self.last_packet = observe.then_some((self.pc, packet_len as u8));
        self.pc = next;
        self.idle = e.idle;
        self.packets = self.packets.saturating_add(1);
        bus.tick(1);
        Ok(if self.idle {
            Step::Idle
        } else {
            Step::Executed
        })
    }
}
// SPRU371F 2.7.1: CFCT records active block levels and local/external kind.
// Single-repeat contexts and the reserved codes remain explicit faults.
fn encode_loops(blocks: u8, local: u8) -> Result<u8, FaultKind> {
    Ok(match (blocks, local & blocks) {
        (0, _) => 0,
        (1, 0) => 2,
        (1, 1) => 3,
        (3, 0) => 7,
        (3, 2) => 8,
        (3, 3) => 9,
        _ => return Err(FaultKind::LoopContext),
    })
}
fn decode_loops(context: u8) -> Result<(u8, u8), FaultKind> {
    Ok(match context {
        0 => (0, 0),
        2 => (1, 0),
        3 => (1, 1),
        7 => (3, 0),
        8 => (3, 2),
        9 => (3, 3),
        _ => return Err(FaultKind::LoopContext),
    })
}
fn validate_conditional(i: Instruction) -> Result<(), FaultKind> {
    if !matches!(i.control_flow(0), Flow::Next)
        || matches!(
            i.mnemonic().as_str(),
            "IDLE"
                | "XCC"
                | "XCCPART"
                | "RPT"
                | "RPTB"
                | "RPTBLOCAL"
                | "RPTCC"
                | "RPTADD"
                | "RPTSUB"
        )
    {
        Err(FaultKind::UnsupportedMode)
    } else {
        Ok(())
    }
}
fn loop_regs(level: usize) -> (Reg, Reg, Reg) {
    if level == 0 {
        (Reg::Rsa0, Reg::Rea0, Reg::Brc0)
    } else {
        (Reg::Rsa1, Reg::Rea1, Reg::Brc1)
    }
}
fn f(i: Instruction, name: &str) -> Option<u32> {
    i.field(name, 0).map(|v| v.value)
}
fn imm(i: Instruction) -> Option<i64> {
    i.fields()
        .find(|v| {
            matches!(v.name.as_bytes()[0], b'k' | b'K' | b'D' | b'P') && v.width > 4
                || v.name.starts_with('k')
        })
        .map(|v| {
            if v.name.starts_with('K') {
                signed(v.value as u64, v.width as u32)
            } else {
                i64::from(v.value)
            }
        })
}
fn signed(v: u64, bits: u32) -> i64 {
    ((v << (64 - bits)) as i64) >> (64 - bits)
}
fn source(i: Instruction) -> Option<Reg> {
    f(i, "XACS").map(|r| XA[r as usize]).or_else(|| {
        f(i, "FSSS")
            .map(|r| TA[r as usize])
            .or_else(|| f(i, "SS").map(|r| AC[r as usize]))
    })
}
fn dest(i: Instruction) -> Option<Reg> {
    f(i, "XACD").map(|r| XA[r as usize]).or_else(|| {
        f(i, "FDDD")
            .map(|r| TA[r as usize])
            .or_else(|| f(i, "DD").map(|r| AC[r as usize]))
    })
}
fn named(s: &str) -> Option<(Reg, u32)> {
    Some(match s.trim() {
        "DP" => (Reg::Xdp, 16),
        "DPH" => (Reg::Xdp, 7),
        "PDP" => (Reg::Pdp, 9),
        "SP" => (Reg::Xsp, 16),
        "SSP" => (Reg::Xssp, 16),
        "CDP" => (Reg::Xcdp, 16),
        "BK03" => (Reg::Bk03, 16),
        "BK47" => (Reg::Bk47, 16),
        "BKC" => (Reg::Bkc, 16),
        "BSA01" => (Reg::Bsa01, 16),
        "BSA23" => (Reg::Bsa23, 16),
        "BSA45" => (Reg::Bsa45, 16),
        "BSA67" => (Reg::Bsa67, 16),
        "BSAC" => (Reg::Bsac, 16),
        "CSR" => (Reg::Csr, 16),
        "BRC0" => (Reg::Brc0, 16),
        "BRC1" => (Reg::Brc1, 16),
        "RPTC" => (Reg::Rptc, 16),
        "TRN0" => (Reg::Trn0, 16),
        "TRN1" => (Reg::Trn1, 16),
        _ => return None,
    })
}
#[derive(Clone, Copy, PartialEq, Eq)]
enum Location {
    Ram(u32),
    Io(u16),
}
struct Effects {
    regs: Registers,
    touched: u64,
    writes: [Option<(Location, u16)>; 8],
    count: usize,
    next: Option<u32>,
    repeat: Option<u16>,
    block: Option<u32>,
    idle: bool,
    context: bool,
    loop_context: u8,
    restore_loops: Option<u8>,
    block_local: bool,
}
impl Effects {
    /// XCCPART annuls X/W effects, preserving AD and earlier RAM reads.
    /// Conditional I/O needs read-phase timing and is rejected explicitly.
    fn annul(&mut self, i: Instruction, partial: bool, mem: &impl Memory) -> Result<(), FaultKind> {
        validate_conditional(i)?;
        if partial {
            if i.address().is_some() {
                let words = if i.form.syntax().contains("dbl(") {
                    2
                } else {
                    1
                };
                let a = self.address(i, words)?;
                let Location::Ram(address) = a else {
                    return Err(FaultKind::UnsupportedMode);
                };
                if i.form.syntax() == "AMAR Smem, XAdst" {
                    self.set(XA[f(i, "XDDD").unwrap() as usize], u64::from(address));
                } else if i.mnemonic().as_str() != "AMAR" {
                    let s = i.form.syntax();
                    let reads = !s.starts_with("MOV")
                        || s.split(',').next().is_some_and(|s| s.contains("mem"));
                    if reads {
                        self.word(address, mem)?;
                        if words == 2 {
                            if address & 1 != 0 {
                                return Err(FaultKind::AddressMode);
                            }
                            self.word(address + 1, mem)?;
                        }
                    }
                }
            } else if matches!(i.mnemonic().as_str(), "AADD" | "ASUB" | "AMOV" | "AMAR")
                || matches!(i.mnemonic().as_str(), "PSH" | "POP" | "PSHBOTH" | "POPBOTH")
            {
                // These have additional AD-phase effects. Until factored out
                // explicitly, reject them rather than silently annulling AD.
                return Err(FaultKind::UnsupportedInstruction);
            } else if i.form.syntax().contains("mem") {
                return Err(FaultKind::UnsupportedInstruction);
            }
        }
        Ok(())
    }
    fn new(r: &Registers) -> Self {
        Self {
            regs: r.clone(),
            touched: 0,
            writes: [None; 8],
            count: 0,
            next: None,
            repeat: None,
            block: None,
            idle: false,
            context: false,
            loop_context: 0,
            restore_loops: None,
            block_local: false,
        }
    }
    fn set(&mut self, r: Reg, value: u64) {
        self.touched |= 1 << r as u8;
        if matches!(r, Reg::Xsp | Reg::Xssp) {
            self.touched |= (1 << Reg::Xsp as u8) | (1 << Reg::Xssp as u8);
        }
        if r == Reg::Brc1 {
            self.touched |= 1 << Reg::Brs1 as u8;
        }
        self.regs.write(r, value);
    }
    fn low(&mut self, r: Reg, v: u64) {
        self.set(r, (self.regs.read(r) & !0xffff) | (v & 0xffff));
    }
    fn value(&self, r: Reg) -> i64 {
        if (r as u8) < 4 {
            signed(self.regs.read(r), 40)
        } else {
            signed(self.regs.read(r) & 0xffff, 16)
        }
    }
    fn put(&mut self, r: Reg, value: i64) {
        if (r as u8) < 4 {
            self.set(r, value as u64);
        } else {
            self.low(r, value as u64);
        }
    }
    fn merge(&mut self, other: Self) -> Result<(), FaultKind> {
        if self.touched & other.touched != 0
            || (self.next.is_some() && other.next.is_some())
            || ((self.repeat.is_some() || self.block.is_some())
                && (other.repeat.is_some() || other.block.is_some()))
            || (self.context && other.context)
            || self.idle
            || other.idle
        {
            return Err(FaultKind::ParallelConflict);
        }
        for a in self.writes.iter().flatten() {
            if other.writes.iter().flatten().any(|b| a.0 == b.0) {
                return Err(FaultKind::ParallelConflict);
            }
        }
        for n in 0..COUNT {
            if other.touched & (1 << n) != 0 {
                self.regs.values[n] = other.regs.values[n];
            }
        }
        self.touched |= other.touched;
        self.context |= other.context;
        self.restore_loops = self.restore_loops.or(other.restore_loops);
        self.block_local |= other.block_local;
        self.repeat = self.repeat.or(other.repeat);
        self.block = self.block.or(other.block);
        for w in other.writes.into_iter().flatten() {
            self.queue(w.0, w.1)?;
        }
        if other.next.is_some() {
            self.next = other.next;
        }
        Ok(())
    }
    fn queue(&mut self, a: Location, v: u16) -> Result<(), FaultKind> {
        if self.count == self.writes.len() {
            return Err(FaultKind::UnsupportedInstruction);
        }
        self.writes[self.count] = Some((a, v));
        self.count += 1;
        Ok(())
    }
    fn commit<const N: usize>(
        &self,
        mem: &mut impl Memory,
        bus: &mut impl Bus,
        trace: &mut Trace<N>,
        pc: u32,
        observe: bool,
    ) -> Result<(), FaultKind> {
        for (a, v) in self.writes.iter().flatten().copied() {
            match a {
                Location::Ram(a) => {
                    mem.write_byte(a * 2, (v >> 8) as u8)
                        .map_err(FaultKind::Memory)?;
                    mem.write_byte(a * 2 + 1, v as u8)
                        .map_err(FaultKind::Memory)?;
                }
                Location::Io(port) => {
                    let r = bus.write(port, v);
                    if observe {
                        trace.push(Event::Io {
                            pc,
                            port,
                            write: true,
                            failed: r.is_err(),
                        });
                    }
                    r.map_err(|error| FaultKind::Io { port, error })?;
                }
            }
        }
        Ok(())
    }
    fn read<const N: usize>(
        &self,
        loc: Location,
        mem: &impl Memory,
        bus: &mut impl Bus,
        trace: &mut Trace<N>,
        pc: u32,
        observe: bool,
    ) -> Result<u16, FaultKind> {
        match loc {
            Location::Io(port) => {
                let r = bus.read(port);
                if observe {
                    trace.push(Event::Io {
                        pc,
                        port,
                        write: false,
                        failed: r.is_err(),
                    });
                }
                r.map_err(|error| FaultKind::Io { port, error })
            }
            Location::Ram(a) => self.word(a, mem),
        }
    }
    fn word(&self, a: u32, mem: &impl Memory) -> Result<u16, FaultKind> {
        if let Some((r, shift, _)) = Registers::mmr(a) {
            return Ok((self.regs.read(r) >> shift) as u16);
        }
        if a < 0x60 {
            return Err(FaultKind::AddressMode);
        }
        let h = mem
            .read_byte(a.checked_mul(2).ok_or(FaultKind::AddressMode)?)
            .map_err(FaultKind::Memory)?;
        let l = mem.read_byte(a * 2 + 1).map_err(FaultKind::Memory)?;
        Ok(u16::from_be_bytes([h, l]))
    }
    fn store(&mut self, loc: Location, v: u16, mem: &impl Memory) -> Result<(), FaultKind> {
        if let Location::Ram(a) = loc {
            if let Some((r, shift, mask)) = Registers::mmr(a) {
                if matches!(r, Reg::Ifr0 | Reg::Ifr1) {
                    self.set(r, self.regs.read(r) & !u64::from(v));
                } else {
                    self.set(
                        r,
                        (self.regs.read(r) & !(mask << shift)) | ((u64::from(v) & mask) << shift),
                    );
                }
                return Ok(());
            }
            if a < 0x60 {
                return Err(FaultKind::AddressMode);
            }
            mem.validate(a.checked_mul(2).ok_or(FaultKind::AddressMode)?, 2)
                .map_err(FaultKind::Memory)?;
        }
        self.queue(loc, v)
    }
    fn update(&mut self, r: Reg, delta: i32, circular: bool, port: bool) -> Result<u32, FaultKind> {
        let old = self.regs.read(r) as u32;
        let new = if circular {
            let n = (r as usize)
                .checked_sub(Reg::Xar0 as usize)
                .ok_or(FaultKind::AddressMode)?;
            let bk = if n < 4 { Reg::Bk03 } else { Reg::Bk47 };
            let bsa = [Reg::Bsa01, Reg::Bsa23, Reg::Bsa45, Reg::Bsa67][n / 2];
            let size = self.regs.read(bk) as i32;
            let offset = (old & 0xffff) as i32;
            if size == 0 || offset >= size || delta.unsigned_abs() > size as u32 {
                return Err(FaultKind::AddressMode);
            }
            let index = (offset + delta).rem_euclid(size) as u32;
            self.low(r, u64::from(index));
            return Ok((old & 0x7f0000) | ((self.regs.read(bsa) as u32 + index) & 0xffff));
        } else if !port {
            // v3.x data pointers propagate carry across all 23 bits.
            old.wrapping_add_signed(delta) & 0x7fffff
        } else {
            (old & 0x7f0000) | ((old as u16).wrapping_add(delta as u16) as u32)
        };
        self.set(r, u64::from(new));
        Ok(new)
    }
    fn address(&mut self, i: Instruction, words: i32) -> Result<Location, FaultKind> {
        let port = matches!(i.qualifier, Qualifier::ReadPort | Qualifier::WritePort);
        let mmap = i.qualifier == Qualifier::MemoryMapped;
        let a = match i.address().ok_or(FaultKind::AddressMode)? {
            Address::Dual { register, mode } => {
                self.dual_address(register as usize, u32::from(mode), words)?
            }
            Address::Port16(p) => return Ok(Location::Io(p)),
            Address::Absolute23(a) => a,
            Address::Absolute16(a) => (self.regs.read(Reg::Xdp) as u32 & 0x7f0000) | u32::from(a),
            Address::Direct { offset } => {
                if mmap {
                    u32::from(offset)
                } else if port {
                    ((self.regs.read(Reg::Pdp) as u32) << 7) | u32::from(offset)
                } else {
                    if self.regs.flag(Reg::St1, 5) {
                        return Err(FaultKind::UnsupportedMode);
                    }
                    let r = if self.regs.flag(Reg::St1, 14) {
                        Reg::Xsp
                    } else {
                        Reg::Xdp
                    };
                    let v = self.regs.read(r) as u32;
                    (v & 0x7f0000) | u32::from((v as u16).wrapping_add(u16::from(offset)))
                }
            }
            Address::Auxiliary {
                register,
                mode,
                displacement,
            } => {
                if self.regs.flag(Reg::St1, 5) {
                    return Err(FaultKind::UnsupportedMode);
                }
                let r = TA[8 + register as usize];
                let old = self.regs.read(r) as u32;
                let circular = i.qualifier != Qualifier::Linear
                    && (i.qualifier == Qualifier::Circular
                        || self.regs.flag(Reg::St2, u32::from(register)));
                let base = if circular {
                    let bsa =
                        [Reg::Bsa01, Reg::Bsa23, Reg::Bsa45, Reg::Bsa67][register as usize / 2];
                    (old & 0x7f0000) | ((self.regs.read(bsa) as u32 + (old & 0xffff)) & 0xffff)
                } else {
                    old
                };
                match mode {
                    1 => base,
                    3 => {
                        self.update(r, words, circular, port)?;
                        base
                    }
                    5 => {
                        self.update(r, -words, circular, port)?;
                        base
                    }
                    7 | 9 => {
                        let t = self.regs.read(Reg::T0) as u16 as i16 as i32;
                        self.update(r, if mode == 7 { t } else { -t }, circular, port)?;
                        base
                    }
                    0xb | 0xd => {
                        if circular {
                            return Err(FaultKind::AddressMode);
                        }
                        let d = if mode == 0xb {
                            self.regs.read(Reg::T0) as u16 as i16 as i32
                        } else {
                            i32::from(displacement.ok_or(FaultKind::AddressMode)?)
                        };
                        if !port {
                            base.wrapping_add_signed(d) & 0x7fffff
                        } else {
                            (base & 0x7f0000) | u32::from((base as u16).wrapping_add(d as u16))
                        }
                    }
                    0xf => self.update(
                        r,
                        i32::from(displacement.ok_or(FaultKind::AddressMode)?),
                        circular,
                        port,
                    )?,
                    m if m >= 0x13 && self.regs.flag(Reg::St2, 15) => {
                        if circular {
                            return Err(FaultKind::AddressMode);
                        }
                        if !port {
                            base.wrapping_add(u32::from((m - 0x11) / 2)) & 0x7fffff
                        } else {
                            (base & 0x7f0000)
                                | u32::from((base as u16).wrapping_add(u16::from((m - 0x11) / 2)))
                        }
                    }
                    0x13 | 0x15 => {
                        let t = self.regs.read(Reg::T1) as u16 as i16 as i32;
                        self.update(r, if mode == 0x13 { t } else { -t }, circular, port)?;
                        base
                    }
                    0x19 => self.update(r, words, circular, port)?,
                    0x1b => self.update(r, -words, circular, port)?,
                    _ => return Err(FaultKind::AddressMode),
                }
            }
            Address::Coefficient { .. } => return Err(FaultKind::AddressMode),
        };
        Ok(if port {
            Location::Io(a as u16)
        } else {
            Location::Ram(a)
        })
    }
    fn shift_input(&self, r: Reg) -> i64 {
        if self.regs.flag(Reg::St1, 10) {
            signed(self.regs.read(r), 40)
        } else if self.regs.flag(Reg::St1, 8) {
            signed(self.regs.read(r), 32)
        } else {
            (self.regs.read(r) & 0xffff_ffff) as i64
        }
    }
    fn dual_address(&mut self, n: usize, mode: u32, words: i32) -> Result<u32, FaultKind> {
        if self.regs.flag(Reg::St1, 5) {
            return Err(FaultKind::UnsupportedMode);
        }
        let r = TA[n + 8];
        let old = self.regs.read(r) as u32;
        let circular = self.regs.flag(Reg::St2, n as u32);
        let base = if circular {
            let bsa = [Reg::Bsa01, Reg::Bsa23, Reg::Bsa45, Reg::Bsa67][n / 2];
            (old & 0x7f0000) | ((self.regs.read(bsa) as u32 + (old & 0xffff)) & 0xffff)
        } else {
            old
        };
        let t0 = self.regs.read(Reg::T0) as u16 as i16 as i32;
        let t1 = self.regs.read(Reg::T1) as u16 as i16 as i32;
        let delta = match mode {
            0 => 0,
            1 => words,
            2 => -words,
            3 => t0,
            4 => t1,
            5 => -t0,
            6 => -t1,
            7 => {
                if circular {
                    return Err(FaultKind::AddressMode);
                }
                return Ok(base.wrapping_add_signed(t0) & 0x7fffff);
            }
            _ => return Err(FaultKind::AddressMode),
        };
        if delta != 0 {
            self.update(r, delta, circular, false)?;
        }
        Ok(base)
    }
    fn condition(&mut self, code: u32) -> Result<bool, FaultKind> {
        if code < 0x60 {
            let r = TA[(code & 15) as usize];
            let v = if (r as u8) < 4 {
                signed(
                    self.regs.read(r),
                    if self.regs.flag(Reg::St1, 10) || self.regs.flag(Reg::St1, 5) {
                        40
                    } else {
                        32
                    },
                )
            } else {
                signed(self.regs.read(r), 16)
            };
            return Ok(match code >> 4 {
                0 => v == 0,
                1 => v != 0,
                2 => v < 0,
                3 => v <= 0,
                4 => v > 0,
                5 => v >= 0,
                _ => false,
            });
        }
        let a = self.regs.flag(Reg::St0, 13);
        let b = self.regs.flag(Reg::St0, 12);
        let c = self.regs.flag(Reg::St0, 11);
        if matches!(code, 0x60..=0x63 | 0x70..=0x73) {
            let bit = [10, 9, 15, 14][(code & 3) as usize];
            let value = self.regs.flag(Reg::St0, bit);
            self.set(Reg::St0, self.regs.read(Reg::St0) & !(1 << bit));
            return Ok(if code & 0x10 == 0 { value } else { !value });
        }
        Ok(match code {
            0x64 => a,
            0x65 => b,
            0x66 => c,
            0x68 => a && b,
            0x69 => a && !b,
            0x6a => !a && b,
            0x6b => !a && !b,
            0x74 => !a,
            0x75 => !b,
            0x76 => !c,
            0x78 => a || b,
            0x79 => a || !b,
            0x7a => !a || b,
            0x7b => !a || !b,
            0x7c | 0x7f => a ^ b,
            0x7d | 0x7e => !(a ^ b),
            _ => return Err(FaultKind::UnsupportedMode),
        })
    }
    fn push(&mut self, r: Reg, v: u16, mem: &impl Memory) -> Result<(), FaultKind> {
        let a =
            (self.regs.read(r) & 0x7f0000) | u64::from((self.regs.read(r) as u16).wrapping_sub(1));
        self.set(r, a);
        self.store(Location::Ram(a as u32), v, mem)
    }
    fn pop(&mut self, r: Reg, mem: &impl Memory) -> Result<u16, FaultKind> {
        let a = self.regs.read(r);
        let v = self.word(a as u32, mem)?;
        self.set(r, (a & 0x7f0000) | u64::from((a as u16).wrapping_add(1)));
        Ok(v)
    }
    fn call(&mut self, pc: u32, mode: StackMode, mem: &impl Memory) -> Result<(), FaultKind> {
        if mode == StackMode::UnifiedSlow {
            return Err(FaultKind::UnsupportedMode);
        }
        self.context = true;
        let saved = if mode == StackMode::DualFast {
            self.regs.read(Reg::Reta) as u32
        } else {
            pc
        };
        let cfct = if mode == StackMode::DualFast {
            self.regs.read(Reg::Cfct) as u16
        } else {
            u16::from(self.loop_context)
        };
        self.push(Reg::Xssp, (cfct << 8) | ((saved >> 16) as u16 & 255), mem)?;
        self.push(Reg::Xsp, saved as u16, mem)?;
        if mode == StackMode::DualFast {
            self.set(Reg::Reta, u64::from(pc));
            self.set(Reg::Cfct, u64::from(self.loop_context));
        }
        self.restore_loops = Some(0);
        Ok(())
    }
    fn ret(&mut self, mode: StackMode, mem: &impl Memory) -> Result<(), FaultKind> {
        if mode == StackMode::UnifiedSlow {
            return Err(FaultKind::UnsupportedMode);
        }
        self.context = true;
        let previous = self.regs.read(Reg::Reta) as u32;
        let lo = self.pop(Reg::Xsp, mem)?;
        let hi = self.pop(Reg::Xssp, mem)?;
        let target = (u32::from(hi & 255) << 16) | u32::from(lo);
        if mode == StackMode::DualFast {
            self.restore_loops = Some(self.regs.read(Reg::Cfct) as u8);
            self.next = Some(previous);
            self.set(Reg::Reta, u64::from(target));
            self.set(Reg::Cfct, u64::from(hi >> 8));
        } else {
            self.restore_loops = Some((hi >> 8) as u8);
            self.next = Some(target);
        }
        Ok(())
    }
    fn interrupt(&mut self, pc: u32, mode: StackMode, mem: &impl Memory) -> Result<(), FaultKind> {
        self.push(Reg::Xssp, self.regs.read(Reg::St0) as u16, mem)?;
        self.push(Reg::Xsp, self.regs.read(Reg::St2) as u16, mem)?;
        self.push(Reg::Xssp, 0, mem)?; // DBSTAT: emulation is not modelled.
        self.push(Reg::Xsp, self.regs.read(Reg::St1) as u16, mem)?;
        self.call(pc, mode, mem)
    }
    fn extend(&self, v: u16) -> i64 {
        if self.regs.flag(Reg::St1, 8) {
            i64::from(v as i16)
        } else {
            i64::from(v)
        }
    }
    fn arithmetic(&mut self, name: &str, r: Reg, left: i64, right: i64) -> Result<(), FaultKind> {
        let bits = if (r as u8) < 4 {
            if self.regs.flag(Reg::St1, 10) { 40 } else { 32 }
        } else {
            16
        };
        if self.regs.flag(Reg::St1, 7) || self.regs.flag(Reg::St1, 5) {
            return Err(FaultKind::UnsupportedMode);
        }
        if (r as u8) >= 4 && self.regs.flag(Reg::St3, 5) {
            return Err(FaultKind::UnsupportedMode);
        }
        let mask = (1u64 << bits) - 1;
        let (result, carry) = match name {
            "ADD" | "AADD" => (
                left.wrapping_add(right),
                ((left as u64 & mask) as u128 + (right as u64 & mask) as u128) > mask as u128,
            ),
            "SUB" | "ASUB" => (
                left.wrapping_sub(right),
                (left as u64 & mask) >= (right as u64 & mask),
            ),
            "AND" => (left & right, false),
            "OR" => (left | right, false),
            "XOR" => (left ^ right, false),
            _ => return Err(FaultKind::UnsupportedInstruction),
        };
        let mut result = result;
        if matches!(name, "ADD" | "SUB") && (r as u8) < 4 {
            let min = -(1i64 << (bits - 1));
            let max = (1i64 << (bits - 1)) - 1;
            let a = signed(left as u64, bits);
            let b = signed(right as u64, bits);
            let mathematical = if name == "ADD" { a + b } else { a - b };
            let overflow = mathematical < min || mathematical > max;
            let bit = [10, 9, 15, 14][r as usize];
            let mut flags = self.regs.read(Reg::St0);
            // ACOV is sticky until software clears it.
            if overflow {
                flags |= 1 << bit;
            }
            flags = (flags & !(1 << 11)) | ((carry as u64) << 11);
            self.set(Reg::St0, flags);
            if overflow && self.regs.flag(Reg::St1, 9) {
                result = mathematical.clamp(min, max);
            }
        }
        // D-unit keeps the guard result even in M40=0; only overflow/carry
        // detection uses the selected computation width.
        self.put(r, result);
        Ok(())
    }
    #[allow(clippy::too_many_arguments)]
    fn execute<const N: usize>(
        &mut self,
        i: Instruction,
        pc: u32,
        next: u32,
        mode: StackMode,
        mem: &impl Memory,
        bus: &mut impl Bus,
        trace: &mut Trace<N>,
        observe: bool,
    ) -> Result<(), FaultKind> {
        let s = i.form.syntax();
        let mnemonic = i.mnemonic();
        let name = mnemonic.as_str();
        if matches!(s, "NOP" | "NOP_16") {
            return Ok(());
        }
        if s == "SIM_TRIG" {
            return Err(FaultKind::SimulationTrigger);
        }
        if matches!(name, "BFXTR" | "BFXPA") {
            let mask = imm(i).unwrap() as u16;
            let value = self.regs.read(source(i).unwrap());
            let mut result = 0;
            let mut packed = 0;
            for bit in 0..16 {
                if mask & (1 << bit) != 0 {
                    let (from, to) = if name == "BFXTR" {
                        (bit, packed)
                    } else {
                        (packed, bit)
                    };
                    result |= ((value >> from) & 1) << to;
                    packed += 1;
                }
            }
            self.set(dest(i).unwrap(), result);
            return Ok(());
        }
        if matches!(
            s,
            "MPYM[R] [T3 = ]Smem, [ACx,] ACy"
                | "MAC[R] ACy, Tx, ACx, ACy"
                | "MPYM[R][U] [T3 = ]Smem, Tx, ACx"
                | "MPYK[R] K16, [ACx,] ACy"
                | "MPYK[R] K8, [ACx,] ACy"
                | "MACK[R] Tx, K8, [ACx,] ACy"
        ) {
            let d = dest(i).unwrap();
            let a;
            let b;
            let add;
            if s == "MACK[R] Tx, K8, [ACx,] ACy" {
                a = self.value(TA[4 + f(i, "ss").unwrap() as usize]);
                b = imm(i).unwrap();
                add = self.value(source(i).unwrap());
            } else if s.starts_with("MPYK") {
                // SPRU374G 5-327/328: signed ACx(32:16) times signed K8/K16.
                a = signed(self.regs.read(source(i).unwrap()) >> 16, 17);
                b = imm(i).unwrap();
                add = 0;
            } else if s.starts_with("MPYM") {
                let loc = self.address(i, 1)?;
                let v = self.read(loc, mem, bus, trace, pc, observe)?;
                a = i64::from(v as i16);
                b = if s.contains(", Tx,") {
                    self.value(TA[4 + f(i, "ss").unwrap() as usize])
                } else {
                    signed(self.regs.read(source(i).unwrap()) >> 16, 17)
                };
                add = 0;
                if f(i, "U") == Some(1) {
                    self.set(Reg::T3, u64::from(v));
                }
            } else {
                a = signed(self.regs.read(d) >> 16, 17);
                b = self.value(TA[4 + f(i, "ss").unwrap() as usize]);
                add = self.value(source(i).unwrap());
            }
            let mut product = a * b * if self.regs.flag(Reg::St1, 6) { 2 } else { 1 };
            if self.regs.flag(Reg::St3, 1)
                && self.regs.flag(Reg::St1, 9)
                && self.regs.flag(Reg::St1, 6)
                && a == -32768
                && b == -32768
            {
                product = 0x7fff_ffff;
            }
            if f(i, "u") == Some(1) {
                product = i64::from(product as u32);
            }
            let mut result = add + product;
            if f(i, "%") == Some(1) {
                let increment = !self.regs.flag(Reg::St2, 10)
                    || result & 0xffff != 0x8000
                    || result & 0x10000 != 0;
                if increment {
                    result += 0x8000;
                }
                result &= !0xffff;
            }
            let bits = if self.regs.flag(Reg::St1, 10) { 40 } else { 32 };
            let min = -(1i64 << (bits - 1));
            let max = (1i64 << (bits - 1)) - 1;
            let overflow = result < min || result > max;
            if overflow {
                self.set(
                    Reg::St0,
                    self.regs.read(Reg::St0) | (1 << [10, 9, 15, 14][d as usize]),
                );
            }
            self.put(
                d,
                if overflow && self.regs.flag(Reg::St1, 9) {
                    result.clamp(min, max)
                } else {
                    result
                },
            );
            return Ok(());
        }
        if s == "IDLE" {
            self.idle = bus.idle();
            return Ok(());
        }
        if s.starts_with("BCLR k4, ST") || s.starts_with("BSET k4, ST") {
            let r = ST[s.as_bytes()[s.len() - 4].wrapping_sub(b'0') as usize];
            let bit = imm(i).ok_or(FaultKind::UnsupportedInstruction)? as u32;
            let old = self.regs.read(r);
            self.set(
                r,
                if name == "BCLR" {
                    old & !(1 << bit)
                } else {
                    old | (1 << bit)
                },
            );
            return Ok(());
        }
        if matches!(s, "RPT k8" | "RPT k16" | "RPT CSR") {
            self.repeat = Some(if s == "RPT CSR" {
                self.regs.read(Reg::Csr) as u16
            } else {
                imm(i).unwrap() as u16
            });
            return Ok(());
        }
        if matches!(s, "RPTB pmad" | "RPTBLOCAL pmad") {
            if self.regs.flag(Reg::St1, 5) {
                return Err(FaultKind::UnsupportedMode);
            }
            let offset = i
                .fields()
                .find(|v| v.name.starts_with('l'))
                .ok_or(FaultKind::UnsupportedInstruction)?
                .value;
            self.block = Some(next.wrapping_add(offset) & 0xffffff);
            self.block_local = name == "RPTBLOCAL";
            return Ok(());
        }
        if matches!(s, "RET" | "RETCC cond" | "RETI") {
            if s == "RETCC cond"
                && !self.condition(f(i, "CCCCCCC").ok_or(FaultKind::UnsupportedInstruction)?)?
            {
                return Ok(());
            }
            self.ret(mode, mem)?;
            if s == "RETI" {
                let st1 = self.pop(Reg::Xsp, mem)?;
                self.pop(Reg::Xssp, mem)?;
                let st2 = self.pop(Reg::Xsp, mem)?;
                let st0 = self.pop(Reg::Xssp, mem)?;
                self.set(Reg::St1, u64::from(st1));
                self.set(Reg::St2, u64::from(st2));
                self.set(Reg::St0, u64::from(st0));
            }
            return Ok(());
        }
        if matches!(
            s,
            "B L7"
                | "B L16"
                | "B P24"
                | "B ACx"
                | "CALL L16"
                | "CALL P24"
                | "CALL ACx"
                | "BCC l4, cond"
                | "BCC L8, cond"
                | "BCC L16, cond"
                | "BCC P24, cond"
                | "CALLCC L16, cond"
                | "CALLCC P24, cond"
        ) {
            let Flow::Branch {
                target,
                conditional,
                call,
            } = i.control_flow(next - u32::from(i.len))
            else {
                return Err(FaultKind::UnsupportedInstruction);
            };
            if conditional
                && !self.condition(f(i, "CCCCCCC").ok_or(FaultKind::UnsupportedInstruction)?)?
            {
                return Ok(());
            }
            self.next = Some(target.unwrap_or_else(|| {
                self.regs.read(AC[f(i, "SS").unwrap_or(0) as usize]) as u32 & 0xffffff
            }));
            if call {
                self.call(next, mode, mem)?;
            }
            return Ok(());
        }
        if s == "AMAR Smem" || s == "AMAR Smem, XAdst" {
            let Location::Ram(a) = self.address(i, 1)? else {
                return Err(FaultKind::AddressMode);
            };
            if s.ends_with("XAdst") {
                self.set(XA[f(i, "XDDD").unwrap() as usize], u64::from(a));
            }
            return Ok(());
        }
        if s == "MOV xsrc, xdst" {
            self.set(
                XA[f(i, "XDDD").unwrap() as usize],
                self.regs.read(XA[f(i, "XSSS").unwrap() as usize]),
            );
            return Ok(());
        }
        if s == "MOV HI(ACx), TAx" {
            self.low(dest(i).unwrap(), self.regs.read(source(i).unwrap()) >> 16);
            return Ok(());
        }
        if s == "MOV TAx, HI(ACx)" {
            // SPRU374G 5-275: extend the 16-bit source according to SXMD,
            // shift into the high word, clear the low word; M40/SATD apply.
            let d = dest(i).unwrap();
            let value = self.extend(self.regs.read(source(i).unwrap()) as u16) << 16;
            let bits = if self.regs.flag(Reg::St1, 10) { 40 } else { 32 };
            let min = -(1i64 << (bits - 1));
            let max = (1i64 << (bits - 1)) - 1;
            let overflow = value < min || value > max;
            if overflow {
                self.set(
                    Reg::St0,
                    self.regs.read(Reg::St0) | (1 << [10, 9, 15, 14][d as usize]),
                );
            }
            self.put(
                d,
                if overflow && self.regs.flag(Reg::St1, 9) {
                    value.clamp(min, max)
                } else {
                    value
                },
            );
            return Ok(());
        }
        if name == "MOV" && !s.contains("mem") {
            if let Some((_, dst)) = s.split_once(',')
                && let Some((r, width)) = named(dst) {
                let v = imm(i)
                    .or_else(|| source(i).map(|r| self.value(r)))
                    .ok_or(FaultKind::UnsupportedInstruction)?
                    as u64;
                if width == 7 {
                    self.set(r, (self.regs.read(r) & 0xffff) | ((v & 127) << 16));
                } else if matches!(r, Reg::Xdp | Reg::Xsp | Reg::Xssp | Reg::Xcdp) {
                    self.low(r, v);
                } else {
                    self.set(r, v);
                }
                return Ok(());
            }
            if matches!(
                s,
                "MOV src, dst" | "MOV k4, dst" | "MOV -k4, dst" | "MOV K16, dst"
            ) {
                let d = dest(i).unwrap();
                let v = if s == "MOV src, dst" {
                    let r = source(i).unwrap();
                    if (r as u8) < 4 {
                        self.value(r)
                    } else {
                        self.extend(self.regs.read(r) as u16)
                    }
                } else {
                    let v = imm(i).unwrap();
                    if s.starts_with("MOV -") { -v } else { v }
                };
                self.put(d, v);
                return Ok(());
            }
            if let Some((src, _)) = s.strip_prefix("MOV ").and_then(|s| s.split_once(','))
                && let Some((r, _)) = named(src) {
                self.put(
                    dest(i).ok_or(FaultKind::UnsupportedInstruction)?,
                    self.regs.read(r) as u16 as i64,
                );
                return Ok(());
            }
        }
        if matches!(s, "CMP Smem == K16, TC1" | "CMP Smem == K16, TC2") {
            let loc = self.address(i, 1)?;
            let value = self.read(loc, mem, bus, trace, pc, observe)?;
            let result = value == imm(i).unwrap() as u16;
            let bit = if s.ends_with("TC2") { 12 } else { 13 };
            self.set(
                Reg::St0,
                (self.regs.read(Reg::St0) & !(1 << bit)) | ((result as u64) << bit),
            );
            return Ok(());
        }
        if s == "CMP[U] src RELOP dst, TCx" {
            let a = source(i).unwrap();
            let b = dest(i).unwrap();
            let bits = if (a as u8) < 4 && (b as u8) < 4 {
                if self.regs.flag(Reg::St1, 10) || self.regs.flag(Reg::St1, 5) {
                    40
                } else {
                    32
                }
            } else {
                16
            };
            let value = |r| {
                if f(i, "u") == Some(1) {
                    (self.regs.read(r) & ((1u64 << bits) - 1)) as i64
                } else {
                    signed(self.regs.read(r), bits)
                }
            };
            let a = value(a);
            let b = value(b);
            let result = match f(i, "cc").unwrap() {
                0 => a == b,
                1 => a < b,
                2 => a >= b,
                3 => a != b,
                _ => unreachable!(),
            };
            let bit = if f(i, "t") == Some(1) { 12 } else { 13 };
            self.set(
                Reg::St0,
                (self.regs.read(Reg::St0) & !(1 << bit)) | ((result as u64) << bit),
            );
            return Ok(());
        }
        if s == "NOT [src,] dst" {
            let r = source(i).unwrap();
            let v = if (r as u8) < 4 {
                self.value(r)
            } else {
                self.extend(self.regs.read(r) as u16)
            };
            self.put(dest(i).unwrap(), !v);
            return Ok(());
        }
        if s == "AMOV TAx, TAy" || s == "AMOV P8, TAx" {
            self.put(
                dest(i).unwrap(),
                imm(i).unwrap_or_else(|| self.value(source(i).unwrap())),
            );
            return Ok(());
        }
        if s.ends_with("XACsrc, XACdst") {
            let d = dest(i).unwrap();
            let r = source(i).unwrap();
            // SWPU067E 5-7, 5-74, 5-89: full unsigned 23-bit MAR.
            let left = self.regs.read(d);
            let right = self.regs.read(r);
            if (Reg::Xar0 as u8..=Reg::Xar7 as u8).contains(&(d as u8))
                && self.regs.flag(Reg::St2, d as u32 - Reg::Xar0 as u32)
            {
                return Err(FaultKind::UnsupportedMode);
            }
            self.set(
                d,
                match name {
                    "AADD" => left.wrapping_add(right),
                    "ASUB" => left.wrapping_sub(right),
                    "AMOV" => right,
                    _ => return Err(FaultKind::UnsupportedInstruction),
                } & 0x7fffff,
            );
            return Ok(());
        }
        if matches!(s, "SFTL dst, #1" | "SFTL dst, #-1") {
            let d = dest(i).unwrap();
            let bits = if (d as u8) < 4 {
                if self.regs.flag(Reg::St1, 10) { 40 } else { 32 }
            } else {
                16
            };
            let mask = (1u64 << bits) - 1;
            let input = self.regs.read(d) & mask;
            let left = s.ends_with(" #1");
            let carry = if left { input >> (bits - 1) } else { input & 1 };
            self.set(
                Reg::St0,
                (self.regs.read(Reg::St0) & !(1 << 11)) | (carry << 11),
            );
            self.put(
                d,
                (if left {
                    (input << 1) & mask
                } else {
                    input >> 1
                }) as i64,
            );
            return Ok(());
        }
        if matches!(
            s,
            "AND ACx << #SHIFTW[, ACy]"
                | "OR ACx << #SHIFTW[, ACy]"
                | "XOR ACx << #SHIFTW[, ACy]"
                | "ADD ACx << #SHIFTW, ACy"
                | "SUB ACx << #SHIFTW, ACy"
                | "SFTS ACx, #SHIFTW[, ACy]"
                | "SFTL ACx, #SHIFTW[, ACy]"
                | "SFTS dst, #1"
                | "SFTS dst, #-1"
        ) {
            let d = dest(i).unwrap();
            let compact = s.starts_with("SFTS dst,");
            // SPRU374G 5-432..436: the accumulator forms use the same
            // D-unit shift rules. TA destinations use a separate A-unit
            // saturation path, which remains explicitly unsupported here.
            if compact && (d as u8) >= 4 {
                return Err(FaultKind::UnsupportedInstruction);
            }
            let r = if compact { d } else { source(i).unwrap() };
            let v = self.shift_input(r);
            let shift = if compact {
                if s.ends_with("#-1") { -1 } else { 1 }
            } else {
                signed(u64::from(f(i, "SHIFTW").unwrap()), 6) as i32
            };
            let shifted = if shift >= 0 {
                v.wrapping_shl(shift as u32)
            } else if name == "SFTL" || (name == "SFTS" && !self.regs.flag(Reg::St1, 8)) {
                (v as u64 & 0xff_ffff_ffff).wrapping_shr((-shift) as u32) as i64
            } else {
                v.wrapping_shr((-shift) as u32)
            };
            if name.starts_with("SFT") {
                let bits = if self.regs.flag(Reg::St1, 10) { 40 } else { 32 };
                let result = if name == "SFTL" {
                    let input = self.regs.read(r) & ((1u64 << bits) - 1);
                    let carry = if shift > 0 {
                        (input >> (bits as i32 - shift)) & 1
                    } else if shift < 0 {
                        (input >> (-shift - 1)) & 1
                    } else {
                        0
                    };
                    self.set(
                        Reg::St0,
                        (self.regs.read(Reg::St0) & !(1 << 11)) | (carry << 11),
                    );
                    ((if shift >= 0 {
                        input << shift
                    } else {
                        input >> -shift
                    }) & ((1u64 << bits) - 1)) as i64
                } else {
                    if self.regs.flag(Reg::St1, 5) {
                        return Err(FaultKind::UnsupportedMode);
                    }
                    let min = -(1i64 << (bits - 1));
                    let max = (1i64 << (bits - 1)) - 1;
                    let overflow = shift > 0
                        && (i128::from(v) << shift) != i128::from(signed(shifted as u64, bits));
                    if overflow {
                        self.set(
                            Reg::St0,
                            self.regs.read(Reg::St0) | (1 << [10, 9, 15, 14][d as usize]),
                        );
                    }
                    if overflow && self.regs.flag(Reg::St1, 9) {
                        if v < 0 { min } else { max }
                    } else {
                        shifted
                    }
                };
                self.put(d, result);
                return Ok(());
            }
            self.arithmetic(name, d, self.value(d), shifted)?;
            return Ok(());
        }
        if s == "MOV Xmem, Ymem" {
            let x = f(i, "XXX").unwrap() as usize;
            let y = f(i, "YYY").unwrap() as usize;
            if x == y {
                return Err(FaultKind::ParallelConflict);
            }
            let xm = i.field("MMM", 0).unwrap().value;
            let ym = i.field("MMM", 1).unwrap().value;
            let xa = self.dual_address(x, xm, 1)?;
            let ya = self.dual_address(y, ym, 1)?;
            let v = self.word(xa, mem)?;
            self.store(Location::Ram(ya), v, mem)?;
            return Ok(());
        }
        if matches!(
            s,
            "MOV [uns(]low_byte(Smem)[)], dst" | "MOV [uns(]high_byte(Smem)[)], dst"
        ) {
            let loc = self.address(i, 1)?;
            let v = self.read(loc, mem, bus, trace, pc, observe)?;
            let v = if s.contains("high_byte") {
                (v >> 8) as u8
            } else {
                v as u8
            };
            let result = if f(i, "u") == Some(1) || !self.regs.flag(Reg::St1, 8) {
                i64::from(v)
            } else {
                i64::from(v as i8)
            };
            self.put(dest(i).unwrap(), result);
            return Ok(());
        }
        if matches!(
            s,
            "MOV [uns(]Smem[)] << #SHIFTW, ACx" | "MOV K16 << #16, ACx" | "MOV K16 << #SHFT, ACx"
        ) {
            let v = if s.contains("Smem") {
                let loc = self.address(i, 1)?;
                let v = self.read(loc, mem, bus, trace, pc, observe)?;
                if f(i, "u") == Some(1) {
                    i64::from(v)
                } else {
                    self.extend(v)
                }
            } else {
                imm(i).unwrap()
            };
            let shift = if s.contains("SHIFTW") {
                signed(u64::from(f(i, "SHIFTW").unwrap()), 6) as i32
            } else {
                f(i, "SHFT").unwrap_or(16) as i32
            };
            let v = if shift >= 0 {
                v.wrapping_shl(shift as u32)
            } else {
                v.wrapping_shr((-shift) as u32)
            };
            self.put(dest(i).unwrap(), v);
            return Ok(());
        }
        if s == "AMOV D16, TAx" {
            self.put(dest(i).unwrap(), imm(i).unwrap());
            return Ok(());
        }
        if s == "AADD K8,SP" {
            if mode == StackMode::UnifiedSlow {
                return Err(FaultKind::UnsupportedMode);
            }
            self.low(
                Reg::Xsp,
                self.regs
                    .read(Reg::Xsp)
                    .wrapping_add_signed(imm(i).unwrap()),
            );
            return Ok(());
        }
        if matches!(s, "PSH Smem" | "POP Smem") {
            if mode == StackMode::UnifiedSlow {
                return Err(FaultKind::UnsupportedMode);
            }
            let loc = self.address(i, 1)?;
            if name == "PSH" {
                let value = self.read(loc, mem, bus, trace, pc, observe)?;
                self.push(Reg::Xsp, value, mem)?;
            } else {
                let value = self.pop(Reg::Xsp, mem)?;
                self.store(loc, value, mem)?;
            }
            return Ok(());
        }
        if matches!(s, "PSHBOTH xsrc" | "POPBOTH xdst") {
            if mode == StackMode::UnifiedSlow {
                return Err(FaultKind::UnsupportedMode);
            }
            if name == "PSHBOTH" {
                let value = self.regs.read(XA[f(i, "XSSS").unwrap() as usize]);
                self.push(Reg::Xsp, value as u16, mem)?;
                self.push(Reg::Xssp, (value >> 16) as u16, mem)?;
            } else {
                let low = self.pop(Reg::Xsp, mem)?;
                let high = self.pop(Reg::Xssp, mem)?;
                let d = XA[f(i, "XDDD").unwrap() as usize];
                let value = (u64::from(high) << 16) | u64::from(low);
                self.set(
                    d,
                    if (d as u8) < 4 {
                        signed(value, 32) as u64
                    } else {
                        value
                    },
                );
            }
            return Ok(());
        }
        if matches!(s, "PSH src" | "POP dst" | "PSH dbl(ACx)" | "POP dbl(ACx)") {
            if mode == StackMode::UnifiedSlow {
                return Err(FaultKind::UnsupportedMode);
            }
            match s {
                "PSH src" => self.push(Reg::Xsp, self.regs.read(source(i).unwrap()) as u16, mem)?,
                "POP dst" => {
                    let v = self.pop(Reg::Xsp, mem)?;
                    self.put(dest(i).unwrap(), self.extend(v));
                }
                "PSH dbl(ACx)" => {
                    let v = self.regs.read(source(i).unwrap());
                    self.push(Reg::Xsp, (v >> 16) as u16, mem)?;
                    self.push(Reg::Xsp, v as u16, mem)?;
                }
                "POP dbl(ACx)" => {
                    let lo = self.pop(Reg::Xsp, mem)?;
                    let hi = self.pop(Reg::Xsp, mem)?;
                    self.put(
                        dest(i).unwrap(),
                        signed((u64::from(hi) << 16) | u64::from(lo), 32),
                    );
                }
                _ => unreachable!(),
            }
            return Ok(());
        }
        if matches!(
            s,
            "AND k16, Smem"
                | "OR k16, Smem"
                | "XOR k16, Smem"
                | "ADD K16, Smem"
                | "MOV K8, Smem"
                | "MOV K16, Smem"
        ) {
            let loc = self.address(i, 1)?;
            let k = imm(i).unwrap() as u16;
            let v = if name == "MOV" {
                k
            } else {
                let v = self.read(loc, mem, bus, trace, pc, observe)?;
                match name {
                    "AND" => v & k,
                    "OR" => v | k,
                    "XOR" => v ^ k,
                    "ADD" => v.wrapping_add(k),
                    _ => unreachable!(),
                }
            };
            self.store(loc, v, mem)?;
            return Ok(());
        }
        if matches!(
            s,
            "MOV Smem, dst"
                | "MOV src, Smem"
                | "MOV [uns(]Smem[)], ACx"
                | "MOV Smem << #16, ACx"
                | "MOV HI(ACx), Smem"
        ) {
            let loc = self.address(i, 1)?;
            if s == "MOV src, Smem" || s == "MOV HI(ACx), Smem" {
                let r = source(i).unwrap();
                let v = self.regs.read(r);
                self.store(
                    loc,
                    if s.contains("HI(") {
                        (v >> 16) as u16
                    } else {
                        v as u16
                    },
                    mem,
                )?;
            } else {
                let v = self.read(loc, mem, bus, trace, pc, observe)?;
                let v = if s.contains("#16") {
                    i64::from(v as i16) << 16
                } else if f(i, "u") == Some(1) {
                    i64::from(v)
                } else {
                    self.extend(v)
                };
                self.put(dest(i).unwrap(), v);
            }
            return Ok(());
        }
        if name == "MOV" && (s.starts_with("MOV Smem, ") || s.ends_with(", Smem"))
            && let Some((l, r)) = s.strip_prefix("MOV ").and_then(|s| s.split_once(',')) {
            if l == "Smem" {
                if let Some((reg, width)) = named(r) {
                    let loc = self.address(i, 1)?;
                    let v = u64::from(self.read(loc, mem, bus, trace, pc, observe)?);
                    if width == 7 {
                        self.set(reg, (self.regs.read(reg) & 0xffff) | ((v & 127) << 16));
                    } else if matches!(reg, Reg::Xdp | Reg::Xsp | Reg::Xssp | Reg::Xcdp) {
                        self.low(reg, v);
                    } else {
                        self.set(reg, v);
                    }
                    return Ok(());
                }
            } else if let Some((reg, _)) = named(l) {
                let loc = self.address(i, 1)?;
                self.store(loc, self.regs.read(reg) as u16, mem)?;
                return Ok(());
            }
        }
        if matches!(
            s,
            "ADD dbl(Lmem), [ACx,] ACy" | "SUB dbl(Lmem), [ACx,] ACy" | "SUB ACx, dbl(Lmem), ACy"
        ) {
            let Location::Ram(a) = self.address(i, 2)? else {
                return Err(FaultKind::UnsupportedMode);
            };
            if a & 1 != 0 {
                return Err(FaultKind::AddressMode);
            }
            let word = (u64::from(self.word(a, mem)?) << 16) | u64::from(self.word(a + 1, mem)?);
            let memory = if self.regs.flag(Reg::St1, 8) {
                signed(word, 32)
            } else {
                word as i64
            };
            let register = self.value(source(i).unwrap());
            let (left, right) = if s == "SUB ACx, dbl(Lmem), ACy" {
                (memory, register)
            } else {
                (register, memory)
            };
            self.arithmetic(name, dest(i).unwrap(), left, right)?;
            return Ok(());
        }
        if matches!(
            s,
            "ADD [uns(]Smem[)], [ACx,] ACy" | "SUB [uns(]Smem[)], [ACx,] ACy"
        ) {
            let loc = self.address(i, 1)?;
            let word = self.read(loc, mem, bus, trace, pc, observe)?;
            let right = if f(i, "u") == Some(1) {
                i64::from(word)
            } else {
                self.extend(word)
            };
            let d = dest(i).unwrap();
            self.arithmetic(name, d, self.value(source(i).unwrap()), right)?;
            return Ok(());
        }
        if matches!(
            s,
            "MOV ACx, dbl(Lmem)"
                | "MOV RETA, dbl(Lmem)"
                | "MOV dbl(Lmem), RETA"
                | "MOV dbl(Lmem), XAdst"
                | "MOV XAsrc, dbl(Lmem)"
                | "MOV[40] dbl(Lmem), ACx"
        ) {
            if f(i, "g") == Some(1) {
                return Err(FaultKind::UnsupportedMode);
            }
            let Location::Ram(a) = self.address(i, 2)? else {
                return Err(FaultKind::UnsupportedMode);
            };
            if a & 1 != 0 {
                return Err(FaultKind::AddressMode);
            }
            if s.starts_with("MOV dbl") || s.starts_with("MOV[40]") {
                let v = (u64::from(self.word(a, mem)?) << 16) | u64::from(self.word(a + 1, mem)?);
                let d = f(i, "XDDD")
                    .map(|r| XA[r as usize])
                    .or_else(|| (s == "MOV dbl(Lmem), RETA").then_some(Reg::Reta))
                    .or_else(|| dest(i))
                    .unwrap();
                self.set(
                    d,
                    if (d as u8) < 4 {
                        signed(v, 32) as u64
                    } else {
                        v
                    },
                );
            } else {
                let r = f(i, "XSSS")
                    .map(|r| XA[r as usize])
                    .or_else(|| (s == "MOV RETA, dbl(Lmem)").then_some(Reg::Reta))
                    .or_else(|| source(i))
                    .unwrap();
                let v = self.regs.read(r);
                self.store(Location::Ram(a), (v >> 16) as u16, mem)?;
                self.store(Location::Ram(a + 1), v as u16, mem)?;
            }
            return Ok(());
        }
        if matches!(name, "ADD" | "SUB" | "AND" | "OR" | "XOR")
            && !s.contains("mem")
            && !s.contains("<<")
        {
            let supported = matches!(
                s,
                "ADD [src,] dst"
                    | "SUB [src,] dst"
                    | "AND src, dst"
                    | "OR src, dst"
                    | "XOR src, dst"
                    | "ADD k4, dst"
                    | "SUB k4, dst"
                    | "ADD K16, [src,] dst"
                    | "SUB K16, [src,] dst"
                    | "AND k8, src, dst"
                    | "AND k16, src, dst"
                    | "OR k8, src, dst"
                    | "OR k16, src, dst"
                    | "XOR k8, src, dst"
                    | "XOR k16, src, dst"
            );
            if supported {
                let d = dest(i).unwrap();
                let k = imm(i);
                let value = |r: Reg| {
                    if (r as u8) >= 4 && (d as u8) < 4 {
                        self.extend(self.regs.read(r) as u16)
                    } else {
                        self.value(r)
                    }
                };
                let left = if k.is_some() {
                    source(i).map(value).unwrap_or_else(|| value(d))
                } else {
                    value(d)
                };
                let right = k.unwrap_or_else(|| value(source(i).unwrap()));
                self.arithmetic(name, d, left, right)?;
                return Ok(());
            }
        }
        if matches!(name, "ADD" | "SUB" | "AND" | "OR" | "XOR")
            && matches!(
                s,
                "ADD Smem, [src,] dst"
                    | "SUB Smem, [src,] dst"
                    | "SUB src, Smem, dst"
                    | "AND Smem, src, dst"
                    | "OR Smem, src, dst"
                    | "XOR Smem, src, dst"
            )
        {
            let loc = self.address(i, 1)?;
            let word = self.read(loc, mem, bus, trace, pc, observe)?;
            let d = dest(i).unwrap();
            let r = source(i).unwrap();
            let memory = if (d as u8) < 4 {
                self.extend(word)
            } else {
                i64::from(word)
            };
            let register = if (d as u8) < 4 && (r as u8) >= 4 {
                self.extend(self.regs.read(r) as u16)
            } else {
                self.value(r)
            };
            let (left, right) = if s == "SUB src, Smem, dst" {
                (memory, register)
            } else {
                (register, memory)
            };
            self.arithmetic(name, d, left, right)?;
            return Ok(());
        }
        if matches!(
            s,
            "AADD P8, TAx" | "ASUB P8, TAx" | "AADD TAx, TAy" | "ASUB TAx, TAy"
        ) {
            let d = dest(i).unwrap();
            let left = self.value(d);
            let right = imm(i).unwrap_or_else(|| self.value(source(i).unwrap()));
            // Address-unit operands are 16 bit; saturation is not modelled.
            if self.regs.flag(Reg::St3, 5) {
                return Err(FaultKind::UnsupportedMode);
            }
            let result = if name == "AADD" {
                left + right
            } else {
                left - right
            };
            self.put(d, result);
            return Ok(());
        }
        if s.contains("Baddr") && matches!(name, "BTST" | "BSET" | "BCLR" | "BNOT") {
            // Baddr generates a bit number, not a memory access (3.3.3).
            let bit = match i.address() {
                Some(Address::Direct { offset }) => u32::from(offset),
                _ => match self.address(i, 1)? {
                    Location::Ram(a) => a,
                    _ => return Err(FaultKind::AddressMode),
                },
            };
            let r = source(i).unwrap();
            let bit = bit & if (r as u8) < 4 { 63 } else { 15 };
            let in_range = bit < if (r as u8) < 4 { 40 } else { 16 };
            let value = self.regs.read(r);
            if name == "BTST" {
                let flag = if f(i, "t") == Some(1) { 12 } else { 13 };
                let tested = in_range && value & (1 << bit) != 0;
                self.set(
                    Reg::St0,
                    (self.regs.read(Reg::St0) & !(1 << flag)) | ((tested as u64) << flag),
                );
            } else if in_range {
                self.set(
                    r,
                    match name {
                        "BSET" => value | (1 << bit),
                        "BCLR" => value & !(1 << bit),
                        "BNOT" => value ^ (1 << bit),
                        _ => unreachable!(),
                    },
                );
            }
            return Ok(());
        }
        if matches!(s, "BAND Smem, k16, TC1" | "BAND Smem, k16, TC2") {
            // SPRU374G 5-89: any selected bit, not an all-bits equality.
            let loc = self.address(i, 1)?;
            let value = self.read(loc, mem, bus, trace, pc, observe)?;
            let mask = imm(i).ok_or(FaultKind::UnsupportedInstruction)? as u16;
            let bit = if s.ends_with("TC1") { 13 } else { 12 };
            self.set(
                Reg::St0,
                (self.regs.read(Reg::St0) & !(1 << bit)) | (u64::from(value & mask != 0) << bit),
            );
            return Ok(());
        }
        if matches!(
            s,
            "BTST k4, Smem, TC1" | "BTST k4, Smem, TC2" | "BSET src, Smem" | "BCLR src, Smem"
        ) {
            let loc = self.address(i, 1)?;
            let v = self.read(loc, mem, bus, trace, pc, observe)?;
            let bit =
                imm(i).unwrap_or_else(|| self.regs.read(source(i).unwrap()) as i64) as u32 & 15;
            if name == "BTST" {
                let flag = if s.ends_with("TC1") { 13 } else { 12 };
                self.set(
                    Reg::St0,
                    (self.regs.read(Reg::St0) & !(1 << flag)) | ((((v >> bit) & 1) as u64) << flag),
                );
            } else {
                self.store(
                    loc,
                    if name == "BSET" {
                        v | 1 << bit
                    } else {
                        v & !(1 << bit)
                    },
                    mem,
                )?;
            }
            return Ok(());
        }
        Err(FaultKind::UnsupportedInstruction)
    }
}
