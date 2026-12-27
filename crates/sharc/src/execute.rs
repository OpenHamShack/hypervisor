//! Functional ADSP-214xx execution. Independently written from ADI PRM rev. 2.4.
//! Instructions retire atomically; bus arbitration and pipeline stalls are not
//! cycle accurate. Unsupported operations fault instead of acting as NOPs.
#![allow(clippy::unusual_byte_groupings)] // 40-bit floats: the IEEE single's 32 bits, then the 8 extra fraction bits
use crate::compute::{Compute, Unit};
use crate::{Address, Condition, DecodeError, Flow, Instruction, Space, Target};

pub const IRPTEN: u32 = 1 << 12;
pub const PEYEN: u32 = 1 << 21;
pub const CBUFEN: u32 = 1 << 24;
pub const AZ: u32 = 1;
pub const AV: u32 = 2;
pub const AN: u32 = 4;
pub const AC: u32 = 8;
pub const AF: u32 = 1 << 10;
pub const SZ: u32 = 1 << 12;
pub const SV: u32 = 1 << 11;
pub const SS: u32 = 1 << 13;
pub const BTF: u32 = 1 << 18;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    Decode(DecodeError),
    Bus { space: Space, address: u32 },
    UnsupportedInstruction,
    UnsupportedCompute,
    /// RECIPS/RSQRTS arithmetic lookup contents are unknown (PRM 11-41..44).
    /// Independent of boot DMA, loader records and initialized PM/DM storage.
    MissingSeedRom,
    UnsupportedMode,
    InvalidRegister(u8),
    StackOverflow,
    StackUnderflow,
    BranchInDelaySlot,
}

/// Bus operations use logical core addresses. PM words are 48 bits, ordinary
/// DM words 32 bits. The bus owns aliasing, permissions and peripheral state.
pub trait Bus {
    fn fetch(&mut self, pc: u32) -> Result<Instruction, Fault>;
    fn read(&mut self, space: Space, address: u32) -> Result<u64, Fault>;
    fn write(&mut self, space: Space, address: u32, value: u64) -> Result<(), Fault>;
    fn data_width(&self, _address: u32) -> u8 {
        32
    }
    fn read_long(&mut self, address: u32) -> Result<u64, Fault> {
        Err(Fault::Bus {
            space: Space::Dm,
            address,
        })
    }
    fn write_long(&mut self, address: u32, _value: u64) -> Result<(), Fault> {
        Err(Fault::Bus {
            space: Space::Dm,
            address,
        })
    }
    fn read_program(&mut self, address: u32) -> Result<u64, Fault> {
        self.read(Space::Pm, address)
    }
    fn write_program(&mut self, address: u32, value: u64) -> Result<(), Fault> {
        self.write(Space::Pm, address, value)
    }
    /// Return newly asserted core interrupt latch bits after a retirement.
    fn tick(&mut self) -> Result<u64, Fault> {
        Ok(0)
    }
}

#[derive(Clone, Copy, Default)]
pub struct Dag {
    pub index: u32,
    pub modifier: u32,
    pub length: u32,
    pub base: u32,
}
#[derive(Clone, Copy, Default)]
struct Loop {
    start: u32,
    end: u32,
    count: u32,
    term: u8,
}
#[derive(Clone, Copy)]
struct Delayed {
    target: u32,
    left: u8,
    interrupt: bool,
}
#[derive(Clone, Copy, Default)]
struct Status {
    mode1: u32,
    astat: [u32; 2],
}

/// Both processing elements and both register banks are retained. Registers
/// contain the architectural 40 bits (integer R values occupy bits 39..8).
#[cfg_attr(test, derive(Clone))]
pub struct Core {
    pub pc: u32,
    pub mode1: u32,
    pub mode2: u32,
    pub astat: [u32; 2],
    pub sticky: [u32; 2],
    pub flags: u32,
    pub imask: u32,
    pub irptl: u32,
    pub imaskp: u32,
    pub vector_base: u32,
    pub cycles: u64,
    pub idle: bool,
    pub data: [[[u64; 16]; 2]; 2],
    pub dag: [[Dag; 16]; 2],
    pub mr: [[i128; 2]; 2],
    pub px: u64,
    pub ustat: [u32; 4],
    pub tperiod: u32,
    pub tcount: u32,
    lrptl: u32,
    mmask: u32,
    lcntr: u32,
    pc_stack: [u32; 30],
    pc_depth: usize,
    loops: [Loop; 6],
    loop_depth: usize,
    status: [Status; 15],
    status_depth: usize,
    active: [u8; 5],
    active_depth: usize,
    delayed: Option<Delayed>,
    mode_pending: Option<u32>,
}
impl Core {
    pub fn new(pc: u32, vector_base: u32) -> Self {
        Self {
            pc,
            vector_base,
            mode1: 0,
            mode2: 0,
            astat: [0; 2],
            sticky: [0; 2],
            flags: 0,
            imask: 0,
            irptl: 0,
            imaskp: 0,
            cycles: 0,
            idle: false,
            data: [[[0; 16]; 2]; 2],
            dag: [[Dag::default(); 16]; 2],
            mr: [[0; 2]; 2],
            px: 0,
            ustat: [0; 4],
            tperiod: 0,
            tcount: 0,
            lrptl: 0,
            mmask: PEYEN,
            lcntr: 0,
            pc_stack: [0; 30],
            pc_depth: 0,
            loops: [Loop::default(); 6],
            loop_depth: 0,
            status: [Status::default(); 15],
            status_depth: 0,
            active: [0; 5],
            active_depth: 0,
            delayed: None,
            mode_pending: None,
        }
    }
    fn dbank(&self, r: usize) -> usize {
        usize::from(self.mode1 & (1 << if r < 8 { 10 } else { 7 }) != 0)
    }
    fn ibank(&self, i: usize) -> usize {
        usize::from(self.mode1 & (1 << [4, 3, 6, 5][i / 4]) != 0)
    }
    pub fn r(&self, lane: usize, r: usize) -> u32 {
        (self.data[lane][self.dbank(r)][r] >> 8) as u32
    }
    pub fn set_r(&mut self, lane: usize, r: usize, value: u32) {
        let b = self.dbank(r);
        self.data[lane][b][r] = u64::from(value) << 8;
    }
    pub fn d(&self, i: usize) -> Dag {
        self.dag[self.ibank(i)][i]
    }
    pub fn set_index(&mut self, i: usize, value: u32) {
        let b = self.ibank(i);
        self.dag[b][i].index = value;
    }
    pub fn pc_depth(&self) -> usize {
        self.pc_depth
    }
    pub fn loop_depth(&self) -> usize {
        self.loop_depth
    }
    fn push_pc(&mut self, pc: u32) -> Result<(), Fault> {
        if self.pc_depth == 30 {
            return Err(Fault::StackOverflow);
        }
        self.pc_stack[self.pc_depth] = pc;
        self.pc_depth += 1;
        Ok(())
    }
    fn pop_pc(&mut self) -> Result<u32, Fault> {
        if self.pc_depth == 0 {
            return Err(Fault::StackUnderflow);
        }
        self.pc_depth -= 1;
        Ok(self.pc_stack[self.pc_depth])
    }
    fn push_status(&mut self) -> Result<(), Fault> {
        if self.status_depth == 15 {
            return Err(Fault::StackOverflow);
        }
        self.status[self.status_depth] = Status {
            mode1: self.mode1,
            astat: self.astat,
        };
        self.status_depth += 1;
        self.mode1 &= !self.mmask;
        Ok(())
    }
    fn pop_status(&mut self) -> Result<(), Fault> {
        if self.status_depth == 0 {
            return Err(Fault::StackUnderflow);
        }
        self.status_depth -= 1;
        let s = self.status[self.status_depth];
        self.mode1 = s.mode1;
        self.astat = s.astat;
        Ok(())
    }
    pub fn read_register(&self, r: u8) -> Result<u64, Fault> {
        let n = (r & 15) as usize;
        Ok(match r {
            0x00..=0x0f => u64::from(self.r(0, n)),
            0x10..=0x1f => u64::from(self.d(n).index),
            0x20..=0x2f => u64::from(self.d(n).modifier),
            0x30..=0x3f => u64::from(self.d(n).length),
            0x40..=0x4f => u64::from(self.d(n).base),
            0x50..=0x5f => u64::from(self.r(1, n)),
            0x63 => u64::from(self.pc),
            0x64 => u64::from(
                *self
                    .pc_stack
                    .get(self.pc_depth.wrapping_sub(1))
                    .ok_or(Fault::StackUnderflow)?,
            ),
            0x65 => self.pc_depth as u64,
            0x66 => {
                let l = self
                    .loops
                    .get(self.loop_depth.wrapping_sub(1))
                    .ok_or(Fault::StackUnderflow)?;
                u64::from(l.end | (u32::from(l.term) << 24))
            }
            0x67 => u64::from(
                self.loops
                    .get(self.loop_depth.wrapping_sub(1))
                    .ok_or(Fault::StackUnderflow)?
                    .count,
            ),
            0x68 => u64::from(self.lcntr),
            0x69 => self.cycles as u32 as u64,
            0x6a => self.cycles >> 32,
            0x6b => self.px,
            0x6c => self.px >> 16,
            0x6d => self.px & 0xffff,
            0x6e => u64::from(self.tperiod),
            0x6f => u64::from(self.tcount),
            0x70 => u64::from(self.ustat[0]),
            0x71 => u64::from(self.ustat[1]),
            0x72 => u64::from(self.mode_pending.unwrap_or(self.mode1)),
            0x73 => u64::from(self.mmask),
            0x74 => u64::from(self.mode2),
            0x75 => u64::from(self.flags),
            0x76 => u64::from(self.astat[0]),
            0x77 => u64::from(self.astat[1]),
            0x78 => u64::from(self.sticky[0]),
            0x79 => u64::from(self.sticky[1]),
            0x7a => u64::from(self.irptl),
            0x7b => u64::from(self.imask),
            0x7c => u64::from(self.imaskp),
            0x7d => u64::from(self.lrptl),
            0x7e => u64::from(self.ustat[2]),
            0x7f => u64::from(self.ustat[3]),
            _ => return Err(Fault::InvalidRegister(r)),
        })
    }
    pub fn write_register(&mut self, r: u8, value: u64) -> Result<(), Fault> {
        let n = (r & 15) as usize;
        let v = value as u32;
        let b = self.ibank(n);
        match r {
            0x00..=0x0f => self.set_r(0, n, v),
            0x10..=0x1f => self.dag[b][n].index = v,
            0x20..=0x2f => self.dag[b][n].modifier = v,
            0x30..=0x3f => self.dag[b][n].length = v,
            0x40..=0x4f => {
                self.dag[b][n].base = v;
                self.dag[b][n].index = v;
            }
            0x50..=0x5f => self.set_r(1, n, v),
            0x64 => {
                if self.pc_depth == 0 {
                    return Err(Fault::StackUnderflow);
                }
                self.pc_stack[self.pc_depth - 1] = v;
            }
            0x65 => {
                if v > 30 {
                    return Err(Fault::StackOverflow);
                }
                self.pc_depth = v as usize
            }
            0x66 => {
                if self.loop_depth == 0 {
                    return Err(Fault::StackUnderflow);
                }
                let l = &mut self.loops[self.loop_depth - 1];
                l.end = v & 0xffffff;
                l.term = ((v >> 24) & 31) as u8
            }
            0x67 => {
                if self.loop_depth == 0 {
                    return Err(Fault::StackUnderflow);
                }
                self.loops[self.loop_depth - 1].count = v
            }
            0x68 => self.lcntr = v,
            0x69 => self.cycles = (self.cycles & 0xffff_ffff_0000_0000) | u64::from(v),
            0x6a => self.cycles = (self.cycles & 0xffff_ffff) | (u64::from(v) << 32),
            0x6b => self.px = value & 0xffff_ffff_ffff,
            0x6c => self.px = (u64::from(v) << 16) | (self.px & 0xffff),
            0x6d => self.px = (self.px & 0xffff_ffff_0000) | (value & 0xffff),
            0x6e => self.tperiod = v,
            0x6f => self.tcount = v,
            0x70 => self.ustat[0] = v,
            0x71 => self.ustat[1] = v,
            0x72 => self.mode_pending = Some(v),
            0x73 => self.mmask = v,
            0x74 => self.mode2 = v,
            0x75 => self.flags = v,
            0x76 => self.astat[0] = v,
            0x77 => self.astat[1] = v,
            0x78 => self.sticky[0] = v,
            0x79 => self.sticky[1] = v,
            0x7a => self.irptl = v,
            0x7b => self.imask = v,
            0x7c => self.imaskp = v,
            0x7d => self.lrptl = v,
            0x7e => self.ustat[2] = v,
            0x7f => self.ustat[3] = v,
            _ => return Err(Fault::InvalidRegister(r)),
        }
        Ok(())
    }
    pub fn condition(&self, c: Condition, lane: usize) -> bool {
        let a = self.astat[lane];
        let z = a & AZ != 0;
        let n = a & AN != 0;
        let v = a & AV != 0;
        let lt = if a & AF != 0 { n && !z } else { n ^ v };
        let base = match c.0 & 15 {
            0 => z,
            1 => lt,
            2 => lt || z,
            3 => a & AC != 0,
            4 => v,
            5 => a & (1 << 7) != 0,
            6 => a & (1 << 6) != 0,
            7 => a & SV != 0,
            8 => a & SZ != 0,
            9..=12 => self.flags & (1 << (((c.0 & 15) - 9) * 2)) != 0,
            13 => a & BTF != 0,
            14 => a & (1 << 14) != 0,
            15 => self.loop_depth == 0 || self.loops[self.loop_depth - 1].count > 1,
            _ => false,
        };
        if c.0 == 31 {
            true
        } else if c.0 >= 16 {
            !base
        } else {
            base
        }
    }
    fn modified(&self, i: usize, offset: u32, force: bool) -> u32 {
        let d = self.d(i);
        let mut result = d.index.wrapping_add(offset);
        if (force || self.mode1 & CBUFEN != 0) && d.length != 0 {
            let delta = i64::from(d.index) - i64::from(d.base) + i64::from(offset as i32);
            result = d
                .base
                .wrapping_add(delta.rem_euclid(i64::from(d.length)) as u32);
        }
        result
    }
    fn address(&mut self, a: Address) -> Result<u32, Fault> {
        Ok(match a {
            Address::Direct(a) => a,
            Address::Register {
                index,
                modifier,
                post_modify,
            } => {
                let i = index as usize;
                let m = self.d(modifier as usize).modifier;
                if (i == 0 && self.mode1 & 2 != 0) || (i == 8 && self.mode1 & 1 != 0) {
                    return Err(Fault::UnsupportedMode);
                }
                let result = if post_modify {
                    self.d(i).index
                } else {
                    self.modified(i, m, false)
                };
                if post_modify {
                    self.set_index(i, self.modified(i, m, false));
                }
                result
            }
            Address::Offset {
                index,
                offset,
                post_modify,
            } => {
                let i = index as usize;
                let next = self.modified(i, offset as u32, false);
                if post_modify {
                    let old = self.d(i).index;
                    self.set_index(i, next);
                    old
                } else {
                    next
                }
            }
        })
    }
    fn target(&self, t: Target) -> u32 {
        match t {
            Target::Absolute(a) => a,
            Target::Relative(o) => self.pc.wrapping_add_signed(o),
            Target::Indirect { index, modifier } => self
                .d(index as usize)
                .index
                .wrapping_add(self.d(modifier as usize).modifier),
        }
    }
    /// External events use vector slot numbers, not IRPTL bit positions.
    pub fn latch_interrupt(&mut self, slot: u8) {
        if let Some((bit, extra)) = irq_register(slot) {
            if extra {
                self.lrptl |= 1 << bit
            } else {
                self.irptl |= 1 << bit
            }
        }
    }
    fn interrupt(&mut self) -> Result<(), Fault> {
        if self.delayed.is_some() || self.mode1 & IRPTEN == 0 {
            return Ok(());
        }
        let bit = (0..42).find(|&slot| {
            let Some((b, extra)) = irq_register(slot) else {
                return false;
            };
            if extra {
                self.lrptl & (1 << b) != 0 && self.lrptl & (1 << (b + 10)) != 0
            } else {
                self.irptl & self.imask & (1 << b) != 0
            }
        });
        let Some(bit) = bit else { return Ok(()) };
        if self.active_depth != 0
            && (self.mode1 & (1 << 11) == 0 || bit >= self.active[self.active_depth - 1])
        {
            return Ok(());
        }
        if self.active_depth == 5 {
            return Err(Fault::StackOverflow);
        }
        self.push_pc(self.pc | (1 << 25))?;
        if matches!(bit, 4 | 8..=10 | 32) {
            self.push_status()?;
        }
        self.active[self.active_depth] = bit;
        self.active_depth += 1;
        self.pc = self.vector_base + u32::from(bit) * 4;
        self.idle = false;
        Ok(())
    }
    fn finish_interrupt(&mut self) -> Result<(), Fault> {
        if self.active_depth == 0 {
            return Err(Fault::StackUnderflow);
        }
        self.active_depth -= 1;
        if let Some((b, extra)) = irq_register(self.active[self.active_depth]) {
            if extra {
                self.lrptl &= !(1 << b)
            } else {
                self.irptl &= !(1 << b)
            }
        }
        if matches!(self.active[self.active_depth], 4 | 8..=10 | 32) {
            self.pop_status()?;
        }
        Ok(())
    }
    /// Retire one instruction, or advance one peripheral tick while IDLE.
    /// On any fault the caller must stop; bus writes are not rolled back.
    pub fn step<B: Bus>(&mut self, bus: &mut B) -> Result<(), Fault> {
        self.interrupt()?;
        if self.idle {
            self.advance(bus)?;
            return Ok(());
        }
        let ins = bus.fetch(self.pc)?;
        let pc = self.pc;
        let mut next = pc.wrapping_add(ins.pc_units());
        let pending = self.delayed.take();
        let mode_commit = self.mode_pending.take();
        let flow = ins.flow();
        let branch_target = if let Flow::Branch { target, .. } = flow {
            Some(self.target(target))
        } else {
            None
        };
        if pending.is_some() && !matches!(flow, Flow::Next) {
            return Err(Fault::BranchInDelaySlot);
        }
        let cond = self.condition(ins.condition(), 0);
        let cond_y = self.mode1 & PEYEN != 0 && self.condition(ins.condition(), 1);
        let branch_cond = cond && (self.mode1 & PEYEN == 0 || cond_y);
        let has_else =
            ins.format.number == 10 || (matches!(ins.format.number, 9 | 11) && ins.flag(25));
        let compute = if has_else { !cond } else { cond };
        // Snapshot addresses, store operands and loads before any compute.
        let mut transfers = [None; 2];
        let memory_cond = if ins.format.number == 10 { !cond } else { cond };
        let memory_y = self.mode1 & PEYEN != 0
            && (if ins.format.number == 10 {
                !cond_y
            } else {
                cond_y
            });
        if memory_cond || memory_y {
            for (slot, a) in transfers.iter_mut().zip(ins.memory_accesses()) {
                if let Some(a) = a {
                    let address = self.address(a.address)?;
                    let width = if a.long_word {
                        64
                    } else if a.register == Some(0x6b) {
                        48
                    } else {
                        bus.data_width(address)
                    };
                    let reg = a.register;
                    let value = if !memory_cond {
                        0
                    } else if a.write {
                        if let Some(r) = reg {
                            self.store_value(r, width)?
                        } else {
                            let v = if ins.format.bits == 32 {
                                ins.field(16, 16) as i16 as i32 as u32
                            } else {
                                ins.field(0, 32)
                            };
                            if width == 48 {
                                u64::from(v) << 16
                            } else {
                                u64::from(v)
                            }
                        }
                    } else {
                        Self::bus_read(bus, a.space, address, width)?
                    };
                    let indexed = match a.address {
                        Address::Register { index, .. } | Address::Offset { index, .. } => {
                            Some(index)
                        }
                        _ => None,
                    };
                    let broadcast = !a.write
                        && ((indexed == Some(1) && self.mode1 & (1 << 22) != 0)
                            || (indexed == Some(9) && self.mode1 & (1 << 23) != 0));
                    let other = reg.and_then(complement);
                    let companion = if memory_y && (other.is_some() || reg.is_none()) {
                        let other_address = if broadcast {
                            address
                        } else {
                            address.wrapping_add(if width == 16 { 2 } else { 1 })
                        };
                        let v = if a.write {
                            if let Some(r) = other {
                                self.store_value(r, width)?
                            } else {
                                value
                            }
                        } else {
                            Self::bus_read(bus, a.space, other_address, width)?
                        };
                        Some((other_address, other, v))
                    } else {
                        None
                    };
                    *slot = Some((a, address, width, value, companion));
                }
            }
        }
        let mut reg_move = None;
        let mut reg_move_y = None;
        if ins.format.number == 5 && (cond || cond_y) {
            if ins.flag(43) {
                let x = ins.field(23, 4) as usize;
                let y = ins.field(39, 4) as usize;
                let a = self.r(0, x);
                let b = self.r(1, y);
                reg_move = Some((x as u8, u64::from(b)));
                self.set_r(1, y, a);
            } else {
                let src = ((ins.field(38, 5) << 2) | ins.field(31, 2)) as u8;
                let dest = ins.field(23, 7) as u8;
                if cond {
                    reg_move = Some((dest, self.read_register(src)?));
                }
                if cond_y
                    && let Some(other) = complement(dest) {
                    reg_move_y =
                        Some((other, self.read_register(complement(src).unwrap_or(src))?));
                }
            }
        }
        if let Some(c) = ins.computation() {
            if compute {
                self.compute(c, 0)?;
            }
            if self.mode1 & PEYEN != 0 && (if has_else { !cond_y } else { cond_y }) {
                self.compute(c, 1)?;
            }
        }
        if let Some((r, v)) = reg_move {
            self.write_register(r, v)?;
        }
        if let Some((r, v)) = reg_move_y {
            self.write_register(r, v)?;
        }
        for (a, address, width, value, companion) in transfers.into_iter().flatten() {
            if memory_cond {
                if a.write {
                    Self::bus_write(bus, a.space, address, width, value)?;
                } else {
                    self.load_value(
                        a.register.ok_or(Fault::UnsupportedInstruction)?,
                        width,
                        value,
                    )?;
                }
            }
            if let Some((address, reg, value)) = companion {
                if a.write {
                    Self::bus_write(bus, a.space, address, width, value)?;
                } else {
                    self.load_value(reg.ok_or(Fault::UnsupportedInstruction)?, width, value)?;
                }
            }
        }
        match ins.format.number {
            7 if cond => {
                let g = if ins.flag(39) { 8 } else { 0 };
                let i = g + ins.field(30, 3) as usize;
                let m = g + ins.field(27, 3) as usize;
                let dest = i ^ (ins.field(24, 3) as usize);
                self.set_index(dest, self.modified(i, self.d(m).modifier, true));
            }
            17 => {
                let (r, v, w) = ins.immediate_load().unwrap();
                let v = if w == 16 { v as i16 as i32 as u32 } else { v };
                self.write_register(r, u64::from(v))?;
                if self.mode1 & PEYEN != 0
                    && let Some(other) = complement(r) {
                    self.write_register(other, u64::from(v))?;
                }
            }
            18 => {
                let r = 0x70 + ins.field(32, 4) as u8;
                let old = self.read_register(r)? as u32;
                let data = ins.field(0, 32);
                let op = ins.field(37, 3);
                let v = match op {
                    0 => old | data,
                    1 => old & !data,
                    2 => old ^ data,
                    4 | 5 => {
                        let test = if op == 4 {
                            old & data == data
                        } else {
                            old & data == 0
                        };
                        for a in &mut self.astat {
                            *a = (*a & !BTF) | if test { BTF } else { 0 };
                        }
                        old
                    }
                    _ => return Err(Fault::UnsupportedInstruction),
                };
                if op < 3 {
                    self.write_register(r, u64::from(v))?;
                }
            }
            19 => {
                let g = if ins.flag(38) { 8 } else { 0 };
                let i = g + ins.field(32, 3) as usize;
                let dest = i ^ ins.field(35, 3) as usize;
                if ins.flag(39) {
                    return Err(Fault::UnsupportedMode);
                }
                self.set_index(dest, self.modified(i, ins.field(0, 32), true));
            }
            20 => {
                if ins.flag(39) {
                    if self.loop_depth == 6 {
                        return Err(Fault::StackOverflow);
                    }
                    self.loop_depth += 1;
                }
                if ins.flag(38) {
                    if self.loop_depth == 0 {
                        return Err(Fault::StackUnderflow);
                    }
                    self.loop_depth -= 1;
                }
                if ins.flag(37) {
                    self.push_status()?;
                }
                if ins.flag(36) {
                    self.pop_status()?;
                }
                if ins.flag(35) {
                    self.push_pc(next)?;
                }
                if ins.flag(34) {
                    self.pop_pc()?;
                }
            }
            25 => {
                if ins.field(40, 8) == 0x18 {
                    self.set_r(0, 2, self.d(6).index);
                    self.set_index(6, self.d(7).index);
                } else {
                    let frame = self.d(6).index;
                    self.set_index(7, frame);
                    let v = bus.read(Space::Dm, frame)?;
                    self.set_index(6, v as u32);
                }
            }
            1..=22 => {}
            _ => return Err(Fault::UnsupportedInstruction),
        }
        match flow {
            Flow::Branch {
                call, delay_slots, ..
            } if branch_cond => {
                let target = branch_target.unwrap();
                if call {
                    let mut ret = next;
                    for _ in 0..delay_slots {
                        ret += bus.fetch(ret)?.pc_units();
                    }
                    self.push_pc(ret | (1 << 24))?;
                }
                if ins.flag(24) && matches!(ins.format.number, 8 | 9)
                    && self.loop_depth > 0 {
                    self.loop_depth -= 1;
                    self.pop_pc()?;
                }
                if delay_slots == 0 {
                    next = target
                } else {
                    self.delayed = Some(Delayed {
                        target,
                        left: delay_slots,
                        interrupt: false,
                    })
                }
            }
            Flow::Return {
                interrupt,
                delay_slots,
                ..
            } if branch_cond => {
                let target = self.pop_pc()? & 0xffffff;
                if delay_slots == 0 {
                    next = target;
                    if interrupt {
                        self.finish_interrupt()?;
                    }
                } else {
                    self.delayed = Some(Delayed {
                        target,
                        left: delay_slots,
                        interrupt,
                    })
                }
            }
            Flow::Loop { end } => {
                if self.loop_depth == 6 {
                    return Err(Fault::StackOverflow);
                }
                let term = if ins.format.number == 12 {
                    15
                } else {
                    ins.field(33, 5) as u8
                };
                let count = if ins.format.number == 12 {
                    if ins.flag(40) {
                        self.read_register(ins.field(32, 7) as u8)? as u32
                    } else {
                        ins.field(24, 16)
                    }
                } else {
                    self.lcntr
                };
                let end = self.target(end);
                self.push_pc(next)?;
                self.loops[self.loop_depth] = Loop {
                    start: next,
                    end,
                    count,
                    term,
                };
                self.loop_depth += 1;
            }
            Flow::Idle => self.idle = true,
            _ => {}
        }
        if self.loop_depth > 0 && self.loops[self.loop_depth - 1].end == pc {
            let l = self.loops[self.loop_depth - 1];
            let stop = if l.term == 15 {
                self.loops[self.loop_depth - 1].count = l.count.wrapping_sub(1);
                l.count == 1
            } else {
                l.term != 31
                    && self.condition(Condition(l.term), 0)
                    && (self.mode1 & PEYEN == 0 || self.condition(Condition(l.term), 1))
            };
            if stop {
                self.loop_depth -= 1;
                self.pop_pc()?;
            } else {
                next = l.start;
            }
        }
        if let Some(mut p) = pending {
            p.left -= 1;
            if p.left == 0 {
                next = p.target;
                if p.interrupt {
                    self.finish_interrupt()?;
                }
            } else {
                self.delayed = Some(p);
            }
        }
        if let Some(m) = mode_commit {
            self.mode1 = m;
        }
        self.pc = next;
        self.advance(bus)
    }
    fn store_value(&self, r: u8, width: u8) -> Result<u64, Fault> {
        let data = if r < 16 {
            Some((0, r as usize))
        } else if (0x50..0x60).contains(&r) {
            Some((1, (r - 0x50) as usize))
        } else {
            None
        };
        if let Some((lane, n)) = data {
            if width == 48 {
                return Ok(self.data[lane][self.dbank(n)][n] << 8);
            }
            if width == 64 {
                return Ok((u64::from(self.r(lane, n & !1)) << 32) | u64::from(self.r(lane, n | 1)));
            }
        }
        let v = self.read_register(r)?;
        Ok(if width == 48 && r != 0x6b { v << 16 } else { v })
    }
    fn load_value(&mut self, r: u8, width: u8, v: u64) -> Result<(), Fault> {
        let data = if r < 16 {
            Some((0, r as usize))
        } else if (0x50..0x60).contains(&r) {
            Some((1, (r - 0x50) as usize))
        } else {
            None
        };
        if let Some((lane, n)) = data {
            if width == 48 {
                let b = self.dbank(n);
                self.data[lane][b][n] = (v >> 8) & 0xffff_ffff_ff;
                return Ok(());
            }
            if width == 64 {
                self.set_r(lane, n & !1, (v >> 32) as u32);
                self.set_r(lane, n | 1, v as u32);
                return Ok(());
            }
        }
        let value = if width == 48 && r != 0x6b {
            v >> 16
        } else if width == 16 && self.mode1 & (1 << 14) != 0 {
            v as i16 as i32 as u32 as u64
        } else {
            v
        };
        self.write_register(r, value)
    }
    fn bus_read<B: Bus>(b: &mut B, s: Space, a: u32, width: u8) -> Result<u64, Fault> {
        match width {
            48 => b.read_program(a),
            64 => b.read_long(a),
            _ => b.read(s, a),
        }
    }
    fn bus_write<B: Bus>(b: &mut B, s: Space, a: u32, width: u8, v: u64) -> Result<(), Fault> {
        match width {
            48 => b.write_program(a, v),
            64 => b.write_long(a, v),
            _ => b.write(s, a, v),
        }
    }
    fn advance<B: Bus>(&mut self, bus: &mut B) -> Result<(), Fault> {
        self.cycles = self.cycles.wrapping_add(1);
        if self.mode2 & (1 << 5) != 0 {
            if self.tcount > 0 {
                self.tcount -= 1;
            }
            if self.tcount == 0 {
                self.tcount = self.tperiod;
                self.latch_interrupt(4);
                self.latch_interrupt(32);
            }
        }
        let events = bus.tick()?;
        for slot in 0..42 {
            if events & (1u64 << slot) != 0 {
                self.latch_interrupt(slot);
            }
        }
        Ok(())
    }
}

include!("execute_compute.rs");

#[cfg(test)]
#[path = "seed_convergence_tests.rs"]
mod seed_convergence_tests;

fn irq_register(slot: u8) -> Option<(u8, bool)> {
    match slot {
        0..=16 => Some((slot, false)),
        17..=24 => Some((slot - 17, true)),
        25..=27 => Some((slot - 8, false)),
        28..=29 => Some((slot - 20, true)),
        30..=41 => Some((slot - 10, false)),
        _ => None,
    }
}

fn complement(r: u8) -> Option<u8> {
    match r {
        0..=15 => Some(r + 0x50),
        0x50..=0x5f => Some(r - 0x50),
        0x70..=0x71 | 0x76..=0x79 | 0x7e..=0x7f => Some(r ^ 1),
        0x6c => Some(0x6d),
        0x6d => Some(0x6c),
        _ => None,
    }
}
