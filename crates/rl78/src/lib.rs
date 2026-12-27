//! Original RL78-S3 interpreter. Encodings/semantics: Renesas R01US0015EJ0240,
//! sections 3, 4, 5.6 tables 5-8..12 and 6. Unsupported instructions fault.
//! One scheduling unit per instruction; this is not a pipeline timing model.
#![no_std]

pub trait Bus {
    fn read(&mut self, address: u32) -> u8;
    fn write(&mut self, address: u32, value: u8);
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Fault {
    pub pc: u32,
    pub opcode: u16,
}

#[derive(Clone, Debug)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Cpu {
    pub pc: u32,
    pub sp: u16,
    pub psw: u8,
    pub es: u8,
    pub cs: u8,
    /// Physical register RAM, ascending addresses FFEE0..FFEFF.
    pub banks: [u8; 32],
    pub instructions: u64,
    pub sleeping: bool,
    pub fault: Option<Fault>,
    inhibit: u8,
}
impl Default for Cpu {
    fn default() -> Self {
        Self::new()
    }
}

#[derive(Clone, Copy)]
enum Arg {
    Reg(u8),
    Mem(u32),
    Imm(u16),
}
use Arg::*;
#[derive(Clone, Copy)]
enum Op {
    Mov,
    Xch,
    Alu(u8),
    Inc(bool),
    Push,
    Pop,
    Call,
    Ret(bool),
    Branch(u8),
    Skip(u8),
    Bit(u8, u8),
    Carry(u8),
    BitBranch(u8, u8, i8),
    Shift(u8, u8),
    Rotate(u8),
    Bank(u8),
    Mul,
    Nop,
    Sleep,
}
#[derive(Clone, Copy)]
struct Ins {
    op: Op,
    a: Arg,
    b: Arg,
    word: bool,
}
impl Ins {
    fn new(op: Op, a: Arg, b: Arg, word: bool) -> Self {
        Self { op, a, b, word }
    }
}
const CY: u8 = 1;
const AC: u8 = 0x10;
const Z: u8 = 0x40;

impl Cpu {
    pub const fn new() -> Self {
        Self {
            pc: 0,
            sp: 0,
            psw: 6,
            es: 0,
            cs: 0,
            banks: [0; 32],
            instructions: 0,
            sleeping: false,
            fault: None,
            inhibit: 0,
        }
    }
    pub fn reset(&mut self, bus: &mut impl Bus) {
        *self = Self::new();
        self.pc = bus.read(0) as u32 | (bus.read(1) as u32) << 8;
    }
    fn bank(&self) -> usize {
        24 - (((self.psw >> 3) & 1) | ((self.psw >> 4) & 2)) as usize * 8
    }
    pub fn reg(&self, r: u8) -> u8 {
        self.banks[self.bank() + r as usize]
    }
    pub fn set_reg(&mut self, r: u8, value: u8) {
        let i = self.bank() + r as usize;
        self.banks[i] = value;
    }
    pub fn pair(&self, r: u8) -> u16 {
        self.reg(r * 2) as u16 | (self.reg(r * 2 + 1) as u16) << 8
    }
    pub fn set_pair(&mut self, r: u8, value: u16) {
        self.set_reg(r * 2, value as u8);
        self.set_reg(r * 2 + 1, (value >> 8) as u8);
    }
    pub fn read(&mut self, bus: &mut impl Bus, address: u32) -> u8 {
        let address = address & 0xfffff;
        match address {
            0xffee0..=0xffeff => self.banks[(address - 0xffee0) as usize],
            0xffff8 => self.sp as u8,
            0xffff9 => (self.sp >> 8) as u8,
            0xffffa => self.psw,
            0xffffc => self.cs,
            0xffffd => self.es,
            _ => bus.read(address & 0xfffff),
        }
    }
    pub fn write(&mut self, bus: &mut impl Bus, address: u32, value: u8) {
        let address = address & 0xfffff;
        match address {
            0xffee0..=0xffeff => self.banks[(address - 0xffee0) as usize] = value,
            0xffff8 => self.sp = (self.sp & 0xff00) | (value as u16 & 0xfe),
            0xffff9 => self.sp = (self.sp & 255) | (value as u16) << 8,
            0xffffa => {
                self.inhibit = 1;
                self.psw = value;
            }
            0xffffc => self.cs = value & 15,
            0xffffd => self.es = value & 15,
            _ => {
                // G14 R01UH0186EJ0370 §21.4.5: writes to IF/MK/PR hold
                // acknowledgment through the following executed instruction.
                if matches!(address, 0xfffd0..=0xfffd1 | 0xfffd4..=0xfffd5
                    | 0xfffd8..=0xfffd9 | 0xfffdc..=0xfffdd | 0xfffe0..=0xfffef)
                {
                    self.inhibit = 1;
                }
                bus.write(address, value)
            }
        }
    }
    fn get(&mut self, bus: &mut impl Bus, a: Arg, word: bool) -> u16 {
        match a {
            Reg(r) => {
                if word {
                    self.pair(r / 2)
                } else {
                    self.reg(r) as u16
                }
            }
            Mem(p) => {
                self.read(bus, p) as u16
                    | if word {
                        (self.read(bus, p + 1) as u16) << 8
                    } else {
                        0
                    }
            }
            Imm(v) => v,
        }
    }
    fn put(&mut self, bus: &mut impl Bus, a: Arg, word: bool, v: u16) {
        match a {
            Reg(r) => {
                if word {
                    self.set_pair(r / 2, v);
                } else {
                    self.set_reg(r, v as u8);
                }
            }
            Mem(p) => {
                self.write(bus, p, v as u8);
                if word {
                    self.write(bus, p + 1, (v >> 8) as u8);
                }
            }
            Imm(_) => {}
        }
    }
    pub fn push(&mut self, bus: &mut impl Bus, value: u32, size: u16) {
        self.sp = self.sp.wrapping_sub(size);
        for i in 0..size {
            self.write(
                bus,
                0xf0000 | self.sp.wrapping_add(i) as u32,
                (value >> (8 * i)) as u8,
            );
        }
    }
    pub fn pop(&mut self, bus: &mut impl Bus, size: u16) -> u32 {
        let mut value = 0;
        for i in 0..size {
            value |= (self.read(bus, 0xf0000 | self.sp.wrapping_add(i) as u32) as u32) << (8 * i);
        }
        self.sp = self.sp.wrapping_add(size);
        value
    }
    /// The controller supplies a pending unmasked vector and its PR priority
    /// (0 is highest, 3 lowest). ISP limits nesting; level 0 can nest at ISP=0.
    /// G14 R01UH0186EJ0370 §21.3.5, Fig.21-12 and Table21-11.
    pub fn interrupt(&mut self, bus: &mut impl Bus, vector: u8, priority: u8) -> bool {
        if self.psw & 128 == 0
            || self.inhibit != 0
            || self.fault.is_some()
            || priority > ((self.psw >> 1) & 3)
        {
            return false;
        }
        self.push(bus, self.pc | (self.psw as u32) << 24, 4);
        self.psw = (self.psw & !0x86) | (priority.saturating_sub(1) << 1);
        self.pc = bus.read(vector as u32) as u32 | (bus.read(vector as u32 + 1) as u32) << 8;
        self.sleeping = false;
        true
    }
    fn fetch(&mut self, bus: &mut impl Bus) -> u8 {
        let v = bus.read(self.pc);
        self.pc = (self.pc + 1) & 0xfffff;
        v
    }
    fn fetchw(&mut self, bus: &mut impl Bus) -> u16 {
        let lo = self.fetch(bus) as u16;
        lo | (self.fetch(bus) as u16) << 8
    }
    fn short(&mut self, bus: &mut impl Bus) -> Arg {
        let v = self.fetch(bus) as u32;
        Mem(if v < 32 { 0xfff00 | v } else { 0xffe00 | v })
    }
    fn sfr(&mut self, bus: &mut impl Bus) -> Arg {
        Mem(0xfff00 | self.fetch(bus) as u32)
    }
    fn near(&mut self, bus: &mut impl Bus, seg: u32) -> Arg {
        Mem(seg | self.fetchw(bus) as u32)
    }
    fn indirect(&self, pair: u8, offset: u16, seg: u32) -> Arg {
        Mem(seg | self.pair(pair).wrapping_add(offset) as u32)
    }
    fn cond(&self, c: u8) -> bool {
        match c {
            0 => self.psw & CY != 0,
            1 => self.psw & Z != 0,
            2 => self.psw & CY == 0,
            3 => self.psw & Z == 0,
            4 => self.psw & (CY | Z) == 0,
            5 => self.psw & (CY | Z) != 0,
            _ => true,
        }
    }
    #[allow(clippy::identity_op)] // `hi * 1` keeps the scaling pattern of its sibling arms
    fn decode(&mut self, bus: &mut impl Bus) -> Result<Ins, u16> {
        let mut op = self.fetch(bus);
        let seg = if op == 0x11 {
            op = self.fetch(bus);
            (self.es as u32) << 16
        } else {
            0xf0000
        };
        let hi = op >> 4;
        let lo = op & 15;
        let mut a = Reg(1);
        let mut b = Imm(0);
        let mut word = false;
        let action = match op {
            0x00 => Op::Nop,
            0x01 | 0x03 | 0x05 | 0x07 | 0x23 | 0x25 | 0x27 | 0x43 | 0x45 | 0x47 => {
                a = Reg(0);
                b = Reg(lo & 6);
                word = true;
                Op::Alu(hi * 1)
            }
            0x02 | 0x22 | 0x42 | 0x06 | 0x26 | 0x46 | 0x04 | 0x24 | 0x44 => {
                a = Reg(0);
                word = true;
                b = match lo {
                    2 => self.near(bus, seg),
                    6 => self.short(bus),
                    _ => Imm(self.fetchw(bus)),
                };
                Op::Alu(hi)
            }
            0x08 => {
                b = Reg(0);
                Op::Xch
            }
            0x10 | 0x20 => {
                a = Mem(0xffff8);
                b = Imm(self.fetch(bus) as u16);
                word = true;
                Op::Alu(if op == 0x10 { 8 } else { 9 })
            }
            0x12..=0x17 => {
                word = true;
                a = Reg(if lo & 1 == 0 { lo & 6 } else { 0 });
                b = Reg(if lo & 1 == 0 { 0 } else { lo & 6 });
                Op::Mov
            }
            0x30 | 0x32 | 0x34 | 0x36 => {
                a = Reg(lo);
                b = Imm(self.fetchw(bus));
                word = true;
                Op::Mov
            }
            0x33 | 0x35 | 0x37 => {
                a = Reg(0);
                b = Reg(lo & 6);
                word = true;
                Op::Xch
            }
            0x40 => {
                a = self.near(bus, seg);
                b = Imm(self.fetch(bus) as u16);
                Op::Alu(4)
            }
            0x41 => {
                a = Mem(0xffffd);
                b = Imm(self.fetch(bus) as u16);
                Op::Mov
            }
            0x50..=0x57 => {
                a = Reg(lo);
                b = Imm(self.fetch(bus) as u16);
                Op::Mov
            }
            0x60 | 0x62..=0x67 => {
                b = Reg(lo & 7);
                Op::Mov
            }
            0x70 | 0x72..=0x77 => {
                a = Reg(lo & 7);
                b = Reg(1);
                Op::Mov
            }
            0x80..=0x87 | 0x90..=0x97 => {
                a = Reg(lo);
                Op::Inc(hi == 9)
            }
            0xa0..=0xa7 | 0xb0..=0xb7 => {
                word = lo & 1 != 0 || lo == 2 || lo == 6;
                a = match lo {
                    0 | 2 => self.near(bus, seg),
                    4 | 6 => self.short(bus),
                    _ => Reg(lo & 6),
                };
                Op::Inc(hi == 11)
            }
            0x88..=0x8f | 0x98..=0x9f | 0xa8..=0xaf | 0xb8..=0xbf => {
                word = hi >= 10;
                a = Reg(if word { 0 } else { 1 });
                let mem = match lo {
                    8 => {
                        let n = self.fetch(bus);
                        Mem(0xf0000 | self.sp.wrapping_add(n as u16) as u32)
                    }
                    9 => self.indirect(2, 0, seg),
                    10 => {
                        let n = self.fetch(bus);
                        self.indirect(2, n as u16, seg)
                    }
                    11 => self.indirect(3, 0, seg),
                    12 => {
                        let n = self.fetch(bus);
                        self.indirect(3, n as u16, seg)
                    }
                    13 => self.short(bus),
                    14 => self.sfr(bus),
                    _ => self.near(bus, seg),
                };
                if hi & 1 == 0 {
                    b = mem
                } else {
                    b = a;
                    a = mem
                };
                Op::Mov
            }
            0xc0..=0xc7 => {
                a = Reg(lo & 6);
                word = true;
                if lo & 1 == 0 { Op::Pop } else { Op::Push }
            }
            0xc8..=0xcf => {
                word = op == 0xc9 || op == 0xcb;
                a = match lo {
                    8 => {
                        let n = self.fetch(bus);
                        Mem(0xf0000 | self.sp.wrapping_add(n as u16) as u32)
                    }
                    9 | 13 => self.short(bus),
                    10 => {
                        let n = self.fetch(bus);
                        self.indirect(2, n as u16, seg)
                    }
                    11 | 14 => self.sfr(bus),
                    12 => {
                        let n = self.fetch(bus);
                        self.indirect(3, n as u16, seg)
                    }
                    _ => self.near(bus, seg),
                };
                b = Imm(if word {
                    self.fetchw(bus)
                } else {
                    self.fetch(bus) as u16
                });
                Op::Mov
            }
            0xd0..=0xd5 | 0xe0..=0xe7 | 0xf0..=0xf7 => {
                word = lo >= 6;
                a = match lo {
                    0..=3 => Reg(lo),
                    4 => self.short(bus),
                    5 => self.near(bus, seg),
                    _ => Reg((lo & 1) * 2),
                };
                if hi == 13 {
                    Op::Alu(4)
                } else {
                    b = Imm(if hi == 14 { 1 } else { 0 });
                    Op::Mov
                }
            }
            0xd6 => Op::Mul,
            0xd7 => Op::Ret(false),
            0xd8 | 0xd9 | 0xe8 | 0xe9 | 0xf8 | 0xf9 | 0xda | 0xdb | 0xea | 0xeb | 0xfa | 0xfb => {
                word = lo >= 10;
                a = Reg(if word {
                    (hi - 12) * 2
                } else {
                    match hi {
                        13 => 0,
                        14 => 3,
                        _ => 2,
                    }
                });
                b = if lo & 1 == 0 {
                    self.short(bus)
                } else {
                    self.near(bus, seg)
                };
                Op::Mov
            }
            0xdc..=0xdf => {
                b = Imm(self.fetch(bus) as u16);
                Op::Branch(lo - 12)
            }
            0xec..=0xef | 0xfc..=0xfe => {
                let target = match lo {
                    12 => {
                        let v = self.fetchw(bus) as u32;
                        v | (self.fetch(bus) as u32 & 15) << 16
                    }
                    13 => self.fetchw(bus) as u32,
                    14 => {
                        let d = self.fetchw(bus) as i16;
                        self.pc.wrapping_add_signed(d as i32) & 0xfffff
                    }
                    _ => {
                        let d = self.fetch(bus) as i8;
                        self.pc.wrapping_add_signed(d as i32) & 0xfffff
                    }
                };
                // Absolute targets are carried separately from the 16-bit operand.
                a = Mem(target);
                if hi == 15 { Op::Call } else { Op::Branch(7) }
            }
            0x09 | 0x18 | 0x19 | 0x28 | 0x29 | 0x38 | 0x39 | 0x48 | 0x49 | 0x58 | 0x59 | 0x68
            | 0x69 | 0x78 | 0x79 => {
                let base = self.fetchw(bus);
                let index = match op {
                    0x09 | 0x18 | 0x19 | 0x58 | 0x59 => self.reg(3) as u16,
                    0x28 | 0x29 | 0x38 | 0x68 | 0x69 => self.reg(2) as u16,
                    _ => self.pair(1),
                };
                word = hi >= 5;
                let mem = Mem(seg | base.wrapping_add(index) as u32);
                a = Reg(if word { 0 } else { 1 });
                if matches!(op, 0x19 | 0x38 | 0x39) {
                    a = mem;
                    b = Imm(self.fetch(bus) as u16)
                } else if lo == 8 {
                    b = a;
                    a = mem
                } else {
                    b = mem
                };
                Op::Mov
            }
            0x61 => {
                let sub = self.fetch(bus);
                let sh = sub >> 4;
                let sl = sub & 15;
                match sub {
                    0x09 | 0x29 | 0x49 | 0x59 | 0x69 | 0x79 | 0x89 => {
                        let n = self.fetch(bus);
                        let mem = self.indirect(3, n as u16, seg);
                        if sh <= 4 {
                            a = Reg(0);
                            b = mem;
                            word = true;
                            Op::Alu(sh)
                        } else {
                            a = mem;
                            word = sh >= 7;
                            Op::Inc(sh == 6 || sh == 8)
                        }
                    }
                    0x8a..=0x8f => {
                        b = Reg(sl - 8);
                        Op::Xch
                    }
                    0xb8 => {
                        a = Mem(0xffffd);
                        b = self.short(bus);
                        Op::Mov
                    }
                    0xc9 | 0xe9 | 0xd9 | 0xf9 => {
                        let mem =
                            self.indirect(3, self.reg(if sh < 14 { 3 } else { 2 }) as u16, seg);
                        if sh & 1 == 0 {
                            b = mem
                        } else {
                            b = a;
                            a = mem
                        };
                        Op::Mov
                    }
                    0xca | 0xda | 0xea | 0xfa => {
                        a = Mem(((self.cs as u32) << 16) | self.pair(sh - 12) as u32);
                        Op::Call
                    }
                    0xcb => {
                        a = Mem(((self.cs as u32) << 16) | self.pair(0) as u32);
                        Op::Branch(7)
                    }
                    0xfc | 0xec => Op::Ret(true),
                    0xcd => {
                        a = Mem(0xffffa);
                        word = true;
                        Op::Pop
                    }
                    0xdd => {
                        a = Mem(0xffffa);
                        word = true;
                        Op::Push
                    }
                    0xcf | 0xdf | 0xef | 0xff => Op::Bank(sh - 12),
                    0xc8 | 0xd8 | 0xe8 | 0xf8 => Op::Skip(match sh {
                        12 => 0,
                        13 => 2,
                        14 => 1,
                        _ => 3,
                    }),
                    0xe3 | 0xf3 => Op::Skip(sh - 10),
                    0xc3 | 0xd3 => {
                        b = Imm(self.fetch(bus) as u16);
                        Op::Branch(sh - 8)
                    }
                    0xdb | 0xeb | 0xfb | 0xdc | 0xee | 0xfe => {
                        word = sl == 14;
                        a = Reg(if sub == 0xfe {
                            2
                        } else if word {
                            0
                        } else {
                            1
                        });
                        Op::Rotate(match sub {
                            0xdb => 0,
                            0xeb => 1,
                            0xfb => 2,
                            _ => 3,
                        })
                    }
                    0xed | 0xfd => Op::Sleep,
                    _ if sh < 8 => {
                        if sl < 8 {
                            a = Reg(sl);
                            b = Reg(1)
                        } else {
                            b = Reg(sl - 8)
                        };
                        Op::Alu(sh)
                    }
                    _ if sl == 0 || sl == 2 => {
                        b = self.indirect(3, self.reg(if sl == 0 { 3 } else { 2 }) as u16, seg);
                        Op::Alu(sh - 8)
                    }
                    _ => return Err(0x6100 | sub as u16),
                }
            }
            0x71 => {
                let sub = self.fetch(bus);
                let bit = (sub >> 4) & 7;
                let sl = sub & 15;
                if matches!(sub, 0x80 | 0x88 | 0xc0) {
                    // Dedicated CY instructions do not hold interrupts like
                    // the explicit PSW.bit forms do (§21.4.5).
                    Op::Carry(sub)
                } else {
                    a = if sl == 0 || sl == 8 {
                        self.near(bus, seg)
                    } else if sub & 128 == 0 {
                        if sl < 8 {
                            self.short(bus)
                        } else {
                            self.sfr(bus)
                        }
                    } else if sl < 8 {
                        self.indirect(3, 0, seg)
                    } else {
                        Reg(1)
                    };
                    Op::Bit(
                        match sl {
                            0 | 2 | 10 => 2,
                            3 | 8 | 11 => 3,
                            1 | 9 => 1,
                            4 | 12 => 4,
                            5 | 13 => 5,
                            6 | 14 => 6,
                            7 | 15 => 7,
                            _ => return Err(0x7100 | sub as u16),
                        },
                        bit,
                    )
                }
            }
            0x31 => {
                let sub = self.fetch(bus);
                let sh = sub >> 4;
                let sl = sub & 15;
                if sl >= 7 && sh != 0 {
                    word = sl >= 12;
                    a = Reg(match sl {
                        7 => 2,
                        8 => 3,
                        12 => 2,
                        13..=15 => 0,
                        _ => 1,
                    });
                    Op::Shift(
                        match sl {
                            7 | 8 | 9 | 12 | 13 => 0,
                            10 | 14 => 1,
                            _ => 2,
                        },
                        sh,
                    )
                } else if sl <= 5 {
                    a = if sl & 1 != 0 {
                        if sub & 128 == 0 {
                            Reg(1)
                        } else {
                            self.indirect(3, 0, seg)
                        }
                    } else if sub & 128 == 0 {
                        self.short(bus)
                    } else {
                        self.sfr(bus)
                    };
                    let d = self.fetch(bus) as i8;
                    Op::BitBranch(sl / 2, sh & 7, d)
                } else {
                    return Err(0x3100 | sub as u16);
                }
            }
            _ if hi < 8 && lo >= 10 => {
                b = match lo {
                    10 => {
                        a = self.short(bus);
                        Imm(self.fetch(bus) as u16)
                    }
                    11 => self.short(bus),
                    12 => Imm(self.fetch(bus) as u16),
                    13 => self.indirect(3, 0, seg),
                    14 => {
                        let n = self.fetch(bus);
                        self.indirect(3, n as u16, seg)
                    }
                    _ => self.near(bus, seg),
                };
                Op::Alu(hi)
            }
            _ => return Err(op as u16),
        };
        Ok(Ins::new(action, a, b, word))
    }
    fn flag(&mut self, mask: u8, on: bool) {
        self.psw = (self.psw & !mask) | if on { mask } else { 0 };
    }
    pub fn step(&mut self, bus: &mut impl Bus) {
        if self.fault.is_some() || self.sleeping {
            return;
        }
        let pc = self.pc;
        let ins = match self.decode(bus) {
            Ok(i) => i,
            Err(opcode) => {
                self.fault = Some(Fault { pc, opcode });
                self.pc = pc;
                return;
            }
        };
        self.instructions += 1;
        self.inhibit = self.inhibit.saturating_sub(1);
        let Ins { op, a, b, word } = ins;
        let mask = if word { 65535u32 } else { 255 };
        match op {
            Op::Nop => {}
            Op::Sleep => self.sleeping = true,
            Op::Mov => {
                let v = self.get(bus, b, word);
                // S3 extended multiply encoding CE FB 01 (table5-8, p103).
                if matches!(a, Mem(0xffffb)) && v == 1 {
                    self.inhibit = 1; // MULHU, G14 §21.4.5.
                    let product = self.pair(0) as u32 * self.pair(1) as u32;
                    self.set_pair(0, product as u16);
                    self.set_pair(1, (product >> 16) as u16);
                } else if matches!(a, Mem(0xffffb)) && v == 11 {
                    let x = self.pair(0) as u32 | (self.pair(1) as u32) << 16;
                    let y = self.pair(2) as u32 | (self.pair(3) as u32) << 16;
                    let (q, r) = if y == 0 {
                        (u32::MAX, x)
                    } else {
                        (x / y, x % y)
                    };
                    self.set_pair(0, q as u16);
                    self.set_pair(1, (q >> 16) as u16);
                    self.set_pair(2, r as u16);
                    self.set_pair(3, (r >> 16) as u16);
                } else if matches!(a, Mem(0xffffb)) {
                    self.fault = Some(Fault { pc, opcode: 0xcefb });
                } else {
                    self.put(bus, a, word, v)
                }
            }
            Op::Xch => {
                let x = self.get(bus, a, word);
                let y = self.get(bus, b, word);
                self.put(bus, a, word, y);
                self.put(bus, b, word, x)
            }
            Op::Alu(kind) => {
                let x = self.get(bus, a, word) as u32;
                let y = self.get(bus, b, word) as u32;
                let carry = if kind == 1 || kind == 3 {
                    u32::from(self.psw & CY != 0)
                } else {
                    0
                };
                let v = match kind {
                    0 | 1 | 8 => x.wrapping_add(y + carry),
                    2 | 3 | 4 | 9 => x.wrapping_sub(y + carry),
                    5 => x & y,
                    6 => x | y,
                    _ => x ^ y,
                };
                if kind < 8 {
                    self.flag(Z, v & mask == 0);
                    if kind <= 4 {
                        self.flag(CY, if kind <= 1 { v > mask } else { x < y + carry });
                        self.flag(
                            AC,
                            if kind <= 1 {
                                (x & 15) + (y & 15) + carry > 15
                            } else {
                                (x & 15) < (y & 15) + carry
                            },
                        );
                    }
                }
                if kind != 4 {
                    self.put(bus, a, word, (v & mask) as u16)
                }
            }
            Op::Inc(down) => {
                let x = self.get(bus, a, word);
                let v = if down {
                    x.wrapping_sub(1)
                } else {
                    x.wrapping_add(1)
                };
                if !word {
                    self.flag(Z, v as u8 == 0);
                    self.flag(AC, if down { x & 15 == 0 } else { x & 15 == 15 });
                }
                self.put(bus, a, word, v)
            }
            Op::Push => {
                let v = if matches!(a, Mem(0xffffa)) {
                    (self.psw as u32) << 8
                } else {
                    self.get(bus, a, true) as u32
                };
                self.push(bus, v, 2)
            }
            Op::Pop => {
                let v = self.pop(bus, 2) as u16;
                if matches!(a, Mem(0xffffa)) {
                    self.psw = (v >> 8) as u8;
                    self.inhibit = 1;
                } else {
                    self.put(bus, a, true, v)
                }
            }
            Op::Call => {
                self.push(bus, self.pc, 4);
                if let Mem(target) = a {
                    self.pc = target;
                }
            }
            Op::Ret(irq) => {
                let v = self.pop(bus, 4);
                self.pc = v & 0xfffff;
                if irq {
                    self.psw = (v >> 24) as u8;
                    self.inhibit = 1;
                }
            }
            Op::Branch(c) => {
                if self.cond(c) {
                    if let Mem(target) = a {
                        self.pc = target
                    } else {
                        let d = self.get(bus, b, false) as u8 as i8;
                        self.pc = self.pc.wrapping_add_signed(d as i32) & 0xfffff;
                    }
                }
            }
            Op::Skip(c) => {
                self.inhibit = 1;
                if self.cond(c)
                    && let Err(opcode) = self.decode(bus) {
                    self.fault = Some(Fault {
                        pc: self.pc,
                        opcode,
                    });
                }
            }
            Op::Bit(kind, bit) => {
                let v = self.get(bus, a, false) as u8;
                let set = v & (1 << bit) != 0;
                let cy = self.psw & CY != 0;
                match kind {
                    1 | 2 | 3 | 8 => {
                        let on = match kind {
                            1 => cy,
                            2 => true,
                            3 => false,
                            _ => !set,
                        };
                        self.put(
                            bus,
                            a,
                            false,
                            ((v & !(1 << bit)) | if on { 1 << bit } else { 0 }) as u16,
                        )
                    }
                    _ => self.flag(
                        CY,
                        match kind {
                            4 => set,
                            5 => cy && set,
                            6 => cy || set,
                            _ => cy ^ set,
                        },
                    ),
                }
            }
            Op::Carry(kind) => self.flag(
                CY,
                match kind {
                    0x80 => true,
                    0x88 => false,
                    _ => self.psw & CY == 0,
                },
            ),
            Op::BitBranch(kind, bit, d) => {
                if kind == 0 && matches!(a, Mem(0xffffa)) {
                    self.inhibit = 1; // BTCLR PSW.bit holds even if not taken.
                }
                let v = self.get(bus, a, false);
                let set = v & (1 << bit) != 0;
                if (kind == 2 && !set) || (kind != 2 && set) {
                    if kind == 0 {
                        self.put(bus, a, false, v & !(1 << bit));
                    }
                    self.pc = self.pc.wrapping_add_signed(d as i32) & 0xfffff;
                }
            }
            Op::Shift(kind, n) => {
                let mut v = self.get(bus, a, word) as u32;
                for _ in 0..n {
                    self.flag(
                        CY,
                        if kind == 0 {
                            v & (if word { 0x8000 } else { 0x80 }) != 0
                        } else {
                            v & 1 != 0
                        },
                    );
                    v = match kind {
                        0 => (v << 1) & mask,
                        1 => v >> 1,
                        _ => {
                            ((if word {
                                v as u16 as i16 as i32
                            } else {
                                v as u8 as i8 as i32
                            }) >> 1) as u32
                                & mask
                        }
                    };
                }
                self.put(bus, a, word, v as u16)
            }
            Op::Rotate(kind) => {
                let v = self.get(bus, a, word) as u32;
                let high = if word { 0x8000 } else { 0x80 };
                let old = self.psw & CY != 0;
                let out = if kind == 0 || kind == 2 {
                    v & 1 != 0
                } else {
                    v & high != 0
                };
                let v = if kind == 0 || kind == 2 {
                    v >> 1
                        | if if kind == 0 { out } else { old } {
                            high
                        } else {
                            0
                        }
                } else {
                    (v << 1) & mask | u32::from(if kind == 1 { out } else { old })
                };
                self.flag(CY, out);
                self.put(bus, a, word, v as u16)
            }
            Op::Bank(n) => self.psw = (self.psw & !0x28) | ((n & 1) << 3) | ((n & 2) << 4),
            Op::Mul => self.set_pair(0, self.reg(0) as u16 * self.reg(1) as u16),
        }
    }
}
