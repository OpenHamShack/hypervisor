use crate::{Bus, Fault};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Size {
    B,
    W,
    L,
    Ub,
    Uw,
}
impl Size {
    pub const fn bytes(self) -> u32 {
        match self {
            Self::B | Self::Ub => 1,
            Self::W | Self::Uw => 2,
            Self::L => 4,
        }
    }
    pub(crate) fn extend(self, v: u32) -> u32 {
        match self {
            Self::B => v as i8 as i32 as u32,
            Self::W => v as i16 as i32 as u32,
            Self::Ub => v & 255,
            Self::Uw => v & 65535,
            Self::L => v,
        }
    }
    fn encoded(v: u8) -> Option<Self> {
        match v {
            0 => Some(Self::B),
            1 => Some(Self::W),
            2 => Some(Self::L),
            _ => None,
        }
    }
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Operand {
    None,
    Reg(u8),
    Imm(u32),
    Control(u8),
    /// index == 16: no index. update = -1: predecrement; +1: postincrement.
    Mem {
        base: u8,
        index: u8,
        disp: u32,
        size: Size,
        update: i8,
    },
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Op {
    Undefined,
    Nop,
    Abs,
    Adc,
    Add,
    And,
    Bclr,
    Branch,
    Bm,
    Bnot,
    Brk,
    Bset,
    Bsr,
    Btst,
    Clrpsw,
    Cmp,
    Div,
    Divu,
    Emul,
    Emulu,
    Fadd,
    Fcmp,
    Fdiv,
    Fmul,
    Fsub,
    Ftoi,
    Int,
    Itof,
    Jmp,
    Jsr,
    Machi,
    Maclo,
    Max,
    Min,
    Mov,
    Mul,
    Mulhi,
    Mullo,
    Mvfachi,
    Mvfacmi,
    Mvtachi,
    Mvtaclo,
    Mvtc,
    Mvtipl,
    Neg,
    Not,
    Or,
    Pop,
    Popc,
    Popm,
    Push,
    Pushc,
    Pushm,
    Racw,
    Revl,
    Revw,
    Rmpa,
    Rolc,
    Rorc,
    Rotl,
    Rotr,
    Round,
    Rte,
    Rtfi,
    Rts,
    Rtsd,
    Sat,
    Satr,
    Sbb,
    Sc,
    Scmpu,
    Setpsw,
    Shar,
    Shll,
    Shlr,
    Smovb,
    Smovf,
    Smovu,
    Sstr,
    Stnz,
    Stz,
    Sub,
    Suntil,
    Swhile,
    Tst,
    Wait,
    Xchg,
    Xor,
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Instruction {
    pub op: Op,
    pub a: Operand,
    pub b: Operand,
    pub c: Operand,
    pub len: u8,
}
impl Instruction {
    pub(crate) const EMPTY: Self = Self {
        op: Op::Undefined,
        a: Operand::None,
        b: Operand::None,
        c: Operand::None,
        len: 0,
    };
}
struct Reader<'a, B> {
    bus: &'a B,
    pc: u32,
    at: u8,
}
impl<B: Bus> Reader<'_, B> {
    fn byte(&mut self) -> Result<u8, Fault> {
        // Instruction order is always little endian; a big-endian data
        // arrangement puts each longword's low lane at the high address.
        let address = self.pc.wrapping_add(self.at as u32) ^ if B::LITTLE_ENDIAN { 0 } else { 3 };
        let v = self.bus.peek8(address).ok_or(Fault::Fetch {
            pc: self.pc,
            address,
        })?;
        self.at += 1;
        Ok(v)
    }
    fn imm(&mut self, bytes: u8, signed: bool) -> Result<u32, Fault> {
        let mut v = 0;
        for i in 0..bytes {
            v |= (self.byte()? as u32) << (i * 8);
        }
        Ok(if signed && bytes < 4 {
            ((v << (32 - bytes * 8)) as i32 >> (32 - bytes * 8)) as u32
        } else {
            v
        })
    }
    fn variable(&mut self, li: u8) -> Result<u32, Fault> {
        self.imm(if li == 0 { 4 } else { li }, true)
    }
    fn mem(&mut self, base: u8, ld: u8, size: Size) -> Result<Operand, Fault> {
        if ld == 3 {
            return Ok(Operand::Reg(base));
        }
        Ok(memory(
            base,
            self.imm(ld, false)?.wrapping_mul(size.bytes()),
            size,
        ))
    }
}
fn memory(base: u8, disp: u32, size: Size) -> Operand {
    Operand::Mem {
        base,
        index: 16,
        disp,
        size,
        update: 0,
    }
}
fn basic(n: u8) -> Option<Op> {
    Some(match n {
        0 => Op::Sub,
        1 => Op::Cmp,
        2 => Op::Add,
        3 => Op::Mul,
        4 => Op::And,
        5 => Op::Or,
        _ => return None,
    })
}
fn extended(n: u8) -> Option<Op> {
    Some(match n {
        0 => Op::Sbb,
        2 => Op::Adc,
        4 => Op::Max,
        5 => Op::Min,
        6 => Op::Emul,
        7 => Op::Emulu,
        8 => Op::Div,
        9 => Op::Divu,
        12 => Op::Tst,
        13 => Op::Xor,
        14 => Op::Stz,
        15 => Op::Stnz,
        16 => Op::Xchg,
        17 => Op::Itof,
        32 => Op::Fsub,
        33 => Op::Fcmp,
        34 => Op::Fadd,
        35 => Op::Fmul,
        36 => Op::Fdiv,
        37 => Op::Ftoi,
        38 => Op::Round,
        _ => return None,
    })
}
fn valid_control(n: u8) -> bool {
    matches!(n, 0 | 1 | 2 | 3 | 8 | 9 | 10 | 11 | 12)
}

/// Decode logical instruction bytes fetched from physical address `(PC+i)^3`.
/// Displacements/immediates are assembled least-significant encoded byte first.
/// Undefined/reserved encodings are explicit instructions, never silent NOPs.
pub fn decode<B: Bus>(bus: &B, pc: u32) -> Result<Instruction, Fault> {
    use Op::*;
    use Operand::{Control, Imm, Reg};
    let mut r = Reader { bus, pc, at: 0 };
    let mut d = Instruction::EMPTY;
    let first = r.byte()?;
    let mut arithmetic = |op, a, b| {
        d.op = op;
        d.a = a;
        d.b = b;
        d.c = b;
    };
    match first {
        0x00 => d.op = Brk,
        0x02 => d.op = Rts,
        0x03 => d.op = Nop,
        0x04 | 0x05 | 0x38 | 0x39 => {
            d.op = if first & 1 != 0 { Bsr } else { Branch };
            d.a = Imm(r.imm(if first < 6 { 3 } else { 2 }, true)?);
            d.b = Imm(14);
        }
        0x08..=0x1f => {
            d.op = Branch;
            d.a = Imm(if first & 7 < 3 {
                (first & 7) as u32 + 8
            } else {
                (first & 7) as u32
            });
            d.b = Imm(if first < 0x10 {
                14
            } else {
                (first >> 3 & 1) as u32
            });
        }
        0x20..=0x2e | 0x3a..=0x3b => {
            d.op = Branch;
            d.b = Imm(if first < 0x30 {
                (first & 15) as u32
            } else {
                (first & 1) as u32
            });
            d.a = Imm(r.imm(if first < 0x30 { 1 } else { 2 }, true)?);
        }
        0x3c..=0x3e => {
            let v = r.byte()?;
            let size = Size::encoded(first & 3).unwrap();
            let disp = ((v >> 7) as u32 * 16 + (v & 15) as u32) * size.bytes();
            d.op = Mov;
            d.b = memory(v >> 4 & 7, disp, size);
            d.a = Imm(r.imm(1, false)?);
        }
        0x3f => {
            let v = r.byte()?;
            d.op = Rtsd;
            d.a = Imm(r.imm(1, false)? * 4);
            d.b = Reg(v >> 4);
            d.c = Reg(v & 15);
        }
        0x40..=0x57 => {
            if let Some(op) = basic((first >> 2) & 7) {
                let v = r.byte()?;
                let a = r.mem(v >> 4, first & 3, Size::Ub)?;
                arithmetic(op, a, Reg(v & 15));
            }
        }
        0x58..=0x5f => {
            let v = r.byte()?;
            let size = if first & 4 == 0 { Size::Ub } else { Size::Uw };
            d.op = Mov;
            d.a = r.mem(v >> 4, first & 3, size)?;
            d.b = Reg(v & 15);
            // Register MOVU must zero extend too.
            if let Reg(_) = d.a {
                d.c = Imm(size.bytes());
            }
        }
        0x60..=0x66 => {
            let v = r.byte()?;
            arithmetic(
                if first == 0x66 {
                    Mov
                } else {
                    basic(first & 7).unwrap()
                },
                Imm((v >> 4) as u32),
                Reg(v & 15),
            );
        }
        0x67 => {
            d.op = Rtsd;
            d.a = Imm(r.imm(1, false)? * 4);
        }
        0x68..=0x6d | 0x78..=0x7d => {
            let v = r.byte()?;
            let op = match first >> 1 {
                0x34 => Shlr,
                0x35 => Shar,
                0x36 => Shll,
                0x3c => Bset,
                0x3d => Bclr,
                _ => Btst,
            };
            arithmetic(
                op,
                Imm(((first & 1) as u32 * 16) + (v >> 4) as u32),
                Reg(v & 15),
            );
        }
        0x6e | 0x6f => {
            let v = r.byte()?;
            d.op = if first == 0x6e { Pushm } else { Popm };
            d.a = Reg(v >> 4);
            d.b = Reg(v & 15);
            if v >> 4 == 0 || v >> 4 >= v & 15 {
                d.op = Undefined;
            }
        }
        0x70..=0x73 => {
            let v = r.byte()?;
            let a = r.variable(first & 3)?;
            arithmetic(Add, Imm(a), Reg(v & 15));
            d.c = Reg(v >> 4);
        }
        0x74..=0x77 => {
            let v = r.byte()?;
            match v >> 4 {
                0..=3 => {
                    if let Some(op) = [Some(Cmp), Some(Mul), Some(And), Some(Or)][(v >> 4) as usize]
                    {
                        arithmetic(op, Imm(r.variable(first & 3)?), Reg(v & 15));
                    }
                }
                4 | 5 if first == 0x75 => {
                    arithmetic(
                        if v >> 4 == 4 { Mov } else { Cmp },
                        Imm(r.imm(1, false)?),
                        Reg(v & 15),
                    );
                }
                6 if first == 0x75 && v & 15 == 0 => {
                    d.op = Int;
                    d.a = Imm(r.imm(1, false)?);
                }
                7 if first == 0x75 && v & 15 == 0 => {
                    d.op = Mvtipl;
                    d.a = Imm(r.imm(1, false)?);
                    if let Imm(n) = d.a {
                        if n > 15 {
                            d.op = Undefined;
                        }
                    }
                }
                _ => {}
            }
        }
        0x7e => {
            let v = r.byte()?;
            let reg = Reg(v & 15);
            match v >> 4 {
                0..=5 => arithmetic(
                    [Not, Neg, Abs, Sat, Rorc, Rolc][(v >> 4) as usize],
                    reg,
                    reg,
                ),
                8..=10 => {
                    d.op = Push;
                    d.a = reg;
                    d.c = Imm(1 << ((v >> 4) - 8));
                }
                11 => {
                    d.op = Pop;
                    d.b = reg;
                }
                12 | 14 if valid_control(v & 15) => {
                    d.op = if v >> 4 == 12 { Pushc } else { Popc };
                    d.a = Control(v & 15);
                }
                _ => {}
            }
        }
        0x7f => {
            let v = r.byte()?;
            d.a = Reg(v & 15);
            d.op = match v >> 4 {
                0 => Jmp,
                1 => Jsr,
                4 => Branch,
                5 => Bsr,
                10 => Setpsw,
                11 => Clrpsw,
                _ => Undefined,
            };
            if matches!(d.op, Setpsw | Clrpsw) {
                let bit = match v & 15 {
                    0..=3 => Some(v & 15),
                    8 => Some(16),
                    9 => Some(17),
                    _ => None,
                };
                if let Some(bit) = bit {
                    d.a = Imm(1 << bit);
                } else {
                    d.op = Undefined;
                }
            }
            match v {
                0x80..=0x82 => {
                    d.op = Suntil;
                    d.a = Imm(1 << (v & 3));
                }
                0x83 => d.op = Scmpu,
                0x84..=0x86 => {
                    d.op = Swhile;
                    d.a = Imm(1 << (v & 3));
                }
                0x87 => d.op = Smovu,
                0x88..=0x8a => {
                    d.op = Sstr;
                    d.a = Imm(1 << (v & 3));
                }
                0x8b => d.op = Smovb,
                0x8c..=0x8e => {
                    d.op = Rmpa;
                    d.a = Imm(1 << (v & 3));
                }
                0x8f => d.op = Smovf,
                0x93 => d.op = Satr,
                0x94 => d.op = Rtfi,
                0x95 => d.op = Rte,
                0x96 => d.op = Wait,
                _ => {}
            }
            if matches!(d.op, Branch | Bsr) {
                d.b = Imm(14);
            }
        }
        0x80..=0xbf => {
            let v = r.byte()?;
            let unsigned = first >= 0xb0;
            let size = if unsigned {
                if first & 8 == 0 { Size::Ub } else { Size::Uw }
            } else {
                Size::encoded(first >> 4 & 3).unwrap()
            };
            let disp =
                (((first & 7) as u32) << 2 | ((v >> 6 & 2) | (v >> 3 & 1)) as u32) * size.bytes();
            d.op = Mov;
            if first & 8 != 0 || unsigned {
                d.a = memory(v >> 4 & 7, disp, size);
                d.b = Reg(v & 7);
            } else {
                d.a = Reg(v & 7);
                d.b = memory(v >> 4 & 7, disp, size);
            }
        }
        0xc0..=0xef => {
            let v = r.byte()?;
            let size = Size::encoded(first >> 4 & 3).unwrap();
            let src = first & 3;
            let dest = first >> 2 & 3;
            d.op = Mov;
            d.a = r.mem(v >> 4, src, size)?;
            d.b = r.mem(v & 15, dest, size)?;
            if src == 3 && dest != 3 {
                // Stores encode destination register in high nibble.
                d.a = Reg(v & 15);
                d.b = r_mem_rebase(d.b, v >> 4);
            }
            // When src=dest=3, the register source is sign-extended to 32 bits.
            if src == 3 && dest == 3 {
                d.c = Imm(if size == Size::B {
                    0x101
                } else if size == Size::W {
                    0x102
                } else {
                    4
                });
            }
        }
        0xf0..=0xf7 => {
            let v = r.byte()?;
            let ld = first & 3;
            if first & 4 == 0 || v & 8 == 0 {
                arithmetic(
                    if first & 4 != 0 {
                        Btst
                    } else if v & 8 != 0 {
                        Bclr
                    } else {
                        Bset
                    },
                    Imm((v & 7) as u32),
                    r.mem(v >> 4, ld, Size::Ub)?,
                );
                if ld == 3 {
                    d.op = Undefined;
                }
            } else if let Some(size) = Size::encoded(v & 3) {
                d.op = Push;
                d.a = r.mem(v >> 4, ld, size)?;
            }
        }
        0xf8..=0xfb => {
            let v = r.byte()?;
            if let Some(size) = Size::encoded(v & 3) {
                d.op = Mov;
                d.b = r.mem(v >> 4, first & 3, size)?;
                d.a = Imm(if size == Size::B {
                    r.imm(1, false)?
                } else {
                    r.variable(v >> 2 & 3)?
                });
            }
        }
        0x06 => {
            let v = r.byte()?;
            let size = [Size::B, Size::W, Size::L, Size::Uw][(v >> 6) as usize];
            let group = v >> 2 & 15;
            let op = if group == 8 {
                extended(r.byte()?)
            } else {
                basic(group)
            };
            if let Some(op) = op.filter(|op| {
                if matches!(op, Sbb | Adc) {
                    size == Size::L && v & 3 != 3
                } else {
                    !matches!(
                        op,
                        Stz | Stnz | Fsub | Fcmp | Fadd | Fmul | Fdiv | Ftoi | Round
                    )
                }
            }) {
                let regs = r.byte()?;
                arithmetic(op, r.mem(regs >> 4, v & 3, size)?, Reg(regs & 15));
            }
        }
        0xfc => {
            let v = r.byte()?;
            let regs = r.byte()?;
            let hi = regs >> 4;
            let lo = regs & 15;
            if matches!(v, 0x07 | 0x0f | 0x3b) {
                arithmetic(
                    match v {
                        7 => Neg,
                        15 => Abs,
                        _ => Not,
                    },
                    Reg(hi),
                    Reg(lo),
                );
            } else if v >> 4 == 6 {
                arithmetic(
                    [Bset, Bclr, Btst, Bnot][(v >> 2 & 3) as usize],
                    Reg(lo),
                    r.mem(hi, v & 3, Size::Ub)?,
                );
            } else if v & 0xf0 == 0xd0 {
                if let Some(size) = Size::encoded(v >> 2 & 3) {
                    d.op = Sc;
                    d.a = Imm(lo as u32);
                    d.b = r.mem(hi, v & 3, size)?;
                    if lo >= 14 {
                        d.op = Undefined;
                    }
                }
            } else if v & 0xe0 == 0xe0 {
                d.op = if lo == 15 { Bnot } else { Bm };
                d.a = Imm((v >> 2 & 7) as u32);
                d.b = r.mem(hi, v & 3, Size::Ub)?;
                d.c = Imm(lo as u32);
                if lo == 14 || v & 3 == 3 {
                    d.op = Undefined;
                }
            } else if let Some(op) = extended(v >> 2) {
                if !matches!(op, Stz | Stnz) && (!matches!(op, Sbb | Adc) || v & 3 == 3) {
                    arithmetic(
                        op,
                        r.mem(
                            hi,
                            v & 3,
                            if matches!(
                                op,
                                Sbb | Adc | Fsub | Fcmp | Fadd | Fmul | Fdiv | Ftoi | Round
                            ) {
                                Size::L
                            } else {
                                Size::Ub
                            },
                        )?,
                        Reg(lo),
                    );
                }
            }
        }
        0xfd => {
            let v = r.byte()?;
            let regs = r.byte()?;
            let hi = regs >> 4;
            let lo = regs & 15;
            match v {
                0x00 | 0x01 | 0x04 | 0x05 => {
                    d.op = match v {
                        0 => Mulhi,
                        1 => Mullo,
                        4 => Machi,
                        _ => Maclo,
                    };
                    d.a = Reg(hi);
                    d.b = Reg(lo);
                }
                0x17 if hi <= 1 => {
                    d.op = if hi == 0 { Mvtachi } else { Mvtaclo };
                    d.a = Reg(lo);
                }
                0x18 if regs == 0 || regs == 0x10 => {
                    d.op = Racw;
                    d.a = Imm(if regs == 0 { 1 } else { 2 });
                }
                0x1f if hi == 0 || hi == 2 => {
                    d.op = if hi == 0 { Mvfachi } else { Mvfacmi };
                    d.b = Reg(lo);
                }
                0x20..=0x2e | 0x38..=0x39 | 0x3c..=0x3d => {
                    let unsigned = v & 0x10 != 0;
                    let size = if unsigned {
                        if v & 1 == 0 {
                            Some(Size::Ub)
                        } else {
                            Some(Size::Uw)
                        }
                    } else {
                        Size::encoded(v & 3)
                    };
                    if let Some(size) = size {
                        let ad = v >> 2 & 3;
                        if !unsigned || ad >= 2 {
                            let base = hi;
                            let m = Operand::Mem {
                                base,
                                index: 16,
                                disp: 0,
                                size,
                                update: if ad & 1 == 0 { 1 } else { -1 },
                            };
                            d.op = Mov;
                            if !unsigned && ad < 2 {
                                d.a = Reg(lo);
                                d.b = m;
                            } else {
                                d.a = m;
                                d.b = Reg(lo);
                            }
                        }
                    }
                }
                0x60..=0x6b => match v {
                    0x60..=0x62 | 0x64 | 0x66 => arithmetic(
                        match v {
                            0x60 => Shlr,
                            0x61 => Shar,
                            0x62 => Shll,
                            0x64 => Rotr,
                            _ => Rotl,
                        },
                        Reg(hi),
                        Reg(lo),
                    ),
                    0x65 | 0x67 => {
                        d.op = if v == 0x65 { Revw } else { Revl };
                        d.a = Reg(hi);
                        d.b = Reg(lo);
                    }
                    0x68 if valid_control(lo) => {
                        d.op = Mvtc;
                        d.a = Reg(hi);
                        d.b = Control(lo);
                    }
                    0x6a if valid_control(hi) => {
                        d.op = Mov;
                        d.a = Control(hi);
                        d.b = Reg(lo);
                    }
                    _ => {}
                },
                0x6c..=0x6f => arithmetic(
                    if v & 2 == 0 { Rotr } else { Rotl },
                    Imm(((v & 1) as u32) * 16 + hi as u32),
                    Reg(lo),
                ),
                0x70..=0x7f => {
                    let group = regs >> 4;
                    let li = v >> 2 & 3;
                    if v & 3 == 0 {
                        if let Some(op) = extended(group).filter(|op| !matches!(op, Sbb)) {
                            arithmetic(op, Imm(r.variable(li)?), Reg(lo));
                        }
                    } else if v & 3 == 2 && li == 0 {
                        if let Some(op) = extended(32 + group) {
                            arithmetic(op, Imm(r.imm(4, false)?), Reg(lo));
                        }
                    } else if v & 3 == 3 && hi == 0 && valid_control(lo) {
                        d.op = Mvtc;
                        d.a = Imm(r.variable(li)?);
                        d.b = Control(lo);
                    }
                }
                0x80..=0xdf => {
                    if v >> 5 < 7 {
                        arithmetic(
                            match v >> 5 {
                                4 => Shlr,
                                5 => Shar,
                                _ => Shll,
                            },
                            Imm((v & 31) as u32),
                            Reg(lo),
                        );
                        d.c = Reg(hi);
                    }
                }
                0xe0..=0xff => {
                    d.op = if hi == 15 { Bnot } else { Bm };
                    d.a = Imm((v & 31) as u32);
                    d.b = Reg(lo);
                    d.c = Imm(hi as u32);
                    if hi == 14 {
                        d.op = Undefined;
                    }
                }
                _ => {}
            }
        }
        0xfe => {
            let v = r.byte()?;
            let regs = r.byte()?;
            let sz = if v & 0xe0 == 0xc0 {
                if v & 0x10 == 0 {
                    Some(Size::Ub)
                } else {
                    Some(Size::Uw)
                }
            } else if v & 0x80 == 0 {
                Size::encoded(v >> 4 & 3)
            } else {
                None
            };
            if let Some(size) = sz {
                let m = Operand::Mem {
                    base: regs >> 4,
                    index: v & 15,
                    disp: 0,
                    size,
                    update: 0,
                };
                d.op = Mov;
                if v & 0xc0 != 0 {
                    d.a = m;
                    d.b = Reg(regs & 15);
                } else {
                    d.a = Reg(regs & 15);
                    d.b = m;
                }
            }
        }
        0xff => {
            let v = r.byte()?;
            let regs = r.byte()?;
            if let Some(op) = basic(v >> 4) {
                arithmetic(op, Reg(regs >> 4), Reg(v & 15));
                d.c = Reg(regs & 15);
            }
        }
        _ => {}
    }
    if matches!(d.op, Emul | Emulu) && matches!(d.b, Reg(15)) {
        d.op = Undefined;
    }
    if d.op == Mvtc && d.b == Control(1) {
        d.op = Undefined;
    }
    if d.op == Popc && d.a == Control(1) {
        d.op = Undefined;
    }
    if d.op == Rtsd {
        if let (Reg(a), Reg(b)) = (d.b, d.c) {
            if a == 0 || a > b {
                d.op = Undefined;
            }
        }
    }
    d.len = r.at;
    Ok(d)
}
fn r_mem_rebase(op: Operand, base: u8) -> Operand {
    match op {
        Operand::Mem {
            index,
            disp,
            size,
            update,
            ..
        } => Operand::Mem {
            base,
            index,
            disp,
            size,
            update,
        },
        _ => op,
    }
}
