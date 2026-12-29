//! The decoded instruction and the ARM/Thumb-2 helpers common to both
//! decoders: register packing, data-processing handler selection and the
//! VFP transfer forms. `arm.rs` and `thumb.rs` build an [`Op`] per
//! instruction; `memo.rs` runs it directly, one per fetched halfword.
use crate::alu::{self, shift_c};
use crate::{Bus, Cpu, Res};

pub(crate) type Handler = fn(&mut Cpu, &mut dyn Bus, &Op) -> Res<()>;
pub(crate) const END: u8 = 1;
pub(crate) const KEEP_C: u8 = 4;
pub(crate) const SET_C: u8 = 8;
const IMPLICIT_S: u8 = 16;
/// `fast` is a specialised handler (crate::memo).
pub(crate) const FAST: u8 = 32;

pub(crate) mod fp {
    pub const RAW: u8 = 0;
    pub const CORE: u8 = 1;
    pub const MUL: u8 = 2;
    pub const ADD: u8 = 3;
    pub const DIV: u8 = 4;
    pub const FROM_INT: u8 = 5;
    pub const TO_INT: u8 = 6;
    pub const MEMORY: u8 = 7;
}

/// 32 bytes on a 64-bit host. The handler already selects the operation,
/// flag policy and operand kind; immediates and shifts are expanded once.
#[derive(Clone, Copy)]
pub(crate) struct Op {
    pub run: Handler,
    /// Direct dispatch's handler (crate::memo): a specialised one when the
    /// decoder set FAST, otherwise filled in with the generic wrapper.
    pub fast: crate::memo::Fast,
    pub raw: u32,
    pub imm: u32,
    pub regs: u16,
    pub cond: u16,
    pub len: u8,
    pub flags: u8,
    pub shift: u8,
    pub amount: u8,
}

impl Op {
    pub fn new(raw: u32, len: u8, end: bool, run: Handler) -> Self {
        Self {
            run,
            fast: crate::memo::generic_arm,
            raw,
            imm: 0,
            regs: 0,
            cond: u16::MAX,
            len,
            flags: if end { END } else { 0 },
            shift: 0,
            amount: 0,
        }
    }
    pub(crate) fn rn(&self) -> usize {
        (self.regs & 15) as usize
    }
    pub(crate) fn rd(&self) -> usize {
        ((self.regs >> 4) & 15) as usize
    }
    pub(crate) fn rm(&self) -> usize {
        ((self.regs >> 8) & 15) as usize
    }
    pub fn registers(&mut self, rn: usize, rd: usize, rm: usize) {
        self.regs = (rn | rd << 4 | rm << 8) as u16;
    }
    pub fn immediate(&mut self, value: u32, keep_carry: bool) {
        self.imm = value;
        self.flags |= if keep_carry {
            KEEP_C
        } else if value >> 31 != 0 {
            SET_C
        } else {
            0
        };
    }
    /// Use `fast` for direct dispatch, when it is one.
    pub fn fast(&mut self, fast: Option<crate::memo::Fast>) {
        if let Some(f) = fast {
            self.fast = f;
            self.flags |= FAST;
        }
    }
    pub fn implicit_flags(&mut self) {
        self.flags |= IMPLICIT_S;
    }
    pub fn with_offset(mut self, offset: u32) -> Self {
        self.imm = offset;
        self
    }
}

impl Cpu {
    pub(crate) fn decode_vfp(i: u32) -> Op {
        let mut d = Op::new(i, 4, false, |c, mut b, d| c.vfp_decoded(&mut b, d));
        let dbl = (i >> 8) & 1 != 0;
        let (vd, vn, vm) = Self::vregs(i, dbl);
        d.amount = dbl as u8;
        let top = (i >> 24) & 15;
        if top == 14 && i & 16 == 0 {
            let opc1 = ((i >> 20) & 3) | ((i >> 21) & 4);
            let neg = (i >> 6) & 1 != 0;
            d.imm = (vd | vn << 5 | vm << 10) as u32;
            d.amount |= (neg as u8) << 1;
            d.shift = match opc1 {
                2 => fp::MUL,
                3 => fp::ADD,
                4 if !neg => fp::DIV,
                _ => fp::RAW,
            };
            if opc1 == 7 && (i >> 6) & 1 != 0 {
                let opc2 = (i >> 16) & 15;
                let (sd, _, sm) = Self::vregs(i, false);
                if opc2 == 8 {
                    d.shift = fp::FROM_INT;
                    d.imm = (vd | sm << 5) as u32;
                    d.amount = dbl as u8 | (((i >> 7) & 1 == 0) as u8) << 1;
                } else if opc2 == 12 || opc2 == 13 {
                    d.shift = fp::TO_INT;
                    d.imm = (sd | vm << 5) as u32;
                    d.amount = dbl as u8 | ((opc2 == 12) as u8) << 1 | (((i >> 7) & 1) as u8) << 2;
                }
            }
        } else if top == 14 && (i >> 8) & 1 == 0 && (i >> 21) & 7 == 0 && (i >> 12) & 15 != 15 {
            // Rt = PC is UNDEFINED here (vfp_transfer), not a branch.
            d.shift = fp::CORE;
            d.regs = ((i >> 12) & 15) as u16;
            d.imm = vn as u32;
            d.amount = (((i >> 20) & 1) as u8) << 1;
        } else if top != 14 && (i >> 20) & 0x12 == 0x10 {
            d.shift = fp::MEMORY;
            d.regs = ((i >> 16) & 15) as u16;
            d.imm = vd as u32 | ((i & 0xff) << 2) << 5;
            d.amount = dbl as u8 | (((i >> 20) & 1) as u8) << 1 | (((i >> 23) & 1) as u8) << 2;
        }
        d
    }
}

fn dp_imm<const OP: u32, const S: bool>(cpu: &mut Cpu, _: &mut dyn Bus, d: &Op) -> Res<()> {
    let carry = if d.flags & KEEP_C != 0 {
        cpu.carry()
    } else {
        d.flags & SET_C != 0
    };
    cpu.dp(
        OP,
        S && (d.flags & IMPLICIT_S == 0 || !cpu.exec_it),
        d.rd(),
        cpu.r[d.rn()],
        d.imm,
        carry,
    );
    Ok(())
}

fn dp_reg<const OP: u32, const S: bool>(cpu: &mut Cpu, _: &mut dyn Bus, d: &Op) -> Res<()> {
    cpu.dp(
        OP,
        S && (d.flags & IMPLICIT_S == 0 || !cpu.exec_it),
        d.rd(),
        cpu.r[d.rn()],
        cpu.r[d.rm()],
        cpu.carry(),
    );
    Ok(())
}

fn dp_shift<const OP: u32, const S: bool>(cpu: &mut Cpu, _: &mut dyn Bus, d: &Op) -> Res<()> {
    let (value, carry) = shift_c(cpu.r[d.rm()], d.shift as u32, d.amount as u32, cpu.carry());
    cpu.dp(
        OP,
        S && (d.flags & IMPLICIT_S == 0 || !cpu.exec_it),
        d.rd(),
        cpu.r[d.rn()],
        value,
        carry,
    );
    Ok(())
}

macro_rules! table {
    ($handler:ident, $s:expr) => {
        [
            $handler::<0, $s>,
            $handler::<1, $s>,
            $handler::<2, $s>,
            $handler::<3, $s>,
            $handler::<4, $s>,
            $handler::<5, $s>,
            $handler::<6, $s>,
            $handler::<7, $s>,
            $handler::<8, $s>,
            $handler::<9, $s>,
            $handler::<10, $s>,
            $handler::<11, $s>,
            $handler::<12, $s>,
            $handler::<13, $s>,
            $handler::<14, $s>,
            $handler::<15, $s>,
            $handler::<16, $s>,
        ]
    };
}

pub(crate) fn dp_handler(op: u32, set_flags: bool, kind: u32) -> Handler {
    const IMM: [[Handler; 17]; 2] = [table!(dp_imm, false), table!(dp_imm, true)];
    const REG: [[Handler; 17]; 2] = [table!(dp_reg, false), table!(dp_reg, true)];
    const SHIFT: [[Handler; 17]; 2] = [table!(dp_shift, false), table!(dp_shift, true)];
    match kind {
        0 => IMM[set_flags as usize][op as usize],
        1 => REG[set_flags as usize][op as usize],
        _ => SHIFT[set_flags as usize][op as usize],
    }
}

pub(crate) fn thumb_dp_op(op: u32, s: bool, rn: usize, rd: usize) -> Option<u32> {
    let mut op = match op {
        0 => alu::AND,
        1 => alu::BIC,
        2 => alu::ORR,
        3 => alu::ORN,
        4 => alu::EOR,
        8 => alu::ADD,
        10 => alu::ADC,
        11 => alu::SBC,
        13 => alu::SUB,
        14 => alu::RSB,
        _ => return None,
    };
    if rd == 15 && s {
        op = match op {
            alu::AND => alu::TST,
            alu::EOR => alu::TEQ,
            alu::ADD => alu::CMN,
            alu::SUB => alu::CMP,
            _ => op,
        };
    }
    if rn == 15 {
        op = match op {
            alu::ORR => alu::MOV,
            alu::ORN => alu::MVN,
            _ => op,
        };
    }
    Some(op)
}
