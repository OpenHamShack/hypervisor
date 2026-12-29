//! The integer pseudocode helpers both instruction sets share (DDI 0406C
//! A2.2 and the A8 operation descriptions): shifts with carry-out, the adder,
//! immediate expansion, saturation, and the data-processing operations.
use crate::{mmu, Bus, Cpu, Res};

pub(crate) const LSL: u32 = 0;
pub(crate) const LSR: u32 = 1;
pub(crate) const ASR: u32 = 2;
pub(crate) const ROR: u32 = 3;
pub(crate) const RRX: u32 = 4;

/// Shift_C for any amount, as the register-shifted forms need (amount is
/// Rs[7:0]); zero leaves value and carry alone.
#[inline(always)]
pub(crate) fn shift_c(v: u32, ty: u32, n: u32, c: bool) -> (u32, bool) {
    if n == 0 && ty != RRX {
        return (v, c);
    }
    match ty {
        LSL => match n {
            1..=31 => (v << n, (v >> (32 - n)) & 1 != 0),
            32 => (0, v & 1 != 0),
            _ => (0, false),
        },
        LSR => match n {
            1..=31 => (v >> n, (v >> (n - 1)) & 1 != 0),
            32 => (0, v >> 31 != 0),
            _ => (0, false),
        },
        ASR => {
            if n >= 32 {
                let s = (v as i32 >> 31) as u32;
                (s, s & 1 != 0)
            } else {
                (((v as i32) >> n) as u32, (v >> (n - 1)) & 1 != 0)
            }
        }
        ROR => {
            let m = n & 31;
            let r = v.rotate_right(m);
            (r, r >> 31 != 0)
        }
        _ => ((c as u32) << 31 | v >> 1, v & 1 != 0),
    }
}

/// DecodeImmShift: the five-bit immediate forms, where 0 means 32 for
/// LSR/ASR and RRX for ROR.
#[inline(always)]
pub(crate) fn imm_shift(ty: u32, imm5: u32) -> (u32, u32) {
    match ty {
        LSL => (LSL, imm5),
        LSR | ASR => (ty, if imm5 == 0 { 32 } else { imm5 }),
        _ => {
            if imm5 == 0 { (RRX, 1) } else { (ROR, imm5) }
        }
    }
}

#[inline(always)]
pub(crate) fn shift(v: u32, ty: u32, n: u32, c: bool) -> u32 {
    shift_c(v, ty, n, c).0
}

/// AddWithCarry: result, carry out, overflow.
#[inline(always)]
pub(crate) fn adc(x: u32, y: u32, c: bool) -> (u32, bool, bool) {
    let (s1, c1) = x.overflowing_add(y);
    let (s, c2) = s1.overflowing_add(c as u32);
    let v = ((x ^ s) & (y ^ s)) >> 31 != 0;
    (s, c1 | c2, v)
}

/// ARMExpandImm_C.
#[inline(always)]
pub(crate) fn arm_imm(imm12: u32, c: bool) -> (u32, bool) {
    let rot = (imm12 >> 8) * 2;
    let v = (imm12 & 0xff).rotate_right(rot);
    (v, if rot == 0 { c } else { v >> 31 != 0 })
}

/// ThumbExpandImm_C.
#[inline(always)]
pub(crate) fn thumb_imm(imm12: u32, c: bool) -> (u32, bool) {
    let b = imm12 & 0xff;
    if imm12 >> 10 == 0 {
        let v = match (imm12 >> 8) & 3 {
            0 => b,
            1 => b << 16 | b,
            2 => b << 24 | b << 8,
            _ => b * 0x0101_0101,
        };
        (v, c)
    } else {
        let v = (0x80 | (imm12 & 0x7f)).rotate_right(imm12 >> 7);
        (v, v >> 31 != 0)
    }
}

/// SignedSatQ to `n` bits (1..=32).
#[inline(always)]
pub(crate) fn ssat(v: i64, n: u32) -> (u32, bool) {
    let max = (1i64 << (n - 1)) - 1;
    let min = -(1i64 << (n - 1));
    if v > max {
        (max as u32, true)
    } else if v < min {
        (min as u32, true)
    } else {
        (v as u32, false)
    }
}

/// UnsignedSatQ to `n` bits (0..=31).
#[inline(always)]
pub(crate) fn usat(v: i64, n: u32) -> (u32, bool) {
    let max = (1i64 << n) - 1;
    if v > max {
        (max as u32, true)
    } else if v < 0 {
        (0, true)
    } else {
        (v as u32, false)
    }
}

// Data-processing opcodes: the A32 field values, plus Thumb-2's ORN.
pub(crate) const AND: u32 = 0;
pub(crate) const EOR: u32 = 1;
pub(crate) const SUB: u32 = 2;
pub(crate) const RSB: u32 = 3;
pub(crate) const ADD: u32 = 4;
pub(crate) const ADC: u32 = 5;
pub(crate) const SBC: u32 = 6;
pub(crate) const RSC: u32 = 7;
pub(crate) const TST: u32 = 8;
pub(crate) const TEQ: u32 = 9;
pub(crate) const CMP: u32 = 10;
pub(crate) const CMN: u32 = 11;
pub(crate) const ORR: u32 = 12;
pub(crate) const MOV: u32 = 13;
pub(crate) const BIC: u32 = 14;
pub(crate) const MVN: u32 = 15;
pub(crate) const ORN: u32 = 16;

impl Cpu {
    /// One data-processing operation. `sc` is the shifter's carry-out, used
    /// by the logical operations' flags. A flag-setting write to PC is an
    /// exception return when the mode has an SPSR (A32 only; Thumb-2 has its
    /// own SUBS PC, LR encoding that comes here too).
    #[inline(always)]
    pub(crate) fn dp(&mut self, op: u32, s: bool, rd: usize, a: u32, b: u32, sc: bool) {
        let c = self.carry();
        let (r, arith) = match op {
            AND | TST => (a & b, None),
            EOR | TEQ => (a ^ b, None),
            SUB | CMP => {
                let (r, c, v) = adc(a, !b, true);
                (r, Some((c, v)))
            }
            RSB => {
                let (r, c, v) = adc(!a, b, true);
                (r, Some((c, v)))
            }
            ADD | CMN => {
                let (r, c, v) = adc(a, b, false);
                (r, Some((c, v)))
            }
            ADC => {
                let (r, c, v) = adc(a, b, c);
                (r, Some((c, v)))
            }
            SBC => {
                let (r, c, v) = adc(a, !b, c);
                (r, Some((c, v)))
            }
            RSC => {
                let (r, c, v) = adc(!a, b, c);
                (r, Some((c, v)))
            }
            ORR => (a | b, None),
            MOV => (b, None),
            BIC => (a & !b, None),
            MVN => (!b, None),
            _ => (a | !b, None),
        };
        let test = (TST..=CMN).contains(&op);
        if rd == 15 && !test {
            if s {
                self.exception_return(r);
            } else {
                self.alu_write_pc(r);
            }
            return;
        }
        if s {
            match arith {
                Some((c, v)) => self.set_nzcv(r, c, v),
                None => self.set_nzc(r, sc),
            }
        }
        if !test {
            self.r[rd] = r;
        }
    }

    /// The Q flag, set by saturating instructions.
    pub(crate) fn set_q(&mut self) {
        self.q = true;
    }
    pub(crate) fn ge(&self) -> u32 {
        self.ge
    }
    pub(crate) fn set_ge(&mut self, g: u32) {
        self.ge = g & 15;
    }

    /// LDM/STM's register transfers, shared by both instruction sets.
    /// `start` is the lowest address. Loads complete before any register
    /// changes, so an abort leaves the registers as they were.
    pub(crate) fn ldm<B: Bus>(&mut self, bus: &mut B, start: u32, list: u32) -> Res<[u32; 16]> {
        self.align(start, 4, false)?;
        let mut vals = [0u32; 16];
        let need = if self.privileged() { mmu::PR } else { mmu::UR };
        if let Some(p) = self.host_span(start, 4 * list.count_ones(), need) {
            let (mut p, mut l) = (p as *const u32, list);
            while l != 0 {
                // Aligned (checked above) and inside one host-backed page.
                unsafe { vals[l.trailing_zeros() as usize] = u32::from_le(p.read_unaligned()); p = p.add(1); }
                l &= l - 1;
            }
            return Ok(vals);
        }
        let mut a = start;
        let mut l = list;
        while l != 0 {
            let i = l.trailing_zeros() as usize;
            vals[i] = self.rd(bus, a, 4, !self.privileged())?;
            a = a.wrapping_add(4);
            l &= l - 1;
        }
        Ok(vals)
    }

    /// Stores take the registers' values before any writeback, so a base
    /// register in the list stores its original value.
    pub(crate) fn stm<B: Bus>(&mut self, bus: &mut B, start: u32, list: u32, user: bool) -> Res<()> {
        self.align(start, 4, true)?;
        let mut a = start;
        let mut l = list;
        let unpriv = !self.privileged();
        if let Some(p) = self.host_span(start, 4 * list.count_ones(), if unpriv { mmu::UW } else { mmu::PW }) {
            let mut p = p as *mut u32;
            while l != 0 {
                let i = l.trailing_zeros() as usize;
                let v = if user { self.user_reg(i) } else { self.r[i] };
                unsafe { p.write_unaligned(v.to_le()); p = p.add(1); }
                l &= l - 1;
            }
            return Ok(());
        }
        while l != 0 {
            let i = l.trailing_zeros() as usize;
            let v = if user { self.user_reg(i) } else { self.r[i] };
            self.wr(bus, a, 4, v, unpriv)?;
            a = a.wrapping_add(4);
            l &= l - 1;
        }
        Ok(())
    }
}
