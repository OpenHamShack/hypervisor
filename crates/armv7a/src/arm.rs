//! The A32 instruction set, decoded by the tables of DDI 0406C A5. The
//! condition has already passed when `exec_arm` runs.
use crate::alu::{arm_imm, imm_shift, shift_c};
use crate::{Bus, Cpu, Res, Step};
use crate::decode::{Op, dp_handler};
use crate::memo;

#[inline(always)]
fn bit(i: u32, n: u32) -> bool {
    (i >> n) & 1 != 0
}
#[inline(always)]
fn reg(i: u32, lsb: u32) -> usize {
    ((i >> lsb) & 15) as usize
}

impl Cpu {
    pub(crate) fn decode_arm(i: u32) -> Op {
        let leaf = |end, run| Op::new(i, 4, end, run);
        if i >> 28 == 15 { return leaf(true, |c, mut b, d| c.arm_uncond(&mut b, d.raw)); }
        let dp = |immediate: bool| {
            let op = (i >> 21) & 15;
            let s = bit(i, 20);
            let (rn, rd, rm) = (reg(i, 16), reg(i, 12), reg(i, 0));
            let end = rd == 15 && !(8..=11).contains(&op);
            if !immediate && bit(i, 4) {
                return leaf(end, |c, _, d| { c.arm_dp_reg(d.raw); Ok(()) });
            }
            let (ty, amount) = imm_shift((i >> 5) & 3, (i >> 7) & 31);
            let kind = if immediate { 0 } else if ty == 0 && amount == 0 { 1 } else { 2 };
            let mut d = leaf(end, dp_handler(op, s, kind));
            d.registers(rn, rd, rm);
            d.fast(crate::memo::fast_dp(op, s, kind, rn, rd, rm));
            if immediate { d.immediate(arm_imm(i & 0xfff, false).0, i & 0xf00 == 0); }
            d.shift = ty as u8;
            d.amount = amount as u8;
            d
        };
        match (i >> 25) & 7 {
            0 => {
                let op2 = (i >> 4) & 15;
                let op1 = (i >> 20) & 31;
                if op2 == 9 {
                    if op1 & 16 == 0 {
                        leaf(reg(i, 16) == 15, |c, _, d| { c.arm_multiply(d.raw); Ok(()) })
                    } else { leaf(false, |c, mut b, d| c.arm_sync(&mut b, d.raw)) }
                } else if op2 & 9 == 9 {
                    let mut d = leaf(reg(i, 12) >= 14 || reg(i, 16) == 15, |c, mut b, d| c.arm_extra_ls(&mut b, d.raw));
                    // LDRH/STRH, LDRSB, LDRSH; LDRD/STRD stay generic. The
                    // register form's offset is unshifted (LSL #0).
                    let kind = match ((i >> 5) & 3, bit(i, 20)) {
                        (1, _) => Some(memo::HALF),
                        (2, true) => Some(memo::SBYTE),
                        (3, true) => Some(memo::SHALF),
                        _ => None,
                    };
                    if let Some(kind) = kind {
                        d.imm = ((i >> 4) & 0xf0) | (i & 15);
                        d.fast(crate::memo::fast_arm_ls(i, kind, !bit(i, 22)));
                    }
                    d
                } else if op1 & 0b11001 == 0b10000 {
                    if op2 & 8 == 0 {
                        let op = (i >> 21) & 3;
                        let low = (i >> 4) & 7;
                        let end = (matches!(low, 1..=3 | 7) && op == 1)
                            || (low == 0 && op & 1 != 0 && !bit(i, 22) && bit(i, 16));
                        let mut d = leaf(end, |c, mut b, d| { c.arm_misc(&mut b, d.raw); Ok(()) });
                        if i & 0x0fff_ffd0 == 0x012f_ff10 && reg(i, 0) != 15 {
                            d.fast(Some(memo::fast_arm_bx(bit(i, 5))));
                        }
                        d
                    } else { leaf(false, |c, _, d| { c.arm_mul_half(d.raw); Ok(()) }) }
                } else { dp(false) }
            }
            1 => {
                let op1 = (i >> 20) & 31;
                if op1 & 0b11001 != 0b10000 { return dp(true); }
                match op1 {
                    16 | 20 => {
                        let mut d = leaf(reg(i, 12) == 15, if op1 == 16 {
                            |c: &mut Cpu, _, d: &Op| { c.r[(d.regs & 15) as usize] = d.imm; Ok(()) }
                        } else { |c: &mut Cpu, _, d: &Op| { let r = &mut c.r[(d.regs & 15) as usize]; *r = (*r & 0xffff) | d.imm << 16; Ok(()) } });
                        d.regs = reg(i, 12) as u16;
                        d.imm = (i & 0xfff) | ((i >> 4) & 0xf000);
                        if reg(i, 12) != 15 { d.fast(Some(memo::fast_arm_movw(op1 == 20))); }
                        d
                    }
                    _ => {
                        let mut d = leaf(!bit(i, 22) && bit(i, 16), |c, _, d| { c.arm_msr_imm_hint(d.raw); Ok(()) });
                        // The hints other than WFE and WFI do nothing.
                        if !bit(i, 22) && (i >> 16) & 15 == 0 && !matches!(i & 0xff, 2 | 3) {
                            d.fast(Some(memo::FAST_NOP));
                        }
                        d
                    }
                }
            }
            2 => {
                let mut d = leaf(bit(i, 20) && reg(i, 12) == 15, |c, mut b, d| c.arm_ls(&mut b, d.raw, d.imm));
                d.imm = i & 0xfff;
                d.registers(reg(i, 16), reg(i, 12), 0);
                d.fast(crate::memo::fast_arm_ls(i, if bit(i, 22) { memo::BYTE } else { memo::WORD }, false));

                d
            }
            3 if bit(i, 4) => leaf(reg(i, 12) == 15, |c, _, d| { c.arm_media(d.raw); Ok(()) }),
            3 => {
                let mut d = leaf(bit(i, 20) && reg(i, 12) == 15, |c, mut b, d| {
                    let off = shift_c(c.r[(d.regs & 15) as usize], d.shift as u32, d.amount as u32, c.carry()).0;
                    c.arm_ls(&mut b, d.raw, off)
                });
                let (ty, amount) = imm_shift((i >> 5) & 3, (i >> 7) & 31);
                d.regs = reg(i, 0) as u16;
                d.shift = ty as u8;
                d.amount = amount as u8;
                d.fast(crate::memo::fast_arm_ls(i, if bit(i, 22) { memo::BYTE } else { memo::WORD }, true));
                d
            }
            4 => {
                let mut d = leaf(i & 0x8000 != 0 || reg(i, 16) == 15, |c, mut b, d| c.arm_block(&mut b, d.raw));
                // Not the user-register and exception-return (S) forms.
                if !bit(i, 22) {
                    let mode = if bit(i, 24) { memo::PRE } else { 0 } | if bit(i, 23) { memo::ADD } else { 0 } | if bit(i, 21) { memo::WBACK } else { 0 };
                    memo::fast_block(&mut d, false, bit(i, 20), reg(i, 16), i & 0xffff, mode);
                }
                d
            }
            5 => {
                let mut d = leaf(true, if bit(i, 24) {
                    |c: &mut Cpu, _, d: &Op| { c.r[14] = c.next; c.branch(c.r[15].wrapping_add(d.imm)); Ok(()) }
                } else { |c: &mut Cpu, _, d: &Op| { c.branch(c.r[15].wrapping_add(d.imm)); Ok(()) } });
                d.imm = ((i << 8) as i32 >> 6) as u32;
                d.fast(Some(crate::memo::fast_arm_b(bit(i, 24))));
                d
            }
            _ if (i >> 24) & 15 != 15 && (i >> 8) & 0xe == 10 => Self::decode_vfp(i),
            _ => leaf(true, |c, mut b, d| c.arm_coproc(&mut b, d.raw)),
        }
    }

    #[inline(always)]
    pub(crate) fn exec_arm<B: Bus>(&mut self, bus: &mut B, i: u32) -> Res<()> {
        if i >> 28 == 0xf {
            return self.arm_uncond(bus, i);
        }
        match (i >> 25) & 7 {
            0 => {
                let op2 = (i >> 4) & 15;
                let op1 = (i >> 20) & 31;
                if op2 == 0b1001 {
                    if op1 & 0x10 == 0 { self.arm_multiply(i) } else { return self.arm_sync(bus, i) }
                } else if op2 & 0b1001 == 0b1001 {
                    return self.arm_extra_ls(bus, i);
                } else if op1 & 0b11001 == 0b10000 {
                    if op2 & 8 == 0 { self.arm_misc(bus, i) } else { self.arm_mul_half(i) }
                } else {
                    self.arm_dp_reg(i)
                }
            }
            1 => {
                let op1 = (i >> 20) & 31;
                if op1 & 0b11001 == 0b10000 {
                    match op1 {
                        0b10000 => self.r[reg(i, 12)] = (i & 0xfff) | ((i >> 4) & 0xf000),
                        0b10100 => {
                            let d = reg(i, 12);
                            self.r[d] = (self.r[d] & 0xffff) | ((i & 0xfff) | ((i >> 4) & 0xf000)) << 16;
                        }
                        _ => self.arm_msr_imm_hint(i),
                    }
                } else {
                    let (imm, sc) = arm_imm(i & 0xfff, self.carry());
                    let n = self.r[reg(i, 16)];
                    self.dp((i >> 21) & 15, bit(i, 20), reg(i, 12), n, imm, sc);
                }
            }
            2 => return self.arm_ls(bus, i, i & 0xfff),
            3 => {
                if bit(i, 4) {
                    self.arm_media(i);
                } else {
                    let (ty, n) = imm_shift((i >> 5) & 3, (i >> 7) & 31);
                    let off = shift_c(self.r[reg(i, 0)], ty, n, self.carry()).0;
                    return self.arm_ls(bus, i, off);
                }
            }
            4 => return self.arm_block(bus, i),
            5 => {
                let off = ((i << 8) as i32 >> 6) as u32;
                if bit(i, 24) {
                    self.r[14] = self.next;
                }
                self.branch(self.r[15].wrapping_add(off));
            }
            _ => return self.arm_coproc(bus, i),
        }
        Ok(())
    }

    fn arm_dp_reg(&mut self, i: u32) {
        let m = self.r[reg(i, 0)];
        let ty = (i >> 5) & 3;
        let (op2, sc) = if bit(i, 4) {
            let n = self.r[reg(i, 8)] & 0xff;
            // With a register shift, PC reads as +12 on real hardware but the
            // forms with PC are UNPREDICTABLE; the +8 view is kept.
            shift_c(m, ty, n, self.carry())
        } else {
            let (ty, n) = imm_shift(ty, (i >> 7) & 31);
            shift_c(m, ty, n, self.carry())
        };
        let n = self.r[reg(i, 16)];
        self.dp((i >> 21) & 15, bit(i, 20), reg(i, 12), n, op2, sc);
    }

    fn arm_multiply(&mut self, i: u32) {
        let (rd, ra, rm, rn) = (reg(i, 16), reg(i, 12), reg(i, 8), reg(i, 0));
        let s = bit(i, 20);
        let (n, m) = (self.r[rn], self.r[rm]);
        match (i >> 21) & 7 {
            0 => self.op_mul(rd, n, m, None, s),
            1 => self.op_mul(rd, n, m, Some((self.r[ra], false)), s),
            3 => self.op_mul(rd, n, m, Some((self.r[ra], true)), false),
            op @ (2 | 4..=7) => self.op_mull(op, ra, rd, n, m, s && op != 2),
            _ => self.undefined(),
        }
    }

    fn arm_mul_half(&mut self, i: u32) {
        let op = (i >> 21) & 3;
        let (n, m) = (self.r[reg(i, 0)], self.r[reg(i, 8)]);
        self.op_mul_half(op, reg(i, 16), reg(i, 12), n, m, bit(i, 5), bit(i, 6));
    }

    fn arm_sync<B: Bus>(&mut self, bus: &mut B, i: u32) -> Res<()> {
        let n = self.r[reg(i, 16)];
        let (rd, rt) = (reg(i, 12), reg(i, 0));
        match (i >> 20) & 15 {
            0b0000 | 0b0100 => {
                // SWP/SWPB: deprecated but present on the A9.
                let size = if bit(i, 22) { 1 } else { 4 };
                let u = !self.privileged();
                let old = self.rd(bus, n, size, u)?;
                let v = self.r[rt];
                self.wr(bus, n, size, v, u)?;
                self.r[rd] = if size == 4 { old.rotate_right(8 * (n & 3)) } else { old };
            }
            0b1000 => self.r[rd] = self.op_strex(bus, n, 4, self.r[rt])?,
            0b1001 => self.r[rd] = self.op_ldrex(bus, n, 4)?,
            // STREXD/LDREXD with the first register of the pair PC: the pair
            // would run off the register file. UNPREDICTABLE, like every odd
            // first register; only this one is made undefined, since the
            // others have a pair to transfer.
            0b1010 | 0b1011 if (if (i >> 20) & 1 == 0 { rt } else { rd }) == 15 => self.undefined(),
            0b1010 => self.r[rd] = self.op_strexd(bus, n, self.r[rt], self.r[rt + 1])?,
            0b1011 => {
                let (a, b) = self.op_ldrexd(bus, n)?;
                self.r[rd] = a;
                self.r[rd + 1] = b;
            }
            0b1100 => self.r[rd] = self.op_strex(bus, n, 1, self.r[rt])?,
            0b1101 => self.r[rd] = self.op_ldrex(bus, n, 1)?,
            0b1110 => self.r[rd] = self.op_strex(bus, n, 2, self.r[rt])?,
            0b1111 => self.r[rd] = self.op_ldrex(bus, n, 2)?,
            _ => self.undefined(),
        }
        Ok(())
    }

    /// LDRH/STRH/LDRSB/LDRSH/LDRD/STRD and their unprivileged forms.
    fn arm_extra_ls<B: Bus>(&mut self, bus: &mut B, i: u32) -> Res<()> {
        let (p, u, w, l) = (bit(i, 24), bit(i, 23), bit(i, 21), bit(i, 20));
        let (rn, rt) = (reg(i, 16), reg(i, 12));
        let off = if bit(i, 22) { ((i >> 4) & 0xf0) | (i & 15) } else { self.r[reg(i, 0)] };
        let base = self.r[rn];
        let offaddr = if u { base.wrapping_add(off) } else { base.wrapping_sub(off) };
        let addr = if p { offaddr } else { base };
        let user = (!p && w) || !self.privileged();
        let wb = !p || w;
        match ((i >> 5) & 3, l) {
            (1, false) => self.wr(bus, addr, 2, self.r[rt], user)?,
            (1, true) => {
                let v = self.rd(bus, addr, 2, user)?;
                if wb { self.r[rn] = offaddr; }
                self.r[rt] = v;
                return Ok(());
            }
            (2, true) | (3, true) => {
                let v = if (i >> 5) & 3 == 2 {
                    self.rd(bus, addr, 1, user)? as u8 as i8 as i32 as u32
                } else {
                    self.rd(bus, addr, 2, user)? as u16 as i16 as i32 as u32
                };
                if wb { self.r[rn] = offaddr; }
                self.r[rt] = v;
                return Ok(());
            }
            (2, false) => {
                if rt & 1 != 0 {
                    self.undefined();
                    return Ok(());
                }
                let (a, b) = self.op_ldrd(bus, addr, user && !p && w)?;
                if wb { self.r[rn] = offaddr; }
                self.r[rt] = a;
                self.r[rt + 1] = b;
                return Ok(());
            }
            _ => {
                if rt & 1 != 0 {
                    self.undefined();
                    return Ok(());
                }
                let (a, b) = (self.r[rt], self.r[rt + 1]);
                self.op_strd(bus, addr, a, b, user && !p && w)?;
            }
        }
        if wb {
            self.r[rn] = offaddr;
        }
        Ok(())
    }

    fn arm_misc<B: Bus>(&mut self, bus: &mut B, i: u32) {
        let op = (i >> 21) & 3;
        match (i >> 4) & 7 {
            0 => {
                if bit(i, 9) {
                    return self.undefined();
                }
                if op & 1 == 0 {
                    self.r[reg(i, 12)] = self.op_mrs(bit(i, 22));
                } else {
                    let v = self.r[reg(i, 0)];
                    self.op_msr(bit(i, 22), (i >> 16) & 15, v);
                }
            }
            1 if op == 1 => self.bx(self.r[reg(i, 0)]),
            1 if op == 3 => self.r[reg(i, 12)] = self.r[reg(i, 0)].leading_zeros(),
            2 if op == 1 => self.bx(self.r[reg(i, 0)]),
            3 if op == 1 => {
                let t = self.r[reg(i, 0)];
                self.r[14] = self.next;
                self.bx(t);
            }
            5 => {
                let (m, n) = (self.r[reg(i, 0)], self.r[reg(i, 16)]);
                self.op_qadd(op, reg(i, 12), m, n);
            }
            7 if op == 1 => self.bkpt(),
            _ => {
                let _ = bus;
                self.undefined()
            }
        }
    }

    /// BKPT with no debugger attached is a Prefetch Abort (debug event).
    pub(crate) fn bkpt(&mut self) {
        self.cp15.ifsr = 0x2;
        self.cp15.ifar = self.cur;
        let pc = self.cur;
        self.enter(crate::V_PABT, crate::ABT, pc.wrapping_add(4));
    }

    fn arm_msr_imm_hint(&mut self, i: u32) {
        let mask = (i >> 16) & 15;
        if !bit(i, 22) && mask == 0 {
            self.hint(i & 0xff);
            return;
        }
        let (v, _) = arm_imm(i & 0xfff, self.carry());
        self.op_msr(bit(i, 22), mask, v);
    }

    /// NOP, YIELD, WFE, WFI, SEV, DBG. WFE is a wait as WFI is: with one
    /// core the only events that could end it early are interrupts.
    pub(crate) fn hint(&mut self, op: u32) {
        if op == 2 || op == 3 {
            self.stop(Step::Wait);
        }
    }

    fn arm_ls<B: Bus>(&mut self, bus: &mut B, i: u32, off: u32) -> Res<()> {
        let (p, u, byte, w, l) = (bit(i, 24), bit(i, 23), bit(i, 22), bit(i, 21), bit(i, 20));
        let (rn, rt) = (reg(i, 16), reg(i, 12));
        let base = if rn == 15 { self.r[15] & !3 } else { self.r[rn] };
        let offaddr = if u { base.wrapping_add(off) } else { base.wrapping_sub(off) };
        let addr = if p { offaddr } else { base };
        let user = (!p && w) || !self.privileged();
        let wb = !p || w;
        let size = if byte { 1 } else { 4 };
        if l {
            let v = self.rd(bus, addr, size, user)?;
            if wb {
                self.r[rn] = offaddr;
            }
            self.set_load(rt, v);
        } else {
            self.wr(bus, addr, size, self.r[rt], user)?;
            if wb {
                self.r[rn] = offaddr;
            }
        }
        Ok(())
    }

    fn arm_media(&mut self, i: u32) {
        let op1 = (i >> 20) & 31;
        let op2 = (i >> 5) & 7;
        let (rd, rn, rm) = (reg(i, 12), reg(i, 16), reg(i, 0));
        let (n, m) = (self.r[rn], self.r[rm]);
        match op1 >> 3 {
            0 => match self.op_parallel(op1 & 7, op2, n, m) {
                Some(v) => self.r[rd] = v,
                None => self.undefined(),
            },
            1 => self.arm_pack(i),
            2 => {
                let (rd, ra, rm, rn) = (reg(i, 16), reg(i, 12), reg(i, 8), reg(i, 0));
                let (n, m) = (self.r[rn], self.r[rm]);
                if !self.op_smul(op1 & 7, op2, rd, ra, n, m) {
                    self.undefined();
                }
            }
            _ => {
                let lsb = (i >> 7) & 31;
                let hi = (i >> 16) & 31;
                match (op1, op2) {
                    (0b11000, 0) => {
                        let (rd, ra) = (reg(i, 16), reg(i, 12));
                        let (n, m) = (self.r[reg(i, 0)], self.r[reg(i, 8)]);
                        let acc = if ra == 15 { 0 } else { self.r[ra] };
                        self.r[rd] = Self::op_usad8(n, m, acc);
                    }
                    (0b11010 | 0b11011, 2 | 6) => self.r[rd] = Self::op_bfx(true, m, lsb, hi),
                    (0b11110 | 0b11111, 2 | 6) => self.r[rd] = Self::op_bfx(false, m, lsb, hi),
                    (0b11100 | 0b11101, 0 | 4) => {
                        let src = if rm == 15 { 0 } else { m };
                        self.r[rd] = Self::op_bfi(self.r[rd], src, lsb, hi);
                    }
                    _ => self.undefined(),
                }
            }
        }
    }

    fn arm_pack(&mut self, i: u32) {
        let op1 = (i >> 20) & 7;
        let op2 = (i >> 5) & 7;
        let (rd, rn, rm) = (reg(i, 12), reg(i, 16), reg(i, 0));
        let (n, m) = (self.r[rn], self.r[rm]);
        let rot = ((i >> 10) & 3) * 8;
        let add = if rn == 15 { 0 } else { n };
        let v = match (op1, op2) {
            (0, 0 | 2 | 4 | 6) => Self::op_pkh(bit(i, 6), n, m, (i >> 7) & 31),
            (0, 3) | (2, 3) | (3, 3) | (4, 3) | (6, 3) | (7, 3) => Self::op_extend(op1, add, m, rot),
            (0, 5) => self.op_sel(n, m),
            (2 | 3, op2) if op2 & 1 == 0 => self.op_sat(false, ((i >> 16) & 31) + 1, m, bit(i, 6) as u32, (i >> 7) & 31),
            (6 | 7, op2) if op2 & 1 == 0 => self.op_sat(true, (i >> 16) & 31, m, bit(i, 6) as u32, (i >> 7) & 31),
            (2, 1) => self.op_sat16(false, ((i >> 16) & 15) + 1, m),
            (6, 1) => self.op_sat16(true, (i >> 16) & 15, m),
            (3, 1) => Self::op_rev(0, m),
            (3, 5) => Self::op_rev(1, m),
            (7, 1) => Self::op_rev(3, m),
            (7, 5) => Self::op_rev(2, m),
            _ => return self.undefined(),
        };
        self.r[rd] = v;
    }

    fn arm_block<B: Bus>(&mut self, bus: &mut B, i: u32) -> Res<()> {
        let (p, u, s, w, l) = (bit(i, 24), bit(i, 23), bit(i, 22), bit(i, 21), bit(i, 20));
        let rn = reg(i, 16);
        let list = i & 0xffff;
        let count = list.count_ones();
        let base = self.r[rn];
        let start = match (p, u) {
            (false, true) => base,
            (true, true) => base.wrapping_add(4),
            (false, false) => base.wrapping_sub(4 * count).wrapping_add(4),
            (true, false) => base.wrapping_sub(4 * count),
        };
        let new_base = if u { base.wrapping_add(4 * count) } else { base.wrapping_sub(4 * count) };
        if l {
            let vals = self.ldm(bus, start, list)?;
            let pc_in = list & 0x8000 != 0;
            let user_regs = s && !pc_in;
            if w && list & (1 << rn) == 0 {
                self.r[rn] = new_base;
            }
            let mut li = list & 0x7fff;
            while li != 0 {
                let r = li.trailing_zeros() as usize;
                if user_regs { self.set_user_reg(r, vals[r]) } else { self.r[r] = vals[r] }
                li &= li - 1;
            }
            if pc_in {
                if s {
                    self.exception_return(vals[15]);
                } else {
                    self.bx(vals[15]);
                }
            }
        } else {
            self.stm(bus, start, list, s)?;
            if w {
                self.r[rn] = new_base;
            }
        }
        Ok(())
    }

    fn arm_coproc<B: Bus>(&mut self, bus: &mut B, i: u32) -> Res<()> {
        if (i >> 24) & 15 == 0xf {
            self.svc();
            return Ok(());
        }
        let cp = (i >> 8) & 15;
        if cp & 0xe == 10 {
            return self.vfp_exec(bus, i);
        }
        if (i >> 24) & 15 == 0xe && bit(i, 4) {
            if !self.op_mcr(bus, i) {
                self.undefined();
            }
            return Ok(());
        }
        self.undefined();
        Ok(())
    }

    fn arm_uncond<B: Bus>(&mut self, bus: &mut B, i: u32) -> Res<()> {
        let op1 = (i >> 20) & 0xff;
        if op1 >> 5 == 0b001 {
            return self.neon_dp(i);
        }
        if op1 & 0b1111_0001 == 0b0100_0000 {
            return self.neon_ls(bus, i);
        }
        match op1 {
            0x10 => {
                if bit(i, 16) {
                    // SETEND: big-endian data is not supported; SETEND LE is a NOP.
                    if bit(i, 9) { self.undefined() }
                } else {
                    let imod = (i >> 18) & 3;
                    let mode = if bit(i, 17) { Some(i & 0x1f) } else { None };
                    self.op_cps(imod, (i >> 6) & 7, mode);
                }
            }
            0x57 => match (i >> 4) & 15 {
                1 => self.op_clrex(),
                4 | 5 => {}
                6 => self.block_exit = true,
                _ => self.undefined(),
            },
            // PLI, PLD, PLDW: hints.
            _ if op1 & 0b1110_0111 == 0b0100_0101 || op1 & 0b1110_0111 == 0b0110_0101 => {}
            _ if op1 & 0b1110_0011 == 0b0100_0001 || op1 & 0b1110_0011 == 0b0110_0001 => {}
            _ if op1 & 0b1110_0101 == 0b1000_0100 => {
                // SRS: store LR and SPSR to the given mode's stack.
                let mode = i & 0x1f;
                let (p, u, w) = (bit(i, 24), bit(i, 23), bit(i, 21));
                let base = self.bank_sp(mode);
                let start = match (p, u) {
                    (false, true) => base,
                    (true, true) => base.wrapping_add(4),
                    (false, false) => base.wrapping_sub(4),
                    (true, false) => base.wrapping_sub(8),
                };
                let (lr, spsr) = (self.r[14], self.spsr());
                self.align(start, 4, true)?;
                self.wr(bus, start, 4, lr, false)?;
                self.wr(bus, start.wrapping_add(4), 4, spsr, false)?;
                if w {
                    self.set_bank_sp(mode, if u { base.wrapping_add(8) } else { base.wrapping_sub(8) });
                }
            }
            _ if op1 & 0b1110_0101 == 0b1000_0001 => {
                // RFE.
                let rn = reg(i, 16);
                let (p, u, w) = (bit(i, 24), bit(i, 23), bit(i, 21));
                let base = self.r[rn];
                let start = match (p, u) {
                    (false, true) => base,
                    (true, true) => base.wrapping_add(4),
                    (false, false) => base.wrapping_sub(4),
                    (true, false) => base.wrapping_sub(8),
                };
                self.align(start, 4, false)?;
                let pc = self.rd(bus, start, 4, false)?;
                let cpsr = self.rd(bus, start.wrapping_add(4), 4, false)?;
                if w {
                    self.r[rn] = if u { base.wrapping_add(8) } else { base.wrapping_sub(8) };
                }
                self.set_cpsr(cpsr);
                self.branch(pc);
            }
            _ if op1 >> 5 == 0b101 => {
                // BLX immediate: to Thumb, H supplies bit 1.
                let off = (((i << 8) as i32 >> 6) as u32) | (((i >> 24) & 1) << 1);
                self.r[14] = self.next;
                self.t = true;
                self.block_exit = true;
                self.next = self.r[15].wrapping_add(off);
            }
            _ => self.undefined(),
        }
        Ok(())
    }
}
