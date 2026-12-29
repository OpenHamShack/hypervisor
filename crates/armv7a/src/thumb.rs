//! The Thumb instruction set, 16-bit (DDI 0406C A6.2) and 32-bit Thumb-2
//! (A6.3). The IT condition has already passed. PC reads as the
//! instruction's address + 4; literal and ADR forms use Align(PC, 4).
use crate::alu::{self, imm_shift, shift_c, thumb_imm};
use crate::{Bus, Cpu, Res};
use crate::decode::{Op, dp_handler, thumb_dp_op};
use crate::memo;

#[inline(always)]
fn bit(i: u32, n: u32) -> bool {
    (i >> n) & 1 != 0
}
#[inline(always)]
fn r3(i: u32, lsb: u32) -> usize {
    ((i >> lsb) & 7) as usize
}
#[inline(always)]
fn r4(i: u32, lsb: u32) -> usize {
    ((i >> lsb) & 15) as usize
}

/// The T32 data-processing op field, as the shared A32 opcode.
fn t32_dp_op(op: u32) -> Option<u32> {
    Some(match op {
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
    })
}

impl Cpu {
    fn decode_t32_coproc(i: u32) -> Op {
        if (i >> 24) & 0xef != 0xef && i >> 28 == 0xe && (i >> 8) & 0xe == 10 {
            Self::decode_vfp(i)
        } else { Op::new(i, 4, true, |c, mut b, d| c.t32_coproc(&mut b, d.raw)) }
    }
    pub(crate) fn decode_t16(i: u32) -> Op {
        let leaf = |end, run| Op::new(i, 2, end, run);
        let fallback = |end| leaf(end, |c, mut b, d| c.exec_t16(&mut b, d.raw, c.exec_it));
        let dp = |op, s, rn, rd, rm, immediate: Option<u32>, implicit| {
            let kind = if immediate.is_some() { 0 } else { 1 };
            let mut d = leaf(rd == 15 && !(8..=11).contains(&op), dp_handler(op, s, kind));
            d.registers(rn, rd, rm);
            d.fast(crate::memo::fast_dp(op, s, kind, rn, rd, rm));
            if let Some(imm) = immediate { d.immediate(imm, true); }
            if implicit { d.implicit_flags(); }
            d
        };
        match i >> 10 {
            0x00..=0x07 => {
                let op = (i >> 9) & 31;
                if op < 12 {
                    let (ty, amount) = imm_shift(op >> 2, (i >> 6) & 31);
                    let mut d = leaf(false, dp_handler(alu::MOV, true, 2));
                    d.registers(0, r3(i, 0), r3(i, 3));
                    d.shift = ty as u8;
                    d.amount = amount as u8;
                    d.implicit_flags();
                    d.fast(crate::memo::fast_dp(alu::MOV, true, 2, 0, r3(i, 0), r3(i, 3)));
                    d
                } else {
                    dp(if op & 1 == 0 { alu::ADD } else { alu::SUB }, true, r3(i, 3), r3(i, 0), r3(i, 6),
                        if op & 2 != 0 { Some((i >> 6) & 7) } else { None }, true)
                }
            }
            0x08..=0x0f => {
                let op = (i >> 11) & 3;
                let rd = r3(i, 8);
                dp([alu::MOV, alu::CMP, alu::ADD, alu::SUB][op as usize], true, rd, rd, 0, Some(i & 0xff), op != 1)
            }
            0x10 => {
                let op = (i >> 6) & 15;
                let rd = r3(i, 0);
                let rm = r3(i, 3);
                match op {
                    2 | 3 | 4 | 7 | 13 => fallback(false),
                    9 => dp(alu::RSB, true, rm, rd, 0, Some(0), true),
                    _ => {
                        let aop = [alu::AND, alu::EOR, 0, 0, 0, alu::ADC, alu::SBC, 0, alu::TST,
                            0, alu::CMP, alu::CMN, alu::ORR, 0, alu::BIC, alu::MVN][op as usize];
                        dp(aop, true, rd, rd, rm, None, !matches!(op, 8 | 10 | 11))
                    }
                }
            }
            0x11 => {
                let rd = r3(i, 0) | if bit(i, 7) { 8 } else { 0 };
                let rm = r4(i, 3);
                match (i >> 8) & 3 {
                    0 => dp(alu::ADD, false, rd, rd, rm, None, false),
                    1 => dp(alu::CMP, true, rd, rd, rm, None, false),
                    2 => dp(alu::MOV, false, rd, rd, rm, None, false),
                    _ => fallback(true),
                }
            }
            0x12 | 0x13 => {
                let mut d = leaf(false, |c, mut b, d| {
                    let addr = (c.r[15] & !3).wrapping_add((d.raw & 0xff) << 2);
                    c.r[r3(d.raw, 8)] = c.rd(&mut b, addr, 4, !c.privileged())?;
                    Ok(())
                });
                memo::fast_thumb_ls(&mut d, true, memo::WORD, 15, r3(i, 8), Ok((i & 0xff) << 2), memo::PRE | memo::ADD);
                d
            }
            0x14..=0x27 => {
                let mut d = leaf(false, |c, mut b, d| c.t16_ls(&mut b, d.raw));
                let (rn, rt, imm5) = (r3(i, 3), r3(i, 0), (i >> 6) & 31);
                let (load, kind, rn, rt, offset) = match i >> 12 {
                    5 => {
                        let (load, kind) = [(false, memo::WORD), (false, memo::HALF), (false, memo::BYTE), (true, memo::SBYTE),
                            (true, memo::WORD), (true, memo::HALF), (true, memo::BYTE), (true, memo::SHALF)][((i >> 9) & 7) as usize];
                        (load, kind, rn, rt, Err((r3(i, 6), 0)))
                    }
                    6 => (bit(i, 11), memo::WORD, rn, rt, Ok(imm5 << 2)),
                    7 => (bit(i, 11), memo::BYTE, rn, rt, Ok(imm5)),
                    8 => (bit(i, 11), memo::HALF, rn, rt, Ok(imm5 << 1)),
                    _ => (bit(i, 11), memo::WORD, 13, r3(i, 8), Ok((i & 0xff) << 2)),
                };
                memo::fast_thumb_ls(&mut d, load, kind, rn, rt, offset, memo::PRE | memo::ADD);
                d
            }
            0x2c..=0x2f => {
                let mut d = leaf(true, |c, mut b, d| c.t16_misc(&mut b, d.raw));
                // PUSH (STMDB SP!, adding LR) and POP (LDMIA SP!, adding PC).
                if i & 0xfe00 == 0xb400 {
                    memo::fast_block(&mut d, true, false, 13, (i & 0xff) | (i & 0x100) << 6, memo::PRE | memo::WBACK);
                } else if i & 0xfe00 == 0xbc00 {
                    memo::fast_block(&mut d, true, true, 13, (i & 0xff) | (i & 0x100) << 7, memo::ADD | memo::WBACK);
                }
                d
            }
            0x30..=0x33 => {
                // STMIA Rn! and LDMIA Rn{!}: a loaded base is not written back.
                let mut d = fallback(true);
                let (rn, list, load) = (r3(i, 8), i & 0xff, bit(i, 11));
                let wb = !load || list & (1 << rn) == 0;
                memo::fast_block(&mut d, true, load, rn, list, memo::ADD | if wb { memo::WBACK } else { 0 });
                d
            }
            0x34..=0x37 => {
                let mut d = leaf(true, |c, _, d| {
                    let cond = (d.raw >> 8) & 15;
                    match cond { 14 => c.undefined(), 15 => c.svc(), _ => if c.passed(cond) { c.branch(c.r[15].wrapping_add(d.imm)); } }
                    Ok(())
                }).with_offset(((i << 24) as i32 >> 23) as u32);
                if (i >> 8) & 15 < 14 { d.fast(Some(crate::memo::fast_thumb_b(true))); }
                d
            }
            0x38 | 0x39 => {
                let mut d = leaf(true, |c, _, d| { c.branch(c.r[15].wrapping_add(d.imm)); Ok(()) })
                    .with_offset(((i << 21) as i32 >> 20) as u32);
                d.fast(Some(crate::memo::fast_thumb_b(false)));
                d
            }
            _ => fallback(true),
        }
    }

    /// The T32 single load/store forms memo::thumb_ls takes, as t32_ls
    /// decodes them: literal, positive imm12, imm8 with P/U/W (not the
    /// unprivileged P=1 U=1 W=0 form or the undefined P=0 W=0), and
    /// register with LSL #0-3. Not PLD/PLI, PC as the data register, or the
    /// size and signedness combinations that are undefined.
    fn fast_t32_ls(d: &mut Op, i: u32) {
        let (size, load, signed, rn, rt) = ((i >> 21) & 3, bit(i, 20), bit(i, 24), r4(i, 16), r4(i, 12));
        if size == 3 || (signed && (!load || size == 2)) {
            return;
        }
        let kind = match (size, signed) {
            (0, false) => memo::BYTE,
            (0, true) => memo::SBYTE,
            (1, false) => memo::HALF,
            (1, true) => memo::SHALF,
            _ => memo::WORD,
        };
        let (offset, mode) = if rn == 15 {
            if !load {
                return;
            }
            (Ok(i & 0xfff), memo::PRE | if bit(i, 23) { memo::ADD } else { 0 })
        } else if bit(i, 23) {
            (Ok(i & 0xfff), memo::PRE | memo::ADD)
        } else if bit(i, 11) {
            let (p, u, w) = (bit(i, 10), bit(i, 9), bit(i, 8));
            if (!p && !w) || (p && u && !w) {
                return;
            }
            (Ok(i & 0xff), if p { memo::PRE } else { 0 } | if u { memo::ADD } else { 0 } | if w { memo::WBACK } else { 0 })
        } else if (i >> 6) & 0x3f == 0 {
            (Err((r4(i, 0), (i >> 4) & 3)), memo::PRE | memo::ADD)
        } else {
            return;
        };
        memo::fast_thumb_ls(d, load, kind, rn, rt, offset, mode);
    }

    pub(crate) fn decode_t32(i: u32) -> Op {
        let leaf = |end, run| Op::new(i, 4, end, run);
        let dp = |immediate: bool| -> Option<Op> {
            let s = bit(i, 20);
            let (rn, rd, rm) = (r4(i, 16), r4(i, 8), r4(i, 0));
            let op = thumb_dp_op((i >> 21) & 15, s, rn, rd)?;
            let (ty, amount) = imm_shift((i >> 4) & 3, ((i >> 10) & 0x1c) | ((i >> 6) & 3));
            let kind = if immediate { 0 } else if ty == 0 && amount == 0 { 1 } else { 2 };
            let mut d = leaf(rd == 15, dp_handler(op, s, kind));
            d.registers(rn, rd, rm);
            d.fast(crate::memo::fast_dp(op, s, kind, rn, rd, rm));
            if immediate {
                let imm12 = ((i >> 15) & 0x800) | ((i >> 4) & 0x700) | (i & 0xff);
                d.immediate(thumb_imm(imm12, false).0, imm12 >> 10 == 0);
            }
            d.shift = ty as u8;
            d.amount = amount as u8;
            Some(d)
        };
        let op2 = (i >> 20) & 0x7f;
        match (i >> 27) & 3 {
            1 if op2 & 0x64 == 0 => {
                let mut d = leaf(true, |c, mut b, d| c.t32_ldm(&mut b, d.raw));
                // LDMIA/LDMDB/STMIA/STMDB (not SRS and RFE), without the
                // UNPREDICTABLE lists: SP, PC in a store, PC with LR, fewer
                // than two registers, or a written-back base in the list.
                let (op, load, wb, rn, list) = ((i >> 23) & 3, bit(i, 20), bit(i, 21), r4(i, 16), i & 0xffff);
                let bad = list & 0x2000 != 0 || list.count_ones() < 2 || (wb && list & (1 << rn) != 0)
                    || if load { list & 0xc000 == 0xc000 } else { list & 0x8000 != 0 };
                if (op == 1 || op == 2) && !bad {
                    let mode = if op == 1 { memo::ADD } else { memo::PRE } | if wb { memo::WBACK } else { 0 };
                    memo::fast_block(&mut d, true, load, rn, list, mode);
                }
                d
            }
            1 if op2 & 0x64 == 4 => leaf(true, |c, mut b, d| c.t32_dual(&mut b, d.raw)),
            1 if op2 & 0x60 == 0x20 => dp(false).unwrap_or_else(|| leaf(true, |c, _, d| { c.t32_dp_shifted(d.raw); Ok(()) })),
            1 => Self::decode_t32_coproc(i),
            2 if bit(i, 15) => leaf(true, |c, mut b, d| c.t32_branch_misc(&mut b, d.raw)),
            2 if op2 & 0x20 == 0 => dp(true).unwrap_or_else(|| leaf(true, |c, _, d| { c.t32_dp_modimm(d.raw); Ok(()) })),
            2 => leaf(r4(i, 8) == 15, |c, _, d| { c.t32_dp_plain(d.raw); Ok(()) }),
            _ if op2 & 0x40 != 0 => Self::decode_t32_coproc(i),
            _ => match op2 >> 4 {
                0 | 1 if op2 & 0x71 == 0x10 => leaf(true, |c, mut b, d| c.neon_ls(&mut b, 0xf400_0000 | (d.raw & 0x00ff_ffff))),
                0 | 1 => {
                    let mut d = leaf(r4(i, 12) == 15, |c, mut b, d| c.t32_ls(&mut b, d.raw));
                    Self::fast_t32_ls(&mut d, i);
                    d
                }
                2 => {
                    let mut d = leaf(r4(i, 8) == 15, |c, _, d| { c.t32_dp_reg(d.raw); Ok(()) });
                    d.fast(memo::fast_t32_shift(i));
                    d
                }
                _ if op2 & 8 == 0 => leaf(r4(i, 8) == 15, |c, _, d| { c.t32_mul(d.raw); Ok(()) }),
                _ => leaf(true, |c, _, d| { c.t32_mull(d.raw); Ok(()) }),
            }
        }
    }

    pub(crate) fn exec_t16<B: Bus>(&mut self, bus: &mut B, i: u32, in_it: bool) -> Res<()> {
        let s = !in_it;
        match i >> 10 {
            0x00..=0x0f => {
                let (rd, rm) = (r3(i, 0), r3(i, 3));
                let op = (i >> 9) & 31;
                match op {
                    0..=11 => {
                        let (ty, n) = imm_shift(op >> 2, (i >> 6) & 31);
                        let (v, c) = shift_c(self.r[rm], ty, n, self.carry());
                        if s {
                            self.set_nzc(v, c);
                        }
                        self.r[rd] = v;
                    }
                    12..=15 => {
                        let b = if op & 2 != 0 { ((i >> 6) & 7) as u32 } else { self.r[r3(i, 6)] };
                        let a = self.r[rm];
                        let op = if op & 1 == 0 { alu::ADD } else { alu::SUB };
                        self.dp(op, s, rd, a, b, false);
                    }
                    _ => {
                        let rdn = r3(i, 8);
                        let imm = i & 0xff;
                        match (op >> 2) & 3 {
                            0 => {
                                if s {
                                    self.set_nzc(imm, self.carry());
                                }
                                self.r[rdn] = imm;
                            }
                            1 => self.dp(alu::CMP, true, rdn, self.r[rdn], imm, false),
                            2 => self.dp(alu::ADD, s, rdn, self.r[rdn], imm, false),
                            _ => self.dp(alu::SUB, s, rdn, self.r[rdn], imm, false),
                        }
                    }
                }
            }
            0x10 => {
                let (rdn, rm) = (r3(i, 0), r3(i, 3));
                let (a, b) = (self.r[rdn], self.r[rm]);
                let c = self.carry();
                match (i >> 6) & 15 {
                    0 => self.dp(alu::AND, s, rdn, a, b, c),
                    1 => self.dp(alu::EOR, s, rdn, a, b, c),
                    op @ (2 | 3 | 4 | 7) => {
                        let ty = match op {
                            2 => alu::LSL,
                            3 => alu::LSR,
                            4 => alu::ASR,
                            _ => alu::ROR,
                        };
                        let (v, c) = shift_c(a, ty, b & 0xff, c);
                        if s {
                            self.set_nzc(v, c);
                        }
                        self.r[rdn] = v;
                    }
                    5 => self.dp(alu::ADC, s, rdn, a, b, c),
                    6 => self.dp(alu::SBC, s, rdn, a, b, c),
                    8 => self.dp(alu::TST, true, rdn, a, b, c),
                    9 => self.dp(alu::RSB, s, rdn, b, 0, c),
                    10 => self.dp(alu::CMP, true, rdn, a, b, c),
                    11 => self.dp(alu::CMN, true, rdn, a, b, c),
                    12 => self.dp(alu::ORR, s, rdn, a, b, c),
                    13 => self.op_mul(rdn, a, b, None, s),
                    14 => self.dp(alu::BIC, s, rdn, a, b, c),
                    _ => self.dp(alu::MVN, s, rdn, a, b, c),
                }
            }
            0x11 => {
                let rdn = (r3(i, 0) | if bit(i, 7) { 8 } else { 0 }) as usize;
                let rm = r4(i, 3);
                match (i >> 8) & 3 {
                    0 => {
                        let v = self.r[rdn].wrapping_add(self.r[rm]);
                        self.set_alu(rdn, v);
                    }
                    1 => self.dp(alu::CMP, true, rdn, self.r[rdn], self.r[rm], false),
                    2 => self.set_alu(rdn, self.r[rm]),
                    _ => {
                        let t = self.r[rm];
                        if bit(i, 7) {
                            self.r[14] = self.next | 1;
                        }
                        self.bx(t);
                    }
                }
            }
            0x12 | 0x13 => {
                let addr = (self.r[15] & !3).wrapping_add((i & 0xff) << 2);
                let v = self.rd(bus, addr, 4, !self.privileged())?;
                self.r[r3(i, 8)] = v;
            }
            0x14..=0x27 => return self.t16_ls(bus, i),
            0x28 | 0x29 => self.r[r3(i, 8)] = (self.r[15] & !3).wrapping_add((i & 0xff) << 2),
            0x2a | 0x2b => self.r[r3(i, 8)] = self.r[13].wrapping_add((i & 0xff) << 2),
            0x2c..=0x2f => return self.t16_misc(bus, i),
            0x30 | 0x31 => {
                let rn = r3(i, 8);
                let list = i & 0xff;
                let base = self.r[rn];
                self.stm(bus, base, list, false)?;
                self.r[rn] = base.wrapping_add(4 * list.count_ones());
            }
            0x32 | 0x33 => {
                let rn = r3(i, 8);
                let list = i & 0xff;
                let base = self.r[rn];
                let vals = self.ldm(bus, base, list)?;
                if list & (1 << rn) == 0 {
                    self.r[rn] = base.wrapping_add(4 * list.count_ones());
                }
                for r in 0..8 {
                    if list & (1 << r) != 0 {
                        self.r[r] = vals[r];
                    }
                }
            }
            0x34..=0x37 => {
                let cond = (i >> 8) & 15;
                match cond {
                    14 => self.undefined(),
                    15 => self.svc(),
                    _ => {
                        if self.passed(cond) {
                            let off = ((i << 24) as i32 >> 23) as u32;
                            self.branch(self.r[15].wrapping_add(off));
                        }
                    }
                }
            }
            0x38 | 0x39 => {
                let off = ((i << 21) as i32 >> 20) as u32;
                self.branch(self.r[15].wrapping_add(off));
            }
            _ => self.undefined(),
        }
        Ok(())
    }

    fn t16_ls<B: Bus>(&mut self, bus: &mut B, i: u32) -> Res<()> {
        let rt = r3(i, 0);
        let rn = r3(i, 3);
        let u = !self.privileged();
        let (addr, size, load, signed) = match i >> 12 {
            5 => {
                let addr = self.r[rn].wrapping_add(self.r[r3(i, 6)]);
                match (i >> 9) & 7 {
                    0 => (addr, 4, false, false),
                    1 => (addr, 2, false, false),
                    2 => (addr, 1, false, false),
                    3 => (addr, 1, true, true),
                    4 => (addr, 4, true, false),
                    5 => (addr, 2, true, false),
                    6 => (addr, 1, true, false),
                    _ => (addr, 2, true, true),
                }
            }
            6 => (self.r[rn].wrapping_add(((i >> 6) & 31) << 2), 4, bit(i, 11), false),
            7 => (self.r[rn].wrapping_add((i >> 6) & 31), 1, bit(i, 11), false),
            8 => (self.r[rn].wrapping_add(((i >> 6) & 31) << 1), 2, bit(i, 11), false),
            _ => {
                let rt = r3(i, 8);
                let addr = self.r[13].wrapping_add((i & 0xff) << 2);
                if bit(i, 11) {
                    self.r[rt] = self.rd(bus, addr, 4, u)?;
                } else {
                    self.wr(bus, addr, 4, self.r[rt], u)?;
                }
                return Ok(());
            }
        };
        if load {
            let v = self.rd(bus, addr, size, u)?;
            self.r[rt] = match (signed, size) {
                (true, 1) => v as u8 as i8 as i32 as u32,
                (true, _) => v as u16 as i16 as i32 as u32,
                _ => v,
            };
        } else {
            self.wr(bus, addr, size, self.r[rt], u)?;
        }
        Ok(())
    }

    fn t16_misc<B: Bus>(&mut self, bus: &mut B, i: u32) -> Res<()> {
        let op = (i >> 5) & 0x7f;
        match op {
            0x00..=0x03 => self.r[13] = self.r[13].wrapping_add((i & 0x7f) << 2),
            0x04..=0x07 => self.r[13] = self.r[13].wrapping_sub((i & 0x7f) << 2),
            0x10..=0x17 => {
                let (rd, rm) = (r3(i, 0), r3(i, 3));
                let m = self.r[rm];
                self.r[rd] = match (i >> 6) & 3 {
                    0 => Self::op_extend(3, 0, m, 0),
                    1 => Self::op_extend(2, 0, m, 0),
                    2 => Self::op_extend(7, 0, m, 0),
                    _ => Self::op_extend(6, 0, m, 0),
                };
            }
            0x20..=0x2f => {
                let list = (i & 0xff) | if bit(i, 8) { 1 << 14 } else { 0 };
                let start = self.r[13].wrapping_sub(4 * list.count_ones());
                self.stm(bus, start, list, false)?;
                self.r[13] = start;
            }
            0x32 => {
                if bit(i, 3) {
                    self.undefined();
                }
            }
            0x33 => {
                let imod = if bit(i, 4) { 3 } else { 2 };
                self.op_cps(imod, i & 7, None);
            }
            0x50..=0x57 => {
                let (rd, rm) = (r3(i, 0), r3(i, 3));
                let m = self.r[rm];
                self.r[rd] = match (i >> 6) & 3 {
                    0 => Self::op_rev(0, m),
                    1 => Self::op_rev(1, m),
                    3 => Self::op_rev(2, m),
                    _ => return Ok(self.undefined()),
                };
            }
            0x60..=0x6f => {
                let list = (i & 0xff) | if bit(i, 8) { 1 << 15 } else { 0 };
                let base = self.r[13];
                let vals = self.ldm(bus, base, list)?;
                self.r[13] = base.wrapping_add(4 * list.count_ones());
                for r in 0..8 {
                    if list & (1 << r) != 0 {
                        self.r[r] = vals[r];
                    }
                }
                if list & 0x8000 != 0 {
                    self.bx(vals[15]);
                }
            }
            0x70..=0x77 => self.bkpt(),
            0x78..=0x7f => {
                if i & 15 == 0 {
                    self.hint((i >> 4) & 15);
                } else {
                    self.it = i & 0xff;
                }
            }
            _ if (i >> 8) & 5 == 1 => {
                // CBZ/CBNZ.
                let rn = r3(i, 0);
                let off = (((i >> 9) & 1) << 6) | (((i >> 3) & 31) << 1);
                if (self.r[rn] == 0) != bit(i, 11) {
                    self.branch(self.r[15].wrapping_add(off));
                }
            }
            _ => self.undefined(),
        }
        Ok(())
    }

    pub(crate) fn exec_t32<B: Bus>(&mut self, bus: &mut B, i: u32) -> Res<()> {
        let op1 = (i >> 27) & 3;
        let op2 = (i >> 20) & 0x7f;
        match op1 {
            1 => {
                if op2 & 0x64 == 0 {
                    return self.t32_ldm(bus, i);
                } else if op2 & 0x64 == 4 {
                    return self.t32_dual(bus, i);
                } else if op2 & 0x60 == 0x20 {
                    self.t32_dp_shifted(i);
                } else {
                    return self.t32_coproc(bus, i);
                }
            }
            2 => {
                if bit(i, 15) {
                    return self.t32_branch_misc(bus, i);
                } else if op2 & 0x20 == 0 {
                    self.t32_dp_modimm(i);
                } else {
                    self.t32_dp_plain(i);
                }
            }
            _ => {
                if op2 & 0x40 != 0 {
                    return self.t32_coproc(bus, i);
                }
                match op2 >> 4 {
                    0 | 1 => {
                        if op2 & 0x71 == 0x10 {
                            return self.neon_ls(bus, 0xf400_0000 | (i & 0x00ff_ffff));
                        }
                        return self.t32_ls(bus, i);
                    }
                    2 => self.t32_dp_reg(i),
                    _ => {
                        if op2 & 8 == 0 { self.t32_mul(i) } else { self.t32_mull(i) }
                    }
                }
            }
        }
        Ok(())
    }

    fn t32_ldm<B: Bus>(&mut self, bus: &mut B, i: u32) -> Res<()> {
        let rn = r4(i, 16);
        let (w, l) = (bit(i, 21), bit(i, 20));
        let list = i & 0xffff;
        let count = list.count_ones();
        let base = self.r[rn];
        match (i >> 23) & 3 {
            1 | 2 => {
                let up = (i >> 23) & 3 == 1;
                let start = if up { base } else { base.wrapping_sub(4 * count) };
                let new_base = if up { base.wrapping_add(4 * count) } else { start };
                if l {
                    let vals = self.ldm(bus, start, list)?;
                    if w && list & (1 << rn) == 0 {
                        self.r[rn] = new_base;
                    }
                    let mut li = list & 0x7fff;
                    while li != 0 {
                        let r = li.trailing_zeros() as usize;
                        self.r[r] = vals[r];
                        li &= li - 1;
                    }
                    if list & 0x8000 != 0 {
                        self.bx(vals[15]);
                    }
                } else {
                    self.stm(bus, start, list, false)?;
                    if w {
                        self.r[rn] = new_base;
                    }
                }
            }
            ty => {
                // SRS / RFE: the A32 versions, with P/U from the type.
                let (p, u) = if ty == 0 { (true, false) } else { (false, true) };
                let a = 0xf800_0000 | (p as u32) << 24 | (u as u32) << 23 | (i & 0x0020_0000) | (i & 0x000f_0000)
                    | if l { 0x0010_0000 } else { 0x0040_0000 | (i & 0x1f) };
                return self.exec_arm(bus, a | if l { 0x0a00 } else { 0x0500 });
            }
        }
        Ok(())
    }

    fn t32_dual<B: Bus>(&mut self, bus: &mut B, i: u32) -> Res<()> {
        let rn = r4(i, 16);
        let (rt, rt2) = (r4(i, 12), r4(i, 8));
        let op1 = (i >> 23) & 3;
        let op2 = (i >> 20) & 3;
        let imm = (i & 0xff) << 2;
        match (op1, op2) {
            (0, 0) => {
                let a = self.r[rn].wrapping_add(imm);
                self.r[rt2] = self.op_strex(bus, a, 4, self.r[rt])?;
            }
            (0, 1) => {
                let a = self.r[rn].wrapping_add(imm);
                self.r[rt] = self.op_ldrex(bus, a, 4)?;
            }
            (1, 0) => {
                let a = self.r[rn];
                let rd = r4(i, 0);
                match (i >> 4) & 15 {
                    4 => self.r[rd] = self.op_strex(bus, a, 1, self.r[rt])?,
                    5 => self.r[rd] = self.op_strex(bus, a, 2, self.r[rt])?,
                    7 => self.r[rd] = self.op_strexd(bus, a, self.r[rt], self.r[rt2])?,
                    _ => self.undefined(),
                }
            }
            (1, 1) => {
                let a = self.r[rn];
                match (i >> 4) & 15 {
                    0 | 1 => {
                        let m = self.r[r4(i, 0)];
                        let half = bit(i, 4);
                        let off = if half {
                            self.rd(bus, a.wrapping_add(m << 1), 2, !self.privileged())?
                        } else {
                            self.rd(bus, a.wrapping_add(m), 1, !self.privileged())?
                        };
                        self.branch(self.r[15].wrapping_add(off << 1));
                    }
                    4 => self.r[rt] = self.op_ldrex(bus, a, 1)?,
                    5 => self.r[rt] = self.op_ldrex(bus, a, 2)?,
                    7 => {
                        let (x, y) = self.op_ldrexd(bus, a)?;
                        self.r[rt] = x;
                        self.r[rt2] = y;
                    }
                    _ => self.undefined(),
                }
            }
            _ => {
                let (p, u, w) = (bit(i, 24), bit(i, 23), bit(i, 21));
                let base = if rn == 15 { self.r[15] & !3 } else { self.r[rn] };
                let offaddr = if u { base.wrapping_add(imm) } else { base.wrapping_sub(imm) };
                let addr = if p { offaddr } else { base };
                let user = !self.privileged();
                if op2 & 1 != 0 {
                    let (x, y) = self.op_ldrd(bus, addr, user)?;
                    if w {
                        self.r[rn] = offaddr;
                    }
                    self.r[rt] = x;
                    self.r[rt2] = y;
                } else {
                    self.op_strd(bus, addr, self.r[rt], self.r[rt2], user)?;
                    if w {
                        self.r[rn] = offaddr;
                    }
                }
            }
        }
        Ok(())
    }

    fn t32_dp_shifted(&mut self, i: u32) {
        let op = (i >> 21) & 15;
        let (rn, rd, rm) = (r4(i, 16), r4(i, 8), r4(i, 0));
        let s = bit(i, 20);
        let imm5 = ((i >> 10) & 0x1c) | ((i >> 6) & 3);
        let ty = (i >> 4) & 3;
        if op == 6 {
            if s {
                return self.undefined();
            }
            self.r[rd] = Self::op_pkh(bit(i, 5), self.r[rn], self.r[rm], imm5);
            return;
        }
        let (ty, n) = imm_shift(ty, imm5);
        let (b, sc) = shift_c(self.r[rm], ty, n, self.carry());
        self.t32_dp(op, s, rn, rd, b, sc);
    }

    /// The T32 data-processing ops with their compare and move aliases.
    fn t32_dp(&mut self, op: u32, s: bool, rn: usize, rd: usize, b: u32, sc: bool) {
        let Some(mut aop) = t32_dp_op(op) else { return self.undefined() };
        if rd == 15 && s {
            aop = match aop {
                alu::AND => alu::TST,
                alu::EOR => alu::TEQ,
                alu::ADD => alu::CMN,
                alu::SUB => alu::CMP,
                _ => aop,
            };
        }
        if rn == 15 {
            match aop {
                alu::ORR => aop = alu::MOV,
                alu::ORN => aop = alu::MVN,
                _ => {}
            }
        }
        let a = self.r[rn];
        self.dp(aop, s, rd, a, b, sc);
    }

    fn t32_dp_modimm(&mut self, i: u32) {
        let imm12 = ((i >> 15) & 0x800) | ((i >> 4) & 0x700) | (i & 0xff);
        let (b, sc) = thumb_imm(imm12, self.carry());
        self.t32_dp((i >> 21) & 15, bit(i, 20), r4(i, 16), r4(i, 8), b, sc);
    }

    fn t32_dp_plain(&mut self, i: u32) {
        let rn = r4(i, 16);
        let rd = r4(i, 8);
        let imm12 = ((i >> 15) & 0x800) | ((i >> 4) & 0x700) | (i & 0xff);
        let imm16 = ((i >> 4) & 0xf000) | imm12;
        let lsb = ((i >> 10) & 0x1c) | ((i >> 6) & 3);
        let low5 = i & 31;
        let n = self.r[rn];
        match (i >> 20) & 31 {
            0 => {
                let base = if rn == 15 { self.r[15] & !3 } else { n };
                self.r[rd] = base.wrapping_add(imm12);
            }
            4 => self.r[rd] = imm16,
            10 => {
                let base = if rn == 15 { self.r[15] & !3 } else { n };
                self.r[rd] = base.wrapping_sub(imm12);
            }
            12 => self.r[rd] = (self.r[rd] & 0xffff) | imm16 << 16,
            16 | 18 => {
                if (i >> 20) & 31 == 18 && lsb == 0 {
                    self.r[rd] = self.op_sat16(false, (i & 15) + 1, n);
                } else {
                    self.r[rd] = self.op_sat(false, low5 + 1, n, bit(i, 21) as u32, lsb);
                }
            }
            20 => self.r[rd] = Self::op_bfx(true, n, lsb, low5),
            22 => {
                let src = if rn == 15 { 0 } else { n };
                self.r[rd] = Self::op_bfi(self.r[rd], src, lsb, low5);
            }
            24 | 26 => {
                if (i >> 20) & 31 == 26 && lsb == 0 {
                    self.r[rd] = self.op_sat16(true, i & 15, n);
                } else {
                    self.r[rd] = self.op_sat(true, low5, n, bit(i, 21) as u32, lsb);
                }
            }
            28 => self.r[rd] = Self::op_bfx(false, n, lsb, low5),
            _ => self.undefined(),
        }
    }

    fn t32_branch_misc<B: Bus>(&mut self, bus: &mut B, i: u32) -> Res<()> {
        let op1 = (i >> 12) & 7;
        let op = (i >> 20) & 0x7f;
        let s = (i >> 26) & 1;
        let (j1, j2) = ((i >> 13) & 1, (i >> 11) & 1);
        if op1 & 5 == 0 {
            if op & 0x38 != 0x38 {
                let cond = (i >> 22) & 15;
                let off = (s << 20) | (j2 << 19) | (j1 << 18) | (((i >> 16) & 0x3f) << 12) | ((i & 0x7ff) << 1);
                let off = ((off << 11) as i32 >> 11) as u32;
                if self.passed(cond) {
                    self.branch(self.r[15].wrapping_add(off));
                }
                return Ok(());
            }
            match op {
                0x38 | 0x39 => {
                    let v = self.r[r4(i, 16)];
                    self.op_msr(bit(i, 20), (i >> 8) & 15, v);
                }
                0x3a => {
                    if (i >> 8) & 7 == 0 {
                        self.hint(i & 0xff);
                    } else {
                        let imod = (i >> 9) & 3;
                        let mode = if bit(i, 8) { Some(i & 0x1f) } else { None };
                        self.op_cps(imod, (i >> 5) & 7, mode);
                    }
                }
                0x3b => match (i >> 4) & 15 {
                    2 => self.op_clrex(),
                    4 | 5 => {}
                    6 => self.block_exit = true,
                    _ => self.undefined(),
                },
                0x3c => self.bx(self.r[r4(i, 16)]),
                0x3d => {
                    // SUBS PC, LR, #imm8: exception return.
                    let v = self.r[r4(i, 16)].wrapping_sub(i & 0xff);
                    self.exception_return(v);
                }
                0x3e | 0x3f => self.r[r4(i, 8)] = self.op_mrs(bit(i, 20)),
                _ => self.undefined(),
            }
            let _ = bus;
            return Ok(());
        }
        let i1 = !(j1 ^ s) & 1;
        let i2 = !(j2 ^ s) & 1;
        let off = (s << 24) | (i1 << 23) | (i2 << 22) | (((i >> 16) & 0x3ff) << 12) | ((i & 0x7ff) << 1);
        let off = ((off << 7) as i32 >> 7) as u32;
        match op1 {
            1 | 3 => self.branch(self.r[15].wrapping_add(off)),
            5 | 7 => {
                self.r[14] = self.next | 1;
                self.branch(self.r[15].wrapping_add(off));
            }
            _ => {
                // BLX immediate, to ARM.
                if i & 1 != 0 {
                    self.undefined();
                    return Ok(());
                }
                self.r[14] = self.next | 1;
                self.t = false;
                self.block_exit = true;
                self.next = (self.r[15] & !3).wrapping_add(off);
            }
        }
        Ok(())
    }

    fn t32_ls<B: Bus>(&mut self, bus: &mut B, i: u32) -> Res<()> {
        let size_code = (i >> 21) & 3;
        if size_code == 3 {
            self.undefined();
            return Ok(());
        }
        let size = 1 << size_code;
        let load = bit(i, 20);
        let signed = bit(i, 24);
        let (rn, rt) = (r4(i, 16), r4(i, 12));
        let mut user = !self.privileged();
        let (addr, wb) = if rn == 15 {
            if !load {
                self.undefined();
                return Ok(());
            }
            let base = self.r[15] & !3;
            let imm = i & 0xfff;
            (if bit(i, 23) { base.wrapping_add(imm) } else { base.wrapping_sub(imm) }, None)
        } else if bit(i, 23) {
            (self.r[rn].wrapping_add(i & 0xfff), None)
        } else if bit(i, 11) {
            let (p, u, w) = (bit(i, 10), bit(i, 9), bit(i, 8));
            if !p && !w {
                self.undefined();
                return Ok(());
            }
            let imm = i & 0xff;
            let base = self.r[rn];
            let off = if u { base.wrapping_add(imm) } else { base.wrapping_sub(imm) };
            if p && u && !w {
                user = true;
            }
            (if p { off } else { base }, if w { Some(off) } else { None })
        } else if (i >> 6) & 0x3f == 0 {
            (self.r[rn].wrapping_add(self.r[r4(i, 0)] << ((i >> 4) & 3)), None)
        } else {
            self.undefined();
            return Ok(());
        };
        if load {
            if rt == 15 && size != 4 {
                // PLD, PLDW, PLI.
                return Ok(());
            }
            let v = self.rd(bus, addr, size, user)?;
            let v = match (signed, size) {
                (true, 1) => v as u8 as i8 as i32 as u32,
                (true, 2) => v as u16 as i16 as i32 as u32,
                _ => v,
            };
            if let Some(w) = wb {
                self.r[rn] = w;
            }
            self.set_load(rt, v);
        } else {
            if signed {
                self.undefined();
                return Ok(());
            }
            self.wr(bus, addr, size, self.r[rt], user)?;
            if let Some(w) = wb {
                self.r[rn] = w;
            }
        }
        Ok(())
    }

    fn t32_dp_reg(&mut self, i: u32) {
        let op1 = (i >> 20) & 15;
        let op2 = (i >> 4) & 15;
        let (rn, rd, rm) = (r4(i, 16), r4(i, 8), r4(i, 0));
        let (n, m) = (self.r[rn], self.r[rm]);
        if op2 == 0 && op1 < 8 {
            let ty = op1 >> 1;
            let (v, c) = shift_c(n, ty, m & 0xff, self.carry());
            if bit(i, 20) {
                self.set_nzc(v, c);
            }
            self.set_alu(rd, v);
            return;
        }
        if op1 < 8 && op2 & 8 != 0 {
            let rot = ((i >> 4) & 3) * 8;
            let add = if rn == 15 { 0 } else { n };
            let op = match op1 {
                0 => 3,
                1 => 7,
                2 => 0,
                3 => 4,
                4 => 2,
                5 => 6,
                _ => return self.undefined(),
            };
            self.r[rd] = Self::op_extend(op, add, m, rot);
            return;
        }
        if op1 & 8 != 0 && op2 & 8 == 0 {
            let lane_op = match op1 & 7 {
                1 => 0,
                2 => 1,
                6 => 2,
                5 => 3,
                0 => 4,
                4 => 7,
                _ => return self.undefined(),
            };
            let kind = (op2 & 3) + 1 + if op2 & 4 != 0 { 4 } else { 0 };
            if op2 & 3 == 3 {
                return self.undefined();
            }
            match self.op_parallel(kind, lane_op, n, m) {
                Some(v) => self.r[rd] = v,
                None => self.undefined(),
            }
            return;
        }
        if op1 & 0xc == 8 && op2 & 0xc == 8 {
            match ((op1 & 3), op2 & 3) {
                (0, q) => {
                    let op = match q {
                        0 => 0,
                        1 => 2,
                        2 => 1,
                        _ => 3,
                    };
                    self.op_qadd(op, rd, m, n);
                }
                (1, 0) => self.r[rd] = Self::op_rev(0, m),
                (1, 1) => self.r[rd] = Self::op_rev(1, m),
                (1, 2) => self.r[rd] = Self::op_rev(3, m),
                (1, 3) => self.r[rd] = Self::op_rev(2, m),
                (2, 0) => self.r[rd] = self.op_sel(n, m),
                (3, 0) => self.r[rd] = m.leading_zeros(),
                _ => self.undefined(),
            }
            return;
        }
        self.undefined();
    }

    fn t32_mul(&mut self, i: u32) {
        let op1 = (i >> 20) & 7;
        let op2 = (i >> 4) & 3;
        let (rn, ra, rd, rm) = (r4(i, 16), r4(i, 12), r4(i, 8), r4(i, 0));
        let (n, m) = (self.r[rn], self.r[rm]);
        match op1 {
            0 => match op2 {
                0 if ra == 15 => self.op_mul(rd, n, m, None, false),
                0 => self.op_mul(rd, n, m, Some((self.r[ra], false)), false),
                1 => self.op_mul(rd, n, m, Some((self.r[ra], true)), false),
                _ => self.undefined(),
            },
            1 => {
                let (x, y) = (bit(i, 5), bit(i, 4));
                if ra == 15 {
                    self.op_mul_half(3, rd, ra, n, m, x, y);
                } else {
                    self.op_mul_half(0, rd, ra, n, m, x, y);
                }
            }
            3 => {
                if op2 & 2 != 0 {
                    return self.undefined();
                }
                // SMLAW<y> / SMULW<y>: the shared helper's x selects SMULW.
                self.op_mul_half(1, rd, ra, n, m, ra == 15, bit(i, 4));
            }
            2 | 4 | 5 | 6 => {
                let (op, op2b) = match op1 {
                    2 => (0, op2 & 1),
                    4 => (0, 2 | (op2 & 1)),
                    5 => (5, op2 & 1),
                    _ => (5, 6 | (op2 & 1)),
                };
                if op2 & 2 != 0 || !self.op_smul(op, op2b, rd, ra, n, m) {
                    self.undefined();
                }
            }
            _ => {
                if op2 != 0 {
                    return self.undefined();
                }
                let acc = if ra == 15 { 0 } else { self.r[ra] };
                self.r[rd] = Self::op_usad8(n, m, acc);
            }
        }
    }

    fn t32_mull(&mut self, i: u32) {
        let op1 = (i >> 20) & 7;
        let op2 = (i >> 4) & 15;
        let (rn, lo, hi, rm) = (r4(i, 16), r4(i, 12), r4(i, 8), r4(i, 0));
        let (n, m) = (self.r[rn], self.r[rm]);
        match (op1, op2) {
            (0, 0) => self.op_mull(6, lo, hi, n, m, false),
            (2, 0) => self.op_mull(4, lo, hi, n, m, false),
            (4, 0) => self.op_mull(7, lo, hi, n, m, false),
            (6, 0) => self.op_mull(5, lo, hi, n, m, false),
            (6, 6) => self.op_mull(2, lo, hi, n, m, false),
            (4, 8..=11) => self.op_mul_half(2, hi, lo, n, m, bit(i, 5), bit(i, 4)),
            (4, 12 | 13) => {
                self.op_smul(4, op2 & 1, hi, lo, n, m);
            }
            (5, 12 | 13) => {
                self.op_smul(4, 2 | (op2 & 1), hi, lo, n, m);
            }
            _ => self.undefined(),
        }
    }

    fn t32_coproc<B: Bus>(&mut self, bus: &mut B, i: u32) -> Res<()> {
        if (i >> 24) & 0xef == 0xef {
            // Advanced SIMD data processing: 111U 1111 -> A32 1111 001U.
            let u = (i >> 28) & 1;
            return self.neon_dp(0xf200_0000 | u << 24 | (i & 0x00ff_ffff));
        }
        if i >> 28 == 0xe {
            return self.exec_arm(bus, i);
        }
        self.undefined();
        Ok(())
    }
}
