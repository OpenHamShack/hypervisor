//! Operations whose semantics are the same in ARM and Thumb-2: multiplies,
//! the ARMv6 media instructions, status register moves, exclusives and the
//! coprocessor interface. Each decoder extracts the fields and calls these,
//! so one A8 description has one implementation.
use crate::alu::{shift, ssat, usat, ASR, LSL};
use crate::cp15::Sel;
use crate::{Bus, Cpu, Res};

#[inline(always)]
fn lo16(v: u32) -> i32 {
    v as u16 as i16 as i32
}
#[inline(always)]
fn hi16(v: u32) -> i32 {
    (v >> 16) as u16 as i16 as i32
}

impl Cpu {
    /// MUL/MLA/MLS (`acc` None for MUL). Flags: N and Z only.
    pub(crate) fn op_mul(&mut self, rd: usize, n: u32, m: u32, acc: Option<(u32, bool)>, s: bool) {
        let p = n.wrapping_mul(m);
        let r = match acc {
            None => p,
            Some((a, false)) => p.wrapping_add(a),
            Some((a, true)) => a.wrapping_sub(p),
        };
        if s {
            self.set_nz(r);
        }
        self.r[rd] = r;
    }

    /// The long multiplies, by A32 op1[23:21]: 2 UMAAL, 4 UMULL, 5 UMLAL,
    /// 6 SMULL, 7 SMLAL.
    pub(crate) fn op_mull(&mut self, op: u32, lo: usize, hi: usize, n: u32, m: u32, s: bool) {
        let acc = (self.r[hi] as u64) << 32 | self.r[lo] as u64;
        let r: u64 = match op {
            2 => (n as u64 * m as u64).wrapping_add(self.r[hi] as u64).wrapping_add(self.r[lo] as u64),
            4 => n as u64 * m as u64,
            5 => (n as u64 * m as u64).wrapping_add(acc),
            6 => (n as i32 as i64 * m as i32 as i64) as u64,
            _ => ((n as i32 as i64 * m as i32 as i64) as u64).wrapping_add(acc),
        };
        if s {
            self.nzcv = (self.nzcv & 0x3000_0000) | ((r >> 32) as u32 & 0x8000_0000) | ((r == 0) as u32) << 30;
        }
        self.r[lo] = r as u32;
        self.r[hi] = (r >> 32) as u32;
    }

    /// SMLA<x><y>, SMLAW<y>, SMULW<y>, SMLAL<x><y>, SMUL<x><y>, by A32
    /// op1[22:21] and the x/y halves.
    pub(crate) fn op_mul_half(&mut self, op: u32, rd: usize, ra: usize, n: u32, m: u32, x: bool, y: bool) {
        let nn = if x { hi16(n) } else { lo16(n) };
        let mm = if y { hi16(m) } else { lo16(m) };
        match op {
            0 => {
                let r = (nn as i64 * mm as i64) + self.r[ra] as i32 as i64;
                if r != r as i32 as i64 {
                    self.set_q();
                }
                self.r[rd] = r as u32;
            }
            1 => {
                let r = n as i32 as i64 * mm as i64;
                if !x {
                    let r = r + ((self.r[ra] as i32 as i64) << 16);
                    let v = r >> 16;
                    if v != v as i32 as i64 {
                        self.set_q();
                    }
                    self.r[rd] = v as u32;
                } else {
                    self.r[rd] = (r >> 16) as u32;
                }
            }
            2 => {
                let acc = ((self.r[rd] as u64) << 32 | self.r[ra] as u64) as i64;
                let r = acc.wrapping_add(nn as i64 * mm as i64) as u64;
                self.r[ra] = r as u32;
                self.r[rd] = (r >> 32) as u32;
            }
            _ => self.r[rd] = (nn * mm) as u32,
        }
    }

    /// SMLAD/SMUAD/SMLSD/SMUSD/SMLALD/SMLSLD/SMMLA/SMMUL/SMMLS (A5.4.4):
    /// `op` is A32 op1[22:20], `op2` bits[7:5], `ra` 15 for the non-
    /// accumulating forms.
    pub(crate) fn op_smul(&mut self, op: u32, op2: u32, rd: usize, ra: usize, n: u32, m: u32) -> bool {
        let swap = op2 & 1 != 0;
        let m2 = if swap { m.rotate_right(16) } else { m };
        let p1 = lo16(n) as i64 * lo16(m2) as i64;
        let p2 = hi16(n) as i64 * hi16(m2) as i64;
        match (op, op2 >> 1) {
            (0, 0) | (0, 1) => {
                let sum = if op2 >> 1 == 0 { p1 + p2 } else { p1 - p2 };
                let r = if ra == 15 { sum } else { sum + self.r[ra] as i32 as i64 };
                if r != r as i32 as i64 {
                    self.set_q();
                }
                self.r[rd] = r as u32;
            }
            (4, 0) | (4, 1) => {
                let acc = ((self.r[rd] as u64) << 32 | self.r[ra] as u64) as i64;
                let r = if op2 >> 1 == 0 { acc.wrapping_add(p1 + p2) } else { acc.wrapping_add(p1 - p2) } as u64;
                self.r[ra] = r as u32;
                self.r[rd] = (r >> 32) as u32;
            }
            (5, 0) | (5, 3) => {
                let round = if swap { 0x8000_0000i64 } else { 0 };
                let prod = n as i32 as i64 * m as i32 as i64;
                let acc = if ra == 15 { 0 } else { (self.r[ra] as i32 as i64) << 32 };
                let r = if op2 >> 1 == 0 { acc.wrapping_add(prod) } else { acc.wrapping_sub(prod) };
                self.r[rd] = (r.wrapping_add(round) >> 32) as u32;
            }
            _ => return false,
        }
        true
    }

    /// QADD/QSUB/QDADD/QDSUB: `op` is A32 bits[22:21]. Rd = m op n.
    pub(crate) fn op_qadd(&mut self, op: u32, rd: usize, m: u32, n: u32) {
        let mut b = n as i32 as i64;
        if op & 2 != 0 {
            let (d, q) = ssat(2 * b, 32);
            if q {
                self.set_q();
            }
            b = d as i32 as i64;
        }
        let r = if op & 1 == 0 { m as i32 as i64 + b } else { m as i32 as i64 - b };
        let (v, q) = ssat(r, 32);
        if q {
            self.set_q();
        }
        self.r[rd] = v;
    }

    /// The parallel add/subtract family (A5.4.1). `kind`: 1 signed, 2 signed
    /// saturating, 3 signed halving, 5/6/7 the unsigned ones. `op2`: 0 ADD16,
    /// 1 ASX, 2 SAX, 3 SUB16, 4 ADD8, 7 SUB8.
    pub(crate) fn op_parallel(&mut self, kind: u32, op2: u32, n: u32, m: u32) -> Option<u32> {
        let signed = kind < 4;
        let variant = kind & 3;
        if variant == 0 || matches!(op2, 5 | 6) {
            return None;
        }
        let bytes = op2 >= 4;
        let (w, lanes) = if bytes { (8, 4) } else { (16, 2) };
        let mask = (1u32 << w) - 1;
        let lane = |v: u32, i: u32| -> i32 {
            let x = (v >> (w * i)) & mask;
            if signed { ((x << (32 - w)) as i32) >> (32 - w) } else { x as i32 }
        };
        let mut out = 0u32;
        let mut ge = 0u32;
        for i in 0..lanes {
            let (a, b, add) = match op2 {
                0 | 4 => (lane(n, i), lane(m, i), true),
                3 | 7 => (lane(n, i), lane(m, i), false),
                1 => if i == 0 { (lane(n, 0), lane(m, 1), false) } else { (lane(n, 1), lane(m, 0), true) },
                _ => if i == 0 { (lane(n, 0), lane(m, 1), true) } else { (lane(n, 1), lane(m, 0), false) },
            };
            let v = if add { a + b } else { a - b };
            let r = match variant {
                1 => {
                    let set = if signed { v >= 0 } else if add { v >= 1 << w } else { v >= 0 };
                    if set {
                        ge |= (if bytes { 1 } else { 3 }) << (i * (4 / lanes));
                    }
                    v as u32
                }
                2 => {
                    if signed { ssat(v as i64, w).0 } else { usat(v as i64, w).0 }
                }
                _ => (v >> 1) as u32,
            };
            out |= (r & mask) << (w * i);
        }
        if variant == 1 {
            self.set_ge(ge);
        }
        Some(out)
    }

    /// SEL.
    pub(crate) fn op_sel(&self, n: u32, m: u32) -> u32 {
        let ge = self.ge();
        let mut r = 0;
        for i in 0..4 {
            let byte = 0xffu32 << (8 * i);
            r |= if ge & (1 << i) != 0 { n & byte } else { m & byte };
        }
        r
    }

    /// SSAT/USAT with their shift (sh: 0 LSL, 1 ASR).
    pub(crate) fn op_sat(&mut self, unsigned: bool, to: u32, v: u32, sh: u32, imm: u32) -> u32 {
        let operand = if sh == 0 { shift(v, LSL, imm, false) } else { shift(v, ASR, if imm == 0 { 32 } else { imm }, false) };
        let (r, q) = if unsigned { usat(operand as i32 as i64, to) } else { ssat(operand as i32 as i64, to) };
        if q {
            self.set_q();
        }
        r
    }

    pub(crate) fn op_sat16(&mut self, unsigned: bool, to: u32, v: u32) -> u32 {
        let mut out = 0;
        for half in [lo16(v), hi16(v)].iter().enumerate() {
            let (r, q) = if unsigned { usat(*half.1 as i64, to) } else { ssat(*half.1 as i64, to) };
            if q {
                self.set_q();
            }
            out |= (r & 0xffff) << (16 * half.0);
        }
        out
    }

    /// The extend family: `op` is A32 op1[22:20] (0 SXTB16, 2 SXTB, 3 SXTH,
    /// 4 UXTB16, 6 UXTB, 7 UXTH); `add` the Rn value for the -A forms.
    pub(crate) fn op_extend(op: u32, add: u32, m: u32, rot: u32) -> u32 {
        let v = m.rotate_right(rot);
        match op {
            0 => {
                let lo = (add as u16).wrapping_add(v as u8 as i8 as i16 as u16);
                let hi = ((add >> 16) as u16).wrapping_add((v >> 16) as u8 as i8 as i16 as u16);
                (hi as u32) << 16 | lo as u32
            }
            2 => add.wrapping_add(v as u8 as i8 as i32 as u32),
            3 => add.wrapping_add(v as u16 as i16 as i32 as u32),
            4 => {
                let lo = (add as u16).wrapping_add(v as u8 as u16);
                let hi = ((add >> 16) as u16).wrapping_add((v >> 16) as u8 as u16);
                (hi as u32) << 16 | lo as u32
            }
            6 => add.wrapping_add(v & 0xff),
            _ => add.wrapping_add(v & 0xffff),
        }
    }

    pub(crate) fn op_pkh(tb: bool, n: u32, m: u32, imm: u32) -> u32 {
        if tb {
            let s = shift(m, ASR, if imm == 0 { 32 } else { imm }, false);
            (n & 0xffff_0000) | (s & 0xffff)
        } else {
            (n & 0xffff) | (shift(m, LSL, imm, false) & 0xffff_0000)
        }
    }

    pub(crate) fn op_usad8(n: u32, m: u32, acc: u32) -> u32 {
        let mut s = acc;
        for i in 0..4 {
            let a = (n >> (8 * i)) & 0xff;
            let b = (m >> (8 * i)) & 0xff;
            s = s.wrapping_add(a.abs_diff(b));
        }
        s
    }

    pub(crate) fn op_rev(op: u32, m: u32) -> u32 {
        match op {
            0 => m.swap_bytes(),
            1 => ((m & 0x00ff_00ff) << 8) | ((m >> 8) & 0x00ff_00ff),
            2 => (m as u16).swap_bytes() as i16 as i32 as u32,
            _ => m.reverse_bits(),
        }
    }

    pub(crate) fn op_bfi(d: u32, n: u32, lsb: u32, msb: u32) -> u32 {
        if msb < lsb {
            return d;
        }
        let width = msb - lsb + 1;
        let mask = if width == 32 { u32::MAX } else { ((1u32 << width) - 1) << lsb };
        (d & !mask) | ((n << lsb) & mask)
    }

    pub(crate) fn op_bfx(signed: bool, n: u32, lsb: u32, widthm1: u32) -> u32 {
        let msb = lsb + widthm1;
        if msb > 31 {
            return 0;
        }
        let v = n << (31 - msb);
        if signed { ((v as i32) >> (31 - widthm1)) as u32 } else { v >> (31 - widthm1) }
    }

    /// MRS: the execution state bits other than E read as zero (B1.3.3).
    pub(crate) fn op_mrs(&self, spsr: bool) -> u32 {
        if spsr { self.spsr() } else { self.cpsr() & !0x0700_fc20 }
    }

    /// MSR; `mask` is the f/s/x/c field mask (bits 3..0).
    pub(crate) fn op_msr(&mut self, spsr: bool, mask: u32, v: u32) {
        if spsr {
            let mut bytes = 0;
            for i in 0..4 {
                if mask & (1 << i) != 0 {
                    bytes |= 0xff << (8 * i);
                }
            }
            let s = self.spsr();
            self.set_spsr((s & !bytes) | (v & bytes));
        } else {
            self.write_cpsr_by_instr(v, mask);
        }
    }

    /// CPS: `imod` 2 enable / 3 disable the A/I/F set in `aif`; optionally
    /// change mode. NOP in User mode.
    pub(crate) fn op_cps(&mut self, imod: u32, aif: u32, mode: Option<u32>) {
        if !self.privileged() {
            return;
        }
        let mut v = self.cpsr();
        if imod & 2 != 0 {
            let bits = aif << 6;
            if imod & 1 != 0 { v |= bits } else { v &= !bits }
        }
        if let Some(m) = mode {
            v = (v & !0x1f) | m;
        }
        self.write_cpsr_by_instr(v, if mode.is_some() || imod & 2 != 0 { 3 } else { 0 });
    }

    pub(crate) fn op_ldrex<B: Bus>(&mut self, bus: &mut B, addr: u32, size: u32) -> Res<u32> {
        self.align(addr, size, false)?;
        let v = self.rd(bus, addr, size, !self.privileged())?;
        self.excl = Some(addr);
        Ok(v)
    }

    /// STREX: 0 if the store happened. The monitor is cleared either way.
    pub(crate) fn op_strex<B: Bus>(&mut self, bus: &mut B, addr: u32, size: u32, v: u32) -> Res<u32> {
        self.align(addr, size, true)?;
        if self.excl.take() == Some(addr) {
            self.wr(bus, addr, size, v, !self.privileged())?;
            Ok(0)
        } else {
            Ok(1)
        }
    }
    pub(crate) fn op_ldrexd<B: Bus>(&mut self, bus: &mut B, addr: u32) -> Res<(u32, u32)> {
        self.align(addr, 8, false)?;
        let u = !self.privileged();
        let a = self.rd(bus, addr, 4, u)?;
        let b = self.rd(bus, addr.wrapping_add(4), 4, u)?;
        self.excl = Some(addr);
        Ok((a, b))
    }
    pub(crate) fn op_strexd<B: Bus>(&mut self, bus: &mut B, addr: u32, a: u32, b: u32) -> Res<u32> {
        self.align(addr, 8, true)?;
        if self.excl.take() == Some(addr) {
            let u = !self.privileged();
            self.wr(bus, addr, 4, a, u)?;
            self.wr(bus, addr.wrapping_add(4), 4, b, u)?;
            Ok(0)
        } else {
            Ok(1)
        }
    }
    pub(crate) fn op_clrex(&mut self) {
        self.excl = None;
    }

    /// LDRD/STRD need word alignment (A3.2.1, SCTLR.U is always 1 on v7).
    pub(crate) fn op_ldrd<B: Bus>(&mut self, bus: &mut B, addr: u32, user: bool) -> Res<(u32, u32)> {
        self.align(addr, 4, false)?;
        Ok((self.rd(bus, addr, 4, user)?, self.rd(bus, addr.wrapping_add(4), 4, user)?))
    }
    pub(crate) fn op_strd<B: Bus>(&mut self, bus: &mut B, addr: u32, a: u32, b: u32, user: bool) -> Res<()> {
        self.align(addr, 4, true)?;
        self.wr(bus, addr, 4, a, user)?;
        self.wr(bus, addr.wrapping_add(4), 4, b, user)
    }

    /// MCR/MRC and MCRR/MRRC on any coprocessor other than VFP's 10 and 11.
    /// Only CP15 exists; everything else, and CP14 (debug) beyond its ID
    /// reads, is UNDEFINED. Returns false for UNDEFINED.
    pub(crate) fn op_mcr<B: Bus>(&mut self, bus: &mut B, insn: u32) -> bool {
        let cp = (insn >> 8) & 15;
        let rt = ((insn >> 12) & 15) as usize;
        let s = Sel { opc1: (insn >> 21) & 7, crn: (insn >> 16) & 15, crm: insn & 15, opc2: (insn >> 5) & 7 };
        if cp != 15 {
            return false;
        }
        if insn & (1 << 20) != 0 {
            let Some(v) = self.cp15_read(s) else { return false };
            if rt == 15 {
                self.nzcv = v & 0xf000_0000;
            } else {
                self.r[rt] = v;
            }
            true
        } else {
            let v = self.r[rt];
            self.cp15_write(bus, s, v)
        }
    }
}
