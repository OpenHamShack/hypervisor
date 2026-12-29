//! Cortex-A9 Advanced SIMDv1, from DDI 0406C.d A7/A8 and A2.7.
//! ARM and Thumb share this decoder after the existing Thumb encoding mapping.
//! All operands are snapshotted before destination writes, including aliases.
use crate::vfp::{Fmt, Op};
use crate::{Bus, Cpu, Res};

mod memory;

const QC: u32 = 1 << 27;
fn mask(bits: u32) -> u64 {
    u64::MAX >> (64 - bits)
}
fn lane(v: u128, k: usize, bits: u32) -> u64 {
    (v >> (k as u32 * bits)) as u64 & mask(bits)
}
fn put(v: &mut u128, k: usize, bits: u32, x: u64) {
    let shift = k as u32 * bits;
    *v = (*v & !((mask(bits) as u128) << shift)) | ((x & mask(bits)) as u128) << shift;
}
fn signed(x: u64, bits: u32) -> i128 {
    ((x << (64 - bits)) as i64 >> (64 - bits)) as i128
}
fn value(x: u64, bits: u32, unsigned: bool) -> i128 {
    if unsigned { x as i128 } else { signed(x, bits) }
}
fn polynomial(a: u64, b: u64, bits: u32) -> u64 {
    let mut r = 0;
    for k in 0..bits {
        if b & (1 << k) != 0 {
            r ^= a << k;
        }
    }
    r
}
fn sat(x: i128, bits: u32, unsigned: bool) -> (u64, bool) {
    let (lo, hi) = if unsigned {
        (0, (1i128 << bits) - 1)
    } else {
        (-(1i128 << (bits - 1)), (1i128 << (bits - 1)) - 1)
    };
    (x.clamp(lo, hi) as u64 & mask(bits), x < lo || x > hi)
}

impl Cpu {
    fn neon_enabled(&self) -> bool {
        self.vfp_enabled() && self.cp15.cpacr & (1 << 31) == 0
    }
    fn nv(&self, d: usize, q: bool) -> u128 {
        self.vfp.d[d] as u128 | if q { (self.vfp.d[d + 1] as u128) << 64 } else { 0 }
    }
    fn ns(&mut self, d: usize, q: bool, v: u128) {
        self.vfp.d[d] = v as u64;
        if q {
            self.vfp.d[d + 1] = (v >> 64) as u64;
        }
    }
    fn nq(&mut self, x: i128, bits: u32, unsigned: bool) -> u64 {
        let (v, overflow) = sat(x, bits, unsigned);
        if overflow {
            self.fpflag(QC);
        }
        v
    }
    fn nshift(
        &mut self,
        x: u64,
        bits: u32,
        shift: i32,
        unsigned: bool,
        rounding: bool,
        saturating: bool,
        to_unsigned: bool,
    ) -> u64 {
        let v = value(x, bits, unsigned);
        if shift >= 0 {
            if saturating {
                if shift >= bits as i32 {
                    return self.nq(
                        if v < 0 {
                            -1i128 << bits
                        } else if v > 0 {
                            1i128 << bits
                        } else {
                            0
                        },
                        bits,
                        unsigned || to_unsigned,
                    );
                }
                return self.nq(v << shift, bits, unsigned || to_unsigned);
            }
            return if shift >= bits as i32 {
                0
            } else {
                (x << shift) & mask(bits)
            };
        }
        let sh = (-shift) as u32;
        if rounding {
            if sh > bits {
                return 0;
            }
            ((v + (1i128 << (sh - 1))) >> sh) as u64 & mask(bits)
        } else if sh >= bits {
            if v < 0 { mask(bits) } else { 0 }
        } else {
            (v >> sh) as u64 & mask(bits)
        }
    }

    pub(crate) fn neon_transfer(&mut self, i: u32) {
        let l = i & (1 << 20) != 0;
        let a = (i >> 21) & 7;
        let rt = ((i >> 12) & 15) as usize;
        let dreg = ((((i >> 7) & 1) << 4) | ((i >> 16) & 15)) as usize;
        let opc1 = (i >> 21) & 3;
        let opc2 = (i >> 5) & 3;
        if !l && a & 4 != 0 {
            // VDUP from a core register.
            if (i >> 6) & 1 != 0 {
                return self.undefined();
            }
            let be = ((i >> 21) & 2) | ((i >> 5) & 1);
            let v = self.r[rt];
            let lane = match be {
                0 => v as u64 | (v as u64) << 32,
                1 => (v & 0xffff) as u64 * 0x0001_0001_0001_0001,
                2 => (v & 0xff) as u64 * 0x0101_0101_0101_0101,
                _ => return self.undefined(),
            };
            let q = (i >> 21) & 1 != 0;
            if !self.neon_enabled() || (q && dreg & 1 != 0) || rt == 15 {
                return self.undefined();
            }
            self.vfp.d[dreg] = lane;
            if q {
                self.vfp.d[dreg + 1] = lane;
            }
            return;
        }
        let (size, idx) = if opc1 & 2 != 0 {
            (8, ((opc1 & 1) << 2) | opc2)
        } else if opc2 & 1 != 0 {
            (16, ((opc1 & 1) << 1) | (opc2 >> 1))
        } else if opc2 == 0 {
            (32, opc1 & 1)
        } else {
            return self.undefined();
        };
        if rt == 15 || (size != 32 && !self.neon_enabled()) || (l && size == 32 && i & (1 << 23) != 0) {
            return self.undefined();
        }
        let sh = size * idx;
        let mask = if size == 32 { 0xffff_ffffu64 } else { (1u64 << size) - 1 };
        if l {
            let v = (self.vfp.d[dreg] >> sh) & mask;
            let u = (i >> 23) & 1 != 0;
            self.r[rt] = match (size, u) {
                (8, false) => v as u8 as i8 as i32 as u32,
                (16, false) => v as u16 as i16 as i32 as u32,
                _ => v as u32,
            };
        } else {
            let d = &mut self.vfp.d[dreg];
            *d = (*d & !(mask << sh)) | ((self.r[rt] as u64 & mask) << sh);
        }
    }

    pub(crate) fn neon_dp(&mut self, i: u32) -> Res<()> {
        if !self.neon_enabled() {
            self.undefined();
            return Ok(());
        }
        let d = (((i >> 18) & 16) | ((i >> 12) & 15)) as usize;
        let n = (((i >> 3) & 16) | ((i >> 16) & 15)) as usize;
        let m = (((i >> 1) & 16) | (i & 15)) as usize;
        let q = i & 64 != 0;
        if i & (1 << 23) == 0 {
            if q && (d | n | m) & 1 != 0 {
                self.undefined();
            } else {
                self.neon_same(i, d, n, m, q);
            }
        } else if i & 16 != 0 {
            if i & 0x0038_0080 == 0 {
                self.neon_immediate(i, d, q);
            } else {
                self.neon_shift(i, d, m, q);
            }
        } else if (i >> 20) & 3 != 3 {
            if i & 64 != 0 {
                self.neon_scalar(i, d, n);
            } else {
                self.neon_different(i, d, n, m);
            }
        } else if i & (1 << 24) == 0 {
            let offset = ((i >> 8) & 15) as u32 * 8;
            if (!q && offset >= 64) || (q && (d | n | m) & 1 != 0) {
                self.undefined();
            } else {
                let a = self.nv(n, q);
                let b = self.nv(m, q);
                let width = if q { 128 } else { 64 };
                let v = if offset == 0 {
                    a
                } else {
                    a >> offset | b << (width - offset)
                };
                self.ns(d, q, v);
            }
        } else if i & 0x800 == 0 {
            self.neon_misc(i, d, m, q);
        } else if i & 0xc00 == 0x800 {
            let len = ((i >> 8) & 3) as usize + 1;
            if n + len > 32 {
                self.undefined();
            } else {
                let indexes = self.vfp.d[m];
                let mut out = if i & 64 != 0 { self.vfp.d[d] } else { 0 };
                for k in 0..8 {
                    let index = ((indexes >> (k * 8)) & 255) as usize;
                    if index < len * 8 {
                        out = (out & !(255 << (k * 8)))
                            | ((self.vfp.d[n + index / 8] >> ((index % 8) * 8)) & 255) << (k * 8);
                    }
                }
                self.vfp.d[d] = out;
            }
        } else if i & 0xf00 == 0xc00 {
            let imm = (i >> 16) & 15;
            if imm == 0 || (q && d & 1 != 0) {
                self.undefined();
            } else {
                let size = imm.trailing_zeros();
                if size > 2 {
                    self.undefined();
                } else {
                    let bits = 8 << size;
                    let index = imm >> (size + 1);
                    let x = lane(self.vfp.d[m] as u128, index as usize, bits);
                    let mut out = 0;
                    for k in 0..(if q { 128 } else { 64 }) / bits {
                        put(&mut out, k as usize, bits, x);
                    }
                    self.ns(d, q, out);
                }
            }
        } else {
            self.undefined();
        }
        Ok(())
    }

    fn neon_immediate(&mut self, i: u32, d: usize, q: bool) {
        if q && d & 1 != 0 {
            return self.undefined();
        }
        let imm = ((i >> 17) & 128) | ((i >> 12) & 112) | (i & 15);
        let cmode = (i >> 8) & 15;
        let op = i & 32 != 0;
        let word = match cmode {
            0..=7 => imm << (8 * (cmode >> 1)),
            8..=11 => {
                let h = imm << (8 * ((cmode >> 1) & 1));
                h | h << 16
            }
            12 => imm << 8 | 255,
            13 => imm << 16 | 65535,
            14 => imm * 0x0101_0101,
            15 if !op => {
                (imm & 128) << 24
                    | ((imm & 64) ^ 64) << 24
                    | (if imm & 64 != 0 { 31 } else { 0 }) << 25
                    | (imm & 63) << 19
            }
            _ => return self.undefined(),
        };
        let mut v = word as u64 | (word as u64) << 32;
        if cmode == 14 && op {
            v = 0;
            for k in 0..8 {
                if imm & (1 << k) != 0 {
                    v |= 255u64 << (8 * k);
                }
            }
        } else if op {
            v = !v;
        }
        let v = v as u128 | if q { (v as u128) << 64 } else { 0 };
        let old = self.nv(d, q);
        self.ns(
            d,
            q,
            if cmode < 12 && cmode & 1 != 0 {
                if op { old & v } else { old | v }
            } else {
                v
            },
        );
    }

    fn neon_same(&mut self, i: u32, d: usize, n: usize, m: usize, q: bool) {
        let size = (i >> 20) & 3;
        let bits = 8 << size;
        let op = (i >> 8) & 15;
        let b = i & 16 != 0;
        let u = i & (1 << 24) != 0;
        let (a, c, old) = (self.nv(n, q), self.nv(m, q), self.nv(d, q));
        if op == 1 && b {
            let out = match (u, size) {
                (false, 0) => a & c,
                (false, 1) => a & !c,
                (false, 2) => a | c,
                (false, 3) => a | !c,
                (true, 0) => a ^ c,
                (true, 1) => (old & a) | (!old & c),
                (true, 2) => (old & !c) | (a & c),
                (true, 3) => (old & c) | (a & !c),
                _ => unreachable!(),
            };
            return self.ns(d, q, out);
        }
        if op >= 12 {
            if size & 1 != 0
                || op == 12
                || (op == 13 && b && u && size != 0)
                || (op == 14 && !u && (b || size != 0))
                || (op == 15 && b && u)
            {
                return self.undefined();
            }
            return self.neon_float(i, d, n, m, q);
        }
        if (size == 3 && !(matches!(op, 4 | 5) || (matches!(op, 0 | 2) && b) || (op == 8 && !b)))
            || (op == 11 && !b && (size == 0 || size == 3))
            || (op == 11 && b && (u || q))
            || (op == 10 && q)
            || (op == 9 && b && u && size != 0)
        {
            return self.undefined();
        }
        let count = (if q { 128 } else { 64 }) / bits;
        let mut out = 0;
        for k in 0..count as usize {
            let (x, y) = (lane(a, k, bits), lane(c, k, bits));
            let (sx, sy) = (value(x, bits, u), value(y, bits, u));
            let v = match (op, b) {
                (0, false) => ((sx + sy) >> 1) as u64,
                (0, true) => self.nq(sx + sy, bits, u),
                (1, false) => ((sx + sy + 1) >> 1) as u64,
                (2, false) => ((sx - sy) >> 1) as u64,
                (2, true) => self.nq(sx - sy, bits, u),
                (3, false) => {
                    if sx > sy {
                        mask(bits)
                    } else {
                        0
                    }
                }
                (3, true) => {
                    if sx >= sy {
                        mask(bits)
                    } else {
                        0
                    }
                }
                (4 | 5, _) => self.nshift(y, bits, x as u8 as i8 as i32, u, op == 5, b, false),
                (6, _) => {
                    if (sx < sy) == b {
                        x
                    } else {
                        y
                    }
                }
                (7, _) => (sx - sy).unsigned_abs() as u64 + if b { lane(old, k, bits) } else { 0 },
                (8, false) => {
                    if u {
                        x.wrapping_sub(y)
                    } else {
                        x.wrapping_add(y)
                    }
                }
                (8, true) => {
                    if if u { x == y } else { x & y != 0 } {
                        mask(bits)
                    } else {
                        0
                    }
                }
                (9, false) => {
                    if u {
                        lane(old, k, bits).wrapping_sub(x.wrapping_mul(y))
                    } else {
                        lane(old, k, bits).wrapping_add(x.wrapping_mul(y))
                    }
                }
                (9, true) => {
                    if u {
                        polynomial(x, y, bits)
                    } else {
                        x.wrapping_mul(y)
                    }
                }
                (10, _) | (11, true) => {
                    let source = if k < count as usize / 2 { a } else { c };
                    let index = (k % (count as usize / 2)) * 2;
                    let (p, r) = (lane(source, index, bits), lane(source, index + 1, bits));
                    if op == 11 {
                        p.wrapping_add(r)
                    } else if (value(p, bits, u) < value(r, bits, u)) == b {
                        p
                    } else {
                        r
                    }
                }
                (11, false) => {
                    let product = signed(x, bits) * signed(y, bits) * 2 + if u { 1i128 << (bits - 1) } else { 0 };
                    self.nq(product >> bits, bits, false)
                }
                _ => return self.undefined(),
            };
            put(&mut out, k, bits, v);
        }
        self.ns(d, q, out);
    }

    fn neon_float(&mut self, i: u32, d: usize, n: usize, m: usize, q: bool) {
        let (a, b, old) = (self.nv(n, q), self.nv(m, q), self.nv(d, q));
        let (op, bit, u, high) = ((i >> 8) & 15, i & 16 != 0, i & (1 << 24) != 0, i & (1 << 21) != 0);
        if (op == 13 && !bit && u && !high || op == 15 && !bit && u) && q {
            return self.undefined();
        }
        let saved = self.vfp.fpscr;
        self.vfp.fpscr = (saved & !(3 << 22)) | (3 << 24);
        let count = if q { 4 } else { 2 };
        let mut out = 0;
        for k in 0..count {
            let (mut x, mut y) = (lane(a, k, 32), lane(b, k, 32));
            if (op == 13 && !bit && u && !high) || (op == 15 && !bit && u) {
                let source = if k == 0 { a } else { b };
                x = lane(source, 0, 32);
                y = lane(source, 1, 32);
            }
            x = self.fp_in(Fmt::S, x, true);
            y = self.fp_in(Fmt::S, y, true);
            let xf = f32::from_bits(x as u32);
            let yf = f32::from_bits(y as u32);
            let result = match (op, bit) {
                (13, false) => {
                    let r = self.fp_arith(Fmt::S, if high { Op::Sub } else { Op::Add }, x, y);
                    if u && high { r & 0x7fff_ffff } else { r }
                }
                (13, true) => {
                    let p = self.fp_arith(Fmt::S, Op::Mul, x, y);
                    if u {
                        p
                    } else {
                        self.fp_arith(Fmt::S, if high { Op::Sub } else { Op::Add }, lane(old, k, 32), p)
                    }
                }
                (14, _) => {
                    let nan = xf.is_nan() || yf.is_nan();
                    if nan
                        && (u
                            || (x & 0x7fc0_0000 == 0x7f80_0000 && x & 0x3f_ffff != 0)
                            || (y & 0x7fc0_0000 == 0x7f80_0000 && y & 0x3f_ffff != 0))
                    {
                        self.fpflag(1);
                    }
                    let (xf, yf) = if bit { (xf.abs(), yf.abs()) } else { (xf, yf) };
                    if !nan
                        && if !u {
                            xf == yf
                        } else if high {
                            xf > yf
                        } else {
                            xf >= yf
                        }
                    {
                        0xffff_ffff
                    } else {
                        0
                    }
                }
                (15, false) => {
                    if let Some(nan) = self.process_nans(Fmt::S, x, y) {
                        nan
                    } else if xf == 0.0 && yf == 0.0 {
                        if high { x | y } else { x & y }
                    } else if (xf < yf) == high {
                        x
                    } else {
                        y
                    }
                }
                (15, true) => {
                    if let Some(nan) = self.process_nans(Fmt::S, x, y) {
                        nan
                    } else {
                        let p = if (xf.is_infinite() && yf == 0.0) || (yf.is_infinite() && xf == 0.0) {
                            0
                        } else {
                            self.fp_arith(Fmt::S, Op::Mul, x, y)
                        };
                        if high {
                            // Halved subtraction rounds once, after division by two.
                            let pd = f32::from_bits(p as u32) as f64;
                            let r = self.fp_arith(Fmt::D, Op::Sub, 3f64.to_bits(), pd.to_bits());
                            let r = f64::from_bits(r) * 0.5;
                            self.fp_convert(Fmt::D, Fmt::S, r.to_bits())
                        } else {
                            self.fp_arith(Fmt::S, Op::Sub, 2f32.to_bits() as u64, p)
                        }
                    }
                }
                _ => unreachable!(),
            };
            put(&mut out, k, 32, result);
        }
        self.vfp.fpscr = saved | (self.vfp.fpscr & 0x9f);
        self.ns(d, q, out);
    }

    fn neon_different(&mut self, i: u32, d: usize, n: usize, m: usize) {
        let bits = 8 << ((i >> 20) & 3);
        let op = (i >> 8) & 15;
        let u = i & (1 << 24) != 0;
        let narrow = matches!(op, 4 | 6);
        let wide = matches!(op, 1 | 3);
        if (if narrow {
            (n | m) & 1 != 0
        } else {
            d & 1 != 0 || (wide && n & 1 != 0)
        }) || op == 15
            || (matches!(op, 9 | 11 | 13) && (u || bits == 8))
            || (op == 14 && (u || bits != 8))
        {
            return self.undefined();
        }
        let a = self.nv(n, narrow || wide);
        let b = self.nv(m, narrow);
        let old = self.nv(d, !narrow);
        let mut out = 0;
        for k in 0..(64 / bits) as usize {
            if narrow {
                let x = lane(a, k, bits * 2);
                let y = lane(b, k, bits * 2);
                let r = if op == 4 { x.wrapping_add(y) } else { x.wrapping_sub(y) };
                let r = r.wrapping_add(if u { 1 << (bits - 1) } else { 0 }) & mask(bits * 2);
                put(&mut out, k, bits, r >> bits);
                continue;
            }
            let x = value(
                lane(a, k, if wide { bits * 2 } else { bits }),
                if wide { bits * 2 } else { bits },
                u,
            );
            let y = value(lane(b, k, bits), bits, u);
            let accum = lane(old, k, bits * 2);
            let v = match op {
                0 | 1 => (x + y) as u64,
                2 | 3 => (x - y) as u64,
                5 | 7 => ((x - y).unsigned_abs() as u64).wrapping_add(if op == 5 { accum } else { 0 }),
                8 => accum.wrapping_add((x * y) as u64),
                10 => accum.wrapping_sub((x * y) as u64),
                9 | 11 | 13 => {
                    let p = self.nq(2 * x * y, bits * 2, false);
                    if op == 13 {
                        p
                    } else {
                        self.nq(
                            signed(accum, bits * 2)
                                + if op == 9 {
                                    signed(p, bits * 2)
                                } else {
                                    -signed(p, bits * 2)
                                },
                            bits * 2,
                            false,
                        )
                    }
                }
                12 => (x * y) as u64,
                14 => polynomial(lane(a, k, bits), lane(b, k, bits), bits),
                _ => return self.undefined(),
            };
            put(&mut out, k, bits * 2, v);
        }
        self.ns(d, !narrow, out);
    }

    fn neon_scalar(&mut self, i: u32, d: usize, n: usize) {
        let size = (i >> 20) & 3;
        let bits = 8 << size;
        let op = (i >> 8) & 15;
        let u = i & (1 << 24) != 0;
        let long = matches!(op, 2 | 3 | 6 | 7 | 10 | 11);
        let q = long || u;
        let float = matches!(op, 1 | 5 | 9);
        if size == 0
            || (float && size != 2)
            || (q && d & 1 != 0)
            || (!long && q && n & 1 != 0)
            || op >= 14
            || (matches!(op, 3 | 7 | 11) && u)
        {
            return self.undefined();
        }
        let (m, index) = if size == 1 {
            ((i & 7) as usize, (((i >> 5) & 1) << 1 | ((i >> 3) & 1)) as usize)
        } else {
            ((i & 15) as usize, ((i >> 5) & 1) as usize)
        };
        let scalar = lane(self.vfp.d[m] as u128, index, bits);
        let a = self.nv(n, q && !long);
        let old = self.nv(d, q);
        let saved = self.vfp.fpscr;
        if float {
            self.vfp.fpscr = (saved & !(3 << 22)) | (3 << 24);
        }
        let mut out = 0;
        let destbits = if long { bits * 2 } else { bits };
        for k in 0..(if q { 128 } else { 64 }) / destbits {
            let x = lane(a, k as usize, bits);
            let accum = lane(old, k as usize, destbits);
            let v = if float {
                let p = self.fp_arith(Fmt::S, Op::Mul, x, scalar);
                if op == 9 {
                    p
                } else {
                    self.fp_arith(Fmt::S, if op == 5 { Op::Sub } else { Op::Add }, accum, p)
                }
            } else if matches!(op, 3 | 7 | 11) {
                let p = self.nq(2 * signed(x, bits) * signed(scalar, bits), destbits, false);
                if op == 11 {
                    p
                } else {
                    self.nq(
                        signed(accum, destbits)
                            + if op == 3 {
                                signed(p, destbits)
                            } else {
                                -signed(p, destbits)
                            },
                        destbits,
                        false,
                    )
                }
            } else if matches!(op, 12 | 13) {
                self.nq(
                    (2 * signed(x, bits) * signed(scalar, bits) + if op == 13 { 1i128 << (bits - 1) } else { 0 })
                        >> bits,
                    bits,
                    false,
                )
            } else {
                let p = (value(x, bits, long && u) * value(scalar, bits, long && u)) as u64;
                match op {
                    0 | 2 => accum.wrapping_add(p),
                    4 | 6 => accum.wrapping_sub(p),
                    8 | 10 => p,
                    _ => return self.undefined(),
                }
            };
            put(&mut out, k as usize, destbits, v);
        }
        if float {
            self.vfp.fpscr = saved | (self.vfp.fpscr & 0x9f);
        }
        self.ns(d, q, out);
    }

    fn neon_shift(&mut self, i: u32, d: usize, m: usize, q: bool) {
        let imm = ((i >> 16) & 63) | ((i >> 1) & 64);
        let bits = 1 << (31 - imm.leading_zeros());
        let op = (i >> 8) & 15;
        let u = i & (1 << 24) != 0;
        let narrow = matches!(op, 8 | 9);
        let long = op == 10;
        if (if narrow {
            m & 1 != 0 || bits == 64
        } else if long {
            d & 1 != 0 || q || bits == 64
        } else {
            q && (d | m) & 1 != 0
        }) || matches!(op, 11 | 12 | 13)
            || (op == 4 && !u)
            || (op >= 14 && bits != 32)
        {
            return self.undefined();
        }
        let a = self.nv(m, narrow || (!long && q));
        let old = self.nv(d, !narrow && (q || long));
        let mut out = 0;
        let srcbits = if narrow { bits * 2 } else { bits };
        let destbits = if long { bits * 2 } else { bits };
        let count = if narrow || long {
            64 / bits
        } else {
            (if q { 128 } else { 64 }) / bits
        };
        let saved = self.vfp.fpscr;
        if op >= 14 {
            self.vfp.fpscr = (saved & !(3 << 22)) | (3 << 24);
        }
        for k in 0..count {
            let x = lane(a, k as usize, srcbits);
            let prev = lane(old, k as usize, destbits);
            let right = bits * 2 - imm;
            let left = imm - bits;
            let v = match op {
                0..=3 => {
                    let r = self.nshift(x, bits, -(right as i32), u, op >= 2, false, false);
                    if op & 1 != 0 { prev.wrapping_add(r) } else { r }
                }
                4 => {
                    let low = if right == bits { 0 } else { mask(bits) >> right };
                    (prev & !low) | if right == bits { 0 } else { x >> right }
                }
                5 => {
                    if u {
                        (prev & if left == 0 { 0 } else { (1 << left) - 1 }) | (x << left)
                    } else {
                        x << left
                    }
                }
                6 | 7 => {
                    if op == 6 && !u {
                        return self.undefined();
                    }
                    self.nshift(
                        x,
                        bits,
                        left as i32,
                        if op == 6 { false } else { u },
                        false,
                        true,
                        op == 6,
                    )
                }
                8 | 9 => {
                    let rounding = q;
                    let unsigned_input = op == 9 && u;
                    let mut r = value(x, srcbits, unsigned_input);
                    if rounding {
                        r += 1i128 << (right - 1);
                    }
                    r >>= right;
                    if op == 9 || u { self.nq(r, bits, u) } else { r as u64 }
                }
                10 => (value(x, bits, u) << left) as u64,
                14 => self.int_to_fp(Fmt::S, x as u32, u, 64 - imm, 32),
                15 => self.fp_to_int(Fmt::S, x, u, 64 - imm, true, 32) as u64,
                _ => return self.undefined(),
            };
            put(&mut out, k as usize, destbits, v);
        }
        if op >= 14 {
            self.vfp.fpscr = saved | (self.vfp.fpscr & 0x9f);
        }
        self.ns(d, !narrow && (long || q), out);
    }

    fn neon_misc(&mut self, i: u32, d: usize, m: usize, q: bool) {
        let group = (i >> 16) & 3;
        let size = (i >> 18) & 3;
        let bits = 8 << size;
        let op = (i >> 7) & 15;
        let special = group == 2 && op >= 4;
        if !special && q && (d | m) & 1 != 0 {
            return self.undefined();
        }
        if group == 2 && op <= 3 {
            if size == 3 || (op == 0 && size != 0) {
                return self.undefined();
            }
            let a = self.nv(d, q);
            let b = self.nv(m, q);
            if op == 0 {
                self.ns(d, q, b);
                self.ns(m, q, a);
                return;
            }
            let count = (if q { 128 } else { 64 }) / bits;
            let (mut x, mut y) = (0, 0);
            for k in 0..count as usize {
                let (sx, sy, idx) = match op {
                    1 => (if k & 1 == 0 { a } else { b }, if k & 1 == 0 { a } else { b }, (k & !1)),
                    2 => (
                        if k < count as usize / 2 { a } else { b },
                        if k < count as usize / 2 { a } else { b },
                        (k % (count as usize / 2)) * 2,
                    ),
                    3 => (if k & 1 == 0 { a } else { b }, if k & 1 == 0 { a } else { b }, k / 2),
                    _ => unreachable!(),
                };
                let iy = if op == 3 { idx + count as usize / 2 } else { idx + 1 };
                put(&mut x, k, bits, lane(sx, idx, bits));
                put(&mut y, k, bits, lane(sy, iy, bits));
            }
            self.ns(d, q, x);
            self.ns(m, q, y);
            return;
        }
        if group == 2 && matches!(op, 4 | 5 | 6 | 12 | 14) {
            if size == 3 {
                return self.undefined();
            }
            let long = op == 6 || op == 14;
            let half = op == 12 || op == 14;
            if (long && d & 1 != 0) || (!long && m & 1 != 0) || (op == 6 && q) || (half && (q || size != 1)) {
                return self.undefined();
            }
            if half {
                let a = self.nv(m, !long);
                let saved = self.vfp.fpscr;
                self.vfp.fpscr = (saved & !(3 << 22)) | (3 << 24);
                let mut out = 0;
                for k in 0..4 {
                    if long {
                        let r = self.half_to_single(lane(a, k, 16) as u16);
                        put(&mut out, k, 32, r as u64);
                    } else {
                        let r = self.single_to_half(lane(a, k, 32) as u32);
                        put(&mut out, k, 16, r as u64);
                    }
                }
                self.vfp.fpscr = saved | (self.vfp.fpscr & 0x9f);
                self.ns(d, long, out);
                return;
            }
            let a = self.nv(m, !long);
            let mut out = 0;
            for k in 0..(64 / bits) as usize {
                let r = if long {
                    lane(a, k, bits) << bits
                } else {
                    let v = lane(a, k, bits * 2);
                    if op == 4 && !q {
                        v
                    } else {
                        self.nq(value(v, bits * 2, op == 5 && q), bits, q || op == 4)
                    }
                };
                put(&mut out, k, if long { bits * 2 } else { bits }, r);
            }
            self.ns(d, long, out);
            return;
        }
        let a = self.nv(m, q);
        let old = self.nv(d, q);
        let mut out = 0;
        if group == 0 && op <= 2 {
            let block = 64 >> op;
            if bits >= block {
                return self.undefined();
            }
            for k in 0..(if q { 128 } else { 64 }) / bits {
                let index = k ^ (block / bits - 1);
                put(&mut out, k as usize, bits, lane(a, index as usize, bits));
            }
            return self.ns(d, q, out);
        }
        if group == 0 && matches!(op, 4 | 5 | 12 | 13) {
            if size == 3 {
                return self.undefined();
            }
            for k in 0..(if q { 128 } else { 64 }) / (bits * 2) {
                let v = value(lane(a, (k * 2) as usize, bits), bits, op & 1 != 0)
                    + value(lane(a, (k * 2 + 1) as usize, bits), bits, op & 1 != 0);
                let v = (v as u64).wrapping_add(if op >= 12 { lane(old, k as usize, bits * 2) } else { 0 });
                put(&mut out, k as usize, bits * 2, v);
            }
            return self.ns(d, q, out);
        }
        if group == 1 && op & 7 == 5 {
            return self.undefined();
        }
        let float = group == 1 && op & 8 != 0 || group == 3 && op >= 10;
        if ((float || group == 3) && size != 2)
            || (!float && size == 3)
            || (group == 0 && matches!(op, 10 | 11) && size != 0)
        {
            return self.undefined();
        }
        let saved = self.vfp.fpscr;
        if float {
            self.vfp.fpscr = (saved & !(3 << 22)) | (3 << 24);
        }
        for k in 0..(if q { 128 } else { 64 }) / bits {
            let mut x = lane(a, k as usize, bits);
            let sx = signed(x, bits);
            let v = match group {
                0 => match op {
                    8 => {
                        let v = if sx < 0 { !x & mask(bits) } else { x };
                        (v.leading_zeros() - (64 - bits) - 1) as u64
                    }
                    9 => (x.leading_zeros() - (64 - bits)) as u64,
                    10 => x.count_ones() as u64,
                    11 => !x,
                    14 => self.nq(sx.abs(), bits, false),
                    15 => self.nq(-sx, bits, false),
                    _ => return self.undefined(),
                },
                1 => {
                    let testop = op & 7;
                    if float {
                        if testop != 6 && testop != 7 {
                            x = self.fp_in(Fmt::S, x, true);
                        }
                        let xf = f32::from_bits(x as u32);
                        if testop == 6 {
                            x & 0x7fff_ffff
                        } else if testop == 7 {
                            x ^ 0x8000_0000
                        } else {
                            if xf.is_nan() && (testop != 2 || x & 0x0040_0000 == 0) {
                                self.fpflag(1);
                            }
                            let yes = match testop {
                                0 => xf > 0.0,
                                1 => xf >= 0.0,
                                2 => xf == 0.0,
                                3 => xf <= 0.0,
                                4 => xf < 0.0,
                                _ => return self.undefined(),
                            };
                            if yes { mask(bits) } else { 0 }
                        }
                    } else {
                        match testop {
                            6 => sx.abs() as u64,
                            7 => (-sx) as u64,
                            _ => {
                                let yes = match testop {
                                    0 => sx > 0,
                                    1 => sx >= 0,
                                    2 => sx == 0,
                                    3 => sx <= 0,
                                    4 => sx < 0,
                                    _ => return self.undefined(),
                                };
                                if yes { mask(bits) } else { 0 }
                            }
                        }
                    }
                }
                3 => match op {
                    8..=11 => self.neon_estimate(x as u32, op & 1 != 0, op & 2 != 0) as u64,
                    12 | 13 => self.int_to_fp(Fmt::S, x as u32, op & 1 != 0, 0, 32),
                    14 | 15 => self.fp_to_int(Fmt::S, x, op & 1 != 0, 0, true, 32) as u64,
                    _ => return self.undefined(),
                },
                _ => return self.undefined(),
            };
            put(&mut out, k as usize, bits, v);
        }
        if float {
            self.vfp.fpscr = saved | (self.vfp.fpscr & 0x9f);
        }
        self.ns(d, q, out);
    }

    /// The estimate tables are defined by the quantized functions in A2.7.
    /// Integer threshold comparisons implement their rounding exactly.
    fn neon_estimate(&mut self, mut x: u32, root: bool, float: bool) -> u32 {
        let (q, scale, exp, sign) = if float {
            x = self.fp_in(Fmt::S, x as u64, true) as u32;
            let exp = (x >> 23) & 255;
            let sign = x & 0x8000_0000;
            if exp == 255 && x & 0x7f_ffff != 0 {
                if x & 0x40_0000 == 0 {
                    self.fpflag(1);
                }
                return 0x7fc0_0000;
            }
            if x & 0x7fff_ffff == 0 {
                self.fpflag(2);
                return sign | 0x7f80_0000;
            }
            if root && sign != 0 {
                self.fpflag(1);
                return 0x7fc0_0000;
            }
            if exp == 255 {
                return sign;
            }
            if !root && exp >= 253 {
                self.fpflag(8);
                return sign;
            }
            if root {
                (
                    128 + ((x & 0x7f_ffff) >> 16),
                    if exp & 1 != 0 { 1024 } else { 512 },
                    (380 - exp) / 2,
                    0,
                )
            } else {
                (256 + ((x & 0x7f_ffff) >> 15), 0, 253 - exp, sign)
            }
        } else {
            if x < if root { 0x4000_0000 } else { 0x8000_0000 } {
                return u32::MAX;
            }
            if root {
                (
                    if x < 0x8000_0000 { x >> 23 } else { x >> 24 },
                    if x < 0x8000_0000 { 1024 } else { 512 },
                    0,
                    0,
                )
            } else {
                (x >> 23, 0, 0, 0)
            }
        };
        let denom = (2 * q + 1) as u64;
        let estimate = if root {
            let numerator = 65536 * scale as u64;
            let s = (numerator / denom).isqrt();
            s + (4 * numerator >= denom * (2 * s + 1) * (2 * s + 1)) as u64
        } else {
            (262144 + denom / 2) / denom
        } as u32;
        if float {
            sign | exp << 23 | ((estimate - 256) << 15)
        } else {
            estimate << 23
        }
    }
}
