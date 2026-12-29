//! VFPv3-D32 (DDI 0406C A7, A2.7; Cortex-A9 FPU TRM).
//!
//! Integer significands with guard/round/sticky bits implement all four FPSCR
//! rounding modes independently of the host FPU. NaNs, input/output flushing
//! and cumulative exceptions follow DDI 0406C A2.7. Cortex-A9 has no FP traps.
use crate::{Bus, Cpu, Res};

pub struct Vfp {
    pub d: [u64; 32],
    pub fpscr: u32,
    pub fpexc: u32,
    pub fpinst: [u32; 2],
    pub fpsid: u32,
    pub mvfr: [u32; 2],
}

impl Default for Vfp {
    fn default() -> Self {
        Self::new()
    }
}

impl Vfp {
    pub fn new() -> Self {
        Self {
            d: [0; 32],
            fpscr: 0,
            fpexc: 0,
            fpinst: [0; 2],
            fpsid: 0x4103_3094,
            mvfr: [0x1011_0222, 0x0111_1111],
        }
    }
    #[inline(always)]
    pub fn s(&self, i: usize) -> u32 {
        (self.d[i >> 1] >> (32 * (i & 1))) as u32
    }
    #[inline(always)]
    pub fn set_s(&mut self, i: usize, v: u32) {
        let sh = 32 * (i & 1);
        let d = &mut self.d[i >> 1];
        *d = (*d & !(0xffff_ffffu64 << sh)) | (v as u64) << sh;
    }
}

const IOC: u32 = 1;
const DZC: u32 = 2;
const OFC: u32 = 4;
const UFC: u32 = 8;
const IXC: u32 = 16;
const IDC: u32 = 128;

/// One of the two formats, as bit patterns in a u64.
#[derive(Clone, Copy, PartialEq, Eq)]
pub(crate) enum Fmt {
    S,
    D,
}

impl Fmt {
    fn ebits(self) -> u32 {
        if self == Fmt::S { 8 } else { 11 }
    }
    fn mbits(self) -> u32 {
        if self == Fmt::S { 23 } else { 52 }
    }
    fn sign(self) -> u64 {
        1u64 << (self.ebits() + self.mbits())
    }
    fn exp(self, v: u64) -> u64 {
        (v >> self.mbits()) & ((1 << self.ebits()) - 1)
    }
    fn frac(self, v: u64) -> u64 {
        v & ((1u64 << self.mbits()) - 1)
    }
    fn emax(self) -> u64 {
        (1 << self.ebits()) - 1
    }
    fn is_nan(self, v: u64) -> bool {
        self.exp(v) == self.emax() && self.frac(v) != 0
    }
    fn is_snan(self, v: u64) -> bool {
        self.is_nan(v) && v & (1u64 << (self.mbits() - 1)) == 0
    }
    fn is_inf(self, v: u64) -> bool {
        self.exp(v) == self.emax() && self.frac(v) == 0
    }
    fn is_zero(self, v: u64) -> bool {
        v & !self.sign() == 0
    }
    fn is_denormal(self, v: u64) -> bool {
        self.exp(v) == 0 && self.frac(v) != 0
    }
    fn quiet(self, v: u64) -> u64 {
        v | 1u64 << (self.mbits() - 1)
    }
    fn default_nan(self) -> u64 {
        if self == Fmt::S {
            0x7fc0_0000
        } else {
            0x7ff8_0000_0000_0000
        }
    }
    fn to_f64(self, v: u64) -> f64 {
        if self == Fmt::S {
            f32::from_bits(v as u32) as f64
        } else {
            f64::from_bits(v)
        }
    }
}

/// Right shift retaining a sticky low bit, even for very large distances.
fn shrjam(v: u128, shift: u32) -> u128 {
    if shift == 0 {
        v
    } else if shift < 128 {
        (v >> shift) | ((v << (128 - shift) != 0) as u128)
    } else {
        (v != 0) as u128
    }
}

/// Normalized integer significand and its binary exponent, for finite nonzero
/// inputs. Normalizing subnormals is essential before division.
fn parts(f: Fmt, v: u64) -> (u128, i32) {
    let e = f.exp(v) as i32;
    let mut m = f.frac(v) as u128;
    let mut exp = (if e == 0 { 1 } else { e }) - (f.emax() as i32 >> 1) - f.mbits() as i32;
    if e != 0 {
        m |= 1 << f.mbits();
    }
    let shift = f.mbits() + 1 - (128 - m.leading_zeros());
    m <<= shift;
    exp -= shift as i32;
    (m, exp)
}

/// Knuth's TwoSum: the rounded sum and its exact error, in round-to-nearest
/// and without overflow.
#[inline(always)]
fn two_sum(a: f64, b: f64) -> (f64, f64) {
    let s = a + b;
    let bb = s - a;
    (s, (a - (s - bb)) + (b - bb))
}

/// Dekker's product: the rounded product and its exact error, for operands
/// and product far enough from overflow and underflow (Veltkamp splitting
/// into 26-bit halves, so every partial product is exact).
#[inline(always)]
fn two_product(a: f64, b: f64) -> (f64, f64) {
    let split = |v: f64| {
        let c = 134_217_729.0 * v;
        let hi = c - (c - v);
        (hi, v - hi)
    };
    let p = a * b;
    let ((ah, al), (bh, bl)) = (split(a), split(b));
    (p, ((ah * bh - p) + ah * bl + al * bh) + al * bl)
}

#[derive(Clone, Copy)]
pub(crate) enum Op {
    Add,
    Sub,
    Mul,
    Div,
}

impl Cpu {
    #[inline(always)]
    fn fz(&self) -> bool {
        self.vfp.fpscr & (1 << 24) != 0
    }
    #[inline(always)]
    fn dn(&self) -> bool {
        self.vfp.fpscr & (1 << 25) != 0
    }
    #[inline(always)]
    pub(crate) fn fpflag(&mut self, f: u32) {
        self.vfp.fpscr |= f;
    }

    /// FPUnpack's flush of a denormal input.
    pub(crate) fn fp_in(&mut self, f: Fmt, v: u64, fz: bool) -> u64 {
        if fz && f.is_denormal(v) {
            self.fpflag(IDC);
            v & f.sign()
        } else {
            v
        }
    }

    fn process_nan(&mut self, f: Fmt, v: u64) -> u64 {
        if f.is_snan(v) {
            self.fpflag(IOC);
        }
        if self.dn() { f.default_nan() } else { f.quiet(v) }
    }

    /// FPProcessNaNs: signalling before quiet, first operand before second.
    pub(crate) fn process_nans(&mut self, f: Fmt, a: u64, b: u64) -> Option<u64> {
        if f.is_snan(a) {
            Some(self.process_nan(f, a))
        } else if f.is_snan(b) {
            Some(self.process_nan(f, b))
        } else if f.is_nan(a) {
            Some(self.process_nan(f, a))
        } else if f.is_nan(b) {
            Some(self.process_nan(f, b))
        } else {
            None
        }
    }

    /// Round an integer times a power of two. A sticky low bit may represent
    /// a nonzero tail, provided at least three rounding bits were retained.
    fn fp_round(&mut self, f: Fmt, sign: bool, mag: u128, exp: i32) -> u64 {
        let signbit = if sign { f.sign() } else { 0 };
        if mag == 0 {
            return signbit;
        }
        let bias = (f.emax() >> 1) as i32;
        let top = 127 - mag.leading_zeros() as i32;
        let exponent = top + exp;
        let tiny = exponent < 1 - bias;
        if tiny && self.fz() {
            self.fpflag(UFC);
            return signbit;
        }
        let shift = (top - f.mbits() as i32).max(1 - bias - f.mbits() as i32 - exp);
        let (mut m, rem, half_order) = if shift <= 0 {
            (mag << -shift, false, -1)
        } else if shift < 128 {
            let tail = mag & ((1u128 << shift) - 1);
            let half = 1u128 << (shift - 1);
            (
                mag >> shift,
                tail != 0,
                if tail < half {
                    -1
                } else if tail == half {
                    0
                } else {
                    1
                },
            )
        } else {
            (
                0,
                true,
                if shift == 128 && mag >= 1u128 << 127 {
                    if mag == 1u128 << 127 { 0 } else { 1 }
                } else {
                    -1
                },
            )
        };
        let mode = (self.vfp.fpscr >> 22) & 3;
        let up = rem
            && match mode {
                0 => half_order > 0 || (half_order == 0 && m & 1 != 0),
                1 => !sign,
                2 => sign,
                _ => false,
            };
        m += up as u128;
        let mut out_exp = exp + shift.max(0);
        if shift < 0 {
            out_exp = exp + shift;
        }
        if m >= 1u128 << (f.mbits() + 1) {
            m >>= 1;
            out_exp += 1;
        }
        let biased = out_exp + f.mbits() as i32 + bias;
        if biased >= f.emax() as i32 {
            self.fpflag(OFC | IXC);
            let infinity = mode == 0 || (mode == 1 && !sign) || (mode == 2 && sign);
            return signbit
                | if infinity {
                    f.emax() << f.mbits()
                } else {
                    (f.emax() << f.mbits()) - 1
                };
        }
        if rem {
            self.fpflag(IXC | if tiny { UFC } else { 0 });
        }
        let e = if m < 1u128 << f.mbits() { 0 } else { biased as u64 };
        signbit | e << f.mbits() | (m as u64 & ((1u64 << f.mbits()) - 1))
    }

    /// The host's IEEE arithmetic, when it gives the soft path's result bit
    /// for bit and the same FPSCR flags. It needs round-to-nearest with FZ
    /// and DN clear (the host's own mode), finite operands (NaN propagation
    /// and the infinity cases differ), no division by zero (DZC), and a
    /// result that is neither infinite (OFC) nor at or below the smallest
    /// normal (UFC, which is decided before rounding); anything else is left
    /// to the soft path. A zero result is safe from an addition, where it is
    /// always exact, or from a zero operand; from a product or quotient of
    /// nonzero values it is an underflow.
    ///
    /// IXC is the one flag the host result does not give, and the IC-705
    /// clears FPSCR so often (43.7 M of 43.8 M operations in a boot ran with
    /// it zero) that "only once IXC is already set" would almost never
    /// apply. So exactness is computed:
    /// - single precision runs in f64. A product of two singles is exact
    ///   there, and since 53 >= 2 * 24 + 2, rounding the f64 result to f32
    ///   gives the correctly rounded single result for all four operations
    ///   (Figueroa, "When is double rounding innocuous?", 1995). A sum is
    ///   exact if its TwoSum error is zero and it survives the rounding to
    ///   f32; a quotient is exact if it times the divisor (exact in f64)
    ///   gives back the dividend.
    /// - double precision uses TwoSum for sums and Dekker's product for
    ///   products and quotients, with operands and result kept well inside
    ///   the exponent range, so that the splitting can neither overflow nor
    ///   lose bits to underflow.
    #[inline(always)]
    fn fp_arith_host(&mut self, f: Fmt, op: &Op, a: u64, b: u64) -> Option<u64> {
        if self.vfp.fpscr & (0xf << 22) != 0 || !self.host_float {
            return None;
        }
        let (r, exact) = if f == Fmt::S {
            let (x, y) = (f32::from_bits(a as u32) as f64, f32::from_bits(b as u32) as f64);
            if !x.is_finite() || !y.is_finite() || (matches!(op, Op::Div) && y == 0.0) {
                return None;
            }
            let (r, exact) = match op {
                Op::Add | Op::Sub => {
                    let y = if matches!(op, Op::Sub) { -y } else { y };
                    let (s, err) = two_sum(x, y);
                    let r = s as f32;
                    (r, err == 0.0 && r as f64 == s)
                }
                Op::Mul => {
                    let p = x * y;
                    let r = p as f32;
                    (r, r as f64 == p)
                }
                Op::Div => {
                    let r = (x / y) as f32;
                    (r, r as f64 * y == x)
                }
            };
            let zero_ok = r == 0.0 && (matches!(op, Op::Add | Op::Sub) || x == 0.0 || y == 0.0);
            if !r.is_finite() || !(r.abs() > f32::MIN_POSITIVE || zero_ok) {
                return None;
            }
            (r.to_bits() as u64, exact)
        } else {
            let (x, y) = (f64::from_bits(a), f64::from_bits(b));
            // 2^-400..2^400: products of split halves stay normal and finite.
            let safe = |v: f64| v == 0.0 || (v.abs() > 1e-120 && v.abs() < 1e120);
            if !safe(x) || !safe(y) || (matches!(op, Op::Div) && y == 0.0) {
                return None;
            }
            let (r, exact) = match op {
                Op::Add | Op::Sub => {
                    let (s, err) = two_sum(x, if matches!(op, Op::Sub) { -y } else { y });
                    (s, err == 0.0)
                }
                Op::Mul => {
                    let (p, err) = two_product(x, y);
                    (p, err == 0.0)
                }
                Op::Div => {
                    let q = x / y;
                    let (p, err) = two_product(q, y);
                    (q, p == x && err == 0.0)
                }
            };
            let zero_ok = r == 0.0 && (matches!(op, Op::Add | Op::Sub) || x == 0.0 || y == 0.0);
            if !(safe(r) && (r != 0.0 || zero_ok)) {
                return None;
            }
            (r.to_bits(), exact)
        };
        if !exact {
            self.fpflag(IXC);
        }
        Some(r)
    }

    pub(crate) fn fp_arith(&mut self, f: Fmt, op: Op, a: u64, b: u64) -> u64 {
        if let Some(r) = self.fp_arith_host(f, &op, a, b) {
            return r;
        }
        let fz = self.fz();
        let a = self.fp_in(f, a, fz);
        let b = self.fp_in(f, b, fz);
        if let Some(n) = self.process_nans(f, a, b) {
            return n;
        }
        let sa = a & f.sign() != 0;
        let sb = (b & f.sign() != 0) ^ matches!(op, Op::Sub);
        let inf = f.emax() << f.mbits();
        let invalid = match op {
            Op::Add | Op::Sub => f.is_inf(a) && f.is_inf(b) && sa != sb,
            Op::Mul => (f.is_inf(a) && f.is_zero(b)) || (f.is_inf(b) && f.is_zero(a)),
            Op::Div => (f.is_inf(a) && f.is_inf(b)) || (f.is_zero(a) && f.is_zero(b)),
        };
        if invalid {
            self.fpflag(IOC);
            return f.default_nan();
        }
        match op {
            Op::Add | Op::Sub => {
                if f.is_inf(a) {
                    return a;
                }
                if f.is_inf(b) {
                    return inf | if sb { f.sign() } else { 0 };
                }
                if f.is_zero(a) && f.is_zero(b) {
                    let neg = if sa == sb { sa } else { (self.vfp.fpscr >> 22) & 3 == 2 };
                    return if neg { f.sign() } else { 0 };
                }
                if f.is_zero(a) {
                    return b ^ if matches!(op, Op::Sub) { f.sign() } else { 0 };
                }
                if f.is_zero(b) {
                    return a;
                }
                let ((ma, ea), (mb, eb)) = (parts(f, a), parts(f, b));
                let e = ea.max(eb);
                let ma = shrjam(ma << 3, (e - ea) as u32);
                let mb = shrjam(mb << 3, (e - eb) as u32);
                let (sign, m) = if sa == sb {
                    (sa, ma + mb)
                } else if ma > mb {
                    (sa, ma - mb)
                } else if mb > ma {
                    (sb, mb - ma)
                } else {
                    ((self.vfp.fpscr >> 22) & 3 == 2, 0)
                };
                self.fp_round(f, sign, m, e - 3)
            }
            Op::Mul | Op::Div => {
                let sign = sa ^ sb;
                let s = if sign { f.sign() } else { 0 };
                if f.is_inf(a) || (matches!(op, Op::Mul) && f.is_inf(b)) {
                    return s | inf;
                }
                if matches!(op, Op::Div) && f.is_zero(b) {
                    self.fpflag(DZC);
                    return s | inf;
                }
                if f.is_zero(a) || f.is_zero(b) || f.is_inf(b) {
                    return s;
                }
                let ((ma, ea), (mb, eb)) = (parts(f, a), parts(f, b));
                if matches!(op, Op::Mul) {
                    self.fp_round(f, sign, ma * mb, ea + eb)
                } else {
                    let sh = f.mbits() + 4;
                    let numerator = ma << sh;
                    let q = (numerator / mb) | ((numerator % mb != 0) as u128);
                    self.fp_round(f, sign, q, ea - eb - sh as i32)
                }
            }
        }
    }

    pub(crate) fn fp_sqrt(&mut self, f: Fmt, a: u64) -> u64 {
        let fz = self.fz();
        let a = self.fp_in(f, a, fz);
        if f.is_nan(a) {
            return self.process_nan(f, a);
        }
        if f.is_zero(a) {
            return a;
        }
        if a & f.sign() != 0 {
            self.fpflag(IOC);
            return f.default_nan();
        }
        if f.is_inf(a) {
            return a;
        }
        let (mut m, mut e) = parts(f, a);
        if e & 1 != 0 {
            m <<= 1;
            e -= 1;
        }
        let shift = (f.mbits() + 8) & !1;
        let big = m << shift;
        let root = big.isqrt();
        let root = root | ((root * root != big) as u128);
        self.fp_round(f, false, root, (e - shift as i32) / 2)
    }

    /// VCMP/VCMPE: FPSCR.NZCV, and Invalid for signalling (or, with E, any)
    /// NaNs.
    pub(crate) fn fp_compare(&mut self, f: Fmt, a: u64, b: u64, e: bool) {
        let fz = self.fz();
        let a = self.fp_in(f, a, fz);
        let b = self.fp_in(f, b, fz);
        let flags = if f.is_nan(a) || f.is_nan(b) {
            if e || f.is_snan(a) || f.is_snan(b) {
                self.fpflag(IOC);
            }
            0x3
        } else {
            let (x, y) = (f.to_f64(a), f.to_f64(b));
            if x == y {
                0x6
            } else if x < y {
                0x8
            } else {
                0x2
            }
        };
        self.vfp.fpscr = (self.vfp.fpscr & 0x0fff_ffff) | flags << 28;
    }

    /// Single <-> double.
    pub(crate) fn fp_convert(&mut self, from: Fmt, to: Fmt, a: u64) -> u64 {
        let fz = self.fz();
        let a = self.fp_in(from, a, fz);
        if from.is_nan(a) {
            if from.is_snan(a) {
                self.fpflag(IOC);
            }
            if self.dn() {
                return to.default_nan();
            }
            let sign = a & from.sign() != 0;
            // Keep the payload's top bits, quiet.
            let payload = if from == Fmt::S {
                (from.frac(a) as u64) << 29
            } else {
                from.frac(a) >> 29
            };
            let v = (if sign { to.sign() } else { 0 }) | (to.emax() << to.mbits()) | payload;
            return to.quiet(v);
        }
        if from.is_inf(a) {
            return (if a & from.sign() != 0 { to.sign() } else { 0 }) | to.emax() << to.mbits();
        }
        if from.is_zero(a) {
            return if a & from.sign() != 0 { to.sign() } else { 0 };
        }
        let (m, e) = parts(from, a);
        self.fp_round(to, a & from.sign() != 0, m, e)
    }

    /// Saturating conversion. VCVT uses round towards zero; VCVTR uses the
    /// complete FPSCR rounding mode. Invalid conversions suppress Inexact.
    /// `fp_to_int` on the host, for a normal (or zero) operand whose
    /// result is in range: then the only flag is IXC, and the scaled value
    /// is exact in f64 (a single, or a double times 2^fbits with fbits at
    /// most 32), so rounding it in the chosen mode and comparing gives both
    /// the result and the flag. NaNs, infinities, denormals (FZ and IDC)
    /// and out-of-range values (IOC, saturation) go to the soft path.
    #[inline(always)]
    fn fp_to_int_host(&mut self, f: Fmt, a: u64, unsigned: bool, fbits: u32, rz: bool, size: u32) -> Option<u32> {
        if !self.host_float {
            return None;
        }
        let x = if f == Fmt::S {
            let v = f32::from_bits(a as u32);
            if !(v.is_normal() || v == 0.0) {
                return None;
            }
            v as f64
        } else {
            let v = f64::from_bits(a);
            if !(v.is_normal() || v == 0.0) || v.abs() > 1e300 {
                return None;
            }
            v
        } * (1u64 << fbits) as f64;
        // Rounded through an i64 (core has no float rounding): exact below
        // 2^62, where x and its integer neighbours are all representable.
        if !(x > -4e18 && x < 4e18) {
            return None;
        }
        let trunc = x as i64;
        let floor = trunc - ((trunc as f64) > x) as i64;
        let t = match if rz { 3 } else { (self.vfp.fpscr >> 22) & 3 } {
            0 => {
                let frac = x - floor as f64;
                floor + (frac > 0.5 || (frac == 0.5 && floor & 1 != 0)) as i64
            }
            1 => trunc + ((trunc as f64) < x) as i64,
            2 => floor,
            _ => trunc,
        };
        let (lo, hi) = if unsigned { (0, (1i64 << size) - 1) } else { (-(1i64 << (size - 1)), (1i64 << (size - 1)) - 1) };
        if !(lo..=hi).contains(&t) {
            return None;
        }
        if t as f64 != x {
            self.fpflag(IXC);
        }
        Some(t as u32)
    }

    pub(crate) fn fp_to_int(&mut self, f: Fmt, a: u64, unsigned: bool, fbits: u32, rz: bool, size: u32) -> u32 {
        if let Some(r) = self.fp_to_int_host(f, a, unsigned, fbits, rz, size) {
            return r;
        }
        let fz = self.fz();
        let a = self.fp_in(f, a, fz);
        if f.is_nan(a) {
            self.fpflag(IOC);
            return 0;
        }
        let neg = a & f.sign() != 0;
        let (lo, hi) = if unsigned {
            (0, (1i128 << size) - 1)
        } else {
            (-(1i128 << (size - 1)), (1i128 << (size - 1)) - 1)
        };
        if f.is_inf(a) {
            self.fpflag(IOC);
            return (if neg { lo } else { hi }) as u32;
        }
        if f.is_zero(a) {
            return 0;
        }
        let (m, exp) = parts(f, a);
        let shift = exp + fbits as i32;
        let mode = if rz { 3 } else { (self.vfp.fpscr >> 22) & 3 };
        let (int, rem, order) = if shift >= 0 {
            (if shift > 70 { i128::MAX as u128 >> 1 } else { m << shift }, false, -1)
        } else if -shift >= 128 {
            (0, true, -1)
        } else {
            let s = (-shift) as u32;
            let rem = m & ((1u128 << s) - 1);
            let half = 1u128 << (s - 1);
            (
                m >> s,
                rem != 0,
                if rem < half {
                    -1
                } else if rem == half {
                    0
                } else {
                    1
                },
            )
        };
        let up = rem
            && match mode {
                0 => order > 0 || (order == 0 && int & 1 != 0),
                1 => !neg,
                2 => neg,
                _ => false,
            };
        let int = (int + up as u128) as i128;
        let v = if neg { -int } else { int };
        if v < lo || v > hi {
            self.fpflag(IOC);
            return (if v < lo { lo } else { hi }) as u32;
        }
        if rem {
            self.fpflag(IXC);
        }
        v as u32
    }

    pub(crate) fn int_to_fp(&mut self, f: Fmt, v: u32, unsigned: bool, fbits: u32, size: u32) -> u64 {
        let v = if unsigned {
            (if size == 16 { v & 0xffff } else { v }) as i64
        } else if size == 16 {
            v as u16 as i16 as i64
        } else {
            v as i32 as i64
        };
        // On the host in round-to-nearest (callers converting from fixed
        // point clear RMode first): the result is never subnormal, so the
        // only flag is IXC, and an integer of at most 32 bits is exact in
        // f64, so converting the rounded value back tells. Scaling by
        // 2^-fbits (at most 32) is exact.
        if self.host_float && (self.vfp.fpscr >> 22) & 3 == 0 {
            let scale = 1.0 / (1u64 << fbits) as f64;
            let (bits, exact) = if f == Fmt::S {
                let r = v as f32;
                ((r * scale as f32).to_bits() as u64, r as f64 == v as f64)
            } else {
                ((v as f64 * scale).to_bits(), true)
            };
            if !exact {
                self.fpflag(IXC);
            }
            return bits;
        }
        self.fp_round(f, v < 0, v.unsigned_abs() as u128, -(fbits as i32))
    }

    /// The register operands of a VFP data-processing instruction.
    pub(crate) fn vregs(i: u32, dbl: bool) -> (usize, usize, usize) {
        let (vd, d) = ((i >> 12) & 15, (i >> 22) & 1);
        let (vn, n) = ((i >> 16) & 15, (i >> 7) & 1);
        let (vm, m) = (i & 15, (i >> 5) & 1);
        if dbl {
            ((d << 4 | vd) as usize, (n << 4 | vn) as usize, (m << 4 | vm) as usize)
        } else {
            ((vd << 1 | d) as usize, (vn << 1 | n) as usize, (vm << 1 | m) as usize)
        }
    }

    #[inline(always)]
    pub(crate) fn vget(&self, dbl: bool, r: usize) -> u64 {
        if dbl { self.vfp.d[r] } else { self.vfp.s(r) as u64 }
    }
    #[inline(always)]
    pub(crate) fn vset(&mut self, dbl: bool, r: usize, v: u64) {
        if dbl {
            self.vfp.d[r] = v
        } else {
            self.vfp.set_s(r, v as u32)
        }
    }

    /// CPACR and FPEXC.EN: whether the FP/NEON unit may be used now.
    pub(crate) fn vfp_enabled(&self) -> bool {
        let cp10 = (self.cp15.cpacr >> 20) & 3;
        let ok = match cp10 {
            1 => self.privileged(),
            3 => true,
            _ => false,
        };
        ok && self.vfp.fpexc & (1 << 30) != 0
    }

    fn vfp_system_access(&self) -> bool {
        let cp10 = (self.cp15.cpacr >> 20) & 3;
        match cp10 {
            1 => self.privileged(),
            3 => true,
            _ => false,
        }
    }

    /// Decoded-cache entry: use the existing FP operations and rounding
    /// helpers, with operands expanded by the CPU's block decoder.
    pub(crate) fn vfp_decoded<B: Bus>(&mut self, bus: &mut B, d: &crate::decode::Op) -> Res<()> {
        use crate::decode::fp;
        if d.shift == fp::RAW { return self.vfp_exec(bus, d.raw); }
        if !self.vfp_enabled() { self.undefined(); return Ok(()); }
        let dbl = d.amount & 1 != 0;
        let f = if dbl { Fmt::D } else { Fmt::S };
        let vd = (d.imm & 31) as usize;
        let vn = ((d.imm >> 5) & 31) as usize;
        let vm = ((d.imm >> 10) & 31) as usize;
        match d.shift {
            fp::CORE => {
                let rt = (d.regs & 15) as usize;
                if d.amount & 2 != 0 { self.r[rt] = self.vfp.s(vd); }
                else { self.vfp.set_s(vd, self.r[rt]); }
            }
            // These decoded entries are scalar only: with FPSCR.LEN or
            // STRIDE set the same encoding is a short-vector operation, and
            // that legacy emulation lives in vfp_dp alone.
            fp::MUL | fp::ADD | fp::DIV if self.vfp.fpscr & (0x37 << 16) != 0 => return self.vfp_exec(bus, d.raw),
            fp::MUL | fp::ADD | fp::DIV => {
                let neg = d.amount & 2 != 0;
                let op = match d.shift { fp::MUL => Op::Mul, fp::DIV => Op::Div, _ => if neg { Op::Sub } else { Op::Add } };
                let mut value = self.fp_arith(f, op, self.vget(dbl, vn), self.vget(dbl, vm));
                if d.shift == fp::MUL && neg { value ^= f.sign(); }
                self.vset(dbl, vd, value);
            }
            // Conversion rounding policy remains solely in vfp_other.
            fp::FROM_INT | fp::TO_INT => self.vfp_other(d.raw, dbl),
            fp::MEMORY => {
                let rn = (d.regs & 15) as usize;
                let base = if rn == 15 { self.r[15] & !3 } else { self.r[rn] };
                let off = d.imm >> 5;
                let addr = if d.amount & 4 != 0 { base.wrapping_add(off) } else { base.wrapping_sub(off) };
                let load = d.amount & 2 != 0;
                let user = !self.privileged();
                self.align(addr, 4, !load)?;
                if load {
                    let lo = self.rd(bus, addr, 4, user)? as u64;
                    let value = if dbl { (self.rd(bus, addr.wrapping_add(4), 4, user)? as u64) << 32 | lo } else { lo };
                    self.vset(dbl, vd, value);
                } else {
                    let value = self.vget(dbl, vd);
                    self.wr(bus, addr, 4, value as u32, user)?;
                    if dbl { self.wr(bus, addr.wrapping_add(4), 4, (value >> 32) as u32, user)?; }
                }
            }
            _ => unreachable!(),
        }
        Ok(())
    }

    /// Any coprocessor 10/11 instruction (A32 encoding; Thumb-2 maps here).
    pub(crate) fn vfp_exec<B: Bus>(&mut self, bus: &mut B, i: u32) -> Res<()> {
        let top = (i >> 24) & 15;
        // VMRS/VMSR of the system registers are allowed with FPEXC.EN clear.
        if top == 0xe && (i >> 4) & 1 == 1 && (i >> 21) & 7 == 7 && (i >> 8) & 1 == 0 {
            if !self.vfp_system_access() {
                self.undefined();
                return Ok(());
            }
            let reg = (i >> 16) & 15;
            let rt = ((i >> 12) & 15) as usize;
            let en = self.vfp.fpexc & (1 << 30) != 0;
            if !en && (reg == 1 || !self.privileged()) {
                self.undefined();
                return Ok(());
            }
            if reg != 1 && !self.privileged() {
                self.undefined();
                return Ok(());
            }
            if i & (1 << 20) != 0 {
                let v = match reg {
                    0 => self.vfp.fpsid,
                    1 => self.vfp.fpscr,
                    6 => self.vfp.mvfr[1],
                    7 => self.vfp.mvfr[0],
                    8 => self.vfp.fpexc,
                    9 => self.vfp.fpinst[0],
                    10 => self.vfp.fpinst[1],
                    _ => {
                        self.undefined();
                        return Ok(());
                    }
                };
                if rt == 15 {
                    self.nzcv = v & 0xf000_0000;
                } else {
                    self.r[rt] = v;
                }
            } else {
                let v = self.r[rt];
                match reg {
                    1 => self.vfp.fpscr = v & 0xfff7_009f,
                    8 => self.vfp.fpexc = v & 0xe000_0000,
                    9 => self.vfp.fpinst[0] = v,
                    10 => self.vfp.fpinst[1] = v,
                    0 | 6 | 7 => {}
                    _ => {
                        self.undefined();
                        return Ok(());
                    }
                }
            }
            return Ok(());
        }
        if !self.vfp_enabled() {
            self.undefined();
            return Ok(());
        }
        match top {
            0xe if (i >> 4) & 1 == 0 => self.vfp_dp(i),
            0xe => self.vfp_transfer(i),
            _ => return self.vfp_ls(bus, i),
        }
        Ok(())
    }

    fn vfp_dp(&mut self, i: u32) {
        let dbl = i & (1 << 8) != 0;
        let (d, n, m) = Self::vregs(i, dbl);
        let opc = ((i >> 20) & 3) | ((i >> 21) & 4);
        let unary = opc == 7 && (i >> 16) & 15 <= 1 && i & (1 << 6) != 0;
        let len = ((self.vfp.fpscr >> 16) & 7) as usize + 1;
        let stride = (self.vfp.fpscr >> 20) & 3;
        let mask = if dbl { 3 } else { 7 };
        let scalar = |r: usize| if dbl { r & 15 < 4 } else { r < 8 };
        if len == 1 || scalar(d) || !(opc <= 4 || unary) {
            return self.vfp_dp_one(i);
        }
        let step = match stride {
            0 => 1,
            3 => 2,
            _ => return self.undefined(),
        };
        if len * step > mask + 1 {
            return self.undefined();
        }
        let advance = |r: usize, k: usize| (r & !mask) | ((r + k * step) & mask);
        let encode = |mut word: u32, r: usize, field: u32, bit: u32| {
            word &= !((15 << field) | (1 << bit));
            let (lo, hi) = if dbl { (r & 15, r >> 4) } else { (r >> 1, r & 1) };
            word | (lo as u32) << field | (hi as u32) << bit
        };
        for k in 0..len {
            let mut word = encode(i, advance(d, k), 12, 22);
            if !unary {
                word = encode(word, advance(n, k), 16, 7);
            }
            word = encode(word, if scalar(m) { m } else { advance(m, k) }, 0, 5);
            self.vfp_dp_one(word);
        }
    }

    fn vfp_dp_one(&mut self, i: u32) {
        let dbl = (i >> 8) & 1 != 0;
        let f = if dbl { Fmt::D } else { Fmt::S };
        let (d, n, m) = Self::vregs(i, dbl);
        let op = (i >> 6) & 1 != 0;
        let opc1 = ((i >> 20) & 3) | ((i >> 21) & 4);
        let (vd, vn, vm) = (self.vget(dbl, d), self.vget(dbl, n), self.vget(dbl, m));
        let neg = |v: u64| v ^ f.sign();
        let r = match opc1 {
            0 => {
                let p = self.fp_arith(f, Op::Mul, vn, vm);
                self.fp_arith(f, Op::Add, vd, if op { neg(p) } else { p })
            }
            1 => {
                let p = self.fp_arith(f, Op::Mul, vn, vm);
                self.fp_arith(f, Op::Add, neg(vd), if op { neg(p) } else { p })
            }
            2 => {
                let p = self.fp_arith(f, Op::Mul, vn, vm);
                if op { neg(p) } else { p }
            }
            3 => self.fp_arith(f, if op { Op::Sub } else { Op::Add }, vn, vm),
            4 if !op => self.fp_arith(f, Op::Div, vn, vm),
            7 => return self.vfp_other(i, dbl),
            _ => return self.undefined(),
        };
        self.vset(dbl, d, r);
    }

    fn vfp_other(&mut self, i: u32, dbl: bool) {
        let f = if dbl { Fmt::D } else { Fmt::S };
        let (d, _, m) = Self::vregs(i, dbl);
        let opc2 = (i >> 16) & 15;
        let opc3 = (i >> 6) & 3;
        if opc3 & 1 == 0 {
            // VMOV immediate (VFPExpandImm).
            let imm8 = ((i >> 12) & 0xf0) | (i & 15);
            let a = (imm8 >> 7) as u64;
            let b = ((imm8 >> 6) & 1) as u64;
            let cdefgh = (imm8 & 0x3f) as u64;
            let v = if dbl {
                a << 63 | (b ^ 1) << 62 | (if b != 0 { 0xff } else { 0 }) << 54 | cdefgh << 48
            } else {
                a << 31 | (b ^ 1) << 30 | (if b != 0 { 0x1f } else { 0 }) << 25 | cdefgh << 19
            };
            return self.vset(dbl, d, v);
        }
        let vm = self.vget(dbl, m);
        match (opc2, opc3) {
            (0, 1) => self.vset(dbl, d, vm),
            (0, 3) => self.vset(dbl, d, vm & !f.sign()),
            (1, 1) => self.vset(dbl, d, vm ^ f.sign()),
            (1, 3) => {
                let r = self.fp_sqrt(f, vm);
                self.vset(dbl, d, r);
            }
            (2 | 3, _) => {
                // VCVTB/VCVTT: half precision in the bottom/top of Sd/Sm.
                if dbl {
                    return self.undefined();
                }
                let top = (i >> 7) & 1 != 0;
                let (sd, _, sm) = Self::vregs(i, false);
                if opc2 & 1 == 0 {
                    let h = self.vfp.s(sm) >> if top { 16 } else { 0 };
                    let r = self.half_to_single(h as u16);
                    self.vfp.set_s(sd, r);
                } else {
                    let h = self.single_to_half(self.vfp.s(sm));
                    let old = self.vfp.s(sd);
                    let v = if top {
                        (old & 0xffff) | (h as u32) << 16
                    } else {
                        (old & 0xffff_0000) | h as u32
                    };
                    self.vfp.set_s(sd, v);
                }
            }
            (4 | 5, _) => {
                let e = (i >> 7) & 1 != 0;
                let b = if opc2 == 5 { 0 } else { vm };
                let a = self.vget(dbl, d);
                self.fp_compare(f, a, b, e);
            }
            (7, 3) => {
                // Between single and double: the destination is the other size.
                let (dd, _, _) = Self::vregs(i, !dbl);
                let to = if dbl { Fmt::S } else { Fmt::D };
                let r = self.fp_convert(f, to, vm);
                self.vset(!dbl, dd, r);
            }
            (8, _) => {
                let (_, _, sm) = Self::vregs(i, false);
                let v = self.vfp.s(sm);
                let unsigned = (i >> 7) & 1 == 0;
                let r = self.int_to_fp(f, v, unsigned, 0, 32);
                self.vset(dbl, d, r);
            }
            (12 | 13, _) => {
                let (sd, _, _) = Self::vregs(i, false);
                let unsigned = opc2 == 12;
                let rz = (i >> 7) & 1 != 0;
                let r = self.fp_to_int(f, vm, unsigned, 0, rz, 32);
                self.vfp.set_s(sd, r);
            }
            (10 | 11 | 14 | 15, _) => {
                // Fixed point, in place in Dd/Sd.
                let to_fixed = opc2 & 4 != 0;
                let unsigned = opc2 & 1 != 0;
                let size = if (i >> 7) & 1 != 0 { 32 } else { 16 };
                let imm = ((i & 15) << 1) | ((i >> 5) & 1);
                if imm > size {
                    return self.undefined();
                }
                let fbits = size - imm;
                let v = self.vget(dbl, d);
                if to_fixed {
                    let r = self.fp_to_int(f, v, unsigned, fbits, true, size);
                    let r = if size == 16 {
                        if unsigned {
                            r & 0xffff
                        } else {
                            r as u16 as i16 as i32 as u32
                        }
                    } else {
                        r
                    };
                    let r = if unsigned { r as u64 } else { r as i32 as i64 as u64 };
                    self.vset(dbl, d, r);
                } else {
                    // FixedToFP's round_nearest argument overrides FPSCR.RMode.
                    let saved = self.vfp.fpscr;
                    self.vfp.fpscr &= !(3 << 22);
                    let r = self.int_to_fp(f, v as u32, unsigned, fbits, size);
                    self.vfp.fpscr |= saved & (3 << 22);
                    self.vset(dbl, d, r);
                }
            }
            _ => self.undefined(),
        }
    }

    pub(crate) fn half_to_single(&mut self, h: u16) -> u32 {
        let ahp = self.vfp.fpscr & (1 << 26) != 0;
        let sign = ((h >> 15) as u32) << 31;
        let e = ((h >> 10) & 0x1f) as u32;
        let f = (h & 0x3ff) as u32;
        if e == 0x1f && !ahp {
            if f == 0 {
                return sign | 0x7f80_0000;
            }
            if f & 0x200 == 0 {
                self.fpflag(IOC);
            }
            if self.dn() {
                return 0x7fc0_0000;
            }
            return sign | 0x7fc0_0000 | f << 13;
        }
        if e == 0 {
            if f == 0 {
                return sign;
            }
            let x = f as f32 / 16_777_216.0;
            return sign | x.to_bits();
        }
        sign | (e + 112) << 23 | f << 13
    }

    pub(crate) fn single_to_half(&mut self, s: u32) -> u16 {
        let ahp = self.vfp.fpscr & (1 << 26) != 0;
        let fz = self.fz();
        let s = self.fp_in(Fmt::S, s as u64, fz) as u32;
        let sign = ((s >> 16) & 0x8000) as u16;
        let x = f32::from_bits(s);
        if x.is_nan() {
            if ahp {
                self.fpflag(IOC);
                return sign;
            }
            if s & 0x0040_0000 == 0 {
                self.fpflag(IOC);
            }
            if self.dn() {
                return 0x7e00;
            }
            return sign | 0x7e00 | ((s >> 13) & 0x3ff) as u16;
        }
        if x.is_infinite() {
            if ahp {
                self.fpflag(IOC);
                return sign | 0x7fff;
            }
            return sign | 0x7c00;
        }
        let a = x.abs() as f64;
        if a == 0.0 {
            return sign;
        }
        // Round to 11 significant bits (or fewer as a half denormal).
        let exp = ((s >> 23) & 0xff) as i32 - 127;
        let q = if exp < -14 {
            2f64.powi_(-24)
        } else {
            2f64.powi_(exp - 10)
        };
        let n = a / q;
        let fl = n as u64;
        let rem = n - fl as f64;
        let mode = (self.vfp.fpscr >> 22) & 3;
        let up = match mode {
            0 => rem > 0.5 || (rem == 0.5 && fl & 1 != 0),
            1 => sign == 0 && rem != 0.0,
            2 => sign != 0 && rem != 0.0,
            _ => false,
        };
        let mut m = fl + up as u64;
        let inexact = rem != 0.0;
        let mut e = if exp < -14 { 0 } else { exp + 15 };
        if exp >= -14 && m == 2048 {
            m = 1024;
            e += 1;
        } else if exp < -14 && m == 1024 {
            e = 1;
        }
        let max_e = if ahp { 31 } else { 30 };
        if e > max_e {
            self.fpflag(if ahp { IOC } else { OFC | IXC });
            return if ahp {
                sign | 0x7fff
            } else if mode == 0 || (mode == 1 && sign == 0) || (mode == 2 && sign != 0) {
                sign | 0x7c00
            } else {
                sign | 0x7bff
            };
        }
        if inexact {
            self.fpflag(IXC);
            if e == 0 || (exp < -14) {
                self.fpflag(UFC);
            }
        }
        let frac = if e == 0 { m } else { m & 0x3ff };
        sign | (e as u16) << 10 | frac as u16
    }

    fn vfp_transfer(&mut self, i: u32) {
        let l = (i >> 20) & 1 != 0;
        let c = (i >> 8) & 1 != 0;
        let a = (i >> 21) & 7;
        let rt = ((i >> 12) & 15) as usize;
        if rt == 15 {
            return self.undefined();
        }
        if !c && a == 0 {
            let n = ((((i >> 16) & 15) << 1) | ((i >> 7) & 1)) as usize;
            if l {
                self.r[rt] = self.vfp.s(n);
            } else {
                self.vfp.set_s(n, self.r[rt]);
            }
            return;
        }
        if c {
            return self.neon_transfer(i);
        }
        self.undefined();
    }

    fn vfp_ls<B: Bus>(&mut self, bus: &mut B, i: u32) -> Res<()> {
        let op = (i >> 20) & 31;
        let dbl = (i >> 8) & 1 != 0;
        let rn = ((i >> 16) & 15) as usize;
        if op & 0x1e == 0x04 {
            // VMOV between two core registers and two singles or one double.
            let rt = ((i >> 12) & 15) as usize;
            let rt2 = ((i >> 16) & 15) as usize;
            let l = op & 1 != 0;
            let mreg = (i & 15) as usize;
            let mbit = ((i >> 5) & 1) as usize;
            if dbl {
                let d = mbit << 4 | mreg;
                if l {
                    self.r[rt] = self.vfp.d[d] as u32;
                    self.r[rt2] = (self.vfp.d[d] >> 32) as u32;
                } else {
                    self.vfp.d[d] = (self.r[rt2] as u64) << 32 | self.r[rt] as u64;
                }
            } else {
                let s = mreg << 1 | mbit;
                if s == 31 {
                    self.undefined();
                    return Ok(());
                }
                if l {
                    self.r[rt] = self.vfp.s(s);
                    self.r[rt2] = self.vfp.s(s + 1);
                } else {
                    self.vfp.set_s(s, self.r[rt]);
                    self.vfp.set_s(s + 1, self.r[rt2]);
                }
            }
            return Ok(());
        }
        let (p, u, w, l) = (op & 16 != 0, op & 8 != 0, op & 2 != 0, op & 1 != 0);
        let vd = (i >> 12) & 15;
        let dbit = (i >> 22) & 1;
        let first = if dbl {
            (dbit << 4 | vd) as usize
        } else {
            (vd << 1 | dbit) as usize
        };
        let imm8 = i & 0xff;
        let base = if rn == 15 { self.r[15] & !3 } else { self.r[rn] };
        let user = !self.privileged();
        if p && !w {
            // VLDR/VSTR.
            let off = imm8 << 2;
            let addr = if u {
                base.wrapping_add(off)
            } else {
                base.wrapping_sub(off)
            };
            self.align(addr, 4, !l)?;
            if dbl {
                if l {
                    let lo = self.rd(bus, addr, 4, user)? as u64;
                    let hi = self.rd(bus, addr.wrapping_add(4), 4, user)? as u64;
                    self.vfp.d[first] = hi << 32 | lo;
                } else {
                    let v = self.vfp.d[first];
                    self.wr(bus, addr, 4, v as u32, user)?;
                    self.wr(bus, addr.wrapping_add(4), 4, (v >> 32) as u32, user)?;
                }
            } else if l {
                let v = self.rd(bus, addr, 4, user)?;
                self.vfp.set_s(first, v);
            } else {
                self.wr(bus, addr, 4, self.vfp.s(first), user)?;
            }
            return Ok(());
        }
        if p == u {
            self.undefined();
            return Ok(());
        }
        // VLDM/VSTM (IA, or DB with writeback); imm8 counts words.
        let start = if u { base } else { base.wrapping_sub(imm8 << 2) };
        let count = if dbl { imm8 / 2 } else { imm8 };
        if count == 0 || first + count as usize > 32 || (dbl && count > 16) {
            self.undefined();
            return Ok(());
        }
        self.align(start, 4, !l)?;
        let mut a = start;
        if l {
            let mut vals = [0u64; 32];
            for k in 0..count as usize {
                if dbl {
                    let lo = self.rd(bus, a, 4, user)? as u64;
                    let hi = self.rd(bus, a.wrapping_add(4), 4, user)? as u64;
                    vals[k] = hi << 32 | lo;
                    a = a.wrapping_add(8);
                } else {
                    vals[k] = self.rd(bus, a, 4, user)? as u64;
                    a = a.wrapping_add(4);
                }
            }
            for k in 0..count as usize {
                let r = (first + k) & if dbl { 31 } else { 63 };
                if dbl {
                    self.vfp.d[r] = vals[k];
                } else if r < 32 {
                    self.vfp.set_s(r, vals[k] as u32);
                }
            }
        } else {
            for k in 0..count as usize {
                let r = (first + k) & 31;
                if dbl {
                    let v = self.vfp.d[r];
                    self.wr(bus, a, 4, v as u32, user)?;
                    self.wr(bus, a.wrapping_add(4), 4, (v >> 32) as u32, user)?;
                    a = a.wrapping_add(8);
                } else {
                    self.wr(bus, a, 4, self.vfp.s(r), user)?;
                    a = a.wrapping_add(4);
                }
            }
        }
        if w {
            self.r[rn] = if u { base.wrapping_add(imm8 << 2) } else { start };
        }
        Ok(())
    }
}

/// Powers of two without std's powi.
trait Pow2 {
    fn powi_(self, e: i32) -> f64;
}
impl Pow2 for f64 {
    fn powi_(self, e: i32) -> f64 {
        f64::from_bits(((e + 1023) as u64) << 52)
    }
}
