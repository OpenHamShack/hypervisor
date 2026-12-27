//! Integer implementation of the finite SP/DP operations in SPRUFE8B 3.3
//! and instruction descriptions. There is no host floating-point environment.
#[derive(Clone, Copy)]
pub(crate) struct Format {
    frac: u32,
    exp: u32,
    bias: i32,
}
pub(crate) const SP: Format = Format {
    frac: 23,
    exp: 8,
    bias: 127,
};
pub(crate) const DP: Format = Format {
    frac: 52,
    exp: 11,
    bias: 1023,
};
pub(crate) const INVAL: u32 = 16;
pub(crate) const INFO: u32 = 32;
pub(crate) const OVER: u32 = 64;
pub(crate) const INEX: u32 = 128;
pub(crate) const UNDER: u32 = 256;
#[derive(Clone, Copy)]
struct Number {
    sign: bool,
    sig: u64,
    exponent: i32,
    nan: bool,
    signaling: bool,
    inf: bool,
    den: bool,
}
impl Format {
    fn sign(self) -> u64 {
        1 << (self.frac + self.exp)
    }
    fn infinity(self) -> u64 {
        ((1u64 << self.exp) - 1) << self.frac
    }
    fn fraction(self) -> u64 {
        (1 << self.frac) - 1
    }
    fn nan(self) -> u64 {
        self.infinity() | self.fraction()
    }
    fn unpack(self, bits: u64) -> Number {
        let exp = (bits >> self.frac) & ((1 << self.exp) - 1);
        let frac = bits & self.fraction();
        Number {
            sign: bits & self.sign() != 0,
            sig: if exp == 0 { 0 } else { (1 << self.frac) | frac },
            exponent: exp as i32 - self.bias,
            nan: exp == (1 << self.exp) - 1 && frac != 0,
            signaling: exp == (1 << self.exp) - 1
                && frac != 0
                && frac & (1 << (self.frac - 1)) == 0,
            inf: exp == (1 << self.exp) - 1 && frac == 0,
            den: exp == 0 && frac != 0,
        }
    }
}
fn flags(n: Number, source: u32) -> u32 {
    if n.nan {
        1 << source
    } else if n.den {
        1 << (source + 2)
    } else {
        0
    }
}
fn jam(v: u128, shift: u32) -> u128 {
    if shift == 0 {
        v
    } else if shift >= 128 {
        u128::from(v != 0)
    } else {
        (v >> shift) | u128::from(v & ((1u128 << shift) - 1) != 0)
    }
}
fn rounded(f: Format, sign: bool, mag: u128, power: i32, mode: u32) -> (u64, u32) {
    let signbits = if sign { f.sign() } else { 0 };
    if mag == 0 {
        return (signbits, 0);
    }
    let top = 127 - mag.leading_zeros();
    let mut exponent = top as i32 + power;
    let (mut sig, lost) = if top > f.frac {
        let shift = top - f.frac;
        let sig = mag >> shift;
        let rem = mag & ((1u128 << shift) - 1);
        let half = 1u128 << (shift - 1);
        let up = match mode {
            0 => rem > half || rem == half && sig & 1 != 0,
            1 => false,
            2 => !sign && rem != 0,
            _ => sign && rem != 0,
        };
        (sig + u128::from(up), rem != 0)
    } else {
        (mag << (f.frac - top), false)
    };
    if sig >= (2u128 << f.frac) {
        sig >>= 1;
        exponent += 1;
    }
    if exponent < 1 - f.bias {
        let minimum = mode == 2 && !sign || mode == 3 && sign;
        return (
            signbits | if minimum { 1 << f.frac } else { 0 },
            UNDER | INEX,
        );
    }
    if exponent > f.bias {
        let inf = mode == 0 || mode == 2 && !sign || mode == 3 && sign;
        return (
            signbits | if inf { f.infinity() } else { f.infinity() - 1 },
            OVER | INEX,
        );
    }
    (
        signbits | (((exponent + f.bias) as u64) << f.frac) | (sig as u64 & f.fraction()),
        if lost { INEX } else { 0 },
    )
}
/// add/subtract or multiply, including flush-to-zero inputs/outputs and flags.
pub(crate) fn binary(
    f: Format,
    a: u64,
    b: u64,
    subtract: bool,
    multiply: bool,
    mode: u32,
) -> (u64, u32) {
    let x = f.unpack(a);
    let mut y = f.unpack(b);
    let mut status = flags(x, 0) | flags(y, 1);
    if subtract {
        y.sign = !y.sign;
    }
    if x.nan || y.nan {
        if x.signaling || y.signaling {
            status |= INVAL;
        }
        let sign = multiply && (x.sign ^ y.sign);
        return (f.nan() | if sign { f.sign() } else { 0 }, status);
    }
    if multiply {
        let sign = x.sign ^ y.sign;
        if (x.inf && y.sig == 0 && !y.inf) || (y.inf && x.sig == 0 && !x.inf) {
            return (f.nan() | if sign { f.sign() } else { 0 }, status | INVAL);
        }
        if x.inf || y.inf {
            return (f.infinity() | if sign { f.sign() } else { 0 }, status);
        }
        if x.sig == 0 || y.sig == 0 {
            return (
                if sign { f.sign() } else { 0 },
                status
                    | if (x.den && y.sig != 0) || (y.den && x.sig != 0) {
                        INEX
                    } else {
                        0
                    },
            );
        }
        let (out, warn) = rounded(
            f,
            sign,
            x.sig as u128 * y.sig as u128,
            x.exponent + y.exponent - 2 * f.frac as i32,
            mode,
        );
        return (out, status | warn);
    }
    if x.inf || y.inf {
        if x.inf && y.inf && x.sign != y.sign {
            return (f.nan(), status | INVAL);
        }
        let sign = if x.inf { x.sign } else { y.sign };
        return (
            f.infinity() | if sign { f.sign() } else { 0 },
            status | INFO,
        );
    }
    if x.den || y.den {
        status |= INEX;
    }
    if x.sig == 0 && y.sig == 0 {
        return (
            if x.sign && y.sign || mode == 3 && (x.sign || y.sign) {
                f.sign()
            } else {
                0
            },
            status,
        );
    }
    let exponent = if x.sig == 0 {
        y.exponent
    } else if y.sig == 0 {
        x.exponent
    } else {
        x.exponent.max(y.exponent)
    };
    let ax = jam((x.sig as u128) << 3, (exponent - x.exponent).max(0) as u32);
    let by = jam((y.sig as u128) << 3, (exponent - y.exponent).max(0) as u32);
    let (sign, mag) = if x.sign == y.sign {
        (x.sign, ax + by)
    } else if ax > by {
        (x.sign, ax - by)
    } else if by > ax {
        (y.sign, by - ax)
    } else {
        (mode == 3, 0)
    };
    let (out, warn) = rounded(f, sign, mag, exponent - f.frac as i32 - 3, mode);
    (out, status | warn)
}
/// Spec-bounded reciprocal seed (SPRUFE8B pp.409-412). Integer division
/// produces the correct exponent and truncates the normalized fraction to
/// eight bits, so mantissa error is strictly below 2^-8. The public manual
/// does not supply the silicon's lookup table; this is not a bit-exact oracle.
/// Normal approximation error does not assert INEX (instruction notes).
pub(crate) fn reciprocal(f: Format, bits: u64) -> (u64, u32) {
    let n = f.unpack(bits);
    let sign = if n.sign { f.sign() } else { 0 };
    if n.nan {
        return (f.nan(), flags(n, 1) | if n.signaling { INVAL } else { 0 });
    }
    if n.inf {
        return (sign, 0);
    }
    if n.sig == 0 {
        return (
            sign | f.infinity(),
            (1 << 10) | INFO | if n.den { 8 | OVER | INEX } else { 0 },
        );
    }
    let power_of_two = n.sig == 1 << f.frac;
    let exponent = -n.exponent - i32::from(!power_of_two);
    if exponent < 1 - f.bias {
        return (sign, UNDER | INEX);
    }
    let mantissa = if power_of_two {
        256
    } else {
        ((1u128 << (f.frac + 9)) / n.sig as u128) as u64
    };
    (
        sign | ((exponent + f.bias) as u64) << f.frac | ((mantissa - 256) << (f.frac - 8)),
        0,
    )
}
/// Spec-bounded reciprocal square-root seed (SPRUFE8B pp.420-421).
/// Integer comparisons select the correctly normalized exponent and eight
/// fraction bits. As with RCP, silicon lookup-table bits are not claimed.
pub(crate) fn reciprocal_sqrt(f: Format, bits: u64) -> (u64, u32) {
    let n = f.unpack(bits);
    let sign = if n.sign { f.sign() } else { 0 };
    if n.nan {
        return (f.nan(), flags(n, 1) | if n.signaling { INVAL } else { 0 });
    }
    if n.sig == 0 && !n.inf {
        return (
            sign | f.infinity(),
            (1 << 10) | if n.den { INEX | 8 } else { INFO },
        );
    }
    if n.sign {
        return (f.nan(), INVAL);
    }
    if n.inf {
        return (0, 0);
    }
    let exact_power = n.sig == 1 << f.frac && n.exponent.rem_euclid(2) == 0;
    let exponent = -n.exponent.div_euclid(2) - i32::from(!exact_power);
    let power = -n.exponent - 2 * exponent;
    let limit = 1u128 << (f.frac as i32 + 16 + power) as u32;
    let (mut lo, mut hi) = (256u64, 512u64);
    while lo + 1 < hi {
        let mid = (lo + hi) / 2;
        if (mid as u128) * (mid as u128) * n.sig as u128 <= limit {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    (
        ((exponent + f.bias) as u64) << f.frac | ((lo - 256) << (f.frac - 8)),
        0,
    )
}
pub(crate) fn from_int(f: Format, value: u32, unsigned: bool, mode: u32) -> (u64, u32) {
    let signed = value as i32 as i64;
    let sign = !unsigned && signed < 0;
    let mag = if unsigned {
        value as u128
    } else {
        signed.unsigned_abs() as u128
    };
    rounded(f, sign, mag, 0, mode)
}
pub(crate) fn convert(src: Format, dst: Format, bits: u64, mode: u32) -> (u64, u32) {
    let n = src.unpack(bits);
    let status = flags(n, 1);
    let sign = if n.sign { dst.sign() } else { 0 };
    if n.nan {
        return (dst.nan(), status | if n.signaling { INVAL } else { 0 });
    }
    if n.inf {
        return (sign | dst.infinity(), status | INFO);
    }
    let (out, warn) = rounded(
        dst,
        n.sign,
        n.sig as u128,
        n.exponent - src.frac as i32,
        mode,
    );
    (out, status | warn | if n.den { INEX } else { 0 })
}
pub(crate) fn absolute(f: Format, bits: u64) -> (u64, u32) {
    let n = f.unpack(bits);
    if n.nan {
        (f.nan(), flags(n, 1) | if n.signaling { INVAL } else { 0 })
    } else if n.den {
        (0, flags(n, 1) | INEX)
    } else {
        (bits & !f.sign(), if n.inf { INFO } else { 0 })
    }
}
pub(crate) fn to_int(f: Format, bits: u64, mode: u32) -> (u32, u32) {
    let n = f.unpack(bits);
    let limit = if n.sign { 0x80000000 } else { 0x7fffffff };
    let status = flags(n, 1);
    if n.nan {
        return (limit, status | INVAL);
    }
    if n.inf || n.exponent > 31 {
        return (limit, status | OVER | INEX);
    }
    if n.den {
        return (0, status | INEX);
    }
    if n.sig == 0 {
        return (0, 0);
    }
    let power = n.exponent - f.frac as i32;
    let (mut value, rem, half) = if power >= 0 {
        ((n.sig as u128) << power, 0, 0)
    } else {
        let shift = (-power) as u32;
        if shift >= 128 {
            (0, n.sig as u128, u128::MAX)
        } else {
            (
                (n.sig as u128) >> shift,
                (n.sig as u128) & ((1u128 << shift) - 1),
                1u128 << (shift - 1),
            )
        }
    };
    let up = rem != 0
        && match mode {
            0 => rem > half || rem == half && value & 1 != 0,
            1 => false,
            2 => !n.sign,
            _ => n.sign,
        };
    value += u128::from(up);
    if value > if n.sign { 0x80000000 } else { 0x7fffffff } {
        return (limit, status | OVER | INEX);
    }
    (
        if n.sign {
            (value as u32).wrapping_neg()
        } else {
            value as u32
        },
        status | if rem != 0 { INEX } else { 0 },
    )
}
pub(crate) fn compare(f: Format, a: u64, b: u64, kind: u8) -> (u32, u32) {
    let x = f.unpack(a);
    let y = f.unpack(b);
    let status = flags(x, 0) | flags(y, 1);
    if x.nan || y.nan {
        return (0, status | (1 << 9));
    }
    let a = if x.sig == 0 && !x.inf {
        a & f.sign()
    } else {
        a
    };
    let b = if y.sig == 0 && !y.inf {
        b & f.sign()
    } else {
        b
    };
    let equal = a == b || (a & !f.sign() == 0 && b & !f.sign() == 0);
    let less = if equal {
        false
    } else if x.sign != y.sign {
        x.sign
    } else if x.sign {
        a > b
    } else {
        a < b
    };
    (
        (match kind {
            0 => equal,
            1 => less,
            _ => !equal && !less,
        }) as u32,
        status,
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn nearest_arithmetic_matches_ieee_for_normal_inputs_and_results() {
        let mut seed = 0x12345678abcdef01u64;
        for _ in 0..4000 {
            seed ^= seed << 13;
            seed ^= seed >> 7;
            seed ^= seed << 17;
            let a = f64::from_bits((seed & 0x800fffffffffffff) | ((900 + (seed % 240)) << 52));
            seed = seed.rotate_left(29).wrapping_mul(0x100000001b3);
            let b = f64::from_bits((seed & 0x800fffffffffffff) | ((900 + (seed % 240)) << 52));
            for (subtract, multiply, want) in [
                (false, false, a + b),
                (true, false, a - b),
                (false, true, a * b),
            ] {
                if want.is_normal() {
                    assert_eq!(
                        binary(DP, a.to_bits(), b.to_bits(), subtract, multiply, 0).0,
                        want.to_bits()
                    );
                }
            }
            let a = f32::from_bits((seed as u32 & 0x807fffff) | ((80 + (seed as u32 % 80)) << 23));
            let b = f32::from_bits(
                (seed.rotate_left(17) as u32 & 0x807fffff) | ((80 + (seed as u32 % 80)) << 23),
            );
            for (subtract, multiply, want) in [
                (false, false, a + b),
                (true, false, a - b),
                (false, true, a * b),
            ] {
                if want.is_normal() {
                    assert_eq!(
                        binary(
                            SP,
                            a.to_bits() as u64,
                            b.to_bits() as u64,
                            subtract,
                            multiply,
                            0
                        )
                        .0,
                        want.to_bits() as u64
                    );
                }
            }
        }
    }
    #[test]
    fn ties_rounding_directions_overflow_underflow_and_signed_zero() {
        let one = 1f32.to_bits() as u64;
        let half_ulp = (f32::from_bits((127 - 24) << 23)).to_bits() as u64;
        assert_eq!(binary(SP, one, half_ulp, false, false, 0), (one, INEX));
        assert_eq!(binary(SP, one, half_ulp, false, false, 2), (one + 1, INEX));
        assert_eq!(binary(SP, one, one, true, false, 3).0, 0x80000000);
        assert_eq!(
            binary(SP, 0x7f7fffff, 2f32.to_bits() as u64, false, true, 1),
            (0x7f7fffff, OVER | INEX)
        );
        assert_eq!(
            binary(SP, 0x00800000, 0.5f32.to_bits() as u64, false, true, 0),
            (0, UNDER | INEX)
        );
        assert_eq!(
            binary(SP, 0x00800000, 0.5f32.to_bits() as u64, false, true, 2),
            (0x00800000, UNDER | INEX)
        );
    }
    #[test]
    fn nonfinite_denormal_and_conversion_status() {
        assert_eq!(
            binary(SP, 0x7f800000, 0xff800000, false, false, 0),
            (0x7fffffff, INVAL)
        );
        assert_eq!(
            binary(SP, 0x7f800001, 0, false, false, 0),
            (0x7fffffff, 1 | INVAL)
        );
        assert_eq!(
            binary(SP, 1, 1f32.to_bits() as u64, false, false, 0),
            (1f32.to_bits() as u64, 4 | INEX)
        );
        assert_eq!(compare(SP, 0x7fc00000, 0, 0), (0, 1 | (1 << 9)));
        assert_eq!(to_int(SP, 2.5f32.to_bits() as u64, 0), (2, INEX));
        assert_eq!(to_int(DP, (-3.5f64).to_bits(), 0), ((-4i32) as u32, INEX));
        assert_eq!(to_int(DP, 3.75f64.to_bits(), 1), (3, INEX));
        assert_eq!(to_int(SP, 0xffc00000, 0), (0x80000000, 2 | INVAL));
        assert_eq!(
            from_int(SP, 16777217, false, 2),
            (16777218f32.to_bits() as u64, INEX)
        );
        assert_eq!(
            convert(SP, DP, 8f32.to_bits() as u64, 0),
            (8f64.to_bits(), 0)
        );
        assert_eq!(absolute(DP, (-8f64).to_bits()), (8f64.to_bits(), 0));
    }
    #[test]
    fn reciprocal_specials_bound_and_newton_refinement() {
        for (f, sign, inf, snan, qnan, tiny) in [
            (
                SP,
                1u64 << 31,
                0x7f800000,
                0x7f800001,
                0x7fc00000,
                0x00800000,
            ),
            (
                DP,
                1u64 << 63,
                0x7ff0000000000000,
                0x7ff0000000000001,
                0x7ff8000000000000,
                0x0010000000000000,
            ),
        ] {
            assert_eq!(reciprocal(f, 0), (inf, 1024 | INFO));
            assert_eq!(reciprocal(f, sign), (sign | inf, 1024 | INFO));
            assert_eq!(reciprocal(f, inf | sign), (sign, 0));
            assert_eq!(reciprocal(f, snan), (f.nan(), 2 | INVAL));
            assert_eq!(reciprocal(f, qnan), (f.nan(), 2));
            assert_eq!(reciprocal(f, 1), (inf, 1024 | INFO | 8 | OVER | INEX));
            assert_eq!(reciprocal(f, inf - 1), (0, UNDER | INEX));
            assert_eq!(reciprocal(f, tiny).1, 0);
        }
        for n in 1..4096 {
            let x = 0.5 + n as f64 / 1024.0;
            let (bits, flags) = reciprocal(DP, x.to_bits());
            let mut r = f64::from_bits(bits);
            assert_eq!(flags, 0);
            assert!((r * x - 1.0).abs() < 1.0 / 256.0);
            assert_eq!(bits & ((1u64 << 44) - 1), 0);
            for _ in 0..3 {
                r *= 2.0 - x * r;
            }
            assert!((r * x - 1.0).abs() <= 4.0 * f64::EPSILON);
            let x = x as f32;
            let (bits, flags) = reciprocal(SP, x.to_bits() as u64);
            assert_eq!(flags, 0);
            assert!((f32::from_bits(bits as u32) * x - 1.0).abs() < 1.0 / 256.0);
        }
    }
}
