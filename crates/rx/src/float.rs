//! Integer-only binary32 arithmetic. No host FPU environment, allocation or libm.
//! Guard/round/sticky bits are retained before the single final guest rounding.
use crate::{Cpu, Op, psw};
const V: u32 = 1 << 2;
const O: u32 = 1 << 3;
const Z: u32 = 1 << 4;
const U: u32 = 1 << 5;
const X: u32 = 1 << 6;
const E: u32 = 1 << 7;
const SIGN: u32 = 1 << 31;
const INF: u32 = 0x7f80_0000;
const FRAC: u32 = 0x007f_ffff;
fn nan(v: u32) -> bool {
    v & !SIGN > INF
}
fn snan(v: u32) -> bool {
    nan(v) && v & 0x0040_0000 == 0
}
fn denormal(v: u32) -> bool {
    v & INF == 0 && v & FRAC != 0
}
fn infinity(v: u32) -> bool {
    v & !SIGN == INF
}
fn zero(v: u32) -> bool {
    v & !SIGN == 0
}
fn parts(v: u32) -> (u128, i32) {
    (
        (v & FRAC | 0x0080_0000) as u128,
        ((v >> 23 & 255) as i32) - 150,
    )
}
fn jam(v: u128, n: u32) -> u128 {
    if n == 0 {
        v
    } else if n >= 128 {
        u128::from(v != 0)
    } else {
        (v >> n) | u128::from(v & ((1u128 << n) - 1) != 0)
    }
}
fn increment(q: u128, rem: u128, half: u128, sign: bool, rm: u32) -> bool {
    rem != 0
        && match rm {
            0 => rem > half || (rem == half && q & 1 != 0),
            1 => false,
            2 => !sign,
            _ => sign,
        }
}
/// mag * 2^exponent, with a jammed least bit permitted below retained precision.
fn pack(sign: bool, mag: u128, mut exponent: i32, rm: u32, dn: bool, eo: bool) -> (u32, u32) {
    let signbit = if sign { SIGN } else { 0 };
    if mag == 0 {
        return (signbit, 0);
    }
    let top = 127 - mag.leading_zeros() as i32;
    let shift = top - 23;
    let (mut q, rem, half) = if shift > 0 {
        let n = shift as u32;
        (mag >> n, mag & ((1u128 << n) - 1), 1u128 << (n - 1))
    } else {
        (mag << (-shift as u32), 0, 0)
    };
    exponent += shift;
    if increment(q, rem, half, sign, rm) {
        q += 1;
    }
    if q == 1 << 24 {
        q >>= 1;
        exponent += 1;
    }
    let biased = exponent + 150;
    if biased >= 255 {
        let inf = rm == 0 || (rm == 2 && !sign) || (rm == 3 && sign);
        return (
            signbit | if inf { INF } else { INF - 1 },
            O | if eo { 0 } else { X },
        );
    }
    if biased <= 0 {
        return (signbit, U | if dn { 0 } else { E });
    }
    (
        signbit | (biased as u32) << 23 | (q as u32 & FRAC),
        if rem != 0 { X } else { 0 },
    )
}
fn to_integer(value: u32, rm: u32) -> (u32, u32) {
    let negative = value & SIGN != 0;
    let saturated = if negative { 0x8000_0000 } else { 0x7fff_ffff };
    if nan(value) || infinity(value) {
        return (saturated, V);
    }
    if zero(value) {
        return (0, 0);
    }
    let (mag, exp) = parts(value);
    if exp > 8 {
        return (saturated, V);
    }
    let (mut q, rem, half) = if exp >= 0 {
        (mag << exp, 0, 0)
    } else if exp <= -128 {
        (0, 1, 2)
    } else {
        let n = -exp as u32;
        (mag >> n, mag & ((1u128 << n) - 1), 1u128 << (n - 1))
    };
    if increment(q, rem, half, negative, rm) {
        q += 1;
    }
    if q > if negative { 0x8000_0000 } else { 0x7fff_ffff } {
        return (saturated, V);
    }
    let q = q as u32;
    (
        if negative { q.wrapping_neg() } else { q },
        if rem != 0 { X } else { 0 },
    )
}
fn arithmetic(op: Op, src: u32, dest: u32, rm: u32, dn: bool, eo: bool) -> (u32, u32) {
    if nan(src) || nan(dest) {
        let chosen = if snan(dest) {
            dest
        } else if snan(src) {
            src
        } else if nan(dest) {
            dest
        } else {
            src
        };
        return (
            chosen | 0x0040_0000,
            if snan(src) || snan(dest) { V } else { 0 },
        );
    }
    let a = if op == Op::Fsub { src ^ SIGN } else { src };
    let b = dest;
    let sa = a & SIGN != 0;
    let sb = b & SIGN != 0;
    if matches!(op, Op::Fadd | Op::Fsub) {
        if infinity(a) || infinity(b) {
            if infinity(a) && infinity(b) && sa != sb {
                return (0x7fff_ffff, V);
            }
            return (if infinity(b) { b } else { a }, 0);
        }
        if zero(a) && zero(b) {
            return (
                if sa == sb {
                    a & SIGN
                } else if rm == 3 {
                    SIGN
                } else {
                    0
                },
                0,
            );
        }
        if zero(a) {
            return (b, 0);
        }
        if zero(b) {
            return (a, 0);
        }
        let (ma, ea) = parts(a);
        let (mb, eb) = parts(b);
        let exp = ea.max(eb);
        let va = jam(ma << 4, (exp - ea) as u32);
        let vb = jam(mb << 4, (exp - eb) as u32);
        let signed = (if sa { -(va as i128) } else { va as i128 })
            + (if sb { -(vb as i128) } else { vb as i128 });
        if signed == 0 {
            return (if rm == 3 { SIGN } else { 0 }, 0);
        }
        return pack(signed < 0, signed.unsigned_abs(), exp - 4, rm, dn, eo);
    }
    let sign = sa != sb;
    let signbit = if sign { SIGN } else { 0 };
    if op == Op::Fmul {
        if (infinity(a) && zero(b)) || (infinity(b) && zero(a)) {
            return (0x7fff_ffff, V);
        }
        if infinity(a) || infinity(b) {
            return (signbit | INF, 0);
        }
        if zero(a) || zero(b) {
            return (signbit, 0);
        }
        let (ma, ea) = parts(a);
        let (mb, eb) = parts(b);
        pack(sign, ma * mb, ea + eb, rm, dn, eo)
    } else {
        if (zero(a) && zero(b)) || (infinity(a) && infinity(b)) {
            return (0x7fff_ffff, V);
        }
        if infinity(b) {
            return (signbit | INF, 0);
        }
        if infinity(a) || zero(b) {
            return (signbit, 0);
        }
        if zero(a) {
            return (signbit | INF, Z);
        }
        let (ma, ea) = parts(a);
        let (mb, eb) = parts(b);
        let numerator = mb << 64;
        let q = numerator / ma | u128::from(numerator % ma != 0);
        pack(sign, q, eb - ea - 64, rm, dn, eo)
    }
}
impl<const CACHE: usize> Cpu<CACHE> {
    pub(crate) fn fp_summary(&mut self) {
        self.fpsw = (self.fpsw & !SIGN)
            | if self.fpsw & 0x3c00_0000 != 0 {
                SIGN
            } else {
                0
            };
    }
    pub(crate) fn floating(&mut self, op: Op, mut src: u32, mut dest: u32) -> Option<u32> {
        let rm = self.fpsw & 3;
        let dn = self.fpsw & 0x100 != 0;
        let unary = matches!(op, Op::Ftoi | Op::Round | Op::Itof);
        let mut causes = 0;
        if op != Op::Itof {
            if denormal(src) {
                if dn {
                    src &= SIGN;
                } else {
                    causes |= E;
                }
            }
            if !unary && denormal(dest) {
                if dn {
                    dest &= SIGN;
                } else {
                    causes |= E;
                }
            }
        }
        let (result, extra) = if causes & E != 0 {
            (dest, 0)
        } else if op == Op::Itof {
            let value = src as i32 as i64;
            pack(value < 0, value.unsigned_abs() as u128, 0, rm, dn, false)
        } else if matches!(op, Op::Ftoi | Op::Round) {
            to_integer(src, if op == Op::Ftoi { 1 } else { rm })
        } else if op == Op::Fcmp {
            (0, if snan(src) || snan(dest) { V } else { 0 })
        } else {
            arithmetic(op, src, dest, rm, dn, self.fpsw & (O << 8) != 0)
        };
        causes |= extra;
        self.fpsw = (self.fpsw & !0xfc) | causes;
        let relevant = match op {
            Op::Fcmp => V,
            Op::Itof => X,
            Op::Ftoi | Op::Round => V | X,
            Op::Fdiv => V | O | Z | U | X,
            _ => V | O | U | X,
        };
        let enables = (self.fpsw >> 8) & relevant;
        if enables == 0 {
            self.fpsw |= (causes & relevant) << 24;
        }
        self.fp_summary();
        if causes & E != 0 || causes & enables != 0 {
            return None;
        }
        if op == Op::Fcmp {
            let unordered = nan(src) || nan(dest);
            let equal = !unordered && (src == dest || zero(src) && zero(dest));
            let less = !unordered && !equal && {
                if (src ^ dest) & SIGN != 0 {
                    dest & SIGN != 0
                } else if dest & SIGN == 0 {
                    dest < src
                } else {
                    dest > src
                }
            };
            self.flag(psw::O, unordered);
            self.flag(psw::Z, equal);
            self.flag(psw::S, less);
        } else {
            self.flag(
                psw::Z,
                if matches!(op, Op::Ftoi | Op::Round) {
                    result == 0
                } else {
                    zero(result)
                },
            );
            self.flag(psw::S, result & SIGN != 0);
        }
        Some(result)
    }
}
