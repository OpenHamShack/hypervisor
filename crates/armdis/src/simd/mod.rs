// A7's A32 and T32 diagrams share all operand fields after this normalization.
mod ldst;
mod neon;
mod vfp;

use crate::{Insn, Text};
use core::fmt::Write;

pub(crate) fn arm(w: u32, addr: u32) -> Option<Insn> {
    if w & 0xfe00_0000 == 0xf200_0000 {
        neon::decode(w, 15)
    } else if w & 0xff10_0000 == 0xf400_0000 {
        ldst::neon(w, 15)
    } else if w >> 28 != 15 && (w >> 9) & 7 == 5 {
        vfp::decode(w, addr, (w >> 28) as u8)
    } else {
        None
    }
}

pub(crate) fn thumb(w: u32, addr: u32, cond: u8) -> Option<Insn> {
    if w & 0xef00_0000 == 0xef00_0000 {
        let a = 0xf200_0000 | ((w & 0x1000_0000) >> 4) | (w & 0x00ff_ffff);
        neon::decode(a, cond)
    } else if w & 0xff10_0000 == 0xf900_0000 {
        ldst::neon(0xf400_0000 | (w & 0x00ff_ffff), cond)
    } else if w & 0xfe00_0000 == 0xec00_0000 || w & 0xff00_0000 == 0xee00_0000 {
        // A8's T32 core transfers exclude SP, unlike their A32 counterparts.
        if (w & 0x0fe0_0000 == 0x0c40_0000 && ((w >> 12) & 15 == 13 || (w >> 16) & 15 == 13))
            || (w & 0x0f00_0010 == 0x0e00_0010 && (w >> 12) & 15 == 13)
        {
            return None;
        }
        vfp::decode(w, addr.wrapping_sub(4), cond)
    } else {
        None
    }
}

fn head(w: u32, cond: u8, name: &str, suffix: &str) -> Insn {
    let mut i = Insn::valid(w);
    i.cond = cond;
    i.text.mnemonic(name, false, cond);
    i.text.push(suffix);
    i.text.push(" ");
    i
}

fn reg(t: &mut Text, double: bool, n: u32) {
    let _ = write!(t, "{}{n}", if double { 'd' } else { 's' });
}

fn vector(t: &mut Text, q: bool, n: u32) -> Option<()> {
    if q && n & 1 != 0 {
        return None;
    }
    let _ = write!(
        t,
        "{}{}",
        if q { 'q' } else { 'd' },
        if q { n / 2 } else { n }
    );
    Some(())
}

fn d(w: u32) -> u32 {
    ((w >> 12) & 15) | ((w >> 18) & 16)
}
fn n(w: u32) -> u32 {
    ((w >> 16) & 15) | ((w >> 3) & 16)
}
fn m(w: u32) -> u32 {
    (w & 15) | ((w >> 1) & 16)
}

// VFPExpandImm is exactly representable as an integer divided by a power of
// two. Integer formatting avoids a floating-point runtime on the board and
// makes every one of the 256 spellings independent of host float formatting.
fn float_imm(t: &mut Text, imm: u32) {
    let exponent = if imm & 64 == 0 { 1 } else { -3 } + ((imm >> 4) & 3) as i32;
    let numerator = 16 + (imm & 15);
    let denominator_shift = 4 - exponent;
    let _ = write!(t, "#{}", if imm & 128 != 0 { "-" } else { "" });
    if denominator_shift <= 0 {
        let _ = write!(t, "{}.0", numerator << -denominator_shift);
    } else {
        let scale = 1u32 << denominator_shift;
        let _ = write!(t, "{}.", numerator / scale);
        let mut fraction = numerator % scale;
        if fraction == 0 {
            t.push("0");
        }
        while fraction != 0 {
            fraction *= 10;
            let _ = write!(t, "{}", fraction / scale);
            fraction %= scale;
        }
    }
}
