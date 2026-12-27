// DDI 0406C.d A7.4 tables: decode classes before reusing the overloaded
// U/Q/size bits. In scalar and widening classes those bits are not a vector
// width; applying the same-register rules there would lose half the ISA.
use super::{d, head, m, n, vector};
use crate::{Extension, Insn};
use core::fmt::Write;

fn typed(w: u32, cond: u8, name: &str, kind: &str, bits: u32) -> Insn {
    let mut i = Insn::valid(w);
    i.cond = cond;
    i.text.mnemonic(name, false, cond);
    if bits != 0 {
        let _ = write!(i.text, ".{kind}{bits}");
    }
    i.text.push(" ");
    i
}

pub(super) fn decode(w: u32, cond: u8) -> Option<Insn> {
    if w & (1 << 23) == 0 {
        return same(w, cond);
    }
    if w & 16 != 0 {
        if w & 0x0038_0080 == 0 {
            return immediate(w, cond);
        }
        return shift(w, cond);
    }
    if (w >> 20) & 3 != 3 {
        return if w & 64 != 0 {
            scalar(w, cond)
        } else {
            different(w, cond)
        };
    }
    if w & (1 << 24) == 0 {
        let q = w & 64 != 0;
        let index = (w >> 8) & 15;
        if !q && index > 7 {
            return None;
        }
        let mut i = head(w, cond, "vext", ".8");
        vector(&mut i.text, q, d(w))?;
        i.text.sep();
        vector(&mut i.text, q, n(w))?;
        i.text.sep();
        vector(&mut i.text, q, m(w))?;
        let _ = write!(i.text, ", #{index}");
        return Some(i);
    }
    if w & 0x800 == 0 {
        return misc(w, cond);
    }
    if w & 0xc00 == 0x800 {
        let count = ((w >> 8) & 3) + 1;
        if n(w) + count > 32 {
            return None;
        }
        let mut i = head(w, cond, if w & 64 == 0 { "vtbl" } else { "vtbx" }, ".8");
        vector(&mut i.text, false, d(w))?;
        i.text.push(", {");
        for r in n(w)..n(w) + count {
            if r != n(w) {
                i.text.sep();
            }
            vector(&mut i.text, false, r)?;
        }
        i.text.push("}, ");
        vector(&mut i.text, false, m(w))?;
        return Some(i);
    }
    if w & 0xf00 == 0xc00 {
        if w & 128 != 0 {
            return None;
        }
        let imm4 = (w >> 16) & 15;
        if imm4 == 0 {
            return None;
        }
        let sz = imm4.trailing_zeros();
        if sz > 2 {
            return None;
        }
        let mut i = typed(w, cond, "vdup", "", 8 << sz);
        vector(&mut i.text, w & 64 != 0, d(w))?;
        let _ = write!(i.text, ", d{}[{}]", m(w), imm4 >> (sz + 1));
        return Some(i);
    }
    None
}

fn same(w: u32, cond: u8) -> Option<Insn> {
    let a = (w >> 8) & 15;
    let b = w & 16 != 0;
    let u = w & (1 << 24) != 0;
    let sz = (w >> 20) & 3;
    let q = w & 64 != 0;
    let mut kind = if u { "u" } else { "s" };
    let mut bits = 8 << sz;
    let mut swap = false;
    let name = match (a, b) {
        (0, false) => "vhadd",
        (0, true) => "vqadd",
        (1, false) => "vrhadd",
        (1, true) => {
            kind = "";
            bits = 0;
            if u {
                ["veor", "vbsl", "vbit", "vbif"][sz as usize]
            } else {
                ["vand", "vbic", "vorr", "vorn"][sz as usize]
            }
        }
        (2, false) => "vhsub",
        (2, true) => "vqsub",
        (3, false) => "vcgt",
        (3, true) => "vcge",
        (4, false) => {
            swap = true;
            "vshl"
        }
        (4, true) => {
            swap = true;
            "vqshl"
        }
        (5, false) => {
            swap = true;
            "vrshl"
        }
        (5, true) => {
            swap = true;
            "vqrshl"
        }
        (6, false) => "vmax",
        (6, true) => "vmin",
        (7, false) => "vabd",
        (7, true) => "vaba",
        (8, false) => {
            kind = "i";
            if u { "vsub" } else { "vadd" }
        }
        (8, true) => {
            kind = if u { "i" } else { "" };
            if u { "vceq" } else { "vtst" }
        }
        (9, false) => {
            kind = "i";
            if u { "vmls" } else { "vmla" }
        }
        (9, true) => {
            kind = if u { "p" } else { "i" };
            if u && sz != 0 {
                return None;
            }
            "vmul"
        }
        (10, false) => "vpmax",
        (10, true) => "vpmin",
        (11, false) => {
            kind = "s";
            if sz == 0 || sz == 3 {
                return None;
            }
            if u { "vqrdmulh" } else { "vqdmulh" }
        }
        (11, true) if !u => {
            kind = "i";
            "vpadd"
        }
        (12..=15, _) => {
            if sz & 1 != 0 {
                return None;
            }
            kind = "f";
            bits = 32;
            match (a, b, u, sz & 2 != 0) {
                (12, true, false, false) => "vfma",
                (12, true, false, true) => "vfms",
                (13, false, false, false) => "vadd",
                (13, false, false, true) => "vsub",
                (13, false, true, false) => "vpadd",
                (13, false, true, true) => "vabd",
                (13, true, false, false) => "vmla",
                (13, true, false, true) => "vmls",
                (13, true, true, false) => "vmul",
                (14, false, false, false) => "vceq",
                (14, false, true, false) => "vcge",
                (14, false, true, true) => "vcgt",
                (14, true, true, false) => "vacge",
                (14, true, true, true) => "vacgt",
                (15, false, false, false) => "vmax",
                (15, false, false, true) => "vmin",
                (15, false, true, false) => "vpmax",
                (15, false, true, true) => "vpmin",
                (15, true, false, false) => "vrecps",
                (15, true, false, true) => "vrsqrts",
                _ => return None,
            }
        }
        _ => return None,
    };
    if bits == 64
        && !matches!(
            name,
            "vadd" | "vsub" | "vqadd" | "vqsub" | "vshl" | "vqshl" | "vrshl" | "vqrshl"
        )
    {
        return None;
    }
    if name.starts_with("vp") && q {
        return None;
    }
    let alias = name == "vorr" && n(w) == m(w);
    let mut i = typed(w, cond, if alias { "vmov" } else { name }, kind, bits);
    if a == 12 {
        i.extension = Some(Extension::VfpV4);
    }
    vector(&mut i.text, q, d(w))?;
    i.text.sep();
    if !alias {
        vector(&mut i.text, q, if swap { m(w) } else { n(w) })?;
        i.text.sep();
    }
    vector(&mut i.text, q, if swap { n(w) } else { m(w) })?;
    Some(i)
}

fn immediate(w: u32, cond: u8) -> Option<Insn> {
    let cmode = (w >> 8) & 15;
    let op = w & 32 != 0;
    let imm = ((w >> 17) & 128) | ((w >> 12) & 0x70) | (w & 15);
    let (name, bits, value) = match cmode {
        0..=7 => (
            if cmode & 1 != 0 {
                if op { "vbic" } else { "vorr" }
            } else if op {
                "vmvn"
            } else {
                "vmov"
            },
            32,
            (imm as u64) << ((cmode >> 1) * 8),
        ),
        8..=11 => (
            if cmode & 1 != 0 {
                if op { "vbic" } else { "vorr" }
            } else if op {
                "vmvn"
            } else {
                "vmov"
            },
            16,
            (imm as u64) << (((cmode >> 1) & 1) * 8),
        ),
        12 => (
            if op { "vmvn" } else { "vmov" },
            32,
            ((imm as u64) << 8) | 255,
        ),
        13 => (
            if op { "vmvn" } else { "vmov" },
            32,
            ((imm as u64) << 16) | 65535,
        ),
        14 if !op => ("vmov", 8, imm as u64),
        14 => {
            let mut expanded = 0;
            for b in 0..8 {
                if imm & (1 << b) != 0 {
                    expanded |= 255u64 << (b * 8);
                }
            }
            ("vmov", 64, expanded)
        }
        15 if !op => {
            let mut i = head(w, cond, "vmov", ".f32");
            vector(&mut i.text, w & 64 != 0, d(w))?;
            i.text.sep();
            super::float_imm(&mut i.text, imm);
            return Some(i);
        }
        _ => return None,
    };
    let mut i = typed(w, cond, name, "i", bits);
    vector(&mut i.text, w & 64 != 0, d(w))?;
    let _ = write!(i.text, ", #0x{value:x}");
    Some(i)
}

fn shift(w: u32, cond: u8) -> Option<Insn> {
    let encoded = ((w >> 16) & 63) | ((w >> 1) & 64);
    if encoded < 8 {
        return None;
    }
    let sz = 31 - encoded.leading_zeros();
    let bits = 1 << sz;
    let a = (w >> 8) & 15;
    let u = w & (1 << 24) != 0;
    let q = w & 64 != 0;
    let mut kind = if u { "u" } else { "s" };
    let mut width = bits;
    let mut dest_q = q;
    let mut src_q = q;
    let mut amount = 2 * bits - encoded;
    let name = match a {
        0 => "vshr",
        1 => "vsra",
        2 => "vrshr",
        3 => "vrsra",
        4 if u => {
            kind = "";
            "vsri"
        }
        5 => {
            kind = if u { "" } else { "i" };
            amount = encoded - bits;
            if u { "vsli" } else { "vshl" }
        }
        6 if u => {
            kind = "s";
            amount = encoded - bits;
            "vqshlu"
        }
        7 => {
            amount = encoded - bits;
            "vqshl"
        }
        8 | 9 if w & 128 == 0 => {
            dest_q = false;
            src_q = true;
            width = bits * 2;
            if a == 8 && !u {
                kind = "i";
                if q { "vrshrn" } else { "vshrn" }
            } else if a == 8 {
                kind = "s";
                if q { "vqrshrun" } else { "vqshrun" }
            } else if q {
                "vqrshrn"
            } else {
                "vqshrn"
            }
        }
        10 if !q && w & 128 == 0 => {
            dest_q = true;
            src_q = false;
            amount = encoded - bits;
            if amount == 0 { "vmovl" } else { "vshll" }
        }
        14 | 15 if w & 128 == 0 && bits == 32 => {
            let mut i = Insn::valid(w);
            i.cond = cond;
            i.text.mnemonic("vcvt", false, cond);
            let int = if u { "u32" } else { "s32" };
            if a == 14 {
                let _ = write!(i.text, ".f32.{int} ");
            } else {
                let _ = write!(i.text, ".{int}.f32 ");
            }
            vector(&mut i.text, q, d(w))?;
            i.text.sep();
            vector(&mut i.text, q, m(w))?;
            let _ = write!(i.text, ", #{amount}");
            return Some(i);
        }
        _ => return None,
    };
    let mut i = typed(w, cond, name, kind, width);
    vector(&mut i.text, dest_q, d(w))?;
    i.text.sep();
    vector(&mut i.text, src_q, m(w))?;
    if name != "vmovl" {
        let _ = write!(i.text, ", #{amount}");
    }
    Some(i)
}

fn different(w: u32, cond: u8) -> Option<Insn> {
    let a = (w >> 8) & 15;
    let sz = (w >> 20) & 3;
    let u = w & (1 << 24) != 0;
    let mut kind = if u { "u" } else { "s" };
    let mut bits = 8 << sz;
    let (name, dq, nq, mq) = match a {
        0 => ("vaddl", true, false, false),
        1 => ("vaddw", true, true, false),
        2 => ("vsubl", true, false, false),
        3 => ("vsubw", true, true, false),
        4 => {
            kind = "i";
            bits *= 2;
            (if u { "vraddhn" } else { "vaddhn" }, false, true, true)
        }
        5 => ("vabal", true, false, false),
        6 => {
            kind = "i";
            bits *= 2;
            (if u { "vrsubhn" } else { "vsubhn" }, false, true, true)
        }
        7 => ("vabdl", true, false, false),
        8 => ("vmlal", true, false, false),
        9 if !u && sz != 0 => ("vqdmlal", true, false, false),
        10 => ("vmlsl", true, false, false),
        11 if !u && sz != 0 => ("vqdmlsl", true, false, false),
        12 => ("vmull", true, false, false),
        13 if !u && sz != 0 => ("vqdmull", true, false, false),
        14 if !u && sz == 0 => {
            kind = "p";
            ("vmull", true, false, false)
        }
        _ => return None,
    };
    let mut i = typed(w, cond, name, kind, bits);
    vector(&mut i.text, dq, d(w))?;
    i.text.sep();
    vector(&mut i.text, nq, n(w))?;
    i.text.sep();
    vector(&mut i.text, mq, m(w))?;
    Some(i)
}

fn scalar(w: u32, cond: u8) -> Option<Insn> {
    let a = (w >> 8) & 15;
    let sz = (w >> 20) & 3;
    if sz != 1 && sz != 2 {
        return None;
    }
    let u = w & (1 << 24) != 0;
    let long = matches!(a, 2 | 3 | 6 | 7 | 10 | 11);
    let q = !long && u;
    let mut kind = if long { if u { "u" } else { "s" } } else { "i" };
    let name = match a {
        0 | 1 | 4 | 5 => {
            if a & 1 != 0 {
                if sz != 2 {
                    return None;
                }
                kind = "f";
            }
            if a & 4 != 0 { "vmls" } else { "vmla" }
        }
        2 => "vmlal",
        6 => "vmlsl",
        3 if !u => "vqdmlal",
        7 if !u => "vqdmlsl",
        8 | 9 => {
            if a == 9 {
                if sz != 2 {
                    return None;
                }
                kind = "f";
            }
            "vmul"
        }
        10 => "vmull",
        11 if !u => "vqdmull",
        12 => {
            kind = "s";
            "vqdmulh"
        }
        13 => {
            kind = "s";
            "vqrdmulh"
        }
        _ => return None,
    };
    let (dm, lane) = if sz == 1 {
        (w & 7, ((w >> 3) & 1) | ((w >> 4) & 2))
    } else {
        (w & 15, (w >> 5) & 1)
    };
    let mut i = typed(w, cond, name, kind, 8 << sz);
    vector(&mut i.text, long || q, d(w))?;
    i.text.sep();
    vector(&mut i.text, q, n(w))?;
    let _ = write!(i.text, ", d{dm}[{lane}]");
    Some(i)
}

fn misc(w: u32, cond: u8) -> Option<Insn> {
    let a = (w >> 16) & 3;
    let op = (w >> 7) & 15;
    let sz = (w >> 18) & 3;
    let q = w & 64 != 0;
    let mut kind = "s";
    let mut bits = 8 << sz;
    let mut dq = q;
    let mut mq = q;
    let mut zero = false;
    let mut maxshift = false;
    let name = match (a, op) {
        (0, 0..=2) => {
            kind = "";
            if sz >= 3 - op {
                return None;
            }
            ["vrev64", "vrev32", "vrev16"][op as usize]
        }
        (0, 4 | 5) => {
            kind = if op & 1 == 0 { "s" } else { "u" };
            "vpaddl"
        }
        (0, 8) => "vcls",
        (0, 9) => {
            kind = "i";
            "vclz"
        }
        (0, 10) if sz == 0 => {
            kind = "";
            "vcnt"
        }
        (0, 11) if sz == 0 => {
            bits = 0;
            "vmvn"
        }
        (0, 12 | 13) => {
            kind = if op & 1 == 0 { "s" } else { "u" };
            "vpadal"
        }
        (0, 14) => "vqabs",
        (0, 15) => "vqneg",
        (1, 0..=4 | 8..=12 | 6 | 7 | 14 | 15) => {
            if op & 8 != 0 {
                if sz != 2 {
                    return None;
                }
                kind = "f";
            } else if op == 2 {
                kind = "i";
            }
            zero = op & 7 <= 4;
            match op & 7 {
                0 => "vcgt",
                1 => "vcge",
                2 => "vceq",
                3 => "vcle",
                4 => "vclt",
                6 => "vabs",
                7 => "vneg",
                _ => return None,
            }
        }
        (2, 0..=3) => {
            kind = "";
            if op == 0 {
                if sz != 0 {
                    return None;
                }
                bits = 0;
            } else if sz == 2 && !q && op >= 2 {
                return None;
            }
            ["vswp", "vtrn", "vuzp", "vzip"][op as usize]
        }
        (2, 4) => {
            dq = false;
            mq = true;
            bits *= 2;
            kind = if q { "s" } else { "i" };
            if q { "vqmovun" } else { "vmovn" }
        }
        (2, 5) => {
            dq = false;
            mq = true;
            bits *= 2;
            kind = if q { "u" } else { "s" };
            "vqmovn"
        }
        (2, 6) if !q => {
            dq = true;
            mq = false;
            kind = "i";
            maxshift = true;
            "vshll"
        }
        (2, 12 | 14) if !q && sz == 1 => {
            let to_single = op == 14;
            let mut i = head(
                w,
                cond,
                "vcvt",
                if to_single { ".f32.f16" } else { ".f16.f32" },
            );
            i.extension = Some(Extension::VfpV3Half);
            vector(&mut i.text, to_single, d(w))?;
            i.text.sep();
            vector(&mut i.text, !to_single, m(w))?;
            return Some(i);
        }
        (3, 8..=11) if sz == 2 => {
            kind = if op & 2 != 0 { "f" } else { "u" };
            if op & 1 == 0 { "vrecpe" } else { "vrsqrte" }
        }
        (3, 12..=15) if sz == 2 => {
            let mut i = head(
                w,
                cond,
                "vcvt",
                match op {
                    12 => ".f32.s32",
                    13 => ".f32.u32",
                    14 => ".s32.f32",
                    _ => ".u32.f32",
                },
            );
            vector(&mut i.text, q, d(w))?;
            i.text.sep();
            vector(&mut i.text, q, m(w))?;
            return Some(i);
        }
        _ => return None,
    };
    if sz == 3 {
        return None;
    }
    let mut i = typed(w, cond, name, kind, bits);
    vector(&mut i.text, dq, d(w))?;
    i.text.sep();
    vector(&mut i.text, mq, m(w))?;
    if zero {
        i.text.push(if kind == "f" { ", #0.0" } else { ", #0" });
    }
    if maxshift {
        let _ = write!(i.text, ", #{bits}");
    }
    Some(i)
}
