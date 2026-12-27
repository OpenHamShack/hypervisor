// DDI 0406C.d A7.5-A7.8 and A8: CP10/11 are decoded here, never as generic
// coprocessors. D32 extends only double register numbers; singles stop at s31.
use super::{head, n, reg};
use crate::{Extension, Insn};
use core::fmt::Write;

fn number(w: u32, double: bool, field: u32, bit: u32) -> u32 {
    let v = (w >> field) & 15;
    let b = (w >> bit) & 1;
    if double { v | (b << 4) } else { (v << 1) | b }
}

pub(super) fn decode(w: u32, addr: u32, cond: u8) -> Option<Insn> {
    if (w >> 9) & 7 != 5 {
        return None;
    }
    let double = w & 0x100 != 0;
    let vd = number(w, double, 12, 22);
    let vn = number(w, double, 16, 7);
    let vm = number(w, double, 0, 5);
    let suffix = if double { ".f64" } else { ".f32" };
    if w & 0x0fe0_00d0 == 0x0c40_0010 {
        let load = w & (1 << 20) != 0;
        let t = (w >> 12) & 15;
        let t2 = (w >> 16) & 15;
        let start = number(w, double, 0, 5);
        if t == 15 || t2 == 15 || (load && t == t2) || (!double && start == 31) {
            return None;
        }
        let mut i = head(w, cond, "vmov", "");
        if load {
            i.text.reg(t);
            i.text.sep();
            i.text.reg(t2);
            i.text.sep();
        }
        reg(&mut i.text, double, start);
        if !double {
            i.text.sep();
            reg(&mut i.text, false, start + 1);
        }
        if !load {
            i.text.sep();
            i.text.reg(t);
            i.text.sep();
            i.text.reg(t2);
        }
        return Some(i);
    }
    if w & 0x0e00_0000 == 0x0c00_0000 {
        return super::ldst::vfp(w, addr, cond);
    }
    if w & 0x0f00_0010 == 0x0e00_0010 {
        return transfer(w, cond);
    }
    if w & 0x0f00_0010 != 0x0e00_0000 {
        return None;
    }
    let op = (w >> 20) & 11;
    let neg = w & 64 != 0;
    if op != 11 {
        let name = match (op, neg) {
            (0, false) => "vmla",
            (0, true) => "vmls",
            (1, false) => "vnmls",
            (1, true) => "vnmla",
            (2, false) => "vmul",
            (2, true) => "vnmul",
            (3, false) => "vadd",
            (3, true) => "vsub",
            (8, false) => "vdiv",
            (9, false) => "vfnms",
            (9, true) => "vfnma",
            (10, false) => "vfma",
            (10, true) => "vfms",
            _ => return None,
        };
        let mut i = head(w, cond, name, suffix);
        if op == 9 || op == 10 {
            i.extension = Some(Extension::VfpV4);
        }
        reg(&mut i.text, double, vd);
        i.text.sep();
        reg(&mut i.text, double, vn);
        i.text.sep();
        reg(&mut i.text, double, vm);
        return Some(i);
    }
    if !neg {
        if w & 128 != 0 {
            return None;
        }
        let mut i = head(w, cond, "vmov", suffix);
        reg(&mut i.text, double, vd);
        i.text.sep();
        super::float_imm(&mut i.text, ((w >> 12) & 0xf0) | (w & 15));
        return Some(i);
    }
    let op2 = (w >> 16) & 15;
    let b = w & 128 != 0;
    let mut i;
    match op2 {
        0 | 1 => {
            i = head(
                w,
                cond,
                match (op2, b) {
                    (0, false) => "vmov",
                    (0, true) => "vabs",
                    (1, false) => "vneg",
                    _ => "vsqrt",
                },
                suffix,
            );
            reg(&mut i.text, double, vd);
            i.text.sep();
            reg(&mut i.text, double, vm);
        }
        2 | 3 if !double => {
            i = head(
                w,
                cond,
                if b { "vcvtt" } else { "vcvtb" },
                if op2 == 2 { ".f32.f16" } else { ".f16.f32" },
            );
            i.extension = Some(Extension::VfpV3Half);
            reg(&mut i.text, false, vd);
            i.text.sep();
            reg(&mut i.text, false, vm);
        }
        4 | 5 => {
            if op2 == 5 && w & 0x2f != 0 {
                return None;
            }
            i = head(w, cond, if b { "vcmpe" } else { "vcmp" }, suffix);
            reg(&mut i.text, double, vd);
            i.text.sep();
            if op2 == 5 {
                i.text.push("#0.0");
            } else {
                reg(&mut i.text, double, vm);
            }
        }
        7 if b => {
            i = head(
                w,
                cond,
                "vcvt",
                if double { ".f32.f64" } else { ".f64.f32" },
            );
            reg(&mut i.text, !double, number(w, !double, 12, 22));
            i.text.sep();
            reg(&mut i.text, double, vm);
        }
        8 => {
            i = conversion_head(w, cond, "vcvt", suffix, if b { ".s32" } else { ".u32" });
            reg(&mut i.text, double, vd);
            i.text.sep();
            reg(&mut i.text, false, number(w, false, 0, 5));
        }
        12 | 13 => {
            i = conversion_head(
                w,
                cond,
                if b { "vcvt" } else { "vcvtr" },
                if op2 == 13 { ".s32" } else { ".u32" },
                suffix,
            );
            reg(&mut i.text, false, number(w, false, 12, 22));
            i.text.sep();
            reg(&mut i.text, double, vm);
        }
        10 | 11 | 14 | 15 => {
            let bits: u32 = if b { 32 } else { 16 };
            let fraction = bits.checked_sub(((w & 15) << 1) | ((w >> 5) & 1))?;
            let ty = match (op2 & 1, b) {
                (0, false) => ".s16",
                (0, true) => ".s32",
                (1, false) => ".u16",
                _ => ".u32",
            };
            i = if op2 < 12 {
                conversion_head(w, cond, "vcvt", suffix, ty)
            } else {
                conversion_head(w, cond, "vcvt", ty, suffix)
            };
            reg(&mut i.text, double, vd);
            i.text.sep();
            reg(&mut i.text, double, vd);
            let _ = write!(i.text, ", #{fraction}");
        }
        _ => return None,
    }
    Some(i)
}

fn conversion_head(w: u32, cond: u8, name: &str, a: &str, b: &str) -> Insn {
    let mut i = Insn::valid(w);
    i.cond = cond;
    i.text.mnemonic(name, false, cond);
    i.text.push(a);
    i.text.push(b);
    i.text.push(" ");
    i
}

fn transfer(w: u32, cond: u8) -> Option<Insn> {
    let load = w & (1 << 20) != 0;
    let t = (w >> 12) & 15;
    let op = (w >> 21) & 7;
    let mut i = head(w, cond, "vmov", "");
    if w & 0x100 == 0 {
        if op == 7 && w & 0xef == 0 {
            let sys = match (w >> 16) & 15 {
                0 if load => "fpsid",
                1 => "fpscr",
                6 if load => "mvfr1",
                7 if load => "mvfr0",
                8 => "fpexc",
                9 => "fpinst",
                10 => "fpinst2",
                _ => return None,
            };
            if t == 15 && !(load && sys == "fpscr") {
                return None;
            }
            i = head(w, cond, if load { "vmrs" } else { "vmsr" }, "");
            if load {
                if t == 15 {
                    i.text.push("APSR_nzcv");
                } else {
                    i.text.reg(t);
                }
                i.text.sep();
            }
            i.text.push(sys);
            if !load {
                i.text.sep();
                i.text.reg(t);
            }
        } else if op == 0 && w & 0x6f == 0 {
            if t == 15 {
                return None;
            }
            if load {
                i.text.reg(t);
                i.text.sep();
            }
            reg(&mut i.text, false, (((w >> 16) & 15) << 1) | ((w >> 7) & 1));
            if !load {
                i.text.sep();
                i.text.reg(t);
            }
        } else {
            return None;
        }
    } else {
        if t == 15 || w & 15 != 0 {
            return None;
        }
        let dn = n(w);
        if !load && op & 4 != 0 {
            // VDUP core uses B:E to select byte, halfword or word.
            let bits = if w & (1 << 22) != 0 {
                8
            } else if w & 32 != 0 {
                16
            } else {
                32
            };
            if w & 64 != 0 || (bits == 8 && w & 32 != 0) {
                return None;
            }
            i = Insn::valid(w);
            i.cond = cond;
            i.text.mnemonic("vdup", false, cond);
            let _ = write!(i.text, ".{bits} ");
            super::vector(&mut i.text, w & (1 << 21) != 0, dn)?;
            i.text.sep();
            i.text.reg(t);
        } else {
            let opc1 = (w >> 21) & 3;
            let opc2 = (w >> 5) & 3;
            let (bits, lane) = if opc1 & 2 != 0 {
                (8, ((opc1 & 1) << 2) | opc2)
            } else if opc2 & 1 != 0 {
                (16, ((opc1 & 1) << 1) | (opc2 >> 1))
            } else if opc2 == 0 {
                (32, opc1 & 1)
            } else {
                return None;
            };
            if !load && w & (1 << 23) != 0 {
                return None;
            }
            if load && bits == 32 && w & (1 << 23) != 0 {
                return None;
            }
            i = Insn::valid(w);
            i.cond = cond;
            i.text.mnemonic("vmov", false, cond);
            let kind = if load && bits != 32 {
                if w & (1 << 23) != 0 { "u" } else { "s" }
            } else {
                ""
            };
            let _ = write!(i.text, ".{kind}{bits} ");
            if load {
                i.text.reg(t);
                i.text.sep();
            }
            let _ = write!(i.text, "d{dn}[{lane}]");
            if !load {
                i.text.sep();
                i.text.reg(t);
            }
        }
    }
    Some(i)
}
