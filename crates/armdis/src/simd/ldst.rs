// A7.6/A7.7 and A8 VLD/VST: lists are enumerated, including interleaved
// structures. Rm=13 means implicit stride writeback, not a reference to SP.
use super::{d, head, reg};
use crate::Insn;
use core::fmt::Write;

pub(super) fn vfp(w: u32, addr: u32, cond: u8) -> Option<Insn> {
    let load = w & (1 << 20) != 0;
    let p = w & (1 << 24) != 0;
    let u = w & (1 << 23) != 0;
    let wb = w & (1 << 21) != 0;
    let double = w & 256 != 0;
    let start = if double {
        d(w)
    } else {
        ((w >> 11) & 30) | ((w >> 22) & 1)
    };
    let rn = (w >> 16) & 15;
    let off = (w & 255) * 4;
    if p && !wb {
        if rn == 15 && !load {
            return None;
        }
        let mut i = head(w, cond, if load { "vldr" } else { "vstr" }, "");
        reg(&mut i.text, double, start);
        i.text.push(", [");
        i.text.reg(rn);
        if off != 0 {
            i.text.sep();
            i.text.imm(off, !u);
        }
        i.text.push("]");
        if load && rn == 15 {
            let base = addr.wrapping_add(8) & !3;
            let target = if u {
                base.wrapping_add(off)
            } else {
                base.wrapping_sub(off)
            };
            i.target = Some(target);
            i.text.literal(target);
        }
        return Some(i);
    }
    if rn == 15 || (!p && !u) || (p && (u || !wb)) {
        return None;
    }
    let count = (w & 255) >> u32::from(double);
    if count == 0 || start + count > 32 || (double && (count > 16 || w & 1 != 0)) {
        return None;
    }
    let stack = wb && rn == 13 && ((load && !p && u) || (!load && p && !u));
    let mut i = head(
        w,
        cond,
        if stack {
            if load { "vpop" } else { "vpush" }
        } else if load {
            if p { "vldmdb" } else { "vldmia" }
        } else if p {
            "vstmdb"
        } else {
            "vstmia"
        },
        "",
    );
    if !stack {
        i.text.reg(rn);
        if wb {
            i.text.push("!");
        }
        i.text.sep();
    }
    i.text.push("{");
    for r in start..start + count {
        if r != start {
            i.text.sep();
        }
        reg(&mut i.text, double, r);
    }
    i.text.push("}");
    Some(i)
}

pub(super) fn neon(w: u32, cond: u8) -> Option<Insn> {
    let load = w & (1 << 21) != 0;
    let single = w & (1 << 23) != 0;
    let rn = (w >> 16) & 15;
    let rm = w & 15;
    let vd = d(w);
    if rn == 15 {
        return None;
    }
    let ty = (w >> 8) & 15;
    let size = (w >> 6) & 3;
    let (structures, count, stride, bits, lane, align);
    if !single {
        (structures, count, stride) = match ty {
            0 => (4, 4, 1),
            1 => (4, 4, 2),
            2 => (1, 4, 1),
            3 => (2, 4, 1),
            4 => (3, 3, 1),
            5 => (3, 3, 2),
            6 => (1, 3, 1),
            7 => (1, 1, 1),
            8 => (2, 2, 1),
            9 => (2, 2, 2),
            10 => (1, 2, 1),
            _ => return None,
        };
        if size == 3 && structures != 1 {
            return None;
        }
        let a = (w >> 4) & 3;
        if (matches!(ty, 4..=7) && a > 1) || (matches!(ty, 8..=10) && a > 2) {
            return None;
        }
        bits = 8 << size;
        align = if a == 0 { 0 } else { 32 << a };
        lane = None;
    } else if ty < 12 {
        let sz = ty >> 2;
        structures = (ty & 3) + 1;
        count = structures;
        bits = 8 << sz;
        let index_align = (w >> 4) & 15;
        let index = index_align >> (sz + 1);
        stride = if sz == 0 {
            1
        } else {
            1 + ((index_align >> sz) & 1)
        };
        let a = index_align & ((1 << sz) - 1);
        align = match (sz, structures, a) {
            (0, 1 | 3, _) if index_align & 1 != 0 => return None,
            (0, 2 | 4, _) if index_align & 1 != 0 => structures * 8,
            (_, _, 0) => 0,
            (1, 1 | 2 | 4, 1) => structures * 16,
            (2, 1, 3) => 32,
            (2, 2, 1) => 64,
            (2, 4, 1) => 64,
            (2, 4, 2) => 128,
            _ => return None,
        };
        if structures == 1 && stride != 1 {
            return None;
        }
        lane = Some(Some(index));
    } else {
        if !load {
            return None;
        }
        structures = (ty & 3) + 1;
        let t = (w >> 5) & 1;
        count = if structures == 1 { 1 + t } else { structures };
        stride = if structures == 1 { 1 } else { 1 + t };
        let a = (w >> 4) & 1;
        if size == 3 && !(structures == 4 && a == 1) {
            return None;
        }
        if structures == 3 && a != 0 || structures == 1 && size == 0 && a != 0 {
            return None;
        }
        bits = if size == 3 { 32 } else { 8 << size };
        align = if a == 0 {
            0
        } else if size == 3 {
            128
        } else if size == 2 && structures == 4 {
            64
        } else {
            bits * structures
        };
        lane = Some(None);
    }
    if vd + (count - 1) * stride > 31 {
        return None;
    }
    let mut i = Insn::valid(w);
    i.cond = cond;
    i.text.mnemonic(if load { "vld" } else { "vst" }, false, 14);
    let _ = write!(i.text, "{structures}");
    i.text.mnemonic("", false, cond);
    let _ = write!(i.text, ".{bits} {{");
    for r in 0..count {
        if r != 0 {
            i.text.sep();
        }
        let _ = write!(i.text, "d{}", vd + r * stride);
        if let Some(l) = lane {
            i.text.push("[");
            if let Some(l) = l {
                let _ = write!(i.text, "{l}");
            }
            i.text.push("]");
        }
    }
    i.text.push("}, [");
    i.text.reg(rn);
    if align != 0 {
        let _ = write!(i.text, ":{align}");
    }
    i.text.push("]");
    if rm == 13 {
        i.text.push("!");
    } else if rm != 15 {
        i.text.sep();
        i.text.reg(rm);
    }
    Some(i)
}
