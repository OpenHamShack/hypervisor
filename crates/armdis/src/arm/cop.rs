use crate::{Insn, cp15_name};
use core::fmt::Write;

pub(super) fn decode(w: u32, addr: u32) -> Option<Insn> {
    fields(w, addr, (w >> 28) as u8, w >> 28 == 15)
}

pub(crate) fn thumb(w: u32, addr: u32, cond: u8) -> Option<Insn> {
    // A8's shared A32/T32 diagrams differ in core-register restrictions.
    // Do not change deprecated A32 PC transfers when rejecting Thumb forms.
    let t = (w >> 12) & 15;
    let n = (w >> 16) & 15;
    let load = w & (1 << 20) != 0;
    if w & 0x0fe0_0000 == 0x0c40_0000 {
        if t == 13 || n == 13 {
            return None;
        }
    } else if w & 0x0e00_0000 == 0x0c00_0000 {
        if !load && n == 15 {
            return None;
        }
    } else if w & 0x0f00_0010 == 0x0e00_0010 && (t == 13 || (!load && t == 15)) {
        return None;
    }
    fields(w, addr.wrapping_sub(4), cond, w & 0x1000_0000 != 0)
}

fn fields(w: u32, addr: u32, cond: u8, two: bool) -> Option<Insn> {
    let cp = (w >> 8) & 15;
    // CP10/11 occupy the VFP/NEON tables. Invalid SIMD words must not fall
    // through to generic coprocessor spellings.
    if cp == 10 || cp == 11 {
        return None;
    }
    let mut i = Insn::valid(w);
    i.cond = cond;
    let load = w & (1 << 20) != 0;
    let n = (w >> 16) & 15;
    let t = (w >> 12) & 15;
    let m = w & 15;
    if w & 0x0fe0_0000 == 0x0c40_0000 {
        if t == 15 || n == 15 || (load && t == n) {
            return None;
        }
        i.text.push(if load { "mrrc" } else { "mcrr" });
        if two {
            i.text.push("2");
        }
        i.text.mnemonic("", false, i.cond);
        let _ = write!(i.text, " p{cp}, {}, ", (w >> 4) & 15);
        i.text.reg(t);
        i.text.sep();
        i.text.reg(n);
        let _ = write!(i.text, ", c{m}");
    } else if w & 0x0e00_0000 == 0x0c00_0000 {
        let p = w & (1 << 24) != 0;
        let u = w & (1 << 23) != 0;
        let wb = w & (1 << 21) != 0;
        if (!p && !u && !wb) || (wb && n == 15) {
            return None;
        }
        i.text.push(if load { "ldc" } else { "stc" });
        if two {
            i.text.push("2");
        }
        if w & (1 << 22) != 0 {
            i.text.push("l");
        }
        i.text.mnemonic("", false, i.cond);
        let _ = write!(i.text, " p{cp}, c{t}, [");
        i.text.reg(n);
        let offset = (w & 255) * 4;
        if p && offset != 0 {
            i.text.sep();
            i.text.imm(offset, !u);
        }
        i.text.push("]");
        if p && wb {
            i.text.push("!");
        }
        if !p {
            i.text.sep();
            if wb {
                i.text.imm(offset, !u);
            } else {
                let _ = write!(i.text, "{{{}}}", w & 255);
            }
        }
        if load && n == 15 {
            let base = addr.wrapping_add(8) & !3;
            let target = if !p {
                base
            } else if u {
                base.wrapping_add(offset)
            } else {
                base.wrapping_sub(offset)
            };
            i.target = Some(target);
            i.text.literal(target);
        }
    } else if w & 0x0f00_0000 == 0x0e00_0000 {
        let transfer = w & 0x10 != 0;
        let op1 = (w >> if transfer { 21 } else { 20 }) & if transfer { 7 } else { 15 };
        let op2 = (w >> 5) & 7;
        i.text.push(if !transfer {
            "cdp"
        } else if load {
            "mrc"
        } else {
            "mcr"
        });
        if two {
            i.text.push("2");
        }
        i.text.mnemonic("", false, i.cond);
        let _ = write!(i.text, " p{cp}, {op1}, ");
        if transfer {
            // MRC to PC updates NZCV; it does not branch. MCR permits PC
            // (deprecated), and also has no control-flow effect.
            if load && t == 15 {
                i.text.push("apsr_nzcv");
            } else {
                i.text.reg(t);
            }
        } else {
            let _ = write!(i.text, "c{t}");
        }
        let _ = write!(i.text, ", c{n}, c{m}, {op2}");
        if transfer && cp == 15
            && let Some(name) = cp15_name(n as u8, op1 as u8, m as u8, op2 as u8) {
            i.text.push(" ; ");
            i.text.push(name);
        }
    } else {
        return None;
    }
    Some(i)
}
