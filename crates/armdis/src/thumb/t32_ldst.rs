// DDI 0406C.d A6.3.5-.10 and A8 memory instruction pages. Keep addressing
// fields explicit: register offsets and post-index immediates are not literals.
use super::t32::{bad, head, regs};
use crate::{Flow, Insn, it::State};

fn address(i: &mut Insn, n: u32, offset: u32, add: bool, pre: bool, wb: bool) {
    i.text.push(", [");
    i.text.reg(n);
    if pre && offset != 0 {
        i.text.sep();
        i.text.imm(offset, !add);
    }
    i.text.push("]");
    if pre && wb {
        i.text.push("!");
    }
    if !pre {
        i.text.sep();
        i.text.imm(offset, !add);
    }
}
fn literal(i: &mut Insn, addr: u32, offset: u32, add: bool) {
    let pc = addr.wrapping_add(4) & !3;
    let target = if add {
        pc.wrapping_add(offset)
    } else {
        pc.wrapping_sub(offset)
    };
    i.target = Some(target);
    i.text.literal(target);
}

pub(super) fn single(w: u32, addr: u32, mut i: Insn) -> Option<Insn> {
    let op = (w >> 20) & 31;
    let size = op & 7;
    let signed = op & 16 != 0;
    if size > 5 || (signed && !matches!(size, 1 | 3)) {
        return None;
    }
    let load = size & 1 != 0;
    let n = (w >> 16) & 15;
    let t = (w >> 12) & 15;
    let hint = load && t == 15 && size != 5;
    let lit = load && n == 15;
    if !load && (n == 15 || t == 15) {
        return None;
    }
    if size != 5 && size != 4 && t == 13 {
        return None;
    }
    let name = match (size, signed) {
        (0, _) => "strb",
        (1, false) => "ldrb",
        (1, true) => "ldrsb",
        (2, _) => "strh",
        (3, false) => "ldrh",
        (3, true) => "ldrsh",
        (4, _) => "str",
        _ => "ldr",
    };
    let positive = op & 8 != 0;
    let indexed = !lit && !positive && w & 0x800 != 0;
    let reg = !lit && !positive && !indexed;
    let unpriv = indexed && w & 0xf00 == 0xe00;
    let pre = !indexed || w & 0x400 != 0;
    let add = if lit || positive {
        positive
    } else {
        w & 0x200 != 0
    };
    let wb = indexed && !unpriv && w & 0x100 != 0;
    let offset = if lit || positive { w & 0xfff } else { w & 255 };
    if reg && (w & 0xfc0 != 0 || bad(w & 15)) {
        return None;
    }
    if indexed && ((!pre && !wb && !unpriv) || (wb && n == t)) {
        return None;
    }
    if t == 15 && (!load || (size == 5 && unpriv)) {
        return None;
    }
    if hint && indexed && (unpriv || wb || !pre) {
        return None;
    }
    if hint && signed && size == 3 {
        // A6.3.8 explicitly assigns these unallocated hints NOP behavior.
        head(&mut i, "nop", false);
        return Some(i);
    }
    if !hint
        && !unpriv
        && n == 13
        && t != 13
        && offset == 4
        && !reg
        && ((!load && pre && !add && wb) || (load && !pre && add && wb))
    {
        head(&mut i, if load { "pop" } else { "push" }, false);
        i.text.push(" ");
        i.text.list(1 << t);
        if load && t == 15 {
            i.flow = Flow::Return;
        }
        return Some(i);
    }
    if hint {
        head(
            &mut i,
            if signed {
                "pli"
            } else if size == 3 && !lit {
                "pldw"
            } else {
                "pld"
            },
            false,
        );
        i.text.push(" [");
        i.text.reg(n);
    } else {
        head(
            &mut i,
            if unpriv {
                match name {
                    "str" => "strt",
                    "strb" => "strbt",
                    "strh" => "strht",
                    "ldr" => "ldrt",
                    "ldrb" => "ldrbt",
                    "ldrh" => "ldrht",
                    "ldrsb" => "ldrsbt",
                    _ => "ldrsht",
                }
            } else {
                name
            },
            false,
        );
        regs(&mut i, &[t]);
        i.text.push(", [");
        i.text.reg(n);
    }
    if reg {
        i.text.sep();
        i.text.reg(w & 15);
        i.text.shift(0, (w >> 4) & 3);
    } else if (pre || unpriv) && offset != 0 {
        i.text.sep();
        i.text.imm(offset, !add && !unpriv);
    }
    i.text.push("]");
    if pre && wb {
        i.text.push("!");
    }
    if !pre {
        i.text.sep();
        i.text.imm(offset, !add);
    }
    if lit {
        literal(&mut i, addr, offset, positive);
    }
    if load && t == 15 && !hint {
        i.flow = Flow::Indirect;
    }
    Some(i)
}

pub(super) fn dual(w: u32, addr: u32, mut i: Insn) -> Option<Insn> {
    let n = (w >> 16) & 15;
    let t = (w >> 12) & 15;
    let t2 = (w >> 8) & 15;
    let load = w & 0x100000 != 0;
    if w & 0x01200000 != 0 {
        let pre = w & 0x1000000 != 0;
        let wb = w & 0x200000 != 0;
        let add = w & 0x800000 != 0;
        if bad(t)
            || bad(t2)
            || t == t2
            || (wb && (n == 15 || n == t || n == t2))
            || (!load && n == 15)
        {
            return None;
        }
        head(&mut i, if load { "ldrd" } else { "strd" }, false);
        regs(&mut i, &[t, t2]);
        address(&mut i, n, (w & 255) * 4, add, pre, wb);
        if load && n == 15 {
            literal(&mut i, addr, (w & 255) * 4, add);
        }
    } else if w & 0x800000 == 0 {
        if n == 15 || bad(t) || (load && t2 != 15) {
            return None;
        }
        if !load && (bad(t2) || t2 == t || t2 == n) {
            return None;
        }
        head(&mut i, if load { "ldrex" } else { "strex" }, false);
        if load {
            regs(&mut i, &[t]);
        } else {
            regs(&mut i, &[t2, t]);
        }
        address(&mut i, n, (w & 255) * 4, true, true, false);
    } else if load && w & 0xffe0 == 0xf000 {
        if n == 13 || bad(w & 15) {
            return None;
        }
        let half = w & 16 != 0;
        head(&mut i, if half { "tbh" } else { "tbb" }, false);
        i.text.push(" [");
        i.text.reg(n);
        i.text.sep();
        i.text.reg(w & 15);
        if half {
            i.text.shift(0, 1);
        }
        i.text.push("]");
        i.flow = Flow::Indirect;
        // Only a PC table base is statically knowable. PC here is unaligned.
        if n == 15 {
            i.target = Some(addr.wrapping_add(4));
        }
    } else {
        let op = (w >> 4) & 15;
        let d = w & 15;
        if n == 15
            || bad(t)
            || !matches!(op, 4 | 5 | 7)
            || (op != 7 && t2 != 15)
            || (op == 7 && (bad(t2) || t == t2))
            || (load && d != 15)
            || (!load && (bad(d) || d == n || d == t || (op == 7 && d == t2)))
        {
            return None;
        }
        head(
            &mut i,
            match (load, op) {
                (false, 4) => "strexb",
                (true, 4) => "ldrexb",
                (false, 5) => "strexh",
                (true, 5) => "ldrexh",
                (false, _) => "strexd",
                _ => "ldrexd",
            },
            false,
        );
        if load {
            regs(&mut i, &[t]);
        } else {
            regs(&mut i, &[d, t]);
        }
        if op == 7 {
            i.text.sep();
            i.text.reg(t2);
        }
        address(&mut i, n, 0, true, true, false);
    }
    Some(i)
}

pub(super) fn multiple(w: u32, mut i: Insn, it: State) -> Option<Insn> {
    let op = (w >> 23) & 3;
    let n = (w >> 16) & 15;
    let load = w & 0x100000 != 0;
    let wb = w & 0x200000 != 0;
    if op == 0 || op == 3 {
        if it.active() {
            return None;
        }
        if load {
            if n == 15 || w & 0xffff != 0xc000 {
                return None;
            }
            head(&mut i, if op == 0 { "rfedb" } else { "rfeia" }, false);
            regs(&mut i, &[n]);
            if wb {
                i.text.push("!");
            }
            i.flow = Flow::Exception;
        } else {
            let mode = w & 31;
            if n != 13
                || w & 0xffe0 != 0xc000
                || !matches!(
                    mode,
                    0x10 | 0x11 | 0x12 | 0x13 | 0x16 | 0x17 | 0x1a | 0x1b | 0x1f
                )
            {
                return None;
            }
            head(&mut i, if op == 0 { "srsdb" } else { "srsia" }, false);
            regs(&mut i, &[13]);
            if wb {
                i.text.push("!");
            }
            i.text.sep();
            i.text.imm(mode, false);
        }
    } else {
        let mask = w & 0xffff;
        if n == 15
            || mask.count_ones() < 2
            || mask & 0x2000 != 0
            || (!load && mask & 0x8000 != 0)
            || (load && mask & 0xc000 == 0xc000)
            || (wb && mask & (1 << n) != 0)
        {
            return None;
        }
        let stack = n == 13 && wb && ((load && op == 1) || (!load && op == 2));
        head(
            &mut i,
            match (stack, load, op) {
                (true, true, _) => "pop",
                (true, false, _) => "push",
                (false, true, 1) => "ldmia",
                (false, false, 1) => "stmia",
                (false, true, _) => "ldmdb",
                _ => "stmdb",
            },
            false,
        );
        if stack {
            i.text.push(" ");
        } else {
            regs(&mut i, &[n]);
            if wb {
                i.text.push("!");
            }
            i.text.sep();
        }
        i.text.list(mask);
        if load && mask & 0x8000 != 0 {
            i.flow = if n == 13 && wb {
                Flow::Return
            } else {
                Flow::Indirect
            };
        }
    }
    Some(i)
}
