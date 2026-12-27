// Clean-room decoding from DDI 0406C.d A6.2 and A8 instruction descriptions.
// Keep IT legality here: the length dispatcher must consume even invalid slots.
use crate::{Flow, Insn, Text, it::State};
use core::fmt::Write;

fn head(i: &mut Insn, name: &str, flags: bool) {
    i.text.mnemonic(name, flags, i.cond);
    i.text.push(" ");
}

fn pair(t: &mut Text, d: u32, m: u32) {
    t.reg(d);
    t.sep();
    t.reg(m);
}

fn memory(i: &mut Insn, name: &str, rt: u32, rn: u32, offset: u32, reg: bool) {
    head(i, name, false);
    i.text.reg(rt);
    i.text.push(", [");
    i.text.reg(rn);
    if reg || offset != 0 {
        i.text.sep();
        if reg {
            i.text.reg(offset)
        } else {
            i.text.imm(offset, false)
        }
    }
    i.text.push("]");
}

fn branch(i: &mut Insn, addr: u32, offset: u32) {
    let target = addr.wrapping_add(4).wrapping_add(offset);
    let _ = write!(i.text, "0x{:04x}_{:04x}", target >> 16, target & 0xffff);
    i.target = Some(target);
    i.flow = Flow::Branch;
}

pub(super) fn decode(half: u16, addr: u32, it: State) -> Option<Insn> {
    let w = u32::from(half);
    let d = w & 7;
    let n = (w >> 3) & 7;
    let m = (w >> 6) & 7;
    let mut i = Insn::empty();
    i.len = 2;
    i.cond = it.cond();
    i.undefined = false;
    match w >> 12 {
        0 | 1 if w < 0x1800 => {
            let op = w >> 11;
            let imm = (w >> 6) & 31;
            if op == 0 && imm == 0 {
                // MOVS T2 is not the IT-suppressed MOV T1. Treating this as
                // conditional MOV would hide an architecturally invalid form.
                if it.active() {
                    return None;
                }
                head(&mut i, "mov", true);
                pair(&mut i.text, d, n);
            } else {
                head(&mut i, ["lsl", "lsr", "asr"][op as usize], !it.active());
                pair(&mut i.text, d, n);
                i.text.sep();
                i.text.imm(if imm == 0 { 32 } else { imm }, false);
            }
        }
        1 => {
            head(
                &mut i,
                if w & 0x200 == 0 { "add" } else { "sub" },
                !it.active(),
            );
            pair(&mut i.text, d, n);
            i.text.sep();
            if w & 0x400 == 0 {
                i.text.reg(m)
            } else {
                i.text.imm(m, false)
            }
        }
        2 | 3 => {
            let op = (w >> 11) & 3;
            head(
                &mut i,
                ["mov", "cmp", "add", "sub"][op as usize],
                op != 1 && !it.active(),
            );
            i.text.reg((w >> 8) & 7);
            i.text.sep();
            i.text.imm(w & 255, false);
        }
        4 if w & 0xfc00 == 0x4000 => {
            let op = (w >> 6) & 15;
            let name = [
                "and", "eor", "lsl", "lsr", "asr", "adc", "sbc", "ror", "tst", "rsb", "cmp", "cmn",
                "orr", "mul", "bic", "mvn",
            ][op as usize];
            head(&mut i, name, !matches!(op, 8 | 10 | 11) && !it.active());
            pair(&mut i.text, d, n);
            if op == 9 {
                i.text.sep();
                i.text.imm(0, false);
            } else if op == 13 {
                i.text.sep();
                i.text.reg(d);
            }
        }
        4 if w & 0xfc00 == 0x4400 => {
            let op = (w >> 8) & 3;
            let dn = d | ((w >> 4) & 8);
            let rm = (w >> 3) & 15;
            if op == 3 {
                let link = w & 0x80 != 0;
                if w & 7 != 0 || (link && rm == 15) || (it.active() && !it.last()) {
                    return None;
                }
                head(&mut i, if link { "blx" } else { "bx" }, false);
                i.text.reg(rm);
                i.flow = if link {
                    Flow::Call
                } else if rm == 14 {
                    Flow::Return
                } else {
                    Flow::Indirect
                };
            } else {
                if (op == 0 && dn == 15 && rm == 15)
                    || (op == 1 && ((dn < 8 && rm < 8) || dn == 15 || rm == 15))
                    || (op != 1 && dn == 15 && it.active() && !it.last())
                {
                    return None;
                }
                head(&mut i, ["add", "cmp", "mov"][op as usize], false);
                if op == 0 && rm == 13 {
                    pair(&mut i.text, dn, 13);
                    i.text.sep();
                    i.text.reg(dn);
                } else {
                    pair(&mut i.text, dn, rm);
                }
                if op != 1 && dn == 15 {
                    i.flow = if op == 2 && rm == 14 {
                        Flow::Return
                    } else {
                        Flow::Indirect
                    };
                }
            }
        }
        4 => {
            let offset = (w & 255) << 2;
            memory(&mut i, "ldr", (w >> 8) & 7, 15, offset, false);
            let target = (addr.wrapping_add(4) & !3).wrapping_add(offset);
            i.text.literal(target);
            i.target = Some(target);
        }
        5 => {
            let op = (w >> 9) & 7;
            memory(
                &mut i,
                [
                    "str", "strh", "strb", "ldrsb", "ldr", "ldrh", "ldrb", "ldrsh",
                ][op as usize],
                d,
                n,
                m,
                true,
            );
        }
        6 | 7 => {
            let byte = w & 0x1000 != 0;
            let load = w & 0x800 != 0;
            let name = match (load, byte) {
                (false, false) => "str",
                (true, false) => "ldr",
                (false, true) => "strb",
                (true, true) => "ldrb",
            };
            memory(
                &mut i,
                name,
                d,
                n,
                ((w >> 6) & 31) << if byte { 0 } else { 2 },
                false,
            );
        }
        8 => memory(
            &mut i,
            if w & 0x800 == 0 { "strh" } else { "ldrh" },
            d,
            n,
            ((w >> 6) & 31) << 1,
            false,
        ),
        9 => memory(
            &mut i,
            if w & 0x800 == 0 { "str" } else { "ldr" },
            (w >> 8) & 7,
            13,
            (w & 255) << 2,
            false,
        ),
        10 => {
            let sp = w & 0x800 != 0;
            let offset = (w & 255) << 2;
            head(&mut i, if sp { "add" } else { "adr" }, false);
            i.text.reg((w >> 8) & 7);
            i.text.sep();
            if sp {
                i.text.push("sp, ");
            }
            i.text.imm(offset, false);
            if !sp {
                let target = (addr.wrapping_add(4) & !3).wrapping_add(offset);
                i.text.literal(target);
                i.target = Some(target);
            }
        }
        11 => return misc(w, i, addr, it),
        12 => {
            let load = w & 0x800 != 0;
            let rn = (w >> 8) & 7;
            let mask = w & 255;
            if mask == 0 {
                return None;
            }
            head(&mut i, if load { "ldmia" } else { "stmia" }, false);
            i.text.reg(rn);
            // T1 LDM suppresses writeback when the base is loaded; STM always
            // writes back, even when a stored base value would be UNKNOWN.
            if !load || mask & (1 << rn) == 0 {
                i.text.push("!");
            }
            i.text.sep();
            i.text.list(mask);
        }
        13 => {
            let cond = ((w >> 8) & 15) as u8;
            if cond >= 14 {
                head(&mut i, if cond == 14 { "udf" } else { "svc" }, false);
                i.text.imm(w & 255, false);
                i.flow = Flow::Exception;
            } else {
                if it.active() {
                    return None;
                }
                i.cond = cond;
                head(&mut i, "b", false);
                branch(&mut i, addr, (((w as i32) << 24) >> 23) as u32);
            }
        }
        14 if w & 0x800 == 0 => {
            if it.active() && !it.last() {
                return None;
            }
            head(&mut i, "b", false);
            branch(&mut i, addr, (((w as i32) << 21) >> 20) as u32);
        }
        _ => return None,
    }
    Some(i)
}

fn misc(w: u32, mut i: Insn, addr: u32, it: State) -> Option<Insn> {
    if w & 0xff00 == 0xb000 {
        head(&mut i, if w & 0x80 == 0 { "add" } else { "sub" }, false);
        i.text.push("sp, ");
        i.text.imm((w & 127) << 2, false);
    } else if w & 0xf500 == 0xb100 {
        if it.active() {
            return None;
        }
        head(&mut i, if w & 0x800 == 0 { "cbz" } else { "cbnz" }, false);
        i.text.reg(w & 7);
        i.text.sep();
        branch(&mut i, addr, ((w >> 2) & 0x3e) | ((w >> 3) & 0x40));
    } else if w & 0xff00 == 0xb200 || w & 0xff00 == 0xba00 {
        let op = (w >> 6) & 3;
        let name = if w & 0x800 == 0 {
            ["sxth", "sxtb", "uxth", "uxtb"][op as usize]
        } else {
            match op {
                0 => "rev",
                1 => "rev16",
                3 => "revsh",
                _ => return None,
            }
        };
        head(&mut i, name, false);
        pair(&mut i.text, w & 7, (w >> 3) & 7);
    } else if w & 0xf600 == 0xb400 {
        let pop = w & 0x800 != 0;
        let mask = (w & 255) | ((w & 0x100) << if pop { 7 } else { 6 });
        if mask == 0 || (pop && mask & 0x8000 != 0 && it.active() && !it.last()) {
            return None;
        }
        head(&mut i, if pop { "pop" } else { "push" }, false);
        i.text.list(mask);
        if pop && mask & 0x8000 != 0 {
            i.flow = Flow::Return;
        }
    } else if w & 0xfff7 == 0xb650 {
        if it.active() {
            return None;
        }
        i.text
            .push(if w & 8 == 0 { "setend le" } else { "setend be" });
    } else if w & 0xffe8 == 0xb660 {
        if it.active() || w & 7 == 0 {
            return None;
        }
        i.text.push(if w & 0x10 == 0 { "cpsie " } else { "cpsid " });
        if w & 4 != 0 {
            i.text.push("a");
        }
        if w & 2 != 0 {
            i.text.push("i");
        }
        if w & 1 != 0 {
            i.text.push("f");
        }
    } else if w & 0xff00 == 0xbe00 {
        // BKPT executes even when the surrounding IT condition fails.
        i.cond = 14;
        head(&mut i, "bkpt", false);
        i.text.imm(w & 255, false);
        i.flow = Flow::Exception;
    } else if w & 0xff00 == 0xbf00 {
        if w & 15 == 0 {
            let name = match (w >> 4) & 15 {
                0 => "nop",
                1 => "yield",
                2 => "wfe",
                3 => "wfi",
                4 => "sev",
                _ => return None,
            };
            i.text.mnemonic(name, false, i.cond);
        } else {
            if it.active() {
                return None;
            }
            let mut state = State::from_half(w as u16)?;
            let first = state.cond();
            i.text.push("it");
            state.advance();
            while state.active() {
                i.text.push(if state.cond() == first { "t" } else { "e" });
                state.advance();
            }
            i.text.push(" ");
            if first == 14 {
                i.text.push("al");
            } else {
                i.text.mnemonic("", false, first);
            }
        }
    } else {
        return None;
    }
    Some(i)
}
