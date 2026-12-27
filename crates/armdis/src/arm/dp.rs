use crate::{Flow, Insn};

pub(super) fn decode(w: u32) -> Option<Insn> {
    let mut i = Insn::valid(w);
    let d = (w >> 12) & 15;
    let n = (w >> 16) & 15;
    let m = w & 15;
    let immediate = w & (1 << 25) != 0;
    let s = w & (1 << 20) != 0;
    let op = (w >> 21) & 15;
    if w & 0x0fb0_0000 == 0x0300_0000 {
        if d == 15 {
            return None;
        }
        i.text.mnemonic(
            if w & (1 << 22) == 0 { "movw" } else { "movt" },
            false,
            i.cond,
        );
        i.text.push(" ");
        i.text.reg(d);
        i.text.sep();
        i.text.imm(((w >> 4) & 0xf000) | (w & 0xfff), false);
        return Some(i);
    }
    if w & 0x0fff_ffff == 0x0320_f000 {
        i.text.mnemonic("nop", false, i.cond);
        return Some(i);
    }
    // A5.2 separates op=10xx,S=0 from DP: this includes status-register
    // access, hints, and miscellaneous instructions, not TST without flags.
    if op & 12 == 8 && !s {
        if immediate {
            return None;
        }
        if w & 0x0fff_0ff0 == 0x016f_0f10 {
            if d == 15 || m == 15 {
                return None;
            }
            i.text.mnemonic("clz", false, i.cond);
            i.text.push(" ");
            i.text.reg(d);
            i.text.sep();
            i.text.reg(m);
            return Some(i);
        }
        if w & 0x0f90_0ff0 == 0x0100_0050 {
            if d == 15 || n == 15 || m == 15 {
                return None;
            }
            i.text.mnemonic(
                ["qadd", "qsub", "qdadd", "qdsub"][((w >> 21) & 3) as usize],
                false,
                i.cond,
            );
            i.text.push(" ");
            i.text.reg(d);
            i.text.sep();
            i.text.reg(m);
            i.text.sep();
            i.text.reg(n);
            return Some(i);
        }
        if w & 0x0f90_0090 == 0x0100_0080 {
            return half_multiply(w);
        }
        return None;
    }
    let test = (8..=11).contains(&op);
    let unary = op == 13 || op == 15;
    if (test && d != 0) || (unary && n != 0) {
        return None;
    }
    let reg_shift = !immediate && w & 0x10 != 0;
    let rs = (w >> 8) & 15;
    if reg_shift && (w & 0x80 != 0 || d == 15 || n == 15 || m == 15 || rs == 15) {
        return None;
    }
    let kind = (w >> 5) & 3;
    let amount = (w >> 7) & 31;
    let shift_alias = op == 13 && !immediate;
    let name = if shift_alias {
        if reg_shift || kind != 0 || amount != 0 {
            if !reg_shift && kind == 3 && amount == 0 {
                "rrx"
            } else {
                ["lsl", "lsr", "asr", "ror"][kind as usize]
            }
        } else {
            "mov"
        }
    } else {
        [
            "and", "eor", "sub", "rsb", "add", "adc", "sbc", "rsc", "tst", "teq", "cmp", "cmn",
            "orr", "mov", "bic", "mvn",
        ][op as usize]
    };
    i.text.mnemonic(name, s && !test, i.cond);
    i.text.push(" ");
    if !test {
        i.text.reg(d);
        i.text.sep();
    }
    if !unary {
        i.text.reg(n);
        i.text.sep();
    }
    if immediate {
        i.text
            .imm((w & 255).rotate_right(((w >> 8) & 15) * 2), false);
    } else {
        i.text.reg(m);
        if shift_alias {
            if reg_shift {
                i.text.sep();
                i.text.reg(rs);
            } else if name != "mov" && name != "rrx" {
                i.text.sep();
                i.text.imm(if amount == 0 { 32 } else { amount }, false);
            }
        } else if reg_shift {
            i.text.sep();
            i.text.push(["lsl ", "lsr ", "asr ", "ror "][kind as usize]);
            i.text.reg(rs);
        } else {
            i.text.shift(kind, amount);
        }
    }
    if !test && d == 15 {
        i.flow = if s {
            Flow::Exception
        } else if op == 13 && !immediate && !reg_shift && kind == 0 && amount == 0 && m == 14 {
            Flow::Return
        } else {
            Flow::Indirect
        };
    }
    Some(i)
}

pub(super) fn multiply(w: u32) -> Option<Insn> {
    let op = (w >> 21) & 7;
    let s = w & (1 << 20) != 0;
    let hi = (w >> 16) & 15;
    let lo = (w >> 12) & 15;
    let rs = (w >> 8) & 15;
    let rm = w & 15;
    if hi == 15 || rs == 15 || rm == 15 {
        return None;
    }
    let name = match op {
        0 if lo == 0 => "mul",
        1 if lo != 15 => "mla",
        2 if !s && lo != 15 && hi != lo => "umaal",
        3 if !s && lo != 15 => "mls",
        4..=7 if lo != 15 && hi != lo => ["umull", "umlal", "smull", "smlal"][(op - 4) as usize],
        _ => return None,
    };
    let mut i = Insn::valid(w);
    i.text.mnemonic(name, s, i.cond);
    i.text.push(" ");
    if op == 2 || op >= 4 {
        i.text.reg(lo);
        i.text.sep();
    }
    i.text.reg(hi);
    i.text.sep();
    i.text.reg(rm);
    i.text.sep();
    i.text.reg(rs);
    if op == 1 || op == 3 {
        i.text.sep();
        i.text.reg(lo);
    }
    Some(i)
}

fn half_multiply(w: u32) -> Option<Insn> {
    let op = (w >> 21) & 3;
    let hi = (w >> 16) & 15;
    let lo = (w >> 12) & 15;
    let rs = (w >> 8) & 15;
    let rm = w & 15;
    let x = w & 0x20 != 0;
    let y = w & 0x40 != 0;
    let acc = op == 0 || (op == 1 && !x);
    if hi == 15 || rs == 15 || rm == 15 {
        return None;
    }
    if (acc || op == 2) && lo == 15 {
        return None;
    }
    if op == 2 && hi == lo {
        return None;
    }
    if (op == 3 || (op == 1 && x)) && lo != 0 {
        return None;
    }
    let mut i = Insn::valid(w);
    i.text.push(match op {
        0 => "smla",
        1 if x => "smulw",
        1 => "smlaw",
        2 => "smlal",
        _ => "smul",
    });
    if op != 1 {
        i.text.push(if x { "t" } else { "b" });
    }
    i.text.push(if y { "t" } else { "b" });
    i.text.mnemonic("", false, i.cond);
    i.text.push(" ");
    if op == 2 {
        i.text.reg(lo);
        i.text.sep();
    }
    i.text.reg(hi);
    i.text.sep();
    i.text.reg(rm);
    i.text.sep();
    i.text.reg(rs);
    if acc {
        i.text.sep();
        i.text.reg(lo);
    }
    Some(i)
}
