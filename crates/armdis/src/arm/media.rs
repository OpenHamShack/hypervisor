use crate::{Extension, Insn};

pub(super) fn decode(w: u32) -> Option<Insn> {
    let mut i = Insn::valid(w);
    let d = (w >> 12) & 15;
    let n = (w >> 16) & 15;
    let m = w & 15;
    if w & 0x0f80_0f10 == 0x0600_0f10 {
        let prefix = match (w >> 20) & 7 {
            1 => "s",
            2 => "q",
            3 => "sh",
            5 => "u",
            6 => "uq",
            7 => "uh",
            _ => return None,
        };
        let op = match (w >> 5) & 7 {
            0 => "add16",
            1 => "asx",
            2 => "sax",
            3 => "sub16",
            4 => "add8",
            7 => "sub8",
            _ => return None,
        };
        if d == 15 || n == 15 || m == 15 {
            return None;
        }
        i.text.push(prefix);
        i.text.mnemonic(op, false, i.cond);
        regs(&mut i, &[d, n, m]);
    } else if w & 0x0ff0_0ff0 == 0x0680_0fb0 {
        if d == 15 || n == 15 || m == 15 {
            return None;
        }
        i.text.mnemonic("sel", false, i.cond);
        regs(&mut i, &[d, n, m]);
    } else if w & 0x0fff_0f70 == 0x06bf_0f30 || w & 0x0fff_0f70 == 0x06ff_0f30 {
        if d == 15 || m == 15 {
            return None;
        }
        let name = match (w & (1 << 22) != 0, w & 0x80 != 0) {
            (false, false) => "rev",
            (false, true) => "rev16",
            (true, false) => "rbit",
            (true, true) => "revsh",
        };
        i.text.mnemonic(name, false, i.cond);
        regs(&mut i, &[d, m]);
    } else if w & 0x0ff0_0030 == 0x0680_0010 {
        if d == 15 || n == 15 || m == 15 {
            return None;
        }
        let top = w & 0x40 != 0;
        i.text
            .mnemonic(if top { "pkhtb" } else { "pkhbt" }, false, i.cond);
        regs(&mut i, &[d, n, m]);
        i.text.shift(if top { 2 } else { 0 }, (w >> 7) & 31);
    } else if w & 0x0f80_03f0 == 0x0680_0070 {
        if d == 15 || m == 15 {
            return None;
        }
        let add = n != 15;
        let name = match ((w >> 20) & 7, add) {
            (0, false) => "sxtb16",
            (0, true) => "sxtab16",
            (2, false) => "sxtb",
            (2, true) => "sxtab",
            (3, false) => "sxth",
            (3, true) => "sxtah",
            (4, false) => "uxtb16",
            (4, true) => "uxtab16",
            (6, false) => "uxtb",
            (6, true) => "uxtab",
            (7, false) => "uxth",
            (7, true) => "uxtah",
            _ => return None,
        };
        i.text.mnemonic(name, false, i.cond);
        if add {
            regs(&mut i, &[d, n, m]);
        } else {
            regs(&mut i, &[d, m]);
        }
        // Unlike the barrel-shifter operand, rotate=0 means no rotation here.
        // Do not emit RRX for that field.
        if w & 0xc00 != 0 {
            i.text.shift(3, ((w >> 10) & 3) * 8);
        }
    } else if w & 0x0ff0_0ff0 == 0x06a0_0f30 || w & 0x0ff0_0ff0 == 0x06e0_0f30 {
        if d == 15 || m == 15 {
            return None;
        }
        let unsigned = w & (1 << 22) != 0;
        i.text
            .mnemonic(if unsigned { "usat16" } else { "ssat16" }, false, i.cond);
        regs(&mut i, &[d]);
        i.text.sep();
        i.text.imm(n + u32::from(!unsigned), false);
        i.text.sep();
        i.text.reg(m);
    } else if w & 0x0fe0_0030 == 0x06a0_0010 || w & 0x0fe0_0030 == 0x06e0_0010 {
        if d == 15 || m == 15 {
            return None;
        }
        let unsigned = w & (1 << 22) != 0;
        i.text
            .mnemonic(if unsigned { "usat" } else { "ssat" }, false, i.cond);
        regs(&mut i, &[d]);
        i.text.sep();
        i.text.imm(((w >> 16) & 31) + u32::from(!unsigned), false);
        i.text.sep();
        i.text.reg(m);
        i.text
            .shift(if w & 0x40 != 0 { 2 } else { 0 }, (w >> 7) & 31);
    } else if w & 0x0fe0_0070 == 0x07a0_0050 || w & 0x0fe0_0070 == 0x07e0_0050 {
        let lsb = (w >> 7) & 31;
        let width = ((w >> 16) & 31) + 1;
        if d == 15 || m == 15 || lsb + width > 32 {
            return None;
        }
        i.text.mnemonic(
            if w & (1 << 22) != 0 { "ubfx" } else { "sbfx" },
            false,
            i.cond,
        );
        regs(&mut i, &[d, m]);
        i.text.sep();
        i.text.imm(lsb, false);
        i.text.sep();
        i.text.imm(width, false);
    } else if w & 0x0fe0_0070 == 0x07c0_0010 {
        let lsb = (w >> 7) & 31;
        let msb = (w >> 16) & 31;
        if d == 15 || msb < lsb {
            return None;
        }
        i.text
            .mnemonic(if m == 15 { "bfc" } else { "bfi" }, false, i.cond);
        if m == 15 {
            regs(&mut i, &[d]);
        } else {
            regs(&mut i, &[d, m]);
        }
        i.text.sep();
        i.text.imm(lsb, false);
        i.text.sep();
        i.text.imm(msb - lsb + 1, false);
    } else if w & 0x0ff0_00f0 == 0x0780_0010 {
        let s = (w >> 8) & 15;
        if n == 15 || m == 15 || s == 15 {
            return None;
        }
        i.text
            .mnemonic(if d == 15 { "usad8" } else { "usada8" }, false, i.cond);
        if d == 15 {
            regs(&mut i, &[n, m, s]);
        } else {
            regs(&mut i, &[n, m, s, d]);
        }
    } else if w & 0x0fd0_f0f0 == 0x0710_f010 {
        let s = (w >> 8) & 15;
        if n == 15 || m == 15 || s == 15 {
            return None;
        }
        i.text.mnemonic(
            if w & (1 << 21) != 0 { "udiv" } else { "sdiv" },
            false,
            i.cond,
        );
        regs(&mut i, &[n, m, s]);
        i.extension = Some(Extension::IntegerDivide);
    } else {
        return signed_multiply(w);
    }
    Some(i)
}

fn regs(i: &mut Insn, regs: &[u32]) {
    i.text.push(" ");
    for (index, &reg) in regs.iter().enumerate() {
        if index != 0 {
            i.text.sep();
        }
        i.text.reg(reg);
    }
}

fn signed_multiply(w: u32) -> Option<Insn> {
    let op = (w >> 20) & 7;
    let hi = (w >> 16) & 15;
    let a = (w >> 12) & 15;
    let s = (w >> 8) & 15;
    let m = w & 15;
    let sub = w & 0x40 != 0;
    let exchange = w & 0x20 != 0;
    if w & 0x0f80_0010 != 0x0700_0010 || hi == 15 || s == 15 || m == 15 {
        return None;
    }
    if op != 5 && w & 0x80 != 0 {
        return None;
    }
    let mut i = Insn::valid(w);
    let long = op == 4;
    let acc = a != 15;
    let name = match op {
        0 => match (sub, acc) {
            (false, false) => "smuad",
            (false, true) => "smlad",
            (true, false) => "smusd",
            (true, true) => "smlsd",
        },
        4 if acc && hi != a => {
            if sub {
                "smlsld"
            } else {
                "smlald"
            }
        }
        5 if !sub => {
            if acc {
                "smmla"
            } else {
                "smmul"
            }
        }
        5 if sub && acc && w & 0xc0 == 0xc0 => "smmls",
        _ => return None,
    };
    // In the most-significant-word family op2=11 selects subtraction;
    // op2=01 is reserved, unlike the dual halfword family's subtract bit.
    if op == 5 && w & 0xc0 != 0 && w & 0xc0 != 0xc0 {
        return None;
    }
    i.text.push(name);
    if exchange {
        i.text.push(if op == 5 { "r" } else { "x" });
    }
    i.text.mnemonic("", false, i.cond);
    if long {
        regs(&mut i, &[a, hi, m, s]);
    } else if acc {
        regs(&mut i, &[hi, m, s, a]);
    } else {
        regs(&mut i, &[hi, m, s]);
    }
    Some(i)
}
