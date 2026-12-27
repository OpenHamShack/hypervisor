// DDI 0406C.d A6.3.1-.3, .11-.14 and A8: aliases share the operand
// formatter, so flag/condition ordering stays identical across all forms.
use super::t32::{bad, head, regs};
use crate::Insn;

fn imm12(w: u32) -> u32 {
    ((w >> 15) & 0x800) | ((w >> 4) & 0x700) | (w & 255)
}
fn amount(w: u32) -> u32 {
    ((w >> 10) & 28) | ((w >> 6) & 3)
}

fn expand(v: u32) -> Option<u32> {
    let b = v & 255;
    Some(if v < 0x400 {
        match v >> 8 {
            0 => b,
            _ if b == 0 => return None,
            1 => b | b << 16,
            2 => b << 8 | b << 24,
            _ => b * 0x0101_0101,
        }
    } else {
        (128 | (v & 127)).rotate_right(v >> 7)
    })
}

pub(super) fn immediate(w: u32, i: Insn) -> Option<Insn> {
    data(w, i, Some(expand(imm12(w))?))
}
pub(super) fn shifted(w: u32, i: Insn) -> Option<Insn> {
    if w & 0x8000 != 0 {
        return None;
    }
    if (w >> 21) & 15 == 6 {
        // PKH is the only allocation in this table without an S variant.
        let n = (w >> 16) & 15;
        let d = (w >> 8) & 15;
        let m = w & 15;
        if w & 0x100010 != 0 || bad(n) || bad(d) || bad(m) {
            return None;
        }
        let mut i = i;
        let top = w & 0x20 != 0;
        head(&mut i, if top { "pkhtb" } else { "pkhbt" }, false);
        regs(&mut i, &[d, n, m]);
        i.text.shift(if top { 2 } else { 0 }, amount(w));
        return Some(i);
    }
    data(w, i, None)
}

fn data(w: u32, mut i: Insn, immediate: Option<u32>) -> Option<Insn> {
    let op = (w >> 21) & 15;
    let s = w & 0x100000 != 0;
    let n = (w >> 16) & 15;
    let d = (w >> 8) & 15;
    let m = w & 15;
    let test = d == 15 && s && matches!(op, 0 | 4 | 8 | 13);
    let unary = n == 15 && matches!(op, 2 | 3);
    let name = if test {
        match op {
            0 => "tst",
            4 => "teq",
            8 => "cmn",
            _ => "cmp",
        }
    } else if unary {
        if op == 2 { "mov" } else { "mvn" }
    } else {
        match op {
            0 => "and",
            1 => "bic",
            2 => "orr",
            3 => "orn",
            4 => "eor",
            8 => "add",
            10 => "adc",
            11 => "sbc",
            13 => "sub",
            14 => "rsb",
            _ => return None,
        }
    };
    let arith = matches!(op, 8 | 13);
    if (!test && (d == 15 || (d == 13 && (!arith || n != 13))))
        || (!unary && (n == 15 || (n == 13 && !arith)))
        || (immediate.is_none() && bad(m))
    {
        return None;
    }
    // SP arithmetic is a separate A8 form. Its SP destination only permits
    // an unshifted or small LSL operand; normal ADD/SUB cannot create SP.
    if d == 13 && immediate.is_none() && ((w >> 4) & 3 != 0 || amount(w) > 3) {
        return None;
    }
    if unary && op == 2 && immediate.is_none() {
        let kind = (w >> 4) & 3;
        let a = amount(w);
        let alias = match (kind, a) {
            (0, 0) => "mov",
            (0, _) => "lsl",
            (1, _) => "lsr",
            (2, _) => "asr",
            (3, 0) => "rrx",
            _ => "ror",
        };
        head(&mut i, alias, s);
        regs(&mut i, &[d, m]);
        if alias != "mov" && alias != "rrx" {
            i.text.sep();
            i.text.imm(if a == 0 { 32 } else { a }, false);
        }
    } else {
        head(&mut i, name, s && !test);
        if test {
            regs(&mut i, &[n]);
        } else if unary {
            regs(&mut i, &[d]);
        } else {
            regs(&mut i, &[d, n]);
        }
        i.text.sep();
        if let Some(value) = immediate {
            i.text.imm(value, false);
        } else {
            i.text.reg(m);
            i.text.shift((w >> 4) & 3, amount(w));
        }
    }
    Some(i)
}

pub(super) fn plain(w: u32, addr: u32, mut i: Insn) -> Option<Insn> {
    let op = (w >> 20) & 31;
    let n = (w >> 16) & 15;
    let d = (w >> 8) & 15;
    if d == 15 {
        return None;
    }
    match op {
        0 | 10 => {
            if d == 13 && n != 13 {
                return None;
            }
            if n == 15 {
                head(&mut i, "adr", false);
                regs(&mut i, &[d]);
                i.text.sep();
                i.text.imm(imm12(w), op == 10);
                let base = addr.wrapping_add(4) & !3;
                let target = if op == 10 {
                    base.wrapping_sub(imm12(w))
                } else {
                    base.wrapping_add(imm12(w))
                };
                i.target = Some(target);
                i.text.literal(target);
            } else {
                head(&mut i, if op == 0 { "addw" } else { "subw" }, false);
                regs(&mut i, &[d, n]);
                i.text.sep();
                i.text.imm(imm12(w), false);
            }
        }
        4 | 12 => {
            if bad(d) {
                return None;
            }
            head(&mut i, if op == 4 { "movw" } else { "movt" }, false);
            regs(&mut i, &[d]);
            i.text.sep();
            i.text.imm(imm12(w) | (n << 12), false);
        }
        16 | 18 | 24 | 26 => {
            if bad(d) || bad(n) || w & 0x20 != 0 {
                return None;
            }
            let unsigned = op & 8 != 0;
            let a = amount(w);
            let sh = op & 2 != 0;
            let half = sh && a == 0;
            if half && w & 0x10 != 0 {
                return None;
            }
            head(
                &mut i,
                match (unsigned, half) {
                    (false, false) => "ssat",
                    (false, true) => "ssat16",
                    (true, false) => "usat",
                    _ => "usat16",
                },
                false,
            );
            regs(&mut i, &[d]);
            i.text.sep();
            i.text.imm((w & 31) + u32::from(!unsigned), false);
            i.text.sep();
            i.text.reg(n);
            if !half {
                i.text.shift(if sh { 2 } else { 0 }, a);
            }
        }
        20 | 28 | 22 => {
            if bad(d) || w & 0x20 != 0 {
                return None;
            }
            let lsb = amount(w);
            let field = w & 31;
            if op == 22 {
                if n == 13 || field < lsb {
                    return None;
                }
                head(&mut i, if n == 15 { "bfc" } else { "bfi" }, false);
                if n == 15 {
                    regs(&mut i, &[d]);
                } else {
                    regs(&mut i, &[d, n]);
                }
            } else {
                if bad(n) || lsb + field + 1 > 32 {
                    return None;
                }
                head(&mut i, if op == 20 { "sbfx" } else { "ubfx" }, false);
                regs(&mut i, &[d, n]);
            }
            i.text.sep();
            i.text.imm(lsb, false);
            i.text.sep();
            i.text
                .imm(if op == 22 { field - lsb + 1 } else { field + 1 }, false);
        }
        _ => return None,
    }
    Some(i)
}

pub(super) fn register(w: u32, mut i: Insn) -> Option<Insn> {
    if w & 0xf000 != 0xf000 {
        return None;
    }
    let op = (w >> 20) & 15;
    let sub = (w >> 4) & 15;
    let n = (w >> 16) & 15;
    let d = (w >> 8) & 15;
    let m = w & 15;
    if bad(d) || bad(m) {
        return None;
    }
    if op < 8 && sub == 0 {
        if bad(n) {
            return None;
        }
        head(
            &mut i,
            ["lsl", "lsr", "asr", "ror"][(op >> 1) as usize],
            op & 1 != 0,
        );
        regs(&mut i, &[d, n, m]);
    } else if op < 6 && sub & 12 == 8 {
        if n == 13 {
            return None;
        }
        let add = n != 15;
        let name = match (op, add) {
            (0, false) => "sxth",
            (0, true) => "sxtah",
            (1, false) => "uxth",
            (1, true) => "uxtah",
            (2, false) => "sxtb16",
            (2, true) => "sxtab16",
            (3, false) => "uxtb16",
            (3, true) => "uxtab16",
            (4, false) => "sxtb",
            (4, true) => "sxtab",
            (5, false) => "uxtb",
            _ => "uxtab",
        };
        head(&mut i, name, false);
        if add {
            regs(&mut i, &[d, n, m]);
        } else {
            regs(&mut i, &[d, m]);
        }
        if sub & 3 != 0 {
            i.text.shift(3, (sub & 3) * 8);
        }
    } else if op >= 8 && sub & 8 == 0 {
        if bad(n) {
            return None;
        }
        let prefix = match sub {
            0 => "s",
            1 => "q",
            2 => "sh",
            4 => "u",
            5 => "uq",
            6 => "uh",
            _ => return None,
        };
        let suffix = match op {
            8 => "add8",
            9 => "add16",
            10 => "asx",
            12 => "sub8",
            13 => "sub16",
            14 => "sax",
            _ => return None,
        };
        i.text.push(prefix);
        head(&mut i, suffix, false);
        regs(&mut i, &[d, n, m]);
    } else {
        if bad(n) {
            return None;
        }
        match (op, sub) {
            (8, 8..=11) => {
                head(
                    &mut i,
                    ["qadd", "qdadd", "qsub", "qdsub"][(sub - 8) as usize],
                    false,
                );
                regs(&mut i, &[d, m, n]);
            }
            (9, 8..=11) if n == m => {
                head(
                    &mut i,
                    ["rev", "rev16", "rbit", "revsh"][(sub - 8) as usize],
                    false,
                );
                regs(&mut i, &[d, m]);
            }
            (10, 8) => {
                head(&mut i, "sel", false);
                regs(&mut i, &[d, n, m]);
            }
            (11, 8) if n == m => {
                head(&mut i, "clz", false);
                regs(&mut i, &[d, m]);
            }
            _ => return None,
        }
    }
    Some(i)
}
