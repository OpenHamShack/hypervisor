// DDI 0406C.d A6.3.4, .15-.16, A8 and B9. Branch displacement fields
// are reconstructed before sign extension; J bits are not raw high bits.
use super::t32::{bad, head, regs};
use crate::{Extension, Flow, Insn, it::State};
use core::fmt::Write;

fn sign(v: u32, bits: u32) -> u32 {
    ((v << (32 - bits)) as i32 >> (32 - bits)) as u32
}

pub(super) fn control(w: u32, addr: u32, mut i: Insn, it: State) -> Option<Insn> {
    let form = w & 0xd000;
    let s = (w >> 26) & 1;
    let j1 = (w >> 13) & 1;
    let j2 = (w >> 11) & 1;
    if form != 0x8000 || (w >> 22) & 15 < 14 {
        if form == 0x8000 {
            if it.active() {
                return None;
            }
            let cond = ((w >> 22) & 15) as u8;
            if cond >= 14 {
                return None;
            }
            i.cond = cond;
        }
        let cond = form == 0x8000;
        let exchange = form == 0xc000;
        if exchange && w & 1 != 0 {
            return None;
        }
        let displacement = if cond {
            sign(
                (s << 20) | (j2 << 19) | (j1 << 18) | (((w >> 16) & 63) << 12) | ((w & 0x7ff) << 1),
                21,
            )
        } else {
            sign(
                (s << 24)
                    | ((!(j1 ^ s) & 1) << 23)
                    | ((!(j2 ^ s) & 1) << 22)
                    | (((w >> 16) & 0x3ff) << 12)
                    | ((w & 0x7ff) << 1),
                25,
            )
        };
        let pc = addr.wrapping_add(4);
        let target = (if exchange { pc & !3 } else { pc }).wrapping_add(displacement);
        head(
            &mut i,
            if exchange {
                "blx"
            } else if form == 0xd000 {
                "bl"
            } else {
                "b"
            },
            false,
        );
        let _ = write!(i.text, " 0x{:04x}_{:04x}", target >> 16, target & 0xffff);
        i.target = Some(target);
        i.flow = if form & 0x4000 != 0 {
            Flow::Call
        } else {
            Flow::Branch
        };
        return Some(i);
    }
    if w & 0xffff_ff00 == 0xf3af_8000 {
        let hint = w & 255;
        let name = match hint {
            0 => "nop",
            1 => "yield",
            2 => "wfe",
            3 => "wfi",
            4 => "sev",
            0xf0..=0xff => "dbg",
            _ => return None,
        };
        head(&mut i, name, false);
        if hint >= 0xf0 {
            i.text.push(" ");
            i.text.imm(hint & 15, false);
        }
    } else if w & 0xffff_f800 == 0xf3af_8000 {
        if it.active() {
            return None;
        }
        let imod = (w >> 9) & 3;
        let change = w & 0x100 != 0;
        let flags = (w >> 5) & 7;
        let mode = w & 31;
        if imod == 1
            || (imod == 0 && (!change || flags != 0))
            || (imod >= 2 && flags == 0)
            || (!change && mode != 0)
            || (change
                && !matches!(
                    mode,
                    0x10 | 0x11 | 0x12 | 0x13 | 0x16 | 0x17 | 0x1a | 0x1b | 0x1f
                ))
        {
            return None;
        }
        head(
            &mut i,
            match imod {
                2 => "cpsie",
                3 => "cpsid",
                _ => "cps",
            },
            false,
        );
        i.text.push(" ");
        if imod >= 2 {
            for (bit, name) in [(4, "a"), (2, "i"), (1, "f")] {
                if flags & bit != 0 {
                    i.text.push(name);
                }
            }
            if change {
                i.text.sep();
            }
        }
        if change {
            i.text.imm(mode, false);
        }
    } else if w == 0xf3bf_8f2f {
        head(&mut i, "clrex", false);
    } else if w & 0xffff_ff00 == 0xf3bf_8f00 {
        let op = (w >> 4) & 15;
        let option = w & 15;
        head(
            &mut i,
            match op {
                4 => "dsb",
                5 => "dmb",
                6 => "isb",
                _ => return None,
            },
            false,
        );
        i.text.push(" ");
        let name = if op == 6 {
            if option == 15 { Some("sy") } else { None }
        } else {
            match option {
                15 => Some("sy"),
                14 => Some("st"),
                11 => Some("ish"),
                10 => Some("ishst"),
                7 => Some("nsh"),
                6 => Some("nshst"),
                3 => Some("osh"),
                2 => Some("oshst"),
                _ => None,
            }
        };
        if let Some(name) = name {
            i.text.push(name);
        } else {
            i.text.imm(option, false);
        }
    } else if w & 0xffe0_f0ef == 0xf3e0_8020 || w & 0xffe0_f0ef == 0xf380_8020 {
        let read = w & 0x00400000 != 0;
        let r = if read { (w >> 8) & 15 } else { (w >> 16) & 15 };
        let sysm = (w & 16) | if read { (w >> 16) & 15 } else { (w >> 8) & 15 };
        if bad(r) {
            return None;
        }
        let name = crate::arm::sys::banked(w & 0x100000 != 0, sysm)?;
        head(&mut i, if read { "mrs" } else { "msr" }, false);
        if read {
            regs(&mut i, &[r]);
            i.text.sep();
        } else {
            i.text.push(" ");
        }
        i.text.push(name);
        if !read {
            i.text.sep();
            i.text.reg(r);
        }
        i.extension = Some(Extension::Virtualization);
    } else if w & 0xffef_f0ff == 0xf3ef_8000 {
        let d = (w >> 8) & 15;
        if bad(d) {
            return None;
        }
        head(&mut i, "mrs", false);
        regs(&mut i, &[d]);
        i.text.sep();
        i.text.push(if w & 0x100000 == 0 { "cpsr" } else { "spsr" });
    } else if w & 0xffe0_f0ff == 0xf380_8000 {
        let n = (w >> 16) & 15;
        let mask = (w >> 8) & 15;
        if bad(n) || mask == 0 {
            return None;
        }
        head(&mut i, "msr", false);
        i.text.push(if w & 0x100000 == 0 {
            " cpsr_"
        } else {
            " spsr_"
        });
        for (bit, name) in [(8, "f"), (4, "s"), (2, "x"), (1, "c")] {
            if mask & bit != 0 {
                i.text.push(name);
            }
        }
        i.text.sep();
        i.text.reg(n);
    } else if w & 0xffff_ff00 == 0xf3de_8f00 {
        if w & 255 == 0 {
            head(&mut i, "eret", false);
            i.extension = Some(Extension::Virtualization);
        } else {
            head(&mut i, "sub", true);
            regs(&mut i, &[15, 14]);
            i.text.sep();
            i.text.imm(w & 255, false);
        }
        i.flow = Flow::Exception;
    } else if w & 0xfff0_ffff == 0xf3c0_8f00 {
        let n = (w >> 16) & 15;
        if n == 15 {
            return None;
        }
        head(&mut i, "bxj", false);
        regs(&mut i, &[n]);
        i.flow = Flow::Indirect;
    } else if w & 0xfff0_f000 == 0xf7e0_8000 || w & 0xfff0_f000 == 0xf7f0_a000 {
        let hvc = w & 0x100000 == 0;
        if hvc && it.active() {
            return None;
        }
        head(&mut i, if hvc { "hvc" } else { "udf" }, false);
        i.text.push(" ");
        i.text.imm(((w >> 4) & 0xf000) | (w & 0xfff), false);
        i.flow = Flow::Exception;
        if hvc {
            i.extension = Some(Extension::Virtualization);
        }
    } else if w & 0xfff0_ffff == 0xf7f0_8000 {
        if it.active() {
            return None;
        }
        head(&mut i, "smc", false);
        i.text.push(" ");
        i.text.imm((w >> 16) & 15, false);
        i.flow = Flow::Exception;
    } else {
        return None;
    }
    Some(i)
}

pub(super) fn multiply(w: u32, mut i: Insn) -> Option<Insn> {
    let op = (w >> 20) & 15;
    let sub = (w >> 4) & 15;
    let n = (w >> 16) & 15;
    let d = (w >> 8) & 15;
    let m = w & 15;
    let a = (w >> 12) & 15;
    if bad(n) || bad(d) || bad(m) {
        return None;
    }
    if op < 8 {
        let acc = a != 15;
        if a == 13 {
            return None;
        }
        let name = match op {
            0 if sub == 0 => {
                if acc {
                    "mla"
                } else {
                    "mul"
                }
            }
            0 if sub == 1 && acc => "mls",
            1 if sub < 4 => {
                if acc {
                    "smla"
                } else {
                    "smul"
                }
            }
            2 if sub < 2 => {
                if acc {
                    "smlad"
                } else {
                    "smuad"
                }
            }
            3 if sub < 2 => {
                if acc {
                    "smlaw"
                } else {
                    "smulw"
                }
            }
            4 if sub < 2 => {
                if acc {
                    "smlsd"
                } else {
                    "smusd"
                }
            }
            5 if sub < 2 => {
                if acc {
                    "smmla"
                } else {
                    "smmul"
                }
            }
            6 if sub < 2 && acc => "smmls",
            7 if sub == 0 => {
                if acc {
                    "usada8"
                } else {
                    "usad8"
                }
            }
            _ => return None,
        };
        // Suffixes precede conditions, unlike adding them after head().
        i.text.push(name);
        match op {
            1 => {
                i.text.push(if sub & 2 == 0 { "b" } else { "t" });
                i.text.push(if sub & 1 == 0 { "b" } else { "t" });
            }
            2 | 4 if sub == 1 => i.text.push("x"),
            3 => i.text.push(if sub == 0 { "b" } else { "t" }),
            5 | 6 if sub == 1 => i.text.push("r"),
            _ => {}
        }
        head(&mut i, "", false);
        if name == "mul" {
            i.text.push(".w");
        }
        if acc {
            regs(&mut i, &[d, n, m, a]);
        } else {
            regs(&mut i, &[d, n, m]);
        }
    } else if matches!(op, 9 | 11) {
        if sub != 15 || a != 15 {
            return None;
        }
        head(&mut i, if op == 9 { "sdiv" } else { "udiv" }, false);
        regs(&mut i, &[d, n, m]);
        i.extension = Some(Extension::IntegerDivide);
    } else {
        if bad(a) || a == d {
            return None;
        }
        let name = match (op, sub) {
            (8, 0) => "smull",
            (10, 0) => "umull",
            (12, 0) => "smlal",
            (14, 0) => "umlal",
            (14, 6) => "umaal",
            (12, 8..=11) => "smlal",
            (12, 12 | 13) => "smlald",
            (13, 12 | 13) => "smlsld",
            _ => return None,
        };
        i.text.push(name);
        if op == 12 && (8..=11).contains(&sub) {
            i.text.push(if sub & 2 == 0 { "b" } else { "t" });
            i.text.push(if sub & 1 == 0 { "b" } else { "t" });
        } else if sub == 13 {
            i.text.push("x");
        }
        head(&mut i, "", false);
        regs(&mut i, &[a, d, n, m]);
    }
    Some(i)
}
