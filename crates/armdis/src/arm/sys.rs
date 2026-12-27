use crate::{Extension, Flow, Insn};

pub(crate) fn banked(r: bool, sysm: u32) -> Option<&'static str> {
    if r {
        Some(match sysm {
            14 => "spsr_fiq",
            16 => "spsr_irq",
            18 => "spsr_svc",
            20 => "spsr_abt",
            22 => "spsr_und",
            28 => "spsr_mon",
            30 => "spsr_hyp",
            _ => return None,
        })
    } else {
        Some(match sysm {
            0 => "r8_usr",
            1 => "r9_usr",
            2 => "r10_usr",
            3 => "r11_usr",
            4 => "r12_usr",
            5 => "sp_usr",
            6 => "lr_usr",
            8 => "r8_fiq",
            9 => "r9_fiq",
            10 => "r10_fiq",
            11 => "r11_fiq",
            12 => "r12_fiq",
            13 => "sp_fiq",
            14 => "lr_fiq",
            16 => "lr_irq",
            17 => "sp_irq",
            18 => "lr_svc",
            19 => "sp_svc",
            20 => "lr_abt",
            21 => "sp_abt",
            22 => "lr_und",
            23 => "sp_und",
            28 => "lr_mon",
            29 => "sp_mon",
            30 => "elr_hyp",
            31 => "sp_hyp",
            _ => return None,
        })
    }
}

pub(super) fn decode(w: u32) -> Option<Insn> {
    if w >> 28 == 15 {
        return unconditional(w);
    }
    let mut i = Insn::valid(w);
    let d = (w >> 12) & 15;
    let m = w & 15;
    let r = w & (1 << 22) != 0;
    if w & 0x0f00_0000 == 0x0f00_0000 {
        i.text.mnemonic("svc", false, i.cond);
        i.text.push(" ");
        i.text.imm(w & 0x00ff_ffff, false);
        i.flow = Flow::Exception;
    } else if w & 0x0ff0_00f0 == 0x0120_0070
        || w & 0x0ff0_00f0 == 0x07f0_00f0
        || w & 0x0ff0_00f0 == 0x0140_0070
    {
        let op = w & 0x0ff0_00f0;
        // UDF's condition bits are fixed AL (A8.8.248), as are BKPT/HVC.
        // Other permanently undefined words retain the raw fallback spelling.
        if i.cond != 14 {
            return None;
        }
        i.text.mnemonic(
            match op {
                0x0120_0070 => "bkpt",
                0x0140_0070 => "hvc",
                _ => "udf",
            },
            false,
            i.cond,
        );
        i.text.push(" ");
        i.text.imm(((w >> 4) & 0xfff0) | m, false);
        i.flow = Flow::Exception;
        if op == 0x0140_0070 {
            i.extension = Some(Extension::Virtualization);
        }
    } else if w & 0x0fff_fff0 == 0x0160_0070 {
        i.text.mnemonic("smc", false, i.cond);
        i.text.push(" ");
        i.text.imm(m, false);
        i.flow = Flow::Exception;
    } else if w & 0x0fff_ffff == 0x0160_006e {
        i.text.mnemonic("eret", false, i.cond);
        i.flow = Flow::Exception;
        i.extension = Some(Extension::Virtualization);
    } else if w & 0x0fb0_0eff == 0x0100_0200 || w & 0x0fb0_fef0 == 0x0120_f200 {
        let read = w & (1 << 21) == 0;
        let name = banked(r, ((w >> 4) & 16) | ((w >> 16) & 15))?;
        if (read && d == 15) || (!read && m == 15) {
            return None;
        }
        i.text
            .mnemonic(if read { "mrs" } else { "msr" }, false, i.cond);
        i.text.push(" ");
        if read {
            i.text.reg(d);
            i.text.sep();
        }
        i.text.push(name);
        if !read {
            i.text.sep();
            i.text.reg(m);
        }
        i.extension = Some(Extension::Virtualization);
    } else if w & 0x0fbf_0fff == 0x010f_0000 {
        if d == 15 {
            return None;
        }
        i.text.mnemonic("mrs", false, i.cond);
        i.text.push(" ");
        i.text.reg(d);
        i.text.sep();
        i.text.push(if r { "spsr" } else { "cpsr" });
    } else if w & 0x0fb0_fff0 == 0x0120_f000 || w & 0x0fb0_f000 == 0x0320_f000 {
        let immediate = w & (1 << 25) != 0;
        let mask = (w >> 16) & 15;
        if mask == 0 {
            if !immediate || r || w & 0xf00 != 0 {
                return None;
            }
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
            i.text.mnemonic(name, false, i.cond);
            if hint >= 0xf0 {
                i.text.push(" ");
                i.text.imm(hint & 15, false);
            }
        } else {
            if !immediate && m == 15 {
                return None;
            }
            i.text.mnemonic("msr", false, i.cond);
            i.text.push(if r { " spsr_" } else { " cpsr_" });
            for (bit, name) in [(8, "f"), (4, "s"), (2, "x"), (1, "c")] {
                if mask & bit != 0 {
                    i.text.push(name);
                }
            }
            i.text.sep();
            if immediate {
                i.text
                    .imm((w & 255).rotate_right(((w >> 8) & 15) * 2), false);
            } else {
                i.text.reg(m);
            }
        }
    } else {
        return None;
    }
    Some(i)
}

fn unconditional(w: u32) -> Option<Insn> {
    let mut i = Insn::valid(w);
    if w & 0xffff_fff0 == 0xf57f_f040
        || w & 0xffff_fff0 == 0xf57f_f050
        || w & 0xffff_fff0 == 0xf57f_f060
    {
        let op = (w >> 4) & 15;
        i.text.push(match op {
            4 => "dsb ",
            5 => "dmb ",
            _ => "isb ",
        });
        let option = w & 15;
        // Reserved barrier options execute as SY, but retain their numeric
        // field so a debugger does not conceal noncanonical input bytes.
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
    } else if w == 0xf57f_f01f {
        i.text.push("clrex");
    } else if w & 0xffff_fdff == 0xf101_0000 {
        i.text.push(if w & 0x200 == 0 {
            "setend le"
        } else {
            "setend be"
        });
    } else if w & 0xfff1_fe20 == 0xf100_0000 {
        let imod = (w >> 18) & 3;
        let mode = w & 31;
        let change = w & (1 << 17) != 0;
        let flags = (w >> 6) & 7;
        if imod == 1
            || (imod == 0 && (!change || flags != 0))
            || (imod >= 2 && flags == 0)
            || (!change && mode != 0)
            || (change && !valid_mode(mode))
        {
            return None;
        }
        i.text.push(match imod {
            2 => "cpsie ",
            3 => "cpsid ",
            _ => "cps ",
        });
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
    } else if w & 0xfe5f_ffe0 == 0xf84d_0500 {
        if !valid_mode(w & 31) {
            return None;
        }
        i.text.push("srs");
        mode_suffix(&mut i, w);
        i.text.push(" sp");
        if w & (1 << 21) != 0 {
            i.text.push("!");
        }
        i.text.sep();
        i.text.imm(w & 31, false);
    } else if w & 0xfe50_ffff == 0xf810_0a00 {
        let n = (w >> 16) & 15;
        if n == 15 {
            return None;
        }
        i.text.push("rfe");
        mode_suffix(&mut i, w);
        i.text.push(" ");
        i.text.reg(n);
        if w & (1 << 21) != 0 {
            i.text.push("!");
        }
        i.flow = Flow::Exception;
    } else if w & 0xfc30_f000 == 0xf410_f000 {
        let data = w & (1 << 24) != 0;
        let read = w & (1 << 22) != 0;
        let n = (w >> 16) & 15;
        let register = w & (1 << 25) != 0;
        if (!data && !read)
            || (data && !read && n == 15)
            || (register && (w & 0x10 != 0 || w & 15 == 15))
        {
            return None;
        }
        i.text.push(if !data {
            "pli ["
        } else if read {
            "pld ["
        } else {
            "pldw ["
        });
        i.text.reg(n);
        let add = w & (1 << 23) != 0;
        if register {
            i.text.sep();
            if !add {
                i.text.push("-");
            }
            i.text.reg(w & 15);
            i.text.shift((w >> 5) & 3, (w >> 7) & 31);
        } else if w & 0xfff != 0 {
            i.text.sep();
            i.text.imm(w & 0xfff, !add);
        }
        i.text.push("]");
    } else {
        return None;
    }
    Some(i)
}

fn valid_mode(mode: u32) -> bool {
    matches!(
        mode,
        0x10 | 0x11 | 0x12 | 0x13 | 0x16 | 0x17 | 0x1a | 0x1b | 0x1f
    )
}

fn mode_suffix(i: &mut Insn, w: u32) {
    i.text.push(match (w >> 23) & 3 {
        0 => "da",
        1 => "ia",
        2 => "db",
        _ => "ib",
    });
}
