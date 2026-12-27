use crate::{Flow, Insn};
use core::fmt::Write;

pub(super) fn decode(w: u32, addr: u32) -> Option<Insn> {
    let mut i = Insn::valid(w);
    if w & 0x0e00_0000 == 0x0a00_0000 {
        let exchange = i.cond == 15;
        let link = exchange || w & (1 << 24) != 0;
        let mut offset = (((w << 8) as i32) >> 6) as u32;
        if exchange {
            offset |= (w >> 23) & 2;
        }
        let target = addr.wrapping_add(8).wrapping_add(offset);
        i.text.mnemonic(
            if exchange {
                "blx"
            } else if link {
                "bl"
            } else {
                "b"
            },
            false,
            i.cond,
        );
        let _ = write!(i.text, " 0x{:04x}_{:04x}", target >> 16, target & 0xffff);
        i.target = Some(target);
        i.flow = if link { Flow::Call } else { Flow::Branch };
    } else {
        if i.cond == 15 || w & 0x0fff_ffc0 != 0x012f_ff00 || w & 15 == 15 {
            return None;
        }
        let op = (w >> 4) & 3;
        i.text.mnemonic(
            match op {
                1 => "bx",
                2 => "bxj",
                3 => "blx",
                _ => return None,
            },
            false,
            i.cond,
        );
        i.text.push(" ");
        i.text.reg(w & 15);
        i.flow = if op == 3 {
            Flow::Call
        } else if op == 1 && w & 15 == 14 {
            Flow::Return
        } else {
            Flow::Indirect
        };
    }
    Some(i)
}
