mod t16;
mod t32;
mod t32_dp;
mod t32_ldst;
mod t32_misc;

use crate::{Insn, it::State};
use core::fmt::Write;

pub(super) fn decode(bytes: &[u8], addr: u32, it: &mut State) -> Insn {
    let Some(first) = bytes.get(..2) else {
        return Insn::empty();
    };
    let half = u16::from_le_bytes([first[0], first[1]]);
    // A6.1: these prefixes always consume two halfwords, even before their
    // encoding is implemented. Never let the second halfword become a T16.
    let wide = half >> 11 >= 0b11101;
    if wide && bytes.len() < 4 {
        return Insn::empty();
    }
    let mut i = if wide {
        let second = u16::from_le_bytes([bytes[2], bytes[3]]);
        t32::decode((u32::from(half) << 16) | u32::from(second), addr, *it).unwrap_or_else(|| {
            let mut i = Insn::word((u32::from(half) << 16) | u32::from(second));
            i.cond = it.cond();
            i
        })
    } else {
        t16::decode(half, addr, *it).unwrap_or_else(|| {
            let mut i = Insn::empty();
            i.len = 2;
            i.cond = it.cond();
            let _ = write!(i.text, ".short 0x{half:04x}");
            i
        })
    };
    if it.active() {
        it.advance();
    } else if !i.undefined && !wide
        && let Some(next) = State::from_half(half) {
        *it = next;
        // IT itself is unconditional; the operand names the next slot.
        i.cond = 14;
    }
    i
}
