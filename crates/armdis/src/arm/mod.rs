mod branch;
pub(crate) mod cop;
mod dp;
mod ldst;
mod media;
pub(crate) mod sys;

use crate::Insn;

pub(super) fn decode(word: u32, addr: u32) -> Option<Insn> {
    if let Some(i) = crate::simd::arm(word, addr) {
        return Some(i);
    }
    if let Some(i) = branch::decode(word, addr).or_else(|| sys::decode(word)) {
        return Some(i);
    }
    // A5.1: unconditional encodings have their own allocation table. Never
    // let an unallocated unconditional word fall through to conditional DP.
    if word >> 28 == 15 {
        return cop::decode(word, addr);
    }
    match (word >> 25) & 7 {
        0 | 1 => {
            if word & 0x0e00_0090 == 0x0000_0090 {
                if word & 0x60 != 0 {
                    ldst::extra(word, addr)
                } else if word & (1 << 24) != 0 {
                    ldst::sync(word)
                } else {
                    dp::multiply(word)
                }
            } else {
                dp::decode(word)
            }
        }
        2 => ldst::single(word, addr),
        3 if word & 0x10 == 0 => ldst::single(word, addr),
        3 => media::decode(word),
        4 => ldst::multiple(word),
        6 | 7 => cop::decode(word, addr),
        _ => None,
    }
}
