//! Stepping over an AArch32 instruction we emulated, or that failed its
//! condition: the condition test and the Thumb IT-state advance.
//!
//! The CPU does neither for us. A trapped conditional MCR may arrive having
//! failed its condition (the Arm ARM lets an implementation trap it anyway),
//! in which case it must be skipped without effect; and after skipping any
//! instruction inside an IT block, the IT bits in SPSR_EL2 have to move on
//! or the next instructions run under the wrong condition.

/// AArch32 condition `cond` (0-15) against the N, Z, C, V flags of `spsr`.
pub fn passes(cond: u8, spsr: u64) -> bool {
    let n = spsr & (1 << 31) != 0;
    let z = spsr & (1 << 30) != 0;
    let c = spsr & (1 << 29) != 0;
    let v = spsr & (1 << 28) != 0;
    let r = match cond >> 1 {
        0 => z,
        1 => c,
        2 => n,
        3 => v,
        4 => c && !z,
        5 => n == v,
        6 => n == v && !z,
        _ => true,
    };
    if cond & 1 != 0 && cond != 0xf { !r } else { r }
}

/// SPSR's IT[7:0], split as IT[1:0] at bits 26:25 and IT[7:2] at 15:10.
pub fn itstate(spsr: u64) -> u8 {
    ((((spsr >> 10) & 0x3f) << 2) | ((spsr >> 25) & 3)) as u8
}

fn with_itstate(spsr: u64, it: u8) -> u64 {
    let it = it as u64;
    (spsr & !((0x3f << 10) | (3 << 25))) | ((it >> 2) << 10) | ((it & 3) << 25)
}

/// The condition the next instruction runs under, if it is inside an IT
/// block; None outside one.
pub fn it_condition(spsr: u64) -> Option<u8> {
    let it = itstate(spsr);
    if it & 0xf == 0 { None } else { Some(it >> 4) }
}

/// ITAdvance() from the Arm ARM: on to the next instruction of the block.
pub fn it_advance(spsr: u64) -> u64 {
    let it = itstate(spsr);
    if it & 0xf == 0 {
        return spsr;
    }
    let next = if it & 7 == 0 { 0 } else { (it & 0xe0) | ((it << 1) & 0x1f) };
    with_itstate(spsr, next)
}

/// Whether the trapped instruction should take effect: its own condition
/// when the syndrome carries one, else the IT block's, else always.
pub fn trapped_passes(cv: bool, cond: u8, spsr: u64) -> bool {
    if cv {
        passes(cond, spsr)
    } else if let Some(c) = it_condition(spsr) {
        passes(c, spsr)
    } else {
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    const N: u64 = 1 << 31;
    const Z: u64 = 1 << 30;
    const C: u64 = 1 << 29;
    const V: u64 = 1 << 28;

    #[test]
    fn conditions() {
        assert!(passes(0x0, Z) && !passes(0x0, 0)); // EQ
        assert!(passes(0x1, 0) && !passes(0x1, Z)); // NE
        assert!(passes(0x8, C) && !passes(0x8, C | Z)); // HI
        assert!(passes(0xa, N | V) && !passes(0xa, N)); // GE
        assert!(passes(0xc, 0) && !passes(0xc, Z)); // GT
        assert!(passes(0xd, Z) && passes(0xd, N)); // LE
        assert!(passes(0xe, 0) && passes(0xe, N | Z | C | V)); // AL
    }

    #[test]
    fn it_block_advances_and_ends() {
        // ITTE EQ: firstcond=0000, mask=0110 -> IT = 0000_0110? For ITTE EQ
        // the encoding is firstcond 0x0, mask 0b0110: IT[7:0] = 0x06.
        let mut s = with_itstate(0x1d3, 0x06);
        assert_eq!(it_condition(s), Some(0x0));
        s = it_advance(s); // second: T -> EQ
        assert_eq!(itstate(s), 0x0c);
        assert_eq!(it_condition(s), Some(0x0));
        s = it_advance(s); // third: E -> NE
        assert_eq!(itstate(s), 0x18);
        assert_eq!(it_condition(s), Some(0x1));
        s = it_advance(s); // block over
        assert_eq!(it_condition(s), None);
        assert_eq!(s & 0x1ff, 0x1d3, "mode and mask bits untouched");
    }

    #[test]
    fn syndrome_condition_wins_over_it() {
        let s = with_itstate(Z, 0x18); // IT says NE
        assert!(trapped_passes(true, 0x0, s)); // but the syndrome says EQ, and Z is set
        assert!(!trapped_passes(false, 0, s));
        assert!(trapped_passes(false, 0, 0));
    }
}
