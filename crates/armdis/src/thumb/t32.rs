// DDI 0406C.d A6.3: dispatch by allocation table before interpreting operands.
// This keeps unallocated and future SIMD encodings out of integer decoders.
use crate::{Flow, Insn, it::State};

pub(super) fn head(i: &mut Insn, name: &str, flags: bool) {
    i.text.mnemonic(name, flags, i.cond);
    // A stable, operand-independent rule: a mnemonic with any narrow encoding
    // gets .w, even when these particular operands already force a wide form.
    if matches!(
        name,
        "and"
            | "bic"
            | "orr"
            | "eor"
            | "add"
            | "adc"
            | "sbc"
            | "sub"
            | "rsb"
            | "mov"
            | "mvn"
            | "tst"
            | "cmp"
            | "cmn"
            | "lsl"
            | "lsr"
            | "asr"
            | "ror"
            | "mul"
            | "adr"
            | "b"
            | "ldr"
            | "str"
            | "ldrb"
            | "strb"
            | "ldrh"
            | "strh"
            | "ldrsb"
            | "ldrsh"
            | "push"
            | "pop"
            | "ldmia"
            | "stmia"
            | "sxth"
            | "sxtb"
            | "uxth"
            | "uxtb"
            | "rev"
            | "rev16"
            | "revsh"
            | "nop"
            | "yield"
            | "wfe"
            | "wfi"
            | "sev"
            | "udf"
            | "cpsie"
            | "cpsid"
    ) {
        i.text.push(".w");
    }
}

pub(super) fn regs(i: &mut Insn, regs: &[u32]) {
    i.text.push(" ");
    for (index, &r) in regs.iter().enumerate() {
        if index != 0 {
            i.text.sep();
        }
        i.text.reg(r);
    }
}

pub(super) fn bad(r: u32) -> bool {
    r == 13 || r == 15
}

pub(super) fn decode(w: u32, addr: u32, it: State) -> Option<Insn> {
    if let Some(i) = crate::simd::thumb(w, addr, it.cond()) {
        return Some(i);
    }
    let mut i = Insn::valid(w);
    i.cond = it.cond();
    let op1 = (w >> 27) & 3;
    let op2 = (w >> 20) & 127;
    let i = match op1 {
        1 if op2 & 0x40 != 0 => cop(w, addr, it),
        1 if op2 & 0x20 != 0 => super::t32_dp::shifted(w, i),
        1 if op2 & 4 != 0 => super::t32_ldst::dual(w, addr, i),
        1 => super::t32_ldst::multiple(w, i, it),
        2 if w & 0x8000 != 0 => super::t32_misc::control(w, addr, i, it),
        2 if op2 & 0x20 != 0 => super::t32_dp::plain(w, addr, i),
        2 => super::t32_dp::immediate(w, i),
        3 if op2 & 0x40 != 0 => cop(w, addr, it),
        3 if op2 & 0x70 == 0x30 => super::t32_misc::multiply(w, i),
        3 if op2 & 0x70 == 0x20 => super::t32_dp::register(w, i),
        3 if op2 & 0x60 == 0 => super::t32_ldst::single(w, addr, i),
        _ => None,
    }?;
    // UDF is deprecated in IT, but remains defined in any slot (A8.8.248).
    // Its exception metadata must not make it look like an ordinary PC write.
    if it.active() && !it.last() && i.flow != Flow::Next && w & 0xfff0_f000 != 0xf7f0_a000 {
        return None;
    }
    Some(i)
}

fn cop(w: u32, addr: u32, it: State) -> Option<Insn> {
    // The generic coprocessor fields match A32. Its adapter keeps Thumb
    // register restrictions, IT conditions and the aligned PC=addr+4 bias.
    // EF/FF are SIMD, not the EC-EE/FC-FE generic coprocessor allocations.
    if w & 0x0f00_0000 == 0x0f00_0000 {
        return None;
    }
    crate::arm::cop::thumb(w, addr, it.cond())
}
