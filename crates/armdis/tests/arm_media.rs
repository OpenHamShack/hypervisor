mod common;
use armdis::Flow::*;
use common::check;

#[test]
fn all_parallel_lanes() {
    check(&[
        (0xe6110f12, 0x00000000, "sadd16 r0, r1, r2", Next, None), // parallel op1=001 op2=000 Rd=0 Rn=1 Rm=2
        (0xe6110f32, 0x00000000, "sasx r0, r1, r2", Next, None), // parallel op1=001 op2=001 Rd=0 Rn=1 Rm=2
        (0xe6110f52, 0x00000000, "ssax r0, r1, r2", Next, None), // parallel op1=001 op2=010 Rd=0 Rn=1 Rm=2
        (0xe6110f72, 0x00000000, "ssub16 r0, r1, r2", Next, None), // parallel op1=001 op2=011 Rd=0 Rn=1 Rm=2
        (0xe6110f92, 0x00000000, "sadd8 r0, r1, r2", Next, None), // parallel op1=001 op2=100 Rd=0 Rn=1 Rm=2
        (0xe6110ff2, 0x00000000, "ssub8 r0, r1, r2", Next, None), // parallel op1=001 op2=111 Rd=0 Rn=1 Rm=2
        (0xe6210f12, 0x00000000, "qadd16 r0, r1, r2", Next, None), // parallel op1=010 op2=000 Rd=0 Rn=1 Rm=2
        (0xe6210f32, 0x00000000, "qasx r0, r1, r2", Next, None), // parallel op1=010 op2=001 Rd=0 Rn=1 Rm=2
        (0xe6210f52, 0x00000000, "qsax r0, r1, r2", Next, None), // parallel op1=010 op2=010 Rd=0 Rn=1 Rm=2
        (0xe6210f72, 0x00000000, "qsub16 r0, r1, r2", Next, None), // parallel op1=010 op2=011 Rd=0 Rn=1 Rm=2
        (0xe6210f92, 0x00000000, "qadd8 r0, r1, r2", Next, None), // parallel op1=010 op2=100 Rd=0 Rn=1 Rm=2
        (0xe6210ff2, 0x00000000, "qsub8 r0, r1, r2", Next, None), // parallel op1=010 op2=111 Rd=0 Rn=1 Rm=2
        (0xe6310f12, 0x00000000, "shadd16 r0, r1, r2", Next, None), // parallel op1=011 op2=000 Rd=0 Rn=1 Rm=2
        (0xe6310f32, 0x00000000, "shasx r0, r1, r2", Next, None), // parallel op1=011 op2=001 Rd=0 Rn=1 Rm=2
        (0xe6310f52, 0x00000000, "shsax r0, r1, r2", Next, None), // parallel op1=011 op2=010 Rd=0 Rn=1 Rm=2
        (0xe6310f72, 0x00000000, "shsub16 r0, r1, r2", Next, None), // parallel op1=011 op2=011 Rd=0 Rn=1 Rm=2
        (0xe6310f92, 0x00000000, "shadd8 r0, r1, r2", Next, None), // parallel op1=011 op2=100 Rd=0 Rn=1 Rm=2
        (0xe6310ff2, 0x00000000, "shsub8 r0, r1, r2", Next, None), // parallel op1=011 op2=111 Rd=0 Rn=1 Rm=2
        (0xe6510f12, 0x00000000, "uadd16 r0, r1, r2", Next, None), // parallel op1=101 op2=000 Rd=0 Rn=1 Rm=2
        (0xe6510f32, 0x00000000, "uasx r0, r1, r2", Next, None), // parallel op1=101 op2=001 Rd=0 Rn=1 Rm=2
        (0xe6510f52, 0x00000000, "usax r0, r1, r2", Next, None), // parallel op1=101 op2=010 Rd=0 Rn=1 Rm=2
        (0xe6510f72, 0x00000000, "usub16 r0, r1, r2", Next, None), // parallel op1=101 op2=011 Rd=0 Rn=1 Rm=2
        (0xe6510f92, 0x00000000, "uadd8 r0, r1, r2", Next, None), // parallel op1=101 op2=100 Rd=0 Rn=1 Rm=2
        (0xe6510ff2, 0x00000000, "usub8 r0, r1, r2", Next, None), // parallel op1=101 op2=111 Rd=0 Rn=1 Rm=2
        (0xe6610f12, 0x00000000, "uqadd16 r0, r1, r2", Next, None), // parallel op1=110 op2=000 Rd=0 Rn=1 Rm=2
        (0xe6610f32, 0x00000000, "uqasx r0, r1, r2", Next, None), // parallel op1=110 op2=001 Rd=0 Rn=1 Rm=2
        (0xe6610f52, 0x00000000, "uqsax r0, r1, r2", Next, None), // parallel op1=110 op2=010 Rd=0 Rn=1 Rm=2
        (0xe6610f72, 0x00000000, "uqsub16 r0, r1, r2", Next, None), // parallel op1=110 op2=011 Rd=0 Rn=1 Rm=2
        (0xe6610f92, 0x00000000, "uqadd8 r0, r1, r2", Next, None), // parallel op1=110 op2=100 Rd=0 Rn=1 Rm=2
        (0xe6610ff2, 0x00000000, "uqsub8 r0, r1, r2", Next, None), // parallel op1=110 op2=111 Rd=0 Rn=1 Rm=2
        (0xe6710f12, 0x00000000, "uhadd16 r0, r1, r2", Next, None), // parallel op1=111 op2=000 Rd=0 Rn=1 Rm=2
        (0xe6710f32, 0x00000000, "uhasx r0, r1, r2", Next, None), // parallel op1=111 op2=001 Rd=0 Rn=1 Rm=2
        (0xe6710f52, 0x00000000, "uhsax r0, r1, r2", Next, None), // parallel op1=111 op2=010 Rd=0 Rn=1 Rm=2
        (0xe6710f72, 0x00000000, "uhsub16 r0, r1, r2", Next, None), // parallel op1=111 op2=011 Rd=0 Rn=1 Rm=2
        (0xe6710f92, 0x00000000, "uhadd8 r0, r1, r2", Next, None), // parallel op1=111 op2=100 Rd=0 Rn=1 Rm=2
        (0xe6710ff2, 0x00000000, "uhsub8 r0, r1, r2", Next, None), // parallel op1=111 op2=111 Rd=0 Rn=1 Rm=2
    ]);
}

#[test]
fn packing_extension_and_reversal() {
    check(&[
        (0xe68f0072, 0x00000000, "sxtb16 r0, r2", Next, None), // extend op=000 Rn=15 rotate=00 Rd=0 Rm=2
        (0xe6810072, 0x00000000, "sxtab16 r0, r1, r2", Next, None), // extend op=000 Rn=1 rotate=00 Rd=0 Rm=2
        (0xe68f0472, 0x00000000, "sxtb16 r0, r2, ror #8", Next, None), // extend op=000 Rn=15 rotate=01 Rd=0 Rm=2
        (
            0xe6810472,
            0x00000000,
            "sxtab16 r0, r1, r2, ror #8",
            Next,
            None,
        ), // extend op=000 Rn=1 rotate=01 Rd=0 Rm=2
        (
            0xe68f0872,
            0x00000000,
            "sxtb16 r0, r2, ror #0x10",
            Next,
            None,
        ), // extend op=000 Rn=15 rotate=10 Rd=0 Rm=2
        (
            0xe6810872,
            0x00000000,
            "sxtab16 r0, r1, r2, ror #0x10",
            Next,
            None,
        ), // extend op=000 Rn=1 rotate=10 Rd=0 Rm=2
        (
            0xe68f0c72,
            0x00000000,
            "sxtb16 r0, r2, ror #0x18",
            Next,
            None,
        ), // extend op=000 Rn=15 rotate=11 Rd=0 Rm=2
        (
            0xe6810c72,
            0x00000000,
            "sxtab16 r0, r1, r2, ror #0x18",
            Next,
            None,
        ), // extend op=000 Rn=1 rotate=11 Rd=0 Rm=2
        (0xe6af0072, 0x00000000, "sxtb r0, r2", Next, None), // extend op=010 Rn=15 rotate=00 Rd=0 Rm=2
        (0xe6a10072, 0x00000000, "sxtab r0, r1, r2", Next, None), // extend op=010 Rn=1 rotate=00 Rd=0 Rm=2
        (0xe6af0472, 0x00000000, "sxtb r0, r2, ror #8", Next, None), // extend op=010 Rn=15 rotate=01 Rd=0 Rm=2
        (
            0xe6a10472,
            0x00000000,
            "sxtab r0, r1, r2, ror #8",
            Next,
            None,
        ), // extend op=010 Rn=1 rotate=01 Rd=0 Rm=2
        (0xe6af0872, 0x00000000, "sxtb r0, r2, ror #0x10", Next, None), // extend op=010 Rn=15 rotate=10 Rd=0 Rm=2
        (
            0xe6a10872,
            0x00000000,
            "sxtab r0, r1, r2, ror #0x10",
            Next,
            None,
        ), // extend op=010 Rn=1 rotate=10 Rd=0 Rm=2
        (0xe6af0c72, 0x00000000, "sxtb r0, r2, ror #0x18", Next, None), // extend op=010 Rn=15 rotate=11 Rd=0 Rm=2
        (
            0xe6a10c72,
            0x00000000,
            "sxtab r0, r1, r2, ror #0x18",
            Next,
            None,
        ), // extend op=010 Rn=1 rotate=11 Rd=0 Rm=2
        (0xe6bf0072, 0x00000000, "sxth r0, r2", Next, None), // extend op=011 Rn=15 rotate=00 Rd=0 Rm=2
        (0xe6b10072, 0x00000000, "sxtah r0, r1, r2", Next, None), // extend op=011 Rn=1 rotate=00 Rd=0 Rm=2
        (0xe6bf0472, 0x00000000, "sxth r0, r2, ror #8", Next, None), // extend op=011 Rn=15 rotate=01 Rd=0 Rm=2
        (
            0xe6b10472,
            0x00000000,
            "sxtah r0, r1, r2, ror #8",
            Next,
            None,
        ), // extend op=011 Rn=1 rotate=01 Rd=0 Rm=2
        (0xe6bf0872, 0x00000000, "sxth r0, r2, ror #0x10", Next, None), // extend op=011 Rn=15 rotate=10 Rd=0 Rm=2
        (
            0xe6b10872,
            0x00000000,
            "sxtah r0, r1, r2, ror #0x10",
            Next,
            None,
        ), // extend op=011 Rn=1 rotate=10 Rd=0 Rm=2
        (0xe6bf0c72, 0x00000000, "sxth r0, r2, ror #0x18", Next, None), // extend op=011 Rn=15 rotate=11 Rd=0 Rm=2
        (
            0xe6b10c72,
            0x00000000,
            "sxtah r0, r1, r2, ror #0x18",
            Next,
            None,
        ), // extend op=011 Rn=1 rotate=11 Rd=0 Rm=2
        (0xe6cf0072, 0x00000000, "uxtb16 r0, r2", Next, None), // extend op=100 Rn=15 rotate=00 Rd=0 Rm=2
        (0xe6c10072, 0x00000000, "uxtab16 r0, r1, r2", Next, None), // extend op=100 Rn=1 rotate=00 Rd=0 Rm=2
        (0xe6cf0472, 0x00000000, "uxtb16 r0, r2, ror #8", Next, None), // extend op=100 Rn=15 rotate=01 Rd=0 Rm=2
        (
            0xe6c10472,
            0x00000000,
            "uxtab16 r0, r1, r2, ror #8",
            Next,
            None,
        ), // extend op=100 Rn=1 rotate=01 Rd=0 Rm=2
        (
            0xe6cf0872,
            0x00000000,
            "uxtb16 r0, r2, ror #0x10",
            Next,
            None,
        ), // extend op=100 Rn=15 rotate=10 Rd=0 Rm=2
        (
            0xe6c10872,
            0x00000000,
            "uxtab16 r0, r1, r2, ror #0x10",
            Next,
            None,
        ), // extend op=100 Rn=1 rotate=10 Rd=0 Rm=2
        (
            0xe6cf0c72,
            0x00000000,
            "uxtb16 r0, r2, ror #0x18",
            Next,
            None,
        ), // extend op=100 Rn=15 rotate=11 Rd=0 Rm=2
        (
            0xe6c10c72,
            0x00000000,
            "uxtab16 r0, r1, r2, ror #0x18",
            Next,
            None,
        ), // extend op=100 Rn=1 rotate=11 Rd=0 Rm=2
        (0xe6ef0072, 0x00000000, "uxtb r0, r2", Next, None), // extend op=110 Rn=15 rotate=00 Rd=0 Rm=2
        (0xe6e10072, 0x00000000, "uxtab r0, r1, r2", Next, None), // extend op=110 Rn=1 rotate=00 Rd=0 Rm=2
        (0xe6ef0472, 0x00000000, "uxtb r0, r2, ror #8", Next, None), // extend op=110 Rn=15 rotate=01 Rd=0 Rm=2
        (
            0xe6e10472,
            0x00000000,
            "uxtab r0, r1, r2, ror #8",
            Next,
            None,
        ), // extend op=110 Rn=1 rotate=01 Rd=0 Rm=2
        (0xe6ef0872, 0x00000000, "uxtb r0, r2, ror #0x10", Next, None), // extend op=110 Rn=15 rotate=10 Rd=0 Rm=2
        (
            0xe6e10872,
            0x00000000,
            "uxtab r0, r1, r2, ror #0x10",
            Next,
            None,
        ), // extend op=110 Rn=1 rotate=10 Rd=0 Rm=2
        (0xe6ef0c72, 0x00000000, "uxtb r0, r2, ror #0x18", Next, None), // extend op=110 Rn=15 rotate=11 Rd=0 Rm=2
        (
            0xe6e10c72,
            0x00000000,
            "uxtab r0, r1, r2, ror #0x18",
            Next,
            None,
        ), // extend op=110 Rn=1 rotate=11 Rd=0 Rm=2
        (0xe6ff0072, 0x00000000, "uxth r0, r2", Next, None), // extend op=111 Rn=15 rotate=00 Rd=0 Rm=2
        (0xe6f10072, 0x00000000, "uxtah r0, r1, r2", Next, None), // extend op=111 Rn=1 rotate=00 Rd=0 Rm=2
        (0xe6ff0472, 0x00000000, "uxth r0, r2, ror #8", Next, None), // extend op=111 Rn=15 rotate=01 Rd=0 Rm=2
        (
            0xe6f10472,
            0x00000000,
            "uxtah r0, r1, r2, ror #8",
            Next,
            None,
        ), // extend op=111 Rn=1 rotate=01 Rd=0 Rm=2
        (0xe6ff0872, 0x00000000, "uxth r0, r2, ror #0x10", Next, None), // extend op=111 Rn=15 rotate=10 Rd=0 Rm=2
        (
            0xe6f10872,
            0x00000000,
            "uxtah r0, r1, r2, ror #0x10",
            Next,
            None,
        ), // extend op=111 Rn=1 rotate=10 Rd=0 Rm=2
        (0xe6ff0c72, 0x00000000, "uxth r0, r2, ror #0x18", Next, None), // extend op=111 Rn=15 rotate=11 Rd=0 Rm=2
        (
            0xe6f10c72,
            0x00000000,
            "uxtah r0, r1, r2, ror #0x18",
            Next,
            None,
        ), // extend op=111 Rn=1 rotate=11 Rd=0 Rm=2
        (0xe6810012, 0x00000000, "pkhbt r0, r1, r2", Next, None), // cond=e op=000 op2=0001 Rd=0 Rn=1 Rm=2 shift=0
        (
            0xe6810412,
            0x00000000,
            "pkhbt r0, r1, r2, lsl #8",
            Next,
            None,
        ), // cond=e op=000 op2=0001 Rd=0 Rn=1 Rm=2 shift=8
        (
            0xe6810452,
            0x00000000,
            "pkhtb r0, r1, r2, asr #8",
            Next,
            None,
        ), // cond=e op=000 op2=0101 Rd=0 Rn=1 Rm=2 shift=8
        (
            0xe6810052,
            0x00000000,
            "pkhtb r0, r1, r2, asr #0x20",
            Next,
            None,
        ), // cond=e op=000 op2=0101 Rd=0 Rn=1 Rm=2 shift=0
        (0xe6810fb2, 0x00000000, "sel r0, r1, r2", Next, None), // cond=e op=000 op2=1011 Rd=0 Rn=1 Rm=2 shift=31
        (0xe6bf0f31, 0x00000000, "rev r0, r1", Next, None), // cond=e op=011 op2=0011 Rd=0 Rn=15 Rm=1 shift=30
        (0xe6bf0fb1, 0x00000000, "rev16 r0, r1", Next, None), // cond=e op=011 op2=1011 Rd=0 Rn=15 Rm=1 shift=31
        (0xe6ff0f31, 0x00000000, "rbit r0, r1", Next, None), // cond=e op=111 op2=0011 Rd=0 Rn=15 Rm=1 shift=30
        (0xe6ff0fb1, 0x00000000, "revsh r0, r1", Next, None), // cond=e op=111 op2=1011 Rd=0 Rn=15 Rm=1 shift=31
        (0x16bf2f33, 0x00000000, "revne r2, r3", Next, None), // cond=1 op=011 op2=0011 Rd=2 Rn=15 Rm=3 shift=30
    ]);
}

#[test]
fn saturation_and_bitfields() {
    check(&[
        (0xe6a00011, 0x00000000, "ssat r0, #1, r1", Next, None), // U=0 sat_imm=0 sh=0 imm5=0 Rd=0 Rn=1
        (
            0xe6a00411,
            0x00000000,
            "ssat r0, #1, r1, lsl #8",
            Next,
            None,
        ), // U=0 sat_imm=0 sh=0 imm5=8 Rd=0 Rn=1
        (
            0xe6a00051,
            0x00000000,
            "ssat r0, #1, r1, asr #0x20",
            Next,
            None,
        ), // U=0 sat_imm=0 sh=1 imm5=0 Rd=0 Rn=1
        (
            0xe6a00fd1,
            0x00000000,
            "ssat r0, #1, r1, asr #0x1f",
            Next,
            None,
        ), // U=0 sat_imm=0 sh=1 imm5=31 Rd=0 Rn=1
        (0xe6a70011, 0x00000000, "ssat r0, #8, r1", Next, None), // U=0 sat_imm=7 sh=0 imm5=0 Rd=0 Rn=1
        (
            0xe6a70411,
            0x00000000,
            "ssat r0, #8, r1, lsl #8",
            Next,
            None,
        ), // U=0 sat_imm=7 sh=0 imm5=8 Rd=0 Rn=1
        (
            0xe6a70051,
            0x00000000,
            "ssat r0, #8, r1, asr #0x20",
            Next,
            None,
        ), // U=0 sat_imm=7 sh=1 imm5=0 Rd=0 Rn=1
        (
            0xe6a70fd1,
            0x00000000,
            "ssat r0, #8, r1, asr #0x1f",
            Next,
            None,
        ), // U=0 sat_imm=7 sh=1 imm5=31 Rd=0 Rn=1
        (0xe6bf0011, 0x00000000, "ssat r0, #0x20, r1", Next, None), // U=0 sat_imm=31 sh=0 imm5=0 Rd=0 Rn=1
        (
            0xe6bf0411,
            0x00000000,
            "ssat r0, #0x20, r1, lsl #8",
            Next,
            None,
        ), // U=0 sat_imm=31 sh=0 imm5=8 Rd=0 Rn=1
        (
            0xe6bf0051,
            0x00000000,
            "ssat r0, #0x20, r1, asr #0x20",
            Next,
            None,
        ), // U=0 sat_imm=31 sh=1 imm5=0 Rd=0 Rn=1
        (
            0xe6bf0fd1,
            0x00000000,
            "ssat r0, #0x20, r1, asr #0x1f",
            Next,
            None,
        ), // U=0 sat_imm=31 sh=1 imm5=31 Rd=0 Rn=1
        (0xe6a00f31, 0x00000000, "ssat16 r0, #1, r1", Next, None),  // U=0 sat_imm4=0 Rd=0 Rn=1
        (0xe6a70f31, 0x00000000, "ssat16 r0, #8, r1", Next, None),  // U=0 sat_imm4=7 Rd=0 Rn=1
        (0xe6af0f31, 0x00000000, "ssat16 r0, #0x10, r1", Next, None), // U=0 sat_imm4=15 Rd=0 Rn=1
        (0xe6e00011, 0x00000000, "usat r0, #0, r1", Next, None), // U=1 sat_imm=0 sh=0 imm5=0 Rd=0 Rn=1
        (
            0xe6e00411,
            0x00000000,
            "usat r0, #0, r1, lsl #8",
            Next,
            None,
        ), // U=1 sat_imm=0 sh=0 imm5=8 Rd=0 Rn=1
        (
            0xe6e00051,
            0x00000000,
            "usat r0, #0, r1, asr #0x20",
            Next,
            None,
        ), // U=1 sat_imm=0 sh=1 imm5=0 Rd=0 Rn=1
        (
            0xe6e00fd1,
            0x00000000,
            "usat r0, #0, r1, asr #0x1f",
            Next,
            None,
        ), // U=1 sat_imm=0 sh=1 imm5=31 Rd=0 Rn=1
        (0xe6e70011, 0x00000000, "usat r0, #7, r1", Next, None), // U=1 sat_imm=7 sh=0 imm5=0 Rd=0 Rn=1
        (
            0xe6e70411,
            0x00000000,
            "usat r0, #7, r1, lsl #8",
            Next,
            None,
        ), // U=1 sat_imm=7 sh=0 imm5=8 Rd=0 Rn=1
        (
            0xe6e70051,
            0x00000000,
            "usat r0, #7, r1, asr #0x20",
            Next,
            None,
        ), // U=1 sat_imm=7 sh=1 imm5=0 Rd=0 Rn=1
        (
            0xe6e70fd1,
            0x00000000,
            "usat r0, #7, r1, asr #0x1f",
            Next,
            None,
        ), // U=1 sat_imm=7 sh=1 imm5=31 Rd=0 Rn=1
        (0xe6ff0011, 0x00000000, "usat r0, #0x1f, r1", Next, None), // U=1 sat_imm=31 sh=0 imm5=0 Rd=0 Rn=1
        (
            0xe6ff0411,
            0x00000000,
            "usat r0, #0x1f, r1, lsl #8",
            Next,
            None,
        ), // U=1 sat_imm=31 sh=0 imm5=8 Rd=0 Rn=1
        (
            0xe6ff0051,
            0x00000000,
            "usat r0, #0x1f, r1, asr #0x20",
            Next,
            None,
        ), // U=1 sat_imm=31 sh=1 imm5=0 Rd=0 Rn=1
        (
            0xe6ff0fd1,
            0x00000000,
            "usat r0, #0x1f, r1, asr #0x1f",
            Next,
            None,
        ), // U=1 sat_imm=31 sh=1 imm5=31 Rd=0 Rn=1
        (0xe6e00f31, 0x00000000, "usat16 r0, #0, r1", Next, None),  // U=1 sat_imm4=0 Rd=0 Rn=1
        (0xe6e70f31, 0x00000000, "usat16 r0, #7, r1", Next, None),  // U=1 sat_imm4=7 Rd=0 Rn=1
        (0xe6ef0f31, 0x00000000, "usat16 r0, #0xf, r1", Next, None), // U=1 sat_imm4=15 Rd=0 Rn=1
        (0xe7a00051, 0x00000000, "sbfx r0, r1, #0, #1", Next, None), // U=0 widthm1=0 lsb=0 Rd=0 Rn=1
        (0xe7bf0051, 0x00000000, "sbfx r0, r1, #0, #0x20", Next, None), // U=0 widthm1=31 lsb=0 Rd=0 Rn=1
        (0xe7a70451, 0x00000000, "sbfx r0, r1, #8, #8", Next, None), // U=0 widthm1=7 lsb=8 Rd=0 Rn=1
        (0xe7a00fd1, 0x00000000, "sbfx r0, r1, #0x1f, #1", Next, None), // U=0 widthm1=0 lsb=31 Rd=0 Rn=1
        (0xe7e00051, 0x00000000, "ubfx r0, r1, #0, #1", Next, None), // U=1 widthm1=0 lsb=0 Rd=0 Rn=1
        (0xe7ff0051, 0x00000000, "ubfx r0, r1, #0, #0x20", Next, None), // U=1 widthm1=31 lsb=0 Rd=0 Rn=1
        (0xe7e70451, 0x00000000, "ubfx r0, r1, #8, #8", Next, None), // U=1 widthm1=7 lsb=8 Rd=0 Rn=1
        (0xe7e00fd1, 0x00000000, "ubfx r0, r1, #0x1f, #1", Next, None), // U=1 widthm1=0 lsb=31 Rd=0 Rn=1
        (0xe7df0011, 0x00000000, "bfi r0, r1, #0, #0x20", Next, None),  // Rn=1 msb=31 lsb=0 Rd=0
        (0xe7cb0211, 0x00000000, "bfi r0, r1, #4, #8", Next, None),     // Rn=1 msb=11 lsb=4 Rd=0
        (0xe7df0f91, 0x00000000, "bfi r0, r1, #0x1f, #1", Next, None),  // Rn=1 msb=31 lsb=31 Rd=0
        (0xe7df001f, 0x00000000, "bfc r0, #0, #0x20", Next, None),      // Rn=15 msb=31 lsb=0 Rd=0
        (0xe7cb021f, 0x00000000, "bfc r0, #4, #8", Next, None),         // Rn=15 msb=11 lsb=4 Rd=0
        (0xe7df0f9f, 0x00000000, "bfc r0, #0x1f, #1", Next, None),      // Rn=15 msb=31 lsb=31 Rd=0
    ]);
}

#[test]
fn signed_multiply_difference_and_divide() {
    check(&[
        (0xe700f211, 0x00000000, "smuad r0, r1, r2", Next, None), // op1=000 sub=0 X/R=0 Ra/RdLo=15 Rd/RdHi=0 Rn=1 Rm=2
        (0xe7003211, 0x00000000, "smlad r0, r1, r2, r3", Next, None), // op1=000 sub=0 X/R=0 Ra/RdLo=3 Rd/RdHi=0 Rn=1 Rm=2
        (0xe700f231, 0x00000000, "smuadx r0, r1, r2", Next, None), // op1=000 sub=0 X/R=1 Ra/RdLo=15 Rd/RdHi=0 Rn=1 Rm=2
        (0xe7003231, 0x00000000, "smladx r0, r1, r2, r3", Next, None), // op1=000 sub=0 X/R=1 Ra/RdLo=3 Rd/RdHi=0 Rn=1 Rm=2
        (0xe700f251, 0x00000000, "smusd r0, r1, r2", Next, None), // op1=000 sub=1 X/R=0 Ra/RdLo=15 Rd/RdHi=0 Rn=1 Rm=2
        (0xe7003251, 0x00000000, "smlsd r0, r1, r2, r3", Next, None), // op1=000 sub=1 X/R=0 Ra/RdLo=3 Rd/RdHi=0 Rn=1 Rm=2
        (0xe700f271, 0x00000000, "smusdx r0, r1, r2", Next, None), // op1=000 sub=1 X/R=1 Ra/RdLo=15 Rd/RdHi=0 Rn=1 Rm=2
        (0xe7003271, 0x00000000, "smlsdx r0, r1, r2, r3", Next, None), // op1=000 sub=1 X/R=1 Ra/RdLo=3 Rd/RdHi=0 Rn=1 Rm=2
        (0xe7403211, 0x00000000, "smlald r3, r0, r1, r2", Next, None), // op1=100 sub=0 X/R=0 Ra/RdLo=3 Rd/RdHi=0 Rn=1 Rm=2
        (0xe7403231, 0x00000000, "smlaldx r3, r0, r1, r2", Next, None), // op1=100 sub=0 X/R=1 Ra/RdLo=3 Rd/RdHi=0 Rn=1 Rm=2
        (0xe7403251, 0x00000000, "smlsld r3, r0, r1, r2", Next, None), // op1=100 sub=1 X/R=0 Ra/RdLo=3 Rd/RdHi=0 Rn=1 Rm=2
        (0xe7403271, 0x00000000, "smlsldx r3, r0, r1, r2", Next, None), // op1=100 sub=1 X/R=1 Ra/RdLo=3 Rd/RdHi=0 Rn=1 Rm=2
        (0xe750f211, 0x00000000, "smmul r0, r1, r2", Next, None), // op1=101 sub=0 X/R=0 Ra/RdLo=15 Rd/RdHi=0 Rn=1 Rm=2
        (0xe7503211, 0x00000000, "smmla r0, r1, r2, r3", Next, None), // op1=101 sub=0 X/R=0 Ra/RdLo=3 Rd/RdHi=0 Rn=1 Rm=2
        (0xe750f231, 0x00000000, "smmulr r0, r1, r2", Next, None), // op1=101 sub=0 X/R=1 Ra/RdLo=15 Rd/RdHi=0 Rn=1 Rm=2
        (0xe7503231, 0x00000000, "smmlar r0, r1, r2, r3", Next, None), // op1=101 sub=0 X/R=1 Ra/RdLo=3 Rd/RdHi=0 Rn=1 Rm=2
        (0xe75032d1, 0x00000000, "smmls r0, r1, r2, r3", Next, None), // op1=101 sub=1 X/R=0 Ra/RdLo=3 Rd/RdHi=0 Rn=1 Rm=2
        (0xe75032f1, 0x00000000, "smmlsr r0, r1, r2, r3", Next, None), // op1=101 sub=1 X/R=1 Ra/RdLo=3 Rd/RdHi=0 Rn=1 Rm=2
        (0xe780f211, 0x00000000, "usad8 r0, r1, r2", Next, None), // cond=e op=000 Rd=0 Rn=1 Rm=2 Ra=15
        (0xe7803211, 0x00000000, "usada8 r0, r1, r2, r3", Next, None), // cond=e op=000 Rd=0 Rn=1 Rm=2 Ra=3
        (0xe710f211, 0x00000000, "sdiv r0, r1, r2", Next, None), // cond=e op=001 Rd=0 Rn=1 Rm=2 Ra=15
        (0xe730f211, 0x00000000, "udiv r0, r1, r2", Next, None), // cond=e op=011 Rd=0 Rn=1 Rm=2 Ra=15
        (0x1714f615, 0x00000000, "sdivne r4, r5, r6", Next, None), // cond=1 op=001 Rd=4 Rn=5 Rm=6 Ra=15
        (0xe73ef21d, 0x00000000, "udiv lr, sp, r2", Next, None), // cond=e op=011 Rd=14 Rn=13 Rm=2 Ra=15
    ]);
}

use armdis::{Extension, Mode, decode};
#[test]
fn a9_lacks_integer_divide() {
    for word in [0xe710f211u32, 0xe730f211] {
        assert_eq!(
            decode(&word.to_le_bytes(), 0, Mode::Arm).extension,
            Some(Extension::IntegerDivide)
        );
    }
    assert_eq!(
        decode(&0xe700f211u32.to_le_bytes(), 0, Mode::Arm).extension,
        None
    );
}

#[test]
fn invalid_media_registers_and_bitfield_ranges() {
    for word in [
        0xe611ff12u32, // SADD16 Rd=PC
        0xe61f0f12,    // SADD16 Rn=PC
        0xe6110f1f,    // SADD16 Rm=PC
        0xe6010f12,    // parallel op1=000
        0xe6410f12,    // parallel op1=100
        0xe6110fb2,    // parallel op2=101
        0xe6110fd2,    // parallel op2=110
        0xe681ffb2,    // SEL Rd=PC
        0xe68f0fb2,    // SEL Rn=PC
        0xe6810fbf,    // SEL Rm=PC
        0xe6bfff31,    // REV Rd=PC
        0xe6bf0f3f,    // REV Rm=PC
        0xe6bf0e31,    // REV fixed bits[11:8]
        0xe681f012,    // PKHBT Rd=PC
        0xe68f0012,    // PKHBT Rn=PC
        0xe681001f,    // PKHBT Rm=PC
        0xe6aff072,    // SXTB Rd=PC
        0xe6af007f,    // SXTB Rm=PC
        0xe69f0072,    // unallocated extension op=001
        0xe6df0072,    // unallocated extension op=101
        0xe6a7f011,    // SSAT Rd=PC
        0xe6a7001f,    // SSAT Rn=PC
        0xe6a7ff31,    // SSAT16 Rd=PC
        0xe6e70f3f,    // USAT16 Rn=PC
        0xe7a7fc51,    // SBFX Rd=PC
        0xe7a70c5f,    // SBFX Rn=PC
        0xe7bf00d1,    // SBFX width=32 lsb=1
        0xe7ff00d1,    // UBFX width=32 lsb=1
        0xe7c4f211,    // BFI Rd=PC
        0xe7c10311,    // BFI msb=1 lsb=6
        0xe78ff211,    // USAD8 Rd=PC
        0xe780f21f,    // USAD8 Rn=PC
        0xe780ff11,    // USAD8 Rm=PC
        0xe710f21f,    // SDIV Rn=PC
        0xe730ff11,    // UDIV Rm=PC
        0xe710e211,    // SDIV fixed Ra field=1111
        0xe7400211,    // SMLALD RdLo=RdHi=0
        0xe740f211,    // SMLALD RdLo=PC
        0xe700f291,    // SMUAD bit7 reserved
        0xe750f251,    // SMMUL op2=01 is reserved
        0xe750f2d1,    // SMMLS accumulator cannot be PC
    ] {
        let i = decode(&word.to_le_bytes(), 0, Mode::Arm);
        assert!(i.undefined, "{word:08x}: {}", i.text);
        assert_eq!(i.text.as_str(), format!(".word 0x{word:08x}"));
        assert_eq!((i.flow, i.target, i.extension), (Next, None, None));
    }
}
