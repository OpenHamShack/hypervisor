// DDI 0406C.d A6.3 and A8 field tables. Halfwords are in memory order.
// LLVM output was a cross-check only: radix, expanded lists, CPSR masks,
// grouped addresses and operand-independent .w suffixes deliberately differ.
mod thumb32_common;
use thumb32_common::check;

#[test]
fn known_encodings() {
    check(&[
        (0xf10d, 0x0d01, "add.w sp, sp, #1"), // modified op=1000 S=0 Rn=SP Rd=SP imm12=1
        (0xf1ad, 0x0d01, "sub.w sp, sp, #1"), // modified op=1101 S=0 Rn=SP Rd=SP imm12=1
        (0xf20d, 0x0d01, "addw sp, sp, #1"),  // plain op=00000 Rn=SP Rd=SP imm12=1
        (0xf2ad, 0x0d01, "subw sp, sp, #1"),  // plain op=01010 Rn=SP Rd=SP imm12=1
        (0xeb0d, 0x0d82, "add.w sp, sp, r2, lsl #2"), // shifted op=1000 Rn=Rd=SP Rm=2 type=00 imm5=2
        (0xebad, 0x0d82, "sub.w sp, sp, r2, lsl #2"), // shifted op=1101 Rn=Rd=SP Rm=2 type=00 imm5=2
        (0xf001, 0x0205, "and.w r2, r1, #5"), // modified op=0000 S=0 Rn=1 Rd=2 i:imm3:imm8=005
        (0xea01, 0x02c2, "and.w r2, r1, r2, lsl #3"), // shifted op=0000 S=0 Rn=1 Rd=2 Rm=2 type=00 imm5=3
        (0xf011, 0x0205, "ands.w r2, r1, #5"), // modified op=0000 S=1 Rn=1 Rd=2 i:imm3:imm8=005
        (0xea11, 0x02c2, "ands.w r2, r1, r2, lsl #3"), // shifted op=0000 S=1 Rn=1 Rd=2 Rm=2 type=00 imm5=3
        (0xf021, 0x0205, "bic.w r2, r1, #5"), // modified op=0001 S=0 Rn=1 Rd=2 i:imm3:imm8=005
        (0xea21, 0x02c2, "bic.w r2, r1, r2, lsl #3"), // shifted op=0001 S=0 Rn=1 Rd=2 Rm=2 type=00 imm5=3
        (0xf031, 0x0205, "bics.w r2, r1, #5"), // modified op=0001 S=1 Rn=1 Rd=2 i:imm3:imm8=005
        (0xea31, 0x02c2, "bics.w r2, r1, r2, lsl #3"), // shifted op=0001 S=1 Rn=1 Rd=2 Rm=2 type=00 imm5=3
        (0xf041, 0x0205, "orr.w r2, r1, #5"), // modified op=0010 S=0 Rn=1 Rd=2 i:imm3:imm8=005
        (0xea41, 0x02c2, "orr.w r2, r1, r2, lsl #3"), // shifted op=0010 S=0 Rn=1 Rd=2 Rm=2 type=00 imm5=3
        (0xf051, 0x0205, "orrs.w r2, r1, #5"), // modified op=0010 S=1 Rn=1 Rd=2 i:imm3:imm8=005
        (0xea51, 0x02c2, "orrs.w r2, r1, r2, lsl #3"), // shifted op=0010 S=1 Rn=1 Rd=2 Rm=2 type=00 imm5=3
        (0xf061, 0x0205, "orn r2, r1, #5"), // modified op=0011 S=0 Rn=1 Rd=2 i:imm3:imm8=005
        (0xea61, 0x02c2, "orn r2, r1, r2, lsl #3"), // shifted op=0011 S=0 Rn=1 Rd=2 Rm=2 type=00 imm5=3
        (0xf071, 0x0205, "orns r2, r1, #5"), // modified op=0011 S=1 Rn=1 Rd=2 i:imm3:imm8=005
        (0xea71, 0x02c2, "orns r2, r1, r2, lsl #3"), // shifted op=0011 S=1 Rn=1 Rd=2 Rm=2 type=00 imm5=3
        (0xf081, 0x0205, "eor.w r2, r1, #5"), // modified op=0100 S=0 Rn=1 Rd=2 i:imm3:imm8=005
        (0xea81, 0x02c2, "eor.w r2, r1, r2, lsl #3"), // shifted op=0100 S=0 Rn=1 Rd=2 Rm=2 type=00 imm5=3
        (0xf091, 0x0205, "eors.w r2, r1, #5"), // modified op=0100 S=1 Rn=1 Rd=2 i:imm3:imm8=005
        (0xea91, 0x02c2, "eors.w r2, r1, r2, lsl #3"), // shifted op=0100 S=1 Rn=1 Rd=2 Rm=2 type=00 imm5=3
        (0xf101, 0x0205, "add.w r2, r1, #5"), // modified op=1000 S=0 Rn=1 Rd=2 i:imm3:imm8=005
        (0xeb01, 0x02c2, "add.w r2, r1, r2, lsl #3"), // shifted op=1000 S=0 Rn=1 Rd=2 Rm=2 type=00 imm5=3
        (0xf111, 0x0205, "adds.w r2, r1, #5"), // modified op=1000 S=1 Rn=1 Rd=2 i:imm3:imm8=005
        (0xeb11, 0x02c2, "adds.w r2, r1, r2, lsl #3"), // shifted op=1000 S=1 Rn=1 Rd=2 Rm=2 type=00 imm5=3
        (0xf141, 0x0205, "adc.w r2, r1, #5"), // modified op=1010 S=0 Rn=1 Rd=2 i:imm3:imm8=005
        (0xeb41, 0x02c2, "adc.w r2, r1, r2, lsl #3"), // shifted op=1010 S=0 Rn=1 Rd=2 Rm=2 type=00 imm5=3
        (0xf151, 0x0205, "adcs.w r2, r1, #5"), // modified op=1010 S=1 Rn=1 Rd=2 i:imm3:imm8=005
        (0xeb51, 0x02c2, "adcs.w r2, r1, r2, lsl #3"), // shifted op=1010 S=1 Rn=1 Rd=2 Rm=2 type=00 imm5=3
        (0xf161, 0x0205, "sbc.w r2, r1, #5"), // modified op=1011 S=0 Rn=1 Rd=2 i:imm3:imm8=005
        (0xeb61, 0x02c2, "sbc.w r2, r1, r2, lsl #3"), // shifted op=1011 S=0 Rn=1 Rd=2 Rm=2 type=00 imm5=3
        (0xf171, 0x0205, "sbcs.w r2, r1, #5"), // modified op=1011 S=1 Rn=1 Rd=2 i:imm3:imm8=005
        (0xeb71, 0x02c2, "sbcs.w r2, r1, r2, lsl #3"), // shifted op=1011 S=1 Rn=1 Rd=2 Rm=2 type=00 imm5=3
        (0xf1a1, 0x0205, "sub.w r2, r1, #5"), // modified op=1101 S=0 Rn=1 Rd=2 i:imm3:imm8=005
        (0xeba1, 0x02c2, "sub.w r2, r1, r2, lsl #3"), // shifted op=1101 S=0 Rn=1 Rd=2 Rm=2 type=00 imm5=3
        (0xf1b1, 0x0205, "subs.w r2, r1, #5"), // modified op=1101 S=1 Rn=1 Rd=2 i:imm3:imm8=005
        (0xebb1, 0x02c2, "subs.w r2, r1, r2, lsl #3"), // shifted op=1101 S=1 Rn=1 Rd=2 Rm=2 type=00 imm5=3
        (0xf1c1, 0x0205, "rsb.w r2, r1, #5"), // modified op=1110 S=0 Rn=1 Rd=2 i:imm3:imm8=005
        (0xebc1, 0x02c2, "rsb.w r2, r1, r2, lsl #3"), // shifted op=1110 S=0 Rn=1 Rd=2 Rm=2 type=00 imm5=3
        (0xf1d1, 0x0205, "rsbs.w r2, r1, #5"), // modified op=1110 S=1 Rn=1 Rd=2 i:imm3:imm8=005
        (0xebd1, 0x02c2, "rsbs.w r2, r1, r2, lsl #3"), // shifted op=1110 S=1 Rn=1 Rd=2 Rm=2 type=00 imm5=3
        (0xf011, 0x0f05, "tst.w r1, #5"), // op=0000 S=1 Rd=15 Rn=1 imm12=005; test alias
        (0xea11, 0x0f02, "tst.w r1, r2"), // op=0000 S=1 Rd=15 Rn=1 type=00 imm5=0 Rm=2; test alias
        (0xf091, 0x0f05, "teq r1, #5"),   // op=0100 S=1 Rd=15 Rn=1 imm12=005; test alias
        (0xea91, 0x0f02, "teq r1, r2"),   // op=0100 S=1 Rd=15 Rn=1 type=00 imm5=0 Rm=2; test alias
        (0xf111, 0x0f05, "cmn.w r1, #5"), // op=1000 S=1 Rd=15 Rn=1 imm12=005; test alias
        (0xeb11, 0x0f02, "cmn.w r1, r2"), // op=1000 S=1 Rd=15 Rn=1 type=00 imm5=0 Rm=2; test alias
        (0xf1b1, 0x0f05, "cmp.w r1, #5"), // op=1101 S=1 Rd=15 Rn=1 imm12=005; test alias
        (0xebb1, 0x0f02, "cmp.w r1, r2"), // op=1101 S=1 Rd=15 Rn=1 type=00 imm5=0 Rm=2; test alias
        (0xf04f, 0x02ab, "mov.w r2, #0xab"), // op=0010 S=0 Rn=15 Rd=2 imm12=0ab; expansion/alias
        (0xf04f, 0x12ab, "mov.w r2, #0xab00ab"), // op=0010 S=0 Rn=15 Rd=2 imm12=1ab; expansion/alias
        (0xf04f, 0x22ab, "mov.w r2, #0xab00ab00"), // op=0010 S=0 Rn=15 Rd=2 imm12=2ab; expansion/alias
        (0xf04f, 0x32ab, "mov.w r2, #0xabababab"), // op=0010 S=0 Rn=15 Rd=2 imm12=3ab; expansion/alias
        (0xf04f, 0x4200, "mov.w r2, #0x80000000"), // op=0010 S=0 Rn=15 Rd=2 imm12=400; expansion/alias
        (0xf44f, 0x4280, "mov.w r2, #0x4000"), // op=0010 S=0 Rn=15 Rd=2 imm12=c80; expansion/alias
        (0xf05f, 0x02ab, "movs.w r2, #0xab"),  // op=0010 S=1 Rn=15 Rd=2 imm12=0ab; expansion/alias
        (0xf05f, 0x12ab, "movs.w r2, #0xab00ab"), // op=0010 S=1 Rn=15 Rd=2 imm12=1ab; expansion/alias
        (0xf05f, 0x22ab, "movs.w r2, #0xab00ab00"), // op=0010 S=1 Rn=15 Rd=2 imm12=2ab; expansion/alias
        (0xf05f, 0x32ab, "movs.w r2, #0xabababab"), // op=0010 S=1 Rn=15 Rd=2 imm12=3ab; expansion/alias
        (0xf05f, 0x4200, "movs.w r2, #0x80000000"), // op=0010 S=1 Rn=15 Rd=2 imm12=400; expansion/alias
        (0xf45f, 0x4280, "movs.w r2, #0x4000"), // op=0010 S=1 Rn=15 Rd=2 imm12=c80; expansion/alias
        (0xf06f, 0x02ab, "mvn.w r2, #0xab"),    // op=0011 S=0 Rn=15 Rd=2 imm12=0ab; expansion/alias
        (0xf06f, 0x12ab, "mvn.w r2, #0xab00ab"), // op=0011 S=0 Rn=15 Rd=2 imm12=1ab; expansion/alias
        (0xf06f, 0x22ab, "mvn.w r2, #0xab00ab00"), // op=0011 S=0 Rn=15 Rd=2 imm12=2ab; expansion/alias
        (0xf06f, 0x32ab, "mvn.w r2, #0xabababab"), // op=0011 S=0 Rn=15 Rd=2 imm12=3ab; expansion/alias
        (0xf06f, 0x4200, "mvn.w r2, #0x80000000"), // op=0011 S=0 Rn=15 Rd=2 imm12=400; expansion/alias
        (0xf46f, 0x4280, "mvn.w r2, #0x4000"), // op=0011 S=0 Rn=15 Rd=2 imm12=c80; expansion/alias
        (0xf07f, 0x02ab, "mvns.w r2, #0xab"),  // op=0011 S=1 Rn=15 Rd=2 imm12=0ab; expansion/alias
        (0xf07f, 0x12ab, "mvns.w r2, #0xab00ab"), // op=0011 S=1 Rn=15 Rd=2 imm12=1ab; expansion/alias
        (0xf07f, 0x22ab, "mvns.w r2, #0xab00ab00"), // op=0011 S=1 Rn=15 Rd=2 imm12=2ab; expansion/alias
        (0xf07f, 0x32ab, "mvns.w r2, #0xabababab"), // op=0011 S=1 Rn=15 Rd=2 imm12=3ab; expansion/alias
        (0xf07f, 0x4200, "mvns.w r2, #0x80000000"), // op=0011 S=1 Rn=15 Rd=2 imm12=400; expansion/alias
        (0xf47f, 0x4280, "mvns.w r2, #0x4000"), // op=0011 S=1 Rn=15 Rd=2 imm12=c80; expansion/alias
        (0xea4f, 0x0203, "mov.w r2, r3"), // MOV shifted Rn=15 S=0 Rd=2 Rm=3 type=00 imm5=0; alias
        (0xea4f, 0x1243, "lsl.w r2, r3, #5"), // MOV shifted Rn=15 S=0 Rd=2 Rm=3 type=00 imm5=5; alias
        (0xea4f, 0x72c3, "lsl.w r2, r3, #0x1f"), // MOV shifted Rn=15 S=0 Rd=2 Rm=3 type=00 imm5=31; alias
        (0xea4f, 0x0213, "lsr.w r2, r3, #0x20"), // MOV shifted Rn=15 S=0 Rd=2 Rm=3 type=01 imm5=0; alias
        (0xea4f, 0x1253, "lsr.w r2, r3, #5"), // MOV shifted Rn=15 S=0 Rd=2 Rm=3 type=01 imm5=5; alias
        (0xea4f, 0x72d3, "lsr.w r2, r3, #0x1f"), // MOV shifted Rn=15 S=0 Rd=2 Rm=3 type=01 imm5=31; alias
        (0xea4f, 0x0223, "asr.w r2, r3, #0x20"), // MOV shifted Rn=15 S=0 Rd=2 Rm=3 type=10 imm5=0; alias
        (0xea4f, 0x1263, "asr.w r2, r3, #5"), // MOV shifted Rn=15 S=0 Rd=2 Rm=3 type=10 imm5=5; alias
        (0xea4f, 0x72e3, "asr.w r2, r3, #0x1f"), // MOV shifted Rn=15 S=0 Rd=2 Rm=3 type=10 imm5=31; alias
        (0xea4f, 0x0233, "rrx r2, r3"), // MOV shifted Rn=15 S=0 Rd=2 Rm=3 type=11 imm5=0; alias
        (0xea4f, 0x1273, "ror.w r2, r3, #5"), // MOV shifted Rn=15 S=0 Rd=2 Rm=3 type=11 imm5=5; alias
        (0xea4f, 0x72f3, "ror.w r2, r3, #0x1f"), // MOV shifted Rn=15 S=0 Rd=2 Rm=3 type=11 imm5=31; alias
        (0xeac1, 0x0282, "pkhbt r2, r1, r2, lsl #2"), // op=0110 S=0 type=0 Rn=1 Rd=2 Rm=2 imm5=2
        (0xeac1, 0x02a2, "pkhtb r2, r1, r2, asr #2"), // op=0110 S=0 type=1 Rn=1 Rd=2 Rm=2 imm5=2
        (0xf201, 0x0200, "addw r2, r1, #0"),     // plain op=00000 Rn=1 Rd=2 imm12=000
        (0xf601, 0x22bc, "addw r2, r1, #0xabc"), // plain op=00000 Rn=1 Rd=2 imm12=abc
        (0xf601, 0x72ff, "addw r2, r1, #0xfff"), // plain op=00000 Rn=1 Rd=2 imm12=fff
        (0xf2a1, 0x0200, "subw r2, r1, #0"),     // plain op=01010 Rn=1 Rd=2 imm12=000
        (0xf6a1, 0x22bc, "subw r2, r1, #0xabc"), // plain op=01010 Rn=1 Rd=2 imm12=abc
        (0xf6a1, 0x72ff, "subw r2, r1, #0xfff"), // plain op=01010 Rn=1 Rd=2 imm12=fff
        (0xf240, 0x0200, "movw r2, #0"),         // op=00100 Rd=2 imm4:i:imm3:imm8=0000
        (0xf241, 0x2234, "movw r2, #0x1234"),    // op=00100 Rd=2 imm4:i:imm3:imm8=1234
        (0xf64f, 0x72ff, "movw r2, #0xffff"),    // op=00100 Rd=2 imm4:i:imm3:imm8=ffff
        (0xf2c0, 0x0200, "movt r2, #0"),         // op=01100 Rd=2 imm4:i:imm3:imm8=0000
        (0xf2c1, 0x2234, "movt r2, #0x1234"),    // op=01100 Rd=2 imm4:i:imm3:imm8=1234
        (0xf6cf, 0x72ff, "movt r2, #0xffff"),    // op=01100 Rd=2 imm4:i:imm3:imm8=ffff
        (0xf301, 0x0207, "ssat r2, #8, r1"),     // op=10000 Rn=1 Rd=2 sat_imm=7 imm5=0; sh=0
        (0xf301, 0x12c7, "ssat r2, #8, r1, lsl #7"), // op=10000 Rn=1 Rd=2 sat_imm=7 imm5=7; sh=0
        (0xf321, 0x12c7, "ssat r2, #8, r1, asr #7"), // op=10010 Rn=1 Rd=2 sat_imm=7 imm5=7; sh=1
        (0xf321, 0x0207, "ssat16 r2, #8, r1"),   // op=10010 Rn=1 Rd=2 sat_imm=7 imm5=0; sh=1
        (0xf381, 0x0207, "usat r2, #7, r1"),     // op=11000 Rn=1 Rd=2 sat_imm=7 imm5=0; sh=0
        (0xf381, 0x12c7, "usat r2, #7, r1, lsl #7"), // op=11000 Rn=1 Rd=2 sat_imm=7 imm5=7; sh=0
        (0xf3a1, 0x12c7, "usat r2, #7, r1, asr #7"), // op=11010 Rn=1 Rd=2 sat_imm=7 imm5=7; sh=1
        (0xf3a1, 0x0207, "usat16 r2, #7, r1"),   // op=11010 Rn=1 Rd=2 sat_imm=7 imm5=0; sh=1
        (0xf341, 0x1207, "sbfx r2, r1, #4, #8"), // op=10100 Rn=1 Rd=2 lsb=4 field=7
        (0xf3c1, 0x1207, "ubfx r2, r1, #4, #8"), // op=11100 Rn=1 Rd=2 lsb=4 field=7
        (0xf361, 0x120b, "bfi r2, r1, #4, #8"),  // op=10110 Rn=1 Rd=2 lsb=4 field=11
        (0xf36f, 0x120b, "bfc r2, #4, #8"),      // op=10110 Rn=15 Rd=2 lsb=4 field=11
    ]);
}
