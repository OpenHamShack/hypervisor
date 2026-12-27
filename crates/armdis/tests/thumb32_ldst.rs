// DDI 0406C.d A6.3 and A8 field tables. Halfwords are in memory order.
// LLVM output was a cross-check only: radix, expanded lists, CPSR masks,
// grouped addresses and operand-independent .w suffixes deliberately differ.
mod thumb32_common;
use thumb32_common::check;

#[test]
fn known_encodings() {
    check(&[
        (0xf881, 0x2abc, "strb.w r2, [r1, #0xabc]"), // op=00000 Rn=1 Rt=2 U=1 imm12=abc
        (0xf801, 0x2023, "strb.w r2, [r1, r3, lsl #2]"), // op=00000 Rn=1 Rt=2 op2=000000 imm2=2 Rm=3
        (0xf801, 0x2c07, "strb.w r2, [r1, #-7]"),        // op=00000 Rn=1 Rt=2 P=1 U=0 W=0 imm8=7
        (0xf801, 0x2f07, "strb.w r2, [r1, #7]!"),        // op=00000 Rn=1 Rt=2 P=1 U=1 W=1 imm8=7
        (0xf801, 0x2b07, "strb.w r2, [r1], #7"),         // op=00000 Rn=1 Rt=2 P=0 U=1 W=1 imm8=7
        (0xf801, 0x2e07, "strbt r2, [r1, #7]"), // op=00000 Rn=1 Rt=2 P=1 U=1 W=0 imm8=7; unprivileged
        (0xf891, 0x2abc, "ldrb.w r2, [r1, #0xabc]"), // op=00001 Rn=1 Rt=2 U=1 imm12=abc
        (0xf811, 0x2023, "ldrb.w r2, [r1, r3, lsl #2]"), // op=00001 Rn=1 Rt=2 op2=000000 imm2=2 Rm=3
        (0xf811, 0x2c07, "ldrb.w r2, [r1, #-7]"),        // op=00001 Rn=1 Rt=2 P=1 U=0 W=0 imm8=7
        (0xf811, 0x2f07, "ldrb.w r2, [r1, #7]!"),        // op=00001 Rn=1 Rt=2 P=1 U=1 W=1 imm8=7
        (0xf811, 0x2b07, "ldrb.w r2, [r1], #7"),         // op=00001 Rn=1 Rt=2 P=0 U=1 W=1 imm8=7
        (0xf811, 0x2e07, "ldrbt r2, [r1, #7]"), // op=00001 Rn=1 Rt=2 P=1 U=1 W=0 imm8=7; unprivileged
        (0xf8a1, 0x2abc, "strh.w r2, [r1, #0xabc]"), // op=00010 Rn=1 Rt=2 U=1 imm12=abc
        (0xf821, 0x2023, "strh.w r2, [r1, r3, lsl #2]"), // op=00010 Rn=1 Rt=2 op2=000000 imm2=2 Rm=3
        (0xf821, 0x2c07, "strh.w r2, [r1, #-7]"),        // op=00010 Rn=1 Rt=2 P=1 U=0 W=0 imm8=7
        (0xf821, 0x2f07, "strh.w r2, [r1, #7]!"),        // op=00010 Rn=1 Rt=2 P=1 U=1 W=1 imm8=7
        (0xf821, 0x2b07, "strh.w r2, [r1], #7"),         // op=00010 Rn=1 Rt=2 P=0 U=1 W=1 imm8=7
        (0xf821, 0x2e07, "strht r2, [r1, #7]"), // op=00010 Rn=1 Rt=2 P=1 U=1 W=0 imm8=7; unprivileged
        (0xf8b1, 0x2abc, "ldrh.w r2, [r1, #0xabc]"), // op=00011 Rn=1 Rt=2 U=1 imm12=abc
        (0xf831, 0x2023, "ldrh.w r2, [r1, r3, lsl #2]"), // op=00011 Rn=1 Rt=2 op2=000000 imm2=2 Rm=3
        (0xf831, 0x2c07, "ldrh.w r2, [r1, #-7]"),        // op=00011 Rn=1 Rt=2 P=1 U=0 W=0 imm8=7
        (0xf831, 0x2f07, "ldrh.w r2, [r1, #7]!"),        // op=00011 Rn=1 Rt=2 P=1 U=1 W=1 imm8=7
        (0xf831, 0x2b07, "ldrh.w r2, [r1], #7"),         // op=00011 Rn=1 Rt=2 P=0 U=1 W=1 imm8=7
        (0xf831, 0x2e07, "ldrht r2, [r1, #7]"), // op=00011 Rn=1 Rt=2 P=1 U=1 W=0 imm8=7; unprivileged
        (0xf8c1, 0x2abc, "str.w r2, [r1, #0xabc]"), // op=00100 Rn=1 Rt=2 U=1 imm12=abc
        (0xf841, 0x2023, "str.w r2, [r1, r3, lsl #2]"), // op=00100 Rn=1 Rt=2 op2=000000 imm2=2 Rm=3
        (0xf841, 0x2c07, "str.w r2, [r1, #-7]"), // op=00100 Rn=1 Rt=2 P=1 U=0 W=0 imm8=7
        (0xf841, 0x2f07, "str.w r2, [r1, #7]!"), // op=00100 Rn=1 Rt=2 P=1 U=1 W=1 imm8=7
        (0xf841, 0x2b07, "str.w r2, [r1], #7"), // op=00100 Rn=1 Rt=2 P=0 U=1 W=1 imm8=7
        (0xf841, 0x2e07, "strt r2, [r1, #7]"), // op=00100 Rn=1 Rt=2 P=1 U=1 W=0 imm8=7; unprivileged
        (0xf8d1, 0x2abc, "ldr.w r2, [r1, #0xabc]"), // op=00101 Rn=1 Rt=2 U=1 imm12=abc
        (0xf851, 0x2023, "ldr.w r2, [r1, r3, lsl #2]"), // op=00101 Rn=1 Rt=2 op2=000000 imm2=2 Rm=3
        (0xf851, 0x2c07, "ldr.w r2, [r1, #-7]"), // op=00101 Rn=1 Rt=2 P=1 U=0 W=0 imm8=7
        (0xf851, 0x2f07, "ldr.w r2, [r1, #7]!"), // op=00101 Rn=1 Rt=2 P=1 U=1 W=1 imm8=7
        (0xf851, 0x2b07, "ldr.w r2, [r1], #7"), // op=00101 Rn=1 Rt=2 P=0 U=1 W=1 imm8=7
        (0xf851, 0x2e07, "ldrt r2, [r1, #7]"), // op=00101 Rn=1 Rt=2 P=1 U=1 W=0 imm8=7; unprivileged
        (0xf991, 0x2abc, "ldrsb.w r2, [r1, #0xabc]"), // op=10001 Rn=1 Rt=2 U=1 imm12=abc
        (0xf911, 0x2023, "ldrsb.w r2, [r1, r3, lsl #2]"), // op=10001 Rn=1 Rt=2 op2=000000 imm2=2 Rm=3
        (0xf911, 0x2c07, "ldrsb.w r2, [r1, #-7]"),        // op=10001 Rn=1 Rt=2 P=1 U=0 W=0 imm8=7
        (0xf911, 0x2f07, "ldrsb.w r2, [r1, #7]!"),        // op=10001 Rn=1 Rt=2 P=1 U=1 W=1 imm8=7
        (0xf911, 0x2b07, "ldrsb.w r2, [r1], #7"),         // op=10001 Rn=1 Rt=2 P=0 U=1 W=1 imm8=7
        (0xf911, 0x2e07, "ldrsbt r2, [r1, #7]"), // op=10001 Rn=1 Rt=2 P=1 U=1 W=0 imm8=7; unprivileged
        (0xf9b1, 0x2abc, "ldrsh.w r2, [r1, #0xabc]"), // op=10011 Rn=1 Rt=2 U=1 imm12=abc
        (0xf931, 0x2023, "ldrsh.w r2, [r1, r3, lsl #2]"), // op=10011 Rn=1 Rt=2 op2=000000 imm2=2 Rm=3
        (0xf931, 0x2c07, "ldrsh.w r2, [r1, #-7]"),        // op=10011 Rn=1 Rt=2 P=1 U=0 W=0 imm8=7
        (0xf931, 0x2f07, "ldrsh.w r2, [r1, #7]!"),        // op=10011 Rn=1 Rt=2 P=1 U=1 W=1 imm8=7
        (0xf931, 0x2b07, "ldrsh.w r2, [r1], #7"),         // op=10011 Rn=1 Rt=2 P=0 U=1 W=1 imm8=7
        (0xf931, 0x2e07, "ldrsht r2, [r1, #7]"), // op=10011 Rn=1 Rt=2 P=1 U=1 W=0 imm8=7; unprivileged
        (0xf891, 0xf007, "pld [r1, #7]"),        // op=00001 Rt=15 Rn=1 addressing=0; prefetch alias
        (0xf811, 0xfc07, "pld [r1, #-7]"),       // op=00001 Rt=15 Rn=1 addressing=1; prefetch alias
        (0xf811, 0xf023, "pld [r1, r3, lsl #2]"), // op=00001 Rt=15 Rn=1 addressing=2; prefetch alias
        (0xf8b1, 0xf007, "pldw [r1, #7]"), // op=00011 Rt=15 Rn=1 addressing=0; prefetch alias
        (0xf831, 0xfc07, "pldw [r1, #-7]"), // op=00011 Rt=15 Rn=1 addressing=1; prefetch alias
        (0xf831, 0xf023, "pldw [r1, r3, lsl #2]"), // op=00011 Rt=15 Rn=1 addressing=2; prefetch alias
        (0xf991, 0xf007, "pli [r1, #7]"), // op=10001 Rt=15 Rn=1 addressing=0; prefetch alias
        (0xf911, 0xfc07, "pli [r1, #-7]"), // op=10001 Rt=15 Rn=1 addressing=1; prefetch alias
        (0xf911, 0xf023, "pli [r1, r3, lsl #2]"), // op=10001 Rt=15 Rn=1 addressing=2; prefetch alias
        (0xe9c1, 0x2304, "strd r2, r3, [r1, #0x10]"), // P=1 U=1 W=0 L=0 Rn=1 Rt=2 Rt2=3 imm8=4 scaled4
        (0xe941, 0x2304, "strd r2, r3, [r1, #-0x10]"), // P=1 U=0 W=0 L=0 Rn=1 Rt=2 Rt2=3 imm8=4 scaled4
        (0xe9e1, 0x2304, "strd r2, r3, [r1, #0x10]!"), // P=1 U=1 W=1 L=0 Rn=1 Rt=2 Rt2=3 imm8=4 scaled4
        (0xe8e1, 0x2304, "strd r2, r3, [r1], #0x10"), // P=0 U=1 W=1 L=0 Rn=1 Rt=2 Rt2=3 imm8=4 scaled4
        (0xe861, 0x2304, "strd r2, r3, [r1], #-0x10"), // P=0 U=0 W=1 L=0 Rn=1 Rt=2 Rt2=3 imm8=4 scaled4
        (0xe9d1, 0x2304, "ldrd r2, r3, [r1, #0x10]"), // P=1 U=1 W=0 L=1 Rn=1 Rt=2 Rt2=3 imm8=4 scaled4
        (0xe951, 0x2304, "ldrd r2, r3, [r1, #-0x10]"), // P=1 U=0 W=0 L=1 Rn=1 Rt=2 Rt2=3 imm8=4 scaled4
        (0xe9f1, 0x2304, "ldrd r2, r3, [r1, #0x10]!"), // P=1 U=1 W=1 L=1 Rn=1 Rt=2 Rt2=3 imm8=4 scaled4
        (0xe8f1, 0x2304, "ldrd r2, r3, [r1], #0x10"), // P=0 U=1 W=1 L=1 Rn=1 Rt=2 Rt2=3 imm8=4 scaled4
        (0xe871, 0x2304, "ldrd r2, r3, [r1], #-0x10"), // P=0 U=0 W=1 L=1 Rn=1 Rt=2 Rt2=3 imm8=4 scaled4
        (0xe851, 0x2f04, "ldrex r2, [r1, #0x10]"),     // op1=00 op2=01 Rn=1 Rt=2 fixed=F imm8=4
        (0xe841, 0x2404, "strex r4, r2, [r1, #0x10]"), // op1=00 op2=00 Rn=1 Rt=2 Rd=4 imm8=4
        (0xe8c1, 0x2f44, "strexb r4, r2, [r1]"), // op1=01 op2=0 Rn=1 Rt=2 Rt2=15 op3=0100 Rd=4
        (0xe8d1, 0x2f4f, "ldrexb r2, [r1]"),     // op1=01 op2=1 Rn=1 Rt=2 Rt2=15 op3=0100 Rd=15
        (0xe8c1, 0x2f54, "strexh r4, r2, [r1]"), // op1=01 op2=0 Rn=1 Rt=2 Rt2=15 op3=0101 Rd=4
        (0xe8d1, 0x2f5f, "ldrexh r2, [r1]"),     // op1=01 op2=1 Rn=1 Rt=2 Rt2=15 op3=0101 Rd=15
        (0xe8c1, 0x2374, "strexd r4, r2, r3, [r1]"), // op1=01 op2=0 Rn=1 Rt=2 Rt2=3 op3=0111 Rd=4
        (0xe8d1, 0x237f, "ldrexd r2, r3, [r1]"), // op1=01 op2=1 Rn=1 Rt=2 Rt2=3 op3=0111 Rd=15
        (0xe881, 0x0030, "stmia.w r1, {r4, r5}"), // multiple op=01 W=0 L=0 Rn=1 list=0030
        (0xe8a1, 0x0030, "stmia.w r1!, {r4, r5}"), // multiple op=01 W=1 L=0 Rn=1 list=0030
        (0xe891, 0x0030, "ldmia.w r1, {r4, r5}"), // multiple op=01 W=0 L=1 Rn=1 list=0030
        (0xe8b1, 0x0030, "ldmia.w r1!, {r4, r5}"), // multiple op=01 W=1 L=1 Rn=1 list=0030
        (0xe901, 0x0030, "stmdb r1, {r4, r5}"),  // multiple op=10 W=0 L=0 Rn=1 list=0030
        (0xe921, 0x0030, "stmdb r1!, {r4, r5}"), // multiple op=10 W=1 L=0 Rn=1 list=0030
        (0xe911, 0x0030, "ldmdb r1, {r4, r5}"),  // multiple op=10 W=0 L=1 Rn=1 list=0030
        (0xe931, 0x0030, "ldmdb r1!, {r4, r5}"), // multiple op=10 W=1 L=1 Rn=1 list=0030
        (0xe92d, 0x4030, "push.w {r4, r5, lr}"), // op=10 L=0 W=1 Rn=SP list=4030
        (0xe8bd, 0x0030, "pop.w {r4, r5}"),      // op=01 L=1 W=1 Rn=SP list=0030
        (0xf84d, 0x2d04, "push.w {r2}"),         // STR P=1 U=0 W=1 Rn=SP Rt=2 imm8=4
        (0xf85d, 0x2b04, "pop.w {r2}"),          // LDR P=0 U=1 W=1 Rn=SP Rt=2 imm8=4
    ]);
}
