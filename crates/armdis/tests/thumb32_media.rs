// DDI 0406C.d A6.3 and A8 field tables. Halfwords are in memory order.
// LLVM output was a cross-check only: radix, expanded lists, CPSR masks,
// grouped addresses and operand-independent .w suffixes deliberately differ.
mod thumb32_common;
use thumb32_common::check;

#[test]
fn known_encodings() {
    check(&[
        (0xfa01, 0xf203, "lsl.w r2, r1, r3"), // register op1=0000 op2=0000 Rn=1 Rd=2 Rm=3
        (0xfa11, 0xf203, "lsls.w r2, r1, r3"), // register op1=0001 op2=0000 Rn=1 Rd=2 Rm=3
        (0xfa21, 0xf203, "lsr.w r2, r1, r3"), // register op1=0010 op2=0000 Rn=1 Rd=2 Rm=3
        (0xfa31, 0xf203, "lsrs.w r2, r1, r3"), // register op1=0011 op2=0000 Rn=1 Rd=2 Rm=3
        (0xfa41, 0xf203, "asr.w r2, r1, r3"), // register op1=0100 op2=0000 Rn=1 Rd=2 Rm=3
        (0xfa51, 0xf203, "asrs.w r2, r1, r3"), // register op1=0101 op2=0000 Rn=1 Rd=2 Rm=3
        (0xfa61, 0xf203, "ror.w r2, r1, r3"), // register op1=0110 op2=0000 Rn=1 Rd=2 Rm=3
        (0xfa71, 0xf203, "rors.w r2, r1, r3"), // register op1=0111 op2=0000 Rn=1 Rd=2 Rm=3
        (0xfa0f, 0xf283, "sxth.w r2, r3"),    // extend op1=0 op2=1000 Rn=15 Rd=2 Rm=3 rotate=0
        (0xfa0f, 0xf2b3, "sxth.w r2, r3, ror #0x18"), // extend op1=0 op2=1011 Rn=15 Rd=2 Rm=3 rotate=24
        (0xfa01, 0xf283, "sxtah r2, r1, r3"), // extend op1=0 op2=1000 Rn=1 Rd=2 Rm=3 rotate=0
        (0xfa01, 0xf2b3, "sxtah r2, r1, r3, ror #0x18"), // extend op1=0 op2=1011 Rn=1 Rd=2 Rm=3 rotate=24
        (0xfa1f, 0xf283, "uxth.w r2, r3"), // extend op1=1 op2=1000 Rn=15 Rd=2 Rm=3 rotate=0
        (0xfa1f, 0xf2b3, "uxth.w r2, r3, ror #0x18"), // extend op1=1 op2=1011 Rn=15 Rd=2 Rm=3 rotate=24
        (0xfa11, 0xf283, "uxtah r2, r1, r3"), // extend op1=1 op2=1000 Rn=1 Rd=2 Rm=3 rotate=0
        (0xfa11, 0xf2b3, "uxtah r2, r1, r3, ror #0x18"), // extend op1=1 op2=1011 Rn=1 Rd=2 Rm=3 rotate=24
        (0xfa2f, 0xf283, "sxtb16 r2, r3"), // extend op1=2 op2=1000 Rn=15 Rd=2 Rm=3 rotate=0
        (0xfa2f, 0xf2b3, "sxtb16 r2, r3, ror #0x18"), // extend op1=2 op2=1011 Rn=15 Rd=2 Rm=3 rotate=24
        (0xfa21, 0xf283, "sxtab16 r2, r1, r3"), // extend op1=2 op2=1000 Rn=1 Rd=2 Rm=3 rotate=0
        (0xfa21, 0xf2b3, "sxtab16 r2, r1, r3, ror #0x18"), // extend op1=2 op2=1011 Rn=1 Rd=2 Rm=3 rotate=24
        (0xfa3f, 0xf283, "uxtb16 r2, r3"), // extend op1=3 op2=1000 Rn=15 Rd=2 Rm=3 rotate=0
        (0xfa3f, 0xf2b3, "uxtb16 r2, r3, ror #0x18"), // extend op1=3 op2=1011 Rn=15 Rd=2 Rm=3 rotate=24
        (0xfa31, 0xf283, "uxtab16 r2, r1, r3"), // extend op1=3 op2=1000 Rn=1 Rd=2 Rm=3 rotate=0
        (0xfa31, 0xf2b3, "uxtab16 r2, r1, r3, ror #0x18"), // extend op1=3 op2=1011 Rn=1 Rd=2 Rm=3 rotate=24
        (0xfa4f, 0xf283, "sxtb.w r2, r3"), // extend op1=4 op2=1000 Rn=15 Rd=2 Rm=3 rotate=0
        (0xfa4f, 0xf2b3, "sxtb.w r2, r3, ror #0x18"), // extend op1=4 op2=1011 Rn=15 Rd=2 Rm=3 rotate=24
        (0xfa41, 0xf283, "sxtab r2, r1, r3"), // extend op1=4 op2=1000 Rn=1 Rd=2 Rm=3 rotate=0
        (0xfa41, 0xf2b3, "sxtab r2, r1, r3, ror #0x18"), // extend op1=4 op2=1011 Rn=1 Rd=2 Rm=3 rotate=24
        (0xfa5f, 0xf283, "uxtb.w r2, r3"), // extend op1=5 op2=1000 Rn=15 Rd=2 Rm=3 rotate=0
        (0xfa5f, 0xf2b3, "uxtb.w r2, r3, ror #0x18"), // extend op1=5 op2=1011 Rn=15 Rd=2 Rm=3 rotate=24
        (0xfa51, 0xf283, "uxtab r2, r1, r3"), // extend op1=5 op2=1000 Rn=1 Rd=2 Rm=3 rotate=0
        (0xfa51, 0xf2b3, "uxtab r2, r1, r3, ror #0x18"), // extend op1=5 op2=1011 Rn=1 Rd=2 Rm=3 rotate=24
        (0xfa81, 0xf203, "sadd8 r2, r1, r3"), // parallel op1=1000 op2=0000 Rn=1 Rd=2 Rm=3
        (0xfa81, 0xf213, "qadd8 r2, r1, r3"), // parallel op1=1000 op2=0001 Rn=1 Rd=2 Rm=3
        (0xfa81, 0xf223, "shadd8 r2, r1, r3"), // parallel op1=1000 op2=0010 Rn=1 Rd=2 Rm=3
        (0xfa81, 0xf243, "uadd8 r2, r1, r3"), // parallel op1=1000 op2=0100 Rn=1 Rd=2 Rm=3
        (0xfa81, 0xf253, "uqadd8 r2, r1, r3"), // parallel op1=1000 op2=0101 Rn=1 Rd=2 Rm=3
        (0xfa81, 0xf263, "uhadd8 r2, r1, r3"), // parallel op1=1000 op2=0110 Rn=1 Rd=2 Rm=3
        (0xfa91, 0xf203, "sadd16 r2, r1, r3"), // parallel op1=1001 op2=0000 Rn=1 Rd=2 Rm=3
        (0xfa91, 0xf213, "qadd16 r2, r1, r3"), // parallel op1=1001 op2=0001 Rn=1 Rd=2 Rm=3
        (0xfa91, 0xf223, "shadd16 r2, r1, r3"), // parallel op1=1001 op2=0010 Rn=1 Rd=2 Rm=3
        (0xfa91, 0xf243, "uadd16 r2, r1, r3"), // parallel op1=1001 op2=0100 Rn=1 Rd=2 Rm=3
        (0xfa91, 0xf253, "uqadd16 r2, r1, r3"), // parallel op1=1001 op2=0101 Rn=1 Rd=2 Rm=3
        (0xfa91, 0xf263, "uhadd16 r2, r1, r3"), // parallel op1=1001 op2=0110 Rn=1 Rd=2 Rm=3
        (0xfaa1, 0xf203, "sasx r2, r1, r3"),  // parallel op1=1010 op2=0000 Rn=1 Rd=2 Rm=3
        (0xfaa1, 0xf213, "qasx r2, r1, r3"),  // parallel op1=1010 op2=0001 Rn=1 Rd=2 Rm=3
        (0xfaa1, 0xf223, "shasx r2, r1, r3"), // parallel op1=1010 op2=0010 Rn=1 Rd=2 Rm=3
        (0xfaa1, 0xf243, "uasx r2, r1, r3"),  // parallel op1=1010 op2=0100 Rn=1 Rd=2 Rm=3
        (0xfaa1, 0xf253, "uqasx r2, r1, r3"), // parallel op1=1010 op2=0101 Rn=1 Rd=2 Rm=3
        (0xfaa1, 0xf263, "uhasx r2, r1, r3"), // parallel op1=1010 op2=0110 Rn=1 Rd=2 Rm=3
        (0xfac1, 0xf203, "ssub8 r2, r1, r3"), // parallel op1=1100 op2=0000 Rn=1 Rd=2 Rm=3
        (0xfac1, 0xf213, "qsub8 r2, r1, r3"), // parallel op1=1100 op2=0001 Rn=1 Rd=2 Rm=3
        (0xfac1, 0xf223, "shsub8 r2, r1, r3"), // parallel op1=1100 op2=0010 Rn=1 Rd=2 Rm=3
        (0xfac1, 0xf243, "usub8 r2, r1, r3"), // parallel op1=1100 op2=0100 Rn=1 Rd=2 Rm=3
        (0xfac1, 0xf253, "uqsub8 r2, r1, r3"), // parallel op1=1100 op2=0101 Rn=1 Rd=2 Rm=3
        (0xfac1, 0xf263, "uhsub8 r2, r1, r3"), // parallel op1=1100 op2=0110 Rn=1 Rd=2 Rm=3
        (0xfad1, 0xf203, "ssub16 r2, r1, r3"), // parallel op1=1101 op2=0000 Rn=1 Rd=2 Rm=3
        (0xfad1, 0xf213, "qsub16 r2, r1, r3"), // parallel op1=1101 op2=0001 Rn=1 Rd=2 Rm=3
        (0xfad1, 0xf223, "shsub16 r2, r1, r3"), // parallel op1=1101 op2=0010 Rn=1 Rd=2 Rm=3
        (0xfad1, 0xf243, "usub16 r2, r1, r3"), // parallel op1=1101 op2=0100 Rn=1 Rd=2 Rm=3
        (0xfad1, 0xf253, "uqsub16 r2, r1, r3"), // parallel op1=1101 op2=0101 Rn=1 Rd=2 Rm=3
        (0xfad1, 0xf263, "uhsub16 r2, r1, r3"), // parallel op1=1101 op2=0110 Rn=1 Rd=2 Rm=3
        (0xfae1, 0xf203, "ssax r2, r1, r3"),  // parallel op1=1110 op2=0000 Rn=1 Rd=2 Rm=3
        (0xfae1, 0xf213, "qsax r2, r1, r3"),  // parallel op1=1110 op2=0001 Rn=1 Rd=2 Rm=3
        (0xfae1, 0xf223, "shsax r2, r1, r3"), // parallel op1=1110 op2=0010 Rn=1 Rd=2 Rm=3
        (0xfae1, 0xf243, "usax r2, r1, r3"),  // parallel op1=1110 op2=0100 Rn=1 Rd=2 Rm=3
        (0xfae1, 0xf253, "uqsax r2, r1, r3"), // parallel op1=1110 op2=0101 Rn=1 Rd=2 Rm=3
        (0xfae1, 0xf263, "uhsax r2, r1, r3"), // parallel op1=1110 op2=0110 Rn=1 Rd=2 Rm=3
        (0xfa81, 0xf283, "qadd r2, r3, r1"),  // misc op1=1000 op2=1000 Rn=1 Rd=2 Rm=3
        (0xfa81, 0xf293, "qdadd r2, r3, r1"), // misc op1=1000 op2=1001 Rn=1 Rd=2 Rm=3
        (0xfa81, 0xf2a3, "qsub r2, r3, r1"),  // misc op1=1000 op2=1010 Rn=1 Rd=2 Rm=3
        (0xfa81, 0xf2b3, "qdsub r2, r3, r1"), // misc op1=1000 op2=1011 Rn=1 Rd=2 Rm=3
        (0xfa93, 0xf283, "rev.w r2, r3"),     // op1=1001 op2=1000 Rn=Rm=3 Rd=2
        (0xfa93, 0xf293, "rev16.w r2, r3"),   // op1=1001 op2=1001 Rn=Rm=3 Rd=2
        (0xfa93, 0xf2a3, "rbit r2, r3"),      // op1=1001 op2=1010 Rn=Rm=3 Rd=2
        (0xfa93, 0xf2b3, "revsh.w r2, r3"),   // op1=1001 op2=1011 Rn=Rm=3 Rd=2
        (0xfaa1, 0xf283, "sel r2, r1, r3"),   // op1=1010 op2=1000 Rn=1 Rd=2 Rm=3
        (0xfab3, 0xf283, "clz r2, r3"),       // op1=1011 op2=1000 Rn=Rm=3 Rd=2
    ]);
}
