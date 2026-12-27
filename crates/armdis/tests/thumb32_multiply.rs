// DDI 0406C.d A6.3 and A8 field tables. Halfwords are in memory order.
// LLVM output was a cross-check only: radix, expanded lists, CPSR masks,
// grouped addresses and operand-independent .w suffixes deliberately differ.
mod thumb32_common;
use thumb32_common::check;

#[test]
fn known_encodings() {
    check(&[
        (0xfb01, 0xf203, "mul.w r2, r1, r3"), // multiply op1=000 op2=00 Rn=1 Rd=2 Rm=3 Ra=15
        (0xfb01, 0x4203, "mla r2, r1, r3, r4"), // multiply op1=000 op2=00 Rn=1 Rd=2 Rm=3 Ra=4
        (0xfb01, 0x4213, "mls r2, r1, r3, r4"), // multiply op1=000 op2=01 Rn=1 Rd=2 Rm=3 Ra=4
        (0xfb11, 0xf203, "smulbb r2, r1, r3"), // multiply op1=001 op2=00 Rn=1 Rd=2 Rm=3 Ra=15
        (0xfb11, 0x4203, "smlabb r2, r1, r3, r4"), // multiply op1=001 op2=00 Rn=1 Rd=2 Rm=3 Ra=4
        (0xfb11, 0xf213, "smulbt r2, r1, r3"), // multiply op1=001 op2=01 Rn=1 Rd=2 Rm=3 Ra=15
        (0xfb11, 0x4213, "smlabt r2, r1, r3, r4"), // multiply op1=001 op2=01 Rn=1 Rd=2 Rm=3 Ra=4
        (0xfb11, 0xf223, "smultb r2, r1, r3"), // multiply op1=001 op2=10 Rn=1 Rd=2 Rm=3 Ra=15
        (0xfb11, 0x4223, "smlatb r2, r1, r3, r4"), // multiply op1=001 op2=10 Rn=1 Rd=2 Rm=3 Ra=4
        (0xfb11, 0xf233, "smultt r2, r1, r3"), // multiply op1=001 op2=11 Rn=1 Rd=2 Rm=3 Ra=15
        (0xfb11, 0x4233, "smlatt r2, r1, r3, r4"), // multiply op1=001 op2=11 Rn=1 Rd=2 Rm=3 Ra=4
        (0xfb21, 0xf203, "smuad r2, r1, r3"), // multiply op1=010 op2=00 Rn=1 Rd=2 Rm=3 Ra=15
        (0xfb21, 0x4203, "smlad r2, r1, r3, r4"), // multiply op1=010 op2=00 Rn=1 Rd=2 Rm=3 Ra=4
        (0xfb21, 0xf213, "smuadx r2, r1, r3"), // multiply op1=010 op2=01 Rn=1 Rd=2 Rm=3 Ra=15
        (0xfb21, 0x4213, "smladx r2, r1, r3, r4"), // multiply op1=010 op2=01 Rn=1 Rd=2 Rm=3 Ra=4
        (0xfb31, 0xf203, "smulwb r2, r1, r3"), // multiply op1=011 op2=00 Rn=1 Rd=2 Rm=3 Ra=15
        (0xfb31, 0x4203, "smlawb r2, r1, r3, r4"), // multiply op1=011 op2=00 Rn=1 Rd=2 Rm=3 Ra=4
        (0xfb31, 0xf213, "smulwt r2, r1, r3"), // multiply op1=011 op2=01 Rn=1 Rd=2 Rm=3 Ra=15
        (0xfb31, 0x4213, "smlawt r2, r1, r3, r4"), // multiply op1=011 op2=01 Rn=1 Rd=2 Rm=3 Ra=4
        (0xfb41, 0xf203, "smusd r2, r1, r3"), // multiply op1=100 op2=00 Rn=1 Rd=2 Rm=3 Ra=15
        (0xfb41, 0x4203, "smlsd r2, r1, r3, r4"), // multiply op1=100 op2=00 Rn=1 Rd=2 Rm=3 Ra=4
        (0xfb41, 0xf213, "smusdx r2, r1, r3"), // multiply op1=100 op2=01 Rn=1 Rd=2 Rm=3 Ra=15
        (0xfb41, 0x4213, "smlsdx r2, r1, r3, r4"), // multiply op1=100 op2=01 Rn=1 Rd=2 Rm=3 Ra=4
        (0xfb51, 0xf203, "smmul r2, r1, r3"), // multiply op1=101 op2=00 Rn=1 Rd=2 Rm=3 Ra=15
        (0xfb51, 0x4203, "smmla r2, r1, r3, r4"), // multiply op1=101 op2=00 Rn=1 Rd=2 Rm=3 Ra=4
        (0xfb51, 0xf213, "smmulr r2, r1, r3"), // multiply op1=101 op2=01 Rn=1 Rd=2 Rm=3 Ra=15
        (0xfb51, 0x4213, "smmlar r2, r1, r3, r4"), // multiply op1=101 op2=01 Rn=1 Rd=2 Rm=3 Ra=4
        (0xfb61, 0x4203, "smmls r2, r1, r3, r4"), // multiply op1=110 op2=00 Rn=1 Rd=2 Rm=3 Ra=4
        (0xfb61, 0x4213, "smmlsr r2, r1, r3, r4"), // multiply op1=110 op2=01 Rn=1 Rd=2 Rm=3 Ra=4
        (0xfb71, 0xf203, "usad8 r2, r1, r3"), // multiply op1=111 op2=00 Rn=1 Rd=2 Rm=3 Ra=15
        (0xfb71, 0x4203, "usada8 r2, r1, r3, r4"), // multiply op1=111 op2=00 Rn=1 Rd=2 Rm=3 Ra=4
        (0xfb81, 0x4203, "smull r4, r2, r1, r3"), // long op1=1000 op2=0000 RdLo=4 RdHi=2 Rn=1 Rm=3
        (0xfba1, 0x4203, "umull r4, r2, r1, r3"), // long op1=1010 op2=0000 RdLo=4 RdHi=2 Rn=1 Rm=3
        (0xfbc1, 0x4203, "smlal r4, r2, r1, r3"), // long op1=1100 op2=0000 RdLo=4 RdHi=2 Rn=1 Rm=3
        (0xfbe1, 0x4203, "umlal r4, r2, r1, r3"), // long op1=1110 op2=0000 RdLo=4 RdHi=2 Rn=1 Rm=3
        (0xfbe1, 0x4263, "umaal r4, r2, r1, r3"), // long op1=1110 op2=0110 RdLo=4 RdHi=2 Rn=1 Rm=3
        (0xfbc1, 0x4283, "smlalbb r4, r2, r1, r3"), // long op1=1100 op2=1000 RdLo=4 RdHi=2 Rn=1 Rm=3
        (0xfbc1, 0x4293, "smlalbt r4, r2, r1, r3"), // long op1=1100 op2=1001 RdLo=4 RdHi=2 Rn=1 Rm=3
        (0xfbc1, 0x42a3, "smlaltb r4, r2, r1, r3"), // long op1=1100 op2=1010 RdLo=4 RdHi=2 Rn=1 Rm=3
        (0xfbc1, 0x42b3, "smlaltt r4, r2, r1, r3"), // long op1=1100 op2=1011 RdLo=4 RdHi=2 Rn=1 Rm=3
        (0xfbc1, 0x42c3, "smlald r4, r2, r1, r3"), // long op1=1100 op2=1100 RdLo=4 RdHi=2 Rn=1 Rm=3
        (0xfbc1, 0x42d3, "smlaldx r4, r2, r1, r3"), // long op1=1100 op2=1101 RdLo=4 RdHi=2 Rn=1 Rm=3
        (0xfbd1, 0x42c3, "smlsld r4, r2, r1, r3"), // long op1=1101 op2=1100 RdLo=4 RdHi=2 Rn=1 Rm=3
        (0xfbd1, 0x42d3, "smlsldx r4, r2, r1, r3"), // long op1=1101 op2=1101 RdLo=4 RdHi=2 Rn=1 Rm=3
        (0xfb91, 0xf2f3, "sdiv r2, r1, r3"),        // divide op1=1001 op2=1111 Ra=15 Rn=1 Rd=2 Rm=3
        (0xfbb1, 0xf2f3, "udiv r2, r1, r3"),        // divide op1=1011 op2=1111 Ra=15 Rn=1 Rd=2 Rm=3
    ]);
}
