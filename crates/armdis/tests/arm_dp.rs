use Flow::{Exception, Indirect, Next, Return};
use armdis::{Flow, Mode, decode};

// Hand-derived from DDI 0406C.d A5.2 and the named A8.8 entries. Tuples
// include address/flow/target even when a class cannot produce a target.
// LLVM's immediate radix varies by instruction, and it uses hs/lo rather
// than cs/cc. We print evaluated u32 modified immediates, even if LLVM keeps
// the encoded rotate (e3a00f01) or prints a signed value (e3a00102/e3a004ff).
type Case = (u32, u32, &'static str, Flow, Option<u32>);
fn check(cases: &[Case]) {
    for &(word, addr, text, flow, target) in cases {
        let i = decode(&word.to_le_bytes(), addr, Mode::Arm);
        assert!(!i.undefined, "{word:08x}: {}", i.text);
        assert_eq!((i.len, i.cond), (4, (word >> 28) as u8), "{word:08x}");
        assert_eq!(i.text.as_str(), text, "{word:08x}");
        assert_eq!((i.flow, i.target), (flow, target), "{word:08x}");
    }
}

#[test]
fn immediate_alu_and_conditions() {
    check(&[
        (0xe2010007, 0x1000, "and r0, r1, #7", Next, None), // I=1 op=0 S=0 Rn=1 Rd=0 rot=0 imm8=7
        (0xe2210009, 0x1000, "eor r0, r1, #9", Next, None), // I=1 op=1 Rn=1 Rd=0 imm8=9
        (0xe241000a, 0x1000, "sub r0, r1, #0xa", Next, None), // I=1 op=2 imm8=10
        (0xe2610010, 0x1000, "rsb r0, r1, #0x10", Next, None), // I=1 op=3 imm8=16
        (0xe2810001, 0x1000, "add r0, r1, #1", Next, None), // I=1 op=4 imm8=1
        (0xe2a10001, 0x1000, "adc r0, r1, #1", Next, None), // I=1 op=5 imm8=1
        (0xe2c10001, 0x1000, "sbc r0, r1, #1", Next, None), // I=1 op=6 imm8=1
        (0xe2e10001, 0x1000, "rsc r0, r1, #1", Next, None), // I=1 op=7 imm8=1
        (0xe3110001, 0x1000, "tst r1, #1", Next, None),     // I=1 op=8 S=1 Rd=0
        (0xe3310001, 0x1000, "teq r1, #1", Next, None),     // I=1 op=9 S=1 Rd=0
        (0xe3510001, 0x1000, "cmp r1, #1", Next, None),     // I=1 op=10 S=1 Rd=0
        (0xe3710001, 0x1000, "cmn r1, #1", Next, None),     // I=1 op=11 S=1 Rd=0
        (0xe3810001, 0x1000, "orr r0, r1, #1", Next, None), // I=1 op=12 S=0
        (0xe3a00000, 0x1000, "mov r0, #0", Next, None),     // I=1 op=13 Rn=0 imm8=0
        (0xe3c100ff, 0x1000, "bic r0, r1, #0xff", Next, None), // I=1 op=14 imm8=255
        (0xe3e000ff, 0x1000, "mvn r0, #0xff", Next, None),  // I=1 op=15 Rn=0 imm8=255
        (0xe3a00102, 0x1000, "mov r0, #0x80000000", Next, None), // rot=1: ROR(2,2)
        (0xe3a004ff, 0x1000, "mov r0, #0xff000000", Next, None), // rot=4: ROR(255,8)
        (0xe3a00801, 0x1000, "mov r0, #0x10000", Next, None), // rot=8: ROR(1,16)
        (0xe3a00f01, 0x1000, "mov r0, #4", Next, None),     // rot=15: ROR(1,30)
        (0x02910001, 0x1000, "addseq r0, r1, #1", Next, None), // cond=0 op=4 S=1
        (0x12810001, 0x1000, "addne r0, r1, #1", Next, None), // cond=1
        (0x22810001, 0x1000, "addcs r0, r1, #1", Next, None), // cond=2
        (0x32810001, 0x1000, "addcc r0, r1, #1", Next, None), // cond=3
        (0x42810001, 0x1000, "addmi r0, r1, #1", Next, None), // cond=4
        (0x52810001, 0x1000, "addpl r0, r1, #1", Next, None), // cond=5
        (0x62810001, 0x1000, "addvs r0, r1, #1", Next, None), // cond=6
        (0x72810001, 0x1000, "addvc r0, r1, #1", Next, None), // cond=7
        (0x82810001, 0x1000, "addhi r0, r1, #1", Next, None), // cond=8
        (0x92810001, 0x1000, "addls r0, r1, #1", Next, None), // cond=9
        (0xa2810001, 0x1000, "addge r0, r1, #1", Next, None), // cond=10
        (0xb2810001, 0x1000, "addlt r0, r1, #1", Next, None), // cond=11
        (0xc2810001, 0x1000, "addgt r0, r1, #1", Next, None), // cond=12
        (0xd2810001, 0x1000, "addle r0, r1, #1", Next, None), // cond=13
        (0xe24ff004, 0x1000, "sub pc, pc, #4", Indirect, None), // op=2 Rn=Rd=15 S=0
        (0xe25ef004, 0x1000, "subs pc, lr, #4", Exception, None), // op=2 Rn=14 Rd=15 S=1
        (0xe28f0020, 0x1000, "add r0, pc, #0x20", Next, None), // op=4 Rn=15: retain ADD, not ADR
        (0xe3a0f001, 0x1000, "mov pc, #1", Indirect, None), // op=13 Rd=15 S=0
    ]);
}

#[test]
fn register_alu_and_barrel_shifter() {
    check(&[
        (0xe0010002, 0, "and r0, r1, r2", Next, None), // I=0 op=0 Rn=1 Rd=0 Rm=2 LSL=0
        (0xe0210002, 0, "eor r0, r1, r2", Next, None), // op=1
        (0xe0410002, 0, "sub r0, r1, r2", Next, None), // op=2
        (0xe0610002, 0, "rsb r0, r1, r2", Next, None), // op=3
        (0xe0810002, 0, "add r0, r1, r2", Next, None), // op=4
        (0xe0a10002, 0, "adc r0, r1, r2", Next, None), // op=5
        (0xe0c10002, 0, "sbc r0, r1, r2", Next, None), // op=6
        (0xe0e10002, 0, "rsc r0, r1, r2", Next, None), // op=7
        (0xe1110002, 0, "tst r1, r2", Next, None),     // op=8 S=1
        (0xe1310002, 0, "teq r1, r2", Next, None),     // op=9 S=1
        (0xe1510002, 0, "cmp r1, r2", Next, None),     // op=10 S=1
        (0xe1710002, 0, "cmn r1, r2", Next, None),     // op=11 S=1
        (0xe1810002, 0, "orr r0, r1, r2", Next, None), // op=12
        (0xe1a00002, 0, "mov r0, r2", Next, None),     // op=13 LSL=0
        (0xe1c10002, 0, "bic r0, r1, r2", Next, None), // op=14
        (0xe1e00002, 0, "mvn r0, r2", Next, None),     // op=15
        (0xe0810102, 0, "add r0, r1, r2, lsl #2", Next, None), // type=00 imm5=2
        (0xe0810022, 0, "add r0, r1, r2, lsr #0x20", Next, None), // type=01 imm5=0 means32
        (0xe0810042, 0, "add r0, r1, r2, asr #0x20", Next, None), // type=10 imm5=0 means32
        (0xe0810062, 0, "add r0, r1, r2, rrx", Next, None), // type=11 imm5=0
        (0xe0810fe2, 0, "add r0, r1, r2, ror #0x1f", Next, None), // type=11 imm5=31
        (0xe0810312, 0, "add r0, r1, r2, lsl r3", Next, None), // bit4=1 Rs=3 type=00
        (0xe0810332, 0, "add r0, r1, r2, lsr r3", Next, None), // bit4=1 Rs=3 type=01
        (0xe0810352, 0, "add r0, r1, r2, asr r3", Next, None), // bit4=1 Rs=3 type=10
        (0xe0810372, 0, "add r0, r1, r2, ror r3", Next, None), // bit4=1 Rs=3 type=11
        (0xe1a00101, 0, "lsl r0, r1, #2", Next, None), // MOV type=00 imm5=2
        (0xe1b00101, 0, "lsls r0, r1, #2", Next, None), // MOV S=1 type=00 imm5=2
        (0xe1a00021, 0, "lsr r0, r1, #0x20", Next, None), // MOV type=01 imm5=0
        (0xe1a00041, 0, "asr r0, r1, #0x20", Next, None), // MOV type=10 imm5=0
        (0xe1a00061, 0, "rrx r0, r1", Next, None),     // MOV type=11 imm5=0
        (0xe1a00461, 0, "ror r0, r1, #8", Next, None), // MOV type=11 imm5=8
        (0xe1a00211, 0, "lsl r0, r1, r2", Next, None), // MOV bit4=1 Rs=2 type=00
        (0xe1a00231, 0, "lsr r0, r1, r2", Next, None), // MOV bit4=1 Rs=2 type=01
        (0xe1a00251, 0, "asr r0, r1, r2", Next, None), // MOV bit4=1 Rs=2 type=10
        (0xe1a00271, 0, "ror r0, r1, r2", Next, None), // MOV bit4=1 Rs=2 type=11
        (0x01b00271, 0, "rorseq r0, r1, r2", Next, None), // cond=0 MOV S=1 Rs=2 type=11
        (0xe1a0f00e, 0, "mov pc, lr", Return, None),   // MOV Rd=15 Rm=14 LSL=0
        (0x11a0f00e, 0, "movne pc, lr", Return, None), // cond=1 MOV pc,lr
        (0xe1b0f00e, 0, "movs pc, lr", Exception, None), // MOV S=1 pc,lr
        (0xe1a0f000, 0, "mov pc, r0", Indirect, None), // MOV Rd=15 Rm=0
        (0xe1a00000, 0, "mov r0, r0", Next, None),     // MOV Rd=Rm=0: not architectural NOP
        (0xe1a0d00e, 0, "mov sp, lr", Next, None),     // MOV Rd=13 Rm=14
        (0xe320f000, 0, "nop", Next, None),            // hint op=0, imm8=0
        (0x0320f000, 0, "nopeq", Next, None),          // hint cond=0
    ]);
}

#[test]
fn wide_moves_and_miscellaneous() {
    check(&[
        (0xe3000000, 0, "movw r0, #0", Next, None), // MOVW imm4=0 imm12=0 Rd=0
        (0xe30a0bcd, 0, "movw r0, #0xabcd", Next, None), // MOVW imm4=a imm12=bcd
        (0xe34a0bcd, 0, "movt r0, #0xabcd", Next, None), // MOVT imm4=a imm12=bcd
        (0x1301d234, 0, "movwne sp, #0x1234", Next, None), // cond=1 Rd=13 imm4=1 imm12=234
        (0xe34fefff, 0, "movt lr, #0xffff", Next, None), // Rd=14 imm4=f imm12=fff
        (0xe16f0f11, 0, "clz r0, r1", Next, None),  // CLZ Rd=0 Rm=1
        (0x116fcf1e, 0, "clzne r12, lr", Next, None), // cond=1 Rd=12 Rm=14
        (0xe1020051, 0, "qadd r0, r1, r2", Next, None), // op=00 Rd=0 Rm=1 Rn=2
        (0xe1220051, 0, "qsub r0, r1, r2", Next, None), // op=01
        (0xe1420051, 0, "qdadd r0, r1, r2", Next, None), // op=10
        (0xe1620051, 0, "qdsub r0, r1, r2", Next, None), // op=11
    ]);
}

#[test]
fn multiply_and_accumulate() {
    check(&[
        (0xe0000291, 0, "mul r0, r1, r2", Next, None), // op=000 S=0 Rd=0 Ra=0 Rs=2 Rm=1
        (0xe0100291, 0, "muls r0, r1, r2", Next, None), // op=000 S=1
        (0x00100291, 0, "mulseq r0, r1, r2", Next, None), // cond=0 S=1
        (0xe0203291, 0, "mla r0, r1, r2, r3", Next, None), // op=001 S=0 Rd=0 Ra=3 Rs=2 Rm=1
        (0xe0303291, 0, "mlas r0, r1, r2, r3", Next, None), // op=001 S=1
        (0xe0603291, 0, "mls r0, r1, r2, r3", Next, None), // op=011 S=0
        (0xe0810392, 0, "umull r0, r1, r2, r3", Next, None), // op=100 Hi=1 Lo=0 Rs=3 Rm=2
        (0xe0910392, 0, "umulls r0, r1, r2, r3", Next, None), // op=100 S=1
        (0xe0a10392, 0, "umlal r0, r1, r2, r3", Next, None), // op=101 S=0
        (0xe0b10392, 0, "umlals r0, r1, r2, r3", Next, None), // op=101 S=1
        (0xe0c10392, 0, "smull r0, r1, r2, r3", Next, None), // op=110 S=0
        (0xe0d10392, 0, "smulls r0, r1, r2, r3", Next, None), // op=110 S=1
        (0xe0e10392, 0, "smlal r0, r1, r2, r3", Next, None), // op=111 S=0
        (0xe0f10392, 0, "smlals r0, r1, r2, r3", Next, None), // op=111 S=1
        (0xe0410392, 0, "umaal r0, r1, r2, r3", Next, None), // op=010 S=0
        (0xe1003281, 0, "smlabb r0, r1, r2, r3", Next, None), // op=00 x=0 y=0 Rd=0 Ra=3 Rs=2 Rm=1
        (0xe10032c1, 0, "smlabt r0, r1, r2, r3", Next, None), // op=00 x=0 y=1
        (0xe10032a1, 0, "smlatb r0, r1, r2, r3", Next, None), // op=00 x=1 y=0
        (0xe10032e1, 0, "smlatt r0, r1, r2, r3", Next, None), // op=00 x=1 y=1
        (0xe1203281, 0, "smlawb r0, r1, r2, r3", Next, None), // op=01 bit5=0 y=0
        (0xe12032c1, 0, "smlawt r0, r1, r2, r3", Next, None), // op=01 bit5=0 y=1
        (0xe12002a1, 0, "smulwb r0, r1, r2", Next, None), // op=01 bit5=1 y=0 Ra=0
        (0xe12002e1, 0, "smulwt r0, r1, r2", Next, None), // op=01 bit5=1 y=1 Ra=0
        (0xe1410382, 0, "smlalbb r0, r1, r2, r3", Next, None), // op=10 x=0 y=0 Hi=1 Lo=0 Rs=3 Rm=2
        (0xe14103c2, 0, "smlalbt r0, r1, r2, r3", Next, None), // op=10 x=0 y=1
        (0xe14103a2, 0, "smlaltb r0, r1, r2, r3", Next, None), // op=10 x=1 y=0
        (0xe14103e2, 0, "smlaltt r0, r1, r2, r3", Next, None), // op=10 x=1 y=1
        (0xe1600281, 0, "smulbb r0, r1, r2", Next, None), // op=11 x=0 y=0 Rd=0 Ra=0 Rs=2 Rm=1
        (0xe16002c1, 0, "smulbt r0, r1, r2", Next, None), // op=11 x=0 y=1
        (0xe16002a1, 0, "smultb r0, r1, r2", Next, None), // op=11 x=1 y=0
        (0xe16002e1, 0, "smultt r0, r1, r2", Next, None), // op=11 x=1 y=1
    ]);
}
