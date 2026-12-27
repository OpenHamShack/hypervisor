use Flow::{Exception, Indirect, Next, Return};
use armdis::{Flow, Mode, decode};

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

// All expectations are hand-derived from DDI 0406C.d A5.3, A5.2.8/.9/.10,
// A8.8 and B9.3.5/.6/.17 (^). LLVM output was cross-checked with Cortex-A9.
// Deliberate differences: fixed immediate radix; no signed zero offsets;
// explicit ia suffix; single-register PUSH/POP aliases for both encodings;
// no space before ^; literal comments use ';' and eight grouped hex digits.
#[test]
fn word_and_byte_immediate_addressing() {
    check(&[
        (0xe5810010, 0, "str r0, [r1, #0x10]", Next, None), // I=0 P=1 U=1 B=0 W=0 L=0 Rn=1 Rt=0 imm12=16
        (0xe5910010, 0, "ldr r0, [r1, #0x10]", Next, None), // P=1 U=1 W=0 L=1
        (0xe5010010, 0, "str r0, [r1, #-0x10]", Next, None), // P=1 U=0 W=0 L=0
        (0xe5110010, 0, "ldr r0, [r1, #-0x10]", Next, None), // P=1 U=0 W=0 L=1
        (0xe5a10010, 0, "str r0, [r1, #0x10]!", Next, None), // P=1 U=1 W=1 L=0
        (0xe5b10010, 0, "ldr r0, [r1, #0x10]!", Next, None), // P=1 U=1 W=1 L=1
        (0xe5210010, 0, "str r0, [r1, #-0x10]!", Next, None), // P=1 U=0 W=1 L=0
        (0xe5310010, 0, "ldr r0, [r1, #-0x10]!", Next, None), // P=1 U=0 W=1 L=1
        (0xe4810010, 0, "str r0, [r1], #0x10", Next, None), // P=0 U=1 W=0 L=0
        (0xe4910010, 0, "ldr r0, [r1], #0x10", Next, None), // P=0 U=1 W=0 L=1
        (0xe4010010, 0, "str r0, [r1], #-0x10", Next, None), // P=0 U=0 W=0 L=0
        (0xe4110010, 0, "ldr r0, [r1], #-0x10", Next, None), // P=0 U=0 W=0 L=1
        (0xe4a10010, 0, "strt r0, [r1], #0x10", Next, None), // P=0 U=1 W=1 L=0
        (0xe4b10010, 0, "ldrt r0, [r1], #0x10", Next, None), // P=0 U=1 W=1 L=1
        (0xe4210010, 0, "strt r0, [r1], #-0x10", Next, None), // P=0 U=0 W=1 L=0
        (0xe4310010, 0, "ldrt r0, [r1], #-0x10", Next, None), // P=0 U=0 W=1 L=1
        (0xe5c10010, 0, "strb r0, [r1, #0x10]", Next, None), // B=1 P=1 U=1 W=0 L=0
        (0xe5d10010, 0, "ldrb r0, [r1, #0x10]", Next, None), // B=1 P=1 U=1 W=0 L=1
        (0xe5410010, 0, "strb r0, [r1, #-0x10]", Next, None), // B=1 P=1 U=0 W=0 L=0
        (0xe5510010, 0, "ldrb r0, [r1, #-0x10]", Next, None), // B=1 P=1 U=0 W=0 L=1
        (0xe5e10010, 0, "strb r0, [r1, #0x10]!", Next, None), // B=1 P=1 U=1 W=1 L=0
        (0xe5f10010, 0, "ldrb r0, [r1, #0x10]!", Next, None), // B=1 P=1 U=1 W=1 L=1
        (0xe5610010, 0, "strb r0, [r1, #-0x10]!", Next, None), // B=1 P=1 U=0 W=1 L=0
        (0xe5710010, 0, "ldrb r0, [r1, #-0x10]!", Next, None), // B=1 P=1 U=0 W=1 L=1
        (0xe4c10010, 0, "strb r0, [r1], #0x10", Next, None), // B=1 P=0 U=1 W=0 L=0
        (0xe4d10010, 0, "ldrb r0, [r1], #0x10", Next, None), // B=1 P=0 U=1 W=0 L=1
        (0xe4410010, 0, "strb r0, [r1], #-0x10", Next, None), // B=1 P=0 U=0 W=0 L=0
        (0xe4510010, 0, "ldrb r0, [r1], #-0x10", Next, None), // B=1 P=0 U=0 W=0 L=1
        (0xe4e10010, 0, "strbt r0, [r1], #0x10", Next, None), // B=1 P=0 U=1 W=1 L=0
        (0xe4f10010, 0, "ldrbt r0, [r1], #0x10", Next, None), // B=1 P=0 U=1 W=1 L=1
        (0xe4610010, 0, "strbt r0, [r1], #-0x10", Next, None), // B=1 P=0 U=0 W=1 L=0
        (0xe4710010, 0, "ldrbt r0, [r1], #-0x10", Next, None), // B=1 P=0 U=0 W=1 L=1
        (0xe5910000, 0, "ldr r0, [r1]", Next, None),        // P=1 U=1 imm12=0
        (0xe5110000, 0, "ldr r0, [r1]", Next, None),        // P=1 U=0 imm12=0
        (0xe4910000, 0, "ldr r0, [r1], #0", Next, None),    // P=0 U=1 imm12=0
        (0xe5b10000, 0, "ldr r0, [r1]!", Next, None),       // P=1 W=1 imm12=0
        (0xe5910009, 0, "ldr r0, [r1, #9]", Next, None),    // imm12=9: decimal boundary
        (0xe5910fff, 0, "ldr r0, [r1, #0xfff]", Next, None), // imm12=4095
        (0x15910010, 0, "ldrne r0, [r1, #0x10]", Next, None), // cond=1
        (0xe581f000, 0, "str pc, [r1]", Next, None),        // Rt=15 stores permitted
        (0xe591f000, 0, "ldr pc, [r1]", Indirect, None),    // Rt=15 loads change flow
    ]);
}

#[test]
fn scaled_register_offsets() {
    check(&[
        (0xe7810002, 0, "str r0, [r1, r2]", Next, None), // I=1 P=1 U=1 W=0 L=0 Rm=2 type=00 imm5=0
        (0xe7910102, 0, "ldr r0, [r1, r2, lsl #2]", Next, None), // I=1 P=1 U=1 type=00 imm5=2
        (0xe7110102, 0, "ldr r0, [r1, -r2, lsl #2]", Next, None), // P=1 U=0 type=00 imm5=2
        (0xe7b10022, 0, "ldr r0, [r1, r2, lsr #0x20]!", Next, None), // P=1 U=1 W=1 type=01 imm5=0
        (0xe7310042, 0, "ldr r0, [r1, -r2, asr #0x20]!", Next, None), // P=1 U=0 W=1 type=10 imm5=0
        (0xe6910062, 0, "ldr r0, [r1], r2, rrx", Next, None), // P=0 U=1 W=0 type=11 imm5=0
        (0xe6110462, 0, "ldr r0, [r1], -r2, ror #8", Next, None), // P=0 U=0 W=0 type=11 imm5=8
        (0xe6b10002, 0, "ldrt r0, [r1], r2", Next, None), // P=0 U=1 W=1 L=1
        (0xe6310002, 0, "ldrt r0, [r1], -r2", Next, None), // P=0 U=0 W=1 L=1
        (0xe6a10002, 0, "strt r0, [r1], r2", Next, None), // P=0 U=1 W=1 L=0
        (0xe6210002, 0, "strt r0, [r1], -r2", Next, None), // P=0 U=0 W=1 L=0
        (0xe7d10002, 0, "ldrb r0, [r1, r2]", Next, None), // B=1 P=1 U=1 W=0 L=1
        (0xe7e10002, 0, "strb r0, [r1, r2]!", Next, None), // B=1 P=1 U=1 W=1 L=0
        (0xe7410002, 0, "strb r0, [r1, -r2]", Next, None), // B=1 P=1 U=0 W=0 L=0
        (0xe7710002, 0, "ldrb r0, [r1, -r2]!", Next, None), // B=1 P=1 U=0 W=1 L=1
        (0xe6c10002, 0, "strb r0, [r1], r2", Next, None), // B=1 P=0 U=1 W=0 L=0
        (0xe6510002, 0, "ldrb r0, [r1], -r2", Next, None), // B=1 P=0 U=0 W=0 L=1
        (0xe6f10002, 0, "ldrbt r0, [r1], r2", Next, None), // B=1 P=0 U=1 W=1 L=1
        (0xe6610002, 0, "strbt r0, [r1], -r2", Next, None), // B=1 P=0 U=0 W=1 L=0
        (0xe7910f82, 0, "ldr r0, [r1, r2, lsl #0x1f]", Next, None), // type=00 imm5=31
        (0xe79f0002, 0, "ldr r0, [pc, r2]", Next, None), // Rn=15 register offset: no static target
    ]);
}

#[test]
fn literal_loads_and_stack_aliases() {
    check(&[
        (
            0xe59f0020,
            0x0800120c,
            "ldr r0, [pc, #0x20] ; 0x0800_1234",
            Next,
            Some(0x08001234),
        ), // P=1 U=1 Rn=15 imm12=32 PC=addr+8
        (
            0xe51f0020,
            0x0800124c,
            "ldr r0, [pc, #-0x20] ; 0x0800_1234",
            Next,
            Some(0x08001234),
        ), // P=1 U=0 Rn=15 imm12=32
        (
            0xe5df0001,
            0x1000,
            "ldrb r0, [pc, #1] ; 0x0000_1009",
            Next,
            Some(0x1009),
        ), // B=1 U=1 imm12=1
        (
            0xe55f0001,
            0x1000,
            "ldrb r0, [pc, #-1] ; 0x0000_1007",
            Next,
            Some(0x1007),
        ), // B=1 U=0 imm12=1
        (
            0xe59ff000,
            0x1000,
            "ldr pc, [pc] ; 0x0000_1008",
            Indirect,
            Some(0x1008),
        ), // L=1 Rt=15 Rn=15 offset0
        (
            0xe59f0000,
            0xfffffffc,
            "ldr r0, [pc] ; 0x0000_0004",
            Next,
            Some(4),
        ), // PC+8 wraps
        (
            0xe51f0010,
            0,
            "ldr r0, [pc, #-0x10] ; 0xffff_fff8",
            Next,
            Some(0xfffffff8),
        ), // subtract wraps
        (
            0xe59f0000,
            0x1003,
            "ldr r0, [pc] ; 0x0000_1008",
            Next,
            Some(0x1008),
        ), // literal base Align(PC,4)
        (0xe58f0020, 0x1000, "str r0, [pc, #0x20]", Next, None), // store has no literal-load target
        (0xe52d0004, 0, "push {r0}", Next, None),                // STR P=1 U=0 W=1 Rn=13 imm12=4
        (0xe52de004, 0, "push {lr}", Next, None),                // STR Rt=14 stack alias
        (0xe49d0004, 0, "pop {r0}", Next, None),                 // LDR P=0 U=1 W=0 Rn=13 imm12=4
        (0xe49df004, 0, "pop {pc}", Return, None),               // LDR Rt=15 stack alias
        (0x149df004, 0, "popne {pc}", Return, None),             // cond=1 LDR Rt=15 stack alias
        (0xe52d0008, 0, "str r0, [sp, #-8]!", Next, None),       // offset8 is not PUSH
        (0xe49d0008, 0, "ldr r0, [sp], #8", Next, None),         // offset8 is not POP
    ]);
}

#[test]
fn extra_halfword_signed_and_dual() {
    check(&[
        (0xe1c100b4, 0, "strh r0, [r1, #4]", Next, None), // P=1 U=1 I=1 W=0 L=0 op2=01 imm8=4
        (0xe1d100b4, 0, "ldrh r0, [r1, #4]", Next, None), // P=1 U=1 I=1 W=0 L=1 op2=01
        (0xe15100b4, 0, "ldrh r0, [r1, #-4]", Next, None), // P=1 U=0 I=1 W=0 L=1
        (0xe1f100b4, 0, "ldrh r0, [r1, #4]!", Next, None), // P=1 U=1 I=1 W=1 L=1
        (0xe17100b4, 0, "ldrh r0, [r1, #-4]!", Next, None), // P=1 U=0 I=1 W=1 L=1
        (0xe0d100b4, 0, "ldrh r0, [r1], #4", Next, None), // P=0 U=1 I=1 W=0 L=1
        (0xe05100b4, 0, "ldrh r0, [r1], #-4", Next, None), // P=0 U=0 I=1 W=0 L=1
        (0xe0f100b4, 0, "ldrht r0, [r1], #4", Next, None), // P=0 U=1 I=1 W=1 L=1
        (0xe07100b4, 0, "ldrht r0, [r1], #-4", Next, None), // P=0 U=0 I=1 W=1 L=1
        (0xe0e100b4, 0, "strht r0, [r1], #4", Next, None), // P=0 U=1 I=1 W=1 L=0
        (0xe06100b4, 0, "strht r0, [r1], #-4", Next, None), // P=0 U=0 I=1 W=1 L=0
        (0xe1d100d4, 0, "ldrsb r0, [r1, #4]", Next, None), // L=1 op2=10 I=1 P=1 U=1
        (0xe1d100f4, 0, "ldrsh r0, [r1, #4]", Next, None), // L=1 op2=11 I=1 P=1 U=1
        (0xe15100d4, 0, "ldrsb r0, [r1, #-4]", Next, None), // L=1 op2=10 P=1 U=0
        (0xe17100f4, 0, "ldrsh r0, [r1, #-4]!", Next, None), // L=1 op2=11 P=1 U=0 W=1
        (0xe0d100d4, 0, "ldrsb r0, [r1], #4", Next, None), // L=1 op2=10 P=0 U=1 W=0
        (0xe05100f4, 0, "ldrsh r0, [r1], #-4", Next, None), // L=1 op2=11 P=0 U=0 W=0
        (0xe0f100d4, 0, "ldrsbt r0, [r1], #4", Next, None), // L=1 op2=10 P=0 U=1 W=1
        (0xe07100f4, 0, "ldrsht r0, [r1], #-4", Next, None), // L=1 op2=11 P=0 U=0 W=1
        (0xe1d10abf, 0, "ldrh r0, [r1, #0xaf]", Next, None), // I=1 imm4H=a imm4L=f
        (0xe1d100b0, 0, "ldrh r0, [r1]", Next, None),     // I=1 imm8=0
        (0xe19100b2, 0, "ldrh r0, [r1, r2]", Next, None), // I=0 P=1 U=1 op2=01 Rm=2
        (0xe11100d2, 0, "ldrsb r0, [r1, -r2]", Next, None), // I=0 P=1 U=0 op2=10
        (0xe1b100f2, 0, "ldrsh r0, [r1, r2]!", Next, None), // I=0 P=1 U=1 W=1 op2=11
        (0xe13100b2, 0, "ldrh r0, [r1, -r2]!", Next, None), // I=0 P=1 U=0 W=1 op2=01
        (0xe09100b2, 0, "ldrh r0, [r1], r2", Next, None), // I=0 P=0 U=1 W=0
        (0xe01100f2, 0, "ldrsh r0, [r1], -r2", Next, None), // I=0 P=0 U=0 W=0
        (0xe0b100b2, 0, "ldrht r0, [r1], r2", Next, None), // I=0 P=0 U=1 W=1
        (0xe03100d2, 0, "ldrsbt r0, [r1], -r2", Next, None), // I=0 P=0 U=0 W=1
        (0xe0b100f2, 0, "ldrsht r0, [r1], r2", Next, None), // I=0 P=0 U=1 W=1 op2=11
        (0xe08100b2, 0, "strh r0, [r1], r2", Next, None), // I=0 P=0 U=1 W=0 L=0
        (0xe0a100b2, 0, "strht r0, [r1], r2", Next, None), // I=0 P=0 U=1 W=1 L=0
        (0xe1c120d8, 0, "ldrd r2, r3, [r1, #8]", Next, None), // L=0 op2=10 I=1 P=1 U=1 Rt=2
        (0xe1c120f8, 0, "strd r2, r3, [r1, #8]", Next, None), // L=0 op2=11 I=1 P=1 U=1
        (0xe14120d8, 0, "ldrd r2, r3, [r1, #-8]", Next, None), // I=1 P=1 U=0 W=0
        (0xe1e120d8, 0, "ldrd r2, r3, [r1, #8]!", Next, None), // I=1 P=1 U=1 W=1
        (0xe16120f8, 0, "strd r2, r3, [r1, #-8]!", Next, None), // I=1 P=1 U=0 W=1
        (0xe0c120d8, 0, "ldrd r2, r3, [r1], #8", Next, None), // I=1 P=0 U=1 W=0
        (0xe04120f8, 0, "strd r2, r3, [r1], #-8", Next, None), // I=1 P=0 U=0 W=0
        (0xe18120d4, 0, "ldrd r2, r3, [r1, r4]", Next, None), // I=0 P=1 U=1 W=0 Rm=4
        (0xe10120f4, 0, "strd r2, r3, [r1, -r4]", Next, None), // I=0 P=1 U=0 W=0
        (0xe1a120d4, 0, "ldrd r2, r3, [r1, r4]!", Next, None), // I=0 P=1 U=1 W=1
        (0xe12120f4, 0, "strd r2, r3, [r1, -r4]!", Next, None), // I=0 P=1 U=0 W=1
        (0xe08120d4, 0, "ldrd r2, r3, [r1], r4", Next, None), // I=0 P=0 U=1 W=0
        (0xe00120f4, 0, "strd r2, r3, [r1], -r4", Next, None), // I=0 P=0 U=0 W=0
        (
            0xe1df00b4,
            0x1000,
            "ldrh r0, [pc, #4] ; 0x0000_100c",
            Next,
            Some(0x100c),
        ), // Rn=15 I=1 U=1 op2=01 L=1
        (
            0xe15f00d4,
            0x1000,
            "ldrsb r0, [pc, #-4] ; 0x0000_1004",
            Next,
            Some(0x1004),
        ), // Rn=15 I=1 U=0 op2=10 L=1
        (
            0xe1df00f4,
            0x1000,
            "ldrsh r0, [pc, #4] ; 0x0000_100c",
            Next,
            Some(0x100c),
        ), // Rn=15 I=1 U=1 op2=11 L=1
        (
            0xe1cf20d8,
            0x1000,
            "ldrd r2, r3, [pc, #8] ; 0x0000_1010",
            Next,
            Some(0x1010),
        ), // Rn=15 I=1 U=1 op2=10 L=0
        (
            0xe14f20d8,
            0x1000,
            "ldrd r2, r3, [pc, #-8] ; 0x0000_1000",
            Next,
            Some(0x1000),
        ), // Rn=15 I=1 U=0 op2=10 L=0
    ]);
}

#[test]
fn synchronization() {
    check(&[
        (0xe1910f9f, 0, "ldrex r0, [r1]", Next, None), // op=1001 Rn=1 Rt=0 fixed=1111,1001,1111
        (0xe1810f92, 0, "strex r0, r2, [r1]", Next, None), // op=1000 Rn=1 Rd=0 Rt=2
        (0xe1d10f9f, 0, "ldrexb r0, [r1]", Next, None), // op=1101
        (0xe1c10f92, 0, "strexb r0, r2, [r1]", Next, None), // op=1100
        (0xe1f10f9f, 0, "ldrexh r0, [r1]", Next, None), // op=1111
        (0xe1e10f92, 0, "strexh r0, r2, [r1]", Next, None), // op=1110
        (0xe1b12f9f, 0, "ldrexd r2, r3, [r1]", Next, None), // op=1011 Rt=2 even
        (0xe1a10f92, 0, "strexd r0, r2, r3, [r1]", Next, None), // op=1010 Rd=0 Rt=2 even
        (0x11910f9f, 0, "ldrexne r0, [r1]", Next, None), // cond=1 op=1001
        (0x01a10f92, 0, "strexdeq r0, r2, r3, [r1]", Next, None), // cond=0 op=1010
        (0xe1010092, 0, "swp r0, r2, [r1]", Next, None), // B=0 Rn=1 Rd=0 Rm=2
        (0xe1410092, 0, "swpb r0, r2, [r1]", Next, None), // B=1
        (0x11010092, 0, "swpne r0, r2, [r1]", Next, None), // cond=1 B=0
        (0xe1012092, 0, "swp r2, r2, [r1]", Next, None), // Rd=Rm permitted, neither equals Rn
    ]);
}

#[test]
fn multiple_modes_and_user_registers() {
    check(&[
        (0xe8804030, 0, "stmia r0, {r4, r5, lr}", Next, None), // P=0 U=1 S=0 W=0 L=0 Rn=0 mask=4030
        (0xe8904030, 0, "ldmia r0, {r4, r5, lr}", Next, None), // P=0 U=1 W=0 L=1
        (0xe9804030, 0, "stmib r0, {r4, r5, lr}", Next, None), // P=1 U=1 W=0 L=0
        (0xe9904030, 0, "ldmib r0, {r4, r5, lr}", Next, None), // P=1 U=1 W=0 L=1
        (0xe8004030, 0, "stmda r0, {r4, r5, lr}", Next, None), // P=0 U=0 W=0 L=0
        (0xe8104030, 0, "ldmda r0, {r4, r5, lr}", Next, None), // P=0 U=0 W=0 L=1
        (0xe9004030, 0, "stmdb r0, {r4, r5, lr}", Next, None), // P=1 U=0 W=0 L=0
        (0xe9104030, 0, "ldmdb r0, {r4, r5, lr}", Next, None), // P=1 U=0 W=0 L=1
        (0xe8a04030, 0, "stmia r0!, {r4, r5, lr}", Next, None), // P=0 U=1 W=1 L=0
        (0xe8b04030, 0, "ldmia r0!, {r4, r5, lr}", Next, None), // P=0 U=1 W=1 L=1
        (0xe9a04030, 0, "stmib r0!, {r4, r5, lr}", Next, None), // P=1 U=1 W=1 L=0
        (0xe9b04030, 0, "ldmib r0!, {r4, r5, lr}", Next, None), // P=1 U=1 W=1 L=1
        (0xe8204030, 0, "stmda r0!, {r4, r5, lr}", Next, None), // P=0 U=0 W=1 L=0
        (0xe8304030, 0, "ldmda r0!, {r4, r5, lr}", Next, None), // P=0 U=0 W=1 L=1
        (0xe9204030, 0, "stmdb r0!, {r4, r5, lr}", Next, None), // P=1 U=0 W=1 L=0
        (0xe9304030, 0, "ldmdb r0!, {r4, r5, lr}", Next, None), // P=1 U=0 W=1 L=1
        (0xe92d4030, 0, "push {r4, r5, lr}", Next, None),      // STMDB Rn=13 W=1
        (0xe8bd8030, 0, "pop {r4, r5, pc}", Return, None),     // LDMIA Rn=13 W=1 PC in mask
        (0x08bd8030, 0, "popeq {r4, r5, pc}", Return, None),   // cond=0 LDMIA sp!
        (0xe8bd4030, 0, "pop {r4, r5, lr}", Next, None),       // LDMIA sp! without PC
        (0xe92d4000, 0, "push {lr}", Next, None),              // STMDB sp! mask bit14 only
        (0xe8bd8000, 0, "pop {pc}", Return, None),             // LDMIA sp! mask bit15 only
        (0xe8908030, 0, "ldmia r0, {r4, r5, pc}", Indirect, None), // L=1 PC in mask non-stack
        (0xe8c04030, 0, "stmia r0, {r4, r5, lr}^", Next, None), // S=1 L=0 W=0
        (0xe8d00030, 0, "ldmia r0, {r4, r5}^", Next, None),    // S=1 L=1 W=0 noPC: user registers
        (0xe8d08030, 0, "ldmia r0, {r4, r5, pc}^", Exception, None), // S=1 L=1 W=0 PC: exception return
        (0xe8f08030, 0, "ldmia r0!, {r4, r5, pc}^", Exception, None), // S=1 L=1 W=1 PC
        (0xe8fd8030, 0, "ldmia sp!, {r4, r5, pc}^", Exception, None), // ^ suppresses POP alias
        (0xe90d4030, 0, "stmdb sp, {r4, r5, lr}", Next, None),       // W=0 suppresses PUSH alias
        (
            0xe890ffff,
            0,
            "ldmia r0, {r0, r1, r2, r3, r4, r5, r6, r7, r8, r9, r10, r11, r12, sp, lr, pc}",
            Indirect,
            None,
        ), // mask=ffff maximum list
        (
            0x194cffff,
            0,
            "stmdbne r12, {r0, r1, r2, r3, r4, r5, r6, r7, r8, r9, r10, r11, r12, sp, lr, pc}^",
            Next,
            None,
        ), // cond=1 P=1 U=0 S=1 W=0 L=0 Rn=12 mask=ffff: longest form
    ]);
}
