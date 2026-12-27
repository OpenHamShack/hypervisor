use Flow::{Branch, Call, Exception, Indirect, Next, Return};
use armdis::{Decoder, Flow, Mode, decode};

// Hand-worked DDI 0406C.d A6.2/A8 field tables; no disassembler source used.
// Like the A32 tests, text deliberately uses hex immediates >=10, cs/cc,
// expanded lists and grouped absolute addresses, without .n width suffixes.
type Case = (u16, u32, &'static str, Flow, Option<u32>);
fn check(cases: &[Case]) {
    for &(half, addr, text, flow, target) in cases {
        let i = decode(&half.to_le_bytes(), addr, Mode::Thumb);
        assert!(!i.undefined, "{half:04x}: {}", i.text);
        assert_eq!(i.len, 2, "{half:04x}");
        let cond = if half & 0xf000 == 0xd000 && half & 0x0f00 < 0x0e00 {
            ((half >> 8) & 15) as u8
        } else {
            14
        };
        assert_eq!(i.cond, cond, "{half:04x}");
        assert_eq!(i.text.as_str(), text, "{half:04x}");
        assert_eq!(
            (i.flow, i.target, i.extension),
            (flow, target, None),
            "{half:04x}"
        );
    }
}

#[test]
fn shifts_add_sub_and_immediate_alu() {
    check(&[
        (0x0000, 0, "movs r0, r0", Next, None), // op=LSL imm5=0 Rm=0 Rd=0 => MOVS T2
        (0x003f, 0, "movs r7, r7", Next, None), // op=LSL imm5=0 Rm=7 Rd=7
        (0x0048, 0, "lsls r0, r1, #1", Next, None), // op=LSL imm5=1 Rm=1 Rd=0
        (0x008a, 0, "lsls r2, r1, #2", Next, None), // op=LSL imm5=2 Rm=1 Rd=2
        (0x07ff, 0, "lsls r7, r7, #0x1f", Next, None), // op=LSL imm5=31 Rm=7 Rd=7
        (0x0808, 0, "lsrs r0, r1, #0x20", Next, None), // op=LSR imm5=0 means32 Rm=1 Rd=0
        (0x084a, 0, "lsrs r2, r1, #1", Next, None), // op=LSR imm5=1 Rm=1 Rd=2
        (0x0c23, 0, "lsrs r3, r4, #0x10", Next, None), // op=LSR imm5=16 Rm=4 Rd=3
        (0x0fff, 0, "lsrs r7, r7, #0x1f", Next, None), // op=LSR imm5=31 Rm=7 Rd=7
        (0x1008, 0, "asrs r0, r1, #0x20", Next, None), // op=ASR imm5=0 means32 Rm=1 Rd=0
        (0x104a, 0, "asrs r2, r1, #1", Next, None), // op=ASR imm5=1 Rm=1 Rd=2
        (0x1423, 0, "asrs r3, r4, #0x10", Next, None), // op=ASR imm5=16 Rm=4 Rd=3
        (0x17ff, 0, "asrs r7, r7, #0x1f", Next, None), // op=ASR imm5=31 Rm=7 Rd=7
        (0x1888, 0, "adds r0, r1, r2", Next, None), // I=0 sub=0 Rm=2 Rn=1 Rd=0
        (0x1800, 0, "adds r0, r0, r0", Next, None), // I=0 sub=0 Rm=Rn=Rd=0
        (0x19ff, 0, "adds r7, r7, r7", Next, None), // I=0 sub=0 Rm=Rn=Rd=7
        (0x1a88, 0, "subs r0, r1, r2", Next, None), // I=0 sub=1 Rm=2 Rn=1 Rd=0
        (0x1bff, 0, "subs r7, r7, r7", Next, None), // I=0 sub=1 Rm=Rn=Rd=7
        (0x1c08, 0, "adds r0, r1, #0", Next, None), // I=1 sub=0 imm3=0 Rn=1 Rd=0
        (0x1c48, 0, "adds r0, r1, #1", Next, None), // I=1 sub=0 imm3=1 Rn=1 Rd=0
        (0x1dff, 0, "adds r7, r7, #7", Next, None), // I=1 sub=0 imm3=7 Rn=7 Rd=7
        (0x1e08, 0, "subs r0, r1, #0", Next, None), // I=1 sub=1 imm3=0 Rn=1 Rd=0
        (0x1e48, 0, "subs r0, r1, #1", Next, None), // I=1 sub=1 imm3=1 Rn=1 Rd=0
        (0x1fff, 0, "subs r7, r7, #7", Next, None), // I=1 sub=1 imm3=7 Rn=7 Rd=7
        (0x2000, 0, "movs r0, #0", Next, None), // op=MOV Rd=0 imm8=0
        (0x2101, 0, "movs r1, #1", Next, None), // op=MOV Rd=1 imm8=1
        (0x220a, 0, "movs r2, #0xa", Next, None), // op=MOV Rd=2 imm8=10
        (0x27ff, 0, "movs r7, #0xff", Next, None), // op=MOV Rd=7 imm8=255
        (0x2800, 0, "cmp r0, #0", Next, None),  // op=CMP Rn=0 imm8=0
        (0x2909, 0, "cmp r1, #9", Next, None),  // op=CMP Rn=1 imm8=9
        (0x2aff, 0, "cmp r2, #0xff", Next, None), // op=CMP Rn=2 imm8=255
        (0x2fff, 0, "cmp r7, #0xff", Next, None), // op=CMP Rn=7 imm8=255
        (0x3000, 0, "adds r0, #0", Next, None), // op=ADD Rdn=0 imm8=0
        (0x3101, 0, "adds r1, #1", Next, None), // op=ADD Rdn=1 imm8=1
        (0x320a, 0, "adds r2, #0xa", Next, None), // op=ADD Rdn=2 imm8=10
        (0x37ff, 0, "adds r7, #0xff", Next, None), // op=ADD Rdn=7 imm8=255
        (0x3800, 0, "subs r0, #0", Next, None), // op=SUB Rdn=0 imm8=0
        (0x3901, 0, "subs r1, #1", Next, None), // op=SUB Rdn=1 imm8=1
        (0x3a0a, 0, "subs r2, #0xa", Next, None), // op=SUB Rdn=2 imm8=10
        (0x3fff, 0, "subs r7, #0xff", Next, None), // op=SUB Rdn=7 imm8=255
    ]);
}

#[test]
fn data_processing_and_special_registers() {
    check(&[
        (0x4008, 0, "ands r0, r1", Next, None),     // op=0 Rm=1 Rdn=0
        (0x4048, 0, "eors r0, r1", Next, None),     // op=1 Rm=1 Rdn=0
        (0x4088, 0, "lsls r0, r1", Next, None),     // op=2 Rm=1 Rdn=0
        (0x40c8, 0, "lsrs r0, r1", Next, None),     // op=3 Rm=1 Rdn=0
        (0x4108, 0, "asrs r0, r1", Next, None),     // op=4 Rm=1 Rdn=0
        (0x4148, 0, "adcs r0, r1", Next, None),     // op=5 Rm=1 Rdn=0
        (0x4188, 0, "sbcs r0, r1", Next, None),     // op=6 Rm=1 Rdn=0
        (0x41c8, 0, "rors r0, r1", Next, None),     // op=7 Rm=1 Rdn=0
        (0x4208, 0, "tst r0, r1", Next, None),      // op=8 Rm=1 Rn=0
        (0x4248, 0, "rsbs r0, r1, #0", Next, None), // op=9 Rn=1 Rd=0 implicit imm=0
        (0x4288, 0, "cmp r0, r1", Next, None),      // op=10 Rm=1 Rn=0
        (0x42c8, 0, "cmn r0, r1", Next, None),      // op=11 Rm=1 Rn=0
        (0x4308, 0, "orrs r0, r1", Next, None),     // op=12 Rm=1 Rdn=0
        (0x4348, 0, "muls r0, r1, r0", Next, None), // op=13 Rn=1 Rdm=0
        (0x4388, 0, "bics r0, r1", Next, None),     // op=14 Rm=1 Rdn=0
        (0x43c8, 0, "mvns r0, r1", Next, None),     // op=15 Rm=1 Rd=0
        (0x403f, 0, "ands r7, r7", Next, None),     // op=0 Rm=7 Rdn=7
        (0x4277, 0, "rsbs r7, r6, #0", Next, None), // op=9 Rn=6 Rd=7
        (0x4377, 0, "muls r7, r6, r7", Next, None), // op=13 Rn=6 Rdm=7
        (0x43ff, 0, "mvns r7, r7", Next, None),     // op=15 Rm=7 Rd=7
        (0x4408, 0, "add r0, r1", Next, None),      // op=ADD DN=0 Rm=1 Rdn=0
        (0x4440, 0, "add r0, r8", Next, None),      // op=ADD DN=0 Rm=8 Rdn=0
        (0x4488, 0, "add r8, r1", Next, None),      // op=ADD DN=1 Rm=1 Rdn=0
        (0x44c8, 0, "add r8, r9", Next, None),      // op=ADD DN=1 Rm=9 Rdn=0
        (0x4468, 0, "add r0, sp, r0", Next, None),  // op=ADD DN=0 Rm=13 Rdn=0 => SP T1
        (0x4485, 0, "add sp, r0", Next, None),      // op=ADD DN=1 Rm=0 Rdn=5 => SP T2
        (0x4478, 0, "add r0, pc", Next, None),      // op=ADD DN=0 Rm=15 Rdn=0
        (0x4487, 0, "add pc, r0", Indirect, None),  // op=ADD DN=1 Rm=0 Rdn=7
        (0x4540, 0, "cmp r0, r8", Next, None),      // op=CMP N=0 Rm=8 Rn=0
        (0x4588, 0, "cmp r8, r1", Next, None),      // op=CMP N=1 Rm=1 Rn=0
        (0x45ee, 0, "cmp lr, sp", Next, None),      // op=CMP N=1 Rm=13 Rn=6
        (0x4608, 0, "mov r0, r1", Next, None),      // op=MOV D=0 Rm=1 Rd=0
        (0x4640, 0, "mov r0, r8", Next, None),      // op=MOV D=0 Rm=8 Rd=0
        (0x4688, 0, "mov r8, r1", Next, None),      // op=MOV D=1 Rm=1 Rd=0
        (0x46dd, 0, "mov sp, r11", Next, None),     // op=MOV D=1 Rm=11 Rd=5
        (0x4678, 0, "mov r0, pc", Next, None),      // op=MOV D=0 Rm=15 Rd=0
        (0x4687, 0, "mov pc, r0", Indirect, None),  // op=MOV D=1 Rm=0 Rd=7
        (0x46f7, 0, "mov pc, lr", Return, None),    // op=MOV D=1 Rm=14 Rd=7
        (0x4700, 0, "bx r0", Indirect, None),       // op=BX L=0 Rm=0 low3=0
        (0x4738, 0, "bx r7", Indirect, None),       // op=BX L=0 Rm=7 low3=0
        (0x4770, 0, "bx lr", Return, None),         // op=BX L=0 Rm=14 low3=0
        (0x4778, 0, "bx pc", Indirect, None),       // op=BX L=0 Rm=15 allowed in Thumb
        (0x4780, 0, "blx r0", Call, None),          // op=BX L=1 Rm=0 low3=0
        (0x47f0, 0, "blx lr", Call, None),          // op=BX L=1 Rm=14 low3=0
    ]);
}

#[test]
fn single_load_store_and_pc_targets() {
    check(&[
        (
            0x4800,
            0x1000,
            "ldr r0, [pc] ; 0x0000_1004",
            Next,
            Some(0x1004),
        ), // Rt=0 imm8=0 PC=1004
        (
            0x4901,
            0x1002,
            "ldr r1, [pc, #4] ; 0x0000_1008",
            Next,
            Some(0x1008),
        ), // Rt=1 imm8=1 Align(1006,4)+4
        (
            0x4fff,
            0x1000,
            "ldr r7, [pc, #0x3fc] ; 0x0000_1400",
            Next,
            Some(0x1400),
        ), // Rt=7 imm8=255 scaled4
        (
            0x4801,
            0xffff_fffe,
            "ldr r0, [pc, #4] ; 0x0000_0004",
            Next,
            Some(4),
        ), // Rt=0 imm8=1 PC wraps then aligns
        (0x5088, 0, "str r0, [r1, r2]", Next, None), // op=0 Rm=2 Rn=1 Rt=0
        (0x5288, 0, "strh r0, [r1, r2]", Next, None), // op=1 Rm=2 Rn=1 Rt=0
        (0x5488, 0, "strb r0, [r1, r2]", Next, None), // op=2 Rm=2 Rn=1 Rt=0
        (0x5688, 0, "ldrsb r0, [r1, r2]", Next, None), // op=3 Rm=2 Rn=1 Rt=0
        (0x5888, 0, "ldr r0, [r1, r2]", Next, None), // op=4 Rm=2 Rn=1 Rt=0
        (0x5a88, 0, "ldrh r0, [r1, r2]", Next, None), // op=5 Rm=2 Rn=1 Rt=0
        (0x5c88, 0, "ldrb r0, [r1, r2]", Next, None), // op=6 Rm=2 Rn=1 Rt=0
        (0x5e88, 0, "ldrsh r0, [r1, r2]", Next, None), // op=7 Rm=2 Rn=1 Rt=0
        (0x5000, 0, "str r0, [r0, r0]", Next, None), // op=0 Rm=Rn=Rt=0: register offset never omitted
        (0x5fff, 0, "ldrsh r7, [r7, r7]", Next, None), // op=7 Rm=Rn=Rt=7
        (0x6008, 0, "str r0, [r1]", Next, None),     // B=0 L=0 imm5=0 Rn=1 Rt=0
        (0x6048, 0, "str r0, [r1, #4]", Next, None), // B=0 L=0 imm5=1 scaled4 Rn=1 Rt=0
        (0x67ff, 0, "str r7, [r7, #0x7c]", Next, None), // B=0 L=0 imm5=31 Rn=7 Rt=7
        (0x6808, 0, "ldr r0, [r1]", Next, None),     // B=0 L=1 imm5=0 Rn=1 Rt=0
        (0x6848, 0, "ldr r0, [r1, #4]", Next, None), // B=0 L=1 imm5=1 Rn=1 Rt=0
        (0x6fff, 0, "ldr r7, [r7, #0x7c]", Next, None), // B=0 L=1 imm5=31 Rn=7 Rt=7
        (0x7008, 0, "strb r0, [r1]", Next, None),    // B=1 L=0 imm5=0 Rn=1 Rt=0
        (0x7048, 0, "strb r0, [r1, #1]", Next, None), // B=1 L=0 imm5=1 Rn=1 Rt=0
        (0x77ff, 0, "strb r7, [r7, #0x1f]", Next, None), // B=1 L=0 imm5=31 Rn=7 Rt=7
        (0x7808, 0, "ldrb r0, [r1]", Next, None),    // B=1 L=1 imm5=0 Rn=1 Rt=0
        (0x7848, 0, "ldrb r0, [r1, #1]", Next, None), // B=1 L=1 imm5=1 Rn=1 Rt=0
        (0x7fff, 0, "ldrb r7, [r7, #0x1f]", Next, None), // B=1 L=1 imm5=31 Rn=7 Rt=7
        (0x8008, 0, "strh r0, [r1]", Next, None),    // L=0 imm5=0 Rn=1 Rt=0
        (0x8048, 0, "strh r0, [r1, #2]", Next, None), // L=0 imm5=1 scaled2 Rn=1 Rt=0
        (0x87ff, 0, "strh r7, [r7, #0x3e]", Next, None), // L=0 imm5=31 Rn=7 Rt=7
        (0x8808, 0, "ldrh r0, [r1]", Next, None),    // L=1 imm5=0 Rn=1 Rt=0
        (0x8848, 0, "ldrh r0, [r1, #2]", Next, None), // L=1 imm5=1 Rn=1 Rt=0
        (0x8fff, 0, "ldrh r7, [r7, #0x3e]", Next, None), // L=1 imm5=31 Rn=7 Rt=7
        (0x9000, 0, "str r0, [sp]", Next, None),     // L=0 Rt=0 imm8=0
        (0x9101, 0, "str r1, [sp, #4]", Next, None), // L=0 Rt=1 imm8=1 scaled4
        (0x97ff, 0, "str r7, [sp, #0x3fc]", Next, None), // L=0 Rt=7 imm8=255
        (0x9800, 0, "ldr r0, [sp]", Next, None),     // L=1 Rt=0 imm8=0
        (0x9901, 0, "ldr r1, [sp, #4]", Next, None), // L=1 Rt=1 imm8=1 scaled4
        (0x9fff, 0, "ldr r7, [sp, #0x3fc]", Next, None), // L=1 Rt=7 imm8=255
        (
            0xa000,
            0x1000,
            "adr r0, #0 ; 0x0000_1004",
            Next,
            Some(0x1004),
        ), // SP=0 Rd=0 imm8=0
        (
            0xa101,
            0x1002,
            "adr r1, #4 ; 0x0000_1008",
            Next,
            Some(0x1008),
        ), // SP=0 Rd=1 imm8=1 Align(PC,4)+4
        (
            0xa7ff,
            0x1000,
            "adr r7, #0x3fc ; 0x0000_1400",
            Next,
            Some(0x1400),
        ), // SP=0 Rd=7 imm8=255
        (
            0xa001,
            0xffff_fffe,
            "adr r0, #4 ; 0x0000_0004",
            Next,
            Some(4),
        ), // SP=0 Rd=0 imm8=1 PC wraps
        (0xa800, 0, "add r0, sp, #0", Next, None),   // SP=1 Rd=0 imm8=0
        (0xa901, 0, "add r1, sp, #4", Next, None),   // SP=1 Rd=1 imm8=1
        (0xafff, 0, "add r7, sp, #0x3fc", Next, None), // SP=1 Rd=7 imm8=255
    ]);
}

#[test]
fn miscellaneous_stack_and_multiple() {
    check(&[
        (0xb000, 0, "add sp, #0", Next, None),     // sub=0 imm7=0
        (0xb001, 0, "add sp, #4", Next, None),     // sub=0 imm7=1 scaled4
        (0xb07f, 0, "add sp, #0x1fc", Next, None), // sub=0 imm7=127
        (0xb080, 0, "sub sp, #0", Next, None),     // sub=1 imm7=0
        (0xb081, 0, "sub sp, #4", Next, None),     // sub=1 imm7=1 scaled4
        (0xb0ff, 0, "sub sp, #0x1fc", Next, None), // sub=1 imm7=127
        (0xb100, 0x1000, "cbz r0, 0x0000_1004", Branch, Some(0x1004)), // op=0 i=0 imm5=0 Rn=0
        (0xb108, 0x1000, "cbz r0, 0x0000_1006", Branch, Some(0x1006)), // op=0 i=0 imm5=1 Rn=0
        (0xb300, 0x1000, "cbz r0, 0x0000_1044", Branch, Some(0x1044)), // op=0 i=1 imm5=0 Rn=0
        (0xb3ff, 0x1000, "cbz r7, 0x0000_1082", Branch, Some(0x1082)), // op=0 i=1 imm5=31 Rn=7
        (0xb900, 0x1000, "cbnz r0, 0x0000_1004", Branch, Some(0x1004)), // op=1 i=0 imm5=0 Rn=0
        (0xb9f9, 0x1000, "cbnz r1, 0x0000_1042", Branch, Some(0x1042)), // op=1 i=0 imm5=31 Rn=1
        (0xbbff, 0x1000, "cbnz r7, 0x0000_1082", Branch, Some(0x1082)), // op=1 i=1 imm5=31 Rn=7
        (
            0xb3ff,
            0xffff_fffc,
            "cbz r7, 0x0000_007e",
            Branch,
            Some(0x7e),
        ), // op=0 i=1 imm5=31 Rn=7 PC wraps
        (0xb208, 0, "sxth r0, r1", Next, None),    // op=00 Rm=1 Rd=0
        (0xb248, 0, "sxtb r0, r1", Next, None),    // op=01 Rm=1 Rd=0
        (0xb288, 0, "uxth r0, r1", Next, None),    // op=10 Rm=1 Rd=0
        (0xb2c8, 0, "uxtb r0, r1", Next, None),    // op=11 Rm=1 Rd=0
        (0xb23f, 0, "sxth r7, r7", Next, None),    // op=00 Rm=7 Rd=7
        (0xb2ff, 0, "uxtb r7, r7", Next, None),    // op=11 Rm=7 Rd=7
        (0xb401, 0, "push {r0}", Next, None),      // L=0 M=0 list=01
        (
            0xb4ff,
            0,
            "push {r0, r1, r2, r3, r4, r5, r6, r7}",
            Next,
            None,
        ), // L=0 M=0 list=ff
        (0xb500, 0, "push {lr}", Next, None),      // L=0 M=1 list=00
        (0xb530, 0, "push {r4, r5, lr}", Next, None), // L=0 M=1 list=30
        (
            0xb5ff,
            0,
            "push {r0, r1, r2, r3, r4, r5, r6, r7, lr}",
            Next,
            None,
        ), // L=0 M=1 list=ff
        (0xbc01, 0, "pop {r0}", Next, None),       // L=1 P=0 list=01
        (
            0xbcff,
            0,
            "pop {r0, r1, r2, r3, r4, r5, r6, r7}",
            Next,
            None,
        ), // L=1 P=0 list=ff
        (0xbd00, 0, "pop {pc}", Return, None),     // L=1 P=1 list=00
        (0xbd30, 0, "pop {r4, r5, pc}", Return, None), // L=1 P=1 list=30
        (
            0xbdff,
            0,
            "pop {r0, r1, r2, r3, r4, r5, r6, r7, pc}",
            Return,
            None,
        ), // L=1 P=1 list=ff
        (0xb650, 0, "setend le", Next, None),      // SETEND E=0
        (0xb658, 0, "setend be", Next, None),      // SETEND E=1
        (0xb661, 0, "cpsie f", Next, None),        // im=0 AIF=001
        (0xb662, 0, "cpsie i", Next, None),        // im=0 AIF=010
        (0xb663, 0, "cpsie if", Next, None),       // im=0 AIF=011
        (0xb664, 0, "cpsie a", Next, None),        // im=0 AIF=100
        (0xb667, 0, "cpsie aif", Next, None),      // im=0 AIF=111
        (0xb671, 0, "cpsid f", Next, None),        // im=1 AIF=001
        (0xb672, 0, "cpsid i", Next, None),        // im=1 AIF=010
        (0xb673, 0, "cpsid if", Next, None),       // im=1 AIF=011
        (0xb674, 0, "cpsid a", Next, None),        // im=1 AIF=100
        (0xb677, 0, "cpsid aif", Next, None),      // im=1 AIF=111
        (0xba08, 0, "rev r0, r1", Next, None),     // op=00 Rm=1 Rd=0
        (0xba48, 0, "rev16 r0, r1", Next, None),   // op=01 Rm=1 Rd=0
        (0xbac8, 0, "revsh r0, r1", Next, None),   // op=11 Rm=1 Rd=0
        (0xbaff, 0, "revsh r7, r7", Next, None),   // op=11 Rm=7 Rd=7
        (0xbe00, 0, "bkpt #0", Exception, None),   // imm8=0
        (0xbe09, 0, "bkpt #9", Exception, None),   // imm8=9
        (0xbeff, 0, "bkpt #0xff", Exception, None), // imm8=255
        (0xbf00, 0, "nop", Next, None),            // opA=0 opB=0
        (0xbf10, 0, "yield", Next, None),          // opA=1 opB=0
        (0xbf20, 0, "wfe", Next, None),            // opA=2 opB=0
        (0xbf30, 0, "wfi", Next, None),            // opA=3 opB=0
        (0xbf40, 0, "sev", Next, None),            // opA=4 opB=0
        (0xc001, 0, "stmia r0!, {r0}", Next, None), // L=0 Rn=0 list=01 base first
        (0xc130, 0, "stmia r1!, {r4, r5}", Next, None), // L=0 Rn=1 list=30
        (
            0xc7ff,
            0,
            "stmia r7!, {r0, r1, r2, r3, r4, r5, r6, r7}",
            Next,
            None,
        ), // L=0 Rn=7 list=ff: stored base UNKNOWN, defined encoding
        (0xc801, 0, "ldmia r0, {r0}", Next, None), // L=1 Rn=0 list=01 suppresses writeback
        (0xc930, 0, "ldmia r1!, {r4, r5}", Next, None), // L=1 Rn=1 list=30 writeback
        (
            0xcfff,
            0,
            "ldmia r7, {r0, r1, r2, r3, r4, r5, r6, r7}",
            Next,
            None,
        ), // L=1 Rn=7 list=ff suppresses writeback
    ]);
}

#[test]
fn conditional_branches_traps_and_unconditional_branches() {
    check(&[
        (0xd000, 0x1000, "beq 0x0000_1004", Branch, Some(0x1004)), // cond=0 imm8=0
        (0xd101, 0x1000, "bne 0x0000_1006", Branch, Some(0x1006)), // cond=1 imm8=1 scaled2
        (0xd27f, 0x1000, "bcs 0x0000_1102", Branch, Some(0x1102)), // cond=2 imm8=127 => +254
        (0xd380, 0x1000, "bcc 0x0000_0f04", Branch, Some(0xf04)),  // cond=3 imm8=128 => -256
        (0xd4fe, 0x1000, "bmi 0x0000_1000", Branch, Some(0x1000)), // cond=4 imm8=254 => -4
        (0xd5ff, 0x1000, "bpl 0x0000_1002", Branch, Some(0x1002)), // cond=5 imm8=255 => -2
        (0xd600, 0x1000, "bvs 0x0000_1004", Branch, Some(0x1004)), // cond=6 imm8=0
        (0xd700, 0x1000, "bvc 0x0000_1004", Branch, Some(0x1004)), // cond=7 imm8=0
        (0xd800, 0x1000, "bhi 0x0000_1004", Branch, Some(0x1004)), // cond=8 imm8=0
        (0xd900, 0x1000, "bls 0x0000_1004", Branch, Some(0x1004)), // cond=9 imm8=0
        (0xda00, 0x1000, "bge 0x0000_1004", Branch, Some(0x1004)), // cond=10 imm8=0
        (0xdb00, 0x1000, "blt 0x0000_1004", Branch, Some(0x1004)), // cond=11 imm8=0
        (0xdc00, 0x1000, "bgt 0x0000_1004", Branch, Some(0x1004)), // cond=12 imm8=0
        (0xdd00, 0x1000, "ble 0x0000_1004", Branch, Some(0x1004)), // cond=13 imm8=0
        (0xd080, 0, "beq 0xffff_ff04", Branch, Some(0xffff_ff04)), // cond=0 imm8=128 => -256 wrapping
        (0xd001, 0xffff_fffc, "beq 0x0000_0002", Branch, Some(2)), // cond=0 imm8=1 PC wraps
        (0xde00, 0, "udf #0", Exception, None),                    // cond slot=14 imm8=0
        (0xdeff, 0, "udf #0xff", Exception, None),                 // cond slot=14 imm8=255
        (0xdf00, 0, "svc #0", Exception, None),                    // cond slot=15 imm8=0
        (0xdfff, 0, "svc #0xff", Exception, None),                 // cond slot=15 imm8=255
        (0xe000, 0x1000, "b 0x0000_1004", Branch, Some(0x1004)),   // imm11=0
        (0xe001, 0x1000, "b 0x0000_1006", Branch, Some(0x1006)),   // imm11=1 scaled2
        (0xe3ff, 0x1000, "b 0x0000_1802", Branch, Some(0x1802)),   // imm11=1023 => +2046
        (0xe400, 0x1000, "b 0x0000_0804", Branch, Some(0x804)),    // imm11=1024 => -2048
        (0xe7fe, 0x1000, "b 0x0000_1000", Branch, Some(0x1000)),   // imm11=2046 => -4
        (0xe7ff, 0x1000, "b 0x0000_1002", Branch, Some(0x1002)),   // imm11=2047 => -2
        (0xe400, 0, "b 0xffff_f804", Branch, Some(0xffff_f804)),   // imm11=1024 => -2048 wraps
        (0xe000, 0xffff_fffe, "b 0x0000_0002", Branch, Some(2)), // imm11=0 PC wraps without alignment
    ]);
}

#[test]
fn unallocated_and_unpredictable_encodings() {
    for half in [
        0x4500u16, // special CMP N=0 Rm=0 Rn=0: both low
        0x4578,    // special CMP Rm=PC
        0x4587,    // special CMP Rn=PC
        0x44ff,    // ADD PC,PC
        0x4701,    // BX fixed low bits nonzero
        0x4781,    // BLX fixed low bits nonzero
        0x47f8,    // BLX Rm=PC
        0xb400,    // PUSH empty list and M=0
        0xbc00,    // POP empty list and P=0
        0xb600,    // unallocated miscellaneous encoding
        0xb651,    // SETEND fixed low bits nonzero
        0xb660,    // CPSIE AIF=000
        0xb670,    // CPSID AIF=000
        0xb668,    // CPS reserved bit3
        0xba80,    // REV op=10 unallocated
        0xbf50,    // ARMv7 unallocated hint, not an ARMv8 SEVL alias
        0xbff8,    // IT firstcond=1111
        0xbfec,    // IT AL with an Else slot
        0xc000,    // STM empty list
        0xc800,    // LDM empty list
    ] {
        let i = decode(&half.to_le_bytes(), 0, Mode::Thumb);
        assert_eq!(
            (i.len, i.undefined, i.flow, i.target, i.cond),
            (2, true, Next, None, 14),
            "{half:04x}"
        );
        assert_eq!(i.text.as_str(), format!(".short 0x{half:04x}"));
    }
}

#[test]
fn thumb32_prefixes_and_mixed_stream_boundaries() {
    for half in [0xe800u16, 0xefff, 0xf000, 0xf7ff, 0xf800, 0xffff] {
        let [a, b] = half.to_le_bytes();
        let bytes = [a, b, 0x34, 0x12];
        for len in 2..4 {
            let i = decode(&bytes[..len], 0, Mode::Thumb);
            assert_eq!((i.len, i.undefined, i.text.as_str()), (0, true, ""));
        }
        let i = decode(&bytes, 0, Mode::Thumb);
        assert_eq!(i.len, 4);
        assert!(!i.text.as_str().is_empty());
        if i.undefined {
            assert_eq!((i.flow, i.target, i.cond), (Next, None, 14));
            assert_eq!(i.text.as_str(), format!(".word 0x{half:04x}1234"));
        }
    }
    // Every wide instruction's second halfword could itself decode as a T16
    // or as a wide prefix. Only its first halfword determines the boundary.
    let stream = [
        0x01, 0x20, 0x00, 0xe8, 0x00, 0xbf, 0x08, 0x40, 0x00, 0xf0, 0xff, 0xff, 0x70, 0x47, 0x00,
        0xf8, 0x01, 0x20, 0x00, 0xbf,
    ];
    let expected = [
        (0, 2, "movs r0, #1"),
        (2, 4, ".word 0xe800bf00"),
        (6, 2, "ands r0, r1"),
        (8, 4, "bl 0x0000_200a"),
        (12, 2, "bx lr"),
        (14, 4, "strb.w r2, [r0, r1]"),
        (18, 2, "nop"),
    ];
    let mut offset = 0;
    for (boundary, len, text) in expected {
        assert_eq!(offset, boundary);
        let i = decode(&stream[offset..], 0x1000 + offset as u32, Mode::Thumb);
        assert_eq!((i.len, i.text.as_str(), i.undefined), (len, text, boundary == 2));
        offset += i.len as usize;
    }
    assert_eq!(offset, stream.len());
}

#[test]
fn all_halfwords_in_pseudorandom_order_never_panic() {
    // Odd stride is a permutation modulo 2^16: visits every halfword once,
    // rather than relying on random sampling to happen to cover all values.
    let mut half = 0x6a09u16;
    let mut decoder = Decoder::new(Mode::Thumb);
    for count in 0..65536u32 {
        half = half.wrapping_add(40503);
        let [a, b] = half.to_le_bytes();
        let bytes = [a, b, (count >> 8) as u8, count as u8];
        let i = decode(&bytes, count.wrapping_mul(2), Mode::Thumb);
        assert_eq!(i.len, if half >> 11 >= 29 { 4 } else { 2 });
        assert!(!i.text.as_str().is_empty());
        assert!(i.text.as_str().is_ascii());
        assert!(i.text.as_str().len() <= 96);
        if i.undefined {
            assert_eq!((i.flow, i.target), (Next, None));
        }
        // Exercise the same complete halfword space with live IT state, too.
        // A fresh four-slot block ensures every encoding is seen in a block.
        decoder.reset_it();
        decoder.decode(&0xbf05u16.to_le_bytes(), 0);
        let in_it = decoder.decode(&bytes, count.wrapping_mul(2));
        assert_eq!(in_it.len, i.len);
        assert!(in_it.text.as_str().is_ascii());
        let next = decoder.decode(&0x3001u16.to_le_bytes(), 2);
        assert_eq!((next.cond, next.text.as_str()), (0, "addeq r0, #1"));
    }
}
