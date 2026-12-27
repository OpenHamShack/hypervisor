mod thumb32_common;
use armdis::{Flow, Mode, decode};
use thumb32_common::bytes;

#[test]
fn literals_pc_loads_and_table_bases() {
    use Flow::{Indirect, Next, Return};
    let cases = [
        (
            0xf8df,
            0x2007,
            0x1002,
            "ldr.w r2, [pc, #7] ; 0x0000_100b",
            Next,
            Some(0x100b),
        ), // U=1 Rt=2 imm12=7 Align(PC,4)=1004
        (
            0xf85f,
            0x2007,
            0x1002,
            "ldr.w r2, [pc, #-7] ; 0x0000_0ffd",
            Next,
            Some(0xffd),
        ), // U=0 same PC
        (
            0xf89f,
            0x2007,
            0x1002,
            "ldrb.w r2, [pc, #7] ; 0x0000_100b",
            Next,
            Some(0x100b),
        ), // byte U=1
        (
            0xf8bf,
            0x2007,
            0x1002,
            "ldrh.w r2, [pc, #7] ; 0x0000_100b",
            Next,
            Some(0x100b),
        ), // halfword U=1
        (
            0xf99f,
            0x2007,
            0x1002,
            "ldrsb.w r2, [pc, #7] ; 0x0000_100b",
            Next,
            Some(0x100b),
        ), // signed byte U=1
        (
            0xf93f,
            0x2007,
            0x1002,
            "ldrsh.w r2, [pc, #-7] ; 0x0000_0ffd",
            Next,
            Some(0xffd),
        ), // signed halfword U=0
        (
            0xf8df,
            0x2004,
            0xfffffffe,
            "ldr.w r2, [pc, #4] ; 0x0000_0004",
            Next,
            Some(4),
        ), // PC wraps before align
        (
            0xf85f,
            0x2004,
            0,
            "ldr.w r2, [pc, #-4] ; 0x0000_0000",
            Next,
            Some(0),
        ), // negative literal wraps to zero
        (
            0xf8df,
            0xf004,
            0x1000,
            "ldr.w pc, [pc, #4] ; 0x0000_1008",
            Indirect,
            Some(0x1008),
        ), // Rt=15 loads PC, target remains literal address
        (0xf8d1, 0xf004, 0, "ldr.w pc, [r1, #4]", Indirect, None), // Rt=15 Rn=1
        (0xf85d, 0xfb04, 0, "pop.w {pc}", Return, None),           // SP post +4 W=1 Rt=15
        (0xe8bd, 0x8030, 0, "pop.w {r4, r5, pc}", Return, None),   // SP IA! PC in list
        (
            0xe8b1,
            0x8030,
            0,
            "ldmia.w r1!, {r4, r5, pc}",
            Indirect,
            None,
        ), // non-stack list PC write
        (
            0xe9df,
            0x2302,
            0x1002,
            "ldrd r2, r3, [pc, #8] ; 0x0000_100c",
            Next,
            Some(0x100c),
        ), // P=1 U=1 W=0 imm8=2 scaled4
        (
            0xe95f,
            0x2302,
            0x1002,
            "ldrd r2, r3, [pc, #-8] ; 0x0000_0ffc",
            Next,
            Some(0xffc),
        ), // P=1 U=0 W=0
        (
            0xf20f,
            0x0207,
            0x1002,
            "adr.w r2, #7 ; 0x0000_100b",
            Next,
            Some(0x100b),
        ), // ADDW Rn=15 imm12=7
        (
            0xf2af,
            0x0207,
            0x1002,
            "adr.w r2, #-7 ; 0x0000_0ffd",
            Next,
            Some(0xffd),
        ), // SUBW Rn=15 imm12=7
        (
            0xf89f,
            0xf007,
            0x1002,
            "pld [pc, #7] ; 0x0000_100b",
            Next,
            Some(0x100b),
        ), // byte Rt=15 preload literal
        (
            0xf8bf,
            0xf007,
            0x1002,
            "pld [pc, #7] ; 0x0000_100b",
            Next,
            Some(0x100b),
        ), // halfword literal Rt=15 also PLD
        (
            0xf99f,
            0xf007,
            0x1002,
            "pli [pc, #7] ; 0x0000_100b",
            Next,
            Some(0x100b),
        ), // signed byte Rt=15 instruction prefetch
        (0xf9bf, 0xf007, 0, "nop.w", Next, None), // signed halfword literal Rt=15 unallocated NOP hint
        (
            0xe8df,
            0xf002,
            0x1002,
            "tbb [pc, r2]",
            Indirect,
            Some(0x1006),
        ), // Rn=15 H=0; table base PC is NOT aligned
        (
            0xe8df,
            0xf012,
            0x1002,
            "tbh [pc, r2, lsl #1]",
            Indirect,
            Some(0x1006),
        ), // Rn=15 H=1
        (0xe8d1, 0xf002, 0x1002, "tbb [r1, r2]", Indirect, None), // Rn=1 register contents unavailable
        (
            0xe8d1,
            0xf012,
            0x1002,
            "tbh [r1, r2, lsl #1]",
            Indirect,
            None,
        ), // Rn=1 H=1
        (
            0xe8df,
            0xf002,
            0xfffffffe,
            "tbb [pc, r2]",
            Indirect,
            Some(2),
        ), // PC wraps without alignment
    ];
    for (a, b, addr, text, flow, target) in cases {
        let i = decode(&bytes(a, b), addr, Mode::Thumb);
        assert_eq!(
            (i.len, i.undefined, i.cond),
            (4, false, 14),
            "{a:04x} {b:04x}: {}",
            i.text
        );
        assert_eq!(
            (i.text.as_str(), i.flow, i.target),
            (text, flow, target),
            "{a:04x} {b:04x}"
        );
    }
}

#[test]
fn generic_coprocessors_share_cp15_names_and_thumb_pc_bias() {
    let cases = [
        (0xee11, 0x0f10, "mrc p15, 0, r0, c1, c0, 0 ; SCTLR", None), // op1=0 CRn=1 Rt=0 cp=15 op2=0 CRm=0
        (0xee01, 0x0f10, "mcr p15, 0, r0, c1, c0, 0 ; SCTLR", None), // L=0 same fields
        (0xee21, 0x2304, "cdp p3, 2, c2, c1, c4, 0", None), // opc1=2 CRd=2 CRn=1 CRm=4 cp=3
        (0xfe21, 0x2304, "cdp2 p3, 2, c2, c1, c4, 0", None), // unconditional coprocessor allocation
        (0xec41, 0x2304, "mcrr p3, 0, r2, r1, c4", None),   // L=0 Rt=2 Rt2=1 CRm=4 op=0
        (0xec51, 0x2304, "mrrc p3, 0, r2, r1, c4", None),   // L=1 same fields
        (0xed91, 0x2304, "ldc p3, c2, [r1, #0x10]", None),  // P=1 U=1 W=0 L=1 imm8=4
        (0xed81, 0x2304, "stc p3, c2, [r1, #0x10]", None),  // P=1 U=1 W=0 L=0
        (
            0xed9f,
            0x2304,
            "ldc p3, c2, [pc, #0x10] ; 0x0000_1014",
            Some(0x1014),
        ), // aligned Thumb PC=1004, not A32 PC=1008
        (
            0xfd9f,
            0x2304,
            "ldc2 p3, c2, [pc, #0x10] ; 0x0000_1014",
            Some(0x1014),
        ), // cop2 literal bias too
    ];
    for (a, b, text, target) in cases {
        let i = decode(&bytes(a, b), 0x1002, Mode::Thumb);
        assert_eq!(
            (i.len, i.undefined, i.cond),
            (4, false, 14),
            "{a:04x} {b:04x}: {}",
            i.text
        );
        assert_eq!(
            (i.text.as_str(), i.flow, i.target),
            (text, Flow::Next, target)
        );
    }
}
