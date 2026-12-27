// DDI 0406C.d A6.3.4, A8 and B9. Addresses intentionally retain wrapping
// u32 semantics. No synthetic Thumb state bit is included in targets.
mod thumb32_common;
use armdis::{Decoder, Extension, Flow, Mode, decode};
use thumb32_common::bytes;

#[test]
fn branches_sign_rules_range_limits_and_exchange_alignment() {
    use Flow::{Branch, Call};
    let cases = [
        (
            0xf000,
            0xb800,
            0x1000,
            "b.w 0x0000_1004",
            Branch,
            0x1004,
            14,
        ), // S=0 J1=J2=1 imm10=imm11=0 => 0
        (
            0xf3ff,
            0x97ff,
            0x1000,
            "b.w 0x0100_1002",
            Branch,
            0x01001002,
            14,
        ), // S=0 J1=J2=0 imm10=3ff imm11=7ff => +16777214
        (
            0xf400,
            0x9000,
            0x1000,
            "b.w 0xff00_1004",
            Branch,
            0xff001004,
            14,
        ), // S=1 J1=J2=0 imm10=imm11=0 => -16777216
        (
            0xf7ff,
            0xbfff,
            0x1000,
            "b.w 0x0000_1002",
            Branch,
            0x1002,
            14,
        ), // S=1 J1=J2=1 imm10=3ff imm11=7ff => -2
        (0xf000, 0xf800, 0x1000, "bl 0x0000_1004", Call, 0x1004, 14), // S=0 J1=J2=1 imm=0
        (
            0xf3ff,
            0xd7ff,
            0x1000,
            "bl 0x0100_1002",
            Call,
            0x01001002,
            14,
        ), // maximum positive BL
        (
            0xf400,
            0xd000,
            0x1000,
            "bl 0xff00_1004",
            Call,
            0xff001004,
            14,
        ), // minimum negative BL
        (0xf7ff, 0xffff, 0x1000, "bl 0x0000_1002", Call, 0x1002, 14), // -2 BL
        (
            0xf000,
            0xf802,
            0x003ffffa,
            "bl 0x0040_0002",
            Call,
            0x00400002,
            14,
        ), // +4 crosses 4 MiB boundary
        (0xf000, 0xf800, 0xfffffffe, "bl 0x0000_0002", Call, 2, 14),  // PC wraps
        (0xf000, 0xe800, 0x1002, "blx 0x0000_1004", Call, 0x1004, 14), // PC align4 before adding; H=0
        (0xf000, 0xe802, 0x1002, "blx 0x0000_1008", Call, 0x1008, 14), // imm10L=1 => +4
        (
            0xf3ff,
            0xc7fe,
            0x1002,
            "blx 0x0100_1000",
            Call,
            0x01001000,
            14,
        ), // max ARM-aligned positive displacement
        (
            0xf400,
            0xc000,
            0x1002,
            "blx 0xff00_1004",
            Call,
            0xff001004,
            14,
        ), // min ARM displacement
        (
            0xf000,
            0x8000,
            0x1000,
            "beq.w 0x0000_1004",
            Branch,
            0x1004,
            0,
        ), // cond=0000 S=0 J2=J1=0 imm6=imm11=0
        (
            0xf07f,
            0xafff,
            0x1000,
            "bne.w 0x0010_1002",
            Branch,
            0x101002,
            1,
        ), // cond=0001 S=0 J2=J1=1 imm6=3f imm11=7ff => +1048574
        (
            0xf480,
            0x8000,
            0x1000,
            "bcs.w 0xfff0_1004",
            Branch,
            0xfff01004,
            2,
        ), // cond=0010 S=1 J2=J1=0 imm=0 => -1048576
        (
            0xf57f,
            0xafff,
            0x1000,
            "bpl.w 0x0000_1002",
            Branch,
            0x1002,
            5,
        ), // cond=0101 S=1 J2=J1=1 imm6=3f imm11=7ff => -2
        (0xf000, 0xb000, 0, "b.w 0x0040_0004", Branch, 0x400004, 14),  // S=0 J1=1 J2=0 => I1=0 I2=1
        (0xf000, 0x9800, 0, "b.w 0x0080_0004", Branch, 0x800004, 14),  // S=0 J1=0 J2=1 => I1=1 I2=0
        (0xf000, 0xa000, 0, "beq.w 0x0004_0004", Branch, 0x40004, 0), // conditional J1=1 J2=0 are used directly
        (0xf000, 0x8800, 0, "beq.w 0x0008_0004", Branch, 0x80004, 0), // conditional J1=0 J2=1
    ];
    for (a, b, addr, text, flow, target, cond) in cases {
        let i = decode(&bytes(a, b), addr, Mode::Thumb);
        assert_eq!(
            (i.len, i.undefined, i.cond),
            (4, false, cond),
            "{a:04x} {b:04x}: {}",
            i.text
        );
        assert_eq!(
            (i.text.as_str(), i.flow, i.target),
            (text, flow, Some(target)),
            "{a:04x} {b:04x}"
        );
    }
}

#[test]
fn control_and_system() {
    // Fields: first-half op; second-half fixed 8, mask/option/immediate.
    let cases = [
        (0xf3af, 0x8000, "nop.w", Flow::Next, None), // hint op=0
        (0xf3af, 0x8001, "yield.w", Flow::Next, None), // hint op=1
        (0xf3af, 0x8002, "wfe.w", Flow::Next, None), // hint op=2
        (0xf3af, 0x8003, "wfi.w", Flow::Next, None), // hint op=3
        (0xf3af, 0x8004, "sev.w", Flow::Next, None), // hint op=4
        (0xf3af, 0x80f5, "dbg #5", Flow::Next, None), // hint op=1111 option=5
        (0xf3bf, 0x8f2f, "clrex", Flow::Next, None), // op=0010 fixed option=1111
        (0xf3bf, 0x8f4f, "dsb sy", Flow::Next, None), // op=0100 option=1111
        (0xf3bf, 0x8f4e, "dsb st", Flow::Next, None), // op=0100 option=1110
        (0xf3bf, 0x8f5b, "dmb ish", Flow::Next, None), // op=0101 option=1011
        (0xf3bf, 0x8f5a, "dmb ishst", Flow::Next, None), // op=0101 option=1010
        (0xf3bf, 0x8f57, "dmb nsh", Flow::Next, None), // op=0101 option=0111
        (0xf3bf, 0x8f56, "dmb nshst", Flow::Next, None), // op=0101 option=0110
        (0xf3bf, 0x8f53, "dmb osh", Flow::Next, None), // op=0101 option=0011
        (0xf3bf, 0x8f52, "dmb oshst", Flow::Next, None), // op=0101 option=0010
        (0xf3bf, 0x8f50, "dmb #0", Flow::Next, None), // reserved option retains numeric spelling
        (0xf3bf, 0x8f6f, "isb sy", Flow::Next, None), // op=0110 option=1111
        (0xf3bf, 0x8f61, "isb #1", Flow::Next, None), // noncanonical ISB option
        (0xf3ef, 0x8200, "mrs r2, cpsr", Flow::Next, None), // R=0 Rd=2
        (0xf3ff, 0x8200, "mrs r2, spsr", Flow::Next, None), // R=1 Rd=2
        (0xf381, 0x8800, "msr cpsr_f, r1", Flow::Next, None), // R=0 Rn=1 mask=1000
        (0xf391, 0x8f00, "msr spsr_fsxc, r1", Flow::Next, None), // R=1 Rn=1 mask=1111
        (
            0xf3e0,
            0x8220,
            "mrs r2, r8_usr",
            Flow::Next,
            Some(Extension::Virtualization),
        ), // R=0 M=0 M1=0 Rd=2
        (
            0xf3e1,
            0x8230,
            "mrs r2, sp_irq",
            Flow::Next,
            Some(Extension::Virtualization),
        ), // R=0 M=1 M1=1 Rd=2
        (
            0xf3fe,
            0x8230,
            "mrs r2, spsr_hyp",
            Flow::Next,
            Some(Extension::Virtualization),
        ), // R=1 M=1 M1=14 Rd=2
        (
            0xf381,
            0x8e30,
            "msr elr_hyp, r1",
            Flow::Next,
            Some(Extension::Virtualization),
        ), // R=0 M=1 M1=14 Rn=1
        (
            0xf391,
            0x8e20,
            "msr spsr_fiq, r1",
            Flow::Next,
            Some(Extension::Virtualization),
        ), // R=1 M=0 M1=14 Rn=1
        (0xf3af, 0x8440, "cpsie.w i", Flow::Next, None), // imod=10 M=0 AIF=010 mode=0
        (0xf3af, 0x86e0, "cpsid.w aif", Flow::Next, None), // imod=11 M=0 AIF=111 mode=0
        (0xf3af, 0x8113, "cps #0x13", Flow::Next, None), // imod=00 M=1 AIF=000 mode=13
        (0xf3af, 0x8753, "cpsid.w i, #0x13", Flow::Next, None), // imod=11 M=1 AIF=010 mode=13
        (0xf3de, 0x8f04, "subs.w pc, lr, #4", Flow::Exception, None), // SUBS PC,LR imm8=4
        (
            0xf3de,
            0x8f00,
            "eret",
            Flow::Exception,
            Some(Extension::Virtualization),
        ), // imm8=0 alias
        (0xf3c1, 0x8f00, "bxj r1", Flow::Indirect, None), // Rm=1 fixed 8f00
        (
            0xf7e1,
            0x8234,
            "hvc #0x1234",
            Flow::Exception,
            Some(Extension::Virtualization),
        ), // imm4=1 imm12=234
        (0xf7f5, 0x8000, "smc #5", Flow::Exception, None), // imm4=5 fixed 8000
        (0xf7f1, 0xa234, "udf.w #0x1234", Flow::Exception, None), // imm4=1 imm12=234
        (0xe82d, 0xc013, "srsdb sp!, #0x13", Flow::Next, None), // op=00 W=1 L=0 Rn=13 mode=13
        (0xe9ad, 0xc013, "srsia sp!, #0x13", Flow::Next, None), // op=11 W=1 L=0 Rn=13 mode=13
        (0xe830, 0xc000, "rfedb r0!", Flow::Exception, None), // op=00 W=1 L=1 Rn=0
        (0xe9b0, 0xc000, "rfeia r0!", Flow::Exception, None), // op=11 W=1 L=1 Rn=0
    ];
    for (a, b, text, flow, extension) in cases {
        let i = decode(&bytes(a, b), 0x1000, Mode::Thumb);
        assert_eq!(
            (i.len, i.undefined, i.cond),
            (4, false, 14),
            "{a:04x} {b:04x}: {}",
            i.text
        );
        assert_eq!(i.text.as_str(), text, "{a:04x} {b:04x}");
        assert_eq!(
            (i.flow, i.target, i.extension),
            (flow, None, extension),
            "{text}"
        );
    }
}

#[test]
fn wide_predication_and_it_legality() {
    for (a, b, text, flow, target) in [
        (0xf04f, 0x0201, "moveq.w r2, #1", Flow::Next, None), // MOV modified S=0 Rn=15 imm12=1
        (0xf05f, 0x0201, "movseq.w r2, #1", Flow::Next, None), // explicit S=1 survives IT
        (0xf8d1, 0x2004, "ldreq.w r2, [r1, #4]", Flow::Next, None), // imm12=4 Rn=1 Rt=2
        (0xf000, 0xb800, "beq.w 0x0000_0006", Flow::Branch, Some(6)), // unconditional encoding, IT supplies EQ
        (0xf000, 0xf800, "bleq 0x0000_0006", Flow::Call, Some(6)),    // BL imm=0
        (0xe8bd, 0x8030, "popeq.w {r4, r5, pc}", Flow::Return, None), // IA SP! list=8030
        (
            0xee11,
            0x0f10,
            "mrceq p15, 0, r0, c1, c0, 0 ; SCTLR",
            Flow::Next,
            None,
        ), // CP15 CRn=1 op1=op2=0
    ] {
        let mut d = Decoder::new(Mode::Thumb);
        d.decode(&0xbf08u16.to_le_bytes(), 0); // one-slot EQ
        let i = d.decode(&bytes(a, b), 2);
        assert_eq!(
            (i.len, i.undefined, i.cond),
            (4, false, 0),
            "{a:04x} {b:04x}: {}",
            i.text
        );
        assert_eq!((i.text.as_str(), i.flow, i.target), (text, flow, target));
        assert_eq!(
            d.decode(&0x2001u16.to_le_bytes(), 6).text.as_str(),
            "movs r0, #1"
        );
    }
    for (a, b) in [
        (0xf000, 0xb800),
        (0xf000, 0xf800),
        (0xe8d1, 0xf002),
        (0xe8bd, 0x8030),
        (0xf3de, 0x8f04),
    ] {
        let mut d = Decoder::new(Mode::Thumb);
        d.decode(&0xbf04u16.to_le_bytes(), 0); // two-slot EQ: PC writes cannot precede last
        assert!(d.decode(&bytes(a, b), 2).undefined);
        assert_eq!(
            d.decode(&0x2001u16.to_le_bytes(), 6).text.as_str(),
            "moveq r0, #1"
        );
    }
    for (a, b) in [
        (0xf000, 0x8000),
        (0xf3af, 0x8440),
        (0xe82d, 0xc013),
        (0xe830, 0xc000),
        (0xf7e0, 0x8000),
        (0xf7f0, 0x8000),
    ] {
        let mut d = Decoder::new(Mode::Thumb);
        d.decode(&0xbf08u16.to_le_bytes(), 0);
        assert!(d.decode(&bytes(a, b), 2).undefined, "{a:04x} {b:04x}");
    }
}

#[test]
fn udf_is_deprecated_but_defined_in_early_it_and_cop2_is_predicated() {
    let mut d = Decoder::new(Mode::Thumb);
    d.decode(&0xbf04u16.to_le_bytes(), 0); // ITT EQ, mask=0100
    let i = d.decode(&bytes(0xf7f1, 0xa234), 2); // UDF imm4=1 imm12=234
    assert_eq!(
        (i.undefined, i.cond, i.text.as_str(), i.flow),
        (false, 0, "udfeq.w #0x1234", Flow::Exception)
    );
    let i = d.decode(&bytes(0xfe11, 0x0f10), 6); // MRC2 CP15 CRn=1 Rt=0
    assert_eq!(
        (i.undefined, i.cond, i.text.as_str(), i.flow),
        (false, 0, "mrc2eq p15, 0, r0, c1, c0, 0 ; SCTLR", Flow::Next)
    );
}
