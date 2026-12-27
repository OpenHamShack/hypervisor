mod simd_common;
use armdis::{Mode, decode};
use simd_common::{bytes, check};

// DDI 0406C.d A7.5-A7.8/A8. Fields in these paired A32/T32 cases:
// arithmetic: opc1=0,1,2,3,8; op=bit6; sz=0/1. s0,s1,s2 use
// Vd=0,D=0,Vn=0,N=1,Vm=1,M=0; d16,d17,d18 use 0:1,1:1,2:1.
// Unary/compare/convert: opc1=11, opc2=Vn=0,1,4,5,7,8,10..15;
// bit7 selects the operation/signedness/rounding, sz selects float width.
// Fixed forms use sx=bit7, imm5=imm4:i (bits3:0,5), fbits=16/32-imm5.
// Transfers use L=bit20, Rt=12 or 2, Rt2=3; d31=Vm:M=15:1,
// s31=Vn:N=15:1; lane opc1/opc2 select 8:7,16:3,32:1.
// Memory: P/U/W/L vary independently; Rn=2 or13, imm8=255/1/3/4/6.
// LLVM tools output cross-checks these synthetic words only. Deliberate text
// differences: float zero is #0.0, addresses use hex, lists are enumerated.
#[test]
fn vfp_known_encodings_in_both_modes() {
    check(&[
        (0xee000a81, "vmla.f32 s0, s1, s2"),
        (0xee000ac1, "vmls.f32 s0, s1, s2"),
        (0xee100ac1, "vnmla.f32 s0, s1, s2"),
        (0xee100a81, "vnmls.f32 s0, s1, s2"),
        (0xee200a81, "vmul.f32 s0, s1, s2"),
        (0xee200ac1, "vnmul.f32 s0, s1, s2"),
        (0xee300a81, "vadd.f32 s0, s1, s2"),
        (0xee300ac1, "vsub.f32 s0, s1, s2"),
        (0xee800a81, "vdiv.f32 s0, s1, s2"),
        (0xee410ba2, "vmla.f64 d16, d17, d18"),
        (0xee410be2, "vmls.f64 d16, d17, d18"),
        (0xee510be2, "vnmla.f64 d16, d17, d18"),
        (0xee510ba2, "vnmls.f64 d16, d17, d18"),
        (0xee610ba2, "vmul.f64 d16, d17, d18"),
        (0xee610be2, "vnmul.f64 d16, d17, d18"),
        (0xee710ba2, "vadd.f64 d16, d17, d18"),
        (0xee710be2, "vsub.f64 d16, d17, d18"),
        (0xeec10ba2, "vdiv.f64 d16, d17, d18"),
        (0xeeb00a6f, "vmov.f32 s0, s31"),
        (0xeeb00aef, "vabs.f32 s0, s31"),
        (0xeeb10a6f, "vneg.f32 s0, s31"),
        (0xeeb10aef, "vsqrt.f32 s0, s31"),
        (0xeef0fb60, "vmov.f64 d31, d16"),
        (0xeef0fbe0, "vabs.f64 d31, d16"),
        (0xeef1fb60, "vneg.f64 d31, d16"),
        (0xeef1fbe0, "vsqrt.f64 d31, d16"),
        (0xeeb40a60, "vcmp.f32 s0, s1"),
        (0xeeb40ae0, "vcmpe.f32 s0, s1"),
        (0xeef5fa40, "vcmp.f32 s31, #0.0"),
        (0xeef5fac0, "vcmpe.f32 s31, #0.0"),
        (0xeef40b6f, "vcmp.f64 d16, d31"),
        (0xeef40bef, "vcmpe.f64 d16, d31"),
        (0xeef5fb40, "vcmp.f64 d31, #0.0"),
        (0xeef5fbc0, "vcmpe.f64 d31, #0.0"),
        (0xeef7fbef, "vcvt.f32.f64 s31, d31"),
        (0xeef7faef, "vcvt.f64.f32 d31, s31"),
        (0xeeb80aef, "vcvt.f32.s32 s0, s31"),
        (0xeeb80a6f, "vcvt.f32.u32 s0, s31"),
        (0xeef8fbef, "vcvt.f64.s32 d31, s31"),
        (0xeef8fb6f, "vcvt.f64.u32 d31, s31"),
        (0xeefdfac0, "vcvt.s32.f32 s31, s0"),
        (0xeefcfac0, "vcvt.u32.f32 s31, s0"),
        (0xeefdfa40, "vcvtr.s32.f32 s31, s0"),
        (0xeefcfa40, "vcvtr.u32.f32 s31, s0"),
        (0xeefdfbef, "vcvt.s32.f64 s31, d31"),
        (0xeefcfbef, "vcvt.u32.f64 s31, d31"),
        (0xeefdfb6f, "vcvtr.s32.f64 s31, d31"),
        (0xeefcfb6f, "vcvtr.u32.f64 s31, d31"),
        (0xeeba0a67, "vcvt.f32.s16 s0, s0, #1"),
        (0xeebb0a40, "vcvt.f32.u16 s0, s0, #16"),
        (0xeeba0aef, "vcvt.f32.s32 s0, s0, #1"),
        (0xeebb0ac0, "vcvt.f32.u32 s0, s0, #32"),
        (0xeebe0a67, "vcvt.s16.f32 s0, s0, #1"),
        (0xeebf0a40, "vcvt.u16.f32 s0, s0, #16"),
        (0xeebe0aef, "vcvt.s32.f32 s0, s0, #1"),
        (0xeebf0ac0, "vcvt.u32.f32 s0, s0, #32"),
        (0xeefafb67, "vcvt.f64.s16 d31, d31, #1"),
        (0xeefbfb40, "vcvt.f64.u16 d31, d31, #16"),
        (0xeefafbef, "vcvt.f64.s32 d31, d31, #1"),
        (0xeefbfbc0, "vcvt.f64.u32 d31, d31, #32"),
        (0xeefefb67, "vcvt.s16.f64 d31, d31, #1"),
        (0xeefffb40, "vcvt.u16.f64 d31, d31, #16"),
        (0xeefefbef, "vcvt.s32.f64 d31, d31, #1"),
        (0xeefffbc0, "vcvt.u32.f64 d31, d31, #32"),
        (0xee0fca90, "vmov s31, r12"),
        (0xee1fca90, "vmov r12, s31"),
        (0xec432b3f, "vmov d31, r2, r3"),
        (0xec532b3f, "vmov r2, r3, d31"),
        (0xec432a1f, "vmov s30, s31, r2, r3"),
        (0xec532a1f, "vmov r2, r3, s30, s31"),
        (0xeef12a10, "vmrs r2, fpscr"),
        (0xeef1fa10, "vmrs APSR_nzcv, fpscr"),
        (0xeee12a10, "vmsr fpscr, r2"),
        (0xee6f2bf0, "vmov.8 d31[7], r2"),
        (0xee2f2bf0, "vmov.16 d31[3], r2"),
        (0xee2f2b90, "vmov.32 d31[1], r2"),
        (0xee7f2bf0, "vmov.s8 r2, d31[7]"),
        (0xeeff2bf0, "vmov.u8 r2, d31[7]"),
        (0xee3f2bf0, "vmov.s16 r2, d31[3]"),
        (0xeebf2bf0, "vmov.u16 r2, d31[3]"),
        (0xee3f2b90, "vmov.32 r2, d31[1]"),
        (0xeecf2b90, "vdup.8 d31, r2"),
        (0xeeae2bb0, "vdup.16 q15, r2"),
        (0xeeae2b90, "vdup.32 q15, r2"),
        (0xedd2faff, "vldr s31, [r2, #0x3fc]"),
        (0xed42faff, "vstr s31, [r2, #-0x3fc]"),
        (0xedd2fb00, "vldr d31, [r2]"),
        (0xedc2fb01, "vstr d31, [r2, #4]"),
        (0xed6d0b06, "vpush {d16, d17, d18}"),
        (0xecfd0b06, "vpop {d16, d17, d18}"),
        (0xed6dea03, "vpush {s29, s30, s31}"),
        (0xecfdea03, "vpop {s29, s30, s31}"),
        (0xece2eb04, "vstmia r2!, {d30, d31}"),
        (0xecd2ea03, "vldmia r2, {s29, s30, s31}"),
        (0xed62ea03, "vstmdb r2!, {s29, s30, s31}"),
        (0xed72eb04, "vldmdb r2!, {d30, d31}"),
        // A8 fused opc1=9/10, op=0/1, and half opc2=2/3, T=0/1.
        (0xeea00a81, "vfma.f32 s0, s1, s2"),
        (0xeea10b42, "vfms.f64 d0, d1, d2"),
        (0xee900ac1, "vfnma.f32 s0, s1, s2"),
        (0xee900a81, "vfnms.f32 s0, s1, s2"),
        (0xeeb20a60, "vcvtb.f32.f16 s0, s1"),
        (0xeeb31ae1, "vcvtt.f16.f32 s2, s3"),
        (0xeeb20ae0, "vcvtt.f32.f16 s0, s1"),
        (0xeeb31a61, "vcvtb.f16.f32 s2, s3"),
    ]);
}

#[test]
fn every_vfp_expand_imm_single_and_double() {
    for imm in 0..256u32 {
        // Independent bit-pattern expansion from A8 VFPExpandImm, followed
        // by the host's decimal formatter (no shared decoder arithmetic).
        let b = (imm >> 6) & 1;
        let exp32 = (!b & 1) << 7 | (if b != 0 { 0x7c } else { 0 }) | ((imm >> 4) & 3);
        let exp64 = (!b & 1) << 10 | (if b != 0 { 0x3fc } else { 0 }) | ((imm >> 4) & 3);
        let single = f32::from_bits((imm & 128) << 24 | exp32 << 23 | (imm & 15) << 19);
        let double = f64::from_bits(
            ((imm & 128) as u64) << 56 | (exp64 as u64) << 52 | ((imm & 15) as u64) << 48,
        );
        assert_eq!(single as f64, double);
        for (sz, value, reg) in [(0, single as f64, "s0"), (256, double, "d0")] {
            let value = if value.fract() == 0.0 {
                format!("{value:.1}")
            } else {
                format!("{value}")
            };
            let expected = format!("vmov.f{} {reg}, #{value}", if sz == 0 { 32 } else { 64 });
            let w = 0xeeb00a00 | sz | ((imm & 0xf0) << 12) | (imm & 15);
            for mode in [Mode::Arm, Mode::Thumb] {
                let i = decode(&bytes(w, mode), 0, mode);
                assert!(!i.undefined);
                assert_eq!(i.text.as_str(), expected, "{mode:?} imm={imm:02x} sz={sz}");
            }
        }
    }
}

#[test]
fn conditions_literals_and_long_lists() {
    use armdis::{Decoder, Flow};
    let i = decode(&0x1e300a81u32.to_le_bytes(), 0, Mode::Arm);
    assert_eq!(i.text.as_str(), "vaddne.f32 s0, s1, s2");
    assert_eq!(i.cond, 1);
    let mut decoder = Decoder::new(Mode::Thumb);
    decoder.decode(&0xbf08u16.to_le_bytes(), 0);
    let i = decoder.decode(&bytes(0xee300a81, Mode::Thumb), 2);
    assert_eq!(i.text.as_str(), "vaddeq.f32 s0, s1, s2");
    assert_eq!(i.cond, 0);
    for (mode, target) in [(Mode::Arm, 0x1010), (Mode::Thumb, 0x100c)] {
        let i = decode(&bytes(0xed9f0b02, mode), 0x1002, mode);
        assert_eq!(i.target, Some(target));
        assert_eq!(i.flow, Flow::Next);
        assert!(i.text.as_str().starts_with("vldr d0, [pc, #8] ; "));
    }
    let i = decode(&0xed2d0a20u32.to_le_bytes(), 0, Mode::Arm);
    assert!(!i.undefined);
    let list = (0..32)
        .map(|r| format!("s{r}"))
        .collect::<Vec<_>>()
        .join(", ");
    assert_eq!(i.text.as_str(), format!("vpush {{{list}}}"));
}

#[test]
fn invalid_vfp_fields_remain_raw() {
    for w in [
        0xeeb50a41u32, // compare zero requires Vm:M=0
        0xeeb50a60,    // compare zero M=1
        0xeeb00a80,    // immediate fixed bit7
        0xeeb60a40,    // reserved extended opc2=6
        0xeeb90a40,    // reserved extended opc2=9
        0xee800ac1,    // VDIV op=1 is unallocated
        0xeeb20b40,    // half conversion sz=1
        0xec432a3f,    // pair of singles would run past s31
        0xec522b10,    // core pair loads two identical registers
        0xee00fa10,    // core transfer PC
        0xeee1fa10,    // VMSR from PC
        0xeef0fa10,    // VMRS PC only allowed for FPSCR
        0xeee12a90,    // system transfer fixed bit7
        0xed2d0a00,    // empty VFP list
        0xecb10b03,    // double list odd imm8
        0xecf1fb04,    // list extends beyond d31
        0xecb10b22,    // double list has more than 16 registers
        0xedbf0b02,    // literal with writeback
        0xeeba0a4f,    // fixed16 fraction underflows
    ] {
        for mode in [Mode::Arm, Mode::Thumb] {
            let i = decode(&bytes(w, mode), 0, mode);
            assert!(i.undefined, "{mode:?} {w:08x}: {}", i.text);
        }
    }
    for w in [0xee00da10, 0xeef1da10, 0xec43db10, 0xec4d2b10] {
        assert!(decode(&bytes(w, Mode::Thumb), 0, Mode::Thumb).undefined);
        assert!(!decode(&bytes(w, Mode::Arm), 0, Mode::Arm).undefined);
    }
}
