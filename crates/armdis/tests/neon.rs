mod simd_common;
use simd_common::check;

// DDI 0406C.d A7.4.1-6/A8. Paired A32/T32 fields (Thumb U=bit28):
// same length: A=bits11:8, B=bit4, U=bit24, size=bits21:20;
// q0,q1,q2 => Vd:D=0:0,Vn:N=2:0,Vm:M=4:0,Q=1.
// different length: A=0..14, size=0..2, Q is reallocated; q0,d1,d2
// => Vd:D=0:0,Vn:N=1:0,Vm:M=2:0; high-narrow uses Vn=2,Vm=4.
// scalar: A=0..13, U=Q for short forms; size=1/2; d2[3]=M:Vm=1:10
// for 16-bit, d2[1]=1:2 for 32-bit. Shift: imm6:L represents
// element width+left shift or 2*width-right shift; op=A,Q varies.
// misc: A=Vn[1:0], size=Vn[3:2], B=bits10:6 (includes Q).
// modified immediate: cmode=bits11:8, op=bit5, imm8=i:imm3:imm4;
// all shift and fixed-point counts are decimal here, unlike LLVM hex.
#[test]
fn neon_known_encodings_in_both_modes() {
    check(&[
        (0xf2020044, "vhadd.s8 q0, q1, q2"),
        (0xf3320054, "vqadd.u64 q0, q1, q2"),
        (0xf3120144, "vrhadd.u16 q0, q1, q2"),
        (0xf2020154, "vand q0, q1, q2"),
        (0xf2120154, "vbic q0, q1, q2"),
        (0xf2220154, "vorr q0, q1, q2"),
        (0xf2220152, "vmov q0, q1"),
        (0xf2320154, "vorn q0, q1, q2"),
        (0xf3020154, "veor q0, q1, q2"),
        (0xf3120154, "vbsl q0, q1, q2"),
        (0xf3220154, "vbit q0, q1, q2"),
        (0xf3320154, "vbif q0, q1, q2"),
        (0xf2220244, "vhsub.s32 q0, q1, q2"),
        (0xf3020254, "vqsub.u8 q0, q1, q2"),
        (0xf2120344, "vcgt.s16 q0, q1, q2"),
        (0xf3220354, "vcge.u32 q0, q1, q2"),
        (0xf2340442, "vshl.s64 q0, q1, q2"),
        (0xf3040452, "vqshl.u8 q0, q1, q2"),
        (0xf2140542, "vrshl.s16 q0, q1, q2"),
        (0xf3240552, "vqrshl.u32 q0, q1, q2"),
        (0xf2020644, "vmax.s8 q0, q1, q2"),
        (0xf3120654, "vmin.u16 q0, q1, q2"),
        (0xf2220744, "vabd.s32 q0, q1, q2"),
        (0xf3020754, "vaba.u8 q0, q1, q2"),
        (0xf2320844, "vadd.i64 q0, q1, q2"),
        (0xf3220844, "vsub.i32 q0, q1, q2"),
        (0xf2020854, "vtst.8 q0, q1, q2"),
        (0xf3120854, "vceq.i16 q0, q1, q2"),
        (0xf2220944, "vmla.i32 q0, q1, q2"),
        (0xf3120944, "vmls.i16 q0, q1, q2"),
        (0xf2020954, "vmul.i8 q0, q1, q2"),
        (0xf3020954, "vmul.p8 q0, q1, q2"),
        (0xf2010a02, "vpmax.s8 d0, d1, d2"),
        (0xf3210a12, "vpmin.u32 d0, d1, d2"),
        (0xf2120b44, "vqdmulh.s16 q0, q1, q2"),
        (0xf3220b44, "vqrdmulh.s32 q0, q1, q2"),
        (0xf2010b12, "vpadd.i8 d0, d1, d2"),
        (0xf2810002, "vaddl.s8 q0, d1, d2"),
        (0xf3920102, "vaddw.u16 q0, q1, d2"),
        (0xf3a10202, "vsubl.u32 q0, d1, d2"),
        (0xf2820302, "vsubw.s8 q0, q1, d2"),
        (0xf2820404, "vaddhn.i16 d0, q1, q2"),
        (0xf3920404, "vraddhn.i32 d0, q1, q2"),
        (0xf3910502, "vabal.u16 q0, d1, d2"),
        (0xf2a20604, "vsubhn.i64 d0, q1, q2"),
        (0xf3820604, "vrsubhn.i16 d0, q1, q2"),
        (0xf2a10702, "vabdl.s32 q0, d1, d2"),
        (0xf3810802, "vmlal.u8 q0, d1, d2"),
        (0xf2910902, "vqdmlal.s16 q0, d1, d2"),
        (0xf2a10a02, "vmlsl.s32 q0, d1, d2"),
        (0xf2a10b02, "vqdmlsl.s32 q0, d1, d2"),
        (0xf3910c02, "vmull.u16 q0, d1, d2"),
        (0xf2910d02, "vqdmull.s16 q0, d1, d2"),
        (0xf2810e02, "vmull.p8 q0, d1, d2"),
        (0xf392006a, "vmla.i16 q0, q1, d2[3]"),
        (0xf3a20162, "vmla.f32 q0, q1, d2[1]"),
        (0xf2a10462, "vmls.i32 d0, d1, d2[1]"),
        (0xf2a10562, "vmls.f32 d0, d1, d2[1]"),
        (0xf391026a, "vmlal.u16 q0, d1, d2[3]"),
        (0xf2a10662, "vmlsl.s32 q0, d1, d2[1]"),
        (0xf291036a, "vqdmlal.s16 q0, d1, d2[3]"),
        (0xf2a10762, "vqdmlsl.s32 q0, d1, d2[1]"),
        (0xf392086a, "vmul.i16 q0, q1, d2[3]"),
        (0xf3a20962, "vmul.f32 q0, q1, d2[1]"),
        (0xf3910a6a, "vmull.u16 q0, d1, d2[3]"),
        (0xf2a10b62, "vqdmull.s32 q0, d1, d2[1]"),
        (0xf3920c6a, "vqdmulh.s16 q0, q1, d2[3]"),
        (0xf3a20d62, "vqrdmulh.s32 q0, q1, d2[1]"),
        (0xf28f0052, "vshr.s8 q0, q1, #1"),
        (0xf38000d2, "vshr.u64 q0, q1, #64"),
        (0xf3900152, "vsra.u16 q0, q1, #16"),
        (0xf2af0252, "vrshr.s32 q0, q1, #17"),
        (0xf3880352, "vrsra.u8 q0, q1, #8"),
        (0xf3a00452, "vsri.32 q0, q1, #32"),
        (0xf28f0552, "vshl.i8 q0, q1, #7"),
        (0xf3bf05d2, "vsli.64 q0, q1, #63"),
        (0xf39f0652, "vqshlu.s16 q0, q1, #15"),
        (0xf2bf0752, "vqshl.s32 q0, q1, #31"),
        (0xf3bf07d2, "vqshl.u64 q0, q1, #63"),
        (0xf28f0812, "vshrn.i16 d0, q1, #1"),
        (0xf2900852, "vrshrn.i32 d0, q1, #16"),
        (0xf3a00812, "vqshrun.s64 d0, q1, #32"),
        (0xf3880852, "vqrshrun.s16 d0, q1, #8"),
        (0xf2900912, "vqshrn.s32 d0, q1, #16"),
        (0xf3a00912, "vqshrn.u64 d0, q1, #32"),
        (0xf3880952, "vqrshrn.u16 d0, q1, #8"),
        (0xf28f0a11, "vshll.s8 q0, d1, #7"),
        (0xf39f0a11, "vshll.u16 q0, d1, #15"),
        (0xf2880a11, "vmovl.s8 q0, d1"),
        (0xf3a00a11, "vmovl.u32 q0, d1"),
        (0xf3b20301, "vshll.i8 q0, d1, #8"),
        (0xf2a00e52, "vcvt.f32.s32 q0, q1, #32"),
        (0xf3bf0e52, "vcvt.f32.u32 q0, q1, #1"),
        (0xf2b00f52, "vcvt.s32.f32 q0, q1, #16"),
        (0xf3a10f52, "vcvt.u32.f32 q0, q1, #31"),
        (0xf3b00042, "vrev64.8 q0, q1"),
        (0xf3b400c2, "vrev32.16 q0, q1"),
        (0xf3b00142, "vrev16.8 q0, q1"),
        (0xf3b00242, "vpaddl.s8 q0, q1"),
        (0xf3b802c2, "vpaddl.u32 q0, q1"),
        (0xf3b40442, "vcls.s16 q0, q1"),
        (0xf3b804c2, "vclz.i32 q0, q1"),
        (0xf3b00542, "vcnt.8 q0, q1"),
        (0xf3b005c2, "vmvn q0, q1"),
        (0xf3b40642, "vpadal.s16 q0, q1"),
        (0xf3b006c2, "vpadal.u8 q0, q1"),
        (0xf3b80742, "vqabs.s32 q0, q1"),
        (0xf3b007c2, "vqneg.s8 q0, q1"),
        (0xf3b50042, "vcgt.s16 q0, q1, #0"),
        (0xf3b900c2, "vcge.s32 q0, q1, #0"),
        (0xf3b10142, "vceq.i8 q0, q1, #0"),
        (0xf3b501c2, "vcle.s16 q0, q1, #0"),
        (0xf3b90242, "vclt.s32 q0, q1, #0"),
        (0xf3b10342, "vabs.s8 q0, q1"),
        (0xf3b503c2, "vneg.s16 q0, q1"),
        (0xf3b90442, "vcgt.f32 q0, q1, #0.0"),
        (0xf3b904c2, "vcge.f32 q0, q1, #0.0"),
        (0xf3b90542, "vceq.f32 q0, q1, #0.0"),
        (0xf3b905c2, "vcle.f32 q0, q1, #0.0"),
        (0xf3b90642, "vclt.f32 q0, q1, #0.0"),
        (0xf3b90742, "vabs.f32 q0, q1"),
        (0xf3b907c2, "vneg.f32 q0, q1"),
        (0xf3b20042, "vswp q0, q1"),
        (0xf3b600c2, "vtrn.16 q0, q1"),
        (0xf3b20142, "vuzp.8 q0, q1"),
        (0xf3ba01c2, "vzip.32 q0, q1"),
        (0xf3b20202, "vmovn.i16 d0, q1"),
        (0xf3b60242, "vqmovun.s32 d0, q1"),
        (0xf3ba0282, "vqmovn.s64 d0, q1"),
        (0xf3b202c2, "vqmovn.u16 d0, q1"),
        (0xf3bb0442, "vrecpe.u32 q0, q1"),
        (0xf3bb04c2, "vrsqrte.u32 q0, q1"),
        (0xf3bb0542, "vrecpe.f32 q0, q1"),
        (0xf3bb05c2, "vrsqrte.f32 q0, q1"),
        (0xf3bb0642, "vcvt.f32.s32 q0, q1"),
        (0xf3bb06c2, "vcvt.f32.u32 q0, q1"),
        (0xf3bb0742, "vcvt.s32.f32 q0, q1"),
        (0xf3bb07c2, "vcvt.u32.f32 q0, q1"),
        (0xf3b60701, "vcvt.f32.f16 q0, d1"),
        (0xf3b60602, "vcvt.f16.f32 d0, q1"),
        (0xf2810052, "vmov.i32 q0, #0x12"),
        (0xf2810352, "vorr.i32 q0, #0x1200"),
        (0xf2810472, "vmvn.i32 q0, #0x120000"),
        (0xf2810772, "vbic.i32 q0, #0x12000000"),
        (0xf2810852, "vmov.i16 q0, #0x12"),
        (0xf2810b52, "vorr.i16 q0, #0x1200"),
        (0xf2810a72, "vmvn.i16 q0, #0x1200"),
        (0xf2810972, "vbic.i16 q0, #0x12"),
        (0xf2810c52, "vmov.i32 q0, #0x12ff"),
        (0xf2810d72, "vmvn.i32 q0, #0x12ffff"),
        (0xf3810e52, "vmov.i8 q0, #0x92"),
        (0xf3820e7a, "vmov.i64 q0, #0xff00ff00ff00ff00"),
        (0xf3870f50, "vmov.f32 q0, #-1.0"),
        (0xf3fefc21, "vdup.16 d31, d17[3]"),
        (0xf3fcec6f, "vdup.32 q15, d31[1]"),
        (0xf2020d44, "vadd.f32 q0, q1, q2"),
        (0xf2220d44, "vsub.f32 q0, q1, q2"),
        (0xf2020d54, "vmla.f32 q0, q1, q2"),
        (0xf2220d54, "vmls.f32 q0, q1, q2"),
        (0xf3020d54, "vmul.f32 q0, q1, q2"),
        (0xf3220d44, "vabd.f32 q0, q1, q2"),
        (0xf3010d02, "vpadd.f32 d0, d1, d2"),
        (0xf2020e44, "vceq.f32 q0, q1, q2"),
        (0xf3020e44, "vcge.f32 q0, q1, q2"),
        (0xf3220e44, "vcgt.f32 q0, q1, q2"),
        (0xf3020e54, "vacge.f32 q0, q1, q2"),
        (0xf3220e54, "vacgt.f32 q0, q1, q2"),
        (0xf2020f44, "vmax.f32 q0, q1, q2"),
        (0xf2220f44, "vmin.f32 q0, q1, q2"),
        (0xf3010f02, "vpmax.f32 d0, d1, d2"),
        (0xf3210f02, "vpmin.f32 d0, d1, d2"),
        (0xf2020f54, "vrecps.f32 q0, q1, q2"),
        (0xf2220f54, "vrsqrts.f32 q0, q1, q2"),
        (0xf2020c54, "vfma.f32 q0, q1, q2"),
        (0xf2220c54, "vfms.f32 q0, q1, q2"),
        (0xf3bf0c41, "vdup.8 q0, d1[7]"),
        (0xf2b20f44, "vext.8 q0, q1, q2, #15"),
        (0xf3b10a04, "vtbl.8 d0, {d1, d2, d3}, d4"),
        (0xf3b10944, "vtbx.8 d0, {d1, d2}, d4"),
    ]);
}

// A7.7: A=bit23 distinguishes multiple structures from lanes/replication;
// type=bits11:8 selects structure count/list length/spacing, size=bits7:6;
// lane forms use type[3:2] for size and index_align=bits7:4.
// D=bit22 extends Vd, L=bit21; Rn=2, Rm=15/13/3 means no writeback/!
// /register post-index. Replicate T=bit5 selects a second VLD1 register or
// stride two; alignment is encoded separately, not a memory offset.
#[test]
fn structure_load_store_encodings_in_both_modes() {
    check(&[
        (0xf422070f, "vld1.8 {d0}, [r2]"),
        (0xf402075d, "vst1.16 {d0}, [r2:64]!"),
        (0xf4220aa3, "vld1.32 {d0, d1}, [r2:128], r3"),
        (0xf40206cd, "vst1.64 {d0, d1, d2}, [r2]!"),
        (0xf462c23d, "vld1.8 {d28, d29, d30, d31}, [r2:256]!"),
        (0xf442c213, "vst1.8 {d28, d29, d30, d31}, [r2:64], r3"),
        (0xf422080d, "vld2.8 {d0, d1}, [r2]!"),
        (0xf402096f, "vst2.16 {d0, d2}, [r2:128]"),
        (0xf42203b3, "vld2.32 {d0, d1, d2, d3}, [r2:256], r3"),
        (0xf422040d, "vld3.8 {d0, d1, d2}, [r2]!"),
        (0xf402054f, "vst3.16 {d0, d2, d4}, [r2]"),
        (0xf42200a3, "vld4.32 {d0, d1, d2, d3}, [r2:128], r3"),
        (0xf402013d, "vst4.8 {d0, d2, d4, d6}, [r2:256]!"),
        (0xf4e2f0ef, "vld1.8 {d31[7]}, [r2]"),
        (0xf4c2f00d, "vst1.8 {d31[0]}, [r2]!"),
        (0xf4e2f4d3, "vld1.16 {d31[3]}, [r2:16], r3"),
        (0xf4c2f40f, "vst1.16 {d31[0]}, [r2]"),
        (0xf4e2f8bd, "vld1.32 {d31[1]}, [r2:32]!"),
        (0xf4c2f80f, "vst1.32 {d31[0]}, [r2]"),
        (0xf4a201fd, "vld2.8 {d0[7], d1[7]}, [r2:16]!"),
        (0xf4820103, "vst2.8 {d0[0], d1[0]}, [r2], r3"),
        (0xf4a205fd, "vld2.16 {d0[3], d2[3]}, [r2:32]!"),
        (0xf482050f, "vst2.16 {d0[0], d1[0]}, [r2]"),
        (0xf4a209dd, "vld2.32 {d0[1], d2[1]}, [r2:64]!"),
        (0xf482090f, "vst2.32 {d0[0], d1[0]}, [r2]"),
        (0xf4a202ed, "vld3.8 {d0[7], d1[7], d2[7]}, [r2]!"),
        (0xf4820203, "vst3.8 {d0[0], d1[0], d2[0]}, [r2], r3"),
        (0xf4a206ed, "vld3.16 {d0[3], d2[3], d4[3]}, [r2]!"),
        (0xf482060f, "vst3.16 {d0[0], d1[0], d2[0]}, [r2]"),
        (0xf4a20acd, "vld3.32 {d0[1], d2[1], d4[1]}, [r2]!"),
        (0xf4820a0f, "vst3.32 {d0[0], d1[0], d2[0]}, [r2]"),
        (0xf4a203fd, "vld4.8 {d0[7], d1[7], d2[7], d3[7]}, [r2:32]!"),
        (0xf4820303, "vst4.8 {d0[0], d1[0], d2[0], d3[0]}, [r2], r3"),
        (0xf4a207fd, "vld4.16 {d0[3], d2[3], d4[3], d6[3]}, [r2:64]!"),
        (0xf482070f, "vst4.16 {d0[0], d1[0], d2[0], d3[0]}, [r2]"),
        (
            0xf4a20bed,
            "vld4.32 {d0[1], d2[1], d4[1], d6[1]}, [r2:128]!",
        ),
        (0xf4820b1f, "vst4.32 {d0[0], d1[0], d2[0], d3[0]}, [r2:64]"),
        (0xf4a20c0d, "vld1.8 {d0[]}, [r2]!"),
        (0xf4a20c73, "vld1.16 {d0[], d1[]}, [r2:16], r3"),
        (0xf4e2fc9f, "vld1.32 {d31[]}, [r2:32]"),
        (0xf4a20d1d, "vld2.8 {d0[], d1[]}, [r2:16]!"),
        (0xf4a20d73, "vld2.16 {d0[], d2[]}, [r2:32], r3"),
        (0xf4a20d9f, "vld2.32 {d0[], d1[]}, [r2:64]"),
        (0xf4a20e0d, "vld3.8 {d0[], d1[], d2[]}, [r2]!"),
        (0xf4a20e63, "vld3.16 {d0[], d2[], d4[]}, [r2], r3"),
        (0xf4a20e8f, "vld3.32 {d0[], d1[], d2[]}, [r2]"),
        (0xf4a20f1d, "vld4.8 {d0[], d1[], d2[], d3[]}, [r2:32]!"),
        (0xf4a20f73, "vld4.16 {d0[], d2[], d4[], d6[]}, [r2:64], r3"),
        (0xf4a20f9f, "vld4.32 {d0[], d1[], d2[], d3[]}, [r2:64]"),
        (0xf4a20ffd, "vld4.32 {d0[], d2[], d4[], d6[]}, [r2:128]!"),
    ]);
}

#[test]
fn invalid_neon_fields_remain_raw() {
    use armdis::{Mode, decode};
    for w in [
        0xf2021844u32, // Q destination odd D register
        0xf2030844,    // Q first source odd D register
        0xf2020845,    // Q second source odd D register
        0xf2320044,    // halving add has no 64-bit elements
        0xf2020a44,    // pairwise integer operation has no Q form
        0xf3120d54,    // vector float size low bit must be zero
        0xf2810f01,    // different length A=15 unallocated
        0xf2800042,    // scalar size=0 unallocated
        0xf2b00c02,    // 64-bit elements unallocated for multiply long
        0xf2800f30,    // modified immediate cmode=15,op=1
        0xf3b00c41,    // VDUP imm4=0 unallocated
        0xf2b10802,    // VEXT D offset=8
        0xf3bf0b80,    // VTBL N=1 list wraps past d31
        0xf3b20143,    // VUZP Q source uses odd D register
        0xf42f070f,    // structure Rn=PC
        0xf4220f0f,    // multiple type=15 unallocated
        0xf442f20f,    // four-register list starts d31
        0xf4820c0f,    // replicate has no store form
        0xf4a20e1f,    // VLD3 replicate has no alignment
        0xf4a20c1f,    // VLD1 byte replicate has no alignment
        0xf4a2001f,    // VLD1 byte lane has no alignment
        0xf3bf0cc1,    // VDUP has fixed bit7=0
    ] {
        for mode in [Mode::Arm, Mode::Thumb] {
            let i = decode(&simd_common::bytes(w, mode), 0, mode);
            assert!(i.undefined, "{mode:?} {w:08x}: {}", i.text);
        }
    }
}

#[test]
fn every_modified_immediate_cmode_and_op() {
    // A7.4.6/A8 AdvSIMDExpandImm: i:imm3:imm4=1:001:0010 (0x92).
    // The table records expanded element values, not just payload bytes.
    let values = [
        "92", "92", "9200", "9200", "920000", "920000", "92000000", "92000000", "92", "92", "9200",
        "9200", "92ff", "92ffff", "92", "-4.5",
    ];
    for cmode in 0..16u32 {
        for op in 0..2u32 {
            if cmode == 15 && op == 1 {
                continue;
            }
            let name = if cmode < 12 && cmode & 1 != 0 {
                if op == 0 { "vorr" } else { "vbic" }
            } else if op == 0 || cmode >= 14 {
                "vmov"
            } else {
                "vmvn"
            };
            let (ty, value) = if cmode == 15 {
                ("f32", String::from("#-4.5"))
            } else if cmode == 14 && op == 1 {
                ("i64", String::from("#0xff0000ff0000ff00"))
            } else {
                (
                    if cmode < 8 || cmode == 12 || cmode == 13 {
                        "i32"
                    } else if cmode < 12 {
                        "i16"
                    } else {
                        "i8"
                    },
                    format!("#0x{}", values[cmode as usize]),
                )
            };
            let text = format!("{name}.{ty} q15, {value}");
            // D=1,Vd=14,Q=1; reserved bit19=0 and bit7=0.
            check(&[(0xf3c1e052 | (cmode << 8) | (op << 5), &text)]);
        }
    }
}

#[test]
fn all_double_and_quad_register_numbers() {
    // VADD.I32: size=2,U=0,A=8,B=0. Exercise each register extension
    // independently of the low nibble, including d31 and q15.
    for r in 0..32u32 {
        let w = 0xf2200800
            | ((r & 15) << 12)
            | ((r & 16) << 18)
            | ((r & 15) << 16)
            | ((r & 16) << 3)
            | (r & 15)
            | ((r & 16) << 1);
        check(&[(w, &format!("vadd.i32 d{r}, d{r}, d{r}"))]);
        if r & 1 == 0 {
            check(&[(
                w | 64,
                &format!("vadd.i32 q{}, q{}, q{}", r / 2, r / 2, r / 2),
            )]);
        }
    }
}
