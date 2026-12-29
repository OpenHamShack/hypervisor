//! Architectural corner cases absent from the committed golden corpus.
use armv7a::{Bus, Cpu};
struct NoBus;
impl Bus for NoBus {
    fn read(&mut self, _: u32, _: u8) -> u32 {
        panic!("unexpected device read")
    }
    fn write(&mut self, _: u32, _: u8, _: u32) {
        panic!("unexpected device write")
    }
}
struct Rig {
    cpu: Cpu,
    ram: Box<[u8]>,
}
impl Rig {
    fn new() -> Self {
        let mut ram = vec![0; 65536].into_boxed_slice();
        let mut cpu = Cpu::new();
        unsafe {
            cpu.map(0, ram.len() as u32, ram.as_mut_ptr());
        }
        cpu.cp15.cpacr = 0x00f0_0000;
        cpu.vfp.fpexc = 1 << 30;
        Self { cpu, ram }
    }
    fn run(&mut self, word: u32, thumb: bool) {
        self.cpu.set_cpsr(0x13 | if thumb { 32 } else { 0 });
        self.cpu.set_pc(0x1000);
        let insn = if !thumb {
            word.to_le_bytes()
        } else {
            let mapped = if word & 0xfe00_0000 == 0xf200_0000 {
                0xef00_0000 | ((word >> 24) & 1) << 28 | (word & 0x00ff_ffff)
            } else if word & 0xff00_0000 == 0xf400_0000 {
                0xf900_0000 | (word & 0x00ff_ffff)
            } else {
                word
            };
            let hi = ((mapped >> 16) as u16).to_le_bytes();
            let lo = (mapped as u16).to_le_bytes();
            [hi[0], hi[1], lo[0], lo[1]]
        };
        self.ram[0x1000..0x1004].copy_from_slice(&insn);
        self.cpu.step(&mut NoBus);
    }
}

#[test]
fn rounding_modes_and_exception_flags_are_host_independent() {
    for thumb in [false, true] {
        for mode in 0..4 {
            let mut r = Rig::new();
            r.cpu.vfp.fpscr = mode << 22;
            r.cpu.vfp.set_s(2, 1f32.to_bits());
            r.cpu.vfp.set_s(4, (1.0f32 / 16777216.0).to_bits());
            r.run(0xee31_0a02, thumb); // VADD.F32 S0,S2,S4: halfway to next float.
            assert_eq!(r.cpu.vfp.s(0), 0x3f80_0000 + (mode == 1) as u32);
            assert_eq!(r.cpu.vfp.fpscr, mode << 22 | 16);
            r.cpu.vfp.fpscr = mode << 22;
            r.cpu.vfp.d[2] = 1f64.to_bits();
            r.cpu.vfp.d[4] = (1f64 / 9007199254740992.0).to_bits();
            r.run(0xee32_0b04, thumb);
            assert_eq!(r.cpu.vfp.d[0], 1f64.to_bits() + (mode == 1) as u64);
            assert_eq!(r.cpu.vfp.fpscr & 0x9f, 16);
            r.cpu.vfp.fpscr = mode << 22;
            r.cpu.vfp.d[2] = (-1f64).to_bits();
            r.cpu.vfp.d[4] = (1f64 / 9007199254740992.0).to_bits();
            r.run(0xee32_0b44, thumb); // Negative halfway subtraction.
            assert_eq!(r.cpu.vfp.d[0], (-1f64).to_bits() + (mode == 2) as u64);
            r.cpu.vfp.fpscr = mode << 22;
            r.cpu.vfp.d[2] = 1f64.to_bits();
            r.cpu.vfp.d[4] = 1f64.to_bits();
            r.run(0xee32_0b44, thumb);
            assert_eq!(r.cpu.vfp.d[0], if mode == 2 { 1 << 63 } else { 0 });
            assert_eq!(r.cpu.vfp.fpscr & 0x9f, 0);
            r.cpu.vfp.fpscr = mode << 22;
            r.cpu.vfp.d[4] = 2f64.to_bits();
            r.run(0xeeb1_0bc4, thumb); // VSQRT.F64 D0,D4.
            assert_eq!(r.cpu.vfp.d[0], 0x3ff6_a09e_667f_3bcd - (mode >= 2) as u64);
            assert_eq!(r.cpu.vfp.fpscr & 0x9f, 16);
        }
    }
}

#[test]
fn overflow_tininess_flushing_and_nan_priority() {
    for mode in 0..4 {
        let mut r = Rig::new();
        r.cpu.vfp.fpscr = mode << 22;
        r.cpu.vfp.d[2] = f64::MAX.to_bits();
        r.cpu.vfp.d[4] = 2f64.to_bits();
        r.run(0xee22_0b04, false);
        assert_eq!(
            r.cpu.vfp.d[0],
            if mode < 2 {
                f64::INFINITY.to_bits()
            } else {
                f64::MAX.to_bits()
            }
        );
        assert_eq!(r.cpu.vfp.fpscr & 0x9f, 20);
        r.cpu.vfp.fpscr = mode << 22;
        r.cpu.vfp.d[2] = 1;
        r.cpu.vfp.d[4] = 2f64.to_bits();
        r.run(0xee82_0b04, false);
        assert_eq!(r.cpu.vfp.d[0], (mode == 1) as u64);
        assert_eq!(r.cpu.vfp.fpscr & 0x9f, 24);
    }
    let mut r = Rig::new();
    r.cpu.vfp.fpscr = 1 << 24;
    r.cpu.vfp.d[2] = f64::MIN_POSITIVE.to_bits();
    r.cpu.vfp.d[4] = 0.5f64.to_bits();
    r.run(0xee22_0b04, false);
    assert_eq!(r.cpu.vfp.d[0], 0);
    assert_eq!(r.cpu.vfp.fpscr & 0x9f, 8); // Flushing suppresses Inexact.
    r.cpu.vfp.fpscr = 1 << 24;
    r.cpu.vfp.d[2] = 1;
    r.cpu.vfp.d[4] = 1f64.to_bits();
    r.run(0xee32_0b04, false);
    assert_eq!(r.cpu.vfp.d[0], 1f64.to_bits());
    assert_eq!(r.cpu.vfp.fpscr & 0x9f, 128);
    r.cpu.vfp.fpscr = 2; // Existing Divide-by-zero is cumulative.
    r.cpu.vfp.d[2] = 0x7ff8_0000_1234_5678;
    r.cpu.vfp.d[4] = 0x7ff0_0000_8765_4321;
    r.run(0xee32_0b04, false);
    assert_eq!(r.cpu.vfp.d[0], 0x7ff8_0000_8765_4321);
    assert_eq!(r.cpu.vfp.fpscr & 0x9f, 3);
    r.cpu.vfp.fpscr = 1 << 25;
    r.run(0xee32_0b04, false);
    assert_eq!(r.cpu.vfp.d[0], 0x7ff8_0000_0000_0000);
}

#[test]
fn fixed_point_sign_extension_zero_fraction_and_nearest_override() {
    for thumb in [false, true] {
        let mut r = Rig::new();
        r.cpu.vfp.d[0] = (-0.25f64).to_bits();
        r.run(0xeebe_0bc0, thumb); // VCVT.S32.F64 D0,D0,#32.
        assert_eq!(r.cpu.vfp.d[0], 0xffff_ffff_c000_0000);
        r.cpu.vfp.d[0] = (-1.75f64).to_bits();
        r.run(0xeebe_0b48, thumb); // VCVT.S16.F64 D0,D0,#0.
        assert_eq!(r.cpu.vfp.d[0], u64::MAX);
        assert_eq!(r.cpu.vfp.fpscr & 0x9f, 16);
        r.cpu.vfp.fpscr = 1 << 22;
        r.cpu.vfp.set_s(0, 16777217);
        r.run(0xeeba_0ac0, thumb); // FixedToFP explicitly requests round nearest.
        assert_eq!(r.cpu.vfp.s(0), 0x3b80_0000);
        assert_eq!(r.cpu.vfp.fpscr, 1 << 22 | 16);
    }
}

#[test]
fn short_vectors_wrap_banks_broadcast_scalars_and_apply_stride() {
    let mut r = Rig::new();
    r.cpu.vfp.fpscr = 3 << 16;
    for (s, v) in [(14, 1f32), (15, 2f32), (8, 3f32), (9, 4f32), (0, 0.5f32)] {
        r.cpu.vfp.set_s(s, v.to_bits());
    }
    r.run(0xee37_8a00, false); // S16..19 = (S14,S15,S8,S9) + S0.
    for k in 0..4 {
        assert_eq!(f32::from_bits(r.cpu.vfp.s(16 + k)), k as f32 + 1.5);
    }
    r.cpu.vfp.fpscr = 3 << 16 | 3 << 20;
    for (s, v) in [(12, 1f32), (14, 2f32), (8, 3f32), (10, 4f32), (2, 0.5f32)] {
        r.cpu.vfp.set_s(s, v.to_bits());
    }
    r.run(0xee36_ba01, true);
    for (k, s) in [22, 16, 18, 20].into_iter().enumerate() {
        assert_eq!(f32::from_bits(r.cpu.vfp.s(s)), k as f32 + 1.5);
    }
    r.cpu.vfp.fpscr = 3 << 16;
    r.cpu.vfp.d[16] = 0.5f64.to_bits();
    for k in 0..4 {
        r.cpu.vfp.d[12 + k] = (k as f64 + 1.0).to_bits();
    }
    r.run(0xee3c_4b20, false);
    for k in 0..4 {
        assert_eq!(f64::from_bits(r.cpu.vfp.d[4 + k]), k as f64 + 1.5);
    }
    r.cpu.vfp.set_s(0, 7f32.to_bits());
    r.run(0xeeb0_8a40, true); // VMOV broadcasts a scalar source.
    for k in 0..4 {
        assert_eq!(r.cpu.vfp.s(16 + k), 7f32.to_bits());
    }
}

#[test]
fn neon_structure_interleave_lane_replicate_alignment_and_writeback() {
    for thumb in [false, true] {
        let mut r = Rig::new();
        let values = [
            0x0706_0504_0302_0100,
            0x1716_1514_1312_1110,
            0x2726_2524_2322_2120,
            0x3736_3534_3332_3130,
        ];
        for (k, v) in values.into_iter().enumerate() {
            r.cpu.vfp.d[10 + k * 2] = v;
        }
        r.cpu.r[0] = 0x8000;
        r.run(0xf400_a14d, thumb); // VST4.16 {D10,D12,D14,D16},[R0]!
        assert_eq!(r.cpu.r[0], 0x8020);
        assert_eq!(&r.ram[0x8000..0x8008], &[0, 1, 0x10, 0x11, 0x20, 0x21, 0x30, 0x31]);
        for k in 0..4 {
            r.cpu.vfp.d[10 + k * 2] = 0;
        }
        r.cpu.r[0] = 0x8000;
        r.run(0xf420_a14f, thumb);
        for (k, v) in values.into_iter().enumerate() {
            assert_eq!(r.cpu.vfp.d[10 + k * 2], v);
        }
        // VLD3.8 single structure, to all lanes, register stride two.
        r.run(0xf4a0_0e2d, thumb);
        assert_eq!(r.cpu.vfp.d[0], 0);
        assert_eq!(r.cpu.vfp.d[2], 0x0101_0101_0101_0101);
        assert_eq!(r.cpu.vfp.d[4], 0x1010_1010_1010_1010);
        assert_eq!(r.cpu.r[0], 0x8003);
        r.cpu.r[0] = 0x8002;
        r.run(0xf420_002d, thumb); // VLD4.8 promised 16-byte alignment.
        assert_eq!(r.cpu.cpsr() & 31, armv7a::ABT);
        assert_eq!(r.cpu.cp15.dfar, 0x8002);
        assert_eq!(r.cpu.r[0], 0x8002);
    }
}

#[test]
fn neon_uses_standard_fp_controls_preserves_flags_and_bitwise_abs() {
    let mut r = Rig::new();
    r.cpu.vfp.fpscr = 3 << 22 | 1 << 27 | 2;
    r.cpu.vfp.d[2] = 0x7fc0_1234_0000_0001;
    r.cpu.vfp.d[4] = 0x3f80_0000_3f80_0000;
    r.run(0xf202_0d04, false);
    assert_eq!(r.cpu.vfp.d[0], 0x7fc0_0000_3f80_0000);
    assert_eq!(r.cpu.vfp.fpscr, 3 << 22 | 1 << 27 | 2 | 128);
    r.cpu.vfp.fpscr = 0;
    r.cpu.vfp.d[4] = 0xff80_1234_8000_0001;
    r.run(0xf3b9_0704, false); // VABS.F32 D0,D4 is bitwise, even for SNaN.
    assert_eq!(r.cpu.vfp.d[0], 0x7f80_1234_0000_0001);
    assert_eq!(r.cpu.vfp.fpscr, 0);
}

#[test]
fn scalar_transfers_gate_simd_and_reject_odd_q_without_partial_writes() {
    let mut r = Rig::new();
    r.cpu.r[0] = 0x89ab_cdef;
    r.run(0xeee0_0b10, false); // VDUP.8 Q0,R0.
    assert_eq!(r.cpu.vfp.d[0], 0xefef_efef_efef_efef);
    assert_eq!(r.cpu.vfp.d[1], r.cpu.vfp.d[0]);
    r.run(0xee00_0b70, true); // VMOV.16 D0[1],R0.
    assert_eq!(r.cpu.vfp.d[0] & 0xffff_0000, 0xcdef_0000);
    r.run(0xee10_1b70, false); // VMOV.S16 R1,D0[1].
    assert_eq!(r.cpu.r[1], 0xffff_cdef);
    let before = r.cpu.vfp.d;
    r.run(0xeee1_0b10, false); // Odd D register cannot name a Q register.
    assert_eq!(r.cpu.cpsr() & 31, armv7a::UND);
    assert_eq!(r.cpu.vfp.d, before);
    r.cpu.cp15.cpacr |= 1 << 31; // ASEDIS gates NEON but not VFP word moves.
    r.run(0xee00_0b10, false);
    assert_eq!(r.cpu.cpsr() & 31, armv7a::SVC);
    r.run(0xee00_0b70, false);
    assert_eq!(r.cpu.cpsr() & 31, armv7a::UND);
}

#[test]
fn a9_rejects_reserved_and_later_architecture_encodings() {
    for word in [0xf322_0d14, 0xf392_0d04, 0xf202_0c14, 0xf202_1854, 0xf3b9_0684] {
        let mut r = Rig::new();
        r.cpu.vfp.d[0] = 0x1234;
        r.cpu.vfp.fpscr = 3 << 22;
        let saved = r.cpu.vfp.d;
        r.run(word, false);
        assert_eq!(r.cpu.cpsr() & 31, armv7a::UND, "{word:08x}");
        assert_eq!(r.cpu.vfp.d, saved);
        assert_eq!(r.cpu.vfp.fpscr, 3 << 22);
    }
}
