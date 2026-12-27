//! Synthetic operands; expectations from ADI PRM rev. 2.4, 11-41..44,
//! precision/input handling from 3-37..38, sticky bit positions from A-23.
//! Normal ROM entries are deliberately not guessed by these tests.
#![allow(clippy::unusual_byte_groupings)] // 40-bit floats: the IEEE single's 32 bits, then the 8 extra fraction bits
use sharc::execute::{AF, AN, AV, AZ, Bus, Core, Fault, PEYEN};
use sharc::{Instruction, Mode, Space, decode_word};

const AI: u32 = 1 << 5;
const AUS: u32 = 1;
const AVS: u32 = 1 << 1;
const AIS: u32 = 1 << 5;
const INF: u64 = 0x7f80_0000_00;
const SIGN: u64 = 0x8000_0000_00;
const NAN: u64 = 0xffff_ffff_ff;
const ALU_FLAGS: u32 = 0x3f | AF;

struct Program(Instruction);
impl Bus for Program {
    fn fetch(&mut self, _: u32) -> Result<Instruction, Fault> {
        Ok(self.0)
    }
    fn read(&mut self, _: Space, _: u32) -> Result<u64, Fault> {
        panic!("seed instruction must not read memory")
    }
    fn write(&mut self, _: Space, _: u32, _: u64) -> Result<(), Fault> {
        panic!("seed instruction must not write memory")
    }
}
fn instruction(op: u8) -> Program {
    // IF TRUE F0 = <seed> F0. The unused Y field selects F1.
    Program(
        decode_word(
            (1 << 40) | (31 << 33) | (u64::from(op) << 12) | 1,
            Mode::Isa,
        )
        .unwrap(),
    )
}

#[allow(clippy::identity_op)] // `u32::MAX & !ALU_FLAGS` spells "every bit but the ALU flags"
fn special(op: u8, input: u64, output: u64, flags: u32, sticky: u32) {
    for rnd32 in [0, 1 << 16] {
        for truncate in [0, 1 << 15] {
            for saturation in [0, 1 << 13] {
                for bank in 0..2 {
                    let mut c = Core::new(0x100, 0);
                    c.mode1 = rnd32 | truncate | saturation | if bank == 1 { 1 << 10 } else { 0 };
                    c.data[0][bank][0] = input;
                    c.data[0][bank][1] = NAN; // Not an operand of this instruction.
                    c.data[0][1 - bank][0] = 0x1234;
                    c.data[1][bank][0] = 0x5678;
                    c.astat = [u32::MAX, 0x1234_5678];
                    c.sticky = [0x8000_0104, 0x8765_4321];
                    let mut b = instruction(op);
                    c.step(&mut b).unwrap();
                    let output_mask = if rnd32 != 0 { !255 } else { u64::MAX };
                    assert_eq!(
                        c.data[0][bank][0],
                        output & output_mask,
                        "op {op:x}, input {input:x}"
                    );
                    assert_eq!(c.astat, [(u32::MAX & !ALU_FLAGS) | AF | flags, 0x1234_5678]);
                    assert_eq!(c.sticky, [0x8000_0104 | sticky, 0x8765_4321]);
                    assert_eq!(c.data[0][1 - bank][0], 0x1234);
                    assert_eq!(c.data[1][bank][0], 0x5678);
                    assert_eq!(c.data[0][bank][1], NAN);
                    assert_eq!((c.pc, c.cycles), (0x101, 1));
                }
            }
        }
    }
}

#[test]
fn recips_signed_zero_denormals_infinity_and_exponent_cutoff() {
    for (sign, an) in [(0, 0), (SIGN, AN)] {
        for fraction in [0, 1, 255, 0x7fff_ffff] {
            special(0xc4, sign | fraction, sign | INF, an | AV, AVS);
        }
        // Unbiased +126 and +127 return zero, including exact powers of two.
        for exponent in [253, 254] {
            for fraction in [0, 1, 0x7fff_ffff] {
                special(0xc4, sign | (exponent << 31) | fraction, sign, an | AZ, AUS);
            }
        }
        special(0xc4, sign | INF, sign, an | AZ, AUS);
    }
}

#[test]
fn recips_nan_precedes_exponent_cutoff_and_uses_input_sign() {
    for (sign, an) in [(0, 0), (SIGN, AN)] {
        // Both quiet and signaling NaNs return the canonical all-ones value.
        for fraction in [0x100, 0x4000_0000, 0x7fff_ffff] {
            special(0xc4, sign | INF | fraction, NAN, an | AI, AIS);
        }
    }
}

#[test]
fn rsqrts_zero_denormals_positive_infinity_and_invalid_inputs() {
    for (sign, an) in [(0, 0), (SIGN, AN)] {
        for fraction in [0, 1, 255, 0x7fff_ffff] {
            special(0xc5, sign | fraction, sign | INF, an | AV, AVS);
        }
        for fraction in [0x100, 0x4000_0000, 0x7fff_ffff] {
            special(0xc5, sign | INF | fraction, NAN, AI, AIS);
        }
    }
    // +infinity sets AZ but explicitly does not set the AUS sticky bit.
    special(0xc5, INF, 0, AZ, 0);
    // AN stays clear even though the invalid input and canonical NaN are negative.
    for exponent in [1, 126, 127, 128, 252, 253, 254, 255] {
        special(0xc5, SIGN | (exponent << 31), NAN, AI, AIS);
    }
}

#[test]
fn seed_input_nan_classification_obeys_rounding_boundary() {
    for op in [0xc4, 0xc5] {
        for sign in [0, SIGN] {
            let mut c = Core::new(0x100, 0);
            c.data[0][0][0] = sign | INF | 1; // NaN only in the extension.
            let mut b = instruction(op);
            c.step(&mut b).unwrap();
            assert_eq!(c.data[0][0][0], NAN);
            assert_eq!(
                c.astat[0],
                AF | AI | if op == 0xc4 && sign != 0 { AN } else { 0 }
            );
            assert_eq!(c.sticky[0], AIS);

            let mut c = Core::new(0x100, 0);
            c.mode1 = 1 << 16;
            c.data[0][0][0] = sign | INF | 1; // RND32 makes it an infinity.
            c.step(&mut b).unwrap();
            if op == 0xc5 && sign != 0 {
                assert_eq!(c.data[0][0][0], NAN & !255);
                assert_eq!(c.astat[0], AF | AI);
                assert_eq!(c.sticky[0], AIS);
            } else {
                assert_eq!(c.data[0][0][0], sign);
                assert_eq!(c.astat[0], AF | AZ | if sign != 0 { AN } else { 0 });
                assert_eq!(c.sticky[0], if op == 0xc4 { AUS } else { 0 });
            }
        }
    }
}

#[test]
fn seed_sticky_flags_accumulate_and_simd_lanes_are_independent() {
    let mut c = Core::new(0x100, 0);
    c.mode1 = PEYEN;
    c.data[0][0][0] = SIGN;
    c.data[1][0][0] = INF;
    let mut b = instruction(0xc4);
    c.step(&mut b).unwrap();
    assert_eq!(c.astat, [AF | AN | AV, AF | AZ]);
    assert_eq!(c.sticky, [AVS, AUS]);
    c.data[0][0][0] = INF;
    c.data[1][0][0] = NAN;
    c.step(&mut b).unwrap();
    assert_eq!(c.astat, [AF | AZ, AF | AN | AI]);
    assert_eq!(c.sticky, [AVS | AUS, AUS | AIS]);
}

#[test]
fn normal_seeds_still_require_rom_including_last_nonzero_recips_exponent() {
    for op in [0xc4, 0xc5] {
        for exponent in [1, 126, 127, 128, 252] {
            for fraction in [0, 0x1234_5678, 0x7fff_ffff] {
                let mut c = Core::new(0x100, 0);
                c.data[0][0][0] = (exponent << 31) | fraction;
                c.astat[0] = 0x1234_5678;
                c.sticky[0] = 0x8765_4321;
                let before = c.data;
                assert_eq!(c.step(&mut instruction(op)), Err(Fault::MissingSeedRom));
                assert_eq!(c.data, before);
                assert_eq!(c.astat[0], 0x1234_5678);
                assert_eq!(c.sticky[0], 0x8765_4321);
                assert_eq!((c.pc, c.cycles), (0x100, 0));
            }
        }
    }
}
