//! Seed uncertainty experiments, not a substitute seed implementation.
//! All candidate seeds are generated from the public ROM index/accuracy rule.
#![allow(clippy::unusual_byte_groupings)] // 40-bit floats: the IEEE single's 32 bits, then the 8 extra fraction bits
extern crate std;

use super::*;
use crate::{
    boot, decode_word,
    machine::{IOP_WORDS, Machine, RAM_SHORTS},
};
use std::{
    io::{Read, Seek, SeekFrom},
    vec,
};

// For a RECIPS bucket m in [a/128, (a+1)/128), let the seed
// be q * 2^(-32-e). Require |m*q/2^32 - 1| < 2^-8 over the
// ENTIRE bucket, not merely at the particular operand. Cross products are
// integers, so these bounds do not rely on host division or rounding.
fn reciprocal_candidates(index: u64, rnd32: bool) -> (u64, u64, u64) {
    let a = 128 + index;
    let quantum = if rnd32 { 256 } else { 1 };
    let lower = (255u64 << 31) / a + 1;
    let upper = ((257u64 << 31) - 1) / (a + 1);
    let lower = lower.max(1 << 31).div_ceil(quantum) * quantum;
    let upper = upper.min((1u64 << 32) - 1) / quantum * quantum;
    assert!(lower <= upper, "empty admissible seed interval");
    (lower, upper, quantum)
}

#[test]
fn reciprocal_candidate_bounds_cover_every_rom_bucket() {
    for index in 0..128 {
        for rnd32 in [false, true] {
            let (lo, hi, quantum) = reciprocal_candidates(index, rnd32);
            assert!(lo >= 1 << 31 && hi < 1 << 32);
            assert_eq!(lo % quantum, 0);
            assert_eq!(hi % quantum, 0);
            assert!(lo * (128 + index) > 255u64 << 31);
            assert!(hi * (129 + index) < 257u64 << 31);
            assert!(hi - lo >= quantum);
        }
    }
}

// The public division example (PRM 11-41) refines a scaled denominator and
// quotient together. Every multiply/subtract is a separate rounded operation.
fn documented_division(n: f64, d: f64, s: f64, mode: u32) -> u64 {
    let round = |v| unpack_float(pack_float(v, mode));
    let mut denominator = round(d * s);
    let mut quotient = round(n * s);
    for iteration in 0..3 {
        let correction = round(2.0 - denominator);
        quotient = round(quotient * correction);
        if iteration != 2 {
            denominator = round(denominator * correction);
        }
    }
    pack_float(quotient, mode)
}

#[test]
fn documented_division_accuracy_does_not_imply_identical_bits() {
    // Synthetic inputs; binary64 exactly holds all binary32 products here.
    let d = 1.5;
    let (lo, hi, _) = reciprocal_candidates(64, true);
    let mode = 1 << 16;
    let mut outputs = [0; 2];
    for (slot, q) in outputs.iter_mut().zip([0xaa00_0100, 0xaa00_0200]) {
        assert!((lo..=hi).contains(&q));
        let result = documented_division(1.0, d, q as f64 / 4294967296.0, mode);
        let error = (unpack_float(result) - 1.0 / d).abs();
        assert!(
            error <= pow2(-24),
            "division exceeds the documented one-LSB bound"
        );
        *slot = result;
    }
    assert_eq!(outputs, [0x3f2a_aaab_00, 0x3f2a_aaaa_00]);
}

#[test]
fn documented_rsqrt_refinement_is_also_seed_sensitive() {
    let mode = 1 << 16;
    let round = |v| unpack_float(pack_float(v, mode));
    let mut outputs = [0; 2];
    for (slot, bits) in outputs.iter_mut().zip([0x3f50_0003u32, 0x3f50_0004]) {
        // Synthetic bucket [1.5, 1.515625). Square the relative-error
        // inequalities to verify <2^-4 throughout it using integer products.
        let significand = u64::from((bits & 0x7f_ffff) | 0x80_0000);
        assert!(significand * significand * 96 > 225u64 << 46);
        assert!(significand * significand * 97 < 289u64 << 46);
        let mut s = f64::from(f32::from_bits(bits));
        for _ in 0..3 {
            let square = round(s * s);
            let scaled = round(1.5 * square);
            let half = round(0.5 * s);
            let correction = round(3.0 - scaled);
            s = round(half * correction);
        }
        assert!((s - 1.0 / 1.5f64.sqrt()).abs() <= pow2(-24));
        *slot = pack_float(s, mode);
    }
    assert_eq!(outputs, [0x3f51_05ec_00, 0x3f51_05eb_00]);
}

// Read-only helper replay. Only its seed computation is replaced for one
// retirement; parallel moves, flow and instruction timing still execute. The
// caller installs a hypothetical documented seed and its normal-input flags.
// This bus exists only in unit tests and cannot resume production boot.
struct Replay<'a, 'm> {
    machine: &'a mut Machine<'m>,
    seed_pc: u32,
    replacement: Option<Instruction>,
}
impl Bus for Replay<'_, '_> {
    fn fetch(&mut self, pc: u32) -> Result<Instruction, Fault> {
        let instruction = self.machine.fetch(pc)?;
        if pc == self.seed_pc
            && let Some(replacement) = self.replacement.take() {
            return Ok(replacement);
        }
        Ok(instruction)
    }
    fn read(&mut self, space: Space, address: u32) -> Result<u64, Fault> {
        self.machine.read(space, address)
    }
    fn write(&mut self, _: Space, _: u32, _: u64) -> Result<(), Fault> {
        panic!("seed helper replay must not modify memory");
    }
    fn data_width(&self, address: u32) -> u8 {
        self.machine.data_width(address)
    }
}

#[test]
#[ignore = "requires SHARC_PRIVATE_IMAGE (decoded IC-705 shared FPGA flash)"]
fn private_reciprocal_seed_sensitivity() {
    // Never emit private instructions, operands, seeds or results, even on
    // assertion failure. Only addresses and qualitative outcomes are public.
    let path = std::env::var_os("SHARC_PRIVATE_IMAGE").expect("set SHARC_PRIVATE_IMAGE");
    let mut flash = std::fs::File::open(path).expect("open private input");
    flash.seek(SeekFrom::Start(0x40008)).expect("IF-DSP offset");
    let mut stream = vec![0; 0x80000 - 0x40008];
    flash.read_exact(&mut stream).expect("IF-DSP slice");
    for byte in &mut stream {
        *byte = byte.reverse_bits();
    }
    let mut ram = vec![0; RAM_SHORTS];
    let mut io = vec![0; IOP_WORDS];
    let mut machine = Machine::new(&mut ram, &mut io).unwrap();
    machine
        .load(&stream[boot::KERNEL_BYTES..], 0x8c000)
        .expect("ADI load");
    let mut core = Core::new(0x8c004, 0x8c000);
    while core.pc != 0x1243dc {
        assert!(core.cycles < 20_000_000, "seed checkpoint not reached");
        core.step(&mut machine).expect("boot prefix");
    }
    let instruction = machine.fetch(core.pc).expect("fetch seed");
    let Some(Compute::Single {
        unit: Unit::Alu,
        opcode: 0xc4,
        result,
        x,
        ..
    }) = instruction.computation()
    else {
        panic!("expected RECIPS")
    };
    // Exclude seed/transfer register conflicts, pending mode writes, delayed
    // flow and loop termination at the replaced computation.
    assert!(matches!(instruction.format.bits, 32 | 48));
    assert!(matches!(instruction.format.number, 2 | 5));
    assert!(core.condition(instruction.condition(), 0));
    assert!(core.mode_pending.is_none() && core.delayed.is_none());
    assert!(core.loop_depth == 0 || core.loops[core.loop_depth - 1].end != core.pc);
    if instruction.format.number == 5 {
        assert!(!instruction.flag(43));
        assert!(instruction.field(23, 7) != u32::from(result));
    }
    // An integer PASS of the destination preserves its old value long enough
    // for the real parallel-transfer ordering. It cannot set sticky flags.
    // The hypothetical seed and normal-input ASTAT are installed afterwards.
    let shift = if instruction.format.bits == 32 { 16 } else { 0 };
    let pass = (0x21u64 << 12) | (u64::from(result) << 8) | (u64::from(result) << 4);
    let replacement = decode_word(
        (instruction.word() & !(0x7f_ffff << shift)) | (pass << shift),
        instruction.mode(),
    )
    .expect("encode placeholder computation");
    let index0 = (core.data[0][core.dbank(x as usize)][x as usize] >> 24) & 127;
    let (lo0, hi0, quantum0) = reciprocal_candidates(index0, core.mode1 & (1 << 16) != 0);
    // Vary only this ROM entry. Any other active SIMD bucket keeps the same
    // midpoint entry. Equal indexes always select the same significand.
    let mut evaluate = |q0| {
        let mut hypothetical = core.clone();
        let lanes = if core.mode1 & PEYEN != 0 { 2 } else { 1 };
        for lane in 0..lanes {
            if !core.condition(instruction.condition(), lane) {
                continue;
            }
            if hypothetical
                .seed(0xc4, result as usize, x as usize, lane)
                .is_ok()
            {
                continue; // Published special cases need no hypothetical ROM.
            }
            let input = core.data[lane][core.dbank(x as usize)][x as usize];
            let exponent = (input >> 31) & 255;
            assert!((1..=252).contains(&exponent));
            let index = (input >> 24) & 127;
            let (lo, hi, quantum) = reciprocal_candidates(index, core.mode1 & (1 << 16) != 0);
            let q = if index == index0 {
                q0
            } else {
                lo + (hi - lo) / quantum / 2 * quantum
            };
            let seed = (input & (1 << 39)) | ((253 - exponent) << 31) | (q - (1 << 31));
            let bank = hypothetical.dbank(result as usize);
            hypothetical.data[lane][bank][result as usize] = seed;
            hypothetical.astat[lane] = (hypothetical.astat[lane] & !(0x3f | AF))
                | AF
                | if input & (1 << 39) != 0 { AN } else { 0 };
        }
        let mut candidate = core.clone();
        let mut bus = Replay {
            machine: &mut machine,
            seed_pc: core.pc,
            replacement: Some(replacement),
        };
        candidate
            .step(&mut bus)
            .expect("hypothetical seed retirement");
        assert!(
            candidate.pc == core.pc + instruction.pc_units(),
            "interrupted seed replay"
        );
        let bank = candidate.dbank(result as usize);
        for lane in 0..lanes {
            if !core.condition(instruction.condition(), lane) {
                continue;
            }
            candidate.data[lane][bank][result as usize] =
                hypothetical.data[lane][bank][result as usize];
            candidate.astat[lane] = hypothetical.astat[lane];
            candidate.sticky[lane] = hypothetical.sticky[lane];
        }
        for _ in 0..128 {
            if candidate.pc_depth() < core.pc_depth() {
                break;
            }
            candidate
                .step(&mut bus)
                .expect("reciprocal helper refinement");
        }
        assert!(
            candidate.pc_depth() < core.pc_depth(),
            "helper did not return"
        );
        // Discard the extension too: this witness survives a 32-bit store.
        candidate.data[0][candidate.dbank(0)][0] >> 8
    };
    let initial = evaluate(lo0);
    let mut witness = None;
    for trial in 1..=256 {
        let q = lo0 + (hi0 - lo0) / quantum0 * trial / 256 * quantum0;
        if evaluate(q) != initial {
            witness = Some(q);
            break;
        }
    }
    let mut right = witness.expect("sampled seeds converged; broader proof still required");
    let mut left = lo0;
    // No monotonicity assumption: retain endpoints with different outputs
    // until their seeds differ by one representable unit at the seed boundary.
    while right - left > quantum0 {
        let middle = left + (right - left) / quantum0 / 2 * quantum0;
        if evaluate(middle) == initial {
            left = middle;
        } else {
            right = middle;
        }
    }
    assert!(
        evaluate(left) != evaluate(right),
        "seed witness disappeared"
    );
    std::println!(
        "private RECIPS at 0x1243dc: adjacent admissible seeds produce different returned binary32 F0 bits"
    );
}
