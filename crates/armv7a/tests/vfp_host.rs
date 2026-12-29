//! VFP add, subtract, multiply and divide run on the host's floating point
//! when that gives the soft path's result and flags exactly (vfp.rs,
//! fp_arith_host). This test runs each operation both ways from the same
//! state and requires the same registers and FPSCR. Operands are chosen to
//! find the edges of that claim: exact and inexact integers, cancelling
//! pairs, powers of two, values near the underflow and overflow limits,
//! and random bit patterns (NaNs, infinities, denormals), under FPSCR
//! values with and without IXC and, now and then, another rounding mode,
//! flush-to-zero or default NaN.
use armv7a::{Bus, Cpu};

const CODE: u32 = 0x1000;
const IXC: u32 = 16;

struct NoDevices;
impl Bus for NoDevices {
    fn read(&mut self, addr: u32, _: u8) -> u32 {
        panic!("device read at {addr:#x}")
    }
    fn write(&mut self, addr: u32, _: u8, _: u32) {
        panic!("device write at {addr:#x}")
    }
}

struct Rng(u64);
impl Rng {
    fn next(&mut self) -> u64 {
        self.0 ^= self.0 >> 12;
        self.0 ^= self.0 << 25;
        self.0 ^= self.0 >> 27;
        self.0.wrapping_mul(0x2545_f491_4f6c_dd1d)
    }
}

/// An operand as a double, converted to single by the caller when needed.
fn operand(rng: &mut Rng, dbl: bool) -> u64 {
    let (min, max) = if dbl { (f64::MIN_POSITIVE, f64::MAX) } else { (f32::MIN_POSITIVE as f64, f32::MAX as f64) };
    let sign = if rng.next() & 1 != 0 { -1.0 } else { 1.0 };
    let v = match rng.next() % 9 {
        // About the limits of the 32- and 16-bit integer conversions, and
        // of the 16-bit ones with 4 fraction bits.
        7 => [31, 32, 15, 16, 11, 12].map(|e| 2f64.powi(e))[(rng.next() % 6) as usize]
            + ((rng.next() % 9) as f64 - 4.0) / 2.0,
        0 => ((rng.next() % 2001) as f64 - 1000.0) / [1.0, 2.0, 3.0, 10.0][(rng.next() % 4) as usize],
        1 => 2f64.powi((rng.next() % 64) as i32 - 32),
        2 => min * (1.0 + (rng.next() % 64) as f64 / 8.0),
        3 => max / (1.0 + (rng.next() % 64) as f64 / 8.0),
        4 => 1.0 + (rng.next() % 1024) as f64 * if dbl { f64::EPSILON } else { f32::EPSILON as f64 },
        5 => f64::sqrt(min) * (1.0 + (rng.next() % 16) as f64),
        6 => f64::sqrt(max) / (1.0 + (rng.next() % 16) as f64),
        _ => return if dbl { rng.next() } else { rng.next() & 0xffff_ffff },
    } * sign;
    if dbl { v.to_bits() } else { (v as f32).to_bits() as u64 }
}

fn cpu(ram: &mut [u8], host: bool) -> Box<Cpu> {
    let mut cpu = Box::new(Cpu::new());
    unsafe { cpu.map(0, ram.len() as u32, ram.as_mut_ptr()) };
    cpu.set_cpsr(0x1d3);
    cpu.cp15.cpacr = 0x00f0_0000;
    cpu.vfp.fpexc = 1 << 30;
    cpu.set_host_float(host);
    cpu
}

#[test]
fn host_float_matches_the_soft_path_bit_for_bit() {
    // s0 op= s1, s2 and d0 op= d1, d2: VMUL, VADD, VSUB, VDIV, VMLA.
    // Then the conversions, which read s1 or d1 (or s2, the low half of d1)
    // and write s0 or d0: VCVT and VCVTR to S32 and U32 from F32 and F64,
    // VCVT to F32 and F64 from S32 and U32, and the fixed-point forms in
    // place in s0 or d0 (32- and 16-bit, 16 and 4 fraction bits).
    let words = [
        (0xee20_0a81u32, false), (0xee30_0a81, false), (0xee30_0ac1, false), (0xee80_0a81, false), (0xee00_0a81, false),
        (0xee21_0b02, true), (0xee31_0b02, true), (0xee31_0b42, true), (0xee81_0b02, true), (0xee01_0b02, true),
        (0xeebd_0ae0, false), (0xeebd_0a60, false), (0xeebc_0ae0, false), (0xeebc_0a60, false),
        (0xeebd_0bc1, true), (0xeebd_0b41, true), (0xeebc_0bc1, true), (0xeebc_0b41, true),
        (0xeeb8_0ae0, false), (0xeeb8_0a60, false), (0xeeb8_0bc1, true), (0xeeb8_0b41, true),
        (0xeebe_0ac8, false), (0xeebf_0ac8, false), (0xeebe_0a46, false), (0xeebf_0a46, false),
        (0xeeba_0ac8, false), (0xeebb_0ac8, false), (0xeeba_0a46, false), (0xeebb_0a46, false),
        (0xeebe_0bc8, true), (0xeebf_0bc8, true), (0xeebe_0b46, true), (0xeebf_0b46, true),
        (0xeeba_0bc8, true), (0xeebb_0bc8, true), (0xeeba_0b46, true), (0xeebb_0b46, true),
    ];
    let mut rng = Rng(0x5eed_f10a_7001);
    let mut ram = [vec![0u8; 0x4000], vec![0u8; 0x4000]];
    let mut cpus = [cpu(&mut ram[0], true), cpu(&mut ram[1], false)];
    let mut host_ops = 0;
    for n in 0..1_000_000 {
        let (word, dbl) = words[(rng.next() % words.len() as u64) as usize];
        let (a, b, acc) = (operand(&mut rng, dbl), operand(&mut rng, dbl), operand(&mut rng, dbl));
        let fpscr = match rng.next() % 16 {
            0 => (rng.next() as u32) & 0x03c0_009f,
            1..=7 => IXC,
            _ => 0,
        } | ((rng.next() as u32) & 0xf000_0000);
        let mut out = Vec::new();
        for side in 0..2 {
            ram[side][CODE as usize..CODE as usize + 4].copy_from_slice(&word.to_le_bytes());
            let c = &mut cpus[side];
            if dbl {
                (c.vfp.d[0], c.vfp.d[1], c.vfp.d[2]) = (acc, a, b);
            } else {
                c.vfp.set_s(0, acc as u32);
                c.vfp.set_s(1, a as u32);
                c.vfp.set_s(2, b as u32);
            }
            c.vfp.fpscr = fpscr;
            c.set_pc(CODE);
            c.step(&mut NoDevices);
            out.push((c.vfp.d[0], c.vfp.fpscr, c.pc()));
        }
        assert_eq!(
            out[0], out[1],
            "case {n}: {word:08x} acc {acc:016x} a {a:016x} b {b:016x} fpscr {fpscr:08x} (host, soft)"
        );
        host_ops += (fpscr & 0x03c0_0000 == 0) as u32;
    }
    assert!(host_ops > 500_000, "the host path was offered too few cases: {host_ops}");
}
