//! Synthetic cached integer and load/store workloads, no firmware needed.
use rx::{Bus, CodeRange, Cpu};
use std::{hint::black_box, time::Instant};
struct Ram {
    bytes: [u8; 8192],
}
impl Bus for Ram {
    fn read8(&mut self, a: u32) -> u8 {
        self.bytes[a as usize & 8191]
    }
    fn write8(&mut self, a: u32, v: u8) {
        self.bytes[a as usize & 8191] = v;
    }
    fn peek8(&self, a: u32) -> Option<u8> {
        Some(self.bytes[a as usize & 8191])
    }
}
fn main() {
    let millions = std::env::args()
        .nth(1)
        .and_then(|s| s.parse::<u64>().ok())
        .unwrap_or(20);
    for (name, code) in [
        (
            "cached-integer",
            &[
                0x62, 0x11, 0x53, 0x21, 0xfd, 0x6e, 0x11, 0x57, 0x31, 0x2e, 0xf7,
            ][..],
        ),
        (
            "cached-memory",
            &[0xec, 0x24, 0x62, 0x14, 0xe3, 0x24, 0x2e, 0xfa][..],
        ),
    ] {
        let mut bus = Ram { bytes: [0; 8192] };
        for (i, b) in code.iter().enumerate() {
            bus.bytes[(i + 0x100) ^ 3] = *b;
        }
        let mut cpu = Box::new(Cpu::<1024>::new());
        cpu.pc = 0x100;
        cpu.r[0] = 0x1ff0;
        cpu.r[1] = 1;
        cpu.r[2] = 0x1000;
        cpu.r[3] = 0x1234;
        cpu.code_ranges([
            CodeRange {
                start: 0x100,
                end: 0x1ff,
            },
            CodeRange::EMPTY,
            CodeRange::EMPTY,
            CodeRange::EMPTY,
        ]);
        for _ in 0..10000 {
            cpu.step(&mut bus).unwrap();
        }
        let count = millions * 1_000_000;
        let start = Instant::now();
        for _ in 0..count {
            black_box(cpu.step(black_box(&mut bus)).unwrap());
        }
        let elapsed = start.elapsed().as_secs_f64();
        println!(
            "{name}: {count} instructions, {elapsed:.6} s, {:.3} MIPS; checksum {:08x}; state {} bytes",
            count as f64 / elapsed / 1e6,
            black_box(cpu.r[1] ^ cpu.r[4]),
            std::mem::size_of_val(&*cpu)
        );
    }
}
