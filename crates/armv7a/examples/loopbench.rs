//! Host cost per guest instruction for a few tight kernels, without any
//! machine model around the CPU: what the interpreter itself costs.
//!
//! Why: a whole-radio profile mixes CPU work with device models and cache
//! pressure, and the per-instruction overhead of dispatch is easiest to see
//! (and to keep from creeping back) on a loop that does nothing else.
//!
//! cargo run --release -p armv7a --example loopbench [-- millions]
use armv7a::{Bus, Cpu};
use std::time::Instant;

struct NoDevices;
impl Bus for NoDevices {
    fn read(&mut self, _: u32, _: u8) -> u32 { 0 }
    fn write(&mut self, _: u32, _: u8, _: u32) {}
}

const RAM: usize = 0x10000;

/// A1 B: branch from `at` to `to`.
fn b(at: u32, to: u32) -> u32 { 0xea00_0000 | ((to.wrapping_sub(at + 8) >> 2) & 0x00ff_ffff) }
fn bl(at: u32, to: u32) -> u32 { 0xeb00_0000 | ((to.wrapping_sub(at + 8) >> 2) & 0x00ff_ffff) }

fn kernels() -> Vec<(&'static str, bool, Vec<u32>)> {
    vec![
        // NOP; ADD r1,r1,#1; B back: a delay loop.
        ("nop-loop", false, vec![0xe320_f000, 0xe281_1001, b(0x1008, 0x1000)]),
        // SUBS/CMP/conditional branch, the flag-setting path.
        ("subs-bne", false, vec![0xe250_0001, 0xe351_0000, 0x1aff_fffc, b(0x100c, 0x1000)]),
        // LDR r2,[r3]; ADD; STR r2,[r3,#4]; B back: RAM through the TLB.
        ("ldr-str", false, vec![0xe593_2000, 0xe282_2001, 0xe583_2004, b(0x100c, 0x1000)]),
        // BL to PUSH {r4-r10,lr}; POP {r4-r10,pc}: calls and multi-register transfers.
        ("call-push-pop", false, vec![bl(0x1000, 0x1008), b(0x1004, 0x1000), 0xe92d_47f0, 0xe8bd_87f0]),
        // Thumb ADDS r1,#1; CMP r1,r2; B back.
        ("thumb-adds", true, vec![0x4291_3101, 0x0000_e7fc]),
    ]
}

fn main() {
    let millions: u64 = std::env::args().nth(1).and_then(|a| a.parse().ok()).unwrap_or(200);
    // Any argument picks kernels by name prefix.
    let only: Vec<String> = std::env::args().skip(2).collect();
    for (name, thumb, code) in kernels() {
        if !only.is_empty() && !only.iter().any(|o| name.starts_with(o.as_str())) {
            continue;
        }
        let mut ram = vec![0u8; RAM].into_boxed_slice();
        for (k, w) in code.iter().enumerate() {
            ram[0x1000 + 4 * k..0x1004 + 4 * k].copy_from_slice(&w.to_le_bytes());
        }
        let mut cpu = Box::new(Cpu::new());
        unsafe { cpu.map(0, RAM as u32, ram.as_mut_ptr()) };
        cpu.set_cpsr(0xd3 | if thumb { 0x20 } else { 0 });
        cpu.set_pc(0x1000);
        cpu.r[2] = u32::MAX;
        cpu.r[3] = 0x8000;
        cpu.r[13] = 0x9000;
        let mut bus = NoDevices;
        let total = millions * 1_000_000;
        let start = Instant::now();
        let mut done = 0u64;
        while done < total {
            done += cpu.run_interpreted(&mut bus, 65_536).0 as u64;
        }
        let ns = start.elapsed().as_nanos() as f64 / done as f64;
        println!("{name:14} {:6.2} ns/insn  {:6.0} M insn/s", ns, 1e3 / ns);
    }
}
