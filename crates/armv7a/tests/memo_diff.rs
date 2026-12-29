//! Direct dispatch has two ways to run an instruction: the memo, with its
//! specialised handlers and the decoded generic ones (when the code is in
//! host memory), and the decode tree (when code is fetched through the bus).
//! The hand-assembled tests keep all memory on the bus, so they only ever
//! check the second. This test runs random instructions both ways from the
//! same state and requires the same registers, PSR, RAM and device traffic,
//! which carries their checking over to the memo path.
//!
//! Registers are biased towards addresses in and just past RAM, so loads,
//! stores and block transfers land in host memory, cross into the device
//! space, straddle pages and fault, as well as computing on random values.
use armv7a::{Bus, Cpu, Step};

const RAM: usize = 0x4000;
const CODE: u32 = 0x1000;

/// xorshift64*: deterministic, so a failure names a reproducible seed.
struct Rng(u64);
impl Rng {
    fn next(&mut self) -> u32 {
        self.0 ^= self.0 >> 12;
        self.0 ^= self.0 << 25;
        self.0 ^= self.0 >> 27;
        (self.0.wrapping_mul(0x2545_f491_4f6c_dd1d) >> 32) as u32
    }
}

/// Everything outside the host RAM: reads return a function of the
/// address, writes are logged. With `ram`, the bus also serves the RAM
/// itself (the CPU then has nothing mapped and fetches through the bus).
struct Devices {
    ram: Option<Vec<u8>>,
    log: Vec<(bool, u32, u8, u32)>,
}
impl Bus for Devices {
    fn read(&mut self, addr: u32, size: u8) -> u32 {
        if let Some(ram) = &self.ram {
            if (addr as usize) + size as usize <= RAM {
                let a = addr as usize;
                return (0..size as usize).fold(0, |v, k| v | (ram[a + k] as u32) << (8 * k));
            }
        }
        self.log.push((false, addr, size, 0));
        addr.wrapping_mul(0x9e37_79b9) & (u32::MAX >> (32 - 8 * size as u32))
    }
    fn write(&mut self, addr: u32, size: u8, value: u32) {
        if let Some(ram) = &mut self.ram {
            if (addr as usize) + size as usize <= RAM {
                for k in 0..size as usize {
                    ram[addr as usize + k] = (value >> (8 * k)) as u8;
                }
                return;
            }
        }
        self.log.push((true, addr, size, value));
    }
}

struct Side {
    cpu: Box<Cpu>,
    ram: Vec<u8>,
    dev: Devices,
}

type Outcome = (Step, [u32; 16], u32, Vec<u8>, Vec<(bool, u32, u8, u32)>, [u64; 32], u32);

fn outcome(s: &mut Side, host: bool) -> Outcome {
    let step = s.cpu.step(&mut s.dev);
    let ram = if host { s.ram.clone() } else { s.dev.ram.clone().unwrap() };
    (step, s.cpu.r, s.cpu.cpsr(), ram, core::mem::take(&mut s.dev.log), s.cpu.vfp.d, s.cpu.vfp.fpscr)
}

/// `vfp`: the first instruction is forced into coprocessor 10/11's space
/// (data processing, core transfers, loads and stores) and runs with VFP
/// enabled, random VFP registers and a random FPSCR, mostly zero.
fn compare(seed: u64, thumb: bool, count: usize, vfp: bool) {
    let mut rng = Rng(seed);
    let mut host = Side { cpu: Box::new(Cpu::new()), ram: vec![0; RAM], dev: Devices { ram: None, log: Vec::new() } };
    // The Vec's heap block does not move while it is mapped.
    unsafe { host.cpu.map(0, RAM as u32, host.ram.as_mut_ptr()) };
    let mut bus = Side { cpu: Box::new(Cpu::new()), ram: Vec::new(), dev: Devices { ram: Some(vec![0; RAM]), log: Vec::new() } };
    for n in 0..count {
        // A fresh state each time: a random MCR or MSR must not leave the
        // next instruction running with the MMU on or in another mode.
        let mut image = vec![0u8; RAM];
        for b in image.chunks_mut(4) {
            b.copy_from_slice(&rng.next().to_le_bytes());
        }
        let mut fp = [0u64; 32];
        let mut fpscr = 0;
        if vfp {
            let top = [0x0e00_0000, 0x0c00_0000, 0x0d00_0000][rng.next() as usize % 3];
            let word = (rng.next() & !(0xf << 24) & !(0x7 << 9)) | top | 0xa00;
            let word = if word >> 28 == 15 { word & 0x0fff_ffff | 0xe000_0000 } else { word };
            image[CODE as usize..CODE as usize + 4].copy_from_slice(&word.to_le_bytes());
            for v in &mut fp {
                *v = (rng.next() as u64) << 32 | rng.next() as u64;
            }
            fpscr = match rng.next() % 8 {
                0 => rng.next() & 0xfff7_009f,
                1 => rng.next() & 0x03c0_009f,
                _ => 0,
            };
        }
        let mut regs = [0u32; 15];
        for r in &mut regs {
            *r = match rng.next() % 4 {
                0 | 1 => rng.next() % (RAM as u32 + 0x100),
                2 => rng.next() % 64,
                _ => rng.next(),
            };
        }
        let psr = (rng.next() & 0xf800_0000) | 0x1d3 | if thumb { 0x20 } else { 0 };
        for (side, mapped) in [(&mut host, true), (&mut bus, false)] {
            *side.cpu = Cpu::new();
            if mapped {
                side.ram.copy_from_slice(&image);
                unsafe { side.cpu.map(0, RAM as u32, side.ram.as_mut_ptr()) };
            } else {
                side.dev.ram.as_mut().unwrap().copy_from_slice(&image);
            }
            side.cpu.set_cpsr(psr);
            if vfp {
                side.cpu.cp15.cpacr = 0x00f0_0000;
                side.cpu.vfp.fpexc = 1 << 30;
                side.cpu.vfp.d = fp;
                side.cpu.vfp.fpscr = fpscr;
            }
            side.cpu.r[..15].copy_from_slice(&regs);
            side.cpu.set_pc(CODE);
            // Two instructions: the second runs with the memo warm from the
            // first when the first branched back to CODE or fell through.
        }
        for k in 0..2 {
            let a = outcome(&mut host, true);
            let b = outcome(&mut bus, false);
            let at = host.cpu.pc();
            assert!(
                a == b,
                "seed {seed:#x} case {n} step {k}: code {:08x} {:08x} psr {psr:08x} regs {regs:08x?}\n memo {:?} {:08x?} {:08x}\n bus  {:?} {:08x?} {:08x}\n device memo {:?}\n device bus  {:?}\n pc now {at:08x}",
                u32::from_le_bytes(image[CODE as usize..CODE as usize + 4].try_into().unwrap()),
                u32::from_le_bytes(image[CODE as usize + 4..CODE as usize + 8].try_into().unwrap()),
                a.0, a.1, a.2, b.0, b.1, b.2, a.4, b.4,
            );
        }
    }
}

#[test]
fn memo_and_decode_tree_agree_on_random_arm_instructions() {
    compare(0x5eed_a32a_0001, false, 40_000, false);
}

#[test]
fn memo_and_decode_tree_agree_on_random_vfp_instructions() {
    compare(0x5eed_f10a_0003, false, 40_000, true);
}

#[test]
fn memo_and_decode_tree_agree_on_random_thumb_instructions() {
    compare(0x5eed_7432_0002, true, 40_000, false);
}
