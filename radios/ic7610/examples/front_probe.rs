//! Runs the Front CPU program from a Main flash image (private, never in the
//! repository) on the RX210 model with nothing connected, and reports where
//! it is, what it sent on TXD1 and which I/O registers it touched that
//! rx210.rs does not model. This is how notes/ic7610-front-cpu.md's list of
//! peripherals was found: run, read the report, model what it names.
//!
//!   cargo run --release -p ic7610 --features pchost --example front_probe -- \
//!       private/app-fw-7610/flash.bin [milliseconds]
use ic7610::{lzss, rx210};

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let flash = std::fs::read(&args[1]).expect("flash image");
    let ms: u64 = args.get(2).map_or(200, |s| s.parse().unwrap());
    let program = lzss::front_program(&flash).expect("front program");
    let mut mcu = rx210::Mcu::new(rx210::Floating, &program);
    let mut pcs = std::collections::BTreeMap::<u32, u64>::new();
    for step in 0..ms * 10 {
        mcu.run_until((step + 1) * 100_000);
        *pcs.entry(mcu.cpu.pc).or_default() += 1;
        if mcu.fault.is_some() {
            break;
        }
    }
    println!(
        "ran to {} us, ICLK {} Hz, {} instructions, fault {:?}, pc {:#x} waiting {}",
        mcu.hw.ns() / 1000,
        mcu.hw.iclk_hz(),
        mcu.cpu.retired,
        mcu.fault,
        mcu.cpu.pc,
        mcu.cpu.waiting
    );
    let mut hot: Vec<_> = pcs.into_iter().collect();
    hot.sort_by_key(|(_, n)| std::cmp::Reverse(*n));
    println!("pc samples: {:x?}", &hot[..hot.len().min(12)]);
    // The loop it ends in, decoded, with the registers it reads.
    let mut pc = mcu.cpu.pc;
    let mut ring = Vec::new();
    for _ in 0..40 {
        let i = rx::decode(&mcu.hw, pc).unwrap();
        ring.push(format!("{pc:#x}: {:?} {:?} {:?} {:?}", i.op, i.a, i.b, i.c));
        mcu.hw.cycle += 1;
        let _ = mcu.cpu.step(&mut mcu.hw);
        pc = mcu.cpu.pc;
    }
    for l in ring {
        println!("{l}");
    }
    println!("r = {:x?}", mcu.cpu.r);
    print!("{}", mcu.hw.describe());
    println!("data flash reads {}", mcu.hw.dflash_reads);
    let tx: Vec<u8> = mcu.hw.tx.iter().map(|(_, b)| *b).collect();
    println!("TXD1 {} bytes: {:02x?}", tx.len(), &tx[..tx.len().min(96)]);
    for a in &mcu.hw.unmodelled {
        println!(
            "unmodelled {} {:#08x} pc {:#x} val {:#x}",
            if a.write { "W" } else { "R" },
            a.addr,
            a.pc,
            a.value
        );
    }
}
