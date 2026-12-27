//! Opt-in read-only acceptance against a user's private IF-DSP loader slice.
//! Only addresses and execution counts may be reported, never image operands.
use sharc::{
    boot,
    compute::{Compute, Unit},
    execute::{Bus, Core},
    machine::{IOP_WORDS, Machine, RAM_SHORTS},
};
use std::io::{Read, Seek, SeekFrom};

fn private_stream() -> Vec<u8> {
    let image = std::env::var_os("SHARC_PRIVATE_IMAGE");
    let stream = std::env::var_os("SHARC_PRIVATE_BOOT_STREAM");
    match (image, stream) {
        (None, Some(path)) => {
            // Already normalized by tools/ic705_sharc_boot.py. Includes the
            // initial kernel and every byte clocked by the ARM receive ISR.
            let bytes = std::fs::read(path).expect("open private boot stream");
            assert_eq!(bytes.len(), 0x40004, "expected complete ARM boot transfer");
            bytes
        }
        (Some(path), None) => {
            // Legacy input: only the IF-DSP slice, excluding the following FPGA.
            let mut flash = std::fs::File::open(path).expect("open private input");
            flash.seek(SeekFrom::Start(0x40008)).expect("IF-DSP offset");
            let mut bytes = vec![0; 0x80000 - 0x40008];
            flash.read_exact(&mut bytes).expect("IF-DSP slice");
            for byte in &mut bytes {
                *byte = byte.reverse_bits();
            }
            bytes
        }
        _ => panic!("set exactly one of SHARC_PRIVATE_IMAGE or SHARC_PRIVATE_BOOT_STREAM"),
    }
}

// Address-only milestones established in notes/sharc-map.md. These check
// execution order; recognizing an instruction at an arbitrary PC is not boot.
const BOOT_PATH: [u32; 5] = [0x8c004, 0x130d1c, 0x12fde3, 0x128be1, 0x128b50];

#[derive(Default)]
struct Progress {
    milestones: usize,
    foreground: usize,
}
impl Progress {
    fn observe(&mut self, pc: u32) {
        if let Some(index) = BOOT_PATH.iter().position(|&address| address == pc) {
            assert!(
                index <= self.milestones,
                "boot milestone out of order at PC {pc:#08x}"
            );
            if index == self.milestones {
                self.milestones += 1;
            }
        }
        if pc == 0x128bc9 {
            assert_eq!(self.milestones, BOOT_PATH.len(), "incomplete boot path");
            self.foreground += 1;
        }
    }
}

fn run_private(mut accept: impl FnMut(&Core, &mut Machine<'_>, &Progress) -> bool) {
    let stream = private_stream();
    let mut records = boot::Blocks::new(&stream[boot::KERNEL_BYTES..]);
    let mut count = 0;
    for record in records.by_ref() {
        record.expect("complete ADI loader records");
        count += 1;
    }
    println!(
        "private loader: {} transfer bytes, {} kernel bytes, {count} records, {} bytes through FINAL_INIT",
        stream.len(),
        boot::KERNEL_BYTES,
        boot::KERNEL_BYTES + records.consumed()
    );
    let mut ram = vec![0; RAM_SHORTS];
    let mut io = vec![0; IOP_WORDS];
    let mut machine = Machine::new(&mut ram, &mut io).unwrap();
    machine
        .load(&stream[boot::KERNEL_BYTES..], 0x8c000)
        .expect("ADI load");
    let mut core = Core::new(0x8c004, 0x8c000);
    let mut progress = Progress::default();
    let mut last = std::collections::VecDeque::new();
    for _ in 0..20_000_000 {
        progress.observe(core.pc);
        if accept(&core, &mut machine, &progress) {
            return;
        }
        if last.len() == 16 {
            last.pop_front();
        }
        last.push_back(core.pc);
        if let Err(fault) = core.step(&mut machine) {
            panic!(
                "private execution stopped at PC {:#08x}: {fault:?}; \
                 {} boot milestones, {} foreground entries, {} retirements; recent PCs: {last:x?}",
                core.pc, progress.milestones, progress.foreground, core.cycles
            )
        }
    }
    panic!(
        "private boot budget exhausted at PC {:#08x}; recent PCs: {last:x?}",
        core.pc
    )
}

#[test]
#[ignore = "requires SHARC_PRIVATE_IMAGE or SHARC_PRIVATE_BOOT_STREAM"]
fn ic705_verifies_boot_prefix_through_first_reciprocal() {
    run_private(|core, machine, progress| {
        if core.pc != 0x1243dc {
            return false;
        }
        assert_eq!(progress.milestones, BOOT_PATH.len(), "incomplete boot path");
        assert_eq!(progress.foreground, 0, "seed must precede foreground");
        let instruction = machine.fetch(core.pc).expect("fetch reciprocal helper");
        // Match architectural operation fields only. Never print the private
        // instruction, registers or operands, including on an assertion error.
        let Some(Compute::Single {
            unit: Unit::Alu,
            opcode: 0xc4,
            x,
            ..
        }) = instruction.computation()
        else {
            panic!("expected RECIPS at documented reciprocal entry");
        };
        assert!(core.condition(instruction.condition(), 0), "inactive seed");
        let exponent = (core.r(0, x as usize) >> 23) & 255;
        assert!(
            (1..=252).contains(&exponent),
            "seed requires a normal ROM entry"
        );
        println!(
            "private boot: ordered startup/board path reaches normal RECIPS at {:#08x}; {} retirements",
            core.pc, core.cycles
        );
        true
    });
}

#[test]
#[ignore = "requires SHARC_PRIVATE_IMAGE or SHARC_PRIVATE_BOOT_STREAM"]
fn ic705_reaches_foreground_from_final_loader_reset() {
    run_private(|core, _, progress| {
        if progress.foreground != 3 {
            return false;
        }
        println!(
            "private boot: foreground loop repeated; {} retirements",
            core.cycles
        );
        true
    });
}
