//! Clock, IRQ and shared-memory contracts of the armv7a engine's run loop.
use armhost::{Clock, Engine, Exit, Machine, armv7a::Armv7a};

const CODE: u32 = 0x1000;
const DEVICE: u32 = 0x10_0000;

struct Board {
    next: u64,
    irq: bool,
    accesses: Vec<(u64, bool, u32)>,
    ticks: Vec<u64>,
    reschedule_write: bool,
    reject: bool,
}

impl Default for Board {
    fn default() -> Self {
        Self {
            next: u64::MAX,
            irq: false,
            accesses: Vec::new(),
            ticks: Vec::new(),
            reschedule_write: false,
            reject: false,
        }
    }
}

impl Machine for Board {
    fn read(&mut self, now: u64, _: u32, _: u8) -> u32 {
        self.accesses.push((now, false, 7));
        self.irq = false;
        7
    }
    fn write(&mut self, now: u64, _: u32, _: u8, value: u32) {
        self.accesses.push((now, true, value));
        if self.reschedule_write {
            self.next = now + 1;
        }
    }
    fn tick(&mut self, now: u64) {
        self.ticks.push(now);
        self.next = u64::MAX;
        self.irq = true;
    }
    fn irq_line(&self) -> bool {
        self.irq
    }
    fn next_event_ns(&self) -> u64 {
        self.next
    }
    fn fault(&self) -> Option<String> {
        (self.reject && !self.accesses.is_empty()).then(|| "rejected device".into())
    }
}

fn put(memory: &mut [u8], at: u32, words: &[u32]) {
    for (index, word) in words.iter().enumerate() {
        let at = at as usize + index * 4;
        memory[at..at + 4].copy_from_slice(&word.to_le_bytes());
    }
}

fn rig(words: &[u32]) -> (Box<[u8]>, Armv7a) {
    let mut memory = vec![0u8; 0x4000].into_boxed_slice();
    put(&mut memory, CODE, words);
    let mut engine = Armv7a::new();
    unsafe {
        engine.map_memory(0, memory.as_mut_ptr(), memory.len());
    }
    engine.set_cpsr(0xd3);
    engine.set_pc(CODE);
    engine.cpu.r[1] = DEVICE;
    (memory, engine)
}

fn clock(ns: u64, next: u64) -> Clock {
    Clock {
        instruction_ns: ns,
        slice_end_ns: 1_000_000,
        next_ns: next,
        ..Clock::default()
    }
}

#[test]
fn mmio_uses_each_instruction_time_and_can_bring_the_deadline_forward() {
    for ns in [2, 32] {
        // MOV r0,#1; ADD r0,r0,#1; STR r0,[r1]; ADD r0,r0,#1;
        // LDR r2,[r1]; WFI. The write schedules an event one ns later.
        let (_memory, mut engine) = rig(&[
            0xe3a0_0001,
            0xe280_0001,
            0xe581_0000,
            0xe280_0001,
            0xe591_2000,
            0xe320_f003,
        ]);
        let mut board = Board {
            reschedule_write: true,
            ..Board::default()
        };
        let mut c = clock(ns, board.next);
        assert_eq!(
            engine.run(&mut c, &mut board).unwrap(),
            Exit::Wait { pc: CODE + 24 }
        );
        assert_eq!(board.accesses, [(2 * ns, true, 2), (4 * ns, false, 7)]);
        assert_eq!(board.ticks, [3 * ns]);
        assert_eq!((c.instructions, c.ns), (6, 6 * ns));
    }
}

#[test]
fn irq_at_a_nonintegral_deadline_has_the_same_lr_as_single_stepping() {
    for ns in [2, 32] {
        let (mut memory, mut engine) = rig(&[
            0xe3a0_0001,
            0xe280_0001,
            0xe280_0001,
            0xe280_0001,
            0xe320_f003,
        ]);
        // Vector: MOV r4,lr; LDR r5,[r1] (acknowledge); SUBS pc,lr,#4.
        put(&mut memory, 0x18, &[0xe1a0_400e, 0xe591_5000, 0xe25e_f004]);
        engine.set_cpsr(0x13);
        let mut board = Board {
            next: 2 * ns + 1,
            ..Board::default()
        };
        let mut c = clock(ns, board.next);
        assert_eq!(
            engine.run(&mut c, &mut board).unwrap(),
            Exit::Wait { pc: CODE + 20 }
        );
        assert_eq!(engine.cpu.r[4], CODE + 16);
        assert_eq!(engine.cpu.r[0], 4);
        assert_eq!(board.ticks, [3 * ns]);
        assert_eq!(board.accesses, [(4 * ns, false, 7)]);
        assert_eq!((c.instructions, c.ns, c.irq_count), (8, 8 * ns, 1));
    }
}

#[test]
fn pending_irq_is_taken_immediately_after_cps_unmasks_it() {
    let (mut memory, mut engine) = rig(&[0xe3a0_0001, 0xf108_0080, 0xe280_0001, 0xe320_f003]);
    put(&mut memory, 0x18, &[0xe1a0_400e, 0xe591_5000, 0xe25e_f004]);
    let mut board = Board {
        irq: true,
        ..Board::default()
    };
    let mut c = clock(2, board.next);
    engine.run(&mut c, &mut board).unwrap();
    assert_eq!(engine.cpu.r[4], CODE + 12);
    assert_eq!((engine.cpu.r[0], c.irq_count), (2, 1));
}

#[test]
fn slice_end_can_split_a_block_without_executing_an_extra_instruction() {
    let (_memory, mut engine) = rig(&[0xe3a0_0001, 0xe280_0001, 0xe280_0001, 0xe320_f003]);
    let mut board = Board::default();
    let mut c = clock(2, board.next);
    c.slice_end_ns = 3;
    assert_eq!(engine.run(&mut c, &mut board).unwrap(), Exit::Slice);
    assert_eq!(
        (c.ns, c.instructions, engine.cpu.r[0], engine.cpu.pc()),
        (4, 2, 2, CODE + 8)
    );
    c.slice_end_ns = 100;
    assert_eq!(
        engine.run(&mut c, &mut board).unwrap(),
        Exit::Wait { pc: CODE + 16 }
    );
    assert_eq!((c.ns, c.instructions, engine.cpu.r[0]), (8, 4, 3));
}

#[test]
fn watched_instruction_keeps_its_exact_time_and_failure_stops_the_block() {
    let (_memory, mut engine) = rig(&[0xe3a0_0001, 0xe280_0001, 0xe581_0000, 0xe320_f003]);
    engine.mark(CODE + 4, true);
    let mut board = Board::default();
    let mut c = clock(2, board.next);
    assert_eq!(
        engine.run(&mut c, &mut board).unwrap(),
        Exit::Failed { pc: CODE + 4 }
    );
    assert_eq!(engine.marks_hit(), [(CODE + 4, 4)]);
    assert_eq!(engine.cpu.r[0], 2);
    assert!(board.accesses.is_empty());
}

#[test]
fn rejected_mmio_stops_before_the_following_instruction() {
    let (_memory, mut engine) = rig(&[0xe591_0000, 0xe581_0004]);
    let mut board = Board {
        reject: true,
        ..Board::default()
    };
    let mut c = clock(2, board.next);
    assert_eq!(
        engine.run(&mut c, &mut board).unwrap_err(),
        "rejected device at pc 00001004"
    );
    assert_eq!(board.accesses, [(0, false, 7)]);
}

#[test]
fn device_timestamp_counts_instructions_across_repeated_basic_blocks() {
    // MOV r0,#3; SUBS r0,r0,#1; BNE back to SUBS; STR r0,[r1]; WFI.
    let (_memory, mut engine) = rig(&[
        0xe3a0_0003,
        0xe250_0001,
        0x1aff_fffd,
        0xe581_0000,
        0xe320_f003,
    ]);
    let mut board = Board::default();
    let mut c = clock(2, board.next);
    engine.run(&mut c, &mut board).unwrap();
    assert_eq!(board.accesses, [(14, true, 0)]);
    assert_eq!((c.instructions, c.ns), (9, 18));
}

#[test]
fn dma_code_edits_are_visible_and_engine_entry_sees_direct_edits() {
    // Direct dispatch rereads every instruction's bytes from host memory on
    // every fetch (crates/armv7a/src/memo.rs), so a DMA write just ahead of
    // the fetch, or a direct edit made between two `run` calls, needs no
    // generation counter: the next fetch simply sees the new bytes.
    struct Dma(*mut u32);
    impl Machine for Dma {
        fn read(&mut self, _: u64, _: u32, _: u8) -> u32 {
            unsafe {
                self.0.write_unaligned(0xe3a0_0009u32.to_le());
            }
            0
        }
        fn write(&mut self, _: u64, _: u32, _: u8, _: u32) {}
        fn tick(&mut self, _: u64) {}
        fn irq_line(&self) -> bool {
            false
        }
        fn next_event_ns(&self) -> u64 {
            u64::MAX
        }
    }
    let (mut memory, mut engine) = rig(&[0xe3a0_0001, 0xe591_2000, 0xe3a0_0002, 0xe320_f003]);
    let code = unsafe { memory.as_mut_ptr().add(CODE as usize + 8).cast() };
    let mut board = Dma(code);
    let mut c = clock(2, u64::MAX);
    engine.run(&mut c, &mut board).unwrap();
    assert_eq!(engine.cpu.r[0], 9);
    put(&mut memory, CODE + 8, &[0xe3a0_0007]);
    engine.set_pc(CODE + 8);
    engine.run(&mut c, &mut board).unwrap();
    assert_eq!(engine.cpu.r[0], 7);
}

#[test]
fn a_quiet_read_takes_its_instruction_time_and_reads_nothing_back() {
    // A machine that answers every read quietly: `read`, the IRQ line and
    // the next event must then not be consulted, and each value carries
    // its own instruction's time. LDR r2,[r1]; MOV r0,#1; LDR r3,[r1]; WFI.
    struct Quiet(std::cell::Cell<u32>);
    impl Machine for Quiet {
        fn read(&mut self, _: u64, _: u32, _: u8) -> u32 {
            panic!("full read of a quiet register")
        }
        fn read_quiet(&mut self, now: u64, addr: u32, _: u8) -> Option<u32> {
            (addr == DEVICE).then_some(1000 + now as u32)
        }
        fn write(&mut self, _: u64, _: u32, _: u8, _: u32) {}
        fn tick(&mut self, _: u64) {}
        fn irq_line(&self) -> bool {
            self.0.set(self.0.get() + 1);
            false
        }
        fn next_event_ns(&self) -> u64 {
            self.0.set(self.0.get() + 1);
            u64::MAX
        }
    }
    let (_memory, mut engine) = rig(&[0xe591_2000, 0xe3a0_0001, 0xe591_3000, 0xe320_f003]);
    let mut board = Quiet(Default::default());
    let mut c = clock(2, u64::MAX);
    assert_eq!(engine.run(&mut c, &mut board).unwrap(), Exit::Wait { pc: CODE + 16 });
    assert_eq!((engine.cpu.r[2], engine.cpu.r[3]), (1000, 1004));
    // The engine reads the IRQ line once on entry, and nothing after.
    assert_eq!(board.0.get(), 1);
}

#[test]
fn an_irq_only_access_follows_the_line_and_keeps_the_deadline() {
    // The interrupt controller's round: a write that raises the line (a
    // software interrupt), taken at the very next instruction boundary, and
    // an acknowledging read in the handler that drops it. Neither may go
    // the full way or read the next event back; each reads the line.
    // MOV r0,#1; STR r0,[r1]; ADD r0,r0,#1; WFI. Vector: MOV r4,lr;
    // LDR r5,[r1]; SUBS pc,lr,#4.
    struct Gic {
        line: bool,
        lines_read: std::cell::Cell<u32>,
        accesses: Vec<(u64, bool, u32)>,
    }
    impl Machine for Gic {
        fn read(&mut self, _: u64, _: u32, _: u8) -> u32 {
            panic!("full read of the interrupt controller")
        }
        fn write(&mut self, _: u64, _: u32, _: u8, _: u32) {
            panic!("full write to the interrupt controller")
        }
        fn read_irq_only(&mut self, now: u64, addr: u32, _: u8) -> Option<u32> {
            (addr == DEVICE).then(|| {
                self.accesses.push((now, false, 9));
                self.line = false;
                9
            })
        }
        fn write_irq_only(&mut self, now: u64, addr: u32, _: u8, value: u32) -> bool {
            if addr != DEVICE {
                return false;
            }
            self.accesses.push((now, true, value));
            self.line = true;
            true
        }
        fn tick(&mut self, _: u64) {
            panic!("no event was scheduled")
        }
        fn irq_line(&self) -> bool {
            self.lines_read.set(self.lines_read.get() + 1);
            self.line
        }
        fn next_event_ns(&self) -> u64 {
            panic!("an IRQ-only access read the next event back")
        }
    }
    for ns in [2, 32] {
        let (mut memory, mut engine) = rig(&[0xe3a0_0001, 0xe581_0000, 0xe280_0001, 0xe320_f003]);
        put(&mut memory, 0x18, &[0xe1a0_400e, 0xe591_5000, 0xe25e_f004]);
        engine.set_cpsr(0x13);
        let mut board = Gic { line: false, lines_read: Default::default(), accesses: Vec::new() };
        let mut c = clock(ns, u64::MAX);
        assert_eq!(engine.run(&mut c, &mut board).unwrap(), Exit::Wait { pc: CODE + 16 });
        // Taken after the store, before the ADD: the handler returns to it.
        assert_eq!(engine.cpu.r[4], CODE + 12);
        assert_eq!((engine.cpu.r[0], engine.cpu.r[5], c.irq_count), (2, 9, 1));
        assert_eq!(board.accesses, [(ns, true, 1), (3 * ns, false, 9)]);
        // Once on entry, then once after each of the two accesses.
        assert_eq!(board.lines_read.get(), 3);
        assert_eq!((c.instructions, c.ns), (7, 7 * ns));
    }
}
