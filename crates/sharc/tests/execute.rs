//! Hand-assembled synthetic instructions from the public ADI field diagrams.
use sharc::execute::{AC, AN, AV, AZ, BTF, Bus, CBUFEN, Core, Fault, IRPTEN, PEYEN, SZ};
use sharc::{Condition, Mode, Space, decode_word};
use std::collections::BTreeMap;
#[derive(Default)]
struct Memory {
    program: BTreeMap<u32, sharc::Instruction>,
    data: BTreeMap<u32, u64>,
    irq: u64,
}
impl Bus for Memory {
    fn fetch(&mut self, pc: u32) -> Result<sharc::Instruction, Fault> {
        self.program.get(&pc).copied().ok_or(Fault::Bus {
            space: Space::Pm,
            address: pc,
        })
    }
    fn read(&mut self, _: Space, a: u32) -> Result<u64, Fault> {
        Ok(*self.data.get(&a).unwrap_or(&0))
    }
    fn write(&mut self, _: Space, a: u32, v: u64) -> Result<(), Fault> {
        self.data.insert(a, v);
        Ok(())
    }
    fn tick(&mut self) -> Result<u64, Fault> {
        let v = self.irq;
        self.irq = 0;
        Ok(v)
    }
}
fn run(c: &mut Core, b: &mut Memory, word: u64) {
    b.program
        .insert(c.pc, decode_word(word, Mode::Isa).unwrap());
    c.step(b).unwrap();
}
fn alu(op: u8, n: u8, x: u8, y: u8) -> u64 {
    (1 << 40) | (31 << 33) | ((op as u64) << 12) | ((n as u64) << 8) | ((x as u64) << 4) | y as u64
}
fn short(op: u64, n: u64, x: u64) -> u64 {
    (0xc000 | op << 8 | n << 4 | x) << 32
}
fn move_reg(src: u64, dst: u64) -> u64 {
    (0x70 << 40) | ((src >> 2) << 38) | (31 << 33) | ((src & 3) << 31) | (dst << 23)
}

#[test]
fn fixed_alu_carry_overflow_saturation_comparison() {
    let mut c = Core::new(0x100, 0);
    let mut b = Memory::default();
    c.set_r(0, 0, 0x7fffffff);
    c.set_r(0, 1, 1);
    run(&mut c, &mut b, alu(1, 2, 0, 1));
    assert_eq!(c.r(0, 2), 0x80000000);
    assert_eq!(c.astat[0] & (AN | AV | AC), AN | AV);
    assert!(!c.condition(Condition(1), 0)); // overflow adjusts signed LT
    c.mode1 = 1 << 13;
    run(&mut c, &mut b, alu(1, 2, 0, 1));
    assert_eq!(c.r(0, 2), 0x7fffffff);
    c.set_r(0, 0, 0);
    run(&mut c, &mut b, alu(2, 2, 0, 1));
    assert_eq!(c.r(0, 2), u32::MAX);
    assert_eq!(c.astat[0] & AC, 0);
    run(&mut c, &mut b, alu(0xa, 3, 0, 1));
    assert_eq!(c.r(0, 3), 0);
    assert!(c.condition(Condition(1), 0));
    c.set_r(0, 0, u32::MAX);
    run(&mut c, &mut b, alu(0xb, 3, 0, 1));
    assert!(c.condition(Condition(18), 0));
}
#[test]
fn visa_short_compute_all_sixteen_operations() {
    let expected = [
        (0, 5),
        (1, 1),
        (2, 2),
        (3, 3),
        (4, !2),
        (5, 3),
        (6, 1),
        (7, 6),
        (8, 0x40a00000),
        (9, 0x3f800000),
        (10, 0x40000000),
        (11, 0x40400000),
        (12, 2),
        (13, 3),
        (14, 1),
        (15, 0x40c00000),
    ];
    for (op, value) in expected {
        let mut c = Core::new(0x100000, 0);
        let mut b = Memory::default();
        let float = matches!(op, 8 | 9 | 11 | 15);
        c.set_r(0, 0, if float { 3f32.to_bits() } else { 3 });
        c.set_r(0, 1, if float { 2f32.to_bits() } else { 2 });
        b.program
            .insert(c.pc, decode_word(short(op, 0, 1), Mode::Visa).unwrap());
        c.step(&mut b).unwrap();
        assert_eq!(c.r(0, 0), value, "short operation {op}");
        assert_eq!(c.pc, 0x100001);
    }
}
#[test]
fn shift_immediate_register_fields_and_out_of_range() {
    let mut c = Core::new(0, 0);
    let mut b = Memory::default();
    c.set_r(0, 1, 0x80000100);
    // Type 6: FEXT R1 BY 8:8 -> R2 (6-bit length in extended immediate).
    let imm = (8u64 << 6) | 8;
    let word = (2 << 40)
        | (31 << 33)
        | ((imm >> 8) << 27)
        | (0x10 << 16)
        | ((imm & 255) << 8)
        | (2 << 4)
        | 1;
    run(&mut c, &mut b, word);
    assert_eq!(c.r(0, 2), 1);
    c.set_r(0, 3, 32);
    run(
        &mut c,
        &mut b,
        (1 << 40) | (31 << 33) | (2 << 20) | (0xcc << 12) | (1 << 4) | 3,
    );
    assert_eq!(c.astat[0] & SZ, SZ);
}
#[test]
#[allow(clippy::identity_op)] // `(0 << n)` terms document the fields left clear.
fn multiplier_accumulator_and_parallel_alu_read_old_operands() {
    let mut c = Core::new(0, 0);
    let mut b = Memory::default();
    c.set_r(0, 0, 7);
    c.set_r(0, 4, 3);
    run(
        &mut c,
        &mut b,
        (1 << 40) | (31 << 33) | (1 << 20) | (0x70 << 12) | (2 << 8) | 4,
    );
    assert_eq!(c.r(0, 2), 21);
    run(
        &mut c,
        &mut b,
        (1 << 40) | (31 << 33) | (1 << 20) | (0xb4 << 12) | 4,
    );
    assert_eq!(c.mr[0][0], 21);
    c.set_r(0, 0, 2f32.to_bits());
    c.set_r(0, 4, 3f32.to_bits());
    c.set_r(0, 8, 4f32.to_bits());
    c.set_r(0, 12, 5f32.to_bits());
    let multif = (0x58 << 16) | (8 << 12) | (1 << 8);
    run(&mut c, &mut b, (1 << 40) | (31 << 33) | multif);
    assert_eq!(c.r(0, 8), 6f32.to_bits());
    assert_eq!(c.r(0, 1), 9f32.to_bits());
    // Simultaneous fixed add/sub with aliased input/output.
    c.set_r(0, 0, 9);
    c.set_r(0, 1, 4);
    run(
        &mut c,
        &mut b,
        (1 << 40) | (31 << 33) | (7 << 16) | (2 << 12) | (0 << 8) | 1,
    );
    assert_eq!(c.r(0, 0), 13);
    assert_eq!(c.r(0, 2), 5);
}
#[test]
fn dag_base_circular_pre_post_and_immediate_modify() {
    let mut c = Core::new(0, 0);
    let mut b = Memory::default();
    c.write_register(0x40, 100).unwrap();
    assert_eq!(c.d(0).index, 100);
    c.write_register(0x30, 4).unwrap();
    c.write_register(0x20, 1).unwrap();
    c.set_index(0, 103);
    c.mode1 = CBUFEN;
    b.data.insert(103, 23);
    run(&mut c, &mut b, (0x50 << 40) | (31 << 33));
    assert_eq!(c.r(0, 0), 23);
    assert_eq!(c.d(0).index, 100);
    // Type 7 Id=Is XOR 1, forced circular modify, even with CBUFEN clear.
    c.mode1 = 0;
    run(&mut c, &mut b, (4 << 40) | (31 << 33) | (1 << 24));
    assert_eq!(c.d(1).index, 101);
    assert_eq!(c.d(0).index, 100);
    run(
        &mut c,
        &mut b,
        (0x16 << 40) | (1 << 32) | u64::from(u32::MAX),
    );
    assert_eq!(c.d(1).index, 100);
}
#[test]
fn memory_families_parallel_compute_and_universal_register_move() {
    let mut c = Core::new(0, 0);
    let mut b = Memory::default();
    c.write_register(0x10, 100).unwrap();
    c.write_register(0x18, 200).unwrap();
    c.set_r(0, 1, 7);
    c.set_r(0, 2, 9);
    b.data.insert(100, 11);
    b.data.insert(200, 13);
    // Type 1 dual reads + ALU sees original R1/R2 before loads.
    run(
        &mut c,
        &mut b,
        (0x20 << 40) | (1 << 33) | (2 << 23) | (1 << 12) | (3 << 8) | (1 << 4) | 2,
    );
    assert_eq!(c.r(0, 3), 16);
    assert_eq!((c.r(0, 1), c.r(0, 2)), (11, 13));
    // Type 4 pre-modified immediate displacement, direct (14), offset (15), immediate store (16).
    b.data.insert(102, 42);
    run(
        &mut c,
        &mut b,
        (0x60 << 40) | (31 << 33) | (2 << 27) | (4 << 23),
    );
    assert_eq!(c.r(0, 4), 42);
    run(&mut c, &mut b, (0x11 << 40) | (4 << 32) | 300);
    assert_eq!(b.data[&300], 42);
    run(&mut c, &mut b, (0xa0 << 40) | (5 << 32) | 2);
    assert_eq!(c.r(0, 5), 42);
    run(&mut c, &mut b, (0x90 << 40) | 77);
    assert_eq!(b.data[&100], 77);
    run(&mut c, &mut b, move_reg(0x10, 0x11));
    assert_eq!(c.d(1).index, 100);
}
#[test]
fn mixed_width_call_delay_return_and_frame_operations() {
    let mut c = Core::new(100, 0);
    let mut b = Memory::default();
    b.program
        .insert(101, decode_word(short(5, 0, 0), Mode::Visa).unwrap());
    b.program.insert(
        102,
        decode_word((0x0f80 << 32) | (7 << 16), Mode::Visa).unwrap(),
    );
    run(
        &mut c,
        &mut b,
        (6 << 40) | (1 << 39) | (31 << 33) | (1 << 26) | 200,
    );
    assert_eq!(c.pc, 101);
    assert_eq!(c.pc_depth(), 1);
    c.step(&mut b).unwrap();
    assert_eq!(c.pc, 102);
    c.step(&mut b).unwrap();
    assert_eq!(c.pc, 200);
    run(&mut c, &mut b, (0xa << 40) | (31 << 33));
    assert_eq!(c.pc, 104);
    assert_eq!(c.pc_depth(), 0);
    c.set_index(6, 300);
    c.set_index(7, 290);
    b.data.insert(290, 123);
    b.program.insert(105, decode_word(0, Mode::Isa).unwrap());
    b.program.insert(106, decode_word(0, Mode::Isa).unwrap());
    run(&mut c, &mut b, 0x180400000200);
    assert_eq!(c.r(0, 2), 300);
    assert_eq!(c.d(6).index, 290);
    c.step(&mut b).unwrap();
    c.step(&mut b).unwrap();
    assert_eq!(c.pc, 0x200);
    run(&mut c, &mut b, 0x190000000000);
    assert_eq!((c.d(6).index, c.d(7).index), (123, 290));
}
#[test]
fn nested_counted_loops_and_stack_pop() {
    let mut c = Core::new(100, 0);
    let mut b = Memory::default();
    run(&mut c, &mut b, (0xc << 40) | (2 << 24) | 3);
    b.program.insert(
        101,
        decode_word((0xc << 40) | (3 << 24) | 1, Mode::Isa).unwrap(),
    );
    b.program
        .insert(102, decode_word(alu(0x29, 0, 0, 0), Mode::Isa).unwrap());
    b.program.insert(103, decode_word(0, Mode::Isa).unwrap());
    for _ in 0..10 {
        if c.pc == 104 {
            break;
        }
        c.step(&mut b).unwrap();
    }
    assert_eq!(c.pc, 104);
    assert_eq!(c.r(0, 0), 6);
    assert_eq!((c.loop_depth(), c.pc_depth()), (0, 0));
    run(&mut c, &mut b, (0x17 << 40) | (1 << 35));
    assert_eq!(c.pc_depth(), 1);
    run(&mut c, &mut b, (0x17 << 40) | (1 << 34));
    assert_eq!(c.pc_depth(), 0);
}
#[test]
#[allow(clippy::identity_op)] // `(0 << n)` terms document the fields left clear.
fn system_bits_conditionals_and_mode_bank_latency() {
    let mut c = Core::new(0, 0);
    let mut b = Memory::default();
    run(
        &mut c,
        &mut b,
        (0x14 << 40) | (0 << 37) | (2 << 32) | (1 << 10),
    ); // MODE1 set secondary low
    c.set_r(0, 0, 9);
    assert_eq!(c.data[0][0][0] >> 8, 9);
    run(&mut c, &mut b, 0);
    assert_eq!(c.r(0, 0), 0);
    run(
        &mut c,
        &mut b,
        (0x14 << 40) | (4 << 37) | (2 << 32) | (1 << 10),
    );
    assert_eq!(c.astat[0] & BTF, BTF);
    run(
        &mut c,
        &mut b,
        (0x14 << 40) | (1 << 37) | (2 << 32) | (1 << 10),
    );
    run(&mut c, &mut b, 0);
    assert_eq!(c.r(0, 0), 9);
    c.astat[0] = AZ;
    run(&mut c, &mut b, (1 << 40) | (16 << 33) | (0x29 << 12));
    assert_eq!(c.r(0, 0), 9);
}
#[test]
fn simd_companions_and_broadcast() {
    let mut c = Core::new(0, 0);
    let mut b = Memory::default();
    c.mode1 = PEYEN;
    c.set_r(0, 0, 2);
    c.set_r(1, 0, 5);
    run(&mut c, &mut b, alu(0x29, 0, 0, 0));
    assert_eq!((c.r(0, 0), c.r(1, 0)), (3, 6));
    c.set_index(0, 100);
    b.data.insert(100, 21);
    b.data.insert(101, 34);
    run(&mut c, &mut b, (0x50 << 40) | (31 << 33));
    assert_eq!((c.r(0, 0), c.r(1, 0)), (21, 34));
    c.mode1 |= 1 << 22;
    c.set_index(1, 100);
    run(&mut c, &mut b, (0x50 << 40) | (1 << 41) | (31 << 33));
    assert_eq!((c.r(0, 0), c.r(1, 0)), (21, 21));
}
#[test]
fn idle_masked_interrupt_delayed_rti_and_timer() {
    let mut c = Core::new(100, 0x800);
    let mut b = Memory::default();
    c.mode1 = IRPTEN;
    c.write_register(0x7d, 1 << 12).unwrap();
    run(&mut c, &mut b, 1 << 39);
    assert!(c.idle);
    b.irq = 1 << 19;
    c.step(&mut b).unwrap();
    assert!(c.idle);
    b.program.insert(
        0x84c,
        decode_word((0xb << 40) | (31 << 33) | (1 << 26), Mode::Isa).unwrap(),
    );
    b.program.insert(0x84d, decode_word(0, Mode::Isa).unwrap());
    b.program.insert(0x84e, decode_word(0, Mode::Isa).unwrap());
    c.step(&mut b).unwrap();
    assert!(!c.idle);
    assert_eq!(c.pc, 0x84d);
    c.step(&mut b).unwrap();
    c.step(&mut b).unwrap();
    assert_eq!(c.pc, 101);
    assert_eq!(c.irptl, 0);
    assert_eq!(c.pc_depth(), 0);
    c.mode2 = 1 << 5;
    c.tperiod = 4;
    c.tcount = 1;
    run(&mut c, &mut b, 0);
    assert!(c.irptl & (1 << 4) != 0);
}
#[test]
fn unsupported_instructions_fault_and_stacks_are_bounded() {
    let mut c = Core::new(0, 0);
    let mut b = Memory::default();
    c.set_r(0, 0, 1f32.to_bits()); // A normal input needs the seed ROM.
    b.program
        .insert(0, decode_word(alu(0xc4, 0, 0, 0), Mode::Isa).unwrap());
    assert_eq!(c.step(&mut b), Err(Fault::MissingSeedRom));
    let mut c = Core::new(0, 0);
    for _ in 0..30 {
        run(&mut c, &mut b, (0x17 << 40) | (1 << 35));
    }
    b.program.insert(
        c.pc,
        decode_word((0x17 << 40) | (1 << 35), Mode::Isa).unwrap(),
    );
    assert_eq!(c.step(&mut b), Err(Fault::StackOverflow));
}

#[test]
fn mr_transfer_both_directions_and_arithmetic_loop() {
    let mut c = Core::new(100, 0);
    let mut b = Memory::default();
    c.set_r(0, 7, 123);
    run(
        &mut c,
        &mut b,
        (1 << 40) | (31 << 33) | (0x41 << 16) | (7 << 8),
    );
    assert_eq!(c.mr[0][0], 123);
    run(
        &mut c,
        &mut b,
        (1 << 40) | (31 << 33) | (0x40 << 16) | (4 << 8),
    );
    assert_eq!(c.r(0, 4), 123);
    c.astat[0] = 0;
    run(&mut c, &mut b, (0xe << 40) | 1); // DO next UNTIL EQ
    b.program
        .insert(c.pc, decode_word(alu(2, 0, 0, 0), Mode::Isa).unwrap());
    c.step(&mut b).unwrap();
    assert_eq!(c.loop_depth(), 0);
}
#[test]
fn type10_else_compute_memory_and_branch_snapshot() {
    let mut c = Core::new(100, 0);
    let mut b = Memory::default();
    c.set_index(0, 300);
    c.set_index(8, 400);
    c.set_r(0, 0, 7);
    c.astat[0] = 0;
    // IF EQ JUMP (M8,I8), ELSE R0=R0+1, DM(I0,M0)=R0.
    run(&mut c, &mut b, (0xd0 << 40) | (0x29 << 12));
    assert_eq!(c.pc, 101);
    assert_eq!(c.r(0, 0), 8);
    assert_eq!(b.data[&300], 7);
    c.astat[0] = AZ;
    run(&mut c, &mut b, (0xd0 << 40) | (0x29 << 12));
    assert_eq!(c.pc, 400);
    assert_eq!(c.r(0, 0), 8);
}
#[test]
fn immediate_sign_extension_and_simd_independent_conditions() {
    let mut c = Core::new(0x100000, 0);
    let mut b = Memory::default();
    b.program.insert(
        c.pc,
        decode_word((0x0fa7 << 32) | (0xffff << 16), Mode::Visa).unwrap(),
    );
    c.step(&mut b).unwrap();
    assert_eq!(c.d(7).modifier, u32::MAX);
    c.mode1 = PEYEN;
    c.astat = [AZ, 0];
    c.set_r(0, 0, 2);
    c.set_r(1, 0, 5);
    run(&mut c, &mut b, (1 << 40) | (0x29 << 12));
    assert_eq!((c.r(0, 0), c.r(1, 0)), (3, 5));
}
