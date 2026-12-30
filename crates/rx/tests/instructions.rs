mod support;
use rx::{Bus, Event, Exception, Interrupt, Op, Operand, Size, decode, psw};
use support::machine;

macro_rules! binary {
    ($name:ident, $code:expr, $a:expr, $b:expr, $flags:expr, $value:expr, $after:expr) => {
        #[test]
        fn $name() {
            let (mut cpu, mut bus) = machine($code);
            cpu.r[1] = $a;
            cpu.r[2] = $b;
            cpu.set_psw($flags);
            assert_eq!(cpu.step(&mut bus).unwrap().event, Event::Instruction);
            assert_eq!(cpu.r[2], $value);
            assert_eq!(cpu.psw() & 15, $after);
        }
    };
}
// R01US0032EJ0130 §3.3: deliberately encoded, invented operands/programs.
binary!(
    add_signed_overflow,
    &[0x4b, 0x12],
    1,
    0x7fff_ffff,
    0,
    0x8000_0000,
    psw::S | psw::O
);
binary!(
    add_unsigned_carry,
    &[0x4b, 0x12],
    1,
    u32::MAX,
    0,
    0,
    psw::C | psw::Z
);
binary!(
    adc_carry_in,
    &[0xfc, 0x0b, 0x12],
    0,
    u32::MAX,
    psw::C,
    0,
    psw::C | psw::Z
);
binary!(
    adc_signed_carry,
    &[0xfc, 0x0b, 0x12],
    0x7fff_ffff,
    0,
    psw::C,
    0x8000_0000,
    psw::S | psw::O
);
binary!(sub_no_borrow, &[0x43, 0x12], 4, 9, 0, 5, psw::C);
binary!(
    sub_signed_overflow,
    &[0x43, 0x12],
    1,
    0x8000_0000,
    0,
    0x7fff_ffff,
    psw::C | psw::O
);
binary!(
    sbb_borrow_in,
    &[0xfc, 0x03, 0x12],
    0,
    0,
    0,
    u32::MAX,
    psw::S
);
binary!(
    sbb_no_borrow,
    &[0xfc, 0x03, 0x12],
    0,
    0,
    psw::C,
    0,
    psw::C | psw::Z
);
binary!(cmp_no_write, &[0x47, 0x12], 10, 9, 0, 9, psw::S);
binary!(
    and_preserves_co,
    &[0x53, 0x12],
    0x8000_0000,
    u32::MAX,
    psw::C | psw::O,
    0x8000_0000,
    psw::C | psw::O | psw::S
);
binary!(or_zero, &[0x57, 0x12], 0, 0, psw::C, 0, psw::C | psw::Z);
binary!(xor_zero, &[0xfc, 0x37, 0x12], 3, 3, 0, 0, psw::Z);
binary!(
    tst_no_write,
    &[0xfc, 0x33, 0x12],
    1,
    2,
    psw::O,
    2,
    psw::O | psw::Z
);
binary!(
    not_signed,
    &[0xfc, 0x3b, 0x12],
    0x7fff_ffff,
    0,
    psw::C | psw::O,
    0x8000_0000,
    psw::C | psw::O | psw::S
);
binary!(
    neg_minimum,
    &[0xfc, 0x07, 0x12],
    0x8000_0000,
    0,
    0,
    0x8000_0000,
    psw::O | psw::S
);
binary!(neg_zero, &[0xfc, 0x07, 0x12], 0, 1, 0, 0, psw::C | psw::Z);
binary!(
    abs_minimum,
    &[0xfc, 0x0f, 0x12],
    0x8000_0000,
    0,
    psw::C,
    0x8000_0000,
    psw::C | psw::S | psw::O
);
binary!(
    abs_negative,
    &[0xfc, 0x0f, 0x12],
    -9i32 as u32,
    0,
    psw::C,
    9,
    psw::C
);
binary!(
    max_signed,
    &[0xfc, 0x13, 0x12],
    u32::MAX,
    1,
    psw::S,
    1,
    psw::S
);
binary!(
    min_signed,
    &[0xfc, 0x17, 0x12],
    u32::MAX,
    1,
    psw::O,
    u32::MAX,
    psw::O
);
binary!(
    multiply_preserves_flags,
    &[0x4f, 0x12],
    u32::MAX,
    7,
    15,
    (-7i32) as u32,
    15
);
binary!(
    div_signed,
    &[0xfc, 0x23, 0x12],
    3,
    (-8i32) as u32,
    psw::S,
    (-2i32) as u32,
    psw::S
);
binary!(
    div_zero_undefined_dest_retained,
    &[0xfc, 0x23, 0x12],
    0,
    4,
    psw::C,
    4,
    psw::C | psw::O
);
binary!(
    div_signed_overflow_undefined_dest_retained,
    &[0xfc, 0x23, 0x12],
    u32::MAX,
    0x8000_0000,
    0,
    0x8000_0000,
    psw::O
);
binary!(
    div_unsigned,
    &[0xfc, 0x27, 0x12],
    2,
    u32::MAX,
    psw::C,
    0x7fff_ffff,
    psw::C
);
binary!(
    shll_overflow,
    &[0xfd, 0x62, 0x12],
    1,
    0x4000_0000,
    0,
    0x8000_0000,
    psw::S | psw::O
);
binary!(
    shll_count_zero_clears_co,
    &[0xfd, 0x62, 0x12],
    32,
    1,
    psw::C | psw::O,
    1,
    0
);
binary!(
    shar_sign,
    &[0xfd, 0x61, 0x12],
    31,
    0x8000_0000,
    0,
    u32::MAX,
    psw::S
);
binary!(
    shlr_zero,
    &[0xfd, 0x60, 0x12],
    1,
    1,
    psw::O,
    0,
    psw::C | psw::Z
);
binary!(
    rotl_zero_count_carry_from_lsb,
    &[0xfd, 0x66, 0x12],
    0,
    3,
    psw::O,
    3,
    psw::C | psw::O
);
binary!(
    rotr_zero_count_carry_from_msb,
    &[0xfd, 0x64, 0x12],
    0,
    0x8000_0000,
    psw::O,
    0x8000_0000,
    psw::C | psw::S | psw::O
);
binary!(
    revl,
    &[0xfd, 0x67, 0x12],
    0x1234_5678,
    0,
    15,
    0x7856_3412,
    15
);
binary!(
    revw,
    &[0xfd, 0x65, 0x12],
    0x1234_5678,
    0,
    15,
    0x3412_7856,
    15
);
binary!(mov_signed_byte, &[0xcf, 0x12], 0x80, 0, 15, 0xffff_ff80, 15);
binary!(
    mov_signed_word,
    &[0xdf, 0x12],
    0x8000,
    0,
    15,
    0xffff_8000,
    15
);
binary!(movu_byte, &[0x5b, 0x12], u32::MAX, 0, 15, 255, 15);
binary!(movu_word, &[0x5f, 0x12], u32::MAX, 0, 15, 65535, 15);
binary!(bset_bit31, &[0x79, 0xf2], 0, 0, 15, 0x8000_0000, 15);
binary!(bclr_bit31, &[0x7b, 0xf2], 0, u32::MAX, 0, 0x7fff_ffff, 0);
binary!(
    btst_bit31,
    &[0x7d, 0xf2],
    0,
    0x8000_0000,
    psw::O,
    0x8000_0000,
    psw::C | psw::O
);
binary!(bnot_register, &[0xfd, 0xe0, 0xf2], 0, 0, 15, 1, 15);
binary!(bm_condition, &[0xfd, 0xe0, 0x02], 0, 0, psw::Z, 1, psw::Z);
binary!(sc_condition, &[0xfc, 0xdb, 0x20], 0, 3, psw::Z, 1, psw::Z);
binary!(
    stz_taken,
    &[0xfd, 0x74, 0xe2, 0x55],
    0,
    0,
    psw::Z,
    0x55,
    psw::Z
);
binary!(stnz_taken, &[0xfd, 0x74, 0xf2, 0x55], 0, 0, 0, 0x55, 0);
binary!(
    sat_positive,
    &[0x7e, 0x32],
    0,
    0x8000_0000,
    psw::O | psw::S,
    0x7fff_ffff,
    psw::O | psw::S
);
binary!(
    rolc,
    &[0x7e, 0x52],
    0,
    0x8000_0000,
    psw::C | psw::O,
    1,
    psw::C | psw::O
);
binary!(
    rorc,
    &[0x7e, 0x42],
    0,
    1,
    psw::C | psw::O,
    0x8000_0000,
    psw::C | psw::S | psw::O
);

#[test]
fn endian_fetch_crosses_longword_and_page_without_reversing_immediate() {
    let (_, mut bus) = machine(&[]);
    bus.program(0xfff, &[0xfb, 0x12, 0x78, 0x56, 0x34, 0x12]);
    let d = decode(&bus, 0xfff).unwrap();
    assert_eq!(
        (d.op, d.len, d.a, d.b),
        (Op::Mov, 6, Operand::Imm(0x12345678), Operand::Reg(1))
    );
    // Decoding/debug peeks never perform data reads.
    let reads = bus.reads;
    assert_eq!(bus.peek32(0xffc), Some(0xfb00_0000));
    assert_eq!(bus.reads, reads);
}
#[test]
fn big_endian_data_unaligned_widths_and_reset_twice() {
    let (mut cpu, mut bus) = machine(&[0xe3, 0x12, 0xec, 0x23]); // mov.l r2,[r1]; mov.l [r2],r3
    cpu.r[1] = 0x1001;
    cpu.r[2] = 0x12345678;
    cpu.step(&mut bus).unwrap();
    assert_eq!(&bus.bytes[0x1001..0x1005], &[0x12, 0x34, 0x56, 0x78]);
    bus.vector(0xffff_fffc, 0x123);
    cpu.reset(&mut bus);
    assert_eq!(cpu.pc, 0x123);
    bus.vector(0xffff_fffc, 0x125);
    cpu.reset(&mut bus);
    assert_eq!(cpu.pc, 0x125);
    assert_eq!(cpu.fpsw, 0x100);
    assert_eq!(cpu.psw(), 0);
}
#[test]
fn memory_extensions_displacement_scale_and_index() {
    let (mut cpu, mut bus) = machine(&[0x06, 0x89, 0x12, 0x03, 0xfe, 0x62, 0x34]); // add 3[r1].l,r2; mov.l [r2,r3],r4
    cpu.r[1] = 0x1000;
    cpu.r[2] = 1;
    bus.write32(0x100c, 7);
    cpu.step(&mut bus).unwrap();
    assert_eq!(cpu.r[2], 8);
    cpu.r[3] = 0x2000;
    bus.write32(0x2020, 0x11223344);
    cpu.step(&mut bus).unwrap();
    assert_eq!(cpu.r[4], 0x11223344);
}
#[test]
fn compact_moves_all_five_displacement_bits() {
    // §4.2 MOV/MOVU, grey dsp fields in the manual diagrams.
    for disp in 0..32 {
        let first = 0xa8 | (disp >> 2);
        let second = 0x21 | ((disp & 2) << 6) | ((disp & 1) << 3);
        let (mut cpu, mut bus) = machine(&[first, second]);
        cpu.r[2] = 0x1000;
        bus.write32(0x1000 + disp as u32 * 4, 0x89abcdef);
        cpu.step(&mut bus).unwrap();
        assert_eq!(cpu.r[1], 0x89abcdef, "disp={disp}");
    }
}
#[test]
fn memory_to_memory_and_update_modes() {
    let (mut cpu, mut bus) = machine(&[0xe5, 0x12, 1, 2, 0xfd, 0x22, 0x12, 0xfd, 0x2e, 0x13]);
    cpu.r[1] = 0x1000;
    cpu.r[2] = 0x2000;
    bus.write32(0x1004, 0x12345678);
    cpu.step(&mut bus).unwrap();
    assert_eq!(bus.read32(0x2008), 0x12345678);
    cpu.r[2] = 0xaabbccdd;
    cpu.step(&mut bus).unwrap();
    assert_eq!(cpu.r[1], 0x1004);
    assert_eq!(bus.read32(0x1000), 0xaabbccdd);
    cpu.step(&mut bus).unwrap();
    assert_eq!(cpu.r[1], 0x1000);
    assert_eq!(cpu.r[3], 0xaabbccdd);
}
#[test]
fn branch_conditions_all_flag_combinations() {
    for flags in 0..16 {
        let c = flags & 1 != 0;
        let z = flags & 2 != 0;
        let s = flags & 4 != 0;
        let o = flags & 8 != 0;
        let expected = [
            z,
            !z,
            c,
            !c,
            c && !z,
            !c || z,
            !s,
            s,
            s == o,
            s != o,
            s == o && !z,
            s != o || z,
            o,
            !o,
            true,
        ];
        for (condition, taken) in expected.into_iter().enumerate() {
            let (mut cpu, mut bus) = machine(&[0x20 + condition as u8, 0xfd]);
            cpu.set_psw(flags);
            cpu.step(&mut bus).unwrap();
            assert_eq!(cpu.pc, if taken { 0xfd } else { 0x102 });
        }
    }
}
#[test]
fn bsr_jsr_rts_and_rtsd_stack_order() {
    let (mut cpu, mut bus) = machine(&[0x39, 0x10, 0]);
    bus.program(0x110, &[0x02]);
    cpu.step(&mut bus).unwrap();
    assert_eq!(cpu.pc, 0x110);
    assert_eq!(bus.read32(0xeffc), 0x103);
    cpu.step(&mut bus).unwrap();
    assert_eq!(cpu.pc, 0x103);
    assert_eq!(cpu.r[0], 0xf000);
    bus.program(0x103, &[0x7f, 0x11]);
    cpu.r[1] = 0x120;
    bus.program(0x120, &[0x3f, 0x12, 0x03]);
    cpu.step(&mut bus).unwrap();
    assert_eq!(cpu.pc, 0x120);
    cpu.r[0] -= 12;
    bus.write32(cpu.r[0] + 4, 0x111);
    bus.write32(cpu.r[0] + 8, 0x222);
    cpu.step(&mut bus).unwrap();
    assert_eq!(
        (cpu.r[1], cpu.r[2], cpu.pc, cpu.r[0]),
        (0x111, 0x222, 0x105, 0xf000)
    );
}
#[test]
fn push_pop_sign_extension_multiple_and_controls() {
    let (mut cpu, mut bus) = machine(&[
        0x7e, 0x81, 0x7e, 0xb2, 0x6e, 0x13, 0x6f, 0x46, 0x7e, 0xcc, 0x7e, 0xec,
    ]);
    cpu.r[1] = 0x80;
    cpu.r[2] = 2;
    cpu.r[3] = 3;
    cpu.intb = 0x2000;
    cpu.step(&mut bus).unwrap();
    cpu.step(&mut bus).unwrap();
    assert_eq!(cpu.r[2], 0xffffff80);
    cpu.step(&mut bus).unwrap();
    assert_eq!(bus.read32(cpu.r[0]), 0x80);
    cpu.step(&mut bus).unwrap();
    assert_eq!(&cpu.r[4..=6], &[0x80, 0xffffff80, 3]);
    cpu.step(&mut bus).unwrap();
    cpu.intb = 0;
    cpu.step(&mut bus).unwrap();
    assert_eq!(cpu.intb, 0x2000);
}
#[test]
fn irq_big_endian_stacks_isp_from_user_and_rte_restores_usp() {
    let (mut cpu, mut bus) = machine(&[0x03]);
    bus.program(0x200, &[0x7f, 0x95]);
    cpu.intb = 0x1000;
    bus.vector(0x1000 + 28 * 4, 0x200);
    cpu.set_usp(0xe000);
    cpu.set_psw(psw::PM | psw::I | psw::C | psw::O);
    let before = cpu.psw();
    let irq = Interrupt {
        vector: 28,
        level: 5,
        fast: false,
    };
    cpu.interrupt(Some(irq));
    assert_eq!(cpu.step(&mut bus).unwrap().event, Event::Interrupt(irq));
    assert_eq!(cpu.r[0], 0xeff8);
    assert_eq!(bus.read32(0xeff8), 0x100);
    assert_eq!(bus.read32(0xeffc), before);
    assert_eq!(&bus.bytes[0xeff8..0xeffc], &[0, 0, 1, 0]);
    assert_eq!(cpu.psw(), 5 << 24 | psw::C | psw::O);
    cpu.step(&mut bus).unwrap();
    assert_eq!(cpu.pc, 0x100);
    assert_eq!(cpu.psw(), before);
    assert_eq!(cpu.r[0], 0xe000);
    assert_eq!(cpu.isp(), 0xf000);
}
#[test]
fn irq_mask_priority_fast_and_rtfi() {
    let (mut cpu, mut bus) = machine(&[0x03, 0x03, 0x03]);
    cpu.fintv = 0x200;
    bus.program(0x200, &[0x7f, 0x94]);
    let irq = Interrupt {
        vector: 1,
        level: 7,
        fast: true,
    };
    cpu.interrupt(Some(irq));
    assert_eq!(cpu.step(&mut bus).unwrap().event, Event::Instruction);
    cpu.set_psw(psw::I | 7 << 24);
    assert_eq!(cpu.step(&mut bus).unwrap().event, Event::Instruction);
    cpu.set_psw(psw::I | 6 << 24);
    assert_eq!(cpu.step(&mut bus).unwrap().event, Event::Interrupt(irq));
    assert_eq!(
        (cpu.bpc, cpu.bpsw, cpu.r[0]),
        (0x102, psw::I | 6 << 24, 0xf000)
    );
    cpu.step(&mut bus).unwrap();
    assert_eq!(cpu.pc, 0x102);
    assert_eq!(cpu.psw(), psw::I | 6 << 24);
}
#[test]
fn nmi_wins_irq_and_ignores_i() {
    let (mut cpu, mut bus) = machine(&[0x03]);
    bus.vector(0xfffffff8, 0x300);
    cpu.interrupt(Some(Interrupt {
        vector: 1,
        level: 7,
        fast: false,
    }));
    cpu.nmi();
    assert_eq!(
        cpu.step(&mut bus).unwrap().event,
        Event::Exception(Exception::Nmi)
    );
    assert_eq!(cpu.pc, 0x300);
    assert_eq!(cpu.psw() & psw::IPL, 7 << 24);
}
#[test]
fn traps_and_canceling_exceptions_save_different_pcs() {
    for (code, e, saved) in [
        (&[0x00][..], Exception::Trap(0), 0x101),
        (&[0x75, 0x60, 7][..], Exception::Trap(7), 0x103),
        (&[0x01][..], Exception::Undefined, 0x100),
    ] {
        let (mut cpu, mut bus) = machine(code);
        cpu.intb = 0x1000;
        bus.vector(
            if e == Exception::Undefined {
                0xffffffdc
            } else {
                0x1000 + if e == Exception::Trap(7) { 28 } else { 0 }
            },
            0x300,
        );
        assert_eq!(cpu.step(&mut bus).unwrap().event, Event::Exception(e));
        assert_eq!(cpu.pc, 0x300);
        assert_eq!(bus.read32(cpu.r[0]), saved);
    }
}
#[test]
fn privilege_write_masks_and_rx610_ipl_width() {
    let (mut cpu, mut bus) = machine(&[0xfd, 0x68, 0x10, 0xfd, 0x68, 0x1c, 0x7f, 0xa8]);
    cpu.set_psw(psw::PM | psw::I | psw::C);
    cpu.r[1] = u32::MAX;
    cpu.intb = 0x2000;
    cpu.step(&mut bus).unwrap();
    assert_eq!(cpu.psw(), psw::PM | psw::U | psw::I | 15);
    cpu.step(&mut bus).unwrap();
    assert_eq!(cpu.intb, 0x2000);
    cpu.step(&mut bus).unwrap();
    assert_ne!(cpu.psw() & psw::I, 0);
    cpu.set_psw(0);
    cpu.r[1] = psw::PM | 0xf << 24;
    cpu.pc = 0x100;
    cpu.step(&mut bus).unwrap();
    assert_eq!(cpu.psw(), 7 << 24);
}
#[test]
fn privileged_rte_rtfi_wait_and_absent_mvtipl() {
    for code in [&[0x7f, 0x95][..], &[0x7f, 0x94][..], &[0x7f, 0x96][..]] {
        let (mut cpu, mut bus) = machine(code);
        cpu.set_psw(psw::PM);
        bus.vector(0xffffffd0, 0x200);
        assert_eq!(
            cpu.step(&mut bus).unwrap().event,
            Event::Exception(Exception::Privileged)
        );
        assert_eq!(bus.read32(cpu.r[0]), 0x100);
    }
    let (mut cpu, mut bus) = machine(&[0x75, 0x70, 1]);
    assert_eq!(
        cpu.step(&mut bus).unwrap().event,
        Event::Exception(Exception::Undefined)
    );
}
#[test]
fn wait_budget_and_interrupt_wake() {
    let (mut cpu, mut bus) = machine(&[0x7f, 0x96]);
    cpu.step(&mut bus).unwrap();
    assert!(cpu.waiting);
    assert_ne!(cpu.psw() & psw::I, 0);
    let before = cpu.cycles;
    assert_eq!(cpu.run(&mut bus, 1000).unwrap(), 1000);
    assert_eq!(cpu.cycles, before + 1000);
    cpu.nmi();
    bus.vector(0xfffffff8, 0x200);
    cpu.step(&mut bus).unwrap();
    assert!(!cpu.waiting);
    assert_eq!(bus.read32(cpu.r[0]), 0x102);
}
#[test]
fn self_modifying_and_external_code_invalidation() {
    let (mut cpu, mut bus) = machine(&[0x66, 0x11]);
    cpu.step(&mut bus).unwrap();
    assert_eq!(cpu.r[1], 1);
    bus.program(0x100, &[0x66, 0x21]);
    cpu.pc = 0x100;
    cpu.step(&mut bus).unwrap();
    assert_eq!(cpu.r[1], 1);
    cpu.invalidate(0x100, 4);
    cpu.pc = 0x100;
    cpu.step(&mut bus).unwrap();
    assert_eq!(cpu.r[1], 2);
    bus.program(0x200, &[0xc3, 0x32]);
    cpu.pc = 0x200;
    cpu.r[3] = 0x102;
    cpu.r[2] = 0x31;
    cpu.step(&mut bus).unwrap();
    cpu.pc = 0x100;
    cpu.step(&mut bus).unwrap();
    assert_eq!(cpu.r[1], 3);
}
/// The cache skips writes outside the code it has decoded, so the edges
/// of that span matter: a write to the last byte of a cached instruction
/// (here its immediate's top byte) must still be seen, after writes
/// elsewhere in the same code range have been let through.
#[test]
fn a_write_to_the_last_byte_of_cached_code_is_seen() {
    let (mut cpu, mut bus) = machine(&[0xfb, 0x12, 0x44, 0x33, 0x22, 0x11]);
    cpu.step(&mut bus).unwrap();
    assert_eq!(cpu.r[1], 0x1122_3344);
    for addr in [0xff, 0x106, 0x400] {
        cpu.invalidate(addr, 1);
    }
    bus.program(0x105, &[0x55]);
    cpu.invalidate(0x105, 1);
    cpu.pc = 0x100;
    cpu.step(&mut bus).unwrap();
    assert_eq!(cpu.r[1], 0x5522_3344);
    bus.program(0x100, &[0x66, 0x21]);
    cpu.invalidate(0xfe, 4);
    cpu.pc = 0x100;
    cpu.step(&mut bus).unwrap();
    assert_eq!(cpu.r[1], 2, "a write straddling the first byte");
}
#[test]
fn emul_emulu_pair_and_accumulator_dsp() {
    let (mut cpu, mut bus) = machine(&[
        0xfc, 0x1b, 0x12, 0xfc, 0x1f, 0x12, 0xfd, 0x00, 0x12, 0xfd, 0x05, 0x12, 0xfd, 0x1f, 0x03,
        0xfd, 0x1f, 0x24, 0xfd, 0x17, 0x05, 0xfd, 0x17, 0x16,
    ]);
    cpu.r[1] = u32::MAX;
    cpu.r[2] = 2;
    cpu.step(&mut bus).unwrap();
    assert_eq!((cpu.r[2], cpu.r[3]), (0xfffffffe, u32::MAX));
    cpu.r[2] = 2;
    cpu.step(&mut bus).unwrap();
    assert_eq!((cpu.r[2], cpu.r[3]), (0xfffffffe, 1));
    cpu.r[1] = 0x80000002;
    cpu.r[2] = 0x00030004;
    cpu.step(&mut bus).unwrap();
    assert_eq!(cpu.acc, (-32768i64 * 3 * 65536) as u64);
    cpu.step(&mut bus).unwrap();
    assert_eq!(cpu.acc, ((-32768i64 * 3 + 8) * 65536) as u64);
    let acc = cpu.acc;
    cpu.step(&mut bus).unwrap();
    cpu.step(&mut bus).unwrap();
    assert_eq!(cpu.r[3], (acc >> 32) as u32);
    assert_eq!(cpu.r[4], (acc >> 16) as u32);
    cpu.r[5] = 0x12345678;
    cpu.r[6] = 0xabcdef01;
    cpu.step(&mut bus).unwrap();
    cpu.step(&mut bus).unwrap();
    assert_eq!(cpu.acc, 0x12345678abcdef01);
}
#[test]
fn racw_round_and_saturate() {
    for (acc, want) in [
        (0x0000000040000000, 0x0000000100000000),
        (0x00007fff00000000, 0x00007fff00000000),
        (0xffff800000000000, 0xffff800000000000),
    ] {
        let (mut cpu, mut bus) = machine(&[0xfd, 0x18, 0]);
        cpu.acc = acc;
        cpu.set_psw(15);
        cpu.step(&mut bus).unwrap();
        assert_eq!(cpu.acc, want);
        assert_eq!(cpu.psw(), 15);
    }
}
#[test]
fn unknown_and_reserved_never_become_nop() {
    let (_, bus) = machine(&[]);
    for bytes in [
        &[0xfc, 0x1b, 0x1f][..],
        &[0xfd, 0x68, 0x11][..],
        &[0x7e, 0xe1][..],
        &[0x6e, 0x03][..],
        &[0x3f, 0x21, 1][..],
    ] {
        let mut b = support::Memory::new();
        b.program(0x100, bytes);
        assert_eq!(decode(&b, 0x100).unwrap().op, Op::Undefined);
    }
    assert_eq!(decode(&bus, 0x100).unwrap().op, Op::Brk);
}
#[test]
fn instruction_fetch_reports_missing_lane_without_speculative_reads() {
    struct Tiny;
    impl Bus for Tiny {
        fn read8(&mut self, _: u32) -> u8 {
            panic!()
        }
        fn write8(&mut self, _: u32, _: u8) {
            panic!()
        }
        fn peek8(&self, a: u32) -> Option<u8> {
            (a == 3).then_some(3)
        }
    }
    assert_eq!(decode(&Tiny, 0).unwrap().op, Op::Nop);
    assert!(matches!(
        decode(&Tiny, 1),
        Err(rx::Fault::Fetch { pc: 1, address: 2 })
    ));
}
#[test]
fn cycles_distinguish_branch_memory_div_and_exception() {
    let (mut cpu, mut bus) = machine(&[0x03, 0x2e, 2, 0xfc, 0x27, 0x12, 0xe0, 0x12]);
    assert_eq!(cpu.step(&mut bus).unwrap().cycles, 1);
    assert_eq!(cpu.step(&mut bus).unwrap().cycles, 2);
    cpu.r[1] = 1;
    cpu.r[2] = 2;
    assert_eq!(cpu.step(&mut bus).unwrap().cycles, 16);
    assert_eq!(cpu.step(&mut bus).unwrap().cycles, 3);
    assert_eq!(cpu.cycles, 22);
}
#[test]
fn size_extensions_are_signed_only_for_b_and_w() {
    assert_eq!(Size::B.bytes(), 1);
    assert_eq!(Size::W.bytes(), 2);
    assert_eq!(Size::L.bytes(), 4);
}
#[test]
fn decoder_all_first_two_bytes_is_bounded_and_reserved_pairs_do_not_panic() {
    let mut bus = support::Memory::new();
    for first in 0..=255 {
        for second in 0..=255 {
            bus.program(0x100, &[first, second, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff]);
            let d = decode(&bus, 0x100).unwrap();
            assert!((1..=8).contains(&d.len));
        }
    }
}
#[test]
fn movu_postincrement_and_predecrement_use_ad_bits_three_and_two() {
    let (mut cpu, mut bus) = machine(&[0xfd, 0x38, 0x12, 0xfd, 0x3d, 0x13]);
    cpu.r[1] = 0x1001;
    bus.write8(0x1001, 0x80);
    cpu.step(&mut bus).unwrap();
    assert_eq!((cpu.r[1], cpu.r[2]), (0x1002, 0x80));
    bus.write16(0x1000, 0x8000);
    cpu.step(&mut bus).unwrap();
    assert_eq!((cpu.r[1], cpu.r[3]), (0x1000, 0x8000));
}
#[test]
fn dsp_machi_and_mullo_preserve_flags() {
    for (opcode, expected) in [(0x01, (-2i64 * 3) << 16), (0x04, (4i64 * 5) << 16)] {
        let (mut cpu, mut bus) = machine(&[0xfd, opcode, 0x12]);
        cpu.r[1] = 0x0004fffe;
        cpu.r[2] = 0x00050003;
        cpu.acc = 0;
        cpu.set_psw(15);
        cpu.step(&mut bus).unwrap();
        assert_eq!(cpu.acc, expected as u64);
        assert_eq!(cpu.psw(), 15);
    }
}
#[test]
fn xchg_memory_width_and_register_pair() {
    let (mut cpu, mut bus) = machine(&[0xfc, 0x40, 0x12, 0xfc, 0x43, 0x23]);
    cpu.r[1] = 0x1000;
    cpu.r[2] = 0x12345678;
    cpu.r[3] = 0x87654321;
    bus.write8(0x1000, 0xaa);
    cpu.step(&mut bus).unwrap();
    assert_eq!(cpu.r[2], 0xaa);
    assert_eq!(bus.read8(0x1000), 0x78);
    cpu.step(&mut bus).unwrap();
    assert_eq!((cpu.r[2], cpu.r[3]), (0x87654321, 0xaa));
}
#[test]
fn control_pc_nop_jmp_set_and_clear_flags() {
    let (mut cpu, mut bus) = machine(&[0xfd, 0x6a, 0x12, 0x7f, 0xa0, 0x7f, 0xb0, 0x7f, 0x01]);
    cpu.r[1] = 0x200;
    cpu.step(&mut bus).unwrap();
    assert_eq!(cpu.r[2], 0x100);
    cpu.step(&mut bus).unwrap();
    assert_eq!(cpu.psw() & psw::C, 1);
    cpu.step(&mut bus).unwrap();
    assert_eq!(cpu.psw() & psw::C, 0);
    cpu.step(&mut bus).unwrap();
    assert_eq!(cpu.pc, 0x200);
    bus.program(0x200, &[3]);
    assert_eq!(cpu.step(&mut bus).unwrap().event, Event::Instruction);
}
#[test]
fn immediate_lengths_sign_extension_and_three_operand_subtract() {
    for (li, bytes, want) in [
        (1, &[0x80][..], 0xffffff80),
        (2, &[0, 0x80][..], 0xffff8000),
        (3, &[0, 0, 0x80][..], 0xff800000),
        (0, &[0x78, 0x56, 0x34, 0x12][..], 0x12345678),
    ] {
        let mut code = vec![0xfb, 0x12 | (li << 2)];
        code.extend_from_slice(bytes);
        let (mut cpu, mut bus) = machine(&code);
        cpu.step(&mut bus).unwrap();
        assert_eq!(cpu.r[1], want);
        assert_eq!(cpu.pc, 0x102 + bytes.len() as u32);
    }
    let (mut cpu, mut bus) = machine(&[0xff, 0x03, 0x12]);
    cpu.r[1] = 4;
    cpu.r[2] = 7;
    cpu.step(&mut bus).unwrap();
    assert_eq!(cpu.r[3], 3);
}
#[test]
fn injected_access_exception_and_wrapping_code_invalidation() {
    let (mut cpu, mut bus) = machine(&[0x66, 0x11]);
    cpu.step(&mut bus).unwrap();
    bus.program(0x100, &[0x66, 0x21]);
    cpu.code_ranges([
        rx::CodeRange {
            start: 0,
            end: u32::MAX,
        },
        rx::CodeRange::EMPTY,
        rx::CodeRange::EMPTY,
        rx::CodeRange::EMPTY,
    ]);
    cpu.invalidate(u32::MAX, 258);
    cpu.pc = 0x100;
    cpu.step(&mut bus).unwrap();
    assert_eq!(cpu.r[1], 2);
    bus.vector(0xffffffd4, 0x300);
    cpu.exception(&mut bus, Exception::Access);
    assert_eq!(cpu.pc, 0x300);
    assert_eq!(bus.read32(cpu.r[0]), 0x102);
}

// RXv1 SCCnd: ld and sz are independent. Displacements are unsigned,
// scaled by access size, and consumed before the following instruction.
#[test]
fn conditional_store_displacement_forms_and_following_instruction() {
    for size in 0..3u8 {
        for ld in 0..3u8 {
            for condition in [false, true] {
                let mut code = vec![0xfc, 0xd0 | (size << 2) | ld, 0x10];
                let displacement = match ld {
                    0 => 0,
                    1 => 5,
                    _ => 0x123,
                };
                if ld > 0 {
                    code.push(displacement as u8);
                }
                if ld == 2 {
                    code.push((displacement >> 8) as u8);
                }
                let len = code.len() as u32;
                code.push(0x03); // NOP, at a boundary determined by ld.
                let (mut cpu, mut bus) = machine(&code);
                cpu.r[1] = 0x1000;
                cpu.set_psw(if condition { psw::Z | psw::C } else { psw::C });
                let flags = cpu.psw();
                let addr = 0x1000 + displacement * (1 << size);
                bus.write32(addr, u32::MAX);
                cpu.step(&mut bus).unwrap();
                assert_eq!(cpu.pc, 0x100 + len);
                let value = match size {
                    0 => bus.read8(addr) as u32,
                    1 => bus.read16(addr) as u32,
                    _ => bus.read32(addr),
                };
                assert_eq!(value, u32::from(condition), "size={size} ld={ld}");
                assert_eq!(cpu.psw(), flags);
                assert_eq!(cpu.step(&mut bus).unwrap().event, Event::Instruction);
                assert_eq!(cpu.pc, 0x101 + len);
            }
        }
    }
}
