mod support;
use rx::{Bus, Event, Exception, psw};
use support::machine;
fn operation(code: &[u8], a: u32, b: u32, fpsw: u32) -> (rx::Cpu<64>, support::Memory, Event) {
    let (mut cpu, mut bus) = machine(code);
    cpu.r[1] = a;
    cpu.r[2] = b;
    cpu.fpsw = fpsw;
    cpu.set_psw(psw::C | psw::O);
    bus.vector(0xffffffe4, 0x300);
    let event = cpu.step(&mut bus).unwrap().event;
    (cpu, bus, event)
}
#[test]
fn normal_arithmetic_each_family() {
    for (opcode, a, b, want) in [
        (0x8b, 1.5f32, 2.0f32, 3.5f32),
        (0x83, 1.5, 2.0, 0.5),
        (0x8f, 1.5, 2.0, 3.0),
        (0x93, 2.0, 3.0, 1.5),
    ] {
        let (cpu, _, event) = operation(&[0xfc, opcode, 0x12], a.to_bits(), b.to_bits(), 0x100);
        assert_eq!(event, Event::Instruction);
        assert_eq!(cpu.r[2], want.to_bits());
        assert_eq!(cpu.psw(), psw::C | psw::O);
    }
}
#[test]
fn rounding_all_modes_positive_negative_and_ties_even() {
    for (sign, base) in [(0, 1.0f32.to_bits()), (0x80000000, (-1.0f32).to_bits())] {
        for rm in 0..4 {
            let (cpu, _, _) = operation(
                &[0xfc, 0x8b, 0x12],
                (2.0f32).powi(-24).to_bits() | sign,
                base,
                0x100 | rm,
            );
            let up = if sign == 0 { rm == 2 } else { rm == 3 };
            assert_eq!(cpu.r[2], base + u32::from(up));
            assert_eq!(cpu.fpsw & 0xfc, 0x40);
            assert_ne!(cpu.fpsw & 0x40000000, 0);
            assert_eq!(cpu.fpsw >> 31, 0); // FS excludes FX.
        }
    }
    let (cpu, _, _) = operation(
        &[0xfc, 0x8b, 0x12],
        (2.0f32).powi(-24).to_bits(),
        0x3f800001,
        0x100,
    );
    assert_eq!(cpu.r[2], 0x3f800002);
}
#[test]
fn conversion_itof_ftoi_round_and_saturation() {
    for (opcode, a, rm, want, cause) in [
        (0x47, 16777217, 0, 0x4b800000, 0x40),
        (0x47, 16777217, 2, 0x4b800001, 0x40),
        (0x97, (-1.75f32).to_bits(), 2, (-1i32) as u32, 0x40),
        (0x9b, 2.5f32.to_bits(), 0, 2, 0x40),
        (0x9b, 3.5f32.to_bits(), 0, 4, 0x40),
        (0x9b, (-1.5f32).to_bits(), 3, (-2i32) as u32, 0x40),
        (0x97, f32::INFINITY.to_bits(), 0, 0x7fffffff, 4),
        (0x97, f32::NEG_INFINITY.to_bits(), 0, 0x80000000, 4),
    ] {
        let (cpu, _, event) = operation(&[0xfc, opcode, 0x12], a, 0, 0x100 | rm);
        assert_eq!(event, Event::Instruction);
        assert_eq!(cpu.r[2], want);
        assert_eq!(cpu.fpsw & 0xfc, cause);
    }
}
#[test]
fn nan_priority_signaling_invalid_and_compare_flags() {
    for (a, b, want) in [
        (0x7f800001, 0x7fc00002, 0x7fc00001),
        (0x7fc00001, 0x7f800002, 0x7fc00002),
        (0x7fc00001, 0x7fc00002, 0x7fc00002),
    ] {
        let (cpu, _, _) = operation(&[0xfc, 0x8b, 0x12], a, b, 0x100);
        assert_eq!(cpu.r[2], want);
        assert_eq!(
            cpu.fpsw & 4,
            if a == 0x7fc00001 && b == 0x7fc00002 {
                0
            } else {
                4
            }
        );
    }
    for (a, b, want) in [
        (1f32.to_bits(), 2f32.to_bits(), 0),
        (2f32.to_bits(), 1f32.to_bits(), psw::S),
        (0, 0x80000000, psw::Z),
        (0x7fc00000, 0, psw::O),
    ] {
        let (cpu, _, _) = operation(&[0xfc, 0x87, 0x12], a, b, 0x100);
        assert_eq!(cpu.psw(), psw::C | want);
        assert_eq!(cpu.r[2], b);
    }
}
#[test]
fn floating_exception_cancels_dest_flags_and_saves_instruction_pc() {
    let original = 3f32.to_bits();
    let (cpu, mut bus, event) = operation(&[0xfc, 0x93, 0x12], 0, original, 0x1100);
    assert_eq!(event, Event::Exception(Exception::FloatingPoint));
    assert_eq!(cpu.r[2], original);
    assert_eq!(cpu.fpsw & 0xfc, 0x10);
    assert_eq!(cpu.fpsw & 0x7c000000, 0);
    assert_eq!(bus.read32(cpu.r[0]), 0x100);
    assert_eq!(bus.read32(cpu.r[0] + 4) & 15, psw::C | psw::O);
    assert_eq!(cpu.pc, 0x300);
}
#[test]
fn underflow_denormal_dn_and_unmaskable_processing() {
    let (cpu, _, event) = operation(&[0xfc, 0x8b, 0x12], 1, 1f32.to_bits(), 0);
    assert_eq!(event, Event::Exception(Exception::FloatingPoint));
    assert_eq!(cpu.fpsw & 0xfc, 0x80);
    assert_eq!(cpu.r[2], 1f32.to_bits());
    let (cpu, _, event) = operation(&[0xfc, 0x8b, 0x12], 0x80000001, 0, 0x100);
    assert_eq!(event, Event::Instruction);
    assert_eq!(cpu.r[2], 0);
    for dn in [0, 0x100] {
        let (cpu, _, event) = operation(
            &[0xfc, 0x8f, 0x12],
            0.5f32.to_bits(),
            f32::MIN_POSITIVE.to_bits(),
            dn,
        );
        assert_eq!(cpu.fpsw & 0xfc, if dn == 0 { 0xa0 } else { 0x20 });
        assert_eq!(
            event,
            if dn == 0 {
                Event::Exception(Exception::FloatingPoint)
            } else {
                Event::Instruction
            }
        );
        assert_eq!(
            cpu.r[2],
            if dn == 0 {
                f32::MIN_POSITIVE.to_bits()
            } else {
                0
            }
        );
    }
}
#[test]
fn overflow_rounding_and_sticky_cause_clearing() {
    for rm in 0..4 {
        let (cpu, _, _) = operation(
            &[0xfc, 0x8f, 0x12],
            2f32.to_bits(),
            f32::MAX.to_bits(),
            0x100 | rm,
        );
        assert_eq!(
            cpu.r[2],
            if rm == 0 || rm == 2 {
                0x7f800000
            } else {
                0x7f7fffff
            }
        );
        assert_eq!(cpu.fpsw & 0xfc, 0x48);
        assert_ne!(cpu.fpsw >> 31, 0);
    }
    let (mut cpu, mut bus, _) = operation(
        &[0xfc, 0x8b, 0x12],
        1f32.to_bits(),
        2f32.to_bits(),
        0x14000140,
    );
    assert_eq!(cpu.fpsw & 0xfc, 0);
    assert_eq!(cpu.fpsw & 0x14000000, 0x14000000);
    // MVTC FPSW cause bits are write-zero-to-clear; summary is derived.
    bus.program(cpu.pc, &[0xfd, 0x68, 0x13]);
    cpu.r[1] = 0xfc | 0x100;
    cpu.step(&mut bus).unwrap();
    assert_eq!(cpu.fpsw, 0x100);
}
#[test]
fn all_exception_enables_and_unchanged_sticky_flags_when_enabled() {
    for (opcode, src, dest, enable, cause) in [
        (0x8f, 0f32.to_bits(), f32::INFINITY.to_bits(), 0x400, 4),
        (0x8f, 2f32.to_bits(), f32::MAX.to_bits(), 0x800, 8),
        (0x93, 0, 1f32.to_bits(), 0x1000, 16),
        (
            0x8f,
            0.5f32.to_bits(),
            f32::MIN_POSITIVE.to_bits(),
            0x2000,
            32,
        ),
        (0x8b, (2f32).powi(-24).to_bits(), 1f32.to_bits(), 0x4000, 64),
    ] {
        let (cpu, _, event) = operation(&[0xfc, opcode, 0x12], src, dest, 0x100 | enable);
        assert_eq!(event, Event::Exception(Exception::FloatingPoint));
        assert_eq!(cpu.fpsw & 0xfc, cause);
        assert_eq!(cpu.r[2], dest);
    }
}
#[test]
fn random_finite_round_to_nearest_matches_host_ieee_binary32() {
    // Differential arithmetic check, not an imported instruction engine.
    let mut random = 0xc0ffee_u64;
    let (mut cpu, mut bus) = machine(&[
        0xfc, 0x8b, 0x12, 0xfc, 0x83, 0x12, 0xfc, 0x8f, 0x12, 0xfc, 0x93, 0x12,
    ]);
    for _ in 0..20000 {
        random ^= random << 13;
        random ^= random >> 7;
        random ^= random << 17;
        let a = random as u32;
        random ^= random << 13;
        random ^= random >> 7;
        random ^= random << 17;
        let b = random as u32;
        let af = f32::from_bits(a);
        let bf = f32::from_bits(b);
        if !af.is_normal() || !bf.is_normal() {
            continue;
        }
        for (i, expected) in [bf + af, bf - af, bf * af, bf / af].into_iter().enumerate() {
            if !expected.is_normal() {
                continue;
            }
            cpu.pc = 0x100 + i as u32 * 3;
            cpu.r[1] = a;
            cpu.r[2] = b;
            cpu.fpsw = 0x100;
            assert_eq!(cpu.step(&mut bus).unwrap().event, Event::Instruction);
            assert_eq!(
                cpu.r[2],
                expected.to_bits(),
                "operation {i}, a={a:08x} b={b:08x}"
            );
        }
    }
}
