mod support;
use rx::{Bus, Event, Interrupt, psw};
use support::machine;

#[test]
fn sstr_long_big_endian_resumes_after_interrupt_and_rte() {
    let (mut cpu, mut bus) = machine(&[0x7f, 0x8a]);
    bus.program(0x200, &[0x7f, 0x95]);
    cpu.r[1] = 0x1000;
    cpu.r[2] = 0x12345678;
    cpu.r[3] = 3;
    cpu.intb = 0x2000;
    bus.vector(0x2000 + 28 * 4, 0x200);
    cpu.set_psw(psw::I | psw::C);
    assert_eq!(cpu.step(&mut bus).unwrap().event, Event::StringIteration);
    assert_eq!(cpu.pc, 0x100);
    assert_eq!(&bus.bytes[0x1000..0x1004], &[0x12, 0x34, 0x56, 0x78]);
    assert_eq!(cpu.r[3], 2);
    let irq = Interrupt {
        vector: 28,
        level: 1,
        fast: false,
    };
    cpu.interrupt(Some(irq));
    assert_eq!(cpu.step(&mut bus).unwrap().event, Event::Interrupt(irq));
    assert_eq!(bus.read32(cpu.r[0]), 0x100);
    cpu.step(&mut bus).unwrap();
    assert_eq!(cpu.pc, 0x100);
    cpu.step(&mut bus).unwrap();
    cpu.step(&mut bus).unwrap();
    assert_eq!((cpu.pc, cpu.r[1], cpu.r[3]), (0x102, 0x100c, 0));
    assert_eq!(cpu.retired, 2);
    assert_eq!(
        &bus.bytes[0x1000..0x100c],
        &[0x12, 0x34, 0x56, 0x78].repeat(3)
    );
    assert_eq!(cpu.psw(), psw::I | psw::C);
}
#[test]
fn smov_forward_backward_until_zero_and_zero_length() {
    for opcode in [0x8f, 0x8b, 0x87] {
        let (mut cpu, mut bus) = machine(&[0x7f, opcode]);
        bus.bytes[0x1000..0x1004].copy_from_slice(&[1, 2, 0, 4]);
        let reverse = opcode == 0x8b;
        cpu.r[1] = if reverse { 0x2003 } else { 0x2000 };
        cpu.r[2] = if reverse { 0x1003 } else { 0x1000 };
        cpu.r[3] = 4;
        for _ in 0..4 {
            if cpu.pc == 0x100 {
                cpu.step(&mut bus).unwrap();
            }
        }
        assert_eq!(cpu.pc, 0x102);
        assert_eq!(cpu.r[3], if opcode == 0x87 { 1 } else { 0 });
        assert_eq!(
            &bus.bytes[0x2000..0x2004],
            if opcode == 0x87 {
                &[1, 2, 0, 0]
            } else {
                &[1, 2, 0, 4]
            }
        );
        cpu.pc = 0x100;
        cpu.r[3] = 0;
        cpu.set_psw(15);
        let reads = bus.reads;
        let writes = bus.writes;
        cpu.step(&mut bus).unwrap();
        assert_eq!((bus.reads, bus.writes, cpu.psw()), (reads, writes, 15));
    }
}
#[test]
fn scmpu_stops_on_difference_or_nul_changes_cz_only() {
    for right in [[1, 2, 0, 4], [1, 3, 0, 4]] {
        let (mut cpu, mut bus) = machine(&[0x7f, 0x83]);
        bus.bytes[0x1000..0x1004].copy_from_slice(&[1, 2, 0, 4]);
        bus.bytes[0x2000..0x2004].copy_from_slice(&right);
        cpu.r[1] = 0x1000;
        cpu.r[2] = 0x2000;
        cpu.r[3] = 4;
        cpu.set_psw(psw::S | psw::O);
        for _ in 0..4 {
            if cpu.pc == 0x100 {
                cpu.step(&mut bus).unwrap();
            }
        }
        assert_eq!(cpu.r[3], if right[1] == 2 { 1 } else { 2 });
        assert_eq!(
            cpu.psw(),
            psw::S | psw::O | if right[1] == 2 { psw::C | psw::Z } else { 0 }
        );
    }
}
#[test]
fn suntil_and_swhile_compare_zero_extended_memory_against_full_r2() {
    for (opcode, needle, want_count, want_cz) in [
        (0x81, 7, 1, psw::C | psw::Z),
        (0x85, 5, 1, psw::C),
        (0x80, 0x100, 0, 0),
    ] {
        let (mut cpu, mut bus) = machine(&[0x7f, opcode]);
        for (i, v) in [5, 7, 9].into_iter().enumerate() {
            bus.write16(0x1000 + i as u32 * 2, v);
        }
        cpu.r[1] = 0x1000;
        cpu.r[2] = needle;
        cpu.r[3] = 3;
        cpu.set_psw(psw::S | psw::O);
        while cpu.pc == 0x100 {
            cpu.step(&mut bus).unwrap();
        }
        assert_eq!(cpu.r[3], want_count);
        assert_eq!(cpu.psw(), psw::S | psw::O | want_cz);
    }
}
#[test]
fn rmpa_signed_80_bit_carry_overflow_satr_and_interrupt_resume() {
    let (mut cpu, mut bus) = machine(&[0x7f, 0x8e, 0x7f, 0x93]);
    cpu.r[1] = 0x1000;
    cpu.r[2] = 0x2000;
    cpu.r[3] = 2;
    cpu.r[4] = u32::MAX;
    cpu.r[5] = 0x7fffffff;
    for i in 0..2 {
        bus.write32(0x1000 + i * 4, 1);
        bus.write32(0x2000 + i * 4, 1);
    }
    cpu.step(&mut bus).unwrap();
    assert_eq!((cpu.r[4], cpu.r[5], cpu.r[6]), (0, 0x80000000, 0));
    assert_eq!(cpu.psw() & psw::O, psw::O);
    cpu.step(&mut bus).unwrap();
    assert_eq!(cpu.r[4], 1);
    cpu.step(&mut bus).unwrap();
    assert_eq!((cpu.r[4], cpu.r[5], cpu.r[6]), (u32::MAX, 0x7fffffff, 0));
    let (mut cpu, mut bus) = machine(&[0x7f, 0x8c]);
    cpu.r[1] = 0x1000;
    cpu.r[2] = 0x2000;
    cpu.r[3] = 1;
    bus.write8(0x1000, 0xff);
    bus.write8(0x2000, 2);
    cpu.step(&mut bus).unwrap();
    assert_eq!(
        (cpu.r[4], cpu.r[5], cpu.r[6]),
        (0xfffffffe, u32::MAX, u32::MAX)
    );
    assert_ne!(cpu.psw() & psw::S, 0);
}
