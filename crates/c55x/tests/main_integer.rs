//! Synthetic operands for the public SPRU374G 5-275 and 5-328 layouts.
mod support;
use c55x::exec::Reg;
use support::machine;

#[test]
fn high_word_move_extends_source_clears_low_word_and_preserves_carry() {
    for (sxmd, expected) in [(true, 0xff_81230000), (false, 0x81230000)] {
        // MOV T3,HI(AC2); M40=1 avoids 32-bit overflow for unsigned input.
        machine(&[0x52, 0x72], |c, m, b, t| {
            c.registers
                .write(Reg::St1, (1 << 10) | (u64::from(sxmd) << 8));
            c.registers.write(Reg::St0, 1 << 11);
            c.registers.write(Reg::Ac2, 0x12345678);
            c.registers.write(Reg::T3, 0x8123);
            c.step(m, b, t).unwrap();
            assert_eq!(c.registers.read(Reg::Ac2), expected);
            assert_eq!(c.registers.read(Reg::St0), 1 << 11);
        });
    }
    machine(&[0x52, 0x72], |c, m, b, t| {
        c.registers.write(Reg::St1, 1 << 9); // M40=0, SXMD=0, SATD=1.
        c.registers.write(Reg::T3, 0x8000);
        c.step(m, b, t).unwrap();
        assert_eq!(c.registers.read(Reg::Ac2), 0x7fffffff);
        assert_ne!(c.registers.read(Reg::St0) & (1 << 15), 0);
    });
}

#[test]
fn immediate_multiply_uses_signed_constant_and_accumulator_bit_32() {
    // MPYK #-7,AC2,AC3 (short immediate layout).
    machine(&[0x1e, 0xf9, 0xb0], |c, m, b, t| {
        c.registers.write(Reg::Ac2, 0x00031234);
        c.step(m, b, t).unwrap();
        assert_eq!(c.registers.signed_ac(3), Some(-21));
    });
    // MPYK #-11,AC2,AC3. The low source word is ignored.
    machine(&[0x79, 0xff, 0xf5, 0xb0], |c, m, b, t| {
        c.registers.write(Reg::Ac2, 0xff_ffff1234);
        c.step(m, b, t).unwrap();
        assert_eq!(c.registers.signed_ac(3), Some(11));
    });
    // A 17-bit multiplier input distinguishes bit 32 from bit 31.
    machine(&[0x79, 0, 3, 0xb0], |c, m, b, t| {
        c.registers.write(Reg::Ac2, 0x1_00001234);
        c.registers.write(Reg::St1, 1 << 10);
        c.step(m, b, t).unwrap();
        assert_eq!(c.registers.signed_ac(3), Some(-196608));
    });
}

#[test]
fn immediate_multiply_fractional_saturation_and_rounding() {
    // MPYK #-32768,AC2,AC3; SMUL special case for fractional -1 * -1.
    machine(&[0x79, 0x80, 0, 0xb0], |c, m, b, t| {
        c.registers.write(Reg::Ac2, 0xff_80000000);
        c.registers.write(Reg::St1, (1 << 6) | (1 << 9));
        c.registers.write(Reg::St3, 1 << 1);
        c.step(m, b, t).unwrap();
        assert_eq!(c.registers.read(Reg::Ac3), 0x7fffffff);
    });
    for (rdm, expected) in [(false, 0x10000), (true, 0)] {
        // MPYKR #2,AC2,AC3, exact halfway rounding case.
        machine(&[0x79, 0, 2, 0xb1], |c, m, b, t| {
            c.registers.write(Reg::Ac2, 0x40000000);
            c.registers.write(Reg::St1, 0);
            c.registers.write(Reg::St2, u64::from(rdm) << 10);
            c.step(m, b, t).unwrap();
            assert_eq!(c.registers.read(Reg::Ac3), expected);
        });
    }
}

#[test]
fn immediate_mac_companion_reads_the_incoming_accumulator() {
    // MOV XAR4,AC0 || MACK T3,#7,AC0,AC2. Both read the incoming state.
    machine(&[0x90, 0xc0, 0x1f, 7, 0x2e], |c, m, b, t| {
        c.registers.write(Reg::Xar4, 0x1234);
        c.registers.write(Reg::Ac0, 100);
        c.registers.write(Reg::T3, 0xfffe);
        c.step(m, b, t).unwrap();
        assert_eq!(c.registers.read(Reg::Ac0), 0x1234);
        assert_eq!(c.registers.signed_ac(2), Some(86));
    });
}
