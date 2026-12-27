//! Synthetic public SFTS accumulator layouts, SPRU374G pp. 5-432..436.
mod support;
use c55x::exec::{FaultKind, Reg};
use support::machine;

#[test]
fn compact_signed_left_shifts_saturate_and_keep_carry_and_other_accumulators() {
    for (m40, input, expected, saturate) in [
        (false, 0x60000000, 0x7fffffff, true),
        (false, 0xff_a0000000, 0xff_80000000, true),
        (true, 0x60_00000000, 0x7f_ffffffff, true),
        (false, 0x60000000, 0xc0000000, false),
    ] {
        for (n, reg) in [Reg::Ac0, Reg::Ac1, Reg::Ac2, Reg::Ac3]
            .into_iter()
            .enumerate()
        {
            machine(&[0x44, 0x50 | n as u8], |c, m, b, t| {
                c.registers.write(
                    Reg::St1,
                    (1 << 8) | (u64::from(m40) << 10) | (u64::from(saturate) << 9),
                );
                for (j, other) in [Reg::Ac0, Reg::Ac1, Reg::Ac2, Reg::Ac3]
                    .into_iter()
                    .enumerate()
                {
                    c.registers
                        .write(other, if j == n { input } else { 0x1234 });
                }
                c.registers.write(Reg::St0, (1 << 11) | (1 << 13));
                c.step(m, b, t).unwrap();
                assert_eq!(c.registers.read(reg), expected);
                assert_eq!(
                    c.registers.read(Reg::St0),
                    (1 << 11) | (1 << 13) | (1 << [10, 9, 15, 14][n])
                );
                for other in [Reg::Ac0, Reg::Ac1, Reg::Ac2, Reg::Ac3] {
                    if other != reg {
                        assert_eq!(c.registers.read(other), 0x1234);
                    }
                }
                assert_eq!(c.pc, 0x202);
            });
        }
    }
}

#[test]
fn compact_right_shift_uses_sxmd_and_m40_and_preserves_all_status_flags() {
    for (m40, sxmd, input, expected) in [
        (false, true, 0x34_80000003, 0xff_c0000001),
        (false, false, 0x34_80000003, 0x40000001),
        (true, true, 0x80_00000003, 0xc0_00000001),
        (true, false, 0x80_00000003, 0x40_00000001),
    ] {
        machine(&[0x44, 0x43], |c, m, b, t| {
            let status = (u64::from(sxmd) << 8) | (u64::from(m40) << 10) | (1 << 9);
            c.registers.write(Reg::St1, status);
            c.registers.write(Reg::St0, 0x6e00);
            c.registers.write(Reg::Ac3, input);
            c.step(m, b, t).unwrap();
            assert_eq!(c.registers.read(Reg::Ac3), expected);
            assert_eq!(c.registers.read(Reg::St0), 0x6e00);
            assert_eq!(c.registers.read(Reg::St1), status);
        });
    }
}

#[test]
fn compact_signed_shift_keeps_unimplemented_compatibility_mode_explicit() {
    machine(&[0x44, 0x52], |c, m, b, t| {
        c.registers.write(Reg::St1, 1 << 5);
        assert_eq!(
            c.step(m, b, t).unwrap_err().kind,
            FaultKind::UnsupportedMode
        );
    });
}
