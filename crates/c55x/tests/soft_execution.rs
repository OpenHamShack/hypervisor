//! Synthetic functional tests of packed operations and newly reached helpers.
#[path = "support/packets.rs"]
mod packets;
mod support;
use c55x::exec::{FaultKind, Reg};
use packets::{memory_mar, memory_pair};
use support::machine;

#[test]
fn parallel_load_and_store_read_incoming_registers_and_update_both_pointers() {
    let program = memory_pair(&[0xa4, 1], 0o01, &[0xc4, 1], 0o12);
    machine(&program, |c, m, b, t| {
        c.registers.write(Reg::Xar0, 0x1000);
        c.registers.write(Reg::Xar1, 0x1100);
        c.registers.write(Reg::T0, 0x789a);
        m.load(0x2000, &[0x12, 0x34]).unwrap();
        c.step(m, b, t).unwrap();
        assert_eq!(c.registers.read(Reg::T0), 0x1234);
        assert_eq!(m.word(0x1100).unwrap(), 0x789a);
        assert_eq!(c.registers.read(Reg::Xar0), 0x1001);
        assert_eq!(c.registers.read(Reg::Xar1), 0x10ff);
        assert_eq!(c.pc, 0x204);
    });
}

#[test]
fn dual_amar_subtracts_t1_and_decrements_an_independent_pointer() {
    let program = memory_pair(&[0xb4, 1], 0o26, &[0xb4, 1], 0o42);
    machine(&program, |c, m, b, t| {
        c.registers.write(Reg::Xar2, 0x1200);
        c.registers.write(Reg::Xar4, 0x1400);
        c.registers.write(Reg::T1, 9);
        c.step(m, b, t).unwrap();
        assert_eq!(c.registers.read(Reg::Xar2), 0x11f7);
        assert_eq!(c.registers.read(Reg::Xar4), 0x13ff);
    });
}

#[test]
fn memory_logic_and_immediate_mar_use_separate_operands() {
    let program = memory_mar(&[0xd9, 0x81, 0x54], 0xb, 4, 0x87);
    machine(&program, |c, m, b, t| {
        c.registers.write(Reg::Xar4, 0x1000);
        c.registers.write(Reg::Xar3, 0x5000);
        c.registers.write(Reg::T0, 0xf00f);
        m.load(0x2000, &[0xab, 0xcd]).unwrap();
        c.step(m, b, t).unwrap();
        assert_eq!(c.registers.read(Reg::T1), 0xa00d);
        assert_eq!(c.registers.read(Reg::Xar3), 0x5087);
    });
}

#[test]
fn extended_mar_propagates_carry_through_twenty_three_bits() {
    let program = memory_mar(&[0xa5, 0xc3], 0xf, 8, 0xa1);
    machine(&program, |c, m, b, t| {
        c.registers.write(Reg::Xar6, 0x1000);
        c.registers.write(Reg::Xar2, 0x30002);
        c.registers.write(Reg::Xar7, 0x7effff);
        m.load(0x2000, &[0x12, 0x34]).unwrap();
        c.step(m, b, t).unwrap();
        assert_eq!(c.registers.read(Reg::Xar7), 0x20001);
        assert_eq!(c.registers.read(Reg::Xar6), 0x1001);
        assert_eq!(c.registers.read(Reg::T1), 0x1234);
    });
}

#[test]
fn parallel_write_conflicts_leave_registers_and_memory_unchanged() {
    let program = memory_pair(&[0xa4, 1], 0o01, &[0xa4, 1], 0o11);
    machine(&program, |c, m, b, t| {
        c.registers.write(Reg::Xar0, 0x1000);
        c.registers.write(Reg::Xar1, 0x1100);
        assert_eq!(
            c.step(m, b, t).unwrap_err().kind,
            FaultKind::ParallelConflict
        );
        assert_eq!(c.registers.read(Reg::Xar0), 0x1000);
        assert_eq!(c.registers.read(Reg::Xar1), 0x1100);
        assert_eq!(c.pc, 0x200);
    });
}

#[test]
fn simulator_marker_stops_explicitly_without_a_host_service() {
    machine(&[0x16, 0xa3, 0x5c], |c, m, b, t| {
        assert_eq!(
            c.step(m, b, t).unwrap_err().kind,
            FaultKind::SimulationTrigger
        );
        assert_eq!(c.pc, 0x200);
    });
}

#[test]
fn both_stack_halves_and_reta_round_trip_without_losing_high_bits() {
    machine(
        &[0x50, 0xe5, 0x50, 0xd4, 0xeb, 0x21, 4, 0xed, 0x21, 6],
        |c, m, b, t| {
            c.registers.write(Reg::Xsp, 0x2000);
            c.registers.write(Reg::Xssp, 0x3000);
            c.registers.write(Reg::Xar6, 0x652143);
            c.step(m, b, t).unwrap();
            c.step(m, b, t).unwrap();
            assert_eq!(c.registers.read(Reg::Xar5), 0x652143);
            assert_eq!(c.registers.read(Reg::Xsp), 0x2000);
            assert_eq!(c.registers.read(Reg::Xssp), 0x3000);
            c.registers.write(Reg::Xar1, 0x1000);
            c.registers.write(Reg::Reta, 0x345678);
            c.step(m, b, t).unwrap();
            c.registers.write(Reg::Reta, 0);
            c.step(m, b, t).unwrap();
            assert_eq!(c.registers.read(Reg::Reta), 0x345678);
        },
    );
}

#[test]
fn double_word_add_sign_extends_and_memory_stack_operations_restore_word() {
    machine(&[0xed, 0x21, 0, 0xb5, 0x41, 0xbb, 0x61], |c, m, b, t| {
        c.registers.write(Reg::Xar1, 0x1000);
        c.registers.write(Reg::Xar2, 0x1100);
        c.registers.write(Reg::Xar3, 0x1200);
        c.registers.write(Reg::Xsp, 0x2000);
        c.registers.write(Reg::Ac0, 7);
        m.load(0x2000, &[0xff, 0xff, 0xff, 0xfe]).unwrap();
        m.load(0x2200, &[0x98, 0x76]).unwrap();
        for _ in 0..3 {
            c.step(m, b, t).unwrap();
        }
        assert_eq!(c.registers.read(Reg::Ac0), 5);
        assert_eq!(m.word(0x1200).unwrap(), 0x9876);
        assert_eq!(c.registers.read(Reg::Xsp), 0x2000);
    });
}

#[test]
fn memory_equality_and_register_bit_tests_preserve_unrelated_status_bits() {
    machine(
        &[0xf0, 0x21, 0x98, 0x76, 0xec, 78, 0x09, 0xec, 106, 0x08],
        |c, m, b, t| {
            c.registers.write(Reg::Xar1, 0x1000);
            c.registers.write(Reg::Ac0, 1 << 39);
            c.registers.write(Reg::St0, 1 << 11);
            m.load(0x2000, &[0x98, 0x76]).unwrap();
            c.step(m, b, t).unwrap();
            assert_ne!(c.registers.read(Reg::St0) & (1 << 13), 0);
            c.step(m, b, t).unwrap();
            assert_ne!(c.registers.read(Reg::St0) & (1 << 12), 0);
            c.step(m, b, t).unwrap();
            assert_eq!(c.registers.read(Reg::St0) & (1 << 13), 0);
            assert_ne!(c.registers.read(Reg::St0) & (1 << 11), 0);
        },
    );
}
