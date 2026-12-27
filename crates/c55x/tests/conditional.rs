//! Synthetic public encodings, SPRU374G pp. 5-507..5-513.
mod support;
use c55x::exec::{FaultKind, Reg};
use support::machine;

#[test]
fn annul_distinguishes_full_execution_and_address_generation() {
    for (opcode, partial) in [(0x64, false), (0xe4, true)] {
        // XCC[PART] TC1; MOV *AR1+,T0. XCCPART preserves AD updates and
        // pre-execute RAM reads, but never writes the loaded value to T0.
        machine(&[0x96, opcode, 0xa4, 0x23], |c, m, b, t| {
            c.registers.write(Reg::St0, 0);
            c.registers.write(Reg::Xar1, 0x1000);
            m.load(0x2000, &[0, 73]).unwrap();
            c.registers.write(Reg::T0, 19);
            c.step(m, b, t).unwrap();
            c.step(m, b, t).unwrap();
            assert_eq!(c.pc, 0x204);
            assert_eq!(
                c.registers.read(Reg::Xar1),
                if partial { 0x1001 } else { 0x1000 }
            );
            assert_eq!(c.registers.read(Reg::T0), 19);
            assert_eq!(b.unknown_accesses().count(), 0);
        });
    }
}

#[test]
fn trailing_condition_is_evaluated_before_the_affected_instruction() {
    // MOV *AR1+,T0 || XCCPART T0 == 0.
    for input in [0, 1] {
        machine(&[0xa4, 0x23, 0x9e, 0x84], |c, m, b, t| {
            c.registers.write(Reg::T0, input);
            c.registers.write(Reg::Xar1, 0x1000);
            m.load(0x2000, &[0, 7]).unwrap();
            c.step(m, b, t).unwrap();
            assert_eq!(c.pc, 0x204);
            assert_eq!(
                c.registers.read(Reg::T0),
                if input == 0 { 7 } else { input }
            );
            assert_eq!(c.registers.read(Reg::Xar1), 0x1001);
        });
    }
}

#[test]
fn conditional_groups_include_e_bit_companions() {
    for enabled in [false, true] {
        // XCCPART TC1; MOV AC0,AC1 || MOV AC1,AC2.
        machine(&[0x96, 0xe4, 0x22, 0x01, 0x23, 0x12], |c, m, b, t| {
            c.registers
                .write(Reg::St0, if enabled { 1 << 13 } else { 0 });
            c.registers.write(Reg::Ac0, 3);
            c.registers.write(Reg::Ac1, 5);
            c.registers.write(Reg::Ac2, 7);
            c.step(m, b, t).unwrap();
            c.step(m, b, t).unwrap();
            assert_eq!(c.registers.read(Reg::Ac1), if enabled { 3 } else { 5 });
            assert_eq!(c.registers.read(Reg::Ac2), if enabled { 5 } else { 7 });
        });
    }
    // XCCPART TC1 || MOV T0,T1; MOV #2,T2.
    machine(&[0x96, 0xe4, 0x23, 0x45, 0x3c, 0x26], |c, m, b, t| {
        c.registers.write(Reg::St0, 0);
        c.registers.write(Reg::T0, 9);
        c.step(m, b, t).unwrap();
        assert_eq!(c.pc, 0x204);
        assert_eq!(c.registers.read(Reg::T1), 0);
        c.step(m, b, t).unwrap();
        assert_eq!(c.registers.read(Reg::T2), 2);
    });
}

#[test]
fn unresolved_conditional_placement_cannot_partially_commit_a_predecessor() {
    // Public 9F placement remains unresolved, independently of the private
    // image. Do not guess which adjacent instruction it conditions.
    machine(&[0x3c, 0x14, 0x9f, 0xe4, 0x3c, 0x25], |c, m, b, t| {
        c.registers.write(Reg::St0, 0);
        assert_eq!(
            c.step(m, b, t).unwrap_err().kind,
            FaultKind::UnsupportedInstruction
        );
        assert_eq!(c.pc, 0x200);
        assert_eq!(c.registers.read(Reg::T0), 0);
        assert_eq!(c.registers.read(Reg::T1), 0);
    });
}

#[test]
fn conditional_control_flow_is_rejected_on_both_outcomes() {
    for flag in [0, 1 << 13] {
        machine(&[0x96, 0xe4, 0x4a, 0], |c, m, b, t| {
            c.registers.write(Reg::St0, flag);
            c.step(m, b, t).unwrap();
            assert_eq!(
                c.step(m, b, t).unwrap_err().kind,
                FaultKind::UnsupportedMode
            );
            assert_eq!(c.pc, 0x202);
        });
    }
    // RPTB +0; XCCPART TC1 cannot be the loop's last instruction.
    machine(&[0x0e, 0, 0, 0x96, 0xe4], |c, m, b, t| {
        c.step(m, b, t).unwrap();
        assert_eq!(c.step(m, b, t).unwrap_err().kind, FaultKind::InvalidRepeat);
    });
}

#[test]
fn overflow_tests_clear_the_tested_latch_and_opaque_trailers_hide_the_packet() {
    machine(&[0x96, 0xe0, 0x3c, 0x14], |c, m, b, t| {
        c.registers.write(Reg::St0, 1 << 10);
        c.step(m, b, t).unwrap();
        assert_eq!(c.registers.read(Reg::St0) & (1 << 10), 0);
        c.step(m, b, t).unwrap();
        assert_eq!(c.registers.read(Reg::T0), 1);
    });
    machine(&[], |c, m, b, t| {
        m.load(0x2fffe, &[0x22, 0x45, 0x9e, 0xe4]).unwrap();
        c.pc = 0x2fffe;
        c.step(m, b, t).unwrap();
        assert_eq!(t.events().count(), 0);
    });
}
