//! Synthetic encodings/operands from SPRU374G, never from the private image.
mod support;
use c55x::exec::{Bus, Cpu, Event, FaultKind, Reg, StackMode, Step};
use support::machine;

#[test]
fn move_width_and_sign_extension() {
    // SPRU374G MOV src,dst; SXMD extends a 16-bit source to 40 bits.
    for sxmd in [false, true] {
        machine(&[0x22, 0x40, 0x22, 0x08], |c, m, b, t| {
            c.registers
                .write(Reg::St1, if sxmd { 0x2900 } else { 0x2800 });
            c.registers.write(Reg::T0, 0xfffd);
            c.registers.write(Reg::Xar0, 0x120000);
            c.step(m, b, t).unwrap();
            assert_eq!(
                c.registers.read(Reg::Ac0),
                if sxmd { 0xff_ffff_fffd } else { 0xfffd }
            );
            c.step(m, b, t).unwrap();
            assert_eq!(c.registers.read(Reg::Xar0), 0x12fffd);
        });
    }
    machine(&[0x22, 0x01], |c, m, b, t| {
        c.registers.write(Reg::Ac0, 0x12_3456_789a);
        c.step(m, b, t).unwrap();
        assert_eq!(c.registers.read(Reg::Ac1), 0x12_3456_789a);
    });
}

#[test]
fn immediate_moves_not_and_named_registers() {
    machine(
        &[
            0x76, 0xff, 0xfe, 0x08, 0x3c, 0x74, 0x36, 0x45, 0x16, 0x00, 0x58,
        ],
        |c, m, b, t| {
            for _ in 0..4 {
                c.step(m, b, t).unwrap();
            }
            assert_eq!(c.registers.signed_ac(0), Some(-2));
            assert_eq!(c.registers.read(Reg::T0), 7);
            assert_eq!(c.registers.read(Reg::T1), 0xfff8);
            assert_eq!(c.registers.read(Reg::Csr), 5);
        },
    );
}

#[test]
fn add_overflow_saturation_and_subtract_borrow() {
    // ADD src,dst always computes 40 bits for an AC destination. M40
    // selects the bit used for overflow/carry; SATD clamps the result.
    for sat in [false, true] {
        machine(&[0x24, 0x10], |c, m, b, t| {
            c.registers.write(Reg::Ac0, 0x7fff_ffff);
            c.registers.write(Reg::Ac1, 1);
            if sat {
                c.registers
                    .write(Reg::St1, c.registers.read(Reg::St1) | 0x200);
            }
            c.step(m, b, t).unwrap();
            assert_eq!(
                c.registers.read(Reg::Ac0),
                if sat { 0x7fff_ffff } else { 0x8000_0000 }
            );
            assert_ne!(c.registers.read(Reg::St0) & (1 << 10), 0);
            assert_eq!(c.registers.read(Reg::St0) & (1 << 11), 0);
        });
    }
    machine(&[0x26, 0x10], |c, m, b, t| {
        c.registers.write(Reg::Ac1, 1);
        c.step(m, b, t).unwrap();
        assert_eq!(c.registers.signed_ac(0), Some(-1));
        assert_eq!(c.registers.read(Reg::St0) & (1 << 11), 0);
    });
    machine(&[0x24, 0x10], |c, m, b, t| {
        c.registers
            .write(Reg::St1, c.registers.read(Reg::St1) | 0x400);
        c.registers.write(Reg::Ac0, 0x7f_ffff_ffff);
        c.registers.write(Reg::Ac1, 1);
        c.step(m, b, t).unwrap();
        assert_eq!(c.registers.signed_ac(0), Some(-0x80_0000_0000));
        assert_ne!(c.registers.read(Reg::St0) & (1 << 10), 0);
    });
}

#[test]
fn arithmetic_uses_sxmd_for_a_sixteen_bit_source() {
    machine(&[0x24, 0x40], |c, m, b, t| {
        c.registers.write(Reg::St1, 0x2800);
        c.registers.write(Reg::T0, 0xffff);
        c.step(m, b, t).unwrap();
        assert_eq!(c.registers.read(Reg::Ac0), 65535);
    });
}

#[test]
fn parallel_members_read_incoming_registers() {
    // MOV AC0,AC1 || MOV AC1,AC2. The companion must see old AC1.
    machine(&[0x22, 0x01, 0x23, 0x12], |c, m, b, t| {
        c.registers.write(Reg::Ac0, 7);
        c.registers.write(Reg::Ac1, 11);
        c.step(m, b, t).unwrap();
        assert_eq!(c.pc, 0x204);
        assert_eq!(c.registers.read(Reg::Ac1), 7);
        assert_eq!(c.registers.read(Reg::Ac2), 11);
    });
    machine(&[0x22, 0x01, 0x23, 0x21], |c, m, b, t| {
        c.registers.write(Reg::Ac0, 7);
        c.registers.write(Reg::Ac1, 11);
        let before = c.registers.clone();
        assert_eq!(
            c.step(m, b, t).unwrap_err().kind,
            FaultKind::ParallelConflict
        );
        assert!(c.registers == before);
        assert_eq!(c.pc, 0x200);
    });
}

#[test]
fn memory_moves_without_e_do_not_form_a_pair() {
    // MOV T0,*AR0; MOV *AR1,T1.
    machine(&[0xc4, 0x01, 0xa5, 0x21], |c, m, b, t| {
        // The MOV memory opcodes have no E field. This is deliberately two
        // serial instructions; the packet decoder must not fabricate a pair.
        c.registers.write(Reg::Xar0, 0x1000);
        c.registers.write(Reg::T0, 0x4321);
        c.step(m, b, t).unwrap();
        assert_eq!(m.word(0x1000).unwrap(), 0x4321);
        assert_eq!(c.pc, 0x202);
    });
}

#[test]
fn parallel_load_and_move_use_the_previous_accumulator_value() {
    // MOV *AR0,AC0 || MOV AC0,T0.
    machine(&[0xa0, 0x01, 0x23, 0x04], |c, m, b, t| {
        c.registers.write(Reg::Ac0, 7);
        c.registers.write(Reg::Xar0, 0x3000);
        m.load(0x6000, &[0, 11]).unwrap();
        c.step(m, b, t).unwrap();
        assert_eq!(c.registers.read(Reg::Ac0), 11);
        assert_eq!(c.registers.read(Reg::T0), 7);
    });
    // A postincrement and a companion writing the same AR conflict.
    machine(&[0xa4, 0x03, 0x23, 0x08], |c, m, b, t| {
        c.registers.write(Reg::Xar0, 0x3000);
        assert_eq!(
            c.step(m, b, t).unwrap_err().kind,
            FaultKind::ParallelConflict
        );
        assert_eq!(c.registers.read(Reg::Xar0), 0x3000);
    });
}

#[test]
fn status_bit_operations_and_comparison_widths() {
    // BCLR bit 8,ST1; BSET bit 10,ST1.
    machine(&[0x46, 0x82, 0x46, 0xa3], |c, m, b, t| {
        c.step(m, b, t).unwrap();
        assert_eq!(c.registers.read(Reg::St1) & 0x100, 0);
        c.step(m, b, t).unwrap();
        assert_ne!(c.registers.read(Reg::St1) & 0x400, 0);
    });
    // CMP AC0 < AC1,TC1. In M40=0, only bit 31 determines sign.
    machine(&[0x12, 0x04, 0x10], |c, m, b, t| {
        c.registers.write(Reg::Ac0, 0x8000_0000);
        c.registers.write(Reg::Ac1, 1);
        c.step(m, b, t).unwrap();
        assert_ne!(c.registers.read(Reg::St0) & (1 << 13), 0);
    });
}

#[test]
fn branch_displacement_follows_the_complete_packet() {
    machine(&[0x4a, 0x00, 0x21], |c, m, b, t| {
        c.step(m, b, t).unwrap();
        assert_eq!(c.pc, 0x203);
    });
    // BCC unsigned short offset, AC0 == 0.
    machine(&[0x60, 0x80], |c, m, b, t| {
        c.step(m, b, t).unwrap();
        assert_eq!(c.pc, 0x203);
    });
}

#[test]
fn repeat_single_executes_count_plus_one() {
    // RPT #2; ADD #1,T0.
    machine(&[0x4c, 2, 0x40, 0x14, 0x20], |c, m, b, t| {
        for _ in 0..4 {
            c.step(m, b, t).unwrap();
        }
        assert_eq!(c.registers.read(Reg::T0), 3);
        assert_eq!(c.registers.read(Reg::Rptc), 0);
        assert_eq!(c.pc, 0x204);
    });
}

#[test]
fn nested_block_repeats_preserve_brs1() {
    // RPTB +7; RPTBLOCAL +2; ADD #1,T0; ADD #1,T1; ADD #1,T2.
    // Outer last instruction is at +10, inner last instruction at +7.
    machine(
        &[
            0x0e, 0, 7, 0x4a, 0x82, 0x40, 0x14, 0x40, 0x15, 0x20, 0x40, 0x16,
        ],
        |c, m, b, t| {
            c.registers.write(Reg::Brc0, 1);
            c.registers.write(Reg::Brc1, 2);
            for _ in 0..19 {
                c.step(m, b, t).unwrap();
            }
            assert_eq!(c.registers.read(Reg::T0), 6);
            assert_eq!(c.registers.read(Reg::T1), 6);
            assert_eq!(c.registers.read(Reg::T2), 2);
            assert_eq!(c.registers.read(Reg::Brc0), 0);
            assert_eq!(c.registers.read(Reg::Brc1), 0);
            assert_eq!(c.registers.read(Reg::Brs1), 2);
            assert_eq!(c.pc, 0x20c);
        },
    );
}

#[test]
fn native_linear_and_circular_address_updates() {
    // MOV *AR0+,T0; MOV *AR0-,T1.
    machine(&[0xa4, 0x03, 0xa5, 0x05], |c, m, b, t| {
        c.registers.write(Reg::Xar0, 0xffff);
        m.load(0x1fffe, &[0x12, 0x34, 0xab, 0xcd]).unwrap();
        c.step(m, b, t).unwrap();
        assert_eq!(c.registers.read(Reg::Xar0), 0x10000);
        c.step(m, b, t).unwrap();
        assert_eq!(c.registers.read(Reg::Xar0), 0xffff);
        assert_eq!(c.registers.read(Reg::T0), 0x1234);
        assert_eq!(c.registers.read(Reg::T1), 0xabcd);
    });
    machine(&[0xa4, 0x03, 0xa5, 0x05], |c, m, b, t| {
        c.registers.write(Reg::Xar0, 3);
        c.registers.write(Reg::Bk03, 4);
        c.registers.write(Reg::Bsa01, 0x2000);
        c.registers.write(Reg::St2, 1);
        m.load(0x4000, &[0, 9, 0, 0, 0, 0, 0, 7]).unwrap();
        c.step(m, b, t).unwrap();
        assert_eq!(c.registers.read(Reg::Xar0), 0);
        c.step(m, b, t).unwrap();
        assert_eq!(c.registers.read(Reg::Xar0), 3);
        assert_eq!(c.registers.read(Reg::T0), 7);
        assert_eq!(c.registers.read(Reg::T1), 9);
    });
}

#[test]
fn double_words_are_high_word_first() {
    // MOV AC0,dbl(*AR0); MOV dbl(*AR0),AC1.
    machine(&[0xeb, 0x01, 0x08, 0xed, 0x01, 0x98], |c, m, b, t| {
        c.registers.write(Reg::Xar0, 0x3000);
        c.registers.write(Reg::Ac0, 0x1234_5678);
        c.step(m, b, t).unwrap();
        assert_eq!(m.word(0x3000).unwrap(), 0x1234);
        assert_eq!(m.word(0x3001).unwrap(), 0x5678);
        c.step(m, b, t).unwrap();
        assert_eq!(c.registers.read(Reg::Ac1), 0x1234_5678);
    });
}

#[test]
fn call_return_stack_modes_and_interrupt_context() {
    for mode in [StackMode::DualFast, StackMode::DualSlow] {
        machine(&[0x6c, 0, 3, 0, 0x20], |c, m, b, t| {
            c.stack_mode = mode;
            c.registers.write(Reg::Xsp, 0x2000);
            c.registers.write(Reg::Xssp, 0x3000);
            c.registers.write(Reg::Reta, 0x4321);
            m.load(0x300, &[0x48, 4]).unwrap();
            c.step(m, b, t).unwrap();
            assert_eq!(c.pc, 0x300);
            c.step(m, b, t).unwrap();
            assert_eq!(c.pc, 0x204);
            assert_eq!(c.registers.read(Reg::Xsp), 0x2000);
            assert_eq!(c.registers.read(Reg::Xssp), 0x3000);
            assert_eq!(c.registers.read(Reg::Reta), 0x4321);
        });
        machine(&[0x20], |c, m, b, t| {
            c.stack_mode = mode;
            c.registers.write(Reg::Xsp, 0x2000);
            c.registers.write(Reg::Xssp, 0x3000);
            c.registers.write(Reg::Ivpd, 1);
            c.registers.write(Reg::Ier0, 1 << 9);
            c.registers.write(Reg::Ifr0, 1 << 9);
            c.registers.write(Reg::St1, 0x2100);
            let flags = c.registers.read(Reg::St0);
            m.load(0x148, &[0, 0, 3, 0]).unwrap();
            m.load(0x300, &[0x48, 5]).unwrap();
            assert_eq!(c.step(m, b, t).unwrap(), Step::Interrupt(9));
            assert_eq!(c.pc, 0x300);
            c.registers.write(Reg::St0, 0);
            c.step(m, b, t).unwrap();
            assert_eq!(c.pc, 0x200);
            assert_eq!(c.registers.read(Reg::St0), flags);
            assert_eq!(c.registers.read(Reg::St1), 0x2100);
            assert_eq!(c.registers.read(Reg::Xsp), 0x2000);
            assert_eq!(c.registers.read(Reg::Xssp), 0x3000);
            assert_eq!(c.registers.read(Reg::Ifr0) & (1 << 9), 0);
        });
    }
}

#[test]
fn mmr_ifr_is_w1c_and_io_is_a_separate_space() {
    // MOV #4,mmap(@IFR0); MOV #1,port(#1C0A).
    machine(
        &[0xfb, 0x02, 0, 4, 0x98, 0xfb, 0x51, 0, 1, 0x1c, 0x0a],
        |c, m, b, t| {
            c.registers.write(Reg::Ifr0, 0xc);
            c.step(m, b, t).unwrap();
            assert_eq!(c.registers.read(Reg::Ifr0), 8);
            c.step(m, b, t).unwrap();
            assert!(t.events().any(|e| matches!(
                e,
                Event::Io {
                    port: 0x1c0a,
                    write: true,
                    failed: false,
                    ..
                }
            )));
        },
    );
    machine(&[0xa4, 0x51, 0xde, 0xad], |c, m, b, t| {
        let before = c.registers.clone();
        let e = c.step(m, b, t).unwrap_err();
        assert!(matches!(e.kind, FaultKind::Io { port: 0xdead, .. }));
        assert!(c.registers == before);
        assert_eq!(b.unknown_accesses().count(), 1);
    });
}

#[test]
fn unsupported_instructions_and_opaque_packets_do_not_leak() {
    // IDLE is a real CPU state. An arbitrary unknown opcode cannot become NOP.
    machine(&[0x7a, 0, 0, 0x0c], |c, m, b, t| {
        b.write(1, 0x0f).unwrap(); // ICR: CPU idle requested.
        assert_eq!(c.step(m, b, t).unwrap(), Step::Idle);
        let pc = c.pc;
        assert_eq!(c.step(m, b, t).unwrap(), Step::Idle);
        assert_eq!(c.pc, pc);
    });
    machine(&[0xff; 8], |c, m, b, t| {
        assert!(matches!(
            c.step(m, b, t).unwrap_err().kind,
            FaultKind::Decode(_)
        ));
        assert_eq!(c.pc, 0x200);
    });
    // Synthetic instructions placed in licensed address ranges: do not fetch
    // any actual licensed payload. Both instructions and I/O traces disappear.
    for pc in [0x30000, 0x3fbf0, 0x2ffff] {
        machine(&[], |c, m, b, t| {
            m.load(pc, &[0xc4, 0x51, 0x1c, 0x0a]).unwrap();
            c.pc = pc;
            c.registers.write(Reg::T0, 0x8000);
            c.step(m, b, t).unwrap();
            assert!(b.request());
            assert_eq!(t.events().count(), 0);
        });
    }
    machine(&[], |c, m, b, t| {
        m.load(0x30000, &[0xff; 8]).unwrap();
        c.pc = 0x30000;
        let fault = c.step(m, b, t).unwrap_err();
        assert_eq!(t.events().count(), 0);
        assert_eq!(
            format!("{fault:?}"),
            "Fault { pc: 196608, kind: Decode(Unknown) }"
        );
    });
}

#[test]
fn reset_stack_configuration_and_shared_sph() {
    assert_eq!(
        Cpu::from_vector(0x10012345).unwrap().stack_mode,
        StackMode::DualSlow
    );
    assert!(Cpu::from_vector(0x30012345).is_err());
    machine(&[], |c, _, _, _| {
        c.registers.write(Reg::Xsp, 0x123456);
        assert_eq!(c.registers.read(Reg::Xssp), 0x120000);
        c.registers.write(Reg::Xssp, 0x217890);
        assert_eq!(c.registers.read(Reg::Xsp), 0x213456);
    });
}
