//! Synthetic operands and public opcode layouts from SPRU374G.
mod support;
use c55x::exec::Reg;
use support::machine;

#[test]
fn bit_fields_pack_and_expand_sparse_masks() {
    // Bits 1,4,12,15 in the public mask; operands are arbitrary test data.
    for (operation, input, expected) in [(0x40, 0x8002, 9), (0x44, 9, 0x8002)] {
        machine(&[0x76, 0x90, 0x12, operation], |c, m, b, t| {
            c.registers.write(Reg::Ac0, input);
            c.step(m, b, t).unwrap();
            assert_eq!(c.registers.read(Reg::T0), expected);
        });
    }
}

#[test]
fn accumulator_shifts_use_m40_and_preserve_unaffected_flags() {
    // Logical shifts discard guard bits in M40=0 and report last bit out.
    for (shift, expected) in [(4, 0xfffffff0), (0x3c, 0x0fffffff)] {
        machine(&[0x10, 0x07, shift], |c, m, b, t| {
            c.registers.write(Reg::Ac0, 0x7f_ffffffff);
            c.step(m, b, t).unwrap();
            assert_eq!(c.registers.read(Reg::Ac0), expected);
            assert_ne!(c.registers.read(Reg::St0) & (1 << 11), 0);
        });
    }
    // Signed left shift saturates at the selected sign boundary.
    machine(&[0x10, 0x05, 1], |c, m, b, t| {
        c.registers
            .write(Reg::St1, c.registers.read(Reg::St1) | (1 << 9));
        c.registers.write(Reg::Ac0, 0x60000000);
        c.registers.write(Reg::St0, 1 << 11);
        c.step(m, b, t).unwrap();
        assert_eq!(c.registers.read(Reg::Ac0), 0x7fffffff);
        assert_eq!(
            c.registers.read(Reg::St0) & ((1 << 10) | (1 << 11)),
            (1 << 10) | (1 << 11)
        );
    });
}

#[test]
fn multiply_accumulate_signed_unsigned_and_fractional_results() {
    // MPYM *AR1,AC0,AC0.
    machine(&[0xd3, 0x21, 0x00], |c, m, b, t| {
        c.registers.write(Reg::Xar1, 0x1000);
        c.registers.write(Reg::Ac0, (-2i64 << 16) as u64);
        m.load(0x2000, &[0, 3]).unwrap();
        c.step(m, b, t).unwrap();
        assert_eq!(c.registers.signed_ac(0), Some(-6));
    });
    // MPYM[U] [T3=]*AR1,T0,AC0; optional T3 load is independent of U.
    for (opcode, expected, t3) in [
        (0x04, 0xff_fffffffa, 0),
        (0x0c, 0xfffffffa, 0),
        (0x84, 0xff_fffffffa, 3),
    ] {
        machine(&[0xd3, 0x21, opcode], |c, m, b, t| {
            c.registers.write(Reg::Xar1, 0x1000);
            c.registers.write(Reg::T0, (-2i16) as u16 as u64);
            m.load(0x2000, &[0, 3]).unwrap();
            c.step(m, b, t).unwrap();
            assert_eq!(c.registers.read(Reg::Ac0), expected);
            assert_eq!(c.registers.read(Reg::T3), t3);
        });
    }
    // MAC AC0,T0,AC1,AC0. FRCT shifts the product before accumulation.
    machine(&[0x58, 0x12], |c, m, b, t| {
        c.registers
            .write(Reg::St1, c.registers.read(Reg::St1) | (1 << 6));
        c.registers.write(Reg::Ac0, (-2i64 << 16) as u64);
        c.registers.write(Reg::Ac1, 17);
        c.registers.write(Reg::T0, 3);
        c.step(m, b, t).unwrap();
        assert_eq!(c.registers.signed_ac(0), Some(5));
    });
}

#[test]
fn byte_loads_and_hi_moves_select_the_correct_word_parts() {
    // MOV high_byte(*AR1),T0; MOV uns(low_byte(*AR1)),T1; MOV HI(AC0),T2.
    machine(
        &[0xdf, 0x21, 0x40, 0xdf, 0x21, 0x53, 0x44, 0x06],
        |c, m, b, t| {
            c.registers.write(Reg::Xar1, 0x1000);
            c.registers.write(Reg::Ac0, 0x12345678);
            m.load(0x2000, &[0x81, 0xfe]).unwrap();
            for _ in 0..3 {
                c.step(m, b, t).unwrap();
            }
            assert_eq!(c.registers.read(Reg::T0), 0xff81);
            assert_eq!(c.registers.read(Reg::T1), 0xfe);
            assert_eq!(c.registers.read(Reg::T2), 0x1234);
        },
    );
}

#[test]
fn calls_and_block_repeats_accept_independent_parallel_operations() {
    machine(&[0x6c, 0, 3, 0, 0x3d, 0x14], |c, m, b, t| {
        c.registers.write(Reg::Xsp, 0x2000);
        c.registers.write(Reg::Xssp, 0x3000);
        m.load(0x300, &[0x48, 4]).unwrap();
        c.step(m, b, t).unwrap();
        assert_eq!(c.pc, 0x300);
        assert_eq!(c.registers.read(Reg::T0), 1);
        c.step(m, b, t).unwrap();
        assert_eq!(c.pc, 0x206);
    });
    // AMAR *AR1 || RPTB +0; ADD #1,T0.
    machine(&[0xb4, 0x21, 0x0f, 0, 0, 0x40, 0x14], |c, m, b, t| {
        c.registers.write(Reg::Xar1, 0x1000);
        c.registers.write(Reg::Brc0, 1);
        for _ in 0..3 {
            c.step(m, b, t).unwrap();
        }
        assert_eq!(c.registers.read(Reg::T0), 2);
        assert_eq!(c.pc, 0x207);
    });
}

#[test]
fn compact_logical_shifts_select_width_and_report_carry() {
    for (reg, encoded, bits) in [(Reg::Ac2, 2, 32), (Reg::T2, 6, 16), (Reg::Xar6, 14, 16)] {
        for m40 in [false, true] {
            let width = if encoded < 4 && m40 { 40 } else { bits };
            for right in [false, true] {
                let opcode = (encoded << 4) | u8::from(right);
                machine(&[0x50, opcode], |c, m, b, t| {
                    if m40 {
                        c.registers
                            .write(Reg::St1, c.registers.read(Reg::St1) | (1 << 10));
                    }
                    let input = (1u64 << (width - 1)) | 3;
                    c.registers.write(reg, input);
                    c.registers.write(Reg::St0, 1 << 13);
                    c.step(m, b, t).unwrap();
                    assert_eq!(c.registers.read(reg), if right { input >> 1 } else { 6 });
                    assert_eq!(c.registers.read(Reg::St0), (1 << 13) | (1 << 11));
                });
            }
        }
    }
}

#[test]
fn memory_accumulator_arithmetic_distinguishes_unsigned_and_sxmd() {
    for (op, unsigned, expected) in [
        (0x2c, false, 4),
        (0x2d, true, 65540),
        (0x2e, false, 6),
        (0x2f, true, 0xff_ffff0006),
    ] {
        // ADD/SUB [uns(*AR1)],AC0,AC2, public DF addressing/SSDD110u form.
        machine(&[0xdf, 0x21, op], |c, m, b, t| {
            c.registers.write(Reg::Xar1, 0x1000);
            c.registers.write(Reg::Ac0, 5);
            m.load(0x2000, &[0xff, 0xff]).unwrap();
            c.step(m, b, t).unwrap();
            assert_eq!(c.registers.read(Reg::Ac2), expected, "unsigned={unsigned}");
        });
    }
}

#[test]
fn extended_register_store_preserves_flash_pointer_instead_of_reta() {
    // EB + XSSS/0101, corroborated by TI's nonopaque operand oracle.
    // Arbitrary synthetic addresses/data, including every extended register.
    let registers = [
        Reg::Xsp,
        Reg::Xssp,
        Reg::Xdp,
        Reg::Xcdp,
        Reg::Xar0,
        Reg::Xar1,
        Reg::Xar2,
        Reg::Xar3,
        Reg::Xar4,
        Reg::Xar5,
        Reg::Xar6,
        Reg::Xar7,
    ];
    for (index, reg) in registers.into_iter().enumerate() {
        let field = index as u8 + 4;
        let bytes = [0xeb, 0x31, (field << 4) | 5, 0, 0x12, 0x34];
        let decoded = c55x::decode(&bytes).unwrap();
        assert_eq!(decoded.form.syntax(), "MOV XAsrc, dbl(Lmem)");
        assert_eq!(decoded.field("XSSS", 0).unwrap().value, u32::from(field));
        machine(&bytes, |c, m, b, t| {
            let value = 0x135700 + index as u64;
            c.registers.write(reg, value);
            c.registers.write(Reg::Reta, 0x2468);
            c.step(m, b, t).unwrap();
            assert_eq!(
                u64::from(m.word(0x1234).unwrap()) << 16 | u64::from(m.word(0x1235).unwrap()),
                value
            );
            assert_eq!(c.registers.read(Reg::Reta), 0x2468);
        });
    }
}
