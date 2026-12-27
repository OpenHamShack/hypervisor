//! Synthetic programs from TI SPRUFE8B diagrams and worked examples.
use c674x::execute::*;
use c674x::machine::{L1_BYTES, L2_BYTES, Machine};
const CODE: u32 = 0x00800000;
const DATA: u32 = 0x00810000;
fn mvk(d: u32, v: u32, s: u32) -> u32 {
    d << 23 | (v & 65535) << 7 | 0x28 | s << 1
}
fn alu(op: u32, d: u32, a: u32, b: u32) -> u32 {
    d << 23 | b << 18 | a << 13 | op
}
fn memory(op: u32, data: u32, base: u32, offset: u32, mode: u32, y: u32, s: u32) -> u32 {
    data << 23 | base << 18 | offset << 13 | mode << 9 | y << 7 | op | s << 1
}
fn fixture(program: &[u32], f: impl FnOnce(&mut Cpu<16>, &mut Machine<'_>)) {
    let mut l2 = vec![0; L2_BYTES];
    let mut lp = vec![0; L1_BYTES];
    let mut ld = vec![0; L1_BYTES];
    let mut bus = Machine::new(&mut l2, &mut lp, &mut ld).unwrap();
    let bytes: Vec<_> = program.iter().flat_map(|w| w.to_le_bytes()).collect();
    bus.load_section(CODE, &bytes).unwrap();
    let mut cpu = Cpu::new(CODE);
    f(&mut cpu, &mut bus);
}
fn step(cpu: &mut Cpu<16>, bus: &mut Machine<'_>, n: usize) {
    for _ in 0..n {
        cpu.step(bus).unwrap();
    }
}
#[test]
fn packet_reads_and_predicates_use_issue_snapshot() {
    fixture(
        &[
            mvk(1, 9, 0) | 1,
            alu(0x78, 3, 1, 2),
            mvk(0, 1, 0) | 1,
            (6 << 29) | (4 << 23) | (12 << 18) | 0xa358,
        ],
        |c, b| {
            c.set_register(1, 5).unwrap();
            c.set_register(2, 6).unwrap();
            step(c, b, 1);
            assert_eq!(c.register(1), Some(9));
            assert_eq!(c.register(3), Some(11));
            step(c, b, 1);
            assert_eq!(c.register(0), Some(1));
            assert_eq!(c.register(4), Some(0));
        },
    );
}
#[test]
fn cross_path_signed_immediates_logic_and_bitfields() {
    fixture(
        &[
            alu(0x1078, 3, 1, 2),
            alu(0x5a0, 4, 31, 3),
            alu(0xf78, 5, 2, 3),
            alu(0x48, 6, 0, 4) | (16 << 13) | (16 << 8),
        ],
        |c, b| {
            c.set_register(1, 7).unwrap();
            c.set_register(34, 8).unwrap();
            c.set_register(2, 0xff).unwrap();
            step(c, b, 4);
            assert_eq!(c.register(3), Some(15));
            assert_eq!(c.register(4), Some(0xfffffff0));
            assert_eq!(c.register(5), Some(15));
            assert_eq!(c.register(6), Some(0xfffffff0));
        },
    );
}
#[test]
fn unsigned_compare_and_large_shifts() {
    fixture(
        &[
            alu(0xbf8, 3, 1, 2),
            alu(0xce0, 4, 1, 2),
            alu(0x9e0, 5, 1, 2),
            alu(0xda0, 6, 31, 2),
        ],
        |c, b| {
            c.set_register(1, 63).unwrap();
            c.set_register(2, 0x80000000).unwrap();
            step(c, b, 4);
            assert_eq!(c.register(3), Some(1));
            assert_eq!(c.register(4), Some(0));
            assert_eq!(c.register(5), Some(0));
            assert_eq!(c.register(6), Some(u32::MAX));
        },
    );
}
#[test]
fn loads_have_four_delay_slots_and_base_updates_have_none() {
    let load = memory(0x24, 2, 4, 1, 11, 0, 0);
    fixture(
        &[load, alu(0x78, 3, 2, 0), 0, 0, 0, alu(0x78, 5, 2, 0)],
        |c, b| {
            b.store(DATA, 1, 0x80).unwrap();
            c.set_register(4, DATA).unwrap();
            c.set_register(2, 7).unwrap();
            step(c, b, 1);
            assert_eq!(c.register(4), Some(DATA + 1));
            assert_eq!(c.register(2), Some(7));
            step(c, b, 4);
            assert_eq!(c.register(3), Some(7));
            assert_eq!(c.register(2), Some(0xffffff80));
            step(c, b, 1);
            assert_eq!(c.register(5), Some(0xffffff80));
        },
    );
}
#[test]
fn stores_capture_source_at_issue_and_write_at_e3() {
    fixture(
        &[memory(0x74, 1, 4, 0, 1, 0, 0), mvk(1, 99, 0), 0],
        |c, b| {
            c.set_register(1, 42).unwrap();
            c.set_register(4, DATA).unwrap();
            step(c, b, 2);
            assert_eq!(b.load(DATA, 4).unwrap(), 0);
            step(c, b, 1);
            assert_eq!(b.load(DATA, 4).unwrap(), 42);
        },
    );
}
#[test]
fn delayed_branches_and_inserted_nops() {
    let mut code = [0; 16];
    code[0] = (8 << 7) | 0x10;
    code[1] = mvk(1, 1, 0);
    code[5] = mvk(5, 5, 0);
    code[8] = mvk(8, 8, 0);
    fixture(&code, |c, b| {
        step(c, b, 6);
        assert_eq!(c.pc, CODE + 32);
        assert_eq!(c.register(5), Some(5));
        step(c, b, 1);
        assert_eq!(c.register(8), Some(8));
    });
    fixture(&[(8 << 16) | (5 << 13) | 0x120], |c, b| {
        step(c, b, 1);
        assert_eq!(c.pc, CODE + 32);
        assert_eq!(c.cycles, 6);
    });
}
#[test]
fn two_branches_in_successive_packets_keep_both_transfers() {
    let mut code = [0; 32];
    code[0] = (8 << 7) | 0x10;
    code[1] = (16 << 7) | 0x10;
    fixture(&code, |c, b| {
        step(c, b, 6);
        assert_eq!(c.pc, CODE + 32);
        step(c, b, 1);
        assert_eq!(c.pc, CODE + 64);
    });
}
#[test]
fn compact_register_banks_conditions_and_header_skip() {
    // Smvk8 with RS=1, then Sc5 EXTU writes A0 (RS does not move predicate).
    let mv = (1u16 << 13) | (2 << 7) | 0x12; // MVK 1,A18
    let ext = (31u16 >> 3) << 11 | (31 & 7) << 13 | 2 << 7 | 0x02;
    let mut code = [0; 8];
    code[0] = mv as u32 | (ext as u32) << 16;
    code[7] = 0xe0280000;
    fixture(&code, |c, b| {
        step(c, b, 1);
        assert_eq!(c.register(18), Some(1));
        step(c, b, 1);
        assert_eq!(c.register(0), Some(1));
        assert_eq!(c.register(16), Some(0));
    });
}
#[test]
fn multiply_and_pack_families() {
    fixture(
        &[alu(0xc80, 3, 1, 2), alu(0xd18, 4, 1, 2), alu(0x30, 6, 1, 2)],
        |c, b| {
            c.set_register(1, 0x1234fffe).unwrap();
            c.set_register(2, 0x56780003).unwrap();
            step(c, b, 2);
            assert_eq!(c.register(3), Some((-6i32) as u32));
            assert_eq!(c.register(4), Some(0x34fe7803));
            // MPY2 is decoded but not implemented: explicit, latched stop.
            let f = c.step(b).unwrap_err();
            assert!(matches!(
                f.kind,
                FaultKind::Unsupported {
                    mnemonic: "MPY2",
                    ..
                }
            ));
            assert_eq!(c.step(b), Err(f));
        },
    );
}
#[test]
fn exact_float_conversions_and_split_dp_writeback() {
    fixture(&[alu(0x958, 2, 0, 1), alu(0xa0, 4, 0, 2), 0], |c, b| {
        c.set_register(1, 8).unwrap();
        step(c, b, 1);
        assert_eq!(c.register(2), Some(0));
        step(c, b, 3);
        assert_eq!(c.register(2), Some(8f32.to_bits()));
    });
    fixture(&[alu(0xa0, 4, 0, 2), 0], |c, b| {
        c.set_register(2, 8f32.to_bits()).unwrap();
        step(c, b, 1);
        assert_eq!(c.register(4), Some(8f64.to_bits() as u32));
        assert_eq!(c.register(5), Some(0));
        step(c, b, 1);
        assert_eq!(c.register(5), Some((8f64.to_bits() >> 32) as u32));
    });
}
#[test]
fn software_pipeline_copy_overlays_and_drains() {
    // SPRUFE8B example 7-4, full-width equivalent. All bytes are synthetic.
    let mvc = (13 << 23) | (1 << 18) | 0x3a2;
    let load = memory(0x64, 2, 4, 1, 11, 0, 0);
    let mv = alu(0x105a, 2, 0, 2);
    let store = memory(0x74, 2, 4, 1, 11, 1, 1);
    fixture(
        &[
            mvc,
            2 << 13,
            0x38000,
            load,
            3 << 13,
            mv,
            (24 << 22) | 0x34001,
            store,
        ],
        |c, b| {
            c.set_register(33, 8).unwrap();
            c.set_register(4, DATA).unwrap();
            c.set_register(36, DATA + 128).unwrap();
            for i in 0..8 {
                b.store(DATA + i * 4, 4, (i + 10) as u64).unwrap();
            }
            for _ in 0..40 {
                if c.pc >= CODE + 32 && c.control(TSR).unwrap() & (1 << 14) == 0 {
                    break;
                }
                step(c, b, 1);
            }
            step(c, b, 3);
            assert_eq!(c.register(4), Some(DATA + 32));
            assert_eq!(c.register(36), Some(DATA + 160));
            for i in 0..8 {
                assert_eq!(b.load(DATA + 128 + i * 4, 4).unwrap(), (i + 10) as u64);
            }
        },
    );
}
#[test]
fn trace_bounds_faults_and_packet_decode_are_fail_closed() {
    fixture(&[mvk(1, 1, 0) | 1, 0xffffffff], |c, b| {
        assert!(matches!(c.step(b).unwrap_err().kind, FaultKind::Decode(_)));
        assert_eq!(c.register(1), Some(0));
    });
    fixture(&[0; 64], |c, b| {
        step(c, b, 30);
        assert_eq!(c.trace.entries().count(), 16);
        assert_eq!(c.trace.entries().last().unwrap().cycle, 29);
    });
    let t = Trace::<0>::default();
    assert_eq!(t.entries().count(), 0);
}

#[test]
fn sp_arithmetic_conversion_status_and_dp_forwarding() {
    fixture(
        &[alu(0x218, 4, 1, 2), 0, 0, 0, alu(0x178, 5, 0, 4), 0, 0, 0],
        |c, b| {
            c.set_register(1, 1.5f32.to_bits()).unwrap();
            c.set_register(2, 2.25f32.to_bits()).unwrap();
            step(c, b, 4);
            assert_eq!(c.register(4), Some(3.75f32.to_bits()));
            step(c, b, 4);
            assert_eq!(c.register(5), Some(3));
            assert_ne!(c.control(FADCR).unwrap() & 128, 0);
        },
    );
    // A high DP result arrives in the same cycle that the following ADDDP
    // reads it in E2. Its low half was available at issue in E1.
    let mut code = [0; 16];
    code[0] = alu(0xa0, 4, 0, 2);
    code[1] = alu(0x318, 6, 4, 0);
    fixture(&code, |c, b| {
        c.set_register(2, 1.5f32.to_bits()).unwrap();
        c.set_register(0, 2.25f64.to_bits() as u32).unwrap();
        c.set_register(1, (2.25f64.to_bits() >> 32) as u32).unwrap();
        step(c, b, 8);
        assert_eq!(c.register(6), Some(3.75f64.to_bits() as u32));
        assert_eq!(c.register(7), Some((3.75f64.to_bits() >> 32) as u32));
    });
}
#[test]
#[allow(clippy::identity_op)] // `(0 << n)` terms document the fields left clear.
fn controls_interrupt_entry_return_and_dint_saved_bit() {
    let csr_write = (1 << 23) | (0 << 18) | 0x3a2;
    let istp_write = (5 << 23) | (1 << 18) | 0x3a2;
    let ier_write = (4 << 23) | (2 << 18) | 0x3a2;
    let mut code = [0; 64];
    code[0] = csr_write;
    code[1] = istp_write;
    code[2] = ier_write;
    code[3] = 0x10004000;
    code[4] = 0x10006000;
    // INT4 vector at ISTP+128; B IRP with five inserted NOPs following it.
    code[32] = 0x001800e2;
    code[33] = 4 << 13;
    fixture(&code, |c, b| {
        c.set_register(32, 1).unwrap();
        c.set_register(33, CODE).unwrap();
        c.set_register(34, (1 << 4) | 2).unwrap();
        step(c, b, 4);
        assert_eq!(c.control(CSR).unwrap() & 1, 0);
        assert_eq!(c.control(TSR).unwrap() & 2, 2);
        step(c, b, 1);
        b.store(0x01800104, 4, 1).unwrap(); // Combined events 32..63.
        b.store(0x01800024, 4, 1 << 29).unwrap();
        step(c, b, 1); // latch source
        b.store(0x01800044, 4, 1 << 29).unwrap();
        step(c, b, 3);
        assert_eq!(c.control(IRP), Some(CODE + 32));
        assert_eq!(c.pc, CODE + 132);
        step(c, b, 1);
        assert_eq!(c.pc, CODE + 32);
        assert_eq!(c.control(CSR).unwrap() & 1, 1);
    });
}
#[test]
#[allow(clippy::identity_op)] // `(0 << n)` terms document the fields left clear.
fn circular_addressing_uses_amr_and_compact_stack_uses_b15() {
    let amr = (0 << 23) | (0 << 18) | 0x3a2;
    let load = memory(0x64, 2, 4, 1, 11, 0, 0);
    fixture(&[amr, load, 0, 0, 0, 0], |c, b| {
        // A4 circular using BK0=3: a 16-byte aligned circular region.
        c.set_register(32, (3 << 16) | 1).unwrap();
        c.set_register(4, DATA + 12).unwrap();
        b.store(DATA + 12, 4, 77).unwrap();
        step(c, b, 2);
        assert_eq!(c.register(4), Some(DATA));
        step(c, b, 4);
        assert_eq!(c.register(2), Some(77));
    });
    let mut code = [0; 8];
    code[0] = 0x4077_00f7;
    code[7] = 0xe0200000;
    fixture(&code, |c, b| {
        c.set_register(47, DATA).unwrap();
        c.set_register(1, 123).unwrap();
        step(c, b, 1);
        assert_eq!(c.register(47), Some(DATA - 4));
        step(c, b, 1);
        assert_eq!(c.register(47), Some(DATA));
        step(c, b, 5);
        assert_eq!(c.register(0), Some(123));
    });
}

#[test]
fn compact_l3i_uses_the_documented_immediate_translation() {
    let enc = |v: u32, sn: u32, d: u32| v << 13 | sn << 11 | 2 << 7 | d << 4 | 0x400;
    let mut code = [0; 8];
    code[0] = enc(0, 0, 3) | (enc(4, 0, 4) << 16);
    code[1] = enc(1, 1, 5) | (enc(7, 1, 6) << 16);
    code[7] = 0xe0600000;
    fixture(&code, |c, b| {
        c.set_register(2, 100).unwrap();
        step(c, b, 4);
        for (r, v) in [(3, 108), (4, 104), (5, 93), (6, 99)] {
            assert_eq!(c.register(r), Some(v));
        }
    });
}

#[test]
fn invalid_parallel_unit_reuse_stops_before_writes() {
    fixture(&[mvk(1, 1, 0) | 1, mvk(2, 2, 0)], |c, b| {
        assert_eq!(c.step(b).unwrap_err().kind, FaultKind::UnitConflict);
        assert_eq!(c.register(1), Some(0));
        assert_eq!(c.register(2), Some(0));
    });
}

#[test]
fn compact_stack_uses_d2_even_when_its_data_path_is_a() {
    let mut code = [0; 8];
    code[0] = 0x0c6e00f7;
    code[1] = alu(0x840, 5, 2, 3);
    code[7] = 0xe0200003;
    fixture(&code, |c, b| {
        c.set_register(47, DATA).unwrap();
        c.set_register(1, 99).unwrap();
        c.set_register(2, 7).unwrap();
        c.set_register(3, 11).unwrap();
        step(c, b, 1);
        assert_eq!(c.register(47), Some(DATA - 4));
        assert_eq!(c.register(5), Some(18));
    });
}

#[test]
fn sub_l_crosses_the_operand_selected_by_its_opcode() {
    // SPRUFE8B p.528: op=0000111 crosses src2; op=0010111 crosses src1.
    for side in [0, 1] {
        fixture(
            &[
                alu(0x10f8 | side << 1, 4, 1, 2),
                alu(0x12f8 | side << 1, 5, 1, 2),
            ],
            |c, b| {
                c.set_register(1, 100).unwrap();
                c.set_register(2, 30).unwrap();
                c.set_register(33, 17).unwrap();
                c.set_register(34, 9).unwrap();
                step(c, b, 2);
                let bank = side as u8 * 32;
                assert_eq!(
                    c.register(bank + 4),
                    Some(if side == 0 {
                        91
                    } else {
                        17u32.wrapping_sub(30)
                    })
                );
                assert_eq!(
                    c.register(bank + 5),
                    Some(if side == 0 {
                        17u32.wrapping_sub(30)
                    } else {
                        91
                    })
                );
            },
        );
    }
}

#[test]
fn shru_long_uses_only_low_forty_bits_and_clamps_register_count() {
    // SPRUFE8B pp.457-458. Synthetic high bits must not leak into the result.
    for n in [0, 1, 31, 32, 39, 40, 63, 64, 255] {
        fixture(&[alu(0x960, 4, 1, 2)], |c, b| {
            c.set_register(1, n).unwrap();
            c.set_register(2, 0x89abcdef).unwrap();
            c.set_register(3, 0x123456a5).unwrap();
            step(c, b, 1);
            let expected = if n & 63 >= 40 {
                0
            } else {
                0xa589abcdefu64 >> (n & 63)
            };
            assert_eq!(c.register(4), Some(expected as u32));
            assert_eq!(c.register(5), Some((expected >> 32) as u32));
        });
    }
    fixture(&[alu(0x920, 4, 31, 2)], |c, b| {
        c.set_register(2, 0xffffffff).unwrap();
        c.set_register(3, 0xffffffff).unwrap();
        step(c, b, 1);
        assert_eq!(c.register(4), Some(0x1ff));
        assert_eq!(c.register(5), Some(0));
    });
}

#[test]
fn addad_immediate_select_bit_differs_from_other_address_adds() {
    // SPRUFE8B p.117: op=111100 is a register, 111101 is ucst5.
    fixture(&[alu(0x1e40, 3, 2, 1), alu(0x1ec0, 4, 2, 1)], |c, b| {
        c.set_register(1, DATA).unwrap();
        c.set_register(2, 19).unwrap();
        step(c, b, 2);
        assert_eq!(c.register(3), Some(DATA + 19 * 8));
        assert_eq!(c.register(4), Some(DATA + 2 * 8));
    });
}

#[test]
fn addu_preserves_carry_and_obeys_long_source_cross_path() {
    fixture(&[alu(0x1578, 4, 1, 2), alu(0x1538, 6, 1, 8)], |c, b| {
        c.set_register(1, u32::MAX).unwrap();
        c.set_register(34, 2).unwrap();
        c.set_register(33, 5).unwrap();
        c.set_register(8, 0xfffffffd).unwrap();
        c.set_register(9, 0xffffffff).unwrap();
        step(c, b, 2);
        assert_eq!(c.register(4), Some(1));
        assert_eq!(c.register(5), Some(1));
        assert_eq!(c.register(6), Some(2));
        assert_eq!(c.register(7), Some(0));
    });
}

#[test]
fn cmpltu_long_compares_all_forty_bits_with_crossed_first_operand() {
    fixture(&[alu(0x1bb8, 4, 1, 2), alu(0xb98, 5, 31, 2)], |c, b| {
        c.set_register(33, u32::MAX).unwrap();
        c.set_register(2, 0).unwrap();
        c.set_register(3, 1).unwrap();
        step(c, b, 2);
        assert_eq!(c.register(4), Some(1));
        assert_eq!(c.register(5), Some(1));
    });
    fixture(&[alu(0xb98, 5, 31, 2)], |c, b| {
        c.set_register(2, 30).unwrap();
        c.set_register(3, 0xffffff00).unwrap();
        step(c, b, 1);
        assert_eq!(c.register(5), Some(0));
    });
}

#[test]
fn long_displacement_memory_uses_d2_regardless_of_base_selector() {
    // SPRUFE8B LDW/STW 15-bit forms: y selects B14/B15, not D1/D2.
    // ADDAD .D1 in parallel with LDW .D2 using B14 is legal.
    fixture(
        &[alu(0x1ec0, 3, 1, 2) | 1, (4 << 23) | 0x6c, 0, 0, 0, 0],
        |c, b| {
            c.set_register(2, DATA).unwrap();
            c.set_register(46, DATA).unwrap();
            b.store(DATA, 4, 123).unwrap();
            step(c, b, 5);
            assert_eq!(c.register(3), Some(DATA + 8));
            assert_eq!(c.register(4), Some(123));
        },
    );
    // A second D2 operation conflicts even when y=0 selects B14.
    fixture(&[alu(0x1ec2, 3, 1, 2) | 1, (4 << 23) | 0x6c], |c, b| {
        assert!(matches!(
            c.step(b).unwrap_err().kind,
            FaultKind::UnitConflict
        ));
    });
}

#[test]
fn unary_dp_nonzero_pairs_read_both_halves_at_issue() {
    for side in 0..2 {
        for op in [0xb20, 0x138, 0x118, 0x38] {
            let word = alu(op | side << 1, 4, 6, 7);
            fixture(&[word, mvk(6, 0, side), mvk(7, 0, side), 0, 0], |c, b| {
                let bank = (side * 32) as u8;
                let value = (-13.75f64).to_bits();
                c.set_register(bank + 6, value as u32).unwrap();
                c.set_register(bank + 7, (value >> 32) as u32).unwrap();
                step(c, b, 5);
                if op == 0xb20 {
                    let result = 13.75f64.to_bits();
                    assert_eq!(c.register(bank + 4), Some(result as u32));
                    assert_eq!(c.register(bank + 5), Some((result >> 32) as u32));
                } else {
                    let expected = match op {
                        0x138 => (-13.75f32).to_bits(),
                        0x118 => (-14i32) as u32,
                        _ => (-13i32) as u32,
                    };
                    assert_eq!(c.register(bank + 4), Some(expected));
                }
            });
        }
    }
}

#[test]
fn signed_word_and_immediate_long_subtraction() {
    for (op, cross_first) in [(0x4f8, false), (0x6f8, true)] {
        fixture(&[alu(op | 0x1000, 4, 1, 2)], |c, b| {
            c.set_register(if cross_first { 33 } else { 1 }, i32::MAX as u32)
                .unwrap();
            c.set_register(if cross_first { 2 } else { 34 }, i32::MIN as u32)
                .unwrap();
            step(c, b, 1);
            assert_eq!(c.register(4), Some(u32::MAX));
            assert_eq!(c.register(5), Some(0));
        });
    }
    fixture(&[alu(0x498, 4, 29, 6)], |c, b| {
        c.set_register(6, 9).unwrap();
        c.set_register(7, 0xaabbcc00).unwrap(); // Upper 24 bits ignored.
        step(c, b, 1);
        assert_eq!(c.register(4), Some((-12i32) as u32));
        assert_eq!(c.register(5), Some(255));
    });
}

#[test]
fn reciprocal_seed_timing_and_auxiliary_status() {
    fixture(&[alu(0xb60, 4, 18, 19), 0, alu(0x1f62, 4, 0, 2)], |c, b| {
        let value = 4f64.to_bits();
        c.set_register(18, value as u32).unwrap();
        c.set_register(19, (value >> 32) as u32).unwrap();
        step(c, b, 1);
        assert_eq!(c.register(4), Some(0));
        assert_eq!(c.register(5), Some(0));
        step(c, b, 1);
        assert_eq!(c.register(5), Some((0.25f64.to_bits() >> 32) as u32));
        // RCPSP .S2X A2,B4: a negative zero retains its sign in infinity.
        c.set_register(2, (-0f32).to_bits()).unwrap();
        step(c, b, 1);
        assert_eq!(c.register(36), Some(f32::NEG_INFINITY.to_bits()));
        assert_eq!(c.control(FAUCR).unwrap(), (1024 | 32) << 16);
    });
}

#[test]
fn interrupt_input_latches_rising_edge_after_two_cycles() {
    let mut code = [0; 16];
    code[3] = (3 << 23) | 0x3a2; // MVC B0,ICR; GIE remains disabled.
    fixture(&code, |c, b| {
        c.set_register(32, 1 << 4).unwrap();
        b.store(0x01800104, 4, 63).unwrap();
        b.intc.set_level(63, true).unwrap();
        step(c, b, 1);
        assert_eq!(c.control(IFR).unwrap() & 16, 0);
        step(c, b, 1);
        assert_eq!(c.control(IFR).unwrap() & 16, 0);
        step(c, b, 1);
        assert_eq!(c.control(IFR).unwrap() & 16, 16);
        step(c, b, 3);
        assert_eq!(c.control(IFR).unwrap() & 16, 0); // Held high after ICR.
        b.intc.set_level(63, false).unwrap();
        step(c, b, 1);
        b.intc.set_level(63, true).unwrap();
        step(c, b, 3);
        assert_eq!(c.control(IFR).unwrap() & 16, 16);
    });
}

#[test]
fn interrupt_drains_issued_loads_without_waiting_for_an_empty_poll_loop() {
    let mut code = [0; 64];
    code[0] = (1 << 23) | 0x3a2; // MVC B0,CSR.
    code[1] = (5 << 23) | (1 << 18) | 0x3a2;
    code[2] = (4 << 23) | (2 << 18) | 0x3a2;
    code[3..31].fill(memory(0x64, 4, 10, 0, 1, 0, 0));
    code[32] = 0x001800e2;
    code[33] = 4 << 13;
    fixture(&code, |c, b| {
        c.set_register(32, 1).unwrap();
        c.set_register(33, CODE).unwrap();
        c.set_register(34, 16 | 2).unwrap();
        c.set_register(10, DATA).unwrap();
        b.store(DATA, 4, 0x12345678).unwrap();
        b.store(0x01800104, 4, 63).unwrap();
        step(c, b, 6);
        b.intc.set_level(63, true).unwrap();
        for _ in 0..3 {
            c.step(b).unwrap();
        }
        assert_eq!(c.control(IFR).unwrap() & 16, 16);
        let resume = c.pc;
        for _ in 0..16 {
            c.step(b).unwrap();
            if c.trace.entries().any(|e| e.event == Event::Interrupt) {
                break;
            }
        }
        assert_eq!(c.control(IRP), Some(resume));
        assert_eq!(c.register(4), Some(0x12345678));
        assert_eq!(c.pc, CODE + 132);
    });
}

#[test]
fn mpyil_signed_halfword_cross_path_and_e4_pair_writeback() {
    for side in [0, 1] {
        for cross in [0, 1] {
            for (a, b, expected) in [
                (0x1234fffe, 3, -6i64),
                (0xffff0002, 0xfffffffd, -6),
                (0x80008000, 0x80000000, 1i64 << 46),
                (0x12347fff, 0x7fffffff, (32767i64 << 31) - 32767),
            ] {
                let instruction = alu(0x570 | side << 1 | cross << 12, 4, 1, 2);
                fixture(&[instruction, 0, 0, 0, 0], |c, bus| {
                    let bank = side as u8 * 32;
                    c.set_register(bank + 1, a).unwrap();
                    c.set_register((bank ^ (cross as u8 * 32)) + 2, b).unwrap();
                    c.set_register(bank + 4, 17).unwrap();
                    c.set_register(bank + 5, 29).unwrap();
                    step(c, bus, 1);
                    // Source registers can change after the issue snapshot.
                    c.set_register(bank + 1, 0).unwrap();
                    c.set_register((bank ^ (cross as u8 * 32)) + 2, 0).unwrap();
                    step(c, bus, 2);
                    assert_eq!(c.register(bank + 4), Some(17));
                    assert_eq!(c.register(bank + 5), Some(29));
                    step(c, bus, 1);
                    assert_eq!(c.register(bank + 4), Some(expected as u32));
                    assert_eq!(c.register(bank + 5), Some((expected as u64 >> 32) as u32));
                });
            }
        }
    }
    fixture(&[alu(0x570, 5, 1, 2)], |c, bus| {
        assert_eq!(c.step(bus).unwrap_err().kind, FaultKind::Operand);
    });
}

#[test]
fn spkernel_fetch_delay_preserves_stage_bits_above_the_cycle_field() {
    // TI table 3-29: with II=2, stage 3 is field 110000, giving six
    // epilog cycles. Reversing the unshifted field incorrectly gives two.
    for compact in [false, true] {
        let mut program = [
            (ILC as u32) << 23 | 0x3a2, // MVC B0,ILC
            2 << 13,                    // NOP 3: wait for MVC E4
            1 << 23 | 0x38000,          // SPLOOP 2
            5 << 13,                    // six empty cycles
            alu(0x58, 1, 1, 1),         // ADD .L1 1,A1,A1 at offset 6
            48 << 22 | 0x34000,         // SPKERNEL 3,0 at offset 7
            3 << 23 | 7 << 18 | 0xa358, // MVK .L1 7,A3 after the epilog
            0,
        ];
        if compact {
            // H-7: field[5] at bit 0, [4:3] at 15:14, [2:0] at 9:7.
            program[5] = 0x0c6e_9c67; // SPKERNEL || NOP, via header p-bit
            program[7] = 0xe4000400;
        }
        fixture(&program, |c, bus| {
            c.set_register(32, 8).unwrap();
            for _ in 0..100 {
                c.step(bus).unwrap();
                if c.register(3) == Some(7) {
                    assert_eq!(c.register(1), Some(8));
                    assert_eq!(c.cycles, 28);
                    return;
                }
            }
            panic!("post-loop packet was not issued");
        });
    }
}

#[test]
fn rotl_uses_low_five_count_bits_and_e2_writeback() {
    for side in [0, 1] {
        for cross in [0, 1] {
            for (count, expected) in [
                (0, 0x80000001),
                (1, 3),
                (31, 0xc0000000),
                (32, 0x80000001),
                (63, 0xc0000000),
                (0xffffffe0, 0x80000001),
            ] {
                for immediate in [false, true] {
                    let src1 = if immediate { count & 31 } else { 1 };
                    let op = if immediate { 0x7b0 } else { 0x770 };
                    fixture(
                        &[alu(op | side << 1 | cross << 12, 4, src1, 2), 0],
                        |c, bus| {
                            let bank = side as u8 * 32;
                            let src = (bank ^ (cross as u8 * 32)) + 2;
                            c.set_register(bank + 1, count).unwrap();
                            c.set_register(src, 0x80000001).unwrap();
                            c.set_register(bank + 4, 17).unwrap();
                            step(c, bus, 1);
                            assert_eq!(c.register(bank + 4), Some(17));
                            c.set_register(src, 0).unwrap();
                            step(c, bus, 1);
                            assert_eq!(c.register(bank + 4), Some(expected));
                        },
                    );
                }
            }
        }
    }
}

#[test]
fn sploop_logical_body_can_exceed_fourteen_source_packets() {
    // One kernel row at II=1, despite seventeen source execute packets.
    // Empty prolog packets do not consume additional physical kernel rows.
    let mut program = vec![(ILC as u32) << 23 | 0x3a2, 2 << 13, 0x38000];
    program.extend([0; 16]);
    program.extend([
        2 << 22 | 0x34001, // SPKERNEL 16,0 || ADD .L1 1,A1,A1
        alu(0x58, 1, 1, 1),
        3 << 23 | 7 << 18 | 0xa358, // MVK .L1 7,A3
    ]);
    fixture(&program, |c, bus| {
        c.set_register(32, 24).unwrap();
        for _ in 0..100 {
            c.step(bus).unwrap();
            if c.register(3) == Some(7) {
                assert_eq!(c.register(1), Some(24));
                assert_eq!(c.cycles, 46);
                return;
            }
        }
        panic!("logical loop body did not complete");
    });
}

#[test]
fn reverse_sub_s_preserves_operand_order_and_crosses_src2() {
    // TI p.529's dedicated src2-src1 encoding, with E1 writeback.
    for side in [0, 1] {
        for cross in [0, 1] {
            fixture(
                &[alu(0xd70 | side << 1 | cross << 12, 4, 1, 2)],
                |c, bus| {
                    let bank = side as u8 * 32;
                    c.set_register(bank + 1, 11).unwrap();
                    c.set_register((bank ^ (cross as u8 * 32)) + 2, 3).unwrap();
                    step(c, bus, 1);
                    assert_eq!(c.register(bank + 4), Some(0xfffffff8));
                },
            );
        }
    }
}

#[test]
fn loop_irqs_wait_through_ineligible_phases_and_restart_long_kernels() {
    for iterations in [0, 32] {
        let mut program = [0; 128];
        program[..11].copy_from_slice(&[
            1 << 23 | 1 << 18 | 0x3a2,  // MVC B1,CSR
            4 << 23 | 2 << 18 | 0x3a2,  // MVC B2,IER
            5 << 23 | 3 << 18 | 0x3a2,  // MVC B3,ISTP
            (ILC as u32) << 23 | 0x3a2, // MVC B0,ILC
            2 << 13,
            0x3a001, // SPLOOPD 1 || MVC B0,ILC (suppressed on restart)
            (ILC as u32) << 23 | 0x3a2,
            3 << 13,           // NOP 4
            8 << 22 | 0x34001, // SPKERNEL 4,0 || ADD .L1 1,A1,A1
            alu(0x58, 1, 1, 1),
            3 << 23 | 7 << 18 | 0xa358,
        ]);
        program[32] = 0;
        program[33] = 0x001800e2; // B IRP
        program[34] = 4 << 13; // NOP 5
        fixture(&program, |c, bus| {
            for (r, value) in [(32, iterations), (33, 1), (34, 18), (35, CODE)] {
                c.set_register(r, value).unwrap();
            }
            step(c, bus, 6);
            bus.intc.set_level(63, true).unwrap();
            bus.store(0x01800104, 4, 63).unwrap();
            let mut interrupts = 0;
            for _ in 0..200 {
                c.step(bus).unwrap();
                if c.pc == CODE + 132 {
                    interrupts += 1;
                    if iterations != 0 {
                        assert_eq!(c.control(IRP), Some(CODE + 20));
                        assert_ne!(c.control(27).unwrap() & (1 << 14), 0);
                    }
                    assert_eq!(c.control(TSR).unwrap() & (1 << 14), 0);
                }
                if c.register(3) == Some(7) && interrupts != 0 {
                    assert_eq!(interrupts, 1);
                    assert_eq!(c.register(1), Some(iterations + 4));
                    assert_eq!(c.control(TSR).unwrap() & (1 << 14), 0);
                    return;
                }
            }
            panic!("pending loop interrupt did not return and finish");
        });
    }
}

#[test]
fn interrupted_pipeline_copy_preserves_setup_and_all_iterations() {
    // A complete load/move/store pipeline; ISR uses its own loop buffer and
    // saves/restores ILC in guest registers. No hidden host context stack.
    let mut program = [0; 128];
    program[..16].copy_from_slice(&[
        1 << 23 | 0x3a2, // MVC B0,CSR
        4 << 23 | 1 << 18 | 0x3a2,
        5 << 23 | 2 << 18 | 0x3a2,
        (ILC as u32) << 23 | 3 << 18 | 0x3a2,
        2 << 13,
        0x38001, // SPLOOP 1 || ADD .L1 1,A6,A6 (once only)
        alu(0x58, 6, 1, 6),
        1 << 20 | 0x30001, // SPMASK S1 || MVK 7,A7 (once only)
        mvk(7, 7, 0),
        memory(0x64, 2, 4, 1, 11, 0, 0),
        3 << 13,
        alu(0x105a, 2, 0, 2),
        56 << 22 | 0x34001, // SPKERNEL 7,0 || STW B2,*B4++
        memory(0x74, 2, 4, 1, 11, 1, 1),
        alu(0x58, 8, 1, 8), // post-kernel must wait until final return
        0,
    ]);
    program[32..43].copy_from_slice(&[
        20 << 23 | (ILC as u32) << 18 | 0x3e2, // MVC ILC,B20
        (ILC as u32) << 23 | 5 << 18 | 0x3a2,  // MVC B5,ILC (3)
        2 << 13,
        0x38000,
        1 << 13,
        16 << 22 | 0x34001, // SPKERNEL 2,0 || ADD .L1 1,A12,A12
        alu(0x58, 12, 1, 12),
        (ILC as u32) << 23 | 20 << 18 | 0x3a2,
        2 << 13,
        0x001800e2,
        4 << 13,
    ]);
    fixture(&program, |c, b| {
        for (r, v) in [
            (32, 1),
            (33, 18),
            (34, CODE),
            (35, 64),
            (37, 3),
            (4, DATA),
            (36, DATA + 512),
        ] {
            c.set_register(r, v).unwrap();
        }
        for i in 0..64 {
            b.store(DATA + i * 4, 4, (i * 17 + 3) as u64).unwrap();
        }
        b.store(0x01800104, 4, 63).unwrap();
        let mut injected = false;
        let mut entered = false;
        for _ in 0..400 {
            if !injected && c.cycles >= 30 {
                b.intc.set_level(63, true).unwrap();
                injected = true;
            }
            c.step(b).unwrap();
            entered |= c.pc == CODE + 132;
            if c.register(8) == Some(1) {
                break;
            }
        }
        step(c, b, 3); // retire the final issued store
        assert!(entered);
        assert_eq!(c.register(8), Some(1));
        assert_eq!(c.register(6), Some(1));
        assert_eq!(c.register(12), Some(3));
        assert_eq!(c.register(4), Some(DATA + 256));
        assert_eq!(c.register(36), Some(DATA + 768));
        for i in 0..64 {
            assert_eq!(b.load(DATA + 512 + i * 4, 4).unwrap(), (i * 17 + 3) as u64);
        }
    });
}

#[test]
fn subc_unsigned_borrow_and_shift_write_in_e1() {
    for side in [0, 1] {
        for cross in [0, 1] {
            for (lhs, rhs, expected) in [
                (5, 9, 10),
                (20, 9, 23),
                (9, 9, 1),
                (0, u32::MAX, 0),
                (u32::MAX, 0, u32::MAX),
                (0x80000000, 1, u32::MAX),
                (1, 0x80000000, 2),
            ] {
                fixture(
                    &[alu(0x978 | side << 1 | cross << 12, 4, 1, 2)],
                    |c, bus| {
                        let bank = side as u8 * 32;
                        c.set_register(bank + 1, lhs).unwrap();
                        c.set_register((bank ^ (cross as u8 * 32)) + 2, rhs)
                            .unwrap();
                        let csr = c.control(CSR);
                        step(c, bus, 1);
                        assert_eq!(c.register(bank + 4), Some(expected));
                        assert_eq!(c.control(CSR), csr);
                    },
                );
            }
        }
    }
}

#[test]
fn decode_cache_rechecks_writes_aliases_headers_and_opaque_access() {
    fixture(&[mvk(1, 3, 0), 0, 0, 0, 0, 0, 0, 0], |c, b| {
        c.step(b).unwrap();
        assert_eq!(c.register(1), Some(3));
        b.store(CODE + 0x11000000, 4, mvk(1, 9, 0) as u64).unwrap();
        c.pc = CODE;
        c.step(b).unwrap();
        assert_eq!(c.register(1), Some(9));
        c.pc = CODE + 1;
        assert_eq!(
            c.step(b).unwrap_err().kind,
            FaultKind::Decode(c674x::DecodeError::NotInstruction)
        );
        // Change only the compact header: a cached 32-bit slot can no longer
        // be used under the new framing.
        b.store(CODE + 28, 4, 0xe0000001).unwrap();
        let mut fresh = Cpu::<16>::new(CODE);
        assert_eq!(
            fresh.step(b).unwrap_err().kind,
            FaultKind::Decode(c674x::DecodeError::InvalidHeader)
        );
    });
    fixture(&[0; 8], |c, b| {
        c.step(b).unwrap();
        c.pc = CODE;
        b.exclude(c674x::machine::Range {
            start: CODE,
            end: CODE + 32,
        })
        .unwrap();
        assert!(matches!(
            c.step(b).unwrap_err().kind,
            FaultKind::Bus(BusError::Opaque(_))
        ));
    });
}

#[test]
fn nested_irq_handlers_save_their_own_loop_and_return_context() {
    fn read(cr: usize, d: u32) -> u32 {
        d << 23 | (cr as u32) << 18 | 0x3e2
    }
    fn write(cr: usize, r: u32) -> u32 {
        (cr as u32) << 23 | r << 18 | 0x3a2
    }
    let mut program = [0; 256];
    program[..10].copy_from_slice(&[
        write(CSR, 0),
        write(IER, 1),
        write(ISTP, 2),
        write(ILC, 3),
        2 << 13,
        0x38000,
        1 << 13,
        16 << 22 | 0x34001,
        alu(0x58, 1, 1, 1),
        alu(0x58, 8, 1, 8),
    ]);
    program[32] = 32 << 16 | 5 << 13 | 0x120; // INT4 -> CODE+256
    program[40] = 88 << 16 | 5 << 13 | 0x120; // INT5 -> CODE+512
    program[64..82].copy_from_slice(&[
        read(ILC, 20),
        read(27, 21),
        read(IRP, 22),
        read(CSR, 23),
        write(CSR, 6),
        write(ILC, 5),
        2 << 13,
        0x38000,
        1 << 13,
        16 << 22 | 0x34001,
        alu(0x58, 12, 1, 12),
        write(CSR, 7),
        write(ILC, 20),
        write(27, 21),
        write(IRP, 22),
        write(CSR, 23),
        0x001800e2,
        4 << 13,
    ]);
    program[128..144].copy_from_slice(&[
        read(ILC, 24),
        read(27, 25),
        read(IRP, 26),
        read(CSR, 27),
        write(ILC, 4),
        2 << 13,
        0x38000,
        1 << 13,
        16 << 22 | 0x34001,
        alu(0x58, 13, 1, 13),
        write(ILC, 24),
        write(27, 25),
        write(IRP, 26),
        write(CSR, 27),
        0x001800e2,
        4 << 13,
    ]);
    fixture(&program, |c, b| {
        for (r, v) in [
            (32, 1),
            (33, 0x32),
            (34, CODE),
            (35, 64),
            (36, 3),
            (37, 64),
            (38, 3),
            (39, 0),
        ] {
            c.set_register(r, v).unwrap();
        }
        b.store(0x01800104, 4, 63 | 62 << 8).unwrap();
        let (mut outer, mut inner) = (false, false);
        for _ in 0..600 {
            if !outer && c.register(1).unwrap() >= 8 {
                b.intc.set_level(63, true).unwrap();
                outer = true;
            }
            if !inner && c.register(12).unwrap() >= 8 {
                b.intc.set_level(62, true).unwrap();
                inner = true;
            }
            c.step(b).unwrap();
            if c.register(8) == Some(1) {
                break;
            }
        }
        assert!(outer && inner);
        assert_eq!(c.register(8), Some(1));
        assert_eq!(c.register(1), Some(64));
        assert_eq!(c.register(12), Some(64));
        assert_eq!(c.register(13), Some(3));
        assert_ne!(c.register(53).unwrap() & (1 << 14), 0); // saved outer ITSR
        assert_ne!(c.register(57).unwrap() & (1 << 14), 0); // saved inner ITSR
        assert_eq!(c.control(TSR).unwrap() & ((1 << 14) | (1 << 9)), 0);
    });
}

#[test]
fn irq_is_blocked_in_the_two_cycles_before_sploop() {
    for distance in 0..=3 {
        let mut program = [0; 64];
        program[..5].copy_from_slice(&[
            1 << 23 | 0x3a2,
            4 << 23 | 1 << 18 | 0x3a2,
            5 << 23 | 2 << 18 | 0x3a2,
            (ILC as u32) << 23 | 3 << 18 | 0x3a2,
            2 << 13,
        ]);
        program[10..14].copy_from_slice(&[
            0x38000,
            1 << 13,
            16 << 22 | 0x34001,
            alu(0x58, 1, 1, 1),
        ]);
        program[32] = 0;
        program[33] = 0x001800e2;
        program[34] = 4 << 13;
        fixture(&program, |c, b| {
            for (r, v) in [(32, 1), (33, 18), (34, CODE), (35, 64)] {
                c.set_register(r, v).unwrap();
            }
            step(c, b, 5);
            b.store(0x01800104, 4, 63).unwrap();
            b.intc.set_level(63, true).unwrap();
            c.pc = CODE + 16; // NOP 3 latches the interrupt without another issue
            c.step(b).unwrap();
            assert_ne!(c.control(IFR).unwrap() & 16, 0);
            c.pc = CODE + (10 - distance) * 4;
            for _ in 0..100 {
                c.step(b).unwrap();
                if c.pc == CODE + 132 {
                    if distance <= 2 {
                        assert_eq!(c.control(IRP), Some(CODE + 40));
                        assert_ne!(c.control(27).unwrap() & (1 << 14), 0);
                    } else {
                        assert_eq!(c.control(IRP), Some(CODE + 28));
                        assert_eq!(c.control(27).unwrap() & (1 << 14), 0);
                    }
                    return;
                }
            }
            panic!("IRQ did not vector");
        });
    }
}

#[test]
fn mpy32_low_and_pair_capture_cross_operands_and_retire_at_e4() {
    for op in [0x800, 0xa00] {
        for (a, b) in [(i32::MIN, i32::MIN), (-1234567, 7654321), (i32::MAX, -1)] {
            fixture(&[alu(op | 0x1000, 4, 1, 2), 0, 0, 0], |c, bus| {
                c.set_register(1, a as u32).unwrap();
                c.set_register(34, b as u32).unwrap();
                step(c, bus, 1);
                c.set_register(1, 0).unwrap();
                c.set_register(34, 0).unwrap();
                step(c, bus, 2);
                assert_eq!(c.register(4), Some(0));
                step(c, bus, 1);
                let product = a as i64 * b as i64;
                assert_eq!(c.register(4), Some(product as u32));
                assert_eq!(
                    c.register(5),
                    Some(if op == 0xa00 {
                        (product >> 32) as u32
                    } else {
                        0
                    })
                );
            });
        }
    }
}

#[test]
fn rsqrsp_accuracy_exponent_exceptions_and_cross_path() {
    for bits in [
        0, 0x80000000, 1, 0x80000001, 0xbf800000, 0x7f800000, 0xff800000, 0x7f800001, 0x7fc00000,
    ] {
        fixture(&[alu(0xfa0 | 0x1000, 4, 0, 2)], |c, bus| {
            c.set_register(34, bits).unwrap();
            step(c, bus, 1);
            let (want, flags) = match bits {
                0 => (0x7f800000, 1024 | 32),
                0x80000000 => (0xff800000, 1024 | 32),
                1 => (0x7f800000, 1024 | 128 | 8),
                0x80000001 => (0xff800000, 1024 | 128 | 8),
                0x7f800000 => (0, 0),
                0x7f800001 => (0x7fffffff, 16 | 2),
                0x7fc00000 => (0x7fffffff, 2),
                _ => (0x7fffffff, 16),
            };
            assert_eq!(c.register(4), Some(want));
            assert_eq!(c.control(FAUCR).unwrap() & 0xffff, flags);
        });
    }
    // Independent host arithmetic oracle over every normal exponent and
    // representative mantissas. Exact powers catch normalization boundaries.
    for exp in 1..255 {
        for frac in [0, 1, 0x123456, 0x7fffff] {
            let bits = exp << 23 | frac;
            fixture(&[alu(0xfa0, 4, 0, 2)], |c, bus| {
                c.set_register(2, bits).unwrap();
                step(c, bus, 1);
                let got = f32::from_bits(c.register(4).unwrap()) as f64;
                let want = 1.0 / (f32::from_bits(bits) as f64).sqrt();
                assert!((got / want - 1.0).abs() < 1.0 / 256.);
                assert_eq!(got.log2().floor(), want.log2().floor());
            });
        }
    }
}

#[test]
fn floating_subtract_l_crosses_first_source_s_reverses_encoded_order() {
    // .L2X A1,B2,B4 and .S2X A1,B2,B4 have different encodings.
    for (op, a, b) in [(0x2b8 | 0x1002, 1, 2), (0xeb8 | 0x1002, 2, 1)] {
        fixture(&[alu(op, 4, a, b), 0, 0, 0], |c, bus| {
            c.set_register(1, 9f32.to_bits()).unwrap();
            c.set_register(34, 2f32.to_bits()).unwrap();
            c.set_register(33, (-5f32).to_bits()).unwrap();
            c.set_register(2, 17f32.to_bits()).unwrap();
            step(c, bus, 4);
            assert_eq!(c.register(36), Some(7f32.to_bits()));
        });
    }
    for (op, a, b) in [(0x3b8 | 0x1002, 0, 2), (0xef8 | 0x1002, 2, 0)] {
        fixture(&[alu(op, 4, a, b), 0, 0, 0, 0, 0, 0], |c, bus| {
            for (reg, value) in [(0, 9f64), (34, 2f64), (32, -5f64), (2, 17f64)] {
                c.set_register(reg, value.to_bits() as u32).unwrap();
                c.set_register(reg + 1, (value.to_bits() >> 32) as u32)
                    .unwrap();
            }
            step(c, bus, 7);
            let bits = c.register(36).unwrap() as u64 | ((c.register(37).unwrap() as u64) << 32);
            assert_eq!(bits, 7f64.to_bits());
        });
    }
}
