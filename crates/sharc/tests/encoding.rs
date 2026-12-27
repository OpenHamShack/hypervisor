//! Synthetic encodings assembled from ADI's field diagrams. No radio bytes,
//! compiler listings or firmware-derived expected operands are test fixtures.
use sharc::compute::{Compute, Unit};
use sharc::{
    Address, ByteOrder, Condition, DecodeError, Flow, Mode, Space, Target, decode, decode_word,
};

fn visa_bytes(word: u64, len: usize) -> Vec<u8> {
    (0..len / 2)
        .flat_map(|n| ((word >> (32 - n * 16)) as u16).to_le_bytes())
        .collect()
}
fn insn(word: u64, mode: Mode) -> sharc::Instruction {
    decode_word(word, mode).unwrap()
}

#[test]
fn documented_format_inventory_in_both_address_spaces() {
    // Each major ISA format, with deliberately small synthetic operands.
    let cases = [
        (0x20, 1),
        (0x01, 2),
        (0x40, 3),
        (0x60, 4),
        (0x70, 5),
        (0x80, 6),
        (0x02, 6),
        (0x04, 7),
        (0x06, 8),
        (0x07, 8),
        (0x08, 9),
        (0x09, 9),
        (0xc0, 10),
        (0xe0, 10),
        (0x0a, 11),
        (0x0b, 11),
        (0x0c, 12),
        (0x0d, 12),
        (0x0e, 13),
        (0x10, 14),
        (0xa0, 15),
        (0x90, 16),
        (0x0f, 17),
        (0x14, 18),
        (0x16, 19),
        (0x17, 20),
        (0, 21),
    ];
    for (prefix, number) in cases {
        let word = (prefix as u64) << 40;
        let i = insn(word, Mode::Isa);
        assert_eq!(
            (i.format.number, i.format.bits, i.pc_units()),
            (number, 48, 1)
        );
        if number != 10 {
            let i = insn(word, Mode::Visa);
            assert_eq!(
                (i.format.number, i.format.bits, i.pc_units()),
                (number, 48, 3)
            );
        }
    }
    assert_eq!(insn(1 << 39, Mode::Isa).format.number, 22);
    assert_eq!(insn(1 << 38, Mode::Isa).format.number, 22);
    for word in [0x180400000000, 0x184400000000, 0x190000000000] {
        assert_eq!(insn(word, Mode::Isa).format.number, 25);
    }
}

#[test]
fn every_short_format_and_isa_visa_collision() {
    for (prefix, number) in [
        (0x20u64, 1),
        (0x40, 3),
        (0x60, 4),
        (0x70, 5),
        (0x04, 7),
        (0x08, 9),
        (0x09, 9),
    ] {
        let word = (prefix << 40) | (0x3f << 16);
        let short = insn(word, Mode::Visa);
        assert_eq!((short.format.number, short.format.bits), (number, 32));
        assert!(short.computation().is_none());
        assert_eq!(insn(word, Mode::Isa).byte_len(), 6);
    }
    for (word, number, width) in [
        ((1 << 40) | (1 << 39), 2, 32),
        (0xc000u64 << 32, 2, 16),
        ((0x90 << 40) | (1 << 36), 3, 16),
        ((0x0a << 40) | (1 << 39), 11, 16),
        ((0x0b << 40) | (1 << 39), 11, 16),
        ((0x90 << 40) | (2 << 34), 15, 32),
        ((0x90 << 40) | (1 << 34), 16, 32),
        ((0x0f << 40) | (1 << 39), 17, 32),
        (1 << 32, 21, 16),
        ((1 << 39) | (1 << 32), 22, 16),
        ((1 << 38) | (1 << 32), 22, 16),
        (0x1901 << 32, 25, 16),
    ] {
        let i = insn(word, Mode::Visa);
        assert_eq!((i.format.number, i.format.bits), (number, width));
    }
    assert_eq!(insn(0xc00000000000, Mode::Isa).format.number, 10);
    assert_eq!(insn(0xc00000000000, Mode::Visa).format.number, 2);
    assert_eq!(
        decode_word(0xd00000000000, Mode::Visa),
        Err(DecodeError::Unknown)
    );
    assert_eq!(
        decode_word(1 << 48, Mode::Isa),
        Err(DecodeError::OutsideWord)
    );
}

#[test]
fn byte_order_truncation_and_fetch_buffer_boundaries() {
    let word: u64 = (0x0f << 40) | (7 << 32) | 0x12345678;
    let le = word.to_le_bytes();
    let be = word.to_be_bytes();
    assert_eq!(
        decode(&le[..6], Mode::Isa, ByteOrder::Little)
            .unwrap()
            .word(),
        word
    );
    assert_eq!(
        decode(&be[2..], Mode::Isa, ByteOrder::Big).unwrap().word(),
        word
    );
    for len in 0..6 {
        assert_eq!(
            decode(&le[..len], Mode::Isa, ByteOrder::Little),
            Err(DecodeError::Truncated { needed: 6 })
        );
    }
    for (word, width) in [
        (word, 6),
        ((0x0f80 << 32) | (0x1357 << 16), 4),
        (0xc102 << 32, 2),
    ] {
        let bytes = visa_bytes(word, width);
        for len in 0..width {
            assert!(matches!(
                decode(&bytes[..len], Mode::Visa, ByteOrder::Little),
                Err(DecodeError::Truncated { .. })
            ));
        }
        let i = decode(&bytes, Mode::Visa, ByteOrder::Little).unwrap();
        assert_eq!(i.byte_len(), width);
        let big: Vec<_> = bytes.chunks_exact(2).flat_map(|b| [b[1], b[0]]).collect();
        assert_eq!(decode(&big, Mode::Visa, ByteOrder::Big), Ok(i));
        // Next instruction bits are ignored, not included in the result.
        let mut extended = bytes;
        extended.extend_from_slice(&[0xff; 6]);
        assert_eq!(decode(&extended, Mode::Visa, ByteOrder::Little), Ok(i));
    }
    assert_eq!(
        decode(&[0, 0x20], Mode::Visa, ByteOrder::Little),
        Err(DecodeError::Truncated { needed: 4 })
    );
}

#[test]
fn targets_conditions_and_delay_slots_use_pc_units() {
    let call = insn(
        (7 << 40) | (1 << 39) | (31 << 33) | (1 << 26) | 0xfffff9,
        Mode::Visa,
    );
    assert_eq!(
        call.flow(),
        Flow::Branch {
            target: Target::Relative(-7),
            call: true,
            condition: Condition::TRUE,
            delay_slots: 2
        }
    );
    assert_eq!(Target::Relative(-7).resolve(0x100), Some(0xf9));
    assert_eq!(Target::Relative(-1).resolve(0), Some(u32::MAX));
    let relative = insn((9 << 40) | (16 << 33) | (0x20 << 27), Mode::Isa);
    assert!(matches!(
        relative.flow(),
        Flow::Branch {
            target: Target::Relative(-32),
            condition: Condition(16),
            ..
        }
    ));
    let indirect = insn((8 << 40) | (5 << 30) | (2 << 27), Mode::Isa);
    assert!(matches!(
        indirect.flow(),
        Flow::Branch {
            target: Target::Indirect {
                index: 13,
                modifier: 10
            },
            ..
        }
    ));
    let ret = insn(
        (0x0b << 40) | (1 << 39) | (1 << 38) | (31 << 33),
        Mode::Visa,
    );
    assert_eq!(
        ret.flow(),
        Flow::Return {
            interrupt: true,
            condition: Condition::TRUE,
            delay_slots: 2
        }
    );
    assert_eq!(
        insn((0x0e << 40) | 0x7fffff, Mode::Isa).flow(),
        Flow::Loop {
            end: Target::Relative(0x7fffff)
        }
    );
    assert_eq!(
        insn((0x0e << 40) | 0x800000, Mode::Visa).flow(),
        Flow::Loop {
            end: Target::Relative(-0x800000)
        }
    );
    assert!(matches!(
        insn(0x184400000001, Mode::Visa).flow(),
        Flow::Branch {
            target: Target::Relative(1),
            delay_slots: 2,
            ..
        }
    ));
}

#[test]
fn parallel_accesses_and_immediate_offsets() {
    let dual = insn(
        (0x20 << 40)
            | (1 << 44)
            | (3 << 41)
            | (4 << 38)
            | (6 << 33)
            | (5 << 30)
            | (2 << 27)
            | (7 << 23),
        Mode::Isa,
    );
    let [Some(dm), Some(pm)] = dual.memory_accesses() else {
        panic!()
    };
    assert_eq!(
        (dm.space, dm.write, dm.register),
        (Space::Dm, true, Some(6))
    );
    assert_eq!(
        dm.address,
        Address::Register {
            index: 3,
            modifier: 4,
            post_modify: true
        }
    );
    assert_eq!(
        pm.address,
        Address::Register {
            index: 13,
            modifier: 10,
            post_modify: true
        }
    );
    let offset = insn(
        (0x90 << 40) | (3 << 41) | (1 << 40) | (1 << 37) | (2 << 34) | (5 << 23) | (0x7e << 16),
        Mode::Visa,
    );
    let access = offset.memory_accesses()[0].unwrap();
    assert_eq!(
        access.address,
        Address::Offset {
            index: 11,
            offset: -2,
            post_modify: false
        }
    );
    assert_eq!(
        (access.space, access.write, access.register),
        (Space::Pm, true, Some(5))
    );
    let direct = insn(
        (0x10 << 40) | (1 << 40) | (1 << 39) | (0x12 << 32) | 0x4321,
        Mode::Isa,
    );
    let access = direct.memory_accesses()[0].unwrap();
    assert_eq!(
        (
            access.address,
            access.write,
            access.long_word,
            access.register
        ),
        (Address::Direct(0x4321), true, true, Some(0x12))
    );
    assert_eq!(insn(2 << 40, Mode::Isa).memory_accesses(), [None, None]);
    assert!(insn(0x80 << 40, Mode::Isa).memory_accesses()[0].is_some());
}

#[test]
fn compute_subfields_and_short_alu_registers() {
    let bits = (0x81 << 12) | (3 << 8) | (4 << 4) | 5;
    assert_eq!(
        Compute::full(bits),
        Compute::Single {
            unit: Unit::Alu,
            opcode: 0x81,
            result: 3,
            x: 4,
            y: 5
        }
    );
    assert_eq!(
        Compute::full((0x07 << 16) | (2 << 12) | (3 << 8) | 0x45),
        Compute::DualAlu {
            float: false,
            subtract: 2,
            add: 3,
            x: 4,
            y: 5
        }
    );
    for opcode in 0..16 {
        let word = (0xc000u64 | (opcode << 8) | 0x45) << 32;
        assert_eq!(
            insn(word, Mode::Visa).computation(),
            Some(Compute::Short {
                opcode: opcode as u8,
                result: 4,
                input: 5
            })
        );
    }
    assert!(matches!(
        Compute::full(0x60_0000),
        Compute::MultiplyDualAlu {
            float: false,
            mx: 0,
            my: 4,
            ax: 8,
            ay: 12,
            ..
        }
    ));
    assert!(matches!(
        Compute::full(0x7f_0000),
        Compute::MultiplyDualAlu {
            float: true,
            subtract: 15,
            ..
        }
    ));
    assert!(matches!(
        Compute::full(0x58_0000),
        Compute::MultiplyAlu { opcode: 24, .. }
    ));
    assert!(matches!(
        Compute::full(0x40_1234),
        Compute::MrTransfer { encoded: 0x1234 }
    ));
    assert_eq!(
        insn((0x0f80 << 32) | (0xabcd << 16), Mode::Visa).immediate_load(),
        Some((0, 0xabcd, 16))
    );
}

#[test]
fn all_first_short_words_are_bounded_and_truncation_is_monotonic() {
    for first in 0u16..=u16::MAX {
        let pair = first.to_le_bytes();
        let bytes = [pair[0], pair[1], 0, 0, 0, 0];
        if let Ok(i) = decode(&bytes, Mode::Visa, ByteOrder::Little) {
            assert!([2, 4, 6].contains(&i.byte_len()));
            assert_eq!(
                decode(&bytes[..i.byte_len()], Mode::Visa, ByteOrder::Little),
                Ok(i)
            );
            for len in 0..i.byte_len() {
                assert!(matches!(
                    decode(&bytes[..len], Mode::Visa, ByteOrder::Little),
                    Err(DecodeError::Truncated { .. })
                ));
            }
        }
    }
}
