//! Synthetic inputs selected from opcode definitions, never from firmware.
use c55x::{Address, DecodeError, Flow, Qualifier, decode, decode_packet};

#[test]
fn return_and_repeat_are_distinct() {
    // SPRU374G pp. 5-377, 5-381, 5-389, including unspecified high bits.
    for high in 0..32 {
        for e in 0..=1 {
            for (low, name) in [(0, "RPT"), (4, "RET"), (5, "RETI")] {
                let i = decode(&[0x48 | e, high << 3 | low]).unwrap();
                assert_eq!(i.mnemonic().as_str(), name);
                assert_eq!(i.parallel, e == 1);
            }
        }
    }
    assert_eq!(
        decode(&[0x48, 4]).unwrap().control_flow(0),
        Flow::Return {
            conditional: false,
            interrupt: false
        }
    );
    assert_eq!(
        decode(&[0x48, 5]).unwrap().control_flow(0),
        Flow::Return {
            conditional: false,
            interrupt: true
        }
    );
}

#[test]
fn address_extensions_follow_the_base_opcode() {
    // SPRU374G table 6-2; immediate data and address are separate fields.
    let i = decode(&[0xfb, 0x31, 0x12, 0x34, 0x23, 0x45, 0x67]).unwrap();
    assert_eq!(i.len, 7); // SPRU371F section 1.2.2, table 1-1.
    assert_eq!(i.field("KKKKKKKKKKKKKKKK", 0).unwrap().value, 0x1234);
    assert_eq!(i.address(), Some(Address::Absolute23(0x234567)));
    for (mode, address) in [
        (0x11, Address::Absolute16(0x1234)),
        (0x51, Address::Port16(0x1234)),
        (
            0xcd,
            Address::Auxiliary {
                register: 6,
                mode: 0xd,
                displacement: Some(0x1234),
            },
        ),
        (
            0xf1,
            Address::Coefficient {
                mode: 0xf1,
                displacement: Some(0x1234),
            },
        ),
    ] {
        let i = decode(&[0xa5, mode, 0x12, 0x34]).unwrap();
        assert_eq!(i.address(), Some(address));
        assert_eq!(i.len, 4);
        assert_eq!(i.field("FDDD", 0).unwrap().value, 5);
    }
    let i = decode(&[0xa8, 0x6f, 0xff, 0xfb]).unwrap();
    assert_eq!(
        i.address(),
        Some(Address::Auxiliary {
            register: 3,
            mode: 0xf,
            displacement: Some(-5)
        })
    );
}

#[test]
fn all_lengths_and_short_inputs() {
    let cases: &[&[u8]] = &[
        &[0x20],
        &[0x22, 0x98], // Unspecified lookahead is deliberately absent.
        &[0x06, 0x12, 0x34],
        &[0x6a, 0x12, 0x34, 0x56],
        &[0x68, 0x64, 0x12, 0x34, 0x56],
        &[0xec, 0x31, 0x8e, 0x12, 0x34, 0x56],
        &[0xfb, 0x31, 0x12, 0x34, 0x23, 0x45, 0x67],
    ];
    for (n, bytes) in cases.iter().enumerate() {
        assert_eq!(decode(bytes).unwrap().len as usize, n + 1);
        for end in 0..bytes.len() {
            assert!(matches!(
                decode(&bytes[..end]),
                Err(DecodeError::Truncated { .. })
            ));
        }
    }
    assert_eq!(decode(&[0xff, 0xff, 0xff, 0xff]), Err(DecodeError::Unknown));
}

#[test]
fn qualifiers_are_postfix_not_separate_instructions() {
    // SPRU374G pp. 5-149, 5-161, 5-237, 5-363.
    for (byte, qualifier) in [
        (0x98, Qualifier::MemoryMapped),
        (0x99, Qualifier::ReadPort),
        (0x9a, Qualifier::WritePort),
        (0x9c, Qualifier::Linear),
        (0x9d, Qualifier::Circular),
    ] {
        assert_eq!(decode(&[byte]), Err(DecodeError::StandaloneQualifier));
        let i = decode(&[0xa0, 0x22, byte, 0x20]).unwrap();
        assert_eq!(i.len, 3);
        assert_eq!(i.qualifier, qualifier);
    }
}

#[test]
fn signed_relative_and_absolute_program_addresses() {
    // Relative displacements use the PC following the encoded instruction.
    for (bytes, pc, target) in [
        (&[0x06, 0xff, 0xfc][..], 0x100, 0xff),
        (&[0x06, 0xff, 0xfc][..], 2, 1),
        (&[0x06, 0xff, 0xfc][..], 0, 0xff_ffff),
        (&[0x4a, 0x7f][..], 0x100, 0x101),
        (&[0x64, 0x64][..], 0x100, 0x10a), // l4 is unsigned.
        (&[0x67, 0xe4][..], 0x100, 0x111),
        (&[0x63, 0xe4][..], 0x100, 0x109),
        (&[0x6a, 0xab, 0xcd, 0xef][..], 0, 0xab_cdef),
        (&[0x68, 0x64, 0xab, 0xcd, 0xef][..], 0, 0xab_cdef),
    ] {
        assert!(
            matches!(decode(bytes).unwrap().control_flow(pc), Flow::Branch { target: Some(t), .. } if t == target)
        );
    }
    assert_eq!(
        decode(&[0x92, 2]).unwrap().control_flow(0),
        Flow::Branch {
            target: None,
            conditional: false,
            call: true
        }
    );
}

#[test]
fn suffix_bits_and_operand_fields() {
    // SPRU374G table 6-2 and the CMP, MPY, MOV40 forms.
    assert_eq!(
        decode(&[0x12, 0x04, 0x24]).unwrap().mnemonic().as_str(),
        "CMPU"
    );
    assert_eq!(decode(&[0x54, 0x77]).unwrap().mnemonic().as_str(), "MPYR");
    assert_eq!(
        decode(&[0xed, 0x03, 0x89]).unwrap().mnemonic().as_str(),
        "MOV40"
    );
    let i = decode(&[0x10, 0x97, 0x3f]).unwrap();
    assert_eq!(i.field("DD", 0).unwrap().value, 2);
    assert_eq!(i.field("SS", 0).unwrap().value, 1);
    assert_eq!(i.field("SHIFTW", 0).unwrap().value, 63);
    // The specific XAR form takes precedence over the table's broad pair(TAx)
    // x-bit form. A mnemonic-only comparison would miss this distinction.
    assert_eq!(
        decode(&[0xed, 0x03, 0x8f]).unwrap().form.syntax(),
        "MOV dbl(Lmem), XAdst"
    );
}

#[test]
fn parallel_pair_framing_and_failures() {
    // E belongs to the second instruction. NOP may be paired (SPRU374G ch. 2).
    let packet = decode_packet(&[0xa0, 0x01, 0x23, 0x95, 0x20]).unwrap();
    assert_eq!(packet.len, 4);
    assert_eq!(packet.first.mnemonic().as_str(), "MOV");
    assert_eq!(packet.second.unwrap().mnemonic().as_str(), "MOV");
    assert_eq!(decode_packet(&[0x21]), Err(DecodeError::OrphanParallel));
    assert_eq!(
        decode_packet(&[0x20, 0x23]),
        Err(DecodeError::Truncated { needed: 3 })
    );
    assert_eq!(
        decode_packet(&[0x68, 0x64, 0x12, 0x34, 0x56, 0x21]),
        Err(DecodeError::InvalidParallel)
    );
    assert_eq!(
        decode_packet(&[0xa0, 0x31, 0x12, 0x34, 0x56, 0x23, 0x95]),
        Err(DecodeError::InvalidParallel)
    );
    // C5517 v3.x has an eight-byte decode window (SWPU073E 1.2.2).
    assert_eq!(
        decode_packet(&[0x6a, 0x12, 0x34, 0x56, 0x11, 0x97, 0])
            .unwrap()
            .len,
        7
    );
    assert_eq!(
        decode_packet(&[0x94, 0, 0x21]),
        Err(DecodeError::InvalidParallel)
    );
    assert_eq!(decode_packet(&[0x20, 0xff]).unwrap().len, 1);
}

#[test]
fn arbitrary_inputs_never_panic_or_claim_unavailable_bytes() {
    let mut seed = 0x55_17_37_4fu32;
    for _ in 0..25_000 {
        let mut bytes = [0; 12];
        for byte in &mut bytes {
            seed ^= seed << 13;
            seed ^= seed >> 17;
            seed ^= seed << 5;
            *byte = seed as u8;
        }
        let length = (seed as usize) % (bytes.len() + 1);
        if let Ok(i) = decode(&bytes[..length]) {
            assert!((1..=7).contains(&i.len));
            assert!(i.len as usize <= length);
            assert!(!i.mnemonic().as_str().is_empty());
            for field in i.fields() {
                assert!(field.width <= 32);
            }
        }
        if let Ok(packet) = decode_packet(&bytes[..length]) {
            assert!(packet.len as usize <= length);
            assert!(packet.second.is_none() || packet.len <= 8);
        }
    }
}

#[test]
fn relative_branch_uses_the_end_of_a_parallel_packet() {
    // A synthetic B L7 followed by an E-bit NOP. The displacement is zero,
    // so the target is the following packet, including the companion byte.
    let packet = decode_packet(&[0x4a, 0, 0x21, 0x48, 4]).unwrap();
    assert_eq!(packet.len, 3);
    let adjusted_start = 0x200 + u32::from(packet.len - packet.first.len);
    assert!(matches!(
        packet.first.control_flow(adjusted_start),
        Flow::Branch {
            target: Some(0x203),
            ..
        }
    ));
}
