//! Synthetic encodings assembled from SPRUFE8B diagrams, never radio bytes.
use c674x::*;
fn h(expansion: u32) -> Header {
    Header::from_word(0xe0000000 | (expansion << 14)).unwrap()
}
fn bytes(words: &[u32]) -> Vec<u8> {
    words.iter().flat_map(|w| w.to_le_bytes()).collect()
}

#[test]
fn full_integer_float_and_encoded_fields() {
    // ADD .L1 A2,A5,A9 (p.110); ABSDP .S2 B1:B0,B3:B2 (p.105).
    let add = decode32((9 << 23) | (5 << 18) | (2 << 13) | 0x78).unwrap();
    assert_eq!((add.form.mnemonic, add.form.unit), ("ADD", Unit::L));
    assert_eq!(add.field("src1"), Some(2));
    assert_eq!(add.field("src2"), Some(5));
    assert_eq!(add.field("dst"), Some(9));
    let abs = decode32((2 << 23) | (1 << 18) | 0xb22).unwrap();
    assert_eq!((abs.form.mnemonic, abs.form.unit), ("ABSDP", Unit::S));
    let lo = decode32((7 << 23) | (0xabcd << 7) | 0x28).unwrap();
    let hi = decode32((7 << 23) | (0xabcd << 7) | 0x68).unwrap();
    assert_eq!(lo.form.mnemonic, "MVK");
    assert_eq!(hi.form.mnemonic, "MVKH");
    assert_eq!(lo.field("cst16"), Some(0xabcd));
    // A split DP source must encode a consecutive low/high pair.
    assert_eq!(
        decode32((2 << 23) | (1 << 18) | (2 << 13) | 0xb22),
        Err(DecodeError::Unknown)
    );
}
#[test]
fn predicates_and_signed_full_branches() {
    for (creg, register) in [(1, 32), (2, 33), (3, 34), (4, 1), (5, 2), (6, 0)] {
        let i = decode32((creg << 29) | (1 << 28) | 0x10).unwrap();
        assert_eq!(
            i.condition(),
            Condition::Register {
                register,
                zero: true
            }
        );
    }
    assert_eq!(decode32(0xe0000010), Err(DecodeError::Unknown));
    let b = decode32((0x1fffff << 7) | 0x10)
        .unwrap()
        .branch(0x100c)
        .unwrap();
    assert_eq!(b.target, BranchTarget::Address(0xffc));
    assert_eq!(b.delay_cycles, 5);
    assert_eq!(
        decode32((0x1fffff << 7) | 0x10)
            .unwrap()
            .branch(0)
            .unwrap()
            .target,
        BranchTarget::Address(0xfffffffc)
    );
    let ret = decode32((3 << 18) | 0x362).unwrap().branch(0x1000).unwrap();
    assert_eq!(ret.target, BranchTarget::Register(35));
    assert_eq!(
        decode32(0x1800e2).unwrap().branch(0).unwrap().target,
        BranchTarget::Irp
    );
    assert_eq!(
        decode32(0x1c00e2).unwrap().branch(0).unwrap().target,
        BranchTarget::Nrp
    );
}
#[test]
fn branch_scales_and_inserted_cycles() {
    let mut b = decode32((0xfff << 16) | (7 << 13) | 0x120).unwrap();
    assert_eq!(
        b.branch(0x1008).unwrap().target,
        BranchTarget::Address(0xffc)
    );
    assert_eq!(b.branch(0x1008).unwrap().delay_cycles, 0);
    b.header = Some(h(0));
    assert_eq!(
        b.branch(0x1008).unwrap().target,
        BranchTarget::Address(0xffe)
    ); // p.167
    let compact = decode16((0x7f << 6) | 0xa, h(2)).unwrap();
    assert_eq!(
        compact.branch(0x1008).unwrap().target,
        BranchTarget::Address(0xffe)
    );
    let call = decode16((3 << 6) | 0x1a, h(2)).unwrap();
    assert!(call.branch(0x1008).unwrap().call);
    assert_eq!(
        call.branch(0x1008).unwrap().target,
        BranchTarget::Address(0x100c)
    ); // F-19, word units
    assert_eq!(decode32((3 << 13) | 0x160).unwrap().cycles(), 4); // ADDKPC inserts NOPs
    assert_eq!(decode32(4 << 13).unwrap().cycles(), 5);
}
#[test]
fn compact_header_controls_are_not_optional() {
    assert_eq!(decode16(0, h(0)).unwrap().form.mnemonic, "ADD");
    assert_eq!(decode16(0, h(1)).unwrap().form.mnemonic, "SADD");
    assert_eq!(decode16(0x1e, h(0)).unwrap().form.mnemonic, "MPY");
    assert_eq!(decode16(0x1e, h(1)).unwrap().form.mnemonic, "SMPY");
    assert_eq!(decode16(0xa, h(0)).unwrap().form.mnemonic, "ADD");
    assert_eq!(decode16(0xa, h(2)).unwrap().form.mnemonic, "BNOP");
    let header = h((1 << 6) | (1 << 5) | (7 << 2) | 3);
    assert!(
        header.protected() && header.high_registers() && header.branches() && header.saturating()
    );
    assert_eq!(header.data_size(), 7);
    // Doff4: secondary data size, load (C-8), independent of register set.
    let expect = ["LDBU", "LDB", "LDHU", "LDH", "LDW", "LDB", "LDNW", "LDH"];
    for (dsz, mn) in expect.iter().enumerate() {
        let i = decode16(0x20c, h((dsz as u32) << 2)).unwrap();
        assert_eq!(i.form.mnemonic, *mn);
    }
    // Split compact constants remain separate encoded slices, p.752.
    let mv = decode16(0xf872, h(0)).unwrap();
    assert_eq!(mv.form.mnemonic, "MVK");
    assert_eq!(mv.fields().filter(|f| f.name == "ucst").count(), 4);
}
#[test]
fn fetch_and_execute_packets_across_headers() {
    let mut words = [0; 16];
    words[6] = 1; // continues into the following fetch packet
    words[7] = 1;
    words[8] = 0x0c6e; // compact NOP
    words[15] = 0xe0200000; // word 0 is compact, both p-bits clear
    let b = bytes(&words);
    let stream = Stream::new(0x1000, &b).unwrap();
    let p = stream.execute_packet(0x1018).unwrap();
    assert_eq!(p.len, 3);
    assert_eq!(p.next_address, 0x1022);
    assert_eq!(p.slots().map(|s| s.len).collect::<Vec<_>>(), [4, 4, 2]);
    assert_eq!(stream.at(0x103c), Err(DecodeError::NotInstruction)); // header
    assert_eq!(stream.at(0x1002), Err(DecodeError::NotInstruction));
    // p-bits for full-width words must be zero, table 3-16.
    assert_eq!(
        FetchPacket::from_words(0, [0, 0, 0, 0, 0, 0, 0, 0xe0000001]).err(),
        Some(DecodeError::InvalidHeader)
    );
}
#[test]
fn compact_p_bits_protection_and_spanning_context() {
    let mut words = [0; 16];
    words[6] = 0x0c6e0c6e;
    words[7] = 0xe8003000; // final word compact, both p-bits set
    words[8] = 0x64; // full-width LDW in a second header-based fetch
    words[15] = 0xe0100000; // PROT, no compact words
    let b = bytes(&words);
    let p = Stream::new(0, &b).unwrap().execute_packet(24).unwrap();
    assert_eq!(p.len, 3);
    assert_eq!(p.cycles(), Ok(5));
    assert!(!p.slots().next().unwrap().header.unwrap().protected());
    assert!(p.slots().last().unwrap().header.unwrap().protected());
    let mut eight = [1; 8];
    eight[7] = 0;
    assert_eq!(
        Stream::new(0, &bytes(&eight))
            .unwrap()
            .execute_packet(0)
            .unwrap()
            .len,
        8
    );
    let mut compact = [0; 8];
    compact[7] = 0xefe01fff;
    for w in &mut compact[..7] {
        *w = 0x0c6e0c6e;
    }
    assert_eq!(
        Stream::new(0, &bytes(&compact))
            .unwrap()
            .execute_packet(0)
            .err(),
        Some(DecodeError::TooManyParallel)
    );
}
#[test]
fn unknowns_and_malformed_fetches_keep_bounds() {
    assert_eq!(
        FetchPacket::from_le_bytes(0, &[0; 31]).err(),
        Some(DecodeError::Truncated { needed: 32 })
    );
    assert_eq!(
        FetchPacket::from_le_bytes(2, &[0; 32]).err(),
        Some(DecodeError::Unaligned)
    );
    let mut seed = 0x42f00du32;
    for _ in 0..10000 {
        let mut w = [0; 8];
        for v in &mut w {
            seed ^= seed << 13;
            seed ^= seed >> 17;
            seed ^= seed << 5;
            *v = seed;
        }
        if let Ok(f) = FetchPacket::from_words(0, w) {
            for s in f.slots() {
                assert!(s.next_address > s.address && s.next_address <= 32);
                assert!(s.len == 2 || s.len == 4);
                if let Ok(i) = s.instruction {
                    for field in i.fields() {
                        assert!(field.lsb + field.width <= 32);
                    }
                }
            }
        }
    }
}

#[test]
fn unary_dp_split_source_ports_match_ti_assembler() {
    // Assembled from fixtures/unary.asm by TI CGT 8.3.14 cl6x -mv6740.
    // Synthetic operands, independent of any radio release. The manual's
    // printed-zero src1 field contradicts the assembler for nonzero pairs.
    for (word, name, low, high) in [
        (0x021ccb20, "ABSDP", 6, 7),
        (0x024e413a, "DPSP", 18, 19),
        (0x027fc118, "DPINT", 30, 31),
        (0x020c403a, "DPTRUNC", 2, 3),
    ] {
        let i = decode32(word).unwrap();
        assert_eq!(i.form.mnemonic, name);
        assert_eq!(i.field("src1"), Some(low));
        assert_eq!(i.field("src2"), Some(high));
        assert_eq!(decode32(word ^ (1 << 13)), Err(DecodeError::Unknown));
        assert_eq!(decode32(word ^ (1 << 18)), Err(DecodeError::Unknown));
        // TI's assembler rejects cross paths for these long operands.
        assert_eq!(decode32(word | (1 << 12)), Err(DecodeError::Unknown));
    }
}
