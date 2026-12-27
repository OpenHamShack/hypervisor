use sharc::boot::{Blocks, Error, KERNEL_BYTES, Kind};

fn header(tag: u32, count: u32, address: u32) -> Vec<u8> {
    [tag, count, address]
        .into_iter()
        .flat_map(u32::to_le_bytes)
        .collect()
}

#[test]
fn odd_word_padding_zero_records_and_final_header() {
    let mut bytes = header(3, 1, 0x100000);
    bytes.extend([0x12, 0x34, 0, 0]);
    bytes.extend(header(5, 1, 0x80000));
    bytes.extend([1, 2, 3, 4, 5, 6, 0, 0, 0, 0, 0, 0]);
    bytes.extend(header(1, 15, 0x100001));
    bytes.extend(header(0, 0x55660000, 0x11223344));
    bytes.extend([0; KERNEL_BYTES]);
    bytes.extend([0xff; 32]); // Outside the loader, not another record.
    let mut blocks = Blocks::new(&bytes);
    let short = blocks.next().unwrap().unwrap();
    assert_eq!(
        (short.kind, short.count, short.address, short.data),
        (Kind::Init16, 1, Some(0x100000), &[0x12, 0x34][..])
    );
    let long = blocks.next().unwrap().unwrap();
    assert_eq!(
        (long.kind, long.count, long.data),
        (Kind::Init48, 1, &[1, 2, 3, 4, 5, 6][..])
    );
    assert!(blocks.next().unwrap().unwrap().data.is_empty());
    let final_block = blocks.next().unwrap().unwrap();
    assert_eq!(
        (final_block.kind, final_block.count, final_block.address),
        (Kind::Final, 256, None)
    );
    assert_eq!(final_block.saved_instruction, Some(0x112233445566));
    assert_eq!(final_block.data.len(), KERNEL_BYTES);
    assert_eq!(blocks.consumed(), bytes.len() - 32);
    assert!(blocks.next().is_none());
}

#[test]
fn truncated_record_does_not_yield_partial_data_and_errors_are_fused() {
    let mut bytes = header(5, 3, 0x80000);
    bytes.extend([0; 18]); // Missing the required odd-count padding word.
    let mut blocks = Blocks::new(&bytes);
    assert_eq!(
        blocks.next().unwrap(),
        Err(Error::Truncated {
            offset: 12,
            needed: 24
        })
    );
    assert!(blocks.next().is_none());
    for len in 0..12 {
        assert!(matches!(
            Blocks::new(&bytes[..len]).next().unwrap(),
            Err(Error::Truncated { .. })
        ));
    }
    assert!(matches!(
        Blocks::new(&header(11, 1, 0)).next().unwrap(),
        Err(Error::UnsupportedTag { tag: 11, .. })
    ));
    assert!(Blocks::new(&header(0, 0, 0)).next().unwrap().is_err());
}
