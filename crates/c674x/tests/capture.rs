#[allow(dead_code)]
#[path = "../examples/support/capture.rs"]
mod capture;

fn artificial(words: &[u32]) -> Vec<u8> {
    let mut bytes = b"IHVRX001".to_vec();
    bytes.extend_from_slice(&[7; 32]);
    for word in words {
        bytes.extend_from_slice(&word.reverse_bits().to_le_bytes());
    }
    bytes
}

#[test]
fn private_capture_preserves_wire_order_and_requires_matching_source() {
    let words = [0x22000200, 0x42000080, 0x00000400]; // test-owned settings
    let bytes = artificial(&words);
    assert_eq!(capture::decode(&bytes, &[7; 32]).unwrap(), words);
    assert!(capture::decode(&bytes, &[8; 32]).is_err());
    for end in 0..bytes.len() {
        if end <= 40 || (end - 40) % 4 != 0 {
            assert!(capture::decode(&bytes[..end], &[7; 32]).is_err());
        }
    }
    let mut wrong = bytes;
    wrong[0] ^= 1;
    assert!(capture::decode(&wrong, &[7; 32]).is_err());
}

#[test]
fn replay_rejects_keying_flash_licensed_and_unknown_commands() {
    for word in [
        1 << 23,
        1 << 21,
        1 << 16,
        1 << 15,
        0xe2000000,
        0xa0000000,
        0x48000000,
        0x80000000,
        0xff000000,
    ] {
        assert!(capture::decode(&artificial(&[word]), &[7; 32]).is_err());
    }
    assert!(capture::decode(&artificial(&vec![0; 4097]), &[7; 32]).is_err());
}
