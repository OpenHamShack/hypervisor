//! Public operand layouts, synthetic register choices; no oracle excerpts.
#[path = "support/packets.rs"]
mod packets;
use c55x::{Address, DecodeError, decode, decode_packet};
use packets::{memory_mar, memory_pair};

#[test]
fn packed_addresses_keep_all_register_and_mode_bits() {
    for x in 0..64 {
        for y in 0..64 {
            let bytes = memory_pair(&[0xa6, 1], x, &[0xc5, 1], y);
            let p = decode_packet(&bytes).unwrap();
            assert!(p.soft_dual);
            assert_eq!(p.len, 4);
            assert_eq!(p.first.field("FDDD", 0).unwrap().value, 6);
            assert_eq!(p.second.unwrap().field("FSSS", 0).unwrap().value, 5);
            assert_eq!(
                p.first.address(),
                Some(Address::Dual {
                    register: x >> 3,
                    mode: x & 7
                })
            );
            assert_eq!(
                p.second.unwrap().address(),
                Some(Address::Dual {
                    register: y >> 3,
                    mode: y & 7
                })
            );
            assert_eq!(decode(&bytes), Err(DecodeError::RequiresPacket));
        }
    }
}

#[test]
fn operands_after_shared_header_keep_operation_order_and_need_full_input() {
    // Memory logical operation plus a 16-bit memory immediate.
    let bytes = memory_pair(&[0xdb, 1, 0x65], 0o21, &[0xf4, 1, 0x5a, 0xc3], 0o72);
    let p = decode_packet(&bytes).unwrap();
    assert_eq!((p.first.len, p.second.unwrap().len, p.len), (3, 4, 7));
    assert_eq!(p.first.field("FDDD", 0).unwrap().value, 6);
    assert_eq!(
        p.second
            .unwrap()
            .field("kkkkkkkkkkkkkkkk", 0)
            .unwrap()
            .value,
        0x5ac3
    );
    for end in 0..bytes.len() {
        assert!(decode_packet(&bytes[..end]).is_err(), "prefix length {end}");
    }
}

#[test]
fn memory_mar_retains_direct_address_and_extended_register_selector() {
    let bytes = memory_mar(&[0xa7, 0x2a], 0xf, 8, 0xa1);
    let p = decode_packet(&bytes).unwrap();
    assert_eq!(p.len, 5);
    assert_eq!(p.first.address(), Some(Address::Direct { offset: 21 }));
    let second = p.second.unwrap();
    assert_eq!(second.form.syntax(), "AADD XACsrc, XACdst");
    assert_eq!(second.field("XACS", 0).unwrap().value, 10);
    assert_eq!(second.field("XACD", 0).unwrap().value, 15);
    let bytes = memory_mar(&[0xd9, 0x81, 0x54], 0xa, 4, 0x87);
    let p = decode_packet(&bytes).unwrap();
    assert_eq!(p.len, 6);
    assert_eq!(p.first.mnemonic().as_str(), "AND");
    assert_eq!(p.second.unwrap().field("PPPPPPPP", 0).unwrap().value, 0x87);
    // An address extension or forbidden byte operation cannot be smuggled in.
    assert!(decode_packet(&memory_mar(&[0xa7, 0x31], 0xf, 8, 0xa1)).is_err());
    assert!(decode_packet(&memory_pair(&[0xdf, 1, 0x40], 0, &[0xa5, 1], 8)).is_err());
}

#[test]
fn simulator_marker_and_two_byte_nop_have_distinct_identities() {
    assert_eq!(
        decode(&[0x16, 0xa3, 0x5c]).unwrap().mnemonic().as_str(),
        "SIM_TRIG"
    );
    let p = decode_packet(&[0x5e, 0x80, 0x21]).unwrap();
    assert_eq!(p.len, 3);
    assert_eq!(p.first.mnemonic().as_str(), "NOP_16");
    assert!(p.second.is_some());
}
