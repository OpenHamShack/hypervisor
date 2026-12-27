//! TX gate removed (21 Dec 2026): the emulator now accepts every well-formed
//! CI-V command addressed to the radio, exactly as real silicon would - keying,
//! SEND, unaudited settings/memory writes included; there is no RF output to
//! key. Only CI-V framing (fe fe addr .. fd, a known radio id and controller
//! source) is still enforced. These tests pin that contract, not the old
//! receive-only allowlist they replaced.
fn frame(body: &[u8], radio: u8) -> Vec<u8> {
    [vec![0xfe, 0xfe, radio, 0xe0], body.to_vec(), vec![0xfd]].concat()
}
fn allow(body: &[u8]) -> bool { tx_guard::civ(&frame(body, 0xa2), 0xa2) }

#[test]
fn transmit_and_formerly_refused_writes_now_reach_the_radio() {
    // Every one of these was refused under the old allowlist (keying, TX-family
    // settings, adjacent memory/report writes). All pass now.
    for body in [
        vec![0x1c, 0, 1],        // PTT on
        vec![0x16, 0x46, 1], vec![0x16, 0x47, 1],
        vec![0x11, 0x11],        // attenuator value outside the old 10 dB form
        vec![0x1a, 4, 0x14],     // menu value past the old <=0x13 bound
        vec![0x14, 0x19, 2, 0x56],
        vec![0x17, 0], vec![0x28, 0, 1], vec![0x1b, 0, 0, 0],
    ] {
        assert!(allow(&body), "{body:x?} should reach the radio now");
    }
    // Ordinary receive/UI commands still pass as before.
    for body in [vec![3], vec![4], vec![5, 0, 0x50, 4, 0x14, 0], vec![0x16, 0x40, 1]] {
        assert!(allow(&body), "{body:x?}");
    }
}

#[test]
fn ci_v_framing_is_still_enforced() {
    assert!(!tx_guard::civ(&frame(&[3], 0x11), 0x11));            // unknown radio id
    assert!(!tx_guard::civ(&[0xfe, 0xfe, 0xa2, 0xe0, 3], 0xa2));  // no 0xfd terminator
    assert!(!tx_guard::civ(&[0xfe, 0xa2, 0xe0, 3, 0xfd], 0xa2));  // short preamble
    assert!(!tx_guard::civ(&[0xfe, 0xfe, 0xa2, 0xe0, 0xfc, 3, 0xfd], 0xa2)); // 0xfc in body
    assert!(!tx_guard::civ(&[0xfe, 0xfe, 0xa2, 0x10, 3, 0xfd], 0xa2)); // source below 0xe0
}
