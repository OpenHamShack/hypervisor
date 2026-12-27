#[path = "../../../hv/src/sat_protocol.rs"]
mod console;

#[test]
fn console_commands_now_reach_the_board_guard() {
    // TX gate removed: console::allowed() no longer filters by command -
    // everything reaches tx_guard::civ, which enforces CI-V framing only.
    for body in [
        vec![3], vec![4], vec![5, 0, 0, 0x50, 0x45, 1], vec![6, 1, 1],
        vec![7, 0xd0], vec![7, 0xd1], vec![7, 0xd2], vec![0x15, 2], vec![0x1c, 0],
        vec![0x16, 0x59], vec![0x16, 0x59, 1], vec![0x16, 0x5a], vec![0x16, 0x5a, 1],
        vec![0x21, 0], vec![0x21, 1], vec![0x21, 1, 1], vec![0x21, 0, 0x50, 2, 0],
        // Formerly refused: unknown command, bad BCD, PTT set, extra byte.
        vec![0x1c, 0, 1], vec![0x16, 0x46, 1], vec![0x21, 2, 1],
        vec![0x21, 0, 0xfa, 0, 0], vec![7, 0xd2, 1], vec![0x16, 0x5b, 1],
    ] {
        assert!(console::allowed(&body));
        let frame = [vec![0xfe, 0xfe, 0xa2, 0xe0], body, vec![0xfd]].concat();
        assert!(tx_guard::civ(&frame, 0xa2), "well-formed frame must still reach the radio");
    }
}

#[test]
fn guest_waits_are_bounded_numbers_without_input_payloads() {
    // wait_ms is parsing safety (a guest clock-advance amount), not a TX
    // gate, and is unaffected by the gate removal.
    assert_eq!(console::wait_ms(b"wait 0"), Some(0));
    assert_eq!(console::wait_ms(b"wait 50"), Some(50));
    assert_eq!(console::wait_ms(b"wait 5000"), Some(5000));
    for line in [b"wait 5001".as_slice(), b"wait -1", b"wait 1\nptt 1", b"wait ", b"wait 1 2"] {
        assert_eq!(console::wait_ms(line), None);
    }
}

#[test]
fn panel_grammar_now_admits_keying_and_raw_controls() {
    for line in ["touch 100 200", "release", "press RIT 300", "press POWER 1000", "enc MAIN_DIAL -1",
        "press TRANSMIT 300", "key TRANSMIT 1", "press VOX 300", "enc MAIN_DIAL 100"] {
        assert!(console::panel(line.as_bytes()), "{line}");
    }
    // Still refused: malformed syntax, not a TX/RX distinction.
    for line in ["touch 480 0", "touch 0 272", "touch -1 0", "touch 1 1\nptt 1"] {
        assert!(!console::panel(line.as_bytes()), "{line}");
    }
}
