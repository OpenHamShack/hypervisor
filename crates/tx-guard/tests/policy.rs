//! TX gate removed (21 Dec 2026): "no radio can send rf from the
//! emulator", so the host no longer polices transmit. What remains is purely
//! structural - CI-V framing, CivStream reassembly/backpressure, and the
//! address a firmware-chosen frame is routed to. Keying, mic audio, modem
//! lines, LAN TX requests and USB playback all pass through now. The
//! GuestTxObserver still counts guest TX attempts (passive instrumentation for
//! the firmware test-bed), covered in guest.rs.
use tx_guard::CivStream;

fn frame(radio: u8, body: &[u8]) -> Vec<u8> {
    [vec![0xfe, 0xfe, radio, 0xe0], body.to_vec(), vec![0xfd]].concat()
}

#[test]
fn host_edge_inputs_pass_through_after_the_gate_removal() {
    // USB audio / modem lines / opaque payloads are no longer refused.
    for lines in 0..=3 {
        assert_eq!(tx_guard::cdc_line_state(lines), lines);
    }
    assert!(tx_guard::usb_playback());
    for args in [(0x08bb, false, false), (0x0c26, false, true), (0x08bb, true, true)] {
        assert!(tx_guard::confirmed_usb_playback(args.0, args.1, args.2));
    }
    for why in [
        tx_guard::Denial::GuestNetwork,
        tx_guard::Denial::SerialData,
        tx_guard::Denial::UsbAudio,
    ] {
        assert!(tx_guard::opaque(why, 1));
    }
    // The RS-BA1 TX-enable flag is honoured (this unblocked SDR-Control).
    assert!(tx_guard::rsba1_receive_only(0));
    assert!(tx_guard::rsba1_receive_only(1));
}

#[test]
fn transmit_panel_keys_and_ci_v_now_reach_the_radio() {
    for name in ["TRANSMIT", "PTT", "MIC_PTT", "SEND", "TUNER", "VOX_BK_IN", "CW"] {
        assert!(tx_guard::panel("press", &[name], Some(name)), "{name}");
        assert!(tx_guard::panel("key", &[name, "1"], Some(name)), "{name}");
        assert!(tx_guard::panel("key", &[name, "0"], Some(name)), "{name}");
    }
    assert!(tx_guard::panel("ptt", &["1"], None));
    // Navigation keys, touch and encoders still work; a malformed control name
    // and raw register verbs are still refused (structural, not a TX gate).
    for name in ["MENU", "EXIT", "QUICK", "MAIN_SUB", "DUAL_W"] {
        assert!(tx_guard::panel("press", &[name], Some(name)));
    }
    assert!(tx_guard::panel("touch", &["240", "136"], None));
    assert!(tx_guard::panel("enc", &["DIAL", "1"], Some("MAIN_DIAL")));
    for verb in ["bit", "w", "add8", "add16"] {
        assert!(!tx_guard::panel(verb, &["0", "0"], None));
    }
    assert!(!tx_guard::panel("press", &["bad name"], Some("bad name")));
    // CI-V keying is delivered through the stream now, not dropped.
    let mut stream = CivStream::new();
    let mut wire = Vec::new();
    let ptt = frame(0xa2, &[0x1c, 0, 1]);
    stream.feed(&ptt, 0xa2, 64, |f| wire.extend_from_slice(f));
    assert_eq!(wire, ptt);
}

#[test]
fn ci_v_stream_reassembly_and_backpressure_are_unchanged() {
    for radio in [0x94, 0xa2, 0xa4, 0x98] {
        let tx = frame(radio, &[0x1c, 0, 1]);
        // A well-formed frame is delivered whole, across every split point -
        // there is deliberately no timeout flush, so a partial frame waits.
        for split in 0..=tx.len() {
            let mut stream = CivStream::new();
            let mut wire = Vec::new();
            stream.feed(&tx[..split], radio, 512, |f| wire.extend_from_slice(f));
            if split < tx.len() {
                assert!(wire.is_empty(), "no frame before the terminator, split {split}");
            }
            stream.feed(&tx[split..], radio, 512, |f| wire.extend_from_slice(f));
            assert_eq!(wire, tx, "split {split}");
        }
        // Structurally broken input is still dropped, never reassembled.
        let attacks = [
            [vec![0; 512], tx.clone()].concat(),              // overflow of leading noise
            [vec![0xfe, 0xfe], tx.clone()].concat(),          // bad preamble bytes
            frame(0, &[0x1c, 0, 1]),                          // addressed to 0x00
            frame(radio, &[3, 0xfe, 0xfe, radio, 0xe0, 0x1c, 0, 1]), // 0xfe in body
        ];
        for attack in attacks {
            let mut stream = CivStream::new();
            stream.feed(&attack, radio, 512, |_| panic!("malformed input reached wire"));
        }
        // No partial frame is emitted under destination backpressure.
        let read = frame(radio, &[3]);
        let mut stream = CivStream::new();
        assert_eq!(stream.feed(&read, radio, 0, |_| panic!()), read.len() - 1);
        let mut wire = Vec::new();
        assert_eq!(stream.feed(&[0xfd], radio, 6, |f| wire.extend_from_slice(f)), 1);
        assert_eq!(wire, read);
    }
}

#[test]
fn a_firmware_chosen_address_routes_the_frame_but_framing_still_holds() {
    let read = [0xfe, 0xfe, 0x42, 0xe0, 0x03, 0xfd];
    assert!(tx_guard::civ_addressed(&read, 0x98, 0x42));     // frame to 0x42, follow it
    assert!(!tx_guard::civ_addressed(&read, 0x98, 0x98));    // but it is not addressed to 0x98
    assert!(!tx_guard::civ(&read, 0x42));                    // 0x42 is not a known radio id
    for address in [0, 0xe0, 0xfc, 0xfd, 0xfe, 0xff] {
        let mut query = read;
        query[2] = address;
        assert!(!tx_guard::civ_addressed(&query, 0x98, address), "address {address:x}");
    }
    let mut stream = tx_guard::CivStream::new();
    let mut output = Vec::new();
    assert_eq!(
        stream.feed_addressed(&read[..3], 0x98, 0x42, 64, |f| output.extend_from_slice(f)),
        3
    );
    stream.feed_addressed(&read[3..], 0x98, 0x42, 64, |f| output.extend_from_slice(f));
    assert_eq!(output, read);
}

#[test]
fn any_address_passes_every_destination_the_firmware_could_hold_and_framing_still_holds() {
    let mut stream = tx_guard::CivStream::new();
    let mut output = Vec::new();
    for address in [0x01, 0x42, 0x98, 0xdf] {
        let frame = [0xfe, 0xfe, address, 0xe0, 0x03, 0xfd];
        stream.feed_any_address(&frame[..2], 0x98, 64, |f| output.extend_from_slice(f));
        stream.feed_any_address(&frame[2..], 0x98, 64, |f| output.extend_from_slice(f));
        assert_eq!(output, frame, "address {address:x}");
        output.clear();
    }
    // Broadcast, a controller id as destination, a reserved byte in the
    // body and a frame too short to carry a command are still dropped.
    for frame in [&[0xfe, 0xfe, 0x00, 0xe0, 0x03, 0xfd][..], &[0xfe, 0xfe, 0xe0, 0xe0, 0x03, 0xfd],
                  &[0xfe, 0xfe, 0x98, 0xe0, 0xfe, 0x03, 0xfd], &[0xfe, 0xfe, 0x98, 0xfd]] {
        stream.feed_any_address(frame, 0x98, 64, |f| output.extend_from_slice(f));
        assert!(output.is_empty(), "{frame:x?}");
    }
    // Backpressure keeps the closing byte until the whole frame fits.
    let frame = [0xfe, 0xfe, 0x42, 0xe0, 0x03, 0xfd];
    assert_eq!(stream.feed_any_address(&frame, 0x98, 5, |f| output.extend_from_slice(f)), 5);
    assert!(output.is_empty());
}
