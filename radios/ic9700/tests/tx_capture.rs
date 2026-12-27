use ic9700::{audio::{Config, FpgaAudio}, tx_capture::{Capture, HEADER, MAX_SAMPLES}};
use rza1::ssif::SsifPeer;
#[test]
fn mono_pcm24_at_48k_keeps_word_zero_discards_duplicates_and_padding() {
    let mut a = FpgaAudio::new(Config::SILENT);
    a.capture.start().unwrap();
    // Actual 96 kHz stereo frames, same modulation in each frame's L slot.
    let words = [0x12345600, 0x77777700, 0x12345600, 0x77777700,
                 0xfedcba00, 0, 0xfedcba00, 0, 0x80000000, 0, 0x80000000, 0];
    // Split across frames/slots: block boundaries cannot change decimation.
    a.tx_block(0, 0, 2, &words[..3]);
    a.tx_block(0, 1, 2, &words[3..]);
    a.tx_block(3, 0, 2, &[0x7fff0000; 4]); // DR_PLY never enters capture.
    a.capture.stop();
    let wav = a.capture.wav().unwrap();
    assert_eq!(&wav[..4], b"RIFF");
    assert_eq!(u32::from_le_bytes(wav[4..8].try_into().unwrap()) as usize, wav.len() - 8);
    assert_eq!(u32::from_le_bytes(wav[24..28].try_into().unwrap()), 48000);
    assert_eq!(&wav[20..24], &[1, 0, 1, 0]);
    assert_eq!(&wav[32..36], &[3, 0, 24, 0]);
    assert_eq!(u32::from_le_bytes(wav[40..44].try_into().unwrap()), 9);
    assert_eq!(&wav[HEADER..], &[0x56,0x34,0x12, 0xba,0xdc,0xfe, 0,0,0x80, 0]);
    assert_eq!(a.tx.count(tx_guard::GuestTxKind::DrMod), 12);
    assert_eq!(a.speaker(), (0, 0));
}
#[test]
fn bounded_capture_stops_explicitly_and_restart_does_not_enable_output() {
    let mut c = Capture::new();
    assert!(c.wav().is_none());
    c.start().unwrap();
    assert!(c.start().is_err(), "an active capture cannot be cleared accidentally");
    for _ in 0..MAX_SAMPLES { c.word(0, 0x40000000); c.word(0, 0x40000000); }
    assert_eq!(c.samples(), MAX_SAMPLES);
    assert!(!c.active() && c.full());
    c.word(0, 0x80000000);
    assert_eq!(c.samples(), MAX_SAMPLES);
    let old = c.generation();
    c.start().unwrap(); c.stop();
    assert_eq!(c.generation(), old + 1);
    assert_eq!(c.wav().unwrap().len(), HEADER);
}
#[cfg(feature = "guest-ohs")]
#[test]
fn fragmented_console_commands_do_not_reach_guest_and_raw_bytes_do() {
    use ic9700::board::Board;
    let mut b = Board::new(&[], 0, &[]);
    for bytes in [&b"\x1etxcap sta"[..], &b"rt\n"[..]] { assert_eq!(b.console_feed(bytes), bytes.len()); }
    assert!(b.parts.audio.capture.active());
    let response: Vec<u8> = core::iter::from_fn(|| b.console_take()).collect();
    assert!(String::from_utf8(response).unwrap().starts_with("hv ok txcap active=1"));
    b.parts.audio.tx_block(0, 0, 2, &[0x12345600, 0, 0x12345600, 0]);
    b.console_feed(b"\x1etxcap stop\n");
    let response: Vec<u8> = core::iter::from_fn(|| b.console_take()).collect();
    assert!(String::from_utf8(response).unwrap().contains("samples=1"));
    b.console_feed(b"\x1etxcap read 0\n");
    let response: Vec<u8> = core::iter::from_fn(|| b.console_take()).collect();
    assert!(String::from_utf8(response).unwrap().contains("data=52494646"));
    b.console_feed(b"\x1etx disable\n");
    let response: Vec<u8> = core::iter::from_fn(|| b.console_take()).collect();
    assert!(String::from_utf8(response).unwrap().starts_with("hv err"));
    assert_eq!(b.console_feed(b"!"), 1);
    // Only the raw '!' reaches the SCIF input queue; host commands have
    // no guest-side effects. A reset of the console parser preserves capture.
    assert_eq!(b.console_room(), 511);
    b.console_session();
    assert_eq!(b.parts.audio.capture.samples(), 1);
}
