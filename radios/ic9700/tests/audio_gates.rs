//! CS1 -> speaker output, with independent silicon gate/mute bits.
use hv_core::{mmio::{Ctx, testkit::Ram}, pcm::Ring};
use ic9700::{audio::{Config, SPEAKER_HZ}, board::{Board, CS1_BASE}};
use rza1::ssif::SsifPeer;
use tx_guard::GuestTxKind;

fn amplitude(pcm: &[i16], slot: usize, hz: f64) -> f64 {
    let (mut re, mut im) = (0., 0.);
    for (n, pair) in pcm.chunks_exact(2).enumerate() {
        let phase = std::f64::consts::TAU * hz * n as f64 / SPEAKER_HZ as f64;
        re += f64::from(pair[slot]) * phase.cos();
        im += f64::from(pair[slot]) * phase.sin();
    }
    2. * re.hypot(im) / (pcm.len() / 2) as f64
}

#[test]
fn speaker_open_and_retune_mute_are_independent_per_receiver_with_guard_intact() {
    static STREAM: Ring<65536> = Ring::new();
    let mut b = Box::new(Board::new(&[], 0, &[]));
    b.parts.audio.set_config(Config { noise: 0, ..Config::default() });
    b.parts.audio.set_stream(&STREAM);
    for rx in 0..2 { b.parts.audio.set_af(rx, 255); }
    let mut mem = Ram::new(0, 0);
    let mut counted = 0;
    for (value, main, sub) in [
        (0, false, false), (1, true, false), (0x100, false, true),
        (0x101, true, true), (0x103, false, true), // MAIN retune
        (0x301, true, false), (0x303, false, false), // SUB/both retune
        (0x101, true, true), // reopening needs no reset or TX operation
    ] {
        b.write(&Ctx { now_ns: 0 }, CS1_BASE + 0x738, 4, value, &mut mem).unwrap();
        assert_eq!((b.parts.audio.gate(0), b.parts.audio.gate(1)), (main, sub));
        if value & 0x202 != 0 { counted += 1; }
        assert_eq!(b.tx_count(GuestTxKind::FpgaAudio), counted, "guard still counts mute writes");
        assert_eq!(b.parts.fpga.audio_gate & !0x101, 0, "guard still strips bits 1/9");
        let mut words = vec![0; 38400];
        b.parts.audio.rx_block(1, 0, 2, &mut words);
        // DX_REC remains before the speaker gates, in the measured slots.
        assert!(words.chunks_exact(2).any(|w| w[1] != 0));
        assert!(words.chunks_exact(2).any(|w| w[0] != 0));
        let mut pcm = vec![0; STREAM.len()];
        STREAM.pop(&mut pcm);
        let tail = &pcm[4800..]; // allow the existing 5 ms audio ramp to settle
        for (rx, open, hz) in [(0, main, 1000.), (1, sub, 1500.)] {
            let level = amplitude(tail, rx, hz);
            if open { assert!(level > 7000., "gate {value:x}, receiver {rx}: {level}"); }
            else { assert_eq!(level, 0., "gate {value:x}, receiver {rx}"); }
        }
        assert_eq!(b.parts.fpga.read(0x7c0, 4), 0);
        assert_eq!(b.parts.fpga.read(0x7c4, 4), 0);
        assert_eq!((b.parts.cpld.serial.control8, b.parts.cpld.serial.control16), (0, 0));
        assert_eq!(b.parts.audio.tx_words, [0; 6]);
    }
    // Byte writes to SUB cannot disturb MAIN, and vice versa.
    b.write(&Ctx { now_ns: 0 }, CS1_BASE + 0x739, 1, 3, &mut mem).unwrap();
    assert!(b.parts.audio.gate(0) && !b.parts.audio.gate(1));
    b.write(&Ctx { now_ns: 0 }, CS1_BASE + 0x739, 1, 1, &mut mem).unwrap();
    b.write(&Ctx { now_ns: 0 }, CS1_BASE + 0x738, 1, 3, &mut mem).unwrap();
    assert!(!b.parts.audio.gate(0) && b.parts.audio.gate(1));
    assert_eq!(b.tx_count(GuestTxKind::FpgaAudio), counted + 2);
}
