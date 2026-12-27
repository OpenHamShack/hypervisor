//! Production CS1 commit, port-10 decoder and audio sinks; synthetic tones.
use hv_core::{mmio::{Ctx, testkit::Ram}, pcm::Ring};
use ic9700::{audio::{Config, SPEAKER_HZ}, board::{Board, CS1_BASE}, receiver_words};
use rza1::ssif::SsifPeer;
use tx_guard::GuestTxKind;

fn board() -> Box<Board> {
    let mut b = Box::new(Board::new(&[], 0, &[]));
    // Give the stock/guest-ohs ownership predicate the same context as
    // E1.50: FPGA configured and its identity read before stock controls.
    b.parts.cpld.write(2, 1);
    b.parts.cpld.write(12, 0x40);
    b.parts.fpga.read(0x7ec, 4);
    b
}

fn select1(board: &mut Board, word: u16) {
    let serial = &mut board.parts.cpld.serial;
    serial.select(1);
    serial.pin(15, false);
    serial.pin(12, false);
    for bit in (0..16).rev() {
        serial.pin(13, word & (1 << bit) != 0);
        serial.pin(12, true);
        serial.pin(12, false);
    }
    serial.pin(15, true);
    serial.select(0);
}
fn word(bank: usize, mask: u8, level: u8) -> u32 {
    (1 << 30) | (u32::from(mask & (1 << bank) != 0) << 25)
        | (u32::from(mask & (1 << (1 - bank)) != 0) << 26) | u32::from(level)
}
fn amplitude(pcm: &[i16], channels: usize, slot: usize, hz: f64) -> f64 {
    let (mut re, mut im) = (0., 0.);
    for (n, frame) in pcm.chunks_exact(channels).enumerate() {
        let phase = std::f64::consts::TAU * hz * n as f64 / SPEAKER_HZ as f64;
        re += f64::from(frame[slot]) * phase.cos();
        im += f64::from(frame[slot]) * phase.sin();
    }
    2. * re.hypot(im) / (pcm.len() / channels) as f64
}

#[test]
fn committed_routes_mix_before_output_level_and_contacts_follow_dac() {
    static MONO: Ring<32768> = Ring::new();
    static AB: Ring<65536> = Ring::new();
    let mut b = board();
    b.parts.audio.set_config(Config { noise: 0, ..Config::default() });
    b.parts.audio.set_speaker(&MONO);
    b.parts.audio.set_stream(&AB);
    let mut ram = Ram::new(0, 0);
    b.write(&Ctx { now_ns: 0 }, CS1_BASE + 0x738, 4, 0x101, &mut ram).unwrap();
    // Stereo observes DAC A/B before contacts. Mono is the internal speaker.
    for (n, (masks, levels, relays, internal)) in [
        ([1, 2], [255, 255], 0x0c, 1), // separate, internal A / external B
        ([3, 0], [255, 0],   0x0c, 3), // unplugged dual RX mixed in A
        ([3, 3], [255, 255], 0x0c, 3), // mix, external B duplicates A
        ([1, 1], [255, 255], 0x04, 0), // MAIN in both phones; relays off
        ([1, 2], [255, 255], 0x04, 0), // separate phones
        ([3, 3], [255, 255], 0x04, 0), // mixed phones
        ([1, 2], [255, 255], 0x14, 2), // only internal B contact
        ([1, 2], [255, 255], 0x08, 0), // AFOS off
        ([3, 3], [255, 0],   0x14, 0), // B volume zero after mixing
        ([0, 0], [255, 255], 0x04, 0), // routing disabled
    ].into_iter().enumerate() {
        select1(&mut b, relays);
        for bank in 0..2 {
            b.write(&Ctx { now_ns: 0 }, CS1_BASE + 0x684 + 0x40 * bank as u32,
                4, word(bank, masks[bank], levels[bank]), &mut ram).unwrap();
        }
        b.write(&Ctx { now_ns: 0 }, CS1_BASE + 0x73c, 4, n as u32 + 1, &mut ram).unwrap();
        let mut words = vec![0; 38400];
        b.parts.audio.rx_block(1, 0, 2, &mut words);
        let mut mono = vec![0; MONO.len()]; MONO.pop(&mut mono);
        let mut ab = vec![0; AB.len()]; AB.pop(&mut ab);
        for (rx, hz) in [(0, 1000.), (1, 1500.)] {
            let peak = amplitude(&mono[2400..], 1, 0, hz);
            if internal & (1 << rx) != 0 { assert!((peak - 8192.).abs() < 30., "case {n}: {peak}"); }
            else { assert!(peak < 2., "case {n}: internal rx {rx}: {peak}"); }
            for bank in 0..2 {
                let peak = amplitude(&ab[4800..], 2, bank, hz);
                if masks[bank] & (1 << rx) != 0 && levels[bank] != 0 {
                    assert!((peak - 8192.).abs() < 30., "case {n}, DAC {bank}: {peak}");
                } else { assert!(peak < 2., "case {n}, DAC {bank}, rx {rx}: {peak}"); }
            }
        }
        assert!(words.chunks_exact(2).any(|w| w[0] != 0 && w[1] != 0), "recorder bypasses speaker contacts");
    }
    // Receiver SQL precedes A/B mixing: closing MAIN cannot gate SUB when
    // both contributions share the same output and AF control.
    select1(&mut b, 0x0c);
    for (off, value) in [(0x738, 0x100), (0x684, word(0, 3, 255)),
                         (0x6c4, word(1, 0, 0)), (0x73c, 11)] {
        b.write(&Ctx { now_ns: 0 }, CS1_BASE + off, 4, value, &mut ram).unwrap();
    }
    b.parts.audio.rx_block(1, 0, 2, &mut vec![0; 38400]);
    let mut mono = vec![0; MONO.len()]; MONO.pop(&mut mono);
    assert!(amplitude(&mono[2400..], 1, 0, 1000.) < 2.);
    assert!(amplitude(&mono[2400..], 1, 0, 1500.) > 8000.);
    assert_eq!(b.parts.cpld.serial.control16, 0x0c, "the physical speaker word applies (no RF to refuse)");
    assert_eq!(b.tx_count(GuestTxKind::Front16), 11, "every select-1 word is still counted");
    assert_eq!(b.parts.audio.tx_words, [0; 6]);
    assert_eq!(b.parts.audio.capture.samples(), 0);
}

#[test]
fn pending_words_and_other_select_bits_cannot_change_audio() {
    static AB: Ring<65536> = Ring::new();
    let mut b = board();
    b.parts.audio.set_config(Config { noise: 0, ..Config::default() });
    b.parts.audio.set_stream(&AB);
    let mut ram = Ram::new(0, 0);
    for (off, value) in [(0x738, 0x101), (0x684, word(0, 3, 255)),
                         (0x6c4, word(1, 0, 0)), (0x73c, 1)] {
        b.write(&Ctx { now_ns: 0 }, CS1_BASE + off, 4, value, &mut ram).unwrap();
    }
    b.write(&Ctx { now_ns: 0 }, CS1_BASE + 0x684, 4, word(0, 0, 0), &mut ram).unwrap();
    select1(&mut b, 0xffec);
    receiver_words::sync_routing(&mut b.parts);
    let mut words = vec![0; 38400];
    b.parts.audio.rx_block(1, 0, 2, &mut words);
    let mut ab = vec![0; AB.len()]; AB.pop(&mut ab);
    assert!(amplitude(&ab[4800..], 2, 0, 1000.) > 8000.);
    assert!(amplitude(&ab[4800..], 2, 0, 1500.) > 8000.);
    assert_eq!(b.parts.cpld.serial.speaker_select1(), Some(0x0c));
    assert_eq!(b.parts.cpld.serial.control16, 0xffec, "the latched word applies; the audio path reads speaker_select1, not this");
}

#[cfg(feature = "snapshot")]
#[test]
fn restore_rebuilds_routing_and_keeps_destination_jack_inputs() {
    use hv_core::snapshot::{Result, State, Write};
    struct Bytes(Vec<u8>);
    impl Write for Bytes { fn bytes(&mut self, b: &[u8]) -> Result<()> { self.0.extend_from_slice(b); Ok(()) } }
    let mut b = board();
    b.parts.fpga.write(0x684, word(0, 3, 255));
    b.parts.fpga.write(0x73c, 1);
    select1(&mut b, 0x0c);
    let mut data = Bytes(vec![]);
    b.save(&mut data).unwrap();
    let mut restored = Box::new(Board::new(&[], 0, &[]));
    restored.parts.cpld.set_speaker_inputs(false, true);
    restored.load(&mut &data.0[..]).unwrap();
    receiver_words::sync_routing(&mut restored.parts);
    assert_eq!(restored.parts.cpld.read(8, false) & 6, 4);
    assert_eq!(restored.parts.fpga.parameters.word(0x684), word(0, 3, 255));
    assert_eq!(restored.parts.cpld.serial.speaker_select1(), Some(0x0c));
    static AB: Ring<65536> = Ring::new();
    restored.parts.audio.set_config(Config { noise: 0, ..Config::default() });
    restored.parts.audio.set_stream(&AB);
    for rx in 0..2 { restored.parts.audio.set_gate(rx, true); }
    restored.parts.audio.rx_block(1, 0, 2, &mut vec![0; 38400]);
    let mut pcm = vec![0; AB.len()]; AB.pop(&mut pcm);
    assert!(amplitude(&pcm[4800..], 2, 0, 1000.) > 8000.);
    assert!(amplitude(&pcm[4800..], 2, 0, 1500.) > 8000.);
    assert!(amplitude(&pcm[4800..], 2, 1, 1000.) < 2.);
}

#[cfg(feature = "guest-ohs")]
#[test]
fn explicit_guest_af_still_mutes_after_stock_speaker_words_survive_handover() {
    static AB: Ring<65536> = Ring::new();
    let mut b = board();
    b.parts.audio.set_config(Config { noise: 0, ..Config::default() });
    b.parts.audio.set_stream(&AB);
    let mut ram = Ram::new(0, 0);
    for (off, value) in [(0x738, 0x101), (0x684, word(0, 1, 255)),
                         (0x6c4, word(1, 2, 255)), (0x73c, 1)] {
        b.write(&Ctx { now_ns: 0 }, CS1_BASE + off, 4, value, &mut ram).unwrap();
    }
    b.icom_handed_over();
    b.write(&Ctx { now_ns: 0 }, CS1_BASE + ic9700::guest_rx::AF, 4, 0, &mut ram).unwrap();
    b.write(&Ctx { now_ns: 0 }, CS1_BASE + 0x73c, 4, 2, &mut ram).unwrap();
    // Reconciliation on reads/run_due/RF input must also preserve ownership.
    b.read(&Ctx { now_ns: 0 }, CS1_BASE + 0x7e8, 4, &mut ram).unwrap();
    let mut words = vec![0; 38400];
    b.parts.audio.rx_block(1, 0, 2, &mut words);
    let mut pcm = vec![0; AB.len()]; AB.pop(&mut pcm);
    assert!(pcm.iter().all(|&v| v == 0), "old physical speaker words cannot override the explicit guest mute");
    assert!(words.iter().any(|&v| v != 0), "direct recorder samples still precede AF");
}
