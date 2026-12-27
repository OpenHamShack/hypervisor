//! Original protocol vectors. Physical LTC A/B binding remains I/U; the
//! tested allocation is between schematic ADC_RFA and ADC_RFB paths.
use hv_core::mmio::{Ctx, testkit::Ram};
use ic9700::{
    adc_routing::{self as routing, Input::{Rfa, Rfb}},
    audio::Config,
    board::{Board, CS1_BASE},
    receive::Receive,
    receiver_words as words,
};
use parts::rflink::RfSink;
use rza1::ssif::SsifPeer;

fn rf(b: &mut Board, main: u64, sub: Option<u64>) {
    let mut frame = vec![0xfc, 0];
    for (rx, hz) in [main, sub.unwrap_or(0)].into_iter().enumerate() {
        for pair in format!("{hz:010}").as_bytes().chunks(2) {
            frame.push((pair[0] - b'0') << 4 | (pair[1] - b'0'));
        }
        if rx == 0 { frame.extend([0, 0]); }
    }
    frame.extend([if sub.is_some() { 0x10 } else { 0 }, 0xfe]);
    let now = u64::from(b.parts.sub.frames) * 2 * ic9700::subcpu::LOOP_NS;
    b.parts.sub.request(now, false);
    for byte in frame { b.parts.sub.cpu_byte(byte); }
    b.parts.sub.request(now, true);
    b.parts.sub.step(now + ic9700::subcpu::LOOP_NS);
    let inputs = routing::allocation([Some(main).filter(|&h| h != 0), sub.filter(|&h| h != 0)]);
    let mask = inputs.into_iter().flatten().fold(0u16, |m, p| m | (1 << (9 + usize::from(p == Rfb))));
    latch(b, mask);
    words::sync_routing(&mut b.parts);
}
fn latch(b: &mut Board, word: u16) {
    let s = &mut b.parts.cpld.serial;
    s.select(1);
    s.pin(15, false);
    for bit in (0..16).rev() {
        s.pin(12, false); s.pin(13, word & (1 << bit) != 0); s.pin(12, true);
    }
    s.pin(15, true);
    // The emulator has no RF, so the select-1 word now applies to the
    // effective front-end output; no select-2 word was latched here.
    assert_eq!((s.control8, s.control16), (0, word));
}
fn commit(b: &mut Board, main: u32, sub: u32, sequence: u32) {
    // Bit 22 of each receiver's word 0 is its enable, which gates the meter
    // readback once any mailbox has been committed (niosmap, fpga.rs).
    for (off, word) in [(0x400, 1 << 22), (0x500, 1 << 22), (0x420, main << 15), (0x520, sub << 15), (0x444, 0), (0x544, 12 << 8)] {
        b.parts.fpga.write(off, word);
    }
    b.write(&Ctx { now_ns: 0 }, CS1_BASE + 0x73c, 4, sequence, &mut Ram::new(0, 0)).unwrap();
}

#[test]
fn all_ordered_band_pairs_swap_receivers_without_a_spare_input() {
    let v = 145_100_000;
    let u = 435_200_000;
    let l = 1_296_300_000;
    // Inferred schematic route map, checked independently against the
    // executed ARM helper and Nios selector probe cited in the note.
    for (main, sub, expected) in [
        (v, u, [Some(Rfa), Some(Rfb)]), (u, v, [Some(Rfb), Some(Rfa)]),
        (v, l, [Some(Rfa), Some(Rfb)]), (l, v, [Some(Rfb), Some(Rfa)]),
        (u, l, [Some(Rfb), Some(Rfa)]), (l, u, [Some(Rfa), Some(Rfb)]),
    ] {
        let mut b = Board::new(&[], 0, &[]);
        b.soc.ungate_all();
        rf(&mut b, main, Some(sub));
        assert_eq!(routing::allocation([Some(main), Some(sub)]), expected);
        let bits = expected.map(|p| u32::from(p == Some(Rfb)));
        commit(&mut b, bits[0], bits[1], 1);
        for rx in 0..2 {
            assert_eq!(routing::selected(&b.parts.fpga, rx), expected[rx]);
            assert!(routing::available(&b.parts.fpga, rx));
            assert_eq!(words::tuning(&b.parts, rx).unwrap().0, [main, sub][rx]);
        }
        // Both DDCs selecting one path cannot receive these two bands.
        commit(&mut b, bits[0], bits[0], 2);
        assert!(routing::available(&b.parts.fpga, 0));
        assert!(!routing::available(&b.parts.fpga, 1));
        assert_eq!(words::tuning(&b.parts, 1), Some((0, 255)));
    }
}

#[test]
fn same_band_and_disabled_sub_are_explicitly_stopped() {
    for (main, sub) in [(145_100_000, 146_200_000), (435_100_000, 436_200_000),
                        (1_296_100_000, 1_297_200_000)] {
        let mut b = Board::new(&[], 0, &[]);
        b.soc.ungate_all();
        rf(&mut b, main, Some(sub));
        let main_bit = u32::from(main == 435_100_000);
        commit(&mut b, main_bit, main_bit ^ 1, 1);
        assert!(routing::available(&b.parts.fpga, 0));
        assert_eq!(words::rf_hz(&b.parts.sub, 1), Some(sub), "request/readback is retained");
        assert_eq!(words::tuning(&b.parts, 1), Some((0, 255)));
        let mut line = [0; 128];
        let n = words::tuning_line(&b.parts, 1, &mut line).unwrap();
        assert!(std::str::from_utf8(&line[..n]).unwrap().starts_with("tune 1 0 255 "));
        rf(&mut b, main, None);
        words::sync_routing(&mut b.parts);
        assert_eq!(words::tuning(&b.parts, 1), Some((0, 255)));
    }
}

#[test]
fn satellite_band_pair_uses_the_same_receive_selector_and_commits_atomically() {
    let mut b = Board::new(&[], 0, &[]);
    b.soc.ungate_all();
    // The transport carries receiver identity + Hz, with no SAT mode bit.
    // A VHF/23-cm pair is a valid receive-state fixture, never an uplink.
    rf(&mut b, 1_296_100_000, Some(145_900_000));
    commit(&mut b, 1, 0, 1);
    assert!(routing::available(&b.parts.fpga, 0));
    // Mode/PBT and signed frequency offsets do not select the ADC.
    for (off, value) in [(0x420, (1 << 15) | 0x1fff), (0x444, 4 << 8), (0x440, 0x80000000)] {
        b.parts.fpga.write(off, value);
    }
    b.parts.fpga.write(0x73c, 2);
    assert!(routing::available(&b.parts.fpga, 0));
    b.parts.fpga.write_sized(0x421, 1, 0); // wrong path, pending high byte
    b.parts.fpga.write(0x73c, 2); // unchanged generation is not a commit
    assert!(routing::available(&b.parts.fpga, 0));
    b.parts.fpga.write(0x73c, 3);
    assert!(!routing::available(&b.parts.fpga, 0));
    assert_eq!(words::tuning(&b.parts, 0), Some((0, 255)), "no mode/fallback bypass");
    // Alone, stock's 23 cm path is RFA; the old RFB route is withdrawn.
    rf(&mut b, 1_296_100_000, None);
    words::sync_routing(&mut b.parts);
    assert!(!routing::available(&b.parts.fpga, 0), "wait for the new physical-path selector");
    commit(&mut b, 0, 1, 4);
    assert!(routing::available(&b.parts.fpga, 0));
}

#[test]
fn iq_control_publication_masks_every_non_gain_bit() {
    let mut b = Board::new(&[], 0, &[]);
    b.soc.ungate_all();
    assert_eq!(words::frontend_controls(&b.parts, 0), 0);
    rf(&mut b, 1_296_000_000, Some(145_100_000));
    commit(&mut b, 1, 0, 1);
    latch(&mut b, 0xffff);
    let s = &mut b.parts.cpld.serial;
    s.select(2); s.pin(15, false);
    for _ in 0..8 { s.pin(12, false); s.pin(13, true); s.pin(12, true); }
    s.pin(15, true);
    assert_eq!(words::frontend_controls(&b.parts, 0), 0x81b0_00b4);
    assert_eq!(words::frontend_controls(&b.parts, 1), 0x80b0_00b4);
    assert_eq!(words::frontend_controls(&b.parts, 2), 0);
    // The words apply to the effective outputs (no RF to refuse); the
    // published frontend_controls above still masks every non-gain bit.
    assert_eq!((b.parts.cpld.serial.control8, b.parts.cpld.serial.control16), (0xff, 0xffff));
    assert!(b.parts.cpld.serial.tx.count(tx_guard::GuestTxKind::Front16) > 0);
    assert!(b.parts.cpld.serial.tx.count(tx_guard::GuestTxKind::Front8) > 0);
}

#[test]
fn an_unavailable_input_withdraws_queued_af_if_meter_and_scope() {
    let mut b = Board::new(&[], 0, &[]);
    b.soc.ungate_all();
    b.parts.audio.set_config(Config::SILENT);
    rf(&mut b, 145_100_000, Some(435_200_000));
    commit(&mut b, 0, 1, 1);
    for (off, value) in [(0x800, 0x20), (0x804, 145_100_000), (0x808, 500), (0x80c, 0x203),
                         (0xc00, (1 << 30) | 0x20), (0xc04, 435_200_000), (0xc08, 500), (0xc0c, 0x203)] {
        b.parts.fpga.write(off, value);
    }
    // Fill the receive audio jitter buffer. A 1 kHz tone, not a constant
    // level: SUB runs in FM here (`commit`), so it crosses `RecAf`'s
    // high-pass, which settles a true DC step to exactly zero well
    // before the reader's steady-state lag into the ring (`RfIn::steer`,
    // parts::audio) - a tone stays nonzero there, as live FM audio would.
    let pcm: Vec<i16> = (0..6000)
        .map(|n| (12345.0 * (std::f64::consts::TAU * 1000.0 * f64::from(n) / 48000.0).sin()) as i16)
        .collect();
    for rx in 0..2 {
        let mut r = Receive(&mut b.parts.audio, &mut b.parts.fpga);
        r.audio_for(rx, 48000, &pcm);
        r.if_audio_for(rx, &pcm);
        r.level_for(rx, -500);
        r.spectrum_for(rx, 0, [145_075_000_000, 435_175_000_000][rx as usize], 100_000, &[-500; 500]);
    }
    assert!(b.parts.fpga.read(0x784, 4) > 0);
    assert!((0..475).any(|k| b.parts.fpga.read(0xc40 + k, 1) > 0));
    for channel in [1, 3] {
        let mut out = [0; 64];
        b.parts.audio.rx_block(channel, 0, 2, &mut out);
        assert!(out.chunks_exact(2).any(|w| w[0] != 0));
        assert!(out.chunks_exact(2).any(|w| w[1] != 0));
    }
    commit(&mut b, 0, 0, 2);
    // Even a stale source that keeps sending SUB data is suppressed.
    let mut r = Receive(&mut b.parts.audio, &mut b.parts.fpga);
    r.audio_for(1, 48000, &pcm);
    r.if_audio_for(1, &pcm);
    r.level_for(1, -500);
    r.spectrum_for(1, 1, 435_175_000_000, 100_000, &[-500; 500]);
    assert_eq!(b.parts.fpga.read(0x784, 4), 0);
    assert!(b.parts.fpga.read(0x744, 4) > 0);
    assert!((0..475).all(|k| b.parts.fpga.read(0xc40 + k, 1) == 0));
    for channel in [1, 3] { // DX_REC and DX_IF: MAIN odd, SUB even
        let mut out = [0; 64];
        b.parts.audio.rx_block(channel, 0, 2, &mut out);
        assert!(out.chunks_exact(2).all(|w| w[0] == 0));
        assert!(out.chunks_exact(2).any(|w| w[1] != 0));
    }
    assert!(!routing::available(&b.parts.fpga, 2));
}

#[test]
fn losing_both_frequencies_does_not_reopen_diagnostic_ingress() {
    let mut b = Board::new(&[], 0, &[]);
    b.soc.ungate_all();
    b.parts.audio.set_config(Config::SILENT);
    commit(&mut b, 0, 1, 1);
    // Before any RF tuning, the legacy diagnostic interface still works.
    assert!(routing::available(&b.parts.fpga, 0));
    assert!(routing::available(&b.parts.fpga, 1));
    #[cfg(feature = "guest-ohs")]
    {
        use ic9700::guest_rx::*;
        for (off, value) in [(MAIN_HZ, 145_100_000), (MAIN_MODE, 1),
                             (SUB_HZ, 435_200_000), (SUB_MODE, 5)] {
            b.parts.fpga.write(off, value);
        }
        b.parts.fpga.write(0x73c, 2);
        assert_eq!(words::tuning(&b.parts, 0), Some((145_100_000, 1)));
    }
    rf(&mut b, 145_100_000, Some(435_200_000));
    words::sync_routing(&mut b.parts);
    assert!(routing::available(&b.parts.fpga, 0));
    assert!(routing::available(&b.parts.fpga, 1));
    // A reset or zero/unavailable request can withdraw both LOs together.
    // Resolve current applied controls even before refreshing the FPGA cache.
    rf(&mut b, 0, Some(0)); // actual zero-Hz records for both LOs
    for rx in 0..2 {
        assert_eq!(words::rf_hz(&b.parts.sub, rx), None);
        assert_eq!(words::tuning(&b.parts, rx), Some((0, 255)));
        assert_eq!(words::resolved_if_width(&b.parts, rx), 0);
    }
    words::sync_routing(&mut b.parts);
    assert_no_receive_ingress(&mut b);
    // A later valid allocation recovers without a board restart.
    rf(&mut b, 145_300_000, Some(433_550_000));
    words::sync_routing(&mut b.parts);
    for rx in 0..2 { assert!(routing::available(&b.parts.fpga, rx)); }
}

fn assert_no_receive_ingress(b: &mut Board) {
    let pcm = vec![12345; 6000];
    for rx in 0..2 {
        assert!(!routing::available(&b.parts.fpga, rx));
        assert_eq!(words::tuning(&b.parts, rx), Some((0, 255)));
        let mut r = Receive(&mut b.parts.audio, &mut b.parts.fpga);
        r.audio_for(rx as u8, 48000, &pcm);
        r.if_audio_for(rx as u8, &pcm);
        r.level_for(rx as u8, -500);
        assert_eq!(b.parts.fpga.read(0x744 + rx as u32 * 0x40, 4), 0);
    }
    for channel in [1, 3] {
        let mut out = [0; 64];
        b.parts.audio.rx_block(channel, 0, 2, &mut out);
        assert!(out.iter().all(|&w| w == 0));
    }
}

#[cfg(feature = "snapshot")]
#[test]
fn snapshot_preserves_withdrawal_after_both_frequencies_are_lost() {
    use hv_core::snapshot::{Result, State, Write};
    struct Bytes(Vec<u8>);
    impl Write for Bytes {
        fn bytes(&mut self, bytes: &[u8]) -> Result<()> {
            self.0.extend_from_slice(bytes);
            Ok(())
        }
    }
    let mut b = Board::new(&[], 0, &[]);
    b.soc.ungate_all();
    b.parts.audio.set_config(Config::SILENT);
    rf(&mut b, 145_100_000, Some(435_200_000));
    commit(&mut b, 0, 1, 1);
    rf(&mut b, 0, Some(0));
    words::sync_routing(&mut b.parts);
    let mut saved = Bytes(vec![]);
    b.save(&mut saved).unwrap();
    let mut restored = Board::new(&[], 0, &[]);
    restored.soc.ungate_all();
    restored.load(&mut &saved.0[..]).unwrap();
    words::sync_routing(&mut restored.parts);
    assert_no_receive_ingress(&mut restored);
}

#[test]
fn sub_off_holds_lo_but_withdraws_its_physical_path_in_both_orders() {
    for (main, sub, main_bit) in [(435_100_000, 1_296_000_000, 1),
                                  (1_296_000_000, 145_100_000, 1),
                                  (145_100_000, 435_100_000, 0)] {
        let mut b = Board::new(&[], 0, &[]);
        b.soc.ungate_all();
        rf(&mut b, main, Some(sub));
        commit(&mut b, main_bit, main_bit ^ 1, 1);
        assert!(routing::available(&b.parts.fpga, 1));
        rf(&mut b, main, None);
        // MAIN alone selects RFA at 23 cm, regardless of the retained SUB LO.
        let alone = u32::from(main == 435_100_000);
        commit(&mut b, alone, alone ^ 1, 2);
        assert_eq!(words::rf_hz(&b.parts.sub, 1), Some(sub));
        assert_eq!(b.parts.fpga.rf_tuned(1), Some(sub));
        assert_eq!(words::tuning(&b.parts, 1), Some((0, 255)));
        assert_eq!(words::tuning(&b.parts, 0), Some((main, 1)));
        assert!(routing::available(&b.parts.fpga, 0));
        let pcm = [2000; 256];
        Receive(&mut b.parts.audio, &mut b.parts.fpga).audio_for(1, 48000, &pcm);
        assert!(!routing::available(&b.parts.fpga, 1));
        rf(&mut b, main, Some(sub));
        commit(&mut b, main_bit, main_bit ^ 1, 3);
        assert!(routing::available(&b.parts.fpga, 1));
    }
}

#[test]
fn unavailable_main_input_stops_dd_ingress_and_allows_recovery() {
    let mut b = Board::new(&[], 0, &[]);
    b.soc.ungate_all();
    let mut ram = Ram::new(0x20000000, 4096);
    let ctx = Ctx { now_ns: 0 };
    b.rf_connect();
    // Public-spec synthetic IQ, as in tests/dd.rs. Only SCIF6 RX is open.
    b.write(&ctx, 0xe800a000, 2, 0x80, &mut ram).unwrap();
    b.write(&ctx, 0xe800a008, 2, 0x52, &mut ram).unwrap();
    let mut payload = 512_000u32.to_le_bytes().to_vec();
    payload.extend(1_260_000_000i64.to_le_bytes());
    payload.extend(1_260_000_000i64.to_le_bytes());
    for _ in 0..128 { payload.extend([0, 0x20, 0, 0]); }
    let mut wire = b"RFI\0".to_vec();
    wire.extend((payload.len() as u32).to_le_bytes());
    wire.extend(payload);
    rf(&mut b, 1_260_000_000, Some(145_100_000));
    commit(&mut b, 1, 0, 1);
    b.rf_feed(&ctx, &wire, &mut ram);
    let received = b.parts.fpga.dd.bytes;
    assert!(received > 0, "valid MAIN input reaches the DD receiver");
    b.soc.dev.scif[6].rx_discard();
    // Wrong selector, then loss of both frequencies, must stop fresh data.
    commit(&mut b, 0, 0, 2);
    b.rf_feed(&ctx, &wire, &mut ram);
    assert_eq!(b.parts.fpga.dd.bytes, received);
    assert_eq!(b.soc.dev.scif[6].rx_backlog(), 0);
    rf(&mut b, 0, None);
    b.rf_feed(&ctx, &wire, &mut ram);
    assert_eq!(b.parts.fpga.dd.bytes, received);
    assert_eq!(b.soc.dev.scif[6].rx_backlog(), 0);
    assert_eq!(b.parts.fpga.dd.push([8192, 0]), None, "unavailable ingress resets modem timing");
    rf(&mut b, 1_260_000_000, None);
    // Stock commits complementary selectors when switching 23 cm to its
    // single-receiver route; the old deliberately malformed pair was 0/0.
    commit(&mut b, 0, 1, 3);
    b.rf_feed(&ctx, &wire, &mut ram);
    assert!(b.parts.fpga.dd.bytes > received, "the now-correct RFA selector recovers");
}
