use hv_core::{
    mmio::{Ctx, GuestMem, testkit::Ram},
    pcm::Ring,
};
use ic9700::{
    audio::{Config, FpgaAudio},
    board::Board,
    usb_codec::{Controls, OUTPUT, SQL_CLOSED},
};
use rza1::ssif::SsifPeer;

fn ssif(audio: &mut FpgaAudio, frames: usize) {
    // Deliberately split both an SSIF frame and a decimation pair.
    let mut words = vec![0; frames * 2];
    audio.rx_block(1, 0, 2, &mut words[..1]);
    audio.rx_block(1, 1, 2, &mut words[1..7]);
    audio.rx_block(1, 1, 2, &mut words[7..]);
}

#[test]
fn board_usb_controls_drive_independent_main_left_sub_right_at_speaker_zero() {
    let ring = Box::leak(Box::new(Ring::<32768>::new()));
    let mut b = Box::new(Board::new(&[], 0, &[]));
    b.parts.audio.set_config(Config {
        noise: 0,
        ..Config::default()
    });
    b.parts.audio.usb.set_sink(ring);
    let mut mem = Ram::new(0x20000000, 10 << 20);
    // Low digital level keeps the synthetic quarter-scale DAC input below
    // the ADC clip point after the nominal 18.876x analogue conversion.
    mem.write(OUTPUT, &[0, 8, 0]).unwrap();
    mem.write(SQL_CLOSED, &[1, 1]).unwrap();
    b.run_due(&Ctx { now_ns: 1_000_000 }, &mut mem);
    assert!(!b.parts.audio.gate(0) && !b.parts.audio.gate(1));
    assert_eq!((b.parts.audio.af(0), b.parts.audio.af(1)), (0, 0));
    for ms in 2..=200 {
        b.parts.audio.usb_tick(ms * 1_000_000);
    }
    let mut pcm = vec![0; ring.len()];
    ring.pop(&mut pcm);
    assert_eq!(pcm.len(), 19200); // 200 ms, 48k frames/s, two samples/frame
    for (rx, want) in [(0, 1000.), (1, 1500.)] {
        let channel: Vec<_> = pcm.chunks_exact(2).map(|p| p[rx]).collect();
        let hz = channel.windows(2).filter(|w| w[0] <= 0 && w[1] > 0).count() as f64 * 48000.
            / channel.len() as f64;
        let peak = channel.iter().map(|&v| i32::from(v).abs()).max().unwrap();
        assert!((hz - want).abs() < 10., "channel {rx}: {hz}");
        assert!((4700..5100).contains(&peak), "nominal USB analogue gain: {peak}");
    }
    // Reading the other SSIF taps cannot create or drain USB samples.
    b.parts.audio.rx_block(0, 0, 2, &mut [0; 128]);
    assert!(ring.is_empty());
    for (now, settings, closed, active) in [
        (21, [0, 255, 1], [0, 1], [true, false]),
        (22, [0, 255, 1], [1, 0], [false, true]),
        (23, [0, 0, 0], [0, 0], [false, false]),
        (24, [1, 255, 0], [0, 0], [false, false]),
        (25, [0, 255, 2], [0, 0], [false, false]),
    ] {
        mem.write(OUTPUT, &settings).unwrap();
        mem.write(SQL_CLOSED, &closed).unwrap();
        b.run_due(
            &Ctx {
                now_ns: now * 10_000_000,
            },
            &mut mem,
        );
        ssif(&mut b.parts.audio, 960);
        let mut pcm = vec![0; ring.len()];
        ring.pop(&mut pcm);
        for rx in 0..2 {
            assert_eq!(pcm.chunks_exact(2).any(|p| p[rx] != 0), active[rx]);
        }
    }
    assert_eq!(b.parts.audio.tx_words, [0; 6]);
    assert_eq!(b.parts.fpga.audio_gate, 0);
}

#[test]
fn unavailable_state_tx_and_full_sink_fail_closed_without_backpressure() {
    assert_eq!(Controls::read(&mut Ram::new(0, 0)), Controls::default());
    let mut mem = Ram::new(0x20000000, 10 << 20);
    mem.write(OUTPUT, &[0, 255, 0]).unwrap();
    for bit in [1, 2, 0x10, 0x80] {
        mem.write(0x204105fa, &[bit]).unwrap();
        assert_eq!(Controls::read(&mut mem), Controls::default());
    }
    let ring = Box::leak(Box::new(Ring::<8>::new()));
    let mut a = FpgaAudio::new(Config::default());
    a.usb.set_sink(ring);
    a.usb.controls(Controls {
        level: 255,
        open: [true; 2],
    });
    for ms in 1..=100 {
        a.usb_tick(ms * 1_000_000);
    }
    assert_eq!(a.usb.samples, 9600);
    assert_eq!(ring.len(), 8);
    assert_eq!(a.usb.dropped, 9592);
    assert_eq!(a.rx_words, [0; 6]);
    assert_eq!(a.tx_words, [0; 6]);
}

#[test]
fn live_receive_buffers_feed_usb_independently_and_reprime_after_rate_change() {
    let ring = Box::leak(Box::new(Ring::<131072>::new()));
    let mut a = FpgaAudio::new(Config::SILENT);
    a.usb.set_sink(ring);
    a.usb.controls(Controls {
        level: 255,
        open: [true; 2],
    });
    let mut clock = 0;
    for rate in [12_000, 48_000] {
        // New rates must discard old reader positions and partial conversion.
        for block in 0..100 {
            for (rx, hz) in [(0, 700.), (1, 1100.)] {
                let pcm: Vec<_> = (0..rate / 100)
                    .map(|n| {
                        let phase = std::f64::consts::TAU * hz * (block * (rate / 100) + n) as f64
                            / rate as f64;
                        (phase.sin() * 9000.) as i16
                    })
                    .collect();
                a.rf_audio_for(rx, rate, &pcm);
            }
            clock += 10_000_000;
            a.usb_tick(clock);
            if block % 2 == 0 {
                ssif(&mut a, 960);
            }
        }
        let mut pcm = vec![0; ring.len()];
        ring.pop(&mut pcm);
        assert_eq!(pcm.len(), 96000);
        for (rx, want) in [(0, 700.), (1, 1100.)] {
            let channel: Vec<_> = pcm[48000..].chunks_exact(2).map(|p| p[rx]).collect();
            let hz = channel.windows(2).filter(|w| w[0] <= 0 && w[1] > 0).count() as f64 * 2.;
            assert!(
                (hz - want).abs() < 15.,
                "live USB channel {rx}, rate {rate}: {hz}"
            );
        }
    }
    a.rf_off();
    a.usb_tick(clock + 10_000_000);
    let mut pcm = vec![0; ring.len()];
    ring.pop(&mut pcm);
    assert!(pcm.iter().all(|&s| s == 0));
    assert_eq!(a.usb.dropped, 0);
    assert_eq!(a.tx_words, [0; 6]);
}
