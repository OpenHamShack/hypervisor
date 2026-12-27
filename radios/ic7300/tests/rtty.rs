use hv_core::mmio::{Ctx, testkit::Ram};
use ic7300::{
    board::Board,
    dsp_audio::{Config, Tone},
    rtty::{Demodulator, RATE, Settings},
};
use rza1::map;

fn tone(phase: &mut f64, hz: u32, rate: u32) -> i16 {
    *phase += 2.0 * std::f64::consts::PI * hz as f64 / rate as f64;
    (phase.sin() * 12_000.0) as i16
}

#[test]
fn every_tone_setting_and_input_baud_preserves_five_bit_frames() {
    let codes = [31u8, 14, 23, 4, 27, 7, 1]; // public ITA2: LTRS CQ FIGS 73
    for m in 0..3 {
        for shift in 0..4 {
            for mode in [4, 5] {
                let s = Settings {
                    mark: [1275, 1615, 2125][m as usize],
                    shift: [170, 200, 425, 850][shift as usize],
                    reverse: mode == 5,
                };
                for baud in [1000.0 / 22.0, 50.0, 75.0] {
                    let mut bits = vec![true; 4];
                    for code in codes {
                        bits.push(false);
                        bits.extend((0..5).map(|b| code & (1 << b) != 0));
                        bits.extend([true, true]);
                    }
                    bits.extend([true; 4]);
                    let mut d = Demodulator::new(s);
                    let mut phase = 0.0;
                    let samples = (bits.len() as f64 * RATE as f64 / baud).ceil() as usize;
                    let mut wire = Vec::with_capacity(samples);
                    for k in 0..samples {
                        let bit = bits[(k as f64 * baud / RATE as f64) as usize];
                        let low = bit ^ s.reverse;
                        wire.push(d.sample(tone(
                            &mut phase,
                            s.mark + if low { 0 } else { s.shift },
                            RATE,
                        )));
                    }
                    for (k, &bit) in bits.iter().enumerate().skip(1).take(bits.len() - 2) {
                        let at = ((k as f64 + 0.5) * RATE as f64 / baud) as usize + 48;
                        assert_eq!(wire[at], bit, "{s:?} baud {baud}, bit {k}");
                    }
                }
            }
        }
    }
}

fn rig() -> (Box<Board>, Ram) {
    let mut b = Box::new(Board::new(&[], 0, &[]));
    b.parts.dsp.audio.set_config(Config::SILENT);
    (b, Ram::new(map::RAM_BASE, 0x1000))
}
fn command(b: &mut Board, w: u32) {
    b.parts.dsp.command(w);
    b.parts.dsp.next_word();
    b.parts.dsp.next_word();
}
fn pin(b: &mut Board, ram: &mut Ram, ns: u64) -> bool {
    b.read(&Ctx { now_ns: ns }, map::GPIO_BASE + 0x220, 2, ram)
        .unwrap()
        .0
        & 0x80
        != 0
}

#[test]
fn rtd_runs_without_ssif_speaker_or_af_gain_and_real_dsp_wins() {
    let (mut b, mut ram) = rig();
    command(&mut b, 0x22040400);
    command(&mut b, 0x41000008);
    b.parts.dsp.audio.set_config(Config {
        af: [Tone::new(2295, 300), Tone::OFF],
        fmt: None,
        noise: 0,
    });
    assert!(pin(&mut b, &mut ram, 0));
    assert!(!pin(&mut b, &mut ram, 20_000_000));
    assert_eq!(b.parts.dsp.audio.rx_words, [0, 0]);
    assert_eq!(b.parts.dsp.audio.speaker_samples, 0);
    b.parts.dsp.set_rtd_from_dsp(Some(true));
    assert!(pin(&mut b, &mut ram, 21_000_000));
    b.parts.dsp.set_rtd_from_dsp(Some(false));
    assert!(!pin(&mut b, &mut ram, 22_000_000));
    b.parts.dsp.set_rtd_from_dsp(None);
    command(&mut b, 0x22050500);
    assert!(pin(&mut b, &mut ram, 23_000_000));
    assert!(pin(&mut b, &mut ram, 45_000_000));
    command(&mut b, 0x00800000);
    assert!(pin(&mut b, &mut ram, 46_000_000));
    command(&mut b, 0x22000000);
    assert!(pin(&mut b, &mut ram, 47_000_000));
}

#[test]
fn silence_unrelated_tone_and_invalid_mode_idle_at_mark() {
    let s = Settings::from_commands(4, 8).unwrap();
    let mut d = Demodulator::new(s);
    let mut phase = 0.0;
    for _ in 0..RATE {
        assert!(d.sample(tone(&mut phase, 1000, RATE)));
    }
    for _ in 0..RATE {
        assert!(d.sample(0));
    }
    assert!(Settings::from_commands(1, 8).is_none());
    for setting in 0..16 {
        let s = Settings::from_commands(4, setting).unwrap();
        assert_eq!((s.mark, s.shift), (2125, 170), "RTD ignores TX tones");
    }
}

#[test]
fn audio_clock_keeps_fractional_frames_between_gpio_polls() {
    let (mut fine, mut a) = rig();
    let (mut coarse, mut b) = rig();
    for board in [&mut fine, &mut coarse] {
        command(board, 0x22040400);
        command(board, 0x41000008);
        board.parts.dsp.audio.set_config(Config {
            af: [Tone::new(2295, 200), Tone::OFF],
            fmt: None,
            noise: 0,
        });
    }
    assert!(pin(&mut fine, &mut a, 0));
    assert!(pin(&mut coarse, &mut b, 0));
    for k in 1..1000u64 {
        let time = k * 17_123;
        let expected = pin(&mut fine, &mut a, time);
        if k % 31 == 0 {
            assert_eq!(pin(&mut coarse, &mut b, time), expected);
        }
    }
    assert!(!pin(&mut coarse, &mut b, 20_000_000));
    assert!(
        pin(&mut coarse, &mut b, 500_000_000),
        "long pause reacquires"
    );
    assert!(!pin(&mut coarse, &mut b, 520_000_000));
}

#[test]
fn dsp_reset_reacquires_even_when_the_same_mode_is_restored_before_a_poll() {
    let (mut b, mut ram) = rig();
    command(&mut b, 0x22040400);
    command(&mut b, 0x41000008);
    b.parts.dsp.audio.set_config(Config {
        af: [Tone::new(2295, 300), Tone::OFF],
        fmt: None,
        noise: 0,
    });
    assert!(pin(&mut b, &mut ram, 0));
    assert!(!pin(&mut b, &mut ram, 20_000_000));
    b.parts.dsp.reset();
    command(&mut b, 0x22040400);
    command(&mut b, 0x41000008);
    assert!(pin(&mut b, &mut ram, 21_000_000));
    assert!(!pin(&mut b, &mut ram, 41_000_000));
    assert!(pin(&mut b, &mut ram, 0), "guest clock reset reacquires");
}

#[test]
fn mark_and_shift_commands_leave_the_receive_filter_and_phase_alone() {
    let (mut b, mut ram) = rig();
    command(&mut b, 0x22040400);
    b.parts.dsp.audio.set_config(Config {
        af: [Tone::new(2295, 300), Tone::OFF],
        fmt: None,
        noise: 0,
    });
    assert!(pin(&mut b, &mut ram, 0));
    assert!(!pin(&mut b, &mut ram, 20_000_000));
    for tone in 0..12 {
        command(&mut b, 0x41000000 | tone);
        assert!(!pin(&mut b, &mut ram, 21_000_000 + tone as u64 * 1_000_000));
        assert_eq!(b.parts.dsp.p(0x41) & 15, tone);
    }
}
