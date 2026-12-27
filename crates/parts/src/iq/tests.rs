use super::*;
use std::vec::Vec;
fn iq_tone(hz: f64, n: usize, rate: u32) -> [i32; 2] {
    let a = 2.0 * PI * hz * n as f64 / rate as f64;
    [(a.cos() * 8000.0) as i32, (a.sin() * 8000.0) as i32]
}
fn receive(
    rate: u32,
    offset: i64,
    mode: Mode,
    signal: impl Fn(usize) -> [i32; 2],
) -> (Vec<i16>, i32) {
    let mut r = Receiver::new(rate, 14_045_000);
    r.tune(14_045_000 + offset, mode);
    let out = (0..rate as usize)
        .filter_map(|n| r.push(signal(n)))
        .collect::<Vec<_>>();
    (out, r.level)
}
fn power(pcm: &[i16], hz: f64, rate: u32) -> f64 {
    let mut re = 0.0;
    let mut im = 0.0;
    for (n, &x) in pcm.iter().enumerate().skip(pcm.len() / 2) {
        let a = 2.0 * PI * hz * n as f64 / rate as f64;
        re += x as f64 * a.cos();
        im += x as f64 * a.sin();
    }
    (re * re + im * im).sqrt() / (pcm.len() / 2) as f64
}
#[test]
fn tuning_sidebands_and_cw_have_the_expected_audio_pitch() {
    for rate in [11999, 12000, 96000, 200000] {
        let signal = |n| iq_tone(2750.0, n, rate);
        let (usb, level) = receive(rate, 2000, Mode::Usb, signal);
        let out_rate = usb.len() as u32;
        assert!(power(&usb, 750.0, out_rate) > 3000.0, "USB {rate}");
        assert!(level>-600 && level < -300,"level {rate}: {level}");
        let (wrong, _) = receive(rate, 2000, Mode::Lsb, signal);
        assert!(
            power(&wrong, 750.0, out_rate) < 40.0,
            "opposite sideband {rate}"
        );
        let (lsb, _) = receive(rate, 3500, Mode::Lsb, signal);
        assert!(power(&lsb, 750.0, out_rate) > 3000.0, "LSB {rate}");
        let (cw, _) = receive(rate, 2750, Mode::Cw, signal);
        assert!(power(&cw, 700.0, out_rate) > 3000.0, "CW {rate}");
    }
}
#[test]
fn channel_filter_rejects_other_stations_and_decimation_aliases() {
    for rate in [12000, 96000, 200000] {
        let (desired, _) = receive(rate, 0, Mode::Usb, |n| iq_tone(1000.0, n, rate));
        let out_rate = desired.len() as u32;
        let (outside, _) = receive(rate, 0, Mode::Usb, |n| iq_tone(5000.0, n, rate));
        let rms = |x: &[i16]| {
            (x[x.len() / 2..]
                .iter()
                .map(|&v| (v as f64).powi(2))
                .sum::<f64>()
                / (x.len() / 2) as f64)
                .sqrt()
        };
        assert!(
            rms(&outside) < rms(&desired) / 100.0,
            "channel rejection {rate}"
        );
        if rate > 25000 {
            let (alias, _) = receive(rate, 0, Mode::Usb, |n| {
                iq_tone(out_rate as f64 + 1000.0, n, rate)
            });
            assert!(
                rms(&alias) < rms(&desired) / 80.0,
                "anti alias {rate}: {}",
                rms(&alias)
            );
        }
    }
}
#[test]
fn am_fm_and_out_of_band() {
    let fs = 12000;
    let (am, _) = receive(fs, 1000, Mode::Am, |n| {
        let carrier = iq_tone(1000.0, n, fs);
        let envelope = 1.0 + 0.4 * (2.0 * PI * 600.0 * n as f64 / fs as f64).cos();
        carrier.map(|v| (v as f64 * envelope) as i32)
    });
    assert!(power(&am, 600.0, fs) > 2000.0);
    let (fm, _) = receive(fs, 1000, Mode::Fm, |n| {
        let a = 2.0 * PI * 1000.0 * n as f64 / fs as f64
            + 0.6 * (2.0 * PI * 600.0 * n as f64 / fs as f64).sin();
        [(a.cos() * 8000.0) as i32, (a.sin() * 8000.0) as i32]
    });
    assert!(power(&fm, 600.0, fs) > 1000.0);
    for offset in [-6001, -6000, 6000, 6001, 12000] {
        let (pcm, level) = receive(fs, offset, Mode::Usb, |n| iq_tone(1000.0, n, fs));
        assert!(pcm.iter().all(|&v| v == 0));
        assert_eq!(level, FLOOR);
    }
}
#[test]
fn scope_locates_positive_and_negative_offsets() {
    let mut r = Receiver::new(12000, 14_045_000);
    r.tune(14_045_000, Mode::Usb);
    for n in 0..FFT {
        let a = iq_tone(1500.0, n, 12000);
        let b = iq_tone(-3000.0, n, 12000);
        r.push([a[0] + b[0], a[1] + b[1]]);
    }
    let mut bins = [0i16; FFT];
    assert!(r.sweep(&mut bins));
    for index in [FFT / 2 + 64, FFT / 2 - 128] {
        assert!(bins[index] > -500, "bin {index}: {}", bins[index]);
        assert!(bins[index] > bins[index + 6] + 300);
    }
    assert!(!r.sweep(&mut bins));
}
#[test]
fn reset_clears_history_at_the_loop_point() {
    let mut r = Receiver::new(12000, 1_000_000);
    r.tune(1_000_000, Mode::Usb);
    let first = (0..4096)
        .filter_map(|n| r.push(iq_tone(1000.0, n, 12000)))
        .collect::<Vec<_>>();
    r.reset();
    let again = (0..4096)
        .filter_map(|n| r.push(iq_tone(1000.0, n, 12000)))
        .collect::<Vec<_>>();
    assert_eq!(first, again);
}

#[test]
fn tuning_near_a_recording_edge_does_not_wrap_the_other_edge_into_audio() {
    for (tuned, mode, desired, unwanted) in [(5000,Mode::Usb,5500.0,-5500.0),(-5000,Mode::Lsb,-5500.0,5500.0)] {
        let (good,_)=receive(12000,tuned,mode,|n|iq_tone(desired,n,12000));
        let (wrapped,_)=receive(12000,tuned,mode,|n|iq_tone(unwanted,n,12000));
        assert!(power(&good,500.0,12000)>3000.0);
        assert!(power(&wrapped,1500.0,12000)<40.0);
    }
}

#[test]
fn selected_cw_pitch_uses_rf_carrier_reference_for_both_sidebands() {
    for mode in [Mode::Cw, Mode::Cwr] {
        for pitch in [300, 600, 900] {
            let mut r = Receiver::new(96000, 0);
            r.set_cw_pitch_hz(pitch);
            // The measured IF has its pitch offset already included: its
            // carrier is 12.6 kHz for the 12 kHz / 600 Hz native fixture.
            r.tune(12000 + pitch as i64, mode);
            let out: Vec<_> = (0..48000).filter_map(|n| {
                r.push(iq_tone(12000.0 + pitch as f64, n, 96000))
            }).collect();
            assert!(power(&out, pitch as f64, 24000) > 3000.0);
            assert!(power(&out, pitch as f64 + 700.0, 24000) < 40.0);
            r.set_cw_pitch_hz(pitch); // idempotent, preserves continuous phase
        }
    }
}

#[test]
fn phase_discriminator_is_accurate_and_quadrant_correct() {
    for n in -999..=1000 {
        let a = PI * n as f64 / 1000.0;
        let y = (a.sin() * 1000000.0) as i64;
        let x = (a.cos() * 1000000.0) as i64;
        assert!((atan2(y, x) as f64 - a * 32768.0 / PI).abs() < 6.0);
    }
    assert_eq!(atan2(0, 0), 0);
}
#[test]
fn measured_mode_levels_are_folded_into_the_existing_filter() {
    for (mode, gain) in [(Mode::Usb, 1.33117), (Mode::Lsb, 1.33692),
                         (Mode::Cw, 0.13246), (Mode::Am, 2.70860)] {
        let mut a = Receiver::new(96000, 0);
        let mut b = Receiver::new(96000, 0);
        a.tune(0, mode);
        b.set_response(Response::Ic7300);
        b.tune(0, mode);
        let hz = match mode { Mode::Lsb => -1000.0, Mode::Cw => 0.0, _ => 1000.0 };
        let mut aa = Vec::new(); let mut bb = Vec::new();
        for n in 0..24000 {
            let raw = if mode == Mode::Am {
                let amp = 4000.0 + 1000.0 * (2.0*PI*1000.0*n as f64/96000.0).sin();
                [amp as i32, 0]
            } else { iq_tone(hz, n, 96000).map(|v| v/4) };
            if let Some(x) = a.push(raw) { aa.push(x); }
            if let Some(x) = b.push(raw) { bb.push(x); }
        }
        let rms = |s: &[i16]| (s[3000..].iter().map(|&x| (x as f64).powi(2)).sum::<f64>()/(s.len()-3000) as f64).sqrt();
        assert!((rms(&bb)/rms(&aa) - gain).abs() < 0.008, "{mode:?}");
    }
}
