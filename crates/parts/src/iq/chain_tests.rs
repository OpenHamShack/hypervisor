use super::*;
use crate::rflink::RfSink;
use std::{vec, vec::Vec};

#[derive(Default)]
struct Output {
    pcm: Vec<i16>,
    rows: Vec<Vec<u8>>,
    levels: Vec<i32>,
    times: Vec<u64>,
}
impl RfSink for Output {
    fn audio(&mut self, _: u32, pcm: &[i16]) {
        self.pcm.extend_from_slice(pcm);
    }
    fn level(&mut self, level: i32) {
        self.levels.push(level);
    }
    fn off(&mut self) {}
}
impl Adapter for Output {
    fn calibration(&self) -> Calibration {
        Calibration { offset_db10: 0 }
    }
    fn scope_row(&mut self, now: u64, row: &ScopeRow<'_>) {
        self.rows.push(row.magnitudes.to_vec());
        self.times.push(now);
    }
}
fn tone(hz: f64, n: usize, rate: u32, amplitude: f64) -> [i32; 2] {
    let a = 2.0 * PI * hz * n as f64 / rate as f64;
    [
        (a.cos() * amplitude).round() as i32,
        (a.sin() * amplitude).round() as i32,
    ]
}
fn peak(row: &[u8]) -> usize {
    row.iter().enumerate().max_by_key(|(_, v)| *v).unwrap().0
}

#[test]
fn fft_bin_span_and_firmware_centre_are_independent_of_audio_tuning() {
    let rate = 192_000;
    let centre = 14_100_000;
    let mut c = Chain::<2048, 1024>::new(rate, centre);
    let mut out = Output::default();
    for (view_centre, span, expected) in [
        (centre, rate, 612),
        (centre, rate / 2, 712),
        (centre + 9375, rate / 2, 612),
        (centre + 18750, rate / 2, 512),
    ] {
        let mut view = ScopeConfig::new(view_centre, span);
        view.average_shift = 0;
        c.configure(Tuning {
            hz: centre + 1500,
            mode: Mode::Usb,
            scope: view,
        });
        for n in 0..2048 {
            c.push(tone(18750.0, n, rate, 8000.0));
        }
        assert!(c.emit_scope(0, &mut out));
        let row = out.rows.last().unwrap();
        assert!(
            peak(row).abs_diff(expected) <= 1,
            "{view_centre} {span}: {}",
            peak(row)
        );
        assert!(row[expected] > row[(expected + 10) % row.len()] + 100);
    }
    c.set_scope(ScopeConfig::new(centre + rate as i64, rate / 2));
    for n in 0..2048 {
        c.push(tone(18750.0, n, rate, 8000.0));
    }
    c.emit_scope(0, &mut out);
    assert!(
        out.rows.last().unwrap().iter().all(|&v| v == 0),
        "no Nyquist wrap"
    );
}

#[test]
fn channel_meter_is_linear_over_sixty_db() {
    let mut previous: Option<i32> = None;
    for attenuation_db in (0..=60).step_by(6) {
        let amplitude = 30_000.0 * 10f64.powf(-(attenuation_db as f64) / 20.0);
        let mut c = Chain::<512>::new(48_000, 1_000_000);
        c.tune(1_000_000, Mode::Usb);
        for n in 0..48_000 {
            c.push(tone(1500.0, n, 48_000, amplitude));
        }
        let measured = c.level_dbfs10();
        let expected = 200.0 * (amplitude / 32768.0).log10();
        assert!(
            (measured as f64 - expected).abs() < 15.0,
            "attenuation {attenuation_db}: {measured} vs {expected}"
        );
        if let Some(last) = previous {
            assert!((last - measured - 60i32).abs() <= 12, "meter slope");
        }
        previous = Some(measured);
    }
}

fn audio_amplitude(pcm: &[i16], hz: f64, rate: u32) -> f64 {
    let mut re = 0.0;
    let mut im = 0.0;
    for (n, &v) in pcm.iter().enumerate() {
        let a = 2.0 * PI * hz * n as f64 / rate as f64;
        re += v as f64 * a.cos();
        im += v as f64 * a.sin();
    }
    2.0 * re.hypot(im) / pcm.len() as f64
}

#[test]
fn ssb_two_tone_audio_and_opposite_sideband_rejection() {
    for (mode, sign) in [(Mode::Usb, 1.0), (Mode::Lsb, -1.0)] {
        let mut c = Chain::<2048, 689>::new(192_000, 14_100_000);
        c.tune(14_105_000, mode);
        let mut out = Output::default();
        for n in 0..192_000 {
            let a = tone(5000.0 + sign * 750.0, n, 192_000, 3000.0);
            let b = tone(5000.0 + sign * 2250.0, n, 192_000, 2000.0);
            let wrong = tone(5000.0 - sign * 1500.0, n, 192_000, 4000.0);
            c.receive([a[0] + b[0] + wrong[0], a[1] + b[1] + wrong[1]], &mut out);
        }
        c.finish(&mut out);
        assert_eq!(c.audio_rate, 24_000);
        let audio = &out.pcm[12_000..];
        assert!((audio_amplitude(audio, 750.0, c.audio_rate) - 6000.0).abs() < 200.0);
        assert!((audio_amplitude(audio, 2250.0, c.audio_rate) - 4000.0).abs() < 200.0);
        assert!(audio_amplitude(audio, 1500.0, c.audio_rate) < 40.0);
    }
}

#[test]
fn replay_is_block_invariant_with_twenty_five_rows_and_continuous_audio() {
    let samples: Vec<_> = (0..192_000)
        .map(|n| tone(1500.0, n, 192_000, 8000.0))
        .collect();
    let mut a = Chain::<2048, 689>::new(192_000, 1_000_000);
    a.tune(1_000_000, Mode::Usb);
    let mut one = Output::default();
    a.process(&samples, &mut one);
    let mut b = Chain::<2048, 689>::new(192_000, 1_000_000);
    b.tune(1_000_000, Mode::Usb);
    let mut blocks = Output::default();
    for block in samples.chunks(137) {
        b.process(block, &mut blocks);
    }
    assert_eq!(one.pcm, blocks.pcm);
    assert_eq!(one.rows, blocks.rows);
    assert_eq!(
        one.times,
        (1..=25).map(|i| i * 40_000_000).collect::<Vec<_>>()
    );
    assert_eq!(one.pcm.len(), 24_000);
    assert!(audio_amplitude(&one.pcm[12_000..], 1500.0, 24_000) > 15_000.0);
}

#[test]
fn linear_power_average_and_reset_do_not_keep_stale_rows() {
    let mut c = Chain::<512>::new(12_000, 1_000_000);
    c.tune(1_000_000, Mode::Usb);
    let mut view = ScopeConfig::new(1_000_000, 12_000);
    view.floor_dbfs10 = -800;
    view.ceiling_dbfs10 = 0;
    view.average_shift = 2;
    c.set_scope(view);
    let mut out = Output::default();
    for n in 0..512 {
        c.push(tone(1500.0, n, 12_000, 16_000.0));
    }
    c.emit_scope(0, &mut out);
    let loud = out.rows[0][320];
    for _ in 0..512 {
        c.push([0; 2]);
    }
    c.emit_scope(1, &mut out);
    let averaged = out.rows[1][320];
    // Multiplying power by 3/4 reduces it by 1.249 dB, about four counts.
    assert!((3..=5).contains(&(loud - averaged)));
    c.reset();
    for _ in 0..512 {
        c.push([0; 2]);
    }
    c.emit_scope(2, &mut out);
    assert_eq!(out.rows[2], vec![0; 512]);
}

#[test]
fn weak_noise_survives_hann_normalization_without_a_carrier() {
    // Deterministic, zero-mean quadrature noise. Its bin power is below one
    // Q15 squared unit after normalization, but above the declared floor.
    let mut scope = scope::Scope::<2048>::new();
    let mut seed = 0x5319_8247u32;
    for _ in 0..8 {
        for _ in 0..2048 {
            let mut sample = [0; 2];
            for v in &mut sample {
                seed ^= seed << 13;
                seed ^= seed >> 17;
                seed ^= seed << 5;
                *v = (seed % 31) as i32 - 15;
            }
            scope.push(sample);
        }
        assert!(scope.transform(2));
    }
    // Analytic E|X|² = 2*Var(I)*sum(w²), Hann ENBW ~= 1.5 bins.
    let expected = 100.0 * (2.0 * 80.0 * 1.5 / 2048.0 / 32768f64.powi(2)).log10();
    let mean = scope.bins.iter().map(|&v| f64::from(v)).sum::<f64>() / 2048.0;
    assert!((mean - expected).abs() < 20.0, "noise {mean} != {expected} dBFS/10");
    assert!(f64::from(scope.bins[1024]) < mean + 60.0, "rounding created a DC carrier");
    assert!(scope.bins.iter().filter(|&&v| v > DBFS_FLOOR as i16).count() > 1800);
    assert!(scope.bins.iter().all(|&v| v < -800), "noise acquired a spurious carrier");
    scope.reset();
    for _ in 0..2048 { scope.push([0, 0]); }
    assert!(scope.transform(2));
    assert!(scope.bins.iter().all(|&v| v == DBFS_FLOOR as i16));
}
