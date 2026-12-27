//! Analytic small-signal comparison, saturation and isolation of the actual tap.
use hv_core::pcm::Ring;
use ic9700::usb_codec::{Capture, Controls};

fn capture(hz: f64, amplitude: f64, seconds: f64) -> Vec<i16> {
    let ring = Box::leak(Box::new(Ring::<1048576>::new()));
    let mut tap = Capture::new();
    tap.set_sink(ring);
    tap.controls(Controls {
        level: 255,
        open: [true; 2],
    });
    for n in 0..(96000. * seconds) as usize {
        let x = (amplitude * (std::f64::consts::TAU * hz * n as f64 / 96000.).sin()) as i32;
        tap.frame([x, 0]);
    }
    let mut pcm = vec![0; ring.len()];
    ring.pop(&mut pcm);
    assert!(
        pcm.chunks_exact(2).all(|f| f[1] == 0),
        "no channel crosstalk"
    );
    pcm.chunks_exact(2).map(|f| f[0]).collect()
}

#[test]
fn nominal_voltage_gain_and_frequency_response_match_the_circuit() {
    // Continuous response derived independently from the SM MFB nodal
    // equations. The 96 kHz bilinear model warps the high end: 0.65 dB
    // tolerance at 20 kHz, much tighter in the voice passband.
    for (hz, analog_db, tolerance) in [
        (100., -0.000143, 0.02),
        (1000., -0.002106, 0.02),
        (12000., -0.313904, 0.08),
        (20000., -0.912465, 0.65),
    ] {
        let pcm = capture(hz, 100_000., 1.0);
        let rms = (pcm[24000..]
            .iter()
            .map(|&x| f64::from(x).powi(2))
            .sum::<f64>()
            / 24000.)
            .sqrt();
        let normalized_gain = rms * 256. * 2f64.sqrt() / 100_000.;
        let relative_db = 20. * (normalized_gain / 18.87647236484446).log10();
        assert!(
            (relative_db - analog_db).abs() < tolerance,
            "{hz} Hz: {relative_db} dB relative to nominal gain"
        );
        if hz == 1000. {
            // The analogue amplifier inverts; estimate correlation against
            // the input at the ADC's actual every-second-frame sample times.
            let correlation: f64 = pcm[24000..]
                .iter()
                .enumerate()
                .map(|(n, &x)| {
                    f64::from(x)
                        * (std::f64::consts::TAU * hz * (2 * (n + 24000) + 1) as f64 / 96000.).sin()
                })
                .sum();
            assert!(correlation < 0., "inverting IC2061 path");
        }
    }
}

#[test]
fn adc_clips_after_gain_and_controls_clear_filter_history() {
    let pcm = capture(1000., 1_000_000., 0.1);
    assert!(pcm.contains(&i16::MAX) && pcm.contains(&i16::MIN));
    let ring = Box::leak(Box::new(Ring::<4096>::new()));
    let mut tap = Capture::new();
    tap.set_sink(ring);
    let open = Controls {
        level: 255,
        open: [true; 2],
    };
    tap.controls(open);
    for _ in 0..960 {
        tap.frame([i32::MAX, i32::MIN]);
    }
    ring.pop(&mut vec![0; ring.len()]);
    tap.controls(Controls::default());
    for _ in 0..960 {
        tap.frame([i32::MAX; 2]);
    }
    let mut pcm = vec![1; ring.len()];
    ring.pop(&mut pcm);
    assert!(
        pcm.iter().all(|&x| x == 0),
        "closed controls suppress tails immediately"
    );
    tap.controls(open);
    for _ in 0..960 {
        tap.frame([0; 2]);
    }
    let mut pcm = vec![1; ring.len()];
    ring.pop(&mut pcm);
    assert!(
        pcm.iter().all(|&x| x == 0),
        "old analogue state cannot reappear"
    );
}

#[test]
fn coupling_capacitor_rejects_dc_with_the_nominal_half_hertz_corner() {
    // 0.25 Hz is below the 0.528754 Hz coupling corner. Long enough to
    // discard startup; use the amplitude ratio, not a coefficient fixture.
    let pcm = capture(0.25, 100_000., 10.0);
    let rms = (pcm[288000..]
        .iter()
        .map(|&x| f64::from(x).powi(2))
        .sum::<f64>()
        / 192000.)
        .sqrt();
    let gain = rms * 256. * 2f64.sqrt() / 100_000.;
    let expected =
        18.87647236484446 * 0.25 / (0.25f64.powi(2) + 0.5287539637604496f64.powi(2)).sqrt();
    assert!(
        (gain / expected - 1.).abs() < 0.015,
        "AC coupling: {gain} vs {expected}"
    );
}
