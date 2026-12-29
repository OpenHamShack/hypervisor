//! Source-dependent regression baseline, not SHARC/silicon qualification.
//! All stimuli and limits are original synthetic signals. Metrics describe
//! the existing relative model; no private constants or firmware are needed.
use super::{
    tests::{amplitude, command, setup},
    *,
};
use parts::iq::{Chain, Mode, ScopeConfig, Tuning};
use rza1::spi::SpiTarget;
use std::f64::consts::TAU;

const RF: u32 = 14_100_000;
const FS: usize = 48_000;

/// The CPU's idle poll at `now`, which a due S-meter report answers.
fn poll(d: &mut IfDsp, now: u64) {
    d.enable(now, true);
    for b in 0x8000_0000u32.to_be_bytes() {
        d.transfer(now, b);
    }
    d.enable(now, false);
}

struct Measurement {
    tone: f64,
    meter: u16,
    points: Vec<u16>,
}

// Exercise I/Q -> channel filter -> adapter -> codec clock -> PCM, plus the
// packed scope link and asynchronous meter reply. Keep the source ahead of
// the codec by the elastic buffer's normal prefill, then advance together.
fn measure(hz: f64, level: f64, af: u8, span: u32) -> Measurement {
    let (mut dsp, mut audio, speaker, _) = setup(RF);
    command(&mut dsp, 0x5000_0000 | af as u32);
    command(&mut dsp, 0x3000_0000 | (span / 1000) << 8);
    audio.controls(&dsp);
    let mut dv = crate::dvdsp::DvDsp::new();
    let mut sink = Receive {
        dsp: &mut dsp,
        audio: &mut audio,
        dv: &mut dv,
    };
    let mut chain = Chain::<2048, 2048>::new(FS as u32, RF as i64);
    let mut scope = ScopeConfig::new(RF as i64, FS as u32);
    scope.average_shift = 0;
    chain.configure(Tuning {
        hz: RF as i64,
        mode: Mode::Usb,
        scope,
    });
    for start in (0..24_000).step_by(36) {
        for n in start..start + 36 {
            let phase = TAU * hz * n as f64 / FS as f64;
            chain.receive(
                [(level * phase.cos()) as i32, (level * phase.sin()) as i32],
                &mut sink,
            );
        }
        chain.finish(&mut sink);
        if start >= 12_000 {
            sink.audio
                .step((start + 36) as u64 * 1_000_000_000 / FS as u64, true);
        }
    }
    let mut pcm = vec![0; 16_384];
    let count = speaker.pop(&mut pcm);
    assert!(count >= 9600, "codec source must produce enough PCM");
    let tone = amplitude(&pcm[count - 9600..count], hz);
    let meter = sink.dsp.level;
    poll(sink.dsp, 1_000_000_000);
    assert!(sink.dsp.reply_waiting(1_001_000_000));
    let mut reply = 0u32;
    sink.dsp.enable(1_001_000_000, true);
    for _ in 0..4 {
        reply = (reply << 8) | sink.dsp.transfer(1_001_000_000, 0xff) as u32;
    }
    sink.dsp.enable(1_001_000_000, false);
    assert_eq!(reply, 0x1000_0000 | (meter as u32) << 16);
    // Align to the next DMA-boundary header; each row owns its tag/data.
    let mut header = false;
    for _ in 0..2000 {
        if sink.audio.scope.word() >> 30 == 1 {
            header = true;
            break;
        }
    }
    assert!(header, "scope must emit a row header");
    let mut points = Vec::new();
    for _ in 0..POINTS.div_ceil(2) {
        let word = sink.audio.scope.word();
        assert_eq!(word >> 30, 2);
        points.push(((word >> 8) & 511) as u16);
        points.push(((word >> 17) & 511) as u16);
    }
    points.truncate(POINTS);
    Measurement {
        tone,
        meter,
        points,
    }
}

#[test]
fn synthetic_iq_gain_steps_are_monotonic_and_leave_meter_before_af() {
    let mut previous = -1.0;
    let mut meter = None;
    for af in [0, 32, 64, 128, 192, 255] {
        let m = measure(1000.0, 2000.0, af, 48_000);
        assert!(m.tone > previous);
        if af == 0 {
            assert!(m.tone < 1.0);
        }
        if af == 255 {
            assert!((3800.0..4200.0).contains(&m.tone));
        }
        assert_eq!(*meter.get_or_insert(m.meter), m.meter);
        println!(
            "705 baseline gain index={af} amplitude={:.2} meter={}",
            m.tone, m.meter
        );
        previous = m.tone;
    }
}

#[test]
fn synthetic_iq_usb_edges_attenuate_both_sides_of_the_fixed_passband() {
    let centre = measure(1000.0, 2000.0, 255, 48_000).tone;
    // The finite FIR has transition bands; stopband probes lie 800 Hz
    // beyond each nominal edge. Avoid DC's different amplitude convention.
    for (hz, lo, hi) in [
        (-600.0, 0.0, 0.04),
        (200.0, 0.40, 0.65),
        (400.0, 0.80, 1.10),
        (2800.0, 0.80, 1.10),
        (3000.0, 0.40, 0.65),
        (3800.0, 0.0, 0.04),
    ] {
        let ratio = measure(hz, 2000.0, 255, 48_000).tone / centre;
        assert!((lo..hi).contains(&ratio), "USB {hz} Hz ratio {ratio}");
        println!(
            "705 baseline selectivity hz={hz} relative_db={:.2}",
            20.0 * ratio.max(1e-9).log10()
        );
    }
}

#[test]
fn synthetic_iq_level_ramp_reaches_the_wire_meter_without_agc_compression() {
    let (mut dsp, mut audio, _, _) = setup(RF);
    let mut dv = crate::dvdsp::DvDsp::new();
    let mut sink = Receive {
        dsp: &mut dsp,
        audio: &mut audio,
        dv: &mut dv,
    };
    let mut chain = Chain::<2048, 2048>::new(FS as u32, RF as i64);
    chain.tune(RF as i64, Mode::Usb);
    let mut previous = None;
    // One continuous source, with 250 ms per level; retain FIR/level history.
    for (step, level) in [125.0, 250.0, 500.0, 1000.0, 2000.0, 4000.0]
        .into_iter()
        .enumerate()
    {
        for n in step * 12000..(step + 1) * 12000 {
            let phase = TAU * 1000.0 * n as f64 / FS as f64;
            chain.receive(
                [(level * phase.cos()) as i32, (level * phase.sin()) as i32],
                &mut sink,
            );
        }
        chain.finish(&mut sink);
        let db10 = chain.level_dbfs10();
        let raw = sink.dsp.level;
        if let Some((last_db10, last_raw)) = previous {
            assert!(
                (55..=65).contains(&(db10 - last_db10)),
                "+6.02 dB per source step"
            );
            assert!(raw > last_raw);
        }
        let now = (step + 1) as u64 * 250_000_000;
        poll(sink.dsp, now);
        let now = now + 1_000_000;
        sink.dsp.enable(now, true);
        let mut reply = 0u32;
        for _ in 0..4 {
            reply = reply << 8 | sink.dsp.transfer(now, 0xff) as u32;
        }
        sink.dsp.enable(now, false);
        assert_eq!(reply, 0x1000_0000 | (raw as u32) << 16);
        println!("705 baseline ramp iq={level} dbfs10={db10} meter={raw}");
        previous = Some((db10, raw));
    }
}

#[test]
fn synthetic_iq_scope_peak_tracks_span_and_zeros_uncaptured_edges() {
    for span in [12_000, 48_000, 96_000] {
        let m = measure(2250.0, 2000.0, 255, span);
        let peak = *m.points.iter().max().unwrap();
        let bins: Vec<_> = m
            .points
            .iter()
            .enumerate()
            .filter(|(_, v)| **v == peak)
            .map(|(i, _)| i)
            .collect();
        let expected = POINTS as f64 * (0.5 + 2250.0 / span as f64);
        assert!(
            bins.iter().any(|&p| (p as f64 - expected).abs() <= 2.0),
            "span {span}: {bins:?} vs {expected}"
        );
        assert!(peak > *m.points.iter().min().unwrap() + 50);
        if span > FS as u32 {
            assert!(
                m.points[..100]
                    .iter()
                    .chain(&m.points[POINTS - 100..])
                    .all(|&v| v == 0)
            );
        }
        println!("705 baseline scope span={span} peak_bins={bins:?} raw={peak}");
    }
}
