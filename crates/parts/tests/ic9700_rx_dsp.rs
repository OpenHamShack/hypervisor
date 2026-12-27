use parts::iq::{Chain, Mode, ic9700::{Controls, Profile, checksum}};

fn synthetic(key: u32, c: [f32; 4]) -> Vec<u8> {
    let mut b = b"IHVDSP01".to_vec();
    b.extend(0u32.to_le_bytes()); b.extend(1u32.to_le_bytes());
    b.extend(0u32.to_le_bytes()); b.extend(key.to_le_bytes());
    b.extend(0.5f32.to_le_bytes()); b.extend(1u32.to_le_bytes());
    for v in c { b.extend(v.to_le_bytes()); }
    b.resize(256, 0);
    repair(&mut b); b
}
fn repair(b: &mut [u8]) { let sum = checksum(&b[12..]); b[8..12].copy_from_slice(&sum.to_le_bytes()); }
fn parse(b: Vec<u8>) -> Result<Profile, &'static str> { Profile::parse(Box::leak(b.into_boxed_slice())) }

#[test]
fn parser_bounds_poles_checksum_and_duplicates() {
    let good = synthetic(0x01400070, [0., 0.5, 0., 0.]);
    assert!(parse(good.clone()).is_ok());
    let mut b = good.clone(); b[80] = 1; assert!(parse(b).is_err());
    let mut b = good.clone(); b[32..36].copy_from_slice(&1.0f32.to_le_bytes()); repair(&mut b);
    assert!(parse(b).is_err(), "a pole on the unit circle");
    for x in [f32::NAN, f32::INFINITY, -1.1] {
        assert!(parse(synthetic(0x01400070, [x, 0., 0., 0.])).is_err());
    }
    let mut b = good.clone(); b.extend_from_slice(&good[16..]);
    b[12..16].copy_from_slice(&2u32.to_le_bytes()); repair(&mut b); assert!(parse(b).is_err());
    assert!(parse(good[..good.len() - 1].to_vec()).is_err());
}

#[test]
fn word_decoding_preserves_edges_shift_orientation_and_enable_parameters() {
    let mut c = Controls { passband: 0x01400070, ..Controls::default() };
    let edges = c.edges().unwrap(); assert_eq!((edges.low, edges.high), (0, 2800));
    c.passband |= 1 << 29;
    let edges = c.edges().unwrap(); assert_eq!((edges.low, edges.high), (-2800, 0));
    c.passband = 0x800a1ffb; c.mode = 2 << 8;
    let edges = c.edges().unwrap(); assert_eq!((edges.low, edges.high), (-275, 225));
    c.passband = 0x80270000; c.mode = 12 << 8;
    let edges = c.edges().unwrap(); assert_eq!((edges.low, edges.high), (-7500, 7500));
    c.mode = 17 << 8; assert!(c.edges().is_none());
    c.nb = 0x0008_3264; c.nr = 0x4; c.notch = 0x0081_012c;
    assert_eq!(c.nb_fields(), (100, 50, 8));
    assert_eq!(c.nr_level(), 4);
    assert_eq!(c.notch_fields(), (true, 300, 1));
}

#[test]
fn profile_changes_rate_once_and_missing_controls_clear_old_filter() {
    let key = 0x01400070;
    let p = parse(synthetic(key, [0., 0.5, 0., 0.])).unwrap();
    let mut a = Chain::<128>::new(192_000, 145_000_000);
    a.tune(145_000_000, Mode::Usb);
    let c = Controls { passband: key, ..Controls::default() };
    a.set_ic9700_profile(Some(p), c).unwrap(); assert_eq!(a.audio_rate, 48_000);
    for _ in 0..128 { a.push([100, 0]); }
    a.set_ic9700_profile(Some(p), c).unwrap();
    assert!(a.set_ic9700_profile(Some(p), Controls { enable: 1 << 13, ..c }).is_err());
    assert_eq!(a.audio_rate, 24_000);
    assert!(a.set_ic9700_profile(Some(p), Controls { passband: key + 1, ..c }).is_err());
    a.tune(145_000_000, Mode::Am);
    assert!(a.set_ic9700_profile(Some(p), c).is_err(), "a mode transition must not use stale controls");
    let mut unsupported = Chain::<128>::new(44_100, 0);
    assert!(unsupported.set_ic9700_profile(Some(p), c).is_err());
    assert_eq!(unsupported.audio_rate, 22_050);
}

#[test]
fn captured_wide_records_cannot_bypass_unresolved_fabric_stages() {
    // One original synthetic section for each selector, side and shape.
    // A valid matching record must not make an unsupported path usable.
    let mut bytes = synthetic(0, [0., 0.5, 0., 0.]);
    bytes.truncate(16);
    bytes[12..16].copy_from_slice(&256u32.to_le_bytes());
    for side in 0..2 {
        for shape in 0..2 {
            for width in 0..64 {
                let key = 1 << 31 | shape << 30 | side << 29 | width << 16 | 120;
                bytes.extend_from_slice(&synthetic(key, [0., 0.5, 0., 0.])[16..]);
            }
        }
    }
    repair(&mut bytes);
    let profile = parse(bytes).unwrap();
    for side in 0..2 {
        for shape in 0..2 {
            let flags = 1 << 31 | shape << 30 | side << 29 | 120;
            for width in 0..64 {
                // Even an otherwise supported mode cannot supply the
                // missing selector-controlled stages from this record.
                for case in [0, 1, 2, 3, 10] {
                    let controls = Controls { passband: flags | width << 16,
                        mode: case << 8, ..Controls::default() };
                    assert_eq!(profile.channel(controls).is_some(), width < 11);
                }
            }
            let mode = if side == 0 { Mode::Cw } else { Mode::Cwr };
            let narrow = Controls { passband: flags | 10 << 16,
                mode: (2 + side) << 8, ..Controls::default() };
            let mut chain = Chain::<128>::new(96_000, 0);
            chain.tune(0, mode);
            let mut fallback = Chain::<128>::new(96_000, 0);
            fallback.tune(0, mode);
            for width in 11..64 {
                chain.set_ic9700_profile(Some(profile), narrow).unwrap();
                for _ in 0..128 { chain.push([3000, -1000]); }
                assert_eq!(chain.audio_rate, 48_000);
                let wide = Controls { passband: flags | width << 16, ..narrow };
                assert!(chain.set_ic9700_profile(Some(profile), wide).is_err());
                assert_eq!(chain.audio_rate, fallback.audio_rate);
                fallback.reset();
                for n in 0..512 {
                    let input = [n * 17 % 3000, n * 31 % 2000];
                    assert_eq!(chain.push(input), fallback.push(input),
                        "fallback after selector {width}, side {side}, shape {shape}, sample {n}");
                }
            }
        }
    }
    // The selector test must not accidentally reject edge-format records.
    let key = 332 << 16 | 108;
    let edge = parse(synthetic(key, [0., 0.5, 0., 0.])).unwrap();
    assert!(edge.channel(Controls { passband: key, ..Controls::default() }).is_some());
}

#[cfg(feature = "snapshot")]
#[test]
fn snapshot_resumes_filter_phase_and_rejects_a_different_private_binding() {
    use hv_core::snapshot::{State, Write};
    struct Bytes(Vec<u8>);
    impl Write for Bytes {
        fn bytes(&mut self, b: &[u8]) -> hv_core::snapshot::Result<()> { self.0.extend(b); Ok(()) }
    }
    let key = 0x01400070;
    let p = parse(synthetic(key, [0., 0.5, 0., 0.])).unwrap();
    let c = Controls { passband: key, ..Controls::default() };
    let make = |profile| {
        let mut s = Chain::<128>::new(96_000, 0);
        s.tune(0, Mode::Usb); s.set_ic9700_profile(Some(profile), c).unwrap(); s
    };
    let mut a = make(p);
    for n in 0..137 { a.push([n, 97]); }
    let mut saved = Bytes(vec![]); a.save(&mut saved).unwrap();
    let mut b = make(p); b.load(&mut &saved.0[..]).unwrap();
    for n in 0..1024 {
        if n % 17 == 0 { b.set_ic9700_profile(Some(p), c).unwrap(); }
        assert_eq!(a.push([n, -51]), b.push([n, -51]));
    }
    let wrong = parse(synthetic(key, [0., 0.4, 0., 0.])).unwrap();
    assert!(make(wrong).load(&mut &saved.0[..]).is_err());
}

#[test]
fn agc_time_indices_am_offset_and_off_are_separate_from_preset_names() {
    let c = Controls { enable: 1 << 8, ..Controls::default() };
    for (index, ms) in [(0,100), (2,300), (7,2000), (12,6000)] {
        assert_eq!(Controls { agc: index, ..c }.agc_release_ms(), Some(ms));
    }
    for (index, ms) in [(7,3000), (9,5000), (11,7000)] {
        assert_eq!(Controls { mode: 10 << 8, agc: index, ..c }.agc_release_ms(), Some(ms));
    }
    assert_eq!(Controls { enable: 0, ..c }.agc_release_ms(), None);
    assert_eq!(Controls { agc: 15, ..c }.agc_release_ms(), None);
    assert_eq!(Controls { mode: 12 << 8, ..c }.agc_release_ms(), None);
}

#[test]
fn relative_agc_step_response_and_gain_bound_are_independent_of_sample_rate() {
    use parts::iq::ic9700::{Agc, AgcConfig};
    let config = AgcConfig { target: 1000., attack_ms: 2, max_gain: 8. };
    for rate in [12_000, 24_000, 48_000, 96_000] {
        for (index, ms) in [(2,300), (7,2000), (12,6000)] {
            let c = Controls { enable: 1 << 8, agc: index, ..Controls::default() };
            let mut a = Agc::new(rate, c, config).unwrap();
            for _ in 0..rate / 10 { a.push([10_000, 0]); }
            assert!((a.envelope() - 10_000.).abs() < 0.01);
            let start = a.envelope();
            let samples = rate * ms / 1000;
            for _ in 0..samples { a.push([0, 0]); }
            let expected = start * (1. - 1. / (1. + rate as f64 * ms as f64 / 1000.)).powi(samples as i32);
            assert!((a.envelope() - expected).abs() < 1e-6);
            assert!((a.envelope() / start - (-1f64).exp()).abs() < 0.0001);
            for _ in 0..samples * 10 { a.push([0, 0]); }
            assert!(a.push([1, 0])[0] <= 8);
        }
    }
}

#[cfg(feature = "table-rx")]
#[test]
fn table_selection_preserves_agc_timing_regardless_of_configuration_order() {
    use parts::iq::{ic9700::AgcConfig, tables::Tables};
    // Original synthetic analytic tables and two-tap unity FIRs. No Icom data.
    let mut bytes = b"IHVRX002".to_vec();
    bytes.extend(96_000u32.to_le_bytes());
    bytes.extend((1u32 << 20).to_le_bytes());
    bytes.extend(0u32.to_le_bytes());
    for words in [&[0i32, 1, 0, -1][..], &[1, 0, -1, 0], &[0, 1], &[1, 2]] {
        bytes.extend((words.len() as u32).to_le_bytes());
        for word in words { bytes.extend(word.to_le_bytes()); }
    }
    for _ in 0..5 {
        bytes.extend(2u32.to_le_bytes());
        for word in [1i32 << 29, 0, 1 << 29, 0] { bytes.extend(word.to_le_bytes()); }
    }
    let sum = bytes[8..16].iter().chain(&bytes[20..]).fold(
        2166136261u32, |a, &b| (a ^ b as u32).wrapping_mul(16777619));
    bytes[16..20].copy_from_slice(&sum.to_le_bytes());
    let tables = Tables::parse(Box::leak(bytes.into_boxed_slice())).unwrap();
    let controls = Controls { enable: 1 << 8, agc: 2, ..Controls::default() };
    let config = Some(AgcConfig { target: 1000., attack_ms: 2, max_gain: 8. });
    for rate in [96_000, 192_000] {
        let mut before = Chain::<128>::new(rate, 0);
        before.set_ic9700_agc(controls, config).unwrap();
        assert!(before.use_tables(tables));
        let mut after = Chain::<128>::new(rate, 0);
        assert!(after.use_tables(tables));
        after.set_ic9700_agc(controls, config).unwrap();
        before.tune(0, Mode::Usb); after.tune(0, Mode::Usb);
        // A strong step exercises attack, followed by a weaker recovery.
        for n in 0..rate / 2 {
            let input = [if n < rate / 10 { 10_000 } else { 100 }, 0];
            if n % 1024 == 0 { before.set_ic9700_agc(controls, config).unwrap(); }
            assert_eq!(before.push(input), after.push(input), "AGC configuration order at {rate} Hz, sample {n}");
        }
        assert_eq!(before.level, after.level);
    }
}

#[test]
fn agc_bank_expansion_preserves_metadata_and_never_treats_codes_as_audio_gain() {
    use parts::iq::ic9700::CalibrationBank;
    let mut bytes = Vec::new();
    for n in 0u32..256 { bytes.extend((n*n + 37*n).to_le_bytes()); }
    for v in [11u32, 23, 41, 59] { bytes.extend(v.to_le_bytes()); }
    let b = CalibrationBank::parse_aligned(&bytes).unwrap();
    assert_eq!(b.metadata(), [11, 23, 41, 59]);
    let records = b.processing_records();
    for n in 0..255 { assert_eq!(records[n], [2*n as u32+38, n as u32*n as u32+37*n as u32]); }
    assert_eq!(records[255], [0, 255*255+37*255]);
    bytes[0] = 1; assert!(CalibrationBank::parse_aligned(&bytes).is_err());
}

fn amplitude(pcm: &[i16], hz: f64, rate: u32) -> f64 {
    let pcm = &pcm[pcm.len()/2..];
    let mut z = [0., 0.];
    for (n, &v) in pcm.iter().enumerate() {
        let phase = core::f64::consts::TAU * hz * n as f64 / rate as f64;
        z[0] += v as f64 * phase.cos(); z[1] += v as f64 * phase.sin();
    }
    2. * (z[0]*z[0] + z[1]*z[1]).sqrt() / pcm.len() as f64
}

#[test]
fn relative_demodulation_levels_follow_signal_units_at_every_source_rate() {
    for rate in [12_000, 24_000, 48_000, 96_000] {
        for (mode, expected, hz) in [(Mode::Usb,4000.,1000.), (Mode::Lsb,4000.,1000.),
            (Mode::Cw,4000.,700.), (Mode::Am,2000.,1000.), (Mode::Fm,3276.8,1000.)] {
            let mut c = Chain::<128>::new(rate, 145_000_000);
            c.set_ic9700_demodulation(true); c.tune(145_000_000, mode);
            let mut pcm = vec![];
            for n in 0..rate {
                let t = n as f64 / rate as f64;
                let audio_phase = core::f64::consts::TAU * 1000. * t;
                let (phase, envelope) = match mode {
                    Mode::Am => (0., 4000. * (1. + 0.25*audio_phase.cos())),
                    Mode::Fm => (0.6*audio_phase.sin(), 4000.),
                    Mode::Cw => (0., 2000.),
                    Mode::Lsb => (-audio_phase, 2000.),
                    _ => (audio_phase, 2000.),
                };
                let raw = [(phase.cos()*envelope).round() as i32, (phase.sin()*envelope).round() as i32];
                if let Some(v) = c.push(raw) { pcm.push(v); }
            }
            let actual = amplitude(&pcm, hz, c.audio_rate);
            assert!((actual/expected-1.).abs() < 0.035, "{mode:?} {rate}: {actual} != {expected}");
        }
    }
}

#[test]
fn streaming_sos_matches_private_scipy_response() {
    let Ok(path) = std::env::var("ICOM_9700_DSP_PROFILE") else {
        eprintln!("SKIP: ICOM_9700_DSP_PROFILE not supplied; no private Nios response claim"); return;
    };
    let p = parse(std::fs::read(&path).unwrap()).unwrap();
    let oracle = std::fs::read(std::path::Path::new(&path).with_file_name("response.oracle")).unwrap();
    assert_eq!(&oracle[..8], b"IHVORC01");
    let mut at = 8;
    fn u32_at(b: &[u8], at: &mut usize) -> u32 {
        let v = u32::from_le_bytes(b[*at..*at+4].try_into().unwrap()); *at += 4; v
    }
    let count = u32_at(&oracle, &mut at);
    assert!(count > 0);
    for _ in 0..count {
        let kind = u32_at(&oracle, &mut at);
        let key = u32_at(&oracle, &mut at);
        let n = u32_at(&oracle, &mut at) as usize;
        let mut expected = vec![];
        for _ in 0..n {
            let f = u32_at(&oracle, &mut at) as f64;
            let amplitude = f64::from_le_bytes(oracle[at..at+8].try_into().unwrap()); at += 8;
            let w = -core::f64::consts::TAU * f / 48_000.;
            expected.push((amplitude, [w.cos(), w.sin()], [1., 0.], [0., 0.]));
        }
        let c = Controls { passband: key, notch: key, ..Controls::default() };
        let mut filter = if kind == 0 { p.channel(c) } else { p.manual_notch(c) }.unwrap();
        // Long impulse response also resolves the narrow 50 Hz case.
        for t in 0..96_000 {
            let y = filter.push([if t == 0 { 1. } else { 0. }, 0.])[0];
            for (_, step, phase, sum) in &mut expected {
                sum[0] += y * phase[0]; sum[1] += y * phase[1];
                *phase = [phase[0] * step[0] - phase[1] * step[1], phase[0] * step[1] + phase[1] * step[0]];
            }
        }
        for (reference, _, _, sum) in expected {
            let actual = (sum[0]*sum[0] + sum[1]*sum[1]).sqrt();
            assert!((actual - reference).abs() < 2e-6 + reference * 1e-4,
                "kind {kind} key {key:08x}: {actual} != {reference}");
        }
    }
    assert_eq!(at, oracle.len());
}

#[test]
fn private_channel_and_notch_responses_survive_translation_and_demodulation() {
    let Ok(path) = std::env::var("ICOM_9700_DSP_PROFILE") else {
        eprintln!("SKIP: private Nios end-to-end profile not supplied"); return;
    };
    let p = parse(std::fs::read(&path).unwrap()).unwrap();
    let oracle = std::fs::read(std::path::Path::new(&path).with_file_name("response.oracle")).unwrap();
    let mut reference = std::collections::BTreeMap::new();
    let u = |at| u32::from_le_bytes(oracle[at..at+4].try_into().unwrap());
    let mut at = 12;
    for _ in 0..u(8) {
        let (kind, key, count) = (u(at), u(at+4), u(at+8)); at += 12;
        for _ in 0..count {
            let hz = u(at);
            let gain = f64::from_le_bytes(oracle[at+4..at+12].try_into().unwrap()); at += 12;
            reference.insert((kind, key, hz), gain);
        }
    }
    for (mode, case, key, tone, notch) in [
        (Mode::Usb, 0, 0x0140_0078, 1000i32, None),
        (Mode::Usb, 0, 0x4140_0078, 1000, None),
        (Mode::Usb, 0, 0x0140_0078, 4000, None),
        (Mode::Usb, 0, 0x4140_0078, 4000, None),
        (Mode::Lsb, 1, 0x2140_0078, -500, None),
        (Mode::Lsb, 1, 0x2140_0078, -3000, None),
        (Mode::Cw, 2, 0x800a_0078, 600, None),
        (Mode::Usb, 0, 0x0140_0078, 1500, Some(300)),
    ] {
        let controls = Controls { passband: key, mode: case << 8,
            enable: if notch.is_some() { 1 << 6 } else { 0 }, notch: notch.unwrap_or(0), ..Controls::default() };
        let mut c = Chain::<128>::new(48_000, 0);
        c.set_ic9700_demodulation(true); c.tune(0, mode);
        c.set_ic9700_profile(Some(p), controls).unwrap();
        let mut samples = vec![];
        for n in 0..48_000 {
            let phase = core::f64::consts::TAU * tone as f64 * n as f64 / 48_000.;
            samples.push(c.push([(3000.*phase.cos()).round() as i32,
                (3000.*phase.sin()).round() as i32]).unwrap());
        }
        let frequency = (12_000 + tone) as u32;
        let gain = reference[&(0, key, frequency)]
            * notch.map_or(1., |key| reference[&(1, key, frequency)]);
        let expected = 6000. * gain;
        let actual = amplitude(&samples, tone.unsigned_abs() as f64, 48_000);
        assert!((actual - expected).abs() < 2. + expected * 0.01,
            "{mode:?} {key:08x} {tone} Hz notch {notch:?}: {actual} != {expected}");
    }
}
