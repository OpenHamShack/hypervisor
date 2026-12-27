use parts::iq::{
    Chain, IfFilter, Mode,
    frontend9700::{Curve, POINTS, Path, Point, Switches, Table},
};
use parts::rflink::RfSink;

fn switches(path: Path, preamp: bool, att: bool) -> Switches {
    let (s8, s16) = match path {
        Path::Vhf => ((if preamp { 4 } else { 0 }) | if att { 16 } else { 0 }, 0),
        Path::Uhf => ((if preamp { 32 } else { 0 }) | if att { 128 } else { 0 }, 0),
        _ => (
            0,
            (if preamp { 0x1000 } else { 0x2000 }) | if att { 0x8000 } else { 0 },
        ),
    };
    Switches::from_port10(path, s8, s16)
}
fn curve(points: &[(u64, i16)]) -> Curve {
    let mut p = [Point::default(); POINTS];
    for (out, &(rf_hz, db10)) in p.iter_mut().zip(points) {
        *out = Point { rf_hz, db10 };
    }
    Curve {
        points: p,
        len: points.len() as u8,
    }
}
fn tone(n: usize, hz: f64, rate: f64, peak: f64) -> [i32; 2] {
    let phase = std::f64::consts::TAU * hz * n as f64 / rate;
    [
        (peak * phase.cos()).round() as i32,
        (peak * phase.sin()).round() as i32,
    ]
}
fn rms(pcm: &[i16]) -> f64 {
    (pcm.iter().map(|&v| (v as f64).powi(2)).sum::<f64>() / pcm.len() as f64).sqrt()
}
#[derive(Default)]
struct If(Vec<i16>);
impl RfSink for If {
    fn audio(&mut self, _: u32, _: &[i16]) {}
    fn off(&mut self) {}
    fn if_audio(&mut self, pcm: &[i16]) {
        self.0.extend_from_slice(pcm);
    }
}
fn run(
    path: Path,
    preamp: bool,
    att: bool,
    table: Option<&Table>,
    hz: f64,
) -> (f64, f64, i32, i16) {
    let centre = match path {
        Path::Vhf => 145_000_000,
        Path::Uhf => 435_000_000,
        _ => 1_280_000_000,
    };
    let mut c = Chain::<512>::new(48_000, centre);
    c.tune(centre, Mode::Usb);
    c.set_if_filter(Some(IfFilter::modelled(Mode::Usb, 3000)));
    c.set_ic9700_frontend(table, path, switches(path, preamp, att))
        .unwrap();
    let mut af = vec![];
    let mut if_out = If::default();
    for n in 0..12_288 {
        let raw = tone(n, hz, 48_000., 800.);
        c.receive_if(raw, &mut if_out);
        if let Some(v) = c.push(raw) {
            af.push(v);
        }
    }
    c.finish_if(&mut if_out);
    let mut bins = [0; 512];
    assert!(c.sweep(&mut bins));
    (
        rms(&af[af.len() / 2..]),
        rms(&if_out.0[if_out.0.len() / 2..]),
        c.level_dbfs10(),
        *bins.iter().max().unwrap(),
    )
}

#[test]
fn nominal_controls_affect_af_if_meter_and_scope_before_demodulation() {
    for path in [Path::Vhf, Path::Uhf, Path::IfA, Path::IfB] {
        let baseline = run(path, false, false, Some(&Table::NOMINAL), 1000.);
        let bypass = run(path, false, false, None, 1000.);
        assert_eq!(
            baseline, bypass,
            "unfitted path baseline is an explicit relative unity reference"
        );
        for (preamp, att) in [(true, false), (false, true), (true, true)] {
            let e = Table::NOMINAL
                .evaluate(path, switches(path, preamp, att))
                .unwrap();
            assert!(e.unknown_terms > 0 && !e.selectivity_known);
            let result = run(path, preamp, att, Some(&Table::NOMINAL), 1000.);
            let expected = 10f64.powf(e.relative_db10 as f64 / 200.);
            assert!(
                (result.0 / baseline.0 - expected).abs() < 0.025,
                "{path:?} AF"
            );
            assert!(
                (result.1 / baseline.1 - expected).abs() < 0.025,
                "{path:?} IF"
            );
            assert!(
                (result.2 - baseline.2 - e.relative_db10 as i32).abs() < 12,
                "{path:?} meter"
            );
            assert!(
                (result.3 - baseline.3 - e.relative_db10).abs() < 12,
                "{path:?} scope"
            );
        }
    }
    let mut fitted = Table::NOMINAL;
    fitted.paths[Path::IfB as usize].budget.preamp_db10 = [Some(-30), Some(170)];
    assert_eq!(
        fitted
            .evaluate(Path::IfB, switches(Path::IfB, true, false))
            .unwrap()
            .relative_db10,
        200
    );
    assert_eq!(
        fitted
            .evaluate(Path::IfA, switches(Path::IfA, true, false))
            .unwrap()
            .relative_db10,
        0
    );
}

#[test]
fn fitted_selectivity_filters_both_complex_sides_at_absolute_rf_frequency() {
    let mut fitted = Table::NOMINAL;
    fitted.paths[0].selectivity[0] = Some(curve(&[
        (144_976_000, -400),
        (144_999_000, -400),
        (145_003_000, 0),
        (145_024_000, 0),
    ]));
    // Both test tones lie outside the channel filter. Scope still sees the
    // preceding analog model. Asymmetric rejection must retain complex sign.
    for (hz, expected_db10) in [(-8000., -400), (8000., 0)] {
        let reference = run(Path::Vhf, false, false, None, hz);
        let filtered = run(Path::Vhf, false, false, Some(&fitted), hz);
        assert!(
            (filtered.3 - reference.3 - expected_db10).abs() < 12,
            "{hz}: {filtered:?} vs {reference:?}"
        );
    }
    // The preamp route has an independent response, initially unmeasured.
    assert_eq!(fitted.paths[0].selectivity[1], None);
}

#[test]
fn response_changes_flush_old_samples_and_invalid_tables_clear_previous_response() {
    let mut c = Chain::<128>::new(48_000, 145_000_000);
    c.tune(145_000_000, Mode::Usb);
    let off = switches(Path::Vhf, false, false);
    let mut table = Table::NOMINAL;
    table.paths[0].selectivity[0] = Some(curve(&[(144_976_000, -20), (145_024_000, -60)]));
    c.set_ic9700_frontend(Some(&table), Path::Vhf, off).unwrap();
    for n in 0..6000 {
        c.push(tone(n, 1000., 48_000., 1000.));
    }
    c.set_ic9700_frontend(None, Path::Vhf, off).unwrap();
    for _ in 0..300 {
        if let Some(v) = c.push([0, 0]) {
            assert_eq!(v, 0);
        }
    }
    table.paths[0].selectivity[0].as_mut().unwrap().len = 9;
    assert!(c.set_ic9700_frontend(Some(&table), Path::Vhf, off).is_err());
    table.paths[0].selectivity[0] = Some(curve(&[(145_000_000, 0), (145_000_000, -10)]));
    assert!(c.set_ic9700_frontend(Some(&table), Path::Vhf, off).is_err());
    table.paths[0].selectivity[0] = None;
    table.paths[0].budget.att_db10 = Some(-100);
    assert!(c.set_ic9700_frontend(Some(&table), Path::Vhf, off).is_err());
}

#[cfg(feature = "snapshot")]
#[test]
fn snapshot_and_repeated_configuration_preserve_both_filter_histories() {
    use hv_core::snapshot::{Result, State, Write};
    struct Bytes(Vec<u8>);
    impl Write for Bytes {
        fn bytes(&mut self, b: &[u8]) -> Result<()> {
            self.0.extend_from_slice(b);
            Ok(())
        }
    }
    let mut table = Table::NOMINAL;
    table.paths[2].selectivity[1] = Some(curve(&[(1_279_976_000, -200), (1_280_024_000, 0)]));
    let s = switches(Path::IfA, true, false);
    let mut a = Chain::<128>::new(48_000, 1_280_000_000);
    a.tune(1_280_000_000, Mode::Usb);
    a.set_if_filter(Some(IfFilter::modelled(Mode::Usb, 3000)));
    a.set_ic9700_frontend(Some(&table), Path::IfA, s).unwrap();
    let mut discarded = If::default();
    for n in 0..777 {
        let raw = tone(n, 1000., 48_000., 500.);
        a.receive_if(raw, &mut discarded);
        a.push(raw);
    }
    let mut saved = Bytes(vec![]);
    a.save(&mut saved).unwrap();
    let mut b = Chain::<128>::new(48_000, 1_280_000_000);
    b.load(&mut &saved.0[..]).unwrap();
    let mut left = If::default();
    let mut right = If::default();
    for n in 777..3000 {
        if n % 71 == 0 {
            a.set_ic9700_frontend(Some(&table), Path::IfA, s).unwrap();
        }
        let raw = tone(n, 1000., 48_000., 500.);
        a.receive_if(raw, &mut left);
        b.receive_if(raw, &mut right);
        assert_eq!(a.push(raw), b.push(raw));
    }
    a.finish_if(&mut left);
    b.finish_if(&mut right);
    assert_eq!(left.0, right.0);
}
