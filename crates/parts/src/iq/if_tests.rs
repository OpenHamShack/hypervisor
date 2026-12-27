use super::*;
use crate::rflink::RfSink;
use std::{f64::consts::PI, vec::Vec};
#[derive(Default)]
struct Capture { pcm: Vec<i16> }
impl RfSink for Capture {
    fn audio(&mut self, _: u32, _: &[i16]) {}
    fn if_audio(&mut self, pcm: &[i16]) { self.pcm.extend(pcm); }
    fn off(&mut self) {}
}
impl Adapter for Capture { fn calibration(&self) -> Calibration { Calibration::RELATIVE } }
fn run(rate: u32, mode: Mode, offset: f64, filter: IfFilter) -> Vec<i16> {
    let mut chain = Chain::<512>::new(rate, 1_000_000);
    chain.tune(1_002_000, mode); // prove this is relative to the dial, not RF centre
    chain.set_if_filter(Some(filter));
    let mut capture = Capture::default();
    for n in 0..rate / 4 {
        let phase = 2. * PI * (2000. + offset) * n as f64 / rate as f64;
        chain.receive([(12000. * phase.cos()) as i32, (12000. * phase.sin()) as i32], &mut capture);
    }
    chain.finish(&mut capture);
    assert_eq!(capture.pcm.len(), 12000, "48 kHz output, rate {rate}");
    capture.pcm[4000..].to_vec()
}
fn amplitude(pcm: &[i16], hz: f64) -> f64 {
    let (mut re, mut im) = (0., 0.);
    for (n, &v) in pcm.iter().enumerate() {
        let a = 2. * PI * hz * n as f64 / 48_000.;
        re += v as f64 * a.cos(); im += v as f64 * a.sin();
    }
    2. * re.hypot(im) / pcm.len() as f64
}
#[test]
fn if_ssb_is_at_twelve_khz_plus_signed_offset_at_all_source_rates() {
    for rate in [12_000, 44_100, 48_000, 96_000, 192_000, 200_000] {
        for (mode, offset) in [(Mode::Usb, 1000.), (Mode::Lsb, -1000.)] {
            let pcm = run(rate, mode, offset, IfFilter::modelled(mode, 2400));
            assert!(amplitude(&pcm, 12_000. + offset) > 10_000., "rate {rate}, mode {mode:?}");
            assert!(amplitude(&pcm, 12_000. - offset) < 100., "image: rate {rate}");
        }
    }
}
#[test]
fn modelled_if_filter_rejects_outside_fm_and_ssb_bands_without_agc() {
    for (mode, filter, inside, outside) in [
        (Mode::Fm, IfFilter::fm(1), 3000., 10000.),
        (Mode::Fm, IfFilter::fm(2), 3000., 7000.),
        (Mode::Fm, IfFilter::fm(3), 2000., 5500.),
        (Mode::Usb, IfFilter::modelled(Mode::Usb, 2400), 1000., 4500.),
        (Mode::Lsb, IfFilter::modelled(Mode::Lsb, 1800), -1000., -4000.),
    ] {
        let pass = amplitude(&run(96_000, mode, inside, filter), 12_000. + inside);
        let stop = amplitude(&run(96_000, mode, outside, filter), 12_000. + outside);
        assert!(pass > 10_000. && stop < pass / 100., "{mode:?} pass={pass} stop={stop}");
    }
}
