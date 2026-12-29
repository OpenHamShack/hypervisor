//! A radio's adapter fed from a receiver outside it: the PC emulator's
//! KiwiSDR, rtl_tcp or recording (crates/sdrsrc, apps/emulator/receiver).
//!
//! Two things differ from the chain's own use inside a radio, and this
//! wrapper does both so each radio's pchost does neither:
//!
//! - **Time.** The chain stamps a sweep with the samples it has counted,
//!   from zero when it was made. A radio's scope keeps its idle clock in
//!   guest time (the 9700's `spectrum_seen`), so a sweep stamped "two
//!   seconds" at guest minute five reads as stale. Every sweep goes on
//!   with `now_ns`, the guest time of the slice it was made in.
//! - **Whose scope.** A public KiwiSDR sends 12 kHz of I/Q: plenty for the
//!   demodulator and the S-meter, a sliver of a radio's 50-1000 kHz scope.
//!   The emulator draws the scope from the Kiwi's own waterfall instead,
//!   and the two pictures must not take turns on it, so with `sweeps`
//!   false the chain's sweeps are dropped while audio, level, VFO and IF
//!   still go through. The waterfall's rows reach the radio's `RfSink`
//!   directly.
//! - **Level.** A radio's calibration puts its chain's full scale at one
//!   dBm for every source (`Calibration::RELATIVE`), where a KiwiSDR's,
//!   a dongle's and a recording's full scales differ by tens of dB. With
//!   `Slice::full_scale_dbm10` the meter, the scope's dBm and the scope's
//!   picture all move by the difference (`shift`), so the same dBm at the
//!   source reads the same on every radio.
use super::{Adapter, Calibration, Chain, Mode, ScopeConfig, ScopeRow, Tuning};
use crate::rflink::RfSink;

pub struct Outside<'a, A: ?Sized> {
    pub radio: &'a mut A,
    pub now_ns: u64,
    pub sweeps: bool,
    /// Tenths of a dB the source's dBm stand above the radio's
    /// calibration for the same sample (0: the radio's own).
    pub shift: i32,
}

impl<A: Adapter + ?Sized> RfSink for Outside<'_, A> {
    fn audio(&mut self, rate: u32, pcm: &[i16]) {
        self.radio.audio(rate, pcm)
    }
    fn discriminator(&mut self, rate: u32, pcm: &[i16]) {
        self.radio.discriminator(rate, pcm)
    }
    fn if_audio(&mut self, pcm: &[i16]) {
        self.radio.if_audio(pcm)
    }
    fn if_audio_for(&mut self, rx: u8, pcm: &[i16]) {
        self.radio.if_audio_for(rx, pcm)
    }
    fn iq(&mut self, rate: u32, centre: i64, dial: i64, iq: &[[i16; 2]]) {
        self.radio.iq(rate, centre, dial, iq)
    }
    fn level(&mut self, dbm10: i32) {
        self.radio.level(dbm10)
    }
    fn vfo(&mut self, hz: i64) {
        self.radio.vfo(hz)
    }
    fn spectrum(&mut self, _: u64, start: i64, step: i64, bins: &[i16]) {
        if self.sweeps {
            self.radio.spectrum(self.now_ns, start, step, bins)
        }
    }
    fn reference(&mut self, dbm10: i32) {
        if self.sweeps {
            self.radio.reference(dbm10)
        }
    }
    fn audio_for(&mut self, rx: u8, rate: u32, pcm: &[i16]) {
        self.radio.audio_for(rx, rate, pcm)
    }
    fn discriminator_for(&mut self, rx: u8, rate: u32, pcm: &[i16]) {
        self.radio.discriminator_for(rx, rate, pcm)
    }
    fn level_for(&mut self, rx: u8, dbm10: i32) {
        self.radio.level_for(rx, dbm10)
    }
    fn spectrum_for(&mut self, rx: u8, _: u64, start: i64, step: i64, bins: &[i16]) {
        if self.sweeps {
            self.radio.spectrum_for(rx, self.now_ns, start, step, bins)
        }
    }
    fn off_for(&mut self, rx: u8) {
        self.radio.off_for(rx)
    }
    fn off(&mut self) {
        self.radio.off()
    }
}

impl<A: Adapter + ?Sized> Adapter for Outside<'_, A> {
    fn calibration(&self) -> Calibration {
        let c = self.radio.calibration();
        Calibration { offset_db10: c.offset_db10.saturating_add(self.shift) }
    }
    // Forwarded, not left to the default: a radio with a byte mailbox
    // overrides this, and the default would go round its override. The
    // magnitudes already allow for `shift` (ScopeConfig::shifted); the
    // dB values are moved here, for a radio that turns them into dBm with
    // its own calibration.
    fn scope_row(&mut self, _: u64, row: &ScopeRow<'_>) {
        if !self.sweeps {
            return;
        }
        if self.shift == 0 {
            return self.radio.scope_row(self.now_ns, row);
        }
        let mut bins = [0i16; 4096];
        let n = row.dbfs10.len().min(bins.len());
        let at = |v: i16| (v as i32 + self.shift).clamp(i16::MIN as i32, i16::MAX as i32) as i16;
        for (out, &v) in bins.iter_mut().zip(&row.dbfs10[..n]) {
            *out = at(v);
        }
        let row = ScopeRow { dbfs10: &bins[..n], floor_dbfs10: at(row.floor_dbfs10), ..*row };
        self.radio.scope_row(self.now_ns, &row)
    }
}

/// One slice from the outside receiver, as the PC emulator hands it to a
/// radio: where the source is tuned, where the radio is, and whether the
/// scope comes from the samples.
#[derive(Clone, Copy, Debug)]
pub struct Slice {
    /// Guest time at the end of the slice.
    pub now_ns: u64,
    pub rate: u32,
    /// The frequency at the middle of the source's band.
    pub centre_hz: i64,
    /// The samples do not follow on from the last slice's (a retune, a
    /// dropout, a recording looping): filters and AGC start again.
    pub fresh: bool,
    /// The radio's own frequency and mode, read from it over CI-V.
    pub dial_hz: i64,
    pub mode: Mode,
    pub sweeps: bool,
    /// dBm x 10 at the source's antenna of a full-scale complex sinusoid,
    /// when the source knows it; None keeps the radio's own calibration.
    pub full_scale_dbm10: Option<i32>,
}

impl ScopeConfig {
    /// The same picture for samples `db10` tenths of a dB hotter than the
    /// radio's calibration assumes (an outside receiver with its own full
    /// scale): the window moves down with them, so a signal of a given
    /// dBm draws at the same height whatever the source's gain. (Here, not
    /// in chain.rs, so that file's lines, and so the panic locations in
    /// the default images, stay put.)
    pub fn shifted(self, db10: i32) -> Self {
        let at = |v: i16| (v as i32 - db10).clamp(i16::MIN as i32, i16::MAX as i32) as i16;
        Self { floor_dbfs10: at(self.floor_dbfs10), ceiling_dbfs10: at(self.ceiling_dbfs10), ..self }
    }
}

/// A firmware's three S-meter adjustment points (raw readings for S0, S9
/// and S9+60) applied to `dbm10` on the IARU scale: S9 at -73 dBm and 6 dB
/// an S-unit, so S0 at -127 dBm. A radio whose model knows where its
/// firmware keeps the points (the IC-705, the IC-7300) gives its meter
/// this, so the same dBm reads the same S whatever the adjustment.
pub fn s_meter_raw(dbm10: i32, points: [u16; 3]) -> u16 {
    let [a, b, c] = points.map(i64::from);
    let d = dbm10 as i64;
    let raw = if d <= -730 { a + (d + 1270) * (b - a) / 540 } else { b + (d + 730) * (c - b) / 600 };
    raw.clamp(0, 1023) as u16
}

impl Slice {
    /// How far the source's dBm stand above `radio`'s for the same sample.
    pub fn shift(&self, radio: Calibration) -> i32 {
        self.full_scale_dbm10.map_or(0, |fs| fs - radio.offset_db10)
    }
}

/// The chain a radio runs an outside receiver through, made again when the
/// source's rate or centre changes (a chain's centre is fixed for life).
pub struct OutsideChain<const F: usize, const N: usize> {
    chain: Option<Chain<F, N>>,
    at: (u32, i64),
}

impl<const F: usize, const N: usize> Default for OutsideChain<F, N> {
    fn default() -> Self {
        Self { chain: None, at: (0, 0) }
    }
}

impl<const F: usize, const N: usize> OutsideChain<F, N> {
    /// Demodulate `iq` into `radio` as `slice` says, the scope (when the
    /// samples draw it) at `scope`.
    pub fn run<A: Adapter + ?Sized>(&mut self, slice: &Slice, scope: ScopeConfig, iq: &[[i16; 2]], radio: &mut A) {
        if slice.rate == 0 {
            return;
        }
        if self.chain.is_none() || self.at != (slice.rate, slice.centre_hz) {
            self.chain = Some(Chain::new(slice.rate, slice.centre_hz));
            self.at = (slice.rate, slice.centre_hz);
        } else if slice.fresh {
            if let Some(c) = &mut self.chain {
                c.reset();
            }
        }
        let Some(chain) = &mut self.chain else { return };
        let shift = slice.shift(radio.calibration());
        chain.configure(Tuning { hz: slice.dial_hz, mode: slice.mode, scope: scope.shifted(shift) });
        let mut out = Outside { radio, now_ns: slice.now_ns, sweeps: slice.sweeps, shift };
        for &[i, q] in iq {
            chain.receive([i as i32, q as i32], &mut out);
        }
        chain.finish(&mut out);
    }

    /// The source went: the next one starts from nothing.
    pub fn clear(&mut self) {
        self.chain = None;
    }
}

#[cfg(test)]
mod tests {
    use super::super::{Chain, DBFS_FLOOR, Mode, ScopeConfig, Tuning};
    use super::*;
    use std::vec::Vec;

    #[derive(Default)]
    struct Radio {
        audio: usize,
        level: Option<i32>,
        rows: Vec<(u64, i64)>,
        peak: Option<i16>,
    }
    impl RfSink for Radio {
        fn audio(&mut self, _: u32, pcm: &[i16]) {
            self.audio += pcm.len();
        }
        fn level(&mut self, dbm10: i32) {
            self.level = Some(dbm10);
        }
        fn spectrum(&mut self, now: u64, start: i64, _: i64, bins: &[i16]) {
            self.rows.push((now, start));
            self.peak = bins.iter().copied().max();
        }
        fn off(&mut self) {}
    }
    impl Adapter for Radio {
        fn calibration(&self) -> Calibration {
            Calibration::RELATIVE
        }
    }

    /// A second of 12 kHz I/Q with the scope elsewhere: the radio hears it
    /// and reads its level and gets no sweep. With the scope here, the
    /// sweeps arrive at the guest time given, not the chain's sample count.
    #[test]
    fn sweeps_go_only_when_asked_and_at_guest_time() {
        let mut chain: Chain<256, 64> = Chain::new(12_000, 7_100_000);
        chain.configure(Tuning { hz: 7_100_000, mode: Mode::Usb, scope: ScopeConfig::new(7_100_000, 12_000) });
        let mut radio = Radio::default();
        let tone: Vec<[i32; 2]> = (0..12_000)
            .map(|n| {
                let a = core::f64::consts::TAU * 1000.0 * n as f64 / 12_000.0;
                [(8000.0 * a.cos()) as i32, (8000.0 * a.sin()) as i32]
            })
            .collect();
        chain.process(&tone, &mut Outside { radio: &mut radio, now_ns: 300_000_000_000, sweeps: false, shift: 0 });
        assert!(radio.audio > 11_000, "{} samples of audio", radio.audio);
        assert!(radio.level.is_some_and(|l| l > -700), "{:?}", radio.level);
        assert!(radio.rows.is_empty(), "the chain's own sweeps went through");
        chain.process(&tone, &mut Outside { radio: &mut radio, now_ns: 300_000_000_000, sweeps: true, shift: 0 });
        assert!(!radio.rows.is_empty());
        assert!(radio.rows.iter().all(|&(now, _)| now == 300_000_000_000), "{:?}", &radio.rows[..2]);
    }

    /// The same samples from a source whose full scale is -50 dBm read 20
    /// dB lower on the meter and in the scope's dBm than at the radio's
    /// own -30; the picture's window (ScopeConfig::shifted) moves the other
    /// way, so the trace is drawn by dBm, not by the source's gain.
    #[test]
    fn a_sources_full_scale_moves_the_meter_and_the_scope_together() {
        let tone: Vec<[i16; 2]> = (0..24_000)
            .map(|n| {
                let a = core::f64::consts::TAU * 1000.0 * n as f64 / 12_000.0;
                [(8000.0 * a.cos()) as i16, (8000.0 * a.sin()) as i16]
            })
            .collect();
        let run = |full_scale_dbm10| {
            let slice = Slice {
                now_ns: 1,
                rate: 12_000,
                centre_hz: 7_100_000,
                fresh: false,
                dial_hz: 7_100_000,
                mode: Mode::Usb,
                sweeps: true,
                full_scale_dbm10,
            };
            let mut chain: OutsideChain<256, 64> = OutsideChain::default();
            let mut radio = Radio::default();
            chain.run(&slice, ScopeConfig::new(7_100_000, 12_000), &tone, &mut radio);
            (radio.level.unwrap(), radio.peak.unwrap() as i32)
        };
        let (own, own_peak) = run(None);
        let (hint, hint_peak) = run(Some(-500));
        assert!((own - hint - 200).abs() <= 2, "meter {own} then {hint}");
        assert!((own_peak - hint_peak - 200).abs() <= 2, "scope {own_peak} then {hint_peak}");
        // -12 dBFS at -50 dBm full scale: about -62 dBm, less the filter's
        // passband edge.
        assert!((-680..=-600).contains(&hint), "{hint}");

        let shifted = ScopeConfig::new(0, 1000).shifted(-200);
        assert_eq!((shifted.floor_dbfs10, shifted.ceiling_dbfs10), (DBFS_FLOOR as i16 + 200, 100));
    }
}
