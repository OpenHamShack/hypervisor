//! Modelled DX_IF, not a measured IC-9700 response. Original DSP equations.
//! Tune complex RF to baseband, apply a Blackman-windowed complex band-pass
//! while resampling to the version-1 host IF rate, then translate to its
//! provisional IF centre. Neither constant is a measured silicon value
//! (notes/ic9700-dx-if.md). No AGC:
//! available evidence does not locate the real tap relative to AGC. Fixed
//! gain preserves RF amplitude and is independent of AF/squelch controls.
use super::{Decimator, HALF, Mode, STAGES, TAPS, lowpass, sin, cos, PI};
use crate::audio::sin_q15;
use crate::rflink::{IF_CENTRE_HZ, IF_RATE};
const PHASES: usize = 32;
// The four-state oscillator below implements this contract exactly. A new
// centre/rate needs an oscillator change as well as a wire-format review.
const _: () = assert!(IF_CENTRE_HZ * 4 == IF_RATE);

/// Modelled passband relative to the tuned RF frequency, in Hz.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct IfFilter { pub low: i32, pub high: i32 }
impl IfFilter {
    /// Explicit selected width where known. SSB uses the generic model's
    /// existing 200..3000 Hz edges (2800 Hz width) if no width is supplied.
    /// Other unknown selections default to 15 kHz. These are model choices.
    pub fn modelled(mode: Mode, width: u32) -> Self {
        let width = if width != 0 { width.min(21_000) as i32 }
            else if matches!(mode, Mode::Usb | Mode::Lsb | Mode::Rtty | Mode::Rttyr) { 2800 } else { 15_000 };
        match mode {
            Mode::Usb | Mode::Rttyr => Self { low: 200, high: 200 + width },
            Mode::Lsb | Mode::Rtty => Self { low: -200 - width, high: -200 },
            _ => Self { low: -width / 2, high: width / 2 },
        }
    }
    /// Nominal FM FIL1/2/3 widths. Applying them to DX_IF is modelled;
    /// neither its physical shape nor the real tap's filter is measured.
    pub fn fm(fil: u8) -> Self {
        Self::modelled(Mode::Fm, match fil { 1 => 15_000, 2 => 10_000, 3 => 7_000, _ => 15_000 })
    }
}

#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub(super) struct RealIf {
    rate: u32,
    centre: i64,
    setting: Option<(i64, Mode, IfFilter)>,
    outside: bool,
    step: u32,
    phase: u32,
    stages: usize,
    half: [i32; HALF],
    dec: [Decimator; STAGES],
    coeff: [[[i32; 2]; TAPS]; PHASES],
    delay: [[i32; 2]; TAPS],
    pos: usize,
    clock: u64,
    carrier: u32,
}
impl RealIf {
    pub fn new(rate: u32, centre: i64) -> Self {
        let mut stages = 0;
        while rate as u64 > (IF_RATE as u64) << stages && stages < STAGES { stages += 1; }
        let mut half = [0; HALF];
        for (k, c) in half.iter_mut().enumerate() {
            *c = (lowpass(k as i32 - 15, 0.25, HALF) * 32768.) as i32;
        }
        Self { rate, centre, setting: None, outside: true, step: 0, phase: 0,
            stages, half, dec: [Decimator::new(); STAGES], coeff: [[[0; 2]; TAPS]; PHASES],
            delay: [[0; 2]; TAPS], pos: 0, clock: 0, carrier: 0 }
    }
    pub fn tune(&mut self, hz: i64, mode: Mode, filter: IfFilter) {
        if self.setting == Some((hz, mode, filter)) { return; }
        self.setting = Some((hz, mode, filter));
        let offset = hz.saturating_sub(self.centre);
        self.step = ((-(offset as i128) * (1i128 << 32) / self.rate as i128) as i64) as u32;
        let fs = self.rate as f64 / (1u32 << self.stages) as f64;
        // Keep real IF clear of DC/Nyquist, and never wrap recording edges.
        let low = (filter.low as f64).max(-10_500.).max(-fs * 0.46)
            .max(-(self.rate as f64) / 2. - offset as f64);
        let high = (filter.high as f64).min(10_500.).min(fs * 0.46)
            .min(self.rate as f64 / 2. - offset as f64);
        self.outside = mode == Mode::Unsupported || offset.unsigned_abs() >= self.rate as u64 / 2
            || high <= low;
        let mid = (high + low) / 2. / fs;
        let cutoff = (high - low).max(0.) / 2. / fs;
        // Fractional-delay polyphase band-pass: resampling also suppresses
        // images for 12 kHz Kiwi input and aliases for faster file sources.
        for (phase, coeff) in self.coeff.iter_mut().enumerate() {
            let frac = phase as f64 / PHASES as f64;
            for (k, c) in coeff.iter_mut().enumerate() {
                let n = k as f64 - (TAPS / 2) as f64 - frac;
                let ideal = if n.abs() < 1e-12 { 2. * cutoff }
                    else { sin(2. * PI * cutoff * n) / (PI * n) };
                let a = 2. * PI * k as f64 / (TAPS - 1) as f64;
                let base = ideal * (0.42 - 0.5 * cos(a) + 0.08 * cos(2. * a)) * 32768.;
                *c = [(base * cos(2. * PI * mid * n)) as i32,
                      (base * sin(2. * PI * mid * n)) as i32];
            }
        }
        self.reset();
    }
    pub fn reset(&mut self) {
        self.dec = [Decimator::new(); STAGES];
        self.delay.fill([0; 2]);
        self.pos = 0; self.clock = 0; self.phase = 0; self.carrier = 0;
    }
    pub fn push(&mut self, raw: [i32; 2], mut emit: impl FnMut(i16)) {
        let c = sin_q15(self.phase.wrapping_add(1 << 30));
        let s = sin_q15(self.phase);
        self.phase = self.phase.wrapping_add(self.step);
        let mut v = if self.outside { [0; 2] } else {
            [((raw[0] as i64 * c as i64 - raw[1] as i64 * s as i64) >> 15) as i32,
             ((raw[0] as i64 * s as i64 + raw[1] as i64 * c as i64) >> 15) as i32]
        };
        for d in &mut self.dec[..self.stages] {
            let Some(x) = d.push(v, &self.half) else { return; };
            v = x;
        }
        self.delay[self.pos] = v;
        self.pos = (self.pos + 1) % TAPS;
        let clock_rate = (IF_RATE as u64) << self.stages;
        self.clock += clock_rate;
        while self.clock >= self.rate as u64 {
            self.clock -= self.rate as u64;
            let phase = (self.clock * PHASES as u64 / clock_rate) as usize;
            let mut sum = [0i64; 2];
            for (k, c) in self.coeff[phase].iter().enumerate() {
                let x = self.delay[(self.pos + TAPS - 1 - k) % TAPS];
                sum[0] += x[0] as i64 * c[0] as i64 - x[1] as i64 * c[1] as i64;
                sum[1] += x[0] as i64 * c[1] as i64 + x[1] as i64 * c[0] as i64;
            }
            // +12 kHz at 48 kHz is exactly {1,j,-1,-j}.
            let sample = match self.carrier & 3 { 0 => sum[0], 1 => -sum[1], 2 => -sum[0], _ => sum[1] };
            self.carrier = self.carrier.wrapping_add(1);
            emit((sample >> 15).clamp(-32768, 32767) as i16);
        }
    }
}
