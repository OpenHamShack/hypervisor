//! Receive-only I/Q DSP, written here from standard DSP equations.
//! Q15 samples, a Q32 NCO, cascaded 31-tap half-band decimators, then a
//! 129-tap complex windowed-sinc channel filter. All per-sample work is
//! integer, including the AM envelope and FM phase discriminator. Filter
//! design uses soft float once on tuning/mode changes. No allocator/libm.
//! Levels are relative: full scale is mapped to -30 dBm, not calibrated RF.

pub const FFT: usize = 512;
mod chain;
pub mod frontend9700;
mod real_if;
pub mod ic9700;
pub use real_if::IfFilter;
mod scope;
pub use chain::{Adapter, Calibration, Chain, ScopeConfig, ScopeRow, Tuning};
/// The original API keeps its 512-bin source-centred sweep and level units.
pub type Receiver = Chain<FFT, FFT>;
/// Tenths of a dB relative to a full-scale complex sinusoid (32768 peak).
pub const DBFS_FLOOR: i32 = FLOOR + 300;
const TAPS: usize = 129;
const HALF: usize = 31;
const STAGES: usize = 4;
const PI: f64 = core::f64::consts::PI;
pub const FLOOR: i32 = -1400;
/// Generic receiver, or the measured IC-7300 receive fixture response.
/// The latter uses fitted scalar parameters, never firmware coefficient data.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub enum Response {
    Generic,
    Ic7300,
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 2))]
pub enum Mode {
    Lsb,
    Usb,
    Cw,
    Cwr,
    Rtty,
    Rttyr,
    Am,
    Fm,
    Dv,
    Unsupported,
}
impl Mode {
    pub fn civ(b: u8) -> Self {
        match b {
            0 => Self::Lsb,
            1 => Self::Usb,
            2 => Self::Am,
            3 => Self::Cw,
            4 => Self::Rtty,
            8 => Self::Rttyr,
            5 => Self::Fm,
            0x17 => Self::Dv,
            7 => Self::Cwr,
            _ => Self::Unsupported,
        }
    }
}
// Taylor with quadrant reduction; coefficient design only.
fn sin(mut x: f64) -> f64 {
    x -= 2.0 * PI * ((x / (2.0 * PI) + if x >= 0.0 { 0.5 } else { -0.5 }) as i64 as f64);
    if x > PI / 2.0 {
        x = PI - x;
    } else if x < -PI / 2.0 {
        x = -PI - x;
    }
    let y = x * x;
    x * (1.0
        - y / 6.0
            * (1.0
                - y / 20.0
                    * (1.0 - y / 42.0 * (1.0 - y / 72.0 * (1.0 - y / 110.0 * (1.0 - y / 156.0))))))
}
fn cos(x: f64) -> f64 {
    sin(x + PI / 2.0)
}
fn lowpass(n: i32, cutoff: f64, width: usize) -> f64 {
    let ideal = if n == 0 {
        2.0 * cutoff
    } else {
        sin(2.0 * PI * cutoff * n as f64) / (PI * n as f64)
    };
    // Blackman window, 74 dB distant stopband.
    let a = 2.0 * PI * (n + (width / 2) as i32) as f64 / (width - 1) as f64;
    ideal * (0.42 - 0.5 * cos(a) + 0.08 * cos(2.0 * a))
}
#[derive(Clone, Copy)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
struct Decimator {
    delay: [[i32; 2]; HALF],
    pos: usize,
    odd: bool,
}
impl Decimator {
    const fn new() -> Self {
        Self {
            delay: [[0; 2]; HALF],
            pos: 0,
            odd: false,
        }
    }
    fn push(&mut self, x: [i32; 2], coefficients: &[i32; HALF]) -> Option<[i32; 2]> {
        self.delay[self.pos] = x;
        self.pos = (self.pos + 1) % HALF;
        self.odd = !self.odd;
        if self.odd {
            return None;
        }
        let mut sum = [0i64; 2];
        for (k, &c) in coefficients.iter().enumerate() {
            if c == 0 {
                continue;
            }
            let v = self.delay[(self.pos + HALF - 1 - k) % HALF];
            sum[0] += v[0] as i64 * c as i64;
            sum[1] += v[1] as i64 * c as i64;
        }
        Some(sum.map(|v| (v >> 15) as i32))
    }
}
/// A continuous stream. Tuning and loop boundaries explicitly clear filter
/// history; NCO and decimator phase otherwise persist across read blocks.
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 5))]
struct Demodulator { #[cfg(feature = "table-rx")] tables: Option<tables::State>,
    nios: Option<ic9700::State>,
    agc: Option<ic9700::Agc>,
    rate: u32,
    stages: usize,
    pub audio_rate: u32,
    centre: i64,
    tuning: Option<(i64, Mode)>,
    mode: Mode,
    outside: bool,
    phase: u32,
    step: u32,
    bfo: u32,
    bfo_step: u32,
    cw_pitch_hz: u16,
    response: Response,
    real_filter: bool,
    fm_gain_q15: i32,
    meter_scale_q16: u64,
    sine: [i32; 1024],
    half: [i32; HALF],
    dec: [Decimator; STAGES],
    coefficients: [[i32; 2]; TAPS],
    delay: [[i32; 2]; TAPS],
    pos: usize,
    previous: [i32; 2],
    dc: i32,
    dc_q16: i64,
    ic9700_demod: bool,
    power: u64,
    count: u32,
    pub level: i32,
}
impl Demodulator {
    pub fn new(rate: u32, centre: i64) -> Self {
        let mut audio_rate = rate;
        let mut stages = 0;
        while audio_rate > 25_000 && stages < STAGES {
            audio_rate /= 2;
            stages += 1;
        }
        let mut s = Self { #[cfg(feature = "table-rx")] tables: None,
            nios: None,
            agc: None,
            rate,
            stages,
            audio_rate,
            centre,
            tuning: None,
            mode: Mode::Unsupported,
            outside: true,
            phase: 0,
            step: 0,
            bfo: 0,
            bfo_step: 0,
            cw_pitch_hz: 700,
            response: Response::Generic,
            real_filter: true,
            fm_gain_q15: 32768,
            meter_scale_q16: 65536,
            sine: [0; 1024],
            half: [0; HALF],
            dec: [Decimator::new(); STAGES],
            coefficients: [[0; 2]; TAPS],
            delay: [[0; 2]; TAPS],
            pos: 0,
            previous: [0; 2],
            dc: 0,
            dc_q16: 0,
            ic9700_demod: false,
            power: 0,
            count: 0,
            level: FLOOR,
        };
        for (n, v) in s.sine.iter_mut().enumerate() {
            *v = (sin(2.0 * PI * n as f64 / 1024.0) * 32767.0) as i32;
        }
        for (n, v) in s.half.iter_mut().enumerate() {
            *v = (lowpass(n as i32 - 15, 0.25, HALF) * 32768.0) as i32;
        }
        s
    }
    pub fn tune(&mut self, hz: i64, mode: Mode) {
        if self.tuning == Some((hz, mode)) {
            return;
        }
        self.tuning = Some((hz, mode));
        self.mode = mode;
        let offset = hz.saturating_sub(self.centre);
        self.outside = offset.unsigned_abs() * 2 >= self.rate as u64 || mode == Mode::Unsupported;
        self.step = ((-(offset as i128) * (1i128 << 32) / self.rate as i128) as i64) as u32;
        let fs = self.rate as f64 / (1u32 << self.stages) as f64;
        let measured = self.response == Response::Ic7300;
        // Scalar fits to the private same-IF captures; no firmware tables.
        let gain = if measured {
            match mode {
                Mode::Usb => 1.331167466,
                Mode::Lsb => 1.336921628,
                Mode::Cw | Mode::Cwr => 0.132463060,
                Mode::Am => 2.708597789,
                _ => 1.0,
            }
        } else {
            1.0
        };
        self.meter_scale_q16 = (65536.0 / (gain * gain)) as u64;
        self.fm_gain_q15 = if measured { (0.394873466 * 32768.0) as i32 } else { 32768 };
        let (lo, hi): (f64, f64) = match mode {
            Mode::Usb | Mode::Rttyr => (200.0, 3000.0),
            Mode::Lsb | Mode::Rtty => (-3000.0, -200.0),
            Mode::Cw | Mode::Cwr => (-250.0, 250.0),
            Mode::Am => (-5000.0, 5000.0),
            Mode::Fm | Mode::Dv => (-6000.0, 6000.0),
            Mode::Unsupported => (0.0, 0.0),
        };
        // A channel at a recording edge must not wrap the opposite
        // edge through the NCO into the selected audio sideband.
        let lo = lo
            .max(-fs * 0.46)
            .max(-(self.rate as f64) / 2.0 - offset as f64);
        let hi = hi
            .min(fs * 0.46)
            .min(self.rate as f64 / 2.0 - offset as f64);
        self.outside |= hi <= lo;
        self.real_filter = lo == -hi;
        let mid = if hi > lo { (lo + hi) / 2.0 / fs } else { 0.0 };
        let width = (hi - lo).max(0.0) / 2.0 / fs;
        let mut unscaled_dc = 0i32;
        let mut scaled_dc = 0i32;
        for (k, c) in self.coefficients.iter_mut().enumerate() {
            let n = k as i32 - (TAPS / 2) as i32;
            let base = lowpass(n, width, TAPS) * 32768.0;
            unscaled_dc += base as i32;
            let lp = base * gain;
            *c = [
                (lp * cos(2.0 * PI * mid * n as f64)) as i32,
                (lp * sin(2.0 * PI * mid * n as f64)) as i32,
            ];
            scaled_dc += c[0];
        }
        if self.real_filter {
            // Preserve the fitted DC gain through Q15 coefficient rounding;
            // the low-level CW carrier otherwise loses almost one percent.
            self.coefficients[TAPS/2][0] += (unscaled_dc as f64 * gain) as i32 - scaled_dc;
            if self.ic9700_demod && self.nios.is_none() && unscaled_dc != 0 {
                // The short generic CW fallback otherwise loses DC gain
                // as its sample rate changes. Preserve unity at its centre;
                // private Nios records retain their supplied gain instead.
                let mut total = 0;
                for c in &mut self.coefficients {
                    c[0] = (c[0] as i64 * 32768 / unscaled_dc as i64) as i32;
                    total += c[0];
                }
                self.coefficients[TAPS/2][0] += 32768 - total;
            }
        }
        #[cfg(feature = "table-rx")]
        let fs = if self.tables.is_some() && self.nios.is_none() { self.audio_rate as f64 } else { fs };
        self.bfo_step = (self.cw_pitch_hz as f64 / fs * 4294967296.0) as u32;
        self.reset();
    }
    pub fn reset(&mut self) { #[cfg(feature = "table-rx")] if let Some(t) = &mut self.tables { t.reset(); }
        if let Some(n) = &mut self.nios { n.reset(); }
        if let Some(a) = &mut self.agc { a.reset(); }
        self.dec = [Decimator::new(); STAGES];
        self.delay = [[0; 2]; TAPS];
        self.pos = 0;
        self.phase = 0;
        self.bfo = 0;
        self.previous = [0; 2];
        self.dc = 0;
        self.dc_q16 = 0;
        self.power = 0;
        self.count = 0;
        self.level = FLOOR;
    }
    fn oscillator(&self, phase: u32) -> [i32; 2] { #[cfg(feature = "table-rx")] if let Some(t) = &self.tables { return t.tables.oscillator(phase); }
        let i = (phase >> 22) as usize;
        [self.sine[(i + 256) & 1023], self.sine[i]]
    }
    pub fn push(&mut self, raw: [i32; 2]) -> Option<i16> { #[cfg(feature = "table-rx")] if self.tables.is_some() && self.nios.is_none() { return self.push_tables(raw); }
        let o = self.oscillator(self.phase);
        self.phase = self.phase.wrapping_add(self.step);
        let mut x = [
            ((raw[0] as i64 * o[0] as i64 - raw[1] as i64 * o[1] as i64) >> 15) as i32,
            ((raw[0] as i64 * o[1] as i64 + raw[1] as i64 * o[0] as i64) >> 15) as i32,
        ];
        for d in &mut self.dec[..self.stages] {
            x = d.push(x, &self.half)?;
        }
        if self.outside {
            self.level = FLOOR;
            return Some(0);
        }
        if let Some(n) = &mut self.nios {
            let v = n.push(x);
            return Some(self.demodulate(v));
        }
        self.delay[self.pos] = x;
        self.pos = (self.pos + 1) % TAPS;
        let mut sum = [0i64; 2];
        if self.real_filter {
            // CW/AM/FM have a real symmetric channel filter. Avoid two
            // multiplications by zero per tap (258/output saved).
            for (k, c) in self.coefficients.iter().enumerate() {
                let v = self.delay[(self.pos + TAPS - 1 - k) % TAPS];
                sum[0] += v[0] as i64 * c[0] as i64;
                sum[1] += v[1] as i64 * c[0] as i64;
            }
        } else {
            for (k, c) in self.coefficients.iter().enumerate() {
                let v = self.delay[(self.pos + TAPS - 1 - k) % TAPS];
                sum[0] += v[0] as i64 * c[0] as i64 - v[1] as i64 * c[1] as i64;
                sum[1] += v[0] as i64 * c[1] as i64 + v[1] as i64 * c[0] as i64;
            }
        }
        let v = sum.map(|n| (n >> 15) as i32);
        Some(self.demodulate(v))
    }
    fn demodulate(&mut self, v: [i32; 2]) -> i16 {
        self.power += (v[0] as i64 * v[0] as i64 + v[1] as i64 * v[1] as i64) as u64;
        self.count += 1;
        if self.count == 1024 {
            self.level = dbm((self.power / 1024).saturating_mul(self.meter_scale_q16) >> 16);
            self.power = 0;
            self.count = 0;
        }
        let v = self.agc.as_mut().map_or(v, |a| a.push(v));
        let audio = match self.mode {
            Mode::Usb | Mode::Lsb | Mode::Rtty | Mode::Rttyr => v[0] * 2,
            Mode::Cw | Mode::Cwr => {
                // In the inferred Nios profile, the selected passband is
                // already at the requested CW audio pitch relative to the
                // RF-unit LO. Adding another BFO doubles that displacement.
                if self.ic9700_demod && self.nios.is_some() {
                    return (v[0] * 2).clamp(-32768, 32767) as i16;
                }
                let phase = if self.mode == Mode::Cwr {
                    self.bfo.wrapping_neg()
                } else {
                    self.bfo
                };
                let b = self.oscillator(phase);
                self.bfo = self.bfo.wrapping_add(self.bfo_step);
                (((v[0] as i64 * b[0] as i64 - v[1] as i64 * b[1] as i64) >> 15) * 2) as i32
            }
            Mode::Am => {
                let magnitude =
                    isqrt((v[0] as i64 * v[0] as i64 + v[1] as i64 * v[1] as i64) as u64) as i32;
                self.remove_dc(magnitude) * 2
            }
            Mode::Fm | Mode::Dv => {
                let dot =
                    v[0] as i64 * self.previous[0] as i64 + v[1] as i64 * self.previous[1] as i64;
                let cross =
                    v[1] as i64 * self.previous[0] as i64 - v[0] as i64 * self.previous[1] as i64;
                self.previous = v;
                let angle = atan2(cross, dot);
                self.fm_audio(angle)
            }
            _ => 0,
        };
        audio.clamp(-32768, 32767) as i16
    }
    fn remove_dc(&mut self, sample: i32) -> i32 {
        if self.ic9700_demod {
            // Same relative 24 kHz / 256 baseline time constant at every
            // source rate; the real radio's DC servo remains uncalibrated.
            self.dc_q16 += (((sample as i64) << 16) - self.dc_q16) * 24_000
                / (256 * self.audio_rate as i64);
            sample - (self.dc_q16 >> 16) as i32
        } else {
            self.dc += (sample - self.dc) / 256;
            sample - self.dc
        }
    }
    fn fm_audio(&mut self, angle: i32) -> i32 {
        // The IC-9700 profile hands the raw discriminator on: its DX_FMT
        // carries CTCSS DC-coupled (low-passed at 270 Hz on the ic9700
        // side, as the radio showed on 6 Dec 2026), and the radio removes
        // offset and tones on its AF side (ic9700 audio.rs, speech
        // high-pass). A 15 Hz servo here would also sit inside the tone
        // band; it once wandered DMR 4FSK symbol centres by 0.26 level
        // unit rms, when hv still modelled DX_FMT as flat
        // (notes/ic9700-dxfmt.md, "hv model").
        let ac = if self.ic9700_demod && self.mode == Mode::Fm { angle } else { self.remove_dc(angle) } as i64;
        // atan2 is phase/sample. Multiplication by Fs keeps a fixed RF
        // deviation at the same relative AF level, including table profiles.
        let (rate, reference) = if self.ic9700_demod { (self.audio_rate as i64, 24_000) } else { (1, 1) };
        (ac * self.fm_gain_q15 as i64 * rate / (reference << 14)) as i32
    }
}

fn isqrt(n: u64) -> u64 {
    if n == 0 {
        return 0;
    }
    let mut x = 1u64 << ((64 - n.leading_zeros()).div_ceil(2));
    loop {
        let y = (x + n / x) / 2;
        if y >= x {
            return x;
        }
        x = y;
    }
}
// Q15 angle/pi. Odd degree-seven least-squares fit to atan(r), |r| <= 1.
// One division as before; four extra multiplies are covered by the real FIR.
fn atan2(y: i64, x: i64) -> i32 {
    if x == 0 && y == 0 { return 0; }
    let a = y.unsigned_abs() as i64;
    let (r, base) = if x >= 0 {
        (((x - a) << 15) / (x + a).max(1), 8192)
    } else {
        (((x + a) << 15) / (a - x).max(1), 24576)
    };
    let r2 = (r * r) >> 15;
    let mut p = -426i64;
    p = 1554 + ((p * r2) >> 15);
    p = -3362 + ((p * r2) >> 15);
    p = 10423 + ((p * r2) >> 15);
    let angle = base - ((r * p) >> 15);
    if y < 0 { -(angle as i32) } else { angle as i32 }
}

fn dbm(power: u64) -> i32 {
    if power == 0 {
        return FLOOR;
    }
    let e = 63 - power.leading_zeros();
    let base = 1u64 << e;
    let fraction = ((power - base) * 301 / base) as i32;
    // 10 log10(2) in dB*100, linear interpolation within each octave.
    (-300 + ((e as i32 - 30) * 301 + fraction) / 10).clamp(FLOOR, -100)
}
#[cfg(test)]
mod tests;

#[cfg(test)]
mod chain_tests;
#[cfg(test)]
mod if_tests;

// Keep feature hooks on existing lines above: panic locations are part of
// the unchanged default images. Put the optional implementation here.
#[cfg(feature = "table-rx")]
pub mod tables;
mod outside;
pub use outside::{Outside, OutsideChain, Slice, s_meter_raw};
