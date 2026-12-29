//! Any input rate to the rate a radio model wants, for complex samples.
//!
//! The radios' shared receive chain (`parts::iq::Chain`) halves its input
//! up to four times to reach 25 kHz or less, and the IC-7610's RF input
//! refuses a rate that does not halve evenly, so a source has to arrive at
//! an exact 48 000 or 96 000 Hz, not at whatever the hardware runs:
//! 2.4 MS/s from an RTL dongle, 11 998.93 Hz from a GPS-disciplined
//! KiwiSDR, 44 100 from a recording.
//!
//! One windowed-sinc interpolator does every ratio: each output sample is
//! the input convolved with a low-pass kernel centred at that output's
//! exact time. The kernel is cut at the lower of the two Nyquist rates
//! (with 10% to roll off) and widened with the decimation ratio, so a
//! 50:1 decimation still has 8 zero crossings each side at the output
//! rate and rejects what would fold into the band. It is tabulated at
//! `PHASES` fractional positions per input sample and interpolated
//! linearly between them, which keeps the error well under the 16-bit
//! output's own quantisation. This is a direct form, not a polyphase FIR
//! bank, because it is simple and the ratios here are not small integers;
//! at 2.4 MS/s to 48 kHz it is about 40 M multiply-adds a second, a
//! fraction of one core on the source's own thread.
//!
//! A ratio of exactly 1 passes samples through untouched.

const PHASES: usize = 512;
/// Zero crossings of the kernel on each side, at the lower rate.
const CROSSINGS: usize = 8;

pub struct Resampler {
    in_rate: f64,
    out_rate: f64,
    /// Input samples per output sample.
    step: f64,
    /// Kernel half-width in input samples.
    half: usize,
    /// Kernel value at (k / PHASES) input samples from centre, k = 0..
    table: Vec<f32>,
    /// The last `2 * half` inputs plus whatever is new.
    hist: Vec<[f32; 2]>,
    /// Position of the next output, in input samples, relative to hist[0].
    t: f64,
    passthrough: bool,
}

fn sinc(x: f64) -> f64 {
    if x.abs() < 1e-12 { 1.0 } else { (core::f64::consts::PI * x).sin() / (core::f64::consts::PI * x) }
}

impl Resampler {
    pub fn new(in_rate: f64, out_rate: u32) -> Self {
        let out_rate = out_rate as f64;
        let step = in_rate / out_rate;
        let passthrough = (step - 1.0).abs() < 1e-9;
        // Cut-off as a fraction of the input rate: below the lower Nyquist.
        let ratio = step.max(1.0);
        let cutoff = 0.45 / ratio;
        let half = (CROSSINGS as f64 * ratio).ceil() as usize;
        let n = half * PHASES + 1;
        let table = (0..n)
            .map(|k| {
                let x = k as f64 / PHASES as f64;
                // Blackman window over [-half, half].
                let w = 0.42 + 0.5 * (core::f64::consts::PI * x / half as f64).cos()
                    + 0.08 * (2.0 * core::f64::consts::PI * x / half as f64).cos();
                (2.0 * cutoff * sinc(2.0 * cutoff * x) * w) as f32
            })
            .collect();
        Resampler {
            in_rate,
            out_rate,
            step,
            half,
            table,
            hist: vec![[0.0; 2]; 2 * half],
            t: half as f64,
            passthrough,
        }
    }

    pub fn in_rate(&self) -> f64 {
        self.in_rate
    }

    pub fn out_rate(&self) -> u32 {
        self.out_rate as u32
    }

    /// Forget history (after a retune or a gap, so the join does not ring).
    pub fn reset(&mut self) {
        self.hist.clear();
        self.hist.resize(2 * self.half, [0.0; 2]);
        self.t = self.half as f64;
    }

    fn kernel(&self, x: f64) -> f32 {
        let p = x.abs() * PHASES as f64;
        let i = p as usize;
        if i + 1 >= self.table.len() {
            return 0.0;
        }
        let f = (p - i as f64) as f32;
        self.table[i] * (1.0 - f) + self.table[i + 1] * f
    }

    /// Feed input, append output to `out`.
    pub fn process(&mut self, input: &[[f32; 2]], out: &mut Vec<[f32; 2]>) {
        if self.passthrough {
            out.extend_from_slice(input);
            return;
        }
        self.hist.extend_from_slice(input);
        let half = self.half as f64;
        // An output at t needs inputs up to floor(t) + half.
        while self.t + half < self.hist.len() as f64 {
            let centre = self.t.floor();
            let frac = self.t - centre;
            let c = centre as usize;
            let mut acc = [0.0f32; 2];
            for k in (c + 1 - self.half)..=(c + self.half) {
                let w = self.kernel(k as f64 - centre - frac);
                let x = self.hist[k];
                acc[0] += x[0] * w;
                acc[1] += x[1] * w;
            }
            // The sampled kernel sums to 1 (an ideal low-pass at DC), so
            // a tone keeps its amplitude at any ratio.
            out.push(acc);
            self.t += self.step;
        }
        // Keep what the next outputs still need.
        let keep_from = (self.t.floor() as usize).saturating_sub(self.half);
        if keep_from > 0 {
            self.hist.drain(..keep_from);
            self.t -= keep_from as f64;
        }
    }
}

/// f32 (in 16-bit units) to the ring's samples, clipped.
pub fn to_i16(x: [f32; 2]) -> [i16; 2] {
    x.map(|v| v.round().clamp(-32768.0, 32767.0) as i16)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tone(rate: f64, hz: f64, n: usize, amp: f64) -> Vec<[f32; 2]> {
        (0..n)
            .map(|k| {
                let a = core::f64::consts::TAU * hz * k as f64 / rate;
                [(amp * a.cos()) as f32, (amp * a.sin()) as f32]
            })
            .collect()
    }

    /// Frequency and amplitude of the strongest component, by correlating
    /// against a fine grid (no FFT dependency).
    fn peak(x: &[[f32; 2]], rate: f64, lo: f64, hi: f64, step: f64) -> (f64, f64) {
        let mut best = (0.0, 0.0);
        let mut f = lo;
        while f <= hi {
            let (mut re, mut im) = (0.0, 0.0);
            for (k, v) in x.iter().enumerate() {
                let a = -core::f64::consts::TAU * f * k as f64 / rate;
                let (s, c) = a.sin_cos();
                re += v[0] as f64 * c - v[1] as f64 * s;
                im += v[0] as f64 * s + v[1] as f64 * c;
            }
            let m = (re * re + im * im).sqrt() / x.len() as f64;
            if m > best.1 {
                best = (f, m);
            }
            f += step;
        }
        best
    }

    #[test]
    fn a_tone_lands_at_the_same_offset_after_decimation() {
        // 2.4 MS/s to 48 kHz: a tone 7.3 kHz above centre stays there.
        let mut r = Resampler::new(2_400_000.0, 48_000);
        let mut out = Vec::new();
        r.process(&tone(2_400_000.0, 7_300.0, 240_000, 10_000.0), &mut out);
        assert!((out.len() as i64 - 4_800).abs() < 20, "{}", out.len());
        let (f, a) = peak(&out[400..], 48_000.0, 7_000.0, 7_600.0, 10.0);
        assert!((f - 7_300.0).abs() <= 10.0, "{f}");
        assert!((a - 10_000.0).abs() < 300.0, "gain {a}");
    }

    #[test]
    fn a_negative_offset_keeps_its_sign_through_a_fractional_ratio() {
        // A KiwiSDR's GPS-corrected 11 998.93 Hz to exactly 12 000.
        let rate = 11_998.931_3;
        let mut r = Resampler::new(rate, 12_000);
        let mut out = Vec::new();
        r.process(&tone(rate, -1_000.0, 24_000, 8_000.0), &mut out);
        let (f, a) = peak(&out[100..], 12_000.0, -1_100.0, 1_100.0, 5.0);
        assert!((f + 1_000.0).abs() <= 5.0, "{f}");
        assert!((a - 8_000.0).abs() < 200.0, "{a}");
    }

    #[test]
    fn upsampling_keeps_the_tone_and_adds_no_image() {
        let mut r = Resampler::new(12_000.0, 48_000);
        let mut out = Vec::new();
        r.process(&tone(12_000.0, 2_500.0, 12_000, 8_000.0), &mut out);
        let (f, _) = peak(&out[200..20_200], 48_000.0, 2_000.0, 3_000.0, 10.0);
        assert!((f - 2_500.0).abs() <= 10.0);
        // Where the first image of a zero-order hold would sit.
        let (_, image) = peak(&out[200..20_200], 48_000.0, 14_400.0, 14_600.0, 10.0);
        assert!(image < 40.0, "image {image}");
    }

    #[test]
    fn a_tone_outside_the_new_band_is_rejected_not_folded() {
        // 30 kHz above centre at 192 kHz in; 48 kHz out folds it to -18 kHz
        // unless the kernel stops it.
        let mut r = Resampler::new(192_000.0, 48_000);
        let mut out = Vec::new();
        r.process(&tone(192_000.0, 30_000.0, 96_000, 10_000.0), &mut out);
        let (_, a) = peak(&out[200..], 48_000.0, -18_200.0, -17_800.0, 20.0);
        assert!(a < 10.0, "alias {a}");
    }

    #[test]
    fn chunked_input_gives_the_same_output_as_one_block() {
        let x = tone(96_000.0, 3_000.0, 9_600, 5_000.0);
        let mut one = Vec::new();
        Resampler::new(96_000.0, 44_100).process(&x, &mut one);
        let mut r = Resampler::new(96_000.0, 44_100);
        let mut parts = Vec::new();
        for c in x.chunks(77) {
            r.process(c, &mut parts);
        }
        assert_eq!(one.len(), parts.len());
        for (a, b) in one.iter().zip(&parts) {
            assert!((a[0] - b[0]).abs() < 1e-2 && (a[1] - b[1]).abs() < 1e-2);
        }
    }

    #[test]
    fn equal_rates_pass_through() {
        let x = tone(48_000.0, 1_000.0, 100, 1_000.0);
        let mut out = Vec::new();
        Resampler::new(48_000.0, 48_000).process(&x, &mut out);
        assert_eq!(out, x);
    }
}
