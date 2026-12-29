//! What a source's samples mean in dBm at its antenna, so an emulated
//! radio's S-meter reads what a real one would.
//!
//! A radio's receive chain (parts::iq) measures its passband in dB below a
//! full-scale complex sinusoid (dBFS) and maps that to dBm with one offset.
//! It used to be the same offset for every source (full scale = -30 dBm),
//! so a quiet band read wherever the source's gain happened to put it:
//! S9+20 from a KiwiSDR on the IC-705, full scale on the IC-7610. Each
//! source now says what its full scale is, as well as it knows:
//!
//! - **Measured** ([`From::Receiver`]): a KiwiSDR sends its own S-meter
//!   with every frame, the power in the same passband as the I/Q, in dBm
//!   by the receiver's own calibration. The difference between that and
//!   the frame's power in dBFS is the full scale, averaged over a second
//!   or so since the meter is smoothed and the samples are not.
//! - **Typical** ([`From::TunerGain`]): an rtl_tcp dongle at a fixed tuner
//!   gain, from [`RTL_FULL_SCALE_DBM_AT_0DB`] less that gain. Good to
//!   perhaps 10 dB, since tuners and dongles vary.
//! - **Recorded** ([`From::Metadata`]): a recording whose metadata says
//!   (`full_scale_dbm` in a `meta.json` sidecar, or
//!   `ohs:full_scale_dbm` in a SigMF file's `global`).
//! - **Estimated** ([`From::NoiseFloor`]): anything else (a recording that
//!   does not say, an rtl_tcp dongle on its automatic gain). The band's
//!   noise floor is measured from the first quarter second and set to the
//!   noise a receiver on a fair antenna in the country hears at that
//!   frequency ([`band_noise_dbm_per_hz`]). Signals then sit at the right
//!   height above the noise, and the meter rests where it would, but the
//!   absolute level is a guess.

/// How a source's full scale was found, for the Receiver panel to say.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum From {
    Receiver,
    TunerGain,
    Metadata,
    NoiseFloor,
}

impl From {
    /// Plain words for the panel.
    pub fn words(self) -> &'static str {
        match self {
            From::Receiver => "measured by the receiver",
            From::TunerGain => "typical for this tuner gain",
            From::Metadata => "from the recording's metadata",
            From::NoiseFloor => "estimated from the band noise",
        }
    }
    /// Whether the level is a real measurement rather than a guess.
    pub fn calibrated(self) -> bool {
        matches!(self, From::Receiver | From::Metadata)
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Level {
    /// dBm at the antenna of a full-scale complex sinusoid (32768 peak).
    pub full_scale_dbm: f32,
    pub from: From,
}

/// An R820T/R828D dongle's full scale at 0 dB tuner gain, dBm. From its
/// noise: at the top gain (49.6 dB) the tuner's own noise (noise figure
/// about 3.5 dB, -107 dBm across 2.4 MHz) sits about 25 dB below full
/// scale on the 8-bit ADC, as dongles are seen to; so full scale is near
/// -82 dBm there, -32 dBm at 0 dB. Rounded to -30; a guess good to 10 dB.
pub const RTL_FULL_SCALE_DBM_AT_0DB: f32 = -30.0;

/// The power of `iq` (in 16-bit units) in dB below a full-scale complex
/// sinusoid; None for silence.
pub fn power_dbfs(iq: &[[f32; 2]]) -> Option<f32> {
    if iq.is_empty() {
        return None;
    }
    let p = iq.iter().map(|&[i, q]| f64::from(i).powi(2) + f64::from(q).powi(2)).sum::<f64>() / iq.len() as f64;
    (p > 0.0).then(|| (10.0 * (p / 32768f64.powi(2)).log10()) as f32)
}

/// A KiwiSDR's full scale from its frames: each frame's S-meter (dBm in
/// the I/Q's passband) less the frame's own power (dBFS), averaged over
/// about a second of frames. A meter at the bottom of its range (-127 dBm)
/// says only that the signal is below it, and is not used.
#[derive(Default)]
pub struct KiwiMeter {
    full_scale: Option<f32>,
}

impl KiwiMeter {
    pub fn frame(&mut self, smeter_dbm: f32, iq: &[[f32; 2]]) -> Option<Level> {
        let p = power_dbfs(iq)?;
        if smeter_dbm > -126.5 {
            let fs = smeter_dbm - p;
            self.full_scale = Some(self.full_scale.map_or(fs, |c| c + (fs - c) * 0.05));
        }
        self.full_scale.map(|full_scale_dbm| Level { full_scale_dbm, from: From::Receiver })
    }
}

/// The noise a receiver hears at `hz` from a fair antenna in the country,
/// dBm per Hz: ITU-R P.372's "rural" man-made noise (Fam = 67.2 - 27.7
/// log10 f MHz, dB above kT0), less 6 dB for a quieter-than-average site,
/// and never below a receiver's own noise (a 5 dB noise figure). In a
/// 2.4 kHz SSB passband that is about -111 dBm at 14 MHz (S2-S3 on a meter
/// with S9 at -73 dBm and 6 dB per S-unit), -102 dBm at 7 MHz (S4),
/// rising to S5-S6 on 80 m and falling to the receiver's own -135 dBm on
/// 2 m, as a real band reads.
pub fn band_noise_dbm_per_hz(hz: i64) -> f32 {
    let mhz = (hz as f64 / 1e6).max(0.3);
    let man_made = 67.2 - 27.7 * mhz.log10() - 6.0;
    (-174.0 + man_made.max(5.0)) as f32
}

/// The full scale that puts a noise floor of `floor_dbfs_per_hz` at the
/// band noise for `hz`, kept within what any real receiver's gain could
/// give: a recording of a bare carrier with no noise at all would
/// otherwise come out at +60 dBm.
pub fn full_scale_for_floor(floor_dbfs_per_hz: f32, hz: i64) -> f32 {
    (band_noise_dbm_per_hz(hz) - floor_dbfs_per_hz).clamp(-100.0, 0.0)
}

/// Radix-2 FFT in place; `x.len()` a power of two.
fn fft(x: &mut [[f32; 2]]) {
    let n = x.len();
    let mut j = 0;
    for i in 1..n {
        let mut bit = n >> 1;
        while j & bit != 0 {
            j ^= bit;
            bit >>= 1;
        }
        j |= bit;
        if i < j {
            x.swap(i, j);
        }
    }
    let mut len = 2;
    while len <= n {
        let a = -std::f32::consts::TAU / len as f32;
        for start in (0..n).step_by(len) {
            for k in 0..len / 2 {
                let (s, c) = (a * k as f32).sin_cos();
                let [ur, ui] = x[start + k];
                let [vr, vi] = x[start + k + len / 2];
                let (tr, ti) = (vr * c - vi * s, vr * s + vi * c);
                x[start + k] = [ur + tr, ui + ti];
                x[start + k + len / 2] = [ur - tr, ui - ti];
            }
        }
        len <<= 1;
    }
}

const BINS: usize = 1024;
const BLOCKS: usize = 12;

/// The noise floor of a stream, dBFS per Hz: the median FFT bin over a few
/// blocks, so carriers (a few bins each) do not lift it. The outer tenth
/// of the band either side is left out, where a source's own anti-alias
/// filter rolls the noise off.
#[derive(Default)]
pub struct NoiseFloor {
    block: Vec<[f32; 2]>,
    bins: Vec<f32>,
    blocks: usize,
    told: bool,
}

impl NoiseFloor {
    /// Take samples at `rate`; Some(floor) once, when enough have been
    /// seen.
    pub fn push(&mut self, iq: &[[i16; 2]], rate: u32) -> Option<f32> {
        if self.bins.is_empty() {
            self.bins = vec![0.0; BINS];
        }
        for &[i, q] in iq {
            if self.blocks >= BLOCKS {
                break;
            }
            self.block.push([f32::from(i), f32::from(q)]);
            if self.block.len() == BINS {
                // Hann window, its power gain removed below.
                for (n, s) in self.block.iter_mut().enumerate() {
                    let w = 0.5 - 0.5 * (std::f32::consts::TAU * n as f32 / BINS as f32).cos();
                    *s = [s[0] * w, s[1] * w];
                }
                fft(&mut self.block);
                for (acc, s) in self.bins.iter_mut().zip(&self.block) {
                    *acc += s[0] * s[0] + s[1] * s[1];
                }
                self.block.clear();
                self.blocks += 1;
            }
        }
        if self.blocks < BLOCKS || self.told {
            return None;
        }
        self.told = true;
        Some(self.floor(rate))
    }

    fn floor(&self, rate: u32) -> f32 {
        let edge = BINS / 10;
        let mut inner: Vec<f32> = (0..BINS)
            .filter(|&k| {
                let f = if k < BINS / 2 { k } else { BINS - k };
                f < BINS / 2 - edge
            })
            .map(|k| self.bins[k])
            .collect();
        inner.sort_by(f32::total_cmp);
        // Each bin is the sum of BLOCKS powers, a gamma variable whose
        // median is (1 - 1/9k)^3 of its mean (Wilson-Hilferty). White noise of power P a sample puts P x sum(w^2) in
        // each bin, and a Hann window's sum(w^2) is 3/8 of its length; P
        // over the band's width is the density.
        let k = BLOCKS as f32;
        let mean = inner[inner.len() / 2] / k / (1.0 - 1.0 / (9.0 * k)).powi(3);
        let p = mean / (0.375 * BINS as f32) / 32768f32.powi(2);
        10.0 * (p.max(1e-30) / rate.max(1) as f32).log10()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn noise(n: usize, rms: f64, seed: &mut u64) -> Vec<[i16; 2]> {
        // Box-Muller over a small LCG: Gaussian enough for a floor.
        let mut u = || {
            *seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            ((*seed >> 11) as f64 + 0.5) / (1u64 << 53) as f64
        };
        (0..n)
            .map(|_| {
                let (a, b) = (u(), u());
                let r = (-2.0 * a.ln()).sqrt() * rms / 2f64.sqrt();
                let t = std::f64::consts::TAU * b;
                [(r * t.cos()) as i16, (r * t.sin()) as i16]
            })
            .collect()
    }

    /// White noise of known power reads back as its density, with a strong
    /// carrier in it or not: the floor is the noise, not the signal.
    #[test]
    fn the_floor_is_the_noise_whatever_carrier_is_in_it() {
        let rate = 48_000;
        let mut seed = 7;
        let mut iq = noise(BINS * BLOCKS, 100.0, &mut seed);
        // Total power 100^2 / 32768^2 = -50.3 dBFS over 48 kHz.
        let want = 20.0 * (100.0f32 / 32768.0).log10() - 10.0 * (rate as f32).log10();
        let mut f = NoiseFloor::default();
        let got = f.push(&iq, rate).unwrap();
        assert!((got - want).abs() < 1.0, "floor {got:.1} dBFS/Hz, want {want:.1}");

        for (n, s) in iq.iter_mut().enumerate() {
            let a = std::f64::consts::TAU * 3000.0 * n as f64 / rate as f64;
            s[0] = s[0].saturating_add((8000.0 * a.cos()) as i16);
            s[1] = s[1].saturating_add((8000.0 * a.sin()) as i16);
        }
        let mut f = NoiseFloor::default();
        let with = f.push(&iq, rate).unwrap();
        assert!((with - want).abs() < 1.0, "a carrier lifted the floor to {with:.1}");
        let f32s: Vec<[f32; 2]> = iq.iter().map(|&[i, q]| [f32::from(i), f32::from(q)]).collect();
        assert!(power_dbfs(&f32s).unwrap() > -13.0, "the carrier is there");
    }

    /// The band noise is what a quiet HF band reads (S2-S4 in SSB, with S9
    /// at -73 dBm and 6 dB an S-unit) and a VHF band is the receiver's own.
    #[test]
    fn band_noise_reads_s2_to_s4_on_hf_and_the_receiver_floor_on_vhf() {
        let ssb = |hz| band_noise_dbm_per_hz(hz) + 10.0 * 2400f32.log10();
        let s = |dbm: f32| 9.0 + (dbm + 73.0) / 6.0;
        for hz in [7_074_000, 10_136_000, 14_074_000] {
            assert!((2.0..=4.5).contains(&s(ssb(hz))), "{hz}: {:.1} dBm, S{:.1}", ssb(hz), s(ssb(hz)));
        }
        assert!((ssb(144_300_000) + 135.0).abs() < 1.0, "{}", ssb(144_300_000));
        // A recording of a bare carrier stays within a receiver's reach.
        assert_eq!(full_scale_for_floor(-200.0, 14_074_000), 0.0);
    }

    #[test]
    fn power_is_relative_to_a_full_scale_complex_sinusoid() {
        let tone: Vec<[f32; 2]> = (0..4800)
            .map(|n| {
                let a = std::f32::consts::TAU * n as f32 / 48.0;
                [16384.0 * a.cos(), 16384.0 * a.sin()]
            })
            .collect();
        assert!((power_dbfs(&tone).unwrap() + 6.02).abs() < 0.05);
        assert_eq!(power_dbfs(&[[0.0, 0.0]]), None);
    }

    /// A Kiwi frame at -6 dBFS with its meter at -80 dBm puts full scale at
    /// -74 dBm, settling there from frames that disagree a little; a meter
    /// on its floor is not believed.
    #[test]
    fn a_kiwi_meter_and_its_frames_give_its_full_scale() {
        let tone: Vec<[f32; 2]> = (0..512)
            .map(|n| {
                let a = std::f32::consts::TAU * n as f32 / 32.0;
                [16384.0 * a.cos(), 16384.0 * a.sin()]
            })
            .collect();
        let mut m = KiwiMeter::default();
        assert_eq!(m.frame(-127.0, &tone), None, "nothing to go on yet");
        let first = m.frame(-80.0, &tone).unwrap();
        assert!((first.full_scale_dbm + 73.98).abs() < 0.05 && first.from == From::Receiver, "{first:?}");
        for k in 0..200 {
            m.frame(if k % 2 == 0 { -79.0 } else { -81.0 }, &tone);
        }
        let l = m.frame(-127.0, &tone).unwrap();
        assert!((l.full_scale_dbm + 73.98).abs() < 0.1, "{l:?}");
    }
}
