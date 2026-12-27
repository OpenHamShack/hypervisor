//! Radix-2 complex DFT, Hann coherent gain correction, power averaging.
//! Derived from X[k] = sum x[n] w[n] exp(-j 2 pi k n/N).
use super::{DBFS_FLOOR, PI, cos, sin};

#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub(super) struct Scope<const F: usize> { #[cfg(feature = "table-rx")] tables: Option<super::tables::Tables>,
    data: [[i32; 2]; F],
    window: [i32; F],
    twiddle: [[i32; 2]; F],
    power: [u64; F],
    pub bins: [i16; F],
    len: usize,
    averaged: bool,
}

impl<const F: usize> Scope<F> {
    pub fn new() -> Self {
        assert!(F.is_power_of_two() && (32..=4096).contains(&F));
        let mut s = Self { #[cfg(feature = "table-rx")] tables: None,
            data: [[0; 2]; F],
            window: [0; F],
            twiddle: [[0; 2]; F],
            power: [0; F],
            bins: [DBFS_FLOOR as i16; F],
            len: 0,
            averaged: false,
        };
        for n in 0..F {
            s.window[n] =
                ((0.5 - 0.5 * cos(2.0 * PI * n as f64 / (F - 1) as f64)) * 32768.0) as i32;
            let a = 2.0 * PI * n as f64 / F as f64;
            s.twiddle[n] = [(cos(a) * 32768.0) as i32, (sin(a) * 32768.0) as i32];
        }
        s
    }

    pub fn reset(&mut self) {
        self.len = 0;
        self.averaged = false;
        self.power.fill(0);
        self.bins.fill(DBFS_FLOOR as i16);
    }

    pub fn push(&mut self, raw: [i32; 2]) {
        // One bounded acquisition per row. No FFT work on discarded samples.
        if self.len < F {
            self.data[self.len] = raw;
            self.len += 1;
        }
    }

    pub fn transform(&mut self, average_shift: u8) -> bool {
        if self.len != F {
            return false;
        }
        self.len = 0;
        for n in 0..F {
            self.data[n] = self.data[n].map(|v| q15(v as i64 * self.window[n] as i64));
        }
        let bits = F.trailing_zeros();
        for n in 0..F {
            let r = n.reverse_bits() >> (usize::BITS - bits);
            if r > n {
                self.data.swap(n, r);
            }
        }
        let mut size = 2;
        while size <= F {
            for base in (0..F).step_by(size) {
                for k in 0..size / 2 {
                    let [c, s] = self.twiddle[k * F / size];
                    let [i, q] = self.data[base + k + size / 2];
                    let t = [
                        q15(i as i64 * c as i64 + q as i64 * s as i64),
                        q15(q as i64 * c as i64 - i as i64 * s as i64),
                    ];
                    let a = self.data[base + k];
                    self.data[base + k] = [a[0] + t[0], a[1] + t[1]];
                    self.data[base + k + size / 2] = [a[0] - t[0], a[1] - t[1]];
                }
            }
            size *= 2;
        }
        for k in 0..F {
            let [i, q] = self.data[(k + F / 2) % F];
            let p = (i as i64 * i as i64 + q as i64 * q as i64) as u64;
            self.power[k] = if self.averaged {
                let delta = p as i64 - self.power[k] as i64;
                (self.power[k] as i64 + delta / (1i64 << average_shift)) as u64
            } else {
                p
            };
            // Hann's coherent gain is (F-1)/(2F). Keep the FFT unscaled
            // until this point to avoid losing weak tones at each butterfly.
            #[cfg(not(feature = "table-rx"))] { self.bins[k] = fractional_level(self.power[k] * 4, ((F - 1) * (F - 1)) as u64); } #[cfg(feature = "table-rx")] { self.bins[k] = self.tables.map_or_else(|| fractional_level(self.power[k] * 4, ((F - 1) * (F - 1)) as u64), |t| (t.dbm(self.power[k] * 4 / ((F - 1) * (F - 1)) as u64) + 300) as i16); }
        }
        self.averaged = true;
        true
    }
}

fn q15(product: i64) -> i32 {
    // Nearest rounding keeps symmetric low-level noise centered at zero.
    // Arithmetic truncation biases the windowed samples negative and makes
    // a false DC carrier visible once fractional powers are retained.
    ((product + (1 << 14)) >> 15) as i32
}

/// Logarithm of a power ratio, before clamping or integer division. Dividing
/// FFT power by Hann's gain first discards sub-unit powers: weak noise becomes
/// an all-zero trace/palette input even though the FFT acquired it correctly.
/// Use the same octave interpolation as the relative meter, retaining the
/// ratio's fractional part. Q15 full-scale power is 2^30.
fn fractional_level(numerator: u64, denominator: u64) -> i16 {
    if numerator == 0 { return DBFS_FLOOR as i16; }
    let mut exponent = denominator.leading_zeros() as i32 - numerator.leading_zeros() as i32;
    let (mut n, d) = if exponent >= 0 {
        (u128::from(numerator), u128::from(denominator) << exponent)
    } else {
        (u128::from(numerator) << -exponent, u128::from(denominator))
    };
    if n < d { n *= 2; exponent -= 1; }
    let fraction = ((n - d) * 301 / d) as i32;
    (((exponent - 30) * 301 + fraction) / 10).clamp(DBFS_FLOOR, 200) as i16
}

/// Peak detector when reducing bins; linear interpolation when enlarging.
/// Frequency arithmetic is mHz, with no wrap at the source's Nyquist edge.
pub(super) fn sample(bins: &[i16], start: i64, step: i64, f: i64, width: i64) -> i16 {
    let n = bins.len() as i64;
    let d = f - start;
    if 2 * d + width < -step || 2 * d - width > (2 * n - 1) * step {
        return DBFS_FLOOR as i16;
    }
    if width > step {
        let lo = 2 * d - width - step;
        let k0 = (-((-lo).div_euclid(2 * step))).clamp(0, n - 1);
        let k1 = (2 * d + width + step).div_euclid(2 * step).clamp(0, n - 1);
        bins[k0 as usize..=k1.max(k0) as usize]
            .iter()
            .copied()
            .max()
            .unwrap()
    } else {
        let k = d.div_euclid(step).clamp(0, n - 1) as usize;
        let a = bins[k] as i64;
        if k + 1 == bins.len() {
            return a as i16;
        }
        let frac = (d - k as i64 * step).clamp(0, step);
        (a + (bins[k + 1] as i64 - a) * frac / step) as i16
    }
}

#[cfg(feature = "table-rx")]
impl<const F: usize> Scope<F> {
    #[cfg(feature = "table-rx")]
    pub fn use_tables(&mut self, tables: super::tables::Tables) {
        self.tables = Some(tables);
        for n in 0..F {
            let phase = ((n as u64 * (1u64 << 32)) / F as u64) as u32;
            self.twiddle[n] = tables.oscillator(phase);
            let phase = ((n as u64 * (1u64 << 32)) / (F - 1) as u64) as u32;
            self.window[n] = (32768 - tables.oscillator(phase)[0]) / 2;
        }
        self.reset();
    }

}
