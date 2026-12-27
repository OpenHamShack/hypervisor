//! Receive-only 128 kbit/s GMSK slicer in the FPGA.
//!
//! The main CPU owns DD framing/FEC/CRCs (9700E150: 0x2022d43c).
//! DD_DIN/DD_CLK wire the FPGA to main's clocked SCIF6, LSB first per byte.
//! See notes/ic9700-dd.md for the firmware and schematic evidence.
//! No packet acceptance, call filtering or Ethernet bypass lives here.
//! Input is channel-centred complex Q15, at 4..16 samples/symbol.

pub const BIT_RATE: u32 = 128_000;

#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Demodulator {
    config: Option<(u32, i64, i64)>,
    previous: [i32; 2],
    rotation: [i32; 2],
    phase: i64,
    sign: bool,
    have_sign: bool,
    byte: u8,
    bits: u8,
    pub bytes: u64,
}
impl Default for Demodulator {
    fn default() -> Self {
        Self::new()
    }
}
impl Demodulator {
    pub const fn new() -> Self {
        Self {
            config: None,
            previous: [0; 2],
            rotation: [32768, 0],
            phase: 0,
            sign: false,
            have_sign: false,
            byte: 0,
            bits: 0,
            bytes: 0,
        }
    }
    pub fn reset(&mut self) {
        self.config = None;
        self.previous = [0; 2];
        self.phase = 0;
        self.have_sign = false;
        self.byte = 0;
        self.bits = 0;
    }
    /// Metadata follows the source's CI-V tuning. Reject channels outside
    /// 23 cm, undersampled recordings and passbands crossing Nyquist.
    pub fn configure(&mut self, rate: u32, centre: i64, dial: i64) -> bool {
        let offset = dial.saturating_sub(centre);
        if !(512_000..=2_048_000).contains(&rate)
            || !(1_240_000_000..=1_300_000_000).contains(&dial)
            || offset.unsigned_abs().saturating_add(75_000) >= rate as u64 / 2
        {
            self.reset();
            return false;
        }
        let cfg = (rate, centre, dial);
        if self.config != Some(cfg) {
            self.reset();
            self.config = Some(cfg);
            // Rotate the differential phasor, rather than every input
            // sample. Taylor coefficients are standard trig equations.
            let angle = 2.0 * core::f64::consts::PI * offset as f64 / rate as f64;
            let mut sin = angle;
            let mut cos = 1.0;
            let mut st = angle;
            let mut ct = 1.0;
            for k in 1..12 {
                st *= -angle * angle / ((2 * k) * (2 * k + 1)) as f64;
                ct *= -angle * angle / ((2 * k - 1) * (2 * k)) as f64;
                sin += st;
                cos += ct;
            }
            self.rotation = [(cos * 32768.0) as i32, (sin * 32768.0) as i32];
        }
        true
    }
    /// One complex sample; output is a modem byte, never a transmit command.
    pub fn push(&mut self, iq: [i16; 2]) -> Option<u8> {
        let (rate, _, _) = self.config?;
        let x = iq.map(i32::from);
        let p = self.previous;
        self.previous = x;
        let energy = x[0] as i64 * x[0] as i64 + x[1] as i64 * x[1] as i64;
        let old_energy = p[0] as i64 * p[0] as i64 + p[1] as i64 * p[1] as i64;
        if energy < 64 || old_energy < 64 {
            self.have_sign = false;
            return None;
        }
        // Differential phase detector. Correct the known source/dial
        // offset before slicing; amplitude changes do not change its sign.
        let cross = p[0] as i64 * x[1] as i64 - p[1] as i64 * x[0] as i64;
        let dot = p[0] as i64 * x[0] as i64 + p[1] as i64 * x[1] as i64;
        let sign = cross * self.rotation[0] as i64 - dot * self.rotation[1] as i64 >= 0;
        let fs = rate as i64;
        if self.have_sign && sign != self.sign {
            // Transition-directed timing loop: a zero crossing marks a
            // symbol boundary. Slew gently so noise cannot reset timing.
            let error = if self.phase > fs / 2 {
                self.phase - fs
            } else {
                self.phase
            };
            self.phase = (self.phase - error / 4).rem_euclid(fs);
        }
        self.sign = sign;
        self.have_sign = true;
        let before = self.phase;
        self.phase += BIT_RATE as i64;
        let sample = before < fs / 2 && self.phase >= fs / 2;
        self.phase %= fs;
        if !sample {
            return None;
        }
        self.byte |= (sign as u8) << self.bits;
        self.bits += 1;
        if self.bits != 8 {
            return None;
        }
        let byte = self.byte;
        self.byte = 0;
        self.bits = 0;
        self.bytes += 1;
        Some(byte)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::{f64::consts::PI, vec, vec::Vec};

    /// Independent continuous-phase Gaussian fixture; no receiver internals.
    fn waveform(bits: &[u8], rate: u32, offset: f64, delay: usize) -> Vec<[i16; 2]> {
        let sps = rate as f64 / BIT_RATE as f64;
        let half = (3.0 * sps).ceil() as i32;
        let sigma = 0.265 * sps; // BT=.5 Gaussian impulse standard deviation.
        let kernel: Vec<_> = (-half..=half)
            .map(|n| (-0.5 * (n as f64 / sigma).powi(2)).exp())
            .collect();
        let norm: f64 = kernel.iter().sum();
        let mut phase = 0.7;
        let mut out = vec![[0, 0]; delay];
        for n in 0..((bits.len() + 6) as f64 * sps) as usize {
            let mut f = 0.0;
            for (j, &weight) in kernel.iter().enumerate() {
                let t = n as f64 + j as f64 - 2.0 * half as f64;
                if t >= 0.0 && (t / sps) < bits.len() as f64 {
                    f += weight * (2.0 * bits[(t / sps) as usize] as f64 - 1.0) / norm;
                }
            }
            phase += PI * f / (2.0 * sps) + 2.0 * PI * offset / rate as f64;
            out.push([
                (14000.0 * phase.cos()) as i16,
                (14000.0 * phase.sin()) as i16,
            ]);
        }
        out
    }

    #[test]
    fn recovers_gmsk_with_fractional_timing_and_frequency_translation() {
        let preamble: Vec<_> = (0..128).map(|n| (n & 1) as u8).collect();
        let mut pn = Vec::new();
        let mut state = 0x7fu8;
        for _ in 0..1200 {
            let bit = ((state >> 6) ^ (state >> 3)) & 1;
            state = (state << 1) | bit;
            pn.push(bit);
        }
        let mut bits = preamble;
        bits.extend_from_slice(&pn);
        bits.extend_from_slice(&[0; 16]); // flush a complete final modem byte
        for (rate, offset, delay) in [(512_000, 0, 0), (600_000, 40_000, 3), (768_000, -60_000, 7)]
        {
            let iq = waveform(&bits, rate, offset as f64, delay);
            let mut d = Demodulator::new();
            assert!(d.configure(rate, 1_260_000_000, 1_260_000_000 + offset));
            let mut decoded = Vec::new();
            for chunk in iq.chunks(113) {
                for &sample in chunk {
                    if let Some(byte) = d.push(sample) {
                        decoded.extend((0..8).map(|k| (byte >> k) & 1));
                    }
                }
            }
            assert!(
                decoded.windows(pn.len()).any(|v| v == pn),
                "rate={rate} offset={offset}"
            );
        }
    }

    #[test]
    fn invalid_sources_and_discontinuities_clear_partial_bytes() {
        let mut d = Demodulator::new();
        assert!(!d.configure(96_000, 1_260_000_000, 1_260_000_000));
        assert!(!d.configure(512_000, 145_000_000, 145_000_000));
        assert!(!d.configure(512_000, 1_260_000_000, 1_260_300_000));
        assert_eq!(d.push([1000, 0]), None);
        assert!(d.configure(512_000, 1_260_000_000, 1_260_000_000));
        for _ in 0..8 {
            d.push([1000, 0]);
        }
        d.reset();
        assert_eq!(d.bits, 0);
        assert_eq!(d.push([1000, 0]), None);
    }
}
