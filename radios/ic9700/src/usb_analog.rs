//! Nominal receive analogue chain, SM 10-6/10-7, IC2061 (not IC2041).
//! Values, derivation and discretization limits: notes/ic9700-audio-routing.md.
//! Input is normalized PCM1681 DATA2 Q23; output is PCM2901 ADC Q23.

const Q: i64 = 1 << 30;
const K: f64 = 2.0 * super::audio::FRAME_HZ as f64;
// IC2061, 206x/207x legs: inverting MFB low-pass, with AC-grounded VCOM.
const R1: f64 = 820.0;
const R2: f64 = 3900.0;
const RF: f64 = 8200.0;
const C1: f64 = 3.3e-9;
const CF: f64 = 120e-12;
const A: f64 = CF * (R2 + RF + R2 * RF / R1);
const B: f64 = R2 * RF * C1 * CF;
const D: f64 = 1.0 + A * K + B * K * K;
const LP_B0: i64 = (Q as f64 / D) as i64;
const LP_A1: i64 = (Q as f64 * (2.0 - 2.0 * B * K * K) / D) as i64;
const LP_A2: i64 = (Q as f64 * (1.0 - A * K + B * K * K) / D) as i64;
// R2065/2075, C1532/1533, and PCM2901 typical VIN impedance (SLES034C p4).
const RS: f64 = 100.0;
const RI: f64 = 30_000.0;
const CC: f64 = 10e-6;
const T: f64 = (RS + RI) * CC;
const HP_B0: i64 = (Q as f64 * K * T / (1.0 + K * T)) as i64;
const HP_A1: i64 = (Q as f64 * (1.0 - K * T) / (1.0 + K * T)) as i64;
// TI PCM1681 SBAS384C p7: 0.75*5 Vpp. PCM2901 p4: 0.6*3.3 Vpp.
const GAIN: i64 = (-Q as f64 * (RF / R1) * (0.75 * 5.0) / (0.6 * 3.3) * RI / (RS + RI)) as i64;

#[derive(Default)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub(super) struct Analog {
    lp: [[i64; 2]; 2],
    hp: [i64; 2],
}

impl Analog {
    pub fn reset(&mut self) {
        *self = Self::default();
    }

    /// Bilinear low-pass and AC coupling at the model's 96 kHz frame rate.
    /// Q30 coefficients, Q23 input, i64 states and i128 high-pass feedback.
    /// Saturation belongs at the ADC, after analogue gain, not at the DAC LPF.
    pub fn frame(&mut self, pcm: [i32; 2]) -> [i64; 2] {
        core::array::from_fn(|rx| {
            let x = i64::from(pcm[rx].clamp(-0x80_0000, 0x7f_ffff));
            let y = (LP_B0 * x + self.lp[rx][0]) >> 30;
            self.lp[rx][0] = 2 * LP_B0 * x - LP_A1 * y + self.lp[rx][1];
            self.lp[rx][1] = LP_B0 * x - LP_A2 * y;
            // Keep the high-pass output's fractional Q30 bits in feedback.
            // Rounding it to Q23 every frame creates a large DC bias at
            // this near-unit pole (the coupling corner is only 0.53 Hz).
            let ac = HP_B0 * y + self.hp[rx];
            self.hp[rx] = -HP_B0 * y - ((i128::from(HP_A1) * i128::from(ac)) >> 30) as i64;
            (GAIN * (ac >> 30)) >> 30
        })
    }
}
