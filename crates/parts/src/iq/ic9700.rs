//! Receive-only Nios coefficient consumer. See notes/ic9700-rx-dsp.md.
//! Record layout is confirmed; the SOS recurrence, 48 kHz clock and 12 kHz
//! placement are inferred. Private coefficients are supplied at runtime.
pub const MAX_BLOB: usize = 128 * 1024;
const MAX_SECTIONS: usize = 14;
const RECORD: usize = 16 + 16 * MAX_SECTIONS;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Controls {
    pub passband: u32,
    pub mode: u32,
    pub enable: u32,
    pub agc: u32,
    pub nb: u32,
    pub notch: u32,
    pub nr: u32,
}
impl Controls {
    pub fn case(self) -> u8 { (self.mode >> 8) as u8 }
    pub fn noise_blanker(self) -> bool { self.enable & (1 << 14) != 0 }
    pub fn noise_reduction(self) -> bool { self.enable & (1 << 13) != 0 }
    pub fn auto_notch(self) -> bool { self.enable & (1 << 12) != 0 }
    pub fn manual_notch(self) -> bool { self.enable & (1 << 6) != 0 }
    /// Parameter bytes forwarded by 01004ef0, not a recovered time/amplitude law.
    pub fn nb_fields(self) -> (u8, u8, u8) {
        (self.nb as u8, (self.nb >> 8) as u8, ((self.nb >> 16) & 15) as u8)
    }
    pub fn nr_level(self) -> u8 { (self.nr & 15) as u8 }
    /// Sign, position and three-way width code. Physical Hz/depth remain U.
    pub fn notch_fields(self) -> (bool, u16, u8) {
        (self.notch & (1 << 23) != 0, (self.notch & 1023) as u16, ((self.notch >> 16) & 3) as u8)
    }
    /// Low nibble is the stored time index minus one, not FAST/MID/SLOW.
    /// OFF is receiver-enable bit 8 clear. FM/DV/DD dynamics are unresolved.
    pub fn agc_release_ms(self) -> Option<u32> {
        if self.enable & (1 << 8) == 0 || !matches!(self.case(), 0..=5 | 10) { return None; }
        const MS: [u32; 13] = [100, 200, 300, 500, 800, 1200, 1600, 2000, 2500, 3000, 4000, 5000, 6000];
        const AM_MS: [u32; 13] = [300, 500, 800, 1200, 1600, 2000, 2500, 3000, 4000, 5000, 6000, 7000, 8000];
        (if self.case() == 10 { &AM_MS } else { &MS }).get((self.agc & 15) as usize).copied()
    }
    /// Requested edges, including PBT, in the producer's coordinates.
    /// They are not measured -3 dB edges. Width format has two scales.
    pub fn edges(self) -> Option<super::IfFilter> {
        let q = ((self.passband >> 16) & 511) as i32;
        let signed = ((self.passband as i32) << 19) >> 19;
        let (mut low, mut high) = if self.passband >> 31 == 0 {
            (25 * q - 8000, 25 * signed)
        } else {
            let width = match self.case() {
                0..=5 => 50 * q,
                11 | 12 | 16 => 500 * (q - 9),
                _ => return None,
            };
            (5 * signed - width / 2, 5 * signed + width / 2)
        };
        if self.passband & (1 << 29) != 0 { (low, high) = (-high, -low); }
        (high > low && low >= -21_000 && high <= 21_000)
            .then_some(super::IfFilter { low, high })
    }
}

/// Deliberately explicit unknowns: no calibrated target, attack or maximum
/// gain was recovered. Callers must choose them to enable a relative AGC.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct AgcConfig { pub target: f64, pub attack_ms: u32, pub max_gain: f64 }

#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Agc {
    config: AgcConfig,
    release_ms: u32,
    attack: f64,
    release: f64,
    envelope: f64,
}
impl Agc {
    pub fn new(rate: u32, controls: Controls, config: AgcConfig) -> Result<Self, &'static str> {
        let release_ms = controls.agc_release_ms().ok_or("RX AGC off/unknown time index")?;
        if rate == 0 || config.attack_ms == 0 || !config.target.is_finite()
            || !(1. ..=32767.).contains(&config.target) || !config.max_gain.is_finite()
            || !(1. ..=1024.).contains(&config.max_gain) {
            return Err("RX AGC model parameters");
        }
        let coefficient = |ms| 1. / (1. + rate as f64 * ms as f64 / 1000.);
        Ok(Self { config, release_ms, attack: coefficient(config.attack_ms),
            release: coefficient(release_ms), envelope: config.target })
    }
    pub fn reset(&mut self) { self.envelope = self.config.target; }
    pub fn retime(&mut self, rate: u32) {
        self.attack = 1. / (1. + rate as f64 * self.config.attack_ms as f64 / 1000.);
        self.release = 1. / (1. + rate as f64 * self.release_ms as f64 / 1000.);
    }
    pub fn matches(&self, c: Controls, config: AgcConfig) -> bool {
        self.config == config && c.agc_release_ms() == Some(self.release_ms)
    }
    pub fn envelope(&self) -> f64 { self.envelope }
    pub fn push(&mut self, input: [i32; 2]) -> [i32; 2] {
        // Relative peak detector and one-pole recovery are model choices.
        // Calibration-bank codes are not audio multipliers.
        let level = input[0].unsigned_abs().max(input[1].unsigned_abs()) as f64;
        let alpha = if level > self.envelope { self.attack } else { self.release };
        self.envelope += alpha * (level - self.envelope);
        let gain = (self.config.target / self.envelope.max(1.)).min(self.config.max_gain);
        input.map(|v| (v as f64 * gain).clamp(-262144., 262143.) as i32)
    }
}

/// An already aligned IC331 bank: 256 LE u32 codes and four metadata words.
/// SPI prefix alignment must be established by the caller. No flash writing,
/// calibration fallback constants or guessed dB/voltage conversion exist here.
pub struct CalibrationBank<'a> { bytes: &'a [u8] }
impl<'a> CalibrationBank<'a> {
    pub fn parse_aligned(bytes: &'a [u8]) -> Result<Self, &'static str> {
        if bytes.len() != 1040 || word(bytes, 0) != 0
            || (1..256).any(|n| word(bytes, n*4) < word(bytes, (n-1)*4)) {
            return Err("RX AGC aligned monotonic bank required");
        }
        Ok(Self { bytes })
    }
    pub fn metadata(&self) -> [u32; 4] { core::array::from_fn(|n| word(self.bytes, 1024+n*4)) }
    /// Exact startup expansion at 0100d7f0..0100d924, in processing-port
    /// order. Physical interpretation and interpolation's binary point are U.
    pub fn processing_records(&self) -> [[u32; 2]; 256] {
        core::array::from_fn(|n| [if n == 255 { 0 } else {
            word(self.bytes, (n+1)*4) - word(self.bytes, n*4)
        }, word(self.bytes, n*4)])
    }
}

fn word(b: &[u8], at: usize) -> u32 {
    u32::from_le_bytes(b[at..at + 4].try_into().unwrap())
}
fn float(b: &[u8], at: usize) -> f64 { f32::from_bits(word(b, at)) as f64 }
pub fn checksum(bytes: &[u8]) -> u32 {
    bytes.iter().fold(2166136261u32, |a, &b| (a ^ b as u32).wrapping_mul(16777619))
}

#[derive(Clone, Copy)]
pub struct Profile { bytes: &'static [u8] }
impl Profile {
    /// IHVDSP01: magic, payload checksum, record count; fixed-size records
    /// contain kind (0 channel, 1 manual notch), key, gain, section count,
    /// and fourteen padded quadruples in Nios order (-a2,-a1,b2,b1).
    pub fn parse(bytes: &'static [u8]) -> Result<Self, &'static str> {
        if bytes.len() < 16 || bytes.len() > MAX_BLOB || &bytes[..8] != b"IHVDSP01"
            || checksum(&bytes[12..]) != word(bytes, 8) {
            return Err("Nios RX header/checksum");
        }
        let count = word(bytes, 12) as usize;
        if count == 0 || count > (MAX_BLOB - 16) / RECORD || bytes.len() != 16 + count * RECORD {
            return Err("Nios RX record length");
        }
        for n in 0..count {
            let r = &bytes[16 + n * RECORD..16 + (n + 1) * RECORD];
            let gain = float(r, 8);
            let sections = word(r, 12) as usize;
            if word(r, 0) > 1 || !(1..=MAX_SECTIONS).contains(&sections)
                || !gain.is_finite() || gain <= 0. || gain > 16. {
                return Err("Nios RX gain/count");
            }
            for k in 0..sections {
                let c = core::array::from_fn::<_, 4, _>(|j| float(r, 16 + k * 16 + j * 4));
                // Jury test for 1 - c1*z^-1 - c0*z^-2. Reject NaN,
                // unstable/marginal poles and excessive numerator gain.
                if c.iter().any(|v| !v.is_finite() || v.abs() > 4.)
                    || c[0].abs() >= 1. || 1. - c[1] - c[0] <= 0.
                    || 1. + c[1] - c[0] <= 0. {
                    return Err("Nios RX unstable section");
                }
            }
            if r[16 + sections * 16..].iter().any(|&b| b != 0) {
                return Err("Nios RX padding");
            }
            for p in 0..n {
                let prev = 16 + p * RECORD;
                if word(bytes, prev) == word(r, 0) && word(bytes, prev + 4) == word(r, 4) {
                    return Err("Nios RX duplicate key");
                }
            }
        }
        Ok(Self { bytes })
    }
    fn find(self, kind: u32, key: u32) -> Option<&'static [u8]> {
        self.bytes[16..].chunks_exact(RECORD)
            .find(|r| word(r, 0) == kind && word(r, 4) == key)
    }
    pub fn channel(self, controls: Controls) -> Option<Filter> {
        // FM's generated record can be allpass: selector-driven fixed
        // stages are still unresolved. Do not present that as an FM filter.
        if !matches!(controls.case(), 0..=3 | 10) { return None; }
        // The same wide regimes can arrive with a CW/SSB/AM case in a
        // supplied profile. SYS 0100a808..0100a96c selects extra fabric
        // controls for width codes 11..63; their SOS record alone is not
        // the channel. Edge-format coordinates use a different scale.
        if controls.passband >> 31 != 0 && (controls.passband >> 16) & 63 >= 11 {
            return None;
        }
        Some(Filter::new(self.find(0, controls.passband)?))
    }
    pub fn manual_notch(self, controls: Controls) -> Option<Filter> {
        Some(Filter::new(self.find(1, controls.notch)?))
    }
}

/// Inferred real SOS cascade; f64 preserves narrow sections and tiny leading
/// gains without integer coefficient truncation. No allocation or libm.
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Filter {
    gain: f64,
    count: usize,
    coefficients: [[f64; 4]; MAX_SECTIONS],
    delay: [[[f64; 2]; 2]; MAX_SECTIONS],
}
impl Filter {
    fn new(record: &[u8]) -> Self {
        let mut s = Self { gain: float(record, 8), count: word(record, 12) as usize,
            coefficients: [[0.; 4]; MAX_SECTIONS], delay: [[[0.; 2]; 2]; MAX_SECTIONS] };
        for (k, c) in s.coefficients[..s.count].iter_mut().enumerate() {
            *c = core::array::from_fn(|j| float(record, 16 + k * 16 + j * 4));
        }
        s
    }
    pub fn reset(&mut self) { self.delay.fill([[0.; 2]; 2]); }
    pub fn push(&mut self, input: [f64; 2]) -> [f64; 2] {
        let mut x = input.map(|v| v * self.gain);
        for (c, d) in self.coefficients[..self.count].iter().zip(&mut self.delay) {
            for ch in 0..2 {
                let y = x[ch] + d[ch][0];
                d[ch][0] = c[3] * x[ch] + c[1] * y + d[ch][1];
                d[ch][1] = c[2] * x[ch] + c[0] * y;
                x[ch] = y;
            }
        }
        x
    }
}

#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub(super) struct State {
    profile: Profile,
    controls: Controls,
    channel: Filter,
    notch: Option<Filter>,
    quarter: u8,
}
impl State {
    pub fn new(profile: Profile, controls: Controls) -> Result<Self, &'static str> {
        let channel = profile.channel(controls).ok_or("Nios RX channel not captured")?;
        let notch = if controls.manual_notch() {
            Some(profile.manual_notch(controls).ok_or("Nios RX notch not captured")?)
        } else { None };
        // Adaptive algorithms and their fabric routing have not been recovered.
        if controls.noise_blanker() || controls.noise_reduction() || controls.auto_notch() {
            return Err("Nios RX adaptive algorithm unresolved");
        }
        Ok(Self { profile, controls, channel, notch, quarter: 0 })
    }
    pub fn matches(&self, p: Profile, c: Controls) -> bool {
        core::ptr::eq(self.profile.bytes, p.bytes) && self.controls == c
    }
    pub fn reset(&mut self) {
        self.channel.reset();
        if let Some(n) = &mut self.notch { n.reset(); }
        self.quarter = 0;
    }
    pub fn push(&mut self, v: [i32; 2]) -> [i32; 2] {
        let [i, q] = v.map(|v| v as f64);
        let shifted = match self.quarter { 0 => [i, q], 1 => [-q, i], 2 => [-i, -q], _ => [q, -i] };
        let mut y = self.channel.push(shifted);
        if let Some(n) = &mut self.notch { y = n.push(y); }
        let [i, q] = y;
        y = match self.quarter { 0 => [i, q], 1 => [q, -i], 2 => [-i, -q], _ => [-q, i] };
        self.quarter = (self.quarter + 1) & 3;
        y.map(|v| v.clamp(-262144., 262143.) as i32)
    }
}

#[cfg(feature = "snapshot")]
impl hv_core::snapshot::State for Profile {
    fn save(&self, w: &mut dyn hv_core::snapshot::Write) -> hv_core::snapshot::Result<()> {
        use hv_core::snapshot::{Digest, Sha256};
        let mut h = Sha256::new(); h.update(self.bytes); w.bytes(&h.finalize())
    }
    fn load(&mut self, r: &mut dyn hv_core::snapshot::Read) -> hv_core::snapshot::Result<()> {
        use hv_core::snapshot::{Digest, Sha256};
        let mut h = Sha256::new(); h.update(self.bytes);
        let mut saved = [0; 32]; r.bytes(&mut saved)?;
        if saved == h.finalize()[..] { Ok(()) } else { Err("snapshot Nios RX binding differs") }
    }
    fn read(_: &mut dyn hv_core::snapshot::Read) -> hv_core::snapshot::Result<Self> {
        Err("snapshot Nios RX needs private bindings")
    }
}
