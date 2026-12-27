//! Optional private RX data. The format and algorithms are ours; no vendor
//! words live here. Filter clocks, stage order and log interpretation are
//! provisional choices recorded by the IC-9700 adapter's packer.
use super::{FLOOR, Mode, atan2, dbm, isqrt};

pub const MAX_BLOB: usize = 128 * 1024;
const MAX_TAPS: usize = 2048;
const SECTIONS: usize = 9;

#[derive(Clone, Copy)]
pub struct Words(&'static [u8]);
impl Words {
    pub fn len(self) -> usize {
        self.0.len() / 4
    }
    pub fn is_empty(self) -> bool {
        self.0.is_empty()
    }
    pub fn get(self, n: usize) -> i32 {
        i32::from_le_bytes(self.0[n * 4..n * 4 + 4].try_into().unwrap())
    }
    fn interpolate(self, position_q32: u64) -> i64 {
        let n = (position_q32 >> 32) as usize;
        let a = self.get(n) as i64;
        let b = self.get((n + 1).min(self.len() - 1)) as i64;
        (a << 32) + (b - a) * (position_q32 as u32 as i64)
    }
}

#[derive(Clone, Copy)]
pub struct Tables {
    sections: [Words; SECTIONS],
    rate: u32,
    log_step_q24: i32,
}
impl Tables {
    /// Bounded, endian-independent parser. Corrupt or partial data never
    /// enables the profile. Input contains raw analytic words and Q30 FIRs.
    pub fn parse(bytes: &'static [u8]) -> Result<Self, &'static str> {
        // v2 requires the corrected-layout bundle gate in ic9700_rx_pack.py.
        // Old hand-decode blobs must be regenerated, even with a valid checksum.
        if bytes.len() < 20 || bytes.len() > MAX_BLOB || &bytes[..8] != b"IHVRX002" {
            return Err("RX table header");
        }
        let word = |n: usize| u32::from_le_bytes(bytes[n..n + 4].try_into().unwrap());
        let checksum = bytes[8..16]
            .iter()
            .chain(&bytes[20..])
            .fold(2166136261u32, |a, &b| (a ^ b as u32).wrapping_mul(16777619));
        if word(16) != checksum {
            return Err("RX table checksum");
        }
        let mut t = Self {
            sections: [Words(&[]); SECTIONS],
            rate: word(8),
            log_step_q24: word(12) as i32,
        };
        if t.rate != 96_000 || !(1..=1 << 24).contains(&t.log_step_q24) {
            return Err("RX table clock/log scale");
        }
        let mut pos = 20;
        for (n, section) in t.sections.iter_mut().enumerate() {
            if pos + 4 > bytes.len() {
                return Err("RX table section");
            }
            let count = word(pos) as usize;
            pos += 4;
            let stride = if n < 4 { 4 } else { 8 };
            if !(2..=MAX_TAPS).contains(&count) || count * stride > bytes.len() - pos {
                return Err("RX table length");
            }
            *section = Words(&bytes[pos..pos + count * stride]);
            pos += count * stride;
            if n < 2 {
                if !count.is_power_of_two()
                    || (0..count).any(|k| section.get(k).unsigned_abs() > 1 << 20)
                    || section.get(if n == 0 { count / 4 } else { 0 }) <= 0
                {
                    return Err("RX oscillator range");
                }
            } else if n < 4 {
                if section.get(0) < 0
                    || (1..count).any(|k| section.get(k) < section.get(k - 1))
                    || section.get(count - 1) <= section.get(0)
                    || section.get(count - 1) > 1 << 20
                {
                    return Err("RX monotonic range");
                }
            } else {
                let l1: u64 = (0..count * 2)
                    .map(|k| section.get(k).unsigned_abs() as u64)
                    .sum();
                if l1 == 0 || l1 > 8u64 << 30 {
                    return Err("RX FIR gain bound");
                }
            }
        }
        if pos != bytes.len()
            || t.sections[2].get(0) != 0
            || t.sections[3].get(0) <= 0
            || (t.sections[3].get(t.sections[3].len() - 1) as i64) < 2 * t.sections[3].get(0) as i64
        {
            return Err("RX table domain");
        }
        Ok(t)
    }
    pub fn supports_rate(self, rate: u32) -> bool {
        rate == self.rate || rate == self.rate * 2
    }
    pub fn audio_rate(self) -> u32 {
        self.rate
    }
    pub fn analytic(self, n: usize) -> Words {
        self.sections[n]
    }
    /// 0: anti-alias, 1: USB, 2: LSB, 3: FM/AM, 4: CW.
    pub fn fir(self, n: usize) -> Words {
        self.sections[n + 4]
    }

    fn wave(self, which: usize, phase: u32) -> i32 {
        let w = self.sections[which];
        let p = phase as u64 * w.len() as u64;
        let n = (p >> 32) as usize;
        let a = w.get(n) as i64;
        let b = w.get((n + 1) % w.len()) as i64;
        let sample_q32 = (a << 32) + (b - a) * (p as u32 as i64);
        let scale = w.get(if which == 0 { w.len() / 4 } else { 0 }).abs() as i64;
        ((sample_q32 as i128 * 32767) / ((scale as i128) << 32)) as i32
    }
    /// Interpolate the raw sine and cosine independently. The cosine's
    /// effective signed width is declared by the private converter.
    pub fn oscillator(self, phase: u32) -> [i32; 2] {
        [self.wave(1, phase), self.wave(0, phase)]
    }
    fn magnitude_q16(self, p: u64) -> u64 {
        if p == 0 {
            return 0;
        }
        // Block floating point confines interpolation to [1/4,1), away
        // from sqrt's singular derivative at zero, without losing weak bins.
        let shift = (64 - p.leading_zeros()).div_ceil(2) * 2;
        let w = self.sections[2];
        let pos = (((p as u128 * (w.len() - 1) as u128) << 32) >> shift) as u64;
        let value = w.interpolate(pos) as u128;
        ((value * (1u128 << (shift / 2)) >> 16) / w.get(w.len() - 1) as u128) as u64
    }
    pub fn magnitude(self, p: u64) -> u64 {
        self.magnitude_q16(p) >> 16
    }
    /// The positive exp-like region is inverted to obtain a log mantissa.
    /// Address-to-log2 slope is a private least-squares inference. The
    /// exponent and dB conversion use ordinary mathematical constants.
    pub fn dbm(self, p: u64) -> i32 {
        let a = self.magnitude_q16(p);
        if a == 0 {
            return FLOOR;
        }
        let e = 63 - a.leading_zeros();
        let w = self.sections[3];
        let target_q32 = ((a as u128 * w.get(0) as u128) << 32) >> e;
        let mut lo = 0;
        let mut hi = w.len() - 1;
        while hi - lo > 1 {
            let mid = (lo + hi) / 2;
            if ((w.get(mid) as u128) << 32) <= target_q32 {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        let den = (w.get(hi) - w.get(lo)).max(1) as u128;
        let fraction_q24 = ((target_q32 - ((w.get(lo) as u128) << 32)) / den >> 8) as i64;
        let index_q24 = ((lo as i64) << 24) + fraction_q24;
        let log_q24 = ((e as i64 - 31) << 24) + ((index_q24 * self.log_step_q24 as i64) >> 24);
        (-300 + (log_q24 * 60206 / (1000i64 << 24)) as i32).clamp(FLOOR, -100)
    }
}

#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
struct Fir {
    delay: [[i32; 2]; MAX_TAPS],
    pos: usize,
}
impl Fir {
    fn new() -> Self {
        Self {
            delay: [[0; 2]; MAX_TAPS],
            pos: 0,
        }
    }
    fn reset(&mut self) {
        self.delay.fill([0; 2]);
        self.pos = 0;
    }
    fn push(&mut self, x: [i32; 2], coefficients: Words, output: bool) -> Option<[i32; 2]> {
        let taps = coefficients.len() / 2;
        self.delay[self.pos] = x;
        self.pos = (self.pos + 1) % taps;
        if !output {
            return None;
        }
        let mut sum = [0i64; 2];
        for k in 0..taps {
            let v = self.delay[(self.pos + taps - 1 - k) % taps];
            let c = [
                coefficients.get(k * 2) as i64,
                coefficients.get(k * 2 + 1) as i64,
            ];
            sum[0] += v[0] as i64 * c[0] - v[1] as i64 * c[1];
            sum[1] += v[0] as i64 * c[1] + v[1] as i64 * c[0];
        }
        Some(sum.map(|v| ((v + (1 << 29)) >> 30).clamp(-262144, 262143) as i32))
    }
}
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub(super) struct State {
    pub tables: Tables,
    dec: Fir,
    channel: Fir,
    odd: bool,
}
impl State {
    pub fn new(tables: Tables) -> Self {
        Self {
            tables,
            dec: Fir::new(),
            channel: Fir::new(),
            odd: false,
        }
    }
    pub fn reset(&mut self) {
        self.dec.reset();
        self.channel.reset();
        self.odd = false;
    }
    pub fn filter(&mut self, mut x: [i32; 2], rate: u32, mode: Mode) -> Option<[i32; 2]> {
        if rate != self.tables.audio_rate() {
            self.odd = !self.odd;
            x = self.dec.push(x, self.tables.fir(0), !self.odd)?;
        }
        let bank = match mode {
            Mode::Usb | Mode::Rttyr => 1,
            Mode::Lsb | Mode::Rtty => 2,
            Mode::Cw | Mode::Cwr => 4,
            _ => 3,
        };
        self.channel.push(x, self.tables.fir(bank), true)
    }
}

// The generic implementation stays at its original source locations so
// disabled-profile images retain their panic metadata as well as DSP.
impl super::Demodulator {
    pub(super) fn push_tables(&mut self, raw: [i32; 2]) -> Option<i16> {
        let o = self.oscillator(self.phase);
        self.phase = self.phase.wrapping_add(self.step);
        let x = [
            ((raw[0] as i64 * o[0] as i64 - raw[1] as i64 * o[1] as i64) >> 15) as i32,
            ((raw[0] as i64 * o[1] as i64 + raw[1] as i64 * o[0] as i64) >> 15) as i32,
        ];
        let v = self
            .tables
            .as_mut()
            .unwrap()
            .filter(x, self.rate, self.mode)?;
        if self.outside {
            self.level = FLOOR;
            return Some(0);
        }
        self.power += (v[0] as i64 * v[0] as i64 + v[1] as i64 * v[1] as i64) as u64;
        self.count += 1;
        if self.count == 1024 {
            self.level = self.power_dbm(self.power / 1024);
            self.power = 0;
            self.count = 0;
        }
        let v = self.agc.as_mut().map_or(v, |a| a.push(v));
        let audio = match self.mode {
            Mode::Usb | Mode::Lsb | Mode::Rtty | Mode::Rttyr => v[0] * 2,
            Mode::Cw | Mode::Cwr => {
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
                let p = (v[0] as i64 * v[0] as i64 + v[1] as i64 * v[1] as i64) as u64;
                let magnitude = self.magnitude(p) as i32;
                self.remove_dc(magnitude) * 2
            }
            Mode::Fm => {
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
        Some(audio.clamp(-32768, 32767) as i16)
    }
    pub(super) fn power_dbm(&self, p: u64) -> i32 {
        if let Some(t) = &self.tables {
            return t.tables.dbm(p);
        }
        dbm(p)
    }
    pub(super) fn magnitude(&self, p: u64) -> u64 {
        if let Some(t) = &self.tables {
            return t.tables.magnitude(p);
        }
        isqrt(p)
    }
}

// Immutable private tables are supplied afresh by the caller. A snapshot
// validates their content without serializing references or copying tables.
#[cfg(feature = "snapshot")]
impl hv_core::snapshot::State for Tables {
    fn save(&self, w: &mut dyn hv_core::snapshot::Write) -> hv_core::snapshot::Result<()> {
        use hv_core::snapshot::{Digest, Sha256};
        let mut hash = Sha256::new();
        hash.update(self.rate.to_le_bytes());
        hash.update(self.log_step_q24.to_le_bytes());
        for words in self.sections {
            hash.update((words.0.len() as u64).to_le_bytes());
            hash.update(words.0);
        }
        w.bytes(&hash.finalize())
    }
    fn load(&mut self, r: &mut dyn hv_core::snapshot::Read) -> hv_core::snapshot::Result<()> {
        struct Fingerprint([u8; 32]);
        impl hv_core::snapshot::Write for Fingerprint {
            fn bytes(&mut self, b: &[u8]) -> hv_core::snapshot::Result<()> {
                self.0.copy_from_slice(b); Ok(())
            }
        }
        let mut expected = Fingerprint([0; 32]);
        self.save(&mut expected)?;
        let mut saved = [0; 32]; r.bytes(&mut saved)?;
        if saved == expected.0 { Ok(()) } else { Err("snapshot RX table binding differs") }
    }
    fn read(_: &mut dyn hv_core::snapshot::Read) -> hv_core::snapshot::Result<Self> {
        Err("snapshot RX tables require fresh matching bindings")
    }
}

#[cfg(all(test, feature = "snapshot"))]
mod snapshot_tests {
    use super::*;
    use hv_core::snapshot::{State as Codec, Write};
    struct Bytes(std::vec::Vec<u8>);
    impl Write for Bytes {
        fn bytes(&mut self, b: &[u8]) -> hv_core::snapshot::Result<()> {
            self.0.extend_from_slice(b); Ok(())
        }
    }
    fn encode(v: &impl Codec) -> std::vec::Vec<u8> {
        let mut w = Bytes(std::vec::Vec::new()); v.save(&mut w).unwrap(); w.0
    }
    fn tables(rate: u32) -> Tables {
        // Original synthetic two-tap complex FIR; no firmware tables.
        let words = [1i32 << 29, 0, 1 << 29, 0];
        let data: std::vec::Vec<u8> = words.iter().flat_map(|w| w.to_le_bytes()).collect();
        let bytes = std::boxed::Box::leak(data.into_boxed_slice());
        Tables { sections: [Words(bytes); SECTIONS], rate, log_step_q24: 1 }
    }
    #[test]
    fn snapshot_preserves_filter_history_and_requires_matching_table_binding() {
        let mut a = State::new(tables(96_000));
        for n in 0..13 { a.filter([n * 713, -n * 157], 96_000, Mode::Usb); }
        let saved = encode(&a);
        let mut b = State::new(tables(96_000));
        b.load(&mut &saved[..]).unwrap();
        for n in 13..100 {
            let sample = [n * 713, -n * 157];
            assert_eq!(a.filter(sample, 96_000, Mode::Usb), b.filter(sample, 96_000, Mode::Usb));
        }
        assert_eq!(encode(&a), encode(&b));
        let mut wrong = State::new(tables(48_000));
        assert!(wrong.load(&mut &saved[..]).is_err());
        assert!(<Tables as Codec>::read(&mut &saved[..]).is_err());
    }
}

#[cfg(test)]
mod tests {
    use super::Tables;

    #[test]
    fn corrected_profile_revision_rejects_checksum_valid_legacy_blob() {
        // Entirely synthetic words; this exercises the real parser without
        // depending on private tables or their particular numeric values.
        let mut bytes = b"IHVRX002".to_vec();
        bytes.extend(96_000u32.to_le_bytes());
        bytes.extend((1i32 << 20).to_le_bytes());
        bytes.extend(0u32.to_le_bytes());
        for words in [
            &[0i32, 1, 0, -1][..],
            &[1, 0, -1, 0],
            &[0, 1],
            &[1, 2],
        ] {
            bytes.extend((words.len() as u32).to_le_bytes());
            for word in words {
                bytes.extend(word.to_le_bytes());
            }
        }
        for _ in 0..5 {
            bytes.extend(2u32.to_le_bytes());
            for word in [1i32 << 29, 0, 1 << 29, 0] {
                bytes.extend(word.to_le_bytes());
            }
        }
        let checksum = bytes[8..16].iter().chain(&bytes[20..]).fold(
            2166136261u32,
            |a, &b| (a ^ b as u32).wrapping_mul(16777619),
        );
        bytes[16..20].copy_from_slice(&checksum.to_le_bytes());
        assert!(Tables::parse(Box::leak(bytes.clone().into_boxed_slice())).is_ok());
        bytes[..8].copy_from_slice(b"IHVRX001");
        assert!(matches!(
            Tables::parse(Box::leak(bytes.into_boxed_slice())),
            Err("RX table header")
        ));
    }
}
