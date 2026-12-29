//! Shared demodulator and tcp 7301 outputs into the 705's DSP/SSIF peer.
use crate::{audio::Audio, ifdsp::IfDsp};
use hv_core::mmio::GuestMem;
use parts::{
    iq::{Adapter, Calibration},
    rflink::RfSink,
};

pub const CALIBRATION: Calibration = Calibration::RELATIVE;
pub const POINTS: usize = 475;
const PAIRS: usize = POINTS.div_ceil(2);
/// 705E140's four S0/S9/S9+60 adjustment triples (HF, 50, 144, 430).
pub const METER_CAL: u32 = 0x203e_bd97;
const DEFAULT_CAL: [[u16; 3]; 4] = [
    [61, 252, 558],
    [57, 249, 552],
    [117, 213, 519],
    [111, 195, 500],
];
pub fn band(hz: u32) -> usize {
    match hz {
        0..50_000_000 => 0,
        50_000_000..108_000_000 => 1,
        108_000_000..400_000_000 => 2,
        _ => 3,
    }
}
/// Model dBm -> this firmware's three-point raw scale. Calibration is read,
/// never seeded or overwritten; blank/invalid data uses its defaults.
///
/// The three points are taken as S0, S9 and S9+60 on the IARU scale (S9 at
/// -73 dBm, 6 dB an S-unit, so S0 at -127 dBm), as the IC-7300's seeded
/// points (rf.rs) and the other radios' level maps are, so a source of
/// known level reads the same S on every radio. S0 used to sit at -97 dBm
/// here, which put a quiet band at S0 on this radio and S3 on the others.
pub fn meter_raw(dbm10: i32, cal: [u16; 3]) -> u16 {
    parts::iq::s_meter_raw(dbm10, cal)
}
/// E140 scope producer 0x2011fa44: remove only the acquisition correction
/// from a matching native state. FIX/SCROLL window selection stays CPU-owned.
pub fn sync_scope_axis(dsp: &mut IfDsp, mem: &mut dyn GuestMem) {
    let mut state = [0; 0x24];
    let bias = (|| {
        mem.read(0x2049_9498, &mut state).ok()?;
        let word = |n| i64::from(u32::from_le_bytes(state[n..n + 4].try_into().unwrap()));
        let dial = word(0x10);
        let raw = word(0x20) as i32;
        if dial == 0 || word(0x14) == 0 || state[4] > 1
            || dsp.frequency.map(i64::from) != Some(dial / 100 * 100)
            || raw != dsp.scope_offset {
            return None;
        }
        let display = if state[4] == 1 { word(0x0c) - dial } else { 0 };
        i32::try_from(i64::from(raw) - display).ok()
    })();
    dsp.scope_bias_hz = bias.unwrap_or(0);
}

pub struct Receive<'a> {
    pub dsp: &'a mut IfDsp,
    pub dv: &'a mut crate::dvdsp::DvDsp,
    pub audio: &'a mut Audio,
}
impl Receive<'_> {
    pub fn calibration_from(&mut self, mem: &mut dyn GuestMem) {
        let mut bytes = [0; 24];
        if mem.read(METER_CAL, &mut bytes).is_ok() {
            for (n, p) in bytes.chunks_exact(6).enumerate() {
                let cal = core::array::from_fn(|i| u16::from_le_bytes([p[i * 2], p[i * 2 + 1]]));
                if cal[0] < cal[1] && cal[1] < cal[2] && cal[2] <= 1023 {
                    self.dsp.meter_cal[n] = cal;
                }
            }
        }
    }
}
impl RfSink for Receive<'_> {
    fn audio(&mut self, rate: u32, pcm: &[i16]) {
        self.dv.stop_receive();
        self.audio.feed(rate, pcm);
    }
    fn discriminator(&mut self, rate: u32, pcm: &[i16]) {
        self.audio.off();
        self.dv.receive(rate, pcm);
    }
    fn vfo(&mut self, hz: i64) { self.dv.source_frequency(hz); }
    fn level(&mut self, dbm10: i32) {
        let i = band(self.dsp.frequency.unwrap_or(0));
        self.dsp.level = meter_raw(dbm10, self.dsp.meter_cal[i]);
    }
    fn spectrum(&mut self, _: u64, start: i64, step: i64, levels: &[i16]) {
        self.audio.controls(self.dsp);
        self.audio.scope.spectrum(start, step, levels);
    }
    fn reference(&mut self, dbm10: i32) {
        self.audio.scope.floor = dbm10;
    }
    fn off(&mut self) {
        self.dv.stop_receive();
        self.audio.off();
        self.dsp.level = 0;
    }
}
impl Adapter for Receive<'_> {
    fn calibration(&self) -> Calibration {
        CALIBRATION
    }
}
pub(crate) const fn default_cal() -> [[u16; 3]; 4] {
    DEFAULT_CAL
}

/// Serial scope frames, not a guest-RAM mailbox. Header + 238 packed
/// words, aligned to the CPU's 36-frame DMA blocks. Pending rows are
/// latched at the header; a retune cannot mix tags or split a row.
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Scope {
    pending: [u32; PAIRS],
    active: [u32; PAIRS],
    position: usize,
    available: bool,
    restart: bool,
    pub floor: i32,
    pub centre_hz: i64,
    pub span_hz: u32,
    tag: u32,
    speed: u32,
    pub rows: u64,
}
impl Default for Scope {
    fn default() -> Self {
        Self::new()
    }
}
impl Scope {
    pub const fn new() -> Self {
        Self {
            pending: [0; PAIRS],
            active: [0; PAIRS],
            position: 0,
            available: false,
            restart: false,
            floor: -1200,
            centre_hz: 0,
            span_hz: 50_000,
            tag: 0,
            speed: 0,
            rows: 0,
        }
    }
    pub fn configure(&mut self, d: &IfDsp) {
        let centre = d.frequency.unwrap_or(0) as i64 + d.display_scope_offset_hz();
        let span = ((d.scope_word >> 8) & 0x3ff).max(1) * 1000;
        let tag = (d.scope_word >> 20) & 15;
        let speed = ((d.scope_word >> 3) & 3).min(2);
        if (centre, span, tag, speed) != (self.centre_hz, self.span_hz, self.tag, self.speed) {
            self.available = false;
            self.restart = true;
            self.centre_hz = centre;
            self.span_hz = span;
            self.tag = tag;
            self.speed = speed;
        }
    }
    pub fn off(&mut self) {
        self.available = false;
    }
    pub fn spectrum(&mut self, start: i64, step: i64, levels: &[i16]) {
        if step <= 0 || levels.is_empty() {
            self.off();
            return;
        }
        self.pending.fill(0x8000_0000);
        let left = self.centre_hz * 1000 - self.span_hz as i64 * 500;
        let width = (self.span_hz as i64 * 1000 / POINTS as i64).max(1);
        for n in 0..POINTS {
            let lo = left + n as i64 * width;
            let hi = lo + width;
            let end = start.saturating_add(step.saturating_mul(levels.len() as i64));
            let raw = if hi <= start || lo >= end {
                0
            } else {
                let a = ((lo - start).max(0) / step) as usize;
                let b = (((hi - start).max(0) + step - 1) / step) as usize;
                let v = levels[a.min(levels.len() - 1)..b.max(a + 1).min(levels.len())]
                    .iter()
                    .max()
                    .copied()
                    .unwrap_or(-1400);
                // 2 raw points/dB; CPU applies its own REF and -40 default
                // offset. The source's R sets the relative zero-dB floor.
                (40 + (v as i64 - self.floor as i64) * 2 / 10).clamp(0, 511) as u32
            };
            self.pending[n / 2] |= raw << if n % 2 == 0 { 8 } else { 17 };
        }
        self.available = true;
    }
    pub fn word(&mut self) -> u32 {
        if self.restart && self.position.is_multiple_of(36) {
            self.position = 0;
            self.restart = false;
        }
        let p = self.position;
        self.position = (p + 1) % (1620 << self.speed); // ~30/15/7.5 rows/s, whole DMA blocks
        if p == 0 && self.available {
            self.active = self.pending;
            self.rows += 1;
            0x4000_0100 | (self.tag << 16) // first data at word 1 in this DMA block
        } else if (1..=PAIRS).contains(&p) && self.available {
            self.active[p - 1]
        } else {
            0
        }
    }
}

#[cfg(test)]
mod tests;
#[cfg(test)]
mod acceptance;
