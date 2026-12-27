//! Shared receive chain into the 7610's CS2 scope and modeled DSP peers.
//! All mailbox operations use GuestMem (no exclusive slice over memory that
//! SUB is concurrently accessing). Main's core is the sole host producer.
use crate::{audio::{Audio, Signal}, board::CS2_BASE, settings};
pub mod legacy;
use hv_core::mmio::GuestMem;
pub use legacy::{Metadata, Speaker};
use parts::{
    iq::{Adapter, Calibration, Chain, Mode, ScopeConfig, ScopeRow, Tuning},
    rflink::{RfLink, RfSink},
};
pub const CALIBRATION: Calibration = Calibration::RELATIVE;
pub const BINS: usize = 689;
pub const MAILBOX_BYTES: usize = 0x10000;

fn byte(mem: &mut dyn GuestMem, addr: u32) -> u8 {
    let mut b = [0];
    let _ = mem.read(addr, &mut b);
    b[0]
}
fn put(mem: &mut dyn GuestMem, off: u32, bytes: &[u8]) {
    let _ = mem.write(CS2_BASE + off, bytes);
}

/// Relative -140..-30 dBm model scale. This is not antenna calibration.
pub fn meter_raw(dbm10: i32) -> u16 {
    ((dbm10.clamp(-1400, -300) + 1400) as u32 * 1023 / 1100) as u16
}
// Board presents levels through RfVersion's class-1 SCIF replies. Main's
// IRQ159 parser owns record +6/+41 and completion +40; foreground clears
// +40 when queuing the next RF transaction. Never race those guest stores.

#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 2))]
pub struct Scope {
    rows: [[u8; BINS]; 2],
    pending: [bool; 2],
    in_range: [bool; 2],
    next: usize,
    pub published: u64,
    pub replaced: u64,
    pub enabled: bool,
    /// Executing Main alone exports CS2 rows and metadata.
    pub native: bool,
    /// Optional RF W usable passband, absolute mHz. RF I's rate remains the
    /// sampling rate, not a promise of flat response up to Nyquist.
    coverage: [Option<(i64, i64)>; 2],
}
impl Scope {
    pub const fn new() -> Self {
        Self {
            rows: [[0; BINS]; 2],
            pending: [false; 2],
            in_range: [false; 2],
            next: 0,
            published: 0,
            replaced: 0,
            enabled: true,
            native: false,
            coverage: [None; 2],
        }
    }
    fn row(&mut self, rx: usize, row: &ScopeRow<'_>) {
        if self.pending[rx] {
            self.replaced += 1;
        }
        // Main 1.45 normalizes RF magnitudes to 0..200 (0x200a9c6c).
        // D2 indexes TWO 201-entry tables directly: trace height at
        // 0x201148a4 and waterfall colour at 0x2011496d. A generic 0..255
        // row reads past both tables, folding strong signals into stairs.
        // 200 counts cover 100 dB: 20 counts per native 10 dB division.
        for (out, &v) in self.rows[rx].iter_mut().zip(row.magnitudes) {
            *out = (u16::from(v) * 200 / 255) as u8;
        }
        if let Some((lo, hi)) = self.coverage[rx] {
            for (k, out) in self.rows[rx].iter_mut().enumerate() {
                let f = row.start_mhz + k as i64 * row.bin_mhz;
                if f < lo || f >= hi { *out = 0; }
            }
        }
        self.in_range[rx] = row.in_range;
        self.pending[rx] = true;
    }
    pub fn publish(&mut self, mem: &mut dyn GuestMem) -> bool {
        if self.native { return self.acquire(mem); }
        if !self.enabled || byte(mem, CS2_BASE + 0xb8) != 0 {
            return false;
        }
        let rx = if self.pending[self.next] {
            self.next
        } else {
            1 - self.next
        };
        if !self.pending[rx] {
            return false;
        }
        // F.bit6 is HOLD, not geometry. Stable generation bytes avoid
        // resetting SUB history on every row. Main still owns UI packets.
        for r in 0..2 {
            let hold = (byte(mem, 0x2020_0476 + r) >> 6) & 1;
            let fixed = u8::from(
                byte(mem, 0x2086_86c4 + 0x2a + r) != 0 || byte(mem, 0x2086_86c4 + 0x2f8 + r) != 0,
            );
            let mut metadata = [1, fixed, hold, 0, 0, 0, 0, 0];
            let _ = mem.read(0x202c_84e8 + r * 0x40 + 0x39, &mut metadata[3..]);
            put(mem, 0x36b + r * 8, &metadata);
        }
        put(mem, 0xba, &self.rows[rx]);
        let g = 0x2086_8d1c;
        let mut global = [0u8; 8];
        global[0] = byte(mem, g + 0x17e);
        global[1] = byte(mem, g + 0x17f);
        for r in 0..2 {
            let speed = byte(mem, g + 0x183 + r).min(2);
            let setting = byte(mem, 0x2086_86c4 + 0x47 + r);
            let slow = (setting == 0 && speed >= 1) || (setting == 1 && speed == 2);
            global[2 + r as usize * 2] = speed;
            global[3 + r as usize * 2] = if slow {
                [0, 0, 1][speed as usize]
            } else {
                speed
            };
        }
        global[6] = byte(mem, g + 0x18f);
        global[7] = byte(mem, 0x2020_14b5) >> 7;
        put(mem, 0x37b, &global);
        // Documented display-enable/config fields; never touch history,
        // pixels, acknowledgments, or Main's paint/meter ready flags.
        // +a28 is Main's page-change field, not an RF enable. Preserve
        // it, and do not alter a config snapshot already pending in SUB.
        if byte(mem, CS2_BASE + 0xa20) == 0 {
            for off in [0x1868, 0x1869, 0x187d] {
                put(mem, off, &[1]);
            }
        }
        for r in 0..2 {
            // Native geometry is distinct from source coverage. FFT bins
            // outside the source already carry the floor, without HOLD.
            let range = byte(mem, 0x202c_84e8 + r * 0x40 + 5);
            put(mem, 0x1882 + r * 0x34, &[range]);
        }
        put(mem, 0xb9, &[1 << rx]);
        core::sync::atomic::fence(core::sync::atomic::Ordering::Release);
        put(mem, 0xb8, &[1]); // publication last; consumer clears it
        self.pending[rx] = false;
        self.next = 1 - rx;
        self.published += 1;
        true
    }
    fn acquire(&mut self, mem: &mut dyn GuestMem) -> bool {
        if !self.enabled { return false; }
        let mut acquired = false;
        for rx in 0..2 {
            let record = 0x2086_6d74 + rx as u32 * 0x2c8;
            if !self.pending[rx] || byte(mem, record + 0x38f) != 0 { continue; }
            // Completed, normalized RF input (native receiver 0x200a95c0).
            // Main 0x2007d560 imports it, builds its row banks and raises
            // the scope dirty flag. Feeding the later CS2 export bank skips
            // that notification: a steady meter can then freeze history.
            // Main alone owns enables, HOLD, generations and CS2 export.
            // We replace the completed RF acquisition, including its
            // normalization (Main 1.45 0x200a9c6c). The live reference at
            // +dc is 0..400; each five units add one half-dB count. Ignoring
            // it made REF changes ineffective in both trace and waterfall.
            let mut reference = [0; 2];
            if mem.read(record + 0xdc, &mut reference).is_err() { continue; }
            let gain = (u16::from_le_bytes(reference).min(400) / 5) as i16 - 80;
            let row = self.rows[rx].map(|v| (i16::from(v) + gain).clamp(0, 200) as u8);
            if mem.write(record + 0xde, &row).is_err() { continue; }
            core::sync::atomic::fence(core::sync::atomic::Ordering::Release);
            if mem.write(record + 0x38f, &[1]).is_err() { continue; }
            self.pending[rx] = false;
            self.published += 1;
            acquired = true;
        }
        acquired
    }
    fn off(&mut self) {
        self.pending = [false; 2];
        self.in_range = [false; 2];
    }
}
impl Default for Scope {
    fn default() -> Self {
        Self::new()
    }
}

pub struct Receive<'a> {
    pub scope: &'a mut Scope,
    pub levels: &'a mut [u16; 2],
    pub audio: &'a mut Audio,
    pub mem: &'a mut dyn GuestMem,
    pub rx: usize,
}
impl RfSink for Receive<'_> {
    fn audio(&mut self, rate: u32, pcm: &[i16]) {
        self.audio.feed_demod(self.rx, rate, pcm);
    }
    fn level(&mut self, dbm10: i32) {
        self.levels[self.rx] = meter_raw(dbm10);
    }
    fn off(&mut self) {
        self.audio.off();
        self.scope.off();
        *self.levels = [0; 2];
    }
    fn spectrum(&mut self, _: u64, start: i64, step: i64, levels: &[i16]) {
        // Compatibility with existing RF S frames (USB file playback).
        if levels.is_empty() || step <= 0 {
            return;
        }
        let span = step * levels.len() as i64 / 1000;
        let centre = (start + step * (levels.len() as i64 / 2)) / 1000;
        let view = settings::tuning(self.mem, self.rx, span.max(1) as u32)
            .map_or(ScopeConfig::new(centre, span.max(1) as u32), |t| t.scope);
        let left = view.centre_hz * 1000 - view.span_hz as i64 * 500;
        let width = (view.span_hz as i64 * 1000 / BINS as i64).max(1);
        let mut mags = [0; BINS];
        for (k, out) in mags.iter_mut().enumerate() {
            let f = left + k as i64 * width;
            let n = (f - start).div_euclid(step);
            if (0..levels.len() as i64).contains(&n) {
                let dbfs = levels[n as usize] as i32 - CALIBRATION.offset_db10;
                *out = ((dbfs + 1100).clamp(0, 1000) * 255 / 1000) as u8;
            }
        }
        let row = ScopeRow {
            start_mhz: left,
            bin_mhz: width,
            dbfs10: &[],
            magnitudes: &mags,
            floor_dbfs10: -1100,
            in_range: left >= start
                && left + BINS as i64 * width <= start + levels.len() as i64 * step,
        };
        self.scope.row(self.rx, &row);
    }
}
impl Adapter for Receive<'_> {
    fn calibration(&self) -> Calibration {
        CALIBRATION
    }
    fn scope_row(&mut self, _: u64, row: &ScopeRow<'_>) {
        self.scope.row(self.rx, row);
    }
}

/// RF A/L/V/S/R/O compatibility plus RF I: u32 rate, f64 centre Hz,
/// then interleaved signed little-endian Q15 I,Q. Header byte 3 selects
/// shared (0), MAIN (1), or SUB (2) for I and O; legacy frames retain zero.
/// Frames may be fragmented
/// at any byte. Bounded parser, no heap, unsupported rates rejected.
#[derive(Clone, Copy, Debug, Default)]
pub struct Diagnostic {
    pub sessions: u64,
    pub bytes: u64,
    pub iq_frames: u64,
    pub live: bool,
    pub bad: u64,
    pub source: [Option<(u32, i64)>; 2],
    pub levels: [u16; 2],
    pub rows: u64,
    pub input: Signal,
    pub tuning: [Option<Tuning>; 2],
}


#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 2))]
pub struct Link {
    sessions: u64,
    bytes: u64,
    iq_frames: u64,
    legacy: RfLink<1024>,
    chains: [Option<Chain<2048, BINS>>; 2],
    source: [Option<(u32, i64)>; 2],
    tuning: [Option<Tuning>; 2],
    header: [u8; 8],
    hlen: usize,
    len: usize,
    pos: usize,
    prefix: [u8; 16],
    sample: [u8; 4],
    pub scope: Scope,
    levels: [u16; 2],
    last_ns: [u64; 2],
    raw_live: [bool; 2],
    valid_iq: bool,
    report_ns: u64,
    report_published: u64,
    pub bad: u64,
    input: Signal,
}
impl Link {
    pub const fn new() -> Self {
        Self {
            sessions: 0, bytes: 0, iq_frames: 0,
            legacy: RfLink::new(),
            chains: [None, None],
            source: [None; 2],
            tuning: [None, None],
            header: [0; 8],
            hlen: 0,
            len: 0,
            pos: 0,
            prefix: [0; 16],
            sample: [0; 4],
            scope: Scope::new(),
            levels: [0; 2],
            last_ns: [0; 2],
            raw_live: [false; 2],
            valid_iq: false,
            report_ns: 0,
            report_published: 0,
            bad: 0,
            input: Signal::new(),
        }
    }
    pub fn connect(&mut self) {
        self.sessions += 1;
        self.legacy.connect();
        self.hlen = 0;
        self.pos = 0;
    }
    pub fn diagnostic(&self) -> Diagnostic {
        Diagnostic { sessions: self.sessions, bytes: self.bytes, iq_frames: self.iq_frames,
            live: self.raw_live.iter().any(|&live| live), bad: self.bad, source: self.source, levels: self.levels,
            rows: self.scope.published, input: self.input, tuning: self.tuning }
    }
    /// Source-owned measurements survive the firmware importing RF words.
    pub fn levels(&self) -> [u16; 2] { self.levels }
    pub fn disconnect(&mut self, mem: &mut dyn GuestMem, audio: &mut Audio) {
        self.legacy.disconnect(&mut Receive {
            scope: &mut self.scope,
            levels: &mut self.levels,
            audio,
            mem,
            rx: 0,
        });
        self.off(mem, audio);
        self.hlen = 0;
    }
    fn off(&mut self, mem: &mut dyn GuestMem, audio: &mut Audio) {
        self.raw_live = [false; 2];
        self.scope.coverage = [None; 2];
        self.source = [None; 2];
        self.chains = [None, None];
        Receive {
            scope: &mut self.scope,
            levels: &mut self.levels,
            audio,
            mem,
            rx: 0,
        }
        .off();
    }
    pub fn out_take(&mut self) -> Option<u8> {
        self.legacy.out_take()
    }
    pub fn refresh(&mut self, mem: &mut dyn GuestMem, audio: &mut Audio) {
        let (selected, dual, mut af) = settings::audio_controls(mem);
        for rx in 0..2 {
            let span = self.source[rx].map_or(5000, |(r, _)| r.min(50_000));
            self.tuning[rx] = settings::tuning(mem, rx, span);
            let supported = self.tuning[rx].is_some_and(|t| t.mode != Mode::Unsupported);
            if !supported { af[rx] = 0; }
            // A cleared/invalid VFO must not leave its previous demodulator
            // running. Keep RF scope acquisition alive while silencing AF
            // and flooring the measurement input until Main restores it.
            if let (Some(chain), Some((_, centre))) = (&mut self.chains[rx], self.source[rx]) {
                chain.configure(self.tuning[rx].unwrap_or(Tuning {
                    hz: centre,
                    mode: Mode::Unsupported,
                    scope: ScopeConfig::new(centre, span),
                }));
            }
        }
        audio.controls(selected, dual, af);
        audio.usb_controls(settings::usb_af(mem, dual));
    }
    fn source(&mut self, mem: &mut dyn GuestMem, audio: &mut Audio) -> bool {
        let rate = u32::from_le_bytes(self.prefix[..4].try_into().unwrap());
        let hz = f64::from_le_bytes(self.prefix[4..12].try_into().unwrap());
        let mut divisor = 1;
        while rate / divisor > 25_000 {
            divisor *= 2;
        }
        if !(8000..=200_000).contains(&rate)
            || rate % divisor != 0
            || !hz.is_finite()
            || !(1.0..=100_000_000_000.0).contains(&hz)
        {
            self.bad += 1;
            return false;
        }
        let centre = hz as i64;
        self.refresh(mem, audio);
        for rx in 0..2 {
            if !self.targets(rx) {
                continue;
            }
            if self.source[rx] != Some((rate, centre)) {
                self.source[rx] = Some((rate, centre));
                audio.off_rx(rx);
                self.scope.pending[rx] = false;
                self.chains[rx] = Some(Chain::new(rate, centre));
            }
            audio.start_rx(rx);
            self.tuning[rx] = settings::tuning(mem, rx, rate.min(50_000));
            if let (Some(chain), Some(tuning)) = (&mut self.chains[rx], self.tuning[rx]) {
                chain.configure(tuning);
            }
        }
        true
    }
    fn targets(&self, rx: usize) -> bool {
        self.header[3] == 0 || self.header[3] == rx as u8 + 1
    }
    fn off_rx(&mut self, rx: usize, _mem: &mut dyn GuestMem, audio: &mut Audio) {
        self.raw_live[rx] = false;
        self.scope.coverage[rx] = None;
        self.source[rx] = None;
        self.chains[rx] = None;
        self.scope.pending[rx] = false;
        audio.off_rx(rx);
        self.levels[rx] = 0;
    }
    pub fn feed(&mut self, now: u64, data: &[u8], mem: &mut dyn GuestMem, audio: &mut Audio) {
        self.bytes += data.len() as u64;
        self.refresh(mem, audio);
        for &b in data {
            if self.hlen < 8 {
                self.header[self.hlen] = b;
                self.hlen += 1;
                if self.hlen < 8 {
                    continue;
                }
                self.len = u32::from_le_bytes(self.header[4..].try_into().unwrap()) as usize;
                if &self.header[..2] != b"RF" || self.len > parts::rflink::MAX_PAYLOAD as usize {
                    self.header.copy_within(1.., 0);
                    self.hlen = 7;
                    self.bad += 1;
                    continue;
                }
                self.pos = 0;
                self.valid_iq = false;
                if !matches!(self.header[2], b'I' | b'W') && self.header[3] == 0 {
                    let rx = audio.selected;
                    self.legacy.feed(
                        now,
                        &self.header,
                        &mut Receive {
                            scope: &mut self.scope,
                            levels: &mut self.levels,
                            audio,
                            mem,
                            rx,
                        },
                    );
                }
                if self.len == 0 {
                    if self.header[2] == b'O' {
                        for rx in 0..2 {
                            if self.targets(rx) {
                                self.off_rx(rx, mem, audio);
                            }
                        }
                    }
                    self.hlen = 0;
                }
                continue;
            }
            if self.header[2] == b'W' {
                if self.pos < 16 { self.prefix[self.pos] = b; }
            } else if self.header[2] == b'I' {
                if self.header[3] <= 2 && self.len >= 16 && (self.len - 12).is_multiple_of(4) {
                    if self.pos < 12 {
                        self.prefix[self.pos] = b;
                        if self.pos == 11 {
                            self.valid_iq = self.source(mem, audio);
                            if !self.valid_iq {
                                for rx in 0..2 {
                                    if self.targets(rx) { self.off_rx(rx, mem, audio); }
                                }
                            }
                        }
                    } else if self.valid_iq {
                        let k = (self.pos - 12) % 4;
                        self.sample[k] = b;
                        if k == 3 {
                            let raw = [
                                i16::from_le_bytes([self.sample[0], self.sample[1]]) as i32,
                                i16::from_le_bytes([self.sample[2], self.sample[3]]) as i32,
                            ];
                            self.input.power((i64::from(raw[0]) * i64::from(raw[0])
                                + i64::from(raw[1]) * i64::from(raw[1])) as u64);
                            for rx in 0..2 {
                                if !self.targets(rx) {
                                    continue;
                                }
                                if let Some(chain) = &mut self.chains[rx] {
                                    chain.receive(
                                        raw,
                                        &mut Receive {
                                            scope: &mut self.scope,
                                            levels: &mut self.levels,
                                            audio,
                                            mem,
                                            rx,
                                        },
                                    );
                                }
                            }
                        }
                    }
                }
            } else if self.header[3] == 0 {
                let rx = audio.selected;
                if self.header[2] == b'A' && self.pos == 0 {
                    // Legacy mono producers supply the selected receiver only.
                    // A valid second VFO must not make the mixer wait forever.
                    audio.off_rx(1 - rx);
                    audio.start_rx(rx);
                }
                self.legacy.feed(
                    now,
                    &[b],
                    &mut Receive {
                        scope: &mut self.scope,
                        levels: &mut self.levels,
                        audio,
                        mem,
                        rx,
                    },
                );
            }
            self.pos += 1;
            if self.pos == self.len {
                if self.header[2] == b'W' {
                    let lo = f64::from_le_bytes(self.prefix[..8].try_into().unwrap());
                    let hi = f64::from_le_bytes(self.prefix[8..].try_into().unwrap());
                    if self.header[3] <= 2 && self.len == 16 && lo.is_finite() && hi.is_finite()
                        && lo >= 1.0 && hi <= 100_000_000_000.0 && lo < hi {
                        for rx in 0..2 {
                            if self.targets(rx) {
                                self.scope.coverage[rx] = Some(((lo * 1000.0) as i64, (hi * 1000.0) as i64));
                            }
                        }
                    } else {
                        self.bad += 1;
                    }
                } else if self.header[2] == b'I' {
                    if self.valid_iq {
                        for rx in 0..2 {
                            if !self.targets(rx) {
                                continue;
                            }
                            self.raw_live[rx] = true;
                            self.last_ns[rx] = now;
                            if let Some(chain) = &mut self.chains[rx] {
                                chain.finish(&mut Receive {
                                    scope: &mut self.scope,
                                    levels: &mut self.levels,
                                    audio,
                                    mem,
                                    rx,
                                });
                            }
                        }
                        self.iq_frames += 1;
                    } else {
                        self.bad += 1;
                    }
                }
                self.hlen = 0;
                self.scope.publish(mem);
            }
        }
    }
    fn report(&mut self, mem: &mut dyn GuestMem) {
        use core::fmt::Write;
        struct Line {
            bytes: [u8; 192],
            len: usize,
        }
        impl core::fmt::Write for Line {
            fn write_str(&mut self, s: &str) -> core::fmt::Result {
                let end = self.len + s.len();
                if end > self.bytes.len() {
                    return Err(core::fmt::Error);
                }
                self.bytes[self.len..end].copy_from_slice(s.as_bytes());
                self.len = end;
                Ok(())
            }
        }
        let (selected, dual, _) = settings::audio_controls(mem);
        for rx in 0..2 {
            let mut line = Line {
                bytes: [0; 192],
                len: 0,
            };
            let active = (dual || rx == selected) as u8;
            if let Some(t) = self.tuning[rx] {
                let mode = match t.mode {
                    parts::iq::Mode::Lsb => "LSB",
                    parts::iq::Mode::Usb => "USB",
                    parts::iq::Mode::Cw => "CW",
                    parts::iq::Mode::Cwr => "CW-R",
                    parts::iq::Mode::Rtty => "RTTY",
                    parts::iq::Mode::Rttyr => "RTTY-R",
                    parts::iq::Mode::Am => "AM",
                    parts::iq::Mode::Fm => "FM",
                    parts::iq::Mode::Dv => "DV",
                    parts::iq::Mode::Unsupported => "unsupported",
                };
                let _ = writeln!(
                    line,
                    "rx channel={} hz={} mode={} centre={} span={} dual={} active={}",
                    rx, t.hz, mode, t.scope.centre_hz, t.scope.span_hz, dual as u8, active
                );
            } else {
                let _ = writeln!(
                    line,
                    "rx channel={} hz=0 dual={} active={}",
                    rx, dual as u8, active
                );
            }
            self.legacy.send_line(&line.bytes[..line.len]);
        }
    }
    pub fn tick(&mut self, now: u64, mem: &mut dyn GuestMem, audio: &mut Audio, listening: bool) {
        self.refresh(mem, audio);
        for rx in 0..2 {
            if (self.raw_live[rx] || (!self.legacy.is_live() && self.source[rx].is_none()))
                && now.saturating_sub(self.last_ns[rx]) > parts::rflink::STALE_NS
            {
                self.off_rx(rx, mem, audio);
            }
        }
        let reporting = now.saturating_sub(self.report_ns) >= 1_000_000_000;
        if reporting {
            self.report_ns = now;
            self.report(mem);
        }
        self.scope.publish(mem);
        let rx = audio.selected;
        let sweeps = self.scope.published.saturating_sub(self.report_published);
        self.legacy.tick(
            now,
            &mut Receive {
                scope: &mut self.scope,
                levels: &mut self.levels,
                audio,
                mem,
                rx,
            },
            listening,
            sweeps,
        );
        if reporting {
            self.report_published = self.scope.published;
        }
    }
}
impl Default for Link {
    fn default() -> Self {
        Self::new()
    }
}
