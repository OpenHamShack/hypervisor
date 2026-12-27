//! Playback-only UAC1, from USB Audio 1.0 §§4.3, 4.5, 5.2 and
//! Audio Data Formats 1.0 §2.2.1. FreeBSD uaudio.c (BSD-2-Clause) was a
//! descriptor/clock reference; attribution is in LICENSES/USB-audio-BSD-2-Clause.txt.
//! No microphone alt setting or capture endpoint is ever selected.
use crate::{
    Bus, Clock,
    usb::{self, Setup, Speed},
    xhci::{self, Dma, EndpointSetup, Error, Xhci, isoch::Command},
};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Format {
    pub configuration: u8,
    pub control: u8,
    pub interface: u8,
    pub alternate: u8,
    pub terminal: u8,
    pub endpoint: u8,
    pub mps: u16,
    pub interval: u8,
    pub channels: u8,
    pub rate: u32,
    pub frequency_control: bool,
    pub synchronization: Synchronization,
    pub feedback: Option<Feedback>,
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Synchronization {
    Asynchronous = 1,
    Adaptive = 2,
    Synchronous = 3,
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Feedback {
    pub endpoint: u8,
    pub mps: u16,
    pub interval: u8,
}
impl Format {
    pub fn period_ms(self) -> u32 {
        1 << (self.interval - 3)
    }
    pub fn endpoint_setup(self) -> EndpointSetup {
        EndpointSetup {
            number: self.endpoint & 15,
            input: false,
            mps: self.mps,
            interval: self.interval,
        }
    }
}

/// Descriptor walking is bounded by wTotalLength, with no permissive
/// recovery after a truncated/zero-length descriptor.
fn descriptors(d: &[u8]) -> impl Iterator<Item = &[u8]> {
    let mut at = 0;
    core::iter::from_fn(move || {
        let n = *d.get(at)? as usize;
        if n < 2 {
            at = d.len();
            return None;
        }
        let x = d.get(at..at + n)?;
        at += n;
        Some(x)
    })
}
fn word(d: &[u8], i: usize) -> u16 {
    u16::from_le_bytes([d[i], d[i + 1]])
}
fn rate(d: &[u8]) -> u32 {
    d[0] as u32 | (d[1] as u32) << 8 | (d[2] as u32) << 16
}
fn preference(f: Format) -> (u32, u8) {
    (f.rate.abs_diff(48_000), 2 - f.channels)
}
fn interval(speed: Speed, b: u8) -> Option<u8> {
    // Single-transaction USB2 endpoints, 1..8 ms service intervals.
    // High-bandwidth and sub-ms UAC endpoints are outside this player.
    match speed {
        Speed::Full if (1..=4).contains(&b) => Some(b + 2),
        Speed::High if (4..=7).contains(&b) => Some(b - 1),
        _ => None,
    }
}
fn control_interface(d: &[u8], stream: u8) -> Option<u8> {
    let mut ac = None;
    for x in descriptors(d) {
        if x[1] == 4 && x.len() >= 9 {
            ac = (x[5..8] == [1, 1, 0] && x[3] == 0).then_some(x[2]);
        } else if let Some(ac) = ac {
            if x[1] == 0x24
                && x.len() >= 8
                && x[2] == 1
                && word(x, 3) == 0x0100
                && x.len() >= 8 + x[7] as usize
                && x[8..8 + x[7] as usize].contains(&stream)
            {
                return Some(ac);
            }
        }
    }
    None
}
fn entity(d: &[u8], ac: u8, id: u8) -> Option<&[u8]> {
    let mut inside = false;
    for x in descriptors(d) {
        if x[1] == 4 {
            inside = x.len() >= 9 && x[2] == ac && x[5..8] == [1, 1, 0];
        } else if inside && x[1] == 0x24 && x.len() >= 4 && x[2] != 1 && x[3] == id {
            return Some(x);
        }
    }
    None
}
fn source(x: &[u8]) -> Option<u8> {
    match x.get(2) {
        Some(3) if x.len() >= 9 => Some(x[7]),
        Some(6) if x.len() >= 8 => Some(x[4]),
        _ => None,
    }
}
fn path(d: &[u8], ac: u8, terminal: u8) -> Option<u8> {
    let input = entity(d, ac, terminal)?;
    if input.len() < 12 || input[2] != 2 || word(input, 4) != 0x0101 {
        return None;
    }
    for id in 1..=255 {
        let Some(x) = entity(d, ac, id) else {
            continue;
        };
        if x[2] != 3 || x.len() < 9 || word(x, 4) == 0x0101 {
            continue;
        }
        let mut at = id;
        for _ in 0..32 {
            if at == terminal {
                return Some(id);
            }
            let Some(next) = entity(d, ac, at).and_then(source) else {
                break;
            };
            at = next;
        }
    }
    None
}

/// Best complete playback alt setting: nearest rate to 48 kHz, then
/// stereo. Packed signed PCM16 only; capture, UAC2, encoded formats,
/// implicit feedback and unusable packet sizes are ignored.
pub fn parse(d: &[u8], speed: Speed) -> Option<Format> {
    if d.len() < 9 || d[0] != 9 || d[1] != 2 || d[5] == 0 {
        return None;
    }
    let total = word(d, 2) as usize;
    let d = d.get(..total)?;
    let mut end = 0;
    for x in descriptors(d) {
        if (x[1] == 4 && x.len() < 9) || (x[1] == 5 && x.len() < 7) {
            return None;
        }
        end += x.len();
    }
    if end != total {
        return None;
    }
    let mut best: Option<Format> = None;
    let mut at = 9;
    while at < total {
        let x = &d[at..at + d[at] as usize];
        at += x.len();
        if x[1] != 4 || x.len() < 9 || x[3] == 0 || x[5..8] != [1, 2, 0] {
            continue;
        }
        let Some(ac) = control_interface(d, x[2]) else {
            continue;
        };
        let start = at;
        while at < total && d[at + 1] != 4 {
            at += d[at] as usize;
        }
        let body = &d[start..at];
        let general = descriptors(body).find(|s| s[1] == 0x24 && s.len() >= 7 && s[2] == 1);
        let fmt = descriptors(body).find(|s| s[1] == 0x24 && s.len() >= 8 && s[2] == 2);
        let (Some(g), Some(f)) = (general, fmt) else {
            continue;
        };
        if word(g, 5) != 1
            || f[3] != 1
            || !(1..=2).contains(&f[4])
            || f[5..7] != [2, 16]
            || path(d, ac, g[3]).is_none()
        {
            continue;
        }
        let Some(ep) = descriptors(body).find(|s| {
            s[1] == 5 && s.len() >= 9 && s[2] & 0x8f != 0 && s[2] & 0x80 == 0 && s[3] & 0x33 == 1
        }) else {
            continue;
        };
        let Some(iv) = interval(speed, ep[6]) else {
            continue;
        };
        let mps = word(ep, 4);
        if mps == 0 || mps > if speed == Speed::Full { 1023 } else { 1024 } {
            continue;
        }
        // Playback is one PCM packet per millisecond at either USB2 speed.
        if iv != 3 {
            continue;
        }
        let period = 1u32 << (iv - 3);
        let ceiling = (mps as u32 / (f[4] as u32 * 2)) * 1000 / period;
        let valid = |r: u32| (8_000..=192_000).contains(&r) && r <= ceiling;
        let r = if f[7] == 0 {
            if f.len() < 14 {
                continue;
            }
            let (lo, hi) = (rate(&f[8..11]), rate(&f[11..14]));
            if lo == 0 || lo > hi || ceiling < lo {
                continue;
            }
            let r = 48_000u32.clamp(lo, hi.min(ceiling));
            if !valid(r) {
                continue;
            }
            r
        } else {
            if f.len() < 8 + 3 * f[7] as usize {
                continue;
            }
            let Some(r) = f[8..8 + 3 * f[7] as usize]
                .chunks_exact(3)
                .map(rate)
                .filter(|&r| valid(r))
                .min_by_key(|r| r.abs_diff(48_000))
            else {
                continue;
            };
            r
        };
        let mut feedback = None;
        if ep[8] != 0 {
            let Some(fe) = descriptors(body).find(|s| {
                s[1] == 5
                    && s.len() >= 9
                    && s[2] == ep[8]
                    && s[2] & 0x80 != 0
                    // UAC1 predates USB2's explicit feedback usage bits:
                    // its synch endpoint uses bmAttributes=0x01 (§4.6.2.1).
                    && matches!(s[3] & 0x3f, 0x01 | 0x11)
                    && s[8] == 0
            }) else {
                continue;
            };
            let Some(fi) = interval(speed, fe[6]) else {
                continue;
            };
            let fm = word(fe, 4);
            if fm != if speed == Speed::Full { 3 } else { 4 } {
                continue;
            }
            feedback = Some(Feedback {
                endpoint: fe[2],
                mps: fm,
                interval: fi,
            });
        }
        let synchronization = match (ep[3] >> 2) & 3 {
            1 if feedback.is_some() => Synchronization::Asynchronous,
            2 if feedback.is_none() => Synchronization::Adaptive,
            3 if feedback.is_none() => Synchronization::Synchronous,
            _ => continue,
        };
        let mut after_ep = false;
        let mut frequency_control = false;
        for s in descriptors(body) {
            if s[1] == 5 {
                after_ep = s.len() >= 9 && s[2] == ep[2];
            }
            if after_ep && s[1] == 0x25 && s.len() >= 7 && s[2] == 1 {
                frequency_control = s[3] & 1 != 0;
            }
        }
        // More than one discrete rate requires a way to select it.
        if !frequency_control && (f[7] != 1) {
            continue;
        }
        let candidate = Format {
            configuration: d[5],
            control: ac,
            interface: x[2],
            alternate: x[3],
            terminal: g[3],
            endpoint: ep[2],
            mps,
            interval: iv,
            channels: f[4],
            rate: r,
            frequency_control,
            synchronization,
            feedback,
        };
        if best.is_none_or(|b| preference(candidate) < preference(b)) {
            best = Some(candidate);
        }
    }
    best
}

/// Only Feature Units on the selected USB-input-to-speaker path. Each
/// advertised master/channel mute gets 0 and each volume gets 0 dB.
pub(crate) fn feature_request(d: &[u8], f: Format, mut ordinal: usize) -> Option<Setup> {
    let mut id = path(d, f.control, f.terminal)?;
    for _ in 0..32 {
        if id == f.terminal {
            break;
        }
        let x = entity(d, f.control, id)?;
        if x[2] == 6 && x.len() >= 8 {
            let size = x[5] as usize;
            if size == 0 || size > 4 || (x.len() - 7) % size != 0 {
                return None;
            }
            let channels = (x.len() - 7) / size;
            for ch in 0..channels.min(f.channels as usize + 1) {
                for (bit, selector, len) in [(1, 1, 1), (2, 2, 2)] {
                    if x[6 + ch * size] & bit != 0 {
                        if ordinal == 0 {
                            return Some(Setup::new(
                                0x21,
                                1,
                                selector << 8 | ch as u16,
                                (id as u16) << 8 | f.control as u16,
                                len,
                            ));
                        }
                        ordinal -= 1;
                    }
                }
            }
        }
        id = source(x)?;
    }
    None
}

/// Rational linear conversion of 48 kHz receive PCM. Mono callers duplicate
/// their samples; stereo callers retain L/R. Underflow inserts a silent frame.
pub struct Pcm {
    a: [i16; 2],
    b: [i16; 2],
    phase: u64,
    sample_rate_q16: u64,
    primed: bool,
    packet_phase: u64,
    pub missing: u64,
    /// Packets containing substituted silence, independent of missing samples.
    pub underruns: u64,
}
impl Default for Pcm {
    fn default() -> Self {
        Self::new()
    }
}
impl Pcm {
    pub const fn new() -> Self {
        Self {
            a: [0; 2],
            b: [0; 2],
            phase: 0,
            sample_rate_q16: 0,
            primed: false,
            packet_phase: 0,
            missing: 0,
            underruns: 0,
        }
    }
    fn next(&mut self, source: &mut impl FnMut() -> Option<[i16; 2]>) -> [i16; 2] {
        source().unwrap_or_else(|| {
            self.missing += 1;
            [0; 2]
        })
    }
    pub fn packet(
        &mut self,
        f: Format,
        clock_q16: u32,
        out: &mut [u8],
        source: &mut impl FnMut() -> Option<i16>,
    ) -> usize {
        self.packet_stereo(f, clock_q16, out, &mut || source().map(|v| [v; 2]))
    }
    /// One source call is one complete L/R frame, including during resampling.
    /// A mono endpoint uses MAIN (left), rather than mixing SUB into it.
    pub fn packet_stereo(
        &mut self, f: Format, clock_q16: u32, out: &mut [u8],
        source: &mut impl FnMut() -> Option<[i16; 2]>,
    ) -> usize {
        let missing = self.missing;
        let sample_rate_q16 = if clock_q16 == 0 {
            f.rate as u64 * 65536
        } else {
            clock_q16 as u64 * 1000
        };
        if self.sample_rate_q16 != 0 && self.sample_rate_q16 != sample_rate_q16 {
            self.phase = self.phase * sample_rate_q16 / self.sample_rate_q16;
        }
        self.sample_rate_q16 = sample_rate_q16;
        self.packet_phase += sample_rate_q16 * f.period_ms() as u64;
        let frames = (self.packet_phase / (65536 * 1000)) as usize;
        self.packet_phase %= 65536 * 1000;
        let n = frames.min(out.len() / (2 * f.channels as usize));
        if !self.primed {
            self.a = self.next(source);
            self.b = self.next(source);
            self.primed = true;
        }
        for frame in out[..n * 2 * f.channels as usize].chunks_exact_mut(2 * f.channels as usize) {
            for (channel, bytes) in frame.chunks_exact_mut(2).enumerate() {
                let a = i64::from(self.a[channel]);
                let b = i64::from(self.b[channel]);
                let y = a + (b - a) * self.phase as i64 / sample_rate_q16 as i64;
                bytes.copy_from_slice(&(y as i16).to_le_bytes());
            }
            // Feedback changes the output clock, not the source's 48 kHz
            // clock. Adjust interpolation as well as packet sizes so the
            // PCM ring cannot slowly drain/fill with oscillator drift.
            self.phase += 48_000 * 65536;
            while self.phase >= sample_rate_q16 {
                self.phase -= sample_rate_q16;
                self.a = self.b;
                self.b = self.next(source);
            }
        }
        if self.missing != missing {
            self.underruns += 1;
        }
        n * 2 * f.channels as usize
    }
}

/// All experiments default to the previous frame-ID, lazy-link behaviour.
/// Changing these requires Disable Slot and a fresh Player, never live ring edits.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Options {
    pub asap: bool,
    pub link_prewrite: bool,
    pub depth: u8,
    pub configure_first: bool,
    pub recover_port: bool,
    pub tt_guard: bool,
    pub cache_guard: bool,
}
impl Options {
    pub const DEFAULT: Self = Self {
        asap: false,
        link_prewrite: false,
        depth: 24,
        configure_first: false,
        recover_port: false,
        tt_guard: false,
        cache_guard: false,
    };
    pub const fn bits(self) -> u32 {
        (self.asap as u32)
            | (self.link_prewrite as u32) << 1
            | (self.configure_first as u32) << 2
            | (self.recover_port as u32) << 3
            | (self.tt_guard as u32) << 4
            | (self.cache_guard as u32) << 5
            | (self.depth as u32) << 8
    }
    pub const fn from_bits(b: u32) -> Self {
        Self {
            asap: b & 1 != 0,
            link_prewrite: b & 2 != 0,
            configure_first: b & 4 != 0,
            recover_port: b & 8 != 0,
            tt_guard: b & 16 != 0,
            cache_guard: b & 32 != 0,
            depth: ((b >> 8) & 255) as u8,
        }
    }
    pub fn valid(self) -> bool {
        // Keep seven unused slots ahead of the producer with a prewritten
        // link, including when the final four TRBs are a prefetch guard.
        !self.asap && (1..=if self.cache_guard { 20 } else { 24 }).contains(&self.depth)
    }
}

#[derive(Clone, Copy)]
enum Phase {
    Header,
    Body,
    Selected,
    Config,
    Alt,
    Rate,
    Features,
    Configure,
    Feedback,
    Playing,
    Done,
}
#[derive(Debug, PartialEq, Eq)]
pub enum Progress {
    Pending,
    Selected(Format),
    Ready(Format),
    Unsupported,
    Failed(Error),
}

#[cfg(feature = "usb-audio-diag")]
#[derive(Clone, Copy, Debug)]
pub struct Diagnostics {
    pub sequence: u32,
    pub ep_configured: u8,
    pub ep_state: u8,
    pub completions_per_second: u32,
    // 0..255: mute byte; 256: pending, 257: absent, 258: timeout, 259: error.
    pub mute: u16,
    pub mute_ok: u32,
    pub mute_timeout: u32,
    pub mute_error: u32,
}
#[cfg(feature = "usb-audio-diag")]
impl Diagnostics {
    const NEW: Self = Self {
        sequence: 0,
        ep_configured: 0,
        ep_state: 0,
        completions_per_second: 0,
        mute: 256,
        mute_ok: 0,
        mute_timeout: 0,
        mute_error: 0,
    };
}

/// No allocation, sleep, synchronous USB call or capture operation. One
/// control/command is in flight at a time; playback has up to 24 ms of
/// independent TDs, replenished on each bounded poll.
pub struct Player {
    slot: u8,
    pub options: Options,
    prepared: bool,
    endpoints_ready: bool,
    speed: Speed,
    configs: u8,
    index: u8,
    phase: Phase,
    busy: bool,
    command: Option<Command>,
    config: [u8; xhci::DATA_BYTES],
    len: usize,
    chosen: [u8; xhci::DATA_BYTES],
    chosen_len: usize,
    storage: bool,
    cdc_acm: bool,
    hid: bool,
    audio_function: bool,
    pub format: Option<Format>,
    pub controls: crate::audio_controls::FeatureControls,
    pub pcm: Pcm,
    tone: crate::audio_tone::Tone,
    pub packets: u64,
    pub underruns: u64,
    pub missed: u64,
    pub completions_per_second: u32,
    pub queued_frames: u16,
    rate_at: u64,
    rate_completions: u64,
    clock_q16: u32,
    feedback_at: u64,
    #[cfg(feature = "usb-audio-diag")]
    pub diagnostics: Diagnostics,
    #[cfg(feature = "usb-audio-diag")]
    diag_at: u64,
    #[cfg(feature = "usb-audio-diag")]
    mute_request: Option<Setup>,
    #[cfg(feature = "usb-audio-diag")]
    mute_pending: bool,
    #[cfg(feature = "usb-audio-diag")]
    mute_failed: bool,
    #[cfg(feature = "usb-audio-diag")]
    mute_recovery: Option<(Command, u8)>,
}
impl Player {
    pub const fn new(slot: u8, speed: Speed, configs: u8) -> Self {
        Self {
            slot,
            options: Options::DEFAULT,
            prepared: false,
            endpoints_ready: false,
            speed,
            configs,
            index: 0,
            phase: Phase::Header,
            busy: false,
            command: None,
            config: [0; xhci::DATA_BYTES],
            len: 0,
            chosen: [0; xhci::DATA_BYTES],
            chosen_len: 0,
            storage: false,
            cdc_acm: false,
            hid: false,
            audio_function: false,
            format: None,
            controls: crate::audio_controls::FeatureControls::new(),
            pcm: Pcm::new(),
            tone: crate::audio_tone::Tone::new(),
            packets: 0,
            underruns: 0,
            missed: 0,
            completions_per_second: 0,
            queued_frames: 0,
            rate_at: 0,
            rate_completions: 0,
            clock_q16: 0,
            feedback_at: 0,
            #[cfg(feature = "usb-audio-diag")]
            diagnostics: Diagnostics::NEW,
            #[cfg(feature = "usb-audio-diag")]
            diag_at: 0,
            #[cfg(feature = "usb-audio-diag")]
            mute_request: None,
            #[cfg(feature = "usb-audio-diag")]
            mute_pending: false,
            #[cfg(feature = "usb-audio-diag")]
            mute_failed: false,
            #[cfg(feature = "usb-audio-diag")]
            mute_recovery: None,
        }
    }
    pub fn set_tone(&mut self, hz: u32) -> Result<(), &'static str> {
        if self.tone.set(hz)? {
            // Drop interpolation history on a source change without resetting
            // pacing or cumulative underflow counters.
            self.pcm.primed = false;
            self.pcm.phase = 0;
        }
        Ok(())
    }
    pub fn has_storage(&self) -> bool {
        self.storage
    }
    pub fn radio_composite(&self) -> bool { self.cdc_acm && self.hid }
    pub fn has_audio(&self) -> bool { self.audio_function }
    /// Last accepted explicit feedback, Q16.16 samples per 1 ms frame.
    /// Zero means the adaptive/synchronous endpoint uses its nominal rate.
    pub fn feedback_q16(&self) -> u32 {
        self.clock_q16
    }
    pub fn start(&mut self) {
        if matches!(self.phase, Phase::Selected) {
            self.phase = Phase::Config;
        }
    }
    pub fn step<B: Bus, D: Dma, C: Clock>(
        &mut self,
        x: &mut Xhci<B, D, C>,
        source: &mut impl FnMut() -> Option<i16>,
    ) -> Progress {
        self.step_observed(x, source, None)
    }
    pub fn step_observed<B: Bus, D: Dma, C: Clock>(
        &mut self, x: &mut Xhci<B, D, C>,
        source: &mut impl FnMut() -> Option<i16>,
        tap: Option<&crate::audio_tap::PacketTap>,
    ) -> Progress {
        self.step_stereo_observed(x, &mut || source().map(|v| [v; 2]), tap)
    }
    pub fn step_stereo_observed<B: Bus, D: Dma, C: Clock>(
        &mut self, x: &mut Xhci<B, D, C>,
        source: &mut impl FnMut() -> Option<[i16; 2]>,
        tap: Option<&crate::audio_tap::PacketTap>,
    ) -> Progress {
        match self.advance(x, source, tap) {
            Ok(p) => p,
            Err(e) => {
                self.phase = Phase::Done;
                Progress::Failed(e)
            }
        }
    }
    fn configure<B: Bus, D: Dma, C: Clock>(&mut self, x: &mut Xhci<B, D, C>) -> Result<(), Error> {
        self.command =
            Some(x.isoch_configure_start(0, self.slot, self.format.unwrap().endpoint_setup())?);
        self.phase = Phase::Configure;
        Ok(())
    }
    fn play<B: Bus, D: Dma, C: Clock>(&mut self, x: &mut Xhci<B, D, C>) -> Progress {
        #[cfg(feature = "usb-audio-diag")]
        self.diagnostics_ready(x);
        self.phase = Phase::Playing;
        self.feedback_at = x.micros();
        self.rate_at = self.feedback_at;
        Progress::Ready(self.format.unwrap())
    }
    #[cfg(feature = "usb-audio-diag")]
    fn diagnostics_ready<B: Bus, D: Dma, C: Clock>(&mut self, x: &mut Xhci<B, D, C>) {
        self.diagnostics.ep_state = x.isoch_endpoint_state(0);
        self.diag_at = x.micros();
        // Use the first advertised mute on the selected playback path,
        // including channel-only controls. Never guess a Feature Unit ID.
        let f = self.format.unwrap();
        let mut ordinal = 0;
        while let Some(mut r) = feature_request(&self.chosen[..self.chosen_len], f, ordinal) {
            ordinal += 1;
            if r.value >> 8 == 1 {
                r.request_type = 0xa1;
                r.request = 0x81; // UAC1 GET_CUR
                self.mute_request = Some(r);
                break;
            }
        }
        if self.mute_request.is_none() {
            self.diagnostics.mute = 257;
        }
    }
    #[cfg(feature = "usb-audio-diag")]
    fn diagnostics_step<B: Bus, D: Dma, C: Clock>(&mut self, x: &mut Xhci<B, D, C>) {
        if let Some((command, stage)) = self.mute_recovery {
            if let Some(result) = x.command_poll(command) {
                self.mute_recovery = None;
                // Stop/Reset can report Context State when EP0 was
                // already Halted/Stopped. Set Dequeue must succeed.
                match result {
                    Ok(_) | Err(Error::Code(xhci::code::CONTEXT_STATE)) if stage < 2 => {
                        self.mute_recovery =
                            Some((x.audio_control_recovery(self.slot, stage + 1), stage + 1));
                    }
                    Ok(_) => {
                        x.audio_control_recovered(self.slot);
                        self.mute_failed = false;
                    }
                    Err(_) => {
                        self.diagnostics.mute_error += 1;
                        self.diagnostics.mute = 259;
                    }
                }
            }
        }
        if self.mute_pending {
            let mut byte = [0];
            if let Some(result) = x.control_poll(self.slot, &mut byte) {
                self.mute_pending = false;
                match result {
                    Ok(1) => {
                        self.diagnostics.mute_ok += 1;
                        self.diagnostics.mute = byte[0] as u16;
                    }
                    Err(Error::Timeout(_)) => {
                        self.diagnostics.mute_timeout += 1;
                        self.diagnostics.mute = 258;
                        self.mute_failed = true;
                    }
                    _ => {
                        self.diagnostics.mute_error += 1;
                        self.diagnostics.mute = 259;
                        self.mute_failed = true;
                    }
                }
                if self.mute_failed {
                    self.mute_recovery = Some((x.audio_control_recovery(self.slot, 0), 0));
                }
                // Stop, Reset and Set Dequeue fence a failed EP0 request
                // before another GET_CUR. Audio TDs keep progressing.
            }
        }
        let now = x.micros();
        let elapsed = now.wrapping_sub(self.diag_at);
        if elapsed < 1_000_000 {
            return;
        }
        self.diagnostics.completions_per_second = self.completions_per_second;
        self.diag_at = now;
        self.diagnostics.ep_state = x.isoch_endpoint_state(0);
        self.diagnostics.sequence = self.diagnostics.sequence.wrapping_add(1);
        if let Some(req) = self.mute_request {
            if !self.mute_pending && !self.mute_failed && !self.controls.busy() && !self.controls.failed {
                match x.control_start(self.slot, req, &[0]) {
                    Ok(()) => self.mute_pending = true,
                    Err(_) => {
                        self.diagnostics.mute_error += 1;
                        self.diagnostics.mute = 259;
                        self.mute_failed = true;
                    }
                }
            }
        }
    }
    fn advance<B: Bus, D: Dma, C: Clock>(
        &mut self,
        x: &mut Xhci<B, D, C>,
        source: &mut impl FnMut() -> Option<[i16; 2]>,
        tap: Option<&crate::audio_tap::PacketTap>,
    ) -> Result<Progress, Error> {
        if !self.prepared {
            if !self.options.valid() {
                return Err(Error::Unsupported("audio options"));
            }
            x.audio_prepare(self.slot, self.options)?;
            self.prepared = true;
        }
        if let Some(c) = self.command {
            let Some(e) = x.command_poll(c) else {
                return Ok(Progress::Pending);
            };
            e?;
            self.command = None;
            if matches!(self.phase, Phase::Configure) {
                if let Some(fe) = self.format.unwrap().feedback {
                    self.command = Some(x.isoch_configure_start(
                        1,
                        self.slot,
                        EndpointSetup {
                            number: fe.endpoint & 15,
                            input: true,
                            mps: fe.mps,
                            interval: fe.interval,
                        },
                    )?);
                    self.phase = Phase::Feedback;
                    return Ok(Progress::Pending);
                }
            }
            self.endpoints_ready = true;
            #[cfg(feature = "usb-audio-diag")]
            {
                self.diagnostics.ep_configured = x.isoch_endpoint_state(0);
            }
            if self.options.configure_first {
                self.phase = Phase::Alt;
            } else {
                return Ok(self.play(x));
            }
        }
        if self.busy {
            let Some(r) = x.control_poll(self.slot, &mut self.config) else {
                return Ok(Progress::Pending);
            };
            let n = r?;
            self.busy = false;
            match self.phase {
                Phase::Header => {
                    if n != 9 || self.config[1] != 2 {
                        return Err(Error::Unsupported("audio configuration header"));
                    }
                    self.len = word(&self.config, 2) as usize;
                    if self.len < 9 || self.len > xhci::DATA_BYTES {
                        return Err(Error::Unsupported("audio configuration size"));
                    }
                    self.phase = Phase::Body;
                }
                Phase::Body => {
                    if n != self.len {
                        return Err(Error::Unsupported("short audio configuration"));
                    }
                    self.storage |=
                        usb::Configuration::interfaces(&self.config[..n]).any(|i| i.class == 8);
                    // Inspect every interface/alternate in every configuration,
                    // including functions outside the chosen playback path.
                    let mut at = 0;
                    while at < n {
                        let len = self.config[at] as usize;
                        if len < 2 || at + len > n {
                            return Err(Error::Unsupported("audio descriptor boundary"));
                        }
                        if self.config[at + 1] == 4 {
                            if len < 9 { return Err(Error::Unsupported("short audio interface")); }
                            self.cdc_acm |= self.config[at+5..at+7] == [2, 2];
                            self.hid |= self.config[at+5] == 3;
                            self.audio_function |= self.config[at+5] == 1;
                        }
                        at += len;
                    }
                    if let Some(f) = parse(&self.config[..n], self.speed) {
                        if self
                            .format
                            .is_none_or(|best| preference(f) < preference(best))
                        {
                            self.format = Some(f);
                            self.chosen[..n].copy_from_slice(&self.config[..n]);
                            self.chosen_len = n;
                        }
                    }
                    self.index += 1;
                    self.phase = Phase::Header;
                }
                Phase::Config => {
                    if self.options.configure_first {
                        self.configure(x)?;
                        return Ok(Progress::Pending);
                    }
                    self.phase = Phase::Alt;
                }
                Phase::Alt => self.phase = Phase::Rate,
                Phase::Rate => self.phase = Phase::Features,
                _ => return Err(Error::Unsupported("audio control state")),
            }
        }
        if matches!(self.phase, Phase::Header) {
            if self.index >= self.configs {
                if let Some(f) = self.format {
                    self.len = self.chosen_len;
                    self.config[..self.len].copy_from_slice(&self.chosen[..self.len]);
                    self.controls.discover(&self.chosen[..self.chosen_len], f)?;
                    self.phase = Phase::Selected;
                    return Ok(Progress::Selected(f));
                }
                self.phase = Phase::Done;
                return Ok(Progress::Unsupported);
            }
            x.control_start(self.slot, usb::get_descriptor(2, self.index, 9), &[0; 9])?;
            self.busy = true;
        } else if matches!(self.phase, Phase::Body) {
            x.control_start(
                self.slot,
                usb::get_descriptor(2, self.index, self.len as u16),
                &self.config[..self.len],
            )?;
            self.busy = true;
        } else if let Some(f) = self.format {
            let request = match self.phase {
                Phase::Config => Some((usb::set_configuration(f.configuration), [0; 3])),
                Phase::Alt => Some((
                    Setup::new(1, 11, f.alternate as u16, f.interface as u16, 0),
                    [0; 3],
                )),
                Phase::Rate if f.frequency_control => Some((
                    Setup::new(0x22, 1, 0x100, f.endpoint as u16, 3),
                    [f.rate as u8, (f.rate >> 8) as u8, (f.rate >> 16) as u8],
                )),
                Phase::Rate => {
                    self.phase = Phase::Features;
                    return Ok(Progress::Pending);
                }
                _ => None,
            };
            if let Some((req, bytes)) = request {
                // Preserve the configuration for Feature Unit traversal:
                // OUT control completions do not write the destination.
                x.control_start(self.slot, req, &bytes[..req.length as usize])?;
                self.busy = true;
            } else if matches!(self.phase, Phase::Features) {
                self.controls.step(x, self.slot)?;
                if !self.controls.ready || self.controls.busy() { return Ok(Progress::Pending); }
                self.clock_q16 = if f.feedback.is_some() {
                    ((f.rate as u64 * 65536) / 1000) as u32
                } else {
                    0
                };
                if self.endpoints_ready {
                    return Ok(self.play(x));
                }
                self.configure(x)?;
            } else if matches!(self.phase, Phase::Playing) {
                let mut feedback = [0; 4];
                for _ in 0..xhci::isoch::ISO_DEPTH {
                    let Some(done) = x.isoch_poll(0, &mut []) else {
                        break;
                    };
                    match done {
                        Ok(_) => self.packets += 1,
                        Err(Error::Code(14 | 15)) => self.underruns += 1,
                        Err(Error::Code(23)) => self.missed += 1,
                        Err(e) => return Err(e),
                    }
                }
                if f.feedback.is_some() {
                    for _ in 0..xhci::isoch::ISO_DEPTH {
                        let Some(done) = x.isoch_poll(1, &mut feedback) else {
                            break;
                        };
                        match done {
                            Ok(n) if n == if self.speed == Speed::Full { 3 } else { 4 } => {
                                let q = if n == 3 {
                                    rate(&feedback[..3]) << 2
                                } else {
                                    u32::from_le_bytes(feedback).saturating_mul(8)
                                };
                                let nominal = (f.rate as u64 * 65536 / 1000) as u32;
                                // Reject corrupt feedback and packet lengths beyond wMaxPacketSize.
                                if q.abs_diff(nominal) < nominal / 20
                                    && (q as u64 * f.period_ms() as u64).div_ceil(65536)
                                        * f.channels as u64
                                        * 2
                                        <= f.mps as u64
                                {
                                    self.clock_q16 = q;
                                    self.feedback_at = x.micros();
                                }
                            }
                            Ok(_) | Err(Error::Code(14 | 15 | 23)) => {}
                            Err(e) => return Err(e),
                        }
                    }
                    if x.micros().wrapping_sub(self.feedback_at) > 1_000_000 {
                        return Err(Error::Timeout("audio clock feedback"));
                    }
                    while x.isoch_queue_ready(1, 8) {
                        x.isoch_start(1, &[], f.feedback.unwrap().mps as usize)?;
                    }
                }
                let target = self.options.depth as usize;
                let mut packet = [0; xhci::isoch::ISO_BYTES];
                while x.isoch_queue_ready(0, target) {
                    let n = if self.tone.hz() == 0 {
                        self.pcm.packet_stereo(f, self.clock_q16, &mut packet[..f.mps as usize], source)
                    } else {
                        let tone = &mut self.tone;
                        self.pcm.packet(f, self.clock_q16, &mut packet[..f.mps as usize],
                            &mut || Some(tone.sample()))
                    };
                    x.isoch_start_observed(0, &packet[..n], 0, tap)?;
                }
                self.queued_frames = x.isoch_queued_frames(0) as u16;
                let now = x.micros();
                let elapsed = now.wrapping_sub(self.rate_at);
                if elapsed >= 1_000_000 {
                    let total = self.packets + self.missed;
                    self.completions_per_second =
                        ((total - self.rate_completions) * 1_000_000 / elapsed) as u32;
                    self.rate_completions = total;
                    self.rate_at = now;
                }
                let ep0_available = {
                    #[cfg(feature = "usb-audio-diag")]
                    { !self.mute_pending && !self.mute_failed && self.mute_recovery.is_none() }
                    #[cfg(not(feature = "usb-audio-diag"))]
                    { true }
                };
                if ep0_available && !self.controls.failed {
                    // Playback keeps running if a runtime control recovery
                    // fails. EP0 remains fenced/latched until restart.
                    let _ = self.controls.step(x, self.slot);
                }
                #[cfg(feature = "usb-audio-diag")]
                self.diagnostics_step(x);
            }
        }
        Ok(Progress::Pending)
    }
}
