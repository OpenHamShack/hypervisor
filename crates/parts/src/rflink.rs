//! The live receiver's stream: icom-emu's rf.c framing, between
//! rf_bridge.py (a real receiver that follows the radio's tuning over
//! CI-V) and a radio model, without the radio.
//!
//! The IC-7300 has its own copy inside radios/ic7300/src/rf.rs, where the
//! parser is woven into its FPGA's band scope and its DSP's S-meter. This
//! one is the same protocol with the radio behind a trait (`RfSink`), so a
//! radio with other parts behind it (the IC-9700's FPGA, which does
//! everything from the ADC to audio) takes the stream without a third
//! copy. Moving the IC-7300 onto it is left for a change that can be
//! checked against that radio on the board.
//!
//! **Source to radio:** frames of an 8-byte header, "RF", a type byte, a
//! receiver byte (0 MAIN, 1 SUB), a u32 payload length, then the payload, all little-endian.
//! - `A`: u32 rate, then s16 samples: demodulated audio, mono;
//! - `D`: the same layout, un-deemphasized DV discriminator (receive only);
//! - `F`: u32 version (=1), u32 rate (=48000), then real IF s16le samples;
//!   centred at +12 kHz, receiver-addressed. Distinct from wideband `I`.
//!   Unknown types/versions are consumed without dispatch; older peers skip F.
//! - `L`: i32 signal level in the passband, dBm x 10;
//! - `V`: f64 the radio's VFO in Hz;
//! - `S`: f64 start Hz, f64 bin Hz, u32 n, then n x i16 dBm x 10;
//! - `R`: f64 the dBm drawn at the scope's bottom at ref 0 dB;
//! - `I`: u32 rate, i64 source centre Hz, i64 CI-V dial Hz, then complex
//!   s16le I,Q pairs. Wideband receive input (e.g. 9700 DD), no RF output.
//! - `O`: the source has stopped.
//!
//! A header that is not "RF" or claims more than `MAX_PAYLOAD` is out of
//! step (a source bug): the parser slides on a byte until it finds one.
//! Audio is passed on as it arrives, in chunks of `AUDIO_CHUNK`, rather
//! than buffered per frame.
//!
//! **Radio to source**, text lines: `status listening=0|1 scope=N` once a
//! second (`tick`), which the bridge's idle rule reads, plus whatever lines
//! the radio adds with `send_line` (the IC-7300's `scope` and `dsp`).
//! The 9700 can also return `ethernet HEX\n`: complete MAC egress frames
//! without preamble/FCS. This is a one-way virtual cable; received Ethernet
//! text is never injected into a radio or its RF transmitter.
//! When the source goes quiet for `STALE_NS`, or says `O`, or the
//! connection drops, the sink is told `off` and goes back to its own
//! signals.
//!
//! Time is guest time throughout.

/// The sink's side: what each frame becomes in the radio.
pub trait RfSink {
    /// `pcm` samples at `rate` Hz, mono.
    fn audio(&mut self, rate: u32, pcm: &[i16]);
    /// Un-deemphasized DV discriminator, never speaker audio. D frames
    /// use A's u32 rate + little-endian i16 layout.
    fn discriminator(&mut self, _rate: u32, _pcm: &[i16]) {}
    /// Fixed-gain real IF at 48 kHz, centred at +12 kHz.
    fn if_audio(&mut self, _pcm: &[i16]) {}
    fn if_audio_for(&mut self, rx: u8, pcm: &[i16]) {
        if rx == 0 { self.if_audio(pcm); }
    }
    /// Wideband I/Q, with source metadata and the dial read through CI-V.
    fn iq(&mut self, _rate: u32, _centre: i64, _dial: i64, _iq: &[[i16; 2]]) {}
    /// The signal level in the passband, dBm x 10.
    fn level(&mut self, _dbm10: i32) {}
    /// The radio's VFO as the source tuned it, Hz.
    fn vfo(&mut self, _hz: i64) {}
    /// A sweep: the first bin's centre and the bin width in mHz, and the
    /// bins in dBm x 10.
    fn spectrum(&mut self, _now_ns: u64, _start_mhz: i64, _bin_mhz: i64, _dbm10: &[i16]) {}
    /// The scope's bottom at ref 0 dB, dBm x 10.
    fn reference(&mut self, _dbm10: i32) {}
    /// Receiver-addressed extensions. Single-receiver sinks ignore SUB.
    /// The receiver byte belongs to the host wire protocol, not CI-V/MMIO.
    fn audio_for(&mut self, rx: u8, rate: u32, pcm: &[i16]) {
        if rx == 0 { self.audio(rate, pcm); }
    }
    fn discriminator_for(&mut self, rx: u8, rate: u32, pcm: &[i16]) {
        if rx == 0 { self.discriminator(rate, pcm); }
    }
    fn level_for(&mut self, rx: u8, dbm10: i32) {
        if rx == 0 { self.level(dbm10); }
    }
    fn spectrum_for(&mut self, rx: u8, now: u64, start: i64, step: i64, bins: &[i16]) {
        if rx == 0 { self.spectrum(now, start, step, bins); }
    }
    fn off_for(&mut self, rx: u8) {
        if rx == 0 { self.off(); }
    }
    /// Back to the radio's own signals.
    fn off(&mut self);
}

pub const IF_VERSION: u32 = 1;
/// Version-1 host IF contract, not a measurement of the radio's unique-sample
/// rate. SSIF3 framing is nominally 96 kHz; frame repetition is unresolved.
/// See notes/ic9700-dx-if.md (NG-H7 / G-H8).
pub const IF_RATE: u32 = 48_000;
/// Provisional positive real-IF centre used by the host generator. The
/// silicon's coarse ~5 kHz peak does not establish a replacement centre.
pub const IF_CENTRE_HZ: u32 = 12_000;

/// Encode the versioned real IF payload (without the RF frame header).
pub fn if_payload(pcm: &[i16], out: &mut [u8]) -> Option<usize> {
    let n = 8usize.checked_add(pcm.len().checked_mul(2)?)?;
    if pcm.is_empty() || n > out.len() || n > MAX_PAYLOAD as usize { return None; }
    out[..4].copy_from_slice(&IF_VERSION.to_le_bytes());
    out[4..8].copy_from_slice(&IF_RATE.to_le_bytes());
    for (b, v) in out[8..n].chunks_exact_mut(2).zip(pcm) { b.copy_from_slice(&v.to_le_bytes()); }
    Some(n)
}

pub const STALE_NS: u64 = 1_500_000_000;
pub const MAX_PAYLOAD: u32 = 64 * 1024 - 8;
const STATUS_NS: u64 = 1_000_000_000;
const AUDIO_CHUNK: usize = 64;
const OUT_BYTES: usize = 1024;

// Same frequency envelope as RF I. Bound before float-to-integer casts:
// NaN/infinity otherwise saturate into coordinates that overflow scope math.
// At most MAX_PAYLOAD/2 bins, so these milliHz values leave i64 headroom
// for the scopes' endpoint, interpolation and peak-detector arithmetic.
const MAX_HZ: f64 = 100_000_000_000.0;
pub fn frequency_hz(hz: f64) -> Option<i64> {
    (hz.is_finite() && (0.0..=MAX_HZ).contains(&hz)).then_some(hz as i64)
}
pub fn spectrum_coordinates(start: f64, bin: f64) -> Option<(i64, i64)> {
    if !start.is_finite() || !bin.is_finite()
        || !(-MAX_HZ..=MAX_HZ).contains(&start) || !(0.001..=MAX_HZ).contains(&bin)
    {
        return None;
    }
    Some(((start * 1000.0) as i64, (bin * 1000.0) as i64))
}

/// `BINS`: the most spectrum bins kept from a sweep (0 for a radio that
/// does not draw them).
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 2))]
pub struct RfLink<const BINS: usize> {
    connected: bool,
    live: [bool; 2],
    last_ns: [u64; 2],
    status_ns: u64,

    hdr: [u8; 8],
    hlen: usize,
    typ: u8,
    len: u32,
    pos: u32,
    small: [u8; 20],
    lo: Option<u8>,
    rate: u32,
    audio: [i16; AUDIO_CHUNK],
    alen: usize,
    iq: [[i16; 2]; AUDIO_CHUNK],
    iq_n: usize,
    iq_word: [u8; 4],
    bins: [i16; BINS],
    nbins: usize,
    want_bins: usize,

    out: [u8; OUT_BYTES],
    out_head: usize,
    out_len: usize,

    pub frames: u64,
    pub bad: u64,
    pub vfo_hz: i64,
    pub level_dbm10: i32,
    /// Audio samples passed on (the rate is `rate()`).
    pub samples: u64,
}

fn f64_le(b: &[u8]) -> f64 {
    let mut a = [0; 8];
    a.copy_from_slice(&b[..8]);
    f64::from_le_bytes(a)
}

fn u32_le(b: &[u8]) -> u32 {
    u32::from_le_bytes([b[0], b[1], b[2], b[3]])
}

impl<const BINS: usize> Default for RfLink<BINS> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const BINS: usize> RfLink<BINS> {
    pub const fn new() -> Self {
        RfLink {
            connected: false,
            live: [false; 2],
            last_ns: [0; 2],
            status_ns: 0,
            hdr: [0; 8],
            hlen: 0,
            typ: 0,
            len: 0,
            pos: 0,
            small: [0; 20],
            lo: None,
            rate: 0,
            audio: [0; AUDIO_CHUNK],
            alen: 0,
            iq: [[0; 2]; AUDIO_CHUNK],
            iq_n: 0,
            iq_word: [0; 4],
            bins: [0; BINS],
            nbins: 0,
            want_bins: 0,
            out: [0; OUT_BYTES],
            out_head: 0,
            out_len: 0,
            frames: 0,
            bad: 0,
            vfo_hz: 0,
            level_dbm10: 0,
            samples: 0,
        }
    }

    pub fn is_live(&self) -> bool {
        self.live.iter().any(|&live| live)
    }

    pub fn rate(&self) -> u32 {
        self.rate
    }

    /// The next byte for the source. A line that does not fit is dropped
    /// whole, as icom-emu drops it.
    pub fn out_take(&mut self) -> Option<u8> {
        if self.out_len == 0 {
            return None;
        }
        let b = self.out[self.out_head];
        self.out_head = (self.out_head + 1) % OUT_BYTES;
        self.out_len -= 1;
        Some(b)
    }

    /// A line for the source (ending in '\n'), while one is connected.
    pub fn send_line(&mut self, line: &[u8]) {
        if !self.connected || OUT_BYTES - self.out_len < line.len() {
            return;
        }
        for &b in line {
            self.out[(self.out_head + self.out_len) % OUT_BYTES] = b;
            self.out_len += 1;
        }
    }

    pub fn connect(&mut self) {
        self.connected = true;
        self.hlen = 0;
        self.pos = 0;
        self.len = 0;
        self.out_len = 0;
    }

    pub fn disconnect(&mut self, sink: &mut dyn RfSink) {
        self.connected = false;
        self.off(sink);
    }

    fn off(&mut self, sink: &mut dyn RfSink) {
        for rx in 0..2 {
            self.off_receiver(rx, sink);
        }
    }

    fn off_receiver(&mut self, rx: usize, sink: &mut dyn RfSink) {
        if self.live[rx] {
            self.live[rx] = false;
            sink.off_for(rx as u8);
        }
    }

    /// Bytes from the source, at guest time `now_ns`.
    pub fn feed(&mut self, now_ns: u64, data: &[u8], sink: &mut dyn RfSink) {
        for &b in data {
            if self.hlen < 8 {
                self.hdr[self.hlen] = b;
                self.hlen += 1;
                if self.hlen == 8 {
                    self.start_frame();
                    if self.hlen == 8 && self.len == 0 {
                        self.end_frame(now_ns, sink);
                    }
                }
                continue;
            }
            self.payload_byte(b, sink);
            self.pos += 1;
            if self.pos == self.len {
                self.end_frame(now_ns, sink);
            }
        }
    }

    fn start_frame(&mut self) {
        let n = u32_le(&self.hdr[4..]);
        if &self.hdr[..2] != b"RF" || n > MAX_PAYLOAD {
            self.bad += 1;
            self.hdr.copy_within(1.., 0);
            self.hlen = 7;
            return;
        }
        // Consume unsupported receivers as one bad frame; never alias MAIN.
        self.typ = if self.hdr[3] < 2 { self.hdr[2] } else { self.bad += 1; 0 };
        self.len = n;
        self.pos = 0;
        self.lo = None;
        self.alen = 0;
        self.iq_n = 0;
        if self.typ == b'I' && (n < 24 || !(n - 20).is_multiple_of(4)) {
            self.typ = 0; // counted once, at end_frame; emit no partial I/Q
        }
        if self.typ == b'F' && (n < 10 || !(n - 8).is_multiple_of(2)) {
            self.typ = 0; // reject before emitting any partial samples
        }
        self.nbins = 0;
        self.want_bins = 0;
    }

    fn payload_byte(&mut self, b: u8, sink: &mut dyn RfSink) {
        let p = self.pos as usize;
        match self.typ {
            b'I' if p >= 20 => {
                let k = (p - 20) % 4;
                self.iq_word[k] = b;
                if k == 3 {
                    self.iq[self.iq_n] = [
                        i16::from_le_bytes([self.iq_word[0], self.iq_word[1]]),
                        i16::from_le_bytes([self.iq_word[2], self.iq_word[3]]),
                    ];
                    self.iq_n += 1;
                    if self.iq_n == AUDIO_CHUNK { self.flush_iq(sink); }
                }
            }
            b'F' if p >= 8 => {
                if u32_le(&self.small) != IF_VERSION || u32_le(&self.small[4..]) != IF_RATE {
                    return; // future version/unsupported rate: skip the whole payload
                }
                if let Some(lo) = self.lo.take() {
                    self.audio[self.alen] = i16::from_le_bytes([lo, b]);
                    self.alen += 1;
                    if self.alen == AUDIO_CHUNK {
                        sink.if_audio_for(self.hdr[3], &self.audio);
                        self.alen = 0;
                    }
                } else { self.lo = Some(b); }
            }
            b'A' | b'D' if p >= 4 => {
                if p == 4 {
                    self.rate = u32_le(&self.small);
                }
                if let Some(lo) = self.lo.take() {
                    self.audio[self.alen] = i16::from_le_bytes([lo, b]);
                    self.alen += 1;
                    if self.alen == AUDIO_CHUNK {
                        if self.typ == b'D' {
                            sink.discriminator_for(self.hdr[3], self.rate, &self.audio);
                        } else {
                            sink.audio_for(self.hdr[3], self.rate, &self.audio);
                        }
                        self.samples += AUDIO_CHUNK as u64;
                        self.alen = 0;
                    }
                } else {
                    self.lo = Some(b);
                }
            }
            b'S' if p >= 20 => {
                if p == 20 {
                    let n = u32_le(&self.small[16..]) as usize;
                    self.want_bins = n.min((self.len as usize - 20) / 2).min(BINS);
                }
                if let Some(lo) = self.lo.take() {
                    if self.nbins < self.want_bins {
                        self.bins[self.nbins] = i16::from_le_bytes([lo, b]);
                        self.nbins += 1;
                    }
                } else {
                    self.lo = Some(b);
                }
            }
            _ if p < self.small.len() => self.small[p] = b,
            _ => {}
        }
    }

    fn flush_iq(&mut self, sink: &mut dyn RfSink) {
        let centre = i64::from_le_bytes(self.small[4..12].try_into().unwrap());
        let dial = i64::from_le_bytes(self.small[12..20].try_into().unwrap());
        sink.iq(u32_le(&self.small), centre, dial, &self.iq[..self.iq_n]);
        self.iq_n = 0;
    }

    fn go_live(&mut self, now: u64) {
        let rx = self.hdr[3] as usize;
        self.last_ns[rx] = now;
        self.live[rx] = true;
    }

    fn end_frame(&mut self, now: u64, sink: &mut dyn RfSink) {
        let n = self.len;
        self.frames += 1;
        self.hlen = 0;
        match self.typ {
            b'F' => {
                if u32_le(&self.small) == IF_VERSION && u32_le(&self.small[4..]) == IF_RATE {
                    if self.alen > 0 { sink.if_audio_for(self.hdr[3], &self.audio[..self.alen]); }
                    self.go_live(now);
                }
            }
            b'I' => {
                if self.iq_n > 0 { self.flush_iq(sink); }
                self.go_live(now);
            }
            b'A' | b'D' if n >= 4 => {
                if n == 4 {
                    self.rate = u32_le(&self.small);
                }
                if self.alen > 0 {
                    if self.typ == b'D' {
                        sink.discriminator_for(self.hdr[3], self.rate, &self.audio[..self.alen]);
                    } else {
                        sink.audio_for(self.hdr[3], self.rate, &self.audio[..self.alen]);
                    }
                    self.samples += self.alen as u64;
                    self.alen = 0;
                }
                self.go_live(now);
            }
            b'L' if n >= 4 => {
                let level = u32_le(&self.small) as i32;
                if self.hdr[3] == 0 { self.level_dbm10 = level; }
                sink.level_for(self.hdr[3], level);
                self.go_live(now);
            }
            b'V' if n >= 8 && self.hdr[3] == 0 => {
                let Some(hz) = frequency_hz(f64_le(&self.small)) else { self.bad += 1; return; };
                self.vfo_hz = hz;
                sink.vfo(self.vfo_hz);
            }
            b'S' if n >= 20 => {
                let Some((start, bin)) = spectrum_coordinates(f64_le(&self.small), f64_le(&self.small[8..]))
                    else { self.bad += 1; return; };
                sink.spectrum_for(self.hdr[3], now, start, bin, &self.bins[..self.nbins]);
                self.go_live(now);
            }
            b'R' if n >= 8 && self.hdr[3] == 0 => sink.reference((f64_le(&self.small) * 10.0) as i32),
            b'O' => self.off_receiver(self.hdr[3] as usize, sink),
            // A short frame of a known type is ignored, as in icom-emu.
            b'A' | b'D' | b'L' | b'V' | b'S' | b'R' => {}
            0 if self.hdr[3] >= 2 => {},
            _ => self.bad += 1,
        }
    }

    /// Housekeeping, every 100 ms or so: staleness, and the status line
    /// once a second. `listening`: does anything hear the speaker;
    /// `sweeps`: scope sweeps the CPU took in the last second.
    pub fn tick(&mut self, now_ns: u64, sink: &mut dyn RfSink, listening: bool, sweeps: u64) {
        for rx in 0..2 {
            if self.live[rx] && now_ns.saturating_sub(self.last_ns[rx]) > STALE_NS {
                self.off_receiver(rx, sink);
            }
        }
        if now_ns.saturating_sub(self.status_ns) >= STATUS_NS {
            self.status_ns = now_ns;
            let mut l = [0u8; 48];
            let n = status_line(&mut l, listening, sweeps);
            self.send_line(&l[..n]);
        }
    }
}

/// MAC egress on the RF transport's existing text-return channel.
pub fn ethernet_line(frame: &[u8], out: &mut [u8]) -> Option<usize> {
    if frame.is_empty() || frame.len() > 1536 { return None; }
    let n = 9 + frame.len() * 2 + 1;
    if out.len() < n { return None; }
    out[..9].copy_from_slice(b"ethernet ");
    for (pair, &byte) in out[9..n - 1].chunks_exact_mut(2).zip(frame) {
        pair[0] = b"0123456789abcdef"[(byte >> 4) as usize];
        pair[1] = b"0123456789abcdef"[(byte & 15) as usize];
    }
    out[n - 1] = b'\n';
    Some(n)
}

/// `status listening=L scope=N\n` into `buf`, without core::fmt (whose
/// formatting machinery is a lot of code for one number).
fn status_line(buf: &mut [u8; 48], listening: bool, sweeps: u64) -> usize {
    let head = b"status listening=0 scope=";
    buf[..head.len()].copy_from_slice(head);
    buf[17] = b'0' + listening as u8;
    let mut n = head.len();
    let mut digits = [0u8; 20];
    let mut k = 0;
    let mut v = sweeps;
    loop {
        digits[k] = b'0' + (v % 10) as u8;
        k += 1;
        v /= 10;
        if v == 0 {
            break;
        }
    }
    while k > 0 {
        k -= 1;
        buf[n] = digits[k];
        n += 1;
    }
    buf[n] = b'\n';
    n + 1
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;
    use std::string::String;
    use std::vec;
    use std::vec::Vec;

    #[derive(Default)]
    struct Sink {
        audio: Vec<i16>,
        digital: Vec<i16>,
        rate: u32,
        level: Option<i32>,
        vfo: Option<i64>,
        bins: Vec<i16>,
        offs: u32,
    }
    impl RfSink for Sink {
        fn discriminator(&mut self, rate: u32, pcm: &[i16]) {
            self.rate = rate;
            self.digital.extend_from_slice(pcm);
        }
        fn audio(&mut self, rate: u32, pcm: &[i16]) {
            self.rate = rate;
            self.audio.extend_from_slice(pcm);
        }
        fn level(&mut self, dbm10: i32) {
            self.level = Some(dbm10);
        }
        fn vfo(&mut self, hz: i64) {
            self.vfo = Some(hz);
        }
        fn spectrum(&mut self, _: u64, _: i64, _: i64, dbm10: &[i16]) {
            self.bins = dbm10.to_vec();
        }
        fn off(&mut self) {
            self.offs += 1;
        }
    }

    #[test]
    fn versioned_if_is_receiver_addressed_fragmented_and_never_audio() {
        #[derive(Default)]
        struct IfSink { pcm: [Vec<i16>; 2], offs: [u32; 2] }
        impl RfSink for IfSink {
            fn audio(&mut self, _: u32, _: &[i16]) { panic!("IF became AF"); }
            fn off(&mut self) { panic!("unaddressed off"); }
            fn if_audio_for(&mut self, rx: u8, pcm: &[i16]) { self.pcm[rx as usize].extend(pcm); }
            fn off_for(&mut self, rx: u8) { self.offs[rx as usize] += 1; }
        }
        let pcm: Vec<_> = (0..137i16).map(|n| n * 9 - 200).collect();
        let mut payload = vec![0; 8 + 2 * pcm.len()];
        assert_eq!(if_payload(&pcm, &mut payload), Some(payload.len()));
        let mut link = RfLink::<0>::new();
        let mut sink = IfSink::default();
        link.connect();
        for rx in 0..2 {
            let mut wire = frame(b'F', &payload);
            wire[3] = rx;
            for chunk in wire.chunks(3) { link.feed(100, chunk, &mut sink); }
        }
        assert_eq!(sink.pcm, [pcm.clone(), pcm.clone()]);
        for (at, value) in [(0, 2u32), (4, 44_100)] {
            let mut future = payload.clone();
            future[at..at+4].copy_from_slice(&value.to_le_bytes());
            link.feed(100, &frame(b'F', &future), &mut sink);
        }
        let mut odd = payload.clone(); odd.push(0);
        link.feed(100, &frame(b'F', &odd), &mut sink);
        let mut invalid = frame(b'F', &payload); invalid[3] = 2;
        link.feed(100, &invalid, &mut sink);
        assert_eq!(sink.pcm, [pcm.clone(), pcm]);
        assert_eq!(link.bad, 2);
        link.tick(STALE_NS + 101, &mut sink, false, 0);
        assert_eq!(sink.offs, [1, 1]);
        link.feed(STALE_NS + 102, &frame(b'F', &payload), &mut sink);
        link.disconnect(&mut sink);
        assert_eq!(sink.offs, [2, 1]);
    }

    #[test]
    fn wideband_iq_survives_byte_splits_and_rejects_partial_samples() {
        #[derive(Default)]
        struct Wide { samples: Vec<[i16; 2]>, metadata: Option<(u32, i64, i64)> }
        impl RfSink for Wide {
            fn audio(&mut self, _: u32, _: &[i16]) { panic!("I/Q became audio"); }
            fn off(&mut self) {}
            fn iq(&mut self, rate: u32, centre: i64, dial: i64, iq: &[[i16; 2]]) {
                self.metadata = Some((rate, centre, dial));
                self.samples.extend_from_slice(iq);
            }
        }
        let mut wire = 512_000u32.to_le_bytes().to_vec();
        wire.extend(1_260_000_000i64.to_le_bytes());
        wire.extend(1_260_010_000i64.to_le_bytes());
        let pairs: Vec<_> = (0i16..137).map(|k| [k * 7, -k * 3]).collect();
        for p in &pairs { for v in p { wire.extend(v.to_le_bytes()); } }
        let mut link = RfLink::<0>::new();
        let mut sink = Wide::default();
        for b in frame(b'I', &wire) { link.feed(0, &[b], &mut sink); }
        assert_eq!(sink.samples, pairs);
        assert_eq!(sink.metadata, Some((512_000, 1_260_000_000, 1_260_010_000)));
        wire.push(0);
        link.feed(0, &frame(b'I', &wire), &mut sink);
        assert_eq!(link.bad, 1);
        assert_eq!(sink.samples.len(), 137);
    }

    fn frame(t: u8, payload: &[u8]) -> Vec<u8> {
        let mut v = vec![b'R', b'F', t, 0];
        v.extend((payload.len() as u32).to_le_bytes());
        v.extend(payload);
        v
    }

    fn out(l: &mut RfLink<8>) -> String {
        String::from_utf8(core::iter::from_fn(|| l.out_take()).collect()).unwrap()
    }

    #[test]
    fn fragmented_discriminator_is_separate_from_audio_and_expires() {
        let mut link = RfLink::<8>::new();
        let mut sink = Sink::default();
        link.connect();
        let mut payload = 24000u32.to_le_bytes().to_vec();
        for n in 0..137i16 { payload.extend((n-68).to_le_bytes()); }
        for chunk in frame(b'D', &payload).chunks(7) { link.feed(10, chunk, &mut sink); }
        assert_eq!(sink.digital, (0..137i16).map(|n| n-68).collect::<Vec<_>>());
        assert!(sink.audio.is_empty());
        assert_eq!(sink.rate,24000);
        link.tick(STALE_NS+11, &mut sink, false, 0);
        assert_eq!(sink.offs,1);
    }

    #[test]
    fn frames_in_awkward_pieces() {
        let mut l = RfLink::<8>::new();
        let mut s = Sink::default();
        l.connect();
        let mut a = 12_000u32.to_le_bytes().to_vec();
        for x in 0..200i16 {
            a.extend((x - 100).to_le_bytes());
        }
        let mut bytes = frame(b'A', &a);
        bytes.extend(frame(b'L', &(-730i32).to_le_bytes()));
        bytes.extend(frame(b'V', &145_500_000f64.to_le_bytes()));
        let mut sw = 144e6f64.to_le_bytes().to_vec();
        sw.extend(100f64.to_le_bytes());
        sw.extend(10u32.to_le_bytes());
        for x in 0..10i16 {
            sw.extend((-1200 + x).to_le_bytes());
        }
        bytes.extend(frame(b'S', &sw));
        for chunk in bytes.chunks(7) {
            l.feed(0, chunk, &mut s);
        }
        assert_eq!(s.rate, 12_000);
        assert_eq!(s.audio, (0..200).map(|x| x - 100).collect::<Vec<i16>>());
        assert_eq!((s.level, s.vfo), (Some(-730), Some(145_500_000)));
        assert_eq!(s.bins, (0..8).map(|x| -1200 + x).collect::<Vec<i16>>(), "kept up to BINS");
        assert!(l.is_live());
        assert_eq!((l.frames, l.bad, l.samples), (4, 0, 200));
    }

    #[test]
    fn out_of_step_bytes_are_skipped() {
        let mut l = RfLink::<0>::new();
        let mut s = Sink::default();
        let mut bytes = b"junk!".to_vec();
        bytes.extend(frame(b'L', &(-900i32).to_le_bytes()));
        l.feed(0, &bytes, &mut s);
        assert_eq!(s.level, Some(-900));
        assert_eq!(l.bad, 5);
    }

    #[test]
    fn stale_stop_and_status_lines() {
        let mut l = RfLink::<8>::new();
        let mut s = Sink::default();
        l.connect();
        l.feed(0, &frame(b'L', &(-900i32).to_le_bytes()), &mut s);
        l.tick(1_000_000_000, &mut s, true, 12);
        assert_eq!(out(&mut l), "status listening=1 scope=12\n");
        assert_eq!(s.offs, 0);
        l.tick(1_600_000_000, &mut s, false, 0);
        assert_eq!((s.offs, l.is_live()), (1, false), "quiet for 1.5 s: off");
        assert_eq!(out(&mut l), "", "a status line a second, not a tick");
        l.tick(2_000_000_000, &mut s, false, 0);
        assert_eq!(out(&mut l), "status listening=0 scope=0\n");
        l.feed(2_000_000_000, &frame(b'L', &0i32.to_le_bytes()), &mut s);
        l.feed(2_000_000_000, &frame(b'O', &[]), &mut s);
        assert_eq!(s.offs, 2, "O stops it");
        l.feed(2_000_000_000, &frame(b'L', &0i32.to_le_bytes()), &mut s);
        l.disconnect(&mut s);
        assert_eq!(s.offs, 3, "so does a disconnect");
        l.tick(9_000_000_000, &mut s, false, 0);
        assert_eq!(out(&mut l), "", "nothing for a source that is not there");
    }
    #[test]
    fn receiver_staleness_is_independent_and_unknown_receivers_cannot_alias_main() {
        #[derive(Default)]
        struct Dual { levels: [i32; 2], offs: [u8; 2] }
        impl RfSink for Dual {
            fn audio(&mut self, _: u32, _: &[i16]) {}
            fn off(&mut self) { panic!("must address a receiver"); }
            fn discriminator_for(&mut self, rx: u8, rate: u32, pcm: &[i16]) {
        if rx == 0 { self.discriminator(rate, pcm); }
    }
    fn level_for(&mut self, rx: u8, v: i32) { self.levels[rx as usize] = v; }
            fn off_for(&mut self, rx: u8) { self.offs[rx as usize] += 1; }
        }
        let mut link = RfLink::<0>::new();
        let mut sink = Dual::default();
        link.connect();
        let main = frame(b'L', &(-900i32).to_le_bytes());
        let mut sub = frame(b'L', &(-600i32).to_le_bytes());
        sub[3] = 1;
        link.feed(0, &main, &mut sink);
        link.feed(1_000_000_000, &sub, &mut sink);
        link.tick(1_600_000_000, &mut sink, true, 0);
        assert_eq!(sink.levels, [-900, -600]);
        assert_eq!(sink.offs, [1, 0]);
        assert!(link.is_live());
        sub[3] = 2;
        for chunk in sub.chunks(3) { link.feed(2_000_000_000, chunk, &mut sink); }
        assert_eq!(link.bad, 1);
        assert_eq!(sink.levels, [-900, -600]);
        link.tick(2_600_000_000, &mut sink, true, 0);
        assert_eq!(sink.offs, [1, 1]);
        assert!(!link.is_live());
    }

}
