//! Audio building blocks a radio's model of its audio far end is made of:
//! test tones, the live receiver's audio resampled onto the link's frame
//! clock, the speaker's gain, mute ramp and decimation to the host's 48 kHz.
//!
//! Drawn out of the IC-7300's DSP audio model (radios/ic7300/src/
//! dsp_audio.rs, itself a port of the audio half of icom-emu's
//! machines/ic7300/hw/dsp.c, our own MIT code) when the IC-9700 needed the
//! same pieces for its FPGA's audio. What differs between radios - which
//! SSIF channel and slot carries what, what the speaker mixes, where its
//! gain and mute come from - stays in the radio's crate; this module knows
//! nothing of SSIF or of any radio.
//!
//! **Fixed point throughout.** The hypervisor is built soft-float (EL2
//! must not touch the guest's FP registers), so every per-sample step here
//! is integer: Q23 samples (24-bit, as the link carries them), a 1024-entry
//! sine table with linear interpolation, and a 16-tap windowed-sinc
//! polyphase resampler whose coefficients, like the sine table, are
//! computed at compile time.

use hv_core::pcm::PcmSink;

/// Full scale of a 24-bit sample.
pub const FULL: i32 = (1 << 23) - 1;

// ---- tables -------------------------------------------------------------

/// sin(2 pi t) in Q30 for t in turns as Q32 (any value: it wraps), by an
/// odd polynomial on [-pi/2, pi/2] after folding. Error under 4e-6, a
/// tenth of a Q15 step. const so the tables cost no start-up time and no
/// floating point.
const fn sin_turns_q30(t: i64) -> i64 {
    let t = (t as u64 & 0xffff_ffff) as i64; // [0, 1) turn
    const Q: i64 = 1 << 32;
    let x = if t < Q / 4 {
        t
    } else if t < 3 * Q / 4 {
        Q / 2 - t
    } else {
        t - Q
    };
    // radians, Q30: x turns * 2 pi.
    const TWO_PI_Q30: i128 = 6_746_518_852; // 2 pi * 2^30
    let r = ((x as i128 * TWO_PI_Q30) >> 32) as i64;
    let r2 = (r * r) >> 30;
    // r (1 - r^2/6 (1 - r^2/20 (1 - r^2/42 (1 - r^2/72))))
    let mut p: i64 = (1 << 30) - r2 / 72;
    p = (1 << 30) - ((r2 * p) >> 30) / 42;
    p = (1 << 30) - ((r2 * p) >> 30) / 20;
    p = (1 << 30) - ((r2 * p) >> 30) / 6;
    (r * p) >> 30
}

const SIN_BITS: u32 = 10;
const SIN_N: usize = 1 << SIN_BITS;

/// A whole cycle in Q15, plus the first entry again so interpolation never
/// wraps.
static SIN: [i16; SIN_N + 1] = {
    let mut t = [0i16; SIN_N + 1];
    let mut k = 0;
    while k <= SIN_N {
        let v = sin_turns_q30(((k as i64) << 32) / SIN_N as i64);
        let q = (v + (1 << 14)) >> 15;
        // Symmetric: +-32767, so a full-scale tone never wraps.
        t[k] = if q > 32767 { 32767 } else if q < -32767 { -32767 } else { q as i16 };
        k += 1;
    }
    t
};

/// sin at phase `p` (a whole turn is 2^32), Q15.
#[inline]
pub fn sin_q15(p: u32) -> i32 {
    let i = (p >> (32 - SIN_BITS)) as usize;
    let f = ((p >> (32 - SIN_BITS - 15)) & 0x7fff) as i32;
    let a = SIN[i] as i32;
    a + (((SIN[i + 1] as i32 - a) * f) >> 15)
}

/// The phase step of `hz` at `rate` samples a second (a turn is 2^32).
pub const fn phase_inc(hz: u32, rate: u32) -> u32 {
    (((hz as u64) << 32) / rate as u64) as u32
}

/// The resampler: RS_TAPS input samples around the wanted point, its
/// fractional position quantised to RS_PHASES steps. icom-emu's sizes.
pub const RS_TAPS: usize = 16;
const RS_PHASES: usize = 256;

/// A Blackman-windowed sinc with its cutoff at 0.45 of the input rate,
/// each phase normalised to unit gain, Q15. Phase p is the kernel for a
/// point p/RS_PHASES of the way from input sample i0 to i0 + 1, over
/// samples i0 - 7 .. i0 + 8.
static RS_KERNEL: [[i16; RS_TAPS]; RS_PHASES + 1] = {
    let mut kern = [[0i16; RS_TAPS]; RS_PHASES + 1];
    let mut p = 0;
    while p <= RS_PHASES {
        let mut h = [0i64; RS_TAPS];
        let mut sum = 0i64;
        let mut k = 0;
        while k < RS_TAPS {
            // Distance from the wanted point, in input samples, Q16.
            let x = ((k as i64 - (RS_TAPS as i64 / 2 - 1)) << 16) - ((p as i64) << 16) / RS_PHASES as i64;
            // 0.9 sinc(0.9 x) = sin(2 pi 0.45 x) / (pi x).
            let s = if x == 0 {
                (9i64 << 30) / 10
            } else {
                let turns = x * 29_491; // 0.45 x as Q32 turns (0.45 * 2^16)
                let num = sin_turns_q30(turns) as i128; // Q30
                const PI_Q16: i128 = 205_887; // pi * 2^16
                ((num << 32) / (PI_Q16 * x as i128)) as i64 // Q30
            };
            // Blackman over the 16-sample span: u = (x + 8) / 16 in turns.
            let u = (x + (8 << 16)) << 12;
            let c1 = sin_turns_q30(u + (1 << 30));
            let c2 = sin_turns_q30(2 * u + (1 << 30));
            let w = (42 << 30) / 100 - c1 / 2 + (c2 * 8) / 100;
            h[k] = (s * w) >> 30;
            sum += h[k];
            k += 1;
        }
        let mut k = 0;
        while k < RS_TAPS {
            kern[p][k] = ((h[k] << 15) / sum) as i16;
            k += 1;
        }
        p += 1;
    }
    kern
};

// ---- test tones ------------------------------------------------------------

/// A test tone: frequency and level (Q15 of full scale; 0 = off).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Tone {
    pub hz: u32,
    pub level: u16,
}

impl Tone {
    pub const OFF: Tone = Tone { hz: 0, level: 0 };
    /// `level` as a fraction of full scale, in thousandths.
    pub const fn new(hz: u32, level_permille: u32) -> Tone {
        let l = level_permille * 32768 / 1000;
        Tone { hz, level: if l > 32767 { 32767 } else { l as u16 } }
    }
}

/// Up to two tones plus noise, one sample per frame of a link running at
/// `rate` frames a second.
#[derive(Clone, Copy)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Tones {
    tones: [Tone; 2],
    phase: [u32; 2],
    inc: [u32; 2],
    rng: u32,
}

impl Tones {
    /// `seed` keeps two generators' noise apart.
    pub fn new(tones: [Tone; 2], rate: u32, seed: u32) -> Tones {
        Tones { tones, phase: [0; 2], inc: tones.map(|t| phase_inc(t.hz, rate)), rng: seed }
    }

    pub fn active(&self) -> bool {
        self.tones.iter().any(|t| t.level > 0)
    }

    /// The next frame's sample, Q23, with `noise` (Q15 of full scale)
    /// added as icom-emu adds it.
    #[inline]
    pub fn next(&mut self, noise: u16) -> i32 {
        let mut x = 0;
        for i in 0..2 {
            if self.tones[i].level > 0 {
                x += (sin_q15(self.phase[i]) * self.tones[i].level as i32) >> 7;
                self.phase[i] = self.phase[i].wrapping_add(self.inc[i]);
            }
        }
        if noise > 0 {
            self.rng = self.rng.wrapping_mul(1_103_515_245).wrapping_add(12_345);
            x += ((((self.rng >> 8) & 0xffff) as i32 - 32768) * noise as i32) >> 7;
        }
        x
    }
}

// ---- the live receiver ---------------------------------------------------

/// Samples of receiver audio held, a power of two: 1.4 s at a KiwiSDR's
/// 12 kHz, 0.34 s at 48 kHz.
pub const RF_RING: usize = 16384;

/// The live receiver's audio (icom-emu dsp.c's RfAudio): PCM at the
/// source's own rate into a ring, read out at the link's frame rate
/// through the resampler by any number of `Reader`s. The source runs on
/// its own clock (a network stream) and the link on the guest's, so each
/// reader keeps `target` samples in hand and steers towards it by nudging
/// its step up to 0.5% (inaudible) rather than dropping or repeating; it
/// jumps only when it falls `max` behind (a stall) and re-buffers on an
/// underrun. The target is icom-emu's 250 ms where the ring allows it (a
/// KiwiSDR across the internet sends bursty 43 ms packets, and less
/// underran), and a quarter of the ring otherwise: 85 ms at 48 kHz, a
/// local SDR's rate.
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct RfIn {
    ring: [i16; RF_RING],
    wr: u64,
    rate: u32,
    frame_hz: u32,
    live: bool,
    pub underruns: u32,
    pub jumps: u32,
}

/// One read position in an `RfIn`.
#[derive(Clone, Copy, Default)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Reader {
    /// Position in source samples, 32.32.
    pos: u64,
    run: bool,
    /// Per-frame step for the current block, 32.32.
    step: u64,
}

impl RfIn {
    /// For a link of `frame_hz` frames a second.
    pub const fn new(frame_hz: u32) -> RfIn {
        RfIn { ring: [0; RF_RING], wr: 0, rate: 0, frame_hz, live: false, underruns: 0, jumps: 0 }
    }

    pub fn live(&self) -> bool {
        self.live
    }

    /// `pcm` at `rate` Hz, mono. Returns true when this restarts the
    /// stream (a new rate, or the first audio after `off`): the caller then
    /// resets its readers, which point into the old one.
    pub fn push(&mut self, rate: u32, pcm: &[i16]) -> bool {
        if rate == 0 || rate > self.frame_hz {
            return false;
        }
        let restart = rate != self.rate || !self.live;
        if restart {
            self.rate = rate;
            self.wr = 0;
            self.live = true;
        }
        for &s in pcm {
            self.ring[(self.wr as usize) & (RF_RING - 1)] = s;
            self.wr += 1;
        }
        restart
    }

    pub fn off(&mut self) {
        self.live = false;
    }

    fn target(&self) -> u64 {
        (self.rate as u64 / 4).min(RF_RING as u64 / 4)
    }

    fn max(&self) -> u64 {
        (3 * self.rate as u64 / 4).min(3 * RF_RING as u64 / 4)
    }

    /// Set a reader's step for the next `frames` frames, from how full the
    /// ring is: once per block, not per sample.
    pub fn steer(&mut self, r: &mut Reader, frames: u64) {
        let target = self.target();
        let wr = self.wr << 32;
        if !r.run {
            if self.wr < target {
                r.step = 0;
                return;
            }
            r.run = true;
            r.pos = wr - (target << 32);
        }
        let fill = (wr.saturating_sub(r.pos)) >> 32;
        if fill > self.max() {
            r.pos = wr - (target << 32);
            self.jumps += 1;
        }
        let fill = ((wr.saturating_sub(r.pos)) >> 32) as i64;
        let base = ((self.rate as u64) << 32) / self.frame_hz as u64;
        let err = (fill - target as i64).clamp(-(target as i64), target as i64);
        let adj = (base as i128 * err as i128 / (200 * target.max(1) as i128)) as i64;
        r.step = (base as i64 + adj) as u64;
        // Not enough in hand for the block and the kernel's reach: stop
        // and fill to the target again.
        let need = ((r.step * frames) >> 32) + RS_TAPS as u64;
        if (fill as u64) < need {
            r.run = false;
            r.step = 0;
            self.underruns += 1;
        }
    }

    /// Clocked PCM without interpolation or clock steering (e.g. real IF).
    /// Call steer once per block, and this exactly once per source sample.
    pub fn sample_exact(&self, r: &mut Reader) -> i32 {
        if !r.run || r.step == 0 { return 0; }
        let v = self.ring[((r.pos >> 32) as usize) & (RF_RING - 1)];
        r.pos += 1 << 32;
        i32::from(v) << 8
    }

    /// The reader's next sample, Q23 (0 while it is filling).
    #[inline]
    pub fn sample(&self, r: &mut Reader) -> i32 {
        if !r.run {
            return 0;
        }
        let i0 = (r.pos >> 32) as usize;
        let ph = ((r.pos >> 24) & 0xff) as usize;
        let k = &RS_KERNEL[ph];
        let base = i0.wrapping_sub(RS_TAPS / 2 - 1);
        let mut acc = 0i32;
        for (j, &c) in k.iter().enumerate() {
            acc += self.ring[(base.wrapping_add(j)) & (RF_RING - 1)] as i32 * c as i32;
        }
        r.pos += r.step;
        acc >> 7
    }
}

// ---- the speaker ------------------------------------------------------------

/// An AF control's raw 0..255 as a gain, Q16, through a squared taper.
/// icom-emu measured the IC-7300's DSP opcode, not the DSP's own curve; a
/// square matched the firmware's beep-level numbers there, and no radio's
/// curve has been measured since, so every model uses it.
#[inline]
pub fn af_gain_q16(pot: u8) -> i32 {
    let pot = pot as i32;
    ((pot * pot) << 8) / 255 * 256 / 255
}

/// A gate that opens and closes over 5 ms, as a DSP's mute slews rather
/// than clicks. Q16, 1.0 = open; stepped once a frame.
#[derive(Clone, Copy, Default)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Ramp {
    pub env: i32,
}

impl Ramp {
    /// The envelope after one more frame of a `frame_hz` link.
    #[inline]
    pub fn step(&mut self, open: bool, frame_hz: u32) -> i32 {
        let d = 65536 / (frame_hz as i32 / 200);
        self.env = if open { (self.env + d).min(65536) } else { (self.env - d).max(0) };
        self.env
    }
}

/// Speaker samples gathered before a push: one 750 us set of a 48 kHz
/// stream, the blocks both radios' links move.
const SPK_CHUNK: usize = 36;

/// The speaker's stream to the host: Q23 samples at twice 48 kHz,
/// decimated by averaging pairs - enough, because nothing a radio model
/// mixes has content near 24 kHz (tones, and receiver audio the resampler
/// has already band-limited) - to 16-bit samples pushed in chunks to a
/// `PcmSink`. Nothing is made while nothing listens.
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Speaker {
    #[cfg_attr(feature = "snapshot", snapshot(binding))]
    sink: Option<&'static dyn PcmSink>,
    #[cfg(feature = "host-audio")]
    #[cfg_attr(feature = "snapshot", snapshot(binding))]
    owned_sink: Option<std::sync::Arc<dyn PcmSink + Send>>,
    #[cfg_attr(feature = "snapshot", snapshot(binding))]
    stream: Option<&'static dyn PcmSink>,
    channels: usize,
    stream_buf: [i16; SPK_CHUNK * 2],
    stereo_half: [i32; 2],
    buf: [i16; SPK_CHUNK],
    n: usize,
    /// The first of a pair of frames, waiting for its second.
    half: Option<i32>,
    /// 48 kHz samples made, and the largest of them since start.
    pub samples: u64,
    pub peak: i32,
}

impl Speaker {
    pub const fn new() -> Speaker {
        Speaker {
            #[cfg(feature = "host-audio")]
            owned_sink: None,
            sink: None, stream: None, channels: 1, stream_buf: [0; SPK_CHUNK * 2], stereo_half: [0; 2], buf: [0; SPK_CHUNK], n: 0, half: None, samples: 0, peak: 0 }
    }

    pub fn set_sink(&mut self, sink: &'static dyn PcmSink) {
        self.sink = Some(sink);
    }

    /// A PC session owns its sink instead of leaking it as a firmware static.
    #[cfg(feature = "host-audio")]
    pub fn set_owned_sink(&mut self, sink: std::sync::Arc<dyn PcmSink + Send>) {
        self.owned_sink = Some(sink);
    }

    /// Independent receive-only consumer; HDMI keeps its original mono mix.
    pub fn set_stream(&mut self, sink: &'static dyn PcmSink, channels: usize) {
        assert!((1..=2).contains(&channels));
        self.stream = Some(sink);
        self.channels = channels;
    }

    /// Whether anything hears it.
    pub fn listening(&self) -> bool {
        #[cfg(feature = "host-audio")]
        if self.owned_sink.is_some() { return true; }
        self.sink.is_some() || self.stream.is_some()
    }

    /// One frame of the mix, Q23.
    #[inline]
    pub fn frame(&mut self, y: i32) {
        self.frame_stereo(y, y, y);
    }

    /// Same decimation clock for HDMI mix and separate MAIN/SUB.
    #[inline]
    pub fn frame_stereo(&mut self, y: i32, left: i32, right: i32) {
        match self.half.take() {
            None => { self.half = Some(y); self.stereo_half = [left, right]; },
            Some(a) => {
                let s = ((a + y) >> 9).clamp(-32768, 32767);
                self.peak = self.peak.max(s.abs());
                self.samples += 1;
                self.buf[self.n] = s as i16;
                if self.stream.is_some() {
                    if self.channels == 1 { self.stream_buf[self.n] = s as i16; }
                    else {
                        for (ch, v) in [left, right].into_iter().enumerate() {
                            self.stream_buf[self.n * 2 + ch] = ((self.stereo_half[ch] + v) >> 9).clamp(-32768, 32767) as i16;
                        }
                    }
                }
                self.n += 1;
                if self.n == SPK_CHUNK {
                    self.flush();
                }
            }
        }
    }

    /// Push what is gathered: at the end of each block, so the host is
    /// never more than a block behind.
    pub fn flush(&mut self) {
        if self.n == 0 {
            return;
        }
        #[cfg(feature = "host-audio")]
        if let Some(s) = &self.owned_sink {
            s.push(&self.buf[..self.n]);
        }
        if let Some(s) = self.sink {
            s.push(&self.buf[..self.n]);
        }
        if let Some(s) = self.stream {
            s.push(&self.stream_buf[..self.n * self.channels]);
        }
        self.n = 0;
    }
}

impl Default for Speaker {
    fn default() -> Self {
        Speaker::new()
    }
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;
    use std::vec::Vec;

    #[test]
    fn the_sine_table_is_a_sine() {
        assert_eq!(SIN[0], 0);
        assert_eq!(SIN[SIN_N / 4], 32767);
        assert_eq!(SIN[SIN_N / 2], 0);
        assert_eq!(SIN[3 * SIN_N / 4], -32767);
        // 30 degrees, interpolated between entries: 0.5.
        assert!((sin_q15(((1u64 << 32) / 12) as u32 + 1) - 16384).abs() <= 2);
        for (k, &v) in SIN[..SIN_N].iter().enumerate() {
            let want = (2.0 * std::f64::consts::PI * k as f64 / SIN_N as f64).sin() * 32768.0;
            assert!((v as f64 - want.clamp(-32767.0, 32767.0)).abs() <= 1.0, "entry {k}");
        }
    }

    #[test]
    fn every_resampler_phase_has_unit_gain_and_peaks_at_its_point() {
        for (p, k) in RS_KERNEL.iter().enumerate() {
            let sum: i32 = k.iter().map(|&c| c as i32).sum();
            assert!((sum - 32768).abs() <= 16, "phase {p}: {sum}");
        }
        assert!(RS_KERNEL[0][7] > 29_000, "phase 0 is (nearly) the sample itself: {}", RS_KERNEL[0][7]);
        assert_eq!(RS_KERNEL[RS_PHASES / 2][7], RS_KERNEL[RS_PHASES / 2][8], "half way is symmetric");
    }

    /// A 12 kHz stream read out at 96 kHz frames keeps its level and pitch
    /// once the reader has filled to its target.
    #[test]
    fn a_stream_is_resampled_to_the_frame_rate() {
        let mut rf = RfIn::new(96_000);
        let mut r = Reader::default();
        let pcm: Vec<i16> = (0..12_000).map(|i| (8000.0 * (2.0 * std::f64::consts::PI * 500.0 * i as f64 / 12_000.0).sin()) as i16).collect();
        let mut out = Vec::new();
        for chunk in pcm.chunks(120) {
            assert!(!rf.push(12_000, chunk) || out.is_empty());
            // 120 samples at 12 kHz: 10 ms, 960 frames.
            for _ in 0..(960 / 72) {
                rf.steer(&mut r, 72);
                for _ in 0..72 {
                    out.push(rf.sample(&mut r));
                }
            }
        }
        let tail = &out[out.len() - 9600..];
        let peak = tail.iter().map(|x| x.abs()).max().unwrap();
        assert!((peak - (8000 << 8)).abs() < (8000 << 8) / 50, "peak {peak}");
        let zc = tail.windows(2).filter(|w| (w[0] < 0) != (w[1] < 0)).count();
        assert!((95..=105).contains(&zc), "500 Hz over 100 ms crosses zero ~100 times: {zc}");
    }

    #[test]
    fn the_taper_and_the_ramp() {
        assert_eq!(af_gain_q16(0), 0);
        assert_eq!(af_gain_q16(255), 65536);
        assert!((af_gain_q16(128) - 16513).abs() < 8, "(128/255)^2 at half way: {}", af_gain_q16(128));
        let mut g = Ramp::default();
        let frames = (0..1000).take_while(|_| g.step(true, 96_000) < 65536).count();
        assert!((470..=482).contains(&frames), "5 ms at 96 kHz: {frames} frames");
    }

    #[test]
    fn independent_stream_keeps_stereo_and_cannot_take_hdmi_samples() {
        use hv_core::pcm::Ring;
        static HDMI: Ring<64> = Ring::new();
        static NET: Ring<4> = Ring::new();
        let mut s = Speaker::new(); s.set_sink(&HDMI); s.set_stream(&NET, 2);
        for _ in 0..72 { s.frame_stereo(3 << 20, 1 << 20, 2 << 20); }
        let mut hdmi = [0; 64]; assert_eq!(HDMI.pop(&mut hdmi), 36);
        assert!(hdmi[..36].iter().all(|&x| x == 12288));
        let mut net = [0; 4]; assert_eq!(NET.pop(&mut net), 4);
        assert_eq!(net, [4096, 8192, 4096, 8192]); assert_eq!(NET.dropped(), 68);
        assert_eq!(HDMI.dropped(), 0);
    }

    #[test]
    fn the_speaker_decimates_pairs_and_pushes_in_chunks() {
        use hv_core::pcm::Ring;
        static RING: Ring<1024> = Ring::new();
        let mut s = Speaker::new();
        s.frame(1 << 20);
        assert_eq!(s.samples, 0, "nothing while nothing listens is the caller's rule; a pair makes one");
        s.set_sink(&RING);
        for _ in 0..71 {
            s.frame(1 << 20);
        }
        assert_eq!(s.samples, 36);
        assert_eq!(RING.len(), 36, "a chunk pushed when full");
        assert_eq!(s.peak, (2 << 20) >> 9);
    }
}

#[cfg(all(test, feature = "host-audio"))]
mod owned_sink_tests {
    use super::*;
    use std::sync::Arc;
    use hv_core::pcm::Ring;

    #[test]
    fn session_sink_delivers_pcm_and_is_released_with_speaker() {
        let ring = Arc::new(Ring::<128>::new());
        let weak = Arc::downgrade(&ring);
        let mut speaker = Speaker::new();
        speaker.set_owned_sink(ring.clone());
        assert!(speaker.listening());
        for _ in 0..72 { speaker.frame(256_000); }
        let mut pcm = [0; 36];
        assert_eq!(ring.pop(&mut pcm), 36);
        assert_eq!(pcm, [1000; 36]);
        drop(ring);
        assert!(weak.upgrade().is_some());
        drop(speaker);
        assert!(weak.upgrade().is_none());
    }
}

/// Session-owned PC ring and WAV capture; absent from firmware builds.
#[cfg(feature = "host-audio")]
pub mod host;
