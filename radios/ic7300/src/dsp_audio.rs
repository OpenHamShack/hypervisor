//! The IF DSP's audio side: the far end of the SSIF link (`SsifPeer`, on
//! `Dsp`), and the speaker the DSP drives. Ported from the audio half of
//! icom-emu's machines/ic7300/hw/dsp.c (our own MIT code); the channel
//! map is notes/dsp-protocol.md's "The CPU <-> DSP audio link":
//!
//! | SSIF | slot | net | carries |
//! |---|---|---|---|
//! | 0 RX | L | DX_REC | received audio, before AF gain: the audio scope, the QSO recorder (ssif0_rx_pump_dx_rec, 36 samples of 48 kHz a 750 us set) |
//! | 0 RX | R | DX_REC | mic / modulation audio: silence here (no transmitter) |
//! | 1 RX | L | DX_FMT | separate mode tap: FM before squelch; zero in measured USB/LSB/CW/AM fixtures |
//! | 1 RX | R | DX_FMT | never written by the DSP: 0 |
//! | 0 TX | L | DR_AF | the CPU's playback to the speaker (recorder, voice memory): counted only |
//! | 0 TX | R | DR_AF | audio to the transmitter: counted only |
//!
//! Words are 24-bit, left-justified in 32 (the DSP masks 0xFFFFFF00).
//!
//! **Sources**, per received slot (`Source`), the first that applies:
//! 1. the live receiver (`rf::Rf` calls `RfDsp::rf_audio`), while it
//!    streams: real HF audio at its own rate, resampled to the 96 kHz
//!    frame rate;
//! 2. up to two test tones (`Config`), plus noise at 1% of full scale as
//!    icom-emu adds; the default is icom-emu's, 1 kHz at a quarter of full
//!    scale, so the scope and the speaker have something on them;
//! 3. silence.
//!
//! **The speaker** is not on the link: on the radio the DSP mixes its
//! received audio, after AF gain, through the FPGA to the audio DAC; the CPU
//! never sees that mix. It is made here: one sample per two DX_REC
//! L frames, as the DMA reads them, so it runs on the guest's clock in 36-
//! sample blocks. speaker = AF gain x (received x mute + key beep) + SPEECH, with
//! - AF gain from opcode 0x42 byte 0, through the measured cubic/linear
//!   taper and compressor (`af_gain_q16`, `limit_q23`);
//! - RX enable and receive-level-zero gates, then squelch on REC and AF;
//!   the squelch ramp is independent of the speaker sink, and beeps bypass it;
//! - the beep from 0x43 byte 2 (pitch in 10 Hz units; 0 = off) at 0x44
//!   byte 2's level (Icom Docs d9936528: 0x44 byte 2 is Beep Level, byte 1
//!   Side Tone Level; 0x42 is not a beep/tone source at all - a CI-V-side
//!   reading had put the level there, confused with AF gain's own byte 0).
//!
//! SPEECH uses the private IC902 directory/ADPCM, normalization and command level,
//! at the measured 8 kHz native clock. It advances even without a sink, so the
//! CPU's phrase sequencing does not depend on a listener. Linear interpolation
//! here is behavioral; the real DSP's subsequent filters are not reproduced.
//!
//! The audible mix uses the existing pair-average decimator to 48 kHz and a
//! `PcmSink`. This interpolation/decimation is not the DSP's output filter.
//! Not mixed in yet: DR_AF L (the recorder's playback) and the CW sidetone.
//!
//! **Fixed point throughout**, from `parts::audio` (the tones, the
//! resampler, the taper, the ramp and the speaker's decimation, shared
//! with the IC-9700's FPGA audio): EL2 is built soft-float.

use hv_core::pcm::PcmSink;
use parts::audio::{self as au, FULL, Ramp, Reader, RfIn, Speaker, Tones};
pub use parts::audio::Tone;
use crate::rtty::{Demodulator, Settings};

/// The link's frame rate (the FPGA's word-select clock).
pub const FRAME_HZ: u32 = 96_000;
/// Opcode 0x41 byte 1 is a pitch offset in 5 Hz steps from 300 Hz.
/// Checked with independently built ARM settings at 300, 600 and 900 Hz.
pub fn cw_pitch_hz(word: u32) -> u16 {
    300 + 5 * ((word >> 8) & 255) as u16
}

/// The speaker stream's rate: every second frame.
pub const SPEAKER_HZ: u32 = FRAME_HZ / 2;

/// Fitted AM AF sweep: a linear term plus a cubic term, capped at the
/// high-pot linear branch. No firmware table. Units are Q16; computation is
/// once per block. See notes/c674x-rx-model.md for measurements and residuals.
pub fn af_gain_q16(pot: u8) -> i32 {
    let p = pot as i64;
    // gain = 3.31597149*x*min(1, .03 + 1.78596492*x*x), x = pot/255.
    let shaped = (1_675_522 * p + 1_533_992 * p * p * p / 1000) >> 16;
    let linear = (217_315 * p + 127) / 255;
    shaped.min(linear) as i32
}

/// Measured compressor: unity below the knee, slope 0.05 above it.
#[inline]
pub fn limit_q23(x: i32) -> i32 {
    const KNEE: i32 = 5_481_117;
    let linear = x.clamp(-KNEE, KNEE);
    linear + (x - linear) / 20
}

/// What the receive slots carry when no live receiver streams.
#[derive(Clone, Copy, Debug)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Config {
    /// DX_REC L, the received audio: up to two tones.
    pub af: [Tone; 2],
    /// DX_FMT source override for diagnostics; mode and RX gates still apply.
    /// None uses the receive source (only FM is measured to enable FMT).
    pub fmt: Option<[Tone; 2]>,
    /// Noise added while a tone plays, Q15 of full scale.
    pub noise: u16,
}

impl Default for Config {
    /// icom-emu's defaults: RZA1H_AF_TONE "1000:0.25", fmt following it,
    /// RZA1H_AF_NOISE 0.01.
    fn default() -> Self {
        Config { af: [Tone::new(1000, 250), Tone::OFF], fmt: None, noise: 328 }
    }
}

impl Config {
    /// Every slot silent.
    pub const SILENT: Config = Config { af: [Tone::OFF; 2], fmt: None, noise: 0 };
}

/// One received slot's generator: its tones and its read position in the
/// live receiver's audio.
#[derive(Clone, Copy)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
struct Source {
    tones: Tones,
    rf: Reader,
}

impl Source {
    fn new(tones: [Tone; 2], seed: u32) -> Source {
        Source { tones: Tones::new(tones, FRAME_HZ, seed), rf: Reader::default() }
    }
}

// ---- the audio side as a whole ------------------------------------------

#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 3))]
pub struct Audio {
    cfg: Config,
    af: Source,
    fmt: Source,
    rf: RfIn,
    held: [i32; 2],
    odd: [bool; 2],
    spk: Speaker,
    // RTD has its own clock/reader: decoding does not depend on SSIF DMA or
    // whether a host listens to the speaker.
    rtd_source: Source,
    rtd_settings: Option<Settings>,
    rtd_demod: Option<Demodulator>,
    rtd_origin_ns: u64,
    rtd_frames: u64,
    rtd_sum: i64,
    /// The mute's 5 ms ramp, and the beep's.
    af_env: Ramp,
    beep_env: Ramp,
    beep_phase: u32,
    speech: crate::speech::Player,

    /// Words given to and taken from the CPU, per SSIF channel.
    pub rx_words: [u64; 2],
    pub tx_words: [u64; 2],
    /// The largest DR_AF sample the CPU sent (top 16 bits), L and R.
    pub tx_peak: [i32; 2],
    /// 48 kHz speaker samples made, and the largest of them since start.
    pub speaker_samples: u64,
    pub speaker_peak: i32,

    /// `ft8tap` only: where SSIF0 RX L (DX_REC L, the received audio
    /// before AF gain - the same words the scope and the QSO recorder
    /// read) is copied, 16-bit, at the 48 kHz effective rate, for a
    /// decoder outside the guest to prove the CPU's own audio decodes
    /// (notes/ft8.md). Not wired to anything unless a host sets it.
    #[cfg(feature = "ft8tap")]
    #[cfg_attr(feature = "snapshot", snapshot(binding))]
    tap: Option<&'static dyn PcmSink>,
}

impl Audio {
    pub fn new(cfg: Config) -> Audio {
        Audio {
            cfg,
            af: Source::new(cfg.af, 0x7300),
            fmt: Source::new(cfg.fmt.unwrap_or(cfg.af), 0x7301),
            rf: RfIn::new(FRAME_HZ),
            held: [0; 2],
            odd: [false; 2],
            spk: Speaker::new(),
            rtd_source: Source::new(cfg.fmt.unwrap_or(cfg.af), 0x7301),
            rtd_settings: None, rtd_demod: None,
            rtd_origin_ns: 0, rtd_frames: 0, rtd_sum: 0,
            af_env: Ramp::default(),
            beep_env: Ramp::default(),
            beep_phase: 0,
            speech: crate::speech::Player::new(),
            rx_words: [0; 2],
            tx_words: [0; 2],
            tx_peak: [0; 2],
            speaker_samples: 0,
            speaker_peak: 0,
            #[cfg(feature = "ft8tap")]
            tap: None,
        }
    }

    /// The test sources, changed while running: phases restart.
    pub fn set_config(&mut self, cfg: Config) {
        let rf = (self.af.rf, self.fmt.rf);
        self.cfg = cfg;
        self.af = Source::new(cfg.af, 0x7300);
        self.fmt = Source::new(cfg.fmt.unwrap_or(cfg.af), 0x7301);
        (self.af.rf, self.fmt.rf) = rf;
        self.rtd_source = Source::new(cfg.fmt.unwrap_or(cfg.af), 0x7301);
        self.rtd_settings = None;
        self.rtd_demod = None;
    }

    pub fn config(&self) -> Config {
        self.cfg
    }

    pub fn attach_speech(&mut self, flash: &'static [u8]) -> Result<(), crate::speech::Error> {
        self.speech.attach(flash)
    }

    pub fn speech_available(&self) -> bool { self.speech.available() }
    pub fn speech_busy(&self) -> bool { self.speech.busy() }
    pub fn speech_command(&mut self, word: u32) { self.speech.command(word); }
    pub fn reset_speech(&mut self) { self.speech.reset(); }

    /// Session-owned PC output of the existing behavioral speaker mix.
    #[cfg(feature = "pchost")]
    pub fn set_host_speaker(&mut self, sink: std::sync::Arc<dyn PcmSink + Send>) {
        self.spk.set_owned_sink(sink);
    }

    /// Where the speaker goes (the host's audio output).
    pub fn set_speaker(&mut self, sink: &'static dyn PcmSink) {
        self.spk.set_sink(sink);
    }

    /// `ft8tap` only: where SSIF0 RX L's words go, copied as the CPU
    /// reads them (see `tap`'s doc comment).
    #[cfg(feature = "ft8tap")]
    pub fn set_tap(&mut self, sink: &'static dyn PcmSink) {
        self.tap = Some(sink);
    }

    /// Receive-only network consumer, after the same firmware gain and gate.
    pub fn set_stream(&mut self, sink: &'static dyn PcmSink) {
        self.spk.set_stream(sink, 1);
    }

    /// Whether anything hears the speaker (rf.rs's `status listening=`).
    pub fn listening(&self) -> bool {
        self.spk.listening()
    }

    pub fn rf_live(&self) -> bool {
        self.rf.live()
    }

    /// The live receiver's underruns and jumps, for the report.
    pub fn rf_glitches(&self) -> (u32, u32) {
        (self.rf.underruns, self.rf.jumps)
    }

    /// Live receiver audio: `pcm` at `rate` Hz, mono. A new rate, or the
    /// first audio after `rf_off`, restarts the stream.
    pub fn rf_audio(&mut self, rate: u32, pcm: &[i16]) {
        if self.rf.push(rate, pcm) {
            self.af.rf = Reader::default();
            self.fmt.rf = Reader::default();
            self.rtd_source.rf = Reader::default();
            self.rtd_settings = None;
        }
    }

    pub fn rf_off(&mut self) {
        self.rf.off();
        self.rtd_settings = None;
        self.rtd_demod = None;
    }

    pub(crate) fn reset_rtd(&mut self) {
        self.rtd_settings = None;
        self.rtd_demod = None;
        self.rtd_frames = 0;
        self.rtd_sum = 0;
        self.rtd_source.rf = Reader::default();
    }

    /// Advance the RTD receive wire to guest time, independently of SSIF.
    pub fn rtd(&mut self, p: &[u32; 256], now_ns: u64) -> bool {
        let settings = if p[0] & 0x0080_0000 == 0 {
            Settings::from_commands((p[0x22] >> 16) as u8, p[0x41])
        } else { None };
        if now_ns < self.rtd_origin_ns {
            self.reset_rtd();
        }
        if self.rtd_settings != settings {
            self.rtd_settings = settings;
            self.rtd_demod = settings.map(Demodulator::new);
            self.rtd_origin_ns = now_ns;
            self.rtd_frames = 0;
            self.rtd_sum = 0;
        }
        let Some(demod) = &mut self.rtd_demod else { return true; };
        let frames = (now_ns.saturating_sub(self.rtd_origin_ns) as u128
            * FRAME_HZ as u128 / 1_000_000_000) as u64;
        // No decoder was polling during a long pause. Reacquire from the
        // current receive buffer instead of replaying seconds of old audio.
        if frames.saturating_sub(self.rtd_frames) > (FRAME_HZ / 10) as u64 {
            self.rtd_demod = settings.map(Demodulator::new);
            self.rtd_origin_ns = now_ns;
            self.rtd_frames = 0;
            self.rtd_sum = 0;
            self.rtd_source.rf = Reader::default();
            return true;
        }
        let live = self.rf.live();
        if live { self.rf.steer(&mut self.rtd_source.rf, frames.saturating_sub(self.rtd_frames)); }
        while self.rtd_frames < frames {
            let x = if live { self.rf.sample(&mut self.rtd_source.rf) }
                else if self.rtd_source.tones.active() { self.rtd_source.tones.next(self.cfg.noise) }
                else { 0 };
            self.rtd_sum += x.clamp(-FULL, FULL) as i64;
            self.rtd_frames += 1;
            if self.rtd_frames.is_multiple_of(8) {
                demod.sample((self.rtd_sum >> 11).clamp(-32768, 32767) as i16);
                self.rtd_sum = 0;
            }
        }
        demod.high()
    }

    /// A block of receive words for SSIF `ch`, from slot `slot` of
    /// `slots` a frame. `p` is the DSP's P[] (AF gain, mute, beep).
    pub fn rx_block(&mut self, p: &[u32; 256], ch: usize, slot: u32, slots: u32, out: &mut [u32]) {
        if ch >= 2 {
            out.fill(0);
            return;
        }
        self.rx_words[ch] += out.len() as u64;
        let receive = p[0x00] & (1 << 22) != 0 && p[0x27] & 0xff00 != 0;
        if ch == 1 && (!receive || (p[0x22] >> 8) & 0xff != 12) {
            // The common FMT input is zero in the measured non-FM modes.
            // Skip its source/resampler entirely, including while muted.
            out.fill(0);
            self.held[1] = 0;
            return;
        }
        // Frames in this block that carry an L word: the receiver's step
        // is set once for them.
        let frames = (out.len() as u64 + slots as u64 - 1) / slots.max(1) as u64 + 1;
        let live = self.rf.live();
        if live {
            let rf = &mut self.rf;
            let r = if ch == 0 { &mut self.af.rf } else { &mut self.fmt.rf };
            rf.steer(r, frames);
        }
        // AF gain and the beep, fixed for a block (0.75 ms): the firmware
        // changes them by command, at most once per link frame anyway.
        let gain = af_gain_q16((p[0x42] & 0xff) as u8);
        let open = receive && p[0x00] & 0x400 != 0;
        let beep_b = (p[0x43] >> 16) & 0xff;
        // Beep Level is opcode 0x44 byte 2, not 0x42 byte 1 (0x42 byte 1 was
        // never a beep source; see the module doc).
        let beep_level = ((p[0x44] >> 16) & 0xff) as i32;
        let beep_inc = au::phase_inc(beep_b * 10, FRAME_HZ);
        let listening = self.spk.listening();
        let mut k = slot;
        for w in out.iter_mut() {
            let x = if k != 0 || slots == 0 {
                0
            } else {
                let src = if ch == 0 { &mut self.af } else { &mut self.fmt };
                let x = if live {
                    self.rf.sample(&mut src.rf)
                } else if src.tones.active() {
                    src.tones.next(self.cfg.noise)
                } else {
                    0
                };
                let x = x.clamp(-FULL, FULL);
                // REC is post-squelch, independently of AF and speaker attachment.
                let x = if ch == 0 {
                    let env = self.af_env.step(open, FRAME_HZ);
                    if receive { ((x as i64 * env as i64) >> 16) as i32 } else { 0 }
                } else {
                    // Fitted FM FMT/REC fundamental ratio, before squelch.
                    ((x as i64 * 2350) >> 16) as i32
                };
                if ch == 0 {
                    let voice = self.speech.frame(crate::speech::NATIVE_HZ, FRAME_HZ);
                    if listening {
                        self.speaker_frame(x, gain, beep_b != 0, beep_inc, beep_level, voice);
                    }
                }
                // The serializer repeats each 48 kHz payload for two
                // frames. The speaker uses its independently smooth source.
                if !self.odd[ch] { self.held[ch] = x; }
                self.odd[ch] = !self.odd[ch];
                let x = if receive { self.held[ch] } else { 0 };
                #[cfg(feature = "ft8tap")]
                if ch == 0 {
                    if let Some(tap) = self.tap {
                        // The same 24-bit Q23 sample the CPU reads on
                        // SSIF0 RX L, truncated to 16-bit (>>8) the way a
                        // 24-into-16 bit audio path always is: this is
                        // the exact word, not a resynthesis.
                        tap.push(&[(x >> 8) as i16]);
                    }
                }
                x
            };
            *w = (x << 8) as u32;
            k = if k + 1 >= slots { 0 } else { k + 1 };
        }
        self.spk.flush();
        self.speaker_samples = self.spk.samples;
        self.speaker_peak = self.spk.peak;
    }

    /// One 96 kHz frame of the speaker mix, from the received sample `x`.
    #[inline]
    fn speaker_frame(&mut self, x: i32, gain: i32, beep_on: bool, beep_inc: u32, beep_level: i32, voice: i32) {
        let beep_env = self.beep_env.step(beep_on, FRAME_HZ);
        let mut beep = 0;
        if beep_env > 0 {
            // Q15 sine x level/255 x envelope, to Q23.
            beep = (((au::sin_q15(self.beep_phase) * beep_level / 255) as i64 * beep_env as i64) >> 8) as i32;
            self.beep_phase = self.beep_phase.wrapping_add(beep_inc);
        } else {
            self.beep_phase = 0;
        }
        self.spk.frame(limit_q23((((x + beep) as i64 * gain as i64) >> 16) as i32).saturating_add(voice));
    }

    /// A block of words the CPU transmitted on SSIF `ch`.
    pub fn tx_block(&mut self, ch: usize, slot: u32, slots: u32, words: &[u32]) {
        if ch >= 2 {
            return;
        }
        self.tx_words[ch] += words.len() as u64;
        if ch == 0 {
            let mut k = slot;
            for &w in words {
                if k < 2 {
                    let v = ((w as i32) >> 16).abs();
                    self.tx_peak[k as usize] = self.tx_peak[k as usize].max(v);
                }
                k = if k + 1 >= slots { 0 } else { k + 1 };
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hv_core::pcm::Ring;

    fn params() -> [u32; 256] {
        let mut p = [0; 256];
        p[0] = (1 << 22) | 0x400;
        p[0x27] = 128 << 8;
        p[0x42] = 128;
        p
    }
    fn tone() -> Audio {
        Audio::new(Config { af: [Tone::new(1000, 100), Tone::OFF], fmt: None, noise: 0 })
    }
    #[test]
    fn receive_gates_and_squelch_mute_rec_without_a_listener() {
        for gate in 0..3 {
            let mut audio = tone();
            let mut p = params();
            let mut out = [0; 1920];
            audio.rx_block(&p, 0, 0, 2, &mut out);
            assert!(out.iter().any(|&v| v != 0));
            match gate {
                0 => p[0] &= !(1 << 22),
                1 => p[0x27] = 0,
                _ => p[0] &= !0x400,
            }
            audio.rx_block(&p, 0, 0, 2, &mut out);
            assert!(out[1000..].iter().all(|&v| v == 0));
            p = params();
            p[0x42] = 0;
            audio.rx_block(&p, 0, 0, 2, &mut out);
            assert!(out[1000..].iter().any(|&v| v != 0), "AF0 preserves REC");
        }
    }
    #[test]
    fn taper_matches_sweep_and_compressor_has_the_measured_knee() {
        for (pot, gain) in [(0, 0.0), (16, 0.007705), (32, 0.024187),
                            (64, 0.118594), (96, 0.353443), (128, 0.798954),
                            (160, 1.525347), (192, 2.496729), (255, 3.315971)] {
            assert!((af_gain_q16(pot) as f64/65536.0-gain).abs() < 0.0001, "{pot}");
        }
        for pot in 1..=255 { assert!(af_gain_q16(pot) >= af_gain_q16(pot-1)); }
        assert_eq!(limit_q23(1_000_000), 1_000_000);
        assert_eq!(limit_q23(6_481_117), 5_531_117);
        assert_eq!(limit_q23(-6_481_117), -5_531_117);
    }
    #[test]
    fn serializer_holds_pairs_and_af0_preserves_rec() {
        let mut audio = tone();
        let mut p = params(); p[0x42] = 0;
        let mut out = [0; 3840];
        audio.rx_block(&p, 0, 0, 2, &mut out);
        assert!(out.iter().any(|&v| v != 0));
        for words in out.chunks_exact(4) { assert_eq!(words[0], words[2]); }
    }
    #[test]
    fn cw_pitch_control_has_the_measured_units() {
        for (byte, hz) in [(0, 300), (60, 600), (120, 900)] {
            assert_eq!(cw_pitch_hz(0x4100_0000 | byte << 8), hz);
        }
    }
    #[test]
    fn fmt_is_a_separate_mode_tap_before_squelch() {
        for mode in [0, 1, 2, 10, 12] {
            let mut audio = tone();
            let mut p = params();
            p[0x22] = mode << 8;
            p[0] &= !0x400;
            let mut out = [0; 1920];
            audio.rx_block(&p, 1, 0, 2, &mut out);
            assert_eq!(out.iter().any(|&v| v != 0), mode == 12);
            assert!(out.iter().skip(1).step_by(2).all(|&v| v == 0));
            p[0] &= !(1 << 22);
            audio.rx_block(&p, 1, 0, 2, &mut out);
            assert!(out.iter().all(|&v| v == 0));
        }
    }
    #[test]
    fn closed_squelch_preserves_beeps_but_not_receive_audio() {
        let ring = std::boxed::Box::leak(std::boxed::Box::new(Ring::<2048>::new()));
        let mut audio = tone();
        audio.set_speaker(ring);
        let mut p = params();
        p[0] &= !0x400;
        p[0x44] = 128 << 16;
        p[0x43] = 100 << 16;
        let mut out = [0; 3840];
        audio.rx_block(&p, 0, 0, 2, &mut out);
        assert!(out.iter().all(|&v| v == 0));
        let mut pcm = [0; 2048];
        let n = ring.pop(&mut pcm);
        assert!(pcm[..n].iter().any(|&v| v != 0));
    }

    /// Doc-trust (Icom Docs d9936528, a static read of the firmware's menu
    /// sourcing, not yet firmware/CI-V traced through this harness): Beep
    /// Level is opcode 0x44 byte 2. 0x42 is AF gain only and must not move
    /// the beep; this is the real bug this test guards (0x42 byte 1 used to
    /// be read as the level by mistake).
    #[test]
    fn beep_level_sources_from_0x44_not_0x42() {
        let ring = std::boxed::Box::leak(std::boxed::Box::new(Ring::<2048>::new()));
        let mut audio = tone();
        audio.set_speaker(ring);
        // Squelch shut so the only speaker content is the beep.
        let mut p = params();
        p[0] &= !0x400;
        p[0x43] = 100 << 16; // beep pitch on, so the level actually matters
        let mut out = [0; 3840];

        // 0x44 byte 2 at 0 (default): no beep energy.
        audio.rx_block(&p, 0, 0, 2, &mut out);
        let mut off = [0; 2048];
        let n_off = ring.pop(&mut off);
        assert!(off[..n_off].iter().all(|&v| v == 0), "0x44=0 should be silent");

        // 0x44 byte 2 at max, 0x42 byte 1 deliberately poisoned with a
        // different value: if the code still read the old opcode this
        // would change the level read back, not just turn it on.
        p[0x44] = 255 << 16;
        p[0x42] |= 1 << 8; // byte 1 of 0x42: garbage if it were (still) a source
        audio.rx_block(&p, 0, 0, 2, &mut out);
        let mut on = [0; 2048];
        let n_on = ring.pop(&mut on);
        assert!(on[..n_on].iter().any(|&v| v != 0), "0x44=255 should be audible");

        // Moving 0x42 byte 1 alone (0x44 held at 0) must stay silent: 0x42
        // is not a beep/tone source at all.
        p[0x44] = 0;
        p[0x42] = (p[0x42] & 0xff) | (200 << 8);
        audio.rx_block(&p, 0, 0, 2, &mut out);
        let mut poisoned = [0; 2048];
        let n_poisoned = ring.pop(&mut poisoned);
        assert!(poisoned[..n_poisoned].iter().all(|&v| v == 0),
            "0x42 byte 1 must not be a beep source");
    }
}

#[cfg(all(test, feature = "pchost"))]
mod host_pcm_tests {
    use super::*;
    #[test]
    fn known_dsp_mix_samples_reach_owned_sink_at_half_the_wire_rate() {
        let ring = std::sync::Arc::new(parts::audio::host::PcmRing::<8>::new());
        let mut audio = Audio::new(Config::SILENT);
        audio.set_host_speaker(ring.clone());
        // The physical speaker is DSP output, not ARM SSIFTDR. Inject at
        // that exact behavioral mix boundary; no fabricated playback route.
        for x in [123i32, -456, 789, -1234, 16000, -16000] {
            for _ in 0..2 { audio.speaker_frame(x * 256, 65536, false, 0, 0, 0); }
        }
        audio.spk.flush();
        let mut out = [0; 8];
        assert_eq!(ring.pop(&mut out), 6);
        assert_eq!(&out[..6], &[123, -456, 789, -1234, 16000, -16000]);
        assert_eq!(SPEAKER_HZ * 2, FRAME_HZ);
    }
}
