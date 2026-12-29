//! FPGA audio peers and the PCM1681 speaker substitute.
//!
//! The evidence map, including unresolved fabric joins, is maintained in
//! notes/ic9700-audio-routing.md. ARM SSIF and the DAC/DV serial links are
//! separate interfaces; the system Nios applies controls, not PCM samples.
//!
//! | SSIF | RX from FPGA | TX to FPGA |
//! |---|---|---|
//! | 0 | DX_AF: MAIN/SUB (I slot assignment), LAN AF | DR_MOD: refused/count only |
//! | 1 | DX_REC: SUB/MAIN (V reported silicon), recorder | unused |
//! | 2 | inactive | inactive |
//! | 3 | DX_IF: SUB,MAIN,SUB,MAIN per 48 kHz sample | DR_PLY: recorder PCM16 stereo at 16 kHz |
//! | 4 | DX_MIC: firmware consumes word 4n+1; no source model | unused |
//! | 5 | DX_FMT: SUB/MAIN in reported silicon; ARM consumer disagrees | unused |
//!
//! SSIF0/1/3/4/5 use external nominal 96 kHz stereo clocks, 24-bit data
//! left justified in 32-bit slots. ARM RX pumps retain PCM16 in 31:16
//! from words 4n/4n+1, skipping the next frame. This proves the 48 kHz
//! consumer rate, not physical repetition on every stream. DX_IF's
//! four-word sample group has separate reported silicon support.
//!
//! Per-receiver RF audio feeds independent SSIF/USB readers. In FM the
//! AF side runs through RecAf (an I fit to reported DX_REC silicon), while
//! DX_FMT runs through FmtLp (an I tone-filter/gain fit). Other modes bypass
//! those fitted sections; exact per-mode DX_AF/REC responses remain U.
//! AF and recorder taps precede speaker volume and squelch in this model.
//!
//! Speaker RX contributions are gated by +738 bits 0/8, with the existing
//! 5 ms ramp. Committed +684/+6c4 bits 25/26 select contributions to DAC
//! outputs A/B; the low byte includes firmware's Phones Level adjustment.
//! Mixing before each output's gain is an I functional interpretation of
//! ARM 200fe040..200fe174 and SYS 01005df0, not a recovered fabric graph.
//! The mono sink follows observed internal relay bits 3/4 and AFOS bit 2;
//! stereo observes DAC A/B before contacts. Physical port-10 words remain
//! refused. Without qualified speaker words the original diagnostic/OHS
//! mono sum and MAIN-left/SUB-right approximation is retained.
//!
//! DR_PLY decodes L,R,L,R,0,0,0,0,0,0,0,0 per 16 kHz sample, held for
//! six serial frames. Reported silicon establishes that it bypasses SQL
//! and follows AF. Both playback channels use MAIN's gain (I: right-channel
//! control and absolute level U), then follow the internal relay sink.
//! Beep frequency/enable, speech requests and their level matrix are
//! identified in the routing note; their sample engines and DR_DVRX are
//! not implemented here. DR_MOD has no route to any speaker or receiver.
//!
//! PCM1681 is hardware strapped: I2S, de-emphasis/mute off, no writable
//! codec gain bus. PCM1802 is also pin controlled. USB IC1531 is PCM2901E;
//! its independent ADC clock is not the FPGA's SSIF frame clock.

use hv_core::pcm::PcmSink;
use parts::audio::{FULL, Ramp, Reader, RfIn, Speaker, Tone, Tones, af_gain_q16};
use parts::rflink::IF_RATE;
use rza1::ssif::SsifPeer;

/// The link's frame rate (the FPGA's word-select clock).
pub const FRAME_HZ: u32 = 96_000;
/// The speaker stream's rate: every second frame.
pub const SPEAKER_HZ: u32 = FRAME_HZ / 2;
/// DX_FMT's sample rate per receiver: Icom's consumer takes one frame of
/// each pair (words 4n, 4n+1), so the model holds each sample two frames.
pub const FMT_HZ: u32 = FRAME_HZ / 2;
/// CI-V mode number for FM, as receiver_words::mode reports cases 11/12.
const CIV_FM: u8 = 5;
// Four DX_IF words (two stereo serial frames) per 48 kHz IF sample.
// The nominal 12 kHz centre remains a model choice.
const _: () = assert!(FRAME_HZ == 2 * IF_RATE);

pub const MAIN: usize = 0;
pub const SUB: usize = 1;

/// SSIF channels with receive audio, and the one that drives the speaker.
const DX_AF: usize = 0;
const DX_REC: usize = 1;
const DX_IF: usize = 3;
const DX_FMT: usize = 5;
/// The CPU's playback output, SSIF3 TX (DR_PLY); SSIF0 TX is DR_MOD.
const DR_PLY: usize = 3;

/// Test sources per receiver, when the live receiver does not stream.
#[derive(Clone, Copy, Debug)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Config {
    /// Up to two tones each, MAIN then SUB.
    pub tones: [[Tone; 2]; 2],
    /// Noise added while a tone plays, Q15 of full scale.
    pub noise: u16,
}

impl Default for Config {
    fn default() -> Self {
        Config { tones: [[Tone::new(1000, 250), Tone::OFF], [Tone::new(1500, 250), Tone::OFF]], noise: 328 }
    }
}

impl Config {
    pub const SILENT: Config = Config { tones: [[Tone::OFF; 2]; 2], noise: 0 };
}

/// One channel's tones and live read positions, with SUB waiting for its slot.
#[derive(Clone, Copy)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
struct Gen {
    tones: [Tones; 2],
    rf: [Reader; 2],
    pending: i32,
}

impl Gen {
    fn new(cfg: &Config, ch: usize) -> Gen {
        let seed = 0x9700 + 2 * ch as u32;
        Gen {
            tones: [Tones::new(cfg.tones[MAIN], FRAME_HZ, seed), Tones::new(cfg.tones[SUB], FRAME_HZ, seed + 1)],
            rf: [Reader::default(); 2],
            pending: 0,
        }
    }
}

#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 6))]
pub struct FpgaAudio {
    #[cfg_attr(feature = "snapshot", snapshot(binding))]
    pub tx: tx_guard::GuestTxObserver,
    #[cfg_attr(feature = "snapshot", snapshot(binding))]
    pub capture: crate::tx_capture::Capture,
    pub usb: crate::usb_codec::Capture,
    usb_gen: Gen,
    usb_frame: u64,
    cfg: Config,
    /// Generators for SSIF0, SSIF1 and SSIF3.
    gens: [Gen; 3],
    /// What the AF consumers read: the demodulator's output, through
    /// `RecAf` when the receiver is in FM.
    rf: [RfIn; 2],
    if_rf: [RfIn; 2],
    /// DX_FMT per receiver: the same demodulator output before `RecAf`,
    /// AF level and gate, at FMT_HZ.
    fmt_rf: [RfIn; 2],
    // Optional explicit MAIN baseband override, at FMT_HZ.
    fmt: RfIn,
    fmt_reader: [Reader; 2],
    fmt_held: [i32; 2],
    fmt_second: bool,
    /// Each receiver's CI-V demodulator number, NO_MODE when unknown.
    demod: [u8; 2],
    /// DX_REC/AF's FM response, per receiver (fitted to silicon; see
    /// `RecAf`). Bypassed outside FM, as the firmware's own filters are.
    speech: [RecAf; 2],
    /// DX_FMT's FM tone-squelch low-pass and gain, per receiver.
    fmt_lp: [FmtLp; 2],
    rtty: [crate::rtty::Receiver; 2],
    if_held: [i32; 2],
    if_second: bool,
    #[cfg_attr(feature = "snapshot", snapshot(binding))]
    if_pos: u32,
    spk: Speaker,
    // Transient (a few ms of samples) and rebuilt by the guest's next DMA
    // block, so it is kept across a restore rather than serialised.
    #[cfg_attr(feature = "snapshot", snapshot(binding))]
    ply: Playback,
    gate: [bool; 2],
    env: [Ramp; 2],
    af: [u8; 2],
    /// Derived from committed speaker words and observed select-1 requests.
    /// Rebuilt by receiver_words::sync_routing; no snapshot schema change.
    #[cfg_attr(feature = "snapshot", snapshot(binding))]
    routing: Option<SpeakerRouting>,

    /// Words given to and taken from the CPU, per SSIF channel.
    pub rx_words: [u64; 6],
    pub tx_words: [u64; 6],
    /// The largest sample the CPU sent (top 16 bits) on SSIF0 and SSIF3.
    pub tx_peak: [i32; 2],
    /// DR_MOD (SSIF0 TX) words that were not zero, and the last word: whether
    /// the modulation feed carries zeros or something else (periph_window).
    pub dr_mod_nonzero: u64,
    pub dr_mod_last: u32,
}

/// Behavioral interpretation of ARM 200fe040..200fe174 / SYS 01005df0.
/// Masks name contributions to DAC A/B; contact timing and fabric gain U.
#[derive(Clone, Copy)]
struct SpeakerRouting {
    masks: [u8; 2],
    levels: [u8; 2],
    /// None before the first select-1 latch; otherwise internal A/B relays.
    internal: Option<u8>,
}

/// Words per DR_PLY sample: six 96 kHz frames of two slots (16 kHz).
const PLY_GROUP: u32 = 12;
/// Speaker frames per DR_PLY sample.
const PLY_HOLD: u8 = (FRAME_HZ / 16_000) as u8;
/// Queued DR_PLY samples, 32 ms; stock's own ring holds 156 (9.75 ms).
const PLY_CAP: usize = 512;

/// DR_PLY samples on their way to the speaker.
pub struct Playback {
    ring: [[i32; 2]; PLY_CAP],
    head: usize,
    len: usize,
    /// Word position within the current twelve-word sample group.
    pos: u32,
    left: i32,
    hold: [i32; 2],
    phase: u8,
    /// Samples decoded, samples dropped on a full queue, and largest |sample|.
    pub samples: u64,
    pub dropped: u64,
    pub peak: i32,
}

impl Playback {
    const fn new() -> Playback {
        Playback { ring: [[0; 2]; PLY_CAP], head: 0, len: 0, pos: 0, left: 0, hold: [0; 2], phase: 0, samples: 0, dropped: 0, peak: 0 }
    }

    /// One SSIF3 TX word, in order. Stock aligns each DMA block to a group.
    fn word(&mut self, w: u32) {
        // The PCM16 sample is the word's top half, as stock writes it.
        let x = ((w as i32) >> 16) << 8;
        match self.pos {
            0 => self.left = x,
            1 => {
                self.peak = self.peak.max((self.left >> 8).abs()).max((x >> 8).abs());
                self.samples += 1;
                if self.len == PLY_CAP {
                    self.dropped += 1;
                } else {
                    self.ring[(self.head + self.len) % PLY_CAP] = [self.left, x];
                    self.len += 1;
                }
            }
            _ => {}
        }
        self.pos = (self.pos + 1) % PLY_GROUP;
    }

    /// The (L, R) contribution for one speaker frame.
    fn frame(&mut self) -> [i32; 2] {
        if self.phase == 0 {
            self.hold = if self.len > 0 {
                let v = self.ring[self.head];
                self.head = (self.head + 1) % PLY_CAP;
                self.len -= 1;
                v
            } else { [0; 2] };
        }
        self.phase = if self.phase + 1 >= PLY_HOLD { 0 } else { self.phase + 1 };
        self.hold
    }

    fn restart(&mut self) {
        self.pos = 0;
    }
}

const NO_MODE: u8 = 255;

/// `f64::sqrt`'s no-libm equivalent, design-time only (`RecAf::design`'s
/// once-per-rate-change 1 kHz magnitude, always near 1 here). Newton's
/// method from `y0 = max(x, 1.0)` is monotonically decreasing and
/// quadratically convergent for any `x > 0`, so a fixed, generous
/// iteration count needs no convergence check.
fn sqrt(x: f64) -> f64 {
    if x <= 0.0 { return 0.0; }
    let mut y = if x > 1.0 { x } else { 1.0 };
    for _ in 0..50 { y = 0.5 * (y + x / y); }
    y
}

/// Round-half-away-from-zero, for the Q-fixed-point conversions below
/// (no libm `round`).
fn round_i32(v: f64) -> i32 {
    (if v < 0.0 { v - 0.5 } else { v + 0.5 }) as i32
}

/// `(sin w, cos w)` for any `w`, with no libm call: halve by `K` until the
/// small-angle series below is exact, then double back up (`sin 2x = 2
/// sin x cos x`, `cos 2x = cos^2 x - sin^2 x`). The old speech high-pass
/// (replaced by [`RecAf`] below) only ever designed one corner near
/// 300 Hz, where the series alone was already exact; `RecAf`'s steep
/// final section sits past 2 kHz, close enough to Nyquist at some rates
/// that the un-reduced series would miss by several dB. `K = 4` holds
/// Q30 accuracy for any `w` in `0..=PI` (checked by brute force against
/// `f64::sin`/`cos` in a host-only test, since the embedded target has
/// neither to check against).
fn sincos(w: f64) -> (f64, f64) {
    const K: u32 = 4;
    let x = w / (1u32 << K) as f64;
    let x2 = x * x;
    let mut s = x * (1.0 - x2 / 6.0 * (1.0 - x2 / 20.0 * (1.0 - x2 / 42.0 * (1.0 - x2 / 72.0))));
    let mut c = 1.0 - x2 / 2.0 * (1.0 - x2 / 12.0 * (1.0 - x2 / 30.0 * (1.0 - x2 / 56.0)));
    for _ in 0..K {
        let (s2, c2) = (2.0 * s * c, c * c - s * s);
        (s, c) = (s2, c2);
    }
    (s, c)
}

/// One second-order section's `(b0,b1,b2,a1,a2)` as exact floats (a0
/// already divided out), before Q30 rounding: the direct-digital-design
/// bilinear transform of `H(s) = (s^2+wz^2) / (s^2+(wp/Q)s+wp^2)` -
/// substitute `s=(z-1)/(z+1)` and use `tan(x/2)^2 = (1-cos x)/(1+cos x)`
/// to replace the usual prewarp's `tan` calls with `cos`/`sin`, which
/// `sincos` supplies without libm. `fz == 0.0` gives the ordinary 2-pole
/// high-pass zero (pinned at DC regardless of `fp`); `fz == rate/2`
/// gives the ordinary 2-pole low-pass zero (pinned at Nyquist); any
/// other `fz` is a Chebyshev-II-style interior null. Normalised to unity
/// gain at Nyquist (`at_nyquist`, the convention an HPF's passband is
/// checked against) or at DC otherwise (an LPF's, and the interior-null
/// sections', convention) - not at the section's own corner, so the
/// result is exact at `fz`/`fp` for any rate, not an approximation valid
/// only near one design rate.
fn section_coeffs(fz: f64, fp: f64, q: f64, rate: u32, at_nyquist: bool) -> [f64; 5] {
    let (_, cz) = sincos(core::f64::consts::TAU * fz / rate as f64);
    let (sp, cp) = sincos(core::f64::consts::TAU * fp / rate as f64);
    let alpha = sp / (2.0 * q);
    let a0 = 1.0 + alpha;
    let (a1, a2) = (-2.0 * cp / a0, (1.0 - alpha) / a0);
    let (b0, b1, b2) = (1.0 / a0, -2.0 * cz / a0, 1.0 / a0);
    let (bsum, asum) = if at_nyquist { (b0 - b1 + b2, 1.0 - a1 + a2) } else { (b0 + b1 + b2, 1.0 + a1 + a2) };
    let g = asum / bsum;
    [b0 * g, b1 * g, b2 * g, a1, a2]
}

/// One section's complex gain at digital angle `w` (as `sincos(w)`),
/// from the exact floats `section_coeffs` returns, for the overall
/// 1 kHz normalisation in [`RecAf::design`]. `e^{-j2w}` comes from the
/// already-computed `e^{-jw}` by the double-angle identity, so this
/// needs no second call to `sincos`.
fn section_gain(c: &[f64; 5], (s, cs): (f64, f64)) -> (f64, f64) {
    let (s2, c2) = (2.0 * s * cs, cs * cs - s * s);
    let num = (c[0] + c[1] * cs + c[2] * c2, -(c[1] * s + c[2] * s2));
    let den = (1.0 + c[3] * cs + c[4] * c2, -(c[3] * s + c[4] * s2));
    let d2 = den.0 * den.0 + den.1 * den.1;
    ((num.0 * den.0 + num.1 * den.1) / d2, (num.1 * den.0 - num.0 * den.1) / d2)
}

/// One second-order section of [`RecAf`]'s cascade: Q30 coefficients on
/// Q12 state, run in integer (no libm at the sample rate; `sincos`
/// above is design-time only).
#[derive(Clone, Copy)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
struct Section {
    /// b0, b1, b2, a1, a2, Q30.
    k: [i32; 5],
    /// x1, x2, y1, y2, Q12.
    s: [i32; 4],
}

impl Section {
    const fn new() -> Section {
        Section { k: [0; 5], s: [0; 4] }
    }

    fn reset(&mut self) {
        self.s = [0; 4];
    }

    fn load(&mut self, c: &[f64; 5]) {
        let q30 = |v: f64| round_i32(v * (1i64 << 30) as f64);
        self.k = [q30(c[0]), q30(c[1]), q30(c[2]), q30(c[3]), q30(c[4])];
        self.reset();
    }

    /// One Q12 sample in, Q12 out (chained into the next section).
    fn push(&mut self, v: i32) -> i32 {
        let k = &self.k;
        let s = &mut self.s;
        let acc = k[0] as i64 * v as i64 + k[1] as i64 * s[0] as i64 + k[2] as i64 * s[1] as i64
            - k[3] as i64 * s[2] as i64 - k[4] as i64 * s[3] as i64;
        let y = ((acc + (1 << 29)) >> 30).clamp(i32::MIN as i64 / 4, i32::MAX as i64 / 4) as i32;
        *s = [v, s[0], y, s[2]];
        y
    }
}

/// DX_REC/AF's FM response: an eight-section cascade fitted to a real
/// IC-9700's silicon DX_REC (notes/ic9700-dxfmt.md, "silicon DX_REC
/// response", 6 Dec 2026): a 6th-order ~250 Hz Butterworth high-pass
/// (three [`Section`]s, same corner, standard order-6 pole Qs), a
/// 2nd-order ~875 Hz Butterworth low-pass as the de-emphasis-like slope
/// above it, and a steep Chebyshev-II-style low-pass (the final four
/// sections, each its own interior zero and pole/Q, fitted together to
/// the measured stopband shape, which plain Butterworth/Chebyshev-I
/// low-passes could not reach within tolerance: the roll-off is not
/// monotonically steepening, it slows between about 2.4 and 3 kHz, the
/// signature of a stopband null there). `gain` is computed fresh each
/// `design` so the cascade's 1 kHz level - the measurement's reference,
/// and the level stock's AF volume/squelch and the old high-pass were
/// already calibrated against - does not move. Replaces the old 300 Hz
/// speech high-pass (I, module docs; two sections, no de-emphasis or
/// low-pass, on Q8 state): that shape could not be made to fit the
/// silicon curve, only approximate its high-pass corner.
#[derive(Clone, Copy)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
struct RecAf {
    rate: u32,
    sections: [Section; 8],
    /// Unity at 1 kHz, Q16.
    gain: i32,
}

impl RecAf {
    /// Order-6 Butterworth high-pass, same corner, standard pole Qs.
    const HPF_Q: [f64; 3] = [0.517_638_090_205_041_5, 0.707_106_781_186_547_5, 1.931_851_652_578_136_8];
    const FC_HP: f64 = 250.392_131;
    /// The de-emphasis-like slope: a plain 2nd-order Butterworth low-pass.
    const FC_SHELF: f64 = 875.273_776_38;
    const Q_SHELF: f64 = 0.707_106_781_186_547_5;
    /// The steep final low-pass's four sections: (zero Hz, pole Hz, pole Q),
    /// fitted together (not a named analytic filter family) to the
    /// measured 2-4 kHz shape, including its stopband null.
    const FINAL: [(f64, f64, f64); 4] = [
        (10_002.798, 5_143.748, 0.522_1),
        (4_022.833, 3_511.840, 1.424_1),
        (2_722.667, 2_584.384, 3.155_1),
        (2_315.031, 2_244.929, 10.584_9),
    ];

    const fn new() -> RecAf {
        RecAf { rate: 0, sections: [Section::new(); 8], gain: 1 << 16 }
    }

    fn reset(&mut self) {
        for s in &mut self.sections { s.reset(); }
    }

    fn design(&mut self, rate: u32) {
        let mut coeffs = [[0.0f64; 5]; 8];
        for (c, &q) in coeffs[..3].iter_mut().zip(&Self::HPF_Q) {
            *c = section_coeffs(0.0, Self::FC_HP, q, rate, true);
        }
        coeffs[3] = section_coeffs(rate as f64 / 2.0, Self::FC_SHELF, Self::Q_SHELF, rate, false);
        for (c, &(fz, fp, q)) in coeffs[4..].iter_mut().zip(&Self::FINAL) {
            *c = section_coeffs(fz, fp, q, rate, false);
        }
        // The cascade's own level at 1 kHz, so `gain` can bring it back
        // to unity: each section above is normalised at its own DC or
        // Nyquist reference, not at 1 kHz, and the compound result is a
        // few dB off unity (never a large swing - that is the point of
        // normalising each section first, rather than only at the end).
        let sw = sincos(core::f64::consts::TAU * 1000.0 / rate as f64);
        let mut h = (1.0, 0.0);
        for c in &coeffs {
            let g = section_gain(c, sw);
            h = (h.0 * g.0 - h.1 * g.1, h.0 * g.1 + h.1 * g.0);
        }
        let mag = sqrt(h.0 * h.0 + h.1 * h.1);
        self.gain = round_i32((1.0 / mag) * (1i64 << 16) as f64);
        for (s, c) in self.sections.iter_mut().zip(&coeffs) { s.load(c); }
        self.rate = rate;
    }

    fn push(&mut self, rate: u32, x: i16) -> i16 {
        if rate != self.rate { self.design(rate); }
        let mut v = i32::from(x) << 12;
        for s in &mut self.sections { v = s.push(v); }
        (((v as i64 * self.gain as i64) + (1 << 27)) >> 28).clamp(-32768, 32767) as i16
    }
}

/// DX_FMT in FM: the discriminator through a 270 Hz low-pass, then x11.
///
/// Why: a real IC-9700's SSIF5 word 1 on a busy DMR channel (OHS LAN
/// capture, 6 Dec 2026, notes/ic9700-dxfmt.md "Silicon spectrum") had 97%
/// of its power below 300 Hz, 3% in 300-1000 Hz, 0.1% in 1-3 kHz, -2.9 dBFS
/// RMS and 31% of samples on the rails. So the FPGA feeds its tone squelch
/// a low-passed, hot signal, not the flat discriminator hv used to send.
/// The filter is a 6th-order Chebyshev type I (1 dB ripple, 270 Hz edge),
/// as three RBJ low-pass sections at the analogue prototype's pole pairs,
/// lowest Q first so no intermediate exceeds the final +1 dB. Butterworth
/// at 300 Hz of order 2..8 left 8-24% in 300-1000 Hz after the clipping;
/// this one leaves 3.2%, and its ripple puts the peak near the measured
/// 240 Hz. DC gain is 1, so DC and CTCSS (67-254 Hz, within +-1 dB) pass;
/// 1 kHz is -90 dB. The x11 gain makes synthetic DMR at +-1944 Hz land at
/// -3.0 dBFS RMS with 30% clipped. Order, edge and gain are fitted (I):
/// the FPGA's real filter and counts-per-Hz are not recovered.
#[derive(Clone, Copy)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
struct FmtLp {
    rate: u32,
    /// b0, b1, b2, a1, a2 per section, Q30.
    k: [[i32; 5]; 3],
    /// x1, x2, y1, y2 per section, Q12.
    s: [[i32; 4]; 3],
}

impl FmtLp {
    /// (f0 Hz, Q) of the Chebyshev I (6th order, 1 dB, 270 Hz) pole pairs.
    const SECTIONS: [(f64, f64); 3] = [
        (95.347_430_541, 0.760_868_874),
        (201.637_691_116, 2.198_018_362),
        (268.745_947_777, 8.003_690_687),
    ];
    /// PCM16 full scale is 6000/11 = 545 Hz deviation after this (module docs).
    pub const GAIN: i32 = 11;

    const fn new() -> FmtLp {
        FmtLp { rate: 0, k: [[0; 5]; 3], s: [[0; 4]; 3] }
    }

    fn reset(&mut self) {
        self.s = [[0; 4]; 3];
    }

    fn design(&mut self, rate: u32) {
        for (k, &(f0, q)) in self.k.iter_mut().zip(Self::SECTIONS.iter()) {
            // Same Taylor series as RecAf's old corners: w <= 0.08 rad for >= 8 kHz.
            let w = 2.0 * core::f64::consts::PI * f0 / rate as f64;
            let w2 = w * w;
            let sin = w * (1.0 - w2 / 6.0 * (1.0 - w2 / 20.0 * (1.0 - w2 / 42.0 * (1.0 - w2 / 72.0))));
            let cos = 1.0 - w2 / 2.0 * (1.0 - w2 / 12.0 * (1.0 - w2 / 30.0 * (1.0 - w2 / 56.0)));
            let alpha = sin / (2.0 * q);
            let a0 = 1.0 + alpha;
            let q30 = |v: f64| {
                let x = v / a0 * (1u64 << 30) as f64;
                (if x < 0.0 { x - 0.5 } else { x + 0.5 }) as i32
            };
            *k = [q30((1.0 - cos) / 2.0), q30(1.0 - cos), q30((1.0 - cos) / 2.0),
                  q30(-2.0 * cos), q30(1.0 - alpha)];
        }
        self.rate = rate;
        self.reset();
    }

    fn push(&mut self, rate: u32, x: i16) -> i16 {
        if rate != self.rate { self.design(rate); }
        // Q12 state: the 269 Hz section's poles sit close to the unit
        // circle, so its rounding noise is amplified several hundred times;
        // four more bits than a plain Q8 design keep that below one output
        // count (RecAf, below, needs the same margin for the same reason).
        let mut v = i32::from(x) << 12;
        for (k, s) in self.k.iter().zip(self.s.iter_mut()) {
            let acc = k[0] as i64 * v as i64 + k[1] as i64 * s[0] as i64 + k[2] as i64 * s[1] as i64
                - k[3] as i64 * s[2] as i64 - k[4] as i64 * s[3] as i64;
            let y = ((acc + (1 << 29)) >> 30).clamp(i32::MIN as i64 / 4, i32::MAX as i64 / 4) as i32;
            *s = [v, s[0], y, s[2]];
            v = y;
        }
        ((v as i64 * Self::GAIN as i64 + (1 << 11)) >> 12).clamp(-32768, 32767) as i16
    }
}

fn gen_index(ch: usize) -> Option<usize> {
    match ch {
        DX_AF => Some(0),
        DX_REC => Some(1),
        DX_IF => Some(2),
        _ => None,
    }
}

impl FpgaAudio {
    pub fn new(cfg: Config) -> FpgaAudio {
        FpgaAudio {
            tx: tx_guard::GuestTxObserver::new(),
            capture: crate::tx_capture::Capture::new(),
            usb: crate::usb_codec::Capture::new(),
            usb_gen: Gen::new(&cfg, DX_REC),
            usb_frame: 0,
            cfg,
            gens: [Gen::new(&cfg, DX_AF), Gen::new(&cfg, DX_REC), Gen::new(&cfg, DX_IF)],
            rf: core::array::from_fn(|_| RfIn::new(FRAME_HZ)),
            if_rf: core::array::from_fn(|_| RfIn::new(IF_RATE)),
            fmt_rf: core::array::from_fn(|_| RfIn::new(FMT_HZ)),
            fmt: RfIn::new(FMT_HZ),
            fmt_reader: [Reader::default(); 2],
            fmt_held: [0; 2],
            fmt_second: false,
            demod: [NO_MODE; 2],
            speech: [RecAf::new(); 2],
            fmt_lp: [FmtLp::new(); 2],
            rtty: core::array::from_fn(|_| crate::rtty::Receiver::new()),
            if_held: [0; 2],
            if_second: false,
            if_pos: 0,
            spk: Speaker::new(),
            ply: Playback::new(),
            gate: [false; 2],
            env: [Ramp::default(); 2],
            af: [0; 2],
            routing: None,
            rx_words: [0; 6],
            tx_words: [0; 6],
            tx_peak: [0; 2],
            dr_mod_nonzero: 0,
            dr_mod_last: 0,
        }
    }

    /// Clock the independent DX_USB substitute from guest time. Neither CPU
    /// SSIF reads nor a stalled host can consume or stall this reader. Catch-up
    /// is bounded to 10 ms; older time is dropped, never replayed in a burst.
    pub fn usb_tick(&mut self, now_ns: u64) {
        let target = now_ns / 1_000_000_000 * u64::from(FRAME_HZ)
            + now_ns % 1_000_000_000 * u64::from(FRAME_HZ) / 1_000_000_000;
        let due = target.saturating_sub(self.usb_frame);
        self.usb_frame = target;
        if !self.usb.listening() { return; }
        let frames = due.min(960);
        self.usb.skip(due - frames);
        let live = [self.rf[MAIN].live(), self.rf[SUB].live()];
        let any_live = live[0] || live[1];
        for rx in 0..2 {
            if live[rx] { self.rf[rx].steer(&mut self.usb_gen.rf[rx], frames + 1); }
        }
        for _ in 0..frames {
            let pcm = core::array::from_fn(|rx| {
                if live[rx] { self.rf[rx].sample(&mut self.usb_gen.rf[rx]) }
                else if !any_live && self.usb_gen.tones[rx].active() {
                    self.usb_gen.tones[rx].next(self.cfg.noise)
                } else { 0 }
            });
            self.usb.frame(pcm);
        }
    }

    /// The test sources, changed while running: phases restart.
    pub fn set_config(&mut self, cfg: Config) {
        self.cfg = cfg;
        self.usb_gen = Gen::new(&cfg, DX_REC);
        self.usb.source_changed();
        for (g, ch) in self.gens.iter_mut().zip([DX_AF, DX_REC, DX_IF]) {
            let rf = g.rf;
            *g = Gen::new(&cfg, ch);
            g.rf = rf;
        }
    }

    pub fn config(&self) -> Config {
        self.cfg
    }

    /// Session-owned PC output of the existing behavioral speaker mix.
    #[cfg(feature = "pchost")]
    pub fn set_host_speaker(&mut self, sink: std::sync::Arc<dyn PcmSink + Send>) {
        self.spk.set_owned_sink(sink);
    }

    /// Where the speaker goes (the host's audio output).
    pub fn set_speaker(&mut self, sink: &'static dyn PcmSink) {
        self.spk.set_sink(sink);
    }

    /// Host DAC A/B observer, before contacts. Stock LAN uses SSIF0/3 instead.
    pub fn set_stream(&mut self, sink: &'static dyn PcmSink) {
        self.spk.set_stream(sink, 2);
    }

    /// Whether anything hears the speaker (the bridge's `listening=`).
    pub fn listening(&self) -> bool {
        self.spk.listening()
    }

    /// The FPGA's audio gate for receiver `rx` (fpga.rs, +0x738).
    pub fn set_gate(&mut self, rx: usize, open: bool) {
        self.gate[rx & 1] = open;
    }

    /// The firmware's AF level for receiver `rx`, 0..255.
    pub fn set_af(&mut self, rx: usize, level: u8) {
        self.af[rx & 1] = level;
    }

    pub fn gate(&self, rx: usize) -> bool {
        self.gate[rx & 1]
    }

    pub fn af(&self, rx: usize) -> u8 {
        self.af[rx & 1]
    }

    /// Receive-model observations only, never an accepted port-10 output.
    /// The packer always sets bit 30; absent speaker words retain the
    /// standalone/OHS approximation until that contract has been supplied.
    pub fn speaker_routing(&mut self, words: Option<[u32; 2]>, select1: Option<u16>) {
        self.routing = words.filter(|w| w.iter().any(|v| v & (1 << 30) != 0)).map(|words| {
            let masks = core::array::from_fn(|bank| {
                let same = ((words[bank] >> 25) & 1) as u8;
                let other = ((words[bank] >> 26) & 1) as u8;
                (same << bank) | (other << (1 - bank))
            });
            SpeakerRouting {
                masks,
                levels: words.map(|w| w as u8),
                internal: select1.map(|w| if w & 4 == 0 { 0 } else { ((w >> 3) & 3) as u8 }),
            }
        });
    }

    #[cfg(feature = "guest-ohs")]
    pub(crate) fn freeze_speaker_levels(&mut self) {
        if let Some(route) = self.routing { self.af = route.levels; }
    }

    /// Preserve the existing explicit emulation ABI's AF ownership after
    /// hand-over, even while physical routing words remain committed.
    #[cfg(feature = "guest-ohs")]
    pub(crate) fn legacy_speaker_levels(&mut self) {
        if let Some(route) = &mut self.routing { route.levels = self.af; }
    }

    /// 48 kHz speaker samples made, and the largest of them.
    /// DR_PLY samples decoded, dropped and their peak (PCM16 units).
    pub fn playback(&self) -> (u64, u64, i32) {
        (self.ply.samples, self.ply.dropped, self.ply.peak)
    }

    pub fn speaker(&self) -> (u64, i32) {
        (self.spk.samples, self.spk.peak)
    }

    pub fn rf_live(&self) -> bool {
        self.rf.iter().any(RfIn::live)
    }

    /// The live receiver's underruns and jumps, for the report.
    pub fn rf_glitches(&self) -> (u32, u32) {
        (self.rf.iter().map(|r| r.underruns).sum(), self.rf.iter().map(|r| r.jumps).sum())
    }

    /// Live receiver audio for MAIN: `pcm` at `rate` Hz, mono.
    pub fn rf_audio(&mut self, rate: u32, pcm: &[i16]) {
        self.rf_audio_for(MAIN, rate, pcm);
    }

    /// Which demodulator receiver `rx` runs (CI-V numbering, as
    /// receiver_words::mode), or None when nothing committed says. Only FM
    /// changes anything here: its AF consumers get `RecAf`.
    pub fn set_rx_mode(&mut self, rx: usize, mode: Option<u8>) {
        if rx >= 2 { return; }
        let mode = mode.unwrap_or(NO_MODE);
        if self.demod[rx] != mode {
            self.demod[rx] = mode;
            self.speech[rx].reset();
            self.fmt_lp[rx].reset();
        }
    }

    pub fn rx_mode(&self, rx: usize) -> Option<u8> {
        self.demod.get(rx).copied().filter(|&m| m != NO_MODE)
    }

    /// Independent MAIN/SUB demodulator output, with a reader per SSIF
    /// channel and receiver. In FM, DX_FMT gets it through `FmtLp` (the
    /// tone-squelch low-pass and gain) and the AF consumers through
    /// `RecAf`; in other modes both get it unchanged, because the RTTY
    /// tuning FFT reads DX_FMT's 2 kHz audio pair.
    pub fn rf_audio_for(&mut self, rx: usize, rate: u32, pcm: &[i16]) {
        if rx >= 2 { return; }
        if !self.rf[rx].live() { self.speech[rx].reset(); }
        if !self.fmt_rf[rx].live() { self.fmt_lp[rx].reset(); }
        let fm = self.demod[rx] == CIV_FM;
        let (mut restart, mut fmt_restart) = (false, false);
        let mut af = [0i16; 256];
        let mut tone = [0i16; 256];
        for chunk in pcm.chunks(af.len()) {
            let af = &mut af[..chunk.len()];
            let tone = &mut tone[..chunk.len()];
            if fm {
                for (out, &x) in af.iter_mut().zip(chunk) { *out = self.speech[rx].push(rate, x); }
                for (out, &x) in tone.iter_mut().zip(chunk) { *out = self.fmt_lp[rx].push(rate, x); }
            } else {
                af.copy_from_slice(chunk);
                tone.copy_from_slice(chunk);
            }
            restart |= self.rf[rx].push(rate, af);
            // Rates above FMT_HZ are refused here and leave DX_FMT silent;
            // the shared Chain's audio rate is at most 25 kHz.
            fmt_restart |= self.fmt_rf[rx].push(rate, tone);
        }
        if fmt_restart && !(rx == MAIN && self.fmt.live()) {
            self.fmt_reader[rx] = Reader::default();
        }
        if restart {
            self.rtty[rx].reset();
            self.usb_gen.rf[rx] = Reader::default();
            self.usb.source_changed();
            for g in &mut self.gens {
                g.rf[rx] = Reader::default();
            }
        }
    }

    /// Continuous DX_IF, independent of AF level, squelch and LAN selection.
    /// No I/Q source means silence; AF test tones are never passed as IF.
    pub fn rf_if_for(&mut self, rx: usize, pcm: &[i16]) {
        if rx >= 2 { return; }
        if self.if_rf[rx].push(IF_RATE, pcm) {
            self.gens[2].rf[rx] = Reader::default();
        }
    }

    /// Explicit MAIN baseband override for receive experiments, at most
    /// FMT_HZ. Ordinary receivers supply DX_FMT from `rf_audio_for`.
    pub fn fmt_audio(&mut self, rate: u32, pcm: &[i16]) {
        if self.fmt.push(rate, pcm) { self.fmt_reader[MAIN] = Reader::default(); }
    }

    pub fn rf_off(&mut self) {
        self.fmt.off();
        for rx in 0..2 { self.rf_off_for(rx); }
    }

    pub fn rf_off_for(&mut self, rx: usize) {
        if rx >= 2 { return; }
        if rx == MAIN { self.fmt.off(); }
        self.fmt_reader[rx] = Reader::default();
        self.fmt_rf[rx].off();
        self.fmt_held[rx] = 0;
        self.speech[rx].reset();
        self.fmt_lp[rx].reset();
        self.rtty[rx].reset();
        self.usb_gen.rf[rx] = Reader::default();
        self.usb.source_changed();
        self.rf[rx].off();
        self.if_rf[rx].off();
        self.if_held[rx] = 0;
    }

    fn rx(&mut self, ch: usize, slot: u32, slots: u32, out: &mut [u32]) {
        self.rx_words[ch] += out.len() as u64;
        if ch == DX_FMT {
            self.rx_fmt(slot, slots, out);
            return;
        }
        if ch == DX_IF {
            self.rx_if(slot, slots, out);
            return;
        }
        let Some(gi) = gen_index(ch) else {
            out.fill(0);
            return;
        };
        let live = [self.rf[MAIN].live(), self.rf[SUB].live()];
        let any_live = live[MAIN] || live[SUB];
        for rx in 0..2 {
            if live[rx] {
                let frames = (out.len() as u64 + slots as u64 - 1) / slots.max(1) as u64 + 1;
                self.rf[rx].steer(&mut self.gens[gi].rf[rx], frames);
            }
        }
        let speaker = ch == DX_REC && self.spk.listening();
        let gain = [af_gain_q16(self.af[MAIN]), af_gain_q16(self.af[SUB])];
        let noise = self.cfg.noise;
        let mut k = slot;
        for w in out.iter_mut() {
            let x = match k {
                0 => {
                    let g = &mut self.gens[gi];
                    let main = if live[MAIN] {
                        self.rf[MAIN].sample(&mut g.rf[MAIN])
                    } else if !any_live && g.tones[MAIN].active() {
                        g.tones[MAIN].next(noise)
                    } else {
                        0
                    };
                    let sub = if live[SUB] {
                        self.rf[SUB].sample(&mut g.rf[SUB])
                    } else if !any_live && g.tones[SUB].active() { g.tones[SUB].next(noise) } else { 0 };
                    let (main, sub) = (main.clamp(-FULL, FULL), sub.clamp(-FULL, FULL));
                    // DX_REC carries MAIN in the odd word (slot 1): a real
                    // IC-9700 with SUB off had data only there (module docs).
                    let (now, later) = if ch == DX_REC { (sub, main) } else { (main, sub) };
                    g.pending = later;
                    if speaker {
                        self.speaker_frame(main, sub, gain);
                    }
                    now
                }
                1 => self.gens[gi].pending,
                _ => 0,
            };
            *w = (x << 8) as u32;
            k = if k + 1 >= slots { 0 } else { k + 1 };
        }
        if speaker {
            self.spk.flush();
        }
    }

    /// The FPGA's receive hard-decision wires; ARM still owns UART/Baudot.
    pub fn rtd(&mut self, rx: usize, mode: Option<u8>, now_ns: u64) -> bool {
        if rx >= 2 { return true; }
        self.rtty[rx].read(&mut self.rf[rx], mode, now_ns)
    }

    /// FPGA reconfiguration discards receive decisions, even if the same
    /// mode is restored before the next CPLD poll. The RF source stays live.
    pub fn reset_rtd(&mut self) {
        for receiver in &mut self.rtty { receiver.reset(); }
    }

    /// MAIN in word 1, SUB in word 0, each 48 kHz sample held for two
    /// frames like DX_IF. An idle receiver's word is zero. Silicon (OHS
    /// per-word diagnostic, 3 boots, 6 Dec 2026, frame-aligned DMA): word 1
    /// -3 dBFS on a busy DMR channel, word 0 silent with SUB off. This
    /// replaces the earlier word-0 layout read from Icom's consumer
    /// (`200e7654`), which takes word 0 as MAIN under its own DMA set-up;
    /// why the two disagree is open (notes/ic9700-dxfmt.md).
    fn rx_fmt(&mut self, slot: u32, slots: u32, out: &mut [u32]) {
        let frames = (out.len() as u64).div_ceil(slots.max(1) as u64);
        let samples = frames.div_ceil(2) + 1;
        for rx in 0..2 {
            let source = if rx == MAIN && self.fmt.live() { &mut self.fmt } else { &mut self.fmt_rf[rx] };
            if source.live() { source.steer(&mut self.fmt_reader[rx], samples); }
        }
        let mut k = slot;
        for word in out {
            if k == 0 {
                if !self.fmt_second {
                    for rx in 0..2 {
                        let source = if rx == MAIN && self.fmt.live() { &self.fmt } else { &self.fmt_rf[rx] };
                        self.fmt_held[rx] = if source.live() {
                            source.sample(&mut self.fmt_reader[rx]).clamp(-FULL, FULL)
                        } else { 0 };
                    }
                }
                self.fmt_second = !self.fmt_second;
            }
            *word = if k < 2 { (self.fmt_held[1 - k as usize] << 8) as u32 } else { 0 };
            k = if k + 1 >= slots { 0 } else { k + 1 };
        }
    }

    // Explicit four-word groups, independent of DMA burst/slot boundaries.
    fn rx_if(&mut self, _slot: u32, _slots: u32, out: &mut [u32]) {
        let samples = (out.len() as u64).div_ceil(4) + 1;
        for rx in 0..2 {
            if self.if_rf[rx].live() {
                self.if_rf[rx].steer(&mut self.gens[2].rf[rx], samples);
            }
        }
        for w in out {
            if !self.if_second {
                for rx in 0..2 {
                    self.if_held[rx] = if self.if_rf[rx].live() {
                        self.if_rf[rx].sample_exact(&mut self.gens[2].rf[rx])
                    } else { 0 };
                }
                self.if_second = true;
            }
            *w = (self.if_held[1 - (self.if_pos & 1) as usize] << 8) as u32;
            self.if_pos = (self.if_pos + 1) & 3;
            if self.if_pos == 0 { self.if_second = false; }
        }
    }

    /// One 96 kHz frame of the speaker: both receivers, each gated and at
    /// its own AF gain.
    #[inline]
    fn speaker_frame(&mut self, main: i32, sub: i32, gain: [i32; 2]) {
        let em = self.env[MAIN].step(self.gate[MAIN], FRAME_HZ) as i64;
        let es = self.env[SUB].step(self.gate[SUB], FRAME_HZ) as i64;
        let received = [(main as i64 * em) >> 16, (sub as i64 * es) >> 16];
        let (m, s) = if let Some(route) = self.routing {
            let output = |bank: usize| {
                let sum: i64 = (0..2).filter(|&rx| route.masks[bank] & (1 << rx) != 0)
                    .map(|rx| received[rx]).sum();
                (sum * af_gain_q16(route.levels[bank]) as i64) >> 16
            };
            (output(0), output(1))
        } else {
            ((received[MAIN] * gain[MAIN] as i64) >> 16,
             (received[SUB] * gain[SUB] as i64) >> 16)
        };
        // DR_PLY, per a real radio on 6 Dec (a 1 kHz bench tone from the hand-over software): the
        // AF knob scales it, and it stays with squelch closed. So it joins
        // after the squelch gate but before AF volume; MAIN's AF gain is
        // used for both channels (I: which knob scales R is unmeasured).
        // Its absolute level in the fabric is still unmeasured.
        let [pl, pr] = self.ply.frame();
        let playback_gain = self.routing.map_or(gain[MAIN], |r| af_gain_q16(r.levels[MAIN])) as i64;
        let (pl, pr) = ((pl as i64 * playback_gain) >> 16, (pr as i64 * playback_gain) >> 16);
        let full = FULL as i64;
        let mono = match self.routing.and_then(|r| r.internal) {
            Some(mask) => (if mask & 1 != 0 { m + pl } else { 0 })
                + (if mask & 2 != 0 { s + pr } else { 0 }),
            None => m + s + (pl + pr) / 2,
        };
        self.spk.frame_stereo(
            mono.clamp(-full, full) as i32,
            (m + pl).clamp(-full, full) as i32,
            (s + pr).clamp(-full, full) as i32,
        );
    }

    /// DR_PLY only. Kept outside `tx`, the DR_MOD sink, so that sink keeps
    /// no route to the speaker (tools/tx_egress_audit.py checks it).
    fn playback_words(&mut self, ch: usize, words: &[u32]) {
        if ch != DR_PLY { return; }
        for &w in words { self.ply.word(w); }
    }

    fn tx(&mut self, ch: usize, slot: u32, slots: u32, words: &[u32]) {
        #[cfg(feature = "tx-path")]
        if ch == 0 { crate::tx_path::samples(slot, slots, words); }
        self.tx_words[ch] += words.len() as u64;
        if ch == 0 {
            for &w in words { self.dr_mod_nonzero += (w != 0) as u64; }
            if let Some(&w) = words.last() { self.dr_mod_last = w; }
            // The modulation words are consumed into the TX capture below and
            // counted here. The emulator has no modulator or RF, so nothing is
            // refused; this sink still keeps no route to the speaker.
            self.tx.observe(tx_guard::GuestTxKind::DrMod, words.len().min(u32::MAX as usize) as u32);
        }
        let p = match ch {
            0 => 0,
            3 => 1,
            _ => return,
        };
        let mut k = slot;
        for &w in words {
            if ch == 0 { self.capture.word(k, w); }
            if k < 2 {
                self.tx_peak[p] = self.tx_peak[p].max(((w as i32) >> 16).abs());
            }
            k = if k + 1 >= slots { 0 } else { k + 1 };
        }
    }
}

impl SsifPeer for FpgaAudio {
    fn rx_start(&mut self, ch: usize, phase: u32) {
        if ch == DX_IF {
            self.if_pos = phase & 3;
            self.if_second = false;
        }
    }
    fn tx_enable(&mut self, ch: usize, restarting: bool) {
        if ch == 0 {
            // SSIF0 TX-enable applies (it restarts the capture slots); the
            // emulator has no RF, so it is counted, not refused.
            self.tx.observe(tx_guard::GuestTxKind::Ssif0Enable, 1);
            if restarting { self.capture.restart_slots(); }
        }
        if ch == DR_PLY && restarting { self.ply.restart(); }
    }
    fn rx_word(&mut self, ch: usize, slot: u32) -> u32 {
        let mut w = [0];
        self.rx(ch, slot, 2, &mut w);
        w[0]
    }
    fn tx_word(&mut self, ch: usize, slot: u32, word: u32) {
        self.playback_words(ch, &[word]);
        self.tx(ch, slot, 2, &[word]);
    }
    fn rx_block(&mut self, ch: usize, slot: u32, slots: u32, out: &mut [u32]) {
        self.rx(ch, slot, slots, out);
    }
    fn tx_block(&mut self, ch: usize, slot: u32, slots: u32, words: &[u32]) {
        self.playback_words(ch, words);
        self.tx(ch, slot, slots, words);
    }
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;
    use hv_core::pcm::Ring;
    use std::vec::Vec;

    #[test]
    fn dx_if_rx_rmw_does_not_restart_dr_ply_group() {
        use hv_core::mmio::{Ctx, Device};
        use rza1::{map, ssif::{Ssif, SSICR_TEN, SSICR_REN}};
        let mut s = Ssif::new(FRAME_HZ);
        let mut a = FpgaAudio::new(Config::SILENT);
        let ctx = Ctx { now_ns: 0 };
        let ss = 3 * map::SSIF_STRIDE;
        s.port(&mut a).write(&ctx, ss, 4, SSICR_TEN);
        s.port(&mut a).write_many(&ctx, ss + 0x18, 4, &[1000 << 16; 5]);
        assert_eq!(a.ply.pos, 5);
        s.port(&mut a).write(&ctx, ss, 4, SSICR_TEN | SSICR_REN);
        s.port(&mut a).write(&ctx, ss + 0x10, 4, 0xcd);
        s.port(&mut a).write(&ctx, ss + 0x10, 4, 0xcc);
        assert_eq!(a.ply.pos, 5, "RX changes keep the TX decoder's word phase");
        s.port(&mut a).write_many(&ctx, ss + 0x18, 4, &[0; 7]);
        assert_eq!(a.ply.pos, 0);
        assert_eq!(a.ply.samples, 1);
        assert_eq!(a.tx_words[0], 0);
    }

    /// Zero crossings a second: twice the frequency.
    fn hz(x: &[i32], rate: u32) -> f64 {
        let zc = x.windows(2).filter(|w| (w[0] < 0) != (w[1] < 0)).count();
        zc as f64 * rate as f64 / x.len() as f64 / 2.0
    }

    /// `sincos`'s no-libm approximation against the host's own `f64::sin`/
    /// `cos`, over the full range any of `RecAf`'s sections' `fz`/`fp` can
    /// reach (`0..=PI`): nothing in this module can check that on the
    /// embedded target, which has neither to compare against.
    #[test]
    fn sincos_matches_libm_over_the_full_range() {
        let mut max_err = 0.0f64;
        let mut w = 0.0;
        while w <= core::f64::consts::PI {
            let (s, c) = sincos(w);
            max_err = max_err.max((s - w.sin()).abs()).max((c - w.cos()).abs());
            w += core::f64::consts::PI / 10_000.0;
        }
        assert!(max_err < 1e-9, "sincos max error over 0..=PI: {max_err:e}");
    }

    /// `RecAf` against the silicon measurement it was fitted to
    /// (notes/ic9700-dxfmt.md, "silicon DX_REC response": a Pluto FM tone
    /// sweep at 1.5 kHz deviation, DX_REC captured over LAN, 6 Dec 2026).
    /// Each point within about +-2 dB from 200 Hz to 3 kHz, and the two
    /// steep roll-offs (100 Hz, 4 kHz) within about +-5 dB, as the design
    /// target asked (module docs, `RecAf`).
    #[test]
    fn rec_af_fits_the_silicon_dx_rec_measurement() {
        const POINTS: [(f64, f64, f64); 11] = [
            (100., -43.1, 5.0), (200., -9.0, 2.0), (300., 2.9, 2.0), (500., 5.2, 2.0),
            (800., 1.7, 2.0), (1000., 0.0, 2.0), (1500., -4.8, 2.0), (2000., -9.0, 2.0),
            (2400., -26.7, 2.0), (3000., -30.7, 2.0), (4000., -64.3, 5.0),
        ];
        // The Chain's demodulator runs at up to 25 kHz (module docs); 24 kHz
        // is a common case (e.g. a 48 kHz IQ source halved once).
        const RATE: u32 = 24_000;

        // A settled, Hann-windowed single-bin magnitude of `hz` through a
        // fresh `RecAf`, run long enough (1 s past the window start) for
        // even the slowest section (the ~95 Hz HPF pole) to have settled.
        fn level(hz: f64) -> f64 {
            let n = RATE as usize * 2;
            let settle = n / 2;
            let mut af = RecAf::new();
            let (mut re, mut im, mut w_sum) = (0f64, 0f64, 0f64);
            for i in 0..n {
                let t = i as f64 / RATE as f64;
                let x = (3000.0 * (std::f64::consts::TAU * hz * t).sin()) as i16;
                let y = af.push(RATE, x);
                if i >= settle {
                    let k = (i - settle) as f64;
                    let m = (n - settle) as f64;
                    let win = 0.5 - 0.5 * (std::f64::consts::TAU * k / m).cos();
                    let p = std::f64::consts::TAU * hz * t;
                    re += win * y as f64 * p.cos();
                    im += win * y as f64 * p.sin();
                    w_sum += win;
                }
            }
            2.0 * (re * re + im * im).sqrt() / w_sum
        }

        let ref_1k = level(1000.0);
        for &(f, want_db, tol) in &POINTS {
            let got_db = 20.0 * (level(f) / ref_1k).log10();
            assert!((got_db - want_db).abs() <= tol,
                    "{f} Hz: got {got_db:.2} dB, want {want_db} +-{tol} dB");
        }
    }

    fn read(a: &mut FpgaAudio, ch: usize, frames: usize) -> (Vec<i32>, Vec<i32>) {
        let (mut l, mut r) = (Vec::new(), Vec::new());
        // In 72-frame blocks, as the DMA moves them (144 words).
        for _ in 0..frames / 72 {
            let mut w = [0u32; 144];
            a.rx_block(ch, 0, 2, &mut w);
            for f in w.chunks(2) {
                l.push((f[0] as i32) >> 8);
                r.push((f[1] as i32) >> 8);
            }
        }
        (l, r)
    }

    #[test]
    fn main_on_l_of_dx_af_and_on_r_of_dx_rec() {
        let mut a = FpgaAudio::new(Config { noise: 0, ..Config::default() });
        for ch in [0, 1] {
            let (l, r) = read(&mut a, ch, 9600);
            // DX_REC: MAIN in the odd word, as on a real IC-9700.
            let (main, sub) = if ch == 1 { (r, l) } else { (l, r) };
            assert!((hz(&main, FRAME_HZ) - 1000.0).abs() < 15.0, "SSIF{ch} MAIN {}", hz(&main, FRAME_HZ));
            assert!((hz(&sub, FRAME_HZ) - 1500.0).abs() < 15.0, "SSIF{ch} SUB {}", hz(&sub, FRAME_HZ));
            let peak = main.iter().map(|x| x.abs()).max().unwrap();
            assert!((peak - FULL / 4).abs() < FULL / 100, "a quarter of full scale: {peak}");
        }
        for ch in [2, 3, 4, 5] {
            let (l, r) = read(&mut a, ch, 720);
            assert!(l.iter().chain(&r).all(|&x| x == 0), "SSIF{ch} silent");
        }
        assert_eq!(a.rx_words[1], 9600 / 72 * 144);
    }

    #[test]
    fn speaker_af_and_gate_do_not_scale_direct_record_or_lan_taps() {
        let cfg = Config { noise: 0, ..Config::default() };
        let mut quiet = FpgaAudio::new(cfg);
        let mut loud = FpgaAudio::new(cfg);
        for rx in [MAIN, SUB] {
            quiet.set_af(rx, 0);
            quiet.set_gate(rx, false);
            loud.set_af(rx, 255);
            loud.set_gate(rx, true);
        }
        for ch in [DX_AF, DX_REC] {
            let a = read(&mut quiet, ch, 960);
            let b = read(&mut loud, ch, 960);
            assert_eq!(a, b, "SSIF{ch} is upstream of the speaker gain and DAC");
            assert!(a.0.iter().chain(&a.1).any(|&x| x != 0));
        }
    }

    #[test]
    fn measured_ssif_slots_keep_an_unfed_even_or_odd_word_zero() {
        let pcm: Vec<i16> = (0..6000).map(|n| 1000 + n).collect();
        for ch in [DX_REC, DX_IF, DX_FMT] {
            let mut a = FpgaAudio::new(Config::SILENT);
            match ch {
                DX_REC => a.rf_audio_for(MAIN, FRAME_HZ, &pcm),
                DX_IF => a.rf_if_for(MAIN, &pcm),
                _ => a.fmt_audio(FMT_HZ, &pcm),
            }
            let mut words = [0; 144];
            // Cross both slot and frame boundaries, as direct reads and DMA do.
            a.rx_block(ch, 0, 2, &mut words[..1]);
            a.rx_block(ch, 1, 2, &mut words[1..4]);
            a.rx_block(ch, 0, 2, &mut words[4..]);
            let data_slot = 1;
            assert!(words.chunks_exact(2).all(|w| w[1 - data_slot] == 0), "SSIF{ch} unused slot");
            assert!(words.chunks_exact(2).any(|w| w[data_slot] != 0), "SSIF{ch} receive slot");
            assert!(words.iter().all(|w| w & 0xff == 0), "24-bit data left justified");
            if ch == DX_IF { assert!(words.iter().all(|w| w & 0xffff == 0), "PCM16 IF source"); }
            assert_eq!(a.speaker(), (0, 0), "raw receive data alone never drives the speaker");
            assert_eq!(a.tx_words, [0; 6]);
            a.rf_off();
            a.rx_block(ch, 0, 2, &mut words);
            assert_eq!(words, [0; 144]);
        }
    }

    #[test]
    fn dx_if_repeats_samples_across_frames_and_survives_split_slots() {
        let mut a = FpgaAudio::new(Config::default());
        let pcm: Vec<i16> = (0..6000).map(|n| (n % 500) - 250).collect();
        a.rf_if_for(MAIN, &pcm);
        let mut whole = [0; 12];
        a.rx_block(3, 0, 2, &mut whole);
        for pair in whole.chunks_exact(4) {
            assert_eq!(pair[1], pair[3], "MAIN in the odd word, held for two frames");
            assert_eq!((pair[0], pair[2]), (0, 0));
            assert_eq!(pair[1] & 0xffff, 0, "PCM16 in 24-bit left-justified slots");
        }
        assert!(whole.iter().any(|&w| w != 0));
        // A split before MAIN's odd slot, then another odd-slot boundary.
        let mut split = FpgaAudio::new(Config::SILENT);
        split.rf_if_for(MAIN, &pcm);
        let mut words = [0; 12];
        split.rx_block(3, 0, 2, &mut words[..1]);
        split.rx_block(3, 1, 2, &mut words[1..3]);
        split.rx_block(3, 1, 2, &mut words[3..]);
        assert_eq!(words, whole);
        split.rf_off_for(MAIN);
        split.rx_block(3, 0, 2, &mut words);
        assert_eq!(words, [0; 12]);
        split.rf_if_for(SUB, &pcm);
        split.rx_block(3, 0, 2, &mut words);
        assert!(words.chunks_exact(2).all(|w| w[1] == 0), "SUB in the even word");
        assert!(words.chunks_exact(2).any(|w| w[0] != 0));
    }

    /// A block may start on R (a DMA burst cut mid-frame): the odd word
    /// (DX_REC's MAIN) still follows its own frame's even word.
    #[test]
    fn a_block_starting_on_r() {
        let cfg = Config { tones: [[Tone::new(1500, 250), Tone::OFF], [Tone::OFF; 2]], noise: 0 };
        let mut whole = FpgaAudio::new(cfg);
        let mut want = [0u32; 4];
        whole.rx_block(1, 0, 2, &mut want);
        let mut a = FpgaAudio::new(cfg);
        let mut w = [0u32; 3];
        a.rx_block(1, 0, 2, &mut w);
        let mut v = [0u32; 1];
        a.rx_block(1, 1, 2, &mut v);
        assert_eq!(w, want[..3], "SUB silent in L, MAIN in R");
        assert_eq!(v[0], want[3], "the second frame's odd word, held from its L slot");
        assert_ne!(v[0], 0);
    }

    #[test]
    fn the_speaker_follows_each_gate_and_af_level() {
        static RING: Ring<65536> = Ring::new();
        let mut a = FpgaAudio::new(Config { noise: 0, ..Config::default() });
        a.set_speaker(&RING);
        let take = |a: &mut FpgaAudio, frames: usize| -> Vec<i32> {
            read(a, 1, frames);
            let mut v = std::vec![0i16; RING.len()];
            let n = RING.pop(&mut v);
            v[..n].iter().map(|&s| s as i32).collect()
        };
        let shut = take(&mut a, 4800);
        assert!(shut.iter().all(|&s| s == 0), "both gates shut");

        a.set_gate(MAIN, true);
        a.set_af(MAIN, 255);
        let s = take(&mut a, 9600 * 2);
        let tail = &s[2400..];
        assert!((hz(tail, SPEAKER_HZ) - 1000.0).abs() < 15.0, "MAIN's tone: {}", hz(tail, SPEAKER_HZ));
        let peak = tail.iter().map(|x| x.abs()).max().unwrap();
        assert!((peak - 8192).abs() < 200, "a quarter of full scale at full AF: {peak}");

        a.set_af(MAIN, 128);
        let s = take(&mut a, 9600);
        let peak = s[2400..].iter().map(|x| x.abs()).max().unwrap();
        assert!((peak - 2064).abs() < 100, "the squared taper at half way: {peak}");

        a.set_gate(MAIN, false);
        a.set_gate(SUB, true);
        a.set_af(SUB, 255);
        let s = take(&mut a, 9600 * 2);
        let tail = &s[2400..];
        assert!((hz(tail, SPEAKER_HZ) - 1500.0).abs() < 15.0, "SUB's tone alone: {}", hz(tail, SPEAKER_HZ));

        a.set_af(SUB, 0);
        let s = take(&mut a, 9600);
        assert!(s[2400..].iter().all(|&x| x == 0), "SUB's AF at 0");
        assert!(a.speaker().0 > 0);
    }

    #[test]
    fn network_speaker_has_main_left_sub_right_and_firmware_controls() {
        static NET: Ring<32768> = Ring::new();
        let mut a = FpgaAudio::new(Config { noise: 0, ..Config::default() });
        a.set_stream(&NET);
        a.set_gate(MAIN, true); a.set_gate(SUB, true);
        a.set_af(MAIN, 255); a.set_af(SUB, 128);
        read(&mut a, DX_REC, 19200);
        let mut pcm = std::vec![0; NET.len()]; NET.pop(&mut pcm);
        let l: Vec<i32> = pcm[9600..].chunks_exact(2).map(|v| v[0] as i32).collect();
        let r: Vec<i32> = pcm[9600..].chunks_exact(2).map(|v| v[1] as i32).collect();
        assert!((hz(&l, SPEAKER_HZ) - 1000.0).abs() < 20.0);
        assert!((hz(&r, SPEAKER_HZ) - 1500.0).abs() < 20.0);
        assert!((l.iter().map(|v| v.abs()).max().unwrap() - 8192).abs() < 200);
        assert!((r.iter().map(|v| v.abs()).max().unwrap() - 2064).abs() < 100);
        a.set_gate(MAIN, false); a.set_af(SUB, 0); read(&mut a, DX_REC, 9600);
        let mut pcm = std::vec![0; NET.len()]; NET.pop(&mut pcm);
        assert!(pcm[2400..].iter().all(|&v| v == 0));
    }

    #[test]
    fn the_live_receiver_takes_main_and_quietens_sub() {
        static RING: Ring<65536> = Ring::new();
        let mut a = FpgaAudio::new(Config { noise: 0, ..Config::default() });
        a.set_speaker(&RING);
        a.set_gate(MAIN, true);
        a.set_gate(SUB, true);
        a.set_af(MAIN, 255);
        a.set_af(SUB, 255);
        // 700 Hz at 12 kHz, a KiwiSDR's rate, pushed as it would arrive
        // while the link reads it.
        let mut n = 0usize;
        let mut l = Vec::new();
        let mut r = Vec::new();
        for _ in 0..200 {
            let pcm: Vec<i16> = (0..120)
                .map(|i| (12000.0 * (2.0 * std::f64::consts::PI * 700.0 * (n + i) as f64 / 12_000.0).sin()) as i16)
                .collect();
            n += 120;
            a.rf_audio(12_000, &pcm);
            let (bl, br) = read(&mut a, 1, 960);
            l.extend(bl);
            r.extend(br);
        }
        // DX_REC: MAIN in the odd word (R).
        let tail = &r[r.len() - 48_000..];
        assert!((hz(tail, FRAME_HZ) - 700.0).abs() < 10.0, "MAIN is the receiver: {}", hz(tail, FRAME_HZ));
        assert!(l[l.len() - 48_000..].iter().all(|&x| x == 0), "SUB silent while live");
        let mut v = std::vec![0i16; RING.len()];
        let got = RING.pop(&mut v);
        let s: Vec<i32> = v[got - 24_000..got].iter().map(|&x| x as i32).collect();
        assert!((hz(&s, SPEAKER_HZ) - 700.0).abs() < 10.0, "and the speaker hears it");
        a.rf_off();
        let (l, r) = read(&mut a, 1, 9600);
        assert!((hz(&r, FRAME_HZ) - 1000.0).abs() < 15.0 && (hz(&l, FRAME_HZ) - 1500.0).abs() < 15.0, "back to the tones");
        assert_eq!(a.rf_glitches(), (0, 0));
    }

    /// One DMA block (12 samples, 144 words) of DR_PLY as E1.50's SSIF3
    /// handler 0x200e73d4 lays it out: L, R, L, R, then eight zero words.
    fn ply_block(samples: &[(i16, i16)]) -> Vec<u32> {
        let mut w = Vec::new();
        for &(l, r) in samples {
            let (l, r) = ((l as u16 as u32) << 16, (r as u16 as u32) << 16);
            w.extend([l, r, l, r]);
            w.extend([0; 8]);
        }
        w
    }

    fn tone(n: usize, hz: f64, amp: f64) -> i16 {
        (amp * (2.0 * core::f64::consts::PI * hz * n as f64 / 16_000.0).sin()) as i16
    }

    #[test]
    fn dr_ply_follows_mains_af_knob_down_to_silence() {
        static RING: Ring<65536> = Ring::new();
        let mut a = FpgaAudio::new(Config::SILENT);
        a.set_speaker(&RING);
        for rx in [MAIN, SUB] {
            a.set_gate(rx, true);
            a.set_af(rx, 0);
        }
        a.tx_enable(3, false);
        let mut n = 0;
        for _ in 0..200 {
            let block: Vec<(i16, i16)> = (0..12).map(|_| { let x = tone(n, 800.0, 16_000.0); n += 1; (x, x) }).collect();
            a.tx_block(3, 0, 2, &ply_block(&block));
            let mut w = [0u32; 144];
            a.rx_block(DX_REC, 0, 2, &mut w);
        }
        let mut v = std::vec![0i16; RING.len()];
        let got = RING.pop(&mut v);
        assert!(got > 0);
        assert!(v[..got].iter().all(|&x| x == 0), "AF at 0 silences DR_PLY too");
    }

    #[test]
    fn dr_ply_reaches_the_speaker_and_never_the_modulation_capture() {
        static RING: Ring<65536> = Ring::new();
        let mut a = FpgaAudio::new(Config::SILENT);
        a.set_speaker(&RING);
        // Squelch closed on both receivers and SUB's AF at 0: DR_PLY still
        // plays, at MAIN's AF level, as on the radio.
        for rx in [MAIN, SUB] {
            a.set_gate(rx, false);
        }
        a.set_af(MAIN, 255);
        a.set_af(SUB, 0);
        let full = af_gain_q16(255) as i64;
        a.tx_enable(3, false);
        // 0.5 s of an 800 Hz tone, interleaved with the DX_REC reads that
        // clock the speaker: 12 DR_PLY samples per 72 frames, as stock.
        let mut n = 0;
        for _ in 0..666 {
            let block: Vec<(i16, i16)> = (0..12).map(|_| { let x = tone(n, 800.0, 16_000.0); n += 1; (x, x) }).collect();
            a.tx_block(3, 0, 2, &ply_block(&block));
            let mut w = [0u32; 144];
            a.rx_block(DX_REC, 0, 2, &mut w);
        }
        let mut v = std::vec![0i16; RING.len()];
        let got = RING.pop(&mut v);
        let s: Vec<i32> = v[got / 2..got].iter().map(|&x| x as i32).collect();
        assert!((hz(&s, SPEAKER_HZ) - 800.0).abs() < 10.0, "DR_PLY on the speaker: {}", hz(&s, SPEAKER_HZ));
        let peak = s.iter().map(|x| x.abs()).max().unwrap();
        let want = ((16_000 * full) >> 16) as i32;
        assert!((want * 15 / 16..=want).contains(&peak), "at the level sent times MAIN's AF gain: {peak} vs {want}");
        let (samples, dropped, ply_peak) = a.playback();
        assert_eq!((samples, dropped), (666 * 12, 0));
        assert!(ply_peak <= 16_000);
        // Nothing reached the modulation side: no DR_MOD words, no SSIF0
        // enable or DR_MOD refusal, and the TX capture saw no sample.
        assert_eq!(a.tx_words[0], 0);
        assert_eq!(a.tx.count(tx_guard::GuestTxKind::DrMod), 0);
        assert_eq!(a.tx.count(tx_guard::GuestTxKind::Ssif0Enable), 0);
        assert_eq!(a.capture.samples(), 0);
    }

    #[test]
    fn dr_mod_never_reaches_the_speaker() {
        static RING: Ring<65536> = Ring::new();
        let mut a = FpgaAudio::new(Config::SILENT);
        a.set_speaker(&RING);
        let mut n = 0;
        for _ in 0..200 {
            let block: Vec<(i16, i16)> = (0..12).map(|_| { let x = tone(n, 800.0, 16_000.0); n += 1; (x, x) }).collect();
            a.tx_block(0, 0, 2, &ply_block(&block));
            let mut w = [0u32; 144];
            a.rx_block(DX_REC, 0, 2, &mut w);
        }
        assert!(a.tx.count(tx_guard::GuestTxKind::DrMod) > 0, "DR_MOD is refused and counted");
        assert_eq!(a.playback(), (0, 0, 0));
        let mut v = std::vec![0i16; RING.len()];
        let got = RING.pop(&mut v);
        assert!(got > 0 && v[..got].iter().all(|&x| x == 0), "speaker silent");
    }

    #[test]
    fn dr_ply_stock_silence_and_overrun_are_bounded() {
        let mut a = FpgaAudio::new(Config::SILENT);
        // Stock streams zeros while nothing plays: decoded, inaudible.
        a.tx_block(3, 0, 2, &ply_block(&[(0, 0); 12]));
        assert_eq!(a.playback(), (12, 0, 0));
        // With no speaker clock the queue fills and then drops, never grows.
        for _ in 0..PLY_CAP / 12 + 2 {
            a.tx_block(3, 0, 2, &ply_block(&[(100, -200); 12]));
        }
        let (samples, dropped, peak) = a.playback();
        assert_eq!(samples, 12 + 12 * (PLY_CAP / 12 + 2) as u64);
        assert_eq!(dropped, samples - PLY_CAP as u64);
        assert_eq!(peak, 200);
        // A split block keeps L/R alignment: words arrive one at a time.
        let mut b = FpgaAudio::new(Config::SILENT);
        for w in ply_block(&[(7, -9); 12]) { b.tx_word(3, 0, w); }
        assert_eq!(b.playback(), (12, 0, 9));
    }

    #[test]
    fn transmit_words_are_counted_with_their_peaks() {
        let mut a = FpgaAudio::new(Config::SILENT);
        a.tx_block(0, 0, 2, &[0x1234_0000, 0, 0x7fff_0000, 0]);
        a.tx_block(3, 0, 2, &[0x0100_0000, 0]);
        a.tx_block(4, 0, 2, &[0x7fff_0000]);
        assert_eq!((a.tx_words[0], a.tx_words[3], a.tx_words[4]), (4, 2, 1));
        assert_eq!(a.tx_peak, [0x7fff, 0x100]);
    }
}
