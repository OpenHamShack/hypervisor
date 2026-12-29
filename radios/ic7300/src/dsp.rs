//! The IC-7300's IF DSP (a TMS320C6745) at the far end of SCIF5, the
//! command link, as a byte stream. Ported from icom-emu's
//! machines/ic7300/hw/fake_dsp.c (the behavioural model) and the command
//! link half of dsp.c; the protocol, read from the DSP Program's own code,
//! is icom-emu's notes/dsp-protocol.md.
//!
//! The link carries 32-bit words. The CPU sends a command as four bytes
//! which, assembled little-endian and bit-reversed (the firmware does it
//! with `rbit`; the DSP's McASP shifts MSB first), give the word; its top
//! byte is the opcode. Every link frame carries one DSP word back, chosen
//! from seven class-tagged slots C0..C6 by the DSP ISR's change-stamp
//! priority; the CPU asks for one frame at a time (`scif5_arm_retry_timer`:
//! a line turnaround, then a one-word read) and sorts each reply by its
//! class nibble. So a "reply" is just the next word whose class the CPU is
//! waiting for.
//!
//! **The link is clocked-synchronous and the CPU is the master.** SCIF5
//! runs with SMR.C/A = 1 and SCR.CKE = 00 (internal clock, SCK5 an
//! output), and McASP1 is a clock and frame-sync slave. A read
//! (`scif5_arm_retry_timer(0)`, v1.42 0x200b0cd4) clears TE, takes P8_0
//! (SCK5) as a GPIO to bit-bang three clocks, pulses P8_12 high and low
//! (the McASP's receive-side frame sync for the reply: the DSP has its word
//! in its shift register from that edge), gives P8_0 back to the SCIF and
//! sets RE; the SCIF then clocks the word in, two bytes per RXI (RTRG 2).
//! So the reply is not something the DSP sends after a delay: it is loaded
//! at the frame sync and goes exactly when the SCIF clocks it. `frame`
//! hands the board the four bytes at that edge, and `rza1::scif` clocks
//! them. (icom-emu's REPLY_DELAY_NS, 50 us after the arm, was QEMU's
//! stand-in for that, and with an asynchronous SCIF it let a reply land
//! before RE or straddle the firmware's ISR.) P8_14 is the same frame
//! sync towards the FPGA (FPDX on P8_11, `scif5_arm_retry_timer(1)`),
//! never seen taken; `ReadSyncs` reports it so the board can choose.
//! The pulse comes after the firmware has marked the exchange busy, so
//! loading the reply there cannot race it; icom-emu found that answering
//! from the command's transmit did.
//!
//! What the main screen needs, and so what is here:
//! - the slot machinery and priority, exactly as the ISR has it, with each
//!   slot's fixed class (C0=0 C1=1 C2=2 C3=7 C4=8 C5=E C6=F);
//! - P[], the latest word per opcode, with the DSP's initial values;
//! - the two-frame command latency. The CPU's identity queries throw away
//!   two reads and then accept class F within 18 more, so an answer in
//!   either of the first two frames is lost and the radio shows "DSP is not
//!   working correctly" - both an eager model and a one-frame lag failed
//!   that way in icom-emu;
//! - the 0xE0 identity replies from the three version tags. The firmware
//!   compares them with the versions its release expects (v1.42: DSP 3.11,
//!   DSP Data 2.00, FPGA 3.16) and puts up "DSP/FPGA firmware is wrong
//!   version" otherwise, so the tags are configuration: fw_profile's per
//!   release, in the glue;
//! - 0xE2/0xE3 bracketing a firmware write (C5 goes out inside one), 0x10's
//!   receive frequency, 0x22's mode, which of 0x20/0x21 set the filter, and
//!   the S-meter reading in C1 bits 25..16 (`set_s_level`);
//! - C3, AUTO TUNE's CW/CW-R tone offset answering 0x01 bit 1, and C4, the
//!   `0x6b` Total Gain adjust's gain-measurement state - both reported done
//!   at once, no analog search or measurement behind them (Icom Docs
//!   e464577/afbe897 settled their writers; before that, nothing ever
//!   populated either slot and the real firmware hung waiting on them).
//!
//! What changed from the C: icom-emu wrote three of the reply's four bytes
//! into the firmware's SCIF5 job struct at a v1.42 address and delivered
//! only the fourth through the UART, the same workaround as the front
//! panel's for QEMU's timing, and it recognised the read by the value
//! written to PSR8. Here all four bytes go through the SCIF, the read is
//! the P8_12 edge the GPIO model reports, and the model knows no guest
//! address.
//!
//! The audio side - the far end of the SSIF link, the speaker, AF gain and
//! mute, and the live receiver's audio - is `dsp_audio`, held here as
//! `audio` because it follows the commands this side receives; `Dsp`
//! implements `SsifPeer` and `rf::RfDsp` with it.
//!
//! Deferred (none of it is needed to reach and keep the main screen; icom-
//! emu drew it before any existed):
//! - from the audio side: stimulus files, DR_AF into the speaker, and the
//!   the C6745's exact RTTY filter response (RTD has a receive-audio model);
//! - the transmitter: PA sensing on the ADC (Vd, Id, temperature, forward,
//!   reflected, ALC), mic in, TX audio out, the COMP meter (`set_comp` is
//!   here for when it comes);
//! - the CW sidetone;
//! - `fake_dsp_describe`'s decode of the receive settings into units, which
//!   only the live receiver uses;
//! - firmware-page checksums in C5 (an update through the emulator fails
//!   verification there too);
//! - the env-var experiments (slot planting, sweeps) and logging, except
//!   `plant_slot` and the counters.

use crate::dsp_audio::{self, Audio};
use crate::rf::RfDsp;
use rza1::gpio::PinChange;
use rza1::ssif::SsifPeer;

/// The port the link's frame syncs are on.
pub const SYNC_PORT: u8 = 8;
/// P8_12: the DSP's frame sync for a read (its McASP1 transmit side).
pub const DSP_READ_SYNC: u8 = 12;
/// P8_14: the same for the FPGA, FPSX.
pub const FPGA_READ_SYNC: u8 = 14;

/// Which far end a read frame sync was for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ReadFrame {
    Dsp,
    Fpga,
}

/// Finds the reads in port 8's pin changes: a pulse on P8_12 or P8_14,
/// reported as it falls. Pin changes rather than PSR8 values, because the
/// GPIO model applies every masked write to port 8 (the clock pulses on
/// P8_0 and the command frame syncs on P8_13/P8_15 go there too), and a
/// level is what the far end sees.
///
/// Only a fall after the CPU drove the pin high counts. The first fall
/// comes at boot, when PM8 turns the pins from released (high) to driven
/// low at 0.137 s, a quarter of a second before the DSP is started
/// (dsp_boot_handshake, 0.399 s): no frame for anyone, and answering it
/// would spend a DSP frame.
#[derive(Clone, Copy, Debug, Default)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct ReadSyncs {
    driven_high: u16,
}

impl ReadSyncs {
    pub fn pin(&mut self, c: &PinChange) -> Option<ReadFrame> {
        let frame = match (c.port, c.bit) {
            (SYNC_PORT, DSP_READ_SYNC) => ReadFrame::Dsp,
            (SYNC_PORT, FPGA_READ_SYNC) => ReadFrame::Fpga,
            _ => return None,
        };
        let bit = 1u16 << c.bit;
        if c.high {
            self.driven_high |= bit;
            None
        } else if self.driven_high & bit != 0 {
            self.driven_high &= !bit;
            Some(frame)
        } else {
            None
        }
    }
}

/// Frames between a command's arrival and its effect: at least 2 (the CPU
/// discards two reads after a query), at most about 19 (it gives up after
/// 18 more).
pub const CMD_LATENCY_FRAMES: u8 = 2;

const SLOTS: usize = 7;
const QUEUE: usize = 64;
const SLOT_CLASS: [u32; SLOTS] =
    [0x0000_0000, 0x1000_0000, 0x2000_0000, 0x7000_0000, 0x8000_0000, 0xE000_0000, 0xF000_0000];

/// What the DSP and its FPGA identify as: 8 ASCII digits each, as in their
/// images' version tags.
#[derive(Clone, Copy, Debug)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Config {
    /// The DSP Program, compiled in ("31101070" for 1.14-1.42).
    pub dsp_program: [u8; 8],
    /// The FPGA, read back by the DSP ("31601130"; its odd half is a guess,
    /// see notes/dsp-protocol.md).
    pub fpga: [u8; 8],
    /// DSP Data's trailing tag ("20001000").
    pub dsp_data: [u8; 8],
}

impl Default for Config {
    /// What the v1.14-v1.42 update files install. Older releases check for
    /// their own (1.11 wants DSP 3.09, FPGA 3.13): fw_profile.c has them.
    fn default() -> Self {
        Config { dsp_program: *b"31101070", fpga: *b"31601130", dsp_data: *b"20001000" }
    }
}

#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 2))]
pub struct Dsp {
    cfg: Config,
    // The link.
    cmd: [u8; 4],
    cmd_pos: usize,

    // The DSP: P[] at 0x11817b20, slots C at 0x11817ba8, last-sent L.
    p: [u32; 256],
    c_word: [u32; SLOTS],
    c_stamp: [u32; SLOTS],
    l_word: [u32; SLOTS],
    l_stamp: [u32; SLOTS],
    queue: [u32; QUEUE],
    queue_frames: [u8; QUEUE],
    queued: usize,
    /// DP+0x1eb: 0xFF normal, 0 inside a firmware write (E2..E3).
    update_flag: u8,
    mode: u8,
    rx_freq_hz: u32,
    filter_op: u8,

    /// Command words per opcode, as received.
    pub count: [u32; 256],
    pub commands: u64,
    /// Words sent (CPU one-word reads).
    pub frames: u64,
    pub slot_sent: [u32; SLOTS],

    /// The audio side (dsp_audio.rs). A DSP reset leaves its sources and
    /// speaker as they are.
    pub audio: Audio,
    /// Optional real DSP GP7[7] wire. A host must rebind it after restore.
    #[cfg_attr(feature = "snapshot", snapshot(binding))]
    rtd_from_dsp: Option<bool>,
}

impl Dsp {
    pub fn new(cfg: Config) -> Dsp {
        let mut d = Dsp { cfg, ..Dsp::blank() };
        d.reset();
        d
    }

    /// Identify as another release's DSP Program, DSP Data and FPGA, each
    /// as the update header names it ("3.09"): the tag's three version
    /// digits change, its other digits stay. A field without three digits
    /// keeps that tag. Identity only: nothing else depends on it.
    pub fn set_versions(&mut self, program: &str, data: &str, fpga: &str) {
        for (tag, s) in [(&mut self.cfg.dsp_program, program), (&mut self.cfg.dsp_data, data), (&mut self.cfg.fpga, fpga)] {
            let (mut d, mut n) = ([0u8; 3], 0);
            for c in s.bytes().filter(u8::is_ascii_digit) {
                if n < 3 {
                    d[n] = c;
                }
                n += 1;
            }
            if n == 3 {
                tag[..3].copy_from_slice(&d);
            }
        }
    }

    /// The DSP's own initialisation (0x118131f8): each P[] slot holds its
    /// bare opcode, except 0x20/0x21 = all ones, 0x22 = 0x22FFFFFF, 0x40 =
    /// 0x40005555; slots at their class words; normal TX rotation.
    pub fn reset(&mut self) {
        let cfg = self.cfg;
        let mut audio = core::mem::replace(&mut self.audio, Audio::new(dsp_audio::Config::SILENT));
        audio.reset_rtd();
        *self = Dsp { cfg, audio, ..Dsp::blank() };
        self.audio.reset_speech();
        for op in 0..256 {
            self.p[op] = (op as u32) << 24;
        }
        self.p[0x20] = 0xffff_ffff;
        self.p[0x21] = 0xffff_ffff;
        self.p[0x22] = 0x22ff_ffff;
        self.p[0x40] = 0x4000_5555;
    }

    fn blank() -> Dsp {
        Dsp {
            cfg: Config::default(),
            cmd: [0; 4],
            cmd_pos: 0,
            p: [0; 256],
            c_word: SLOT_CLASS,
            c_stamp: [0; SLOTS],
            l_word: SLOT_CLASS,
            l_stamp: [0; SLOTS],
            queue: [0; QUEUE],
            queue_frames: [0; QUEUE],
            queued: 0,
            update_flag: 0xff,
            mode: 0xff,
            rx_freq_hz: 0,
            filter_op: 0,
            count: [0; 256],
            commands: 0,
            frames: 0,
            slot_sent: [0; SLOTS],
            audio: Audio::new(dsp_audio::Config::default()),
            rtd_from_dsp: None,
        }
    }

    // ---- the wire ------------------------------------------------------

    /// A byte the CPU transmitted on SCIF5. Every four make a command word;
    /// there is no other framing. Fire-and-forget bursts (parameter sync,
    /// frequency) count as commands as much as the ones the CPU waits on.
    pub fn cpu_write(&mut self, _now_ns: u64, byte: u8) {
        self.cmd[self.cmd_pos] = byte;
        self.cmd_pos += 1;
        if self.cmd_pos == 4 {
            self.cmd_pos = 0;
            self.command(rbit32(u32::from_le_bytes(self.cmd)));
        }
    }

    /// A read's frame sync (`ReadSyncs`): the word for this frame,
    /// as the four bytes the SCIF will clock in, first first. The firmware
    /// bit-reverses the little-endian word it collects, so they are
    /// rbit(word), low byte first. They replace anything the SCIF had not
    /// clocked out of the last frame (`Scif::rx_discard`): the McASP
    /// reloads at every frame sync.
    pub fn frame(&mut self) -> [u8; 4] {
        rbit32(self.next_word()).to_le_bytes()
    }

    // ---- the DSP -------------------------------------------------------

    /// A command word from the CPU (already un-reversed). It takes effect
    /// CMD_LATENCY_FRAMES frames later, as on the real DSP, where it waits
    /// in the RX ring for the main loop to drain it between audio blocks.
    pub fn command(&mut self, w: u32) {
        let op = (w >> 24) as usize;
        self.count[op] = self.count[op].wrapping_add(1);
        self.commands += 1;
        // A burst can bring more words between frames than the queue holds:
        // apply the oldest early rather than drop one (the order of effects
        // is kept either way).
        if self.queued == QUEUE {
            self.apply(self.queue[0]);
            self.queue.copy_within(1.., 0);
            self.queue_frames.copy_within(1.., 0);
            self.queued -= 1;
        }
        self.queue[self.queued] = w;
        self.queue_frames[self.queued] = CMD_LATENCY_FRAMES;
        self.queued += 1;
    }

    /// One link frame: the ISR's pick from the slots as they are now, marked
    /// sent; then the commands whose latency has run out take effect.
    pub fn next_word(&mut self) -> u32 {
        // The guest sequences phrases from class-0 bit 8, set by the DSP's
        // processing path. Playback advances on SSIF time even without a sink.
        if self.audio.speech_available() {
            self.set_speaking(self.audio.speech_busy());
        }
        let k = self.pick();
        self.l_word[k] = self.c_word[k];
        self.l_stamp[k] = self.c_stamp[k];
        let w = self.c_word[k];
        self.slot_sent[k] = self.slot_sent[k].wrapping_add(1);
        self.frames += 1;
        self.apply_queued();
        w
    }

    /// The McASP1 ISR's priority (0x11811e78): C0 if anything in it
    /// changed; C3, then C6 if its stamp moved; C5 inside a firmware write;
    /// C4 while a gain measurement runs - on the IC-7300 the only setter is
    /// `0x6b`'s Total Gain adjust (Icom Docs e464577/afbe897; a free-running
    /// counter was an earlier, wrong reading of the same slot); else C1 or
    /// C2 by bit 23 of P[0x00], i.e. receive or transmit.
    fn pick(&self) -> usize {
        if self.c_word[0] != self.l_word[0] || self.c_stamp[0] != self.l_stamp[0] {
            0
        } else if self.c_stamp[3] != self.l_stamp[3] {
            3
        } else if self.c_stamp[6] != self.l_stamp[6] {
            6
        } else if self.update_flag == 0 {
            5
        } else if self.c_stamp[4] != self.l_stamp[4] {
            4
        } else if self.p[0x00] & 0x0080_0000 != 0 {
            2
        } else {
            1
        }
    }

    /// Commands all wait the same number of frames, so the due ones are
    /// always a prefix of the queue.
    fn apply_queued(&mut self) {
        let mut n = 0;
        for i in 0..self.queued {
            self.queue_frames[i] -= 1;
            if self.queue_frames[i] == 0 {
                n = i + 1;
            }
        }
        for i in 0..n {
            self.apply(self.queue[i]);
        }
        self.queue.copy_within(n..self.queued, 0);
        self.queue_frames.copy_within(n..self.queued, 0);
        self.queued -= n;
    }

    /// A command's effect: almost every handler starts with P[op] = w.
    fn apply(&mut self, w: u32) {
        let op = (w >> 24) as u8;
        self.p[op as usize] = w;
        match op {
            // 0x10: bit 23 clear = bits 10..0 are frequency bits 26..16, set
            // = the low 16 bits; the CPU sends the high half first.
            0x10 => {
                self.rx_freq_hz = if w & 0x0080_0000 != 0 {
                    (self.rx_freq_hz & 0xffff_0000) | (w & 0xffff)
                } else {
                    (self.rx_freq_hz & !0x07ff_0000) | ((w & 0x7ff) << 16)
                }
            }
            // Each one's handler resets the other's P[], so the newer is the
            // filter in force.
            0x20 | 0x21 => self.filter_op = op,
            0x22 => self.mode = (w >> 16) as u8,
            // Bit 1 of byte 0 is AUTO TUNE's request (the same gate that
            // lets 0x4e's CW-pitch write through); the real DSP answers
            // with C3 only in CW/CW-R (writer 0x1180ddac, Icom Docs
            // e464577/afbe897). Nothing here models an analog tone search,
            // so report it centred (offset 0, the level-present flag set)
            // rather than leaving AUTO TUNE to time out after about 1 s
            // waiting on a C3 that pick() never used to send at all.
            0x01 if w & 0x02 != 0 && matches!(self.mode, 0x02 | 0x03) => {
                self.c_word[3] = SLOT_CLASS[3] | 0x8000;
                self.c_stamp[3] = self.c_stamp[3].wrapping_add(1);
            }
            0x48 => self.audio.speech_command(w),
            // The Total Gain PRE OFF/PRE1 service adjustment (adjust items
            // 68-71, `0x200b14e0`, which keys TX and sends this word). The
            // real state word (0x118185d0) steps through 1 then 7/8 as an
            // actual gain measurement runs (Icom Docs e464577/afbe897); no
            // analog front end is modeled here, so report the measurement
            // done (8) on the same frame rather than leave the adjust item
            // waiting on a C4 that apply() never produced and pick() never
            // sent - the bug this commit fixes.
            0x6b => {
                self.c_word[4] = SLOT_CLASS[4] | 0x08;
                self.c_stamp[4] = self.c_stamp[4].wrapping_add(1);
            }
            0xe0 => self.identity(w),
            0xe2 => self.update_flag = 0,
            0xe3 => self.update_flag = 0xff,
            _ => {}
        }
    }

    /// The 0xE0 handler (0x11804728): bit 0 = which half of the tag, bits
    /// 2..1 = record (0 DSP Program, 1 FPGA, 2 and 3 DSP Data). C6 bytes
    /// 2..0 = three ASCII digits, byte 3's low nibble = the fourth's value;
    /// the class stays F. The firmware formats it as "d.dd" plus two digits.
    fn identity(&mut self, w: u32) {
        let tag = match (w >> 1) & 3 {
            0 => &self.cfg.dsp_program,
            1 => &self.cfg.fpga,
            _ => &self.cfg.dsp_data,
        };
        let t = &tag[if w & 1 != 0 { 4 } else { 0 }..];
        let hexval = |c: u8| (c as char).to_digit(16).unwrap_or(0);
        self.c_word[6] = 0xF000_0000
            | (hexval(t[3]) << 24)
            | ((t[0] as u32) << 16)
            | ((t[1] as u32) << 8)
            | t[2] as u32;
        self.c_stamp[6] = self.c_stamp[6].wrapping_add(1);
    }

    // ---- what other models read and set ---------------------------------

    /// Bind the real DSP's GP7[7] output when an executor is connected.
    /// None selects the receive-audio fallback; Some takes precedence even
    /// when the level is low. This accepts a wire, never decoded characters.
    pub fn set_rtd_from_dsp(&mut self, high: Option<bool>) {
        self.rtd_from_dsp = high;
    }

    pub fn rtd(&mut self, now_ns: u64) -> bool {
        self.rtd_from_dsp.unwrap_or_else(|| self.audio.rtd(&self.p, now_ns))
    }

    /// The latest word for an opcode the DSP has applied.
    pub fn p(&self, op: u8) -> u32 {
        self.p[op as usize]
    }

    /// The demodulator mode (0x22 byte 1: 0 USB, 1 LSB, 2 CW, 4 RTTY, 5
    /// RTTY-R, 0x0a AM, 0x0c FM); 0xff until the firmware sets one.
    pub fn mode(&self) -> u8 {
        self.mode
    }

    /// The receive frequency the DSP was told, including the 36 kHz IF
    /// offset the CPU adds.
    pub fn rx_freq_hz(&self) -> u32 {
        self.rx_freq_hz
    }

    /// Which of 0x20 (passband edges) and 0x21 (narrow/FM preset) came last.
    pub fn filter_op(&self) -> u8 {
        self.filter_op
    }

    /// 0x00 bit 10: the receiver's audio is open (the CPU's squelch
    /// decision, also cleared for all of a transmission).
    pub fn af_open(&self) -> bool {
        self.p[0x00] & 0x400 != 0
    }

    /// The S-meter reading, 0..1023 in C1 bits 25..16, which the CPU maps
    /// through the radio's S0/S9/S9+60 calibration from EEPROM; None puts
    /// back the init value (0). C1 is the idle rotation, so it needs no
    /// stamp: it goes out whenever nothing newer has to.
    pub fn set_s_level(&mut self, raw: Option<u16>) {
        let v = raw.map_or(0, |r| r.min(0x3ff)) as u32;
        self.c_word[1] = (self.c_word[1] & !0x03ff_0000) | (v << 16);
    }

    /// C2 byte 2, the COMP meter, sent all through a transmission.
    pub fn set_comp(&mut self, v: u8) {
        self.c_word[2] = (self.c_word[2] & 0xff00_ffff) | ((v as u32) << 16);
    }

    /// C0 bit 8, the announcer's "speaking" flag the CPU waits on between
    /// phrases. C0 goes out on any change.
    pub fn set_speaking(&mut self, on: bool) {
        let w = if on { self.c_word[0] | 0x100 } else { self.c_word[0] & !0x100 };
        if w != self.c_word[0] {
            self.c_word[0] = w;
            self.c_stamp[0] = self.c_stamp[0].wrapping_add(1);
        }
    }

    /// Plant a slot's word (the class nibble stays the slot's own), as
    /// icom-emu's RZA1H_DSP_SLOT did, for finding what a field drives.
    pub fn plant_slot(&mut self, k: usize, w: u32) {
        self.c_word[k] = SLOT_CLASS[k] | (w & 0x0fff_ffff);
        self.c_stamp[k] = self.c_stamp[k].wrapping_add(1);
    }
}

impl Dsp {
    /// Every PTT clears 0x01 bit 7, inhibited or not. Until the firmware
    /// first sends 0x01 the slot reads as transmitting, hence the count
    /// (icom-emu saw "ptt=1" in standby without it).
    pub fn ptt(&self) -> bool {
        self.count[0x01] != 0 && self.p[0x01] & 0x80 == 0
    }

    /// 0x00 bit 23: really keyed. An inhibited PTT never sets it.
    pub fn transmitting(&self) -> bool {
        self.p[0x00] & 0x0080_0000 != 0
    }
}

/// The audio link's far end: the DSP's McASP0 serialisers.
impl SsifPeer for Dsp {
    fn rx_word(&mut self, ch: usize, slot: u32) -> u32 {
        let mut w = [0];
        self.audio.rx_block(&self.p, ch, slot, 2, &mut w);
        w[0]
    }
    fn tx_word(&mut self, ch: usize, slot: u32, word: u32) {
        self.audio.tx_block(ch, slot, 2, &[word]);
    }
    fn rx_block(&mut self, ch: usize, slot: u32, slots: u32, out: &mut [u32]) {
        self.audio.rx_block(&self.p, ch, slot, slots, out);
    }
    fn tx_block(&mut self, ch: usize, slot: u32, slots: u32, words: &[u32]) {
        self.audio.tx_block(ch, slot, slots, words);
    }
}

/// The live receiver (rf.rs) feeds the received audio and the S-meter.
/// The audio is the same call as `audio.rf_audio`, for glue that has the
/// PCM without an `Rf` stream.
impl RfDsp for Dsp {
    fn rf_audio(&mut self, rate: u32, pcm: &[i16]) {
        self.audio.rf_audio(rate, pcm);
    }
    fn rf_level(&mut self, raw: i32) {
        self.set_s_level(Some(raw.clamp(0, 0x3ff) as u16));
    }
    fn rf_off(&mut self) {
        self.audio.rf_off();
        self.set_s_level(None);
    }
}

pub fn rbit32(v: u32) -> u32 {
    v.reverse_bits()
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;
    use std::vec::Vec;

    const US: u64 = 1_000;

    /// The firmware's side without a SCIF: send a word as
    /// scif5_bitrev_transmit_word does, take a frame and rbit it as
    /// scif5_rx_isr does. `link_replay` below does the same through the
    /// SCIF and GPIO models.
    struct Cpu {
        t: u64,
    }
    impl Cpu {
        fn send(&mut self, d: &mut Dsp, w: u32) {
            for b in rbit32(w).to_le_bytes() {
                d.cpu_write(self.t, b);
            }
        }
        fn read(&mut self, d: &mut Dsp) -> u32 {
            self.t += 500 * US;
            rbit32(u32::from_le_bytes(d.frame()))
        }
    }

    #[test]
    fn idle_frames_are_the_receive_rotation() {
        let (mut d, mut c) = (Dsp::new(Config::default()), Cpu { t: 0 });
        assert_eq!(c.read(&mut d), 0x1000_0000);
        assert_eq!(c.read(&mut d), 0x1000_0000);
        // Transmitting: C2 instead (byte 2 the COMP meter).
        c.send(&mut d, 0x0080_0000);
        d.set_comp(0x42);
        let words: Vec<u32> = (0..4).map(|_| c.read(&mut d)).collect();
        assert_eq!(words, [0x1000_0000, 0x1000_0000, 0x2042_0000, 0x2042_0000]);
        assert!(d.transmitting());
    }

    #[test]
    fn identity_answers_on_the_third_frame_as_the_firmware_needs() {
        let (mut d, mut c) = (Dsp::new(Config::default()), Cpu { t: 0 });
        for (q, want) in [(0xE000_0000, 0xF033_3131u32), (0xE000_0001, 0xF031_3037), (0xE000_0004, 0xF032_3030), (0xE000_0005, 0xF031_3030), (0xE000_0002, 0xF033_3136)] {
            c.send(&mut d, q);
            let a = c.read(&mut d);
            let b = c.read(&mut d);
            assert_eq!(a >> 28, 1, "the first two reads are thrown away: no answer there");
            assert_eq!(b >> 28, 1);
            assert_eq!(c.read(&mut d), want, "query {q:08x}");
            assert_eq!(c.read(&mut d) >> 28, 1, "answered once");
        }
    }

    #[test]
    fn version_tags_are_configuration() {
        let cfg = Config { dsp_program: *b"30901060", ..Config::default() };
        let (mut d, mut c) = (Dsp::new(cfg), Cpu { t: 0 });
        c.send(&mut d, 0xE000_0000);
        c.read(&mut d);
        c.read(&mut d);
        assert_eq!(c.read(&mut d), 0xF033_3039); // "309" -> 3.09
    }

    /// A release's header fields set each tag's version digits and leave
    /// the rest of the tag; a field without three digits leaves its tag.
    #[test]
    fn a_release_names_each_tags_version() {
        let mut d = Dsp::new(Config::default());
        d.set_versions("3.09", "2.0", "3.13");
        assert_eq!(&d.cfg.dsp_program, b"30901070");
        assert_eq!(&d.cfg.dsp_data, b"20001000");
        assert_eq!(&d.cfg.fpga, b"31301130");
        let mut c = Cpu { t: 0 };
        c.send(&mut d, 0xE000_0002);
        c.read(&mut d);
        c.read(&mut d);
        assert_eq!(c.read(&mut d), 0xF033_3133, "the FPGA record reads 3.13");
    }

    #[test]
    fn c0_changes_win_over_everything() {
        let (mut d, mut c) = (Dsp::new(Config::default()), Cpu { t: 0 });
        d.set_speaking(true);
        d.plant_slot(3, 0x0000_8001);
        assert_eq!(c.read(&mut d), 0x0000_0100);
        assert_eq!(c.read(&mut d), 0x7000_8001);
        assert_eq!(c.read(&mut d), 0x1000_0000);
    }

    #[test]
    fn s_meter_rides_the_idle_word() {
        let (mut d, mut c) = (Dsp::new(Config::default()), Cpu { t: 0 });
        d.set_s_level(Some(2000));
        assert_eq!(c.read(&mut d), 0x13ff_0000);
        d.set_s_level(None);
        assert_eq!(c.read(&mut d), 0x1000_0000);
    }

    #[test]
    fn frequency_mode_and_filter_follow_the_commands() {
        let (mut d, mut c) = (Dsp::new(Config::default()), Cpu { t: 0 });
        // 14.100 MHz + 36 kHz IF, high half first.
        c.send(&mut d, 0x1000_00D7);
        c.send(&mut d, 0x1080_B2C0);
        c.send(&mut d, 0x2204_0400); // RTTY
        c.send(&mut d, 0x2100_0201);
        c.read(&mut d);
        assert_eq!(d.mode(), 0xff, "not yet: two frames of latency");
        c.read(&mut d);
        assert_eq!((d.rx_freq_hz(), d.mode(), d.filter_op()), (14_136_000, 4, 0x21));
    }

    #[test]
    fn a_firmware_write_answers_from_c5() {
        let (mut d, mut c) = (Dsp::new(Config::default()), Cpu { t: 0 });
        c.send(&mut d, 0xE200_0000);
        c.read(&mut d);
        c.read(&mut d);
        assert_eq!(c.read(&mut d), 0xE000_0000);
        c.send(&mut d, 0xE300_0000);
        c.read(&mut d);
        c.read(&mut d);
        assert_eq!(c.read(&mut d), 0x1000_0000);
    }

    /// Before this fix, C3 was never written for a real AUTO TUNE request
    /// (only the `plant_slot` test helper touched it): the CPU's 0x01 bit 1
    /// - the same gate that lets 0x4e's CW-pitch write through - went
    /// unanswered and AUTO TUNE hung for about 1 s (Icom Docs
    /// e464577/afbe897 trace exactly this request pattern).
    #[test]
    fn auto_tune_answers_c3_in_cw() {
        let (mut d, mut c) = (Dsp::new(Config::default()), Cpu { t: 0 });
        c.send(&mut d, 0x2202_0200); // 0x22: CW (mode 0x02)
        c.read(&mut d);
        c.read(&mut d);
        assert_eq!(d.mode(), 0x02);

        c.send(&mut d, 0x0100_0002); // AUTO TUNE's request: 0x01 bit 1
        c.read(&mut d);
        c.read(&mut d);
        assert_eq!(c.read(&mut d), 0x7000_8000, "C3: offset 0 Hz, level-present flag set");
    }

    /// The writer at 0x1180ddac only fires in CW/CW-R; outside those modes
    /// the same 0x01 bit 1 must change nothing; the idle rotation (C1) is
    /// what the CPU already gets.
    #[test]
    fn auto_tune_s_request_is_ignored_outside_cw_cw_r() {
        let (mut d, mut c) = (Dsp::new(Config::default()), Cpu { t: 0 });
        assert_eq!(d.mode(), 0xff, "no mode set yet, so surely not CW/CW-R");
        c.send(&mut d, 0x0100_0002);
        c.read(&mut d);
        c.read(&mut d);
        assert_eq!(c.read(&mut d), 0x1000_0000, "no C3: AUTO TUNE's gate stays shut");
    }

    /// Before this fix, pick() never looked at slot 4 at all (the module
    /// doc called C4's trigger unknown), so the Total Gain PRE OFF/PRE1
    /// service adjust's `0x6b` went unanswered however long the CPU waited.
    /// With no analog gain path modeled, the measurement is reported done
    /// (state 8) on the frame after `0x6b` lands, then the idle rotation
    /// resumes - the same one-shot behaviour C3 and C6 already have.
    #[test]
    fn total_gain_adjust_answers_c4_once() {
        let (mut d, mut c) = (Dsp::new(Config::default()), Cpu { t: 0 });
        c.send(&mut d, 0x6b00_0000);
        c.read(&mut d);
        c.read(&mut d);
        assert_eq!(c.read(&mut d), 0x8000_0008, "C4: gain measurement done");
        assert_eq!(c.read(&mut d), 0x1000_0000, "answered once; the idle rotation resumes");
    }

    /// C4's new priority slot sits where the ISR puts it (after C5, before
    /// the C1/C2 rotation): C0 still pre-empts it, and it comes out ahead
    /// of the idle word right afterwards.
    #[test]
    fn c0_still_wins_over_the_gain_state() {
        let (mut d, mut c) = (Dsp::new(Config::default()), Cpu { t: 0 });
        c.send(&mut d, 0x6b00_0000);
        c.read(&mut d); // one frame of latency left on 0x6b
        d.set_speaking(true); // C0 changes while 0x6b is still queued
        assert_eq!(c.read(&mut d), 0x0000_0100, "C0 wins even as 0x6b lands this frame");
        assert_eq!(c.read(&mut d), 0x8000_0008, "C4 next, ahead of the idle rotation");
    }

    #[test]
    fn ptt_needs_the_firmware_to_have_spoken() {
        let (mut d, mut c) = (Dsp::new(Config::default()), Cpu { t: 0 });
        assert!(!d.ptt(), "P[0x01] is 0x01000000 at reset, but nothing was sent");
        c.send(&mut d, 0x0100_0089);
        c.read(&mut d);
        c.read(&mut d);
        assert!(!d.ptt());
        c.send(&mut d, 0x0100_0009);
        c.read(&mut d);
        c.read(&mut d);
        assert!(d.ptt());
    }

    #[test]
    fn a_burst_longer_than_the_queue_keeps_its_order() {
        let (mut d, mut c) = (Dsp::new(Config::default()), Cpu { t: 0 });
        for i in 0..100u32 {
            c.send(&mut d, 0x2700_0000 | i);
        }
        assert_eq!(d.p(0x27), 0x2700_0000 | 35, "the oldest applied early, in order");
        c.read(&mut d);
        c.read(&mut d);
        assert_eq!(d.p(0x27), 0x2700_0000 | 99);
        assert_eq!(d.count[0x27], 100);
    }

    #[test]
    fn a_read_is_a_pulse_on_p8_12_or_p8_14() {
        let pin = |port, bit, high| PinChange { port, bit, high };
        let mut s = ReadSyncs::default();
        assert_eq!(s.pin(&pin(8, 12, false)), None, "PM8 at boot: released to driven low");
        assert_eq!(s.pin(&pin(8, 12, true)), None, "the rising half of the pulse");
        assert_eq!(s.pin(&pin(8, 0, false)), None, "SCK5 bit-banged meanwhile");
        assert_eq!(s.pin(&pin(8, 12, false)), Some(ReadFrame::Dsp));
        assert_eq!(s.pin(&pin(8, 12, false)), None, "once per pulse");
        assert_eq!(s.pin(&pin(8, 14, true)), None);
        assert_eq!(s.pin(&pin(8, 14, false)), Some(ReadFrame::Fpga));
        assert_eq!(s.pin(&pin(8, 13, true)), None);
        assert_eq!(s.pin(&pin(8, 13, false)), None, "P8_13 frames a command, not a read");
        assert_eq!(s.pin(&pin(9, 12, true)), None);
        assert_eq!(s.pin(&pin(9, 12, false)), None);
    }
}

/// The DSP link end to end: the firmware's SCIF5 driver, register access
/// for register access as v1.42 has it (written from its disassembly; no
/// code or data of it here), against the GPIO and SCIF models and this
/// DSP, joined by exactly the glue the board needs. If the board's glue
/// changes, change `Link::service` with it.
#[cfg(test)]
mod link_replay {
    extern crate std;
    use super::*;
    use hv_core::mmio::testkit::{Irqs, Ram};
    use hv_core::mmio::{Ctx, Device, Io};
    use rza1::gpio::Gpio;
    use rza1::scif::Scif;

    const SMR: u32 = 0x00;
    const BRR: u32 = 0x04;
    const SCR: u32 = 0x08;
    const FTDR: u32 = 0x0c;
    const FSR: u32 = 0x10;
    const FRDR: u32 = 0x14;
    const FCR: u32 = 0x18;
    const FDR: u32 = 0x1c;
    const EMR: u32 = 0x28;
    const PSR8: u32 = 0x120;
    const PM8: u32 = 0x320;
    const PMC8: u32 = 0x420;
    const RE: u32 = 1 << 4;
    const TE: u32 = 1 << 5;
    const RDF: u32 = 1 << 1;
    const TEND: u32 = 1 << 6;

    struct Link {
        gpio: Gpio,
        scif: Scif,
        dsp: Dsp,
        irqs: Irqs,
        ram: Ram,
        now: u64,
        syncs: ReadSyncs,
        frames: u32,
        fpga_frames: u32,
    }

    impl Link {
        fn new() -> Link {
            Link {
                gpio: Gpio::new(),
                scif: Scif::new(5, 64_000_000),
                dsp: Dsp::new(Config::default()),
                irqs: Irqs::default(),
                ram: Ram::new(0, 4),
                now: 0,
                syncs: ReadSyncs::default(),
                frames: 0,
                fpga_frames: 0,
            }
        }

        /// The board glue, run after every SCIF or GPIO access and timer
        /// event: bytes the CPU sent go to the DSP; a read frame sync loads
        /// the DSP's word into the SCIF for the CPU to clock in.
        fn service(&mut self) {
            while let Some(b) = self.scif.tx_take(self.now) {
                self.dsp.cpu_write(self.now, b);
            }
            while let Some(c) = self.gpio.pop_change() {
                if let Some(f) = self.syncs.pin(&c) {
                    // Nothing models the FPGA's end; the DSP answers, as
                    // icom-emu's hook did for both.
                    if f == ReadFrame::Fpga {
                        self.fpga_frames += 1;
                    }
                    self.scif.rx_discard();
                    for b in self.dsp.frame() {
                        self.scif.rx_push(self.now, b);
                    }
                    self.frames += 1;
                }
            }
            let ctx = Ctx { now_ns: self.now };
            let mut io = Io { irq: &mut self.irqs, mem: &mut self.ram };
            self.scif.update(&ctx, &mut io);
        }

        fn rd(&mut self, off: u32) -> u32 {
            self.now += 50; // an access costs time
            let v = self.scif.read(&Ctx { now_ns: self.now }, off, if off == FRDR { 1 } else { 2 });
            self.service();
            v
        }
        fn wr(&mut self, off: u32, v: u32) {
            self.now += 50;
            self.scif.write(&Ctx { now_ns: self.now }, off, if off == FTDR || off == BRR { 1 } else { 2 }, v);
            self.service();
        }
        fn gpio_rd(&mut self, off: u32) -> u32 {
            self.now += 50;
            self.gpio.read(&Ctx { now_ns: self.now }, off, 2)
        }
        fn gpio_wr(&mut self, off: u32, v: u32) {
            self.now += 50;
            self.gpio.write(&Ctx { now_ns: self.now }, off, if off == PSR8 { 4 } else { 2 }, v);
            self.service();
        }
        fn at(&mut self, t: u64) {
            self.now = self.now.max(t);
            self.service();
        }
        fn rxi(&self) -> bool {
            self.irqs.high(self.scif.irqs().rxi)
        }
    }

    /// The v1.42 driver's state, its struct at 0x203906b8.
    struct Fw {
        busy: bool,
        count: usize,
        buf: [u8; 32],
        reply: u32,
        rxi_taken: u32,
    }

    impl Fw {
        /// scif5_dsp_link_driver_init, as the QEMU trace has it, and
        /// port 8's directions from boot (PM8 0xbfc, PMC8 0x7f).
        fn init(l: &mut Link) -> Fw {
            l.gpio_wr(PM8, 0xbfc);
            l.gpio_wr(PMC8, 0x7f);
            l.wr(SCR, 0);
            l.wr(FCR, 6);
            for _ in 0..2 {
                let f = l.rd(FSR);
                l.wr(FSR, f);
            }
            l.wr(SMR, 0x80);
            l.wr(EMR, 0);
            l.wr(BRR, 7);
            l.wr(FCR, 0x70);
            l.wr(SCR, 0x40);
            l.wr(SCR, 0x48);
            Fw { busy: false, count: 0, buf: [0; 32], reply: 0, rxi_taken: 0 }
        }

        fn scr(l: &mut Link, clear: u32, set: u32) {
            let v = l.rd(SCR);
            l.wr(SCR, (v & !clear) | set);
        }

        /// The port-8 dance both directions start with: SCK5 to GPIO,
        /// three clocks, a frame-sync pulse with the fourth, SCK5 back.
        fn pins(l: &mut Link, sync_high: u32, sync_low: u32) {
            let pmc = l.gpio_rd(PMC8);
            l.gpio_wr(PMC8, pmc & !1);
            for _ in 0..3 {
                l.gpio_wr(PSR8, 0x0001_0000);
                l.gpio_wr(PSR8, 0x0001_0001);
            }
            l.gpio_wr(PSR8, sync_high);
            l.gpio_wr(PSR8, 0x0001_0001);
            l.gpio_wr(PSR8, sync_low);
            l.gpio_wr(PMC8, pmc | 1);
        }

        /// scif5_arm_retry_timer(fpga): spins on busy first (as a test,
        /// that is an assertion), TE off, the RX mux (PMC8 bit 2 or 11),
        /// count 0, busy, P8_12 (or P8_14) pulsed, RE on.
        fn arm(&mut self, l: &mut Link, fpga: bool) {
            assert!(!self.busy, "the firmware would spin here for ever");
            Self::scr(l, TE, 0);
            let pmc = l.gpio_rd(PMC8) & !0x804;
            l.gpio_wr(PMC8, pmc | if fpga { 0x800 } else { 4 });
            self.count = 0;
            self.busy = true;
            if fpga {
                Self::pins(l, 0x4001_4000, 0x4000_0000);
            } else {
                Self::pins(l, 0x1001_1000, 0x1000_0000);
            }
            Self::scr(l, 0, RE);
        }

        /// scif5_rx_isr: RE off, drain, done at four bytes or RE on again,
        /// then FSR &= ~RDF and nothing else.
        fn rx_isr(&mut self, l: &mut Link) {
            self.rxi_taken += 1;
            Self::scr(l, RE, 0);
            while l.rd(FDR) & 0x1f != 0 {
                self.buf[self.count % 32] = l.rd(FRDR) as u8;
                self.count += 1;
            }
            if self.count >= 4 {
                self.busy = false;
                self.reply = rbit32(u32::from_le_bytes([self.buf[0], self.buf[1], self.buf[2], self.buf[3]]));
            } else {
                Self::scr(l, 0, RE);
            }
            let f = l.rd(FSR);
            l.wr(FSR, f & !RDF);
        }

        /// scif5_bitrev_transmit_word, then the MTU2 compare ISR's wait
        /// for TEND and its last SCK pulse.
        fn send(&mut self, l: &mut Link, w: u32) {
            assert!(!self.busy);
            Self::scr(l, RE, TE);
            Self::pins(l, 0xa001_a000, 0xa000_0000);
            for b in rbit32(w).to_le_bytes() {
                l.wr(FTDR, b as u32);
            }
            let f = l.rd(FSR);
            l.wr(FSR, f & !0x60);
            let give_up = l.now + 100_000;
            while l.rd(FSR) & TEND == 0 {
                assert!(l.now < give_up, "TEND never came");
                let t = l.now + 1_000;
                l.at(t);
            }
            let pmc = l.gpio_rd(PMC8);
            l.gpio_wr(PMC8, pmc & !1);
            l.gpio_wr(PSR8, 0x0001_0000);
            l.gpio_wr(PSR8, 0x0001_0001);
            l.gpio_wr(PMC8, pmc);
        }

        /// One word: arm, then be the CPU (RXI taken 1 us after it rises)
        /// until it is in.
        fn read(&mut self, l: &mut Link) -> u32 {
            let before = self.rxi_taken;
            let start = l.now;
            self.arm(l, false);
            while self.busy {
                assert!(l.now - start < 200_000, "no word 200 us after the arm");
                if l.rxi() {
                    let t = l.now + 1_000;
                    l.at(t);
                    self.rx_isr(l);
                } else {
                    let t = l.scif.next_event_ns().expect("RXI low and the SCIF has nothing coming: stalled");
                    l.at(t);
                }
            }
            assert_eq!(self.rxi_taken - before, 2, "RTRG 2: two RXIs a word");
            assert!(!l.rxi(), "RXI left high after the word");
            self.reply
        }
    }

    #[test]
    fn boot_identity_then_ten_thousand_idle_polls() {
        let mut l = Link::new();
        let mut fw = Fw::init(&mut l);

        // dsp_identity_query_cmd0..5: send, discard two reads, accept
        // class F.
        for (q, want) in [(0xE000_0000u32, 0xF033_3131u32), (0xE000_0001, 0xF031_3037), (0xE000_0002, 0xF033_3136)] {
            fw.send(&mut l, q);
            assert_eq!(fw.read(&mut l) >> 28, 1);
            assert_eq!(fw.read(&mut l) >> 28, 1);
            assert_eq!(fw.read(&mut l), want, "query {q:08x}");
        }

        // main_idle_loop's poll: one read per 500 us tick, with a
        // frequency change sent part-way, which the DSP applies two frames
        // later.
        for tick in 0..10_000u64 {
            l.at(1_000_000 + tick * 500_000);
            if tick == 5_000 {
                fw.send(&mut l, 0x1000_00D7);
                fw.send(&mut l, 0x1080_B2C0);
            }
            assert_eq!(fw.read(&mut l), 0x1000_0000, "tick {tick}");
            if tick == 5_001 {
                assert_eq!(l.dsp.rx_freq_hz(), 14_136_000);
            }
        }
        assert_eq!(l.frames, 9 + 10_000, "one frame per read: none at PM8's set-up");
        assert_eq!(l.dsp.frames, l.frames as u64);
        assert_eq!(l.scif.rx_idle, 0, "every byte clocked was one the DSP loaded");
        assert_eq!(l.dsp.commands, 5);
        assert_eq!(l.gpio.dropped, 0);
    }

    #[test]
    fn the_fpga_frame_sync_is_a_read_too() {
        let mut l = Link::new();
        let mut fw = Fw::init(&mut l);
        fw.arm(&mut l, true);
        assert_eq!((l.frames, l.fpga_frames), (1, 1));
        assert_eq!(l.scif.rx_backlog(), 4);
    }

    #[test]
    fn a_reload_drops_what_was_never_clocked() {
        // An arm whose word the CPU never clocked (RE left off), then a
        // real read: the read gets its own frame, not the stale bytes.
        let mut l = Link::new();
        let mut fw = Fw::init(&mut l);
        Fw::pins(&mut l, 0x1001_1000, 0x1000_0000);
        assert_eq!(l.scif.rx_backlog(), 4);
        l.dsp.set_s_level(Some(0x155));
        assert_eq!(fw.read(&mut l), 0x1155_0000);
        assert_eq!(l.scif.rx_backlog(), 0);
    }
}
