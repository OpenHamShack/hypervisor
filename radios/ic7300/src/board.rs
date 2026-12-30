//! The IC-7300's board: the RZ/A1H with the radio's parts on its pins and
//! buses. What icom-emu's machines/ic7300/hw/ic7300.c does for QEMU, for
//! the hypervisor, which drives a `Board` where it would drive a bare
//! `rza1::Soc`: every trapped access goes through `read` and `write`,
//! every timer event through `run_due`.
//!
//! Wiring, from ic7300.c and the parts' own modules:
//!
//! - SCIF3 is the front panel (`FrontPanel`), SCIF5 the DSP's command link
//!   (`Dsp`), SCIF0 the CI-V jack: a single wire, so every byte sent comes
//!   back, and nothing yet at the far end;
//! - the DSP answers one word per read frame sync, a pulse on P8_12 (or
//!   P8_14, the FPGA's) as port 8's pin changes report it
//!   (`dsp::ReadSyncs`): the word goes into SCIF5's receiver, which runs
//!   clocked-synchronous with the CPU as clock master, and the CPU clocks
//!   it out;
//! - RIIC1 holds the RX-8803 at 0x32, RIIC2 the settings EEPROM at 0x50,
//!   RSPI2 the band-scope FPGA on SSL0. They are lent to the SoC per access
//!   (`rza1::Peers`), so the board keeps owning them;
//! - P2_0-P2_5 feed the band-switch shift registers (`Sr595`);
//! - the power key is P1_7 and IRQ7, active low; `Lines` (fpctl's POWER
//!   and the mic's PTT) are applied with `apply_lines`. The mic PTT line's
//!   pin is not known yet, so it is held but goes nowhere, as in icom-emu;
//! - the pull-ups and the SSIF word-select clocks are listed below, and
//!   the ADC's receive-time readings.
//!
//! - SSIF0 and SSIF1 are the DSP's audio link (`Dsp`'s `SsifPeer`, in
//!   dsp_audio.rs), lent per access like the buses above.
//! - SCIF0's far end and the live receiver (`rf`) are byte streams the
//!   hypervisor carries to and from the network (`civ_feed`/`civ_take`,
//!   `rf_feed`/`rf_out_take`): civ_hub.py and rf_bridge.py, as in QEMU.
//!   The receiver's audio goes to the DSP's audio side, which puts it on
//!   SSIF and the speaker.
//!
//! Cost. `read` and `write` run on every trapped access, so the board
//! looks at an access only when its address is one it cares about (the
//! SCIF pages, a GPIO write); everything else it does at timer events.

use crate::dsp::{self, Dsp};
use crate::eeprom::{self, Eeprom};
use crate::fpctl::{Lines, Panel};
use crate::fpga::{Fpga, FpgaConfig};
use crate::frontpanel::{self, FrontPanel};
use crate::rf::{Rf, RfDsp};
use crate::sr595::Sr595;
use hv_core::i2c::I2cTarget;
use hv_core::mmio::{Ctx, GuestMem};
use parts::rx8803::Rx8803;
use crate::serial::{Port, Serial};
use rza1::scif::LINE_DEPTH;
use rza1::spi::SpiTarget;
use rza1::ssif::SsifPeer;
use rza1::{Peers, Soc, map};

pub const CIV_SCIF: usize = 0;
pub const FRONT_PANEL_SCIF: usize = 3;
pub const DSP_SCIF: usize = 5;
pub const RTC_RIIC: usize = 1;
pub const FPGA_RSPI: usize = 2;

/// PSR8, port 8's masked-write register: where the DSP's receive arm is.
#[cfg(test)]
const PSR8: u32 = map::GPIO_BASE + 0x100 + 8 * 4;
const SCIF_SPAN: u32 = map::SCIF_COUNT * map::SCIF_STRIDE;

/// Inputs whose idle level is high (ic7300.c's `ic7300_pins_idle_high`,
/// each justified there): P1_6 PDV (supply healthy), P8_9 HSK1 (DSP
/// ready), P8_7 RTD (RTTY mark), P1_7 PWRK (power key up), P7_11 CBSY and
/// P7_12 USB receive/busy (idle high), P6_10 CRXD (CI-V idle; low reads as a shorted REMOTE jack and opens
/// ADJUST MODE), P2_12/P2_13 the KEY jack's paddle (low is a squeezed
/// paddle, which in CW transmits for ever). P6_8 is the active-low external
/// SEND/PTT sense: v1.42's 200b8148 inverts PPR6 bit 8 into 20390780.
/// P6_4/P6_5 (USB keying) are active high and must remain low.
pub const IDLE_HIGH: [(usize, u16); 5] = [(1, 0x40 | 0x80 | RTC_INT_PIN), (8, 0x200 | 0x80), (7, 0x1800), (6, 0x500), (2, 0x3000)];

/// P1_1: the RTC's /INT (RTC_IRQ), open drain, high while idle; IRQ1.
const RTC_INT_PIN: u16 = 0x02;
const RTC_IRQ: u32 = 1;

/// SSIWS0 (P2_9) and SSIF1's WS (P3_5), the FPGA's 96 kHz frame clock,
/// which the audio bring-up counts edges on.
pub const WORD_SELECT: [(usize, u16); 2] = [(2, 0x200), (3, 0x20)];

/// The PA unit's sense lines while receiving (icom-emu dsp.c, "What the
/// firmware reads back"): AN0 Vd at 13.8 V through the firmware's Vd table
/// (749), AN1 Id 0 A, AN2 the PA at 25 C (130), AN3-5 forward, reflected
/// and ALC all 0. AN6/7 are not traced; they stay mid-scale.
pub const ADC_RECEIVING: [(usize, u16); 6] = [(0, 749), (1, 0), (2, 130), (3, 0), (4, 0), (5, 0)];

/// Isolated keyed-TX-trace experiment only (`tx-trace`); the shared
/// `tx_guard::CivStream` policy is unchanged. Admits exactly the frame bodies
/// the IC-7300 keyed TX-trace campaign drives through `Board::trace_civ`:
/// `06 <mode> <filter>` (mode set), `15 11/12/15` (Po/SWR/Vd meters),
/// `1C 00` (TX-state read), `1C 00 00/01` (unkey/key) and `1A 06 00/01 01`
/// (DATA source off/on). Mirrors IC-9700's `board::trace_body_allowed`: the
/// bypass stays narrow even in a `tx-trace` build.
#[cfg(feature = "tx-trace")]
pub fn trace_body_allowed(body: &[u8]) -> bool {
    matches!(
        body,
        [0x06, 0..=8 | 0x17 | 0x22 | 0x23, 1..=3]
            | [0x15, 0x11 | 0x12 | 0x15]
            | [0x1c, 0x00]
            | [0x1c, 0x00, 0..=1]
            | [0x1a, 0x06, 0..=1, 1]
    )
}

/// The radio's parts, which the SoC borrows per access.
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Parts {
    pub fp: FrontPanel,
    pub dsp: Dsp,
    pub fpga: Fpga,
    pub eeprom: Eeprom,
    pub rtc: Rx8803,
    pub sr595: Sr595,
    pub lines: Lines,
    #[cfg_attr(feature = "snapshot", snapshot(binding))]
    pub keyjack: crate::keyjack::Jack,
    pub syncs: dsp::ReadSyncs,
}

impl Peers for Parts {
    fn i2c(&mut self, ch: usize) -> Option<&mut dyn I2cTarget> {
        match ch {
            RTC_RIIC => Some(&mut self.rtc),
            c if c == eeprom::RIIC_CHANNEL as usize => Some(&mut self.eeprom),
            _ => None,
        }
    }
    fn spi(&mut self, ch: usize) -> Option<&mut dyn SpiTarget> {
        (ch == FPGA_RSPI).then_some(&mut self.fpga as &mut dyn SpiTarget)
    }
    /// SSIF0 and SSIF1 are the DSP's audio link.
    fn ssif(&mut self) -> Option<&mut dyn SsifPeer> {
        Some(&mut self.dsp)
    }
}

/// Guest times (ns) at which the link checkpoints were first seen, and the
/// byte counts behind them, for the run's report.
#[derive(Clone, Copy, Default, Debug)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct LinkStats {
    pub fp_from_cpu: u64,
    pub fp_to_cpu: u64,
    /// The front panel's handshake done (`FrontPanel::booted`).
    pub fp_booted_ns: Option<u64>,
    pub dsp_from_cpu: u64,
    pub dsp_to_cpu: u64,
    pub dsp_arms: u64,
    /// The first DSP word delivered after the CPU's first identity query
    /// (opcode 0xE0): the link answering what the boot checks.
    pub dsp_identity_ns: Option<u64>,
    pub civ_from_cpu: u64,
    /// CI-V bytes from the far end into SCIF0, and the CPU's bytes lost
    /// because nobody took them fast enough.
    pub civ_to_cpu: u64,
    pub civ_lost: u64,
}

/// What the live receiver's audio has delivered (see `RfSink`), for the
/// report: that it arrives, at what rate and level.
#[derive(Clone, Copy, Default, Debug)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct RfAudio {
    pub samples: u64,
    pub chunks: u64,
    pub rate: u32,
    /// The largest magnitude seen since the report last took it.
    pub peak: u16,
}

/// The live receiver's DSP side: the Dsp itself (`impl RfDsp for Dsp`:
/// audio onto SSIF and the speaker, level onto the S-meter, going quiet
/// puts both back), with the audio counted (`RfAudio`) on the way.
struct RfSink<'a> {
    dsp: &'a mut Dsp,
    audio: &'a mut RfAudio,
}

impl RfDsp for RfSink<'_> {
    fn rf_audio(&mut self, rate: u32, pcm: &[i16]) {
        let a = &mut *self.audio;
        a.samples += pcm.len() as u64;
        a.chunks += 1;
        a.rate = rate;
        a.peak = pcm.iter().fold(a.peak, |m, &v| m.max(v.unsigned_abs()));
        self.dsp.rf_audio(rate, pcm);
    }
    fn rf_level(&mut self, raw: i32) {
        self.dsp.rf_level(raw);
    }
    fn rf_off(&mut self) {
        self.dsp.rf_off();
    }
}

/// `Board::rf_summary`: formatted when printed, so nothing is built when
/// nobody prints it.
pub struct RfSummary<'a>(&'a Board);

impl core::fmt::Display for RfSummary<'_> {
    fn fmt(&self, f: &mut core::fmt::Formatter) -> core::fmt::Result {
        let (rf, au) = (&self.0.rf, &self.0.rf_audio);
        write!(f, "{} frames ({} bad), live {}, VFO {} Hz, level {} dBm/10, audio {} samples at {} Hz (peak {})",
               rf.frames, rf.bad, rf.is_live(), rf.vfo_hz, rf.level_dbm10, au.samples, au.rate, au.peak)
    }
}

#[cfg(test)]
const CIV_BYTES: usize = crate::serial::BYTES;

#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 2))]
pub struct Board {
    pub soc: Soc,
    pub parts: Parts,
    pub stats: LinkStats,
    /// The live receiver (rf.c's model), fed by `rf_feed`.
    pub rf: Rf,
    pub rf_audio: RfAudio,
    serial: [Serial; 2],
    serial_levels: [bool; 2],
    applied: Lines,
    /// The RTC's /INT as last put on P1_1.
    rtc_int: bool,
}

impl Board {
    #[cfg(feature = "snapshot")]
    pub fn snapshot_ready(&self) -> Result<(), &'static str> {
        // Held keys or a pending touch/command can become a transmit
        // request after the saved boundary. Require all panel keys up.
        if self.parts.fp.report()[frontpanel::OFF_KEYS..frontpanel::OFF_TOUCH].iter().any(|&b| b!=0) {
            return Err("snapshot requires released panel keys");
        }
        if self.parts.dsp.ptt() || self.parts.dsp.transmitting() || self.parts.lines.mic_ptt {
            return Err("snapshot requires receive state");
        }
        if self.soc.dev.sdhi0.snapshot_has_card() {
            return Err("snapshot does not support attached guest SD media");
        }
        Ok(())
    }

    /// `eeprom_image`: the settings EEPROM's contents (private, packed
    /// into the board image at run time); `unix_time`: the wall-clock time
    /// at guest time 0, for the RTC; `aux`: the payload's other flashes
    /// by AUXF id. IC-7300 AUXF 0 carries private IC902 speech resources.
    pub fn new(eeprom_image: &[u8], unix_time: i64, aux: &[&'static [u8]]) -> Board {
        let mut soc = Soc::new(crate::SOC);
        for &(port, mask) in &IDLE_HIGH {
            soc.dev.gpio.set_idle_high(port, mask);
        }
        for &(port, mask) in &WORD_SELECT {
            soc.dev.gpio.set_clock_pins(port, mask, crate::SOC.ssif_frame_hz);
        }
        for &(ch, v) in &ADC_RECEIVING {
            soc.dev.adc.set_channel(ch, v);
        }
        soc.dev.scif[CIV_SCIF].set_echo(true);
        let mut dsp = Dsp::new(dsp::Config::default());
        if let Some(flash) = aux.first() { let _ = dsp.audio.attach_speech(flash); }
        Board {
            soc,
            parts: Parts {
                fp: FrontPanel::new(frontpanel::Config::default()),
                dsp,
                fpga: Fpga::new(FpgaConfig::default()),
                eeprom: eeprom::eeprom(eeprom_image),
                rtc: Rx8803::new(0, unix_time),
                sr595: Sr595::new(),
                lines: Lines::default(),
                keyjack: crate::keyjack::Jack::default(),
                syncs: dsp::ReadSyncs::default(),
            },
            stats: LinkStats::default(),
            rf: Rf::new(Some(crate::SMETER_CAL)),
            rf_audio: RfAudio::default(),
            serial: core::array::from_fn(|_| Serial::new()),
            serial_levels: [true; 2],
            applied: Lines::default(),
            rtc_int: false,
        }
    }

    /// The radio's speaker, for the host to play (hv: HDMI audio on core 2).
    pub fn set_speaker(&mut self, sink: &'static dyn hv_core::pcm::PcmSink) {
        self.parts.dsp.audio.set_speaker(sink);
    }

    /// Whether anyone hears the speaker (the live receiver's idle rule).
    pub fn listening(&self) -> bool {
        self.parts.dsp.audio.listening()
    }

    /// The radio's lines for the end-of-run report: its links' checkpoints
    /// and its audio. `dropped`: speaker samples the host's ring refused.
    pub fn report(&self, out: &mut dyn FnMut(core::fmt::Arguments), dropped: u64) {
        out(format_args!("links: {:?}", self.stats));
        out(format_args!("USB serial: {} (SCIF{}), input {} bytes, output {} bytes, lost {}",
            if self.usb_linked() { "linked to REMOTE" } else { "unlinked" },
            if self.usb_linked() { 0 } else { 1 }, self.serial[1].received,
            self.serial[1].sent, self.serial[1].lost));
        let a = &self.parts.dsp.audio;
        let d = &self.parts.dsp;
        out(format_args!(
            "audio: SSIF0/1 words to the CPU {}/{}, from it {}/{}; DR_AF peak L {} R {}; speaker {} samples, peak {}, {} dropped (ring full); AF pot {:#x}, squelch {}; live receiver {}",
            a.rx_words[0], a.rx_words[1], a.tx_words[0], a.tx_words[1], a.tx_peak[0], a.tx_peak[1],
            a.speaker_samples, a.speaker_peak, dropped, d.p(0x42) & 0xff, if d.af_open() { "open" } else { "shut" },
            if a.rf_live() { "on" } else { "off" }
        ));
        out(format_args!("speech: private ROM {}, busy {}", if a.speech_available() { "ready" } else { "missing/unsupported" }, a.speech_busy()));
    }

    /// The live receiver's state, for the network's report line.
    pub fn rf_summary(&self) -> RfSummary<'_> {
        RfSummary(self)
    }

    /// P6_11 selects the CP2102's electrical route: high is linked to
    /// REMOTE/SCIF0, low is the independent SCIF1 path (v1.42 20011bb8).
    pub fn usb_linked(&self) -> bool { self.soc.dev.gpio.out_level(6) & 0x800 != 0 }
    pub fn serial_room(&self, port: Port) -> usize { self.serial[port.scif()].room() }
    pub fn serial_feed(&mut self, port: Port, data: &[u8]) -> usize {
        self.serial[port.scif()].feed(data)
    }
    pub fn serial_take(&mut self, port: Port) -> Option<u8> { self.serial[port.scif()].take() }
    pub fn serial_session(&mut self, port: Port) { self.serial[port.scif()].new_session(); }
    pub fn civ_room(&self) -> usize { self.serial_room(Port::Remote) }
    pub fn civ_feed(&mut self, data: &[u8]) -> usize { self.serial_feed(Port::Remote, data) }
    pub fn civ_take(&mut self) -> Option<u8> { self.serial_take(Port::Remote) }

    /// Narrow emulator/test-only CI-V ingress (`tx-trace`), mirroring
    /// IC-9700's `Board::trace_civ`: wrap `body` in the ordinary
    /// `FE FE 94 E0 <body> FD` frame and push it straight onto the REMOTE
    /// jack's receive FIFO, past `tx_guard::CivStream`. The shared `civ_feed`
    /// policy is untouched; this exists only because that host-edge guard
    /// (serial.rs: `Serial::feed`) drops the IC-7300's PTT/DATA frames
    /// (`1C 00 01`, `1C 00`, `1A 06 .. 01`) for 0x94 before the firmware ever
    /// sees them, so the desktop keyed-TX campaign - which has no network
    /// transport the guard protects - could never reach the stock firmware's
    /// `1C` handler. On the physical REMOTE jack the controller's bytes reach
    /// the firmware unconditionally; this models that wire for the test.
    /// Returns false if `body` is not an admitted TX-trace form or the frame
    /// does not fit the FIFO.
    #[cfg(feature = "tx-trace")]
    pub fn trace_civ(&mut self, body: &[u8]) -> bool {
        if !trace_body_allowed(body) || self.civ_room() < body.len() + 5 {
            return false;
        }
        let s = &mut self.serial[Port::Remote.scif()];
        for &b in [0xfe, 0xfe, 0x94, 0xe0].iter().chain(body).chain([0xfd].iter()) {
            assert!(s.inject(b));
        }
        true
    }

    /// A live-receiver source connected: the radio says what its scope is
    /// set to.
    pub fn rf_connect(&mut self) {
        self.rf.connect(&self.parts.fpga);
    }

    /// The source went: back to the synthetic signals.
    pub fn rf_disconnect(&mut self) {
        let mut sink = RfSink { dsp: &mut self.parts.dsp, audio: &mut self.rf_audio };
        self.rf.disconnect(&mut self.parts.fpga, &mut sink);
    }

    /// Bytes from the source, in rf.c's framing.
    pub fn rf_feed(&mut self, ctx: &Ctx, data: &[u8], mem: &mut dyn GuestMem) {
        self.sync_scope_axis(mem);
        let mut sink = RfSink { dsp: &mut self.parts.dsp, audio: &mut self.rf_audio };
        self.rf.feed(ctx.now_ns, data, &mut self.parts.fpga, &mut sink, mem);
    }

    /// The live receiver's housekeeping, every 100 ms or so: staleness,
    /// the S-meter calibration, the scope and status lines. `listening`:
    /// whether anyone hears the speaker (the bridge's idle rule).
    pub fn rf_tick(&mut self, ctx: &Ctx, mem: &mut dyn GuestMem, listening: bool) {
        self.sync_scope_axis(mem);
        let mut sink = RfSink { dsp: &mut self.parts.dsp, audio: &mut self.rf_audio };
        // No description of the DSP's settings yet (icom-emu's
        // fake_dsp_describe): the bridge then keeps its own defaults.
        self.rf.tick(ctx.now_ns, &mut self.parts.fpga, &mut sink, mem, listening, "");
    }

    fn sync_scope_axis(&mut self, mem: &mut dyn GuestMem) {
        if let Some(bias) = crate::receive::scope_bias(mem, &self.parts.fpga) {
            self.parts.fpga.rf_scope_bias(bias);
        }
    }

    /// The next byte for the source.
    pub fn rf_out_take(&mut self) -> Option<u8> {
        self.rf.out_take()
    }

    /// The hypervisor's short path (the IC-9700's `Board::fast_access`
    /// says what it is for): nothing on this radio takes it yet, so every
    /// access goes through `read` and `write`.
    pub const FAST_ACCESS: bool = false;

    #[inline(always)]
    pub fn fast_candidate(_addr: u32) -> bool {
        false
    }

    pub fn fast_access(&mut self, _now_ns: u64, _addr: u32, _write: bool, _value: u32) -> Option<u32> {
        None
    }

    pub fn read(&mut self, ctx: &Ctx, addr: u32, size: u8, mem: &mut dyn GuestMem) -> Option<(u32, &'static str)> {
        if addr <= map::GPIO_BASE + 0x220 && addr + size as u32 > map::GPIO_BASE + 0x220 {
            let high = self.parts.dsp.rtd(ctx.now_ns);
            self.soc.dev.gpio.set_pin(8, 7, high);
        }
        let r = self.soc.read(ctx, addr, size, mem, &mut self.parts);
        if addr.wrapping_sub(map::SCIF0_BASE) < SCIF_SPAN {
            self.service(ctx, mem);
        }
        r
    }

    /// `rza1::Soc::quiet_read`: no address it answers is one `read` drives
    /// pins or services for.
    #[inline]
    pub fn quiet_read(&mut self, now_ns: u64, addr: u32, size: u8) -> Option<u32> {
        self.soc.quiet_read(now_ns, addr, size)
    }

    /// The GIC's registers, which `read` and `write` hand to the SoC
    /// untouched (neither the DSP's RTD pin nor a UART), and the SoC
    /// answers before anything else (`rza1::Soc::gic_read`): so they can
    /// move the IRQ line and nothing else, `armhost::Machine::
    /// read_irq_only`'s promise. None for any other address.
    #[inline]
    pub fn gic_read(&mut self, addr: u32, size: u8) -> Option<u32> {
        rza1::Soc::gic_read(&mut self.soc.gic, addr, size).map(|r| r.0)
    }

    /// `gic_read`'s write: true if `addr` was the GIC's.
    #[inline]
    pub fn gic_write(&mut self, addr: u32, size: u8, value: u32) -> bool {
        rza1::Soc::gic_write(&mut self.soc.gic, addr, size, value).is_some()
    }

    pub fn write(&mut self, ctx: &Ctx, addr: u32, size: u8, value: u32, mem: &mut dyn GuestMem) -> Option<&'static str> {
        let r = self.soc.write(ctx, addr, size, value, mem, &mut self.parts);
        if addr.wrapping_sub(map::SCIF0_BASE) < SCIF_SPAN || addr.wrapping_sub(map::GPIO_BASE) < map::GPIO_SIZE {
            self.service(ctx, mem);
        }
        r
    }

    /// A timer event: the SoC's deadlines, then the parts'.
    pub fn run_due(&mut self, ctx: &Ctx, mem: &mut dyn GuestMem) {
        self.soc.run_due(ctx, mem, &mut self.parts);
        self.service(ctx, mem);
    }

    pub fn next_event_ns(&self) -> Option<u64> {
        rza1::earliest([self.soc.next_event_ns(), self.parts.fp.next_event_ns(), self.parts.rtc.next_event_ns(),
            self.serial[0].next_event_ns(), self.serial[1].next_event_ns(), self.parts.keyjack.next_event_ns()])
    }

    pub fn irq_line(&self) -> bool {
        self.soc.irq_line()
    }

    /// Whether the guest's watchdog has asked for a chip reset.
    pub fn take_reset_request(&mut self) -> bool {
        self.soc.dev.wdt.take_reset_request()
    }

    /// The radio as the fpctl protocol sees it, for one call; follow a call
    /// that may have changed `lines` with `apply_lines`.
    pub fn panel(&mut self) -> Panel<'_> {
        Panel { fp: &mut self.parts.fp, dsp: &self.parts.dsp, lines: &mut self.parts.lines, keyjack: &mut self.parts.keyjack }
    }

    /// POWER onto PWRK: P1_7 and IRQ7, low while held.
    pub fn apply_lines(&mut self, ctx: &Ctx, mem: &mut dyn GuestMem) {
        self.parts.keyjack.advance(ctx.now_ns);
        let [tip, ring] = self.parts.keyjack.state();
        self.soc.dev.gpio.set_pin(2, 12, !tip);
        self.soc.dev.gpio.set_pin(2, 13, !ring);
        let l = self.parts.lines;
        if l == self.applied {
            return;
        }
        self.applied = l;
        self.soc.dev.gpio.set_pin(1, 7, !l.power);
        self.soc.dev.extirq.set_pin(7, !l.power);
        self.soc.update_all(ctx, mem, &mut self.parts);
    }

    /// Move bytes between the UARTs and the parts behind them, and pins to
    /// the shift registers. Runs after the accesses that can need it and at
    /// every timer event.
    fn service(&mut self, ctx: &Ctx, mem: &mut dyn GuestMem) {
        self.apply_lines(ctx, mem);
        let now = ctx.now_ns;
        let (dev, p, st) = (&mut self.soc.dev, &mut self.parts, &mut self.stats);

        let s = &mut dev.scif[FRONT_PANEL_SCIF];
        while let Some(b) = s.tx_take(now) {
            p.fp.cpu_write(now, b);
            st.fp_from_cpu += 1;
        }
        p.fp.step(now);
        let fp_pushed = push(s, now, &mut || p.fp.take_byte(now), &mut st.fp_to_cpu);
        if st.fp_booted_ns.is_none() && p.fp.booted() {
            st.fp_booted_ns = Some(now);
        }

        let s = &mut dev.scif[DSP_SCIF];
        while let Some(b) = s.tx_take(now) {
            p.dsp.cpu_write(now, b);
            st.dsp_from_cpu += 1;
        }
        let mut dsp_pushed = false;

        // P6_11 is the radio's physical USB/REMOTE switch. This wiring
        // follows the pin, never menu RAM or a network mirroring policy.
        let linked = dev.gpio.out_level(6) & 0x800 != 0;
        while let Some(byte) = dev.scif[0].tx_take(now) {
            st.civ_from_cpu += 1;
            self.serial[0].capture(byte);
            if linked { self.serial[1].capture(byte); }
        }
        while let Some(byte) = dev.scif[1].tx_take(now) {
            if !linked { self.serial[1].capture(byte); }
        }
        let mut serial_pushed = [false; 2];
        let mut serial_edges = false;
        let usb_active = self.serial[1].receiving();
        let (pushed, remote_byte) = self.serial[0].step_rx(&mut dev.scif[0], now, !linked || !usb_active);
        serial_pushed[0] = pushed;
        if pushed { st.civ_to_cpu += 1; }
        let remote_active = self.serial[0].receiving();
        let usb_scif = if linked { 0 } else { 1 };
        let (pushed, usb_byte) = self.serial[1].step_rx(&mut dev.scif[usb_scif], now, !linked || !remote_active);
        serial_pushed[usb_scif] |= pushed;
        if pushed && linked { st.civ_to_cpu += 1; }
        if linked {
            // Completed electrical bus characters are audible at the other
            // connector. USB hears its own bus transmission too; the old
            // REMOTE TCP convention excludes the client's own input echo.
            if let Some(b) = remote_byte { self.serial[1].capture(b); }
            if let Some(b) = usb_byte { self.serial[0].capture(b); self.serial[1].capture(b); }
        }
        for port in Port::ALL {
            let high = if linked { self.serial[0].high && self.serial[1].high } else { self.serial[port.scif()].high };
            if self.serial_levels[port.scif()] != high {
                self.serial_levels[port.scif()] = high;
                dev.gpio.set_pin(7, port.busy_bit(), high);
                dev.extirq.set_pin(port.irq(), high);
                if port == Port::Remote { dev.gpio.set_pin(6, 10, high); }
                serial_edges = true;
            }
        }
        st.civ_lost = self.serial[0].lost;

        // The RTC's update pulse onto RTC_IRQ: P1_1 in its IRQ1 function
        // (icom-emu notes/ic7300-hardware.md: IC381's RTC_IRQ, SCL and SDA
        // on P1_1-P1_3). The firmware sets the RTC's UIE (control 0xE0),
        // puts P1_1 in its alternative function and IRQ1 on a falling edge
        // (ICR1 0x0144, read off the Pi 4, 23 Nov 2026), and reads the
        // clock only on that interrupt. Unwired, as it was (and is in
        // icom-emu), the radio read its clock three times at boot and its
        // display then stood still at that time for ever.
        p.rtc.step(now);
        let low = p.rtc.int_low(now);
        let rtc_changed = low != self.rtc_int;
        if rtc_changed {
            self.rtc_int = low;
            dev.gpio.set_pin(1, 1, !low);
            dev.extirq.set_pin(RTC_IRQ, !low);
        }

        while let Some(c) = dev.gpio.pop_change() {
            if c.port == 2 {
                p.sr595.set(c.bit as u32, c.high);
            }
            // A read frame sync (P8_12, or P8_14 for the FPGA, falling
            // after the CPU drove it high): the far end's word goes into
            // SCIF5's receiver, which the CPU then clocks out. Both are
            // answered from the DSP model, as icom-emu does.
            if p.syncs.pin(&c).is_some() {
                let s = &mut dev.scif[DSP_SCIF];
                s.rx_discard();
                for b in p.dsp.frame() {
                    s.rx_push(now, b);
                }
                st.dsp_arms += 1;
                st.dsp_to_cpu += 4;
                dsp_pushed = true;
                if st.dsp_identity_ns.is_none() && p.dsp.count[0xe0] != 0 {
                    st.dsp_identity_ns = Some(now);
                }
            }
        }

        if fp_pushed {
            self.soc.touch(map::SCIF0_BASE + FRONT_PANEL_SCIF as u32 * map::SCIF_STRIDE, ctx, mem, &mut self.parts);
        }
        if dsp_pushed {
            self.soc.touch(map::SCIF0_BASE + DSP_SCIF as u32 * map::SCIF_STRIDE, ctx, mem, &mut self.parts);
        }
        for port in Port::ALL {
            if serial_pushed[port.scif()] {
                self.soc.touch(map::SCIF0_BASE + port.scif() as u32 * map::SCIF_STRIDE, ctx, mem, &mut self.parts);
            }
        }
        if rtc_changed || serial_edges {
            self.soc.touch(map::INTC_EXT_BASE, ctx, mem, &mut self.parts);
        }
    }
}

/// Put what a part has for the CPU on the UART's wire, which paces it at
/// the line's byte time; never more than the wire holds, so nothing is
/// refused and lost.
fn push(s: &mut rza1::scif::Scif, now: u64, take: &mut dyn FnMut() -> Option<u8>, count: &mut u64) -> bool {
    let mut any = false;
    while s.rx_backlog() < LINE_DEPTH {
        let Some(b) = take() else { break };
        s.rx_push(now, b);
        *count += 1;
        any = true;
    }
    any
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;
    use hv_core::mmio::testkit::Ram;
    use std::vec::Vec;

    const SCIF3: u32 = map::SCIF0_BASE + 3 * map::SCIF_STRIDE;
    const SCIF5: u32 = map::SCIF0_BASE + 5 * map::SCIF_STRIDE;
    // SCIF registers (scif.rs): SCSMR, SCBRR, SCSCR, SCFTDR, SCFSR, SCFRDR,
    // SCFCR, SCFDR.
    const SMR: u32 = 0x00;
    const BRR: u32 = 0x04;
    const SCR: u32 = 0x08;
    const FTDR: u32 = 0x0c;
    const FSR: u32 = 0x10;
    const FRDR: u32 = 0x14;
    const FDR: u32 = 0x1c;

    fn at(ns: u64) -> Ctx {
        Ctx { now_ns: ns }
    }

    struct Rig {
        b: Board,
        m: Ram,
        t: u64,
    }

    impl Rig {
        fn new() -> Rig {
            Rig { b: Board::new(&[], 1_763_800_000, &[]), m: Ram::new(map::RAM_BASE, 0x1000), t: 0 }
        }
        fn w(&mut self, addr: u32, size: u8, v: u32) {
            self.b.write(&at(self.t), addr, size, v, &mut self.m).expect("modelled");
        }
        fn r(&mut self, addr: u32, size: u8) -> u32 {
            self.b.read(&at(self.t), addr, size, &mut self.m).expect("modelled").0
        }
        /// Let guest time pass, serving deadlines as the hypervisor does.
        fn run(&mut self, until: u64) {
            while let Some(t) = self.b.next_event_ns().filter(|&t| t <= until) {
                self.t = self.t.max(t);
                self.b.run_due(&at(self.t), &mut self.m);
            }
            self.t = until;
            self.b.run_due(&at(self.t), &mut self.m);
        }
        /// A UART set up as the firmware would: 8N1 at P1/32/(BRR+1),
        /// transmit and receive on, no interrupts (polled here).
        fn uart(&mut self, base: u32, brr: u32) {
            self.w(base + SMR, 2, 0);
            self.w(base + BRR, 1, brr);
            self.w(base + SCR, 2, 0x30);
        }
        fn send(&mut self, base: u32, bytes: &[u8]) {
            for &b in bytes {
                self.w(base + FTDR, 1, b as u32);
                let bt = self.b.soc.dev.scif[((base - map::SCIF0_BASE) / map::SCIF_STRIDE) as usize].byte_time_ns();
                self.run(self.t + bt);
            }
        }
        fn drain(&mut self, base: u32) -> Vec<u8> {
            let mut got = Vec::new();
            while self.r(base + FDR, 2) & 0x1f != 0 {
                got.push(self.r(base + FRDR, 1) as u8);
            }
            let fsr = self.r(base + FSR, 2);
            self.w(base + FSR, 2, fsr & !0x03);
            got
        }
    }

    const SCIF0: u32 = map::SCIF0_BASE;

    #[test]
    fn idle_keying_inputs_are_released_at_boot_after_service_and_reset() {
        let mut r = Rig::new();
        for stage in 0..3 {
            let ppr = map::GPIO_BASE + 0x200;
            assert_eq!(r.r(ppr + 6 * 4, 2) & 0x130, 0x100,
                       "SEND/PTT high, USB DTR/RTS low, stage {stage}");
            assert_eq!(r.r(ppr + 2 * 4, 2) & 0x3000, 0x3000, "CW tip/ring open");
            assert_eq!(r.b.parts.keyjack.state(), [false; 2]);
            assert!(!r.b.parts.lines.mic_ptt);
            assert!(!r.b.parts.dsp.ptt());
            assert!(!r.b.parts.dsp.transmitting());
            assert!(r.b.parts.fp.report()[frontpanel::OFF_KEYS..frontpanel::OFF_TOUCH]
                    .iter().all(|&b| b == 0));
            r.run(r.t + 100_000_000);
            if stage == 1 { r.b.soc.dev.gpio.reset(); }
        }
    }

    #[test]
    fn real_host_tx_requests_are_applied_to_the_emulated_line_state() {
        let mut r = Rig::new();
        // TX gate removed (21 Dec 2026): tx_guard::CivStream now
        // checks only CI-V framing (Part 1), so this well-formed frame
        // reaches the queue on both ports like any other command.
        for port in Port::ALL {
            let request = [0xfe, 0xfe, 0x94, 0xe0, 0x1c, 0, 1, 0xfd];
            assert_eq!(r.b.serial_feed(port, &request), request.len());
            assert_eq!(r.b.serial_room(port), crate::serial::BYTES - request.len());
        }
        let mut controls = parts::fpctl::Fpctl::receive_only();
        // The emulator has no RF: an admitted TX key is applied by ic7300's
        // own fpctl/board wiring to the firmware-visible line state, like a
        // real radio with its PA disconnected. The host panel admits the
        // real PTT/TRANSMIT vocabulary now (Part 1); SEND is not part of
        // that vocabulary and stays rejected by the panel grammar.
        for (request, expected) in [("ptt 1", "ok"), ("press TRANSMIT", "ok"),
            ("key PTT 1", "ok"), ("press SEND", "err TX safety: refused")] {
            let mut response = std::string::String::new();
            controls.input(0, &mut r.b.panel(), std::format!("{request}\n").as_bytes(),
                           &mut |s| response.push_str(s));
            assert_eq!(response, expected, "{request}");
        }
        // cdc_line_state() is a pass-through now (Part 1).
        assert_eq!(tx_guard::cdc_line_state(3), 3);
        r.run(100_000_000);
        // Both 8-byte CI-V frames are clocked into the CPU in full.
        assert_eq!(r.b.serial[0].received + r.b.serial[1].received, 16);
        // The admitted PTT reaches the firmware-visible MIC PTT line; with no
        // RF and no modulator command, the DSP itself does not key.
        assert!(r.b.parts.lines.mic_ptt, "the admitted PTT reaches the line");
        assert!(!r.b.parts.dsp.ptt());
        assert!(!r.b.parts.dsp.transmitting());
    }

    #[test]
    fn scope_flags_cannot_key_the_transmitter() {
        let mut r = Rig::new();
        let spi = map::RSPI0_BASE + FPGA_RSPI as u32 * map::RSPI_STRIDE;
        // Byte mode and held SSL0, with an independently chosen clock
        // divider and no optional delays; not a firmware setup capture.
        r.w(spi, 1, 8);
        r.w(spi + 0x0a, 1, 4);
        r.w(spi + 0x0b, 1, 0x20);
        r.w(spi + 0x10, 2, (7 << 8) | (1 << 7)); // SPB=8 bits, SSLKP
        r.w(spi + 0x20, 1, 0x30);
        let outputs: [u16; rza1::gpio::PORTS] = core::array::from_fn(|p| r.b.soc.dev.gpio.out_level(p));
        r.b.rf_connect();

        // Exercise every flag combination, including the TX-related
        // scope-inhibit flag. These are generated inputs, not a TX trace.
        for flags in 0..=u8::MAX {
            r.w(spi, 1, 0x48);
            r.w(spi + 4, 1, 0);
            r.w(spi + 4, 1, flags as u32);
            r.run(r.t + 50_000);
            assert_ne!(r.r(spi + 3, 1) & 0x40, 0, "frame has finished");
            // As in the driver's completion routine, discard the bytes
            // clocked in while writing so RX cannot stall later frames.
            r.w(spi + 0x20, 1, 0x70);
            r.w(spi + 0x20, 1, 0x30);
            r.w(spi, 1, 8);
            assert_eq!(r.b.parts.fpga.regs()[0], flags);
            assert_eq!(r.b.parts.fpga.frames, flags as u64 + 1);
            r.b.rf_tick(&at(r.t), &mut r.m, false);

            assert!(!r.b.parts.dsp.ptt());
            assert!(!r.b.parts.dsp.transmitting());
            assert_eq!(r.b.parts.dsp.commands, 0, "scope flags never send DSP commands");
            assert!(!r.b.parts.lines.mic_ptt);
            assert_eq!(r.b.parts.sr595.strobes, [0; 4]);
            for (p, &before) in outputs.iter().enumerate() {
                assert_eq!(r.b.soc.dev.gpio.out_level(p), before, "port {p}");
            }
            let mut out = Vec::new();
            while let Some(b) = r.b.rf_out_take() {
                out.push(b);
            }
            let text = std::str::from_utf8(&out).unwrap();
            assert!(text.lines().all(|line| line.starts_with("scope ")));
            assert!(text.contains(&std::format!("scope r0={flags:02x} ")));
        }
    }

    #[test]
    fn civ_bytes_cross_scif0_both_ways() {
        let mut r = Rig::new();
        // 19200 baud at P1 = 66.67 MHz: BRR 107.
        r.uart(SCIF0, 107);
        // The radio's frame goes to the far end, once (the echo stays on
        // the wire, where the CPU reads it back).
        let frame = [0xfe, 0xfe, 0xe0, 0x94, 0x03, 0x00, 0x40, 0x07, 0x07, 0x00, 0xfd];
        r.send(SCIF0, &frame);
        let mut out = Vec::new();
        while let Some(b) = r.b.civ_take() {
            out.push(b);
        }
        assert_eq!(out, frame);
        assert_eq!(r.drain(SCIF0), frame, "the single-wire echo");
        // The far end's query reaches the CPU at the line's pace.
        let query = [0xfe, 0xfe, 0x94, 0xe0, 0x03, 0xfd];
        assert_eq!(r.b.civ_feed(&query), query.len());
        let mut got = Vec::new();
        for _ in 0..20 {
            r.run(r.t + 1_000_000);
            got.extend(r.drain(SCIF0));
        }
        assert_eq!(got, query);
        assert_eq!(r.b.stats.civ_to_cpu, query.len() as u64);
        // A far end faster than the wire is held back, not lost.
        let stream = query.repeat(2 * CIV_BYTES / query.len());
        let consumed = r.b.civ_feed(&stream);
        assert!(consumed < stream.len());
        assert!(r.b.civ_room() < query.len());
    }

    #[test]
    fn both_serial_ports_are_guarded_independent_and_only_remote_has_local_echo() {
        for port in Port::ALL {
            let mut r = Rig::new();
            r.w(map::GPIO_BASE + 0x318, 2, 0xf7ff); // P6_11 output low: unlink
            let base = map::SCIF0_BASE + port.scif() as u32 * map::SCIF_STRIDE;
            let other = map::SCIF0_BASE + (1 - port.scif()) as u32 * map::SCIF_STRIDE;
            r.uart(base, 103);
            r.uart(other, 16);
            let query = [0xfe, 0xfe, 0x94, 0xe0, 0x03, 0xfd];
            let tx = [0xfe, 0xfe, 0x94, 0xe0, 0x1c, 0, 1, 0xfd];
            for b in tx { r.b.serial_feed(port, &[b]); }
            assert_eq!(r.b.serial_feed(port, &query[..3]), 3);
            r.b.serial_session(port);
            // A new connection cannot complete its predecessor's frame.
            r.b.serial_feed(port, &query[3..]);
            r.run(20_000_000);
            assert!(r.drain(base).is_empty());
            assert_eq!(r.b.serial_feed(port, &query), query.len());
            let mut got = Vec::new();
            for _ in 0..12 {
                r.run(r.t + 1_000_000);
                got.extend(r.drain(base));
            }
            assert_eq!(got, query);
            assert!(r.drain(other).is_empty(), "no host-generated link between UARTs");
            // A synthetic CPU response tests transport, not the CI-V parser.
            let response = [0xfe, 0xfe, 0xe0, 0x94, 0x19, 0, 0x94, 0xfd];
            r.send(base, &response);
            let got: Vec<_> = core::iter::from_fn(|| r.b.serial_take(port)).collect();
            assert_eq!(got, response);
            assert!(r.b.serial_take(if port == Port::Remote { Port::Usb } else { Port::Remote }).is_none());
            assert_eq!(r.drain(base), if port == Port::Remote { response.to_vec() } else { Vec::new() });
            assert!(!r.b.parts.dsp.ptt());
            assert!(!r.b.parts.dsp.transmitting());
            assert_eq!(r.r(map::GPIO_BASE + 0x218, 2) & 0x30, 0, "USB keying stays disconnected");
        }
    }

    #[test]
    fn firmware_gpio_mux_routes_linked_usb_through_remote_wire_at_remote_baud() {
        let mut r = Rig::new();
        r.w(map::GPIO_BASE + 0x318, 2, 0xf7ff);
        r.uart(SCIF0, 103);
        r.uart(SCIF0 + map::SCIF_STRIDE, 16);
        assert!(!r.b.usb_linked());
        // The stock link handler's P6_11 masked write selects the bus.
        r.w(map::GPIO_BASE + 0x118, 4, 0x0800_0800);
        assert!(r.b.usb_linked());
        r.w(SCIF0 + map::SCIF_STRIDE + SCR, 2, 0); // firmware disables SCIF1
        let query = [0xfe, 0xfe, 0x94, 0xe0, 0x03, 0xfd];
        r.b.serial_feed(Port::Usb, &query);
        let mut got = Vec::new();
        for _ in 0..10 { r.run(r.t + 1_000_000); got.extend(r.drain(SCIF0)); }
        assert_eq!(got, query);
        assert!(r.drain(SCIF0 + map::SCIF_STRIDE).is_empty());
        for port in Port::ALL {
            let got: Vec<_> = core::iter::from_fn(|| r.b.serial_take(port)).collect();
            assert_eq!(got, query, "electrical bus reaches both connectors");
        }
        r.send(SCIF0, &query);
        assert_eq!(r.drain(SCIF0), query, "CPU local bus feedback");
        for port in Port::ALL {
            let got: Vec<_> = core::iter::from_fn(|| r.b.serial_take(port)).collect();
            assert_eq!(got, query, "CPU bus bytes reach both connectors");
        }
        r.w(map::GPIO_BASE + 0x118, 4, 0x0800_0000);
        assert!(!r.b.usb_linked());
        r.w(SCIF0 + map::SCIF_STRIDE + SCR, 2, 0x30);
        r.b.serial_feed(Port::Usb, &query);
        r.run(r.t + 1_000_000);
        assert!(r.drain(SCIF0).is_empty());
        r.run(r.t + 2_000_000);
        assert_eq!(r.drain(SCIF0 + map::SCIF_STRIDE), query);
        assert!(r.b.serial_take(Port::Remote).is_none());
    }

    #[test]
    fn serial_start_bits_reach_busy_gpio_and_irq_and_baud_follows_registers() {
        for port in Port::ALL {
            for brr in [207, 103, 51, 34, 16] {
                let mut r = Rig::new();
                r.w(map::GPIO_BASE + 0x318, 2, 0xf7ff);
                let base = map::SCIF0_BASE + port.scif() as u32 * map::SCIF_STRIDE;
                r.uart(base, brr);
                // Falling edge, like the firmware's CI-V receive-start IRQ.
                r.w(map::INTC_EXT_BASE + 2, 2, 1 << (port.irq() * 2));
                r.b.serial_feed(port, &[0xfe, 0xfe, 0x94, 0xe0, 0x03, 0xfd]);
                r.b.run_due(&at(0), &mut r.m);
                let bit = r.b.soc.dev.scif[port.scif()].byte_time_ns() / 10;
                let mask = 1 << port.busy_bit();
                assert_eq!(r.r(map::GPIO_BASE + 0x21c, 2) & mask, 0);
                assert_ne!(r.r(map::INTC_EXT_BASE + 4, 2) & (1 << port.irq()), 0);
                r.run(bit);
                assert_eq!(r.r(map::GPIO_BASE + 0x21c, 2) & mask, 0, "FE bit zero is low");
                r.run(2 * bit);
                assert_ne!(r.r(map::GPIO_BASE + 0x21c, 2) & mask, 0, "FE bit one is high");
                assert!(r.drain(base).is_empty(), "no character before its stop bit");
            }
        }
    }

    fn rf_frame(kind: u8, payload: &[u8]) -> Vec<u8> {
        let mut f = vec![b'R', b'F', kind, 0];
        f.extend_from_slice(&(payload.len() as u32).to_le_bytes());
        f.extend_from_slice(payload);
        f
    }

    #[test]
    fn the_live_receiver_drives_the_s_meter_and_its_audio_arrives() {
        let mut r = Rig::new();
        r.b.rf_connect();
        let mut hello = Vec::new();
        while let Some(b) = r.b.rf_out_take() {
            hello.push(b);
        }
        assert!(hello.starts_with(b"scope r0="), "{}", String::from_utf8_lossy(&hello));
        // -73 dBm (S9) is raw 8 x (-73 + 140) = 536 in C1 bits 25..16.
        let mut stream = rf_frame(b'L', &(-730i32).to_le_bytes());
        let mut audio = 12_000u32.to_le_bytes().to_vec();
        for k in 0..480i16 {
            audio.extend_from_slice(&(k * 10).to_le_bytes());
        }
        stream.extend(rf_frame(b'A', &audio));
        // Split anywhere: a TCP stream arrives in arbitrary pieces.
        for piece in stream.chunks(37) {
            r.b.rf_feed(&at(r.t), piece, &mut r.m);
        }
        assert!(r.b.rf.is_live());
        let words: Vec<u32> = (0..16).map(|_| r.b.parts.dsp.next_word()).collect();
        assert!(words.iter().any(|w| w >> 28 == 1 && (w >> 16) & 0x3ff == 536), "{words:x?}");
        assert_eq!((r.b.rf_audio.samples, r.b.rf_audio.rate, r.b.rf_audio.peak), (480, 12_000, 4790));
        // The source going away puts the meter back.
        r.b.rf_disconnect();
        let words: Vec<u32> = (0..16).map(|_| r.b.parts.dsp.next_word()).collect();
        assert!(!words.iter().any(|w| w >> 28 == 1 && (w >> 16) & 0x3ff != 0), "{words:x?}");
    }

    #[test]
    fn the_rtc_update_interrupt_reaches_irq1_each_second() {
        let mut r = Rig::new();
        // What the firmware does: IRQ1 (and IRQ3, IRQ4) on a falling edge,
        // and the RTC's UIE on (EXT 0x00, control 0xE0) over RIIC1.
        r.w(map::INTC_EXT_BASE + 2, 2, 0x0144);
        let rtc = &mut r.b.parts.rtc;
        rtc.start(0, false);
        rtc.write(0x0d);
        rtc.write(0x00);
        rtc.stop(0);
        rtc.start(0, false);
        rtc.write(0x0f);
        rtc.write(0xe0);
        rtc.stop(0);
        r.run(500_000_000);
        assert_eq!(r.r(map::INTC_EXT_BASE + 4, 2) & 2, 0, "no edge yet");
        // The second turns over at guest 1 s: /INT falls, IRQ1 latches.
        r.run(1_001_000_000);
        assert_eq!(r.r(map::INTC_EXT_BASE + 4, 2) & 2, 2);
        assert_eq!(r.r(map::GPIO_BASE + 0x0200 + 4, 2) & 2, 0, "P1_1 low with it");
        // The ISR clears it; the next second latches it again.
        r.w(map::INTC_EXT_BASE + 4, 2, !2);
        r.run(1_500_000_000);
        assert_eq!(r.r(map::INTC_EXT_BASE + 4, 2) & 2, 0);
        r.run(2_001_000_000);
        assert_eq!(r.r(map::INTC_EXT_BASE + 4, 2) & 2, 2);
    }

    #[test]
    fn pins_and_adc_read_as_the_board_drives_them() {
        let mut r = Rig::new();
        // PPR1: PDV and PWRK high (healthy supply, key up).
        assert_eq!(r.r(map::GPIO_BASE + 0x200 + 4, 2) & 0xc0, 0xc0);
        // ADC DRA (AN0, Vd), left-justified.
        assert_eq!(r.r(map::ADC_BASE, 2) >> 6, 749);
        r.b.parts.lines.power = true;
        r.b.apply_lines(&at(0), &mut r.m);
        assert_eq!(r.r(map::GPIO_BASE + 0x200 + 4, 2) & 0x80, 0, "PWRK held low");
    }

    #[test]
    fn front_panel_identify_comes_back_over_scif3() {
        let mut r = Rig::new();
        r.uart(SCIF3, 16);
        // The CPU's identify frame, then its first data frame: the panel
        // answers F0 and then the whole report, through the wire.
        r.send(SCIF3, &[0xfe, 0xf0, 0xfd]);
        r.run(r.t + 3_000_000);
        let got = r.drain(SCIF3);
        assert_eq!(got.first(), Some(&0xfe));
        assert!(got.contains(&0xf0) && got.last() == Some(&0xfd), "{got:x?}");
        r.send(SCIF3, &[0xfe, 0x00, 0x00, 0xfd]);
        let mut report = Vec::new();
        for _ in 0..20 {
            r.run(r.t + 1_000_000);
            report.extend(r.drain(SCIF3));
        }
        assert!(r.b.parts.fp.booted());
        assert!(r.b.stats.fp_booted_ns.is_some());
        assert!(report.len() > 32, "the whole 32-byte report, framed: {report:x?}");
    }

    #[test]
    fn dsp_answers_a_read_frame_sync_with_one_word() {
        let mut r = Rig::new();
        // SCIF5 as the firmware sets it: clocked synchronous, 2 Mbit/s,
        // RTRG 2; port 8's sync pins driven (PM8 = 0xbfc).
        r.w(SCIF5 + SMR, 2, 0x80);
        r.w(SCIF5 + BRR, 1, 7);
        r.w(SCIF5 + 0x18, 2, 0x70);
        r.w(map::GPIO_BASE + 0x300 + 8 * 4, 2, 0xbfc);
        // An identity query (0xE0) as four bit-reversed bytes, then reads.
        r.w(SCIF5 + SCR, 2, 0x20);
        let w = dsp::rbit32(0xe000_0000).to_le_bytes();
        r.send(SCIF5, &w);
        r.w(SCIF5 + SCR, 2, 0);
        for k in 1..=4 {
            // The read sync: P8_12 high, then low; then RE clocks it in.
            r.w(PSR8, 4, 0x1001_1000);
            r.w(PSR8, 4, 0x1000_0000);
            // As the ISR does: two bytes a trigger (RTRG 2 synchronous),
            // reading them lets the clock run on.
            // As the ISR (0x200b2950) does: RE off, take what is there,
            // RE on again until four bytes are in. Two a trigger (RTRG 2,
            // synchronous).
            r.w(SCIF5 + SCR, 2, 0x10);
            let mut got = Vec::new();
            for _ in 0..4 {
                r.run(r.t + 20_000);
                r.w(SCIF5 + SCR, 2, 0);
                got.extend(r.drain(SCIF5));
                if got.len() >= 4 {
                    break;
                }
                r.w(SCIF5 + SCR, 2, 0x10);
            }
            assert_eq!(got.len(), 4, "read {k}: one word a frame, {got:x?}");
        }
        assert_eq!(r.b.stats.dsp_arms, 4);
        assert!(r.b.stats.dsp_identity_ns.is_some());
        assert_eq!(r.b.parts.dsp.count[0xe0], 1);
    }

    // ---- the audio link, as the firmware runs it -------------------------

    use crate::dsp_audio::{self, Tone};
    use crate::rf::Rf;
    use hv_core::pcm::Ring;

    /// SSIF0's receive stream set up as ssif_dmac_ch345_setup does it:
    /// DMAC channel 3 on DMARS 0xe2, ping-pong sets of 72 frames
    /// (0x240 bytes) from SSIFRDR into RAM, then SSIF0 receiving; and the
    /// 250 us tick that polls CHSTAT, takes each filled set and clears
    /// END. Returns the words taken, in order.
    struct Link {
        r: Rig,
        sets: Vec<[u32; 144]>,
        /// SSIF1's stream on channel 5 (DMARS 0xe6), when started.
        fmt: Vec<[u32; 144]>,
    }

    const CH3: u32 = map::DMAC_BASE + 3 * 0x40;
    const CH5: u32 = map::DMAC_BASE + 5 * 0x40;
    const SSIF1_RDR: u32 = map::SSIF0_BASE + map::SSIF_STRIDE + 0x1c;
    const BUF: u32 = map::RAM_BASE + 0x400;
    const SET: u32 = 0x240;

    impl Link {
        fn new(r: Rig) -> Link {
            let mut l = Link { r, sets: Vec::new(), fmt: Vec::new() };
            let r = &mut l.r;
            r.w(map::DMARS_BASE + 4, 4, 0xe2 << 16);
            // REN | RSW | DEM, fixed source (SAD), 32-bit units, channel 3.
            r.w(CH3 + 0x2c, 4, 0x6112_2263);
            for (k, v) in [map::SSIF0_BASE + 0x1c, BUF, SET, map::SSIF0_BASE + 0x1c, BUF + SET, SET].into_iter().enumerate() {
                r.w(CH3 + 4 * k as u32, 4, v);
            }
            r.w(CH3 + 0x28, 4, 1);
            r.w(map::SSIF0_BASE + 0x10, 4, 0x04); // SSIFCR.RIE: the DMA request
            r.w(map::SSIF0_BASE, 4, 1); // SSICR.REN
            l
        }

        /// SSIF1's receive stream too, as ssif_dmac_ch345_setup's channel 5.
        fn with_fmt(mut self) -> Link {
            let r = &mut self.r;
            r.w(map::DMARS_BASE + 8, 4, 0xe6 << 16);
            r.w(CH5 + 0x2c, 4, 0x6112_2265);
            for (k, v) in [SSIF1_RDR, BUF + 2 * SET, SET, SSIF1_RDR, BUF + 3 * SET, SET].into_iter().enumerate() {
                r.w(CH5 + 4 * k as u32, 4, v);
            }
            r.w(CH5 + 0x28, 4, 1);
            r.w(map::SSIF0_BASE + map::SSIF_STRIDE + 0x10, 4, 0x04);
            r.w(map::SSIF0_BASE + map::SSIF_STRIDE, 4, 1);
            self
        }

        /// Run the firmware's tick for `ms`, collecting each set.
        fn run_ms(&mut self, ms: u64) {
            let end = self.r.t + ms * 1_000_000;
            while self.r.t < end {
                self.r.run(self.r.t + 250_000);
                for (ch, buf) in [(CH3, BUF), (CH5, BUF + 2 * SET)] {
                    let st = self.r.r(ch + 0x24, 4);
                    if st & 0x20 == 0 {
                        continue;
                    }
                    // SR set: N0 has just filled.
                    let at = if st & 0x80 != 0 { buf } else { buf + SET };
                    let mut b = [0u8; SET as usize];
                    self.r.m.read(at, &mut b).unwrap();
                    let mut set = [0u32; 144];
                    for (k, w) in set.iter_mut().enumerate() {
                        *w = u32::from_le_bytes(b[4 * k..4 * k + 4].try_into().unwrap());
                    }
                    if ch == CH3 { self.sets.push(set) } else { self.fmt.push(set) }
                    self.r.w(ch + 0x28, 4, 0x20);
                    // The pump sets REN | DEM again (0x2006065c).
                    let cfg = self.r.r(ch + 0x2c, 4);
                    self.r.w(ch + 0x2c, 4, cfg | 0x4100_0000);
                }
            }
        }

        /// Slot `slot` of every frame taken, as signed 24-bit samples.
        fn slot(&self, slot: usize) -> Vec<i32> {
            self.sets.iter().flat_map(|s| s.iter().skip(slot).step_by(2).map(|&w| (w as i32) >> 8)).collect()
        }
    }

    /// The frequency of a clean sine sampled at `rate`, from its first and
    /// last rising zero crossings (interpolated).
    fn freq(x: &[i32], rate: f64) -> f64 {
        let ups: Vec<f64> = x
            .windows(2)
            .enumerate()
            .filter(|(_, w)| w[0] < 0 && w[1] >= 0)
            .map(|(i, w)| i as f64 + (-w[0]) as f64 / (w[1] - w[0]) as f64)
            .collect();
        assert!(ups.len() > 2, "not a tone: {} rising crossings", ups.len());
        (ups.len() - 1) as f64 / ((ups[ups.len() - 1] - ups[0]) / rate)
    }

    fn peak(x: &[i32]) -> i32 {
        x.iter().map(|v| v.abs()).max().unwrap_or(0)
    }

    fn quiet_rig(cfg: dsp_audio::Config) -> Rig {
        let mut r = Rig::new();
        r.b.parts.dsp.audio.set_config(cfg);
        command(&mut r, 0x0040_0400);
        command(&mut r, 0x2700_8000);
        r
    }

    #[test]
    fn ssif0_carries_the_test_tone_on_l_at_the_frame_rate() {
        let tones = dsp_audio::Config { af: [Tone::new(1000, 250), Tone::OFF], fmt: None, noise: 0 };
        let mut l = Link::new(quiet_rig(tones)).with_fmt();
        l.run_ms(30);
        // One set every 750 us: 40 in 30 ms (the last just at the end).
        assert!((39..=40).contains(&l.sets.len()), "{} sets", l.sets.len());
        let left = l.slot(0);
        assert_eq!(left.len(), 72 * l.sets.len(), "a word per frame per slot: 96,000 frames a second");
        let f = freq(&left, dsp_audio::FRAME_HZ as f64);
        assert!((f - 1000.0).abs() < 0.5, "L is the 1 kHz tone at 96 kHz frames: {f} Hz");
        let p = peak(&left);
        assert!((p - (1 << 21)).abs() < 1 << 12, "a quarter of full scale (24-bit): {p}");
        assert_eq!(peak(&l.slot(1)), 0, "R (the mic) is silent");
        assert!(l.sets.iter().flatten().all(|w| w & 0xff == 0), "24 bits, left-justified");
        // The measured USB FMT source is silent before its separate FIR.
        assert_eq!(l.fmt.len(), l.sets.len());
        let fmt: Vec<i32> = l.fmt.iter().flat_map(|s| s.iter().step_by(2).map(|&w| (w as i32) >> 8)).collect();
        assert_eq!(peak(&fmt), 0);
        assert!(l.fmt.iter().flatten().skip(1).step_by(2).all(|&w| w == 0), "DX_FMT R is 0");
    }

    #[test]
    fn two_tones_and_silence_are_sources_too() {
        let two = dsp_audio::Config { af: [Tone::new(700, 200), Tone::new(1900, 200)], fmt: None, noise: 0 };
        let mut l = Link::new(quiet_rig(two));
        l.run_ms(30);
        // Analyze twenty settled milliseconds: integer periods of both
        // tones, after the receive gate has opened.
        let left = l.slot(0);
        let x: Vec<f64> = left[left.len()-1920..].iter().map(|&v| v as f64).collect();
        let power = |hz: f64| {
            let w = 2.0 * core::f64::consts::PI * hz / 96_000.0;
            let (c, s) = x.iter().enumerate().fold((0.0, 0.0), |(c, s), (n, v)| (c + v * (w * n as f64).cos(), s + v * (w * n as f64).sin()));
            (c * c + s * s).sqrt() / x.len() as f64
        };
        let (a, b, off) = (power(700.0), power(1900.0), power(1300.0));
        assert!(a > 100.0 * off && b > 100.0 * off, "700 Hz {a}, 1900 Hz {b}, between {off}");
        let mut l = Link::new(quiet_rig(dsp_audio::Config::SILENT));
        l.run_ms(5);
        assert!(!l.sets.is_empty());
        assert_eq!(peak(&l.slot(0)), 0, "silence");
    }

    /// The DSP's commands as the firmware sends them, applied (two link
    /// frames' latency) straight away.
    fn command(r: &mut Rig, w: u32) {
        let d = &mut r.b.parts.dsp;
        d.command(w);
        d.next_word();
        d.next_word();
    }

    fn speaker(r: &mut Rig) -> &'static Ring<16384> {
        let ring: &'static Ring<16384> = std::boxed::Box::leak(std::boxed::Box::new(Ring::new()));
        r.b.parts.dsp.audio.set_speaker(ring);
        ring
    }

    fn drain(ring: &Ring<16384>) -> Vec<i32> {
        let mut out = vec![0i16; ring.len()];
        ring.pop(&mut out);
        out.into_iter().map(i32::from).collect()
    }

    #[test]
    fn the_speaker_follows_af_gain_and_mute() {
        let tones = dsp_audio::Config { af: [Tone::new(1000, 500), Tone::OFF], fmt: None, noise: 0 };
        let mut l = Link::new(quiet_rig(tones));
        let spk = speaker(&mut l.r);
        // Before the firmware sends AF gain (0x42) the pot reads 0.
        l.run_ms(10);
        assert_eq!(peak(&drain(spk)), 0, "AF at 0: nothing");
        // AF pot full, squelch open.
        command(&mut l.r, 0x4200_00ff);
        command(&mut l.r, 0x0040_0400);
        l.run_ms(20);
        let full = drain(spk);
        assert!(full.len() >= 900 && full.len() <= 1000, "48 kHz: {} samples in 20 ms", full.len());
        let f = freq(&full[300..], dsp_audio::SPEAKER_HZ as f64);
        assert!((f - 1000.0).abs() < 1.0, "{f} Hz");
        let p_full = peak(&full[300..]);
        assert!((p_full - 22747).abs() < 500, "compressed half-scale source at AF max: {p_full}");
        // AF128 is on the measured cubic branch, below compression.
        command(&mut l.r, 0x4200_0080);
        l.run_ms(10);
        let p_half = peak(&drain(spk)[100..]);
        let want = (16384.0 * 0.79895) as i32;
        assert!((p_half - want).abs() < want / 20, "AF 0x80: {p_half}, want {want}");
        // The squelch shuts (0x00 bit 10 clear): silence after the 5 ms ramp.
        command(&mut l.r, 0x0040_0000);
        l.run_ms(15);
        let muted = drain(spk);
        assert_eq!(peak(&muted[muted.len() - 300..]), 0, "muted");
        assert!(peak(&muted[..48]) > 0, "ramped, not cut");
        // A key beep is heard with the squelch shut. Level is opcode 0x44
        // byte 2 (Icom Docs d9936528), not 0x42 byte 1 - 0x42 here only
        // keeps setting AF gain (byte 0).
        command(&mut l.r, 0x4200_0080);
        command(&mut l.r, 0x4480_0000);
        command(&mut l.r, 0x4364_0000);
        l.run_ms(10);
        let beep = drain(spk);
        let f = freq(&beep[300..], dsp_audio::SPEAKER_HZ as f64);
        assert!((f - 1000.0).abs() < 2.0, "the beep: {f} Hz");
        // The scope/recorder sees the same post-squelch receive gate.
        assert_eq!(peak(&l.slot(0)[l.slot(0).len() - 960..]), 0);
    }

    #[test]
    fn speech_uses_command_level_busy_reply_and_the_speaker_clock() {
        let mut l = Link::new(quiet_rig(dsp_audio::Config::SILENT));
        l.r.b.parts.dsp.audio.attach_speech(crate::speech::tests::flash()).unwrap();
        let spk = speaker(&mut l.r);
        command(&mut l.r, 0x4800_01ff);
        assert!(l.r.b.parts.dsp.audio.speech_busy());
        assert_eq!(l.r.b.parts.dsp.next_word() & 0x100, 0x100, "class-0 speech busy");
        l.run_ms(1);
        assert!(peak(&drain(spk)) > 0, "voice with AF zero and squelch closed");
        assert!(l.slot(0).iter().all(|x| *x == 0), "no speech in DX_REC");
        l.run_ms(3);
        drain(spk);
        assert!(!l.r.b.parts.dsp.audio.speech_busy());
        assert_eq!(l.r.b.parts.dsp.next_word() & 0x100, 0);
        let mut peaks = [0; 2];
        for (i, level) in [128u32, 255].into_iter().enumerate() {
            command(&mut l.r, 0x4800_0100 | level);
            l.run_ms(4);
            peaks[i] = peak(&drain(spk));
        }
        assert!((peaks[0] * 255 - peaks[1] * 128).abs() < 512);
        // No speaker consumer: phrase timing must still let the ARM proceed.
        let mut silent = Link::new(quiet_rig(dsp_audio::Config::SILENT));
        silent.r.b.parts.dsp.audio.attach_speech(crate::speech::tests::flash()).unwrap();
        command(&mut silent.r, 0x4800_0100);
        silent.run_ms(4);
        assert!(!silent.r.b.parts.dsp.audio.speech_busy());
        command(&mut silent.r, 0x4800_11ff);
        assert!(silent.r.b.parts.dsp.audio.speech_busy());
        silent.r.b.parts.dsp.reset();
        assert!(!silent.r.b.parts.dsp.audio.speech_busy());
        assert!(silent.r.b.parts.dsp.audio.speech_available());
    }

    /// An RF frame of 16-bit audio, as rf_bridge.py sends it.
    fn rf_audio_frame(rate: u32, pcm: &[i16]) -> Vec<u8> {
        let mut payload = rate.to_le_bytes().to_vec();
        for s in pcm {
            payload.extend(s.to_le_bytes());
        }
        let mut v = vec![b'R', b'F', b'A', 0];
        v.extend((payload.len() as u32).to_le_bytes());
        v.extend(payload);
        v
    }

    #[test]
    fn the_live_receiver_reaches_ssif_and_the_speaker() {
        // A 12 kHz stream (a KiwiSDR's rate) of a 600 Hz tone, at the
        // pace a source sends it; the test tone is replaced while it lasts.
        let tones = dsp_audio::Config { af: [Tone::new(1000, 250), Tone::OFF], fmt: None, noise: 0 };
        let mut l = Link::new(quiet_rig(tones));
        let spk = speaker(&mut l.r);
        command(&mut l.r, 0x4200_00ff);
        command(&mut l.r, 0x0040_0400);
        let mut rf = Rf::new(None);
        rf.connect(&l.r.b.parts.fpga);
        let mut n = 0u64;
        let mut feed = |l: &mut Link, rf: &mut Rf, samples: usize| {
            let pcm: Vec<i16> = (0..samples)
                .map(|k| {
                    let t = (n + k as u64) as f64 / 12_000.0;
                    (8000.0 * (2.0 * core::f64::consts::PI * 600.0 * t).sin()) as i16
                })
                .collect();
            n += samples as u64;
            let b = rf_audio_frame(12_000, &pcm);
            let (p, now) = (&mut l.r.b.parts, l.r.t);
            rf.feed(now, &b, &mut p.fpga, &mut p.dsp, &mut l.r.m);
        };
        // 0.5 s: 10 ms packets, 120 samples each.
        for _ in 0..50 {
            feed(&mut l, &mut rf, 120);
            l.run_ms(10);
        }
        assert!(rf.is_live() && l.r.b.parts.dsp.audio.rf_live());
        let left = l.slot(0);
        // After the 250 ms the receiver keeps in hand, its tone.
        let tail = &left[left.len() - 96 * 100..];
        let f = freq(tail, 96_000.0);
        assert!((f - 600.0).abs() < 3.0, "DX_REC L is the receiver's 600 Hz: {f} Hz");
        let p = peak(tail);
        assert!((p - (8000 << 8)).abs() < 8000 << 4, "unity gain through the resampler: {p}");
        let fmt = l.r.b.parts.dsp.audio.rx_words[1];
        assert_eq!(fmt, 0, "SSIF1 not streaming in this rig");
        let s = drain(spk);
        let f = freq(&s[s.len() - 4800..], 48_000.0);
        assert!((f - 600.0).abs() < 3.0, "and the speaker: {f} Hz");
        let (under, _) = l.r.b.parts.dsp.audio.rf_glitches();
        assert!(under <= 1, "{under} underruns (one at the start, filling)");
        // The source stops: back to the test tone.
        let p = &mut l.r.b.parts;
        rf.disconnect(&mut p.fpga, &mut p.dsp);
        let before = l.sets.len();
        l.run_ms(10);
        let back: Vec<i32> = l.sets[before + 1..].iter().flat_map(|s| s.iter().step_by(2).map(|&w| (w as i32) >> 8)).collect();
        let f = freq(&back, 96_000.0);
        assert!((f - 1000.0).abs() < 5.0, "the tone again: {f} Hz");
    }


    /// Not a check: the three streams for 20 s of guest time, the
    /// firmware's tick polling them, for profiling the path on the build
    /// host (`cargo test --release -p ic7300 bench_ -- --ignored`).
    #[test]
    #[ignore]
    fn bench_audio_link() {
        let mut l = Link::new(Rig::new()).with_fmt();
        let r = &mut l.r;
        let ch4 = map::DMAC_BASE + 4 * 0x40;
        r.w(map::DMARS_BASE + 8, 4, 0xe6 << 16 | 0xe1);
        r.w(ch4 + 0x2c, 4, 0x6122_2264);
        for (k, v) in [BUF + 4 * SET, map::SSIF0_BASE + 0x18, SET, BUF + 5 * SET, map::SSIF0_BASE + 0x18, SET].into_iter().enumerate() {
            r.w(ch4 + 4 * k as u32, 4, v);
        }
        r.w(ch4 + 0x28, 4, 1);
        r.w(map::SSIF0_BASE, 4, 3);
        r.m = Ram::new(map::RAM_BASE, 0x2000);
        static T0: std::sync::OnceLock<std::time::Instant> = std::sync::OnceLock::new();
        T0.get_or_init(std::time::Instant::now);
        l.r.b.soc.clock = || T0.get().unwrap().elapsed().as_nanos() as u64;
        let t = std::time::Instant::now();
        for _ in 0..80_000 {
            l.r.run(l.r.t + 250_000);
            for ch in [CH3, ch4, CH5] {
                if l.r.r(ch + 0x24, 4) & 0x20 != 0 {
                    l.r.w(ch + 0x28, 4, 0x20);
                }
            }
        }
        let s = l.r.b.soc.dma_stats;
        std::println!("{:?} for 20 s: {} passes, {} words; ns in run/requests/devices/after {:?}", t.elapsed(), s.0, s.1, l.r.b.soc.dma_ticks);
    }

}

// The radio's clock for hv's network time (hv's netclock.rs). Down here so
// that no line above moves.
impl Board {
    /// The real-time clock the firmware reads its date and time from.
    pub fn rtc(&mut self) -> &mut parts::rx8803::Rx8803 {
        &mut self.parts.rtc
    }
}
