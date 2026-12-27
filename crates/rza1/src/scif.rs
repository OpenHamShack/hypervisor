//! SCIF, the UART with 16-byte FIFOs: one instance per channel (SCIF0-7,
//! `map::SCIF0_BASE` + 0x800 n).
//!
//! On the IC-7300, SCIF0 is CI-V (a single wire: every byte sent comes
//! back), SCIF1 the service link, SCIF3 the front panel and SCIF5 the
//! DSP's command link. Which channel is what is the radio's business; this
//! model knows only its channel number, for its GIC IDs.
//!
//! Ported from icom-emu hw/rza1/scif.c, but where that model held one
//! byte and reported both FIFOs empty, this one has the part's FIFOs and
//! flag rules, because the hypervisor has no QEMU chardev pacing to hide
//! behind and its far ends (the front panel, the DSP) are byte streams:
//!
//! - **Transmit:** FTDR fills a 16-byte FIFO; a byte moves into the shift
//!   register at once if it is idle, and comes out of `tx_take` when its
//!   last stop bit has gone, one byte time (from SMR, BRR and SEMR, at
//!   P1 phi) later. TDFE is set whenever a move leaves the FIFO at or
//!   below its trigger (FCR.TTRG); TEND when FIFO and shift register are
//!   both empty.
//! - **Receive:** `rx_push` puts bytes on the wire, and they reach the
//!   FIFO one byte time apart. icom-emu learnt this the hard way: a
//!   frame handed over at once lost bytes to an IC-9700 ISR that reads
//!   FRDR until the FIFO is empty and keeps the last, and dropped one CI-V
//!   command in eight. RDF is set at the FCR.RTRG level; DR when fewer
//!   bytes than that, but at least one, wait and the line has been quiet
//!   15 ETU since the last stop bit (`dr_due`: never on an empty FIFO,
//!   which stock E1.50's SCIF4 driver proves). A byte arriving to a full
//!   FIFO is lost and sets LSR.ORER, as on the part.
//! - **Flags are the part's:** TDFE, TEND, RDF, DR (and ORER) clear only
//!   by writing 0 after reading 1, and TDFE/RDF/DR refuse to clear while
//!   their condition still holds. This replaces icom-emu's workarounds
//!   (an FSR write that did nothing, FRDR reads that dropped RXI, forced
//!   lower-then-raise edges): those existed because QEMU's lines were
//!   edges in practice; here each line is a level recomputed by `update`,
//!   and the virtual GIC sees exactly the part's condition.
//! - **Interrupts are levels:** TXI = TIE & TDFE, RXI = RIE & (RDF | DR),
//!   ERI = (RIE | REIE) & ER, BRI = (RIE | REIE) & (BRK | ORER).
//!
//! Bytes pushed while the receiver is off (SCR.RE = 0) wait on the wire
//! until it is turned on, rather than being lost as a real line would
//! lose them: the far-end models answer the moment they are spoken to,
//! sometimes before the firmware has enabled its receiver, and a dropped
//! answer there is a hang rather than a retry.
//!
//! **Clocked-synchronous mode** (SMR.C/A = 1; the IC-7300 runs SCIF5, its
//! DSP command link, this way with SMR = 0x80, SCR.CKE = 00 and FCR =
//! 0x70), from the RZ/A1H hardware manual's SCIF chapter (R01UH0403EJ
//! 14.3-14.5):
//!
//! - A character is 8 bits, no start, stop or parity, at B = P1 / (4 *
//!   4^CKS * (BRR + 1)) (the manual's N = P1 / (8 * 2^(2n-1) * B) - 1);
//!   SEMR's ABCS and BGDM apply to asynchronous mode only. BRR 7 at 64 MHz
//!   is 2 Mbit/s, 4 us a byte where asynchronous 8N1 would take 40.
//! - CKE 0x: internal clock, SCK an output. The SCIF is the master, so
//!   nothing arrives unless it clocks: while TE is set the clock runs for
//!   each transmitted byte and, with RE also set, every byte shifted out
//!   shifts one in; with RE alone it runs while the receive FIFO holds
//!   fewer bytes than its trigger and stops there (14.4.3 (2)). That
//!   stop is what frames the IC-7300's DSP reads: the firmware arms, sets
//!   RE, and gets exactly a trigger's worth of bytes per RXI. Here
//!   `rx_push` loads the far end's shift register (the `line`); a byte
//!   clocked in when the far end has nothing loaded reads 0xFF, counted
//!   in `rx_idle`, so glue that loads its answer late shows up as a count
//!   rather than as a hang.
//! - CKE 10: external clock, SCK an input. The far end clocks: each byte
//!   it pushes is one character of its clock, received if RE is set and,
//!   if TE is set, shifting one transmitted byte out at the same moment;
//!   a far end that wants to read the SCIF without sending pushes filler.
//!   Pushed bytes are one byte time apart, at `set_external_clock_hz` (or
//!   the BRR rate until that is called).
//! - RTRG reads 1, 2, 8, 14 rather than 1, 4, 8, 14 (FCR 0x70 is a
//!   trigger of 2). TDFE and TEND behave as in asynchronous mode. DR is
//!   never set ("In clock synchronous mode, this bit is not set to 1") and
//!   RXI is RDF alone; PER, FER, BRK and ER do not exist. A byte that
//!   finds the FIFO full is lost and sets ORER, and nothing more is
//!   received until ORER is cleared.
//!
//! That DR rule is the one the IC-7300 needs most. Its SCIF5 RX ISR
//! (v1.42 0x200b2950) clears only RDF, by read-modify-write of FSR, and
//! re-enables RE when it holds fewer than four bytes: modelled as
//! asynchronous, a short frame set DR, DR was written back as 1 and never
//! cleared, and RXI stayed high for good.
//!
//! The far end, for the radio's board code:
//! `rx_push(now_ns, byte) -> bool`, `rx_backlog() -> usize`,
//! `rx_discard() -> usize`, `tx_take(now_ns) -> Option<u8>`,
//! `set_echo(bool)`, `set_external_clock_hz(hz)`, `byte_time_ns()`.
//! They change state the GIC has not seen yet: the board calls `update`
//! (or lets `next_event_ns` bring it) after pushing.
//!
//! DMA: `dma_tx_request` / `dma_rx_request` are the part's TXI/RXI
//! conditions as DMA requests (DMARS `map::dmars(SCIF0_DMA_MID, n, RID)`).
//! The IC-7300 services its SCIFs from interrupts; the IC-705 and IC-9700
//! feed SCIF3 FTDR by DMA. Data moves through the ordinary registers.
//!
//! **Flag lag** (`flag_lag_reads`, opt-in per radio through
//! `SocParams::scif_flag_lag`): on a real IC-9700 SCIF0's DR and RDF can
//! still read set just after the write that cleared them (companion firmware
//! project, 2 Dec 2026), so a tight loop that trusts the flag while SCFDR's
//! receive count is 0 pops an empty FIFO and gets a garbage byte (00, 29,
//! 3c, e3 seen there; 0 here). With a lag of n, a DR or RDF that a write
//! has just cleared reads set for the next n reads of the channel's
//! registers; the interrupt lines follow the real flags. A driver that
//! trusts SCFDR's count is unaffected. Opt-in, and off on every radio:
//! stock E1.50 with a lag of 3 lost a CI-V setting under QEMU without
//! ever popping an empty FIFO (`empty_pops` stayed 0), so its driver
//! reacts to the flag in some other way that the lag as modelled breaks
//! and the radio, evidently, does not.
//!
//! **Strict transmitter**, two opt-ins per channel, set by the board: the
//! two TEND rules of 14.3.7, which the model before 15 Dec 2026 bent the
//! forgiving way.
//!
//! - `strict_te`: clearing TE initialises the shift register, so a byte
//!   still going out never reaches the far end (`tx_abandoned` counts
//!   them), and TEND sets. Forgiving, a driver that cleared TE as soon as
//!   its last FTDR write was taken worked here and loses its last byte on
//!   the radio. On for the IC-9700.
//! - `strict_tend`: writing FTDR does not clear TEND; only writing 0 after
//!   reading 1 does (the manual's Figure 14.13 clears it after each write,
//!   and warns that TEND is no end flag when DMA feeds FTDR). Faithful,
//!   but off on every radio: hv's DMAC refills a TXI-paced FIFO when the
//!   hypervisor next services the channel, not the instant the shift
//!   register empties, so a DMA-fed frame here is longer than on the part.
//!   Stock E1.50 sends its SUB frames by DMA, times them with an MTU4
//!   compare of N byte times and then checks TEND; with a stale TEND it
//!   stopped TE early, and with `strict_te` lost the tails of its 22-byte
//!   control blocks (QEMU, 15 Dec 2026: 4 SUB frames against 7, every
//!   FC 00 block missing). The forgiving TEND is what absorbs that
//!   latency, so it stays until the DMAC refill is timed from the byte.
//!
//! `txd_pin` is the level the TxD function drives, for a board whose pin
//! mux decides whether that or the port latch reaches the wire.
//!
//! Not modelled: parity and framing errors and break (the wire is
//! perfect, so ER, BRK, FER and PER are never set by anything the wire
//! does - `test_latch_brk_and_orer`, a test-only injector for fw_try
//! --test-scif4-latched-err, sets BRK and ORER directly, and BRI/ERI/RXI
//! still derive from them in `lines()` exactly as from a genuine error),
//! the modem-control pins
//! (SPTR is storage), SCK as a pin (no GPIO sees the clock), and a
//! synchronous byte cut short by RE or TE clearing part-way: it is
//! abandoned whole and its far-end byte stays loaded.

use crate::fifo::Fifo;
use crate::map;
use hv_core::mmio::{Ctx, Device, Io};

pub const FIFO_DEPTH: usize = 16;
/// Bytes the far end may have on the wire ahead of the receiver: a whole
/// front-panel or DSP frame and then some.
pub const LINE_DEPTH: usize = 256;
/// Transmitted bytes waiting for `tx_take`; beyond this the oldest are
/// kept and new ones counted in `tx_dropped`.
pub const OUT_DEPTH: usize = 256;

const SMR: u32 = 0x00;
const BRR: u32 = 0x04;
const SCR: u32 = 0x08;
const FTDR: u32 = 0x0c;
const FSR: u32 = 0x10;
const FRDR: u32 = 0x14;
const FCR: u32 = 0x18;
const FDR: u32 = 0x1c;
const SPTR: u32 = 0x20;
const LSR: u32 = 0x24;
const EMR: u32 = 0x28;

pub const FSR_DR: u16 = 1 << 0;
pub const FSR_RDF: u16 = 1 << 1;
pub const FSR_PER: u16 = 1 << 2;
pub const FSR_FER: u16 = 1 << 3;
pub const FSR_BRK: u16 = 1 << 4;
pub const FSR_TDFE: u16 = 1 << 5;
pub const FSR_TEND: u16 = 1 << 6;
pub const FSR_ER: u16 = 1 << 7;

pub const SCR_REIE: u16 = 1 << 3;
pub const SCR_RE: u16 = 1 << 4;
pub const SCR_TE: u16 = 1 << 5;
pub const SCR_RIE: u16 = 1 << 6;
pub const SCR_TIE: u16 = 1 << 7;
/// CKE = 10: external clock (SCK an input). 00 and 01 are both internal.
const SCR_CKE_EXT: u16 = 1 << 1;

const FCR_LOOP: u16 = 1 << 0;
const FCR_RFRST: u16 = 1 << 1;
const FCR_TFRST: u16 = 1 << 2;

const LSR_ORER: u16 = 1 << 0;

const SPTR_SPB2DT: u16 = 1 << 0;
const SPTR_SPB2IO: u16 = 1 << 1;
/// RTSDT and CTSDT read their pins whatever RTSIO/CTSIO say (manual
/// 14.3.11), and no IC-9700 board net drives RTS or CTS: they read high,
/// as the reset value H'0050 and the radio's census at the SD hook's
/// hand-over (SCSPTR 0x0053 on SCIF0-5 after stock wrote 3; 15 Dec 2026)
/// both show.
const SPTR_PINS_HIGH: u16 = 0x50;

const SMR_CKS: u16 = 3;
const SMR_STOP: u16 = 1 << 3;
const SMR_PE: u16 = 1 << 5;
const SMR_CHR: u16 = 1 << 6;
pub const SMR_CA: u16 = 1 << 7;

const EMR_ABCS: u16 = 1 << 0;
const EMR_BGDM: u16 = 1 << 7;

/// The four GIC lines of one channel.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct ScifIrqs {
    pub bri: u32,
    pub eri: u32,
    pub rxi: u32,
    pub txi: u32,
}

impl ScifIrqs {
    pub const fn channel(n: u32) -> ScifIrqs {
        let b = map::SCIF0_BRI_IRQ + map::SCIF_IRQ_STRIDE * n;
        ScifIrqs { bri: b, eri: b + 1, rxi: b + 2, txi: b + 3 }
    }
}

/// Passive wire observations; retains times and framing state, never text.
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
#[derive(Default)]
pub struct BootObservations {
    pub first_line_ns: Option<u64>,
    pub first_civ_reply_ns: Option<u64>,
    text_len: u32,
    text_invalid: bool,
    frame_len: u32,
    destination: u8,
    source: u8,
}
impl BootObservations {
    pub fn byte(&mut self, t: u64, b: u8) {
        if self.first_line_ns.is_none() {
            if b == b'\r' || b == b'\n' {
                if self.text_len > 0 && !self.text_invalid { self.first_line_ns = Some(t); }
                self.text_len = 0; self.text_invalid = false;
            } else {
                self.text_len = self.text_len.saturating_add(1);
                self.text_invalid |= !(0x20..0x7f).contains(&b) && b != b'\t';
            }
        }
        if self.first_civ_reply_ns.is_some() { return; }
        if b == 0xfe {
            self.frame_len = if self.frame_len == 1 || self.frame_len == 2 {2} else {1};
        } else if self.frame_len >= 2 {
            if b == 0xfd {
                // Addressed radio -> controller frame with a payload. Echoes
                // (controller -> radio) and broadcasts cannot satisfy this.
                if self.frame_len >= 5 && (0xe0..=0xef).contains(&self.destination) && self.source > 0 && self.source < 0xe0 {
                    self.first_civ_reply_ns = Some(t);
                }
                self.frame_len = 0;
            } else {
                if self.frame_len == 2 { self.destination = b; }
                if self.frame_len == 3 { self.source = b; }
                self.frame_len += 1;
                if self.frame_len > 256 { self.frame_len = 0; }
            }
        } else { self.frame_len = 0; }
    }
}


#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 3))]
pub struct Scif {
    /// Optional board-owned synchronous slave. Each physical byte pauses
    /// here until the board supplies MISO, including unsolicited RE clocks.
    wire_slave: bool,
    wire_pending: Option<(u64, Option<u8>, bool)>,
    channel: u32,
    pub boot: BootObservations,
    irqs: ScifIrqs,
    pclk_hz: u64,

    smr: u16,
    brr: u8,
    scr: u16,
    fcr: u16,
    sptr: u16,
    emr: u16,
    fsr: u16,
    lsr: u16,
    /// Flags read as 1 since they were last cleared: only these clear on
    /// a 0 write, as on the part.
    fsr_seen: u16,
    lsr_seen: u16,

    txf: Fifo<FIFO_DEPTH>,
    rxf: Fifo<FIFO_DEPTH>,
    /// The byte in the transmit shift register and when it finishes.
    tsr: Option<(u8, u64)>,
    out: Fifo<OUT_DEPTH>,
    pub tx_dropped: u32,
    /// Bytes on the wire towards the receiver, and when the first finishes.
    line: Fifo<LINE_DEPTH>,
    line_end: u64,
    /// When the last character's stop bit ended (asynchronous): DR's 15
    /// ETU run from here.
    last_rx_ns: u64,
    echo: bool,
    /// Synchronous, internal clock, receive only: when the byte being
    /// clocked in completes. None while the clock is stopped.
    rclk_end: Option<u64>,
    /// Synchronous bytes clocked in while the far end had nothing loaded.
    pub rx_idle: u32,
    /// Completed internal-master receive-only byte clocks, including idle
    /// filler. A synchronous peer also receives MOSI on these clocks.
    sync_rx_clocks: u32,
    /// Synchronous, internal clock, receive only: clock a byte only when
    /// the far end has one loaded (`set_sync_rx_waits_for_data`).
    rx_waits: bool,
    ext_clock_hz: u32,
    /// Synchronous receive-only: the far end's loaded bytes arrive at the
    /// access that starts the clock, not a byte time later (`set_instant_sync_rx`).
    instant_sync_rx: bool,
    /// FRDR was read while RE was off, since the last SCR write that left
    /// RE off: the shape of a receive ISR that stops the clock, drains and
    /// restarts it (`set_instant_sync_rx` says why that one is paced).
    drained_while_off: bool,
    /// The receive clock was restarted by such an ISR: its next byte takes
    /// the byte time even under `instant_sync_rx`.
    paced_restart: bool,

    /// Reads for which a just-cleared DR/RDF still reads set (module
    /// comment, "Flag lag"); 0 is the part as documented.
    pub flag_lag_reads: u8,
    lagging: u16,
    lag_left: u8,
    /// FRDR reads that found the receive FIFO empty (and returned 0): a
    /// driver that pops on a flag rather than SCFDR's count shows here.
    pub empty_pops: u32,

    /// The transmitter as the manual has it (module comment, "Strict
    /// transmitter"); off, the older forgiving behaviour.
    pub strict_te: bool,
    pub strict_tend: bool,
    /// Strict: bytes that were in the shift register when TE was cleared,
    /// so never reached the far end.
    pub tx_abandoned: u32,
    /// TxD's level while TE is set: mark from TE's rising edge, then the
    /// last character's MSB (14.4.3: "the communication line remains in the
    /// state of the MSB").
    txd_msb: bool,

    /// Line levels the GIC was last told (bit per BRI, ERI, RXI, TXI).
    levels: u8,
    now_ns: u64,
}

impl Scif {
    /// A register's value as a guest read would give it, without the read's
    /// side effects (hv's f9aleave hook: one snapshot must not disturb the run).
    /// No time is advanced: the state as of the last access or deadline.
    /// FSR/LSR without arming their read-before-clear; FRDR/FTDR refused.
    pub fn peek(&self, offset: u32) -> Option<u32> {
        Some(match offset {
            SMR => self.smr as u32,
            BRR => self.brr as u32,
            SCR => self.scr as u32,
            FSR => (self.fsr | self.lagging) as u32,
            FCR => self.fcr as u32,
            FDR => ((self.txf.len() as u32) << 8) | self.rxf.len() as u32,
            SPTR => (self.sptr | SPTR_PINS_HIGH) as u32,
            LSR => self.lsr as u32,
            EMR => self.emr as u32,
            _ => return None,
        })
    }

    /// Channel `n` (0-7), its baud generator clocked at `pclk_hz` (P1 phi:
    /// 64 MHz on the IC-7300, twice the OSTM's 32 MHz P0 phi).
    pub const fn new(n: u32, pclk_hz: u32) -> Scif {
        Scif {
            wire_slave: false,
            wire_pending: None,
            channel: n,
            boot: BootObservations { first_line_ns: None, first_civ_reply_ns: None, text_len: 0, text_invalid: false, frame_len: 0, destination: 0, source: 0 },
            irqs: ScifIrqs::channel(n),
            pclk_hz: pclk_hz as u64,
            smr: 0,
            brr: 0xff,
            scr: 0,
            fcr: 0,
            sptr: 0,
            emr: 0,
            fsr: FSR_TEND | FSR_TDFE,
            lsr: 0,
            fsr_seen: 0,
            lsr_seen: 0,
            txf: Fifo::new(),
            rxf: Fifo::new(),
            tsr: None,
            out: Fifo::new(),
            tx_dropped: 0,
            line: Fifo::new(),
            line_end: 0,
            last_rx_ns: 0,
            echo: false,
            rclk_end: None,
            rx_idle: 0,
            sync_rx_clocks: 0,
            rx_waits: false,
            ext_clock_hz: 0,
            instant_sync_rx: false,
            drained_while_off: false,
            paced_restart: false,
            flag_lag_reads: 0,
            lagging: 0,
            lag_left: 0,
            empty_pops: 0,
            strict_te: false,
            strict_tend: false,
            tx_abandoned: 0,
            txd_msb: true,
            levels: 0,
            now_ns: 0,
        }
    }

    pub fn channel(&self) -> u32 {
        self.channel
    }

    pub fn set_wire_slave(&mut self, attached: bool) { self.wire_slave = attached; }

    /// (wire time, transmitted byte or GPIO MOSI, receiver enabled).
    pub fn take_wire_clock(&mut self, now_ns: u64) -> Option<(u64, Option<u8>, bool)> {
        self.advance(now_ns);
        self.wire_pending
    }

    pub fn complete_wire_clock(&mut self, miso: u8) {
        if let Some((time, _, receiving)) = self.wire_pending.take() {
            if receiving { self.receive(time, miso); }
            self.gate_rx_clock(time);
        }
    }

    pub fn irqs(&self) -> ScifIrqs {
        self.irqs
    }

    /// One character on the wire. Asynchronous: start bit, data, parity,
    /// stop bits, at B = P1 / (32 * 4^CKS * (BRR + 1)), doubled by
    /// SEMR.ABCS and again by SEMR.BGDM. Synchronous: 8 bits at B = P1 /
    /// (4 * 4^CKS * (BRR + 1)), or at the external clock once the far end
    /// has said what it is.
    pub fn byte_time_ns(&self) -> u64 {
        if self.sync() {
            if self.ext_clock() && self.ext_clock_hz != 0 {
                return (8 * 1_000_000_000 / self.ext_clock_hz as u64).max(1);
            }
            let div = 4u64 << (2 * (self.smr & SMR_CKS));
            return (div * (self.brr as u64 + 1) * 8 * 1_000_000_000 / self.pclk_hz.max(1)).max(1);
        }
        let bits = self.async_bits();
        let mut div = 32u64 << (2 * (self.smr & SMR_CKS));
        if self.emr & EMR_ABCS != 0 {
            div /= 2;
        }
        if self.emr & EMR_BGDM != 0 {
            div /= 2;
        }
        (div * (self.brr as u64 + 1) * bits * 1_000_000_000 / self.pclk_hz.max(1)).max(1)
    }

    /// Clocked-synchronous mode (SMR.C/A).
    pub fn sync(&self) -> bool {
        self.smr & SMR_CA != 0
    }

    /// Synchronous with SCK an input: the far end owns the clock.
    fn ext_clock(&self) -> bool {
        self.sync() && self.scr & SCR_CKE_EXT != 0
    }

    /// The rate of an external synchronous clock (CKE = 10): the far end's
    /// bytes are this far apart.
    pub fn set_external_clock_hz(&mut self, hz: u32) {
        self.ext_clock_hz = hz;
    }

    /// Unload whatever the far end had waiting for the receiver, returning
    /// how many bytes that was. A synchronous far end that reloads its
    /// shift register at a frame sync (the IC-7300's DSP) calls this first,
    /// so an answer the firmware never clocked out cannot run into the
    /// next one.
    pub fn rx_discard(&mut self) -> usize {
        let n = self.line.len();
        self.line.clear();
        n
    }

    /// A single-wire bus (the IC-7300's CI-V jack): every byte sent comes
    /// back into the receiver as it finishes. The firmware's CI-V sender
    /// waits for that echo before the next byte (collision detection). If
    /// the far end is sending at that moment, the echo is lost, as in a
    /// real collision.
    /// Synchronous, internal clock, receive only: a byte the far end has
    /// loaded is in the FIFO when the access that starts the clock (RE set,
    /// or a read that takes the FIFO below its trigger) returns, rather than
    /// one byte time later (4 us at 2 Mbit/s). Off by default.
    ///
    /// Why: the IC-9700 receives its sub CPU's reply on SCIF3 a byte or two
    /// per RE, with an MTU2 timeout of 50 us armed around each. A byte time
    /// later means a timer event at the hypervisor, and while the guest's
    /// OpenVG drawing keeps those events busy for milliseconds the timeout
    /// wins: the transactions failed for the whole opening screen, and the
    /// radio reported its sub CPU's version wrong. 4 us early is invisible
    /// to the firmware; a lost reply is not. Idle filler (nothing loaded)
    /// still takes its byte time.
    ///
    /// Except a restart from inside the receive ISR (RE cleared, FRDR
    /// drained, RE set again: `drained_while_off`), which takes the real
    /// byte time. Instant there, the next byte's RXI is pending before the
    /// ISR returns and tail-chains through the whole reply, so nothing of
    /// lower priority runs: on 9 Dec 2026 the IC-9700's RTX drain (SGI0,
    /// priority 0xf0, below RXI3's 0x18) starved for 3.5 ms, its 16-entry
    /// ISR-post FIFO overflowed and E1.50 stopped in os_error(2) at
    /// 0x20106dac whenever traced builds made each RXI ~37 us. On the part
    /// the 4 us byte lets it in. Turning instant off altogether instead
    /// broke the first byte again (the companion firmware project's TX twins took a guest
    /// watchdog reset at 318 s), so only the in-ISR restart is paced.
    pub fn set_instant_sync_rx(&mut self, on: bool) {
        self.instant_sync_rx = on;
    }

    pub fn set_echo(&mut self, on: bool) {
        self.echo = on;
    }

    /// TEST ONLY (fw_try --test-scif4-latched-err): latch FSR.BRK and
    /// LSR.ORER as a real break or FIFO overrun would, without a byte on
    /// the wire. This model's wire is otherwise perfect (module comment:
    /// "parity and framing errors and break ... are never set"), so
    /// nothing else here can reach the state silicon can latch while a
    /// loader still polls (SCR with neither RIE nor REIE): `lines()`
    /// raises BRI the instant the guest's own SCR write enables one of
    /// them, from whichever of BRK/ORER is already set, exactly as it
    /// would for a flag set by a genuine wire error.
    pub fn test_latch_brk_and_orer(&mut self) {
        self.fsr |= FSR_BRK;
        self.lsr |= LSR_ORER;
    }

    /// For a synchronous link whose far end paces itself: with RE alone and
    /// the internal clock, a byte is clocked in only while the far end has
    /// one loaded, instead of the idle line reading 0xFF.
    ///
    /// Why: the IC-705's sub CPU on SCIF3 (SMR 0x80, SCR 0x50, trigger 1)
    /// streams its 54-byte status one "FC offset value FE" frame at a
    /// time, and its parser takes 0xFF as an escape. The firmware keeps RE
    /// on and takes one byte per RXI, so a free-running clock would hand it
    /// hundreds of thousands of 0xFF bytes a second. On the board the sub
    /// CPU's readiness (SCACK) and the main CPU's clock are what stop
    /// that; the link's timing is not modelled, so the far end's having a
    /// byte stands for it. icom-emu's QEMU machine behaves the same way
    /// seen from the guest (one byte per frame, nothing between). Off by
    /// default: the IC-7300's DSP link wants the idle bytes.
    pub fn set_sync_rx_waits_for_data(&mut self, on: bool) {
        self.rx_waits = on;
    }

    /// Whether the CPU has enabled reception without transmission. A
    /// synchronous peer can prepare a new frame when the master listens;
    /// queued bytes remain intact while its clock is stopped.
    pub fn receive_only(&self) -> bool {
        self.scr & (SCR_RE | SCR_TE) == SCR_RE
    }

    /// What the TxD function drives, for a board that gives the pin to it
    /// (the IC-9700's P5_3): `None` while it drives nothing. TE set: mark,
    /// then each character's MSB once it has gone. TE clear: SCSPTR's
    /// SPB2DT if SPB2IO says to output it, else nothing (14.3.13, 14.6.5:
    /// "Until TE bit is set to 1 ... mark status is performed by the SPB2DT
    /// bit"). Bits inside a character are not levels here: the far end
    /// gets whole bytes from `tx_take`.
    pub fn txd_pin(&self) -> Option<bool> {
        if self.scr & SCR_TE != 0 {
            Some(self.txd_msb)
        } else if self.sptr & SPTR_SPB2IO != 0 {
            Some(self.sptr & SPTR_SPB2DT != 0)
        } else {
            None
        }
    }

    /// Drain observations of receive-only byte clocks. Transmit clocks
    /// are already delivered to the peer by `tx_take`.
    pub fn take_sync_rx_clocks(&mut self) -> u32 {
        core::mem::take(&mut self.sync_rx_clocks)
    }

    /// The far end sends `byte` at `now_ns`. False if the wire's queue is
    /// full (LINE_DEPTH), when the byte is not taken.
    pub fn rx_push(&mut self, now_ns: u64, byte: u8) -> bool {
        self.advance(now_ns);
        if !self.line.push(byte) {
            return false;
        }
        if self.line.len() == 1 {
            self.line_end = now_ns.max(self.now_ns) + self.byte_time_ns();
            if self.rx_waits {
                self.gate_rx_clock(self.now_ns);
            }
        }
        true
    }

    /// Bytes sent by the far end that the CPU has not yet read: still on
    /// the wire, or in the FIFO. A far end that must not get ahead of the
    /// firmware (icom-emu's front panel checked rx_pending) waits for 0.
    pub fn rx_backlog(&self) -> usize {
        self.line.len() + self.rxf.len()
    }

    /// The next byte that has finished going out of the transmitter.
    pub fn tx_take(&mut self, now_ns: u64) -> Option<u8> {
        self.advance(now_ns);
        self.out.pop()
    }

    /// The TXI condition, as a DMA request.
    pub fn dma_tx_request(&self) -> bool {
        self.scr & SCR_TIE != 0 && self.txf.len() <= self.tx_trigger()
    }

    /// The RXI condition, as a DMA request.
    pub fn dma_rx_request(&self) -> bool {
        self.scr & SCR_RIE != 0 && (self.rxf.len() >= self.rx_trigger() || self.dr_raises_rxi())
    }

    /// DR raises RXI "only in asynchronous mode" (14.5). DR is never set in
    /// synchronous mode, but one left from asynchronous use must not raise
    /// RXI after a switch either.
    fn dr_raises_rxi(&self) -> bool {
        !self.sync() && self.fsr & FSR_DR != 0
    }

    fn tx_trigger(&self) -> usize {
        [8, 4, 2, 0][((self.fcr >> 4) & 3) as usize]
    }

    /// RTRG's table differs by mode (SCFCR, 14.3.9): 01 is 4 bytes
    /// asynchronous but 2 synchronous.
    fn rx_trigger(&self) -> usize {
        let t = if self.sync() { [1, 2, 8, 14] } else { [1, 4, 8, 14] };
        t[((self.fcr >> 6) & 3) as usize]
    }

    /// Asynchronous character length in bits (ETU): start, data, parity,
    /// stop.
    fn async_bits(&self) -> u64 {
        1 + if self.smr & SMR_CHR != 0 { 7 } else { 8 } + (self.smr & SMR_PE != 0) as u64 + if self.smr & SMR_STOP != 0 { 2 } else { 1 }
    }

    /// 15 ETU of quiet before DR: 1.5 characters at 8N1 (the manual's
    /// note), 15 bit times whatever the format.
    fn dr_timeout_ns(&self) -> u64 {
        (self.byte_time_ns() * 15 / self.async_bits()).max(1)
    }

    /// When DR sets, if it is going to (SCFSR.DR, 14.3.7): "DR is set to
    /// 1 when SCFRDR contains less data than the specified receive trigger
    /// number, and the next data has not yet been received after the
    /// elapse of 15 ETU from the last stop bit". Asynchronous only ("In
    /// clock synchronous mode, this bit is not set to 1").
    ///
    /// Only with data waiting. "Less data than the trigger" could be read
    /// to include none, so that a channel with a trigger of 1 would see DR
    /// 15 ETU after every burst with its FIFO already drained; the same
    /// table's DR = 0 says otherwise ("no receive data remains in SCFRDR
    /// after receiving ended normally"), and so does stock E1.50. Its
    /// SCIF4 (front unit) runs a trigger of 1 with RIE set (init
    /// 0x2007b8fc: FCR 0x30), and its RX ISR (0x2007b684) drains the FIFO
    /// and then clears RDF alone by read-modify-write of FSR, writing back
    /// a DR read as 1 - DR is cleared only once, at init. Modelled on an
    /// empty FIFO (15 Dec 2026), that ISR took RXI4 117,771 times in a few
    /// seconds under QEMU and the UI tick stopped; the radio runs it
    /// all day. So the empty-FIFO reading is not the part, and ohs9700
    /// 72f7de3's silicon black screen, blamed on it (OHS PR #189), has
    /// some other cause: 72f7de3 also runs clean here.
    fn dr_due(&self) -> Option<u64> {
        let n = self.rxf.len();
        if self.sync() || n == 0 || n >= self.rx_trigger() || self.fsr & FSR_DR != 0 {
            return None;
        }
        Some(self.last_rx_ns + self.dr_timeout_ns())
    }

    /// Move the next FIFO byte into the shift register at `t`.
    fn load(&mut self, t: u64) {
        if self.tsr.is_some() || self.scr & SCR_TE == 0 {
            return;
        }
        if let Some(b) = self.txf.pop() {
            // On an external clock the byte goes when the far end clocks
            // it (`advance`), not on a time of its own.
            let end = if self.ext_clock() { u64::MAX } else { t + self.byte_time_ns() };
            self.tsr = Some((b, end));
            if self.txf.len() <= self.tx_trigger() {
                self.fsr |= FSR_TDFE;
            }
        }
    }

    fn receive(&mut self, t: u64, b: u8) {
        // Synchronous reception stops at an overrun until ORER is cleared
        // (14.4.3 (3), "further reception is prevented").
        if self.sync() && self.lsr & LSR_ORER != 0 {
            return;
        }
        if !self.sync() {
            // A character's stop bit, kept or overrun.
            self.last_rx_ns = t;
        }
        if self.rxf.push(b) {
            if self.rxf.len() >= self.rx_trigger() {
                self.fsr |= FSR_RDF;
            }
        } else {
            self.lsr |= LSR_ORER;
        }
    }

    /// When the receiver next completes a byte, if it is going to.
    fn rx_due(&self) -> Option<u64> {
        if !self.sync() {
            (self.scr & SCR_RE != 0 && !self.line.is_empty()).then_some(self.line_end)
        } else if self.ext_clock() {
            (self.scr & (SCR_RE | SCR_TE) != 0 && !self.line.is_empty()).then_some(self.line_end)
        } else {
            self.rclk_end
        }
    }

    /// The far end's next byte as the internal clock shifts it in: what it
    /// loaded, or the idle line.
    fn clock_in(&mut self) -> u8 {
        self.line.pop().unwrap_or_else(|| {
            self.rx_idle += 1;
            0xff
        })
    }

    /// The synchronous internal clock with RE alone runs while the FIFO
    /// holds fewer than the trigger (14.4.3 (2)), and not through an
    /// overrun. With TE set it runs for transmission instead.
    fn rx_clock_runs(&self) -> bool {
        self.sync()
            && !self.ext_clock()
            && self.receive_only()
            && self.rxf.len() < self.rx_trigger()
            && self.lsr & LSR_ORER == 0
            && self.fcr & FCR_RFRST == 0
            && !(self.rx_waits && self.line.is_empty())
            && self.wire_pending.is_none()
    }

    /// Start or stop the receive-only clock after anything that can change
    /// its condition. A byte under way when it stops is abandoned whole.
    fn gate_rx_clock(&mut self, t: u64) {
        match (self.rclk_end, self.rx_clock_runs()) {
            (None, true) => {
                let instant = self.instant_sync_rx && !self.line.is_empty() && !self.paced_restart;
                let lead = if instant { 0 } else { self.byte_time_ns() };
                self.rclk_end = Some(t + lead);
            }
            (Some(_), false) => self.rclk_end = None,
            _ => {}
        }
    }

    /// The transmit shift register finished at `t`.
    fn shifted_out(&mut self, t: u64, b: u8) {
        self.txd_msb = b & 0x80 != 0;
        if self.fcr & FCR_LOOP != 0 {
            if self.scr & SCR_RE != 0 {
                self.receive(t, b);
            }
        } else {
            if self.wire_slave && self.sync() && !self.ext_clock() {
                self.wire_pending = Some((t, Some(b), self.scr & SCR_RE != 0));
            } else {
            if !self.sync() { self.boot.byte(t, b); }
            if !self.out.push(b) {
                self.tx_dropped += 1;
            }
            if self.sync() {
                // Internal clock: the byte that went out clocked one in.
                // (On an external clock the far end's own byte, in
                // `advance`, is the one received.)
                if self.scr & SCR_RE != 0 && !self.ext_clock() {
                    let r = self.clock_in();
                    self.receive(t, r);
                }
            } else if self.echo && self.scr & SCR_RE != 0 && self.line.is_empty() {
                self.receive(t, b);
            }
            }
        }
        self.load(t);
        if self.tsr.is_none() && self.txf.is_empty() {
            self.fsr |= FSR_TEND;
        }
    }

    /// Play the wire forward to `now`, events in time order (the order
    /// matters only for the echo, which lands while the far end talks).
    pub(crate) fn advance(&mut self, now: u64) {
        let now = now.max(self.now_ns);
        loop {
            if self.wire_pending.is_some() { break; }
            let tx = self.tsr.map(|(_, t)| t).filter(|&t| t <= now);
            let rx = self.rx_due().filter(|&t| t <= now);
            // DR in its place among the wire's events, so an access long
            // after a gap still sees the DR the gap raised before the next
            // character arrived.
            if let Some(d) = self.dr_due().filter(|&d| d <= now)
                && tx.is_none_or(|t| d <= t)
                && rx.is_none_or(|r| d < r)
            {
                self.set_dr();
                continue;
            }
            match (tx, rx) {
                (Some(t), r) if r.is_none_or(|r| t <= r) => {
                    let (b, _) = self.tsr.take().unwrap_or_default();
                    self.shifted_out(t, b);
                }
                (_, Some(t)) if self.sync() && !self.ext_clock() => {
                    self.rclk_end = None;
                    self.paced_restart = false;
                    self.sync_rx_clocks = self.sync_rx_clocks.saturating_add(1);
                    if self.wire_slave {
                        self.wire_pending = Some((t, None, true));
                        continue;
                    }
                    let b = self.clock_in();
                    self.receive(t, b);
                    self.gate_rx_clock(t);
                }
                (_, Some(t)) => {
                    let b = self.line.pop().unwrap_or(0);
                    if self.ext_clock() {
                        // One character of the far end's clock: received if
                        // RE is set, and it shifts out what TSR holds.
                        if self.scr & SCR_RE != 0 {
                            self.receive(t, b);
                        }
                        if let Some((o, _)) = self.tsr.take() {
                            self.shifted_out(t, o);
                        }
                    } else {
                        self.receive(t, b);
                    }
                    self.line_end = t + self.byte_time_ns();
                }
                _ => break,
            }
        }
        if self.dr_due().is_some_and(|t| t <= now) {
            self.set_dr();
        }
        self.now_ns = now;
    }

    fn set_dr(&mut self) {
        self.fsr |= FSR_DR;
    }

    fn lines(&self) -> u8 {
        let rie = self.scr & SCR_RIE != 0;
        let eie = rie || self.scr & SCR_REIE != 0;
        let bri = eie && (self.fsr & FSR_BRK != 0 || self.lsr & LSR_ORER != 0);
        let eri = eie && self.fsr & FSR_ER != 0;
        let rxi = rie && (self.fsr & FSR_RDF != 0 || self.dr_raises_rxi());
        let txi = self.scr & SCR_TIE != 0 && self.fsr & FSR_TDFE != 0;
        bri as u8 | (eri as u8) << 1 | (rxi as u8) << 2 | (txi as u8) << 3
    }

    fn write_fsr(&mut self, v: u16) {
        // A 0 clears a flag read as 1, unless its condition still holds.
        let mut clear = !v & self.fsr_seen & self.fsr;
        if self.txf.len() <= self.tx_trigger() {
            clear &= !FSR_TDFE;
        }
        if self.rxf.len() >= self.rx_trigger() {
            clear &= !FSR_RDF;
        }
        if !self.rxf.is_empty() {
            clear &= !FSR_DR;
        }
        if self.tsr.is_none() && self.txf.is_empty() {
            clear &= !FSR_TEND;
        }
        self.fsr &= !clear;
        self.fsr_seen &= self.fsr;
        if self.flag_lag_reads > 0 && clear & (FSR_DR | FSR_RDF) != 0 {
            self.lagging = clear & (FSR_DR | FSR_RDF);
            self.lag_left = self.flag_lag_reads;
        }
    }

    fn write_scr(&mut self, v: u16) {
        let old = self.scr;
        self.scr = v;
        if v & SCR_RE == 0 {
            self.drained_while_off = false;
        } else if old & SCR_RE == 0 {
            self.paced_restart = core::mem::take(&mut self.drained_while_off);
        }
        if v & SCR_TE != 0 && old & SCR_TE == 0 {
            self.txd_msb = true; // "the TxD pin will go to the mark state"
            self.load(self.now_ns);
        }
        // Strict: clearing TE initialises the shift register, so a byte
        // still going out is lost, and sets TEND (14.3.7, TEND's setting
        // conditions; 14.4.2 (3): "Clearing TE to 0 initializes the
        // transmit shift register"). The FIFO keeps what it holds.
        if self.strict_te && v & SCR_TE == 0 && old & SCR_TE != 0 {
            if self.tsr.take().is_some() {
                self.tx_abandoned += 1;
            }
            self.fsr |= FSR_TEND;
        }
        // The first waiting byte starts now (see the module comment), on an
        // external clock whichever of RE and TE lets it move.
        let moves = if self.ext_clock() { SCR_RE | SCR_TE } else { SCR_RE };
        if v & moves != 0 && old & moves == 0 && !self.line.is_empty() {
            self.line_end = self.now_ns + self.byte_time_ns();
        }
    }
}

impl Device for Scif {
    fn name(&self) -> &'static str {
        "scif"
    }

    fn read(&mut self, ctx: &Ctx, offset: u32, _size: u8) -> u32 {
        self.advance(ctx.now_ns);
        let v = match offset {
            SMR => self.smr,
            BRR => self.brr as u16,
            SCR => self.scr,
            FSR => {
                self.fsr_seen |= self.fsr;
                self.fsr | self.lagging
            }
            FRDR => {
                if self.scr & SCR_RE == 0 { self.drained_while_off = true; }
                self.rxf.pop().unwrap_or_else(|| {
                self.empty_pops += 1;
                0
            }) as u16
            }
            FCR => self.fcr,
            FDR => (self.txf.len() as u16) << 8 | self.rxf.len() as u16,
            SPTR => self.sptr | SPTR_PINS_HIGH,
            LSR => {
                self.lsr_seen |= self.lsr;
                self.lsr
            }
            EMR => self.emr,
            _ => 0, // FTDR is write-only
        };
        if self.lag_left > 0 {
            self.lag_left -= 1;
            if self.lag_left == 0 { self.lagging = 0; }
        }
        // An FRDR read can take the FIFO below the trigger.
        self.gate_rx_clock(self.now_ns);
        v as u32
    }

    fn write(&mut self, ctx: &Ctx, offset: u32, _size: u8, value: u32) {
        self.advance(ctx.now_ns);
        let v = value as u16;
        match offset {
            SMR => self.smr = v,
            BRR => self.brr = v as u8,
            SCR => self.write_scr(v),
            FTDR => {
                // A write to a full FIFO is lost, as on the part.
                let _ = self.txf.push(v as u8);
                // Strict: TEND clears only by writing 0 after reading 1
                // (14.3.7), never by the data write itself, so a stale
                // TEND still reads 1 while the new data goes out. The
                // manual's flowchart (Figure 14.13) clears it after each
                // write, and warns that a DMA-fed transmitter cannot use
                // it as an end flag at all.
                if !self.strict_tend {
                    self.fsr &= !FSR_TEND;
                }
                self.load(self.now_ns);
            }
            FSR => self.write_fsr(v),
            FCR => {
                if v & FCR_TFRST != 0 {
                    self.txf.clear();
                    self.fsr |= FSR_TDFE;
                }
                if v & FCR_RFRST != 0 {
                    self.rxf.clear();
                }
                // TFRST/RFRST read back as written: on the part the FIFO
                // stays empty while they are set, which a FIFO cleared now
                // and fed nothing until they are cleared matches.
                self.fcr = v;
            }
            SPTR => self.sptr = v,
            LSR => {
                let clear = !v & self.lsr_seen & LSR_ORER;
                self.lsr &= !clear;
                self.lsr_seen &= self.lsr;
            }
            EMR => self.emr = v,
            _ => {}
        }
        self.gate_rx_clock(self.now_ns);
    }

    fn update(&mut self, ctx: &Ctx, io: &mut Io) {
        self.advance(ctx.now_ns);
        let now = self.lines();
        let changed = now ^ self.levels;
        let ids = [self.irqs.bri, self.irqs.eri, self.irqs.rxi, self.irqs.txi];
        for (i, id) in ids.iter().enumerate() {
            if changed & (1 << i) != 0 {
                io.irq.set_level(*id, now & (1 << i) != 0);
            }
        }
        self.levels = now;
    }

    fn next_event_ns(&self) -> Option<u64> {
        let tx = self.tsr.map(|(_, t)| t).filter(|&t| t != u64::MAX);
        [tx, self.rx_due(), self.dr_due()].into_iter().flatten().min()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hv_core::mmio::testkit::{Irqs, Ram};

    #[test]
    fn a_board_owned_slave_sees_every_master_clock() {
        let mut s = Scif::new(3, 64_000_000);
        let c = Ctx { now_ns: 0 };
        s.set_wire_slave(true);
        s.write(&c, SMR, 2, 0x80);
        s.write(&c, BRR, 1, 7);
        s.write(&c, FCR, 2, 0x30);
        s.write(&c, SCR, 2, SCR_RE as u32);
        assert_eq!(s.take_wire_clock(3999), None);
        assert_eq!(s.take_wire_clock(4000), Some((4000, None, true)));
        s.complete_wire_clock(0xa5);
        assert_eq!(s.read(&Ctx { now_ns: 4000 }, FDR, 2), 1);
        assert_eq!(s.read(&Ctx { now_ns: 4000 }, FRDR, 1), 0xa5);
        assert_eq!(s.take_wire_clock(8000), Some((8000, None, true)));
        s.complete_wire_clock(0xff);
        let c = Ctx { now_ns: 8000 };
        s.write(&c, SCR, 2, SCR_TE as u32);
        s.write(&c, FTDR, 1, 0x5a);
        assert_eq!(s.take_wire_clock(12000), Some((12000, Some(0x5a), false)));
        s.complete_wire_clock(0x42);
        assert_eq!(s.read(&Ctx { now_ns: 12000 }, FDR, 2), 1, "TE-only ignores MISO");
    }

    const P1: u32 = 64_000_000;

    struct Rig {
        s: Scif,
        irqs: Irqs,
        ram: Ram,
        now: u64,
    }

    impl Rig {
        fn new(n: u32) -> Rig {
            Rig { s: Scif::new(n, P1), irqs: Irqs::default(), ram: Ram::new(0, 4), now: 0 }
        }
        fn ctx(&self) -> Ctx {
            Ctx { now_ns: self.now }
        }
        fn rd(&mut self, off: u32) -> u32 {
            let c = self.ctx();
            let v = self.s.read(&c, off, if off == FRDR { 1 } else { 2 });
            self.sync();
            v
        }
        fn wr(&mut self, off: u32, v: u32) {
            let c = self.ctx();
            self.s.write(&c, off, if off == FTDR || off == BRR { 1 } else { 2 }, v);
            self.sync();
        }
        fn sync(&mut self) {
            let c = self.ctx();
            let mut io = Io { irq: &mut self.irqs, mem: &mut self.ram };
            self.s.update(&c, &mut io);
        }
        fn at(&mut self, ns: u64) {
            self.now = ns;
            self.sync();
        }
        /// 8N1 at CKS 0, BRR 16: 85 us a byte at 64 MHz.
        fn open(&mut self, scr: u32, fcr: u32) {
            self.wr(SCR, 0);
            self.wr(FCR, (FCR_TFRST | FCR_RFRST) as u32);
            self.wr(SMR, 0);
            self.wr(BRR, 16);
            self.wr(FCR, fcr);
            self.wr(SCR, scr);
        }
    }

    const BYTE: u64 = 85_000;

    #[test]
    fn gic_ids_follow_the_firmware() {
        // TXI3 = 236 is the ID the IC-7300 front-panel driver enables.
        assert_eq!(ScifIrqs::channel(3), ScifIrqs { bri: 233, eri: 234, rxi: 235, txi: 236 });
        assert_eq!(ScifIrqs::channel(0).bri, 221);
        assert_eq!(map::dmars(map::SCIF0_DMA_MID, 3, map::DMA_RID_TX), 0x6d, "IC-9700's SCIF3 TX DMARS");
    }

    #[test]
    fn byte_time_follows_the_baud_registers() {
        let mut r = Rig::new(0);
        r.open(0, 0);
        assert_eq!(r.s.byte_time_ns(), BYTE);
        r.wr(SMR, (SMR_STOP | SMR_PE) as u32);
        assert_eq!(r.s.byte_time_ns(), BYTE * 12 / 10);
        r.wr(SMR, 1);
        assert_eq!(r.s.byte_time_ns(), BYTE * 4);
        r.wr(SMR, 0);
        r.wr(EMR, EMR_ABCS as u32);
        assert_eq!(r.s.byte_time_ns(), BYTE / 2);
    }

    #[test]
    fn interrupt_driven_frame_goes_out_at_line_rate() {
        // A TXI ISR in the IC-7300's manner: one FTDR write and an FSR
        // write per interrupt, TIE cleared when the frame is done.
        let mut r = Rig::new(3);
        r.open((SCR_TE | SCR_RE) as u32, 0);
        let txi = r.s.irqs().txi;
        assert!(!r.irqs.high(txi));
        r.wr(SCR, (SCR_TE | SCR_RE | SCR_TIE) as u32);
        assert!(r.irqs.high(txi), "TDFE is set out of reset: TIE alone raises TXI");
        let frame = [0xfe, 0x01, 0x02, 0xfd];
        let mut sent = 0;
        while r.irqs.high(txi) && sent < frame.len() {
            let fsr = r.rd(FSR);
            assert!(fsr & FSR_TDFE as u32 != 0);
            r.wr(FTDR, frame[sent] as u32);
            r.wr(FSR, fsr & !((FSR_TDFE | FSR_TEND) as u32));
            sent += 1;
        }
        assert_eq!(sent, 4, "TTRG 8: the FIFO takes the whole frame at once");
        r.wr(SCR, (SCR_TE | SCR_RE) as u32);
        assert!(!r.irqs.high(txi));
        assert_eq!(r.rd(FDR) >> 8, 3, "one byte in the shift register, three in the FIFO");
        assert_eq!(r.s.next_event_ns(), Some(BYTE));
        assert_eq!(r.s.tx_take(BYTE - 1), None);
        assert_eq!(r.s.tx_take(BYTE), Some(0xfe));
        r.at(4 * BYTE - 1);
        assert_eq!(r.rd(FSR) & FSR_TEND as u32, 0);
        r.at(4 * BYTE);
        assert_ne!(r.rd(FSR) & FSR_TEND as u32, 0, "TEND once the last stop bit has gone");
        let rest: Vec<u8> = core::iter::from_fn(|| r.s.tx_take(4 * BYTE)).collect();
        assert_eq!(rest, [0x01, 0x02, 0xfd]);
        assert_eq!(r.s.next_event_ns(), None);
    }

    #[test]
    fn tdfe_at_trigger_zero_paces_one_byte_ahead() {
        let mut r = Rig::new(1);
        r.open((SCR_TE | SCR_TIE) as u32, 3 << 4); // TTRG 11: TDFE only when empty
        let txi = r.s.irqs().txi;
        let clear = |r: &mut Rig| {
            let f = r.rd(FSR);
            r.wr(FSR, f & !(FSR_TDFE as u32));
        };
        r.wr(FTDR, 0x41);
        clear(&mut r);
        assert!(r.irqs.high(txi), "the byte went straight to the shift register: FIFO still empty");
        r.wr(FTDR, 0x42);
        clear(&mut r);
        assert!(!r.irqs.high(txi), "one byte waiting: TDFE clears");
        r.at(BYTE);
        assert!(r.irqs.high(txi), "0x42 moved to the shift register");
        assert_eq!(r.s.tx_take(BYTE), Some(0x41));
    }

    #[test]
    fn a_pushed_frame_arrives_byte_by_byte() {
        // An ISR that reads FRDR until FDR says empty, then clears RDF/DR
        // (the IC-9700's front-panel ISR keeps only the last byte it
        // reads; at line rate it reads one byte per interrupt).
        let mut r = Rig::new(4);
        r.open((SCR_RE | SCR_RIE) as u32, 0);
        let rxi = r.s.irqs().rxi;
        for b in [0xfe, 0x10, 0x20, 0xfd] {
            assert!(r.s.rx_push(0, b));
        }
        r.sync();
        assert_eq!(r.s.rx_backlog(), 4);
        let mut got = vec![];
        let mut t = 0;
        while got.len() < 4 {
            t = r.s.next_event_ns().expect("bytes still on the wire");
            r.at(t);
            if !r.irqs.high(rxi) {
                continue;
            }
            let fsr = r.rd(FSR);
            let n = r.rd(FDR) & 0x1f;
            assert_eq!(n, 1, "never more than one byte at a time at line rate");
            got.push(r.rd(FRDR) as u8);
            r.wr(FSR, fsr & !((FSR_RDF | FSR_DR) as u32));
            assert!(!r.irqs.high(rxi));
        }
        assert_eq!(got, [0xfe, 0x10, 0x20, 0xfd]);
        assert_eq!(t, 4 * BYTE);
        assert_eq!(r.s.rx_backlog(), 0);
    }

    #[test]
    fn short_burst_below_trigger_raises_dr_after_quiet() {
        let mut r = Rig::new(5);
        r.open((SCR_RE | SCR_RIE) as u32, 2 << 6); // RTRG 8
        let rxi = r.s.irqs().rxi;
        for b in 1..=3 {
            r.s.rx_push(0, b);
        }
        r.at(3 * BYTE);
        assert_eq!(r.rd(FDR) & 0x1f, 3);
        assert!(!r.irqs.high(rxi), "below the trigger, and the line only just went quiet");
        assert_eq!(r.s.next_event_ns(), Some(3 * BYTE + BYTE * 3 / 2));
        r.at(3 * BYTE + BYTE * 3 / 2);
        assert!(r.irqs.high(rxi));
        assert_eq!(r.rd(FSR) as u16 & FSR_DR, FSR_DR);
        r.wr(FSR, !(FSR_DR as u32));
        assert!(r.irqs.high(rxi), "DR holds while data waits");
        for want in 1..=3 {
            assert_eq!(r.rd(FRDR), want);
        }
        r.wr(FSR, !(FSR_DR as u32));
        assert!(!r.irqs.high(rxi));
    }

    #[test]
    fn dr_never_sets_on_an_empty_fifo() {
        // A trigger of 1 (FCR 0): the byte's RDF is cleared after the
        // read, and the FIFO is empty when the 15 ETU elapse.
        let mut r = Rig::new(4);
        r.open((SCR_RE | SCR_RIE) as u32, 0);
        let rxi = r.s.irqs().rxi;
        r.s.rx_push(0, 0x5a);
        r.at(BYTE);
        assert!(r.irqs.high(rxi), "RDF at a trigger of 1");
        assert_eq!(r.rd(FRDR), 0x5a);
        let f = r.rd(FSR);
        r.wr(FSR, f & !(FSR_RDF as u32));
        assert_eq!(r.s.next_event_ns(), None, "nothing waits, so no DR is due");
        r.at(100 * BYTE);
        assert!(!r.irqs.high(rxi));
        assert_eq!(r.rd(FSR) as u16 & FSR_DR, 0);
    }

    #[test]
    fn dr_clears_only_by_read_then_write_zero_with_the_fifo_empty() {
        let mut r = Rig::new(2);
        r.open((SCR_RE | SCR_RIE) as u32, 1 << 6); // RTRG 4
        let rxi = r.s.irqs().rxi;
        r.s.rx_push(0, 1);
        r.at(BYTE + BYTE * 3 / 2);
        assert!(r.irqs.high(rxi), "one byte below the trigger, then 15 ETU of quiet");
        r.wr(FSR, !(FSR_DR as u32));
        assert!(r.irqs.high(rxi), "a 0 written to a DR not yet read as 1 does nothing");
        assert_eq!(r.rd(FSR) as u16 & FSR_DR, FSR_DR);
        r.wr(FSR, !(FSR_DR as u32));
        assert!(r.irqs.high(rxi), "read as 1, but data remains");
        r.rd(FRDR);
        r.wr(FSR, !(FSR_DR as u32));
        assert!(!r.irqs.high(rxi), "read as 1, written 0, FIFO empty: cleared");
        r.at(100 * BYTE);
        assert!(!r.irqs.high(rxi), "and not set again with nothing waiting");
    }

    #[test]
    fn dr_waits_for_15_etu_of_quiet_between_characters() {
        let mut r = Rig::new(2);
        r.open((SCR_RE | SCR_RIE) as u32, 1 << 6); // RTRG 4
        let rxi = r.s.irqs().rxi;
        r.s.rx_push(0, 1); // in the FIFO at BYTE
        r.s.rx_push(BYTE + BYTE / 5, 2); // a 0.2-character gap: in at 2.2 BYTE
        r.at(BYTE + BYTE * 3 / 2 + BYTE / 2);
        assert!(!r.irqs.high(rxi), "the second character came within 15 ETU of the first");
        assert_eq!(r.s.next_event_ns(), Some(2 * BYTE + BYTE / 5 + BYTE * 3 / 2));
        r.at(2 * BYTE + BYTE / 5 + BYTE * 3 / 2);
        assert!(r.irqs.high(rxi));
    }

    #[test]
    fn dr_quiet_is_15_bit_times_in_any_format() {
        let mut r = Rig::new(2);
        r.open((SCR_RE | SCR_RIE) as u32, 1 << 6); // RTRG 4
        // 8 data, parity, 2 stop: 12 bits a character.
        r.wr(SMR, (SMR_STOP | SMR_PE) as u32);
        let ch = r.s.byte_time_ns();
        assert_eq!(ch, BYTE * 12 / 10);
        r.s.rx_push(0, 7);
        r.at(ch);
        assert_eq!(r.s.next_event_ns(), Some(ch + ch * 15 / 12), "15 ETU, not 1.5 characters");
    }

    #[test]
    fn dr_sets_when_reads_take_a_full_fifo_below_the_trigger() {
        let mut r = Rig::new(2);
        r.open(SCR_RE as u32, 1 << 6); // RTRG 4, polled
        for b in 1..=5 {
            r.s.rx_push(0, b);
        }
        r.at(20 * BYTE);
        assert_eq!(r.rd(FSR) as u16 & (FSR_DR | FSR_RDF), FSR_RDF, "at the trigger when the quiet elapsed");
        r.rd(FRDR);
        r.rd(FRDR);
        assert_eq!(r.rd(FSR) as u16 & FSR_DR, FSR_DR, "three below it now, and still no next character");
    }

    #[test]
    fn dr_never_sets_in_clocked_synchronous_mode() {
        let mut r = Rig::new(5);
        r.wr(SCR, 0);
        r.wr(SMR, SMR_CA as u32);
        r.wr(BRR, 7);
        r.wr(FCR, 3 << 6); // trigger 14
        r.wr(SCR, (SCR_CKE_EXT | SCR_RE | SCR_RIE) as u32);
        r.s.set_external_clock_hz(2_000_000);
        r.s.rx_push(0, 1);
        r.at(1_000_000);
        assert_eq!(r.rd(FDR) & 0x1f, 1);
        assert_eq!(r.rd(FSR) as u16 & FSR_DR, 0);
        assert!(!r.irqs.high(r.s.irqs().rxi));
    }

    /// Front-unit RX ISRs on a trigger-of-1 SCIF4, one received byte, the
    /// ISR entered whenever RXI is high, once a character time for 20:
    /// how many entries returned with RXI still asserted.
    fn front_rx_isr(isr: fn(&mut Rig)) -> u32 {
        let mut r = Rig::new(4);
        r.open((SCR_TE | SCR_RE | SCR_RIE | SCR_REIE) as u32, 0x30);
        let rxi = r.s.irqs().rxi;
        r.s.rx_push(0, 0xfe);
        let mut storming = 0;
        for i in 1..=20u64 {
            r.at(i * BYTE);
            if r.irqs.high(rxi) {
                isr(&mut r);
                storming += r.irqs.high(rxi) as u32;
            }
        }
        storming
    }

    /// Stock E1.50's SCIF4 RX ISR (0x2007b684), its register accesses
    /// only: drain FRDR by SCFDR's count, clear RDF alone by
    /// read-modify-write (writing back whatever DR read), then ER/BRK and
    /// ORER if set.
    fn stock_e150_scif4_isr(r: &mut Rig) {
        while r.rd(FDR) & 0x1f != 0 {
            r.rd(FRDR);
        }
        let f = r.rd(FSR);
        r.wr(FSR, f & !(FSR_RDF as u32));
        if r.rd(FSR) as u16 & (FSR_ER | FSR_BRK) != 0 {
            let f = r.rd(FSR);
            r.wr(FSR, f & 0xff6f);
        }
        if r.rd(LSR) & 1 != 0 {
            let l = r.rd(LSR);
            r.wr(LSR, l & 0xfffe);
        }
    }

    /// ohs9700 72f7de3's scif_rx_isr (hal/scif.c): returns on an empty
    /// FIFO having cleared only ER and BRK.
    fn ohs_72f7de3_scif_rx_isr(r: &mut Rig) {
        let fsr = r.rd(FSR) as u16;
        if fsr & (FSR_ER | FSR_BRK) != 0 {
            r.wr(FSR, !((FSR_ER | FSR_BRK) as u32) & 0xffff);
        }
        if r.rd(LSR) & 1 != 0 {
            r.wr(LSR, 0);
        }
        if r.rd(FDR) & 0x1f == 0 {
            return;
        }
        r.rd(FRDR);
        r.wr(FSR, !((FSR_RDF | FSR_DR) as u32) & 0xffff);
    }

    #[test]
    fn stock_e150s_front_isr_never_clears_dr_and_must_not_storm() {
        // The test that refuses DR on an empty FIFO (`dr_due`): stock
        // never writes DR to 0 after init, so if a trigger-of-1 channel
        // could raise DR with nothing to read, this ISR would hold RXI4
        // for good, and on the radio it does not.
        assert_eq!(front_rx_isr(stock_e150_scif4_isr), 0);
    }

    #[test]
    fn ohs_72f7de3s_front_isr_does_not_storm_on_dr_either() {
        // OHS PR #189 blamed 72f7de3's silicon black screen on DR raised
        // with the FIFO drained, which its early return never clears.
        // That DR is the one stock shows the part does not raise, so this
        // ISR is as quiet here as stock's.
        assert_eq!(front_rx_isr(ohs_72f7de3_scif_rx_isr), 0);
    }

    /// A reader polls FSR in a tight loop, pops a byte whenever DR/RDF
    /// reads set (`trust_flag`) or whenever SCFDR counts one, and clears
    /// the flags after each pop; three bytes arrive below the trigger.
    fn tight_reader(lag: u8, trust_flag: bool) -> Vec<u32> {
        let mut r = Rig::new(0);
        r.s.flag_lag_reads = lag;
        r.open(SCR_RE as u32, 2 << 6); // RTRG 8: the bytes end in DR
        for b in [0x11, 0x22, 0x33] {
            r.s.rx_push(0, b);
        }
        r.at(5 * BYTE);
        let mut got = Vec::new();
        for _ in 0..12 {
            let ready = if trust_flag {
                r.rd(FSR) as u16 & (FSR_DR | FSR_RDF) != 0
            } else {
                r.rd(FDR) & 0x1f != 0
            };
            if ready {
                got.push(r.rd(FRDR));
                let fsr = r.rd(FSR);
                r.wr(FSR, fsr & !((FSR_DR | FSR_RDF) as u32));
            }
        }
        got
    }

    #[test]
    fn a_cleared_dr_lags_and_only_a_flag_trusting_reader_pays() {
        assert_eq!(tight_reader(0, true), [0x11, 0x22, 0x33], "the part as documented");
        let trusting = tight_reader(3, true);
        assert_eq!(&trusting[..3], [0x11, 0x22, 0x33]);
        assert!(trusting.len() > 3 && trusting[3..].iter().all(|&b| b == 0),
            "a flag-trusting tight loop pops an empty FIFO: {trusting:x?}");
        assert_eq!(tight_reader(3, false), [0x11, 0x22, 0x33], "SCFDR's count is exact");
    }

    #[test]
    fn overrun_loses_the_byte_and_raises_bri() {
        let mut r = Rig::new(2);
        r.open((SCR_RE | SCR_RIE) as u32, 3 << 6);
        let bri = r.s.irqs().bri;
        for b in 0..17 {
            r.s.rx_push(0, b);
        }
        r.at(17 * BYTE);
        assert_eq!(r.rd(FDR) & 0x1f, 16);
        assert!(r.irqs.high(bri));
        assert_eq!(r.rd(LSR), 1);
        r.wr(LSR, 0);
        assert!(!r.irqs.high(bri));
        assert_eq!(r.rd(FRDR), 0, "the first byte survived");
    }

    #[test]
    fn a_latched_error_waits_for_the_guest_to_enable_its_interrupt() {
        // The j1dsnap hypothesis: an error flag latched while the loader
        // still polls (SCR 0x30, module comment: BRK/ER/ORER "never set"
        // on this wire, so the injector stands in for one) must stay
        // silent until the guest's own SCR write turns on RIE or REIE,
        // and then raise BRI from exactly what is already latched - no
        // byte need arrive afterwards.
        let mut r = Rig::new(4);
        r.open((SCR_TE | SCR_RE) as u32, 0); // SCR 0x30: poll mode
        let bri = r.s.irqs().bri;
        r.s.test_latch_brk_and_orer();
        r.sync();
        assert!(!r.irqs.high(bri), "latched but no RIE/REIE yet: silent, as a poll loop would leave it");
        assert_eq!(r.rd(FSR) as u16 & FSR_BRK, FSR_BRK);
        assert_eq!(r.rd(LSR) as u16 & LSR_ORER, LSR_ORER);
        r.wr(SCR, (SCR_TE | SCR_RE | SCR_RIE | SCR_REIE) as u32); // SCR 0x78
        assert!(r.irqs.high(bri), "BRI the instant RIE/REIE is enabled, from the flags already latched");
    }

    #[test]
    fn bytes_wait_for_the_receiver_and_echo_comes_back() {
        let mut r = Rig::new(0);
        r.open(SCR_TE as u32, 0);
        r.s.rx_push(0, 0x55);
        r.at(10 * BYTE);
        assert_eq!(r.rd(FDR), 0, "receiver off: the byte waits on the wire");
        r.wr(SCR, (SCR_TE | SCR_RE) as u32);
        r.at(11 * BYTE);
        assert_eq!(r.rd(FRDR), 0x55);
        // CI-V: what is sent comes back as it finishes.
        r.s.set_echo(true);
        r.wr(FTDR, 0xfe);
        r.at(12 * BYTE);
        assert_eq!(r.rd(FDR) & 0x1f, 1);
        assert_eq!(r.rd(FRDR), 0xfe);
        assert_eq!(r.s.tx_take(12 * BYTE), Some(0xfe), "and still reaches the far end");
    }

    #[test]
    fn dma_requests_track_the_fifo_levels() {
        let mut r = Rig::new(3);
        r.open((SCR_TE | SCR_RE) as u32, 0);
        assert!(!r.s.dma_tx_request(), "TIE off");
        r.wr(SCR, (SCR_TE | SCR_RE | SCR_TIE | SCR_RIE) as u32);
        assert!(r.s.dma_tx_request());
        for b in 0..10 {
            r.wr(FTDR, b);
        }
        assert!(!r.s.dma_tx_request(), "nine waiting, above TTRG 8");
        assert!(!r.s.dma_rx_request());
        r.s.rx_push(r.now, 7);
        r.at(r.now + BYTE);
        assert!(r.s.dma_rx_request());
        r.rd(FRDR);
        assert!(!r.s.dma_rx_request());
    }

    // ---- clocked-synchronous mode ---------------------------------------

    /// SCIF5 on the IC-7300: synchronous, internal clock, BRR 7 (2 Mbit/s
    /// at 64 MHz, 4 us a byte), FCR 0x70 (RTRG 2, TTRG 0).
    const SYNC_BYTE: u64 = 4_000;

    impl Rig {
        fn open_sync(&mut self, scr: u32, fcr: u32) {
            self.wr(SCR, 0);
            self.wr(FCR, (FCR_TFRST | FCR_RFRST) as u32);
            self.wr(SMR, SMR_CA as u32);
            self.wr(EMR, 0);
            self.wr(BRR, 7);
            self.wr(FCR, fcr);
            self.wr(SCR, scr);
        }
        /// Run to `t` one event at a time.
        fn run(&mut self, t: u64) {
            while let Some(e) = self.s.next_event_ns().filter(|&e| e <= t) {
                self.at(e.max(self.now));
            }
            self.at(t);
        }
    }

    #[test]
    fn sync_byte_time_is_eight_bits_at_p1_over_4_brr() {
        let mut r = Rig::new(5);
        r.open_sync(0, 0x70);
        assert_eq!(r.s.byte_time_ns(), SYNC_BYTE);
        r.wr(SMR, (SMR_CA | 1) as u32);
        assert_eq!(r.s.byte_time_ns(), SYNC_BYTE * 4, "CKS 1: P1/4");
        r.wr(SMR, (SMR_CA | SMR_CHR | SMR_PE | SMR_STOP) as u32);
        r.wr(EMR, (EMR_ABCS | EMR_BGDM) as u32);
        assert_eq!(r.s.byte_time_ns(), SYNC_BYTE, "always 8 bits; SEMR is asynchronous only");
    }

    #[test]
    fn receive_only_clock_stops_at_the_trigger() {
        let mut r = Rig::new(5);
        r.open_sync(0, 0x70);
        let rxi = r.s.irqs().rxi;
        for b in 1..=6 {
            r.s.rx_push(0, b);
        }
        r.run(100 * SYNC_BYTE);
        assert_eq!(r.s.take_sync_rx_clocks(), 0, "receiver off: no peer clocks");
        assert_eq!(r.rd(FDR), 0, "no RE, no clock: the far end's bytes stay loaded");
        let t0 = r.now;
        r.wr(SCR, (SCR_RE | SCR_RIE) as u32);
        assert_eq!(r.s.next_event_ns(), Some(t0 + SYNC_BYTE), "RE starts the clock");
        r.run(t0 + 2 * SYNC_BYTE - 1);
        assert!(!r.irqs.high(rxi));
        r.at(t0 + 2 * SYNC_BYTE);
        assert_eq!(r.s.take_sync_rx_clocks(), 2);
        assert_eq!(r.s.take_sync_rx_clocks(), 0, "observations are drained once");
        assert!(r.irqs.high(rxi), "RTRG 01 is two bytes in synchronous mode");
        assert_eq!(r.s.next_event_ns(), None, "and the clock stops there");
        r.run(t0 + 1_000_000);
        assert_eq!(r.rd(FDR), 2);
        assert_eq!(r.rd(FSR) as u16 & (FSR_DR | FSR_RDF), FSR_RDF, "a millisecond of quiet: still no DR");
        assert_eq!(r.s.rx_backlog(), 6);
        // Reading below the trigger restarts it.
        assert_eq!(r.rd(FRDR), 1);
        let t1 = r.now;
        assert_eq!(r.s.next_event_ns(), Some(t1 + SYNC_BYTE));
        assert_eq!(r.rd(FRDR), 2);
        r.wr(FSR, !(FSR_RDF as u32));
        assert!(!r.irqs.high(rxi));
        r.run(t1 + 2 * SYNC_BYTE);
        assert_eq!(r.rd(FDR), 2);
        assert_eq!((r.rd(FRDR), r.rd(FRDR)), (3, 4));
        assert_eq!(r.s.take_sync_rx_clocks(), 2);
        assert_eq!(r.s.rx_idle, 0);
    }

    #[test]
    fn peer_observes_empty_receive_clocks_but_transmit_uses_tx_take() {
        let mut r = Rig::new(3);
        r.open_sync(SCR_RE as u32, 0x30);
        r.run(r.now + SYNC_BYTE);
        assert_eq!(r.s.take_sync_rx_clocks(), 1);
        assert_eq!(r.s.rx_idle, 1);
        r.wr(SCR, SCR_TE as u32);
        r.wr(FTDR, 0x42);
        r.run(r.now + SYNC_BYTE);
        assert_eq!(r.s.tx_take(r.now), Some(0x42));
        assert_eq!(r.s.take_sync_rx_clocks(), 0, "do not deliver a transmit clock twice");
    }

    #[test]
    fn a_disabled_receiver_neither_clocks_nor_interrupts() {
        let mut r = Rig::new(3);
        r.s.set_sync_rx_waits_for_data(true);
        r.open_sync(0, 0x30);
        for b in [1, 2, 3, 4] { r.s.rx_push(r.now, b); }
        r.run(r.now + 10 * SYNC_BYTE);
        assert_eq!(r.rd(FDR) & 0x1f, 0);
        assert!(!r.irqs.high(r.s.irqs().rxi));
        assert_eq!(r.s.rx_backlog(), 4, "peer bytes stay loaded");
        r.wr(SCR, SCR_RE as u32);
        r.run(r.now + SYNC_BYTE - 1);
        assert_eq!(r.rd(FDR) & 0x1f, 0, "a full byte time is required");
        r.run(r.now + 1);
        assert_eq!(r.rd(FDR) & 0x1f, 1);
        assert!(!r.irqs.high(r.s.irqs().rxi), "RIE still disabled");
        r.wr(SCR, (SCR_RE | SCR_RIE) as u32);
        assert!(r.irqs.high(r.s.irqs().rxi));
        let mut got = Vec::new();
        for _ in 0..4 {
            got.push(r.rd(FRDR));
            r.run(r.now + SYNC_BYTE);
        }
        assert_eq!(got, [1, 2, 3, 4]);
        assert_eq!(r.s.rx_idle, 0);
    }

    #[test]
    fn a_far_end_that_paces_itself_is_clocked_only_when_it_has_a_byte() {
        // The IC-705's SCIF3: synchronous, FCR 0x30 (trigger 1), SCR 0x50,
        // the sub CPU sending one frame at a time.
        let mut r = Rig::new(3);
        r.s.set_sync_rx_waits_for_data(true);
        r.open_sync((SCR_RE | SCR_RIE) as u32, 0x30);
        r.run(100 * SYNC_BYTE);
        assert_eq!(r.rd(FDR), 0, "nothing loaded: no idle 0xFF bytes");
        assert_eq!(r.s.next_event_ns(), None, "and no clock running");
        for b in [0xfc, 0x00, 0x39, 0xfe] {
            r.s.rx_push(r.now, b);
        }
        let mut got = Vec::new();
        for _ in 0..8 {
            r.run(r.now + 10 * SYNC_BYTE);
            while r.rd(FDR) & 0x1f != 0 {
                got.push(r.rd(FRDR) as u8);
            }
            r.wr(FSR, !(FSR_RDF as u32));
        }
        assert_eq!(got, [0xfc, 0x00, 0x39, 0xfe]);
        assert_eq!(r.s.rx_idle, 0);
        assert_eq!(r.s.next_event_ns(), None, "stopped again once the frame is in");
    }

    #[test]
    fn instant_sync_receive_fills_to_the_trigger_at_the_enabling_access() {
        let mut r = Rig::new(3);
        r.open_sync(0, 0x70);
        r.s.set_instant_sync_rx(true);
        let rxi = r.s.irqs().rxi;
        for b in [0xfc, 0x00, 0x32] {
            r.s.rx_push(0, b);
        }
        let t0 = r.now;
        r.wr(SCR, (SCR_RE | SCR_RIE) as u32);
        assert!(r.irqs.high(rxi), "two bytes in at once: RXI before the guest runs again");
        assert_eq!(r.rd(FDR), 2);
        assert_eq!((r.rd(FRDR), r.rd(FRDR)), (0xfc, 0x00));
        assert_eq!(r.rd(FDR), 1, "the last loaded byte came with the read below the trigger");
        assert_eq!(r.now, t0, "no time passed");
        // Nothing loaded: the idle line still takes its byte time.
        let _ = r.rd(FRDR);
        assert_eq!(r.s.next_event_ns(), Some(r.now + SYNC_BYTE));
    }

    #[test]
    fn an_isr_restart_after_a_drain_takes_the_byte_time_even_when_instant() {
        let mut r = Rig::new(3);
        r.open_sync(0, 0x30); // RTRG 1, the IC-9700's SCIF3
        r.s.set_instant_sync_rx(true);
        let rxi = r.s.irqs().rxi;
        for b in [0xfc, 0x00, 0x32] {
            r.s.rx_push(0, b);
        }
        // The timer handler's enable: the first byte is there at once.
        r.wr(SCR, (SCR_RE | SCR_RIE) as u32);
        assert!(r.irqs.high(rxi));
        // The RXI ISR: stop the clock, drain, clear RDF, restart.
        r.wr(SCR, 0);
        assert_eq!(r.rd(FRDR), 0xfc);
        let fsr = r.rd(FSR);
        r.wr(FSR, fsr & !(FSR_RDF | FSR_DR) as u32);
        let t0 = r.now;
        r.wr(SCR, (SCR_RE | SCR_RIE) as u32);
        assert!(!r.irqs.high(rxi), "no RXI pending as the ISR returns");
        assert_eq!(r.s.next_event_ns(), Some(t0 + SYNC_BYTE), "the next byte a byte time later");
        // A later enable that did not follow a drain (TE in between, as
        // E1.50 sends before each receive) is instant again.
        r.run(t0 + SYNC_BYTE);
        assert_eq!(r.rd(FRDR), 0x00);
        r.wr(SCR, SCR_TE as u32);
        r.wr(SCR, 0);
        r.wr(SCR, (SCR_RE | SCR_RIE) as u32);
        assert!(r.irqs.high(rxi), "the timer-handler case keeps 70915023's instant byte");
    }

    #[test]
    fn the_master_clocks_whether_or_not_the_far_end_has_loaded() {
        let mut r = Rig::new(5);
        r.open_sync(0, 2 << 6); // RTRG 8
        for b in [0xa1, 0xa2, 0xa3] {
            r.s.rx_push(0, b);
        }
        r.wr(SCR, SCR_RE as u32);
        r.run(r.now + 20 * SYNC_BYTE);
        let got: Vec<u32> = (0..8).map(|_| r.rd(FRDR)).collect();
        assert_eq!(got, [0xa1, 0xa2, 0xa3, 0xff, 0xff, 0xff, 0xff, 0xff], "an idle line reads high");
        assert_eq!(r.s.rx_idle, 5);
    }

    #[test]
    fn clearing_re_mid_byte_abandons_it() {
        let mut r = Rig::new(5);
        r.open_sync(0, 0x70);
        r.s.rx_push(0, 0x42);
        r.wr(SCR, SCR_RE as u32);
        r.at(r.now + SYNC_BYTE / 2);
        r.wr(SCR, 0);
        r.run(r.now + 10 * SYNC_BYTE);
        assert_eq!(r.rd(FDR), 0);
        assert_eq!(r.s.rx_backlog(), 1, "the far end's byte is still loaded");
        assert_eq!(r.s.rx_discard(), 1);
        assert_eq!(r.s.rx_backlog(), 0);
    }

    #[test]
    fn each_byte_sent_clocks_one_in() {
        let mut r = Rig::new(5);
        r.open_sync((SCR_TE | SCR_RE) as u32, 0x70);
        for b in [0x11, 0x22, 0x33] {
            r.s.rx_push(r.now, b);
        }
        r.run(r.now + 10 * SYNC_BYTE);
        assert_eq!(r.rd(FDR), 0, "TE set and nothing to send: no clock, so nothing in");
        let t0 = r.now;
        for b in [0xe0, 0x00, 0x07] {
            r.wr(FTDR, b);
        }
        r.run(t0 + 3 * SYNC_BYTE - 1);
        assert_eq!(r.rd(FDR), 2, "two exchanged, the third under way");
        r.at(t0 + 3 * SYNC_BYTE);
        assert_ne!(r.rd(FSR) as u16 & FSR_TEND, 0);
        let out: Vec<u8> = core::iter::from_fn(|| r.s.tx_take(r.now)).collect();
        assert_eq!(out, [0xe0, 0x00, 0x07]);
        let got: Vec<u32> = (0..3).map(|_| r.rd(FRDR)).collect();
        assert_eq!(got, [0x11, 0x22, 0x33]);
        assert_eq!(r.s.next_event_ns(), None);
    }

    #[test]
    fn transmit_only_leaves_the_far_end_loaded_and_ends_with_tend() {
        let mut r = Rig::new(5);
        r.open_sync(SCR_TE as u32, 0x70);
        r.s.rx_push(0, 0x99);
        let t0 = r.now;
        for b in [1, 2, 3, 4] {
            r.wr(FTDR, b);
        }
        let f = r.rd(FSR);
        r.wr(FSR, f & !((FSR_TDFE | FSR_TEND) as u32));
        assert_eq!(r.rd(FSR) as u16 & (FSR_TDFE | FSR_TEND), 0, "TTRG 0: three still queued");
        r.run(t0 + 3 * SYNC_BYTE);
        assert_eq!(r.rd(FSR) as u16 & (FSR_TDFE | FSR_TEND), FSR_TDFE, "the last byte moved into TSR");
        r.run(t0 + 4 * SYNC_BYTE);
        assert_eq!(r.rd(FSR) as u16 & FSR_TEND, FSR_TEND);
        assert_eq!(r.s.rx_backlog(), 1);
    }

    /// The IC-9700's SCIF3 to its SUB CPU: SMR 0x80, BRR 7, FCR 0x30.
    fn sub_link(strict: bool) -> Rig {
        let mut r = Rig::new(3);
        r.s.strict_te = strict;
        r.s.strict_tend = strict;
        r.open_sync(0, 0x30);
        r
    }

    #[test]
    fn strict_clearing_te_mid_byte_loses_it_and_sets_tend() {
        for strict in [false, true] {
            let mut r = sub_link(strict);
            r.wr(SCR, SCR_TE as u32);
            let t0 = r.now;
            for b in [0xfc, 0x06, 0x20, 0xfe] {
                r.wr(FTDR, b);
            }
            let f = r.rd(FSR);
            r.wr(FSR, f & !((FSR_TDFE | FSR_TEND) as u32));
            // A driver that stops after the third byte's time, not on TEND.
            r.run(t0 + 3 * SYNC_BYTE + SYNC_BYTE / 2);
            r.wr(SCR, 0);
            r.run(t0 + 10 * SYNC_BYTE);
            let out: Vec<u8> = core::iter::from_fn(|| r.s.tx_take(r.now)).collect();
            if strict {
                assert_eq!(out, [0xfc, 0x06, 0x20], "the FE under way never went");
                assert_eq!(r.s.tx_abandoned, 1);
                assert_ne!(r.rd(FSR) as u16 & FSR_TEND, 0, "TE cleared sets TEND");
            } else {
                assert_eq!(out, [0xfc, 0x06, 0x20, 0xfe], "forgiving: TSR finishes after TE");
            }
        }
    }

    #[test]
    fn strict_ftdr_writes_leave_a_stale_tend_set() {
        let mut r = sub_link(true);
        r.wr(SCR, SCR_TE as u32);
        assert_ne!(r.rd(FSR) as u16 & FSR_TEND, 0, "idle: TEND");
        let t0 = r.now;
        r.wr(FTDR, 0xfc);
        r.wr(FTDR, 0xfe);
        // No clear: TEND still reads 1 while both bytes are to go, so a
        // driver polling it would stop TE at once and lose both.
        assert_ne!(r.rd(FSR) as u16 & FSR_TEND, 0);
        let f = r.rd(FSR);
        r.wr(FSR, f & !(FSR_TEND as u32));
        assert_eq!(r.rd(FSR) as u16 & FSR_TEND, 0, "cleared by 0 after 1, with data going");
        r.run(t0 + 2 * SYNC_BYTE);
        assert_ne!(r.rd(FSR) as u16 & FSR_TEND, 0, "set again when the last bit has gone");
        // With nothing left to send, writing 0 does not clear it.
        let f = r.rd(FSR);
        r.wr(FSR, f & !(FSR_TEND as u32));
        assert_ne!(r.rd(FSR) as u16 & FSR_TEND, 0);
        let out: Vec<u8> = core::iter::from_fn(|| r.s.tx_take(r.now)).collect();
        assert_eq!(out, [0xfc, 0xfe]);
    }

    #[test]
    fn forgiving_ftdr_write_still_clears_tend() {
        let mut r = sub_link(false);
        r.wr(SCR, SCR_TE as u32);
        r.wr(FTDR, 0xfc);
        assert_eq!(r.rd(FSR) as u16 & FSR_TEND, 0);
    }

    #[test]
    fn txd_follows_te_sptr_and_the_last_msb() {
        let mut r = sub_link(true);
        assert_eq!(r.s.txd_pin(), None, "TE clear, SPB2IO clear: not driven");
        r.wr(SPTR, 0x02); // SPB2IO, SPB2DT 0: a break level
        assert_eq!(r.s.txd_pin(), Some(false));
        r.wr(SPTR, 0x03); // stock's value: high while TE is clear
        assert_eq!(r.s.txd_pin(), Some(true));
        r.wr(SCR, SCR_TE as u32);
        assert_eq!(r.s.txd_pin(), Some(true), "mark at TE");
        let t0 = r.now;
        r.wr(FTDR, 0x06); // MSB 0
        r.run(t0 + SYNC_BYTE);
        assert_eq!(r.s.txd_pin(), Some(false), "the line holds the MSB");
        r.wr(FTDR, 0xfe);
        r.run(t0 + 2 * SYNC_BYTE);
        assert_eq!(r.s.txd_pin(), Some(true));
        r.wr(SCR, 0);
        r.wr(SPTR, 0x02);
        assert_eq!(r.s.txd_pin(), Some(false), "TE clear: SCSPTR again");
    }

    #[test]
    fn external_clock_moves_nothing_until_the_far_end_clocks() {
        let mut r = Rig::new(5);
        r.open_sync((SCR_TE | SCR_RE) as u32 | 2, 0x70); // CKE 10
        r.s.set_external_clock_hz(1_000_000); // 8 us a byte
        r.wr(FTDR, 0x5a);
        r.wr(FTDR, 0xa5);
        r.run(r.now + 1_000_000);
        assert_eq!(r.s.tx_take(r.now), None, "no clock from the far end: nothing goes");
        assert_eq!(r.rd(FSR) as u16 & FSR_TEND, 0);
        let t0 = r.now;
        r.s.rx_push(t0, 0x01);
        r.s.rx_push(t0, 0x02);
        r.sync();
        assert_eq!(r.s.next_event_ns(), Some(t0 + 8_000));
        r.run(t0 + 16_000);
        assert_eq!((r.s.tx_take(r.now), r.s.tx_take(r.now)), (Some(0x5a), Some(0xa5)));
        assert_eq!((r.rd(FRDR), r.rd(FRDR)), (0x01, 0x02));
        assert_ne!(r.rd(FSR) as u16 & FSR_TEND, 0);
    }

    #[test]
    fn sync_overrun_stops_reception_until_orer_is_cleared() {
        let mut r = Rig::new(5);
        r.open_sync((SCR_TE | SCR_RE | SCR_RIE) as u32, 3 << 6); // RTRG 14
        let bri = r.s.irqs().bri;
        for b in 0..17 {
            r.s.rx_push(0, b);
        }
        for _ in 0..17 {
            r.wr(FTDR, 0);
        }
        r.run(r.now + 20 * SYNC_BYTE);
        assert_eq!(r.rd(FDR) & 0x1f, 16);
        assert!(r.irqs.high(bri));
        r.rd(FRDR);
        r.wr(FTDR, 0);
        r.run(r.now + 2 * SYNC_BYTE);
        assert_eq!(r.rd(FDR) & 0x1f, 15, "ORER set: the byte clocked now is not received");
        r.rd(LSR);
        r.wr(LSR, 0);
        assert!(!r.irqs.high(bri));
        r.wr(FTDR, 0);
        r.run(r.now + 2 * SYNC_BYTE);
        assert_eq!(r.rd(FDR) & 0x1f, 16);
    }

    #[test]
    fn dr_left_from_asynchronous_mode_does_not_raise_rxi() {
        let mut r = Rig::new(5);
        r.open((SCR_RE | SCR_RIE) as u32, 2 << 6);
        let rxi = r.s.irqs().rxi;
        r.s.rx_push(0, 1);
        r.run(10 * BYTE);
        assert!(r.irqs.high(rxi), "asynchronous: DR after the quiet");
        r.wr(SMR, SMR_CA as u32);
        assert_eq!(r.rd(FSR) as u16 & FSR_DR, FSR_DR, "the flag keeps its value");
        assert!(!r.irqs.high(rxi), "but RXI on DR is asynchronous only");
    }

    /// The IC-7300 v1.42 SCIF5 driver, register access for register
    /// access, written from its disassembly (no code or data of it here):
    /// `scif5_arm_retry_timer(0)` 0x200b0cd4, `scif5_rx_isr` 0x200b2950,
    /// `scif5_bitrev_transmit_word` 0x200b2440 and the MTU2 compare ISR
    /// that finishes a transmission, 0x200b2a70. The GPIO frame-sync and
    /// clock pulses on port 8 are the far end's business: here the far end
    /// loads its answer at the arm, as the DSP's McASP does at its frame
    /// sync.
    struct Ic7300Scif5 {
        /// The driver struct at 0x203906b8: +3 busy, +0xc count, +0x13 bytes.
        busy: bool,
        count: usize,
        buf: [u8; 32],
        word: Option<u32>,
        rxi_taken: u32,
    }

    impl Ic7300Scif5 {
        fn new(r: &mut Rig) -> Ic7300Scif5 {
            // scif5_dsp_link_driver_init, in the order the QEMU trace has it.
            r.wr(SCR, 0);
            r.wr(FCR, 6);
            for _ in 0..2 {
                let f = r.rd(FSR);
                r.wr(FSR, f);
            }
            r.wr(SMR, 0x80);
            r.wr(EMR, 0);
            r.wr(BRR, 7);
            r.wr(FCR, 0x70);
            r.wr(SCR, 0x40);
            r.wr(SCR, 0x48);
            Ic7300Scif5 { busy: false, count: 0, buf: [0; 32], word: None, rxi_taken: 0 }
        }

        fn scr_rmw(r: &mut Rig, clear: u16, set: u16) {
            let v = r.rd(SCR) as u16;
            r.wr(SCR, ((v & !clear) | set) as u32);
        }

        /// scif5_arm_retry_timer(0): TE off, (pin work: the frame sync, at
        /// which the far end loads `answer`), count 0, busy, RE on.
        fn arm(&mut self, r: &mut Rig, answer: &[u8]) {
            assert!(!self.busy, "the firmware spins here until the last word is in");
            Self::scr_rmw(r, SCR_TE, 0);
            r.s.rx_discard();
            for &b in answer {
                r.s.rx_push(r.now, b);
            }
            self.count = 0;
            self.busy = true;
            self.word = None;
            Self::scr_rmw(r, 0, SCR_RE);
        }

        /// scif5_rx_isr.
        fn rx_isr(&mut self, r: &mut Rig) {
            self.rxi_taken += 1;
            Self::scr_rmw(r, SCR_RE, 0);
            while r.rd(FDR) & 0x1f != 0 {
                let b = r.rd(FRDR) as u8;
                self.buf[self.count % 32] = b;
                self.count += 1;
            }
            if self.count >= 4 {
                self.busy = false;
                self.word = Some(u32::from_le_bytes([self.buf[0], self.buf[1], self.buf[2], self.buf[3]]).reverse_bits());
            } else {
                Self::scr_rmw(r, 0, SCR_RE);
            }
            // FSR &= ~RDF, and nothing else: never DR.
            let f = r.rd(FSR) as u16;
            r.wr(FSR, (f & !FSR_RDF) as u32);
        }

        /// scif5_bitrev_transmit_word, then its MTU2 compare ISR waiting
        /// for TEND.
        fn transmit(&mut self, r: &mut Rig, w: u32) {
            assert!(!self.busy);
            Self::scr_rmw(r, SCR_RE, SCR_TE);
            for b in w.reverse_bits().to_le_bytes() {
                r.wr(FTDR, b as u32);
            }
            let f = r.rd(FSR) as u16;
            r.wr(FSR, (f & !(FSR_TDFE | FSR_TEND)) as u32);
            let deadline = r.now + 100_000;
            while r.rd(FSR) as u16 & FSR_TEND == 0 {
                assert!(r.now < deadline, "TEND never came");
                r.at(r.now + 500);
            }
        }

        /// The CPU between accesses: take RXI when it is high (1 us of
        /// entry latency), else let time pass, until the word is in or
        /// `until`.
        fn wait_word(&mut self, r: &mut Rig, until: u64) -> Option<u32> {
            let rxi = r.s.irqs().rxi;
            while self.busy && r.now < until {
                if r.irqs.high(rxi) {
                    r.at(r.now + 1_000);
                    self.rx_isr(r);
                } else {
                    let next = r.s.next_event_ns().unwrap_or(until).min(until);
                    r.at(next.max(r.now + 1));
                }
            }
            self.word
        }
    }

    #[test]
    fn ic7300_dsp_poll_runs_at_2_khz_without_stalling() {
        // Boot traffic (a command, then three reads, as the identity
        // queries do), then four seconds of the main idle loop's poll:
        // one read every 500 us, a command every tenth tick. Each read is
        // two RXIs of two bytes; RXI is low after each, nothing is clocked
        // from an empty far end, and no DR ever shows.
        let mut r = Rig::new(5);
        let mut fw = Ic7300Scif5::new(&mut r);
        let rxi = r.s.irqs().rxi;
        let mut sent = vec![];
        for tick in 0..8_000u32 {
            let t = tick as u64 * 500_000;
            assert!(r.now <= t, "tick {tick} began late: the last one overran");
            r.run(t);
            if tick % 10 == 0 {
                fw.transmit(&mut r, 0x4300_0000 | tick);
                sent.extend(core::iter::from_fn(|| r.s.tx_take(r.now)));
            }
            let reads = if tick < 3 { 3 } else { 1 };
            for k in 0..reads {
                let word = 0x1000_0000 | (tick << 4) | k;
                fw.arm(&mut r, &word.reverse_bits().to_le_bytes());
                let before = fw.rxi_taken;
                let t_arm = r.now;
                assert_eq!(fw.wait_word(&mut r, t + 400_000), Some(word), "tick {tick} read {k}");
                assert_eq!(fw.rxi_taken - before, 2, "tick {tick}: RTRG 2, two RXIs a word");
                assert!(r.now - t_arm < 4 * SYNC_BYTE + 3_000, "a word in 16 us of clock plus two ISR entries");
                assert!(!r.irqs.high(rxi), "tick {tick}: RXI left high");
                assert_eq!(r.rd(FSR) as u16 & FSR_DR, 0);
            }
        }
        assert_eq!(fw.rxi_taken, 2 * (8_000 + 6));
        assert_eq!(r.s.rx_idle, 0);
        assert_eq!(sent.len(), 800 * 4);
        assert_eq!(u32::from_le_bytes(sent[4..8].try_into().unwrap()).reverse_bits(), 0x4300_000a);
    }

    #[test]
    fn a_short_answer_costs_garbage_not_a_stuck_rxi() {
        // A far end that loaded only three bytes: the clock reads the
        // fourth as 0xFF and the exchange still ends. Asynchronous DR rules
        // would have left RXI high for good against this ISR.
        let mut r = Rig::new(5);
        let mut fw = Ic7300Scif5::new(&mut r);
        fw.arm(&mut r, &[0x08, 0x00, 0x00]);
        assert_eq!(fw.wait_word(&mut r, 1_000_000), Some(u32::from_le_bytes([0x08, 0, 0, 0xff]).reverse_bits()));
        assert_eq!(r.s.rx_idle, 1);
        assert!(!r.irqs.high(r.s.irqs().rxi));
        r.run(r.now + 1_000_000);
        assert!(!r.irqs.high(r.s.irqs().rxi));
    }
}

#[cfg(test)]
mod boot_observation_tests {
    use super::BootObservations;
    #[test]
    fn only_complete_text_lines_and_addressed_radio_frames_count() {
        let mut o=BootObservations::default();
        for b in b"\r\n\x01binary\nhello" {o.byte(10,*b);}
        assert_eq!(o.first_line_ns,None);o.byte(12,b'\n');assert_eq!(o.first_line_ns,Some(12));
        for frame in [&b"\xfe\xfe\x94\xe0\x03\xfd"[..], &b"\xfe\xfe\x00\x94\x03\xfd"[..], &b"\xfe\xfe\xe0\x94\xfd"[..]] {for b in frame {o.byte(20,*b);}}
        assert_eq!(o.first_civ_reply_ns,None);
        for b in b"\xfe\xfe\xfe\xe0\x94\x03\x00" {o.byte(30,*b);}
        assert_eq!(o.first_civ_reply_ns,None);o.byte(31,0xfd);assert_eq!(o.first_civ_reply_ns,Some(31));
        o.byte(99,b'\n');assert_eq!(o.first_line_ns,Some(12));
    }
}
