//! RIIC, the I2C bus interface: one instance per channel (RIIC0-3,
//! `map::RIIC0_BASE` + 0x400 n), as a bus master driving an
//! `hv_core::i2c::I2cTarget`.
//!
//! Written from the RZ/A1H hardware manual (R01UH0403EJ, section 18) and
//! the IC-7300 firmware's RIIC2 driver for its settings EEPROM (v1.42,
//! 0x2001d9bc-0x2001de08, the ISRs on STI/TI/TEI/RI/SPI/NAKI), checked
//! against QEMU's trace of 278 boot-time EEPROM reads. That driver is an
//! interrupt-driven state machine; its sequence is what the tests replay:
//!
//! - **Set-up**: ICCR1 0x4c (RIIC reset), 0xcc (internal reset), SAR0
//!   0xa0, ICMR1 0x10 (IIC = P0/2), ICBRL 0xf7, ICBRH 0xf2, ICMR3 0x10
//!   (ACKWP), ICCR1 0x80. ICFER keeps its reset value 0x72 (SCLE, NFE,
//!   NACKE, MALE): with NF = 0, 47 IIC cycles a bit, 340 kHz.
//! - **Write**: wait for BBSY = 0; ICIER 0x14 (NAKIE|STIE); ST. STI: clear
//!   START, ICIER 0x90 (TIE|NAKIE), ICDRT = 0xa0. Each TI then writes one
//!   byte - the word address high and low, then the data - and after the
//!   last, ICIER 0x50 (TEIE|NAKIE). TEI: clear TEND, ICIER 0x18
//!   (NAKIE|SPIE), SP. SPI: clear STOP, ICIER 0x10, done.
//! - **Read**: as a write up to the low address byte, which is followed by
//!   ICIER 0x50 and, on TEI, ICIER 0x14 and RS. STI: ICIER 0x30
//!   (RIE|NAKIE), ICDRT = 0xa1. The first RI is the dummy read; then one
//!   ICDRR read per RI, with ICMR3 WAIT set before the third-last read
//!   and ACKBT before the second-last (set before ST for one- and two-byte
//!   reads), and on the last RI ICIER 0x18, SP, the read, ICMR3 0x10.
//! - **NAKI**: clear NACKF, ICIER 0x14, RS: a busy EEPROM is polled by
//!   restarting until it ACKs its address.
//!
//! What is modelled, master mode, from the manual:
//!
//! - **Conditions** (18.12): ST issues a start at once when the bus is
//!   free (BBSY = 0) and makes the RIIC master transmitter (MST, TRS,
//!   TDRE, START); ST while BBSY = 1 loses arbitration (AL) when MALE is
//!   set. RS and SP are requests, accepted while BBSY = 1 (and MST for SP),
//!   and issued when the bus is next idle: after the byte in flight, and in
//!   receive mode only once ICDRR has been read (18.5.4 (7)). A restart
//!   takes one SCL period to its START; a stop one period to STOP, and
//!   BBSY clears one low period (the bus free time) after that.
//! - **Transmit** (18.5.3, 18.10.1): ICDRT empties into the shift register
//!   at once whenever that is free - which is why the firmware can write
//!   the address and its ISR the next byte straight after - and the byte
//!   is clocked when SCL allows: nine SCL periods to its ACK. The first
//!   byte after a start or restart is the address: `I2cTarget::start`
//!   answers its ACK, and R/W = 1 turns the RIIC to receive (TRS = 0, TDRE
//!   = 0, RDRF = 1). Later bytes go to `write`. TEND is set at the ninth
//!   clock with nothing waiting in ICDRT. A NACK sets ICMR3.ACKBR and, with
//!   NACKE, NACKF, which suspends transmit and receive until it is cleared
//!   (18.10.2); a byte already waiting is consumed without TDRE.
//! - **Receive** (18.5.4, 18.10.3): after the address, SCL is held until
//!   the dummy ICDRR read. Each byte then takes nine periods; `read(ack)`
//!   is asked at its ninth clock with ack = !ACKBT, the bit the RIIC
//!   sends. Without WAIT the next byte follows at once (the double buffer),
//!   and one that finishes while ICDRR is still full is held a period
//!   short of its ACK until ICDRR is read. With WAIT, SCL is held after
//!   each byte until ICDRR is read.
//! - **Flags** (18.3.10): TEND, RDRF, NACKF, STOP, START, AL and TMOF clear
//!   when 0 is written after they were read as 1; TDRE clears only by an
//!   ICDRT write or leaving transmit mode. Reading ICDRR clears RDRF.
//!   ACKBT changes only while ACKWP is already 1 (18.3.5, note 1).
//! - **Resets** (table 18.6): IICRST with ICE = 0 resets every register;
//!   with ICE = 1 the status registers, the conditions and the mode. While
//!   IICRST or !ICE, nothing moves on the bus.
//! - **Rate** (18.3.13): IIC = P0 / 2^CKS; the SCL high and low periods are
//!   BRH and BRL plus 3 IIC cycles (CKS = 0) or 2, plus the noise filter's
//!   stages with NFE, all with SCLE; just + 1 without it. Rise and fall
//!   times are 0: the bus has no capacitance.
//! - **Interrupts** (table 18.23, and the interrupt ID table, 7.3):
//!   INTRIICTI and INTRIICRI are edge-detected, so they are pulses on each
//!   rising edge of TDRE & TIE or RDRF & RIE - including the second edge
//!   when an ICDRT write empties straight into the shift register, which
//!   is what makes the firmware's one-byte-per-TI scheme run. The other six
//!   are levels: TEI = TEND & TEIE, SPI = STOP & SPIE, STI = START & STIE,
//!   NAKI = NACKF & NAKIE, ALI = AL & ALIE, TMOI = TMOF & TMOIE. GIC IDs
//!   189 + 8n onwards, TEI, RI, TI, SPI, STI, NAKI, ALI, TMOI.
//! - **DMA**: `dma_tx_request` / `dma_rx_request` are TDRE & TIE and RDRF &
//!   RIE (table 18.23 lets both start the DMAC), with DMARS codes
//!   `map::dmars(RIIC0_DMA_MID, n, RID)`. The IC-7300 uses neither.
//!
//! The target is lent per access (`port`), as for the RSPI: the radio's
//! board owns its EEPROM and clock.
//!
//! Not modelled: slave mode and address matching (SAR, ICSER and ICSR1
//! are storage; the IC-7300 is the only master on its buses), 10-bit
//! addresses (a first byte 11110xx is passed on as a 7-bit address),
//! RDRFS = 1 (ACK chosen at the eighth clock), SMBus, the timeout
//! (TMOF is never set: SCL never hangs), extra clock cycles (CLO) and
//! arbitration lost on the wire (one master, a perfect bus). ICCR1's SCLO
//! and SDAO are storage: read literally, the firmware's final ICCR1 = 0x80
//! (SOWP = 0, both 0) drives both lines low, yet the radio's bus works, so
//! the model lets them change nothing; SCLI and SDAI read high.

use crate::map;
use hv_core::i2c::{I2cTarget, NoTarget};
use hv_core::mmio::{Ctx, Device, Io};

pub const SIZE: u32 = map::RIIC_SIZE;

/// Optional synchronous bus observation. This binding is outside saved device
/// state and cannot change an ACK, byte, interrupt or deadline.
#[cfg(feature = "riic-trace")]
pub mod trace {
    use core::sync::atomic::{AtomicPtr, Ordering};
    pub type Observer = fn(u32, u64, u8, u8, bool);
    static OBSERVER: AtomicPtr<()> = AtomicPtr::new(core::ptr::null_mut());
    /// Events: A = address byte (includes R/W), W/R = data, P = STOP.
    pub fn install(observer: Observer) { OBSERVER.store(observer as *mut (), Ordering::Release); }
    pub(super) fn emit(ch: u32, ns: u64, kind: u8, byte: u8, ack: bool) {
        let p = OBSERVER.load(Ordering::Acquire);
        if !p.is_null() {
            // Only install writes this pointer, with exactly this signature.
            let f: Observer = unsafe { core::mem::transmute(p) };
            f(ch, ns, kind, byte, ack);
        }
    }
}

const CR1: u32 = 0x00;
const CR2: u32 = 0x04;
const MR1: u32 = 0x08;
const MR2: u32 = 0x0c;
const MR3: u32 = 0x10;
const FER: u32 = 0x14;
const SER: u32 = 0x18;
const IER: u32 = 0x1c;
const SR1: u32 = 0x20;
const SR2: u32 = 0x24;
const SAR0: u32 = 0x28;
const BRL: u32 = 0x34;
const BRH: u32 = 0x38;
const DRT: u32 = 0x3c;
const DRR: u32 = 0x40;

pub const CR1_SDAO: u8 = 1 << 2;
pub const CR1_SCLO: u8 = 1 << 3;
pub const CR1_SOWP: u8 = 1 << 4;
pub const CR1_IICRST: u8 = 1 << 6;
pub const CR1_ICE: u8 = 1 << 7;

pub const CR2_ST: u8 = 1 << 1;
pub const CR2_RS: u8 = 1 << 2;
pub const CR2_SP: u8 = 1 << 3;
pub const CR2_TRS: u8 = 1 << 5;
pub const CR2_MST: u8 = 1 << 6;
pub const CR2_BBSY: u8 = 1 << 7;

const MR3_ACKBR: u8 = 1 << 2;
const MR3_ACKBT: u8 = 1 << 3;
const MR3_ACKWP: u8 = 1 << 4;
const MR3_WAIT: u8 = 1 << 6;

const FER_MALE: u8 = 1 << 1;
const FER_NACKE: u8 = 1 << 4;
const FER_NFE: u8 = 1 << 5;
const FER_SCLE: u8 = 1 << 6;

pub const IER_TMOIE: u8 = 1 << 0;
pub const IER_ALIE: u8 = 1 << 1;
pub const IER_STIE: u8 = 1 << 2;
pub const IER_SPIE: u8 = 1 << 3;
pub const IER_NAKIE: u8 = 1 << 4;
pub const IER_RIE: u8 = 1 << 5;
pub const IER_TEIE: u8 = 1 << 6;
pub const IER_TIE: u8 = 1 << 7;

pub const SR2_TMOF: u8 = 1 << 0;
pub const SR2_AL: u8 = 1 << 1;
pub const SR2_START: u8 = 1 << 2;
pub const SR2_STOP: u8 = 1 << 3;
pub const SR2_NACKF: u8 = 1 << 4;
pub const SR2_RDRF: u8 = 1 << 5;
pub const SR2_TEND: u8 = 1 << 6;
pub const SR2_TDRE: u8 = 1 << 7;

/// The eight GIC lines of one channel.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct RiicIrqs {
    pub tei: u32,
    pub ri: u32,
    pub ti: u32,
    pub spi: u32,
    pub sti: u32,
    pub naki: u32,
    pub ali: u32,
    pub tmoi: u32,
}

impl RiicIrqs {
    pub const fn channel(n: u32) -> RiicIrqs {
        let b = map::RIIC0_TEI_IRQ + map::RIIC_IRQ_STRIDE * n;
        RiicIrqs { tei: b, ri: b + 1, ti: b + 2, spi: b + 3, sti: b + 4, naki: b + 5, ali: b + 6, tmoi: b + 7 }
    }
}

/// What the bus is doing, until when.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
enum Op {
    /// The byte in the shift register going out.
    Tx(u8),
    /// A byte coming in.
    Rx,
    /// A received byte held a period short of its ACK, ICDRR being full.
    RxHeld,
    Restart,
    Stop,
}

#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Riic {
    channel: u32,
    irqs: RiicIrqs,
    p0_hz: u64,

    cr1: u8,
    cr2: u8,
    mr1: u8,
    mr2: u8,
    mr3: u8,
    fer: u8,
    ser: u8,
    ier: u8,
    sr1: u8,
    sr2: u8,
    sar: [u16; 3],
    brl: u8,
    brh: u8,
    drt: u8,
    drr: u8,
    /// Flags read as 1 since last cleared: only these clear on a 0 write.
    sr1_seen: u8,
    sr2_seen: u8,

    /// The operation on the bus and when it ends.
    busy: Option<(Op, u64)>,
    /// SCL is ours to clock from here (after a start or restart's hold).
    ready_at: u64,
    /// BBSY clears here, the bus free time after a stop.
    free_at: Option<u64>,
    /// The next byte sent is an address.
    addr_phase: bool,
    /// A target was addressed for reading.
    reading: bool,
    /// SCL held until ICDRR is read (after the address, or WAIT).
    rx_hold: bool,
    /// A RxHeld byte waits for ICDRR to be read.
    rx_pending: bool,
    /// ICDRT's byte was taken by a transfer that a NACK suspended: it is
    /// not sent when the suspension ends (18.3.10, TDRE caution).
    drt_stale: bool,

    /// TI/RI conditions as last seen, and rising edges not yet pulsed.
    ti_cond: bool,
    ri_cond: bool,
    edges: u8,
    levels: u8,
    now_ns: u64,
}

impl Riic {
    /// Channel `n` (0-3), its reference clock P0 at `p0_hz` (32 MHz on
    /// the IC-7300, `map::P0_HZ`).
    pub const fn new(n: u32, p0_hz: u32) -> Riic {
        Riic {
            channel: n,
            irqs: RiicIrqs::channel(n),
            p0_hz: p0_hz as u64,
            cr1: CR1_SOWP | CR1_SCLO | CR1_SDAO,
            cr2: 0,
            mr1: 0,
            mr2: 0x06,
            mr3: 0,
            fer: 0x72,
            ser: 0x09,
            ier: 0,
            sr1: 0,
            sr2: 0,
            sar: [0; 3],
            brl: 0x1f,
            brh: 0x1f,
            drt: 0xff,
            drr: 0,
            sr1_seen: 0,
            sr2_seen: 0,
            busy: None,
            ready_at: 0,
            free_at: None,
            addr_phase: false,
            reading: false,
            rx_hold: false,
            rx_pending: false,
            drt_stale: false,
            ti_cond: false,
            ri_cond: false,
            edges: 0,
            levels: 0,
            now_ns: 0,
        }
    }

    pub fn channel(&self) -> u32 {
        self.channel
    }

    pub fn irqs(&self) -> RiicIrqs {
        self.irqs
    }

    /// Lend `target` to the RIIC for one access, or one `update`.
    pub fn port<'a>(&'a mut self, target: &'a mut dyn I2cTarget) -> RiicPort<'a> {
        RiicPort { riic: self, target }
    }

    /// The INTRIICTI condition, as a DMA request.
    pub fn dma_tx_request(&self) -> bool {
        self.ier & IER_TIE != 0 && self.sr2 & SR2_TDRE != 0
    }

    /// The INTRIICRI condition, as a DMA request.
    pub fn dma_rx_request(&self) -> bool {
        self.ier & IER_RIE != 0 && self.sr2 & SR2_RDRF != 0
    }

    /// One SCL high period, one low period, in IIC cycles (18.3.13).
    fn high_low(&self) -> (u64, u64) {
        let k = if self.fer & FER_SCLE == 0 {
            1
        } else {
            let base = if (self.mr1 >> 4) & 7 == 0 { 3 } else { 2 };
            let nf = if self.fer & FER_NFE != 0 { (self.mr3 & 3) as u64 + 1 } else { 0 };
            base + nf
        };
        ((self.brh & 0x1f) as u64 + k, (self.brl & 0x1f) as u64 + k)
    }

    /// IIC cycles to ns.
    fn ns(&self, cycles: u64) -> u64 {
        (cycles << ((self.mr1 >> 4) & 7)) * 1_000_000_000 / self.p0_hz.max(1)
    }

    /// One SCL period.
    pub fn bit_ns(&self) -> u64 {
        let (h, l) = self.high_low();
        self.ns(h + l)
    }

    fn low_ns(&self) -> u64 {
        self.ns(self.high_low().1)
    }

    fn running(&self) -> bool {
        self.cr1 & (CR1_ICE | CR1_IICRST) == CR1_ICE
    }

    fn master(&self) -> bool {
        self.cr2 & CR2_MST != 0
    }

    fn set_sr2(&mut self, bits: u8, on: bool) {
        if on {
            self.sr2 |= bits;
        } else {
            self.sr2 &= !bits;
        }
        self.track();
    }

    /// Note rising edges of the two edge-detected interrupt conditions.
    fn track(&mut self) {
        let ti = self.ier & IER_TIE != 0 && self.sr2 & SR2_TDRE != 0;
        let ri = self.ier & IER_RIE != 0 && self.sr2 & SR2_RDRF != 0;
        if ti && !self.ti_cond {
            self.edges |= 1;
        }
        if ri && !self.ri_cond {
            self.edges |= 2;
        }
        self.ti_cond = ti;
        self.ri_cond = ri;
    }

    /// Start a byte from ICDRT, if the shift register is free for it.
    fn load(&mut self, t: u64) -> bool {
        if self.busy.is_some() || !self.master() || self.cr2 & CR2_TRS == 0 || self.sr2 & (SR2_TDRE | SR2_NACKF) != 0 || self.drt_stale {
            return false;
        }
        let byte = self.drt;
        self.set_sr2(SR2_TDRE, true);
        let start = t.max(self.ready_at);
        self.busy = Some((Op::Tx(byte), start + 9 * self.bit_ns()));
        true
    }

    /// What the idle bus does next at `t`, if anything; true if it did.
    fn kick_once(&mut self, t: u64) -> bool {
        if !self.running() || self.busy.is_some() {
            return false;
        }
        // Start: only onto a free bus (ST while busy was refused at the
        // write, or waits for a stop's bus free time).
        if self.cr2 & CR2_ST != 0 && self.cr2 & CR2_BBSY == 0 && self.free_at.is_none() {
            self.cr2 = (self.cr2 & !CR2_ST) | CR2_BBSY | CR2_MST | CR2_TRS;
            self.sr2 |= SR2_START;
            self.set_sr2(SR2_TDRE, true);
            self.addr_phase = true;
            self.reading = false;
            self.ready_at = t + self.bit_ns();
            return true;
        }
        if !self.master() {
            return false;
        }
        // In receive mode a condition waits for the last byte to be read.
        let can_condition = !(self.rx_hold && self.sr2 & SR2_RDRF != 0) && !self.rx_pending;
        if self.cr2 & CR2_SP != 0 && can_condition {
            self.busy = Some((Op::Stop, t.max(self.ready_at) + self.bit_ns()));
            return true;
        }
        if self.cr2 & CR2_RS != 0 && can_condition {
            self.busy = Some((Op::Restart, t.max(self.ready_at) + self.bit_ns()));
            return true;
        }
        if self.load(t) {
            return true;
        }
        if self.reading && self.cr2 & CR2_TRS == 0 && !self.rx_hold && !self.rx_pending && self.sr2 & SR2_NACKF == 0 {
            self.busy = Some((Op::Rx, t.max(self.ready_at) + 9 * self.bit_ns()));
            return true;
        }
        false
    }

    fn kick(&mut self, t: u64) {
        while self.kick_once(t) {}
    }

    /// The operation in flight ends at `t`.
    fn complete(&mut self, op: Op, t: u64, target: &mut dyn I2cTarget) {
        self.busy = None;
        match op {
            Op::Tx(byte) => {
                let addr = self.addr_phase;
                self.addr_phase = false;
                let ack = if addr {
                    target.start(t, byte >> 1, byte & 1 != 0)
                } else {
                    target.write_at(t, byte)
                };
                #[cfg(feature = "riic-trace")]
                trace::emit(self.channel, t, if addr { b'A' } else { b'W' }, byte, ack);
                if ack {
                    self.mr3 &= !MR3_ACKBR;
                } else {
                    self.mr3 |= MR3_ACKBR;
                }
                if !ack && self.fer & FER_NACKE != 0 {
                    // 18.10.2: suspended; a byte already waiting in ICDRT
                    // moves to the shift register but TDRE stays 0.
                    if self.sr2 & SR2_TDRE != 0 {
                        self.sr2 |= SR2_TEND;
                    } else {
                        self.drt_stale = true;
                    }
                    self.sr2 |= SR2_NACKF;
                } else if ack && addr && byte & 1 != 0 {
                    // Master receive from here (18.5.4 (3)).
                    self.reading = true;
                    self.cr2 &= !CR2_TRS;
                    self.rx_hold = true;
                    self.set_sr2(SR2_TDRE, false);
                    self.set_sr2(SR2_RDRF, true);
                } else if self.sr2 & SR2_TDRE != 0 {
                    self.sr2 |= SR2_TEND;
                }
            }
            Op::Rx | Op::RxHeld => {
                if self.sr2 & SR2_RDRF != 0 {
                    // ICDRR still full: hold short of the ACK (18.3.15).
                    self.rx_pending = true;
                } else {
                    let ack = self.mr3 & MR3_ACKBT == 0;
                    self.drr = target.read_at(t, ack);
                    #[cfg(feature = "riic-trace")]
                    trace::emit(self.channel, t, b'R', self.drr, ack);
                    self.set_sr2(SR2_RDRF, true);
                    if self.mr3 & MR3_WAIT != 0 {
                        self.rx_hold = true;
                    }
                }
            }
            Op::Restart => {
                self.cr2 = (self.cr2 & !(CR2_RS | CR2_SP)) | CR2_TRS;
                self.sr2 |= SR2_START;
                self.drt_stale = false;
                self.set_sr2(SR2_TDRE, true);
                self.addr_phase = true;
                self.reading = false;
                self.rx_hold = false;
                self.ready_at = t + self.bit_ns();
            }
            Op::Stop => {
                target.stop(t);
                #[cfg(feature = "riic-trace")]
                trace::emit(self.channel, t, b'P', 0, false);
                self.cr2 &= !(CR2_SP | CR2_RS | CR2_ST | CR2_MST | CR2_TRS);
                self.sr2 &= !(SR2_START | SR2_TEND);
                self.sr2 |= SR2_STOP;
                self.set_sr2(SR2_TDRE, false);
                self.mr3 &= !MR3_ACKBT;
                self.sr1 = 0;
                self.addr_phase = false;
                self.reading = false;
                self.rx_hold = false;
                self.drt_stale = false;
                self.free_at = Some(t + self.low_ns());
            }
        }
        self.kick(t);
    }

    /// Play the bus forward to `now`, events in time order.
    fn advance(&mut self, now: u64, target: &mut dyn I2cTarget) {
        let now = now.max(self.now_ns);
        loop {
            let op = self.busy.filter(|&(_, t)| t <= now);
            let free = self.free_at.filter(|&t| t <= now);
            match (op, free) {
                (Some((o, t)), f) if f.is_none_or(|f| t <= f) => self.complete(o, t, target),
                (_, Some(f)) => {
                    self.free_at = None;
                    self.cr2 &= !CR2_BBSY;
                    self.kick(f);
                }
                _ => break,
            }
        }
        self.now_ns = now;
    }

    /// Table 18.6: IICRST with ICE = 0 resets every register but ICE and
    /// IICRST; with ICE = 1, the status, the conditions and the mode.
    fn reset(&mut self, full: bool) {
        if full {
            let keep = self.cr1 & (CR1_ICE | CR1_IICRST);
            let (n, p0) = (self.channel, self.p0_hz as u32);
            let (edges, levels, now) = (self.edges, self.levels, self.now_ns);
            *self = Riic::new(n, p0);
            self.cr1 = (self.cr1 & !(CR1_ICE | CR1_IICRST)) | keep;
            self.edges = edges;
            self.levels = levels;
            self.now_ns = now;
        } else {
            self.cr2 &= CR2_BBSY;
            self.sr1 = 0;
            self.sr2 = 0;
            self.busy = None;
            self.addr_phase = false;
            self.reading = false;
            self.rx_hold = false;
            self.rx_pending = false;
            self.drt_stale = false;
        }
        self.track();
    }

    fn write_cr1(&mut self, v: u8) {
        let mut keep = self.cr1 & (CR1_SCLO | CR1_SDAO);
        if v & CR1_SOWP == 0 {
            keep = v & (CR1_SCLO | CR1_SDAO);
        }
        self.cr1 = (v & (CR1_ICE | CR1_IICRST)) | CR1_SOWP | keep;
        if v & CR1_IICRST != 0 {
            self.reset(v & CR1_ICE == 0);
        }
    }

    fn write_cr2(&mut self, v: u8) {
        let bbsy = self.cr2 & CR2_BBSY != 0;
        let req = CR2_ST | CR2_RS | CR2_SP;
        // A 0 withdraws a request; a 1 makes one only as below.
        let mut cr2 = (self.cr2 & !req) | (self.cr2 & req & v);
        if v & CR2_ST != 0 {
            if bbsy && self.fer & FER_MALE != 0 && self.running() {
                // 18.3.10, AL: a start requested on a busy bus.
                self.sr2 |= SR2_AL;
            } else {
                cr2 |= CR2_ST;
            }
        }
        if v & CR2_RS != 0 && bbsy {
            cr2 |= CR2_RS;
        }
        if v & CR2_SP != 0 && bbsy && self.master() {
            cr2 |= CR2_SP;
        }
        self.cr2 = cr2;
    }

    fn write_mr3(&mut self, v: u8) {
        let ackbt = if self.mr3 & MR3_ACKWP != 0 { v & MR3_ACKBT } else { self.mr3 & MR3_ACKBT };
        self.mr3 = (v & !(MR3_ACKBT | MR3_ACKBR)) | ackbt | (self.mr3 & MR3_ACKBR);
    }

    fn write_sr2(&mut self, v: u8) {
        // TDRE has no write side; the rest clear on 0 after a 1 was read.
        let clear = !v & self.sr2_seen & self.sr2 & !SR2_TDRE;
        self.sr2 &= !clear;
        self.sr2_seen &= self.sr2;
        self.track();
    }

    fn read_drr(&mut self) -> u8 {
        self.set_sr2(SR2_RDRF, false);
        if self.rx_hold {
            self.rx_hold = false;
        }
        if self.rx_pending {
            // The held byte finishes its ACK a period from now.
            self.rx_pending = false;
            self.busy = Some((Op::RxHeld, self.now_ns + self.bit_ns()));
        }
        self.drr
    }

    fn read8(&mut self, off: u32) -> u8 {
        match off {
            // SCLI/SDAI: the lines, pulled up between transfers.
            CR1 => self.cr1 | 3,
            CR2 => self.cr2,
            MR1 => self.mr1 | 0x08,
            MR2 => self.mr2,
            MR3 => self.mr3,
            FER => self.fer,
            SER => self.ser,
            IER => self.ier,
            SR1 => {
                self.sr1_seen |= self.sr1;
                self.sr1
            }
            SR2 => {
                self.sr2_seen |= self.sr2;
                self.sr2
            }
            0x28 | 0x2c | 0x30 => self.sar[((off - SAR0) / 4) as usize] as u8,
            0x29 | 0x2d | 0x31 => (self.sar[((off - SAR0 - 1) / 4) as usize] >> 8) as u8,
            BRL => self.brl | 0xe0,
            BRH => self.brh | 0xe0,
            DRT => self.drt,
            DRR => self.read_drr(),
            _ => 0,
        }
    }

    fn write8(&mut self, off: u32, v: u8) {
        match off {
            CR1 => self.write_cr1(v),
            CR2 => self.write_cr2(v),
            // CKS only: BC counts on its own, and is 0 between frames.
            MR1 => self.mr1 = v & 0x70,
            MR2 => self.mr2 = v & 0xf7,
            MR3 => self.write_mr3(v),
            FER => self.fer = v & 0x7f,
            SER => self.ser = v & 0xad,
            IER => {
                self.ier = v;
                self.track();
            }
            SR1 => {
                let clear = !v & self.sr1_seen & self.sr1;
                self.sr1 &= !clear;
                self.sr1_seen &= self.sr1;
            }
            SR2 => self.write_sr2(v),
            0x28 | 0x2c | 0x30 => {
                let s = &mut self.sar[((off - SAR0) / 4) as usize];
                *s = (*s & 0xff00) | v as u16;
            }
            0x29 | 0x2d | 0x31 => {
                let s = &mut self.sar[((off - SAR0 - 1) / 4) as usize];
                *s = (*s & 0x00ff) | ((v as u16 & 0x83) << 8);
            }
            BRL => self.brl = v & 0x1f,
            BRH => self.brh = v & 0x1f,
            DRT => {
                self.drt = v;
                self.drt_stale = false;
                self.sr2 &= !SR2_TEND;
                self.set_sr2(SR2_TDRE, false);
            }
            _ => {}
        }
    }

    fn mmio_read(&mut self, ctx: &Ctx, offset: u32, size: u8, t: &mut dyn I2cTarget) -> u32 {
        self.advance(ctx.now_ns, t);
        let v = (0..size as u32).fold(0u32, |v, i| v | (self.read8(offset + i) as u32) << (8 * i));
        self.kick(self.now_ns);
        v
    }

    fn mmio_write(&mut self, ctx: &Ctx, offset: u32, size: u8, value: u32, t: &mut dyn I2cTarget) {
        self.advance(ctx.now_ns, t);
        for i in 0..size as u32 {
            self.write8(offset + i, (value >> (8 * i)) as u8);
        }
        self.kick(self.now_ns);
    }

    fn lines(&self) -> u8 {
        let (s, e) = (self.sr2, self.ier);
        let tei = s & SR2_TEND != 0 && e & IER_TEIE != 0;
        let spi = s & SR2_STOP != 0 && e & IER_SPIE != 0;
        let sti = s & SR2_START != 0 && e & IER_STIE != 0;
        let naki = s & SR2_NACKF != 0 && e & IER_NAKIE != 0;
        let ali = s & SR2_AL != 0 && e & IER_ALIE != 0;
        let tmoi = s & SR2_TMOF != 0 && e & IER_TMOIE != 0;
        tei as u8 | (spi as u8) << 1 | (sti as u8) << 2 | (naki as u8) << 3 | (ali as u8) << 4 | (tmoi as u8) << 5
    }

    fn mmio_update(&mut self, ctx: &Ctx, io: &mut Io, t: &mut dyn I2cTarget) {
        self.advance(ctx.now_ns, t);
        if self.edges & 1 != 0 {
            io.irq.pulse(self.irqs.ti);
        }
        if self.edges & 2 != 0 {
            io.irq.pulse(self.irqs.ri);
        }
        self.edges = 0;
        let now = self.lines();
        let changed = now ^ self.levels;
        let ids = [self.irqs.tei, self.irqs.spi, self.irqs.sti, self.irqs.naki, self.irqs.ali, self.irqs.tmoi];
        for (i, id) in ids.iter().enumerate() {
            if changed & (1 << i) != 0 {
                io.irq.set_level(*id, now & (1 << i) != 0);
            }
        }
        self.levels = now;
    }

    fn next_event(&self) -> Option<u64> {
        let op = self.busy.map(|(_, t)| t);
        // Edges not yet pulsed want an update now.
        let edge = (self.edges != 0).then_some(self.now_ns);
        [op, self.free_at, edge].into_iter().flatten().min()
    }
}

impl Device for Riic {
    fn name(&self) -> &'static str {
        "riic"
    }
    fn read(&mut self, ctx: &Ctx, offset: u32, size: u8) -> u32 {
        self.mmio_read(ctx, offset, size, &mut NoTarget)
    }
    fn write(&mut self, ctx: &Ctx, offset: u32, size: u8, value: u32) {
        self.mmio_write(ctx, offset, size, value, &mut NoTarget)
    }
    fn update(&mut self, ctx: &Ctx, io: &mut Io) {
        self.mmio_update(ctx, io, &mut NoTarget)
    }
    fn next_event_ns(&self) -> Option<u64> {
        self.next_event()
    }
}

/// The RIIC with its bus attached, as the bus maps it.
pub struct RiicPort<'a> {
    pub riic: &'a mut Riic,
    pub target: &'a mut dyn I2cTarget,
}

impl Device for RiicPort<'_> {
    fn name(&self) -> &'static str {
        "riic"
    }
    fn read(&mut self, ctx: &Ctx, offset: u32, size: u8) -> u32 {
        self.riic.mmio_read(ctx, offset, size, self.target)
    }
    fn write(&mut self, ctx: &Ctx, offset: u32, size: u8, value: u32) {
        self.riic.mmio_write(ctx, offset, size, value, self.target)
    }
    fn update(&mut self, ctx: &Ctx, io: &mut Io) {
        self.riic.mmio_update(ctx, io, self.target)
    }
    fn next_event_ns(&self) -> Option<u64> {
        self.riic.next_event()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hv_core::mmio::testkit::{Irqs, Ram};

    const P0: u32 = 32_000_000;

    #[cfg(feature = "riic-trace")]
    #[test]
    fn trace_observes_completed_bytes_without_changing_bus_results() {
        use std::sync::Mutex;
        const STAMP: u64 = 0xfedc_ba98_7654_0000;
        static EVENTS: Mutex<Vec<(u8, u8, bool)>> = Mutex::new(Vec::new());
        trace::install(|ch, ns, kind, byte, ack| {
            if ch == 3 && ns == STAMP {
                EVENTS.lock().unwrap().push((kind, byte, ack));
            }
        });
        let mut r = Riic::new(3, P0);
        let mut bus = Bus { addr: 0x32, ev: Vec::new(), next: 0x37, selected: false };
        r.addr_phase = true;
        r.complete(Op::Tx(0x65), STAMP, &mut bus);
        assert!(r.reading);
        r.sr2 &= !SR2_RDRF;
        r.mr3 |= MR3_ACKBT;
        r.complete(Op::Rx, STAMP, &mut bus);
        assert_eq!(r.drr, 0x77);
        r.complete(Op::Stop, STAMP, &mut bus);
        r.addr_phase = true;
        r.complete(Op::Tx(0x98), STAMP, &mut bus);
        assert_ne!(r.sr2 & SR2_NACKF, 0);
        assert_eq!(*EVENTS.lock().unwrap(),
                   [(b'A', 0x65, true), (b'R', 0x77, false),
                    (b'P', 0, false), (b'A', 0x98, false)]);
        assert_eq!(bus.ev, [Ev::Start(STAMP, 0x32, true), Ev::R(false),
                            Ev::Stop(STAMP), Ev::Start(STAMP, 0x4c, false)]);
    }

    #[derive(Debug, PartialEq, Eq, Clone)]
    enum Ev {
        Start(u64, u8, bool),
        W(u8),
        R(bool),
        Stop(u64),
    }

    /// A bus that records what the controller did; one device at `addr`
    /// that answers reads with 0x40, 0x41, ...
    struct Bus {
        addr: u8,
        ev: Vec<Ev>,
        next: u8,
        selected: bool,
        byte_times: Vec<u64>,
    }
    impl I2cTarget for Bus {
        fn start(&mut self, t: u64, a: u8, r: bool) -> bool {
            self.ev.push(Ev::Start(t, a, r));
            self.selected = a == self.addr;
            self.selected
        }
        fn write(&mut self, b: u8) -> bool {
            self.ev.push(Ev::W(b));
            self.selected
        }
        fn read(&mut self, ack: bool) -> u8 {
            self.ev.push(Ev::R(ack));
            self.next += 1;
            0x3f + self.next
        }
        fn write_at(&mut self, t: u64, b: u8) -> bool {
            self.byte_times.push(t);
            self.write(b)
        }
        fn read_at(&mut self, t: u64, ack: bool) -> u8 {
            self.byte_times.push(t);
            self.read(ack)
        }
        fn stop(&mut self, t: u64) {
            self.ev.push(Ev::Stop(t));
        }
    }

    struct Rig {
        r: Riic,
        bus: Bus,
        irqs: Irqs,
        now: u64,
    }

    impl Rig {
        fn new(n: u32) -> Rig {
            Rig { r: Riic::new(n, P0), bus: Bus { addr: 0x50, ev: vec![], next: 0, selected: false, byte_times: vec![] }, irqs: Irqs::default(), now: 0 }
        }
        fn rd(&mut self, off: u32) -> u32 {
            let c = Ctx { now_ns: self.now };
            let v = self.r.port(&mut self.bus).read(&c, off, 1);
            self.sync();
            v
        }
        fn wr(&mut self, off: u32, v: u32) {
            let c = Ctx { now_ns: self.now };
            self.r.port(&mut self.bus).write(&c, off, 1, v);
            self.sync();
        }
        fn sync(&mut self) {
            let c = Ctx { now_ns: self.now };
            let mut ram = Ram::new(0, 4);
            let mut io = Io { irq: &mut self.irqs, mem: &mut ram };
            self.r.port(&mut self.bus).update(&c, &mut io);
        }
        fn at(&mut self, t: u64) {
            self.now = t;
            self.sync();
        }
        fn run(&mut self) {
            while let Some(t) = self.r.next_event_ns() {
                self.at(t.max(self.now));
                if self.r.busy.is_none() && self.r.free_at.is_none() {
                    break;
                }
            }
        }
        /// The IC-7300's RIIC2 set-up, as QEMU traced it.
        fn ic7300_init(&mut self) {
            for (o, v) in [(CR1, 0x4c), (CR1, 0xcc), (SAR0, 0xa0), (MR1, 0x10), (BRL, 0xf7), (BRH, 0xf2), (MR3, 0x10), (CR1, 0x80)] {
                self.wr(o, v);
            }
        }
        fn clear_sr2(&mut self, bit: u32) {
            let v = self.rd(SR2);
            self.wr(SR2, v & !bit);
        }
    }

    #[test]
    fn gic_ids_dma_codes_and_reset_values() {
        // The manual's interrupt table: RIIC2 is 205-212, RIIC3 213-220.
        let i = RiicIrqs::channel(2);
        assert_eq!((i.tei, i.ri, i.ti, i.spi, i.sti, i.naki, i.ali, i.tmoi), (205, 206, 207, 208, 209, 210, 211, 212));
        assert_eq!((RiicIrqs::channel(3).tei, RiicIrqs::channel(3).tmoi), (213, 220));
        assert_eq!(RiicIrqs::channel(0).tei, 189);
        assert_eq!(map::dmars(map::RIIC0_DMA_MID, 2, map::DMA_RID_TX), 0x189);
        let mut r = Rig::new(0);
        let regs: Vec<u32> = [CR1, CR2, MR1, MR2, MR3, FER, SER, IER, SR1, SR2, BRL, BRH, DRT, DRR].iter().map(|&o| r.rd(o)).collect();
        assert_eq!(regs, [0x1f, 0, 0x08, 0x06, 0, 0x72, 0x09, 0, 0, 0, 0xff, 0xff, 0xff, 0]);
    }

    #[test]
    fn bit_rate_from_cks_brl_brh_and_the_filter() {
        let mut r = Rig::new(2);
        r.ic7300_init();
        assert_eq!(r.rd(CR1), 0x93, "ICE, SOWP, SCLO/SDAO as written, the lines high");
        // IIC = 16 MHz; (18 + 3) + (23 + 3) cycles: SCLE, NFE, one stage.
        assert_eq!(r.r.bit_ns(), 47 * 1_000_000_000 / 16_000_000);
        r.wr(FER, 0x32); // SCLE off: + 1 each
        assert_eq!(r.r.bit_ns(), 43 * 1_000_000_000 / 16_000_000);
        r.wr(FER, 0x52); // SCLE, no filter
        r.wr(MR1, 0); // IIC = P0: + 3 each
        assert_eq!(r.r.bit_ns(), (21 + 26) * 1_000_000_000 / 32_000_000);
    }

    #[test]
    fn write_transaction_flags_edges_and_timing() {
        let mut r = Rig::new(2);
        r.ic7300_init();
        let ids = r.r.irqs();
        let bit = r.r.bit_ns();
        r.wr(IER, 0x14);
        r.wr(CR2, CR2_ST as u32);
        assert_eq!(r.rd(CR2), (CR2_BBSY | CR2_MST | CR2_TRS) as u32, "a start at once on a free bus");
        assert!(r.irqs.high(ids.sti));
        assert_eq!(r.rd(SR2), (SR2_TDRE | SR2_START) as u32);
        r.clear_sr2(SR2_START as u32);
        assert!(!r.irqs.high(ids.sti));
        r.wr(IER, 0x90);
        r.wr(DRT, 0xa0);
        // TIE on TDRE, then ICDRT emptying at once: two edges, which the
        // GIC holds as one pending TI while the STI handler runs.
        assert_eq!(r.irqs.pulses, [ids.ti, ids.ti]);
        assert_eq!(r.rd(SR2) & SR2_TDRE as u32, SR2_TDRE as u32, "the shift register took it");
        r.wr(DRT, 0x01);
        assert_eq!(r.rd(SR2) & SR2_TDRE as u32, 0, "the next waits");
        // The address goes out after the start's hold and nine clocks.
        let t_addr = bit + 9 * bit;
        r.at(t_addr - 1);
        assert!(r.bus.ev.is_empty());
        r.at(t_addr);
        assert_eq!(r.bus.ev, [Ev::Start(t_addr, 0x50, false)]);
        assert_eq!(r.irqs.pulses.len(), 3, "0x01 moved in: TDRE rose again");
        r.wr(IER, 0x50);
        r.at(t_addr + 9 * bit);
        assert_eq!(r.bus.ev[1], Ev::W(0x01));
        assert_eq!(r.bus.byte_times, [t_addr + 9 * bit], "data byte time, before STOP");
        assert!(r.irqs.high(ids.tei), "TEND: nothing waited in ICDRT");
        r.clear_sr2(SR2_TEND as u32);
        r.wr(IER, 0x18);
        r.wr(CR2, CR2_SP as u32);
        let t_stop = t_addr + 10 * bit;
        r.at(t_stop);
        assert_eq!(r.bus.ev[2], Ev::Stop(t_stop));
        assert!(r.irqs.high(ids.spi));
        assert_eq!(r.rd(CR2), CR2_BBSY as u32, "slave receive, bus not yet free");
        assert_eq!(r.rd(SR2), SR2_STOP as u32, "TDRE and TEND cleared by the stop");
        r.run();
        assert_eq!(r.rd(CR2), 0, "free after the bus free time");
    }

    #[test]
    fn nack_suspends_and_a_restart_polls_again() {
        // The firmware's NAKI handler: clear NACKF, STIE, RS - an EEPROM
        // busy writing is polled by restarting until it ACKs.
        let mut r = Rig::new(2);
        r.ic7300_init();
        let ids = r.r.irqs();
        r.bus.addr = 0x51;
        r.wr(IER, 0x14);
        r.wr(CR2, CR2_ST as u32);
        r.clear_sr2(SR2_START as u32);
        r.wr(IER, 0x90);
        r.wr(DRT, 0xa0);
        r.wr(DRT, 0x3e);
        r.run();
        assert!(r.irqs.high(ids.naki));
        assert_eq!(r.rd(SR2) & SR2_NACKF as u32, SR2_NACKF as u32);
        assert_eq!(r.rd(MR3) & MR3_ACKBR as u32, MR3_ACKBR as u32);
        assert_eq!(r.bus.ev.len(), 1, "0x3e was not sent");
        r.bus.addr = 0x50;
        r.clear_sr2(SR2_NACKF as u32);
        r.wr(IER, 0x14);
        r.wr(CR2, CR2_RS as u32);
        r.run();
        assert!(r.irqs.high(ids.sti), "restart issued");
        assert_eq!(r.bus.ev.len(), 1, "and nothing more sent: the stale 0x3e is dropped");
        r.clear_sr2(SR2_START as u32);
        r.wr(DRT, 0xa0);
        r.run();
        assert!(matches!(r.bus.ev.last(), Some(Ev::Start(_, 0x50, false))), "ACKed this time");
        assert_eq!(r.rd(MR3) & MR3_ACKBR as u32, 0);
    }

    #[test]
    fn start_on_a_busy_bus_loses_arbitration() {
        let mut r = Rig::new(1);
        r.ic7300_init();
        r.wr(IER, IER_ALIE as u32);
        r.wr(CR2, CR2_ST as u32);
        r.wr(CR2, CR2_ST as u32);
        assert!(r.irqs.high(r.r.irqs().ali));
        assert_eq!(r.rd(SR2) & SR2_AL as u32, SR2_AL as u32);
    }

    #[test]
    fn receive_holds_for_the_dummy_read_and_wait() {
        // Address with R, dummy read, then WAIT: SCL held after each byte
        // until ICDRR is read; ACKBT decides each byte's ACK.
        let mut r = Rig::new(2);
        r.ic7300_init();
        let ids = r.r.irqs();
        let bit = r.r.bit_ns();
        r.wr(MR3, 0x50); // WAIT, ACKBT 0
        r.wr(IER, 0x30);
        r.wr(CR2, CR2_ST as u32);
        r.wr(DRT, 0xa1);
        r.run();
        assert_eq!(r.rd(CR2), (CR2_BBSY | CR2_MST) as u32, "master receive");
        assert_eq!(r.rd(SR2) & (SR2_RDRF | SR2_TDRE) as u32, SR2_RDRF as u32);
        assert_eq!(r.irqs.pulses, [ids.ri]);
        assert_eq!(r.r.next_event_ns(), None, "held for the dummy read");
        let t = r.now;
        r.rd(DRR);
        r.run();
        assert_eq!(r.now, t + 9 * bit);
        assert_eq!(r.bus.ev.last(), Some(&Ev::R(true)));
        assert_eq!(r.bus.byte_times, [t + 9 * bit]);
        r.wr(MR3, 0x58); // NACK the next
        assert_eq!(r.rd(DRR), 0x40);
        r.run();
        assert_eq!(r.bus.ev.last(), Some(&Ev::R(false)));
        assert_eq!(r.bus.byte_times, [t + 9 * bit, t + 18 * bit]);
        r.wr(CR2, CR2_SP as u32);
        r.run();
        assert!(!r.bus.ev.contains(&Ev::Stop(r.now)) && !matches!(r.bus.ev.last(), Some(Ev::Stop(_))), "SP waits for the last byte to be read");
        assert_eq!(r.rd(DRR), 0x41);
        r.run();
        assert!(matches!(r.bus.ev.last(), Some(Ev::Stop(_))));
        assert_eq!(r.rd(MR3) & MR3_ACKBT as u32, 0, "a stop clears ACKBT");
    }

    #[test]
    fn continuous_receive_holds_a_byte_short_of_its_ack() {
        // WAIT = 0: the next byte follows at once; one finishing while
        // ICDRR is full waits there and ends a period after the read.
        let mut r = Rig::new(2);
        r.ic7300_init();
        let bit = r.r.bit_ns();
        r.wr(CR2, CR2_ST as u32);
        r.wr(DRT, 0xa1);
        r.run();
        r.rd(DRR);
        let t0 = r.now;
        r.at(t0 + 9 * bit);
        r.at(t0 + 18 * bit);
        assert_eq!(r.bus.ev.iter().filter(|e| matches!(e, Ev::R(_))).count(), 1, "the second is held");
        r.at(t0 + 30 * bit);
        assert_eq!(r.rd(DRR), 0x40);
        assert_eq!(r.r.next_event_ns(), Some(t0 + 31 * bit));
        r.at(t0 + 31 * bit);
        assert_eq!(r.rd(DRR), 0x41);
    }

    #[test]
    fn mr3_ackbt_needs_ackwp_already_set() {
        let mut r = Rig::new(0);
        r.wr(MR3, 0x18);
        assert_eq!(r.rd(MR3), 0x10, "ACKWP and ACKBT together: ACKBT unchanged");
        r.wr(MR3, 0x18);
        assert_eq!(r.rd(MR3), 0x18);
        r.wr(MR3, 0x08);
        assert_eq!(r.rd(MR3), 0x08, "ACKWP was 1 for this write");
        r.wr(MR3, 0x00);
        assert_eq!(r.rd(MR3), 0x08, "now protected");
    }
}
