//! RSPI, the Renesas serial peripheral interface: one instance per channel
//! (RSPI0-4, `map::RSPI0_BASE` + 0x800 n), as a master driving an
//! `SpiTarget`.
//!
//! Written from the RZ/A1H hardware manual (R01UH0403EJ, section 16) and
//! the IC-7300 firmware's own driver, the band-scope link to the FPGA on
//! RSPI2 (v1.42, 0x200b6444-0x200b6d60; icom-emu notes/fpga-link.md). That
//! driver is the client this model was checked against:
//!
//! - **Set-up** (0x200b69f0): SPCR 0 then 8 (MSTR), SPPCR 0x20, SPBR 1,
//!   SPDCR 0x20 (byte access), SPCKD/SSLND/SPND 0, SPSCR 0, SPCMD0 0xe78c
//!   (all three delays enabled, 8-bit, MSB first, SSLKP, BRDV 3, CPOL 0,
//!   CPHA 0), SPBFCR 0xf0 then 0x30 (both buffers reset; SPTEF only when
//!   the transmit buffer is empty, SPRF at one byte), SSLP 0, SPCR 8.
//! - **Register frame** (0x200b6c50): wait for SPSR.TEND, pulse
//!   SPBFCR.TXRST, SPCR 0x48 (SPE|MSTR), then up to eight SPDR writes back
//!   to back with no flag check - the 8-byte buffer plus the shift register
//!   is what makes that safe. An MTU2 TGI4D timeout 5 us a byte later
//!   polls TEND (with no limit), pulses RXRST and writes SPCR 8.
//! - **Sweep read** (0x200b6d0c, ISR 0x200b6500 on SPRI2 = GIC 277): SPCR
//!   0xc8 (SPRIE|SPE|MSTR), SPDR = 0x90; on SPRI, RXRST and SPDR = 0; on
//!   the next SPRI read the header byte and, if it is a new sweep, start
//!   DMA ch1 (RX, DMARS 0x12a) and ch2 (TX, 0x129) for 475 bytes and write
//!   SPCR 0xe8 (SPTIE too). DMA end writes SPCR 8.
//!
//! What is modelled, master mode (MSTR = 1), from the manual:
//!
//! - **Buffers** (16.3.5, 16.3.14, 16.3.15): an 8-byte transmit FIFO and a
//!   32-byte receive FIFO, counted in bytes (SPBFDR). An SPDR access moves
//!   SPDCR.SPLW bytes (1, 2 or 4) whatever the bus access size, as the
//!   manual tells software to make them agree; a write that does not fit
//!   is lost (table 16.7, A), a read of an empty buffer returns 0 for the
//!   missing bytes (C, "undefined"). TXRST/RXRST empty a buffer and keep
//!   it empty while they are set.
//! - **Flags** (16.3.4): SPTEF = transmit count <= TXTRG's level, SPRF =
//!   receive count >= RXTRG's; both follow the buffers and have no write
//!   side. TEND is set when a frame ends with nothing left to send and
//!   cleared when data moves into the shift register; clearing SPE sets it
//!   (16.4.7). MODF and OVRF are slave-mode errors and are never raised
//!   here, but clear as the part's do (0 written after 1 read).
//! - **Transfers** (16.4.8): a frame starts when the shift register is
//!   loaded and the receive buffer has room for it (with SPDCR.TXDMY and an
//!   empty buffer, the last frame sent is repeated); its MISO is pushed into
//!   the receive buffer when it ends. A full receive buffer stalls the next
//!   frame rather than overrunning, as in master mode it does.
//! - **Commands** (16.3.6, 16.3.13, 16.4.8 (c)): SPSCR.SPSLN picks a
//!   sequence of 1-4 SPCMDs; SPSSR shows the pointer, reset to SPCMD0 when
//!   SPE is set and advanced as each frame ends. Each frame takes its
//!   length (SPB), bit order (LSBF), rate (BRDV), delays and SSLKP from the
//!   command in force when it was loaded.
//! - **SSL** (16.4.8 (d)): the RZ/A1H has one slave-select per channel
//!   (SSLn0), so the target always sees `select(ssl = 0)`. It is asserted
//!   at the first frame, negated after the SSL negation delay of a frame
//!   whose command has SSLKP = 0, and held across frames while SSLKP = 1
//!   until SPE is cleared. The FPGA relies on exactly that: the firmware
//!   clears SPE after every transaction, and the selection is the FPGA's
//!   frame boundary.
//! - **Timing** (16.3.8, 16.4.8 (e)-(g)): RSPCK = P1 / (2 (SPBR + 1)
//!   2^BRDV). A frame takes the RSPCK delay plus its bits; the next may
//!   start after the SSL negation delay and the next-access delay (+2 P1),
//!   charged between every frame, burst or not, as figure 16.16 draws
//!   them. On the IC-7300 that is 11 RSPCK of 500 ns + 31 ns a byte, a
//!   little over the 5 us (10 RSPCK) the firmware's TGI4D timeout allows:
//!   an 8-byte frame ends 3.2 us after it, and the driver's TEND poll
//!   absorbs that, as it would any shortfall on the part.
//! - **Interrupts are levels** (table 16.11): SPRI = SPRIE & SPRF, SPTI =
//!   SPTIE & SPTEF, SPEI = SPEIE & (MODF | OVRF), at GIC 270 + 3n onwards
//!   (`map::RSPI0_SPEI_IRQ`).
//! - **DMA**: `dma_tx_request` / `dma_rx_request` are the SPTI/SPRI
//!   conditions (table 16.11 lets both start the DMAC), with DMARS codes
//!   `map::dmars(RSPI0_DMA_MID, n, RID)`: 0x129/0x12a for RSPI2. Data moves
//!   through SPDR as for the CPU.
//! - **Loopback** (SPPCR.SPLP, 16.4.10): received data is the data sent,
//!   and the target sees nothing.
//!
//! The far end. Frames are handed to the `SpiTarget` as bytes in wire
//! order (spi.rs): a 16- or 32-bit MSB-first frame high byte first, an
//! LSB-first one low byte first with each byte's bits reversed. The target
//! is lent per access (`port`), as SSIF lends its peer, because the board
//! owns the FPGA; mapping the bare `Rspi` runs it against `NoTarget`.
//! `transfer` is called when the frame ends, at that guest time, so a
//! frame cut short by clearing SPE never reaches the target.
//!
//! Not modelled: slave mode (the IC-7300 is master on every channel it
//! uses; with MSTR = 0 nothing moves), mode-fault and overrun detection,
//! which belong to it, MOSI idle levels and clock polarity/phase, which
//! do not change the bytes.

use crate::fifo::Fifo;
use crate::map;
use crate::spi::{NoTarget, SpiTarget};
use hv_core::mmio::{Ctx, Device, Io};

pub const TX_DEPTH: usize = 8;
pub const RX_DEPTH: usize = 32;
pub const SIZE: u32 = map::RSPI_SIZE;

const SPCR: u32 = 0x00;
const SSLP: u32 = 0x01;
const SPPCR: u32 = 0x02;
const SPSR: u32 = 0x03;
const SPDR: u32 = 0x04;
const SPSCR: u32 = 0x08;
const SPSSR: u32 = 0x09;
const SPBR: u32 = 0x0a;
const SPDCR: u32 = 0x0b;
const SPCKD: u32 = 0x0c;
const SSLND: u32 = 0x0d;
const SPND: u32 = 0x0e;
const SPCMD0: u32 = 0x10;
const SPBFCR: u32 = 0x20;
const SPBFDR: u32 = 0x22;

pub const SPCR_MSTR: u8 = 1 << 3;
pub const SPCR_SPEIE: u8 = 1 << 4;
pub const SPCR_SPTIE: u8 = 1 << 5;
pub const SPCR_SPE: u8 = 1 << 6;
pub const SPCR_SPRIE: u8 = 1 << 7;

pub const SPSR_OVRF: u8 = 1 << 0;
pub const SPSR_MODF: u8 = 1 << 2;
pub const SPSR_SPTEF: u8 = 1 << 5;
pub const SPSR_TEND: u8 = 1 << 6;
pub const SPSR_SPRF: u8 = 1 << 7;

const SPPCR_SPLP: u8 = 1 << 0;
const SPDCR_TXDMY: u8 = 1 << 7;
pub const SPBFCR_RXRST: u8 = 1 << 6;
pub const SPBFCR_TXRST: u8 = 1 << 7;

const CMD_SSLKP: u16 = 1 << 7;
const CMD_LSBF: u16 = 1 << 12;
const CMD_SPNDEN: u16 = 1 << 13;
const CMD_SLNDEN: u16 = 1 << 14;
const CMD_SCKDEN: u16 = 1 << 15;
/// Bits 6-4 are reserved and read 0.
const CMD_MASK: u16 = 0xff8f;
const CMD_RESET: u16 = 0x070d;

/// The three GIC lines of one channel.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct RspiIrqs {
    pub spei: u32,
    pub spri: u32,
    pub spti: u32,
}

impl RspiIrqs {
    pub const fn channel(n: u32) -> RspiIrqs {
        let b = map::RSPI0_SPEI_IRQ + map::RSPI_IRQ_STRIDE * n;
        RspiIrqs { spei: b, spri: b + 1, spti: b + 2 }
    }
}

/// The frame in the shift register.
#[derive(Clone, Copy, Debug)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
struct Frame {
    data: u32,
    bytes: u8,
    cmd: u16,
    /// When it was loaded, or when it was last seen waiting for room in
    /// the receive buffer: it cannot start before this.
    ready_at: u64,
    /// Start and end, once room was found.
    span: Option<(u64, u64)>,
}

#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Rspi {
    channel: u32,
    irqs: RspiIrqs,
    p1_hz: u64,

    spcr: u8,
    sslp: u8,
    sppcr: u8,
    spscr: u8,
    spbr: u8,
    spdcr: u8,
    spckd: u8,
    sslnd: u8,
    spnd: u8,
    spcmd: [u16; 4],
    spbfcr: u8,
    /// MODF/OVRF: never set in master mode, held for their clear rule.
    errs: u8,
    errs_seen: u8,
    tend: bool,
    /// SPSSR: the command the next frame uses.
    ptr: u8,

    txf: Fifo<TX_DEPTH>,
    rxf: Fifo<RX_DEPTH>,
    shift: Option<Frame>,
    /// Earliest start of the next frame: the end of the last one plus its
    /// SSL negation and next-access delays.
    next_start: u64,
    /// SSL asserted towards the target.
    selected: bool,
    /// The last frame sent, the dummy data of TXDMY.
    last_tx: u32,

    /// Frames completed, for the board's statistics.
    pub frames: u64,
    /// Frames take no time on the wire (`set_instant`).
    instant: bool,
    levels: u8,
    now_ns: u64,
}

/// Bytes on the wire of a frame of `bytes` bytes holding `data`, in the
/// order they are clocked (see the module comment).
fn wire_bytes(data: u32, bytes: u8, lsb_first: bool) -> ([u8; 4], usize) {
    let n = bytes as usize;
    let mut out = [0u8; 4];
    for (i, o) in out.iter_mut().enumerate().take(n) {
        *o = if lsb_first { ((data >> (8 * i)) as u8).reverse_bits() } else { (data >> (8 * (n - 1 - i))) as u8 };
    }
    (out, n)
}

fn from_wire(w: &[u8], lsb_first: bool) -> u32 {
    let n = w.len();
    let mut v = 0u32;
    for (i, &b) in w.iter().enumerate() {
        v |= if lsb_first { (b.reverse_bits() as u32) << (8 * i) } else { (b as u32) << (8 * (n - 1 - i)) };
    }
    v
}

impl Rspi {
    /// A register's value as a guest read would give it, without the read's
    /// side effects (hv's f9aleave hook: one snapshot must not disturb the run).
    /// The wire is not advanced (that needs the peer); SPSR without arming
    /// its read-before-clear; SPDR refused (a read pops the receive buffer).
    pub fn peek(&self, offset: u32) -> Option<u32> {
        Some(match offset {
            SPSR => self.spsr(),
            SPCR => self.spcr, SSLP => self.sslp, SPPCR => self.sppcr, SPSCR => self.spscr,
            SPSSR => self.ptr, SPBR => self.spbr, SPDCR => self.spdcr, SPCKD => self.spckd,
            SSLND => self.sslnd, SPND => self.spnd, SPBFCR => self.spbfcr,
            _ => return None,
        } as u32)
    }

    /// Channel `n` (0-4), its bit-rate generator clocked at `p1_hz` (P1
    /// phi: 64 MHz on the IC-7300).
    pub const fn new(n: u32, p1_hz: u32) -> Rspi {
        Rspi {
            channel: n,
            irqs: RspiIrqs::channel(n),
            p1_hz: p1_hz as u64,
            spcr: 0,
            sslp: 0,
            sppcr: 0,
            spscr: 0,
            spbr: 0xff,
            spdcr: 0x20,
            spckd: 0,
            sslnd: 0,
            spnd: 0,
            spcmd: [CMD_RESET; 4],
            spbfcr: 0,
            errs: 0,
            errs_seen: 0,
            tend: true,
            ptr: 0,
            txf: Fifo::new(),
            rxf: Fifo::new(),
            shift: None,
            next_start: 0,
            selected: false,
            last_tx: 0,
            frames: 0,
            instant: false,
            levels: 0,
            now_ns: 0,
        }
    }

    /// Frames take no time on the wire: each completes the moment it is
    /// loaded, and the next may follow at once. For a link whose firmware
    /// does not wait for the wire. The IC-705's IF DSP/FPGA link on RSPI3
    /// (and its DV DSP on RSPI0) writes four bytes to SPDR, reads four back
    /// at once and clears SPE, with no TEND or SPRF poll between (705E140,
    /// 0x20118e00; the QEMU reference shows the reads at the same instant
    /// as the writes, the machine's RSPI being instantaneous). Timed, as
    /// 16.4.7 has it, clearing SPE suspends those frames and the DSP hears
    /// nothing; how the real board gets away with it is not known (the
    /// bytes may be on the wire before the CPU's posted writes and reads
    /// complete). Off by default: the IC-7300's FPGA link polls TEND and
    /// keeps the timing.
    pub fn set_instant(&mut self, on: bool) {
        self.instant = on;
    }

    pub fn channel(&self) -> u32 {
        self.channel
    }

    pub fn irqs(&self) -> RspiIrqs {
        self.irqs
    }

    /// Lend `target` to the RSPI for one access, or one `update`.
    pub fn port<'a>(&'a mut self, target: &'a mut dyn SpiTarget) -> RspiPort<'a> {
        RspiPort { rspi: self, target }
    }

    /// The SPTI condition, as a DMA request.
    pub fn dma_tx_request(&self) -> bool {
        self.spcr & SPCR_SPTIE != 0 && self.sptef()
    }

    /// The SPRI condition, as a DMA request.
    pub fn dma_rx_request(&self) -> bool {
        self.spcr & SPCR_SPRIE != 0 && self.sprf()
    }

    /// SPDCR.SPLW: bytes an SPDR access moves (01 byte, 10 word, 11
    /// longword; 00 is prohibited and taken as byte).
    fn unit(&self) -> usize {
        match (self.spdcr >> 5) & 3 {
            2 => 2,
            3 => 4,
            _ => 1,
        }
    }

    /// SPCMD.SPB: 0100-0111 8 bits, 1111 16, 0010/0011 32. The other
    /// codes are prohibited and taken as 8.
    fn frame_bytes(cmd: u16) -> u8 {
        match (cmd >> 8) & 0xf {
            0xf => 2,
            2 | 3 => 4,
            _ => 1,
        }
    }

    fn tx_trigger(&self) -> usize {
        [7, 6, 4, 0][((self.spbfcr >> 4) & 3) as usize]
    }

    fn rx_trigger(&self) -> usize {
        [1, 2, 4, 8, 16, 24, 32, 5][(self.spbfcr & 7) as usize]
    }

    fn sptef(&self) -> bool {
        self.txf.len() <= self.tx_trigger()
    }

    fn sprf(&self) -> bool {
        self.rxf.len() >= self.rx_trigger()
    }

    fn master_on(&self) -> bool {
        self.spcr & (SPCR_SPE | SPCR_MSTR) == SPCR_SPE | SPCR_MSTR
    }

    /// P1 cycles to ns.
    fn ns(&self, cycles: u64) -> u64 {
        cycles * 1_000_000_000 / self.p1_hz.max(1)
    }

    /// One RSPCK of command `cmd`, in P1 cycles.
    fn rspck(&self, cmd: u16) -> u64 {
        (2 * (self.spbr as u64 + 1)) << ((cmd >> 2) & 3)
    }

    /// RSPCK delay, SSL negation delay and next-access delay of `cmd`, in
    /// RSPCK cycles (16.4.8 (e)-(g)); the next-access delay's extra 2 P1
    /// is added by the caller.
    fn delays(&self, cmd: u16) -> (u64, u64, u64) {
        let d = |en: u16, reg: u8| if cmd & en != 0 { (reg & 7) as u64 + 1 } else { 1 };
        (d(CMD_SCKDEN, self.spckd), d(CMD_SLNDEN, self.sslnd), d(CMD_SPNDEN, self.spnd))
    }

    /// The time one frame of `cmd` occupies from its start to its last
    /// sampling edge.
    fn frame_ns(&self, cmd: u16) -> u64 {
        if self.instant {
            return 0;
        }
        let (t1, _, _) = self.delays(cmd);
        self.ns((t1 + 8 * Self::frame_bytes(cmd) as u64) * self.rspck(cmd))
    }

    /// From the end of one frame of `cmd` to the earliest start of the
    /// next.
    fn gap_ns(&self, cmd: u16) -> u64 {
        if self.instant {
            return 0;
        }
        let (_, t2, t3) = self.delays(cmd);
        self.ns((t2 + t3) * self.rspck(cmd) + 2)
    }

    /// Move the next frame into the shift register at `t`, if there is
    /// one: data from the buffer, or the last frame again under TXDMY.
    fn load(&mut self, t: u64) {
        if self.shift.is_some() || !self.master_on() {
            return;
        }
        let cmd = self.spcmd[self.ptr as usize];
        let n = Self::frame_bytes(cmd) as usize;
        let data = if self.txf.len() >= n {
            (0..n).fold(0u32, |v, i| v | (self.txf.pop().unwrap_or(0) as u32) << (8 * i))
        } else if self.spdcr & SPDCR_TXDMY != 0 && self.txf.is_empty() {
            self.last_tx
        } else {
            return;
        };
        self.tend = false;
        self.shift = Some(Frame { data, bytes: n as u8, cmd, ready_at: t, span: None });
    }

    /// The loaded frame's start, once the receive buffer has room for it.
    fn schedule(&mut self, now: u64) {
        let rx_room = RX_DEPTH - self.rxf.len();
        // While RXRST holds the buffer empty, nothing waits for room.
        let (next_start, rx_kept) = (self.next_start, self.spbfcr & SPBFCR_RXRST == 0);
        let fb = self.shift.map(|f| f.bytes as usize).unwrap_or(0);
        let frame_ns = self.shift.map(|f| self.frame_ns(f.cmd)).unwrap_or(0);
        if let Some(f) = self.shift.as_mut().filter(|f| f.span.is_none()) {
            if rx_kept && rx_room < fb {
                // Waiting for the CPU to read: it cannot start before now.
                f.ready_at = f.ready_at.max(now);
            } else {
                let start = f.ready_at.max(next_start);
                f.span = Some((start, start + frame_ns));
            }
        }
    }

    /// End the frame in the shift register at `end`.
    fn finish(&mut self, end: u64, target: &mut dyn SpiTarget) {
        let Some(f) = self.shift.take() else { return };
        let (start, _) = f.span.unwrap_or((end, end));
        let lsbf = f.cmd & CMD_LSBF != 0;
        let rx = if self.sppcr & SPPCR_SPLP != 0 {
            f.data
        } else {
            if !self.selected {
                target.select(start, 0);
                self.selected = true;
            }
            let (mosi, n) = wire_bytes(f.data, f.bytes, lsbf);
            let mut miso = [0u8; 4];
            for i in 0..n {
                miso[i] = target.transfer(end, mosi[i]);
            }
            from_wire(&miso[..n], lsbf)
        };
        // A frame only starts with room for it; while RXRST holds the
        // buffer empty, what arrives is dropped.
        if self.spbfcr & SPBFCR_RXRST == 0 {
            for i in 0..f.bytes {
                self.rxf.push((rx >> (8 * i)) as u8);
            }
        }
        self.last_tx = f.data;
        self.frames += 1;
        let len = (self.spscr & 3) + 1;
        self.ptr = (self.ptr + 1) % len;
        let (_, t2, _) = self.delays(f.cmd);
        if f.cmd & CMD_SSLKP == 0 && self.selected {
            target.deselect(end + self.ns(t2 * self.rspck(f.cmd)));
            self.selected = false;
        }
        self.next_start = end + self.gap_ns(f.cmd);
        self.load(end);
        if self.shift.is_none() {
            self.tend = true;
        }
    }

    /// Play the wire forward to `now`.
    fn advance(&mut self, now: u64, target: &mut dyn SpiTarget) {
        let now = now.max(self.now_ns);
        loop {
            // Data that arrived with this access (SPDR, SPE, TXRST
            // released) loads now; after a frame, `finish` loaded at its end.
            self.load(now);
            self.schedule(now);
            match self.shift.and_then(|f| f.span) {
                Some((_, end)) if end <= now => self.finish(end, target),
                _ => break,
            }
        }
        self.now_ns = now;
    }

    fn write_spcr(&mut self, v: u8, target: &mut dyn SpiTarget) {
        let mut v = v & 0xfc;
        // SPE cannot be set while MODF is (16.4.6 (2)); never, here.
        if self.errs & SPSR_MODF != 0 {
            v &= !SPCR_SPE;
        }
        let was_on = self.spcr & SPCR_SPE != 0;
        self.spcr = v;
        let on = v & SPCR_SPE != 0;
        if on != was_on {
            target.enable(self.now_ns, on);
        }
        if was_on && !on {
            // 16.4.7: the transfer is suspended, the internal state (the
            // command pointer, SSL) initialised and TEND set. The buffers
            // keep their contents: the firmware pulses TXRST/RXRST itself.
            self.shift = None;
            if self.selected {
                target.deselect(self.now_ns);
                self.selected = false;
            }
            self.ptr = 0;
            self.tend = true;
        } else if !was_on && on {
            self.ptr = 0;
        }
    }

    fn spsr(&self) -> u8 {
        let mut v = self.errs;
        if self.sprf() {
            v |= SPSR_SPRF;
        }
        if self.tend {
            v |= SPSR_TEND;
        }
        if self.sptef() {
            v |= SPSR_SPTEF;
        }
        v
    }

    fn read8(&mut self, off: u32) -> u8 {
        match off {
            SPCR => self.spcr,
            SSLP => self.sslp,
            SPPCR => self.sppcr,
            SPSR => {
                self.errs_seen |= self.errs;
                self.spsr()
            }
            SPSCR => self.spscr,
            SPSSR => self.ptr,
            SPBR => self.spbr,
            SPDCR => self.spdcr,
            SPCKD => self.spckd,
            SSLND => self.sslnd,
            SPND => self.spnd,
            0x10..=0x17 => {
                let c = self.spcmd[((off - SPCMD0) / 2) as usize];
                (c >> (8 * (off & 1))) as u8
            }
            SPBFCR => self.spbfcr,
            SPBFDR => self.rxf.len() as u8,
            0x23 => self.txf.len() as u8,
            _ => 0,
        }
    }

    fn write8(&mut self, off: u32, v: u8, target: &mut dyn SpiTarget) {
        match off {
            SPCR => self.write_spcr(v, target),
            SSLP => self.sslp = v & 1,
            SPPCR => self.sppcr = v & 0x31,
            SPSR => {
                let clear = !v & self.errs_seen & self.errs;
                self.errs &= !clear;
                self.errs_seen &= self.errs;
            }
            SPSCR => self.spscr = v & 3,
            SPBR => self.spbr = v,
            SPDCR => self.spdcr = v & 0xe0,
            SPCKD => self.spckd = v & 7,
            SSLND => self.sslnd = v & 7,
            SPND => self.spnd = v & 7,
            0x10..=0x17 => {
                let c = &mut self.spcmd[((off - SPCMD0) / 2) as usize];
                let sh = 8 * (off & 1);
                *c = (*c & !(0xff << sh) | (v as u16) << sh) & CMD_MASK;
            }
            SPBFCR => {
                self.spbfcr = v & 0xf7;
                if v & SPBFCR_TXRST != 0 {
                    self.txf.clear();
                }
                if v & SPBFCR_RXRST != 0 {
                    self.rxf.clear();
                }
            }
            _ => {}
        }
    }

    fn write_spdr(&mut self, value: u32) {
        let n = self.unit();
        if self.spbfcr & SPBFCR_TXRST != 0 || TX_DEPTH - self.txf.len() < n {
            return;
        }
        for i in 0..n {
            self.txf.push((value >> (8 * i)) as u8);
        }
    }

    fn read_spdr(&mut self) -> u32 {
        (0..self.unit()).fold(0u32, |v, i| v | (self.rxf.pop().unwrap_or(0) as u32) << (8 * i))
    }

    fn mmio_read(&mut self, ctx: &Ctx, offset: u32, size: u8, t: &mut dyn SpiTarget) -> u32 {
        self.advance(ctx.now_ns, t);
        let v = if (SPDR..SPDR + 4).contains(&offset) {
            self.read_spdr()
        } else {
            (0..size as u32).fold(0u32, |v, i| v | (self.read8(offset + i) as u32) << (8 * i))
        };
        // Room in the receive buffer may let a stalled frame start.
        self.advance(ctx.now_ns, t);
        v
    }

    fn mmio_write(&mut self, ctx: &Ctx, offset: u32, size: u8, value: u32, t: &mut dyn SpiTarget) {
        self.advance(ctx.now_ns, t);
        if (SPDR..SPDR + 4).contains(&offset) {
            self.write_spdr(value);
        } else {
            for i in 0..size as u32 {
                self.write8(offset + i, (value >> (8 * i)) as u8, t);
            }
        }
        self.advance(ctx.now_ns, t);
    }

    fn lines(&self) -> u8 {
        let spei = self.spcr & SPCR_SPEIE != 0 && self.errs != 0;
        let spri = self.spcr & SPCR_SPRIE != 0 && self.sprf();
        let spti = self.spcr & SPCR_SPTIE != 0 && self.sptef();
        spei as u8 | (spri as u8) << 1 | (spti as u8) << 2
    }

    fn mmio_update(&mut self, ctx: &Ctx, io: &mut Io, t: &mut dyn SpiTarget) {
        self.advance(ctx.now_ns, t);
        let now = self.lines();
        let changed = now ^ self.levels;
        let ids = [self.irqs.spei, self.irqs.spri, self.irqs.spti];
        for (i, id) in ids.iter().enumerate() {
            if changed & (1 << i) != 0 {
                io.irq.set_level(*id, now & (1 << i) != 0);
            }
        }
        self.levels = now;
    }

    fn next_event(&self) -> Option<u64> {
        self.shift.and_then(|f| f.span).map(|(_, end)| end)
    }
}

impl Device for Rspi {
    fn name(&self) -> &'static str {
        "rspi"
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

/// The RSPI with its target attached, as the bus maps it.
pub struct RspiPort<'a> {
    pub rspi: &'a mut Rspi,
    pub target: &'a mut dyn SpiTarget,
}

impl RspiPort<'_> {
    /// Play the wire forward to `now_ns` without touching the interrupt
    /// lines: the glue calls this, serves `dma_*_request`, and then
    /// `update`, so the GIC never sees an SPRI that a DMA channel has
    /// already answered (the firmware's SPRI2 handler does nothing while
    /// its DMA runs, and a level left high would re-enter it).
    pub fn advance(&mut self, now_ns: u64) {
        self.rspi.advance(now_ns, self.target);
    }
}

impl Device for RspiPort<'_> {
    fn name(&self) -> &'static str {
        "rspi"
    }
    fn read(&mut self, ctx: &Ctx, offset: u32, size: u8) -> u32 {
        self.rspi.mmio_read(ctx, offset, size, self.target)
    }
    fn write(&mut self, ctx: &Ctx, offset: u32, size: u8, value: u32) {
        self.rspi.mmio_write(ctx, offset, size, value, self.target)
    }
    fn update(&mut self, ctx: &Ctx, io: &mut Io) {
        self.rspi.mmio_update(ctx, io, self.target)
    }
    fn next_event_ns(&self) -> Option<u64> {
        self.rspi.next_event()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hv_core::mmio::testkit::{Irqs, Ram};
    use std::collections::VecDeque;

    const P1: u32 = 64_000_000;

    #[derive(Debug, PartialEq, Eq, Clone, Copy)]
    enum Ev {
        Sel(u64),
        Desel(u64),
        X(u64, u8),
    }

    /// A target that records the wire and answers from a script (then
    /// the complement of what it hears).
    #[derive(Default)]
    struct Wire {
        ev: Vec<Ev>,
        miso: VecDeque<u8>,
    }
    impl SpiTarget for Wire {
        fn select(&mut self, t: u64, ssl: u8) {
            assert_eq!(ssl, 0, "one SSL per channel");
            self.ev.push(Ev::Sel(t));
        }
        fn deselect(&mut self, t: u64) {
            self.ev.push(Ev::Desel(t));
        }
        fn transfer(&mut self, t: u64, mosi: u8) -> u8 {
            self.ev.push(Ev::X(t, mosi));
            self.miso.pop_front().unwrap_or(!mosi)
        }
    }
    impl Wire {
        fn mosi(&self) -> Vec<u8> {
            self.ev.iter().filter_map(|e| if let Ev::X(_, b) = e { Some(*b) } else { None }).collect()
        }
    }

    struct Rig {
        s: Rspi,
        w: Wire,
        irqs: Irqs,
        now: u64,
    }

    impl Rig {
        fn new(n: u32) -> Rig {
            Rig { s: Rspi::new(n, P1), w: Wire::default(), irqs: Irqs::default(), now: 0 }
        }
        fn rd(&mut self, off: u32, size: u8) -> u32 {
            let c = Ctx { now_ns: self.now };
            let v = self.s.port(&mut self.w).read(&c, off, size);
            self.sync();
            v
        }
        fn wr(&mut self, off: u32, size: u8, v: u32) {
            let c = Ctx { now_ns: self.now };
            self.s.port(&mut self.w).write(&c, off, size, v);
            self.sync();
        }
        fn b(&mut self, off: u32) -> u32 {
            self.rd(off, 1)
        }
        fn wb(&mut self, off: u32, v: u32) {
            self.wr(off, 1, v)
        }
        fn sync(&mut self) {
            let c = Ctx { now_ns: self.now };
            let mut ram = Ram::new(0, 4);
            let mut io = Io { irq: &mut self.irqs, mem: &mut ram };
            self.s.port(&mut self.w).update(&c, &mut io);
        }
        fn at(&mut self, ns: u64) {
            self.now = ns;
            self.sync();
        }
        /// The IC-7300's RSPI2 set-up (0x200b69f0), as QEMU traced it.
        fn ic7300_init(&mut self) {
            for (o, v) in [(SPCR, 0), (SPCR, 8), (SPPCR, 0x20), (SPBR, 1), (SPDCR, 0x20), (SPCKD, 0), (SSLND, 0), (SPND, 0), (SPSCR, 0)] {
                self.wb(o, v);
            }
            self.wr(SPCMD0, 2, 0xe78c);
            for (o, v) in [(SPSCR, 0), (SPBFCR, 0xf0), (SPBFCR, 0x30), (SSLP, 0), (SPCR, 8)] {
                self.wb(o, v);
            }
        }
        /// The firmware's SPBFCR bit pulse: read, set, read, clear.
        fn pulse(&mut self, bit: u32) {
            let v = self.b(SPBFCR);
            self.wb(SPBFCR, v | bit);
            let v = self.b(SPBFCR);
            self.wb(SPBFCR, v & !bit);
        }
    }

    /// The IC-705's IF DSP link (705E140 0x20118e00): byte frames at 2 MHz,
    /// four SPDR writes, four reads straight after, SPE cleared, no wait.
    #[test]
    fn an_instant_link_delivers_what_the_firmware_does_not_wait_for() {
        for instant in [false, true] {
            let mut r = Rig::new(3);
            r.s.set_instant(instant);
            for (o, v) in [(SPCR, 0), (SPCR, 8), (SPPCR, 0x20), (SPBR, 1), (SPDCR, 0x20), (SPCKD, 0), (SSLND, 0), (SPND, 0), (SPSCR, 0)] {
                r.wb(o, v);
            }
            r.wr(SPCMD0, 2, 0xe70c);
            for (o, v) in [(SPBFCR, 0xf2), (SPBFCR, 0x32), (SSLP, 0), (SPCR, 8)] {
                r.wb(o, v);
            }
            r.w.miso.extend([0xf0, 0x33, 0x30, 0x36]);
            r.wb(SPCR, 0xe8);
            for b in [0xff, 0xff, 0xff, 0xff] {
                r.wb(SPDR, b);
            }
            let got: Vec<u32> = (0..4).map(|_| r.b(SPDR)).collect();
            r.wb(SPCR, 8);
            let sent = r.w.ev.iter().filter(|e| matches!(e, Ev::X(..))).count();
            if instant {
                assert_eq!(got, [0xf0, 0x33, 0x30, 0x36], "the reply, read back at once");
                assert_eq!(sent, 4);
            } else {
                assert_eq!(sent, 0, "timed, SPE cleared before the first byte ended (16.4.7)");
            }
        }
    }

    /// The IC-7300's byte: 9 RSPCK of 500 ns to the last sampling edge,
    /// then 2 RSPCK + 2 P1 (31 ns) before the next can start.
    const FRAME: u64 = 4500;
    const GAP: u64 = 1031;

    #[test]
    fn gic_ids_dma_codes_and_reset_values() {
        // SPRI2 = 277 is the FPGA sweep handler's ID in the firmware.
        assert_eq!(RspiIrqs::channel(2), RspiIrqs { spei: 276, spri: 277, spti: 278 });
        assert_eq!(RspiIrqs::channel(4).spti, 284, "the manual's last RSPI line");
        assert_eq!(map::dmars(map::RSPI0_DMA_MID, 2, map::DMA_RID_TX), 0x129);
        assert_eq!(map::dmars(map::RSPI0_DMA_MID, 2, map::DMA_RID_RX), 0x12a);
        let mut r = Rig::new(0);
        assert_eq!(r.b(SPSR), 0x60, "TEND and SPTEF out of reset");
        assert_eq!((r.b(SPBR), r.b(SPDCR)), (0xff, 0x20));
        assert_eq!(r.rd(SPCMD0 + 6, 2), 0x070d);
        assert_eq!(r.rd(SPBFDR, 2), 0);
        // A 32-bit read of SPCR..SPSR composes the byte registers.
        r.wb(SPPCR, 0x31);
        assert_eq!(r.rd(SPCR, 4), 0x6031_0000);
        r.wr(SPCMD0, 2, 0xffff);
        assert_eq!(r.rd(SPCMD0, 2), 0xff8f, "bits 6-4 reserved");
    }

    #[test]
    fn firmware_register_frame_is_one_selection_at_line_rate() {
        // 0x200b6c50: wait TEND, TXRST pulse, SPCR 0x48, eight SPDR
        // writes back to back; at TGI4D, 40 us on, a TEND poll, then
        // RXRST and SPCR 8.
        let mut r = Rig::new(2);
        r.ic7300_init();
        assert_eq!(r.b(SPSR) & 0x40, 0x40);
        r.pulse(SPBFCR_TXRST as u32);
        r.wb(SPCR, 0x48);
        let frame: [u8; 8] = [0x00, 0x02, 0x00, 0x05, 0xdc, 0x01, 0xf4, 0x20];
        for b in frame {
            r.wb(SPDR, b as u32);
        }
        assert_eq!(r.rd(SPBFDR, 2), 7 << 8, "one byte went straight to the shift register");
        assert_eq!(r.b(SPSR), 0, "TXTRG 0 bytes: SPTEF only when empty; TEND clear");
        let last = FRAME + 7 * (FRAME + GAP);
        assert_eq!(last, 43_217, "3.2 us past the firmware's 8 x 5 us timeout");
        r.at(40_000);
        assert_eq!(r.b(SPSR) & 0x40, 0, "TGI4D: the driver polls on");
        r.at(last - 1);
        assert_eq!(r.b(SPSR) & 0x40, 0);
        assert_eq!(r.rd(SPBFDR, 2), 7, "seven bytes in, the last still shifting");
        r.at(last);
        assert_eq!(r.b(SPSR), 0xe0, "SPRF, TEND, SPTEF");
        assert_eq!(r.w.mosi(), frame);
        assert_eq!(r.w.ev[0], Ev::Sel(0));
        assert_eq!(r.w.ev[1], Ev::X(FRAME, 0x00));
        assert_eq!(r.w.ev[8], Ev::X(last, 0x20));
        assert!(!r.irqs.high(277), "SPRIE off: no interrupt for the register frame");
        r.at(45_000);
        r.pulse(SPBFCR_RXRST as u32);
        assert_eq!(r.rd(SPBFDR, 2), 0);
        r.wb(SPCR, 8);
        assert_eq!(r.w.ev.last(), Some(&Ev::Desel(45_000)), "SSLKP: held until SPE clears");
        assert_eq!(r.w.ev.iter().filter(|e| matches!(e, Ev::Sel(_))).count(), 1);
    }

    #[test]
    fn sweep_header_handshake_by_interrupt() {
        // 0x200b6d0c and the SPRI2 ISR at 0x200b6500, against a target
        // answering 0x?? 0x21 for 0x90 0x00.
        let mut r = Rig::new(2);
        r.ic7300_init();
        r.w.miso.extend([0x55, 0x21]);
        r.at(1000);
        assert_eq!(r.b(SPSR) & 0x40, 0x40);
        r.wb(SPCR, 0xc8);
        r.wb(SPDR, 0x90);
        assert!(!r.irqs.high(277));
        assert_eq!(r.s.next_event_ns(), Some(1000 + FRAME));
        r.at(1000 + FRAME);
        assert!(r.irqs.high(277), "SPRI: one byte, RXTRG 1");
        // ISR, state 1: discard the byte clocked in with 0x90, send 0x00.
        r.pulse(SPBFCR_RXRST as u32);
        assert!(!r.irqs.high(277));
        r.wb(SPDR, 0x00);
        let t = r.s.next_event_ns().unwrap();
        assert_eq!(t, 1000 + FRAME + GAP + FRAME, "the next-access delay holds it back");
        r.at(t);
        assert!(r.irqs.high(277));
        assert_eq!(r.b(SPDR), 0x21, "the header");
        assert!(!r.irqs.high(277));
        // A new sweep: DMA both ways, then SPCR 0xe8.
        r.wb(SPCR, 0xe8);
        assert!(r.s.dma_tx_request() && !r.s.dma_rx_request());
        r.wb(SPCR, 8);
        assert_eq!(r.w.ev.first(), Some(&Ev::Sel(1000)));
        assert_eq!(r.w.ev.iter().filter(|e| matches!(e, Ev::Sel(_))).count(), 1, "0x90 and 0x00 in one selection");
        assert!(matches!(r.w.ev.last(), Some(Ev::Desel(_))));
    }

    #[test]
    fn access_width_frame_length_and_bit_order() {
        let mut r = Rig::new(0);
        r.wb(SPBR, 0);
        // Word access, 16-bit frames, MSB first: high byte on the wire first.
        r.wb(SPDCR, 0x40);
        r.wr(SPCMD0, 2, 0x0f00);
        r.wb(SPCR, (SPCR_SPE | SPCR_MSTR) as u32);
        r.w.miso.extend([0xab, 0xcd]);
        r.wr(SPDR, 2, 0x1234);
        r.at(1_000_000);
        assert_eq!(r.w.mosi(), [0x12, 0x34]);
        assert_eq!(r.rd(SPBFDR, 2), 2, "SPBFDR counts bytes");
        assert_eq!(r.rd(SPDR, 2), 0xabcd);
        // LSB first: bit 0 leaves first, so the target, reading MSB
        // first, sees each byte reversed and the low byte first.
        r.wr(SPCMD0, 2, 0x1f00);
        r.w.ev.clear();
        r.w.miso.extend([0x80, 0x00]);
        r.wr(SPDR, 2, 0x0001);
        r.at(2_000_000);
        assert_eq!(r.w.mosi(), [0x80, 0x00]);
        assert_eq!(r.rd(SPDR, 2), 0x0001);
        // Longword access, 32-bit frames; the buffer takes two longwords.
        r.wb(SPCR, 0);
        r.wb(SPDCR, 0x60);
        r.wr(SPCMD0, 2, 0x0200);
        for v in [0xdead_beef, 0x0102_0304, 0x5555_5555] {
            r.wr(SPDR, 4, v);
        }
        assert_eq!(r.rd(SPBFDR, 2) >> 8, 8, "the third did not fit and was lost");
        r.w.ev.clear();
        r.wb(SPCR, (SPCR_SPE | SPCR_MSTR) as u32);
        r.at(3_000_000);
        assert_eq!(r.w.mosi(), [0xde, 0xad, 0xbe, 0xef, 0x01, 0x02, 0x03, 0x04]);
        assert_eq!(r.rd(SPDR, 4), !0xdead_beefu32);
        assert_eq!(r.rd(SPDR, 4), !0x0102_0304u32);
        assert_eq!(r.rd(SPDR, 4), 0, "empty: the missing bytes read 0");
    }

    #[test]
    fn command_sequence_sets_rate_delays_and_ssl() {
        // Three commands: SSLKP at the base rate, SSLKP at half, then a
        // release at a quarter with an 8-RSPCK negation delay.
        let mut r = Rig::new(1);
        r.wb(SPBR, 0); // RSPCK 2 P1
        r.wb(SSLND, 7);
        r.wb(SPSCR, 2);
        r.wr(SPCMD0, 2, 0x0780);
        r.wr(SPCMD0 + 2, 2, 0x0784);
        r.wr(SPCMD0 + 4, 2, 0x4708);
        r.wb(SPCR, (SPCR_SPE | SPCR_MSTR) as u32);
        assert_eq!(r.b(SPSSR), 0);
        for b in [1, 2, 3, 4] {
            r.wb(SPDR, b);
        }
        // P1 cycles: RSPCK 2, 4, 8. Frame = 9 RSPCK, gap = 2 RSPCK + 2.
        let ns = |c: u64| c * 1_000_000_000 / P1 as u64;
        let e0 = ns(18);
        let e1 = e0 + ns(4 + 2) + ns(36);
        let e2 = e1 + ns(8 + 2) + ns(72);
        let mut t = vec![];
        while let Some(n) = r.s.next_event_ns() {
            r.at(n);
            t.push((n, r.b(SPSSR)));
            if t.len() == 4 {
                break;
            }
        }
        assert_eq!(&t[..3], &[(e0, 1), (e1, 2), (e2, 0)], "the pointer follows each frame and wraps");
        assert_eq!(r.w.ev[0], Ev::Sel(0));
        let desel = e2 + ns(8 * 8);
        assert_eq!(r.w.ev[4], Ev::Desel(desel), "SPCMD2: negated after its SSLND");
        assert_eq!(r.w.ev[5], Ev::Sel(e2 + ns((8 + 1) * 8 + 2)), "byte 4 reselects after the next-access delay");
        assert_eq!(r.w.mosi(), [1, 2, 3, 4]);
    }

    #[test]
    fn trigger_levels_drive_flags_and_lines() {
        let mut r = Rig::new(3);
        let ids = r.s.irqs();
        r.wb(SPBFCR, 0x13); // TXTRG 6 bytes, RXTRG 8 bytes
        r.wb(SPCR, (SPCR_SPRIE | SPCR_SPTIE | SPCR_SPEIE | SPCR_MSTR) as u32);
        assert!(r.irqs.high(ids.spti), "SPTEF with the buffer empty");
        for b in 0..7 {
            r.wb(SPDR, b);
        }
        assert!(!r.irqs.high(ids.spti), "seven waiting, above six");
        assert!(!r.s.dma_tx_request());
        r.wb(SPSR, 0);
        assert_eq!(r.b(SPSR) & 0x20, 0, "SPTEF has no write side");
        r.wb(SPBR, 0);
        r.wb(SPCR, (SPCR_SPRIE | SPCR_SPTIE | SPCR_SPEIE | SPCR_SPE | SPCR_MSTR) as u32);
        assert!(r.irqs.high(ids.spti), "one moved to the shift register: six left");
        r.at(1_000_000);
        assert_eq!(r.rd(SPBFDR, 2), 7);
        assert!(!r.irqs.high(ids.spri), "seven received, below eight");
        r.wb(SPDR, 9);
        r.at(2_000_000);
        assert!(r.irqs.high(ids.spri) && r.s.dma_rx_request());
        r.b(SPDR);
        assert!(!r.irqs.high(ids.spri));
        assert!(!r.irqs.high(ids.spei), "no slave-mode errors in master mode");
    }

    #[test]
    fn full_receive_buffer_stalls_dummy_transmission() {
        // TXDMY: one real byte, then receive-only with the last frame
        // sent repeated, until 32 bytes wait; each read lets one more in.
        // (Enabled with nothing ever sent, the dummy is "undefined": 0.)
        let mut r = Rig::new(0);
        r.wb(SPBR, 0);
        r.wb(SPDR, 0x3c);
        r.wb(SPDCR, 0xa0);
        r.wb(SPCR, (SPCR_SPE | SPCR_MSTR) as u32);
        r.at(1_000_000);
        assert_eq!(r.rd(SPBFDR, 2), 32);
        assert_eq!(r.s.next_event_ns(), None, "stalled, nothing scheduled");
        assert!(r.w.mosi().iter().all(|&b| b == 0x3c));
        assert_eq!(r.w.mosi().len(), 32);
        assert_eq!(r.b(SPSR) & 0x40, 0, "a dummy frame is loaded: not ended");
        r.b(SPDR);
        let t = r.s.next_event_ns().expect("room for one");
        assert_eq!(t, 1_000_000 + 9 * 16 * 1_000_000_000 / P1 as u64, "from the read: 9 RSPCK, BRDV 3 out of reset");
        r.at(t);
        assert_eq!(r.w.mosi().len(), 33);
    }

    #[test]
    fn clearing_spe_suspends_the_frame_and_releases_ssl() {
        let mut r = Rig::new(2);
        r.ic7300_init();
        r.wb(SPCR, 0x48);
        r.wb(SPDR, 0xaa);
        r.wb(SPDR, 0xbb);
        r.at(FRAME);
        r.at(FRAME + GAP + 100);
        r.wb(SPCR, 8);
        assert_eq!(r.w.ev, [Ev::Sel(0), Ev::X(FRAME, 0xaa), Ev::Desel(FRAME + GAP + 100)]);
        assert_eq!(r.b(SPSR) & 0x40, 0x40, "TEND set by clearing SPE");
        assert_eq!(r.s.next_event_ns(), None);
        r.at(1_000_000);
        assert_eq!(r.w.mosi(), [0xaa], "0xbb never reached the wire");
    }

    #[test]
    fn loopback_returns_what_was_sent() {
        let mut r = Rig::new(4);
        r.wb(SPPCR, SPPCR_SPLP as u32);
        r.wb(SPCR, (SPCR_SPE | SPCR_MSTR) as u32);
        r.wb(SPDR, 0x5a);
        r.at(1_000_000);
        assert_eq!(r.b(SPDR), 0x5a);
        assert!(r.w.ev.is_empty(), "the pins are cut off");
    }

    #[test]
    fn slave_mode_moves_nothing() {
        let mut r = Rig::new(0);
        r.wb(SPCR, SPCR_SPE as u32);
        r.wb(SPDR, 1);
        r.at(1_000_000);
        assert!(r.w.ev.is_empty());
        assert_eq!(r.rd(SPBFDR, 2), 1 << 8);
    }
}
