//! The USB 2.0 host/function modules, channels 0 and 1, in function
//! (peripheral) mode, and the host on the far end of the cable
//! (`host::CdcHost`) for a board that has one.
//!
//! Written from section 29 of the hardware manual (R01UH0403EJ, Rev 7.00)
//! and from what the IC-705's 705E140 does with USB0, which is the only
//! firmware that touches either module. The IC-7300 and IC-9700 never
//! address them (no literal in their images, no access in their QEMU
//! traces), and a channel left as `new` makes them see exactly what they
//! saw before: no VBUS, an idle bus, nothing to clear, no interrupt.
//!
//! **What is modelled** is the function controller as a driver of it sees
//! it, at the level of whole packets:
//!
//! - INTSTS0 with its latched bits (VBINT, RESM, SOFR, DVST, CTRT, VALID)
//!   cleared by writing 0 to them only (29.3.16 note 4; a byte write clears
//!   only the bits it covers), VBSTS from the cable, DVSQ and CTSQ, and the
//!   BRDY/NRDY/BEMP summaries of the per-pipe registers ANDed with their
//!   enables, never cleared by a write to INTSTS0.
//! - The DCP and pipes 1-15: PIPESEL's window (PIPECFG, PIPEBUF,
//!   PIPEMAXP, PIPEPERI), PIPEnCTR (PID, BSTS, INBUFM, ACLRM), the
//!   transaction counters (29.3.38: with TRENB a read of PIPEnTRN gives the
//!   current count, which returns to 0 at TRNCNT or on a short packet; a
//!   driver that waits for it to read 0 hangs on a model that returns
//!   TRNCNT), CNTMD, SHTNAK and BFRE.
//! - One buffer plane a pipe. DBLB only adds throughput, and a driver
//!   cannot tell one plane from two that are never both full.
//! - The three FIFO ports with MBW, BIGEND, RCNT, DTLN, FRDY, BVAL and
//!   BCLR. An access moves its own width or MBW's, whichever is less,
//!   wherever in the port it falls (705E140 writes a packet's tail with
//!   byte and halfword stores at +1, +2 and +3 with MBW left at 32). D0FIFOB/D1FIFOB are their
//!   ports' data registers. All CPU programmed I/O: no DMA request is
//!   raised, as 705E140 uses none.
//! - Control transfers as 29.4.6 has them: a SETUP sets VALID, loads
//!   USBREQ..USBLENG, puts the DCP's PID to NAK and clears CCPL; PID and
//!   CCPL cannot be changed while VALID is set; SET_ADDRESS never reaches
//!   the driver; the status stage ends only when CCPL is set with PID=BUF.
//!
//! **Not modelled:** host mode, high speed (the IC-705's CPU sits behind a
//! full-speed hub), suspend and resume, SOF interrupts, isochronous pipes,
//! NRDY (never raised: the far end retries a NAKed token, which is what a
//! function sees on silicon too), DMA.
//!
//! **Cost.** Every register access is a trap, so nothing here polls or
//! logs. The host stand-in acts only at times it asked for (`wake`), and
//! asks only after the driver wrote something that could let it go on, so
//! a driver that polls INTSTS0 costs a read and nothing else; the radio's
//! board may answer that read on hv's short path (`intsts0`).

use crate::map;
use hv_core::mmio::{Ctx, Device, Io, RegFile};

pub mod host;

pub const SIZE: u32 = map::USB_SIZE;

pub const SYSCFG0: u32 = 0x00;
const BUSWAIT: u32 = 0x02;
pub const SYSSTS0: u32 = 0x04;
pub const DVSTCTR0: u32 = 0x08;
pub const CFIFO: u32 = 0x14;
pub const D0FIFO: u32 = 0x18;
pub const D1FIFO: u32 = 0x1c;
pub const CFIFOSEL: u32 = 0x20;
pub const CFIFOCTR: u32 = 0x22;
pub const D0FIFOSEL: u32 = 0x28;
pub const D0FIFOCTR: u32 = 0x2a;
pub const D1FIFOSEL: u32 = 0x2c;
pub const D1FIFOCTR: u32 = 0x2e;
pub const INTENB0: u32 = 0x30;
pub const BRDYENB: u32 = 0x36;
pub const NRDYENB: u32 = 0x38;
pub const BEMPENB: u32 = 0x3a;
pub const INTSTS0: u32 = 0x40;
pub const INTSTS1: u32 = 0x42;
pub const BRDYSTS: u32 = 0x46;
pub const NRDYSTS: u32 = 0x48;
pub const BEMPSTS: u32 = 0x4a;
pub const FRMNUM: u32 = 0x4c;
pub const UFRMNUM: u32 = 0x4e;
pub const USBADDR: u32 = 0x50;
pub const USBREQ: u32 = 0x54;
pub const USBLENG: u32 = 0x5a;
pub const DCPCFG: u32 = 0x5c;
pub const DCPMAXP: u32 = 0x5e;
pub const DCPCTR: u32 = 0x60;
pub const PIPESEL: u32 = 0x64;
pub const PIPECFG: u32 = 0x68;
pub const PIPEBUF: u32 = 0x6a;
pub const PIPEMAXP: u32 = 0x6c;
pub const PIPEPERI: u32 = 0x6e;
pub const PIPE1CTR: u32 = 0x70;
pub const PIPEFCTR: u32 = 0x8c;
/// D0FIFOB0-D1FIFOB7: the continuous-transfer windows, the D0/D1 ports.
const FIFOB: u32 = 0x160;
const D1FIFOB: u32 = 0x180;

// SYSCFG0.
pub const USBE: u16 = 1 << 0;
pub const DPRPU: u16 = 1 << 4;
pub const DCFM: u16 = 1 << 6;

// INTSTS0.
pub const VBINT: u16 = 1 << 15;
pub const RESM: u16 = 1 << 14;
pub const SOFR: u16 = 1 << 13;
pub const DVST: u16 = 1 << 12;
pub const CTRT: u16 = 1 << 11;
pub const BEMP: u16 = 1 << 10;
pub const NRDY: u16 = 1 << 9;
pub const BRDY: u16 = 1 << 8;
pub const VBSTS: u16 = 1 << 7;
pub const VALID: u16 = 1 << 3;
/// The bits software clears by writing 0.
const LATCHED: u16 = VBINT | RESM | SOFR | DVST | CTRT | VALID;

// DCPCTR and PIPEnCTR.
pub const BSTS: u16 = 1 << 15;
pub const INBUFM: u16 = 1 << 14;
const ATREPM: u16 = 1 << 10;
pub const ACLRM: u16 = 1 << 9;
pub const CCPL: u16 = 1 << 2;
pub const PID: u16 = 3;
pub const PID_NAK: u16 = 0;
pub const PID_BUF: u16 = 1;

// PIPECFG.
pub const TYPE_BULK: u16 = 1 << 14;
pub const TYPE_INT: u16 = 2 << 14;
pub const BFRE: u16 = 1 << 10;
pub const DBLB: u16 = 1 << 9;
pub const CNTMD: u16 = 1 << 8;
pub const SHTNAK: u16 = 1 << 7;
pub const DIR: u16 = 1 << 4;

// CFIFOSEL / DnFIFOSEL.
pub const RCNT: u16 = 1 << 15;
const REW: u16 = 1 << 14;
pub const MBW8: u16 = 0 << 10;
pub const MBW16: u16 = 1 << 10;
pub const MBW32: u16 = 2 << 10;
pub const BIGEND: u16 = 1 << 8;
pub const ISEL: u16 = 1 << 5;

// CFIFOCTR / DnFIFOCTR.
pub const BVAL: u16 = 1 << 15;
pub const BCLR: u16 = 1 << 14;
pub const FRDY: u16 = 1 << 13;

// PIPEnTRE.
pub const TRENB: u16 = 1 << 9;
pub const TRCLR: u16 = 1 << 8;

/// A pipe's buffer: 1 KiB is the IC-705's largest plane (PIPE1's), and a
/// plane larger than this is clamped to it.
const BUF_CAP: usize = 1024;
/// The DCP's buffer (fixed, 256 bytes: 29.4.4).
const DCP_CAP: usize = 256;

/// One buffer plane. `cpu`: whose it is. A receive plane fills on the
/// SIE's side and is handed to the CPU whole; a transmit plane is filled by
/// the CPU and handed to the SIE (committed) to be sent, a packet an IN
/// token, and comes back empty.
#[derive(Clone)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
struct Buf {
    data: [u8; BUF_CAP],
    len: usize,
    pos: usize,
    cpu: bool,
}

impl Buf {
    const fn new(cpu: bool) -> Buf {
        Buf { data: [0; BUF_CAP], len: 0, pos: 0, cpu }
    }
    fn clear(&mut self, cpu: bool) {
        self.len = 0;
        self.pos = 0;
        self.cpu = cpu;
    }
}

#[derive(Clone)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
struct Pipe {
    cfg: u16,
    bufreg: u16,
    maxp: u16,
    peri: u16,
    /// PID and the stored control bits (ATREPM, ACLRM).
    ctr: u16,
    trenb: bool,
    trncnt: u16,
    count: u16,
    buf: Buf,
}

impl Pipe {
    const fn new() -> Pipe {
        Pipe { cfg: 0, bufreg: 0, maxp: 0x40, peri: 0, ctr: 0, trenb: false, trncnt: 0, count: 0, buf: Buf::new(false) }
    }
    fn tx(&self) -> bool {
        self.cfg & DIR != 0
    }
    fn mxps(&self) -> usize {
        match (self.maxp & 0x7ff) as usize {
            0 => 64,
            n => n,
        }
    }
    fn cap(&self) -> usize {
        ((((self.bufreg >> 10) & 0x1f) as usize + 1) * 64).min(BUF_CAP)
    }
}

/// A token's outcome on the wire, as the host sees it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Tok {
    /// Accepted (OUT) or answered (IN) with this many bytes.
    Ack(usize),
    Nak,
    Stall,
}

/// The controller: everything but the far end. `host::CdcHost` drives it
/// through the `pub` methods below, which are the wire's events.
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Ctl {
    regs: RegFile<{ map::USB_SIZE as usize }>,
    pub vbus: bool,
    syscfg: u16,
    dvstctr: u16,
    rhst: u16,
    intenb0: u16,
    brdyenb: u16,
    nrdyenb: u16,
    bempenb: u16,
    latched: u16,
    dvsq: u16,
    ctsq: u16,
    brdysts: u16,
    nrdysts: u16,
    bempsts: u16,
    usbaddr: u16,
    setup: [u16; 4],
    dcpcfg: u16,
    dcpmaxp: u16,
    dcpctr: u16,
    pipesel: u16,
    pipes: [Pipe; 16],
    /// The DCP's two directions: what the CPU writes for a control read
    /// (ISEL=1), and what the host sent in a control write (ISEL=0).
    dcp_tx: Buf,
    dcp_rx: Buf,
    fifosel: [u16; 3],
    /// Guest time of the last bus reset: FRMNUM counts frames from it.
    sof0: Option<u64>,
    /// Something the driver did may let the host go on.
    kick: bool,
}

impl Ctl {
    const fn new() -> Ctl {
        let mut regs = RegFile::new();
        regs.bytes[BUSWAIT as usize] = 0x0f;
        regs.bytes[BUSWAIT as usize + 1] = 0x0f;
        Ctl {
            regs,
            vbus: false,
            syscfg: 0x0020,
            dvstctr: 0,
            rhst: 0,
            intenb0: 0,
            brdyenb: 0,
            nrdyenb: 0,
            bempenb: 0,
            latched: 0,
            dvsq: 0,
            ctsq: 0,
            brdysts: 0,
            nrdysts: 0,
            bempsts: 0,
            usbaddr: 0,
            setup: [0; 4],
            dcpcfg: 0,
            dcpmaxp: 0x40,
            dcpctr: 0x0040,
            pipesel: 0,
            pipes: [const { Pipe::new() }; 16],
            dcp_tx: Buf::new(true),
            dcp_rx: Buf::new(false),
            fifosel: [0; 3],
            sof0: None,
            kick: false,
        }
    }

    /// INTSTS0 as the CPU reads it: no side effects, so a board may answer
    /// it on hv's short path.
    #[inline]
    pub fn intsts0(&self) -> u16 {
        let mut v = self.latched | self.dvsq << 4 | self.ctsq;
        if self.vbus {
            v |= VBSTS;
        }
        if self.brdysts & self.brdyenb != 0 {
            v |= BRDY;
        }
        if self.nrdysts & self.nrdyenb != 0 {
            v |= NRDY;
        }
        if self.bempsts & self.bempenb != 0 {
            v |= BEMP;
        }
        v
    }

    /// USBI: any status bit 8-15 whose INTENB0 bit is set (the two
    /// registers line up bit for bit).
    pub fn irq(&self) -> bool {
        self.intsts0() & self.intenb0 & 0xff00 != 0
    }

    fn dcp_mxps(&self) -> usize {
        match (self.dcpmaxp & 0x7f) as usize {
            0 => 64,
            n => n,
        }
    }

    // ---- the wire, as the host stand-in sees it ---------------------------

    /// The function has its D+ pull-up on, so a host sees a device.
    pub fn attached(&self) -> bool {
        self.vbus && self.syscfg & (USBE | DPRPU) == USBE | DPRPU && self.syscfg & DCFM == 0
    }

    /// A bus reset, as the hardware takes it (29.3.4 RHST, 29.3.16 notes 1
    /// and 2, 29.3.30): default state, DVST, full speed, every PID NAK.
    pub fn bus_reset(&mut self, now: u64) { #[cfg(feature = "usb-hotplug")] self.clear_session();
        self.dvsq = 1;
        self.latched = (self.latched & !(VALID | CTRT)) | DVST;
        self.ctsq = 0;
        self.rhst = 0b010;
        self.usbaddr = 0;
        self.dcpctr &= !(PID | CCPL);
        for p in self.pipes.iter_mut() {
            p.ctr &= !PID;
        }
        self.dcp_tx.clear(true);
        self.dcp_rx.clear(false);
        self.sof0 = Some(now);
    }

    /// Detach: back to the powered state, nothing on the lines.
    pub fn detach(&mut self) { #[cfg(feature = "usb-hotplug")] self.clear_session();
        if self.dvsq != 0 {
            self.dvsq = 0;
            self.latched |= DVST;
        }
        self.rhst = 0;
        self.ctsq = 0;
        self.sof0 = None;
    }

    pub fn ctrt_pending(&self) -> bool {
        self.latched & CTRT != 0
    }

    pub fn dvst_pending(&self) -> bool {
        self.latched & DVST != 0
    }

    pub fn valid(&self) -> bool {
        self.latched & VALID != 0
    }

    pub fn dvsq(&self) -> u16 {
        self.dvsq
    }

    pub fn ctsq(&self) -> u16 {
        self.ctsq
    }

    /// A SETUP packet (29.4.6 (2)(a)): VALID, the request registers, the
    /// DCP's PID to NAK and CCPL cleared, and the stage the request's
    /// direction and length give.
    pub fn setup(&mut self, pkt: [u8; 8]) {
        for i in 0..4 {
            self.setup[i] = u16::from_le_bytes([pkt[2 * i], pkt[2 * i + 1]]);
        }
        self.dcpctr &= !(PID | CCPL);
        self.dcp_tx.clear(true);
        self.dcp_rx.clear(false);
        let len = self.setup[3];
        self.ctsq = match (pkt[0] & 0x80 != 0, len) {
            (true, _) => 1,
            (false, 0) => 5,
            (false, _) => 3,
        };
        self.latched |= VALID | CTRT;
    }

    /// The hardware's own answer to SET_ADDRESS (29.4.6 (2)(d)).
    pub fn set_address(&mut self, addr: u8) {
        self.usbaddr = addr as u16 & 0x7f;
        self.dvsq = if addr == 0 { 1 } else { 2 };
        self.latched |= DVST;
    }

    /// SET_CONFIGURATION's status stage done: configured, or back to the
    /// address state for configuration 0 (figure 29.2).
    pub fn set_configured(&mut self, value: u8) {
        self.dvsq = if value != 0 { 3 } else { 2 };
        self.latched |= DVST;
    }

    /// A control-transfer stage change the host's tokens caused.
    pub fn set_ctsq(&mut self, s: u16) {
        self.ctsq = s;
        self.latched |= CTRT;
    }

    fn dcp_pid(&self) -> Option<Tok> {
        if self.valid() {
            return Some(Tok::Nak);
        }
        match self.dcpctr & PID {
            PID_BUF => None,
            PID_NAK => Some(Tok::Nak),
            _ => Some(Tok::Stall),
        }
    }

    /// An IN token in a control read's data stage.
    pub fn ctl_in(&mut self, out: &mut [u8]) -> Tok {
        if let Some(t) = self.dcp_pid() {
            return t;
        }
        if self.dcp_tx.cpu {
            return Tok::Nak;
        }
        let mxps = self.dcp_mxps();
        let b = &mut self.dcp_tx;
        let n = (b.len - b.pos).min(mxps).min(out.len());
        out[..n].copy_from_slice(&b.data[b.pos..b.pos + n]);
        b.pos += n;
        if b.pos >= b.len {
            b.clear(true);
            // 29.4.2 (4): BEMP when the plane is sent and empty; no BRDY
            // for the DCP's transmit side (29.4.2 (2)(a)).
            self.bempsts |= 1;
        }
        Tok::Ack(n)
    }

    /// An OUT data packet in a control write's data stage.
    pub fn ctl_out(&mut self, data: &[u8]) -> Tok {
        if let Some(t) = self.dcp_pid() {
            return t;
        }
        if self.dcp_rx.cpu {
            return Tok::Nak;
        }
        let n = data.len().min(DCP_CAP);
        self.dcp_rx.data[..n].copy_from_slice(&data[..n]);
        self.dcp_rx.len = n;
        self.dcp_rx.pos = 0;
        self.dcp_rx.cpu = true;
        self.brdysts |= 1;
        Tok::Ack(n)
    }

    /// The status stage's handshake: given only once the driver has set
    /// CCPL with PID=BUF (29.4.6 (2)(c)); NAKed until then.
    pub fn ctl_status(&mut self) -> Tok {
        if let Some(t) = self.dcp_pid() {
            return t;
        }
        if self.dcpctr & CCPL == 0 {
            return Tok::Nak;
        }
        Tok::Ack(0)
    }

    /// The pipe the driver has set up for endpoint `ep` in the given
    /// direction (DIR=1: IN, to the host).
    pub fn pipe_for(&self, ep: u8, tx: bool) -> Option<usize> {
        (1..16).find(|&n| {
            let p = &self.pipes[n];
            p.cfg & 0xc000 != 0 && (p.cfg & 0xf) as u8 == ep & 0xf && p.tx() == tx
        })
    }

    /// An OUT packet to endpoint `ep` (29.4.2 (2)(a)2, 29.3.32 CNTMD and
    /// SHTNAK, 29.3.38).
    pub fn bulk_out(&mut self, ep: u8, data: &[u8]) -> Tok {
        let Some(n) = self.pipe_for(ep, false) else { return Tok::Nak };
        let p = &mut self.pipes[n];
        match p.ctr & PID {
            PID_BUF => {}
            PID_NAK => return Tok::Nak,
            _ => return Tok::Stall,
        }
        let mxps = p.mxps();
        let cap = p.cap();
        if data.len() > mxps {
            // 29.4.2 (4)2: too long, discarded, and the pipe stalls.
            p.ctr = (p.ctr & !PID) | 3;
            self.bempsts |= 1 << n;
            return Tok::Stall;
        }
        if p.buf.cpu || p.buf.len + data.len() > cap {
            return Tok::Nak;
        }
        let b = &mut p.buf;
        b.data[b.len..b.len + data.len()].copy_from_slice(data);
        b.len += data.len();
        let short = data.len() < mxps;
        let mut counted_out = false;
        if p.trenb {
            if !short && p.count + 1 < p.trncnt {
                p.count += 1;
            } else {
                // The count reached, or a short packet: the transfer ends,
                // and the counter reads 0 again.
                counted_out = !short;
                p.count = 0;
            }
        }
        let end = short || counted_out || p.cfg & CNTMD == 0 || p.buf.len >= cap;
        if end {
            p.buf.cpu = true;
            p.buf.pos = 0;
            if p.cfg & BFRE == 0 {
                self.brdysts |= 1 << n;
            }
            if p.cfg & SHTNAK != 0 && (short || counted_out) {
                p.ctr &= !PID;
            }
        }
        Tok::Ack(data.len())
    }

    /// An IN token to endpoint `ep`, answered from the pipe's committed
    /// plane, a packet of at most MXPS.
    pub fn bulk_in(&mut self, ep: u8, out: &mut [u8]) -> Tok {
        let Some(n) = self.pipe_for(ep, true) else { return Tok::Nak };
        self.pipe_in(n, out)
    }

    /// `bulk_in` by pipe number.
    pub fn pipe_in(&mut self, n: usize, out: &mut [u8]) -> Tok {
        let p = &mut self.pipes[n];
        match p.ctr & PID {
            PID_BUF => {}
            PID_NAK => return Tok::Nak,
            _ => return Tok::Stall,
        }
        if p.buf.cpu {
            return Tok::Nak;
        }
        let mxps = p.mxps();
        let b = &mut p.buf;
        let k = (b.len - b.pos).min(mxps).min(out.len());
        out[..k].copy_from_slice(&b.data[b.pos..b.pos + k]);
        b.pos += k;
        if b.pos >= b.len {
            b.clear(true);
            // Writable again (BRDY) and sent (BEMP): 29.4.2 (2)(a)1, (4)1.
            self.brdysts |= 1 << n;
            self.bempsts |= 1 << n;
        }
        Tok::Ack(k)
    }

    /// Transmit pipes with a committed plane and PID=BUF: what the host
    /// would get on its next IN token. Bit n = pipe n.
    pub fn in_ready(&self) -> u16 {
        let mut m = 0;
        for n in 1..16 {
            let p = &self.pipes[n];
            if p.cfg & 0xc000 != 0 && p.tx() && !p.buf.cpu && p.ctr & PID == PID_BUF {
                m |= 1 << n;
            }
        }
        m
    }

    /// Endpoint number of pipe `n` (PIPECFG.EPNUM).
    pub fn pipe_ep(&self, n: usize) -> u8 {
        (self.pipes[n].cfg & 0xf) as u8
    }

    // ---- the FIFO ports ---------------------------------------------------

    /// The plane port `i` reaches: (pipe, transmit), or None.
    fn port_target(&self, i: usize) -> Option<(usize, bool)> {
        let sel = self.fifosel[i];
        let n = (sel & 0xf) as usize;
        match n {
            0 if i == 0 => Some((0, sel & ISEL != 0)),
            0 => None,
            n => Some((n, self.pipes[n].tx())),
        }
    }

    fn plane(&mut self, n: usize, tx: bool) -> &mut Buf {
        match (n, tx) {
            (0, true) => &mut self.dcp_tx,
            (0, false) => &mut self.dcp_rx,
            (n, _) => &mut self.pipes[n].buf,
        }
    }

    fn plane_ref(&self, n: usize, tx: bool) -> &Buf {
        match (n, tx) {
            (0, true) => &self.dcp_tx,
            (0, false) => &self.dcp_rx,
            (n, _) => &self.pipes[n].buf,
        }
    }

    fn mbw(&self, i: usize) -> usize {
        match (self.fifosel[i] >> 10) & 3 {
            0 => 1,
            1 => 2,
            _ => 4,
        }
    }

    /// Bytes one access moves: the port's width (MBW), or the access's own
    /// if narrower. 705E140 leaves D1FIFO at 32 bits and writes a packet's
    /// last one to three bytes with STRB at +3, STRH at +2, or STRH at +2
    /// then STRB at +1 (0x202464e8-0x20246544); each of those is that many
    /// bytes, in the access's byte order. Taking the port's four for each
    /// put zeros inside every answer whose length was not a multiple of
    /// four (the Pi 4's civ705-3: `03 00 00 10 00 00 14 00 00 fd 00 00`).
    fn width(&self, i: usize, size: u8) -> usize {
        self.mbw(i).min(size.clamp(1, 4) as usize)
    }

    /// Byte `k` of a `w`-byte access sits at this shift in the access's
    /// value: low byte first, or high byte first with BIGEND.
    fn lane(&self, i: usize, w: usize, k: usize) -> u32 {
        if self.fifosel[i] & BIGEND != 0 { 8 * (w - 1 - k) as u32 } else { 8 * k as u32 }
    }

    fn commit(&mut self, n: usize, tx: bool) {
        let b = self.plane(n, tx);
        b.cpu = false;
        b.pos = 0;
        self.kick = true;
    }

    fn port_write(&mut self, i: usize, size: u8, value: u32) {
        let Some((n, tx)) = self.port_target(i) else { return };
        if !tx || !self.plane_ref(n, tx).cpu {
            return;
        }
        let w = self.width(i, size);
        let reg = value;
        let (mxps, cap, cntmd) = if n == 0 { (self.dcp_mxps(), DCP_CAP, false) } else {
            let p = &self.pipes[n];
            (p.mxps(), p.cap(), p.cfg & CNTMD != 0)
        };
        let mut bytes = [0u8; 4];
        for (k, b) in bytes.iter_mut().enumerate().take(w) {
            *b = (reg >> self.lane(i, w, k)) as u8;
        }
        let b = self.plane(n, tx);
        for &x in &bytes[..w] {
            if b.len < cap {
                b.data[b.len] = x;
                b.len += 1;
            }
        }
        let len = b.len;
        // 29.3.9 BVAL: a whole MXPS in non-continuous mode goes at once; a
        // full plane in continuous mode.
        if (!cntmd && len >= mxps) || len >= cap {
            self.commit(n, tx);
        }
    }

    fn port_read(&mut self, i: usize, size: u8) -> u32 {
        let Some((n, tx)) = self.port_target(i) else { return 0 };
        if tx || !self.plane_ref(n, tx).cpu {
            return 0;
        }
        let w = self.width(i, size);
        let mut reg = 0u32;
        let b = self.plane(n, false);
        let mut got = [0u8; 4];
        for g in got.iter_mut().take(w) {
            if b.pos < b.len {
                *g = b.data[b.pos];
                b.pos += 1;
            }
        }
        let done = b.pos >= b.len;
        for (k, &g) in got.iter().enumerate().take(w) {
            reg |= (g as u32) << self.lane(i, w, k);
        }
        if done {
            let bfre = n != 0 && self.pipes[n].cfg & BFRE != 0;
            if bfre {
                // 29.4.2 (2)(b): BRDY once the whole transfer has been read;
                // the plane stays the CPU's until BCLR.
                self.brdysts |= 1 << n;
            } else {
                self.plane(n, false).clear(false);
                self.kick = true;
            }
        }
        reg
    }

    fn port_ctr(&self, i: usize) -> u16 {
        let Some((n, tx)) = self.port_target(i) else { return 0 };
        let b = self.plane_ref(n, tx);
        let mut v = 0;
        if b.cpu {
            v |= FRDY;
        }
        let dtln = if tx {
            b.len
        } else if !b.cpu {
            0
        } else if self.fifosel[i] & RCNT != 0 {
            b.len - b.pos
        } else {
            b.len
        };
        v | (dtln as u16 & 0xfff)
    }

    fn port_ctr_write(&mut self, i: usize, v: u16) {
        let Some((n, tx)) = self.port_target(i) else { return };
        if v & BCLR != 0 {
            let b = self.plane(n, tx);
            b.clear(tx);
            self.kick = true;
        }
        if v & BVAL != 0 && tx && self.plane_ref(n, tx).cpu {
            self.commit(n, tx);
        }
    }

    // ---- registers --------------------------------------------------------

    fn pipe_ctr(&self, n: usize) -> u16 {
        let p = &self.pipes[n];
        let mut v = p.ctr & (PID | ATREPM | ACLRM);
        if p.buf.cpu {
            v |= BSTS;
        }
        if p.tx() && !p.buf.cpu {
            v |= INBUFM;
        }
        v
    }

    fn write_pipe_ctr(&mut self, n: usize, v: u16) {
        let p = &mut self.pipes[n];
        if v & ACLRM != 0 && p.ctr & ACLRM == 0 {
            let tx = p.tx();
            let was_sie = !p.buf.cpu;
            p.buf.clear(tx);
            p.count = 0;
            if tx && was_sie {
                self.brdysts |= 1 << n;
            }
        }
        let p = &mut self.pipes[n];
        p.ctr = v & (PID | ATREPM | ACLRM);
        self.kick = true;
    }

    /// (pipe, true for PIPEnTRN) for a transaction-counter offset.
    fn tr_reg(off: u32) -> Option<(usize, bool)> {
        let n = match off & !3 {
            0x90 => 1,
            0x94 => 2,
            0x98 => 3,
            0x9c => 4,
            0xa0 => 5,
            0xa4 => 0xb,
            0xa8 => 0xc,
            0xac => 0xd,
            0xb0 => 0xe,
            0xb4 => 0xf,
            0xb8 => 9,
            0xbc => 0xa,
            _ => return None,
        };
        Some((n, off & 2 != 0))
    }

    fn read16(&self, now: u64, off: u32) -> u16 {
        let sel = (self.pipesel & 0xf) as usize;
        match off {
            SYSCFG0 => self.syscfg,
            // LNST: J (01) while attached at full speed, else SE0.
            SYSSTS0 => self.attached() as u16,
            DVSTCTR0 => (self.dvstctr & 0x1f0) | self.rhst,
            CFIFOSEL => self.fifosel[0] & !REW,
            D0FIFOSEL => self.fifosel[1] & !REW,
            D1FIFOSEL => self.fifosel[2] & !REW,
            CFIFOCTR => self.port_ctr(0),
            D0FIFOCTR => self.port_ctr(1),
            D1FIFOCTR => self.port_ctr(2),
            INTENB0 => self.intenb0,
            BRDYENB => self.brdyenb,
            NRDYENB => self.nrdyenb,
            BEMPENB => self.bempenb,
            INTSTS0 => self.intsts0(),
            INTSTS1 => 0,
            BRDYSTS => self.brdysts,
            NRDYSTS => self.nrdysts,
            BEMPSTS => self.bempsts,
            FRMNUM => self.sof0.map_or(0, |t| (now.saturating_sub(t) / 1_000_000) as u16 & 0x7ff),
            UFRMNUM => 0,
            USBADDR => self.usbaddr,
            0x54..=0x5a => self.setup[((off - USBREQ) / 2) as usize],
            DCPCFG => self.dcpcfg,
            DCPMAXP => self.dcpmaxp,
            DCPCTR => {
                let isel = self.fifosel[0] & ISEL != 0 && self.fifosel[0] & 0xf == 0;
                let b = if isel { &self.dcp_tx } else { &self.dcp_rx };
                (self.dcpctr & (PID | CCPL)) | if b.cpu { BSTS } else { 0 }
            }
            PIPESEL => self.pipesel,
            PIPECFG if sel != 0 => self.pipes[sel].cfg,
            PIPEBUF if sel != 0 => self.pipes[sel].bufreg,
            PIPEMAXP if sel != 0 => self.pipes[sel].maxp,
            PIPEPERI if sel != 0 => self.pipes[sel].peri,
            PIPECFG | PIPEBUF | PIPEMAXP | PIPEPERI => 0,
            PIPE1CTR..=PIPEFCTR => self.pipe_ctr(((off - PIPE1CTR) / 2 + 1) as usize),
            _ => match Self::tr_reg(off) {
                Some((n, false)) => if self.pipes[n].trenb { TRENB } else { 0 },
                Some((n, true)) => {
                    let p = &self.pipes[n];
                    if p.trenb { p.count } else { p.trncnt }
                }
                None => self.regs.get(off, 2) as u16,
            },
        }
    }

    /// A write of the bits in `mask` (the byte lanes the access covered).
    fn write16(&mut self, off: u32, v: u16, mask: u16) {
        let merge = |old: u16| (old & !mask) | (v & mask);
        // Writing 0 clears; 1 leaves alone.
        let cleared = mask & !v;
        let sel = (self.pipesel & 0xf) as usize;
        match off {
            SYSCFG0 => {
                self.syscfg = merge(self.syscfg);
                if !self.attached() {
                    self.detach();
                }
            }
            SYSSTS0 => {}
            DVSTCTR0 => self.dvstctr = merge(self.dvstctr) & 0x1f0,
            CFIFOSEL | D0FIFOSEL | D1FIFOSEL => {
                let i = match off {
                    CFIFOSEL => 0,
                    D0FIFOSEL => 1,
                    _ => 2,
                };
                let nv = merge(self.fifosel[i]);
                if nv & REW != 0
                    && let Some((n, false)) = self.port_target(i) {
                    self.plane(n, false).pos = 0;
                }
                self.fifosel[i] = nv & !REW;
            }
            CFIFOCTR => self.port_ctr_write(0, v & mask),
            D0FIFOCTR => self.port_ctr_write(1, v & mask),
            D1FIFOCTR => self.port_ctr_write(2, v & mask),
            INTENB0 => self.intenb0 = merge(self.intenb0) & 0xff00,
            BRDYENB => self.brdyenb = merge(self.brdyenb),
            NRDYENB => self.nrdyenb = merge(self.nrdyenb),
            BEMPENB => self.bempenb = merge(self.bempenb),
            INTSTS0 => self.latched &= !(cleared & LATCHED),
            INTSTS1 => {}
            BRDYSTS => self.brdysts &= !cleared,
            NRDYSTS => self.nrdysts &= !cleared,
            BEMPSTS => self.bempsts &= !cleared,
            FRMNUM | UFRMNUM | USBADDR => {}
            0x54..=0x5a => {}
            DCPCFG => self.dcpcfg = merge(self.dcpcfg),
            DCPMAXP => self.dcpmaxp = merge(self.dcpmaxp),
            DCPCTR => {
                // 29.3.30: PID cannot change, nor CCPL be set, while VALID.
                if !self.valid() {
                    let keep = !(PID | CCPL);
                    self.dcpctr = (self.dcpctr & keep) | (merge(self.dcpctr) & (PID | CCPL));
                }
                self.kick = true;
            }
            PIPESEL => self.pipesel = merge(self.pipesel) & 0xf,
            PIPECFG if sel != 0 => {
                let p = &mut self.pipes[sel];
                let was_tx = p.tx();
                p.cfg = merge(p.cfg);
                if p.tx() != was_tx {
                    // A transmit plane is the CPU's to fill as soon as the
                    // pipe turns IN, and says so with BRDY (29.4.2 (2)(a)1).
                    let tx = p.tx();
                    p.buf.clear(tx);
                    if tx {
                        self.brdysts |= 1 << sel;
                    }
                }
            }
            PIPEBUF if sel != 0 => self.pipes[sel].bufreg = merge(self.pipes[sel].bufreg),
            PIPEMAXP if sel != 0 => self.pipes[sel].maxp = merge(self.pipes[sel].maxp),
            PIPEPERI if sel != 0 => self.pipes[sel].peri = merge(self.pipes[sel].peri),
            PIPECFG | PIPEBUF | PIPEMAXP | PIPEPERI => {}
            PIPE1CTR..=PIPEFCTR => {
                let n = ((off - PIPE1CTR) / 2 + 1) as usize;
                let nv = merge(self.pipe_ctr(n));
                self.write_pipe_ctr(n, nv);
            }
            _ => match Self::tr_reg(off) {
                Some((n, false)) => {
                    let p = &mut self.pipes[n];
                    let nv = v & mask;
                    if mask & TRENB != 0 {
                        p.trenb = nv & TRENB != 0;
                    }
                    if nv & TRCLR != 0 {
                        p.count = 0;
                    }
                }
                Some((n, true)) => self.pipes[n].trncnt = merge(self.pipes[n].trncnt),
                None => self.regs.set(off, 2, merge(self.regs.get(off, 2) as u16) as u32),
            },
        }
    }
}

/// Which FIFO port a data-port offset is. The byte within it does not
/// matter: an access moves its own width (`Ctl::width`).
fn fifo_port(off: u32) -> Option<usize> {
    match off {
        CFIFO..=0x17 => Some(0),
        D0FIFO..=0x1b => Some(1),
        D1FIFO..=0x1f => Some(2),
        FIFOB..=0x17f => Some(1),
        D1FIFOB..=0x19f => Some(2),
        _ => None,
    }
}

#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Usb {
    channel: u32,
    pub ctl: Ctl,
    /// The far end, when the board has a cable plugged in.
    pub host: Option<host::CdcHost>,
    /// When the host next acts.
    wake: Option<u64>,
    irq_level: bool,
    /// Register accesses of either kind since reset.
    pub accesses: u32,
}

/// How long the far end takes to answer something the driver did: a few
/// tokens' worth at full speed. It also keeps the host from acting inside
/// the very trap that let it go on, which a real bus never does either.
pub const HOST_LATENCY_NS: u64 = 20_000;

impl Usb {
    /// Channel 0 (`map::USB0_BASE`) or 1 (`map::USB1_BASE`), with no cable.
    pub const fn new(channel: u32) -> Usb {
        Usb { channel, ctl: Ctl::new(), host: None, wake: None, irq_level: false, accesses: 0 }
    }

    pub fn channel(&self) -> u32 {
        self.channel
    }

    /// Its GIC line.
    pub fn irq(&self) -> u32 {
        map::USB0_IRQ + self.channel
    }

    /// A cable to a CDC-ACM host, present from power-on: VBSTS reads 1
    /// from reset, with no VBINT (nothing changed), as the IC-705 sees a
    /// PC that was plugged in before it was switched on.
    pub fn plug_cdc_host(&mut self, h: host::CdcHost) {
        self.ctl.vbus = true;
        self.host = Some(h);
    }

    /// VBUS changes after power-on: VBSTS follows, VBINT latches.
    #[cfg(not(feature = "usb-hotplug"))] pub fn set_vbus(&mut self, on: bool) {
        if self.ctl.vbus != on {
            self.ctl.vbus = on;
            self.ctl.latched |= VBINT;
            if !on {
                self.ctl.detach();
            }
            self.ctl.kick = true;
        }
    }

    /// INTSTS0 for the board's short path.
    #[inline]
    pub fn intsts0(&self) -> u16 {
        self.ctl.intsts0()
    }

    /// Let the host look again (bytes arrived for it, or it has room for
    /// more): the board follows this with `Soc::touch`.
    pub fn kick(&mut self) {
        self.ctl.kick = true;
    }
}

impl Device for Usb {
    fn name(&self) -> &'static str {
        "usb"
    }

    fn read(&mut self, ctx: &Ctx, offset: u32, size: u8) -> u32 {
        self.accesses = self.accesses.saturating_add(1);
        if let Some(i) = fifo_port(offset) {
            return self.ctl.port_read(i, size);
        }
        let base = offset & !1;
        let mut v = 0u32;
        let mut h = base;
        while h < offset + size as u32 {
            v |= (self.ctl.read16(ctx.now_ns, h) as u32) << (8 * (h - base));
            h += 2;
        }
        (v >> (8 * (offset - base))) & if size >= 4 { u32::MAX } else { (1u32 << (8 * size as u32)) - 1 }
    }

    fn write(&mut self, _ctx: &Ctx, offset: u32, size: u8, value: u32) {
        self.accesses = self.accesses.saturating_add(1);
        if let Some(i) = fifo_port(offset) {
            self.ctl.port_write(i, size, value);
            return;
        }
        let base = offset & !1;
        let full = if size >= 4 { u64::from(u32::MAX) } else { (1u64 << (8 * size as u32)) - 1 };
        let v = (value as u64 & full) << (8 * (offset - base));
        let m = full << (8 * (offset - base));
        let mut h = base;
        while h < offset + size as u32 {
            let s = 8 * (h - base);
            self.ctl.write16(h, (v >> s) as u16, (m >> s) as u16);
            h += 2;
        }
        // Any write may be what the far end waits for.
        self.ctl.kick = true;
    }

    fn update(&mut self, ctx: &Ctx, io: &mut Io) {
        let now = ctx.now_ns;
        if let Some(h) = self.host.as_mut() {
            if core::mem::take(&mut self.ctl.kick) {
                let at = now + HOST_LATENCY_NS;
                self.wake = Some(self.wake.map_or(at, |w| w.min(at)));
            }
            if self.wake.is_some_and(|w| now >= w) {
                self.wake = h.step(&mut self.ctl, now);
            }
        } else {
            self.ctl.kick = false;
        }
        let level = self.ctl.irq();
        if level != self.irq_level {
            self.irq_level = level;
            io.irq.set_level(map::USB0_IRQ + self.channel, level);
        }
    }

    fn next_event_ns(&self) -> Option<u64> {
        self.wake
    }
}

#[cfg(test)]
mod tests;

#[cfg(feature = "usb-hotplug")]
mod hotplug;
