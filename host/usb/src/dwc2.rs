//! The Synopsys DesignWare USB 2.0 OTG controller (DWC2) in host mode,
//! with its internal DMA, polled.
//!
//! Ported from the sibling kernel's kernel/src/usb/dwc2.rs (same owner), cut down
//! for one owner: the hypervisor's network core drives it alone, so the
//! kernel's channel lock, its turn-taking between threads and its network
//! channel holds are gone, as are isochronous audio and the timing
//! counters. What stays is what the sibling kernel learnt on the same board:
//!
//! - the AHB burst setting Linux uses on this SoC (0x10, not single
//!   transfers): with 0, channel 1's DMA stopped every few minutes under
//!   load with a packet stuck in the RX FIFO (the sibling kernel's usbsolid
//!   report, 9 November);
//! - the Ethernet adapter's bulk IN waits armed on a channel of its own
//!   (`in_start`/`in_poll`), so an idle link costs a register read rather
//!   than a 3 ms spin per poll on channel 0;
//! - a bulk IN keeps what it moved before a NAK or error, with the data
//!   toggle those packets advanced: an AX88179 aggregate arrives across
//!   several 4 KB transfers, and dropping a piece lost frames;
//! - full- and low-speed devices behind a high-speed hub go through the
//!   hub's transaction translator one packet per split (`split.rs`).
//!   Nothing on the test host's board 1 needs that today (the adapter is on the
//!   root port at high speed), but a mouse or touchscreen beside the
//!   adapter on a hub will.
//!
//! Channel 0 carries every transfer but the armed bulk IN, which owns
//! channel 1. Channels 2-7 are free for interrupt endpoints that want to
//! wait armed the same way (HID, later).
//!
//! DMA buffers are ordinary cacheable RAM, cleaned before and invalidated
//! after each transfer, and handed to the controller by their bus address
//! (the 0xC000_0000 alias, which bypasses the VideoCore's L2).

use crate::split;
use crate::time::{delay_us, micros, wait};
use crate::{Endpoint, EpType, Error, InTransfer, Pid, Speed, Split};
use bcm2710::PERIPH;

const BASE: usize = PERIPH + 0x98_0000;
const GAHBCFG: usize = BASE + 0x008;
const GUSBCFG: usize = BASE + 0x00C;
const GRSTCTL: usize = BASE + 0x010;
const GINTSTS: usize = BASE + 0x014;
const GRXFSIZ: usize = BASE + 0x024;
const GNPTXFSIZ: usize = BASE + 0x028;
const GSNPSID: usize = BASE + 0x040;
const HPTXFSIZ: usize = BASE + 0x100;
const HCFG: usize = BASE + 0x400;
const HFNUM: usize = BASE + 0x408;
const HPRT0: usize = BASE + 0x440;
const PCGCCTL: usize = BASE + 0xE00;

const fn hc(ch: usize, off: usize) -> usize {
    BASE + 0x500 + ch * 0x20 + off
}
const HCCHAR: usize = 0x00;
const HCSPLT: usize = 0x04;
const HCINT: usize = 0x08;
const HCINTMSK: usize = 0x0C;
const HCTSIZ: usize = 0x10;
const HCDMA: usize = 0x14;

const GAHBCFG_DMA_EN: u32 = 1 << 5;
const GAHBCFG_BCM_BURST: u32 = 0x10;
const GUSBCFG_FORCE_HOST: u32 = 1 << 29;
const GRSTCTL_CSFTRST: u32 = 1 << 0;
const GRSTCTL_RXFFLSH: u32 = 1 << 4;
const GRSTCTL_TXFFLSH: u32 = 1 << 5;
const GRSTCTL_AHBIDLE: u32 = 1 << 31;

const HPRT_CONNSTS: u32 = 1 << 0;
const HPRT_CONNDET: u32 = 1 << 1;
const HPRT_ENA: u32 = 1 << 2;
const HPRT_ENCHNG: u32 = 1 << 3;
const HPRT_OVRCURRCHNG: u32 = 1 << 5;
const HPRT_RST: u32 = 1 << 8;
const HPRT_PWR: u32 = 1 << 12;
/// Bits that clear (or, for ENA, disable the port) when written as 1:
/// never write them back by accident.
const HPRT_W1C: u32 = HPRT_CONNDET | HPRT_ENA | HPRT_ENCHNG | HPRT_OVRCURRCHNG;

const INT_XFERCOMPL: u32 = 1 << 0;
const INT_CHHLTD: u32 = 1 << 1;
const INT_AHBERR: u32 = 1 << 2;
const INT_STALL: u32 = 1 << 3;
const INT_NAK: u32 = 1 << 4;
const INT_XACTERR: u32 = 1 << 7;
const INT_BBLERR: u32 = 1 << 8;
const INT_FRMOVRUN: u32 = 1 << 9;
const INT_DATATGLERR: u32 = 1 << 10;

const CHAR_ENA: u32 = 1 << 31;
const CHAR_DIS: u32 = 1 << 30;
const CHAR_ODDFRM: u32 = 1 << 29;

/// The channel the armed bulk IN owns.
const IN_CH: usize = 1;
/// The largest single transfer: one DMA buffer.
pub const MAX_TRANSFER: usize = 4096;

#[repr(C, align(64))]
struct DmaBuf([u8; MAX_TRANSFER]);

fn rd(a: usize) -> u32 {
    unsafe { (a as *const u32).read_volatile() }
}
fn wr(a: usize, v: u32) {
    unsafe { (a as *mut u32).write_volatile(v) }
}

/// The controller and its two DMA buffers. One exists, owned by the core
/// that drives USB.
pub struct Dwc2 {
    buf: DmaBuf,
    in_buf: DmaBuf,
    /// The armed bulk IN's length; 0 when nothing is armed.
    in_len: usize,
    /// The root port went away under a transfer: everything fails fast
    /// until it is reset again.
    root_lost: bool,
}

impl Dwc2 {
    pub const fn new() -> Self {
        Dwc2 { buf: DmaBuf([0; MAX_TRANSFER]), in_buf: DmaBuf([0; MAX_TRANSFER]), in_len: 0, root_lost: false }
    }

    fn hprt_write(&self, set: u32, clear: u32) {
        wr(HPRT0, (rd(HPRT0) & !HPRT_W1C & !clear) | set);
    }

    /// Power the controller, reset it, make it a host and power the root
    /// port. zboot has used the same controller (and may have left the
    /// adapter configured) before jumping to us; the core reset here is
    /// what makes that irrelevant.
    pub fn init(&mut self) -> Result<(), &'static str> {
        // Power domain 3 is the USB controller (the firmware's numbering).
        #[cfg(target_arch = "aarch64")]
        let _ = bcm2710::mbox::call(0x0002_8001, [3, 3, 0]);
        if rd(GSNPSID) >> 16 != 0x4F54 {
            return Err("no DWC2 controller");
        }
        wr(GAHBCFG, 0);
        wait(|| rd(GRSTCTL) & GRSTCTL_AHBIDLE != 0, 100_000);
        wr(GRSTCTL, GRSTCTL_CSFTRST);
        wait(|| rd(GRSTCTL) & GRSTCTL_CSFTRST == 0, 100_000);
        delay_us(100_000);
        wr(GUSBCFG, (rd(GUSBCFG) & !(1 << 30)) | GUSBCFG_FORCE_HOST);
        delay_us(50_000);
        wr(PCGCCTL, 0);
        wr(HCFG, rd(HCFG) & !3);
        // FIFO split as the Raspberry Pi Linux driver sets it (in words).
        wr(GRXFSIZ, 774);
        wr(GNPTXFSIZ, (256 << 16) | 774);
        wr(HPTXFSIZ, (512 << 16) | 1030);
        wr(GRSTCTL, GRSTCTL_TXFFLSH | (0x10 << 6));
        wait(|| rd(GRSTCTL) & GRSTCTL_TXFFLSH == 0, 10_000);
        wr(GRSTCTL, GRSTCTL_RXFFLSH);
        wait(|| rd(GRSTCTL) & GRSTCTL_RXFFLSH == 0, 10_000);
        wr(GAHBCFG, GAHBCFG_DMA_EN | GAHBCFG_BCM_BURST);
        for ch in 0..8 {
            wr(hc(ch, HCCHAR), 0);
            wr(hc(ch, HCSPLT), 0);
            wr(hc(ch, HCINTMSK), 0);
            wr(hc(ch, HCINT), !0);
        }
        self.in_len = 0;
        self.root_lost = false;
        self.hprt_write(HPRT_PWR, 0);
        Ok(())
    }

    pub fn root_connected(&self) -> bool {
        rd(HPRT0) & HPRT_CONNSTS != 0
    }

    /// Connected and enabled: what a working root device looks like.
    pub fn root_up(&self) -> bool {
        let p = rd(HPRT0);
        p & HPRT_CONNSTS != 0 && p & HPRT_ENA != 0 && !self.root_lost
    }

    /// Reset the root port and report the speed of what is on it.
    pub fn reset_root(&mut self) -> Result<Speed, Error> {
        if !self.root_connected() {
            return Err(Error::NoDevice);
        }
        self.in_cancel();
        delay_us(100_000);
        self.hprt_write(HPRT_RST, 0);
        delay_us(60_000);
        self.hprt_write(0, HPRT_RST);
        if !wait(|| rd(HPRT0) & HPRT_ENA != 0, 500_000) {
            return Err(Error::NoDevice);
        }
        wr(HPRT0, (rd(HPRT0) & !HPRT_ENA) | HPRT_CONNDET | HPRT_ENCHNG | HPRT_OVRCURRCHNG);
        wr(GINTSTS, !0);
        self.root_lost = false;
        delay_us(20_000);
        Ok(match (rd(HPRT0) >> 17) & 3 {
            0 => Speed::High,
            1 => Speed::Full,
            _ => Speed::Low,
        })
    }

    /// The (micro)frame number, for periodic scheduling.
    pub fn frame_number(&self) -> u16 {
        rd(HFNUM) as u16
    }

    /// One transfer on channel 0: up to 4 KB to or from `data`, starting
    /// with `pid`. Returns the bytes moved and the PID for the next
    /// transfer on this endpoint. Partial data before an error is lost:
    /// right for control and interrupt transfers.
    pub fn transfer(&mut self, ep: &Endpoint, dir_in: bool, pid: Pid, data: &mut [u8]) -> Result<(usize, Pid), Error> {
        match self.transfer_core(ep, dir_in, pid, data)? {
            Outcome::Complete { moved, next } => Ok((moved, next)),
            Outcome::Cut { error, .. } => Err(error),
        }
    }

    /// A bulk IN that keeps what arrived before a NAK, a timeout or an
    /// error, and the toggle those packets advanced (see the module docs).
    pub fn transfer_in(&mut self, ep: &Endpoint, pid: Pid, data: &mut [u8]) -> Result<InTransfer, Error> {
        let len = data.len().min(MAX_TRANSFER);
        match self.transfer_core(ep, true, pid, data)? {
            Outcome::Complete { moved, next } => Ok(InTransfer { n: moved, next, short: moved < len }),
            Outcome::Cut { moved, next, .. } if moved > 0 => Ok(InTransfer { n: moved, next, short: false }),
            Outcome::Cut { error, .. } => Err(error),
        }
    }

    /// Arm a bulk IN of up to `len` bytes on channel 1 and leave it: the
    /// controller retries the device's NAKs by itself. Only for a device
    /// it can run whole (not behind a transaction translator).
    pub fn in_start(&mut self, ep: &Endpoint, pid: Pid, len: usize) {
        let len = len.clamp(1, MAX_TRANSFER);
        crate::cache::clean_invalidate(self.in_buf.0.as_ptr() as usize, MAX_TRANSFER);
        let mps = ep.mps.max(8) as usize;
        wr(hc(IN_CH, HCINT), !0);
        wr(hc(IN_CH, HCINTMSK), 0x7FF);
        wr(hc(IN_CH, HCTSIZ), len as u32 | (len.div_ceil(mps) as u32) << 19 | (pid as u32) << 29);
        wr(hc(IN_CH, HCDMA), bcm2710::memmap::bus(self.in_buf.0.as_ptr() as usize));
        wr(hc(IN_CH, HCSPLT), 0);
        if self.root_lost {
            return;
        }
        self.in_len = len;
        wr(hc(IN_CH, HCCHAR), (chr(ep, true) & !CHAR_DIS) | CHAR_ENA);
    }

    /// The armed bulk IN, if it has ended: what arrived. None while the
    /// device has sent nothing (or nothing is armed).
    pub fn in_poll(&mut self, data: &mut [u8]) -> Option<Result<InTransfer, Error>> {
        let len = self.in_len;
        if len == 0 {
            return None;
        }
        let ints = rd(hc(IN_CH, HCINT));
        if ints & INT_CHHLTD == 0 {
            return None;
        }
        self.in_len = 0;
        let tsiz = rd(hc(IN_CH, HCTSIZ));
        let moved = len.saturating_sub((tsiz & 0x7FFFF) as usize).min(data.len());
        let next = if (tsiz >> 29) & 3 == 2 { Pid::Data1 } else { Pid::Data0 };
        crate::cache::invalidate(self.in_buf.0.as_ptr() as usize, MAX_TRANSFER);
        data[..moved].copy_from_slice(&self.in_buf.0[..moved]);
        if ints & INT_STALL != 0 {
            return Some(Err(Error::Stall));
        }
        let error = if ints & INT_XFERCOMPL != 0 {
            None
        } else if ints & INT_NAK != 0 {
            Some(Error::Nak)
        } else {
            Some(Error::Transaction)
        };
        Some(match error {
            None => Ok(InTransfer { n: moved, next, short: moved < len }),
            Some(_) if moved > 0 => Ok(InTransfer { n: moved, next, short: false }),
            Some(e) => Err(e),
        })
    }

    /// Stop the armed bulk IN; what it had moved is dropped.
    pub fn in_cancel(&mut self) {
        if core::mem::replace(&mut self.in_len, 0) != 0 {
            self.halt(IN_CH);
        }
    }

    /// Stop everything and leave the controller as a reset would, so
    /// whoever runs next (zboot, after the watchdog) starts clean.
    pub fn quiesce(&mut self) {
        if rd(GSNPSID) >> 16 != 0x4F54 {
            return;
        }
        for ch in 0..8 {
            let c = rd(hc(ch, HCCHAR));
            if c & CHAR_ENA != 0 {
                wr(hc(ch, HCCHAR), c | CHAR_DIS | CHAR_ENA);
            }
        }
        wr(GAHBCFG, 0);
        wr(GRSTCTL, GRSTCTL_CSFTRST);
        wait(|| rd(GRSTCTL) & GRSTCTL_CSFTRST == 0, 10_000);
    }

    fn transfer_core(&mut self, ep: &Endpoint, dir_in: bool, pid: Pid, data: &mut [u8]) -> Result<Outcome, Error> {
        let len = data.len().min(MAX_TRANSFER);
        if !dir_in {
            self.buf.0[..len].copy_from_slice(&data[..len]);
        }
        crate::cache::clean_invalidate(self.buf.0.as_ptr() as usize, MAX_TRANSFER);
        let c = chr(ep, dir_in);
        let (moved, next, error) = match ep.split {
            None => self.whole(c, ep, dir_in, pid, len)?,
            Some(s) => self.split_transfer(c, ep, s, dir_in, pid, len)?,
        };
        if dir_in {
            crate::cache::invalidate(self.buf.0.as_ptr() as usize, MAX_TRANSFER);
            data[..moved].copy_from_slice(&self.buf.0[..moved]);
        }
        Ok(match error {
            None => Outcome::Complete { moved, next },
            Some(error) => Outcome::Cut { moved, next, error },
        })
    }

    fn buf_bus(&self, offset: usize) -> u32 {
        bcm2710::memmap::bus(self.buf.0.as_ptr() as usize + offset)
    }

    /// A transfer the controller runs by itself, packet after packet.
    fn whole(&mut self, c: u32, ep: &Endpoint, dir_in: bool, pid: Pid, len: usize) -> Result<(usize, Pid, Option<Error>), Error> {
        const CH: usize = 0;
        let mps = ep.mps.max(8) as usize;
        let packets = len.div_ceil(mps).max(1);
        let periodic = ep.ty == EpType::Interrupt;
        let mut errors = 0;
        let mut misses = 0;
        let (error, tsiz) = loop {
            wr(hc(CH, HCINT), !0);
            wr(hc(CH, HCINTMSK), 0x7FF);
            wr(hc(CH, HCTSIZ), len as u32 | (packets as u32) << 19 | (pid as u32) << 29);
            wr(hc(CH, HCDMA), self.buf_bus(0));
            wr(hc(CH, HCSPLT), 0);
            let error = match self.run_frame(CH, c, periodic) {
                Err(e) => Some(e),
                Ok(ints) if ints & INT_STALL != 0 => return Err(Error::Stall),
                Ok(ints) if ints & INT_XFERCOMPL != 0 => None,
                Ok(ints) if ints & INT_NAK != 0 => Some(Error::Nak),
                // A periodic transfer that missed its frame never went
                // out: try the next one, a few times.
                Ok(ints) if missed_frame(ints) => {
                    misses += 1;
                    if misses < 3 {
                        continue;
                    }
                    Some(Error::Nak)
                }
                Ok(ints) => {
                    // A packet lost on the wire is sent again, a few times
                    // (the sibling kernel's strikes.rs: ten for a SETUP, three
                    // otherwise), but only while nothing has got through,
                    // since the transfer is programmed afresh each time.
                    errors += 1;
                    let left = (rd(hc(CH, HCTSIZ)) >> 19) & 0x3FF;
                    let limit = if pid == Pid::Setup { 10 } else { 3 };
                    if ints & INT_XACTERR != 0
                        && ints & (INT_XFERCOMPL | INT_STALL | INT_BBLERR | INT_DATATGLERR | INT_AHBERR) == 0
                        && left == packets as u32
                        && errors < limit
                    {
                        delay_us(125);
                        continue;
                    }
                    Some(Error::Transaction)
                }
            };
            break (error, rd(hc(CH, HCTSIZ)));
        };
        let left = (tsiz & 0x7FFFF) as usize;
        let moved = if dir_in { len.saturating_sub(left) } else { len };
        let next = if (tsiz >> 29) & 3 == 2 { Pid::Data1 } else { Pid::Data0 };
        Ok((moved, next, error))
    }

    /// A full- or low-speed transfer through a hub's transaction
    /// translator, one packet per split. The toggle is kept here, since
    /// each packet is programmed afresh.
    fn split_transfer(&mut self, c: u32, ep: &Endpoint, s: Split, dir_in: bool, mut pid: Pid, len: usize) -> Result<(usize, Pid, Option<Error>), Error> {
        let mps = ep.mps.max(8) as usize;
        let periodic = ep.ty == EpType::Interrupt;
        let control = ep.ty == EpType::Control;
        let mut moved = 0;
        let mut nak_since: Option<u64> = None;
        loop {
            let size = split::packet_len(dir_in, mps, len, moved).min(MAX_TRANSFER - moved);
            match self.split_packet(c, s, periodic, dir_in, pid, moved, size) {
                Err(Error::Nak) => {
                    let now = micros();
                    let since = *nak_since.get_or_insert(now);
                    if now - since >= split::nak_patience_us(control, periodic, dir_in, moved) {
                        return Ok((moved, pid, Some(Error::Nak)));
                    }
                }
                Ok(left) => {
                    nak_since = None;
                    let n = if dir_in { split::received(size, left, len, moved) } else { size };
                    moved += n;
                    pid = toggled(pid);
                    if split::finished(dir_in, mps, len, moved, n) {
                        return Ok((moved, pid, None));
                    }
                }
                Err(Error::Stall) => return Err(Error::Stall),
                Err(e) => return Ok((moved, pid, Some(e))),
            }
        }
    }

    /// One packet through the TT: the start split, then complete splits
    /// until the hub has the answer. Returns the bytes of an IN packet
    /// left unfilled, so a short packet shows.
    #[allow(clippy::too_many_arguments)]
    fn split_packet(&mut self, c: u32, s: Split, periodic: bool, dir_in: bool, pid: Pid, offset: usize, size: usize) -> Result<usize, Error> {
        const CH: usize = 0;
        let base = (s.port as u32 & 0x7F) | (s.hub_addr as u32 & 0x7F) << 7 | 3 << 14 | 1 << 31;
        let program = |me: &Self, complete: bool| {
            // A complete-split OUT carries no data: the TT already has it.
            let bytes = if complete && !dir_in { 0 } else { size };
            wr(hc(CH, HCINT), !0);
            wr(hc(CH, HCINTMSK), 0x7FF);
            wr(hc(CH, HCTSIZ), bytes as u32 | 1 << 19 | (pid as u32) << 29);
            wr(hc(CH, HCDMA), me.buf_bus(offset));
            wr(hc(CH, HCSPLT), base | (complete as u32) << 16);
        };
        for _attempt in 0..8 {
            if periodic {
                // Interrupt splits start in the early microframes.
                wait(|| split::may_start_periodic(rd(HFNUM)), 2_000);
            }
            program(self, false);
            let ints = self.run_frame(CH, c, periodic)?;
            match split::after_start(ints) {
                split::Next::Complete => {}
                split::Next::Nak => return Err(Error::Nak),
                split::Next::Stall => return Err(Error::Stall),
                split::Next::Restart => continue,
                _ => break,
            }
            let mut nyets = 0;
            let outcome = loop {
                program(self, true);
                let ints = self.run_frame(CH, c, periodic)?;
                match split::after_complete(ints, periodic, nyets) {
                    split::Next::Again if nyets < 2000 => nyets += 1,
                    split::Next::Again => break split::Next::Error,
                    other => break other,
                }
            };
            match outcome {
                split::Next::Done => {
                    return Ok(if dir_in { (rd(hc(CH, HCTSIZ)) & 0x7FFFF) as usize } else { 0 });
                }
                split::Next::Nak => return Err(Error::Nak),
                split::Next::Stall => return Err(Error::Stall),
                split::Next::Restart => continue,
                _ => break,
            }
        }
        Err(Error::Transaction)
    }

    /// Start a periodic transfer in the frame its odd-frame bit names:
    /// left at even, an interrupt poll enabled in an odd microframe was
    /// missed (the sibling kernel, run_frame).
    fn run_frame(&mut self, ch: usize, c: u32, periodic: bool) -> Result<u32, Error> {
        if !periodic {
            return self.run(ch, c);
        }
        let odd = (rd(HFNUM) + 1) & 1;
        self.run(ch, (c & !CHAR_ODDFRM) | odd << 29)
    }

    fn run(&mut self, ch: usize, c: u32) -> Result<u32, Error> {
        // A bulk IN the device NAKs is retried by the controller until it
        // is halted, so its bound is short: 3 ms, as the sibling kernel's.
        let timeout = match (c >> 18) & 3 {
            3 => 20_000,
            2 if c & (1 << 15) != 0 => 3_000,
            _ => 500_000,
        };
        if self.root_lost {
            return Err(Error::NoDevice);
        }
        wr(hc(ch, HCCHAR), (c & !CHAR_DIS) | CHAR_ENA);
        if !wait(|| rd(hc(ch, HCINT)) & INT_CHHLTD != 0, timeout) {
            self.halt(ch);
            let p = rd(HPRT0);
            if p & HPRT_CONNSTS == 0 || p & HPRT_ENA == 0 {
                self.root_lost = true;
                return Err(Error::NoDevice);
            }
            return Err(Error::Timeout);
        }
        Ok(rd(hc(ch, HCINT)))
    }

    fn halt(&mut self, ch: usize) -> bool {
        let c = rd(hc(ch, HCCHAR));
        if c & CHAR_ENA == 0 {
            return true;
        }
        wr(hc(ch, HCCHAR), c | CHAR_DIS | CHAR_ENA);
        wait(|| rd(hc(ch, HCINT)) & INT_CHHLTD != 0, 100_000)
    }
}

impl Default for Dwc2 {
    fn default() -> Self {
        Self::new()
    }
}

enum Outcome {
    Complete { moved: usize, next: Pid },
    /// Halted before completion; `moved` bytes and the toggle they set
    /// are still valid.
    Cut { moved: usize, next: Pid, error: Error },
}

fn missed_frame(ints: u32) -> bool {
    ints & INT_FRMOVRUN != 0
        && ints & (INT_XFERCOMPL | INT_STALL | INT_BBLERR | INT_DATATGLERR | INT_AHBERR | INT_XACTERR) == 0
}

fn toggled(pid: Pid) -> Pid {
    match pid {
        Pid::Data0 => Pid::Data1,
        Pid::Data1 => Pid::Data0,
        // A SETUP is DATA0 on the wire; what follows it is DATA1.
        Pid::Setup => Pid::Data1,
    }
}

/// HCCHAR for an endpoint, without the enable bits.
fn chr(ep: &Endpoint, dir_in: bool) -> u32 {
    (ep.mps as u32 & 0x7FF)
        | (ep.num as u32 & 0xF) << 11
        | (dir_in as u32) << 15
        | ((ep.speed == Speed::Low) as u32) << 17
        | (ep.ty as u32) << 18
        | 1 << 20
        | (ep.addr as u32 & 0x7F) << 22
}
