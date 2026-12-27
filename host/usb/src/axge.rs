//! AX88178A/AX88179 USB Ethernet, based on FreeBSD's if_axge.c and
//! if_axgereg.h (Kevin Lo, BSD-2-Clause), by way of the sibling kernel's
//! kernel/src/usb/axge.rs (same owner). No Linux sources consulted.
//! Register protocol, queue settings and packet layouts follow those
//! references; the bounded aggregate assembler is local Rust.
//! Full terms and reference hashes: LICENSES/ASIX-AX88179-BSD-2-Clause.txt.
//!
//! The test host's board 1's adapter is an AX88179 (0b95:1790) on the root port at
//! high speed; the sibling kernel's log there reads "driver axge". What changed
//! from the sibling kernel's: no allocator, so the aggregate is assembled in a
//! fixed buffer the owner lends (`Adapter::new`) and a frame is handed
//! out as a slice of it; and the adapter, its pipes and its parser are one
//! struct the owner keeps, where the sibling kernel split them between ecm.rs's
//! shared adapter and this file.

/*
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2013-2014 Kevin Lo
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY THE AUTHOR AND CONTRIBUTORS ``AS IS'' AND
 * ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED.  IN NO EVENT SHALL THE AUTHOR OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS
 * OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
 * HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY
 * OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF
 * SUCH DAMAGE.
 */

use crate::eth::{self, Link, Usb, read, write}; #[cfg(not(feature = "axge-only"))] use crate::eth::DeviceControl;
use crate::Error; #[cfg(not(feature = "axge-only"))] use crate::{Bus, Device, Endpoint, EpType, Pid};

const MAC: u8 = 1;
const PHY: u8 = 2;
const RX_CONTROL: u16 = 0x0b;
const NODE: u16 = 0x10;
const MEDIUM: u16 = 0x22;
const PHY_POWER: u16 = 0x26;
const QUEUE: u16 = 0x2e;
const CLOCK: u16 = 0x33;
const PHY_ADDR: u16 = 3;

/// Whether this driver takes a device: the AX88179, its rebadges, and the
/// AX88178A (both speak this register set).
pub fn claims(vendor: u16, product: u16) -> Option<&'static str> {
    match (vendor, product) {
        (0x0b95, 0x1790) | (0x050d, 0x0128) | (0x2001, 0x4a00) | (0x17ef, 0x304b) | (0x0df6, 0x0072) => Some("AX88179"),
        (0x0b95, 0x178a) => Some("AX88178A"),
        _ => None,
    }
}

fn mac_write(io: &mut impl Usb, reg: u16, data: &mut [u8]) -> Result<(), Error> {
    write(io, MAC, reg, data.len() as u16, data)
}

pub(crate) fn phy(io: &mut impl Usb, reg: u16, value: Option<u16>) -> Result<u16, Error> {
    let mut data = value.unwrap_or(0).to_le_bytes();
    if value.is_some() {
        write(io, PHY, PHY_ADDR, reg, &mut data)?;
    } else {
        read(io, PHY, PHY_ADDR, reg, &mut data)?;
    }
    Ok(u16::from_le_bytes(data))
}

/// Bring the chip up: PHY power and clocks, the station address, offloads
/// off, negotiation started, receive left off until the link is up
/// (`poll_link` sets the medium). The address it ends up with.
pub fn initialize(io: &mut impl Usb, compatibility: bool, serial: u64, index: u8) -> Result<([u8; 6], bool), Error> {
    mac_write(io, PHY_POWER, &mut 0u16.to_le_bytes())?;
    mac_write(io, PHY_POWER, &mut 0x20u16.to_le_bytes())?;
    io.sleep_us(250_000);
    mac_write(io, CLOCK, &mut [3])?;
    io.sleep_us(100_000);
    // Newer 179 revisions can share PID 1790. FreeBSD selects the legacy
    // firmware layout so its larger packet headers cannot be misparsed.
    if compatibility {
        write(io, 8, 0, 1, &mut [0])?;
    }
    mac_write(io, RX_CONTROL, &mut [0, 0])?;
    let mut mac = [0; 6];
    read(io, MAC, NODE, 6, &mut mac)?;
    let derived = eth::needs_derived_mac(&mac);
    if derived {
        mac = eth::derive_mac(serial, index);
    }
    mac_write(io, NODE, &mut mac)?;
    mac_write(io, 0x55, &mut [0x34])?;
    mac_write(io, 0x54, &mut [0x52])?;
    // The IP stack supplies checksums. Disabling offload also avoids
    // treating optional packet metadata as a promise about unverified IP
    // data.
    mac_write(io, 0x34, &mut [0])?;
    mac_write(io, 0x35, &mut [0])?;
    mac_write(io, 0x24, &mut [0])?; // suspend/wakeup is not implemented
    negotiate(io)?;
    mac_write(io, MEDIUM, &mut [0, 0])?;
    // DROP_CRCERR, START, broadcast, all multicast. IPE is clear: frames
    // start with the Ethernet header, with no IP alignment padding.
    mac_write(io, RX_CONTROL, &mut 0x018au16.to_le_bytes())?;
    Ok((mac, derived))
}

fn negotiate(io: &mut impl Usb) -> Result<(), Error> {
    eth::reset_phy(io, phy)?;
    phy(io, 4, Some(0x05e1))?;
    phy(io, 9, Some(0x0200))?; // advertise 1000BASE-T full duplex
    phy(io, 0, Some(0x1200))?;
    Ok(())
}

/// Read the link, and when it has changed set the MAC's medium and bulk
/// IN queue for it.
pub fn poll_link(io: &mut impl Usb, previous: Link) -> Result<Link, Error> {
    let link = eth::phy_link(|r| phy(io, r, None), true)?;
    if !matches!(link, Link::Up { .. }) {
        // The chip can take its own PHY out from under us: on board 1 (10
        // November, under the sibling kernel) the PHY power register read 0 - the
        // PHY held in reset - after the bulk IN had not been drained for
        // 15-20 s, and the link stayed down until restart. Releasing the
        // PHY and negotiating again is what bring-up does, so do that. A
        // cable that is simply unplugged leaves the register at 0x20.
        let mut power = [0; 2];
        read(io, MAC, PHY_POWER, 2, &mut power)?;
        if u16::from_le_bytes(power) & 0x20 == 0 {
            mac_write(io, PHY_POWER, &mut 0x20u16.to_le_bytes())?;
            io.sleep_us(250_000);
            mac_write(io, CLOCK, &mut [3])?;
            io.sleep_us(100_000);
            negotiate(io)?;
            mac_write(io, MEDIUM, &mut [0, 0])?;
            return Ok(Link::Down);
        }
    }
    if link == previous {
        return Ok(link);
    }
    let Link::Up { mbps, full, pause } = link else {
        mac_write(io, MEDIUM, &mut [0, 0])?;
        return Ok(link);
    };
    // Queue timer and size depend on both the Ethernet and USB speeds.
    let mut usb_speed = [0];
    read(io, MAC, 2, 1, &mut usb_speed)?;
    let mut queue = if mbps == 1000 && usb_speed[0] & 4 != 0 {
        [7, 0x4f, 0, 0x12, 0xff]
    } else if mbps == 1000 && usb_speed[0] & 2 != 0 {
        [7, 0x20, 3, 0x16, 0xff]
    } else if mbps == 100 && usb_speed[0] & 6 != 0 {
        [7, 0xae, 7, 0x18, 0xff]
    } else {
        [7, 0xcc, 0x4c, 0x18, 8]
    };
    mac_write(io, QUEUE, &mut queue)?;
    let medium: u16 = 0x0100
        | if full { 2 } else { 0 }
        | if pause { 0x30 } else { 0 }
        | match mbps {
            1000 => 9,
            100 => 0x0200,
            _ => 0,
        };
    mac_write(io, MEDIUM, &mut medium.to_le_bytes())?;
    Ok(link)
}

/// One frame for the bulk OUT: a length word (bit 31: no checksum
/// insertion) and an MSS word of zero (one frame, no segmentation), then
/// the frame. The length of what was written to `out`.
pub fn wrap(frame: &[u8], out: &mut [u8]) -> usize {
    out[..4].copy_from_slice(&(frame.len() as u32 | 0x8000_0000).to_le_bytes());
    out[4..8].fill(0);
    out[8..8 + frame.len()].copy_from_slice(frame);
    8 + frame.len()
}

/// The largest aggregate the parser takes.
pub const MAX_AGGREGATE: usize = 65536;

/// The receive side's aggregate parser.
///
/// An RX aggregate is payloads rounded to eight bytes, then one status/
/// length descriptor per packet, then a trailer (count, descriptor
/// offset). DWC2 transfers at most 4096 bytes, so only a short USB
/// transfer (including a ZLP) ends an aggregate: a full chunk's last
/// bytes are not a trailer.
pub struct Unpacker {
    data: &'static mut [u8; MAX_AGGREGATE],
    len: usize,
    remaining: usize,
    descriptor: usize,
    position: usize,
    end: usize,
    discarding: bool,
    pub counts: Counts,
}

#[derive(Clone, Copy, Default, Debug)]
pub struct Counts {
    /// Aggregates whose trailer and descriptors made sense.
    pub aggregates: u32,
    /// Units (ended by a short packet) that were not a whole aggregate.
    pub rejected: u32,
    /// Bytes thrown away while waiting for a boundary, or for overflow.
    pub discarded: u32,
    /// Descriptors skipped: an error status, a dummy, or a bad length.
    pub skipped: u32,
}

impl Unpacker {
    pub fn new(buf: &'static mut [u8; MAX_AGGREGATE]) -> Self {
        Unpacker { data: buf, len: 0, remaining: 0, descriptor: 0, position: 0, end: 0, discarding: false, counts: Counts::default() }
    }

    /// Bytes were lost mid-stream (a transfer error, not a timeout). Only
    /// an aggregate already in progress needs boundary recovery; an idle
    /// one must not discard the next isolated reply.
    pub fn interrupted(&mut self) {
        if self.len != 0 {
            self.reset();
        }
    }

    fn reset(&mut self) {
        self.len = 0;
        self.remaining = 0;
        self.discarding = true;
    }

    /// One bulk IN's bytes; `complete` when it ended short.
    pub fn push(&mut self, data: &[u8], complete: bool) {
        if self.discarding || self.len + data.len() > MAX_AGGREGATE {
            self.counts.discarded = self.counts.discarded.wrapping_add((self.len + data.len()) as u32);
            self.reset();
            self.discarding = !complete;
            return;
        }
        self.data[self.len..self.len + data.len()].copy_from_slice(data);
        self.len += data.len();
        if !complete {
            return;
        }
        if self.validate() {
            self.counts.aggregates = self.counts.aggregates.wrapping_add(1);
        } else {
            self.counts.rejected = self.counts.rejected.wrapping_add(1);
            self.len = 0;
        }
    }

    fn validate(&mut self) -> bool {
        let Some(trailer) = self.len.checked_sub(4) else {
            return false;
        };
        let tail = &self.data[trailer..self.len];
        let count = u16::from_le_bytes([tail[0], tail[1]]) as usize;
        let offset = u16::from_le_bytes([tail[2], tail[3]]) as usize;
        let end = offset + count * 4;
        if !offset.is_multiple_of(8) || !(end == trailer || end + 4 == trailer && count.is_multiple_of(2)) {
            return false;
        }
        let mut position = 0;
        for desc in self.data[offset..offset + count * 4].chunks_exact(4) {
            let status = u32::from_le_bytes([desc[0], desc[1], desc[2], desc[3]]);
            let len = ((status >> 16) & 0x1fff) as usize;
            position += (len + 7) & !7;
            if position > offset {
                return false;
            }
        }
        self.position = 0;
        self.remaining = count;
        self.descriptor = offset;
        self.end = offset;
        if count == 0 {
            self.len = 0;
        }
        true
    }

    /// The next whole frame of the current aggregate, if any.
    pub fn next(&mut self) -> Option<&[u8]> {
        while self.remaining > 0 {
            let d = self.descriptor;
            let status = u32::from_le_bytes([self.data[d], self.data[d + 1], self.data[d + 2], self.data[d + 3]]);
            self.descriptor += 4;
            self.remaining -= 1;
            let size = ((status >> 16) & 0x1fff) as usize;
            let start = self.position;
            self.position += (size + 7) & !7;
            if self.remaining == 0 {
                // The buffer is reused by the next push; the slice below
                // is read before that.
                self.len = 0;
            }
            if (14..=2048).contains(&size) && status & 0xe000_0000 == 0 && start + size <= self.end {
                return Some(&self.data[start..start + size]);
            }
            self.counts.skipped = self.counts.skipped.wrapping_add(1);
        }
        None
    }
}

/// Receive-side counters, for the run's report.
#[derive(Clone, Copy, Default, Debug)]
pub struct RxCounts {
    pub transfers: u32,
    pub frames: u32,
    pub naks: u32,
    pub errors: u32,
    pub stalls_cleared: u32,
}

/// The adapter: its endpoints, toggles, link and receive parser.
#[cfg(not(feature = "axge-only"))] pub struct Adapter {
    pub addr: u8,
    pub mac: [u8; 6],
    pub name: &'static str,
    ep0: Endpoint,
    rx: Endpoint,
    tx: Endpoint,
    rx_pid: Pid,
    tx_pid: Pid,
    pub link: Link,
    next_link_poll: u64,
    unpacker: Unpacker,
    chunk: [u8; crate::dwc2::MAX_TRANSFER],
    tx_buf: [u8; 2048 + 8],
    /// A bulk IN is armed on the controller's channel 1.
    armed: bool,
    pub rx_counts: RxCounts,
    pub tx_frames: u32,
    pub tx_errors: u32,
}

#[cfg(not(feature = "axge-only"))] impl Adapter {
    /// Bring up the adapter `dev` with configuration `cfg`. `serial` is the
    /// Pi's (for a derived address); `buf` the aggregate buffer, given
    /// back with the error if the adapter does not start.
    pub fn attach(
        bus: &mut Bus,
        dev: &Device,
        cfg: &[u8],
        serial: u64,
        buf: &'static mut [u8; MAX_AGGREGATE],
    ) -> Result<Adapter, (Error, &'static mut [u8; MAX_AGGREGATE])> {
        let Some(name) = claims(dev.vendor, dev.product) else { return Err((Error::NoDevice, buf)) };
        let Some((bin, bout)) = eth::bulk_endpoints(cfg) else { return Err((Error::Stall, buf)) };
        let compatibility = name == "AX88179" && dev.revision >= 0x0200;
        let (mac, derived) = match initialize(&mut DeviceControl { bus, ep0: dev.ep0 }, compatibility, serial, dev.addr) {
            Ok(m) => m,
            Err(e) => return Err((e, buf)),
        };
        let ep = |(num, mps)| Endpoint { addr: dev.addr, num, ty: EpType::Bulk, mps, speed: dev.speed, split: dev.split };
        bcm2710::uart::print_line(format_args!(
            "usb: {name} ready, PHY 0x03, station address {:02x}:{:02x}:{:02x}:{:02x}:{:02x}:{:02x}{}",
            mac[0], mac[1], mac[2], mac[3], mac[4], mac[5],
            if derived { " (derived from the Pi's serial: the adapter has none)" } else { "" }
        ));
        Ok(Adapter {
            addr: dev.addr,
            mac,
            name,
            ep0: dev.ep0,
            rx: ep(bin),
            tx: ep(bout),
            rx_pid: Pid::Data0,
            tx_pid: Pid::Data0,
            link: Link::Unknown,
            next_link_poll: 0,
            unpacker: Unpacker::new(buf),
            chunk: [0; crate::dwc2::MAX_TRANSFER],
            tx_buf: [0; 2048 + 8],
            armed: false,
            rx_counts: RxCounts::default(),
            tx_frames: 0,
            tx_errors: 0,
        })
    }

    /// Give back the aggregate buffer when the adapter goes, and stop its
    /// armed receive.
    pub fn detach(mut self, bus: &mut Bus) -> &'static mut [u8; MAX_AGGREGATE] {
        if self.armed {
            bus.hc.in_cancel();
            self.armed = false;
        }
        self.unpacker.data
    }

    pub fn link_up(&self) -> bool {
        matches!(self.link, Link::Up { .. })
    }

    /// Read the PHY once a second, independently of traffic: a cable
    /// plugged in after start-up has to set the medium. Whether the link
    /// changed.
    pub fn poll_link(&mut self, bus: &mut Bus, now_us: u64) -> bool {
        if now_us < self.next_link_poll {
            return false;
        }
        self.next_link_poll = now_us + 1_000_000;
        // Control transfers go on channel 0 beside the armed bulk IN on
        // channel 1, as in the sibling kernel.
        let before = self.link;
        self.link = poll_link(&mut DeviceControl { bus, ep0: self.ep0 }, self.link).unwrap_or(Link::Unknown);
        self.link != before
    }

    /// Send one Ethernet frame; whether it went.
    pub fn send(&mut self, bus: &mut Bus, frame: &[u8]) -> bool {
        if !self.link_up() || frame.len() > 2048 {
            return false;
        }
        let n = wrap(frame, &mut self.tx_buf);
        let ok = match bus.hc.transfer(&self.tx, false, self.tx_pid, &mut self.tx_buf[..n]) {
            Ok((_, next)) => {
                self.tx_pid = next;
                // A frame that fills its last packet exactly needs a
                // zero-length packet to end it.
                if n.is_multiple_of(self.tx.mps as usize) {
                    match bus.hc.transfer(&self.tx, false, self.tx_pid, &mut []) {
                        Ok((_, next)) => {
                            self.tx_pid = next;
                            true
                        }
                        Err(_) => false,
                    }
                } else {
                    true
                }
            }
            Err(_) => false,
        };
        if ok {
            self.tx_frames = self.tx_frames.wrapping_add(1);
        } else {
            self.tx_errors = self.tx_errors.wrapping_add(1);
        }
        ok
    }

    /// The next received frame, if one is waiting: copied into `out`, its
    /// length returned. With no cable there is nothing to receive and the
    /// bulk IN is not armed (the sibling kernel found a cableless AX88179 polled
    /// every 2 ms cost half a core in NAK timeouts).
    pub fn recv(&mut self, bus: &mut Bus, out: &mut [u8]) -> Option<usize> {
        if !self.link_up() {
            return None;
        }
        // A frame left over from the last aggregate first.
        if let Some(f) = self.unpacker.next() {
            return copy_frame(f, out, &mut self.rx_counts);
        }
        let t = if self.rx.split.is_none() {
            if !self.armed {
                bus.hc.in_start(&self.rx, self.rx_pid, self.chunk.len());
                self.armed = true;
            }
            let t = bus.hc.in_poll(&mut self.chunk)?;
            self.armed = false;
            t
        } else {
            // Behind a transaction translator each packet is driven from
            // here, so that rare case keeps the synchronous transfer.
            bus.hc.transfer_in(&self.rx, self.rx_pid, &mut self.chunk)
        };
        let t = match t {
            Ok(t) => t,
            Err(e) => {
                // A NAK or a timeout with nothing received loses nothing:
                // the adapter has no more yet. Only a transfer error loses
                // data mid-stream. A STALL stays until the host clears it
                // (FreeBSD's usbd_xfer_set_stall), which also resets the
                // toggle.
                match e {
                    Error::Nak | Error::Timeout => self.rx_counts.naks = self.rx_counts.naks.wrapping_add(1),
                    _ => self.rx_counts.errors = self.rx_counts.errors.wrapping_add(1),
                }
                if e == Error::Stall && bus.clear_halt(&self.ep0, &self.rx, true).is_ok() {
                    self.rx_pid = Pid::Data0;
                    self.rx_counts.stalls_cleared = self.rx_counts.stalls_cleared.wrapping_add(1);
                }
                if !matches!(e, Error::Nak | Error::Timeout) {
                    self.unpacker.interrupted();
                }
                return None;
            }
        };
        self.rx_pid = t.next;
        self.rx_counts.transfers = self.rx_counts.transfers.wrapping_add(1);
        self.unpacker.push(&self.chunk[..t.n], t.short);
        // Listen again at once, with the toggle this transfer left, so the
        // adapter can send while this frame is handled.
        if self.rx.split.is_none() {
            bus.hc.in_start(&self.rx, self.rx_pid, self.chunk.len());
            self.armed = true;
        }
        let f = self.unpacker.next()?;
        copy_frame(f, out, &mut self.rx_counts)
    }

    pub fn unpacker_counts(&self) -> Counts {
        self.unpacker.counts
    }
}

#[cfg(not(feature = "axge-only"))] fn copy_frame(f: &[u8], out: &mut [u8], c: &mut RxCounts) -> Option<usize> {
    if f.len() > out.len() {
        return None;
    }
    out[..f.len()].copy_from_slice(f);
    c.frames = c.frames.wrapping_add(1);
    Some(f.len())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn buf() -> &'static mut [u8; MAX_AGGREGATE] {
        Box::leak(Box::new([0; MAX_AGGREGATE]))
    }

    /// An aggregate of `frames`: payloads padded to 8, descriptors, trailer.
    fn aggregate(frames: &[&[u8]]) -> Vec<u8> {
        let mut a = Vec::new();
        for f in frames {
            a.extend_from_slice(f);
            while a.len() % 8 != 0 {
                a.push(0);
            }
        }
        let offset = a.len();
        for f in frames {
            a.extend_from_slice(&((f.len() as u32) << 16).to_le_bytes());
        }
        if frames.len().is_multiple_of(2) && !frames.is_empty() {
            // even count: descriptors end four bytes before the trailer
            a.extend_from_slice(&[0; 4]);
        }
        a.extend_from_slice(&(frames.len() as u16).to_le_bytes());
        a.extend_from_slice(&(offset as u16).to_le_bytes());
        a
    }

    #[test]
    fn frames_come_out_of_an_aggregate_in_order() {
        let (f1, f2) = ([1u8; 60], [2u8; 100]);
        let a = aggregate(&[&f1, &f2]);
        let mut u = Unpacker::new(buf());
        u.push(&a, true);
        assert_eq!(u.next(), Some(&f1[..]));
        assert_eq!(u.next(), Some(&f2[..]));
        assert_eq!(u.next(), None);
        assert_eq!(u.counts.aggregates, 1);
    }

    #[test]
    fn an_aggregate_across_transfers_is_assembled() {
        let big = [7u8; 1500];
        let frames: Vec<&[u8]> = (0..5).map(|_| &big[..]).collect();
        let a = aggregate(&frames);
        let mut u = Unpacker::new(buf());
        let (first, rest) = a.split_at(4096);
        u.push(first, false);
        assert_eq!(u.next(), None);
        u.push(rest, true);
        let mut n = 0;
        while let Some(f) = u.next() {
            assert_eq!(f.len(), 1500);
            n += 1;
        }
        assert_eq!(n, 5);
    }

    #[test]
    fn a_broken_unit_is_rejected_and_an_interrupted_one_resyncs() {
        let mut u = Unpacker::new(buf());
        u.push(&[0xff; 64], true);
        assert_eq!(u.next(), None);
        assert_eq!(u.counts.rejected, 1);
        // Lost bytes mid-aggregate: everything to the next boundary goes.
        let f = [3u8; 80];
        let a = aggregate(&[&f]);
        u.push(&a[..32], false);
        u.interrupted();
        u.push(&a[32..], true);
        assert_eq!(u.next(), None);
        u.push(&a, true);
        assert_eq!(u.next(), Some(&f[..]));
    }

    #[test]
    fn a_frame_is_wrapped_with_its_length_and_no_checksum_insertion() {
        let mut out = [0u8; 100];
        let n = wrap(&[9; 60], &mut out);
        assert_eq!(n, 68);
        assert_eq!(&out[..8], &[60, 0, 0, 0x80, 0, 0, 0, 0]);
    }
}

#[cfg(feature = "axge-async")]
impl Unpacker {
    pub fn into_buffer(self) -> &'static mut [u8; MAX_AGGREGATE] { self.data }
}
