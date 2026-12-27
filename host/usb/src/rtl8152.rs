//! RTL8152/RTL8152B USB Ethernet (10/100), based on FreeBSD if_ure.c and
//! if_urereg.h (Kevin Lo, BSD-2-Clause), with device identities, the RMS
//! limit and the link-up re-enable taken from OpenBSD if_ure.c (Kevin Lo,
//! Jonathon Fletcher, BSD-2-Clause). No Linux sources consulted.
//! Register protocol, bring-up order and packet layouts follow those
//! references; the bounded stream unpacker is local Rust.
//! Full terms and reference hashes: LICENSES/RTL8152-BSD-2-Clause.txt.
//!
//! Only the RTL8152 family (chip versions 0x4c00 and 0x4c10). The RTL8153
//! and RTL8156 share the register access and packet formats, but their
//! bring-up (autoload wait, U1/U2, PHY patching, early RX sizing) is a
//! different and much longer sequence: they fail closed here rather than
//! running a sequence written for another chip.

/*
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2015-2016 Kevin Lo <kevlo@FreeBSD.org>
 * Copyright (c) 2015, 2016, 2019 Kevin Lo <kevlo@openbsd.org>
 * Copyright (c) 2020 Jonathon Fletcher <jonathon.fletcher@gmail.com>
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

use crate::{
    Error,
    eth::{self, Link, Usb, read, write},
};

/// The supplied reference has no rebadge ID table. Only the native 8152
/// identity is claimed; TCR1 must still identify the 8152 family.
pub fn claims(vendor: u16, product: u16) -> bool {
    (vendor, product) == (0x0bda, 0x8152)
}

/// Every register access is this vendor request; wValue is the address
/// and wIndex selects the block (PLA = MAC, USB = bus side) plus, for
/// writes, which bytes of the 32-bit word to change.
const REQUEST: u8 = 5;
pub const PLA: u16 = 0x0100;
pub const USB: u16 = 0x0000;

// PLA (MAC) registers.
const IDR: u16 = 0xc000;
const RCR: u16 = 0xc010;
const RMS: u16 = 0xc016;
const RXFIFO_CTRL0: u16 = 0xc0a0;
const RXFIFO_CTRL1: u16 = 0xc0a4;
const RXFIFO_CTRL2: u16 = 0xc0a8;
const FMC: u16 = 0xc0b4;
const TEREDO_CFG: u16 = 0xc0bc;
const MAR0: u16 = 0xcd00;
const MAR4: u16 = 0xcd04;
const TEREDO_TIMER: u16 = 0xd2cc;
const REALWOW_TIMER: u16 = 0xd2e8;
const LED_FEATURE: u16 = 0xdd92;
const GPHY_INTR_IMR: u16 = 0xe022;
const MAC_PWR_CTRL: u16 = 0xe0c0;
const WDT6_CTRL: u16 = 0xe428;
const TCR0: u16 = 0xe610;
const TCR1: u16 = 0xe612;
const TXFIFO_CTRL: u16 = 0xe618;
const CR: u16 = 0xe813;
const CRWECR: u16 = 0xe81c;
const PHY_PWR: u16 = 0xe84c;
const OOB_CTRL: u16 = 0xe84f;
const CPCR: u16 = 0xe854;
const MISC_1: u16 = 0xe85a;
const OCP_GPHY_BASE: u16 = 0xe86c;
const SFF_STS_7: u16 = 0xe8de;

// USB-side registers.
const USB_CTRL: u16 = 0xd406;
const TX_AGG: u16 = 0xd40a;
const RX_BUF_TH: u16 = 0xd40c;
const PM_CTRL_STATUS: u16 = 0xd432;
const TX_DMA: u16 = 0xd434;
const UPS_CTRL: u16 = 0xd800;

// PHY (OCP) registers; clause 22 registers are mapped at MII_BASE + 2 * n.
const OCP_ALDPS_CONFIG: u16 = 0x2010;
const OCP_MII_BASE: u16 = 0xa400;

const CR_RST: u8 = 0x10;
const CR_RE: u8 = 0x08;
const CR_TE: u8 = 0x04;
const RXDY_GATED_EN: u16 = 0x0008;
const LINK_LIST_READY: u8 = 0x02;

/// RX header: length (with CRC) in the low 15 bits of the first word,
/// then checksum/VLAN/reserved words this driver does not use.
pub const RX_HEADER: usize = 24;
/// TX header: length plus first/last segment flags, then a zero offload
/// word: smoltcp computes checksums itself.
pub const TX_HEADER: usize = 8;

fn read4(io: &mut impl Usb, mcu: u16, reg: u16) -> Result<u32, Error> {
    let mut data = [0; 4];
    read(io, REQUEST, reg & !3, mcu, &mut data)?;
    Ok(u32::from_le_bytes(data))
}

fn read2(io: &mut impl Usb, mcu: u16, reg: u16) -> Result<u16, Error> {
    Ok((read4(io, mcu, reg)? >> ((reg & 2) * 8)) as u16)
}

fn read1(io: &mut impl Usb, mcu: u16, reg: u16) -> Result<u8, Error> {
    Ok((read4(io, mcu, reg)? >> ((reg & 3) * 8)) as u8)
}

/// Writes are always a whole aligned word with byte enables, so a 16-bit
/// write to an odd half never disturbs its neighbour.
fn write_word(
    io: &mut impl Usb,
    mcu: u16,
    reg: u16,
    enables: u16,
    value: u32,
) -> Result<(), Error> {
    write(
        io,
        REQUEST,
        reg & !3,
        mcu | enables,
        &mut value.to_le_bytes(),
    )
}

fn write1(io: &mut impl Usb, mcu: u16, reg: u16, value: u8) -> Result<(), Error> {
    let shift = reg & 3;
    write_word(io, mcu, reg, 0x11 << shift, (value as u32) << (shift * 8))
}

fn write2(io: &mut impl Usb, mcu: u16, reg: u16, value: u16) -> Result<(), Error> {
    let shift = reg & 2;
    write_word(io, mcu, reg, 0x33 << shift, (value as u32) << (shift * 8))
}

fn write4(io: &mut impl Usb, mcu: u16, reg: u16, value: u32) -> Result<(), Error> {
    write_word(io, mcu, reg, 0xff, value)
}

fn modify1(io: &mut impl Usb, mcu: u16, reg: u16, clear: u8, set: u8) -> Result<(), Error> {
    let v = read1(io, mcu, reg)?;
    write1(io, mcu, reg, (v & !clear) | set)
}

fn modify2(io: &mut impl Usb, mcu: u16, reg: u16, clear: u16, set: u16) -> Result<(), Error> {
    let v = read2(io, mcu, reg)?;
    write2(io, mcu, reg, (v & !clear) | set)
}

fn modify4(io: &mut impl Usb, mcu: u16, reg: u16, clear: u32, set: u32) -> Result<(), Error> {
    let v = read4(io, mcu, reg)?;
    write4(io, mcu, reg, (v & !clear) | set)
}

/// PHY registers sit behind a 4 KB window in PLA space at 0xb000. The
/// window base is written before every access, as both references do.
/// Caching it would save one transfer per access, but nothing here is hot:
/// the link is polled once a second.
pub fn ocp(io: &mut impl Usb, addr: u16, value: Option<u16>) -> Result<u16, Error> {
    write2(io, PLA, OCP_GPHY_BASE, addr & 0xf000)?;
    let reg = (addr & 0x0fff) | 0xb000;
    match value {
        Some(v) => write2(io, PLA, reg, v).map(|_| v),
        None => read2(io, PLA, reg),
    }
}

pub(crate) fn mii(io: &mut impl Usb, reg: u16, value: Option<u16>) -> Result<u16, Error> {
    ocp(io, OCP_MII_BASE + reg * 2, value)
}

/// Same reference bring-up, divided at waits so core 3 never spins.
/// A stage is replayed until all its controls complete. State advances
/// only after success, keeping the replay log bounded even for 1000 polls.
pub(crate) struct Initializer {
    stage: u8,
    tries: u16,
    pub version: u16,
    pub derived_mac: bool,
    mac: [u8; 6],
    full_speed: bool,
}
impl Initializer {
    pub fn new(full_speed: bool) -> Self {
        Self {
            stage: 0,
            tries: 0,
            version: 0,
            derived_mac: false,
            mac: [0; 6],
            full_speed,
        }
    }
    pub fn step(
        &mut self,
        io: &mut impl Usb,
        serial: u64,
        index: u8,
    ) -> Result<Option<[u8; 6]>, Error> {
        let mut ready = true;
        let mut limit = 1;
        match self.stage {
            0 => {
                self.version = read2(io, PLA, TCR1)? & 0x7cf0;
                if !matches!(self.version, 0x4c00 | 0x4c10) {
                    return Err(Error::NoDevice);
                }
            }
            1 | 4 => {
                ocp(io, OCP_ALDPS_CONFIG, Some(0x0310))?;
            }
            2 | 5 => {
                // ALDPS is best effort, exactly as in the reference.
                io.sleep_us(1_000);
                ready = ocp(io, 0xe000, None)? & 0x0100 != 0;
                limit = 20;
            }
            3 => {
                if self.version == 0x4c00 {
                    modify2(io, PLA, LED_FEATURE, 0x0700, 0)?;
                }
                modify2(io, USB, UPS_CTRL, 0x0100, 0)?;
                modify2(io, USB, PM_CTRL_STATUS, 0x0001, 0)?;
                modify2(io, PLA, PHY_PWR, 0, 0x0080 | 0x0040)?;
                modify4(io, PLA, MAC_PWR_CTRL, 0x0f0f_0f0f, 0x0701_0f07 | 0x4000)?;
                write2(io, PLA, GPHY_INTR_IMR, 0x000f)?;
                // Aggregation on, RX_ZERO_EN off: 8-aligned records can
                // continue across a transfer that ends without a ZLP.
                modify2(io, USB, USB_CTRL, 0x0010 | 0x0080, 0)?;
            }
            6 => {
                modify2(io, PLA, MISC_1, 0, RXDY_GATED_EN)?;
                modify2(io, PLA, TEREDO_CFG, 0x8000 | 0x00fe | 0x0001, 0)?;
                write2(io, PLA, WDT6_CTRL, 0x0010)?;
                write2(io, PLA, REALWOW_TIMER, 0)?;
                write4(io, PLA, TEREDO_TIMER, 0)?;
                modify4(io, PLA, RCR, 0x0f, 0)?;
                write1(io, PLA, CR, CR_RST)?;
            }
            7 | 13 => {
                if self.tries != 0 {
                    io.sleep_us(10_000);
                }
                ready = read1(io, PLA, CR)? & CR_RST == 0;
                limit = 100;
            }
            8 => {
                write1(io, PLA, CR, 0)?;
                modify1(io, PLA, OOB_CTRL, 0x80, 0)?;
                modify2(io, PLA, SFF_STS_7, 0x4000, 0)?;
            }
            9 | 11 => {
                if self.tries != 0 {
                    io.sleep_us(1_000);
                }
                ready = read1(io, PLA, OOB_CTRL)? & LINK_LIST_READY != 0;
                limit = 1000;
            }
            10 => {
                modify2(io, PLA, SFF_STS_7, 0, 0x8000)?;
            }
            12 => {
                modify2(io, PLA, CPCR, 0x0040, 0)?;
                modify2(io, PLA, TCR0, 0, 0x0080)?;
                write4(io, PLA, RXFIFO_CTRL0, 0x0008_0002)?;
                let (fifo1, fifo2) = if self.full_speed {
                    (0x60, 0x78)
                } else {
                    (0x38, 0x48)
                };
                write4(io, PLA, RXFIFO_CTRL1, fifo1)?;
                write4(io, PLA, RXFIFO_CTRL2, fifo2)?;
                write4(io, PLA, TXFIFO_CTRL, 0x0040_0008)?;
                write1(io, USB, TX_AGG, 3)?;
                write4(io, USB, RX_BUF_TH, 0x7a12_0180)?;
                write4(io, USB, TX_DMA, 0x0000_0101)?;
                let mut id = [0; 8];
                read(io, REQUEST, IDR, PLA, &mut id)?;
                let mac = id[..6].try_into().unwrap();
                self.derived_mac = eth::needs_derived_mac(&mac);
                self.mac = if self.derived_mac {
                    eth::derive_mac(serial, index)
                } else {
                    mac
                };
                write1(io, PLA, CR, CR_RST)?;
            }
            14 => {
                write2(io, PLA, RMS, 1518 + 4)?;
                enable(io, &self.mac)?;
                let rcr = read4(io, PLA, RCR)?;
                write4(io, PLA, MAR0, 0xffff_ffff)?;
                write4(io, PLA, MAR4, 0xffff_ffff)?;
                write4(io, PLA, RCR, (rcr & !0x01) | 0x02 | 0x04 | 0x08)?;
                mii(io, 0, Some(0x8000))?;
            }
            15 => {
                io.sleep_us(10_000);
                ready = mii(io, 0, None)? & 0x8000 == 0;
                limit = 100;
            }
            16 => {
                mii(io, 4, Some(0x05e1))?;
                mii(io, 0, Some(0x1200))?;
                return Ok(Some(self.mac));
            }
            _ => unreachable!(),
        }
        self.tries += 1;
        if ready || (matches!(self.stage, 2 | 5) && self.tries == limit) {
            self.stage += 1;
            self.tries = 0;
        } else if self.tries == limit {
            return Err(Error::Timeout);
        }
        Ok(None)
    }
}

/// Station address, filter reset, then receiver and transmitter on.
/// OpenBSD repeats this whenever the link comes up, because the chip
/// resets these settings on a link change; FreeBSD does it once.
fn enable(io: &mut impl Usb, mac: &[u8; 6]) -> Result<(), Error> {
    write1(io, PLA, CRWECR, 0xc0)?; // config writes on
    let mut id = [mac[0], mac[1], mac[2], mac[3], mac[4], mac[5], 0, 0];
    write(io, REQUEST, IDR, PLA | 0x3f, &mut id)?; // six byte enables
    write1(io, PLA, CRWECR, 0)?;
    modify2(io, PLA, FMC, 0x0001, 0)?;
    modify2(io, PLA, FMC, 0, 0x0001)?;
    modify1(io, PLA, CR, 0, CR_RE | CR_TE)?;
    modify2(io, PLA, MISC_1, RXDY_GATED_EN, 0)
}

/// The MAC follows the PHY's negotiated speed and duplex by itself; the
/// only per-link work is OpenBSD's re-enable when the link comes up.
pub fn poll_link(io: &mut impl Usb, mac: &[u8; 6], previous: Link) -> Result<Link, Error> {
    let link = eth::phy_link(|r| mii(io, r, None), false)?;
    if link != previous && matches!(link, Link::Up { .. }) {
        enable(io, mac)?;
    }
    Ok(link)
}

/// One frame per transfer, no checksum offload. The transport sends a
/// terminating ZLP when header plus frame fills its last USB packet.
pub fn wrap(frame: &[u8], out: &mut [u8]) -> usize {
    let n = TX_HEADER + frame.len();
    out[..4].copy_from_slice(&(frame.len() as u32 | 0xc000_0000).to_le_bytes());
    out[4..8].fill(0);
    out[8..n].copy_from_slice(frame);
    n
}

const MIN_LEN: usize = 14 + 4;
const MAX_LEN: usize = 2048 + 4;
pub const MAX_AGGREGATE: usize = crate::axge::MAX_AGGREGATE;
const MAX_PENDING: usize = 16384;

/// The reference's stream parser, with fixed storage instead of Vec.
/// Records have a 24-byte header, CRC-inclusive length, and 8-byte padding.
/// A short transfer can end the last record without its final padding.
pub struct Unpacker {
    data: &'static mut [u8; MAX_AGGREGATE],
    len: usize,
    position: usize,
    ended: bool,
    discarding: bool,
}
impl Unpacker {
    pub fn new(data: &'static mut [u8; MAX_AGGREGATE]) -> Self {
        Self {
            data,
            len: 0,
            position: 0,
            ended: false,
            discarding: false,
        }
    }
    pub fn into_buffer(self) -> &'static mut [u8; MAX_AGGREGATE] {
        self.data
    }
    pub fn reset(&mut self) {
        self.len = 0;
        self.position = 0;
        self.ended = false;
        self.discarding = true;
    }
    pub fn push(&mut self, bytes: &[u8], complete: bool) {
        if self.ended {
            self.len = 0;
            self.position = 0;
            self.ended = false;
        }
        if self.discarding {
            self.discarding = !complete;
            return;
        }
        self.data.copy_within(self.position..self.len, 0);
        self.len -= self.position;
        self.position = 0;
        if self.len + bytes.len() > MAX_PENDING {
            self.reset();
            self.discarding = !complete;
            return;
        }
        self.data[self.len..self.len + bytes.len()].copy_from_slice(bytes);
        self.len += bytes.len();
        self.ended = complete;
    }
    pub fn next(&mut self) -> Option<&[u8]> {
        let available = self.len - self.position;
        if available >= RX_HEADER {
            let p = self.position;
            let header = u32::from_le_bytes(self.data[p..p + 4].try_into().unwrap());
            let len = (header & 0x7fff) as usize;
            if !(MIN_LEN..=MAX_LEN).contains(&len) {
                let ended = self.ended;
                self.reset();
                self.discarding = !ended;
                return None;
            }
            let padded = RX_HEADER + len.next_multiple_of(8);
            if available >= RX_HEADER + len && (available >= padded || self.ended) {
                self.position += padded.min(available);
                return Some(&self.data[p + RX_HEADER..p + RX_HEADER + len - 4]);
            }
        }
        if self.ended {
            self.len = 0;
            self.position = 0;
            self.ended = false;
        }
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    extern crate std;
    use std::{boxed::Box, vec, vec::Vec};
    fn record(frame: &[u8], padded: bool) -> Vec<u8> {
        let mut b = vec![0; RX_HEADER];
        b[..4].copy_from_slice(&((frame.len() + 4) as u32).to_le_bytes());
        b.extend(frame);
        b.extend([0xde, 0xad, 0xbe, 0xef]);
        if padded {
            b.resize(RX_HEADER + (frame.len() + 4).next_multiple_of(8), 0);
        }
        b
    }
    fn parser() -> Unpacker {
        Unpacker::new(Box::leak(Box::new([0; MAX_AGGREGATE])))
    }
    #[test]
    fn every_header_payload_crc_and_padding_split_preserves_the_frame() {
        let frame = vec![0x42; 61];
        let mut u = parser();
        for padded in [false, true] {
            let bytes = record(&frame, padded);
            for split in 0..bytes.len() {
                u.push(&bytes[..split], false);
                assert!(u.next().is_none(), "incomplete record at {split}");
                u.push(&bytes[split..], true);
                assert_eq!(u.next(), Some(frame.as_slice()));
                assert_eq!(u.next(), None);
            }
        }
    }
    #[test]
    fn several_packets_cross_a_full_transfer_and_consumed_prefix_is_compacted() {
        let frames = [vec![1; 1514], vec![2; 1514], vec![3; 1514], vec![4; 60]];
        let bytes: Vec<_> = frames.iter().flat_map(|f| record(f, true)).collect();
        let mut u = parser();
        u.push(&bytes[..4096], false);
        assert_eq!(u.next(), Some(frames[0].as_slice()));
        assert_eq!(u.next(), Some(frames[1].as_slice()));
        assert!(u.next().is_none());
        u.push(&bytes[4096..], true);
        assert_eq!(u.next(), Some(frames[2].as_slice()));
        assert_eq!(u.next(), Some(frames[3].as_slice()));
        assert!(u.next().is_none());
        // Exact packet-sized aggregates can continue without a short/ZLP.
        let bytes = record(&[0x55; 60], true);
        u.push(&bytes, false);
        assert_eq!(u.next(), Some(&[0x55; 60][..]));
        assert!(u.next().is_none());
        u.push(&bytes, true);
        assert_eq!(u.next(), Some(&[0x55; 60][..]));
    }
    #[test]
    fn malformed_truncated_and_overflowed_streams_recover_at_a_short_packet() {
        let good = record(&[0x42; 60], true);
        let mut u = parser();
        for length in [0, 17, 2053, 0x7fff] {
            let mut bad = [0; RX_HEADER];
            bad[..4].copy_from_slice(&(length as u32).to_le_bytes());
            u.push(&bad, false);
            assert!(u.next().is_none());
            u.push(&good, false); // not a known boundary: discard
            assert!(u.next().is_none());
            u.push(&[], true);
            u.push(&good, true);
            assert_eq!(u.next(), Some(&[0x42; 60][..]));
            assert!(u.next().is_none());
        }
        u.push(&good[..30], true); // short transfer truncated the frame
        assert!(u.next().is_none());
        u.push(&good, true);
        assert!(u.next().is_some());
        assert!(u.next().is_none());
        u.push(&vec![0; MAX_PENDING + 1], false);
        u.push(&good, true); // end the discarded aggregate
        assert!(u.next().is_none());
        u.push(&good, true);
        assert!(u.next().is_some());
    }
}
