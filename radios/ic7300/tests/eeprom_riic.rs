//! The settings EEPROM end to end: the IC-7300 firmware's RIIC2 driver,
//! replayed handler by handler, against `eeprom::Eeprom` through
//! `rza1::riic`.
//!
//! The driver is v1.42's (0x2001d9bc-0x2001de08): a state machine run
//! entirely from RIIC2's interrupts, with the calling task waiting for
//! state 0. Its set-up and its reads are as QEMU traced them at boot (278
//! transactions of 1 to 33 bytes); its write path, and the NACK handler
//! that polls a busy part, are from the disassembly. The handlers below
//! are those, register access for register access; the "GIC" runs them
//! by ID as their lines rise, edges for TI and RI and levels for the
//! rest, as the manual's interrupt table configures them.

use hv_core::i2c::I2cTarget;
use hv_core::mmio::testkit::{Irqs, Ram};
use hv_core::mmio::{Ctx, Device, Io};
use ic7300::eeprom::{self, Eeprom};
use rza1::riic::{Riic, RiicIrqs};
use std::collections::BTreeSet;

const P0: u32 = 32_000_000;

const CR1: u32 = 0x00;
const CR2: u32 = 0x04;
const MR1: u32 = 0x08;
const MR3: u32 = 0x10;
const IER: u32 = 0x1c;
const SR2: u32 = 0x24;
const SAR0: u32 = 0x28;
const BRL: u32 = 0x34;
const BRH: u32 = 0x38;
const DRT: u32 = 0x3c;
const DRR: u32 = 0x40;

/// An EEPROM that NACKs its address for the first `busy` attempts after
/// each write's stop, as a part in its write cycle does.
struct Busy {
    e: Eeprom,
    busy: u32,
    left: u32,
    nacks: u32,
}

impl I2cTarget for Busy {
    fn start(&mut self, t: u64, addr: u8, read: bool) -> bool {
        if self.left > 0 && addr == eeprom::I2C_ADDR {
            self.left -= 1;
            self.nacks += 1;
            return false;
        }
        self.e.start(t, addr, read)
    }
    fn write(&mut self, b: u8) -> bool {
        self.e.write(b)
    }
    fn read(&mut self, ack: bool) -> u8 {
        self.e.read(ack)
    }
    fn stop(&mut self, t: u64) {
        if self.e.take_dirty() {
            self.left = self.busy;
        }
        self.e.stop(t);
    }
}

/// The driver's state (0x2039e5a4): state, read flag, word address,
/// count, index, data to write, the address-low-sent flag (+44).
#[derive(Default)]
struct Drv {
    state: u8,
    rw: bool,
    addr: u16,
    count: usize,
    idx: usize,
    data: Vec<u8>,
    buf: Vec<u8>,
    lo_sent: bool,
}

struct Board {
    riic: Riic,
    dev: Busy,
    irqs: Irqs,
    pending: BTreeSet<u32>,
    now: u64,
    d: Drv,
    ids: RiicIrqs,
    /// ISRs run, by GIC ID.
    taken: Vec<u32>,
}

impl Board {
    fn new(image: &[u8], busy: u32) -> Board {
        let e = eeprom::eeprom(image);
        Board {
            riic: Riic::new(eeprom::RIIC_CHANNEL, P0),
            dev: Busy { e, busy, left: 0, nacks: 0 },
            irqs: Irqs::default(),
            pending: BTreeSet::new(),
            now: 0,
            d: Drv::default(),
            ids: RiicIrqs::channel(eeprom::RIIC_CHANNEL),
            taken: vec![],
        }
    }

    fn rd(&mut self, off: u32) -> u8 {
        let c = Ctx { now_ns: self.now };
        let v = self.riic.port(&mut self.dev).read(&c, off, 1) as u8;
        self.sync();
        v
    }

    fn wr(&mut self, off: u32, v: u8) {
        let c = Ctx { now_ns: self.now };
        self.riic.port(&mut self.dev).write(&c, off, 1, v as u32);
        self.sync();
    }

    fn sync(&mut self) {
        let c = Ctx { now_ns: self.now };
        let mut ram = Ram::new(0, 4);
        let mut io = Io { irq: &mut self.irqs, mem: &mut ram };
        self.riic.port(&mut self.dev).update(&c, &mut io);
        self.pending.extend(self.irqs.pulses.drain(..));
    }

    /// `ldrb; and #~bit; strb` on ICSR2, as every handler clears its flag.
    fn clear(&mut self, bit: u8) {
        let v = self.rd(SR2);
        self.wr(SR2, v & !bit);
    }

    /// The set-up, as traced.
    fn init(&mut self) {
        for (o, v) in [(CR1, 0x4c), (CR1, 0xcc), (SAR0, 0xa0), (MR1, 0x10), (BRL, 0xf7), (BRH, 0xf2), (MR3, 0x10), (CR1, 0x80)] {
            self.wr(o, v);
        }
    }

    /// STI, 0x2001d9bc.
    fn sti(&mut self) {
        self.clear(0x04);
        if self.d.state == 1 || !self.d.rw {
            self.wr(IER, 0x90);
            self.wr(DRT, 0xa0);
            self.d.state = 2;
        } else {
            self.wr(IER, 0x30);
            self.wr(DRT, 0xa1);
        }
    }

    /// TI, 0x2001da80.
    fn ti(&mut self) {
        match self.d.state {
            2 => {
                self.wr(DRT, (self.d.addr >> 8) as u8);
                self.d.state = 3;
                self.d.lo_sent = false;
            }
            3 if !self.d.lo_sent => {
                self.d.lo_sent = true;
                self.wr(DRT, self.d.addr as u8);
                if self.d.rw {
                    self.wr(IER, 0x50);
                } else {
                    self.d.state = 5;
                }
            }
            5 if !self.d.rw && self.d.idx < self.d.count => {
                let b = self.d.data[self.d.idx];
                self.wr(DRT, b);
                self.d.idx += 1;
                if self.d.idx == self.d.count {
                    self.wr(IER, 0x50);
                }
            }
            _ => {}
        }
    }

    /// TEI, 0x2001db50.
    fn tei(&mut self) {
        self.clear(0x40);
        if self.d.rw {
            if self.d.state == 3 {
                self.wr(IER, 0x14);
                self.d.state = 4;
                self.wr(CR2, 0x04);
            }
        } else if self.d.idx >= self.d.count {
            self.wr(IER, 0x18);
            self.wr(CR2, 0x08);
            self.d.state = 6;
        }
    }

    /// RI, 0x2001dbcc.
    fn ri(&mut self) {
        let rem = self.d.count - self.d.idx;
        if self.d.state != 5 {
            self.rd(DRR);
            self.d.state = 5;
            return;
        }
        let b = match rem {
            1 => {
                self.wr(IER, 0x18);
                self.wr(CR2, 0x08);
                let b = self.rd(DRR);
                self.wr(MR3, 0x10);
                self.d.state = 6;
                b
            }
            2 => {
                self.wr(MR3, 0x58);
                self.rd(DRR)
            }
            3 => {
                self.wr(MR3, 0x50);
                self.rd(DRR)
            }
            _ => self.rd(DRR),
        };
        self.d.buf.push(b);
        self.d.idx += 1;
    }

    /// SPI, 0x2001da20.
    fn spi(&mut self) {
        self.clear(0x08);
        if self.d.state == 4 {
            self.wr(SR2, 0);
            self.wr(IER, 0x14);
            self.wr(CR2, 0x02);
            self.d.state = 1;
        } else {
            self.d.state = 0;
            self.wr(IER, 0x10);
        }
    }

    /// NAKI, 0x2001dc8c.
    fn naki(&mut self) {
        self.clear(0x10);
        self.wr(IER, 0x14);
        self.d.state = 1;
        self.wr(CR2, 0x04);
    }

    /// Take interrupts until none is pending, lowest ID first.
    fn dispatch(&mut self) {
        let ids = self.ids;
        for _ in 0..1000 {
            let edge = [ids.ri, ids.ti].into_iter().filter(|i| self.pending.contains(i));
            let level = [ids.tei, ids.spi, ids.sti, ids.naki].into_iter().filter(|&i| self.irqs.high(i));
            let Some(id) = edge.chain(level).min() else { return };
            self.pending.remove(&id);
            self.taken.push(id);
            match id {
                i if i == ids.sti => self.sti(),
                i if i == ids.ti => self.ti(),
                i if i == ids.tei => self.tei(),
                i if i == ids.ri => self.ri(),
                i if i == ids.spi => self.spi(),
                i if i == ids.naki => self.naki(),
                _ => unreachable!(),
            }
        }
        panic!("an interrupt never cleared");
    }

    /// The calling task's wait: guest time passes until `done`.
    fn wait(&mut self, done: impl Fn(&mut Board) -> bool) {
        for _ in 0..100_000 {
            self.dispatch();
            if done(self) {
                return;
            }
            let t = self.riic.next_event_ns().expect("the driver is stuck");
            self.now = t.max(self.now);
            self.sync();
        }
        panic!("no end");
    }

    fn begin(&mut self, rw: bool, addr: u16, count: usize, data: &[u8]) {
        self.wait(|b| b.rd(CR2) & 0x80 == 0);
        self.d = Drv { state: 1, rw, addr, count, data: data.to_vec(), ..Drv::default() };
        if rw && count == 1 {
            self.wr(MR3, 0x58);
        } else if rw && count == 2 {
            self.wr(MR3, 0x50);
        }
        self.wr(IER, 0x14);
        self.wr(CR2, 0x02);
        self.wait(|b| b.d.state == 0);
        self.rd(SR2);
        self.wr(SR2, 0);
    }

    /// FUN_2001dd58.
    fn read(&mut self, addr: u16, n: usize) -> Vec<u8> {
        self.begin(true, addr, n, &[]);
        std::mem::take(&mut self.d.buf)
    }

    /// FUN_2001dcc4.
    fn write(&mut self, addr: u16, data: &[u8]) {
        self.begin(false, addr, data.len(), data);
    }
}

/// A stand-in image (not Icom's bytes): each byte its address's low byte
/// plus its high byte.
fn image() -> Vec<u8> {
    (0..eeprom::SIZE).map(|i| (i as u8).wrapping_add((i >> 8) as u8)).collect()
}

#[test]
fn firmware_reads_of_every_length_it_uses() {
    let img = image();
    let mut b = Board::new(&img, 0);
    b.init();
    // The lengths QEMU saw at boot: 1, 4, 16, 20, 24, 28, 33.
    for (addr, n) in [(0x3e00, 1), (0x3e80, 16), (0x0123, 33), (0x3ffe, 2), (0x1000, 4), (0x2000, 28)] {
        let t0 = b.now;
        assert_eq!(b.read(addr, n), &img[addr as usize..addr as usize + n], "{n} bytes at {addr:#x}");
        // Address, two address bytes, restart, address, n bytes: nine
        // clocks each, plus a period per condition and hold. 340 kHz.
        let bits = (b.now - t0) / b.riic.bit_ns();
        assert!((9 * (4 + n as u64)..9 * (4 + n as u64) + 8).contains(&bits), "{bits} bit times for {n} bytes");
    }
    let ids = b.ids;
    assert!(b.taken.iter().all(|i| [ids.sti, ids.ti, ids.tei, ids.ri, ids.spi].contains(i)), "no NACK, no arbitration");
}

#[test]
fn firmware_write_then_read_back_with_ack_polling() {
    let mut b = Board::new(&image(), 3);
    b.init();
    let page = [0xde, 0xad, 0xbe, 0xef, 0x01];
    b.write(0x0100, &page);
    assert_eq!(&b.dev.e.contents()[0x100..0x105], &page);
    assert_eq!(b.dev.nacks, 0);
    // The part is busy for three attempts: the NAKI handler restarts
    // until it ACKs, and the read then goes through.
    assert_eq!(b.read(0x00ff, 7), [0xff, 0xde, 0xad, 0xbe, 0xef, 0x01, 0x05 + 0x01]);
    assert_eq!(b.dev.nacks, 3);
    assert_eq!(b.taken.iter().filter(|&&i| i == b.ids.naki).count(), 3);
}

#[test]
fn settings_snapshot_survives_board_reconstruction_byte_for_byte() {
    // Only documented extents from ref/settings-eeprom.md. These patterns
    // are invented test data, not firmware defaults or a memory-channel map.
    let original = image();
    let mut bus = Board::new(&original, 2);
    bus.init();
    let extents = [(0x0040usize, 0x129c), (0x12e0, 0x338), (0x1620, 0x468),
                   (0x1a78, 3), (0x1a7c, 6), (0x3e00, 1)];
    let mut expected = original.clone();
    for (start, len) in extents {
        let end = start + len;
        let mut at = start;
        while at < end {
            let n = (eeprom::PAGE - at % eeprom::PAGE).min(end - at);
            let bytes: Vec<u8> = (at..at + n).map(|i| (i as u8).wrapping_mul(19) ^ 0xa5).collect();
            bus.write(at as u16, &bytes);
            expected[at..at + n].copy_from_slice(&bytes);
            at += n;
        }
    }
    let saved = bus.dev.e.contents().to_vec();
    assert_eq!(saved, expected, "no neighbouring bytes changed at page boundaries");
    let mut radio = ic7300::board::Board::new(&saved, 0, &[]);
    assert_eq!(&radio.parts.eeprom.contents()[..], saved);
    assert!(!radio.parts.eeprom.take_dirty(), "loading a saved part is not a guest write");
    assert_eq!(&saved[0x3ec0..0x3ec0 + 0xb4], &original[0x3ec0..0x3ec0 + 0xb4], "calibration");
    assert_eq!(&saved[0x3e80..0x3e90], &original[0x3e80..0x3e90], "layout signature");
    // Read the saved settings through a fresh controller and part, not
    // through the in-memory expected buffer.
    let mut reboot = Board::new(radio.parts.eeprom.contents(), 0);
    reboot.init();
    for (start, len) in extents {
        for off in (0..len).step_by(33) {
            let n = 33.min(len - off);
            assert_eq!(reboot.read((start + off) as u16, n), saved[start + off..start + off + n]);
        }
    }
}
