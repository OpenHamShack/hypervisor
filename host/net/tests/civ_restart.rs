//! The actual core-0 byte mover, with core 3's real rings and MMIO in
//! place of the guest CPU. No firmware or hardware is needed.
#[allow(dead_code)] // hv's module; each test uses a part of it
#[path = "../../../hv/src/netlink/stream.rs"]
mod stream;

use bcm2710_net::links::Link;
use hv_core::mmio::{Ctx, testkit::Ram};
use rza1::map;
use stream::{Client, Port, Stream};

const OLD_NS: u64 = 600_000_000_000;

impl<const I: usize, const O: usize> Client for Link<I, O> {
    fn read(&self, out: &mut [u8]) -> usize { self.to_radio.pop(out) }
    fn room(&self) -> usize { self.from_radio.free() }
    fn write(&self, data: &[u8]) -> usize { self.from_radio.push(data) }
}

macro_rules! port {
    ($radio:ident) => {
        impl Port for ::$radio::board::Board {
            fn civ_room(&self) -> usize { self.civ_room() }
            fn civ_feed(&mut self, data: &[u8]) -> usize { self.civ_feed(data) }
            fn civ_take(&mut self) -> Option<u8> { self.civ_take() }
        }
    };
}
port!(ic7300);
port!(ic9700);
port!(ic705);

macro_rules! uart_restart {
    ($radio:ident, $mapping:ident, $addr:expr, $echo:expr) => {
        mod $radio {
            use super::*;
            use ::$radio::board::Board;

            struct Rig {
                board: Box<Board>,
                ram: Ram,
                now: u64,
                stream: Stream,
                link: Link<2048, 4096>,
                seen: u32,
            }

            impl Rig {
                fn new(deck: bool) -> Rig {
                    let link = Link::new();
                    link.connected();
                    Rig {
                        board: Box::new(Board::new(&[], 1_763_800_000, &[])),
                        ram: Ram::new(map::RAM_BASE, 0x1000), now: OLD_NS,
                        stream: Stream::new(deck.then_some(&input::deck::$mapping)), link, seen: 0,
                    }
                }
                fn ctx(&self) -> Ctx { Ctx { now_ns: self.now } }
                fn w(&mut self, off: u32, size: u8, v: u32) {
                    self.board.write(&self.ctx(), map::SCIF0_BASE + off, size, v, &mut self.ram).unwrap();
                }
                fn r(&mut self, off: u32, size: u8) -> u32 {
                    self.board.read(&self.ctx(), map::SCIF0_BASE + off, size, &mut self.ram).unwrap().0
                }
                fn uart(&mut self) {
                    self.w(0, 2, 0);
                    self.w(4, 1, 107); // 19200 baud, 8N1
                    self.w(8, 2, 0x30);
                }
                fn network(&mut self) {
                    if self.stream.due(self.now) {
                        self.link.change(&mut self.seen);
                        self.stream.service(&mut *self.board, &self.link, self.now, 0,
                            &mut [0; 4096], &mut |_, _| {});
                    }
                }
                fn run(&mut self, until: u64) {
                    let mut events = 0;
                    while self.now < until {
                        events += 1;
                        assert!(events < 100_000, "a device deadline did not advance");
                        let next = self.board.next_event_ns().unwrap_or(until).min(until).min(self.now + 1_000_000);
                        self.now = next.max(self.now);
                        self.board.run_due(&self.ctx(), &mut self.ram);
                        self.network();
                    }
                }
                fn drain(&mut self) -> Vec<u8> {
                    let mut got = Vec::new();
                    // Act as the guest CPU: consuming a paced byte permits
                    // the next wire character to start. End on a quiet byte
                    // interval rather than assuming the whole frame is queued.
                    loop {
                        if $addr == 0xa2 {
                            self.run(self.now + self.board.soc.dev.scif[0].byte_time_ns());
                        }
                        if self.r(0x1c, 2) & 0x1f == 0 { break; }
                        got.push(self.r(0x14, 1) as u8);
                        assert!(got.len() < 4096);
                    }
                    got
                }
                fn send(&mut self, bytes: &[u8]) {
                    for &b in bytes {
                        self.w(0x0c, 1, b as u32);
                        self.run(self.now + self.board.soc.dev.scif[0].byte_time_ns());
                    }
                    self.run(self.now + 1_000_000);
                }
                fn round_trip(&mut self) {
                    let query = [0xfe, 0xfe, $addr, 0xe0, 0x03, 0xfd];
                    assert_eq!(self.link.to_radio.push(&query), query.len());
                    self.network();
                    self.run(self.now + 12_000_000);
                    assert_eq!(self.drain(), query, "the network's read reaches the UART");
                    let reply = [0xfe, 0xfe, 0xe0, $addr, 0x03, 0, 0x40, 0x07, 0x07, 0, 0xfd];
                    self.send(&reply);
                    let mut got = [0; 64];
                    let n = self.link.from_radio.pop(&mut got);
                    assert_eq!(&got[..n], reply, "the UART's answer reaches the same TCP session");
                    assert_eq!(self.drain(), if $echo { reply.to_vec() } else { vec![] });
                }
                fn restart(&mut self) {
                    let addr = &mut *self.board as *mut Board;
                    let eeprom = self.board.parts.eeprom.contents().to_vec();
                    // fwup replaces the Board at its existing address, keeps
                    // the network, and restarts guest time at zero.
                    unsafe { addr.write(Board::new(&eeprom, 1_763_800_600, &[])) };
                    assert_eq!(addr, &mut *self.board as *mut Board);
                    self.stream.restart();
                    self.now = 0;
                    self.uart();
                }
            }

            #[test]
            fn network_civ_survives_a_board_rebuilt_in_place() {
                for deck in [false, true] {
                    let mut r = Rig::new(deck);
                    r.uart();
                    r.round_trip();
                    for _ in 0..2 {
                        if deck {
                            // Leave a deck read unanswered, a reply half
                            // assembled, and a client's half-command queued.
                            r.run(r.now + 60_000_000);
                            r.drain();
                            r.send(&[0xfe, 0xfe, 0xe9, $addr, 0x16]);
                            r.drain();
                            r.link.to_radio.push(&[0xfe, 0xfe, $addr, 0xe0]);
                            r.run(r.now + 1_000_000);
                        }
                        r.board.civ_feed(&[0x99]);
                        assert!(!r.stream.due(0), "the old boot's deadline would suppress service");
                        r.restart();
                        r.round_trip();
                        assert!(r.link.is_connected());
                        assert_eq!(r.seen, 1, "the session was retained across the restart");
                    }
                }
            }
        }
    };
}

uart_restart!(ic7300, IC7300, 0x94, true);
uart_restart!(ic9700, IC9700, 0xa2, false);

fn usb_read(board: &mut ic705::board::Board, ram: &mut Ram, now: u64, off: u32) -> u16 {
    board.read(&Ctx { now_ns: now }, map::USB0_BASE + off, 2, ram).unwrap().0 as u16
}

fn usb_write(board: &mut ic705::board::Board, ram: &mut Ram, now: u64, off: u32, value: u16) {
    board.write(&Ctx { now_ns: now }, map::USB0_BASE + off, 2, value as u32, ram).unwrap();
}

/// A minimal polled CDC function driver with synthetic descriptors. The
/// fuller interrupt-driven driver and pacing regressions live in rza1.
fn enumerate_705(board: &mut ic705::board::Board, ram: &mut Ram, now: &mut u64) {
    use rza1::usb::*;
    let until = *now + 300_000_000;
    let mut line_state = None;
    usb_write(board, ram, *now, SYSCFG0, USBE | DPRPU);
    while *now < until {
        board.run_due(&Ctx { now_ns: *now }, ram);
        let sts = usb_read(board, ram, *now, INTSTS0);
        if sts & DVST != 0 { usb_write(board, ram, *now, INTSTS0, !DVST); }
        if sts & CTRT != 0 {
            usb_write(board, ram, *now, INTSTS0, !CTRT);
            if sts & VALID != 0 {
                let req = usb_read(board, ram, *now, USBREQ);
                let value = usb_read(board, ram, *now, USBREQ + 2);
                let len = usb_read(board, ram, *now, USBLENG) as usize;
                usb_write(board, ram, *now, INTSTS0, !VALID);
                match req {
                    0x0680 => {
                        let mut d = if value >> 8 == 1 {
                            vec![18, 1, 0, 2, 2, 0, 0, 64, 0, 0, 0, 0, 0, 1, 0, 0, 0, 1]
                        } else {
                            vec![9, 2, 41, 0, 2, 1, 0, 0x80, 0,
                                 9, 4, 0, 0, 0, 2, 2, 1, 0,
                                 9, 4, 1, 0, 2, 0x0a, 0, 0, 0,
                                 7, 5, 1, 2, 64, 0, 0, 7, 5, 0x82, 2, 64, 0, 0]
                        };
                        d.truncate(len);
                        usb_write(board, ram, *now, CFIFOSEL, ISEL | MBW8);
                        for b in d {
                            board.write(&Ctx { now_ns: *now }, map::USB0_BASE + CFIFO, 1, b as u32, ram).unwrap();
                        }
                        usb_write(board, ram, *now, CFIFOCTR, BVAL);
                        usb_write(board, ram, *now, DCPCTR, PID_BUF);
                    }
                    0x0900 => {
                        for (pipe, cfg) in [(1, TYPE_BULK | 1), (2, TYPE_BULK | DIR | 2)] {
                            usb_write(board, ram, *now, PIPESEL, pipe);
                            usb_write(board, ram, *now, PIPECFG, cfg);
                            usb_write(board, ram, *now, PIPEMAXP, 64);
                        }
                        usb_write(board, ram, *now, PIPE1CTR, PID_BUF);
                        usb_write(board, ram, *now, DCPCTR, PID_BUF | CCPL);
                    }
                    0x2021 => {
                        usb_write(board, ram, *now, CFIFOSEL, MBW8);
                        usb_write(board, ram, *now, DCPCTR, PID_BUF);
                    }
                    0x2221 => {
                        line_state = Some(value);
                        usb_write(board, ram, *now, DCPCTR, PID_BUF | CCPL);
                    }
                    _ => panic!("unexpected setup {req:04x}"),
                }
            } else if matches!(sts & 7, 2 | 4) {
                usb_write(board, ram, *now, DCPCTR, PID_BUF | CCPL);
            }
        }
        if usb_read(board, ram, *now, BRDYSTS) & 1 != 0 {
            usb_write(board, ram, *now, BRDYSTS, !1);
            let len = usb_read(board, ram, *now, CFIFOCTR) & 0xfff;
            for _ in 0..len {
                board.read(&Ctx { now_ns: *now }, map::USB0_BASE + CFIFO, 1, ram).unwrap();
            }
        }
        *now += 100_000;
    }
    // TX gate removed (21 Dec 2026): tx_guard::cdc_line_state() is a
    // pass-through now (Part 1) - DTR (bit 0) asserts like the real radio's
    // USB host side would, since there is no RF output for it to key.
    assert_eq!(line_state, Some(1), "DTR now asserts like the real radio's host side");
    assert!(board.soc.dev.usb[0].host.as_ref().unwrap().running());
}

#[test]
fn the_705_reenumerates_and_round_trips_network_civ_after_each_rebuild() {
    use ic705::board::Board;
    use rza1::usb::{self, host::Phase};
    let mut board = Box::new(Board::new(&[], 1_763_800_000, &[]));
    let mut ram = Ram::new(map::RAM_BASE, 0x1000);
    let link: Link<2048, 4096> = Link::new();
    link.connected();
    let mut seen = 0;
    link.change(&mut seen);
    let mut stream = Stream::new(Some(&input::deck::IC705));
    for mut now in [OLD_NS, 0, 0] {
        let addr = &mut *board as *mut Board;
        unsafe { addr.write(Board::new(&[], 1_763_800_000, &[])) };
        stream.restart();
        let ctx = Ctx { now_ns: now };
        assert_eq!(board.soc.dev.usb[0].host.as_ref().unwrap().phase, Phase::Detached);
        assert_eq!(board.soc.dev.usb[0].intsts0() & (usb::VBSTS | usb::VBINT), usb::VBSTS);
        assert_eq!(board.civ_room(), usb::host::TX_BYTES);
        assert_eq!(board.civ_take(), None);
        let query = [0xfe, 0xfe, 0xa4, 0xe0, 3, 0xfd];
        link.to_radio.push(&query);
        assert!(stream.due(now), "the new clock must be serviced immediately");
        stream.service(&mut *board, &link, now, 0, &mut [0; 4096], &mut |_, _| {});
        board.run_due(&ctx, &mut ram);
        assert_eq!(board.civ_room(), usb::host::TX_BYTES - query.len());
        enumerate_705(&mut board, &mut ram, &mut now);
        assert_eq!(board.soc.dev.usb[0].ctl.dvsq(), 3);
        assert_eq!(board.soc.dev.usb[0].host.as_ref().unwrap().stats.resets, 1);
        usb_write(&mut board, &mut ram, now, usb::D0FIFOSEL, usb::MBW8 | 1);
        let len = usb_read(&mut board, &mut ram, now, usb::D0FIFOCTR) & 0xfff;
        let got: Vec<_> = (0..len).map(|_| board.read(&Ctx { now_ns: now },
            map::USB0_BASE + usb::D0FIFO, 1, &mut ram).unwrap().0 as u8).collect();
        assert_eq!(got, query, "the queued network read reaches the USB function");
        let reply = [0xfe, 0xfe, 0xe0, 0xa4, 3, 0, 0x40, 0x07, 0x07, 0, 0xfd];
        usb_write(&mut board, &mut ram, now, usb::D1FIFOSEL, usb::MBW8 | 2);
        for b in reply {
            board.write(&Ctx { now_ns: now }, map::USB0_BASE + usb::D1FIFO, 1, b as u32, &mut ram).unwrap();
        }
        usb_write(&mut board, &mut ram, now, usb::D1FIFOCTR, usb::BVAL);
        usb_write(&mut board, &mut ram, now, usb::PIPE1CTR + 2, usb::PID_BUF);
        now += 2_000_000;
        board.run_due(&Ctx { now_ns: now }, &mut ram);
        assert!(stream.due(now));
        stream.service(&mut *board, &link, now, 0, &mut [0; 4096], &mut |_, _| {});
        let mut got = [0; 64];
        let n = link.from_radio.pop(&mut got);
        assert_eq!(&got[..n], reply, "the USB answer reaches the retained TCP session");
        assert!(link.is_connected());
    }
}
