//! Production 7309 TCP service, timer mover and IC-7610 UARTs.
//! CPU MMIO stands in for firmware here; native policy leaves have a separate
//! Unicorn test. No host device or external network is opened.
use bcm2710_net::links::Link;
use hv_core::mmio::{Ctx, testkit::Ram};
use ic7610::{
    board::Board,
    serial::{ADDRESS, Port},
};
use rza1::map;
#[path = "support/serial_tcp.rs"]
mod transport;
use transport::Transport;
#[path = "../../../hv/src/netlink_serial7610.rs"]
mod bridge;
#[allow(dead_code)] // hv's module; each test uses a part of it
#[path = "../../../hv/src/netlink/stream.rs"]
#[allow(dead_code)]
mod front;

impl front::Port for Board {
    fn civ_room(&self) -> usize {
        self.civ_room()
    }
    fn civ_feed(&mut self, data: &[u8]) -> usize {
        self.civ_feed(data)
    }
    fn civ_take(&mut self) -> Option<u8> {
        self.civ_take()
    }
}
struct Client<'a>(&'a Link<128, 128>);
impl front::Client for Client<'_> {
    fn read(&self, out: &mut [u8]) -> usize {
        self.0.receive(out)
    }
    fn room(&self) -> usize {
        self.0.from_radio.free()
    }
    fn write(&self, data: &[u8]) -> usize {
        self.0.from_radio.push(data)
    }
}
struct Rig {
    tcp: Transport,
    usb: Link<128, 128>,
    remote: Link<128, 128>,
    mover: bridge::UsbCiv,
    front: front::Stream,
    board: Box<Board>,
    ram: Ram,
    ns: u64,
    ms: u64,
    allowed: bool,
}
impl Rig {
    fn new() -> Self {
        let mut r = Self {
            tcp: Transport::new(1),
            usb: Link::new(),
            remote: Link::new(),
            mover: bridge::UsbCiv::new(),
            front: front::Stream::new(None),
            board: Box::new(Board::new(&[], 0, &[])),
            ram: Ram::new(map::RAM_BASE, 10 << 20),
            ns: 0,
            ms: 0,
            allowed: true,
        };
        hv_core::mmio::GuestMem::write(&mut r.ram, ADDRESS, &[0x98]).unwrap();
        for port in Port::ALL {
            for (off, size, value) in [(0, 2, 0), (4, 1, 16), (8, 2, 0x30)] {
                r.write(port, off, size, value);
            }
        }
        // Firmware 20017b50 selects Unlink and makes P8_10 an output.
        r.board
            .write(&r.ctx(), map::GPIO_BASE + 0x120, 4, 0x0400_0000, &mut r.ram)
            .unwrap();
        r.board
            .write(&r.ctx(), map::GPIO_BASE + 0x320, 2, 0xfbff, &mut r.ram)
            .unwrap();
        assert!(!r.board.usb_linked());
        r.remote.connected();
        r
    }
    fn ctx(&self) -> Ctx {
        Ctx { now_ns: self.ns }
    }
    fn write(&mut self, port: Port, off: u32, size: u8, value: u32) {
        let base = map::SCIF0_BASE + port.scif() as u32 * map::SCIF_STRIDE;
        self.board
            .write(&self.ctx(), base + off, size, value, &mut self.ram)
            .unwrap();
    }
    fn step(&mut self) {
        self.tcp.service.step_link_at(
            &mut self.tcp.server.sockets,
            &self.usb,
            self.allowed,
            self.ms,
        );
        self.tcp.poll(self.ms);
        self.tcp.service.step_link_at(
            &mut self.tcp.server.sockets,
            &self.usb,
            self.allowed,
            self.ms,
        );
        self.mover.service(&mut self.board, &self.usb, &mut [0; 64]);
        self.front.service(
            &mut *self.board,
            &Client(&self.remote),
            self.ns,
            0,
            &mut [0; 64],
            &mut |_, _| {},
        );
        let end = self.ns + 1_000_000;
        for _ in 0..1000 {
            match self.board.next_event_ns().filter(|t| *t < end) {
                Some(due) => {
                    self.ns = due.max(self.ns);
                    self.board.run_due(&self.ctx(), &mut self.ram);
                }
                None => break,
            }
        }
        self.ns = end;
        self.ms += 1;
        self.board.run_due(&self.ctx(), &mut self.ram);
    }
    fn run(&mut self, n: usize) {
        for _ in 0..n {
            self.step();
        }
    }
    fn connect(&mut self) {
        self.run(1);
        self.tcp.connect(9000);
        self.run(50);
        assert!(self.usb.is_connected());
    }
    fn input(&mut self, port: Port) -> Vec<u8> {
        let base = map::SCIF0_BASE + port.scif() as u32 * map::SCIF_STRIDE;
        let mut out = vec![];
        while self
            .board
            .read(&self.ctx(), base + 0x1c, 2, &mut self.ram)
            .unwrap()
            .0
            & 31
            != 0
        {
            out.push(
                self.board
                    .read(&self.ctx(), base + 0x14, 1, &mut self.ram)
                    .unwrap()
                    .0 as u8,
            );
        }
        out
    }
    fn output(&mut self, port: Port, data: &[u8]) {
        for &b in data {
            self.write(port, 0xc, 1, b as u32);
            self.run(1);
        }
        self.run(40);
    }
    fn usb_output(&mut self) -> Vec<u8> {
        let mut out = vec![];
        let socket = self.tcp.socket();
        while socket.can_recv() {
            socket
                .recv(|b| {
                    out.extend_from_slice(b);
                    (b.len(), ())
                })
                .unwrap();
        }
        out
    }
    fn remote_output(&mut self) -> Vec<u8> {
        let mut buf = [0; 128];
        let n = self.remote.from_radio.pop(&mut buf);
        buf[..n].to_vec()
    }
}
fn query(address: u8, command: u8) -> [u8; 6] {
    [0xfe, 0xfe, address, 0xe0, command, 0xfd]
}

#[test]
fn usb_and_remote_queries_and_answers_are_isolated() {
    let mut r = Rig::new();
    r.connect();
    for command in [3, 4] {
        let query = query(0x98, command);
        r.tcp.socket().send_slice(&query).unwrap();
        r.run(20);
        assert_eq!(r.input(Port::Usb), query);
        assert!(r.input(Port::Remote).is_empty());
        let mut answer = vec![0xfe, 0xfe, 0xe0, 0x98, command];
        answer.extend_from_slice(if command == 3 {
            &[0, 0, 0x10, 0x14, 0]
        } else {
            &[1, 2]
        });
        answer.push(0xfd);
        r.output(Port::Usb, &answer);
        assert_eq!(r.usb_output(), answer);
        assert!(r.remote_output().is_empty());
        assert!(
            r.input(Port::Usb).is_empty(),
            "USB echo belongs to firmware"
        );
        r.remote.to_radio.push(&query);
        r.run(20);
        assert_eq!(r.input(Port::Remote), query);
        assert!(r.input(Port::Usb).is_empty());
        r.output(Port::Remote, &answer);
        assert_eq!(r.remote_output(), answer);
        assert!(r.usb_output().is_empty());
        assert_eq!(
            r.input(Port::Remote),
            answer,
            "REMOTE retains single-wire feedback"
        );
    }
}

#[test]
fn firmware_baud_address_and_session_state_are_independent() {
    let mut r = Rig::new();
    r.connect();
    let before = r.board.soc.dev.scif[3].byte_time_ns();
    r.write(Port::Usb, 4, 1, 207);
    assert_eq!(r.board.soc.dev.scif[3].byte_time_ns(), before);
    assert!(r.board.soc.dev.scif[6].byte_time_ns() > before * 10);
    r.tcp.socket().send_slice(&query(0x98, 3)[..3]).unwrap();
    r.run(10);
    r.allowed = false;
    r.run(10);
    r.allowed = true;
    r.tcp.socket().abort();
    r.run(10);
    r.connect();
    r.tcp.socket().send_slice(&query(0x98, 4)).unwrap();
    r.run(30);
    assert_eq!(
        r.input(Port::Usb),
        query(0x98, 4),
        "fresh framing after reconnect"
    );
    hv_core::mmio::GuestMem::write(&mut r.ram, ADDRESS, &[0x42]).unwrap();
    r.run(1);
    r.tcp.socket().send_slice(&query(0x98, 3)).unwrap();
    r.run(20);
    assert!(r.input(Port::Usb).is_empty());
    r.tcp.socket().send_slice(&query(0x42, 3)).unwrap();
    r.run(30);
    assert_eq!(r.input(Port::Usb), query(0x42, 3));
    assert!(r.input(Port::Remote).is_empty());
}

#[test]
fn firmware_link_pin_shares_remote_bus_only_when_selected() {
    let mut r = Rig::new();
    r.connect();
    // Main's 20017d00: PSR8 P8_10 high (Link to REMOTE).
    r.board
        .write(&r.ctx(), map::GPIO_BASE + 0x120, 4, 0x0400_0400, &mut r.ram)
        .unwrap();
    r.board
        .write(&r.ctx(), map::GPIO_BASE + 0x320, 2, 0xfbff, &mut r.ram)
        .unwrap();
    assert!(r.board.usb_linked());
    r.tcp.socket().send_slice(&query(0x98, 3)).unwrap();
    r.run(20);
    assert_eq!(r.input(Port::Remote), query(0x98, 3));
    assert!(r.input(Port::Usb).is_empty());
    assert_eq!(r.remote_output(), query(0x98, 3));
    assert_eq!(r.usb_output(), query(0x98, 3));
    let reply = [0xfe, 0xfe, 0xe0, 0x98, 4, 1, 1, 0xfd];
    r.output(Port::Remote, &reply);
    assert_eq!(r.usb_output(), reply);
    assert_eq!(r.remote_output(), reply);
}
