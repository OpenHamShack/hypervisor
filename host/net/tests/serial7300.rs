//! Real TCP, production IC-7300 port service/mover and SCIF1 MMIO.
//! These are transport tests; no firmware CI-V reply is synthesized by models.
use bcm2710_net::{links::Link, serial7300::Service};
use hv_core::mmio::{Ctx, testkit::Ram};
use ic7300::board::Board;
use rza1::map;
use smoltcp::socket::tcp;
#[path = "support/serial_tcp.rs"]
mod transport;
use transport::Transport;
#[path = "../../../hv/src/netlink_serial7300.rs"]
mod bridge;

const UART: u32 = map::SCIF0_BASE + map::SCIF_STRIDE;
const QUERY: [u8; 6] = [0xfe, 0xfe, 0x94, 0xe0, 0x03, 0xfd];
struct Rig {
    interfaces: [Transport; 3],
    link: Link<128, 128>,
    mover: bridge::UsbCiv,
    board: Box<Board>,
    ram: Ram,
    now: u64,
    allowed: [bool; 3],
    move_bytes: bool,
}
impl Rig {
    fn new() -> Self {
        let mut r = Self {
            interfaces: [Transport::new(1), Transport::new(3), Transport::new(5)],
            link: Link::new(),
            mover: bridge::UsbCiv::new(),
            board: Box::new(Board::new(&[], 0, &[])),
            ram: Ram::new(map::RAM_BASE, 0x1000),
            now: 0,
            allowed: [true; 3],
            move_bytes: true,
        };
        r.board
            .write(&r.ctx(), map::GPIO_BASE + 0x318, 2, 0xf7ff, &mut r.ram)
            .unwrap();
        r.write(0, 2, 0);
        r.write(4, 1, 16);
        r.write(8, 2, 0x30);
        r
    }
    fn ctx(&self) -> Ctx {
        Ctx {
            now_ns: self.now * 1_000_000,
        }
    }
    fn write(&mut self, off: u32, size: u8, value: u32) {
        self.board
            .write(&self.ctx(), UART + off, size, value, &mut self.ram)
            .unwrap();
    }
    fn service(&mut self) {
        let [e, w, u] = &mut self.interfaces;
        Service::arbitrate(
            &mut [
                (&mut e.service, &mut e.server.sockets, self.allowed[0]),
                (&mut w.service, &mut w.server.sockets, self.allowed[1]),
                (&mut u.service, &mut u.server.sockets, self.allowed[2]),
            ],
            &self.link,
        );
    }
    fn tick(&mut self) {
        self.service();
        for t in &mut self.interfaces {
            t.poll(self.now);
        }
        self.service();
        if self.move_bytes {
            self.mover
                .service(&mut self.board, &self.link, &mut [0; 64]);
        }
        let end = (self.now + 1) * 1_000_000;
        let mut events = 0;
        while let Some(next) = self.board.next_event_ns().filter(|t| *t < end) {
            events += 1;
            assert!(events < 1000);
            self.board.run_due(
                &Ctx {
                    now_ns: next.max(self.now * 1_000_000),
                },
                &mut self.ram,
            );
        }
        self.now += 1;
        self.board.run_due(&self.ctx(), &mut self.ram);
    }
    fn run(&mut self, n: usize) {
        for _ in 0..n {
            self.tick();
        }
    }
    fn connect(&mut self, i: usize) {
        self.interfaces[i].connect(9000 + i as u16);
        self.run(100);
        assert!(self.link.is_connected());
        assert!(self.interfaces[i].socket().may_send());
    }
    fn input(&mut self) -> Vec<u8> {
        let mut out = vec![];
        while self
            .board
            .read(&self.ctx(), UART + 0x1c, 2, &mut self.ram)
            .unwrap()
            .0
            & 31
            != 0
        {
            out.push(
                self.board
                    .read(&self.ctx(), UART + 0x14, 1, &mut self.ram)
                    .unwrap()
                    .0 as u8,
            );
        }
        out
    }
    fn output(&mut self, bytes: &[u8]) {
        // Stand-in CPU writes, exercising the actual UART and board mover.
        for &b in bytes {
            self.write(0xc, 1, b as u32);
            self.run(1);
        }
    }
    fn receive(&mut self, i: usize) -> Vec<u8> {
        let mut out = vec![];
        let s = self.interfaces[i].socket();
        while s.can_recv() {
            s.recv(|b| {
                out.extend_from_slice(b);
                (b.len(), ())
            })
            .unwrap();
        }
        out
    }
}

#[test]
fn tcp_scif1_round_trip_on_every_interface_is_independent_of_remote() {
    for i in 0..3 {
        let mut r = Rig::new();
        r.connect(i);
        r.interfaces[i].socket().send_slice(&QUERY).unwrap();
        r.run(20);
        assert_eq!(r.input(), QUERY);
        assert_eq!(r.board.civ_take(), None);
        let bytes = [0, 0xfe, 0xfd, 0xff, b'\n', b'\r', 0x80];
        r.output(&bytes);
        r.run(50);
        assert_eq!(r.receive(i), bytes);
        assert!(r.input().is_empty(), "USB never gets SCIF local echo");
        assert_eq!(r.board.civ_take(), None, "no host forwarding to REMOTE");
    }
}

#[test]
fn one_client_across_three_interfaces_and_revocation_releases_owner() {
    for owner in 0..3 {
        let mut r = Rig::new();
        r.connect(owner);
        for i in 0..3 {
            if i != owner {
                r.interfaces[i].connect(9100 + i as u16);
            }
        }
        r.run(100);
        assert_eq!(r.link.clients.load(std::sync::atomic::Ordering::Relaxed), 1);
        r.output(b"owner");
        r.run(50);
        assert_eq!(r.receive(owner), b"owner");
        r.allowed[owner] = false;
        r.run(10);
        assert!(!r.link.is_connected());
        let next = (owner + 1) % 3;
        r.connect(next);
        r.output(b"next");
        r.run(50);
        assert_eq!(r.receive(next), b"next");
    }
}

#[test]
fn reconnect_drops_partial_guard_input_and_stale_ring_bytes() {
    for graceful in [false, true] {
        let mut r = Rig::new();
        r.connect(0);
        r.interfaces[0].socket().send_slice(&QUERY[..3]).unwrap();
        r.run(20);
        r.move_bytes = false;
        r.interfaces[0].socket().send_slice(&QUERY[3..]).unwrap();
        r.run(20);
        if graceful {
            r.interfaces[0].socket().close();
        } else {
            r.interfaces[0].socket().abort();
        }
        r.run(100);
        if graceful {
            // FIN preserves input already queued for core 0. Resume the
            // paused consumer before expecting the server's FIN/ACK.
            assert!(r.link.is_connected());
            r.move_bytes = true;
            r.run(100);
            let _ = r.input();
        }
        assert!(!r.link.is_connected());
        r.connect(1);
        r.move_bytes = true;
        r.interfaces[1].socket().send_slice(&QUERY).unwrap();
        r.run(20);
        assert_eq!(r.input(), QUERY);
    }
}

#[test]
fn tcp_backpressure_and_tx_guard_do_not_create_a_raw_uart_backdoor() {
    let mut r = Rig::new();
    r.connect(0);
    r.move_bytes = false;
    r.interfaces[0].socket().send_slice(&[0x55; 128]).unwrap();
    r.run(30);
    r.interfaces[0].socket().send_slice(&[0x55; 128]).unwrap();
    r.run(30);
    assert_eq!(r.link.to_radio.free(), 0);
    assert!(
        r.interfaces[0]
            .server
            .sockets
            .get::<tcp::Socket>(r.interfaces[0].service.handle)
            .recv_queue()
            > 0
    );
    r.move_bytes = true;
    r.run(50);
    assert!(r.input().is_empty());
    r.interfaces[0]
        .socket()
        .send_slice(&[0xfe, 0xfe, 0x94, 0xe0, 0x1c, 0, 1, 0xfd])
        .unwrap();
    r.run(20);
    assert!(r.input().is_empty());
    r.interfaces[0].socket().send_slice(&QUERY).unwrap();
    r.run(20);
    assert_eq!(r.input(), QUERY);
    assert!(!r.board.parts.dsp.ptt());
    assert!(!r.board.parts.dsp.transmitting());
}

#[test]
fn stalled_tcp_output_is_retained_in_order_until_reader_resumes() {
    let mut r = Rig::new();
    r.connect(0);
    let bytes: Vec<_> = (0..500).map(|n| n as u8).collect();
    r.output(&bytes);
    r.run(50);
    assert_eq!(r.link.from_radio.free(), 0);
    let mut got = vec![];
    for _ in 0..1000 {
        got.extend(r.receive(0));
        r.run(1);
        if got.len() == bytes.len() {
            break;
        }
    }
    assert_eq!(got, bytes);
}

#[test]
fn disabled_listener_cannot_handshake() {
    let mut r = Rig::new();
    r.allowed = [false; 3];
    r.interfaces[0].connect(9000);
    r.run(100);
    assert!(!r.link.is_connected());
    assert!(!r.interfaces[0].socket().is_active());
    assert!(
        !r.interfaces[0]
            .server
            .sockets
            .get::<tcp::Socket>(r.interfaces[0].service.handle)
            .is_open()
    );
}

#[test]
fn usb_listener_tracks_the_selected_radio_and_build() {
    use bcm2710_net::{ctl, serial7300};
    let mut saved = [0; 64];
    let n = ctl::RADIO.get(&mut saved);
    for name in [b"picker".as_slice(), b"IC-705", b"IC-9700"] {
        ctl::RADIO.set(name);
        assert_eq!(serial7300::enabled(), cfg!(feature = "serial9700") && name == b"IC-9700");
    }
    ctl::RADIO.set(b"IC-7610");
    assert_eq!(serial7300::enabled(), cfg!(feature = "serial7610"));
    ctl::RADIO.set(b"IC-7300");
    assert!(serial7300::enabled());
    ctl::RADIO.set(&saved[..n]);
}
