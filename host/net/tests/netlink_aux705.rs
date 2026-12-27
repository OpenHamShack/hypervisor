//! The production socket service, SPSC rings, timer byte mover and 705
//! board queues, over in-memory Ethernet. No OS sockets, radio or firmware.
use bcm2710_net::{aux705::{PORT, Service}, links::Link};
use hv_core::mmio::{Ctx, Device as _, testkit::Ram};
use ic705::board::Board;
use rza1::{map, usb::host::{RX_BYTES, TX_BYTES}};
use smoltcp::{
    iface::{Config, Interface, SocketHandle, SocketSet, SocketStorage},
    phy::{Device, DeviceCapabilities, Medium, RxToken, TxToken},
    socket::tcp,
    time::Instant,
    wire::{EthernetAddress, HardwareAddress, IpCidr, Ipv4Address},
};
use std::{cell::RefCell, collections::VecDeque, rc::Rc};

mod radio { pub use ic705::board; }
#[path = "../../../hv/src/netlink_aux705.rs"]
mod bridge;

type Queue = Rc<RefCell<VecDeque<Vec<u8>>>>;
struct Wire { rx: Queue, tx: Queue }
struct Rx(Vec<u8>);
struct Tx(Queue);
impl RxToken for Rx {
    fn consume<R, F: FnOnce(&[u8]) -> R>(self, f: F) -> R { f(&self.0) }
}
impl TxToken for Tx {
    fn consume<R, F: FnOnce(&mut [u8]) -> R>(self, len: usize, f: F) -> R {
        let mut packet = vec![0; len];
        let r = f(&mut packet);
        self.0.borrow_mut().push_back(packet);
        r
    }
}
impl Device for Wire {
    type RxToken<'a> = Rx;
    type TxToken<'a> = Tx;
    fn receive(&mut self, _: Instant) -> Option<(Rx, Tx)> {
        self.rx.borrow_mut().pop_front().map(|p| (Rx(p), Tx(self.tx.clone())))
    }
    fn transmit(&mut self, _: Instant) -> Option<Tx> { Some(Tx(self.tx.clone())) }
    fn capabilities(&self) -> DeviceCapabilities {
        let mut c = DeviceCapabilities::default();
        c.medium = Medium::Ethernet;
        c.max_transmission_unit = 1514;
        c
    }
}

fn buffer() -> &'static mut [u8] { Box::leak(vec![0; 128].into_boxed_slice()) }
struct End { wire: Wire, iface: Interface, sockets: SocketSet<'static> }
impl End {
    fn new(mut wire: Wire, id: u8) -> Self {
        let mut c = Config::new(HardwareAddress::Ethernet(EthernetAddress([2, 0, 0, 0, 0, id])));
        c.random_seed = id as u64;
        let mut iface = Interface::new(c, &mut wire, Instant::ZERO);
        iface.update_ip_addrs(|a| {
            a.push(IpCidr::new(Ipv4Address::new(10, 0, 0, id).into(), 24)).unwrap();
        });
        let storage: Box<[SocketStorage; 2]> = Box::new(Default::default());
        Self { wire, iface, sockets: SocketSet::new(&mut Box::leak(storage)[..]) }
    }
    fn poll(&mut self, now: u64) {
        self.iface.poll(Instant::from_millis(now as i64), &mut self.wire, &mut self.sockets);
    }
}
struct Transport { server: End, client: End, service: Service, handle: SocketHandle, ip: Ipv4Address }
impl Transport {
    fn new(id: u8) -> Self {
        let a: Queue = Default::default();
        let b: Queue = Default::default();
        let mut server = End::new(Wire { rx: a.clone(), tx: b.clone() }, id);
        let mut client = End::new(Wire { rx: b, tx: a }, id + 1);
        let service = Service::new(&mut server.sockets, buffer(), buffer());
        let mut s = tcp::Socket::new(tcp::SocketBuffer::new(buffer()), tcp::SocketBuffer::new(buffer()));
        s.set_nagle_enabled(false);
        let handle = client.sockets.add(s);
        Self { server, client, service, handle, ip: Ipv4Address::new(10, 0, 0, id) }
    }
    fn socket(&mut self) -> &mut tcp::Socket<'static> { self.client.sockets.get_mut(self.handle) }
    fn connect(&mut self, port: u16) {
        let ctx = self.client.iface.context();
        self.client.sockets.get_mut::<tcp::Socket>(self.handle).connect(ctx, (self.ip, PORT), port).unwrap();
    }
    fn poll(&mut self, now: u64) { self.server.poll(now); self.client.poll(now); }
}

struct Rig {
    eth: Transport,
    wifi: Transport,
    link: Link<128, 128>,
    mover: bridge::Aux705,
    board: Box<Board>,
    ram: Ram,
    now: u64,
    paired: bool,
    move_bytes: bool,
    allowed: [bool; 2],
}
impl Rig {
    fn new(paired: bool) -> Self {
        Self {
            eth: Transport::new(1), wifi: Transport::new(3), link: Link::new(),
            mover: bridge::Aux705::new(), board: Box::new(Board::new(&[], 1_763_800_000, &[])),
            ram: Ram::new(map::RAM_BASE, 0x1000), now: 0, paired, move_bytes: true, allowed: [true, true],
        }
    }
    fn service(&mut self) {
        if self.paired {
            self.eth.service.pair_allowed(&mut self.eth.server.sockets, &mut self.wifi.service,
                &mut self.wifi.server.sockets, &self.link, self.allowed);
        } else {
            self.eth.service.step_allowed(&mut self.eth.server.sockets, &self.link, self.allowed[0]);
        }
    }
    fn tick(&mut self) {
        self.service();
        self.eth.poll(self.now);
        self.wifi.poll(self.now);
        self.service();
        if self.move_bytes {
            self.mover.service(&mut self.board, &self.link, &mut [0; 64]);
        }
        self.board.run_due(&Ctx { now_ns: self.now * 1_000_000 }, &mut self.ram);
        self.now += 1;
    }
    fn run(&mut self, n: usize) { for _ in 0..n { self.tick(); } }
    fn connected(&mut self, wifi: bool) {
        let before = self.link.clients.load(std::sync::atomic::Ordering::Relaxed);
        if wifi { self.wifi.connect(9001); } else { self.eth.connect(9000); }
        for _ in 0..30_000 {
            self.tick();
            if self.link.clients.load(std::sync::atomic::Ordering::Relaxed) > before { return; }
        }
        panic!("client did not connect");
    }
    fn disconnected(&mut self) {
        for _ in 0..30_000 {
            self.tick();
            if !self.link.is_connected() { return; }
        }
        panic!("client did not disconnect");
    }
    fn output(&mut self, bytes: &[u8]) {
        let p = self.board.soc.dev.usb[0].host.as_mut().unwrap().aux.as_mut().unwrap();
        for &b in bytes { assert!(p.rx.push(b)); }
    }
    fn queued_output(&self) -> usize {
        self.board.soc.dev.usb[0].host.as_ref().unwrap().aux.as_ref().unwrap().rx.len()
    }
    fn input(&mut self) -> Vec<u8> {
        let p = self.board.soc.dev.usb[0].host.as_mut().unwrap().aux.as_mut().unwrap();
        let mut bytes = vec![];
        while let Some(b) = p.tx.pop() { bytes.push(b); }
        bytes
    }
    fn receive(&mut self, wifi: bool, out: &mut Vec<u8>) {
        let s = if wifi { self.wifi.socket() } else { self.eth.socket() };
        while s.can_recv() {
            s.recv(|b| { out.extend_from_slice(b); (b.len(), ()) }).unwrap();
        }
    }
}

#[test]
fn auxiliary_input_is_refused_on_each_interface_and_output_leaves_port_a_alone() {
    for wifi in [false, true] {
        let mut r = Rig::new(wifi);
        r.connected(wifi);
        let bytes = [0, 0xfe, 0xfd, 0xff, b'\n', b'\r', 0x80];
        let s = if wifi { r.wifi.socket() } else { r.eth.socket() };
        s.send_slice(&bytes).unwrap();
        r.output(&bytes);
        r.run(100);
        assert!(r.input().is_empty(), "host input must not reach the data/PTT path");
        let mut got = vec![];
        r.receive(wifi, &mut got);
        assert_eq!(got, bytes);
        assert_eq!(r.board.civ_room(), TX_BYTES);
        assert_eq!(r.board.civ_take(), None);
    }
}

#[test]
fn aux_refusal_consumes_input_without_filling_the_radio_queue() {
    let mut r = Rig::new(false);
    r.connected(false);
    let filler = vec![0x55; TX_BYTES];
    assert_eq!(r.board.aux_feed(&filler), TX_BYTES);
    let bytes: Vec<_> = (0..128).map(|i| i as u8).collect();
    r.eth.socket().send_slice(&bytes).unwrap();
    r.run(100);
    assert_eq!(r.board.aux_room(), TX_BYTES);
    assert!(r.link.to_radio.is_empty());
    r.eth.socket().send_slice(&bytes).unwrap();
    r.run(100);
    assert_eq!(r.eth.server.sockets.get::<tcp::Socket>(r.eth.service.handle).recv_queue(), 0);
    assert!(r.input().is_empty());
    assert!(r.link.to_radio.is_empty());
}

#[test]
fn a_stalled_reader_stops_aux_take_and_resumes_in_order() {
    let mut r = Rig::new(false);
    r.connected(false);
    let bytes: Vec<_> = (0..RX_BYTES).map(|i| i as u8).collect();
    r.output(&bytes);
    r.run(500);
    assert_eq!(r.link.from_radio.free(), 0);
    assert!(!r.eth.server.sockets.get::<tcp::Socket>(r.eth.service.handle).can_send());
    let held = r.queued_output();
    assert!(held > 0, "USB must retain bytes behind the full socket and ring");
    r.run(500);
    assert_eq!(r.queued_output(), held, "no aux_take while TCP is stalled");
    let mut got = vec![];
    for _ in 0..10_000 {
        r.receive(false, &mut got);
        r.tick();
        if got.len() == bytes.len() { break; }
    }
    assert_eq!(got, bytes);
    assert_eq!(r.queued_output(), 0);
}

#[test]
fn disconnect_and_reconnect_skip_the_previous_clients_ring_bytes() {
    for graceful in [false, true] {
        let mut r = Rig::new(false);
        r.connected(false);
        r.move_bytes = false;
        r.eth.socket().send_slice(b"old input").unwrap();
        r.run(100);
        assert_eq!(r.link.to_radio.len(), 9);
        if graceful {
            r.eth.socket().close();
            r.run(100);
            assert!(r.link.is_connected(), "queued input must precede FIN");
            r.move_bytes = true;
        } else { r.eth.socket().abort(); }
        r.disconnected();
        r.move_bytes = false;
        r.link.from_radio.push(b"old output");
        r.connected(false);
        assert!(r.link.from_radio.is_empty());
        r.eth.socket().send_slice(b"new input").unwrap();
        r.run(100);
        r.move_bytes = true;
        r.output(b"new output");
        r.run(100);
        assert!(r.input().is_empty(), "reconnection must not bypass refusal");
        let mut got = vec![];
        r.receive(false, &mut got);
        assert_eq!(got, b"new output");
    }
}

#[test]
fn one_client_across_ethernet_and_wifi_then_the_other_can_connect() {
    for first_wifi in [false, true] {
        let mut r = Rig::new(true);
        r.connected(first_wifi);
        let other = if first_wifi { &mut r.eth } else { &mut r.wifi };
        other.connect(9002);
        r.output(b"owner only");
        r.run(100);
        assert_eq!(r.link.clients.load(std::sync::atomic::Ordering::Relaxed), 1);
        let mut got = vec![];
        r.receive(first_wifi, &mut got);
        assert_eq!(got, b"owner only");
        let owner = if first_wifi { &mut r.wifi } else { &mut r.eth };
        owner.socket().abort();
        r.disconnected();
        r.run(100);
        r.connected(!first_wifi);
        r.output(b"next owner");
        r.run(100);
        let mut got = vec![];
        r.receive(!first_wifi, &mut got);
        assert_eq!(got, b"next owner");
    }
}

#[test]
fn idle_timer_passes_do_not_schedule_usb_polling() {
    let mut r = Rig::new(false);
    r.run(10);
    let before = r.board.soc.dev.usb[0].next_event_ns();
    r.run(1000);
    assert_eq!(r.board.soc.dev.usb[0].next_event_ns(), before);
    assert_eq!(r.board.aux_room(), TX_BYTES);
    assert_eq!(r.queued_output(), 0);
}

#[test]
fn firmware_wifi_revokes_port_b_and_builtin_debug_can_take_over() {
    use bcm2710_net::roles::{Layout, Policy};
    let mut r = Rig::new(true);
    r.connected(true);
    let policy = Policy { layout: Layout::Split, radio_present: true, radio_wifi: true };
    r.allowed = [policy.role(0).debug(), policy.role(1).debug()];
    r.run(10);
    assert!(!r.link.is_connected());
    assert!(!r.wifi.server.sockets.get::<tcp::Socket>(r.wifi.service.handle).is_open());
    r.connected(false);
    r.output(b"debug owner"); r.run(100);
    let mut got = vec![]; r.receive(false, &mut got);
    assert_eq!(got, b"debug owner");
    assert!(r.link.is_connected());
}

#[test]
fn forbidden_port_b_cannot_handshake_then_reopens_on_debug_fallback() {
    let mut r = Rig::new(true);
    r.allowed = [true, false];
    r.wifi.connect(9001); r.run(100);
    assert!(!r.link.is_connected());
    assert!(!r.wifi.socket().is_active());
    assert!(!r.wifi.server.sockets.get::<tcp::Socket>(r.wifi.service.handle).is_open());
    r.allowed = [true, true];
    r.connected(true);
    r.output(b"fallback"); r.run(100);
    let mut got = vec![]; r.receive(true, &mut got);
    assert_eq!(got, b"fallback");
}
