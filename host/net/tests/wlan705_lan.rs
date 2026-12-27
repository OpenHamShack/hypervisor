//! A fake LAN PC and the production smoltcp sockets, rings and NWP SPI.
//! All Ethernet frames stay in memory. No proprietary firmware is run:
//! server replies are supplied through SPI to test transport, not login.
#![cfg(not(feature = "wifi-radio"))]
use bcm2710_net::{guest_stack::Stack, guest_udp as bridge};
use hv_core::udpframe::{self, Header};
use ic705::wlan::{self, Nwp};
use smoltcp::{iface::{Config, Interface, SocketHandle, SocketSet, SocketStorage},
    phy::{self, Device, DeviceCapabilities, Medium}, socket::{udp, tcp}, time::Instant, wire::*};
use std::collections::VecDeque;

#[derive(Default)]
struct Wire { rx: VecDeque<Vec<u8>>, tx: VecDeque<Vec<u8>> }
struct Rx(Vec<u8>);
struct Tx<'a>(&'a mut VecDeque<Vec<u8>>);
impl phy::RxToken for Rx {
    fn consume<R, F: FnOnce(&[u8]) -> R>(self, f: F) -> R { f(&self.0) }
}
impl phy::TxToken for Tx<'_> {
    fn consume<R, F: FnOnce(&mut [u8]) -> R>(self, n: usize, f: F) -> R {
        let mut frame = vec![0; n]; let r = f(&mut frame); self.0.push_back(frame); r
    }
}
impl Device for Wire {
    type RxToken<'a> = Rx;
    type TxToken<'a> = Tx<'a>;
    fn receive(&mut self, _: Instant) -> Option<(Rx, Tx<'_>)> { Some((Rx(self.rx.pop_front()?), Tx(&mut self.tx))) }
    fn transmit(&mut self, _: Instant) -> Option<Tx<'_>> { Some(Tx(&mut self.tx)) }
    fn capabilities(&self) -> DeviceCapabilities {
        let mut c = DeviceCapabilities::default(); c.medium = Medium::Ethernet; c.max_transmission_unit = 1514; c
    }
}
struct Lan { wire: Wire, iface: Interface, sockets: SocketSet<'static> }
impl Lan {
    fn new(id: u8, ip: [u8; 4], prefix: u8) -> Self {
        let mut wire = Wire::default();
        let mut c = Config::new(EthernetAddress([2, 7, 5, 0, 0, id]).into()); c.random_seed = id as u64;
        let mut iface = Interface::new(c, &mut wire, Instant::from_millis(0));
        iface.update_ip_addrs(|a| { a.push(IpCidr::new(Ipv4Address::from(ip).into(), prefix)).unwrap(); });
        let storage = Box::leak(Box::new([const { SocketStorage::EMPTY }; 64]));
        Self { wire, iface, sockets: SocketSet::new(&mut storage[..]) }
    }
    fn poll(&mut self, now: i64) { self.iface.poll(Instant::from_millis(now), &mut self.wire, &mut self.sockets); }
    fn udp(&mut self, port: u16) -> SocketHandle {
        fn buffer() -> udp::PacketBuffer<'static> {
            udp::PacketBuffer::new(&mut Box::leak(Box::new([udp::PacketMetadata::EMPTY; 32]))[..], &mut Box::leak(Box::new([0; 32768]))[..])
        }
        let mut s = udp::Socket::new(buffer(), buffer()); s.bind(port).unwrap(); self.sockets.add(s)
    }
    fn send(&mut self, h: SocketHandle, ip: [u8; 4], port: u16, data: &[u8]) {
        self.sockets.get_mut::<udp::Socket>(h).send_slice(data, (Ipv4Address::from(ip), port)).unwrap();
    }
    fn recv(&mut self, h: SocketHandle) -> (Vec<u8>, udp::UdpMetadata) {
        let (d, m) = self.sockets.get_mut::<udp::Socket>(h).recv().expect("packet on fake LAN peer"); (d.to_vec(), m)
    }
    fn tcp(&mut self) -> SocketHandle {
        self.sockets.add(tcp::Socket::new(tcp::SocketBuffer::new(&mut Box::leak(Box::new([0; 8192]))[..]), tcp::SocketBuffer::new(&mut Box::leak(Box::new([0; 8192]))[..])))
    }
}
fn relay(a: &mut Lan, b: &mut Lan) { while let Some(f) = a.wire.tx.pop_front() { b.wire.rx.push_back(f); } }

struct Radio { n: Nwp, now: u64 }
impl Radio {
    fn new() -> Self { Self { n: Nwp::new(), now: 0 } }
    fn boot(&mut self) {
        self.n.pins(self.now, false, true); self.n.pins(self.now + 1, true, true);
        assert_eq!(self.message().0, wlan::OP_INIT_COMPLETE);
    }
    fn command(&mut self, op: u16, body: &[u8]) {
        let n = (body.len() + 3) & !3;
        let mut frame = wlan::H2N_SYNC.to_le_bytes().to_vec();
        frame.extend(op.to_le_bytes()); frame.extend((n as u16).to_le_bytes()); frame.extend(body); frame.resize(n + 8, 0);
        for b in frame { self.n.byte(self.now, b); }
    }
    fn message(&mut self) -> (u16, Vec<u8>) {
        for _ in 0..8 {
            if self.n.irq() { break; }
            self.now = self.n.next_event_ns().expect("a scheduled SPI reply").max(self.now); self.n.step(self.now);
        }
        assert!(self.n.irq());
        for b in wlan::CNYS.to_le_bytes() { self.n.byte(self.now, b); }
        let h: Vec<_> = (0..16).map(|_| self.n.byte(self.now, 255)).collect();
        assert_eq!(&h[..4], &wlan::N2H_SYNC.to_le_bytes());
        let n = u16::from_le_bytes([h[6], h[7]]) as usize - 8;
        (u16::from_le_bytes([h[4], h[5]]), (0..n).map(|_| self.n.byte(self.now, 255)).collect())
    }
    fn reply(&mut self, op: u16, status: i16) -> Vec<u8> {
        let (got, d) = self.message(); assert_eq!(got, op); assert_eq!(i16::from_le_bytes([d[0], d[1]]), status); d
    }
    fn socket(&mut self, tcp: bool) -> u8 {
        self.command(0x9401, &[2, if tcp {1} else {2}, if tcp {6} else {17}, 0]); self.message().1[2]
    }
    fn bind(&mut self, sd: u8, port: u16) {
        let [a, b] = port.to_be_bytes(); self.command(0x9404, &[0, 0, sd, 0x20, a, b, 0, 0, 0, 0, 0, 0]); self.reply(0x1404, 0);
    }
    fn send(&mut self, sd: u8, ip: [u8; 4], port: u16, data: &[u8]) {
        let mut d = (data.len() as u16).to_le_bytes().to_vec(); d.extend([sd, 0x20]); d.extend(port.to_be_bytes()); d.extend([0, 0]); d.extend(ip); d.extend(data); self.command(0x940d, &d);
    }
    fn recv(&mut self, sd: u8) -> (Vec<u8>, [u8; 4], u16) {
        self.command(0x940b, &[0xdc, 5, sd, 0x20]); let (op, d) = self.message(); assert_eq!(op, 0x100b);
        let n = i16::from_le_bytes([d[0], d[1]]); assert!(n >= 0);
        (d[12..12 + n as usize].to_vec(), d[8..12].try_into().unwrap(), u16::from_be_bytes([d[4], d[5]]))
    }
    fn drain_host(&mut self) {
        let mut f = [0; udpframe::MAX];
        while bridge::TO_GUEST.len() >= udpframe::HEADER {
            bridge::TO_GUEST.pop(&mut f[..udpframe::HEADER]); let h = Header::decode(&f).unwrap();
            let n = h.len as usize; assert_eq!(bridge::TO_GUEST.pop(&mut f[udpframe::HEADER..udpframe::HEADER + n]), n);
            self.n.feed(self.now, h, &f[udpframe::HEADER..udpframe::HEADER + n]);
        }
    }
}
struct Test { radio: Radio, stack: Stack, eth: Lan, wifi: Lan, pc: Lan, phone: Lan, now: i64 }
impl Test {
    fn new() -> Self {
        let mut eth = Lan::new(1, [10, 20, 30, 10], 20);
        eth.iface.routes_mut().add_default_ipv4_route([10, 20, 16, 1].into()).unwrap();
        let mut wifi = Lan::new(2, [10, 40, 0, 10], 24);
        let mut stack = Stack::new(&mut eth.sockets); stack.add_wifi(&mut wifi.sockets);
        stack.dns_servers(&mut eth.sockets, 0, [[10, 20, 30, 99].into()].into_iter());
        Self { radio: Radio::new(), stack, eth, wifi, pc: Lan::new(3, [10, 20, 30, 99], 20), phone: Lan::new(4, [10, 40, 0, 99], 24), now: 0 }
    }
    fn pump(&mut self) {
        for _ in 0..30 {
            self.now += 10;
            let mut f = [0; udpframe::MAX];
            loop { let n = self.radio.n.take_frame(&mut f); if n == 0 { break; } assert_eq!(bridge::FROM_GUEST.push(&f[..n]), n); }
            self.stack.step(&mut self.eth.sockets, Some(&mut self.wifi.sockets), &mut self.eth.iface, Some(&mut self.wifi.iface));
            self.radio.drain_host();
            self.eth.poll(self.now); self.wifi.poll(self.now); self.pc.poll(self.now); self.phone.poll(self.now);
            relay(&mut self.eth, &mut self.pc); relay(&mut self.pc, &mut self.eth);
            relay(&mut self.wifi, &mut self.phone); relay(&mut self.phone, &mut self.wifi);
        }
    }
}
fn serial(payload: &[u8]) -> Vec<u8> {
    let mut d = vec![0; 21]; d[..4].copy_from_slice(&((21 + payload.len()) as u32).to_le_bytes());
    d[6] = 1; d[16] = 0xc1; d[17] = payload.len() as u8; d.extend(payload); d
}

#[test]
fn station_ap_discovery_native_rx_dns_ntp_and_tcp_on_fake_lans() {
    let mut t = Test::new();
    // Configuration is delivered while powered down, not invented by core 0.
    t.pump(); let lan = t.radio.n.net.lan.unwrap();
    assert_eq!(lan.mask, [255, 255, 240, 0]); assert_eq!(lan.gateway, [10, 20, 16, 1]); assert_eq!(lan.dns, [10, 20, 30, 99]);
    t.radio.boot(); t.radio.command(0x8c80, &[0; 12]); t.radio.reply(0x0c80, 0);
    assert_eq!(t.radio.message().0, 0x0880); assert_eq!(t.radio.message().0, 0x1825);
    // A renewed resolver on the same address updates IPv4 without a fake
    // WLAN disconnection. Restore it before the DNS exchange below.
    for ip in [[10, 20, 30, 98], [10, 20, 30, 99]] {
        t.stack.dns_servers(&mut t.eth.sockets, 0, [ip.into()].into_iter()); t.pump();
        assert_eq!(t.radio.message().0, 0x1825);
        assert_eq!(t.radio.n.next_event_ns(), None);
    }
    let control = t.radio.socket(false); t.radio.bind(control, 50001);
    let serial_sd = t.radio.socket(false); t.radio.bind(serial_sd, 50002);
    let audio = t.radio.socket(false); t.radio.bind(audio, 50003);
    let pc = t.pc.udp(41000); let phone = t.phone.udp(42000);
    t.pump();
    // Two discovery requests arrive before either reply is sent. The last
    // interface seen on the port must not steal the other client's reply.
    let mut discovery = [0; 16]; discovery[0] = 16; discovery[4] = 3;
    t.pc.send(pc, [255; 4], 50001, &discovery); t.phone.send(phone, [10, 40, 0, 255], 50001, &discovery); t.pump();
    let first = t.radio.recv(control); let second = t.radio.recv(control);
    assert_eq!(first.0, discovery); assert_eq!(second.0, discovery);
    assert_ne!(first.1, second.1);
    discovery[4] = 4;
    for (_, ip, port) in [first, second] { t.radio.send(control, ip, port, &discovery); }
    t.pump();
    let (d, m) = t.pc.recv(pc); assert_eq!(d, discovery); assert_eq!(m.endpoint.addr, IpAddress::Ipv4([10, 20, 30, 10].into()));
    let (d, m) = t.phone.recv(phone); assert_eq!(d, discovery); assert_eq!(m.endpoint.addr, IpAddress::Ipv4([10, 40, 0, 10].into()));
    let read = serial(&[0xfe, 0xfe, 0xa4, 0xe0, 3, 0xfd]);
    t.pc.send(pc, [10, 20, 30, 10], 50002, &read); t.pump(); assert_eq!(t.radio.recv(serial_sd).0, read);
    let tx = serial(&[0xfe, 0xfe, 0xa4, 0xe0, 0x1c, 0, 1, 0xfd]);
    t.pc.send(pc, [10, 20, 30, 10], 50002, &tx); t.pump();
    let refused = t.radio.recv(serial_sd).0;
    assert_eq!(&refused[21..27], &[0xfe, 0xfe, 0xa4, 0xe0, 0xfa, 0xfd]);
    assert_eq!(refused[6..16], tx[6..16]);
    let mut pcm = vec![0; 48]; pcm[0] = 48; pcm[16] = 0x80;
    t.pc.send(pc, [10, 20, 30, 10], 50003, &pcm); t.pump();
    t.radio.command(0x940b, &[0xdc, 5, audio, 0x28]); t.radio.reply(0x100b, -11);
    t.radio.send(audio, [10, 20, 30, 99], 41000, &pcm); t.pump(); assert_eq!(t.pc.recv(pc).0, pcm);

    // Resolve a synthetic clock hostname using the actual smoltcp resolver.
    let dns = t.pc.udp(53); let name = b"clock.test";
    let mut q = (name.len() as u16).to_le_bytes().to_vec(); q.extend([2, 0]); q.extend(name);
    t.radio.command(0x9c20, &q); t.radio.reply(0x1c20, 0); t.pump();
    let (query, peer) = t.pc.recv(dns); let mut answer = query.clone();
    answer[2..4].copy_from_slice(&[0x81, 0x80]); answer[6..8].copy_from_slice(&1u16.to_be_bytes());
    answer.extend([0xc0, 0x0c, 0, 1, 0, 1, 0, 0, 0, 60, 0, 4, 10, 20, 30, 99]);
    t.pc.sockets.get_mut::<udp::Socket>(dns).send_slice(&answer, peer.endpoint).unwrap(); t.pump();
    assert_eq!(&t.radio.reply(0x1820, 0)[4..8], &[99, 30, 20, 10]);
    let ntp = t.pc.udp(123); let clock = t.radio.socket(false);
    let mut request = [0; 48]; request[0] = 0x23;
    t.radio.send(clock, [10, 20, 30, 99], 123, &request); t.pump();
    let (d, peer) = t.pc.recv(ntp); assert_eq!(d, request);
    request[0] = 0x24; request[40..44].copy_from_slice(&4_000_000_000u32.to_be_bytes());
    t.pc.sockets.get_mut::<udp::Socket>(ntp).send_slice(&request, peer.endpoint).unwrap(); t.pump();
    assert_eq!(t.radio.recv(clock).0, request);

    // TCP listener and accepted stream use real handshakes and byte queues.
    let listener = t.radio.socket(true); t.radio.bind(listener, 60000);
    t.radio.command(0x9405, &[listener, 1, 0, 0]); t.pump(); t.radio.reply(0x1405, 0);
    t.radio.command(0x9403, &[listener, 2, 0, 0]); t.radio.reply(0x1403, 0);
    let stream = t.pc.tcp();
    t.pc.sockets.get_mut::<tcp::Socket>(stream).connect(t.pc.iface.context(), (Ipv4Address::new(10, 20, 30, 10), 60000), 45000).unwrap();
    t.pump(); let (op, accepted) = t.radio.message(); assert_eq!(op, 0x1003); let child = accepted[0];
    t.pc.sockets.get_mut::<tcp::Socket>(stream).send_slice(b"hello").unwrap(); t.pump();
    t.radio.command(0x940a, &[3, 0, child, 0]); t.pump(); assert_eq!(&t.radio.reply(0x100a, 3)[4..7], b"hel");
    t.radio.command(0x940a, &[8, 0, child, 0]); t.pump(); assert_eq!(&t.radio.reply(0x100a, 2)[4..6], b"lo");
    t.radio.command(0x940c, &[2, 0, child, 0, b'o', b'k']); t.pump();
    let mut out = [0; 8]; assert_eq!(t.pc.sockets.get_mut::<tcp::Socket>(stream).recv_slice(&mut out).unwrap(), 2); assert_eq!(&out[..2], b"ok");
    t.pc.sockets.get_mut::<tcp::Socket>(stream).close(); t.pump();
    t.radio.command(0x940a, &[8, 0, child, 0]); t.pump(); t.radio.reply(0x100a, 0);

    // A cable loss selects Wi-Fi even while Ethernet retains its lease.
    t.stack.set_links(false, true, false); t.pump();
    assert_eq!(t.radio.message().0, 0x0881); assert_eq!(t.radio.message().0, 0x0880); assert_eq!(t.radio.message().0, 0x1825);
    assert_eq!(t.radio.n.net.lan.unwrap().ip, [10, 40, 0, 10]);
    t.radio.command(0x8cb4, &[2, 0, 0, 0]); t.radio.reply(0x0cb4, 0); t.radio.boot(); t.pump();
    assert_eq!(t.radio.message().0, 0x1825);
    let ap_control = t.radio.socket(false); t.radio.bind(ap_control, 50001); t.pump();
    discovery[4] = 3; t.phone.send(phone, [255; 4], 50001, &discovery); t.pump(); assert_eq!(t.radio.recv(ap_control).0, discovery);
    // Hibernate closes every firmware-owned native socket.
    t.radio.n.pins(t.radio.now, false, true); t.pump(); assert_eq!(bridge::OPEN.load(std::sync::atomic::Ordering::Relaxed), 0);
    t.stack.set_links(false, false, false); t.pump(); assert_eq!(t.radio.n.net.lan, None);
    assert_eq!(t.radio.n.next_event_ns(), None);
    assert_eq!(bridge::FROM_GUEST.len(), 0); assert_eq!(bridge::TO_GUEST.len(), 0);
}
