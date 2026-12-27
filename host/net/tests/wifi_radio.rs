//! Menu bytes → NWP → radio policy → driver boundary, plus a real smoltcp
//! DHCP client on a memory Ethernet link. All credentials are invented.
use bcm2710_net::{
    radio_dhcp::Server,
    radio_network::Network,
    wifi_radio::{Controller, Driver},
};
use hv_core::{
    udpframe,
    wifi_radio::{Action, Address, Ap, Credential, Feedback, Link, State},
};
use ic705::wlan::{self, Lan, Nwp};
use smoltcp::{
    iface::{Config, Interface, SocketHandle, SocketSet, SocketStorage},
    phy::{Device, DeviceCapabilities, Medium, RxToken, TxToken},
    socket::{dhcpv4, udp},
    time::Instant,
    wire::{EthernetAddress, HardwareAddress, Ipv4Address},
};
use std::{cell::RefCell, collections::VecDeque, rc::Rc};

struct Radio {
    n: Box<Nwp>,
    now: u64,
    link: Link,
}
impl Radio {
    fn new() -> Self {
        let mut r = Self {
            n: Box::new(Nwp::new()),
            now: 0,
            link: Link::new(),
        };
        r.restart();
        r
    }
    fn restart(&mut self) {
        self.n.pins(self.now, false, true);
        self.now += 1;
        self.n.pins(self.now, true, true);
        assert_eq!(self.message().0, wlan::OP_INIT_COMPLETE);
    }
    fn send(&mut self, op: u16, d: &[u8]) {
        let len = (d.len() + 3) & !3;
        let mut f = wlan::H2N_SYNC.to_le_bytes().to_vec();
        f.extend(op.to_le_bytes());
        f.extend((len as u16).to_le_bytes());
        f.extend(d);
        f.resize(8 + len, 0);
        for b in f {
            self.n.byte(self.now, b);
        }
    }
    fn command(&mut self, op: u16, d: &[u8]) -> Vec<u8> {
        self.send(op, d);
        let (got, a) = self.message();
        assert_eq!(got, op & 0x7fff);
        a
    }
    fn message(&mut self) -> (u16, Vec<u8>) {
        for _ in 0..10 {
            if self.n.irq() {
                break;
            }
            self.now = self
                .n
                .next_event_ns()
                .expect("message deadline")
                .max(self.now);
            self.n.step(self.now);
        }
        assert!(self.n.irq());
        for b in wlan::CNYS.to_le_bytes() {
            self.n.byte(self.now, b);
        }
        let h: Vec<_> = (0..16).map(|_| self.n.byte(self.now, 255)).collect();
        assert_eq!(&h[..4], &wlan::N2H_SYNC.to_le_bytes());
        let len = u16::from_le_bytes([h[6], h[7]]) as usize - 8;
        (
            u16::from_le_bytes([h[4], h[5]]),
            (0..len).map(|_| self.n.byte(self.now, 255)).collect(),
        )
    }
    fn set(&mut self, op: u16, id: u16, opt: u16, v: &[u8]) {
        let mut d = vec![0, 0];
        d.extend(id.to_le_bytes());
        d.extend(opt.to_le_bytes());
        d.extend((v.len() as u16).to_le_bytes());
        d.extend(v);
        assert_eq!(&self.command(op, &d)[..2], &[0, 0]);
    }
    fn join(&mut self, key: &[u8]) {
        let mut d = vec![2, 8, 0, 0, 0, 0, 0, 0, key.len() as u8];
        d.extend(b"LabSTA01");
        d.extend(key);
        assert_eq!(&self.command(0x8c80, &d)[..2], &[0, 0]);
    }
    fn step(&mut self, c: &mut Controller, d: &mut TestChip) {
        self.n.radio_service(self.now, &self.link);
        c.step(d, self.link.request().unwrap(), self.now / 1_000_000);
        self.feedback(c.feedback);
    }
    fn feedback(&mut self, f: Feedback) {
        self.link.report(f);
        self.n.radio_service(self.now, &self.link);
    }
    fn profile(&mut self) {
        let mut d = vec![2, 0, 8, 15, 0, 0, 0, 0, 0, 0, 12, 0];
        d.extend(b"LabSTA01");
        d.extend(b"fiction-key1");
        assert_eq!(&self.command(0x8c83, &d)[..2], &[0, 0]);
        self.command(0x8c86, &[0x10, 0, 1, 0]);
    }
    fn ap(&mut self) -> Ap {
        self.command(0x8cb4, &[2, 0, 0, 0]);
        self.restart();
        assert_eq!(
            self.message().0,
            0x1825,
            "bootstrap IP permits AP configuration"
        );
        self.set(0x8cb5, 0, 0, b"LabAP705");
        self.set(0x8cb5, 0, 6, &[2]);
        self.set(0x8cb5, 0, 7, b"fiction-key2");
        self.set(0x8cb5, 0, 3, &[6]);
        self.set(0x8cb5, 0, 19, &[1]);
        self.set(0x8cb5, 0, 26, &60u16.to_le_bytes());
        let mut lease = 4096u32.to_le_bytes().to_vec();
        lease.extend(u32::from_be_bytes([192, 168, 59, 10]).to_le_bytes());
        lease.extend(u32::from_be_bytes([192, 168, 59, 19]).to_le_bytes());
        self.set(0x9c0b, 2, 0, &lease);
        self.set(0x8432, 8, 4, &address_bytes(Address::AP));
        self.command(0x8c86, &[0x10, 0, 0, 0]);
        self.restart();
        let Action::AccessPoint(a) = self.n.radio_request().action else {
            panic!("AP request");
        };
        a
    }
}
fn address_bytes(a: Address) -> Vec<u8> {
    [a.ip, a.mask, a.gateway, a.dns]
        .into_iter()
        .flat_map(|v| u32::from_be_bytes(v).to_le_bytes())
        .collect()
}

/// A firmware command model, not a check of source text. Starting a BSS
/// requires infrastructure, WPA2/AES, a key, channel, SSID and WLC_UP.
#[derive(Default)]
struct Commands {
    ap: bool,
    up: bool,
    infra: bool,
    wsec: u32,
    auth: u32,
    channel: u32,
    key: Vec<u8>,
    ssid: Vec<u8>,
    limit: u32,
    reject: bool,
}
impl cyw43::ap::Control for Commands {
    fn ioctl(&mut self, cmd: u32, _: bool, b: &[u8], _: usize) -> cyw43::Result<Vec<u8>> {
        let value = || u32::from_le_bytes(b[..4].try_into().unwrap());
        match cmd {
            2 => self.up = true,
            3 => self.up = false,
            20 => self.infra = value() != 0,
            118 => self.ap = value() != 0,
            30 => self.channel = value(),
            134 => self.wsec = value(),
            165 => self.auth = value(),
            268 => {
                let n = u16::from_le_bytes(b[..2].try_into().unwrap()) as usize;
                self.key = b[4..4 + n].to_vec();
            }
            26 => {
                if self.reject {
                    return Err("test firmware refused BSS");
                }
                assert!(self.ap && self.up && self.infra);
                assert_eq!((self.wsec, self.auth), (4, 0x80));
                assert!(!self.key.is_empty());
                self.ssid = b[4..4 + value() as usize].to_vec();
            }
            _ => {}
        }
        Ok(vec![])
    }
    fn var(&mut self, name: &str, b: &[u8]) -> cyw43::Result<()> {
        if name == "maxassoc" {
            self.limit = u32::from_le_bytes(b.try_into().unwrap());
        }
        Ok(())
    }
}
struct TestChip {
    commands: Commands,
    ap: cyw43::ap::AccessPoint,
    joined: Option<Credential>,
    stops: usize,
    state: State,
    rssi: i16,
    held: bool,
}
impl Default for TestChip {
    fn default() -> Self {
        Self {
            commands: Commands::default(),
            ap: cyw43::ap::AccessPoint::new(),
            joined: None,
            stops: 0,
            state: State::Idle,
            rssi: -55,
            held: false,
        }
    }
}
impl Driver for TestChip {
    fn stop(&mut self) -> Result<(), &'static str> {
        if self.ap.running() {
            self.ap.stop(&mut self.commands)?;
        }
        self.joined = None;
        self.state = State::Idle;
        self.stops += 1;
        Ok(())
    }
    fn station(&mut self, c: Credential) -> Result<(), &'static str> {
        assert!(!self.commands.ap);
        self.state = if self.held {
            State::Joining
        } else if c.key() == b"fiction-key1" {
            State::Linked
        } else {
            State::Failed
        };
        self.joined = Some(c);
        Ok(())
    }
    fn ap(&mut self, a: Ap) -> Result<(), &'static str> {
        let credential = cyw43::station::Credential::new(a.credential.ssid(), a.credential.key())?;
        self.ap.start(
            &mut self.commands,
            cyw43::ap::Config {
                credential: &credential,
                channel: a.channel,
                hidden: a.hidden,
                max_stations: a.max_stations,
            },
        )?;
        self.state = State::Linked;
        Ok(())
    }
    fn poll(&mut self) -> Result<State, &'static str> {
        Ok(self.state)
    }
    fn rssi(&mut self) -> Result<i16, &'static str> {
        Ok(self.rssi)
    }
    fn stations(&mut self) -> Result<u8, &'static str> {
        Ok(1)
    }
}

#[test]
fn menu_station_credentials_status_rssi_and_real_address() {
    let mut r = Radio::new();
    let mut c = Controller::new();
    let mut d = TestChip::default();
    // A debug/control IP must never produce a radio connected event.
    r.n.set_lan(Some(Lan {
        ip: [10, 20, 30, 40],
        ..Lan::default()
    }));
    r.set(0x8432, 7, 1, &[]);
    r.restart();
    r.join(b"fiction-key1");
    r.step(&mut c, &mut d);
    let joined = d.joined.unwrap();
    assert_eq!(joined.ssid(), b"LabSTA01");
    assert_eq!(joined.key(), b"fiction-key1");
    assert_eq!(r.message().0, 0x0880);
    assert_eq!(
        r.n.next_event_ns(),
        None,
        "IPv4 waits for the radio interface's DHCP"
    );
    c.acquired(Some(Address {
        ip: [10, 1, 2, 3],
        gateway: [10, 1, 2, 1],
        dns: [10, 1, 2, 1],
        mask: [255, 255, 255, 0],
    }));
    r.feedback(c.feedback);
    assert_eq!(
        &r.message().1[..4],
        &u32::from_be_bytes([10, 1, 2, 3]).to_le_bytes()
    );
    let stats = r.command(0x8caf, &[]);
    assert_eq!(i16::from_le_bytes(stats[12..14].try_into().unwrap()), -55);
    d.state = State::Idle;
    r.step(&mut c, &mut d);
    assert_eq!(r.message().0, 0x0881);
    d.state = State::Failed;
    r.step(&mut c, &mut d);
    assert_eq!(r.n.next_event_ns(), None, "already disconnected");
    r.now += 10_000_000_000;
    r.step(&mut c, &mut d);
    assert_eq!(r.message().0, 0x0880);
    d.state = State::Failed;
    r.step(&mut c, &mut d);
    assert_eq!(r.message().0, 0x0881);
}

#[test]
fn stored_profile_autojoin_and_static_address_survive_nhib() {
    let mut r = Radio::new();
    let a = Address {
        ip: [192, 168, 50, 77],
        mask: [255, 255, 255, 0],
        gateway: [192, 168, 50, 1],
        dns: [192, 168, 50, 1],
    };
    r.set(0x8432, 7, 4, &address_bytes(a));
    r.profile();
    r.restart();
    let mut c = Controller::new();
    let mut d = TestChip::default();
    r.step(&mut c, &mut d);
    assert!(matches!(c.request.action,Action::Station { address: Some(x), .. } if x == a));
    c.acquired(c.address());
    r.feedback(c.feedback);
    assert_eq!(r.message().0, 0x0880);
    assert_eq!(r.message().0, 0x1825);
    assert_eq!(r.command(0x8433, &[0, 0, 7, 0, 0, 0, 16, 0])[4], 4);
}

#[test]
fn wrong_key_and_timeout_reach_firmware_without_success_or_retry() {
    for timeout in [false, true] {
        let mut r = Radio::new();
        let mut c = Controller::new();
        let mut d = TestChip {
            held: timeout,
            ..TestChip::default()
        };
        r.join(b"fiction-wrong");
        r.step(&mut c, &mut d);
        if timeout {
            r.now += 9_000_000_000;
            r.step(&mut c, &mut d);
        }
        let (op, a) = r.message();
        assert_eq!(op, 0x0881);
        assert_eq!(a[39], 15);
        assert_eq!(r.n.next_event_ns(), None);
        assert!(d.joined.is_none());
        let stops = d.stops;
        r.now += 60_000_000_000;
        r.step(&mut c, &mut d);
        assert_eq!(d.stops, stops);
        let reply = r.command(0x8c81, &[]);
        assert_eq!(i16::from_le_bytes(reply[..2].try_into().unwrap()), -2071);
    }
}

#[test]
fn no_settings_preserves_staged_path_and_64_hex_is_rejected() {
    let mut r = Radio::new();
    let mut c = Controller::new();
    let mut d = TestChip::default();
    r.step(&mut c, &mut d);
    assert!(matches!(c.request.action, Action::Fallback));
    assert_eq!(d.stops, 0);
    r.n.set_lan(Some(Lan {
        ip: [10, 0, 0, 9],
        ..Lan::default()
    }));
    r.command(0x8c80, &[]);
    assert_eq!(r.message().0, 0x0880);
    assert_eq!(r.message().0, 0x1825);
    r.restart();
    let mut raw = vec![2, 8, 0, 0, 0, 0, 0, 0, 64];
    raw.extend(b"LabSTA01");
    raw.extend([b'a'; 64]);
    assert_eq!(
        i16::from_le_bytes(r.command(0x8c80, &raw)[..2].try_into().unwrap()),
        -22
    );
    r.step(&mut c, &mut d);
    assert_eq!(c.feedback.state, State::Failed);
    assert!(d.joined.is_none());
}

type Queue = Rc<RefCell<VecDeque<Vec<u8>>>>;
struct Wire {
    rx: Queue,
    tx: Queue,
}
struct Rx(Vec<u8>);
struct Tx(Queue);
impl RxToken for Rx {
    fn consume<R, F: FnOnce(&[u8]) -> R>(self, f: F) -> R {
        f(&self.0)
    }
}
impl TxToken for Tx {
    fn consume<R, F: FnOnce(&mut [u8]) -> R>(self, len: usize, f: F) -> R {
        let mut b = vec![0; len];
        let result = f(&mut b);
        self.0.borrow_mut().push_back(b);
        result
    }
}
impl Device for Wire {
    type RxToken<'a> = Rx;
    type TxToken<'a> = Tx;
    fn receive(&mut self, _: Instant) -> Option<(Rx, Tx)> {
        self.rx
            .borrow_mut()
            .pop_front()
            .map(|b| (Rx(b), Tx(self.tx.clone())))
    }
    fn transmit(&mut self, _: Instant) -> Option<Tx> {
        Some(Tx(self.tx.clone()))
    }
    fn capabilities(&self) -> DeviceCapabilities {
        let mut c = DeviceCapabilities::default();
        c.medium = Medium::Ethernet;
        c.max_transmission_unit = 1514;
        c
    }
}
fn buffers() -> &'static mut [u8] {
    Box::leak(vec![0; 1200].into_boxed_slice())
}
fn metadata() -> &'static mut [udp::PacketMetadata] {
    Box::leak(vec![udp::PacketMetadata::EMPTY; 4].into_boxed_slice())
}
struct End {
    wire: Wire,
    iface: Interface,
    sockets: SocketSet<'static>,
    dhcp: SocketHandle,
}
impl End {
    fn new(mut wire: Wire, id: u8) -> Self {
        let mut config = Config::new(HardwareAddress::Ethernet(EthernetAddress([
            2, 0, 0, 0, 0, id,
        ])));
        config.random_seed = id as u64;
        let iface = Interface::new(config, &mut wire, Instant::ZERO);
        let storage = Box::leak(Box::new([const { SocketStorage::EMPTY }; 64]));
        let mut sockets = SocketSet::new(&mut storage[..]);
        let dhcp = sockets.add(dhcpv4::Socket::new());
        Self {
            wire,
            iface,
            sockets,
            dhcp,
        }
    }
    fn poll(&mut self, now: u64) {
        self.iface.poll(
            Instant::from_millis(now as i64),
            &mut self.wire,
            &mut self.sockets,
        );
    }
}

#[test]
fn ap_client_lease_stop_switch_back_and_stale_feedback() {
    let mut r = Radio::new();
    let config = r.ap();
    let mut c = Controller::new();
    let mut d = TestChip::default();
    r.step(&mut c, &mut d);
    assert_eq!((d.commands.channel, d.commands.limit), (6, 1));
    assert_eq!(d.commands.ssid, b"LabAP705");
    assert_eq!(d.commands.key, b"fiction-key2");
    let a: Queue = Default::default();
    let b: Queue = Default::default();
    let mut server = End::new(
        Wire {
            rx: a.clone(),
            tx: b.clone(),
        },
        1,
    );
    let mut client = End::new(Wire { rx: b, tx: a }, 2);
    let dhcp = Server::new(
        &mut server.sockets,
        buffers(),
        buffers(),
        metadata(),
        metadata(),
    );
    let mut network = Network::new(server.dhcp, dhcp);
    let mut leased = None;
    for now in 0..10_000 {
        network.prepare(&mut server.iface, &mut server.sockets, &c, true);
        server.poll(now);
        client.poll(now);
        network.finish(&mut server.iface, &mut server.sockets, &mut c, now / 1000);
        if let Some(dhcpv4::Event::Configured(x)) =
            client.sockets.get_mut::<dhcpv4::Socket>(client.dhcp).poll()
        {
            leased = Some((x.address, x.router));
            break;
        }
    }
    let lease = leased.expect("real DHCP client must obtain a lease");
    assert_eq!(lease.0.address(), Ipv4Address::from(config.first));
    assert_eq!(lease.0.prefix_len(), 24);
    assert_eq!(lease.1, Some(Ipv4Address::from(config.address.ip)));
    r.feedback(c.feedback);
    assert_eq!(r.message().0, 0x1825);
    assert_eq!(r.command(0x8433, &[0, 0, 3, 0, 0, 0, 1, 0])[8], 1);
    // Services are actual socket binds on this AP. Keep a separate debug
    // interface present and verify the radio reply returns over Wi-Fi.
    client.iface.update_ip_addrs(|a| {
        a.push(smoltcp::wire::IpCidr::Ipv4(lease.0)).unwrap();
    });
    let empty: Queue = Default::default();
    let mut debug = End::new(
        Wire {
            rx: empty.clone(),
            tx: empty,
        },
        3,
    );
    debug.iface.update_ip_addrs(|a| {
        a.push(smoltcp::wire::IpCidr::new(
            Ipv4Address::new(10, 20, 30, 1).into(),
            24,
        ))
        .unwrap();
    });
    let mut stack = bcm2710_net::guest_stack::Stack::new(&mut debug.sockets);
    stack.add_wifi(&mut server.sockets);
    let socket = r.command(0x9401, &[2, 2, 17, 0])[2];
    let port = 50001u16.to_be_bytes();
    r.command(
        0x9404,
        &[0, 0, socket, 0x20, port[0], port[1], 0, 0, 0, 0, 0, 0],
    );
    pump(&mut r, &mut stack, &mut debug, &mut server);
    let mut udp = udp::Socket::new(
        udp::PacketBuffer::new(metadata(), buffers()),
        udp::PacketBuffer::new(metadata(), buffers()),
    );
    udp.bind(40000).unwrap();
    let client_udp = client.sockets.add(udp);
    client
        .sockets
        .get_mut::<udp::Socket>(client_udp)
        .send_slice(b"hello", (Ipv4Address::from(config.address.ip), 50001))
        .unwrap();
    r.send(0x940b, &[5, 0, socket, 0]);
    for now in 10_000..10_100 {
        client.poll(now);
        server.poll(now);
        pump(&mut r, &mut stack, &mut debug, &mut server);
    }
    let (op, data) = r.message();
    assert_eq!(op, 0x100b);
    assert_eq!(&data[12..17], b"hello");
    let mut reply = vec![5, 0, socket, 0x20];
    reply.extend(40000u16.to_be_bytes());
    reply.extend([0, 0]);
    reply.extend(lease.0.address().octets());
    reply.extend(b"world");
    r.send(0x940d, &reply);
    for now in 10_100..10_200 {
        pump(&mut r, &mut stack, &mut debug, &mut server);
        server.poll(now);
        client.poll(now);
    }
    let (reply, peer) = client
        .sockets
        .get_mut::<udp::Socket>(client_udp)
        .recv()
        .unwrap();
    assert_eq!(reply, b"world");
    assert_eq!(
        peer.endpoint.addr,
        smoltcp::wire::IpAddress::Ipv4(Ipv4Address::from(config.address.ip))
    );
    let stale = c.feedback;
    r.command(0x8cb4, &[0, 0, 0, 0]);
    r.restart();
    r.join(b"fiction-key1");
    r.step(&mut c, &mut d);
    assert!(!d.commands.ap);
    assert_eq!((d.commands.wsec, d.commands.auth), (0, 0));
    network.prepare(&mut server.iface, &mut server.sockets, &c, true);
    assert!(
        !server
            .sockets
            .get::<udp::Socket>(network.server.handle)
            .is_open()
    );
    assert_eq!(server.iface.ipv4_addr(), None);
    r.n.radio_feedback(stale);
    assert_eq!(r.message().0, 0x0880);
    assert_eq!(r.n.next_event_ns(), None);
    r.n.pins(r.now, false, true);
    r.step(&mut c, &mut d);
    assert!(d.joined.is_none());
}

fn pump(
    r: &mut Radio,
    stack: &mut bcm2710_net::guest_stack::Stack,
    debug: &mut End,
    wifi: &mut End,
) {
    use bcm2710_net::guest_udp::{FROM_GUEST, TO_GUEST};
    let mut frame = [0; udpframe::MAX];
    loop {
        let n = r.n.take_frame(&mut frame);
        if n == 0 {
            break;
        }
        assert_eq!(FROM_GUEST.push(&frame[..n]), n);
    }
    stack.step(
        &mut debug.sockets,
        Some(&mut wifi.sockets),
        &mut debug.iface,
        Some(&mut wifi.iface),
    );
    while TO_GUEST.len() >= udpframe::HEADER {
        TO_GUEST.pop(&mut frame[..udpframe::HEADER]);
        let h = udpframe::Header::decode(&frame).unwrap();
        let n = h.len as usize;
        TO_GUEST.pop(&mut frame[udpframe::HEADER..udpframe::HEADER + n]);
        r.n.feed(r.now, h, &frame[udpframe::HEADER..udpframe::HEADER + n]);
    }
}

#[test]
fn ap_firmware_failure_unwinds_role_and_reports_failure() {
    let mut r = Radio::new();
    r.ap();
    let mut c = Controller::new();
    let mut d = TestChip::default();
    d.commands.reject = true;
    r.step(&mut c, &mut d);
    assert_eq!(c.feedback.state, State::Failed);
    assert!(!d.ap.running());
    assert!(!d.commands.ap);
}

#[test]
fn scan_results_are_cached_bounded_and_do_not_become_settings() {
    let mut r = Radio::new();
    r.command(0x8c86, &[0x20, 0, 3, 4, 3, 0, 0, 0]);
    r.n.radio_service(r.now, &r.link);
    assert!(r.link.scan_wanted());
    let mut scan = hv_core::wifi_radio::Scan::EMPTY;
    scan.count = 1;
    scan.entries[0][..8].copy_from_slice(b"LabSTA01");
    scan.entries[0][38] = 8;
    scan.entries[0][39] = (-55i8) as u8;
    r.link.scan_report(scan);
    r.n.radio_service(r.now, &r.link);
    let result = r.command(0x8c8c, &[0, 30, 0, 0]);
    assert_eq!(result[0], 1);
    assert_eq!(&result[4..12], b"LabSTA01");
    assert!(matches!(r.n.radio_request().action, Action::Fallback));
    assert_eq!(r.command(0x8c8c, &[31, 30, 0, 0])[0], 0);
}

#[test]
fn radio_dhcp_releases_slots_for_recovery_ap_and_repeated_handoffs() {
    let mut storage = [const { SocketStorage::EMPTY }; 2];
    let mut sockets = SocketSet::new(&mut storage[..]);
    for _ in 0..4 {
        let mut recovery = udp::Socket::new(udp::PacketBuffer::new(metadata(), buffers()), udp::PacketBuffer::new(metadata(), buffers()));
        recovery.bind(67).unwrap();
        let debug_dhcp = sockets.add(recovery);
        assert_eq!(sockets.iter().count(), 1);
        sockets.remove(debug_dhcp);
        let client = sockets.add(dhcpv4::Socket::new());
        let server = Server::new(&mut sockets, buffers(), buffers(), metadata(), metadata());
        let network = Network::new(client, server);
        assert_eq!(sockets.iter().count(), 2);
        network.release(&mut sockets);
        assert_eq!(sockets.iter().count(), 0, "neither DHCP handle may survive the handoff");
    }
}
