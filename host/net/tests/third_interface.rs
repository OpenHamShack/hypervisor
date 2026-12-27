//! Three independent smoltcp interfaces, real DHCP exchanges, and the
//! production service byte mover reached by TCP over USB's frame queues.
#![cfg(feature = "usb-eth")]
use bcm2710_net::{
    ctl,
    links::Link,
    usb_ether::{Frames, Lease, Nic},
    usb_service,
};
use smoltcp::{
    iface::{Config, Interface, SocketHandle, SocketSet, SocketStorage},
    phy::ChecksumCapabilities,
    socket::{dhcpv4, tcp},
    time::Instant,
    wire::*,
};

struct Rig {
    frames: Frames,
    iface: Interface,
    sockets: SocketSet<'static>,
    dhcp: SocketHandle,
    lease: Lease,
    mac: EthernetAddress,
}
impl Rig {
    fn new(last: u8) -> Self {
        let mac = EthernetAddress([2, 0x95, 0x17, 0x90, 0, last]);
        let mut frames = Frames::new();
        frames.linked = true;
        let mut rx = [0; 2048];
        let mut nic = Nic {
            frames: &mut frames,
            rx: &mut rx,
        };
        let mut cfg = Config::new(HardwareAddress::Ethernet(mac));
        cfg.random_seed = last as u64;
        let iface = Interface::new(cfg, &mut nic, Instant::from_micros(0));
        let storage = Box::leak(Box::new([const { SocketStorage::EMPTY }; 64]));
        let mut sockets = SocketSet::new(&mut storage[..]);
        let dhcp = sockets.add(dhcpv4::Socket::new());
        Self {
            frames,
            iface,
            sockets,
            dhcp,
            lease: Lease::default(),
            mac,
        }
    }
    fn poll(&mut self, now: i64) {
        let mut rx = [0; 2048];
        let mut nic = Nic {
            frames: &mut self.frames,
            rx: &mut rx,
        };
        self.iface
            .poll(Instant::from_micros(now), &mut nic, &mut self.sockets);
        if let Some(e) = self.sockets.get_mut::<dhcpv4::Socket>(self.dhcp).poll() {
            self.lease.event(&mut self.iface, e);
        }
    }
    fn take(&mut self) -> Option<Vec<u8>> {
        let mut b = [0; 2048];
        self.frames.outgoing(&mut b).map(|n| b[..n].to_vec())
    }
}
fn dhcp(frame: &[u8]) -> (DhcpMessageType, u32, EthernetAddress) {
    let e = EthernetFrame::new_checked(frame).unwrap();
    let ip = Ipv4Packet::new_checked(e.payload()).unwrap();
    let udp = UdpPacket::new_checked(ip.payload()).unwrap();
    let packet = DhcpPacket::new_checked(udp.payload()).unwrap();
    let d = DhcpRepr::parse(&packet).unwrap();
    (d.message_type, d.transaction_id, d.client_hardware_address)
}
fn answer(request: &[u8], kind: DhcpMessageType, ip: Ipv4Address) -> Vec<u8> {
    let (_, xid, mac) = dhcp(request);
    let server = Ipv4Address::new(192, 168, 7, 1);
    let d = DhcpRepr {
        message_type: kind,
        transaction_id: xid,
        secs: 0,
        client_hardware_address: mac,
        client_ip: Ipv4Address::UNSPECIFIED,
        your_ip: ip,
        server_ip: server,
        router: Some(server),
        subnet_mask: Some(Ipv4Address::new(255, 255, 255, 0)),
        relay_agent_ip: Ipv4Address::UNSPECIFIED,
        broadcast: true,
        requested_ip: None,
        client_identifier: None,
        server_identifier: Some(server),
        parameter_request_list: None,
        dns_servers: None,
        max_size: None,
        lease_duration: Some(120),
        renew_duration: None,
        rebind_duration: None,
        additional_options: &[],
    };
    let len = d.buffer_len();
    let mut b = vec![0; 14 + 20 + 8 + len];
    let mut e = EthernetFrame::new_unchecked(&mut b[..]);
    e.set_dst_addr(EthernetAddress::BROADCAST);
    e.set_src_addr(EthernetAddress([2, 1, 2, 3, 4, 5]));
    e.set_ethertype(EthernetProtocol::Ipv4);
    let iprepr = Ipv4Repr {
        src_addr: d.server_ip,
        dst_addr: Ipv4Address::BROADCAST,
        next_header: IpProtocol::Udp,
        payload_len: 8 + len,
        hop_limit: 64,
    };
    let mut ipv4 = Ipv4Packet::new_unchecked(e.payload_mut());
    iprepr.emit(&mut ipv4, &ChecksumCapabilities::default());
    let mut udp = UdpPacket::new_unchecked(ipv4.payload_mut());
    UdpRepr {
        src_port: 67,
        dst_port: 68,
    }
    .emit(
        &mut udp,
        &iprepr.src_addr.into(),
        &iprepr.dst_addr.into(),
        len,
        |buf| d.emit(&mut DhcpPacket::new_unchecked(buf)).unwrap(),
        &ChecksumCapabilities::default(),
    );
    b
}
fn lease(r: &mut Rig, last: u8) {
    r.poll(0);
    let discover = r.take().expect("discover");
    assert_eq!(dhcp(&discover).0, DhcpMessageType::Discover);
    assert_eq!(dhcp(&discover).2, r.mac);
    let ip = Ipv4Address::new(192, 168, 7, last);
    assert!(
        r.frames
            .received(&answer(&discover, DhcpMessageType::Offer, ip))
    );
    r.poll(1000);
    let request = r.take().expect("request");
    assert_eq!(dhcp(&request).0, DhcpMessageType::Request);
    assert!(
        r.frames
            .received(&answer(&request, DhcpMessageType::Ack, ip))
    );
    r.poll(2000);
    assert_eq!(r.iface.ipv4_addr(), Some(ip));
    assert_eq!(r.lease.address, Some((ip.octets(), 24, [192, 168, 7, 1])));
}
fn tcp_socket() -> tcp::Socket<'static> {
    let rx = Box::leak(Box::new([0; 2048]));
    let tx = Box::leak(Box::new([0; 2048]));
    tcp::Socket::new(
        tcp::SocketBuffer::new(&mut rx[..]),
        tcp::SocketBuffer::new(&mut tx[..]),
    )
}
fn relay(a: &mut Rig, b: &mut Rig) {
    while let Some(f) = a.take() {
        assert!(b.frames.received(&f));
    }
}
#[test]
fn third_dhcp_and_service_work_with_distinct_addresses() {
    let mut rigs = [Rig::new(1), Rig::new(2), Rig::new(3)];
    for (i, r) in rigs.iter_mut().enumerate() {
        lease(r, 20 + i as u8);
    }
    let [eth, wifi, mut usb] = rigs;
    assert_ne!(eth.iface.ipv4_addr(), usb.iface.ipv4_addr());
    assert_ne!(wifi.iface.hardware_addr(), usb.iface.hardware_addr());
    let mut client = Rig::new(4);
    lease(&mut client, 23);
    let service = usb.sockets.add(tcp_socket());
    let peer = client.sockets.add(tcp_socket());
    let link = Link::<2048, 4096>::new();
    let mut connected = false;
    usb_service::step(usb.sockets.get_mut(service), 7300, &mut connected, &link);
    client
        .sockets
        .get_mut::<tcp::Socket>(peer)
        .connect(
            client.iface.context(),
            (usb.iface.ipv4_addr().unwrap(), 7300),
            40000,
        )
        .unwrap();
    let mut sent = false;
    let mut got = Vec::new();
    for n in 1..300 {
        let now = 3000 + n * 1000;
        client.poll(now);
        relay(&mut client, &mut usb);
        usb.poll(now);
        usb_service::step(usb.sockets.get_mut(service), 7300, &mut connected, &link);
        if connected && !sent {
            client
                .sockets
                .get_mut::<tcp::Socket>(peer)
                .send_slice(b"probe")
                .unwrap();
            sent = true;
        }
        let mut b = [0; 32];
        let count = link.to_radio.pop(&mut b);
        if count != 0 {
            assert_eq!(&b[..count], b"probe");
            assert_eq!(link.from_radio.push(b"reply"), 5);
        }
        relay(&mut usb, &mut client);
        let s = client.sockets.get_mut::<tcp::Socket>(peer);
        if s.can_recv() {
            let n = s.recv_slice(&mut b).unwrap();
            got.extend_from_slice(&b[..n]);
        }
        if got == b"reply" {
            break;
        }
    }
    assert!(sent && connected);
    assert_eq!(got, b"reply");
    usb.frames.clear();
    use smoltcp::phy::Device;
    assert!(
        Nic {
            frames: &mut usb.frames,
            rx: &mut [0; 2048]
        }
        .transmit(Instant::from_micros(0))
        .is_none()
    );
    // Removing USB cannot replace either of the other two leases.
    assert_eq!(eth.lease.address.unwrap().0, [192, 168, 7, 20]);
    assert_eq!(wifi.lease.address.unwrap().0, [192, 168, 7, 21]);
}
#[test]
fn usb_note_is_private_crc_checked_and_survives_initial_dhcp_event() {
    let a = ([192, 168, 7, 22], 24, [192, 168, 7, 1]);
    let n = ctl::usb_note(a.0, a.1, a.2);
    assert_eq!(ctl::read_usb_note(&n), Some(a));
    assert!(ctl::read_net_note(&n).is_none() && ctl::read_wifi_note(&n).is_none());
    assert!(ctl::read_usb_note(&ctl::net_note(a.0, a.1, a.2)).is_none());
    let mut bad = n;
    bad[8] ^= 1;
    assert!(ctl::read_usb_note(&bad).is_none());
    let mut r = Rig::new(3);
    r.lease.kept(&mut r.iface, a);
    r.poll(0);
    assert_eq!(r.lease.address, Some(a));
    assert_eq!(r.iface.ipv4_addr().unwrap().octets(), a.0);
}

#[cfg(feature = "guest-udp")]
#[test]
fn saved_roles_move_real_guest_listeners_and_keep_debug_off_radio() {
    use bcm2710_net::{guest_stack::Stack, guest_udp as g, roles::{self, Layout, Role}};
    use hv_core::{udpframe::{self, Header}, guestnet};
    use core::sync::atomic::Ordering;
    let mut eth = Rig::new(10);
    let mut usb = Rig::new(11);
    lease(&mut eth, 30); lease(&mut usb, 31);
    let mut stack = Stack::new(&mut eth.sockets);
    stack.add_usb(&mut usb.sockets);
    let request = |kind, port, remote| {
        let mut b = [0; udpframe::MAX];
        let n = udpframe::put(&mut b, Header { kind, port, len: 0, peer: [0; 4], peer_port: remote }, &[]);
        g::FROM_GUEST.push(&b[..n]);
    };
    roles::apply(Layout::Split);
    roles::PRESENT.store(false, Ordering::Relaxed);
    request(udpframe::BIND, 50001, 0);
    request(guestnet::LISTEN, 1, 50002);
    fn step(stack: &mut Stack, eth: &mut Rig, usb: &mut Rig) {
        stack.step_three(&mut eth.sockets, None, &mut usb.sockets, &mut eth.iface, None, Some(&mut usb.iface));
    }
    fn listeners(r: &Rig) -> (bool, bool) {
        let udp = r.sockets.iter().any(|(_, s)| matches!(s, smoltcp::socket::Socket::Udp(s) if s.endpoint().port == 50001));
        let tcp = r.sockets.iter().any(|(_, s)| matches!(s, smoltcp::socket::Socket::Tcp(s) if s.is_listening() && s.listen_endpoint().port == 50002));
        (udp, tcp)
    }
    step(&mut stack, &mut eth, &mut usb);
    assert_eq!(roles::policy().role(0), Role::Both);
    assert_eq!(listeners(&eth), (true, true));
    assert_eq!(listeners(&usb), (false, false));
    // Hot-plug transfers already-open guest sockets, without a guest rebind.
    roles::PRESENT.store(true, Ordering::Relaxed);
    step(&mut stack, &mut eth, &mut usb);
    assert_eq!(roles::policy().role(0), Role::Debug);
    assert_eq!(listeners(&eth), (false, false));
    assert_eq!(listeners(&usb), (true, true));
    // Real TCP control listeners use the same pre-poll gate as production.
    for r in [&mut eth, &mut usb] {
        let h = r.sockets.add(tcp_socket());
        r.sockets.get_mut::<tcp::Socket>(h).listen(7305).unwrap();
        let role = if r.mac == EthernetAddress([2,0x95,0x17,0x90,0,10]) { roles::policy().role(0) } else { roles::policy().role(2) };
        roles::gate_tcp(r.sockets.get_mut(h), role.debug());
        assert_eq!(r.sockets.get::<tcp::Socket>(h).is_listening(), role.debug());
    }
    // DNS from the guest selects the radio interface even when debug has
    // a perfectly good lease and DNS server of its own.
    stack.dns_servers(&mut eth.sockets, 0, [Ipv4Address::new(192,168,7,1)].into_iter());
    stack.dns_servers(&mut usb.sockets, 2, [Ipv4Address::new(192,168,7,1)].into_iter());
    let query = |id| {
        let mut b = [0; udpframe::MAX];
        let n = udpframe::put(&mut b, Header { kind: guestnet::DNS, port: id, len: 0, peer: [0;4], peer_port: 0 }, b"example.test");
        g::FROM_GUEST.push(&b[..n]);
    };
    fn learn_server(r: &mut Rig) {
        let mut bytes = [0u8; 42];
        let mut e = EthernetFrame::new_unchecked(&mut bytes[..]);
        e.set_dst_addr(r.mac); e.set_src_addr(EthernetAddress([2,1,2,3,4,5])); e.set_ethertype(EthernetProtocol::Arp);
        ArpRepr::EthernetIpv4 { operation: ArpOperation::Reply,
            source_hardware_addr: EthernetAddress([2,1,2,3,4,5]), source_protocol_addr: Ipv4Address::new(192,168,7,1),
            target_hardware_addr: r.mac, target_protocol_addr: r.iface.ipv4_addr().unwrap(),
        }.emit(&mut ArpPacket::new_unchecked(e.payload_mut()));
        r.frames.received(&bytes); r.poll(9000);
        while r.take().is_some() {}
    }
    learn_server(&mut eth); learn_server(&mut usb);
    query(40); step(&mut stack, &mut eth, &mut usb);
    eth.poll(10000); usb.poll(10000);
    fn dns_packets(r: &mut Rig) -> Vec<Vec<u8>> {
        let mut found = Vec::new();
        while let Some(b) = r.take() {
            let e = EthernetFrame::new_checked(b.as_slice()).unwrap();
            if e.ethertype() != EthernetProtocol::Ipv4 { continue; }
            let ip = Ipv4Packet::new_checked(e.payload()).unwrap();
            if ip.next_header() != IpProtocol::Udp { continue; }
            let udp = UdpPacket::new_checked(ip.payload()).unwrap();
            if udp.dst_port() == 53 { found.push(b); }
        }
        found
    }
    assert!(dns_packets(&mut eth).is_empty(), "DNS must not use debug");
    let dns = dns_packets(&mut usb);
    assert_eq!(dns.len(), 1);
    assert_eq!(EthernetFrame::new_checked(dns[0].as_slice()).unwrap().src_addr(), usb.mac);

    // Cable loss cannot put radio listeners back on the debug interface.
    usb.frames.clear();
    step(&mut stack, &mut eth, &mut usb);
    assert_eq!(listeners(&eth), (false, false));
    assert_eq!(listeners(&usb), (true, true));
    usb.frames.linked = true;
    step(&mut stack, &mut eth, &mut usb);
    assert_eq!(listeners(&usb), (true, true));
    roles::apply(Layout::Single);
    step(&mut stack, &mut eth, &mut usb);
    let mut response = [0; udpframe::MAX];
    let mut cancelled = false;
    while g::TO_GUEST.len() >= udpframe::HEADER {
        g::TO_GUEST.pop(&mut response[..udpframe::HEADER]);
        let h = Header::decode(&response).unwrap();
        g::TO_GUEST.pop(&mut response[..h.len as usize]);
        cancelled |= h.kind == guestnet::DNS_RESULT && h.port == 40;
    }
    assert!(cancelled, "a role change completes the old DNS operation");
    query(41); step(&mut stack, &mut eth, &mut usb);
    assert_eq!(g::TO_GUEST.len(), 0, "a fresh DNS request remains pending rather than busy/error");

    assert_eq!(listeners(&eth), (true, true));
    assert_eq!(listeners(&usb), (false, false));
    roles::apply(Layout::Split);
    roles::PRESENT.store(false, Ordering::Relaxed);
    step(&mut stack, &mut eth, &mut usb);
    assert_eq!(listeners(&eth), (true, true));
    assert_eq!(listeners(&usb), (false, false));
}

#[test]
fn radio_dhcp_uses_adapter_mac_and_model_hostname_on_the_wire() {
    use bcm2710_net::roles;
    for (radio, name) in [("IC-705", b"IC-705".as_slice()), ("IC-9700", b"IC-9700".as_slice())] {
        let mut r = Rig::new(12);
        r.sockets.get_mut::<dhcpv4::Socket>(r.dhcp).set_outgoing_options(roles::dhcp_options(radio));
        r.poll(0);
        let discover = r.take().unwrap();
        assert_eq!(dhcp(&discover).2, r.mac);
        let eth = EthernetFrame::new_checked(discover.as_slice()).unwrap();
        let ip = Ipv4Packet::new_checked(eth.payload()).unwrap();
        let udp = UdpPacket::new_checked(ip.payload()).unwrap();
        let mut option = vec![12, name.len() as u8]; option.extend_from_slice(name);
        assert!(udp.payload().windows(option.len()).any(|w| w == option));
    }
}
