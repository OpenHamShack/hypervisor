//! Execute settings, DHCP and protected TCP against in-memory Ethernet.
include!("support/settings_ethernet.rs");
use bcm2710_net::{
    access, ctl,
    settings::{self, AddressMode, Settings, Text},
};
use smoltcp::socket::dhcpv4;
#[test]
fn static_ip_is_applied_without_dhcp_traffic_and_bad_input_restores_dhcp() {
    let rx = Frames::default();
    let tx = Frames::default();
    let mut nic = Nic { rx, tx: tx.clone() };
    let mut iface = interface(&mut nic, 2);
    let mut store = [SocketStorage::EMPTY];
    let mut sockets = SocketSet::new(&mut store[..]);
    let mut dhcp = sockets.add(dhcpv4::Socket::new());
    let mut mode = AddressMode::default();
    let mut cfg = Settings::default();
    settings::change(&mut cfg, "net ip builtin 10.0.0.9/24 10.0.0.1 10.0.0.1").unwrap();
    for ms in 0..4 {
        assert!(!mode.apply(cfg.ip[0], &mut iface, &mut sockets, dhcp));
        iface.poll(Instant::from_millis(ms), &mut nic, &mut sockets);
        mode.restore(&mut sockets, &mut dhcp);
    }
    assert_eq!(iface.ipv4_addr(), Some(Ipv4Address::new(10, 0, 0, 9)));
    assert!(tx.borrow().is_empty(), "no DHCP packets in static mode");
    assert!(
        settings::change(&mut cfg, "net ip builtin 10.0.0.0/24 10.0.0.1 0.0.0.0")
            .unwrap()
            .is_some()
    );
    assert!(mode.apply(cfg.ip[0], &mut iface, &mut sockets, dhcp));
    assert_eq!(iface.ipv4_addr(), None);
    iface.poll(Instant::from_millis(10), &mut nic, &mut sockets);
    assert!(!tx.borrow().is_empty(), "DHCP discovery resumed");
}
#[test]
fn guarded_tcp_requires_auth_rate_limits_wrong_pin_and_does_not_echo_it() {
    let mut cfg = Settings::default();
    cfg.access = 1;
    cfg.pin = Text::new("invented-42").unwrap();
    settings::initialize(Ok(Some(cfg))).unwrap();
    let (ab, ba) = (Frames::default(), Frames::default());
    let mut a = Nic {
        rx: ba.clone(),
        tx: ab.clone(),
    };
    let mut b = Nic { rx: ab, tx: ba };
    let (mut ia, mut ib) = (interface(&mut a, 1), interface(&mut b, 2));
    let (mut sa, mut sb) = ([SocketStorage::EMPTY], [SocketStorage::EMPTY]);
    let (mut server, mut client) = (SocketSet::new(&mut sa[..]), SocketSet::new(&mut sb[..]));
    let h = server.add(socket(2048));
    let c = client.add(socket(2048));
    server.get_mut::<tcp::Socket>(h).listen(7302).unwrap();
    client
        .get_mut::<tcp::Socket>(c)
        .connect(ib.context(), (Ipv4Address::new(10, 0, 0, 1), 7302), 40000)
        .unwrap();
    let mut guard = access::Guard::new();
    let link = bcm2710_net::links::Link::<2048, 4096>::new();
    let mut connected = false;
    let mut seen = Vec::new();
    let mut replies = Vec::new();
    for now in 1..160 {
        if now == 100 {
            cfg.volume = 37;
            settings::publish(cfg).unwrap();
        }
        if now == 120 {
            cfg.pin = Text::new("invented-new-43").unwrap();
            settings::update("access token invented-new-43", |_| Ok(())).unwrap();
        }
        ia.poll(Instant::from_millis(now), &mut a, &mut server);
        ib.poll(Instant::from_millis(now), &mut b, &mut client);
        let peer = client.get_mut::<tcp::Socket>(c);
        if peer.can_send() {
            let line: Option<&[u8]> = match now {
                20 => Some(b"press POWER\n"),
                30 => Some(b"auth invented-wrong\n"),
                40 => Some(b"auth invented-42\n"),
                50 => Some(b"auth xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx\n"),
                75 => Some(b"auth inven"),
                80 => Some(b"ted-42\npress POWER\n"),
                110 | 130 => Some(b"press POWER\n"),
                _ => None,
            };
            if let Some(line) = line {
                peer.send_slice(line).unwrap();
            }
        }
        bcm2710_net::usb_service::step_guarded_at(
            server.get_mut::<tcp::Socket>(h),
            7302,
            &mut connected,
            &link,
            &mut guard,
            if now >= 80 { 2000 } else { 0 },
        );
        if now < 80 {
            assert!(!link.is_connected());
            assert_eq!(
                link.clients.load(std::sync::atomic::Ordering::Relaxed),
                0,
                "no guest notification before auth"
            );
        }
        let mut bytes = [0; 128];
        let n = link.to_radio.pop(&mut bytes);
        seen.extend_from_slice(&bytes[..n]);
        let peer = client.get_mut::<tcp::Socket>(c);
        if peer.can_recv() {
            peer.recv(|b| {
                replies.extend_from_slice(b);
                (b.len(), ())
            })
            .unwrap();
        }
    }
    assert_eq!(seen, b"press POWER\npress POWER\n");
    let reply = String::from_utf8(replies).unwrap();
    assert!(reply.contains("ok authenticated"));
    assert!(!reply.contains("invented"));
    assert_eq!(
        reply.matches("ok authenticated").count(),
        1,
        "early correct attempt is rate limited"
    );
    assert!(!access::native_allowed([10, 0, 0, 2]));
    control_port_token_gate();
    settings::update("access open", |_| Ok(())).unwrap();
}

fn control_port_token_gate() {
    let peer = [10, 0, 0, 2];
    let mut session = access::Session::new();
    // This is the same gate the hardware dispatcher calls before parsing.
    for line in [
        "info", "read ram 0 4", "read flash 0 4", "settings get",
        "card get radios/host.settings", "pick ic705", "put radios/ic705.img 4 0 tag",
        "install 4 0 tag", "rf ic705 off", "not even a valid command",
    ] {
        assert_eq!(session.control(line.as_bytes(), peer, 100_000), Err("authentication required"));
    }
    assert_eq!(session.control(b"auth invented-wrong", peer, 100_000), Err("authentication failed"));
    assert_eq!(session.control(b"info", peer, 100_000), Err("authentication required"));
    assert_eq!(session.control(b"auth invented-new-43\r", peer, 200_000), Ok(true));
    assert_eq!(session.control(b"read ram 0 4", peer, 200_000), Ok(false));
    assert_eq!(access::Session::new().control(b"info", peer, 200_000), Err("authentication required"));
    settings::update("access token invented-replacement", |_| Ok(())).unwrap();
    assert_eq!(session.control(b"read ram 0 4", peer, 200_000), Err("authentication required"));
    assert_eq!(session.control(b"auth \x01", peer, 200_000), Err("invalid authentication request"));
    settings::update("access hosts 10.0.0.2", |_| Ok(())).unwrap();
    assert_eq!(session.control(b"info", peer, 200_000), Ok(false));
    assert_eq!(session.control(b"auth irrelevant", [10, 0, 0, 3], 200_000), Err("authentication required"));
    settings::update("access open", |_| Ok(())).unwrap();
    assert_eq!(access::Session::new().control(b"info", peer, 200_000), Ok(false));
}
#[test]
fn control_mutation_classification_is_independent_of_connection_authentication() {
    for line in [
        "info",
        "read lcd 0 4",
        "read log 0 1",
        "settings get",
        "display status",
        "access status",
        "system status",
        "wifi list",
        "iq status",
        "genet status",
    ] {
        assert!(
            !ctl::writes(&ctl::parse(line.as_bytes()).unwrap()),
            "{line}"
        );
    }
    for line in [
        "pick ic705",
        "net ip builtin dhcp",
        "net hostname test-pi",
        "audio out usb off",
        "display brightness 30",
        "access pin invented-42",
        "access token invented-42",
        "system reset confirm",
        "wifi scan",
        "wifi priority 1 0",
        "deck light 40",
        "iq stop",
        "genet test 1",
    ] {
        assert!(ctl::writes(&ctl::parse(line.as_bytes()).unwrap()), "{line}");
    }
    assert!(!format!("{:?}", ctl::parse(b"auth invented-42").unwrap()).contains("invented"));
}
