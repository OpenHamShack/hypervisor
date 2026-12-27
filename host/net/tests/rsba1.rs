#![cfg(feature = "rsba1")]
#[allow(dead_code)] // hv's module; each test uses a part of it
#[path = "../../../hv/src/netlink/stream.rs"]
mod stream;
#[path = "../../../crates/rsba1/tests/common/mod.rs"]
#[allow(dead_code)]
mod wire;

use bcm2710_net::{links::Link, rsba1::Lan};
use std::collections::VecDeque;
use stream::{Client, Port, Stream};
use wire::{ANSWER, READ};

impl Client for Link<2048, 4096> {
    fn read(&self, out: &mut [u8]) -> usize {
        self.to_radio.pop(out)
    }
    fn room(&self) -> usize {
        self.from_radio.free()
    }
    fn write(&self, data: &[u8]) -> usize {
        self.from_radio.push(data)
    }
}
#[derive(Default)]
struct Radio {
    bytes: VecDeque<u8>,
    commands: Vec<Vec<u8>>,
}
impl Port for Radio {
    fn civ_room(&self) -> usize {
        2048
    }
    fn civ_feed(&mut self, data: &[u8]) -> usize {
        if data.is_empty() {
            return 0;
        }
        self.commands.push(data.to_vec());
        self.bytes.extend(data); // SCIF0 echo
        if data == READ {
            self.bytes.extend(ANSWER);
        } else if data.len() >= 6 && data[3] == input::civ::ME {
            let mut reply = vec![0xfe, 0xfe, input::civ::ME, 0x94];
            reply.extend(&data[4..data.len() - 1]);
            reply.extend([1, 0xfd]);
            self.bytes.extend(reply);
        }
        data.len()
    }
    fn civ_take(&mut self) -> Option<u8> {
        self.bytes.pop_front()
    }
}

#[test]
fn rsba1_tcp_and_deck_share_the_existing_byte_mover_without_cutting_frames() {
    let bus = Link::new();
    let tcp = Link::new();
    tcp.connected();
    let mut s = wire::server();
    let mut lan = Lan::new(&mut s, &bus, &tcp);
    let mut client = wire::Client::new(42, 1);
    client.start(lan.server, 0);
    let mut stream = Stream::new(Some(&input::deck::IC7300));
    let mut radio = Radio::default();
    let mut seen = 0;
    let mut state = Vec::new();
    let mut rs_answer = false;
    let mut buf = [0; 4096];
    // A TCP half-frame waits while the RS-BA1 frequency read goes whole.
    tcp.to_radio.push(&READ[..4]);
    let p = client.serial(None, READ);
    client.send(lan.server, 1, &p, 0);
    for ms in 0..150 {
        if ms == 20 {
            tcp.to_radio.push(&READ[4..]);
        }
        lan.bridge(ms);
        if stream.due(ms * 1_000_000) {
            bus.change(&mut seen);
            stream.service(
                &mut radio,
                &bus,
                ms * 1_000_000,
                1,
                &mut buf,
                &mut |k, v| state.push((k, v)),
            );
        }
        lan.bridge(ms);
        for d in wire::take(lan.server) {
            if d.port == rsba1::SERIAL && d.data().len() >= 22 && d.data()[16] == 0xc1 {
                assert!(
                    !d.data()[21..].starts_with(&[0xfe, 0xfe, input::civ::ME]),
                    "deck answers stay inside its mux"
                );
                rs_answer |= &d.data()[21..] == ANSWER;
            }
        }
    }
    assert_eq!(
        radio
            .commands
            .iter()
            .filter(|c| c.as_slice() == READ)
            .count(),
        2
    );
    assert!(
        radio
            .commands
            .iter()
            .all(|c| c.starts_with(&[0xfe, 0xfe]) && c.ends_with(&[0xfd]))
    );
    assert!(radio.commands.iter().any(|c| c[3] == input::civ::ME));
    assert!(
        !state.is_empty(),
        "deck states still update beside both clients"
    );
    assert!(rs_answer);
    let n = tcp.from_radio.pop(&mut buf);
    assert!(buf[..n].windows(ANSWER.len()).any(|p| p == ANSWER));
    // Disconnecting TCP leaves RS-BA1 attached to the same bus session.
    tcp.disconnected();
    let p = client.serial(None, READ);
    client.send(lan.server, 1, &p, 151);
    lan.bridge(151);
    assert!(bus.is_connected());
}

#[test]
fn radio_fanout_waits_for_the_slowest_queue_and_drains_after_logout() {
    let bus = Link::new();
    let tcp = Link::new();
    tcp.connected();
    let mut s = wire::server();
    let mut lan = Lan::new(&mut s, &bus, &tcp);
    let mut c = wire::Client::new(42, 0);
    c.start(lan.server, 0);
    tcp.from_radio.push(&[0; 4096]);
    bus.from_radio.push(ANSWER);
    lan.bridge(0);
    assert_eq!(bus.from_radio.len(), ANSWER.len());
    tcp.from_radio.clear();
    lan.bridge(1);
    assert_eq!(bus.from_radio.len(), 0);
    assert_eq!(tcp.from_radio.len(), ANSWER.len());
    let p = c.control(64, 1);
    c.send(lan.server, 0, &p, 2);
    tcp.disconnected();
    bus.from_radio.push(ANSWER);
    lan.bridge(3);
    assert_eq!(bus.from_radio.len(), 0);
    assert!(!lan.server.serial_open());
}

#[test]
fn pcm_bridge_discards_inactive_samples_and_pads_underruns_at_cadence() {
    let bus = Link::new();
    let tcp = Link::new();
    let ring = hv_core::pcm::Ring::<4096>::new();
    let mut s = wire::server();
    let mut lan = Lan::new(&mut s, &bus, &tcp);
    ring.push(&[17; 100]);
    lan.audio(0,&ring);
    assert!(ring.is_empty());
    let mut c = wire::Client::new(42,0);
    c.start(lan.server,0);
    let peer = rsba1::Peer{port:rsba1::AUDIO,..c.peer};
    lan.server.receive(0,rsba1::AUDIO,peer,&wire::packet(16,3,0,55,0));
    let reply = wire::take(lan.server);
    let sid = u32::from_be_bytes(reply[0].data()[8..12].try_into().unwrap());
    lan.server.receive(0,rsba1::AUDIO,peer,&wire::packet(16,6,1,55,sid));
    wire::take(lan.server);
    ring.push(&[1234; 100]);
    lan.audio(19,&ring);
    assert_eq!(ring.len(),100);
    lan.audio(20,&ring);
    let r = wire::take(lan.server);
    assert_eq!(r.len(),2);
    assert_eq!(&r[0].data()[24..224], &[0xd2,0x04].repeat(100));
    assert!(r[0].data()[224..].iter().all(|&b| b==0));
    lan.audio(39,&ring);
    assert!(wire::take(lan.server).is_empty());
    lan.audio(100,&ring); // late: one block, no catch-up burst
    assert_eq!(wire::take(lan.server).len(),2);
    assert!(ring.is_empty());
}

#[test]
fn long_civ_scope_frames_cross_the_deck_mux_and_kappanhang_serial_chunks() {
    let bus = Link::new();
    let tcp = Link::new();
    tcp.connected();
    let mut s = wire::server();
    let mut lan = Lan::new(&mut s, &bus, &tcp);
    let mut c = wire::Client::new(42,2);
    c.start(lan.server,0);
    let mut stream = Stream::new(Some(&input::deck::IC7300));
    // Invented 27 00 wave data, deliberately larger than one serial packet.
    let mut wave = vec![0xfe,0xfe,0xe0,0x94,0x27,0];
    wave.extend((0..500).map(|i| (i % 180) as u8));
    wave.push(0xfd);
    let mut radio = Radio::default();
    radio.bytes.extend(&wave);
    radio.bytes.extend(ANSWER);
    let mut buf = [0;4096];
    let mut received = Vec::new();
    let mut seqs = Vec::new();
    for ms in 0..10 {
        stream.service(&mut radio,&bus,ms*1_000_000,1,&mut buf,&mut |_,_|{});
        lan.bridge(ms);
        for d in wire::take(lan.server) {
            let b = d.data();
            // kappanhang serialstream.go accepts these C1 packets and
            // forwards their bytes (including incomplete frames) in order.
            if d.port == rsba1::SERIAL && b.len() >= 22 && b[16]==0xc1 {
                assert_eq!(b[0].wrapping_sub(0x15),b[17]);
                received.extend_from_slice(&b[21..]);
                seqs.push(wire::seq(b));
            }
        }
    }
    let mut expected = wave;
    expected.extend_from_slice(ANSWER);
    for echo in radio.commands.iter().filter(|f| f[3]==input::civ::ME) { expected.extend_from_slice(echo); }
    assert_eq!(received,expected);
    assert!(seqs.windows(2).all(|w| w[1]==w[0].wrapping_add(1)));
    let n = tcp.from_radio.pop(&mut buf);
    assert_eq!(&buf[..n],expected);
}

#[cfg(feature = "usb-eth")]
#[test]
fn three_smoltcp_interfaces_bind_all_rsba1_ports_and_reply_on_ingress() {
    use bcm2710_net::usb_ether::{Frames,Nic};
    use smoltcp::{iface::{Config,Interface,SocketHandle,SocketSet,SocketStorage},socket::udp,time::Instant,wire::*};
    fn udp_socket(port:u16)->udp::Socket<'static> {
        let rx=Box::leak(Box::new([udp::PacketMetadata::EMPTY;8]));
        let tx=Box::leak(Box::new([udp::PacketMetadata::EMPTY;8]));
        let rb=Box::leak(Box::new([0u8;8192]));
        let tb=Box::leak(Box::new([0u8;8192]));
        let mut s=udp::Socket::new(udp::PacketBuffer::new(&mut rx[..],&mut rb[..]),udp::PacketBuffer::new(&mut tx[..],&mut tb[..]));
        s.bind(port).unwrap(); s
    }
    fn set()->SocketSet<'static> {
        SocketSet::new(&mut Box::leak(Box::new([const{SocketStorage::EMPTY};3]))[..])
    }
    struct End { frames:Frames, iface:Interface, sockets:SocketSet<'static> }
    impl End {
        fn new(last:u8)->Self {
            let mut frames=Frames::new(); frames.linked=true;
            let mut rx=[0;2048];
            let mut nic=Nic{frames:&mut frames,rx:&mut rx};
            let mut cfg=Config::new(HardwareAddress::Ethernet(EthernetAddress([2,0,0,0,0,last])));
            cfg.random_seed=last as u64;
            let mut iface=Interface::new(cfg,&mut nic,Instant::from_millis(0));
            iface.update_ip_addrs(|a| { a.push(IpCidr::new(Ipv4Address::new(192,168,1,last).into(),24)).unwrap(); });
            Self{frames,iface,sockets:set()}
        }
        fn poll(&mut self,now:i64) {
            let mut rx=[0;2048];
            self.iface.poll(Instant::from_millis(now),&mut Nic{frames:&mut self.frames,rx:&mut rx},&mut self.sockets);
        }
        fn send_frames(&mut self,to:&mut Self) {
            let mut b=[0;2048];
            while let Some(n)=self.frames.outgoing(&mut b) { assert!(to.frames.received(&b[..n])); }
        }
    }
    struct Pair { radio:End, client:End, handles:[SocketHandle;3] }
    let mut pairs:[Pair;3]=core::array::from_fn(|_| {
        let mut client=End::new(42);
        let handles=[rsba1::CONTROL,rsba1::SERIAL,rsba1::AUDIO].map(|port| client.sockets.add(udp_socket(port)));
        Pair{radio:End::new(1),client,handles}
    });
    let server=Box::leak(Box::new(wire::server()));
    let bus=Box::leak(Box::new(Link::new()));
    let tcp=Box::leak(Box::new(Link::new()));
    let mut lan=Lan::new(server,bus,tcp);
    for (i,p) in pairs.iter_mut().enumerate() { lan.add_interface(&mut p.radio.sockets,i); }
    for i in 0..3 {
        lan.server.configure(rsba1::Config::new("user","pass",0x13572468).unwrap());
        let mut c=wire::Client::new(42,i as u8);
        c.start(lan.server,0);
        for (k,port) in [rsba1::CONTROL,rsba1::SERIAL,rsba1::AUDIO].into_iter().enumerate() {
            let p=wire::packet(16,3,0,0x12340000+k as u32,0);
            let h=pairs[i].handles[k];
            pairs[i].client.sockets.get_mut::<udp::Socket>(h).send_slice(&p,(Ipv4Address::new(192,168,1,1),port)).unwrap();
            for now in 0..12 {
                for p in &mut pairs { p.client.poll(now); p.client.send_frames(&mut p.radio); p.radio.poll(now); }
                let [eth,wifi,usb]=&mut pairs;
                lan.step(now as u64,&mut eth.radio.sockets,Some(&mut wifi.radio.sockets),Some(&mut usb.radio.sockets));
                for p in &mut pairs { p.radio.poll(now); p.radio.send_frames(&mut p.client); p.client.poll(now); }
            }
            let mut reply=[0;rsba1::MAX_DATAGRAM];
            let (n,meta)=pairs[i].client.sockets.get_mut::<udp::Socket>(h).recv_slice(&mut reply).unwrap();
            assert_eq!(n,16);
            assert_eq!(reply[4],4);
            assert_eq!(meta.endpoint.port,port);
            assert_eq!(&reply[12..16],&(0x12340000+k as u32).to_be_bytes());
            for (j,p) in pairs.iter_mut().enumerate() { if j!=i { assert!(!p.client.sockets.get_mut::<udp::Socket>(p.handles[k]).can_recv()); } }
        }
    }
    // Migrate existing real UDP sockets; old sessions and listeners must go.
    use bcm2710_net::roles::{Layout, Policy};
    for policy in [
        Policy { layout: Layout::Split, radio_present: true, radio_wifi: false },
        Policy { layout: Layout::Single, radio_present: true, radio_wifi: false },
        Policy { layout: Layout::Split, radio_present: false, radio_wifi: false },
    ] {
        let [eth, wifi, usb] = &mut pairs;
        lan.prepare(&mut eth.radio.sockets, Some(&mut wifi.radio.sockets), Some(&mut usb.radio.sockets), policy);
        assert!(!lan.server.serial_open(), "migration revokes authenticated streams");
        for (i, p) in pairs.iter().enumerate() {
            for (_, socket) in p.radio.sockets.iter() {
                let smoltcp::socket::Socket::Udp(socket) = socket else { panic!("UDP socket") };
                assert_eq!(socket.is_open(), policy.role(i).radio());
            }
        }
    }

}
