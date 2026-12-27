//! Exercise the production speaker socket over in-memory Ethernet/TCP.
use bcm2710_net::audio::{AudioRing, Service};
use hv_core::pcm::PcmSink;
use smoltcp::{
    iface::{Config, Interface, SocketSet, SocketStorage},
    phy::{self, DeviceCapabilities, Medium},
    socket::tcp,
    time::Instant,
    wire::{EthernetAddress, HardwareAddress, IpCidr, Ipv4Address},
};
use std::{cell::RefCell, collections::VecDeque, rc::Rc};
type Frames = Rc<RefCell<VecDeque<Vec<u8>>>>;
struct Nic {
    rx: Frames,
    tx: Frames,
}
struct Rx(Vec<u8>);
struct Tx(Frames);
impl phy::RxToken for Rx {
    fn consume<R, F: FnOnce(&[u8]) -> R>(self, f: F) -> R {
        f(&self.0)
    }
}
impl phy::TxToken for Tx {
    fn consume<R, F: FnOnce(&mut [u8]) -> R>(self, n: usize, f: F) -> R {
        let mut b = vec![0; n];
        let out = f(&mut b);
        self.0.borrow_mut().push_back(b);
        out
    }
}
impl phy::Device for Nic {
    type RxToken<'a> = Rx;
    type TxToken<'a> = Tx;
    fn receive(&mut self, _: Instant) -> Option<(Rx, Tx)> {
        let b = self.rx.borrow_mut().pop_front()?;
        Some((Rx(b), Tx(self.tx.clone())))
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
fn interface(nic: &mut Nic, id: u8) -> Interface {
    let cfg = Config::new(HardwareAddress::Ethernet(EthernetAddress([
        2, 0, 0, 0, 0, id,
    ])));
    let mut i = Interface::new(cfg, nic, Instant::from_millis(0));
    i.update_ip_addrs(|ips| {
        ips.push(IpCidr::new(Ipv4Address::new(10, 0, 0, id).into(), 24))
            .unwrap();
    });
    i
}
fn socket(tx: usize) -> tcp::Socket<'static> {
    let rx = Box::leak(vec![0; 8192].into_boxed_slice());
    let tx = Box::leak(vec![0; tx].into_boxed_slice());
    let mut s = tcp::Socket::new(tcp::SocketBuffer::new(rx), tcp::SocketBuffer::new(tx));
    s.set_nagle_enabled(false);
    s
}
#[test]
fn socket_fragments_frames_and_resets_a_client_that_stops_acknowledging() {
    let (ab, ba) = (Frames::default(), Frames::default());
    let mut a = Nic {
        rx: ba.clone(),
        tx: ab.clone(),
    };
    let mut b = Nic { rx: ab, tx: ba };
    let (mut ia, mut ib) = (interface(&mut a, 1), interface(&mut b, 2));
    let (mut sa, mut sb) = ([SocketStorage::EMPTY], [SocketStorage::EMPTY]);
    let (mut server, mut client) = (SocketSet::new(&mut sa[..]), SocketSet::new(&mut sb[..]));
    let handle = server.add(socket(512));
    let peer = client.add(socket(8192));
    let mut service = Service::new(handle);
    let ring: AudioRing<2> = AudioRing::new();
    ring.configure(2);
    service.step_ring(&mut server, 0, &ring);
    client
        .get_mut::<tcp::Socket>(peer)
        .connect(ib.context(), (Ipv4Address::new(10, 0, 0, 1), 7308), 40000)
        .unwrap();
    for now in 1..20 {
        ia.poll(Instant::from_millis(now), &mut a, &mut server);
        ib.poll(Instant::from_millis(now), &mut b, &mut client);
        service.step_ring(&mut server, now, &ring);
    }
    assert!(service.client);
    assert_eq!(ring.clients.load(std::sync::atomic::Ordering::Relaxed), 1);
    let pcm = [0x1234; speaker_wire::SAMPLES * 2];
    ring.push(&pcm);
    let mut received = Vec::new();
    for now in 20..160 {
        service.step_ring(&mut server, now, &ring);
        ia.poll(Instant::from_millis(now), &mut a, &mut server);
        ib.poll(Instant::from_millis(now), &mut b, &mut client);
        let s = client.get_mut::<tcp::Socket>(peer);
        if s.can_recv() {
            s.recv(|b| {
                received.extend_from_slice(b);
                (b.len(), ())
            })
            .unwrap();
        }
    }
    assert_eq!(received.len(), speaker_wire::MAX_PACKET);
    let h = speaker_wire::Header::parse(received[..16].try_into().unwrap()).unwrap();
    assert_eq!(h.channels, 2);
    assert!(received[16..].chunks_exact(2).all(|s| s == [0x34, 0x12]));
    ring.push(&pcm);
    // Stop polling the peer: no ACKs, bounded work and no stale TCP session.
    for now in 160..500 {
        service.step_ring(&mut server, now, &ring);
        ia.poll(Instant::from_millis(now), &mut a, &mut server);
    }
    assert!(!service.client);
    assert!(ring.dropped.load(std::sync::atomic::Ordering::Relaxed) > 0);
    assert!(ring.pop().is_none());
}

#[test]
fn ic7610_raw_iq_reaches_the_7308_tcp_stream_as_a_gated_1500_hz_tone() {
    use hv_core::mmio::{Ctx, GuestMem, testkit::Ram};
    use ic7610::{
        board::Board,
        settings::{LIVE_AF, LIVE_VFO},
    };
    let (ab, ba) = (Frames::default(), Frames::default());
    let mut a = Nic {
        rx: ba.clone(),
        tx: ab.clone(),
    };
    let mut b = Nic { rx: ab, tx: ba };
    let (mut ia, mut ib) = (interface(&mut a, 1), interface(&mut b, 2));
    let (mut sa, mut sb) = ([SocketStorage::EMPTY], [SocketStorage::EMPTY]);
    let (mut server, mut client) = (SocketSet::new(&mut sa[..]), SocketSet::new(&mut sb[..]));
    let handle = server.add(socket(512)); // force partial IHA1 writes
    let peer = client.add(socket(8192));
    let mut service = Service::new(handle);
    let ring = Box::leak(Box::new(AudioRing::<32>::new()));
    ring.configure(1);
    service.step_ring(&mut server, 0, ring);
    client
        .get_mut::<tcp::Socket>(peer)
        .connect(ib.context(), (Ipv4Address::new(10, 0, 0, 1), 7308), 40000)
        .unwrap();
    for now in 1..20 {
        ia.poll(Instant::from_millis(now), &mut a, &mut server);
        ib.poll(Instant::from_millis(now), &mut b, &mut client);
        service.step_ring(&mut server, now, ring);
    }
    assert!(service.client);
    let mut board = Board::new(&[], 0, &[]);
    let mut mem = Ram::new(0x2000_0000, 10 << 20);
    mem.write(LIVE_VFO + 4, &14_074_000u32.to_le_bytes())
        .unwrap();
    mem.write(LIVE_VFO + 8, &[0x10]).unwrap();
    board.set_speaker(ring);
    board.rf_connect();
    let mut payload = 12000u32.to_le_bytes().to_vec();
    payload.extend(14_074_000f64.to_le_bytes());
    for n in 0..4800 {
        let phase = std::f64::consts::TAU * 1500.0 * n as f64 / 12000.0;
        payload.extend(((12.0 * phase.cos()) as i16).to_le_bytes());
        payload.extend(((12.0 * phase.sin()) as i16).to_le_bytes());
    }
    let mut rf = b"RFI\0".to_vec();
    rf.extend((payload.len() as u32).to_le_bytes());
    rf.extend(payload);
    let mut now_ms = 20;
    for (round, gain) in [255u8, 0].into_iter().enumerate() {
        mem.write(LIVE_AF, &[gain]).unwrap();
        for fragment in rf.chunks(37) {
            board.rf_feed(
                &Ctx {
                    now_ns: round as u64 * 400_000_000,
                },
                fragment,
                &mut mem,
            );
        }
        let mut received = Vec::new();
        let packet_len = speaker_wire::HEADER + speaker_wire::SAMPLES * 2;
        // The deliberately tiny send buffer and TCP delayed ACKs can take
        // longer than the source's 400 ms to drain this synthetic burst.
        for _ in 0..5000 {
            let now = now_ms;
            now_ms += 1;
            service.step_ring(&mut server, now, ring);
            ia.poll(Instant::from_millis(now), &mut a, &mut server);
            ib.poll(Instant::from_millis(now), &mut b, &mut client);
            let s = client.get_mut::<tcp::Socket>(peer);
            if s.can_recv() {
                s.recv(|bytes| {
                    received.extend_from_slice(bytes);
                    (bytes.len(), ())
                })
                .unwrap();
            }
            if received.len() == 20 * packet_len {
                break;
            }
        }
        assert_eq!(received.len(), 20 * packet_len);
        let mut pcm = Vec::new();
        for (sequence, packet) in received.chunks_exact(packet_len).enumerate() {
            let header = speaker_wire::Header::parse(packet[..16].try_into().unwrap()).unwrap();
            assert_eq!(header.channels, 1);
            assert_eq!(header.sequence, (round * 20 + sequence) as u32);
            pcm.extend(
                packet[16..]
                    .chunks_exact(2)
                    .map(|b| i16::from_le_bytes(b.try_into().unwrap())),
            );
        }
        if gain == 0 {
            assert!(
                pcm.iter().all(|&v| v == 0),
                "firmware AF zero mutes TCP PCM"
            );
        } else {
            let settled = &pcm[pcm.len() / 3..];
            let crossings = settled.windows(2).filter(|w| w[0] <= 0 && w[1] > 0).count();
            let hz = crossings as f64 * 48000.0 / settled.len() as f64;
            assert!((hz - 1500.0).abs() < 20.0, "TCP tone {hz} Hz");
            assert!(settled.iter().any(|&v| v.unsigned_abs() > 1000));
        }
    }
    assert_eq!(ring.dropped.load(std::sync::atomic::Ordering::Relaxed), 0);
    assert_eq!(board.parts.audio.dropped, 0);
}

#[path = "../../../tools/test_support/fuzz.rs"]
mod fuzz;

#[test]
fn seeded_client_handshake_garbage_is_discarded_and_sessions_recover() {
    use fuzz::{Rng, no_alloc};
    let (ab, ba) = (Frames::default(), Frames::default());
    let mut a = Nic { rx: ba.clone(), tx: ab.clone() };
    let mut b = Nic { rx: ab, tx: ba };
    let (mut ia, mut ib) = (interface(&mut a, 1), interface(&mut b, 2));
    let (mut sa, mut sb) = ([SocketStorage::EMPTY], [SocketStorage::EMPTY]);
    let (mut server, mut client) = (SocketSet::new(&mut sa[..]), SocketSet::new(&mut sb[..]));
    let handle = server.add(socket(512));
    let peer = client.add(socket(8192));
    let mut service = Service::new(handle);
    let ring: AudioRing<2> = AudioRing::new();
    ring.configure(1);
    let mut rng = Rng::new(0xa0d1_7308);
    let mut now = 0;
    for session in 0..4 {
        service.step_ring(&mut server, now, &ring);
        client.get_mut::<tcp::Socket>(peer)
            .connect(ib.context(), (Ipv4Address::new(10, 0, 0, 1), 7308), 40100 + session).unwrap();
        for _ in 0..30 {
            now += 1;
            ia.poll(Instant::from_millis(now), &mut a, &mut server);
            ib.poll(Instant::from_millis(now), &mut b, &mut client);
            no_alloc(|| service.step_ring(&mut server, now, &ring));
        }
        assert!(service.client, "TCP alone establishes a session");
        let mut bytes = [0u8; 4096];
        rng.fill(&mut bytes);
        // A fake/partial speaker header, huge claimed sizes, invalid format,
        // and arbitrary text all remain input to discard, never commands.
        bytes[..16].copy_from_slice(b"IHA1\xff\xff\xff\xff\xff\xff\xff\xff\xff\xff\xff\xff");
        let mut at = 0;
        for _ in 0..128 {
            let chunk = (at + 1 + rng.below(128)).min(bytes.len());
            let n = client.get_mut::<tcp::Socket>(peer).send_slice(&bytes[at..chunk]).unwrap_or(0);
            at += n;
            now += 1;
            ia.poll(Instant::from_millis(now), &mut a, &mut server);
            ib.poll(Instant::from_millis(now), &mut b, &mut client);
            no_alloc(|| service.step_ring(&mut server, now, &ring));
            assert!(service.client);
        }
        assert_eq!(at, bytes.len());
        assert_eq!(server.get::<tcp::Socket>(handle).recv_queue(), 0);
        assert_eq!(client.get::<tcp::Socket>(peer).recv_queue(), 0, "input cannot manufacture audio or replies");
        let pcm = [123i16; speaker_wire::SAMPLES];
        let mut expected = speaker_wire::Frame::EMPTY;
        expected.header.channels = 1;
        expected.header.sequence = session as u32;
        expected.pcm[..pcm.len()].copy_from_slice(&pcm);
        let mut encoded = [0; speaker_wire::MAX_PACKET];
        let len = expected.encode(&mut encoded);
        ring.push(&pcm);
        let mut received = Vec::new();
        for _ in 0..80 {
            now += 1;
            no_alloc(|| service.step_ring(&mut server, now, &ring));
            ia.poll(Instant::from_millis(now), &mut a, &mut server);
            ib.poll(Instant::from_millis(now), &mut b, &mut client);
            let s = client.get_mut::<tcp::Socket>(peer);
            if s.can_recv() { s.recv(|b| { received.extend_from_slice(b); (b.len(), ()) }).unwrap(); }
        }
        assert_eq!(received, encoded[..len], "stray input cannot change the speaker format");
        client.get_mut::<tcp::Socket>(peer).close();
        for _ in 0..80 {
            now += 1;
            ia.poll(Instant::from_millis(now), &mut a, &mut server);
            ib.poll(Instant::from_millis(now), &mut b, &mut client);
            no_alloc(|| service.step_ring(&mut server, now, &ring));
        }
        assert!(!service.client);
        client.get_mut::<tcp::Socket>(peer).abort();
    }
}

#[test]
fn speaker_header_seeded_mutations_reject_unsupported_formats_and_sizes() {
    let mut rng = fuzz::Rng::new(0x1aa1_5eed);
    for case in 0..2048 {
        let h = speaker_wire::Header { sequence: rng.next() as u32, channels: 1 + (case % 2) as u8 };
        let mut bytes = h.encode();
        assert_eq!(speaker_wire::Header::parse(&bytes).unwrap(), h);
        let i = rng.below(bytes.len());
        bytes[i] ^= 1 + rng.below(255) as u8;
        fuzz::no_alloc(|| {
            if let Some(parsed) = speaker_wire::Header::parse(&bytes) {
                assert!((1..=2).contains(&parsed.channels));
                assert_eq!(parsed.encode(), bytes);
            }
        });
    }
}
