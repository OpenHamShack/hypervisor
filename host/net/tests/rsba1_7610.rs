#![cfg(feature = "rsba1")]
#[allow(dead_code)] // hv's module; each test uses a part of it
#[path = "../../../hv/src/netlink/stream.rs"]
#[allow(dead_code)]
mod stream;
#[path = "../../../crates/rsba1/tests/common/mod.rs"]
#[allow(dead_code)]
mod wire;

use bcm2710_net::{links::Link, rsba1::Lan};
use hv_core::{
    mmio::{Ctx, testkit::Ram},
    pcm::Ring,
};
use ic7610::board::{Board, CIV_ADDRESS, CIV_BASE, CIV_SCIF};
use stream::{Client, Port, Stream};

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
impl Port for Board {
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
fn run(f: impl FnOnce() + Send + 'static) {
    std::thread::Builder::new()
        .stack_size(32 << 20)
        .spawn(f)
        .unwrap()
        .join()
        .unwrap();
}
fn server() -> rsba1::Server {
    rsba1::Server::with_radio(
        rsba1::Config::new("user", "pass", 0x13572468).unwrap(),
        rsba1::Radio::Ic7610,
    )
}
fn client(s: &mut rsba1::Server) -> wire::Client {
    let mut c = wire::Client::new(42, 0);
    c.name = *b"IC-7610";
    c.start(s, 0);
    c
}
fn serial_output(lan: &mut Lan<'_>, now: u64) -> Vec<u8> {
    lan.bridge(now);
    wire::take(lan.server)
        .iter()
        .filter(|d| d.port == rsba1::SERIAL && d.data().len() > 21 && d.data()[16] == 0xc1)
        .flat_map(|d| d.data()[21..].iter().copied())
        .collect()
}

#[test]
fn main_scif6_is_the_lan_civ_wire_with_pacing_interrupts_and_both_scope_receivers() {
    run(|| {
        assert_eq!(CIV_SCIF, 6);
        assert_eq!(CIV_ADDRESS, 0x98);
        assert_eq!(rza1::map::SCIF0_BASE + 6 * rza1::map::SCIF_STRIDE, CIV_BASE);
        let bus = Link::new();
        let tcp = Link::new();
        tcp.connected();
        let mut s = server();
        let mut lan = Lan::new(&mut s, &bus, &tcp);
        let mut c = client(lan.server);
        let mut b = Board::new(&[], 0, &[]);
        let mut ram = Ram::new(0x2000_0000, 10 << 20);
        let ctx = Ctx { now_ns: 0 };
        b.write(&ctx, CIV_BASE + 4, 1, 103, &mut ram); // ~19200 baud, 8N1
        b.write(&ctx, CIV_BASE + 8, 2, 0x70, &mut ram); // TE, RE, RIE
        let rxi = rza1::scif::ScifIrqs::channel(6).rxi;
        b.soc.gic.dist_write(0, 4, 1);
        b.soc.gic.cpu_write(0, 4, 1);
        b.soc.gic.cpu_write(4, 4, 0xff);
        b.soc
            .gic
            .dist_write(0x100 + (rxi / 32) * 4, 4, 1 << (rxi % 32));
        // No deck mapping exists yet for 7610. This is exactly netlink's
        // production Stream branch, rather than a second direct transport.
        let mut stream = Stream::new(None);
        let commands = [
            vec![0xfe, 0xfe, 0x98, 0xe0, 7, 0xd0, 0xfd],
            vec![0xfe, 0xfe, 0x98, 0xe0, 3, 0xfd],
            vec![0xfe, 0xfe, 0x98, 0xe0, 7, 0xd1, 0xfd],
            vec![0xfe, 0xfe, 0x98, 0xe0, 0x29, 1, 3, 0xfd],
        ];
        let mut ns = 0;
        let mut buf = [0; 4096];
        for command in commands {
            let p = c.serial(None, &command);
            c.send(lan.server, 1, &p, ns / 1_000_000);
            lan.bridge(ns / 1_000_000);
            stream.service(&mut b, &bus, ns, 0, &mut buf, &mut |_, _| {});
            b.run_due(&Ctx { now_ns: ns }, &mut ram);
            assert_eq!(
                b.read(&Ctx { now_ns: ns }, CIV_BASE + 0x1c, 2, &mut ram)
                    .unwrap()
                    .0
                    & 0xff,
                0,
                "a complete UDP command is not an instantaneous UART FIFO"
            );
            let mut actual = Vec::new();
            for _ in 0..command.len() {
                ns += 600_000;
                let ctx = Ctx { now_ns: ns };
                b.run_due(&ctx, &mut ram);
                assert!(b.irq_line(), "SCIF6 receive raises its real GIC source");
                assert_eq!(b.soc.gic.cpu_read(0xc, 4), rxi);
                actual.push(b.read(&ctx, CIV_BASE + 0x14, 1, &mut ram).unwrap().0 as u8);
                b.read(&ctx, CIV_BASE + 0x10, 2, &mut ram);
                b.write(&ctx, CIV_BASE + 0x10, 2, 0, &mut ram);
                b.soc.gic.cpu_write(0x10, 4, rxi);
            }
            assert_eq!(actual, command);
        }
        assert_eq!(b.stats.civ_to_cpu, 28);
        // Fake firmware emits independent MAIN/SUB waves through actual FTDR.
        // The server must never synthesize or change receiver tags or bins.
        let mut expected = Vec::new();
        for receiver in [0, 1] {
            expected.extend([0xfe, 0xfe, 0xe0, 0x98, 0x27, 0, receiver]);
            expected.extend((0..689).map(|i| (i % 128) as u8));
            expected.push(0xfd);
        }
        expected.extend([0xfe, 0xfe, 0xe0, 0x98, 3, 0, 0, 0x10, 0x14, 0, 0xfd]);
        for &byte in &expected {
            let ctx = Ctx { now_ns: ns };
            b.write(&ctx, CIV_BASE + 0xc, 1, byte as u32, &mut ram);
            ns += 600_000;
            b.run_due(&Ctx { now_ns: ns }, &mut ram);
        }
        assert_eq!(b.stats.civ_from_cpu, expected.len() as u64);
        assert_eq!(b.stats.civ_lost, 0);
        let mut actual = Vec::new();
        for _ in 0..10 {
            stream.service(&mut b, &bus, ns, 0, &mut buf, &mut |_, _| {});
            actual.extend(serial_output(&mut lan, ns / 1_000_000));
        }
        assert_eq!(actual, expected);
        let n = tcp.from_radio.pop(&mut buf);
        assert_eq!(&buf[..n], expected);
        // Valid whole frames retain bounded ingress backpressure.
        let query = [0xfe, 0xfe, 0x98, 0xe0, 3, 0xfd];
        let bytes = query.repeat(ic7610::board::CIV_BYTES / 6 + 2);
        assert!(b.civ_feed(&bytes) < bytes.len());
        assert!(b.civ_room() < query.len());
    });
}

fn open_audio(lan: &mut Lan<'_>, c: &wire::Client) {
    let peer = rsba1::Peer {
        port: rsba1::AUDIO,
        ..c.peer
    };
    lan.server
        .receive(0, rsba1::AUDIO, peer, &wire::packet(16, 3, 0, 55, 0));
    let r = wire::take(lan.server);
    let sid = u32::from_be_bytes(r[0].data()[8..12].try_into().unwrap());
    lan.server
        .receive(0, rsba1::AUDIO, peer, &wire::packet(16, 6, 1, 55, sid));
    wire::take(lan.server);
}
fn pcm(lan: &mut Lan<'_>) -> Vec<i16> {
    let r = wire::take(lan.server);
    assert_eq!(
        r.iter().map(|d| d.data().len()).collect::<Vec<_>>(),
        [1388, 580]
    );
    r.iter()
        .flat_map(|d| {
            d.data()[24..]
                .chunks_exact(2)
                .map(|p| i16::from_le_bytes([p[0], p[1]]))
        })
        .collect()
}

#[test]
fn speaker_and_shared_sdr_adapter_reach_the_same_receive_audio_stream() {
    run(|| {
        use parts::iq::{Chain, Mode, ScopeConfig, Tuning};
        let bus = Link::new();
        let tcp = Link::new();
        let ring = Box::leak(Box::new(Ring::<8192>::new()));
        let mut s = server();
        let mut lan = Lan::new(&mut s, &bus, &tcp);
        let mut c = client(lan.server);
        open_audio(&mut lan, &c);
        let mut b = Board::new(&[], 0, &[]);
        b.set_speaker(ring);
        assert!(!b.listening(), "a sink alone does not enable a muted receiver");
        b.parts.audio.set_gain(0, 255);
        assert!(b.listening());
        let native: Vec<i16> = (0..960).map(|i| i * 7 - 3000).collect();
        b.speaker_pcm(&native);
        lan.audio(19, ring);
        assert!(wire::take(lan.server).is_empty());
        lan.audio(20, ring);
        assert_eq!(pcm(&mut lan), native);
        let mut chain = Chain::<2048, 689>::new(192_000, 14_100_000);
        chain.configure(Tuning {
            hz: 14_100_000,
            mode: Mode::Usb,
            scope: ScopeConfig::new(14_100_000, 5000),
        });
        let mut adapter = b.receive_adapter(ic7610::receive::Metadata::default());
        for n in 0..7680 {
            let p = 2.0 * std::f64::consts::PI * 1500.0 * n as f64 / 192_000.0;
            chain.receive(
                [(p.cos() * 8000.0) as i32, (p.sin() * 8000.0) as i32],
                &mut adapter,
            );
        }
        chain.finish(&mut adapter);
        assert_eq!(
            ring.len(),
            1920,
            "24 kHz chain output becomes 48 kHz speaker PCM"
        );
        lan.audio(40, ring);
        let mut audio = pcm(&mut lan);
        lan.audio(60, ring);
        audio.extend(pcm(&mut lan));
        assert!(audio.iter().any(|s| s.abs() > 100));
        assert_eq!(&b.mailbox[0xb8..0xba], &[1, 1]);
        // No native receiver is enabled just by constructing the LAN endpoint.
        // Logout drains its audio independently of HDMI or any future SSIF peer.
        let p = c.control(64, 1);
        c.send(lan.server, 0, &p, 61);
        b.speaker_pcm(&native);
        lan.audio(80, ring);
        assert!(ring.is_empty());
        assert!(!lan.server.audio_open());
    });
}

#[test]
fn configured_endpoint_uses_the_board_selected_profile_even_after_login_replacement() {
    run(|| {
        use smoltcp::iface::{SocketSet, SocketStorage};
        bcm2710_net::rsba1::select_radio(rsba1::Radio::Ic7610);
        let mut storage = [const { SocketStorage::EMPTY }; 3];
        let mut sockets = SocketSet::new(&mut storage[..]);
        let mut lan = Lan::configured(&mut sockets).unwrap();
        lan.server
            .configure(rsba1::Config::new("user", "pass", 0x13572468).unwrap());
        let c = client(lan.server);
        assert_eq!(&c.capabilities[82..89], b"IC-7610");
        assert_eq!(&c.id, b"icom-hv-7610-civ");
    });
}
