mod common;
#[path = "../../../tests/support/fuzz.rs"]
mod fuzz;
use common::*;
use fuzz::{Fuzz, cases};
use rsba1::{AUDIO, CONTROL, Config, MAX_CIV, MAX_DATAGRAM, Radio, SERIAL, Server};

fn drain(s: &mut Server) {
    // Queue, retransmit windows and CI-V remain fixed-size even if unread.
    for _ in 0..256 {
        let Some(d) = s.datagram() else {
            break;
        };
        assert!(d.data().len() <= MAX_DATAGRAM);
    }
    assert!(s.datagram().is_none(), "bounded reply amplification");
    let mut out = [0; MAX_CIV];
    for _ in 0..256 {
        if s.read_civ(&mut out) == 0 {
            return;
        }
    }
    panic!("unbounded CI-V output");
}
#[test]
fn fuzz_authenticated_and_unauthenticated_server_datagrams() {
    for radio in [Radio::Ic7300, Radio::Ic7610] {
        let mut s = Server::with_radio(Config::new("user", "pass", 0x13572468).unwrap(), radio);
        let mut f = Fuzz(0x5253424131);
        let mut read = READ.to_vec();
        read[2] = radio.civ_address();
        let mut c = Client::new(42, 0);
        c.name = *radio.name();
        c.start(&mut s, 0);
        for i in 0..cases() {
            let now = i as u64 + 1;
            if i % 64 == 0 {
                s.disconnect();
                c = Client::new(42, 0);
                c.name = *radio.name();
                c.start(&mut s, now);
                let peer = rsba1::Peer {
                    port: AUDIO,
                    ..c.peer
                };
                let sid = 0x12345678;
                s.receive(now, AUDIO, peer, &packet(16, 3, 0, sid, 0));
                let replies = take(&mut s);
                let remote = u32::from_be_bytes(replies[0].data()[8..12].try_into().unwrap());
                s.receive(now, AUDIO, peer, &packet(16, 6, 1, sid, remote));
                drain(&mut s);
            }
            let k = i % 3;
            let seed = match i % 7 {
                0 => c.serial(None, &read),
                1 => c.control(64, 5),
                2 => c.login(),
                3 => {
                    let mut b = c.base(1, 20, 1, 0);
                    b[0] = 24;
                    b[16..20].copy_from_slice(&[0, 0, 255, 255]);
                    b
                }
                4 => c.serial(Some(true), &[]),
                5 => c.base(0, 21, 7, 0),
                _ => c.control(144, 3),
            };
            let mut b = f.mutate(&seed, 2048);
            if i % 2 == 0 && b.len() >= 16 {
                let len = b.len() as u32;
                b[..4].copy_from_slice(&len.to_le_bytes());
            }
            if i % 4 == 0 {
                s.write_civ(&read);
                s.write_audio(now, &[0; rsba1::AUDIO_SAMPLES]);
            }
            let port = [CONTROL, SERIAL, AUDIO][k];
            let mut peer = c.peer(k.min(1));
            peer.port = port;
            if i % 5 == 0 {
                peer.interface = f.next() as u8;
                peer.address[3] = 43;
            }
            s.receive(now, port, peer, &b);
            // Keep queues full across multiple operations before draining.
            s.poll(now);
            if i % 8 == 0 {
                drain(&mut s);
            }
        }
        drain(&mut s);
        s.disconnect();
        c = Client::new(42, 0);
        c.name = *radio.name();
        c.start(&mut s, cases() as u64 + 100000);
        let p = c.serial(None, &read);
        c.send(&mut s, 1, &p, cases() as u64 + 100001);
        assert_eq!(
            civ(&mut s),
            read,
            "fresh login still works after malformed input"
        );
    }
}
