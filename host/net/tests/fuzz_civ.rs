//! Synthetic CI-V only: no firmware, sockets, or transmitter.
#[path = "../../../tools/test_support/fuzz.rs"]
mod fuzz;
use fuzz::{Rng, no_alloc};
use input::{civ, deck::IC705};

#[test]
fn shared_mux_bounded_random_bytes_and_stalled_client_recovery() {
    let mut rng = Rng::new(0xc1_7300);
    let mut mux = civ::Mux::new();
    let mut tuning = civ::Tuning::new();
    let keys = &IC705.pages[0];
    let mut bytes = [0; 4096];
    let mut output = [0; 4096];
    for case in 0..256 {
        rng.fill(&mut bytes);
        // Collisions, repeated preambles, no FD, and overlong frames.
        match case % 4 {
            0 => bytes.fill(0xfe),
            1 => bytes.fill(0xfc),
            2 => {
                bytes.fill(0);
                bytes[..2].fill(0xfe);
            }
            _ => {}
        }
        no_alloc(|| {
            rng.chunks(&bytes, |b| {
                let n = mux.from_client(b, case * 1000);
                assert!(n <= b.len());
                assert!(mux.client_room() <= 512);
                for &x in b {
                    mux.from_radio(x, case * 1000, keys, IC705.civ, &mut |_| {}, &mut |k, _| {
                        assert!(k < 6)
                    });
                    tuning.feed(x, IC705.civ);
                }
            });
            // Complete any radio half frame; allow the queued client to stall.
            mux.from_radio(
                0xfd,
                case * 1000,
                keys,
                IC705.civ,
                &mut |_| {},
                &mut |_, _| {},
            );
            for step in 1..=16 {
                let capacity = rng.below(output.len() + 1);
                let n = mux.to_radio(
                    case * 1000 + step * 1000,
                    keys,
                    0,
                    IC705.civ,
                    &mut output[..capacity],
                );
                assert!(n <= capacity);
            }
        });
    }
    // Isolate client draining from internal deck reads.
    let mut mux = civ::Mux::new();
    let huge = [0xfe; 65536];
    assert!(mux.from_client(&huge, 0) < huge.len());
    assert_eq!(
        mux.to_radio(civ::STALL_MS, keys, 0, IC705.civ, &mut output),
        512
    );
    assert_eq!(mux.client_room(), 512);
}

#[cfg(feature = "guest-udp")]
mod multi {
    use super::*;
    use bcm2710_net::civ705::{CLIENTS, ClientLink, FRAME, Mux, Port};
    #[derive(Default)]
    struct Radio {
        sent: usize,
    }
    impl Port for Radio {
        fn civ_room(&self) -> usize {
            FRAME
        }
        fn civ_feed(&mut self, b: &[u8]) -> usize {
            assert!((6..=FRAME).contains(&b.len()));
            assert_eq!(&b[..2], &[0xfe, 0xfe]);
            assert_eq!(b.last(), Some(&0xfd));
            self.sent += 1;
            b.len()
        }
        fn civ_take(&mut self) -> Option<u8> {
            None
        }
    }
    #[test]
    fn multi_client_random_framing_backpressure_disconnect_and_recovery() {
        let mut rng = Rng::new(0xc1_705);
        let mut mux = Mux::new();
        let links: [ClientLink; CLIENTS] = core::array::from_fn(|_| ClientLink::new());
        let mut radio = Radio::default();
        let mut data = [0; 8192];
        for case in 0..128 {
            rng.fill(&mut data);
            match case % 4 {
                0 => data.fill(0xfe),
                1 => {
                    data.fill(0);
                    data[..2].fill(0xfe);
                }
                2 => data.fill(0xfc),
                _ => {}
            }
            no_alloc(|| {
                for l in &links {
                    if !l.is_connected() {
                        l.connected();
                    }
                }
                rng.chunks(&data, |b| {
                    let l = &links[rng_index(case)];
                    assert!(l.to_radio.push(b) <= b.len());
                    mux.service(&mut radio, &links, case * 1000, None, 255, &mut |_, _| {});
                });
                // New session must discard both oversized and truncated frames.
                for l in &links {
                    l.disconnected();
                    l.connected();
                }
                let query = [0xfe, 0xfe, 0xa4, 0xe0, 3, 0xfd];
                links[0].to_radio.push(&query);
                let before = radio.sent;
                mux.service(
                    &mut radio,
                    &links,
                    case * 1000 + 500,
                    None,
                    0,
                    &mut |_, _| {},
                );
                assert_eq!(radio.sent, before + 1, "case {case}");
            });
        }
    }
    fn rng_index(case: u64) -> usize {
        case as usize % CLIENTS
    }
}

#[test]
fn a_missing_radio_terminator_cannot_hold_the_mux_forever() {
    let mut mux = civ::Mux::new();
    let keys = &IC705.pages[0];
    let mut output = [0; 512];
    let mut forwarded = [0; 64];
    let mut n = 0;
    no_alloc(|| {
        mux.from_radio(0xfe, 0, keys, IC705.civ, &mut |_| {}, &mut |_, _| {});
        mux.from_radio(0xfe, 1, keys, IC705.civ, &mut |_| {}, &mut |_, _| {});
        let query = [0xfe, 0xfe, 0xa4, 0xe0, 3, 0xfd];
        mux.from_client(&query, 1);
        assert_eq!(mux.to_radio(2, keys, 0, IC705.civ, &mut output), 0);
        mux.flush_stalled(civ::STALL_MS, &mut |_| panic!("not yet stale"));
        mux.flush_stalled(civ::STALL_MS + 1, &mut |b| {
            forwarded[n] = b;
            n += 1;
        });
        assert_eq!(
            &forwarded[..n],
            &[0xfe, 0xfe],
            "preserve raw bytes for the client"
        );
        assert_eq!(
            mux.to_radio(civ::STALL_MS + 1, keys, 0, IC705.civ, &mut output),
            query.len()
        );
        assert_eq!(&output[..query.len()], &query);
    });
}

#[allow(dead_code)]
#[path = "../../../hv/src/netlink/stream.rs"]
mod stream;

use bcm2710_net::links::Link;
impl stream::Client for Link<2048, 4096> {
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

#[test]
fn production_bridge_forwards_a_stalled_half_reply_and_resumes_requests() {
    struct Port {
        rx: &'static [u8],
        sent: usize,
    }
    impl stream::Port for Port {
        fn civ_room(&self) -> usize {
            512
        }
        fn civ_feed(&mut self, b: &[u8]) -> usize {
            if !b.is_empty() {
                self.sent += 1;
            }
            b.len()
        }
        fn civ_take(&mut self) -> Option<u8> {
            let (&b, rest) = self.rx.split_first()?;
            self.rx = rest;
            Some(b)
        }
    }
    let query = [0xfe, 0xfe, 0xa4, 0xe0, 3, 0xfd];
    let partial = &[0xfe, 0xfe, 0xe0, 0xa4, 3];
    let mut port = Port { rx: &[], sent: 0 };
    let link = Link::<2048, 4096>::new();
    let mut bridge = stream::Stream::new(Some(&IC705));
    let mut buf = [0; 4096];
    no_alloc(|| {
        link.to_radio.push(&query);
        bridge.service(&mut port, &link, 0, 0, &mut buf, &mut |_, _| {});
        port.rx = partial;
        bridge.service(&mut port, &link, 1_000_000, 0, &mut buf, &mut |_, _| {});
        link.to_radio.push(&query);
        bridge.service(&mut port, &link, 2_000_000, 0, &mut buf, &mut |_, _| {});
        assert_eq!(port.sent, 1);
        let deadline = (civ::STALL_MS + 1) * 1_000_000;
        bridge.service(&mut port, &link, deadline, 0, &mut buf, &mut |_, _| {});
        let n = link.from_radio.pop(&mut buf);
        assert_eq!(&buf[..n], partial, "keep raw bytes intact, even without FD");
        bridge.service(
            &mut port,
            &link,
            deadline + 1_000_000,
            0,
            &mut buf,
            &mut |_, _| {},
        );
        assert_eq!(
            port.sent, 2,
            "a truncated reply cannot block future requests"
        );
    });
}
