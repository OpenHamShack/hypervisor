#![cfg(feature = "guest-ohs")]
use bcm2710_net::{links::Link, serial7300::Service};
use hv_core::mmio::{Ctx, testkit::Ram};
use ic9700::board::{Board, CS1_BASE};
use rza1::map;
use std::sync::atomic::Ordering;
#[path = "../../../hv/src/netlink_ohs.rs"]
mod bridge;
#[path = "support/serial_tcp.rs"]
mod transport;

#[test]
fn raw_tcp7309_scif0_roundtrip_and_no_keying() {
    let mut tcp = transport::Transport::new(1);
    let link: Link<128, 128> = Link::new();
    let mut mover = bridge::UsbCiv::new();
    let mut b = Box::new(Board::new(&[], 0, &[]));
    let mut ram = Ram::new(map::RAM_BASE, 0x1000);
    for (off, size, v) in [(0, 2, 0), (4, 1, 16), (8, 2, 0x30)] {
        b.write(&Ctx::default(), map::SCIF0_BASE + off, size, v, &mut ram)
            .unwrap();
    }
    tcp.connect(9000);
    let mut now = 0;
    let tick = |tcp: &mut transport::Transport,
                mover: &mut bridge::UsbCiv,
                b: &mut Board,
                ram: &mut Ram,
                now: &mut u64| {
        tcp.service
            .step_link_at(&mut tcp.server.sockets, &link, true, *now);
        tcp.poll(*now);
        mover.service(b, &link, &mut [0; 64]);
        *now += 1;
        b.run_due(
            &Ctx {
                now_ns: *now * 1_000_000,
            },
            ram,
        );
    };
    for _ in 0..100 {
        tick(&mut tcp, &mut mover, &mut b, &mut ram, &mut now);
    }
    assert!(link.is_connected());
    let text = b"help\r\n\0\xfe\xfd\xff";
    tcp.socket().send_slice(text).unwrap();
    for _ in 0..30 {
        tick(&mut tcp, &mut mover, &mut b, &mut ram, &mut now);
    }
    let mut got = vec![];
    while b
        .read(
            &Ctx {
                now_ns: now * 1_000_000,
            },
            map::SCIF0_BASE + 0x1c,
            2,
            &mut ram,
        )
        .unwrap()
        .0
        & 31
        != 0
    {
        got.push(
            b.read(
                &Ctx {
                    now_ns: now * 1_000_000,
                },
                map::SCIF0_BASE + 0x14,
                1,
                &mut ram,
            )
            .unwrap()
            .0 as u8,
        );
    }
    assert_eq!(got, text);
    for &v in text {
        b.write(
            &Ctx {
                now_ns: now * 1_000_000,
            },
            map::SCIF0_BASE + 0xc,
            1,
            v as u32,
            &mut ram,
        )
        .unwrap();
        tick(&mut tcp, &mut mover, &mut b, &mut ram, &mut now);
    }
    for _ in 0..50 {
        tick(&mut tcp, &mut mover, &mut b, &mut ram, &mut now);
    }
    let mut got = [0; 64];
    let n = tcp.socket().recv_slice(&mut got).unwrap();
    assert_eq!(&got[..n], text);
    assert_eq!(b.civ_feed(b"\xfe\xfe\xa2\xe0\x1c\0\x01\xfd"), 0);
    b.write(&Ctx::default(), CS1_BASE + 0x738, 4, 0x303, &mut ram);
    assert_eq!(
        b.parts.fpga.audio_gate, 0,
        "TX requests cannot open a receive route"
    );
    assert_eq!(link.bytes_in.load(Ordering::Relaxed), text.len() as u32);
    // The common TCP service refuses 7300 for this profile, before listen.
    let mut client = false;
    bcm2710_net::usb_service::step(tcp.socket(), 7300, &mut client, &link);
    assert!(!tcp.socket().is_open());
}
