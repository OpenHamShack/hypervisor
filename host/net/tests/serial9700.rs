#![cfg(all(feature = "serial9700", not(feature = "guest-ohs")))]
//! Real TCP packets -> production socket service/mover -> SCIF2/5 MMIO.
use bcm2710_net::links::{Link, DATA_CIV, DATA_CIV_PORT, USB_CIV_PORT};
use hv_core::mmio::{Ctx, GuestMem, testkit::Ram};
use ic9700::{board::Board, serial::Port};
#[path = "support/serial_tcp.rs"] mod transport;
#[path = "../../../hv/src/netlink_serial9700.rs"] mod bridge;

#[test]
fn connectors_deliver_fragmented_guarded_input_and_full_output_independently() {
    let mut board = Board::new(&[], 0, &[]);
    let mut ram = Ram::new(0x20480000, 0x2000);
    ram.write(ic9700::serial::DATA_FUNCTION, &[ic9700::serial::DATA_CIV]).unwrap();
    let mut remote = transport::Transport::new_port(1, USB_CIV_PORT);
    let mut data = transport::Transport::new_port(3, DATA_CIV_PORT);
    let link = Link::<2048, 4096>::new();
    let mut mover = bridge::UsbCiv::new();
    let mut now = 0;
    let base = |p: Port| 0xe8007000 + p.scif() as u32 * 0x800;
    for port in Port::ALL {
        board.write(&Ctx { now_ns: 0 }, base(port) + 4, 1, 16, &mut ram).unwrap();
        board.write(&Ctx { now_ns: 0 }, base(port) + 8, 2, 0x30, &mut ram).unwrap();
    }
    let tick = |board: &mut Board, ram: &mut Ram, remote: &mut transport::Transport,
                data: &mut transport::Transport, mover: &mut bridge::UsbCiv, now: &mut u64| {
        remote.service.step_link_at(&mut remote.server.sockets, &link, true, *now);
        data.service.step_link_at(&mut data.server.sockets, &DATA_CIV, true, *now);
        remote.poll(*now); data.poll(*now);
        mover.service(board, &link, &mut [0; 128]);
        *now += 1;
        board.run_due(&Ctx { now_ns: *now * 1_000_000 }, ram);
    };
    tick(&mut board, &mut ram, &mut remote, &mut data, &mut mover, &mut now);
    remote.connect_to(USB_CIV_PORT, 40000);
    data.connect_to(DATA_CIV_PORT, 40001);
    for _ in 0..30 { tick(&mut board, &mut ram, &mut remote, &mut data, &mut mover, &mut now); }
    let query = [0xfe, 0xfe, 0xa2, 0xe0, 3, 0xfd];
    for byte in query {
        assert_eq!(remote.socket().send_slice(&[byte]).unwrap(), 1);
        assert_eq!(data.socket().send_slice(&[byte]).unwrap(), 1);
        for _ in 0..10 { tick(&mut board, &mut ram, &mut remote, &mut data, &mut mover, &mut now); }
    }
    let mut received = [std::vec::Vec::new(), std::vec::Vec::new()];
    // Deliberately late guest: at most one unconsumed input per connector.
    for _ in 0..query.len() {
        for p in Port::ALL {
            let ctx = Ctx { now_ns: now * 1_000_000 };
            assert_eq!(board.soc.dev.scif[p.scif()].rx_backlog(), 1);
            received[p.index()].push(board.read(&ctx, base(p) + 0x14, 1, &mut ram).unwrap().0 as u8);
        }
        for _ in 0..5 { tick(&mut board, &mut ram, &mut remote, &mut data, &mut mover, &mut now); }
    }
    assert_eq!(received, [query.to_vec(), query.to_vec()]);
    for p in Port::ALL {
        let blocked = [0xfe, 0xfe, 0xa2, 0xe0, 0x1c, 0, 1, 0xfd];
        assert_eq!(board.serial_feed(p, &blocked), blocked.len());
    }
    for _ in 0..10 { tick(&mut board, &mut ram, &mut remote, &mut data, &mut mover, &mut now); }
    assert_eq!(board.soc.dev.scif[2].rx_backlog(), 0);
    assert_eq!(board.soc.dev.scif[5].rx_backlog(), 0);
    // More than the UART FIFO and TCP send buffer; the host initially stalls.
    for n in 0..200u16 {
        for p in Port::ALL {
            board.write(&Ctx { now_ns: now * 1_000_000 }, base(p) + 0xc, 1,
                ((n + p.index() as u16) % 251) as u32, &mut ram).unwrap();
        }
        tick(&mut board, &mut ram, &mut remote, &mut data, &mut mover, &mut now);
        // The real REMOTE driver consumes its own completed-byte echo.
        let ctx = Ctx { now_ns: now * 1_000_000 };
        assert_eq!(board.soc.dev.scif[2].rx_backlog(), 1);
        assert_eq!(board.read(&ctx, base(Port::Remote) + 0x14, 1, &mut ram).unwrap().0, (n % 251) as u32);
        assert_eq!(board.soc.dev.scif[5].rx_backlog(), 0);
    }
    let mut output = [std::vec::Vec::new(), std::vec::Vec::new()];
    for _ in 0..400 {
        tick(&mut board, &mut ram, &mut remote, &mut data, &mut mover, &mut now);
        for (i, t) in [&mut remote, &mut data].into_iter().enumerate() {
            while t.socket().can_recv() {
                t.socket().recv(|bytes| { output[i].extend_from_slice(bytes); (bytes.len(), ()) }).unwrap();
            }
        }
    }
    for i in 0..2 { assert_eq!(output[i], (0..200).map(|n| ((n+i)%251) as u8).collect::<std::vec::Vec<_>>()); }
    assert!(board.civ_take().is_none());
    // DATA=OFF discards input; switching back cannot replay it.
    ram.write(ic9700::serial::DATA_FUNCTION, &[0]).unwrap();
    board.serial_feed(Port::Data, &query);
    tick(&mut board, &mut ram, &mut remote, &mut data, &mut mover, &mut now);
    ram.write(ic9700::serial::DATA_FUNCTION, &[4]).unwrap();
    for _ in 0..5 { tick(&mut board, &mut ram, &mut remote, &mut data, &mut mover, &mut now); }
    assert_eq!(board.soc.dev.scif[5].rx_backlog(), 0);
}
