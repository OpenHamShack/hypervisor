//! Firmware-free USB host -> production byte mover -> 7300's own SCIF0 ->
//! USB. Mirrors usb_gadget7610.rs: no stock boot image is needed or used
//! (ic7300's stock Main is out of scope here), only the native SCIF
//! peripheral model that Board::new(&[], 0, &[]) already runs regardless
//! of what firmware, if any, is present.
#![cfg(feature = "usb-gadget-7300")]
#[allow(dead_code)] // hv's module; this test uses only part of it
#[path = "../../../hv/src/netlink/stream.rs"]
#[allow(dead_code)]
mod stream;
use hv_core::mmio::{Ctx, testkit::Ram};
use ic7300::board::{Board, CIV_SCIF};
use std::collections::VecDeque;
use usbgadget::{
    Bridge, Controller, Device, Event, Setup,
    descriptors::{Identity, Profile},
};

/// The 7300's default REMOTE/CI-V address (serial.rs's unlinked default;
/// also notes/ic7300-reference/interfaces.md's `5b`/USB defaults and every
/// literal CI-V fixture in board.rs's own tests).
const CIV_ADDRESS: u8 = 0x94;
/// SCIF register offsets, as in board.rs's own test module: SCSMR, SCBRR,
/// SCSCR, SCFTDR, SCFSR, SCFRDR.
const SMR: u32 = 0x00;
const BRR: u32 = 0x04;
const SCR: u32 = 0x08;
const FTDR: u32 = 0x0c;
const FSR: u32 = 0x10;
const FRDR: u32 = 0x14;

#[derive(Default)]
struct Host {
    events: VecDeque<(Event, Vec<u8>)>,
    serial: Vec<u8>,
}
impl Controller for Host {
    fn profile(&self) -> Profile {
        Profile::Ic7300
    }
    fn event(&mut self, packet: &mut [u8; 128]) -> Event {
        let Some((e, b)) = self.events.pop_front() else {
            return Event::Idle;
        };
        packet[..b.len()].copy_from_slice(&b);
        e
    }
    fn write_in(&mut self, ep: u8, data: &[u8]) -> bool {
        if ep == 1 {
            self.serial.extend_from_slice(data);
        }
        true
    }
    fn ready(&self, _ep: u8) -> bool {
        true
    }
    fn reset(&mut self) {}
    fn address(&mut self, _a: u8) {}
    fn configure(&mut self, _on: bool) {}
    fn audio_alt(&mut self, _input: bool, _on: bool) {}
    fn arm_out(&mut self, _ep: u8) {}
    fn halt(&mut self, _ep: u8, _on: bool) {}
    fn setup(&mut self) {}
}
impl stream::Client for Bridge {
    fn read(&self, b: &mut [u8]) -> usize {
        self.to_guest.pop(b)
    }
    fn room(&self) -> usize {
        self.from_guest.free()
    }
    fn write(&self, b: &[u8]) -> usize {
        self.from_guest.push(b)
    }
}
impl stream::Port for Board {
    fn civ_room(&self) -> usize {
        self.civ_room()
    }
    fn civ_feed(&mut self, b: &[u8]) -> usize {
        self.civ_feed(b)
    }
    fn civ_take(&mut self) -> Option<u8> {
        self.civ_take()
    }
}

#[test]
fn usb_queries_reach_scif0_and_only_guest_bytes_return() {
    let bridge = Bridge::new();
    let id = Identity {
        vid: 0xffff,
        pid: 1,
        manufacturer: "fixture",
        product: "fixture",
        serial: "fixture",
    };
    let mut usb = Device::new(Host::default(), &bridge, id, CIV_ADDRESS).unwrap();
    usb.controller.events.push_back((
        Event::Setup(Setup {
            kind: 0,
            request: 9,
            value: 1,
            index: 0,
            length: 0,
        }),
        vec![],
    ));
    usb.controller
        .events
        .push_back((Event::InComplete(0), vec![]));
    usb.poll();
    assert!(bridge.active());

    let mut board = Board::new(&[], 0, &[]);
    let mut ram = Ram::new(0x2000_0000, 10 << 20);
    let base = rza1::map::SCIF0_BASE + CIV_SCIF as u32 * rza1::map::SCIF_STRIDE;
    // Set up SCIF0 as the firmware would at boot: 8N1, transmit+receive on.
    // No baud-exact timing is claimed; the ns steps below are generous.
    board.write(&Ctx { now_ns: 0 }, base + SMR, 2, 0, &mut ram);
    board.write(&Ctx { now_ns: 0 }, base + BRR, 1, 107, &mut ram); // 19200 baud
    board.write(&Ctx { now_ns: 0 }, base + SCR, 2, 0x30, &mut ram); // TE|RE

    let query = [0xfe, 0xfe, 0x94, 0xe0, 3, 0xfd];
    let tx = [0xfe, 0xfe, 0x94, 0xe0, 0x1c, 0, 1, 0xfd];
    for b in [&query[..], &tx[..]] {
        usb.controller.events.push_back((
            Event::Out {
                ep: 1,
                len: b.len(),
            },
            b.to_vec(),
        ));
    }
    usb.poll();
    let mut stream = stream::Stream::new(None);
    let mut buf = [0; 512];
    stream.service(&mut board, &bridge, 0, 0, &mut buf, &mut |_, _| {});
    board.run_due(&Ctx { now_ns: 0 }, &mut ram);
    let mut received = vec![];
    let mut ns = 0;
    for _ in 0..query.len() {
        ns += 600_000;
        let ctx = Ctx { now_ns: ns };
        // Visit the wire deadlines; one coarse tick is not ten UART bits.
        while let Some(due) = board.next_event_ns().filter(|due| *due < ns) {
            board.run_due(&Ctx { now_ns: due }, &mut ram);
        }
        board.run_due(&ctx, &mut ram);
        received.push(board.read(&ctx, base + FRDR, 1, &mut ram).unwrap().0 as u8);
        board.read(&ctx, base + FSR, 2, &mut ram);
        board.write(&ctx, base + FSR, 2, 0, &mut ram);
    }
    assert_eq!(received, query);
    assert_eq!(board.stats.civ_to_cpu, query.len() as u64);
    // Stand-in CPU (no firmware runs here) writes its own SCIF FTDR. No
    // reply is synthesized by hv; this models what firmware would send.
    let reply = [0xfe, 0xfe, 0xe0, 0x94, 3, 0, 0x40, 0x07, 0x07, 0, 0xfd];
    for b in reply {
        board.write(&Ctx { now_ns: ns }, base + FTDR, 1, b as u32, &mut ram);
        ns += 600_000;
        board.run_due(&Ctx { now_ns: ns }, &mut ram);
    }
    stream.service(&mut board, &bridge, ns, 0, &mut buf, &mut |_, _| {});
    usb.poll();
    assert_eq!(usb.controller.serial, reply);
    assert_eq!(board.stats.civ_from_cpu, reply.len() as u64);
    assert_eq!(board.stats.civ_lost, 0);
}
