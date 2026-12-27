//! No socket or radio backend: even arbitrary CI-V remains in a mock.
#[path = "../../../tests/support/fuzz.rs"]
mod fuzz;
use bcm2710_net::{
    civ705::{CLIENTS, ClientLink, FRAME, Mux, Port},
    ctl,
};
use fuzz::{Fuzz, cases};
use std::collections::VecDeque;

#[test]
fn fuzzctl_bytes_numbers_and_debug_commands() {
    let seeds: &[&[u8]] = &[
        b"info",
        b"read ram 18446744073709551615 18446744073709551615",
        b"boot 4294967296 ffffffff dummy",
        b"sd insert 4294967296",
        b"read pcs 0 8",
        b"regs 1",
        b"watch 1 0xffffffff 4 rw",
        b"trace start",
        b"trace stop",
        b"dump 1",
        b"halt 255",
        b"card get ../../config.txt",
        b"rsba1 user dummy 16",
    ];
    let mut f = Fuzz(0x43544c);
    for i in 0..cases() {
        let b = f.mutate(seeds[i % seeds.len()], 4096);
        let _ = ctl::parse(&b); // Parsing only: never execute a command.
        let (off, len, size) = (f.next(), f.next(), f.next());
        assert_eq!(
            ctl::within(off, len, size),
            off <= size && len <= size.saturating_sub(off)
        );
    }
    // A wire number that does not fit the guest field must not wrap to zero.
    assert!(ctl::parse(b"sd insert 4294967296").is_err());
}

#[derive(Default)]
struct Mock {
    input: VecDeque<u8>,
    sent: usize,
}
impl Port for Mock {
    fn civ_room(&self) -> usize {
        FRAME
    }
    fn civ_feed(&mut self, data: &[u8]) -> usize {
        self.sent += data.len();
        data.len()
    }
    fn civ_take(&mut self) -> Option<u8> {
        self.input.pop_front()
    }
}
#[test]
fn fuzzciv_fragmentation_backpressure_disconnect_and_recovery() {
    let links: [ClientLink; CLIENTS] = std::array::from_fn(|_| ClientLink::new());
    let mut mux = Mux::new();
    let mut board = Mock::default();
    let mut f = Fuzz(0x434956);
    let mut scratch = [0; 4096];
    let read = [0xfe, 0xfe, 0xa4, 0xe0, 3, 0xfd];
    for i in 0..cases() {
        let k = f.next() % CLIENTS;
        if i % 7 == 0 {
            if links[k].is_connected() {
                links[k].disconnected();
            }
        } else if !links[k].is_connected() {
            links[k].connected();
        }
        let b = f.mutate(&read, 4096);
        links[k].to_radio.push(&b);
        board.input.extend(b.iter().copied());
        let (sent, received) = mux.service(
            &mut board,
            &links,
            i as u64 * 100_000_000,
            None,
            255,
            &mut |_, _| {},
        );
        assert!(sent <= FRAME as u64 && received <= 4096);
        assert!(board.input.len() <= 4096);
        // Exercise full client output for several passes without growing a mock log.
        if i % 4 == 0 {
            for l in &links {
                l.from_radio.pop(&mut scratch);
            }
        }
        board.input.clear();
    }
    for l in &links {
        if l.is_connected() {
            l.disconnected();
        }
        l.to_radio.pop(&mut scratch);
        l.from_radio.pop(&mut scratch);
    }
    mux.service(
        &mut board,
        &links,
        1_000_000_000_000,
        None,
        0,
        &mut |_, _| {},
    );
    links[0].connected();
    links[0].to_radio.push(&read);
    let before = board.sent;
    for i in 1..=3 {
        mux.service(
            &mut board,
            &links,
            1_000_000_000_000 + i * 100_000_000,
            None,
            0,
            &mut |_, _| {},
        );
    }
    assert_eq!(board.sent - before, read.len(), "fresh session recovers");
}
