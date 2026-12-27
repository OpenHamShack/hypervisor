//! Core 0's bounded port B byte mover, called only from netlink's existing
//! 1 ms timer pass. No new guest deadline, polling trap, framing or mux.
use crate::radio;
use bcm2710_net::links::Link;

pub struct Aux705 { seen: u32 }

impl Aux705 {
    pub const fn new() -> Self { Self { seen: 0 } }

    pub fn service<const I: usize, const O: usize>(&mut self, board: &mut radio::board::Board,
        link: &Link<I, O>, buf: &mut [u8]) {
        // A reconnect skips input from the previous client, as CI-V does.
        link.change(&mut self.seen);
        let room = board.aux_room().min(buf.len());
        let got = link.to_radio.pop(&mut buf[..room]);
        if got > 0 {
            // Only core 0 produces into the board queue, so the room just
            // observed cannot shrink before this feed.
            board.aux_feed(&buf[..got]);
        }
        let room = link.from_radio.free().min(buf.len());
        let mut n = 0;
        while n < room {
            let Some(b) = board.aux_take() else { break };
            buf[n] = b;
            n += 1;
        }
        link.from_radio.push(&buf[..n]);
    }
}
