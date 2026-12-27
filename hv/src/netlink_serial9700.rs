//! Two external connectors, each with its own queues, guard and session.
use bcm2710_net::links::{Link, DATA_CIV};
use ic9700::{board::Board, serial::Port};
pub struct UsbCiv { seen: [u32; 2] }
impl UsbCiv {
    pub const fn new() -> Self { Self { seen: [0; 2] } }
    pub fn service<const I: usize, const O: usize>(&mut self, board: &mut Board, remote: &Link<I, O>, buf: &mut [u8]) {
        Self::wire(&mut self.seen[0], board, remote, buf, Port::Remote);
        Self::wire(&mut self.seen[1], board, &DATA_CIV, buf, Port::Data);
    }
    fn wire<const I: usize, const O: usize>(seen: &mut u32, board: &mut Board, link: &Link<I, O>, buf: &mut [u8], port: Port) {
        let change = link.change(seen);
        if change.gone || change.came { board.serial_session(port); }
        let room = board.serial_room(port).min(buf.len());
        let n = link.receive(&mut buf[..room]);
        assert_eq!(board.serial_feed(port, &buf[..n]), n);
        let room = if link.is_connected() { link.from_radio.free().min(buf.len()) } else { buf.len() };
        let mut n = 0;
        while n < room {
            let Some(b) = board.serial_take(port) else { break };
            buf[n] = b; n += 1;
        }
        if link.is_connected() { assert_eq!(link.from_radio.push(&buf[..n]), n); }
    }
}
