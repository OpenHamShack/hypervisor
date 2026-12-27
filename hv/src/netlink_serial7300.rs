//! Bounded SCIF1 byte mover, on the existing 1 ms netlink pass.
use bcm2710_net::links::Link;
use ic7300::{board::Board, serial::Port};
pub struct UsbCiv {
    seen: u32,
}
impl UsbCiv {
    pub const fn new() -> Self {
        Self { seen: 0 }
    }
    pub fn service<const I: usize, const O: usize>(
        &mut self,
        board: &mut Board,
        link: &Link<I, O>,
        buf: &mut [u8],
    ) {
        let change = link.change(&mut self.seen);
        if change.gone || change.came {
            board.serial_session(Port::Usb);
        }
        let room = board.serial_room(Port::Usb).min(buf.len());
        let n = link.receive(&mut buf[..room]);
        board.serial_feed(Port::Usb, &buf[..n]);
        let room = if link.is_connected() {
            link.from_radio.free().min(buf.len())
        } else {
            buf.len()
        };
        let mut n = 0;
        while n < room {
            let Some(b) = board.serial_take(Port::Usb) else {
                break;
            };
            buf[n] = b;
            n += 1;
        }
        if link.is_connected() {
            link.from_radio.push(&buf[..n]);
        }
    }
}
