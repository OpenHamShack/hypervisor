//! Raw SCIF0 byte mover for the explicitly selected non-Icom guest.
use bcm2710_net::links::Link;
use ic9700::board::Board;
pub struct UsbCiv {
    seen: u32,
}
impl UsbCiv {
    pub const fn new() -> Self {
        Self { seen: 0 }
    }
    /// QEMU's two physical byte streams are attached before guest reset.
    /// Consume that initial session marker without discarding boot output.
    pub fn attached(&mut self) {
        self.seen = 1;
    }
    pub fn service<const I: usize, const O: usize>(
        &mut self,
        board: &mut Board,
        link: &Link<I, O>,
        buf: &mut [u8],
    ) {
        let c = link.change(&mut self.seen);
        if c.gone || c.came {
            board.console_session();
        }
        let room = board.console_room().min(buf.len());
        let n = link.receive(&mut buf[..room]);
        #[cfg(not(feature = "dstargate"))]
        board.console_feed(&buf[..n]);
        #[cfg(feature = "test-txcheck")] crate::txcheck::input(&buf[..n]);
        #[cfg(feature = "test-rxlevel")] crate::rxlevel::input(board, &buf[..n]);
        #[cfg(feature = "test-dspreply")] crate::dspreply::input(board, &buf[..n]);
        #[cfg(feature = "test-periph-window")] crate::periph_window::input(&buf[..n]);
        #[cfg(feature = "test-regcat")] crate::regcat::input(&buf[..n]);
        #[cfg(feature = "test-vgcap")] crate::vgcap::input(&buf[..n]);
        #[cfg(feature = "dstargate")]
        {
            // Binary CI-V passes immediately. Only a leading ! starts a host line.
            static mut LINE: ([u8; 128], usize) = ([0; 128], 0);
            let (line, used) = unsafe { &mut *(&raw mut LINE) };
            for &b in &buf[..n] {
                if *used == 0 && b != b'!' { board.console_feed(&[b]); continue; }
                if b == b'\n' || b == b'\r' {
                    if !crate::dstargate::command(board, &line[..*used]) {
                        board.console_feed(&line[..*used]); board.console_feed(&[b]);
                    }
                    *used = 0;
                } else if *used < line.len() { line[*used] = b; *used += 1; }
                else { crate::uart::print_line(format_args!("dstargate: error command-overflow")); *used = 0; }
            }
            crate::dstargate::poll();
        }
        #[cfg(feature = "ohs-store-log")]
        crate::ohs_store_log::console(&buf[..n]);
        let room = if link.is_connected() {
            link.from_radio.free().min(buf.len())
        } else {
            buf.len()
        };
        let mut n = 0;
        while n < room {
            let Some(b) = board.console_take() else { break };
            buf[n] = b;
            n += 1;
        }
        if link.is_connected() {
            link.from_radio.push(&buf[..n]);
        }
    }
}
