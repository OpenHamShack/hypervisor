//! Core 0's IC-705 UDP bridge. Kept separate so the timer path can run in
//! a host test with a debug sink that rejects any print during service.

use super::{radio, uart, GuestRam, Ctx, Ordering};



pub struct Udp705 {
    pub udp_in: u64,
    pub udp_out: u64,
}

impl Udp705 {
    pub(super) const fn new() -> Udp705 {
        Udp705 { udp_in: 0, udp_out: 0 }
    }

    pub(super) fn report(&self, board: &radio::board::Board) {
        use bcm2710_net::guest_udp as g;
        let w = &board.parts.wlan;
        println!(
            "icom-hv: net: the guest's UDP: {} datagrams to the radio, {} from it; host {} received, {} sent, {} dropped, {} ports open; module {} sends dropped, {} receives dropped, {} queue evictions",
            self.udp_in, self.udp_out, g::RECEIVED.load(Ordering::Relaxed), g::SENT.load(Ordering::Relaxed),
            g::DROPPED.load(Ordering::Relaxed), g::OPEN.load(Ordering::Relaxed),
            w.stats.sends_dropped, w.stats.received_dropped, w.net.overflowed,
        );
    }
}

/// Move whole frames without waiting for the UART or the network core.
/// A drop changes counters only: a diagnostic print here held the UART's
/// line lock for about 15 ms, stopping the network core's next print too.
/// The counters are printed once, by `report`, after the run has stopped.
pub(super) fn service(u: &mut Udp705, board: &mut radio::board::Board, ctx: &Ctx, mem: &mut GuestRam) {
    use bcm2710_net::guest_udp::{FROM_GUEST, TO_GUEST};
    use hv_core::udpframe;
    #[cfg(feature = "wifi-radio")] board.parts.wlan.radio_service(ctx.now_ns, &bcm2710_net::wifi_radio::LINK);
    let mut f = [0u8; udpframe::MAX];
    while FROM_GUEST.free() >= udpframe::MAX {
        let k = board.udp_take(&mut f);
        if k == 0 {
            break;
        }
        FROM_GUEST.push(&f[..k]);
        u.udp_out += 1;
    }
    while TO_GUEST.len() >= udpframe::HEADER {
        TO_GUEST.pop(&mut f[..udpframe::HEADER]);
        let len = udpframe::Header::decode(&f).map_or(0, |h| h.len as usize);
        TO_GUEST.pop(&mut f[udpframe::HEADER..udpframe::HEADER + len]);
        board.udp_feed(ctx, mem, &f[..udpframe::HEADER + len]);
        u.udp_in += 1;
    }
}
