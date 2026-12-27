//! Core 0's bounded virtual Ethernet cable. No locks, I/O or prints here.
use bcm2710_net::guest_udp::{FROM_GUEST, TO_GUEST};
use core::sync::atomic::Ordering;
use hv_core::{
    mmio::GuestMem,
    udpframe::{self, Header},
};
use ic9700::{board::Board, lan::Cable};

pub fn service(cable: &mut Cable, board: &mut Board, mem: &mut dyn GuestMem) {
    #[cfg(feature = "usb-eth")]
    let up = bcm2710_net::roles::RADIO_ADDR.load(Ordering::Acquire) != 0;
    #[cfg(not(feature = "usb-eth"))]
    let up = bcm2710_net::links::ADDRESS.load(Ordering::Acquire) != 0;
    board.lan_link(up);
    if up {
        cable.bind(&FROM_GUEST);
    }
    let mut frame = [0; rza1::ether::FRAME_MAX];
    let mut reply = [0; rza1::ether::FRAME_MAX];
    // At most 16 egress and 16 ingress frames per millisecond; no burst can
    // monopolise the guest timer. Whole frames drop on bounded MAC pressure.
    for _ in 0..16 {
        let n = board.lan_take(&mut frame);
        if n == 0 {
            break;
        }
        if !up {
            continue;
        }
        #[cfg(feature = "ohs9700-relay")]
        {
            bcm2710_net::ohs9700_relay::note_shape(ic9700::lan::classify(&frame[..n]));
            // ARP: a copy, since the relay shares Cable's own gateway
            // identity rather than a distinct address - there is no
            // address left to route by, and Cable only ever answers a
            // request, so a reply meant for the relay is a harmless
            // no-op below. TCP: exclusively the relay's; Cable has no
            // business with it at all.
            if ic9700::lan::is_relay_arp(&frame[..n]) {
                bcm2710_net::ohs9700_relay::push_from_guest(&frame[..n]);
            }
            if ic9700::lan::is_relay_tcp(&frame[..n]) {
                bcm2710_net::ohs9700_relay::push_from_guest(&frame[..n]);
                continue;
            }
        }
        let k = cable.from_guest(&frame[..n], &FROM_GUEST, &mut reply);
        if k > 0 {
            board.lan_feed(&reply[..k], mem);
        }
    }
    let mut datagram = [0; udpframe::MAX_DATA];
    for _ in 0..16 {
        if TO_GUEST.len() < udpframe::HEADER {
            break;
        }
        let mut h = [0; udpframe::HEADER];
        TO_GUEST.pop(&mut h);
        let Some(h) = Header::decode(&h) else {
            break;
        };
        let n = h.len as usize;
        if TO_GUEST.pop(&mut datagram[..n]) != n {
            break;
        }
        if !up {
            continue;
        }
        let k = cable.to_guest(h, &datagram[..n], &mut frame);
        if k > 0 {
            board.lan_feed(&frame[..k], mem);
        }
    }
    // The relay's own frames (ARP included - it resolves the guest's MAC
    // itself) are already complete; feed them unmodified, bounded the
    // same way as the loops above.
    #[cfg(feature = "ohs9700-relay")]
    for _ in 0..16 {
        let mut relay_frame = [0u8; rza1::ether::FRAME_MAX];
        let Some(k) = bcm2710_net::ohs9700_relay::pop_to_guest(&mut relay_frame) else {
            break;
        };
        if up {
            // `lan_feed`'s bool says whether the model's own MAC/descriptor
            // checks (rza1::ether::receive_frame) took the frame at all -
            // distinct from whether OHS ever answers it, and the question
            // that bool has answered since this relay's first commit
            // without anyone reading it.
            if board.lan_feed(&relay_frame[..k], mem) {
                bcm2710_net::ohs9700_relay::note_fed(true);
            } else {
                bcm2710_net::ohs9700_relay::note_fed(false);
            }
            #[cfg(not(feature = "snapshot"))]
            {
                bcm2710_net::ohs9700_relay::note_rx_feed(board.lan_rx_feed_debug());
                let (rmcr_w, edrrr_w, cleared, rmcr, swr, eesr_swr) = board.lan_rx_debug();
                bcm2710_net::ohs9700_relay::note_regs(rmcr_w, edrrr_w, cleared, rmcr, swr, eesr_swr);
                let (edtrr_w, tx_attempted, tx_failed) = board.lan_tx_debug();
                bcm2710_net::ohs9700_relay::note_tx(edtrr_w, tx_attempted, tx_failed);
                let (edmr_rb, edrrr_rb, edtrr_rb) = board.lan_swr_readback_debug();
                bcm2710_net::ohs9700_relay::note_swr_readback(edmr_rb, edrrr_rb, edtrr_rb);
            }
        }
    }
}
