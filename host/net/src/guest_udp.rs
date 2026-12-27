//! The guest's UDP sockets on the host's addresses: the IC-705's WLAN
//! module model (radios/ic705 wlan/sock.rs) opens ports and sends and
//! receives datagrams; this end opens real smoltcp UDP sockets on every
//! interface core 3 has (the Ethernet and, with Wi-Fi, the Wi-Fi), so a
//! client reaches the radio's own RS-BA1 server at the Pi's addresses.
//!
//! The two ends speak only `hv_core::udpframe` frames through the two
//! rings below; hv's netlink copies them between the rings and the board
//! once a millisecond of guest time, from the timer path, as it does CI-V.
//! Nothing here touches the guest, and nothing on core 0 polls: a datagram
//! that arrives waits in `TO_GUEST` until netlink's next pass.
//!
//! Only the ports the firmware binds are opened, and only while it holds
//! them. A reply goes out of the interface its peer's last datagram came
//! in on, so a client on the Wi-Fi is answered over the Wi-Fi.
//!
//! Built only with `guest-udp`, which hv turns on for the IC-705: the other
//! radios' images do not contain it.

use hv_core::bytering::ByteRing;
use hv_core::udpframe::{self, Header};
use core::sync::atomic::{AtomicU32, Ordering};

/// Host to guest: datagrams received. 32 KB is over twenty audio packets.
pub static TO_GUEST: ByteRing<32768> = ByteRing::new();
/// Guest to host: binds, unbinds and datagrams to send.
pub static FROM_GUEST: ByteRing<16384> = ByteRing::new();

pub static RECEIVED: AtomicU32 = AtomicU32::new(0);
pub static SENT: AtomicU32 = AtomicU32::new(0);
/// Requests dropped: no free port slot, an invalid send, or a send from
/// a port the guest never bound. Full socket queues defer the send.
pub static DROPPED: AtomicU32 = AtomicU32::new(0);
/// Ports open now.
pub static OPEN: AtomicU32 = AtomicU32::new(0);

/// Ports the guest may hold at once: the RS-BA1 server's three, NetBIOS,
/// NTP, and one spare.
pub const SLOTS: usize = 8;
/// Interfaces: 0 the Ethernet, 1 the Wi-Fi.
pub const IFACES: usize = if cfg!(feature = "usb-eth") { 3 } else { 2 };

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SendError {
    /// The socket needs a network poll before it can take more data.
    Full,
    Invalid,
}

/// What `Ports` needs of the host's sockets: one per slot and interface,
/// made at start-up.
pub trait Udp: crate::guest_tcp::Tcp + crate::guest_dns::Dns {
    /// Whether interface `i` exists in this build.
    fn has(&self, i: usize) -> bool;
    /// Route an unsolicited datagram (for example an NTP request).
    fn route(&self, _: [u8; 4]) -> Option<usize> { (0..IFACES).find(|&i| self.has(i)) }
    fn bind(&mut self, slot: usize, i: usize, port: u16) -> bool;
    fn close(&mut self, slot: usize, i: usize);
    fn send(&mut self, slot: usize, i: usize, peer: [u8; 4], peer_port: u16, data: &[u8]) -> Result<(), SendError>;
    /// One datagram waiting on that socket, into `buf`: (length, peer,
    /// peer port).
    fn recv(&mut self, slot: usize, i: usize, buf: &mut [u8]) -> Option<(usize, [u8; 4], u16)>;
}

#[derive(Clone, Copy, Default)]
struct Slot {
    /// 0: free.
    port: u16,
}

/// Remember endpoints rather than the last packet on an entire server
/// port: two LAN clients can use Ethernet and Wi-Fi concurrently.
#[derive(Clone, Copy)]
struct Peer { port: u16, ip: [u8; 4], peer_port: u16, interface: usize }
const PEERS: usize = 32;
const EMPTY_PEER: Peer = Peer { port: 0, ip: [0; 4], peer_port: 0, interface: 0 };

pub struct Ports {
    streams: crate::guest_tcp::Streams,
    resolver: crate::guest_dns::Resolver,
    slots: [Slot; SLOTS],
    peers: [Peer; PEERS],
    next_peer: usize,
    buf: [u8; udpframe::MAX],
    /// A full socket leaves this frame in `buf` for the next pass, along
    /// with its interface. Stop taking requests so the ring back-pressures
    /// core 0, in frame order.
    pending: Option<(Header, usize)>,
    /// A frame taken from `FROM_GUEST` whose header said more data than
    /// was there: never, since frames are pushed whole; kept for safety.
    pub bad: u32,
}

impl Default for Ports {
    fn default() -> Self {
        Self::new()
    }
}

impl Ports {
    pub const fn new() -> Ports {
        Ports { streams: crate::guest_tcp::Streams::new(), resolver: crate::guest_dns::Resolver::new(), slots: [Slot { port: 0 }; SLOTS], peers: [EMPTY_PEER; PEERS], next_peer: 0, buf: [0; udpframe::MAX], pending: None, bad: 0 }
    }

    pub fn reconfigure(&mut self, u: &mut impl Udp, mask: u8) {
        self.resolver.reconfigure(u);
        for (k, s) in self.slots.iter_mut().enumerate() {
            if s.port == 0 { continue; }
            for i in 0..IFACES {
                if u.has(i) { u.close(k, i); u.bind(k, i, s.port); }
                else { u.close(k, i); }
            }
        }
        for p in &mut self.peers { if mask & (1 << p.interface) == 0 { *p = EMPTY_PEER; } }
        self.streams.reconfigure(u, mask);
    }

    fn slot(&self, port: u16) -> Option<usize> {
        (port != 0).then(|| self.slots.iter().position(|s| s.port == port)).flatten()
    }

    /// One pass: the guest's requests, then what has arrived. Returns
    /// whether anything moved.
    pub fn step(&mut self, u: &mut impl Udp) -> bool {
        let mut moved = false;
        if let Some((h, i)) = self.pending {
            if self.request(u, h, h.len as usize, Some(i)).is_ok() {
                self.pending = None;
                moved = true;
            }
        }
        // A guest can refill the ring while core 3 drains it. Only service
        // the bytes published at entry, leaving later frames for the next pass.
        let mut remaining = FROM_GUEST.len();
        while self.pending.is_none() && remaining >= udpframe::HEADER {
            let mut h = [0u8; udpframe::HEADER];
            FROM_GUEST.pop(&mut h);
            remaining -= udpframe::HEADER;
            let Some(h) = Header::decode(&h) else {
                // Out of step: drop everything rather than misread.
                self.bad += 1;
                let mut sink = [0u8; 256];
                while remaining > 0 {
                    let n = FROM_GUEST.pop(&mut sink[..remaining.min(256)]);
                    if n == 0 { break; }
                    remaining -= n;
                }
                break;
            };
            let n = h.len as usize;
            let available = n.min(remaining);
            if FROM_GUEST.pop(&mut self.buf[..available]) != n {
                self.bad += 1;
                break;
            }
            remaining -= n;
            moved = true;
            if let Err(i) = self.request(u, h, n, None) {
                self.pending = Some((h, i));
            }
        }
        // Core 0 can also drain TO_GUEST concurrently. Bound this receive
        // pass by its initial free space, even with continuously ready sockets.
        let mut receive_budget = TO_GUEST.free();
        for k in 0..SLOTS {
            if self.slots[k].port == 0 {
                continue;
            }
            for i in 0..IFACES {
                while u.has(i) && receive_budget >= udpframe::MAX && TO_GUEST.free() >= udpframe::MAX {
                    // Receiving must not overwrite a deferred send.
                    let mut frame = [0u8; udpframe::MAX];
                    let Some((n, peer, peer_port)) = u.recv(k, i, &mut frame[udpframe::HEADER..]) else { break };
                    let h = Header { kind: udpframe::RECV, len: n as u16, port: self.slots[k].port, peer, peer_port };
                    frame[..udpframe::HEADER].copy_from_slice(&h.encode());
                    TO_GUEST.push(&frame[..udpframe::HEADER + n]);
                    receive_budget -= udpframe::HEADER + n;
                    let port = self.slots[k].port;
                    let at = self.peers.iter().position(|p| p.port == port && p.ip == peer && p.peer_port == peer_port).unwrap_or_else(|| {
                        let at = self.next_peer;
                        self.next_peer = (at + 1) % PEERS;
                        at
                    });
                    self.peers[at] = Peer { port, ip: peer, peer_port, interface: i };
                    RECEIVED.fetch_add(1, Ordering::Relaxed);
                    moved = true;
                }
            }
        }
        moved | self.streams.step(u) | self.resolver.step(u)
    }

    /// Return the chosen interface on temporary back pressure, so a retry
    /// stays on it even if another interface receives in the meantime.
    fn request(&mut self, u: &mut impl Udp, h: Header, n: usize, retry_on: Option<usize>) -> Result<(), usize> {
        if (16..32).contains(&h.kind) { return self.streams.request(u, h, &self.buf[..n]); }
        if (32..35).contains(&h.kind) { return self.resolver.request(u, h, &self.buf[..n]); }
        if hv_core::guestnet::reserved(h.port) { return Ok(()); }
        match h.kind {
            udpframe::BIND if self.slot(h.port).is_none() => {
                let Some(k) = self.slots.iter().position(|s| s.port == 0) else {
                    DROPPED.fetch_add(1, Ordering::Relaxed);
                    return Ok(());
                };
                let mut any = false;
                for i in 0..IFACES {
                    any |= u.has(i) && u.bind(k, i, h.port);
                }
                if any {
                    self.slots[k] = Slot { port: h.port };
                    OPEN.fetch_add(1, Ordering::Relaxed);
                }
            }
            udpframe::UNBIND => {
                if let Some(k) = self.slot(h.port) {
                    for i in 0..IFACES {
                        if u.has(i) {
                            u.close(k, i);
                        }
                    }
                    self.slots[k] = Slot::default();
                    for p in &mut self.peers { if p.port == h.port { *p = EMPTY_PEER; } }
                    OPEN.fetch_sub(1, Ordering::Relaxed);
                }
            }
            udpframe::SEND => {
                let mut send_on = 0;
                let result = self.slot(h.port).map_or(Err(SendError::Invalid), |k| {
                    let i = retry_on.or_else(|| self.peers.iter().find(|p| p.port == h.port && p.ip == h.peer && p.peer_port == h.peer_port).map(|p| p.interface));
                    let Some(i) = i.filter(|&i| u.has(i)).or_else(|| u.route(h.peer)) else { return Err(SendError::Invalid); };
                    send_on = i;
                    u.send(k, i, h.peer, h.peer_port, &self.buf[..n])
                });
                let c = match result {
                    Ok(()) => &SENT,
                    Err(SendError::Full) => return Err(send_on),
                    Err(SendError::Invalid) => &DROPPED,
                };
                c.fetch_add(1, Ordering::Relaxed);
            }
            _ => {}
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::VecDeque;
    use std::vec::Vec;

    extern crate std;

    /// Sockets as a table: which ports each holds, what each sent, and
    /// datagrams waiting.
    #[derive(Default)]
    struct Fake {
        wifi: bool,
        room: Option<usize>,
        attempts: usize,
        bound: [[Option<u16>; IFACES]; SLOTS],
        sent: Vec<(usize, usize, [u8; 4], u16, Vec<u8>)>,
        waiting: [[VecDeque<(Vec<u8>, [u8; 4], u16)>; IFACES]; SLOTS],
    }

    impl Udp for Fake {
        fn has(&self, i: usize) -> bool {
            i == 0 || self.wifi
        }
        fn bind(&mut self, slot: usize, i: usize, port: u16) -> bool {
            self.bound[slot][i] = Some(port);
            true
        }
        fn close(&mut self, slot: usize, i: usize) {
            self.bound[slot][i] = None;
        }
        fn send(&mut self, slot: usize, i: usize, peer: [u8; 4], peer_port: u16, data: &[u8]) -> Result<(), SendError> {
            self.attempts += 1;
            if peer_port == 0 {
                return Err(SendError::Invalid);
            }
            if let Some(room) = self.room.as_mut() {
                if *room == 0 {
                    return Err(SendError::Full);
                }
                *room -= 1;
            }
            self.sent.push((slot, i, peer, peer_port, data.to_vec()));
            Ok(())
        }
        fn recv(&mut self, slot: usize, i: usize, buf: &mut [u8]) -> Option<(usize, [u8; 4], u16)> {
            let (d, p, pp) = self.waiting[slot][i].pop_front()?;
            buf[..d.len()].copy_from_slice(&d);
            Some((d.len(), p, pp))
        }
    }
    impl crate::guest_tcp::Tcp for Fake {}
    impl crate::guest_dns::Dns for Fake {}

    fn guest(kind: u8, port: u16, peer: [u8; 4], peer_port: u16, data: &[u8]) {
        let mut b = [0u8; udpframe::MAX];
        let n = udpframe::put(&mut b, Header { kind, len: 0, port, peer, peer_port }, data);
        assert_eq!(FROM_GUEST.push(&b[..n]), n);
    }

    fn take() -> Option<(Header, Vec<u8>)> {
        let mut h = [0u8; udpframe::HEADER];
        if TO_GUEST.pop(&mut h) == 0 {
            return None;
        }
        let h = Header::decode(&h).unwrap();
        let mut d = std::vec![0u8; h.len as usize];
        TO_GUEST.pop(&mut d);
        Some((h, d))
    }

    /// One test, as the rings are statics: bind on both interfaces, a
    /// datagram in on the Wi-Fi, the reply out of the Wi-Fi, a send from
    /// a port never bound dropped, and the unbind closing both.
    #[test]
    fn ports_follow_the_guest_and_replies_follow_the_peer() {
        let mut u = Fake { wifi: true, ..Fake::default() };
        let mut p = Ports::new();
        guest(udpframe::BIND, 50001, [0; 4], 0, &[]);
        guest(udpframe::BIND, 50001, [0; 4], 0, &[]);
        assert!(p.step(&mut u));
        assert_eq!(&u.bound[0][..2], [Some(50001), Some(50001)]);
        assert_eq!(u.bound[1], [None; IFACES], "a second bind of the same port is the same slot");
        u.waiting[0][1].push_back((b"hello".to_vec(), [192, 168, 1, 208], 50123));
        p.step(&mut u);
        let (h, d) = take().unwrap();
        assert_eq!((h.kind, h.port, h.peer, h.peer_port, d.as_slice()), (udpframe::RECV, 50001, [192, 168, 1, 208], 50123, &b"hello"[..]));
        guest(udpframe::SEND, 50001, [192, 168, 1, 208], 50123, b"hi");
        guest(udpframe::SEND, 40000, [192, 168, 1, 208], 50123, b"nobody");
        let dropped = DROPPED.load(Ordering::Relaxed);
        p.step(&mut u);
        assert_eq!(u.sent, [(0, 1, [192, 168, 1, 208], 50123, b"hi".to_vec())]);
        assert_eq!(DROPPED.load(Ordering::Relaxed), dropped + 1);
        // The opening burst exceeds the socket's 16 metadata entries.
        // A full queue gets one attempt per pass, while inbound data still
        // moves; later requests (including close) keep their order.
        let sent = SENT.load(Ordering::Relaxed);
        u.sent.clear();
        u.room = Some(16);
        for k in 0..40u8 {
            guest(udpframe::SEND, 50001, [192, 168, 1, 208], 50123, &[k]);
        }
        guest(udpframe::SEND, 50001, [192, 168, 1, 208], 0, b"invalid peer");
        guest(udpframe::UNBIND, 50001, [0; 4], 0, &[]);
        assert!(p.step(&mut u));
        assert_eq!(u.sent.len(), 16);
        assert!(FROM_GUEST.len() > 0);
        let attempts = u.attempts;
        assert!(!p.step(&mut u), "a full socket returns without spinning");
        assert_eq!(u.attempts, attempts + 1);
        u.waiting[0][0].push_back((b"still receiving".to_vec(), [192, 168, 1, 208], 50123));
        assert!(p.step(&mut u));
        assert_eq!(take().unwrap().1, b"still receiving");
        assert_eq!(DROPPED.load(Ordering::Relaxed), dropped + 1);
        u.room = None;
        p.step(&mut u);
        assert_eq!(u.sent.iter().map(|s| s.4[0]).collect::<Vec<_>>(), (0..40u8).collect::<Vec<_>>());
        assert_eq!(u.sent[16].1, 1, "the deferred send keeps its original interface");
        assert_eq!(u.sent[17].1, 0, "the same endpoint can move to another interface");
        assert_eq!(SENT.load(Ordering::Relaxed), sent + 40);
        assert_eq!(DROPPED.load(Ordering::Relaxed), dropped + 2, "invalid sends are counted and skipped");
        assert_eq!(u.bound[0], [None; IFACES]);
        assert!(!p.step(&mut u), "nothing to do");
        assert!(take().is_none());
    }
}
