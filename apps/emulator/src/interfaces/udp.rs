//! The LAN relay: the radio's own UDP sockets, opened for real.
//!
//! The IC-9700's and IC-705's firmware run Icom's network server (RS-BA1
//! login, CI-V, audio and scope streams, retransmission) on their own
//! network stacks; the radios' pchost services (`lan_service`,
//! `udp_service`) turn their traffic into `hv_core::udpframe`s, exactly
//! as the Pi's netlink glue does. This thread is the Pi's network core's
//! part: a BIND opens a host socket on the same port the firmware bound,
//! a SEND goes out of it, and whatever arrives on it goes back as a RECV
//! carrying the sender's real address, which the firmware then answers.
//! It reads none of the payloads.
//!
//! The firmware's own Network menu decides the ports (50001-50003 out of
//! the box) and who may log in: Network Control on and a user added, as
//! on the real radio. Nothing here adds a user or answers a login.
use super::{Running, Status};
use hv_core::bytering::ByteRing;
use hv_core::udpframe::{self, Header};
use std::collections::{BTreeMap, BTreeSet};
use std::io::ErrorKind;
use std::net::{Ipv4Addr, SocketAddr, SocketAddrV4, UdpSocket};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

/// Room for a few hundred datagrams each way: RS-BA1 audio and scope at
/// full rate are well under 100 a second, and the worker drains its side
/// every 16 ms guest slice.
pub const RING: usize = 1 << 18;

/// The IC-705's station address on the virtual network, given to it in a
/// CONFIG frame (the Pi gives it the Pi's own). The same test-net address
/// the IC-9700's virtual cable leases (ic9700::lan::GUEST); clients never
/// see it, since they talk to this computer's sockets.
pub const STATION: [u8; 16] = [192, 0, 2, 2, 255, 255, 255, 0, 192, 0, 2, 1, 0, 0, 0, 0];

/// Where clients appear to be, on the radio's side: TEST-NET-2, one
/// address per real client address, reached through the virtual router.
/// The radio never sees a client's real address, because the usual one is
/// 127.0.0.1, and a radio's IP stack will not send to a loopback address
/// that is not its own: the IC-9700 took every "are you there" and never
/// answered one until this mapping went in. A LAN address would work as
/// it is, but one rule for both keeps the paths the same.
const CLIENT_NET: [u8; 3] = [198, 51, 100];

/// A peer counts as connected this long after its last datagram.
const PEER_FRESH: Duration = Duration::from_secs(10);

/// The two rings between the worker and the relay, and what they share.
/// `from_guest` is pushed by the worker and popped here; `to_guest` the
/// other way round. Each ring has one producer and one consumer.
pub struct Rings {
    pub from_guest: ByteRing<RING>,
    pub to_guest: ByteRing<RING>,
    /// The guest ports bound, kept here rather than in a relay thread so a
    /// relay started later (LAN switched back on) opens them again: the
    /// firmware binds once at boot and never says so twice.
    bound: Mutex<BTreeSet<u16>>,
    /// Bumped at each power-on; a relay closes the last boot's sockets.
    generation: AtomicU64,
    /// The worker owes the radio a CONFIG (705): at power-on, or when LAN
    /// goes on or off.
    pub config_due: AtomicBool,
}

impl Rings {
    pub fn new() -> Rings {
        Rings {
            from_guest: ByteRing::new(),
            to_guest: ByteRing::new(),
            bound: Mutex::new(BTreeSet::new()),
            generation: AtomicU64::new(0),
            config_due: AtomicBool::new(true),
        }
    }
    /// Worker side, at power-on (it is `to_guest`'s consumer).
    pub fn begin_session(&self) {
        self.to_guest.clear();
        self.bound.lock().unwrap().clear();
        self.generation.fetch_add(1, Ordering::Relaxed);
        self.config_due.store(true, Ordering::Relaxed);
    }
}

impl Default for Rings {
    fn default() -> Self {
        Self::new()
    }
}

struct Relay {
    rings: Arc<Rings>,
    ip: Ipv4Addr,
    sockets: BTreeMap<u16, UdpSocket>,
    peers: BTreeMap<SocketAddr, Instant>,
    /// Real client address -> the address the radio sees (CLIENT_NET).
    seen_as: BTreeMap<Ipv4Addr, Ipv4Addr>,
    generation: u64,
    status: Arc<Status>,
    failed: BTreeSet<u16>,
}

impl Relay {
    fn open(&mut self, port: u16) {
        if self.sockets.contains_key(&port) {
            return;
        }
        // The firmware's own port number, so a client pointed at the radio's
        // configured ports finds them here. Not a different one when it is
        // taken: RS-BA1 tells the client the radio's port numbers inside
        // the protocol, so a remapped port would only fail later and less
        // clearly. A port in use (wfview's own server, another emulator)
        // shows as the error instead.
        let socket = match UdpSocket::bind((self.ip, port)) {
            Ok(s) => s,
            Err(e) => {
                self.failed.insert(port);
                *self.status.error.lock().unwrap() = Some(format!("UDP {}:{port}: {e}", self.ip));
                return;
            }
        };
        let _ = socket.set_nonblocking(true);
        self.sockets.insert(port, socket);
        self.publish();
    }

    fn publish(&self) {
        let ports: Vec<String> = self.sockets.keys().map(u16::to_string).collect();
        let place = if ports.is_empty() {
            "waiting for the radio's network server".to_string()
        } else {
            format!("{} UDP {}", self.ip, ports.join(", "))
        };
        *self.status.place.lock().unwrap() = place;
    }

    fn step(&mut self) -> bool {
        let generation = self.rings.generation.load(Ordering::Relaxed);
        if generation != self.generation {
            self.generation = generation;
            self.sockets.clear();
            self.failed.clear();
            *self.status.error.lock().unwrap() = None;
            self.publish();
        }
        let bound = self.rings.bound.lock().unwrap().clone();
        for port in bound {
            if !self.failed.contains(&port) {
                self.open(port);
            }
        }
        let mut busy = false;
        let mut f = [0u8; udpframe::MAX];
        let rings = self.rings.clone();
        let ring = &rings.from_guest;
        while ring.len() >= udpframe::HEADER {
            busy = true;
            ring.pop(&mut f[..udpframe::HEADER]);
            let Some(h) = Header::decode(&f) else {
                ring.clear(); // out of step: nothing after it can be trusted
                break;
            };
            let n = h.len as usize;
            if ring.pop(&mut f[..n]) != n {
                break;
            }
            match h.kind {
                udpframe::BIND => {
                    self.rings.bound.lock().unwrap().insert(h.port);
                    self.open(h.port);
                }
                udpframe::UNBIND => {
                    self.rings.bound.lock().unwrap().remove(&h.port);
                    self.sockets.remove(&h.port);
                    self.publish();
                }
                udpframe::SEND => {
                    if let Some(s) = self.sockets.get(&h.port) {
                        let peer = Ipv4Addr::from(h.peer);
                        if let Some((&real, _)) = self.seen_as.iter().find(|&(_, &v)| v == peer) {
                            let _ = s.send_to(&f[..n], SocketAddrV4::new(real, h.peer_port));
                        }
                    }
                }
                // DNS and the 705's TCP: nothing an RS-BA1 client needs.
                _ => {}
            }
        }
        let mut data = [0u8; udpframe::MAX_DATA];
        for (&port, s) in &self.sockets {
            loop {
                match s.recv_from(&mut data) {
                    Ok((n, SocketAddr::V4(from))) => {
                        busy = true;
                        self.peers.insert(SocketAddr::V4(from), Instant::now());
                        self.status.heard();
                        let Some(peer) = seen_as(&mut self.seen_as, *from.ip()) else { continue };
                        let h = Header { kind: udpframe::RECV, len: 0, port, peer: peer.octets(), peer_port: from.port() };
                        let k = udpframe::put(&mut f, h, &data[..n]);
                        if k > 0 && self.rings.to_guest.free() >= k {
                            self.rings.to_guest.push(&f[..k]);
                        } else {
                            self.status.dropped.fetch_add(1, Ordering::Relaxed);
                        }
                    }
                    Ok(_) => {}
                    Err(e) if e.kind() == ErrorKind::WouldBlock => break,
                    // A Windows UDP socket reports an earlier send's ICMP
                    // "port unreachable" here; it is not the socket failing.
                    Err(_) => break,
                }
            }
        }
        self.peers.retain(|_, t| t.elapsed() < PEER_FRESH);
        self.status.clients.store(self.peers.len(), Ordering::Relaxed);
        busy
    }
}

/// The address the radio sees `real` as, given one if it is new; None
/// past 253 clients, which is a lot of rigs.
fn seen_as(map: &mut BTreeMap<Ipv4Addr, Ipv4Addr>, real: Ipv4Addr) -> Option<Ipv4Addr> {
    let next = map.len();
    if let Some(&v) = map.get(&real) {
        return Some(v);
    }
    let [a, b, c] = CLIENT_NET;
    let v = (next < 253).then(|| Ipv4Addr::new(a, b, c, next as u8 + 1))?;
    map.insert(real, v);
    Some(v)
}

/// Relay the radio's sockets on `ip` until dropped.
pub fn serve(rings: Arc<Rings>, ip: Ipv4Addr) -> Running {
    let status = Arc::new(Status::default());
    let stop = Arc::new(AtomicBool::new(false));
    let mut running = Running::new(status.clone(), stop.clone());
    status.begin(String::new());
    let generation = rings.generation.load(Ordering::Relaxed);
    let mut relay = Relay {
        rings,
        ip,
        sockets: BTreeMap::new(),
        peers: BTreeMap::new(),
        seen_as: BTreeMap::new(),
        generation,
        status,
        failed: BTreeSet::new(),
    };
    relay.publish();
    running.threads.push(std::thread::spawn(move || {
        while !stop.load(Ordering::Relaxed) {
            if !relay.step() {
                std::thread::sleep(Duration::from_millis(1));
            }
        }
    }));
    running
}

#[cfg(test)]
mod tests {
    use super::*;

    fn frame(h: Header, data: &[u8]) -> Vec<u8> {
        let mut f = vec![0; udpframe::MAX];
        let n = udpframe::put(&mut f, h, data);
        f.truncate(n);
        f
    }

    fn wait(mut done: impl FnMut() -> bool) {
        let deadline = Instant::now() + Duration::from_secs(5);
        while !done() {
            assert!(Instant::now() < deadline, "timed out");
            std::thread::sleep(Duration::from_millis(2));
        }
    }

    /// A free UDP port on 127.0.0.1, for the "firmware" to bind.
    fn free_port() -> u16 {
        UdpSocket::bind("127.0.0.1:0").unwrap().local_addr().unwrap().port()
    }

    #[test]
    fn the_firmwares_socket_is_opened_for_real_and_answers_its_client() {
        let rings = Arc::new(Rings::new());
        let relay = serve(rings.clone(), Ipv4Addr::LOCALHOST);
        let port = free_port();
        let bind = Header { kind: udpframe::BIND, len: 0, port, peer: [0; 4], peer_port: 0 };
        rings.from_guest.push(&frame(bind, &[]));
        let client = UdpSocket::bind("127.0.0.1:0").unwrap();
        client.set_read_timeout(Some(Duration::from_secs(5))).unwrap();
        wait(|| relay.status.place.lock().unwrap().contains(&port.to_string()));
        // A client's "are you there", reaching the guest with its address.
        client.send_to(b"\x10\x00\x00\x00\x03\x00", ("127.0.0.1", port)).unwrap();
        wait(|| rings.to_guest.len() > 0);
        let mut f = [0; udpframe::MAX];
        rings.to_guest.pop(&mut f[..udpframe::HEADER]);
        let h = Header::decode(&f).unwrap();
        // From 127.0.0.1, which the radio would not answer, so it is
        // shown another address and its answers mapped back.
        assert_eq!((h.kind, h.port, h.peer), (udpframe::RECV, port, [198, 51, 100, 1]));
        assert_eq!(h.peer_port, client.local_addr().unwrap().port());
        let n = rings.to_guest.pop(&mut f[..h.len as usize]);
        assert_eq!(&f[..n], b"\x10\x00\x00\x00\x03\x00");
        // The firmware's answer goes back to that address from its port.
        let send = Header { kind: udpframe::SEND, len: 0, port, peer: h.peer, peer_port: h.peer_port };
        rings.from_guest.push(&frame(send, b"\x10\x00\x00\x00\x04\x00"));
        let mut buf = [0; 64];
        let (n, from) = client.recv_from(&mut buf).unwrap();
        assert_eq!((&buf[..n], from.port()), (&b"\x10\x00\x00\x00\x04\x00"[..], port));
        assert_eq!(relay.status.clients.load(Ordering::Relaxed), 1);

        // LAN off and on again: the boot's bind is remembered.
        drop(relay);
        let relay = serve(rings.clone(), Ipv4Addr::LOCALHOST);
        wait(|| relay.status.place.lock().unwrap().contains(&port.to_string()));
        // A new boot closes them until its firmware binds again.
        rings.begin_session();
        wait(|| !relay.status.place.lock().unwrap().contains(&port.to_string()));
    }

    #[test]
    fn a_port_in_use_is_reported() {
        let rings = Arc::new(Rings::new());
        let relay = serve(rings.clone(), Ipv4Addr::LOCALHOST);
        let taken = UdpSocket::bind("127.0.0.1:0").unwrap();
        let port = taken.local_addr().unwrap().port();
        let bind = Header { kind: udpframe::BIND, len: 0, port, peer: [0; 4], peer_port: 0 };
        rings.from_guest.push(&frame(bind, &[]));
        wait(|| relay.status.error.lock().unwrap().is_some());
    }
}
