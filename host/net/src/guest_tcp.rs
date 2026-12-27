//! Deferred IC-705 streams. The socket boundary is also used by host
//! tests, which run the production framing and NWP without a NIC.
use hv_core::{guestnet as g, udpframe::{self, Header}};
use crate::guest_udp::{SendError, IFACES, TO_GUEST};

pub const SLOTS: usize = 16;

pub trait Tcp {
    fn tcp_listen(&mut self, _: usize, _: usize, _: u16) -> bool { false }
    /// Move an established listener socket to child and rearm the listener.
    fn tcp_accept(&mut self, _: usize, _: usize, _: usize, _: u16) -> Option<([u8; 4], u16)> { None }
    fn tcp_ready(&mut self, _: usize, _: usize) -> u16 { 0 }
    fn tcp_listener_ready(&mut self, k: usize, i: usize, _: u16) -> u16 { self.tcp_ready(k, i) }
    /// None waits; Some(0) is orderly EOF.
    fn tcp_recv(&mut self, _: usize, _: usize, _: &mut [u8]) -> Result<Option<usize>, SendError> { Err(SendError::Invalid) }
    fn tcp_send(&mut self, _: usize, _: usize, _: &[u8]) -> Result<usize, SendError> { Err(SendError::Invalid) }
    fn tcp_close(&mut self, _: usize, _: usize) {}
    fn tcp_closed(&mut self, _: usize, _: usize) -> bool { true }
}

#[derive(Clone, Copy, Default)]
struct Slot {
    id: u16,
    port: u16,
    interfaces: u8,
    listener: bool,
    closing: bool,
    accept: Option<u16>,
    read: Option<u16>,
    ready: u16,
}

pub struct Streams {
    slots: [Slot; SLOTS],
    /// Progress within the one deferred frame in guest_udp::Ports.
    sent: usize,
}
impl Streams {
    pub const fn new() -> Self {
        Self { slots: [Slot { id: 0, port: 0, interfaces: 0, listener: false, closing: false, accept: None, read: None, ready: 0 }; SLOTS], sent: 0 }
    }
    fn find(&self, id: u16) -> Option<usize> { self.slots.iter().position(|s| s.id != 0 && s.id == id) }
    fn free(&self) -> Option<usize> { self.slots.iter().position(|s| s.id == 0) }

    pub fn request(&mut self, t: &mut impl Tcp, h: Header, data: &[u8]) -> Result<(), usize> {
        // Keep enough output space for a status before consuming a request.
        if TO_GUEST.free() < udpframe::MAX { return Err(0); }
        let k = self.find(h.port);
        match h.kind {
            g::LISTEN => {
                let slot = if k.is_none() && !g::reserved(h.peer_port) && h.peer_port != 0 { self.free() } else { None };
                let mut interfaces = 0;
                if let Some(k) = slot {
                    for i in 0..IFACES {
                        if t.tcp_listen(k, i, h.peer_port) { interfaces |= 1 << i; }
                    }
                    if interfaces != 0 {
                        self.slots[k] = Slot { id: h.port, port: h.peer_port, interfaces, listener: true, ..Slot::default() };
                    }
                }
                emit(g::LISTENED, h.port, [0; 4], if interfaces == 0 { (-98i16) as u16 } else { 0 }, &[]);
            }
            g::ACCEPT => {
                if let Some(k) = k.filter(|&k| self.slots[k].listener && !self.slots[k].closing) {
                    self.slots[k].accept = Some(h.peer_port);
                } else { emit(g::ACCEPTED, h.port, [0; 4], 0, &(-9i16).to_le_bytes()); }
            }
            g::READ => {
                if let Some(k) = k.filter(|&k| !self.slots[k].listener && !self.slots[k].closing) {
                    self.slots[k].read = Some(h.peer_port.min(udpframe::MAX_DATA as u16));
                } else { emit(g::ERROR, h.port, [0; 4], (-9i16) as u16, &[]); }
            }
            g::WRITE => {
                let result = if let Some(k) = k.filter(|&k| !self.slots[k].listener && !self.slots[k].closing) {
                    let i = self.slots[k].interfaces.trailing_zeros() as usize;
                    t.tcp_send(k, i, &data[self.sent..])
                } else { Err(SendError::Invalid) };
                match result {
                    Ok(n) => {
                        self.sent += n;
                        if self.sent < data.len() { return Err(0); }
                    }
                    Err(SendError::Full) => return Err(0),
                    Err(SendError::Invalid) => { emit(g::ERROR, h.port, [0; 4], (-32i16) as u16, &[]); }
                }
                self.sent = 0;
            }
            g::CLOSE => {
                if let Some(k) = k {
                    for i in 0..IFACES {
                        if self.slots[k].interfaces & (1 << i) != 0 { t.tcp_close(k, i); }
                    }
                    self.slots[k].closing = true;
                    self.slots[k].accept = None;
                    self.slots[k].read = None;
                }
            }
            _ => {}
        }
        Ok(())
    }

    /// Move listeners without changing the guest's socket IDs. Accepted
    /// streams on a removed interface see the socket's normal reset error.
    pub fn reconfigure(&mut self, t: &mut impl Tcp, mask: u8) {
        for (k, s) in self.slots.iter_mut().enumerate() {
            if s.id != 0 && s.listener && !s.closing {
                for i in 0..IFACES {
                    if mask & (1 << i) != 0 && s.interfaces & (1 << i) == 0 {
                        t.tcp_listen(k, i, s.port);
                    }
                }
                s.interfaces = mask;
            }
        }
    }

    pub fn step(&mut self, t: &mut impl Tcp) -> bool {
        let mut moved = false;
        for k in 0..SLOTS {
            let s = self.slots[k];
            if s.id == 0 { continue; }
            if s.closing {
                if (0..IFACES).all(|i| s.interfaces & (1 << i) == 0 || t.tcp_closed(k, i)) {
                    self.slots[k] = Slot::default();
                }
                continue;
            }
            if TO_GUEST.free() < udpframe::MAX { break; }
            if let Some(child) = s.accept {
                if let Some(c) = self.free() {
                    for i in 0..IFACES {
                        if s.interfaces & (1 << i) == 0 { continue; }
                        if let Some((peer, port)) = t.tcp_accept(k, i, c, s.port) {
                            self.slots[c] = Slot { id: child, port: s.port, interfaces: 1 << i, ..Slot::default() };
                            self.slots[k].accept = None;
                            emit(g::ACCEPTED, s.id, peer, port, &0i16.to_le_bytes());
                            moved = true;
                            break;
                        }
                    }
                } else {
                    self.slots[k].accept = None;
                    emit(g::ACCEPTED, s.id, [0; 4], 0, &(-2012i16).to_le_bytes());
                    moved = true;
                }
            }
            if TO_GUEST.free() < udpframe::MAX { break; }
            if let Some(max) = s.read {
                let i = s.interfaces.trailing_zeros() as usize;
                let mut data = [0; udpframe::MAX_DATA];
                match t.tcp_recv(k, i, &mut data[..max as usize]) {
                    Ok(Some(n)) => {
                        let ready = t.tcp_ready(k, i);
                        self.slots[k].read = None;
                        self.slots[k].ready = ready;
                        emit(g::DATA, s.id, [0; 4], ready, &data[..n]);
                        moved = true;
                    }
                    Err(_) => {
                        self.slots[k].read = None;
                        emit(g::ERROR, s.id, [0; 4], (-104i16) as u16, &[]);
                        moved = true;
                    }
                    Ok(None) => {}
                }
            }
            let ready = (0..IFACES).filter(|i| s.interfaces & (1 << i) != 0).fold(0, |v, i| v | if s.listener { t.tcp_listener_ready(k, i, s.port) } else { t.tcp_ready(k, i) });
            let ready = if s.listener { if ready != 0 { g::READABLE } else { 0 } } else { ready };
            if ready != self.slots[k].ready && TO_GUEST.free() >= udpframe::MAX {
                emit(g::READY, s.id, [0; 4], ready, &[]);
                self.slots[k].ready = ready;
                moved = true;
            }
        }
        moved
    }
}

pub(super) fn emit(kind: u8, id: u16, peer: [u8; 4], arg: u16, data: &[u8]) {
    let mut f = [0; udpframe::MAX];
    let n = udpframe::put(&mut f, Header { kind, len: 0, port: id, peer, peer_port: arg }, data);
    TO_GUEST.push(&f[..n]);
}
