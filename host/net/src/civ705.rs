//! IC-705 port A: serialized requests, private answers and shared transceive.
//! Core 3 owns the sockets; core 0 owns Mux. Only the SPSC links cross cores.
use crate::links::{Link, CIV_PORT};
use input::{civ, deck::{Lit, Mapping}};
use smoltcp::{iface::{SocketHandle, SocketSet}, socket::tcp, time::Duration};

pub const PER_INTERFACE: usize = 4;
pub const CLIENTS: usize = 3 * PER_INTERFACE; // Ethernet, Wi-Fi, USB Ethernet
pub const FRAME: usize = 512;
pub type ClientLink = Link<2048, 4096>;
pub static LINKS: [ClientLink; CLIENTS] = [const { Link::new() }; CLIENTS];

pub trait Port {
    fn civ_room(&self) -> usize;
    fn civ_feed(&mut self, data: &[u8]) -> usize;
    fn civ_take(&mut self) -> Option<u8>;
}

/// One listener remains for each available slot, including on the same interface.
pub struct Service { auth:crate::access::Guard, handle: SocketHandle, client: bool }
impl Service {
    pub fn new<'a>(sockets: &mut SocketSet<'a>, rx: &'a mut [u8], tx: &'a mut [u8]) -> Self {
        let mut s = tcp::Socket::new(tcp::SocketBuffer::new(rx), tcp::SocketBuffer::new(tx));
        s.set_keep_alive(Some(Duration::from_secs(5)));
        s.set_timeout(Some(Duration::from_secs(20)));
        s.set_nagle_enabled(false);
        Self { handle: sockets.add(s), client: false,auth:crate::access::Guard::new() }
    }
    pub fn step(&mut self, sockets: &mut SocketSet, link: &ClientLink) {
        self.step_allowed(sockets, link, true);
    }
    pub fn step_allowed(&mut self, sockets: &mut SocketSet, link: &ClientLink, allowed: bool) {
        let s = sockets.get_mut::<tcp::Socket>(self.handle);
        if !crate::roles::gate_tcp(s, allowed) {
            if self.client { self.client = false; link.disconnected(); }
            link.from_radio.clear();
            return;
        }
        if !s.is_open() { let _ = s.listen(CIV_PORT); }
        if !self.client && crate::tcp_close::accepted(s) {
            self.client = true;self.auth=crate::access::Guard::new();

        }
        if self.client && !s.is_active() {
            self.client = false;
            link.disconnected();
        }
        if !self.client { link.from_radio.clear(); return; }

        if !self.auth.step(s,crate::access::now_ms()){crate::tcp_close::finish(s, true);return;}
        if !link.is_connected(){link.connected();}
        while s.can_recv() && link.to_radio.free() > 0 {
            let n = s.recv(|b| { let n = link.to_radio.push(b); (n, n) }).unwrap_or(0);
            if n == 0 { break; }
            link.bytes_in.fetch_add(n as u32, core::sync::atomic::Ordering::Relaxed);
        }
        while s.can_send() && !link.from_radio.is_empty() {
            let n = s.send(|b| { let n = link.from_radio.pop(b); (n, n) }).unwrap_or(0);
            if n == 0 { break; }
            link.bytes_out.fetch_add(n as u32, core::sync::atomic::Ordering::Relaxed);
        }
        crate::tcp_close::finish(s, link.to_radio.is_empty() && link.from_radio.is_empty());
    }
}

pub struct Services { slots: [Service; PER_INTERFACE], base: usize }
impl Services {
    pub fn new<'a>(sockets: &mut SocketSet<'a>, base: usize,
                   buffers: [(&'a mut [u8], &'a mut [u8]); PER_INTERFACE]) -> Self {
        let mut buffers = buffers.into_iter();
        Self { slots: core::array::from_fn(|_| {
            let (rx, tx) = buffers.next().unwrap();
            Service::new(sockets, rx, tx)
        }), base }
    }
    pub fn step(&mut self, sockets: &mut SocketSet) {
        self.step_links_allowed(sockets, &LINKS, crate::roles::policy().role(self.base / PER_INTERFACE).debug());
    }
    pub fn step_links(&mut self, sockets: &mut SocketSet, links: &[ClientLink; CLIENTS]) {
        self.step_links_allowed(sockets, links, true);
    }
    pub fn step_links_allowed(&mut self, sockets: &mut SocketSet, links: &[ClientLink; CLIENTS], allowed: bool) {
        for (i, s) in self.slots.iter_mut().enumerate() { s.step_allowed(sockets, &links[self.base + i], allowed); }
    }
}

#[cfg(target_arch = "aarch64")]
pub(crate) unsafe fn interface(sockets: &mut SocketSet<'_>, index: usize) -> Services {
    // Called once per interface, on core 3. Each gets disjoint static buffers.
    static mut RX: [[[u8; 2048]; PER_INTERFACE]; 3] = [[[0; 2048]; PER_INTERFACE]; 3];
    static mut TX: [[[u8; 4096]; PER_INTERFACE]; 3] = [[[0; 4096]; PER_INTERFACE]; 3];
    let rx = unsafe { &mut (*(&raw mut RX))[index] };
    let tx = unsafe { &mut (*(&raw mut TX))[index] };
    let mut buffers = rx.iter_mut().zip(tx.iter_mut());
    Services { slots: core::array::from_fn(|_| {
        let (r, t) = buffers.next().unwrap();
        Service::new(sockets, r, t)
    }), base: index * PER_INTERFACE }
}

struct Frame { bytes: [u8; FRAME], len: usize, dropping: bool, at: u64 }
impl Frame {
    const fn new() -> Self { Self { bytes: [0; FRAME], len: 0, dropping: false, at: 0 } }
    fn reset(&mut self) { self.len = 0; self.dropping = false; }
    fn busy(&self) -> bool { self.len != 0 || self.dropping }
    fn expire(&mut self, now: u64) {
        if now.saturating_sub(self.at) >= civ::STALL_MS { self.reset(); }
    }
    fn byte(&mut self, b: u8, now: u64) -> bool {
        self.at = now;
        if self.dropping {
            if b == 0xfd { self.reset(); }
            return false;
        }
        if self.len == FRAME { self.len = 0; self.dropping = b != 0xfd; return false; }
        if self.len == 0 && b != 0xfe { return false; }
        self.bytes[self.len] = b;
        self.len += 1;
        if self.len == 2 && b != 0xfe { self.reset(); return false; }
        if self.len == 3 && b == 0xfe { self.len = 2; }
        b == 0xfd
    }
    fn valid(&self) -> bool { self.len >= 6 && self.bytes[1] == 0xfe }
}

#[derive(Clone, Copy)]
struct Request {
    owner: usize, session: u32, radio: u8, controller: u8, until: u64, page: u8,
    body: [u8; FRAME - 5], len: usize,
}

pub struct Mux {
    deck: civ::Mux,
    tuning: civ::Tuning,
    queued: [Frame; CLIENTS],
    sessions: [u32; CLIENTS],
    // The controller address each session last spoke as: where a frame
    // addressed to that controller goes when no request of its own matches.
    speakers: [Option<u8>; CLIENTS],
    rx: Frame,
    pending: Option<Request>,
    next: usize,
}
impl Mux {
    pub const fn new() -> Self {
        Self { deck: civ::Mux::new(), tuning: civ::Tuning::new(), queued: [const { Frame::new() }; CLIENTS],
            sessions: [0; CLIENTS], speakers: [None; CLIENTS], rx: Frame::new(), pending: None, next: 0 }
    }

    pub fn receiver_reads(&mut self, enabled: bool) { self.deck.receiver_reads(enabled); }
    pub fn tuning(&self) -> (Option<u64>, Option<u8>) { (self.tuning.hz, self.tuning.mode) }

    fn receive(&mut self, now: u64, links: &[ClientLink; CLIENTS], mapping: Option<&Mapping>, page: u8,
               publish: &mut impl FnMut(usize, Option<Lit>)) -> usize {
        let f = &self.rx.bytes[..self.rx.len];
        if !self.rx.valid() { return 0; }
        for &b in f { self.tuning.feed(b, 0xa4); }
        let broadcast = f[2] == 0;
        let mut matched = false;
        let mut delivered = broadcast;
        if let Some(p) = self.pending {
            // Echoes and frames to 00 never finish the request's turn.
            matched = f[2] == p.controller && f[2] != 0 && f[3] == p.radio
                && (f[4..f.len() - 1].starts_with(&p.body[..p.len]) || f[4] == 0xfb || f[4] == 0xfa);
            if !broadcast && (matched || (f[2] == p.radio && f[3] == p.controller))
                && p.owner < CLIENTS && p.session == self.sessions[p.owner]
                && links[p.owner].is_connected() {
                assert_eq!(links[p.owner].from_radio.push(f), f.len());
            }
            // A match is the requester's alone: the deck's own answer as well.
            delivered |= matched;
        }
        if broadcast {
            for l in links { if l.is_connected() { assert_eq!(l.from_radio.push(f), f.len()); } }
        }
        // A frame to a controller that answers no request in flight (an
        // answer after its turn timed out, or output the radio sends on its
        // own to the address that enabled it): the single-client path passed
        // every such frame through, so dropping it would be a regression.
        // It goes to each session that last spoke as that controller - not
        // to everyone, so a client using another address never sees it.
        if !delivered {
            for (i, l) in links.iter().enumerate() {
                if self.speakers[i] == Some(f[2]) && l.is_connected() { assert_eq!(l.from_radio.push(f), f.len()); }
            }
        }
        // Every broadcast is observed by the deck, but only its own answer
        // may satisfy a deck read (including a network client using ME).
        if broadcast || (matched && self.pending.is_some_and(|p| p.owner == CLIENTS)) {
            if let Some(m) = mapping {
                for &b in f {
                    let read_page = self.pending.filter(|p| p.owner == CLIENTS).map_or(page, |p| p.page);
                    // A page changed while its old read was in flight: finish
                    // that turn without publishing its state on the new page.
                    self.deck.from_radio(b, now, &m.pages[read_page as usize], m.civ, &mut |_| {},
                        &mut |k, v| { if read_page == page { publish(k, v); } });
                }
            }
        }
        if matched { self.pending = None; }
        f.len()
    }

    /// A bounded timer pass. Drain radio bytes before considering another
    /// request; reserve a whole frame in every connected client's output.
    pub fn service(&mut self, board: &mut impl Port, links: &[ClientLink; CLIENTS], now: u64,
                   mapping: Option<&Mapping>, page: u8, publish: &mut impl FnMut(usize, Option<Lit>)) -> (u64, u64) {
        let page = page.min(input::deck::PAGES as u8 - 1);
        for (i, l) in links.iter().enumerate() {
            let c = l.change(&mut self.sessions[i]);
            if c.gone || c.came { self.queued[i].reset(); self.speakers[i] = None; }
            if !l.is_connected() { continue; }
            let q = &mut self.queued[i];
            if q.len == 0 || q.bytes[q.len - 1] != 0xfd { q.expire(now); }
            for _ in 0..FRAME {
                if q.len > 0 && q.bytes[q.len - 1] == 0xfd { break; }
                let mut b = [0];
                if l.to_radio.pop(&mut b) == 0 { break; }
                if q.byte(b[0], now) { break; }
            }
        }
        self.rx.expire(now);
        let mut received = 0;
        let mut drained = false;
        for _ in 0..4096 {
            if links.iter().any(|l| l.is_connected() && l.from_radio.free() < FRAME) {
                return (0, received); // Keep USB bytes until everyone has room.
            }
            let Some(b) = board.civ_take() else { drained = true; break; };
            if self.rx.byte(b, now) {
                received += self.receive(now, links, mapping, page, publish) as u64;
                self.rx.reset();
            }
        }
        if !drained || self.rx.busy() { return (0, received); }
        if self.pending.is_some_and(|p| now < p.until) { return (0, received); }
        self.pending = None;
        let mut request = [0; FRAME];
        for offset in 0..=CLIENTS {
            let owner = (self.next + offset) % (CLIENTS + 1);
            let n = if owner == CLIENTS {
                let Some(m) = mapping else { continue; };
                self.deck.to_radio(now, &m.pages[page as usize], page, m.civ,
                    &mut request[..board.civ_room().min(FRAME)])
            } else {
                let q = &mut self.queued[owner];
                if !links[owner].is_connected() || q.len == 0 || q.bytes[q.len - 1] != 0xfd { continue; }
                if !q.valid() { q.reset(); continue; }
                if board.civ_room() < q.len { continue; }
                let n = q.len;
                request[..n].copy_from_slice(&q.bytes[..n]);
                q.reset();
                n
            };
            if n == 0 { continue; }
            assert_eq!(board.civ_feed(&request[..n]), n);
            if owner < CLIENTS { self.speakers[owner] = Some(request[3]); }
            let mut body = [0; FRAME - 5];
            body[..n - 5].copy_from_slice(&request[4..n - 1]);
            self.pending = Some(Request { owner, session: if owner < CLIENTS { self.sessions[owner] } else { 0 },
                radio: if request[2] == 0 { mapping.map_or(0xa4, |m| m.civ) } else { request[2] },
                controller: request[3], body, len: n - 5, page,
                until: now + if owner == CLIENTS { civ::TIMEOUT_MS } else { civ::TURN_MS } });
            self.next = (owner + 1) % (CLIENTS + 1);
            return (n as u64, received);
        }
        (0, received)
    }
}
