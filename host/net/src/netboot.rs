//! Network-only startup: all local Pi card access is refused before probing.
//! HTTP downloads use a pinned release URL and a dedicated bounded staging area.
use alloc::format;
use core::sync::atomic::{AtomicBool, Ordering};
use smoltcp::{iface::{Interface, SocketHandle, SocketSet}, socket::tcp, wire::Ipv4Address};
pub use crate::netboot_wire::{Catalog, Descriptor, READ_ONLY, Result};
use crate::{netboot_wire as wire, radios};
#[path = "update_http.rs"]
pub mod http;
use http::{Response, Url};

pub const ENABLED: bool = cfg!(feature = "netboot");
pub static BUSY: AtomicBool = AtomicBool::new(false);

/// Gate the open itself: neither SD reads nor controller initialization in
/// network mode, including indirect callers (settings, trials, USB installers).
pub fn local_card<T>(network: bool, open: impl FnOnce() -> Result<T>) -> Result<T> {
    if network { Err(READ_ONLY) } else { open() }
}

pub fn check_image(bytes: &[u8], len: usize, crc: u32) -> Result<()> {
    if bytes.len() != len || !wire::marked(bytes) || hv_core::crc32::update(0, bytes) != crc {
        return Err("netboot image length, policy marker or CRC mismatch");
    }
    cardstore::image::validate(bytes, cardstore::image::FLASH)?;
    Ok(())
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum State { Idle, Catalog, Image(usize) }

pub struct Client {
    socket: SocketHandle,
    url: Result<Url>,
    catalog: Option<Catalog>,
    state: State,
    response: Option<Response>,
    request: [u8; 384],
    request_len: usize,
    sent: usize,
    began: u64,
    last: u64,
    retry_at: u64,
    port: u16,
    picker: bool,
}
impl Client {
    pub fn new(socket: SocketHandle, url: Result<Url>, picker: bool) -> Self {
        Self { socket, url, catalog: None, state: State::Idle, response: None,
            request: [0; 384], request_len: 0, sent: 0, began: 0, last: 0,
            retry_at: 0, port: 50000, picker }
    }
    fn start(&mut self, sockets: &mut SocketSet, iface: &mut Interface, url: Url, len: usize, now: u64) -> Result<()> {
        let s = sockets.get_mut::<tcp::Socket>(self.socket);
        s.abort();
        self.port = if self.port == 65535 { 50000 } else { self.port + 1 };
        s.connect(iface.context(), (Ipv4Address::from(url.ip), url.port), self.port).map_err(|_| "netboot HTTP connect failed")?;
        let request = format!("GET /{} HTTP/1.0\r\nHost: {}\r\nConnection: close\r\nAccept-Encoding: identity\r\n\r\n", url.path.as_str(), url.authority.as_str());
        if request.len() > self.request.len() { return Err("netboot HTTP request too long"); }
        self.request[..request.len()].copy_from_slice(request.as_bytes());
        self.request_len = request.len();
        self.sent = 0;
        self.response = Some(Response::new(len, Some(len)));
        self.began = now;
        self.last = now;
        BUSY.store(true, Ordering::Release);
        Ok(())
    }
    /// One bounded network pass. A complete, verified image is still in `out`;
    /// the owner copies it to BOOT_STAGING and writes the mailbox before reset.
    pub fn step(&mut self, sockets: &mut SocketSet, iface: &mut Interface, out: &mut [u8], ready: bool, allowed: bool, now: u64) -> Option<(usize, u32)> {
        match self.advance(sockets, iface, out, ready, allowed, now) {
            Ok(result) => result,
            Err(error) => {
                let launching = matches!(self.state, State::Image(_));
                sockets.get_mut::<tcp::Socket>(self.socket).abort();
                self.state = State::Idle;
                self.response = None;
                self.retry_at = now + 5_000_000;
                BUSY.store(false, Ordering::Release);
                radios::set_failure(error);
                if launching { crate::pick::CONTROL.launched(Err(error)); }
                if self.catalog.is_none() { radios::ON_CARD.store(radios::LISTED | radios::UNREADABLE, Ordering::Release); }
                None
            }
        }
    }
    fn advance(&mut self, sockets: &mut SocketSet, iface: &mut Interface, out: &mut [u8], ready: bool, allowed: bool, now: u64) -> Result<Option<(usize, u32)>> {
        if !self.picker { return Ok(None); }
        if self.state == State::Idle {
            if !ready || !allowed || now < self.retry_at { return Ok(None); }
            let url = *self.url.as_ref().map_err(|e| *e)?;
            let refresh = radios::LIST_WANTED.swap(false, Ordering::AcqRel);
            if self.catalog.is_none() || refresh {
                self.state = State::Catalog;
                self.start(sockets, iface, url, 40, now)?;
            } else {
                let want = radios::LAUNCH.swap(0, Ordering::AcqRel) as usize;
                if want == 0 { return Ok(None); }
                let index = want - 1;
                self.state = State::Image(index);
                let radio = input::tiles::RADIOS.get(index).ok_or("invalid netboot radio")?;
                let (len, _) = self.catalog.unwrap().entries[index];
                if len == 0 { return Err("radio absent from network release"); }
                self.start(sockets, iface, url.sibling(&format!("radios/{}.img", radio.name))?, len, now)?;
            }
        }
        if now.saturating_sub(self.last) > 15_000_000 || now.saturating_sub(self.began) > 120_000_000 {
            return Err("netboot HTTP download timed out");
        }
        let s = sockets.get_mut::<tcp::Socket>(self.socket);
        if s.can_send() && self.sent < self.request_len {
            self.sent += s.send_slice(&self.request[self.sent..self.request_len]).map_err(|_| "netboot HTTP send failed")?;
        }
        let response = self.response.as_mut().ok_or("netboot response missing")?;
        for _ in 0..8 {
            if !s.can_recv() { break; }
            let mut b = [0; 4096];
            let n = s.recv_slice(&mut b).map_err(|_| "netboot HTTP receive failed")?;
            if n == 0 { break; }
            self.last = now;
            response.feed(&b[..n], out)?;
        }
        if !response.complete() {
            if !s.is_open() || (self.sent != 0 && !s.may_recv() && !s.can_recv()) { response.finish()?; }
            return Ok(None);
        }
        let len = response.finish()?;
        s.abort();
        self.response = None;
        BUSY.store(false, Ordering::Release);
        let previous = self.state;
        match previous {
            State::Catalog => {
                let catalog = Catalog::parse(&out[..len])?;
                radios::ON_CARD.store(radios::LISTED | catalog.mask(), Ordering::Release);
                self.catalog = Some(catalog);
                self.state = State::Idle;
                Ok(None)
            }
            State::Image(i) => {
                let (_, crc) = self.catalog.unwrap().entries[i];
                check_image(&out[..len], len, crc)?;
                self.state = State::Idle;
                Ok(Some((len, crc)))
            }
            State::Idle => Err("unexpected netboot response"),
        }
    }
}
