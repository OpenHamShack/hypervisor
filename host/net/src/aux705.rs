//! IC-705 USB CDC port B: a raw TCP stream, independent of the CI-V mux.
//! Built only with the 705's `guest-udp` feature. Like CI-V, each socket
//! stops reading when its input ring fills, and stops draining its output
//! ring when TCP cannot send. The radio side then leaves USB bytes queued.

use crate::links::Link;
use core::sync::atomic::Ordering;
use smoltcp::{iface::{SocketHandle, SocketSet}, socket::tcp, time::Duration};

pub const PORT: u16 = 7307;
pub static LINK: Link<2048, 4096> = Link::new();

#[cfg(target_arch = "aarch64")]
pub(crate) fn ethernet(sockets: &mut SocketSet<'_>) -> Service {
    static mut RX: [u8; 4096] = [0; 4096];
    static mut TX: [u8; 4096] = [0; 4096];
    Service::new(sockets, unsafe { &mut *(&raw mut RX) }, unsafe { &mut *(&raw mut TX) })
}

#[cfg(all(target_arch = "aarch64", feature = "wifi"))]
pub(crate) fn wifi(sockets: &mut SocketSet<'_>) -> Service {
    static mut RX: [u8; 4096] = [0; 4096];
    static mut TX: [u8; 4096] = [0; 4096];
    Service::new(sockets, unsafe { &mut *(&raw mut RX) }, unsafe { &mut *(&raw mut TX) })
}

/// One listening socket. Ethernet and Wi-Fi share LINK, with one client
/// between them (pair), just as core3/genet3 arbitrate the CI-V service.
pub struct Service { auth:crate::access::Guard,
    pub handle: SocketHandle,
    client: bool,
}

impl Service {
    pub fn new<'a>(sockets: &mut SocketSet<'a>, rx: &'a mut [u8], tx: &'a mut [u8]) -> Self {
        let mut socket = tcp::Socket::new(tcp::SocketBuffer::new(rx), tcp::SocketBuffer::new(tx));
        socket.set_keep_alive(Some(Duration::from_secs(5)));
        socket.set_timeout(Some(Duration::from_secs(20)));
        socket.set_nagle_enabled(false);
        Self { handle: sockets.add(socket), client: false,auth:crate::access::Guard::new() }
    }

    pub fn step<const I: usize, const O: usize>(&mut self, sockets: &mut SocketSet, link: &Link<I, O>) {
        self.step_allowed(sockets, link, true);
    }

    pub fn step_allowed<const I: usize, const O: usize>(&mut self, sockets: &mut SocketSet, link: &Link<I, O>, allowed: bool) {
        let s = sockets.get_mut::<tcp::Socket>(self.handle);
        if !crate::roles::gate_tcp(s, allowed) {
            if self.client { self.client = false; link.disconnected(); }
            return;
        }
        if !s.is_open() {
            let _ = s.listen(PORT);
        }
        let up = crate::tcp_close::accepted(s);
        if up && !self.client {
            self.client = true;self.auth=crate::access::Guard::new();

        }
        if self.client && !s.is_active() {
            self.client = false;
            link.disconnected();
        }
        if !self.client {
            // The same bus semantics as CI-V: output to nobody is dropped.
            link.from_radio.clear();
            return;
        }

        if !self.auth.step(s,crate::access::now_ms()){crate::tcp_close::finish(s, true);return;}
        if !link.is_connected(){link.connected();}
        while s.can_recv() && link.to_radio.free() > 0 {
            match s.recv(|b| {
                let n = link.to_radio.push(b);
                (n, n)
            }) {
                Ok(n) if n > 0 => { link.bytes_in.fetch_add(n as u32, Ordering::Relaxed); }
                _ => break,
            }
        }
        while s.can_send() && !link.from_radio.is_empty() {
            match s.send(|b| {
                let n = link.from_radio.pop(b);
                (n, n)
            }) {
                Ok(n) if n > 0 => { link.bytes_out.fetch_add(n as u32, Ordering::Relaxed); }
                _ => break,
            }
        }
        crate::tcp_close::finish(s, link.to_radio.is_empty() && link.from_radio.is_empty());
    }

    pub fn pair<const I: usize, const O: usize>(&mut self, eth: &mut SocketSet,
        wifi: &mut Self, wsock: &mut SocketSet, link: &Link<I, O>) {
        self.pair_allowed(eth, wifi, wsock, link, [true, true]);
    }

    pub fn pair_allowed<const I: usize, const O: usize>(&mut self, eth: &mut SocketSet,
        wifi: &mut Self, wsock: &mut SocketSet, link: &Link<I, O>, allowed: [bool; 2]) {
        // Revoke an old owner before the other interface can take over.
        if !allowed[0] { self.step_allowed(eth, link, false); }
        if !allowed[1] { wifi.step_allowed(wsock, link, false); }
        if wifi.client {
            eth.get_mut::<tcp::Socket>(self.handle).abort();
        } else if allowed[0] {
            self.step(eth, link);
        }
        if self.client {
            wsock.get_mut::<tcp::Socket>(wifi.handle).abort();
        } else if allowed[1] {
            wifi.step(wsock, link);
        }
    }
}
