//! CP2102 CI-V stream on 7309, for the IC-7300 and opt-in IC-7610.
//! There is no modem-control, host echo, cross-port forwarding or keying API.
use crate::links::{Link, USB_CIV, USB_CIV_PORT};
use core::sync::atomic::Ordering;
use smoltcp::{
    iface::{SocketHandle, SocketSet},
    socket::tcp,
    time::Duration,
};

pub fn enabled() -> bool {
    if cfg!(feature = "guest-ohs") { return true; }
    let mut name = [0; 64];
    let n = crate::ctl::RADIO.get(&mut name);
    matches!(&name[..n], b"IC-7300" | b"ic7300")
        || (cfg!(feature = "serial9700") && matches!(&name[..n], b"IC-9700" | b"ic9700"))
        || (cfg!(feature = "serial7610") && matches!(&name[..n], b"IC-7610" | b"ic7610"))
}

#[cfg(target_arch = "aarch64")]
pub(crate) fn interface(sockets: &mut SocketSet<'_>, interface: usize) -> Service {
    static mut RX: [[u8; 4096]; 3] = [[0; 4096]; 3];
    static mut TX: [[u8; 4096]; 3] = [[0; 4096]; 3];
    // Each interface is constructed once, on core 3, with a distinct bank.
    Service::new(
        sockets,
        unsafe { &mut (*(&raw mut RX))[interface] },
        unsafe { &mut (*(&raw mut TX))[interface] },
        interface,
    )
}

pub struct Service {
    pub handle: SocketHandle,
    pub(crate) client: bool,
    connected: bool,
    interface: usize,
    auth: crate::access::Guard,
    port: u16,
}
impl Service {
    pub fn new<'a>(
        sockets: &mut SocketSet<'a>,
        rx: &'a mut [u8],
        tx: &'a mut [u8],
        interface: usize,
    ) -> Self {
        Self::new_port(sockets, rx, tx, interface, USB_CIV_PORT)
    }
    pub fn new_port<'a>(sockets: &mut SocketSet<'a>, rx: &'a mut [u8], tx: &'a mut [u8], interface: usize, port: u16) -> Self {
        let mut s = tcp::Socket::new(tcp::SocketBuffer::new(rx), tcp::SocketBuffer::new(tx));
        s.set_keep_alive(Some(Duration::from_secs(5)));
        s.set_timeout(Some(Duration::from_secs(20)));
        s.set_nagle_enabled(false);
        Self {
            port,
            handle: sockets.add(s),
            client: false,
            connected: false,
            interface,
            auth: crate::access::Guard::new(),
        }
    }
    pub(crate) fn step(&mut self, sockets: &mut SocketSet) {
        self.step_link(
            sockets,
            &USB_CIV,
            enabled() && crate::roles::policy().role(self.interface).debug(),
        );
    }
    /// Revoke departed/forbidden owners first, then admit one client over
    /// all interfaces. Nonowners must never drain or clear shared output.
    pub fn arbitrate<const I: usize, const O: usize>(
        interfaces: &mut [(&mut Self, &mut SocketSet<'_>, bool)],
        link: &Link<I, O>,
    ) {
        for (service, sockets, allowed) in interfaces.iter_mut() {
            if service.client
                && (!*allowed || !sockets.get::<tcp::Socket>(service.handle).is_active())
            {
                service.step_link(sockets, link, false);
            }
        }
        let mut owner = interfaces.iter().position(|(service, _, _)| service.client);
        for (i, (service, sockets, allowed)) in interfaces.iter_mut().enumerate() {
            if owner.is_some_and(|n| n != i) {
                sockets.get_mut::<tcp::Socket>(service.handle).abort();
            } else {
                service.step_link(sockets, link, *allowed);
                if service.client {
                    owner = Some(i);
                }
            }
        }
    }
    /// The caller's interface arbiter runs only the owning socket while a
    /// session exists; an unselected listener cannot drain the shared rings.
    pub fn step_link<const I: usize, const O: usize>(
        &mut self,
        sockets: &mut SocketSet,
        link: &Link<I, O>,
        allowed: bool,
    ) {
        self.step_link_at(sockets, link, allowed, crate::access::now_ms());
    }
    /// Clock supplied by host/QEMU tests; production uses the hardware clock.
    pub fn step_link_at<const I: usize, const O: usize>(
        &mut self,
        sockets: &mut SocketSet,
        link: &Link<I, O>,
        allowed: bool,
        now_ms: u64,
    ) {
        let s = sockets.get_mut::<tcp::Socket>(self.handle);
        if !allowed {
            s.abort();
        }
        if self.client && !s.is_active() {
            self.client = false;
            if self.connected {
                link.disconnected();
                self.connected = false;
            }
        }
        if !allowed {
            return;
        }
        if !s.is_open() {
            let _ = s.listen(self.port);
        }
        let up = crate::tcp_close::accepted(s);
        if up && !self.client {
            self.client = true;
            self.auth = crate::access::Guard::new();
        }
        if !self.client {
            link.from_radio.clear();
            return;
        }

        if !self.auth.step(s, now_ms) {
            crate::tcp_close::finish(s, true);
            return;
        }
        if !self.connected {
            link.connected();
            self.connected = true;
        }
        while s.can_recv() && link.to_radio.free() != 0 {
            match s.recv(|b| {
                let n = link.to_radio.push(b);
                (n, n)
            }) {
                Ok(n) if n > 0 => {
                    link.bytes_in.fetch_add(n as u32, Ordering::Relaxed);
                }
                _ => break,
            }
        }
        while s.can_send() && !link.from_radio.is_empty() {
            match s.send(|b| {
                let n = link.from_radio.pop(b);
                (n, n)
            }) {
                Ok(n) if n > 0 => {
                    link.bytes_out.fetch_add(n as u32, Ordering::Relaxed);
                }
                _ => break,
            }
        }
        crate::tcp_close::finish(s, link.to_radio.is_empty() && link.from_radio.is_empty());
    }
}

/// Separate storage, listener and session for IC-9700 [DATA].
#[cfg(all(feature = "serial9700", target_arch = "aarch64"))]
pub(crate) fn data_interface(sockets: &mut SocketSet<'_>, interface: usize) -> Service {
    static mut RX: [[u8; 4096]; 3] = [[0; 4096]; 3];
    static mut TX: [[u8; 4096]; 3] = [[0; 4096]; 3];
    Service::new_port(sockets, unsafe { &mut (*(&raw mut RX))[interface] },
        unsafe { &mut (*(&raw mut TX))[interface] }, interface, crate::links::DATA_CIV_PORT)
}
#[cfg(feature = "serial9700")]
pub fn data_enabled() -> bool {
    let mut name = [0; 64];
    let n = crate::ctl::RADIO.get(&mut name);
    matches!(&name[..n], b"IC-9700" | b"ic9700") && !cfg!(feature = "guest-ohs")
}
