//! smoltcp boundary for the 705-only guest bridge, shared by both NICs.
use crate::{guest_udp::{self, Udp, SendError, IFACES}, guest_tcp::{self, Tcp}};
use hv_core::guestnet as g;
use smoltcp::{iface::{Interface, SocketSet, SocketHandle}, socket::{udp, tcp, dns}, wire::{IpEndpoint, Ipv4Address, IpAddress, DnsQueryType}};
use crate::guest_dns::Dns;

const UDP: usize = guest_udp::SLOTS;
const TCP: usize = guest_tcp::SLOTS;
const META: usize = 16;
const UDP_BYTES: usize = 8192;
const TCP_BYTES: usize = 2048;
static mut UDP_DATA: [[[[u8; UDP_BYTES]; 2]; UDP]; IFACES] = [[[[0; UDP_BYTES]; 2]; UDP]; IFACES];
static mut UDP_META: core::mem::MaybeUninit<[[[[udp::PacketMetadata; META]; 2]; UDP]; IFACES]> = core::mem::MaybeUninit::uninit();
static mut TCP_DATA: [[[[u8; TCP_BYTES]; 2]; TCP]; IFACES] = [[[[0; TCP_BYTES]; 2]; TCP]; IFACES];
static mut DNS_QUERIES: [[Option<dns::DnsQuery>; 1]; IFACES] = [const { [None] }; IFACES];

struct DnsState {
    handles: [Option<SocketHandle>; IFACES],
    servers: [bool; IFACES],
    first: [[u8; 4]; IFACES],
    active: Option<(usize, dns::QueryHandle)>,
}

/// Made once by the network core. Static storage is lent once to each
/// socket and never shared between interfaces, listeners or streams.
pub struct Stack {
    ports: guest_udp::Ports,
    role_mask: u8,
    links: u8,
    published: Option<[u8; 16]>,
    udp: [[Option<SocketHandle>; UDP]; IFACES],
    tcp: [[Option<SocketHandle>; TCP]; IFACES],
    dns: DnsState,
}
impl Stack {
    pub fn new(eth: &mut SocketSet<'_>) -> Self {
        let mut s = Self { ports: guest_udp::Ports::new(), role_mask: 0, links: (1 << IFACES) - 1, published: None, udp: [[None; UDP]; IFACES], tcp: [[None; TCP]; IFACES], dns: DnsState { handles: [None; IFACES], servers: [false; IFACES], first: [[0; 4]; IFACES], active: None } };
        s.add(eth, 0);
        s
    }
    fn add(&mut self, set: &mut SocketSet<'_>, i: usize) {
        for k in 0..UDP {
            let m = unsafe { &mut (*(*(&raw mut UDP_META)).as_mut_ptr())[i][k] };
            for half in m.iter_mut() { half.fill(udp::PacketMetadata::EMPTY); }
            let d = unsafe { &mut (*(&raw mut UDP_DATA))[i][k] };
            let ([mr, mt], [dr, dt]) = (m, d);
            self.udp[i][k] = Some(set.add(udp::Socket::new(udp::PacketBuffer::new(&mut mr[..], &mut dr[..]), udp::PacketBuffer::new(&mut mt[..], &mut dt[..]))));
        }
        for k in 0..TCP {
            let [rx, tx] = unsafe { &mut (*(&raw mut TCP_DATA))[i][k] };
            let mut socket = tcp::Socket::new(tcp::SocketBuffer::new(&mut rx[..]), tcp::SocketBuffer::new(&mut tx[..]));
            socket.set_nagle_enabled(false);
            // A WRITE that meets a full send buffer stays the pending frame
            // and holds every later guest request behind it (guest_udp.rs
            // keeps their order). Without a timeout a vanished peer would
            // hold it for ever; with one, unacknowledged data aborts the
            // stream, the WRITE fails and the ring moves. smoltcp keeps the
            // timeout through listen()'s reset, and idle streams are untouched.
            socket.set_timeout(Some(smoltcp::time::Duration::from_secs(30)));
            self.tcp[i][k] = Some(set.add(socket));
        }
        let queries = unsafe { &mut (*(&raw mut DNS_QUERIES))[i] };
        self.dns.handles[i] = Some(set.add(dns::Socket::new(&[], &mut queries[..])));
    }
    pub fn add_wifi(&mut self, wifi: &mut SocketSet<'_>) { self.add(wifi, 1); }
    /// The interfaces may retain their address across a cable/association
    /// loss. A retained address alone must not win routing over a live NIC.
    pub fn set_links(&mut self, ethernet: bool, wifi: bool, usb: bool) {
        self.links = ethernet as u8 | (wifi as u8) << 1 | (usb as u8) << 2;
    }
    pub fn step<'b>(&mut self, eth: &mut SocketSet<'b>, wifi: Option<&mut SocketSet<'b>>, iface: &mut Interface, wiface: Option<&mut Interface>) {
        let mut sets = Sets { links: self.links, sets: [Some(eth), wifi, #[cfg(feature = "usb-eth")] None], udp: &self.udp, tcp: &mut self.tcp, ifaces: [Some(iface), wiface, #[cfg(feature = "usb-eth")] None], dns: &mut self.dns };
        sets.publish(&mut self.published);
        let mask = (0..IFACES).fold(0, |m, i| m | if sets.has(i) { 1 << i } else { 0 });
        if mask != self.role_mask {
            sets.dns_cancel();
            for i in 0..IFACES {
                if (mask ^ self.role_mask) & (1 << i) == 0 { continue; }
                for k in 0..UDP { if let Some(s) = sets.udp(k, i) { s.close(); } }
                for k in 0..TCP { if let Some(s) = sets.tcp(k, i) { s.abort(); } }
            }
            self.ports.reconfigure(&mut sets, mask);
            self.role_mask = mask;
        }
        self.ports.step(&mut sets);
    }
    pub fn dns_servers(&mut self, set: &mut SocketSet<'_>, i: usize, servers: impl Iterator<Item = Ipv4Address>) {
        let Some(h) = self.dns.handles[i] else { return; };
        let mut addresses = [IpAddress::Ipv4(Ipv4Address::UNSPECIFIED); 3];
        let mut n = 0;
        for ip in servers.filter(|a| !a.is_unspecified()).take(3) {
            addresses[n] = IpAddress::Ipv4(ip); n += 1;
        }
        set.get_mut::<dns::Socket>(h).update_servers(&addresses[..n]);
        self.dns.servers[i] = n != 0;
        self.dns.first[i] = if n == 0 { [0; 4] } else { let IpAddress::Ipv4(ip) = addresses[0]; ip.octets() };
    }
}

struct Sets<'a, 'b> {
    links: u8,
    sets: [Option<&'a mut SocketSet<'b>>; IFACES],
    udp: &'a [[Option<SocketHandle>; UDP]; IFACES],
    tcp: &'a mut [[Option<SocketHandle>; TCP]; IFACES],
    ifaces: [Option<&'a mut Interface>; IFACES],
    dns: &'a mut DnsState,
}

impl Dns for Sets<'_, '_> {
    fn dns_start(&mut self, name: &str) -> Result<(), SendError> {
        if self.dns.active.is_some() { return Err(SendError::Full); }
        let i = (0..IFACES).find(|&i| self.has(i) && self.dns.servers[i]).ok_or(SendError::Invalid)?;
        let iface = self.ifaces[i].as_mut().ok_or(SendError::Invalid)?;
        let set = self.sets[i].as_mut().ok_or(SendError::Invalid)?;
        let h = self.dns.handles[i].ok_or(SendError::Invalid)?;
        let query = set.get_mut::<dns::Socket>(h).start_query(iface.context(), name, DnsQueryType::A).map_err(|_| SendError::Invalid)?;
        self.dns.active = Some((i,query));
        Ok(())
    }
    fn dns_result(&mut self) -> Option<Result<[u8; 4], SendError>> {
        let (i,q) = self.dns.active?;
        let h = self.dns.handles[i]?;
        let s = self.sets[i].as_mut()?.get_mut::<dns::Socket>(h);
        if !crate::roles::policy().role(i).radio() || self.ifaces[i].as_ref().is_none_or(|iface| iface.ipv4_addr().is_none()) || !self.dns.servers[i] {
            s.cancel_query(q);
            self.dns.active = None;
            return Some(Err(SendError::Invalid));
        }
        match s.get_query_result(q) {
            Err(dns::GetQueryResultError::Pending) => None,
            Err(dns::GetQueryResultError::Failed) => { self.dns.active = None; Some(Err(SendError::Invalid)) }
            Ok(addresses) => {
                self.dns.active = None;
                Some(addresses.first().map(|&IpAddress::Ipv4(ip)| ip.octets()).ok_or(SendError::Invalid))
            }
        }
    }
    fn dns_cancel(&mut self) {
        if let Some((i,q)) = self.dns.active.take() {
            if let Some(h) = self.dns.handles[i] {
                if let Some(set) = self.sets[i].as_mut() { set.get_mut::<dns::Socket>(h).cancel_query(q); }
            }
        }
    }
}
impl<'b> Sets<'_, 'b> {
    fn publish(&mut self, previous: &mut Option<[u8; 16]>) {
        let mut data = [0; 16];
        if let Some(i) = (0..IFACES).find(|&i| self.has(i)) {
            let iface = self.ifaces[i].as_mut().unwrap();
            let cidr = iface.ip_addrs()[0];
            let IpAddress::Ipv4(ip) = cidr.address();
            data[..4].copy_from_slice(&ip.octets());
            data[4..8].copy_from_slice(&u32::MAX.checked_shl(32 - cidr.prefix_len() as u32).unwrap_or(0).to_be_bytes());
            iface.routes_mut().update(|routes| {
                if let Some(route) = routes.iter().find(|r| r.cidr.prefix_len() == 0) {
                    let IpAddress::Ipv4(ip) = route.via_router;
                    data[8..12].copy_from_slice(&ip.octets());
                }
            });
            data[12..].copy_from_slice(&self.dns.first[i]);
        }
        if *previous != Some(data) && guest_udp::TO_GUEST.free() >= hv_core::udpframe::MAX {
            guest_tcp::emit(g::CONFIG, 0, [0; 4], 0, &data);
            *previous = Some(data);
        }
    }
    fn udp(&mut self, k: usize, i: usize) -> Option<&mut udp::Socket<'b>> {
        Some(self.sets[i].as_mut()?.get_mut(self.udp[i][k]?))
    }
    fn tcp(&mut self, k: usize, i: usize) -> Option<&mut tcp::Socket<'b>> {
        Some(self.sets[i].as_mut()?.get_mut(self.tcp[i][k]?))
    }
}
impl Udp for Sets<'_, '_> {
    fn has(&self, i: usize) -> bool { self.links & (1 << i) != 0 && crate::roles::policy().role(i).radio() && self.sets[i].is_some() && self.udp[i][0].is_some() && self.ifaces[i].as_ref().is_some_and(|iface| iface.ipv4_addr().is_some_and(|ip| !ip.is_unspecified())) }
    fn route(&self, peer: [u8; 4]) -> Option<usize> {
        let ip = IpAddress::Ipv4(peer.into());
        (0..IFACES).filter(|&i| self.has(i)).filter_map(|i| {
            self.ifaces[i].as_ref()?.ip_addrs().iter().filter(|c| c.contains_addr(&ip)).map(|c| (c.prefix_len(), i)).max()
        }).max_by_key(|&(prefix, i)| (prefix, IFACES - i)).map(|(_, i)| i)
            .or_else(|| (0..IFACES).find(|&i| self.has(i)))
    }
    fn bind(&mut self, k: usize, i: usize, port: u16) -> bool {
        !g::reserved(port) && self.udp(k, i).is_some_and(|s| s.bind(port).is_ok())
    }
    fn close(&mut self, k: usize, i: usize) { if let Some(s) = self.udp(k, i) { s.close(); } }
    fn send(&mut self, k: usize, i: usize, peer: [u8; 4], port: u16, data: &[u8]) -> Result<(), SendError> {
        self.udp(k, i).ok_or(SendError::Invalid)?.send_slice(data, IpEndpoint::new(Ipv4Address::from(peer).into(), port)).map_err(|e| match e {
            udp::SendError::BufferFull => SendError::Full,
            udp::SendError::Unaddressable => SendError::Invalid,
        })
    }
    fn recv(&mut self, k: usize, i: usize, buf: &mut [u8]) -> Option<(usize, [u8; 4], u16)> {
        let (n, meta) = self.udp(k, i)?.recv_slice(buf).ok()?;
        let IpAddress::Ipv4(peer) = meta.endpoint.addr;
        if !crate::access::native_allowed(peer.octets()){return None;}
        Some((n, peer.octets(), meta.endpoint.port))
    }
}
impl Tcp for Sets<'_, '_> {
    fn tcp_listener_ready(&mut self, k: usize, i: usize, port: u16) -> u16 {
        if !crate::roles::policy().role(i).radio() { return 0; }
        let Some(s) = self.tcp(k, i) else { return 0; };
        // A peer can reset before accept. A closed smoltcp socket must be
        // rearmed even when the guest is still waiting in select.
        if s.state() == tcp::State::Closed { let _ = s.listen(port); }
        if matches!(s.state(), tcp::State::Established | tcp::State::CloseWait) { g::READABLE } else { 0 }
    }
    fn tcp_listen(&mut self, k: usize, i: usize, port: u16) -> bool {
        if !self.has(i) || g::reserved(port) { return false; }
        // smoltcp permits duplicate listeners; the guest API must not.
        for other in 0..TCP {
            if other != k && self.tcp(other, i).is_some_and(|s| s.is_listening() && s.listen_endpoint().port == port) { return false; }
        }
        self.tcp(k, i).is_some_and(|s| s.listen(port).is_ok())
    }
    fn tcp_accept(&mut self, k: usize, i: usize, child: usize, port: u16) -> Option<([u8; 4], u16)> {
        let s = self.tcp(k, i)?;
        if !matches!(s.state(), tcp::State::Established | tcp::State::CloseWait) { return None; }
        let peer = s.remote_endpoint()?;
        let IpAddress::Ipv4(address)=peer.addr;
        if !crate::access::native_allowed(address.octets()){s.abort();return None;}
        // A new buffer pair becomes the listener; the established socket
        // keeps its receive/transmit buffers, sequence numbers and peer.
        self.tcp[i].swap(k, child);
        self.tcp(k, i)?.listen(port).ok()?;
        let IpAddress::Ipv4(addr) = peer.addr;
        Some((addr.octets(), peer.port))
    }
    fn tcp_ready(&mut self, k: usize, i: usize) -> u16 {
        let Some(s) = self.tcp(k, i) else { return 0; };
        if s.is_listening() { return 0; }
        let read = s.can_recv() || !s.may_recv();
        (if read { g::READABLE } else { 0 }) | (if s.can_send() { g::WRITABLE } else { 0 })
    }
    fn tcp_recv(&mut self, k: usize, i: usize, out: &mut [u8]) -> Result<Option<usize>, SendError> {
        let s = self.tcp(k, i).ok_or(SendError::Invalid)?;
        if s.remote_endpoint().is_some_and(|p|{let IpAddress::Ipv4(a)=p.addr;!crate::access::native_allowed(a.octets())}){s.abort();return Err(SendError::Invalid);}
        if s.can_recv() { return s.recv_slice(out).map(Some).map_err(|_| SendError::Invalid); }
        if s.state() == tcp::State::Closed { return Err(SendError::Invalid); }
        Ok((!s.may_recv()).then_some(0))
    }
    fn tcp_send(&mut self, k: usize, i: usize, data: &[u8]) -> Result<usize, SendError> {
        let s = self.tcp(k, i).ok_or(SendError::Invalid)?;
        if !s.may_send() { return Err(SendError::Invalid); }
        if !s.can_send() { return Err(SendError::Full); }
        s.send_slice(data).map_err(|_| SendError::Invalid)
    }
    fn tcp_close(&mut self, k: usize, i: usize) {
        if let Some(s) = self.tcp(k, i) {
            // Drain queued bytes before FIN, but reclaim a dead peer's
            // storage even if the guest restarts repeatedly.
            s.set_timeout(Some(smoltcp::time::Duration::from_secs(30)));
            s.close();
        }
    }
    fn tcp_closed(&mut self, k: usize, i: usize) -> bool {
        self.tcp(k, i).is_none_or(|s| {
            let done = matches!(s.state(), tcp::State::Closed | tcp::State::TimeWait);
            if done { s.abort(); }
            done
        })
    }
}

#[cfg(feature = "usb-eth")]
impl Stack {
    pub fn add_usb(&mut self, usb: &mut SocketSet<'_>) { self.add(usb, 2); }
    pub fn step_three<'b>(&mut self, eth: &mut SocketSet<'b>, wifi: Option<&mut SocketSet<'b>>, usb: &mut SocketSet<'b>, iface: &mut Interface, wiface: Option<&mut Interface>, uiface: Option<&mut Interface>) {
        let mut sets = Sets { links: self.links, sets: [Some(eth), wifi, Some(usb)], udp: &self.udp, tcp: &mut self.tcp, ifaces: [Some(iface), wiface, uiface], dns: &mut self.dns };
        sets.publish(&mut self.published);
        let mask = (0..IFACES).fold(0, |m, i| m | if sets.has(i) { 1 << i } else { 0 });
        if mask != self.role_mask {
            sets.dns_cancel();
            for i in 0..IFACES {
                if (mask ^ self.role_mask) & (1 << i) == 0 { continue; }
                for k in 0..UDP { if let Some(s) = sets.udp(k, i) { s.close(); } }
                for k in 0..TCP { if let Some(s) = sets.tcp(k, i) { s.abort(); } }
            }
            self.ports.reconfigure(&mut sets, mask);
            self.role_mask = mask;
        }
        self.ports.step(&mut sets);
    }
}
