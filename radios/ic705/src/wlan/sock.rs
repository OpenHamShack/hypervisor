//! The NWP's network: the station connection and the firmware's UDP
//! sockets (stage 2).
//!
//! Clean room, as wlan.rs: the facts sheet (§3.4-3.5), TI's public
//! SimpleLink protocol definitions (BSD), and 705E140's own driver, which
//! settled the select details below.
//!
//! **Connection.** The station connects on 0x8C80 (connect), or by itself
//! with a stored profile (0x8C83) and the connection policy's auto bit
//! (0x8C86, type 0x10), as a real NWP does, also after each restart. It
//! then sends the connected event (0x0880) and IPv4 acquired (0x1825) with
//! the board's address, and every header's DevStatus says connected. With
//! no address from the board it never connects.
//!
//! **Sockets.** Descriptors 1-15 (select's bitmaps are 16 bits). Each
//! command answers as TI's protocol lays it out:
//!
//! | Command | Answer |
//! |---|---|
//! | 0x9401 socket | 0x1401: StatusOrLen and Sd both the descriptor |
//! | 0x9404 bind | 0x1404; a port on a real address is opened on the host (`udpframe::BIND`) |
//! | 0x9408 setsockopt | 0x1408; SO_NONBLOCKING (level 1, option 24) is kept |
//! | 0x9407 select | 0x1407 now; 0x1007 when a read set's socket has data, a write set's socket is open, or the timeout passes |
//! | 0x940B recvfrom | 0x100B with the oldest datagram (descriptor: length, Sd, family (2, unshifted), port, pad, address), when there is one; at once with -11 (EAGAIN) if non-blocking or asked with MSG_DONTWAIT |
//! | 0x940D sendto | none; to the host, or to a local socket if the address is 127.0.0.1 |
//! | 0x9402 close | 0x1402; the host's port closed if nothing else holds it |
//!
//! **Select** (0x202579f8, 0x20257b28, 0x20258358). The driver runs TI's
//! multi-threaded select: one select at a time, which always includes a
//! control socket bound on 127.0.0.1; another task wakes it by a sendto to
//! that socket. The timeout is (tv_sec, tv_usec >> 10), 0xFFFF in both for
//! none. The 0x1007 answer is Status (the number of ready sockets),
//! ReadFdsCount, WriteFdsCount, ReadFds, WriteFds.
//!
//! **Addresses** are kept as the firmware writes them: a port in network
//! order, an address's four bytes as they lie in memory, which TI's driver
//! passes through untouched both ways. A peer's address goes to the
//! firmware in the same form, so its reply comes back to the same bytes.

use super::{Msg, Nwp};
use hv_core::udpframe::{self, Header};

pub const SOCKETS: usize = 16;
/// Datagrams waiting for the firmware, across all sockets, and for any one
/// socket. A socket the firmware is not reading (the audio port before its
/// stream opens, which a client knocks on every half second) must not
/// take the whole pool: on the Pi 4 it did, and the control and serial
/// ports' datagrams were dropped. Past its share, a socket's oldest goes.
/// The share is a client's burst: kappanhang opens with some twenty CI-V
/// reads at once, and a share of 8 lost some, which the server then asked
/// for again and again, in order, before answering any (lan705-9).
const POOL: usize = 48;
pub const PER_SOCKET: usize = 24;
/// Frames waiting for the host.
const OUT_BYTES: usize = 32768;

pub const OP_CONNECTED: u16 = 0x0880;
pub const OP_DISCONNECTED: u16 = 0x0881;
pub const OP_IPV4_ACQUIRED: u16 = 0x1825;
pub const OP_SELECT_ASYNC: u16 = 0x1007;
pub const OP_RECVFROM_ASYNC: u16 = 0x100b;

/// TI's EAGAIN, as a recvfrom's status.
const EAGAIN: i16 = -11;
/// A recvfrom's own don't-wait flag (its FamilyAndFlags' low nibble). The
/// RS-BA1 server drains each readable socket with it until EAGAIN; taken
/// as blocking, its task sat in recvfrom until that socket's next datagram,
/// and the others' piled up (the Pi 4, lan705-5: 613 dropped).
const MSG_DONTWAIT: u8 = 8;
/// The connection policy's type, and its auto-connect bit.
const POLICY_CONNECTION: u8 = 0x10;
/// SL_NETCFG_IPV4_STA_ADDR_MODE, and DHCP as its option.
const NETCFG_STA_ADDR: u16 = 7;
const ADDR_DHCP: u16 = 1;
/// Where the module's local ports start when the firmware sends from a
/// socket it never bound.
const EPHEMERAL: u16 = 49152;

/// What the module reports for its station: the Pi's own address, so a
/// client reaches the firmware's server there.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Lan {
    pub ip: [u8; 4],
    pub mask: [u8; 4],
    pub gateway: [u8; 4],
    pub dns: [u8; 4],
}

#[derive(Clone, Copy, Default)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
struct Sock {
    open: bool,
    /// Local port, host order; 0 unbound.
    port: u16,
    /// Bound on 127.0.0.1: never opened on the host.
    local: bool,
    /// Opened on the host.
    host: bool,
    nonblocking: bool,
    /// A recvfrom waiting: its largest length.
    recv: Option<u16>,
    stream: tcp::Stream,
}

#[derive(Clone, Copy)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
struct Dgram {
    used: bool,
    sd: u8,
    seq: u32,
    peer: [u8; 4],
    peer_port: u16,
    len: u16,
    data: [u8; udpframe::MAX_DATA],
}

impl Dgram {
    const EMPTY: Dgram = Dgram { used: false, sd: 0, seq: 0, peer: [0; 4], peer_port: 0, len: 0, data: [0; udpframe::MAX_DATA] };
}

#[derive(Clone, Copy, Debug)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
struct Select {
    read: u16,
    write: u16,
    deadline: Option<u64>,
}

#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Net {
    pub lan: Option<Lan>,
    pub connected: bool,
    /// A connect asked for before the board had an address.
    want: bool,
    pub(super) profile: bool,
    auto: bool,
    /// Configured role survives nHIB, as the NWP's stored configuration.
    pub(super) role: u8,
    token: u16,
    dns_pending: Option<u16>,
    socks: [Sock; SOCKETS],
    pool: [Dgram; POOL],
    seq: u32,
    select: Option<Select>,
    out: [u8; OUT_BYTES],
    out_len: usize,
    /// Datagrams dropped from a socket's full share.
    pub overflowed: u32,
    /// Per socket: datagrams queued, recvfroms asked, datagrams handed over,
    /// dropped from its share (a report's picture of who reads what).
    pub per_sd: [[u32; 4]; SOCKETS],
}

impl Default for Net {
    fn default() -> Self {
        Self::new()
    }
}

fn is_loopback(a: [u8; 4]) -> bool {
    a == [127, 0, 0, 1] || a == [1, 0, 0, 127]
}

fn u16_at(d: &[u8], i: usize) -> u16 {
    u16::from_le_bytes([d.get(i).copied().unwrap_or(0), d.get(i + 1).copied().unwrap_or(0)])
}

/// An address as TI's events carry it: the number whose top byte is the
/// first octet, little-endian on the wire.
fn number(a: [u8; 4]) -> [u8; 4] {
    u32::from_be_bytes(a).to_le_bytes()
}

impl Net {
    pub const fn new() -> Net {
        Net {
            lan: None,
            connected: false,
            want: false,
            profile: false,
            auto: false,
            role: 0,
            token: 0,
            dns_pending: None,
            socks: [Sock { open: false, port: 0, local: false, host: false, nonblocking: false, recv: None, stream: tcp::Stream::EMPTY }; SOCKETS],
            pool: [Dgram::EMPTY; POOL],
            seq: 0,
            select: None,
            out: [0; OUT_BYTES],
            out_len: 0,
            overflowed: 0,
            per_sd: [[0; 4]; SOCKETS],
        }
    }

    pub fn auto_connect(&self) -> bool {
        self.role == 0 && self.profile && self.auto
    }

    pub fn start_status(&self) -> u32 {
        if self.role == 2 { super::ROLE_AP } else { super::ROLE_STATION }
    }

    /// The waiting select's read and write sets, for a report.
    pub fn select_sets(&self) -> Option<(u16, u16)> {
        self.select.map(|s| (s.read, s.write))
    }

    /// The open sockets' local ports (0: unbound), for a report.
    pub fn ports(&self) -> [u16; SOCKETS] {
        core::array::from_fn(|i| if self.socks[i].open { self.socks[i].port.max(1) } else { 0 })
    }

    pub fn select_deadline(&self) -> Option<u64> {
        self.select.and_then(|s| s.deadline)
    }

    /// Hibernate or reset: the connection and every socket go; the host's
    /// ports are closed. Profiles and policies are the module's own flash
    /// and stay.
    pub fn power_off(&mut self) {
        if let Some(token) = self.dns_pending.take() {
            self.host_port(hv_core::guestnet::DNS_CANCEL, token);
        }
        for sd in 0..SOCKETS {
            self.close(sd);
        }
        self.connected = false;
        self.want = false;
        self.select = None;
        self.pool.iter_mut().for_each(|d| d.used = false);
    }

    fn frame(&mut self, h: Header, data: &[u8]) -> bool {
        let n = udpframe::put(&mut self.out[self.out_len..], h, data);
        self.out_len += n;
        n > 0
    }

    fn host_port(&mut self, kind: u8, port: u16) {
        self.frame(Header { kind, len: 0, port, peer: [0; 4], peer_port: 0 }, &[]);
    }

    fn close(&mut self, sd: usize) {
        let s = self.socks[sd];
        if !s.open {
            return;
        }
        self.socks[sd] = Sock::default();
        if s.stream.token != 0 {
            self.host_port(hv_core::guestnet::CLOSE, s.stream.token);
            if let Some(child) = s.stream.accept {
                self.close(child as usize);
            }
            return;
        }
        let shared = self.socks.iter().any(|o| o.open && o.host && o.port == s.port);
        if s.host && !shared {
            self.host_port(udpframe::UNBIND, s.port);
        }
        for d in self.pool.iter_mut().filter(|d| d.used && d.sd as usize == sd) {
            d.used = false;
        }
    }

    /// Bind `sd` to `port` (host order), on the host too unless local.
    fn bind(&mut self, sd: usize, port: u16, local: bool) {
        if self.socks[sd].stream.token != 0 {
            self.socks[sd].port = port;
            self.socks[sd].local = local;
            return;
        }
        let already = self.socks.iter().any(|o| o.open && o.host && o.port == port);
        let s = &mut self.socks[sd];
        s.port = port;
        s.local = local;
        s.host = !local;
        if !local && !already {
            self.host_port(udpframe::BIND, port);
        }
    }

    fn readable(&self) -> u16 {
        let mut m = 0u16;
        for (sd, s) in self.socks.iter().enumerate() {
            if s.open && s.stream.ready & hv_core::guestnet::READABLE != 0 { m |= 1 << sd; }
        }
        for d in self.pool.iter().filter(|d| d.used) {
            m |= 1 << d.sd;
        }
        m
    }

    fn open_mask(&self) -> u16 {
        let mut m = 0u16;
        for (i, s) in self.socks.iter().enumerate() {
            if s.open && (s.stream.token == 0 || s.stream.ready & hv_core::guestnet::WRITABLE != 0) {
                m |= 1 << i;
            }
        }
        m
    }

    fn oldest(&self, sd: usize) -> Option<usize> {
        (0..POOL).filter(|&i| self.pool[i].used && self.pool[i].sd as usize == sd).min_by_key(|&i| self.pool[i].seq)
    }

    /// Queue a datagram for socket `sd`; false if the pool is full.
    fn queue(&mut self, sd: usize, peer: [u8; 4], peer_port: u16, data: &[u8]) -> bool {
        if self.pool.iter().filter(|d| d.used && d.sd as usize == sd).count() >= PER_SOCKET
            && let Some(i) = self.oldest(sd) {
            self.pool[i].used = false;
            self.overflowed += 1;
            self.per_sd[sd][3] += 1;
        }
        let Some(i) = (0..POOL).find(|&i| !self.pool[i].used) else { return false };
        self.per_sd[sd][0] += 1;
        let n = data.len().min(udpframe::MAX_DATA);
        self.seq = self.seq.wrapping_add(1);
        let d = &mut self.pool[i];
        d.used = true;
        d.sd = sd as u8;
        d.seq = self.seq;
        d.peer = peer;
        d.peer_port = peer_port;
        d.len = n as u16;
        d.data[..n].copy_from_slice(&data[..n]);
        true
    }
}

fn recvfrom_msg(sd: usize, status: i16, peer: [u8; 4], peer_port: u16, data: &[u8]) -> Msg {
    let mut a = [0u8; 12 + udpframe::MAX_DATA];
    a[0..2].copy_from_slice(&status.to_le_bytes());
    a[2] = sd as u8;
    // The family itself, not shifted as in a command: 705E140's driver
    // (0x20256d60) takes this byte as sa_family and copies the address
    // only when it is AF_INET (2). Shifted, the server's reply went to
    // 0.0.0.0 (the Pi 4, lan705-3).
    a[3] = 2;
    a[4..6].copy_from_slice(&peer_port.to_be_bytes());
    a[8..12].copy_from_slice(&peer);
    a[12..12 + data.len()].copy_from_slice(data);
    Msg::new(OP_RECVFROM_ASYNC, &a[..12 + data.len()])
}

/// A socket command's 4-byte answer: StatusOrLen, Sd, pad.
fn sock_rsp(op: u16, status: i16, sd: u8) -> Msg {
    let mut a = [0u8; 4];
    a[0..2].copy_from_slice(&status.to_le_bytes());
    a[2] = sd;
    Msg::new(op & 0x7fff, &a)
}

impl Nwp {
    /// The board's address for the station (hv: the Pi's own), or None.
    /// A connect that was waiting for one happens now.
    pub fn set_lan(&mut self, lan: Option<Lan>) {
        if self.net.lan == lan {
            return;
        }
        let old = self.net.lan;
        self.net.lan = lan;
        if self.on && self.net.connected {
            if let Some(lan) = lan.filter(|lan| old.is_some_and(|old| old.ip == lan.ip)) {
                self.ipv4_acquired(lan);
                return;
            }
            self.net.connected = false;
            self.net.want = true;
            if self.net.role == 0 { self.send(Msg::new(OP_DISCONNECTED, &[0; 44])); }
        }
        if lan.is_some() && self.net.want && self.on {
            self.connect();
        }
    }

    /// The next frame for the host, into `out`: its length, or 0.
    pub fn take_frame(&mut self, out: &mut [u8]) -> usize {
        let n = &mut self.net;
        let Some(h) = Header::decode(&n.out[..n.out_len]) else { return 0 };
        let len = udpframe::HEADER + h.len as usize;
        if out.len() < len {
            return 0;
        }
        out[..len].copy_from_slice(&n.out[..len]);
        n.out.copy_within(len..n.out_len, 0);
        n.out_len -= len;
        len
    }

    /// A datagram from the host for local `port`.
    pub fn feed(&mut self, now_ns: u64, h: Header, data: &[u8]) {
        if h.kind == hv_core::guestnet::CONFIG {
            #[cfg(feature = "wifi-radio")]
            if self.radio_request().action != hv_core::wifi_radio::Action::Fallback { return; }
            if data.len() == 16 {
                let ip = data[..4].try_into().unwrap();
                self.set_lan((ip != [0; 4]).then(|| Lan {
                    ip, mask: data[4..8].try_into().unwrap(),
                    gateway: data[8..12].try_into().unwrap(), dns: data[12..16].try_into().unwrap(),
                }));
                self.arm(now_ns);
            }
            return;
        }
        if self.on && self.dns_feed(now_ns, h) { return; }
        if self.on && self.tcp_feed(now_ns, h, data) { return; }
        if h.kind != udpframe::RECV || !self.on {
            return;
        }
        let Some(sd) = (0..SOCKETS).find(|&i| self.net.socks[i].open && self.net.socks[i].host && self.net.socks[i].port == h.port) else {
            self.stats.received_dropped += 1;
            return;
        };
        // In the timing ring as 0xF0nn, nn the socket (never an opcode).
        self.log(now_ns, 0xf000 | sd as u16);
        // Recognizable native packets also keep the direct NWP harness's
        // RX contract. The Board validates every host payload, including
        // malformed wrappers; generic model socket tests can use raw data.
        let mut packet = [0; udpframe::MAX_DATA];
        let native = data.len() >= 16 && data[4..6] == [0, 0]
            && data[..4] == (data.len() as u32).to_le_bytes();
        let data = if native {
            if data.len() > packet.len() { self.stats.received_dropped += 1; return; }
            packet[..data.len()].copy_from_slice(data);
            let Some(len) = super::rx_only::guard(&mut packet, data.len()) else {
                self.stats.received_dropped += 1;
                return;
            };
            &packet[..len]
        } else { data };
        if self.net.queue(sd, h.peer, h.peer_port, data) {
            self.stats.received += 1;
            self.delivered(now_ns, sd);
        } else {
            self.stats.received_dropped += 1;
        }
    }

    /// Data arrived for `sd`: a waiting recvfrom takes it, and a waiting
    /// select may now answer.
    fn delivered(&mut self, now_ns: u64, sd: usize) {
        if let Some(max) = self.net.socks[sd].recv
            && let Some(i) = self.net.oldest(sd) {
            self.net.socks[sd].recv = None;
            let d = self.net.pool[i];
            self.net.pool[i].used = false;
            self.net.per_sd[sd][2] += 1;
            let n = (d.len as usize).min(max as usize);
            self.send(recvfrom_msg(sd, n as i16, d.peer, d.peer_port, &d.data[..n]));
        }
        self.select_step(now_ns);
        self.arm(now_ns);
    }

    pub(crate) fn connect(&mut self) { #[cfg(feature = "wifi-radio")] if self.radio_connect() { return; }
        let Some(lan) = self.net.lan else {
            self.net.want = true;
            return;
        };
        self.net.want = false;
        if self.net.connected {
            return;
        }
        self.net.connected = true;
        self.stats.connects += 1;
        // SlWlanEventConnect_t: SsidLen, SsidName[32], Bssid[6], padding.
        let mut c = [0u8; 40];
        let ssid = b"icom-hv";
        c[0] = ssid.len() as u8;
        c[1..1 + ssid.len()].copy_from_slice(ssid);
        c[33..39].copy_from_slice(&[0x02, 0x49, 0x48, 0x56, 0x00, 0x01]);
        if self.net.role == 0 {
            self.send(Msg::new(OP_CONNECTED, &c));
        }
        // AP owns an address without a station association. The firmware's
        // poller starts services on IPv4-acquired (status bit 3) in either
        // role. Do not invent an AP station or DHCP lease to start it.
        // SlIpV4AcquiredAsync_t: Ip, Gateway, Dns.
        self.ipv4_acquired(lan);
    }

    fn ipv4_acquired(&mut self, lan: Lan) {
        let mut a = [0u8; 12];
        a[0..4].copy_from_slice(&number(lan.ip));
        a[4..8].copy_from_slice(&number(lan.gateway));
        a[8..12].copy_from_slice(&number(lan.dns));
        self.send(Msg::new(OP_IPV4_ACQUIRED, &a));
    }

    /// WLAN commands that change the connection: true if handled.
    pub(crate) fn wlan_command(&mut self, op: u16) -> bool {
        let d = &self.desc[..self.desc_len];
        let rsp = op & 0x7fff;
        match op {
            0x8cb4 => {
                let role = d.first().copied().unwrap_or(0xff);
                let status: i16 = if role == 0 || role == 2 {
                    self.net.role = role;
                    0
                } else { -22 };
                self.send(Msg::new(rsp, &status.to_le_bytes()));
            }
            0x8c80 => {
                self.send(Msg::new(rsp, &[0; 4]));
                self.connect();
            }
            0x8c83 => {
                // Profile add: its index, 0.
                self.net.profile = true;
                self.send(Msg::new(rsp, &[0; 4]));
            }
            0x8c86 => {
                let (kind, option) = (d.first().copied().unwrap_or(0), d.get(2).copied().unwrap_or(0));
                self.send(Msg::new(rsp, &[0; 4]));
                if kind == POLICY_CONNECTION {
                    self.net.auto = option & 1 != 0;
                    if self.net.auto_connect() {
                        self.connect();
                    }
                }
            }
            0x8c81 => {
                self.send(Msg::new(rsp, &[0; 4]));
                if core::mem::take(&mut self.net.connected) {
                    self.send(Msg::new(OP_DISCONNECTED, &[0; 44]));
                }
            }
            // NetCfg get of the station's address, once connected:
            // DHCP, and the address, mask, gateway and DNS.
            0x8433 if matches!(u16_at(d, 2), NETCFG_STA_ADDR | 8) && self.net.connected => {
                let lan = self.net.lan.unwrap_or_default();
                let mut a = [0u8; 24];
                a[2..4].copy_from_slice(&u16_at(d, 2).to_le_bytes());
                a[4..6].copy_from_slice(&(if u16_at(d, 2) == 8 { 4u16 } else { ADDR_DHCP }).to_le_bytes());
                let want = (u16_at(d, 6) as usize).min(16);
                a[6..8].copy_from_slice(&(want as u16).to_le_bytes());
                a[8..12].copy_from_slice(&number(lan.ip));
                a[12..16].copy_from_slice(&number(lan.mask));
                a[16..20].copy_from_slice(&number(lan.gateway));
                a[20..24].copy_from_slice(&number(lan.dns));
                self.send(Msg::new(rsp, &a[..8 + want]));
            }
            _ => return false,
        }
        true
    }

    /// Socket commands: true if handled.
    pub(crate) fn socket_command(&mut self, now_ns: u64, op: u16) -> bool {
        if self.dns_command(op) { return true; }
        if self.tcp_command(now_ns, op) { return true; }
        let len = self.desc_len;
        let mut d = [0u8; 12];
        d[..len.min(12)].copy_from_slice(&self.desc[..len.min(12)]);
        let sd = d[if op == 0x9401 || op == 0x9407 { 0 } else { 2 }] as usize;
        match op {
            0x9401 => {
                if d[0] != 2 || !matches!((d[1], d[2]), (1, 0 | 6) | (2, 0 | 17)) {
                    self.send(sock_rsp(op, -97, 0));
                    return true;
                }
                let free = (1..SOCKETS).find(|&i| !self.net.socks[i].open);
                match free {
                    Some(i) => {
                        self.net.socks[i] = Sock { open: true, ..Sock::default() };
                        if d[1] == 1 {
                            self.net.socks[i].stream.token = self.net.next_token();
                        }
                        self.stats.sockets += 1;
                        self.send(sock_rsp(op, i as i16, i as u8));
                    }
                    // SL_ERROR_BSD_ENSOCK (-2012 in TI's list): no room.
                    None => self.send(sock_rsp(op, -2012, 0)),
                }
            }
            0x9402 => {
                let sd = d[0] as usize % SOCKETS;
                self.net.close(sd);
                self.send(sock_rsp(op, 0, sd as u8));
                self.select_step(now_ns);
            }
            0x9404 => {
                let sd = sd % SOCKETS;
                let port = u16::from_be_bytes([d[4], d[5]]);
                if hv_core::guestnet::reserved(port) {
                    self.send(sock_rsp(op, -13, sd as u8));
                    return true;
                }
                let addr = [d[8], d[9], d[10], d[11]];
                if self.net.socks[sd].open {
                    let port = if port == 0 { EPHEMERAL + sd as u16 } else { port };
                    self.net.bind(sd, port, is_loopback(addr));
                    self.stats.binds += 1;
                }
                self.send(sock_rsp(op, 0, sd as u8));
            }
            0x9408 => {
                // Sd, Level, OptionName, OptionLen, then the value.
                let sd = d[0] as usize % SOCKETS;
                if d[1] == 1 && d[2] == 24 {
                    self.net.socks[sd].nonblocking = d[4..8].iter().any(|&b| b != 0);
                }
                self.send(sock_rsp(op, 0, sd as u8));
            }
            0x9407 => {
                self.stats.selects += 1;
                let (read, write) = (u16::from_le_bytes([d[4], d[5]]), u16::from_le_bytes([d[6], d[7]]));
                let (usec, sec) = (u16::from_le_bytes([d[8], d[9]]), u16::from_le_bytes([d[10], d[11]]));
                let deadline = (!(usec == 0xffff && sec == 0xffff))
                    .then(|| now_ns + sec as u64 * 1_000_000_000 + (usec as u64) * 1024 * 1000);
                self.send(sock_rsp(op, 0, 0));
                self.net.select = Some(Select { read, write, deadline });
                self.select_step(now_ns);
            }
            0x940b => {
                let sd = sd % SOCKETS;
                let max = u16::from_le_bytes([d[0], d[1]]);
                self.net.socks[sd].recv = Some(max);
                self.net.per_sd[sd][1] += 1;
                if self.net.oldest(sd).is_some() {
                    self.delivered(now_ns, sd);
                } else if self.net.socks[sd].nonblocking || d[3] & MSG_DONTWAIT != 0 || !self.net.socks[sd].open {
                    self.net.socks[sd].recv = None;
                    self.send(recvfrom_msg(sd, EAGAIN, [0; 4], 0, &[]));
                }
            }
            0x940d => {
                let sd = sd % SOCKETS;
                let n = (u16::from_le_bytes([d[0], d[1]]) as usize).min(len.saturating_sub(12)).min(udpframe::MAX_DATA);
                let port = u16::from_be_bytes([d[4], d[5]]);
                let addr = [d[8], d[9], d[10], d[11]];
                let mut data = [0u8; udpframe::MAX_DATA];
                data[..n].copy_from_slice(&self.desc[12..12 + n]);
                self.sendto(now_ns, sd, addr, port, &data[..n]);
            }
            _ => return false,
        }
        true
    }

    fn sendto(&mut self, now_ns: u64, sd: usize, addr: [u8; 4], port: u16, data: &[u8]) {
        if !self.net.socks[sd].open {
            self.stats.sends_dropped += 1;
            return;
        }
        if is_loopback(addr) {
            if self.net.socks[sd].port == 0 {
                self.net.bind(sd, EPHEMERAL + sd as u16, true);
            }
            let from = self.net.socks[sd].port;
            let to = (0..SOCKETS).find(|&i| self.net.socks[i].open && self.net.socks[i].local && self.net.socks[i].port == port);
            match to {
                Some(t) if self.net.queue(t, addr, from, data) => {
                    self.stats.loopback += 1;
                    self.delivered(now_ns, t);
                }
                _ => self.stats.sends_dropped += 1,
            }
            return;
        }
        if self.net.socks[sd].port == 0 {
            self.net.bind(sd, EPHEMERAL + sd as u16, false);
        }
        let local = self.net.socks[sd].port;
        let h = Header { kind: udpframe::SEND, len: 0, port: local, peer: addr, peer_port: port };
        if self.net.frame(h, data) {
            self.stats.sends += 1;
        } else {
            self.stats.sends_dropped += 1;
        }
    }

    /// Answer the waiting select if it can be, or if its time is up.
    pub(crate) fn select_step(&mut self, now_ns: u64) {
        let Some(s) = self.net.select else { return };
        let read = s.read & self.net.readable();
        let write = s.write & self.net.open_mask();
        let timed_out = s.deadline.is_some_and(|t| now_ns >= t);
        if read | write == 0 && !timed_out {
            return;
        }
        self.net.select = None;
        let mut a = [0u8; 8];
        let count = (read.count_ones() + write.count_ones()) as u16;
        a[0..2].copy_from_slice(&count.to_le_bytes());
        a[2] = read.count_ones() as u8;
        a[3] = write.count_ones() as u8;
        a[4..6].copy_from_slice(&read.to_le_bytes());
        a[6..8].copy_from_slice(&write.to_le_bytes());
        self.send(Msg::new(OP_SELECT_ASYNC, &a));
        self.arm(now_ns);
    }
}

#[path = "tcp.rs"]
mod tcp;
#[path = "dns.rs"]
mod dns;
