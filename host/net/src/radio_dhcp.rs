//! Bounded DHCPv4 server for the radio interface; never attached to GENET.
//! BOOTP/DHCP wire format (RFC 2131/2132). Ten leases, no allocation per packet.
use hv_core::wifi_radio::Ap;
use smoltcp::{
    iface::{SocketHandle, SocketSet},
    socket::udp,
    wire::{IpAddress, IpEndpoint, Ipv4Address},
};

#[derive(Clone, Copy)]
struct Lease {
    mac: [u8; 6],
    ip: [u8; 4],
    until: u64,
}
impl Lease {
    const EMPTY: Self = Self {
        mac: [0; 6],
        ip: [0; 4],
        until: 0,
    };
}
pub struct Server {
    config: Option<Ap>,
    leases: [Lease; 10],
    pub handle: SocketHandle,
}
impl Server {
    pub fn new(
        set: &mut SocketSet<'_>,
        rx: &'static mut [u8],
        tx: &'static mut [u8],
        rm: &'static mut [udp::PacketMetadata],
        tm: &'static mut [udp::PacketMetadata],
    ) -> Self {
        let socket = udp::Socket::new(
            udp::PacketBuffer::new(rm, rx),
            udp::PacketBuffer::new(tm, tx),
        );
        Self {
            config: None,
            leases: [Lease::EMPTY; 10],
            handle: set.add(socket),
        }
    }
    pub fn configure(
        &mut self,
        set: &mut SocketSet<'_>,
        config: Option<Ap>,
    ) -> Result<(), &'static str> {
        if self.config == config {
            return Ok(());
        }
        self.config = None;
        self.leases.fill(Lease::EMPTY);
        let s = set.get_mut::<udp::Socket>(self.handle);
        s.close();
        if let Some(c) = config {
            Self::validate(c)?;
            s.bind(67).map_err(|_| "wifi-radio: DHCP port busy")?;
            self.config = Some(c);
        }
        Ok(())
    }
    pub fn validate(c: Ap) -> Result<(), &'static str> {
        let prefix = c.address.prefix().ok_or("wifi-radio: invalid AP mask")?;
        let mask = u32::MAX << (32 - prefix);
        let ip = u32::from_be_bytes(c.address.ip);
        let first = u32::from_be_bytes(c.first);
        let last = u32::from_be_bytes(c.last);
        if first > last
            || last - first >= 10
            || c.lease == 0
            || !(1..=10).contains(&c.max_stations)
            || first & mask != ip & mask
            || last & mask != ip & mask
            || first & !mask == 0
            || last & !mask == !mask
            || (first..=last).contains(&ip)
        {
            return Err("wifi-radio: invalid AP lease range");
        }
        Ok(())
    }
    pub fn step(&mut self, set: &mut SocketSet<'_>, now_s: u64) {
        if self.config.is_none() {
            return;
        }
        for _ in 0..4 {
            let mut request = [0; 576];
            let n = {
                let s = set.get_mut::<udp::Socket>(self.handle);
                if !s.can_send() {
                    break;
                }
                let Ok((n, meta)) = s.recv_slice(&mut request) else {
                    break;
                };
                if meta.endpoint.port != 68 {
                    continue;
                }
                n
            };
            let mut response = [0; 300];
            if let Some(n) = self.reply(&request[..n], now_s, &mut response) {
                let target = IpEndpoint::new(IpAddress::Ipv4(Ipv4Address::BROADCAST), 68);
                let _ = set
                    .get_mut::<udp::Socket>(self.handle)
                    .send_slice(&response[..n], target);
            }
        }
    }
    fn reply(&mut self, b: &[u8], now: u64, out: &mut [u8; 300]) -> Option<usize> {
        let c = self.config?;
        if b.len() < 240 || b[..4] != [1, 1, 6, 0] || b[236..240] != [99, 130, 83, 99] {
            return None;
        }
        let mac: [u8; 6] = b[28..34].try_into().ok()?;
        if mac == [0; 6] || mac[0] & 1 != 0 {
            return None;
        }
        let (mut kind, mut requested, mut server) = (0, None, None);
        let mut at = 240;
        while at < b.len() {
            let code = b[at];
            at += 1;
            if code == 255 {
                break;
            }
            if code == 0 {
                continue;
            }
            let len = *b.get(at)? as usize;
            at += 1;
            let value = b.get(at..at + len)?;
            at += len;
            match (code, len) {
                (53, 1) => kind = value[0],
                (50, 4) => requested = Some(<[u8; 4]>::try_from(value).ok()?),
                (54, 4) => server = Some(<[u8; 4]>::try_from(value).ok()?),
                _ => {}
            }
        }
        if server.is_some_and(|s| s != c.address.ip) {
            return None;
        }
        if matches!(kind, 4 | 7) {
            for l in &mut self.leases {
                if l.mac == mac {
                    l.until = if kind == 4 { now + 60 } else { 0 };
                }
            }
            return None;
        }
        if !matches!(kind, 1 | 3) {
            return None;
        }
        let existing = self
            .leases
            .iter()
            .position(|l| l.mac == mac && l.until > now);
        let requested =
            requested.or_else(|| (b[12..16] != [0; 4]).then(|| b[12..16].try_into().unwrap()));
        let valid = |ip: [u8; 4]| {
            let ip = u32::from_be_bytes(ip);
            (u32::from_be_bytes(c.first)..=u32::from_be_bytes(c.last)).contains(&ip)
        };
        let free_ip = |ip: [u8; 4]| {
            self.leases
                .iter()
                .all(|l| l.until <= now || l.ip != ip || l.mac == mac)
        };
        let candidate = requested
            .filter(|&ip| valid(ip) && free_ip(ip))
            .or_else(|| existing.map(|i| self.leases[i].ip))
            .or_else(|| {
                (u32::from_be_bytes(c.first)..=u32::from_be_bytes(c.last))
                    .map(u32::to_be_bytes)
                    .find(|&ip| free_ip(ip))
            });
        // Association limit belongs to the chip. Leases outlive an
        // association, so successive phones may use the whole lease pool.
        let slot = existing.or_else(|| self.leases.iter().position(|l| l.until <= now));
        let accepted = kind == 1 || requested.is_some_and(|ip| valid(ip) && free_ip(ip));
        let (response, ip) = match (accepted, candidate, slot) {
            (true, Some(ip), Some(i)) => {
                self.leases[i] = Lease {
                    mac,
                    ip,
                    until: now + if kind == 1 { 30 } else { c.lease as u64 },
                };
                (if kind == 1 { 2 } else { 5 }, ip)
            }
            _ if kind == 3 => (6, [0; 4]),
            _ => return None,
        };
        out.fill(0);
        out[..4].copy_from_slice(&[2, 1, 6, 0]);
        out[4..8].copy_from_slice(&b[4..8]); // xid
        out[10] = 0x80; // broadcast, including clients without an ARP address
        out[16..20].copy_from_slice(&ip);
        out[20..24].copy_from_slice(&c.address.ip);
        out[28..34].copy_from_slice(&mac);
        out[236..240].copy_from_slice(&[99, 130, 83, 99]);
        let mut at = 240;
        for (tag, value) in [
            (53, &[response][..]),
            (54, &c.address.ip[..]),
            (51, &c.lease.to_be_bytes()[..]),
            (1, &c.address.mask[..]),
            (3, &c.address.gateway[..]),
            (6, &c.address.dns[..]),
        ] {
            out[at] = tag;
            out[at + 1] = value.len() as u8;
            at += 2;
            out[at..at + value.len()].copy_from_slice(value);
            at += value.len();
        }
        out[at] = 255;
        Some(300)
    }
}
