//! Bounded gateway echo test over the GENET diagnostic driver's frames.
//! Own ARP/ICMP packets only; no radio protocol or guest clock is involved.
pub struct Ping {
    ip: [u8; 4],
    gateway: [u8; 4],
    mac: [u8; 6],
    peer: Option<[u8; 6]>,
    pub requested: u16,
    pub sent: u16,
    pub replies: u16,
    seen: u64,
    next: u64,
    deadline: u64,
}
impl Ping {
    pub fn new(ip: [u8; 4], gateway: [u8; 4], mac: [u8; 6], count: u16, now: u64) -> Option<Self> {
        if count > 64 || ip == [0; 4] || gateway == [0; 4] {
            return None;
        }
        Some(Self {
            ip,
            gateway,
            mac,
            peer: None,
            requested: count,
            sent: 0,
            replies: 0,
            seen: 0,
            next: now,
            deadline: now + count as u64 * 100_000 + 2_000_000,
        })
    }
    pub fn done(&self, now: u64) -> bool {
        now >= self.deadline || self.replies == self.requested
    }
    pub fn frame(&self, now: u64) -> Option<[u8; 60]> {
        if self.done(now) || now < self.next {
            return None;
        }
        let mut f = [0; 60];
        f[6..12].copy_from_slice(&self.mac);
        if let Some(mac) = self.peer {
            if self.sent == self.requested {
                return None;
            }
            f[..6].copy_from_slice(&mac);
            f[12..14].copy_from_slice(&[8, 0]);
            let ip = &mut f[14..34];
            ip[0] = 0x45;
            ip[2..4].copy_from_slice(&44u16.to_be_bytes());
            ip[6] = 0x40;
            ip[8] = 64;
            ip[9] = 1;
            ip[12..16].copy_from_slice(&self.ip);
            ip[16..20].copy_from_slice(&self.gateway);
            let sum = checksum(ip);
            ip[10..12].copy_from_slice(&sum.to_be_bytes());
            let icmp = &mut f[34..58];
            icmp[0] = 8;
            icmp[4..6].copy_from_slice(&0x4948u16.to_be_bytes());
            icmp[6..8].copy_from_slice(&self.sent.to_be_bytes());
            icmp[8..].copy_from_slice(b"IHV ping test000");
            let sum = checksum(icmp);
            icmp[2..4].copy_from_slice(&sum.to_be_bytes());
        } else {
            f[..6].fill(0xff);
            f[12..22].copy_from_slice(&[8, 6, 0, 1, 8, 0, 6, 4, 0, 1]);
            f[22..28].copy_from_slice(&self.mac);
            f[28..32].copy_from_slice(&self.ip);
            f[38..42].copy_from_slice(&self.gateway);
        }
        Some(f)
    }
    pub fn accepted(&mut self, now: u64) {
        if self.peer.is_some() {
            self.sent += 1;
        }
        self.next = now + 100_000;
    }
    pub fn observe(&mut self, f: &[u8]) {
        if f.len() < 42 || f[..6] != self.mac {
            return;
        }
        if f[12..22] == [8, 6, 0, 1, 8, 0, 6, 4, 0, 2]
            && f[28..32] == self.gateway
            && f[38..42] == self.ip
            && f[32..38] == self.mac
        {
            let mac: [u8; 6] = f[22..28].try_into().unwrap();
            if mac[0] & 1 == 0 && mac != [0; 6] {
                self.peer = Some(mac);
            }
            return;
        }
        if f[12..14] != [8, 0] {
            return;
        }
        let ip = &f[14..];
        let h = (ip[0] & 15) as usize * 4;
        if ip[0] >> 4 != 4
            || h < 20
            || ip.len() < h
            || ip[9] != 1
            || ip[12..16] != self.gateway
            || ip[16..20] != self.ip
            || u16::from_be_bytes([ip[6], ip[7]]) & 0x3fff != 0
            || checksum(&ip[..h]) != 0
        {
            return;
        }
        let n = u16::from_be_bytes([ip[2], ip[3]]) as usize;
        let Some(icmp) = ip.get(h..n) else {
            return;
        };
        if icmp.len() != 24
            || icmp[..2] != [0, 0]
            || icmp[4..6] != [0x49, 0x48]
            || &icmp[8..] != b"IHV ping test000"
            || checksum(icmp) != 0
        {
            return;
        }
        let seq = u16::from_be_bytes([icmp[6], icmp[7]]);
        if seq >= self.sent || seq >= 64 {
            return;
        }
        let bit = 1u64 << seq;
        if self.seen & bit == 0 {
            self.seen |= bit;
            self.replies += 1;
        }
    }
}
pub fn checksum(b: &[u8]) -> u16 {
    let mut sum = 0u32;
    for w in b.chunks(2) {
        sum += u16::from_be_bytes([w[0], w.get(1).copied().unwrap_or(0)]) as u32;
    }
    while sum >> 16 != 0 {
        sum = (sum & 0xffff) + (sum >> 16);
    }
    !(sum as u16)
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn arp_echo_checksum_pacing_duplicate_and_timeout() {
        let mac = [2, 0, 0, 0, 0, 1];
        let remote = [2, 0, 0, 0, 0, 2];
        let mut p = Ping::new([10, 0, 0, 2], [10, 0, 0, 1], mac, 2, 0).unwrap();
        let mut arp = p.frame(0).unwrap();
        assert_eq!(&arp[12..22], &[8, 6, 0, 1, 8, 0, 6, 4, 0, 1]);
        p.accepted(0);
        assert!(p.frame(1).is_none());
        arp[..6].copy_from_slice(&mac);
        arp[20..22].copy_from_slice(&[0, 2]);
        arp[22..28].copy_from_slice(&remote);
        arp[28..32].copy_from_slice(&p.gateway);
        arp[32..38].copy_from_slice(&mac);
        arp[38..42].copy_from_slice(&p.ip);
        p.observe(&arp);
        for i in 0..2 {
            let now = 100_000 * (i + 1);
            let mut f = p.frame(now).unwrap();
            assert_eq!(checksum(&f[14..34]), 0);
            assert_eq!(checksum(&f[34..58]), 0);
            assert_eq!(f[34], 8);
            p.accepted(now);
            f[..6].copy_from_slice(&mac);
            f[6..12].copy_from_slice(&remote);
            f[26..30].copy_from_slice(&p.gateway);
            f[30..34].copy_from_slice(&p.ip);
            f[24..26].fill(0);
            let c = checksum(&f[14..34]);
            f[24..26].copy_from_slice(&c.to_be_bytes());
            f[34] = 0;
            f[36..38].fill(0);
            let c = checksum(&f[34..58]);
            f[36..38].copy_from_slice(&c.to_be_bytes());
            let mut bad = f;
            bad[42] ^= 1;
            p.observe(&bad);
            assert_eq!(p.replies, i as u16);
            p.observe(&f);
            p.observe(&f);
            assert_eq!(p.replies, i as u16 + 1);
        }
        assert!(p.done(200_001));
        assert!(p.frame(300_000).is_none());
        assert!(Ping::new([10, 0, 0, 2], [10, 0, 0, 1], mac, 65, 0).is_none());
        let p = Ping::new([10, 0, 0, 2], [10, 0, 0, 1], mac, 1, 0).unwrap();
        assert!(!p.done(1));
        assert!(p.done(2_100_000));
    }
}

#[cfg(test)]
mod command_tests {
    #[test]
    fn ping_command_is_bounded_and_requires_auth() {
        use crate::{ctl, genet_ctl::Command};
        let c = ctl::parse(b"genet ping 8").unwrap();
        assert!(matches!(c, ctl::Cmd::Genet(Command::Ping(8))));
        assert!(ctl::writes(&c));
        assert!(ctl::parse(b"genet ping 65").is_err());
    }
}
