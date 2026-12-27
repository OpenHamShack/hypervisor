//! Virtual cable for the stock IC-9700 Ethernet stack. Ethernet/DHCP/ARP
//! terminate on an isolated documentation subnet; UDP payloads use the Pi's
//! existing guest socket transport. No firmware bytes, hooks or protocol server.
//! RS-BA1 layouts: ref/rs-ba1.md; CI-V framing is validated, not the command
//! (TX gate removed 21 Dec 2026 - there is no RF output to key).
use hv_core::{
    bytering::ByteRing,
    udpframe::{self, Header},
};

pub const PORTS: [u16; 3] = [50001, 50002, 50003];
pub const GUEST: [u8; 4] = [192, 0, 2, 2];
pub const GATEWAY: [u8; 4] = [192, 0, 2, 1];
const MAC: [u8; 6] = [2, 0, 0, 0, 0, 1];
/// `ohs9700_relay`'s own second smoltcp interface uses this cable's own
/// gateway identity (address and MAC), not a third address, because the
/// guest's firmware answers neither ARP nor TCP from an address it never
/// DHCP'd with (verified on the build host's Pi 4, 7 Dec 2026: a correctly sized
/// ARP request/SYN from a distinct 192.0.2.3 drew no reply at all, not
/// even a RST - `frames tx N rx 0` held however long the connect waited).
/// Appearing as the gateway it already trusts needs no separate hand-off.
pub const CABLE_MAC: [u8; 6] = MAC;

/// Whether this guest-egress frame is an ARP packet this cable's gateway
/// address might be party to. `ohs9700_relay`'s second interface shares
/// that address (`CABLE_MAC`/`GATEWAY`) rather than owning a distinct
/// one, so an ARP reply resolving the guest's MAC for it is otherwise
/// indistinguishable from this cable's own traffic. `netlink_ether9700.rs`
/// gives the relay a copy of every such frame *in addition to* calling
/// `from_guest` as normal: Cable only ever answers ARP requests, so a
/// reply meant for the relay is a harmless no-op here, and a request the
/// relay also sees is a harmless duplicate answer, since both say the
/// same MAC.
pub fn is_relay_arp(f: &[u8]) -> bool {
    f.len() >= 42 && f[12] == 8 && f[13] == 6
}

/// Whether this guest-egress frame is IPv4 TCP from one of OHS's own
/// listening ports (its network console, 2323; its RAM loader, 9701 -
/// `netload_protocol::PORT`, not 7301 as this file had it until the
/// coordinator named the real one, 7 Dec 2026; or its skin port, 9702,
/// 12 Dec 2026). Cable has no UDP-only business with these - unlike ARP,
/// a matching frame goes to the relay *instead of* `from_guest`, which
/// would just drop it (`parse_udp` rejects non-UDP transport) uncounted
/// as anything useful.
pub fn is_relay_tcp(f: &[u8]) -> bool {
    f.len() >= 38 && f[12] == 8 && f[13] == 0 && f[23] == 6 && {
        let src_port = u16::from_be_bytes([f[34], f[35]]);
        src_port == 2323 || src_port == 9701 || src_port == 9702
    }
}

/// Diagnostic only (notes/fwtry.md): every guest-egress frame's shape, by
/// ethertype and, for IPv4, protocol - unconditionally, not gated by any
/// port this cable or the relay actually wants. Settles whether the guest
/// ever sends TCP at all (from any port), separately from whether this
/// cable's or the relay's own classifiers recognise it.
pub enum FrameShape {
    Arp,
    Ipv4Tcp { src_port: u16, dst_port: u16, dst_ip: [u8; 4] },
    Ipv4Udp,
    Ipv4Other,
    Other,
}
pub fn classify(f: &[u8]) -> FrameShape {
    if f.len() < 14 {
        return FrameShape::Other;
    }
    match [f[12], f[13]] {
        [8, 6] => FrameShape::Arp,
        [8, 0] if f.len() >= 34 => match f.get(23) {
            Some(6) if f.len() >= 38 => FrameShape::Ipv4Tcp {
                src_port: u16::from_be_bytes([f[34], f[35]]),
                dst_port: u16::from_be_bytes([f[36], f[37]]),
                dst_ip: [f[30], f[31], f[32], f[33]],
            },
            Some(17) => FrameShape::Ipv4Udp,
            _ => FrameShape::Ipv4Other,
        },
        _ => FrameShape::Other,
    }
}

pub struct Cable {
    mac: [u8; 6],
    ports: [u16; 8],
    bound: usize,
    dns: [u8; 512],
    dns_len: usize,
    dns_port: u16,
    dns_token: u16,
    pub refused: u64,
    pub dropped: u64,
    pub received: u64,
    pub sent: u64,
}
impl Default for Cable {
    fn default() -> Self {
        Self::new()
    }
}
impl Cable {
    pub const fn new() -> Self {
        Self {
            mac: [0; 6],
            ports: [0; 8],
            bound: 0,
            dns: [0; 512],
            dns_len: 0,
            dns_port: 0,
            dns_token: 0,
            refused: 0,
            dropped: 0,
            received: 0,
            sent: 0,
        }
    }
    pub fn restart(&mut self) {
        self.mac = [0; 6];
        self.dns_len = 0;
    }
    /// Fixed RS-BA1 listeners, then bounded ephemeral sockets (DNS/NTP).
    /// Enqueue binds ahead of their first send. Queue pressure is retried.
    pub fn bind<const N: usize>(&mut self, out: &ByteRing<N>) {
        for port in PORTS {
            if !self.bind_one(out, port) {
                break;
            }
        }
    }
    fn bind_one<const N: usize>(&mut self, out: &ByteRing<N>, port: u16) -> bool {
        if self.ports[..self.bound].contains(&port) {
            return true;
        }
        if port == 0
            || hv_core::guestnet::reserved(port)
            || self.bound == self.ports.len()
            || out.free() < udpframe::HEADER
        {
            return false;
        }
        out.push(
            &Header {
                kind: udpframe::BIND,
                len: 0,
                port,
                peer: [0; 4],
                peer_port: 0,
            }
            .encode(),
        );
        self.ports[self.bound] = port;
        self.bound += 1;
        true
    }
    /// Guest MAC -> local peer or host UDP transport. A local Ethernet
    /// reply is returned in `reply`. At most one frame is produced per call.
    pub fn from_guest<const N: usize>(
        &mut self,
        f: &[u8],
        out: &ByteRing<N>,
        reply: &mut [u8],
    ) -> usize {
        if f.len() < 14 {
            return 0;
        }
        self.mac.copy_from_slice(&f[6..12]);
        if f[12..14] == [8, 6] {
            return self.arp(f, reply);
        }
        let Some((src, dst, source, dest, data)) = parse_udp(f) else {
            self.dropped += 1;
            return 0;
        };
        if source == 68 && dest == 67 {
            return self.dhcp(data, reply);
        }
        if src == GUEST && dst == GATEWAY && dest == 53 {
            self.dns_query(source, data, out);
            return 0;
        }
        // Never expose other guest services or accept guest-generated client audio.
        // DNS/NTP are the only outbound ancillary services in this bridge.
        if src != GUEST || (!PORTS.contains(&source) && ![53, 123].contains(&dest)) {
            self.dropped += 1;
            return 0;
        }
        if out.free() < udpframe::MAX + udpframe::HEADER || !self.bind_one(out, source) {
            self.dropped += 1;
            return 0;
        }
        let mut buf = [0; udpframe::MAX];
        let n = udpframe::put(
            &mut buf,
            Header {
                kind: udpframe::SEND,
                len: 0,
                port: source,
                peer: dst,
                peer_port: dest,
            },
            data,
        );
        out.push(&buf[..n]);
        self.sent += 1;
        0
    }
    /// Host socket -> guest Ethernet, with valid IPv4/UDP checksums. Only
    /// complete, well-framed CI-V enters the firmware; every command it
    /// carries (TX included - no RF output to key) is the firmware's own to
    /// accept or NG. RS-BA1 sequencing stays with the firmware throughout.
    pub fn to_guest(&mut self, h: Header, data: &[u8], frame: &mut [u8]) -> usize {
        if h.kind == hv_core::guestnet::DNS_RESULT {
            return self.dns_reply(h, frame);
        }
        if h.kind != udpframe::RECV
            || data.len() != h.len as usize
            || self.mac == [0; 6]
            || !self.ports[..self.bound].contains(&h.port)
        {
            return 0;
        }
        let mut payload = [0; udpframe::MAX_DATA];
        if data.len() > payload.len() {
            return 0;
        }
        payload[..data.len()].copy_from_slice(data);
        let mut len = data.len();
        if let Some(k) = PORTS.iter().position(|&p| p == h.port) {
            let Some((n, refused)) = receive_only(k, &mut payload[..len]) else {
                self.refused += 1;
                return 0;
            };
            len = n;
            self.refused += u64::from(refused);
        }
        self.received += 1;
        udp(
            frame,
            self.mac,
            MAC,
            h.peer,
            GUEST,
            h.peer_port,
            h.port,
            &payload[..len],
        )
    }

    fn dns_query<const N: usize>(&mut self, port: u16, b: &[u8], out: &ByteRing<N>) {
        // One uncompressed IN/A question, enough for the radio's NTP lookup.
        if b.len() < 17 || b.len() > 496 || b[2] & 0xf8 != 0 || b[4..12] != [0, 1, 0, 0, 0, 0, 0, 0]
        {
            return;
        }
        let mut name = [0; 253];
        let mut len = 0;
        let mut at = 12;
        loop {
            let Some(&n) = b.get(at) else { return };
            at += 1;
            if n == 0 {
                break;
            }
            let n = n as usize;
            if n > 63 || at + n >= b.len() || len + n + 1 > name.len() {
                return;
            }
            if len != 0 {
                name[len] = b'.';
                len += 1;
            }
            if !b[at..at + n]
                .iter()
                .all(|b| b.is_ascii_alphanumeric() || *b == b'-')
            {
                return;
            }
            name[len..len + n].copy_from_slice(&b[at..at + n]);
            len += n;
            at += n;
        }
        if len == 0 || b.get(at..) != Some(&[0, 1, 0, 1][..]) || out.free() < udpframe::MAX {
            return;
        }
        if self.dns_token != 0 {
            out.push(
                &Header {
                    kind: hv_core::guestnet::DNS_CANCEL,
                    len: 0,
                    port: self.dns_token,
                    peer: [0; 4],
                    peer_port: 0,
                }
                .encode(),
            );
        }
        self.dns_token = self.dns_token.wrapping_add(1).max(1);
        let mut f = [0; udpframe::MAX];
        let n = udpframe::put(
            &mut f,
            Header {
                kind: hv_core::guestnet::DNS,
                len: 0,
                port: self.dns_token,
                peer: [0; 4],
                peer_port: 0,
            },
            &name[..len],
        );
        out.push(&f[..n]);
        self.dns[..b.len()].copy_from_slice(b);
        self.dns_len = b.len();
        self.dns_port = port;
    }
    fn dns_reply(&mut self, h: Header, frame: &mut [u8]) -> usize {
        if h.port != self.dns_token || self.dns_len == 0 || self.mac == [0; 6] {
            return 0;
        }
        let mut n = self.dns_len;
        self.dns_len = 0;
        self.dns[2] = 0x81;
        self.dns[3] = if h.peer_port == 0 { 0x80 } else { 0x82 };
        if h.peer_port == 0 {
            self.dns[6..8].copy_from_slice(&[0, 1]);
            self.dns[n..n + 12].copy_from_slice(&[0xc0, 12, 0, 1, 0, 1, 0, 0, 0, 60, 0, 4]);
            self.dns[n + 12..n + 16].copy_from_slice(&h.peer);
            n += 16;
        }
        udp(
            frame,
            self.mac,
            MAC,
            GATEWAY,
            GUEST,
            53,
            self.dns_port,
            &self.dns[..n],
        )
    }
    fn arp(&self, f: &[u8], r: &mut [u8]) -> usize {
        if f.len() < 42
            || r.len() < 60
            || f[14..22] != [0, 1, 8, 0, 6, 4, 0, 1]
            || f[38..42] == GUEST
            || f[38..42] == [0; 4]
        {
            return 0;
        }
        r[..60].fill(0);
        r[..6].copy_from_slice(&f[6..12]);
        r[6..12].copy_from_slice(&MAC);
        r[12..22].copy_from_slice(&[8, 6, 0, 1, 8, 0, 6, 4, 0, 2]);
        r[22..28].copy_from_slice(&MAC);
        r[28..32].copy_from_slice(&f[38..42]);
        r[32..38].copy_from_slice(&f[22..28]);
        r[38..42].copy_from_slice(&f[28..32]);
        60
    }
    fn dhcp(&self, b: &[u8], r: &mut [u8]) -> usize {
        if b.len() < 240 || b[..3] != [1, 1, 6] || b[236..240] != [99, 130, 83, 99] {
            return 0;
        }
        let mut kind = 0;
        let mut i = 240;
        while i < b.len() {
            let tag = b[i];
            i += 1;
            if tag == 255 {
                break;
            }
            if tag == 0 {
                continue;
            }
            if i == b.len() {
                return 0;
            }
            let n = b[i] as usize;
            i += 1;
            if i + n > b.len() {
                return 0;
            }
            if tag == 53 && n == 1 {
                kind = b[i];
            }
            if tag == 50 && (n != 4 || b[i..i + n] != GUEST) {
                return 0;
            }
            if tag == 54 && (n != 4 || b[i..i + n] != GATEWAY) {
                return 0;
            }
            i += n;
        }
        let response = match kind {
            1 => 2,
            3 => 5,
            _ => return 0,
        };
        let mut data = [0u8; 300];
        data[..240].copy_from_slice(&b[..240]);
        data[0] = 2;
        data[12..16].fill(0);
        data[16..20].copy_from_slice(&GUEST);
        data[20..24].copy_from_slice(&GATEWAY);
        data[24..28].fill(0);
        // /24, virtual router, lease, DNS proxy, and MTU.
        let options = [
            53, 1, response, 54, 4, 192, 0, 2, 1, 51, 4, 0, 1, 81, 128, 1, 4, 255, 255, 255, 0, 3,
            4, 192, 0, 2, 1, 6, 4, 192, 0, 2, 1, 26, 2, 5, 220, 255,
        ];
        data[240..240 + options.len()].copy_from_slice(&options);
        udp(r, [255; 6], MAC, GATEWAY, [255; 4], 67, 68, &data)
    }
}

fn u16be(b: &[u8]) -> u16 {
    u16::from_be_bytes([b[0], b[1]])
}
fn checksum(b: &[u8], mut sum: u32) -> u16 {
    for pair in b.chunks(2) {
        sum += (pair[0] as u32) << 8 | pair.get(1).copied().unwrap_or(0) as u32;
    }
    while sum >> 16 != 0 {
        sum = (sum & 0xffff) + (sum >> 16);
    }
    !(sum as u16)
}
fn pseudo(src: &[u8], dst: &[u8], n: usize) -> u32 {
    u16be(src) as u32
        + u16be(&src[2..]) as u32
        + u16be(dst) as u32
        + u16be(&dst[2..]) as u32
        + 17
        + n as u32
}
/// Ignore Ethernet padding. Reject IP fragments/options and truncated or
/// corrupt datagrams; no reassembly can bypass the RX command boundary.
fn parse_udp(f: &[u8]) -> Option<([u8; 4], [u8; 4], u16, u16, &[u8])> {
    if f.len() < 42 || f[12..15] != [8, 0, 0x45] || f[23] != 17 {
        return None;
    }
    let n = u16be(&f[16..18]) as usize;
    if n < 28 || n + 14 > f.len() || u16be(&f[20..22]) & 0x3fff != 0 || checksum(&f[14..34], 0) != 0
    {
        return None;
    }
    let u = &f[34..14 + n];
    if u16be(&u[4..6]) as usize != u.len() || u.len() > 1480 {
        return None;
    }
    if u16be(&u[6..8]) != 0 && checksum(u, pseudo(&f[26..30], &f[30..34], u.len())) != 0 {
        return None;
    }
    Some((
        f[26..30].try_into().ok()?,
        f[30..34].try_into().ok()?,
        u16be(u),
        u16be(&u[2..]),
        &u[8..],
    ))
}
fn udp(
    out: &mut [u8],
    dst_mac: [u8; 6],
    src_mac: [u8; 6],
    src: [u8; 4],
    dst: [u8; 4],
    sport: u16,
    dport: u16,
    data: &[u8],
) -> usize {
    let n = 42 + data.len();
    if out.len() < n.max(60) || data.len() > udpframe::MAX_DATA {
        return 0;
    }
    out[..n.max(60)].fill(0);
    out[..6].copy_from_slice(&dst_mac);
    out[6..12].copy_from_slice(&src_mac);
    out[12..15].copy_from_slice(&[8, 0, 0x45]);
    out[16..18].copy_from_slice(&((n - 14) as u16).to_be_bytes());
    out[22] = 64;
    out[23] = 17;
    out[26..30].copy_from_slice(&src);
    out[30..34].copy_from_slice(&dst);
    let ip_sum = checksum(&out[14..34], 0);
    out[24..26].copy_from_slice(&ip_sum.to_be_bytes());
    out[34..36].copy_from_slice(&sport.to_be_bytes());
    out[36..38].copy_from_slice(&dport.to_be_bytes());
    out[38..40].copy_from_slice(&((data.len() + 8) as u16).to_be_bytes());
    out[42..n].copy_from_slice(data);
    let sum = checksum(&out[34..n], pseudo(&src, &dst, data.len() + 8));
    out[40..42].copy_from_slice(&if sum == 0 { 0xffff } else { sum }.to_be_bytes());
    n.max(60)
}

fn receive_only(port: usize, b: &mut [u8]) -> Option<(usize, bool)> {
    if b.len() < 16 {
        return None;
    }
    let kind = u16::from_le_bytes([b[4], b[5]]);
    let len = u32::from_le_bytes(b[..4].try_into().ok()?) as usize;
    if len != b.len()
        && !(kind == 7 && len == 0 && b.len() == 21)
        && !(kind == 1 && len == 24 && b.len() >= 20 && (b.len() - 16) % 4 == 0)
    {
        return None;
    }
    match kind {
        1 if b.len() >= 16 && (b.len() - 16) % 4 == 0 => return Some((b.len(), false)),
        3 | 5 | 6 if b.len() == 16 => return Some((16, false)),
        7 if b.len() == 21 => return Some((21, false)),
        0 if b.len() == 16 => return Some((16, false)),
        0 => {}
        _ => return None,
    }
    if port == 2 {
        return None;
    } // Incoming modulation PCM has no guest path.
    if port == 0 {
        // TX gate removed (21 Dec 2026): the 144-byte stream's TX
        // codec byte (b[113]) is no longer required to be 0 - the emulator
        // has no RF output, so there is nothing the TX codec could key.
        let ok = matches!(b.len(), 64 | 128 | 144)
            && b[20] == 1
            && b[16..20] == ((b.len() - 16) as u32).to_be_bytes()
            && matches!((b.len(), b[21]), (64, 1 | 2 | 4 | 5) | (128, 0) | (144, 3));
        return ok.then_some((b.len(), false));
    }
    if b.len() == 22 && b[16..19] == [0xc0, 1, 0] && matches!(b[21], 0 | 4 | 5) {
        return Some((22, false));
    }
    if b.len() < 27 || b[16] != 0xc1 || u16::from_le_bytes([b[17], b[18]]) as usize != b.len() - 21
    {
        return None;
    }
    // TX gate removed (21 Dec 2026): every well-formed embedded CI-V
    // command reaches the firmware now, keying commands included - there is
    // no RF output to key. Only framing is enforced (address, source,
    // terminator, no reserved byte), the same as tx_guard::civ_addressed's
    // own check; nothing here rewrites a command's bytes any more.
    let mut pos = 21;
    while pos < b.len() {
        let tail = &b[pos..];
        if tail.len() < 6
            || tail[..2] != [0xfe, 0xfe]
            || tail[2] == 0
            || tail[2] >= 0xe0
            || tail[3] < 0xe0
        {
            return None;
        }
        let end = pos + tail.iter().position(|&x| x == 0xfd)?;
        if end < pos + 5 || b[pos + 4..end].iter().any(|&x| x >= 0xfa) {
            return None;
        }
        pos = end + 1;
    }
    Some((b.len(), false))
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;
    fn rs(kind: u16, body: &[u8]) -> std::vec::Vec<u8> {
        let mut b = std::vec![0;16+body.len()];
        let n = b.len() as u32;
        b[..4].copy_from_slice(&n.to_le_bytes());
        b[4..6].copy_from_slice(&kind.to_le_bytes());
        b[16..].copy_from_slice(body);
        b
    }
    fn serial(cmd: &[u8]) -> std::vec::Vec<u8> {
        let mut b = rs(0, &[0; 5]);
        b[16] = 0xc1;
        b[17..19].copy_from_slice(&(cmd.len() as u16).to_le_bytes());
        b.extend_from_slice(cmd);
        let n = b.len() as u32;
        b[..4].copy_from_slice(&n.to_le_bytes());
        b
    }
    #[test]
    fn well_framed_civ_passes_unchanged_including_former_tx_commands() {
        // TX gate removed: every well-framed command - keying included -
        // reaches the firmware byte-for-byte now. Only framing (address,
        // source, terminator, no reserved byte) is still enforced here.
        for frame in [
            &[0xfe, 0xfe, 0xa2, 0xe0, 3, 0xfd][..],
            &[0xfe, 0xfe, 0xa2, 0xe0, 0x29, 1, 3, 0xfd][..],
            &[0xfe, 0xfe, 0xa2, 0xe0, 0x27, 0x11, 1, 0xfd][..],
            &[0xfe, 0xfe, 0xa2, 0xe0, 0x1c, 0, 1, 0xfd][..], // PTT set
            &[0xfe, 0xfe, 0xa2, 0xe0, 0x29, 1, 0x1c, 0, 1, 0xfd][..],
            &[0xfe, 0xfe, 0xa2, 0xe0, 0x16, 0x46, 1, 0xfd][..],
            &[0xfe, 0xfe, 0xa2, 0xe0, 0x17, 1, 0xfd][..],
            &[0xfe, 0xfe, 0xa2, 0xe0, 0x1a, 5, 0, 1, 1, 0xfd][..],
        ] {
            let mut b = serial(frame);
            let original = b.clone();
            assert_eq!(receive_only(1, &mut b), Some((b.len(), false)));
            assert_eq!(b, original, "{frame:x?} must reach the firmware unmodified");
        }
        // Two commands concatenated in one frame: both pass unchanged, not
        // just the first (there is no longer a content-based cutoff).
        let mut b = serial(&[
            0xfe, 0xfe, 0xa2, 0xe0, 3, 0xfd, 0xfe, 0xfe, 0xa2, 0xe0, 0x1c, 0, 1, 0xfd,
        ]);
        let original = b.clone();
        assert_eq!(receive_only(1, &mut b), Some((b.len(), false)));
        assert_eq!(b, original);
        assert_eq!(b[25], 3);
        assert_eq!(b[31], 0x1c, "the PTT-set command is no longer neutered to 0xff");
        // Malformed framing is still refused - this was never the TX gate.
        for fragment in [
            &[0xfe, 0xfe, 0xa2, 0xe0, 0x1c][..],
            &[0, 1, 0xfd],
            &[
                0xfe, 0xfe, 0xa2, 0xe0, 0x29, 1, 0xfe, 0xfe, 0xa2, 0xe0, 0x1c, 0, 1, 0xfd,
            ],
        ] {
            assert_eq!(receive_only(1, &mut serial(fragment)), None);
        }
        let mut audio = rs(0, &[0; 24]);
        assert_eq!(receive_only(2, &mut audio), None);
        // The 144-byte stream's TX codec byte (b[113]) no longer gates
        // admission: there is no RF output for the mic/TX codec to drive.
        let mut stream = rs(0, &[0; 128]);
        stream[16..20].copy_from_slice(&128u32.to_be_bytes());
        stream[20] = 1;
        stream[21] = 3;
        stream[112] = 1;
        stream[113] = 1;
        assert_eq!(receive_only(0, &mut stream), Some((144, false)));
        stream[113] = 0;
        assert_eq!(receive_only(0, &mut stream), Some((144, false)));
        // Every possible command byte reaches the firmware unmodified, as
        // long as the frame itself is well-formed; a command byte that
        // collides with a reserved framing value (>=0xfa) is still refused
        // outright - that was never the TX gate, it is the frame's shape.
        for cmd in 0..=255u8 {
            let mut b = serial(&[0xfe, 0xfe, 0xa2, 0xe0, cmd, 0xfd]);
            let original = b.clone();
            if cmd >= 0xfa {
                assert_eq!(receive_only(1, &mut b), None, "{cmd:#x}");
                continue;
            }
            assert_eq!(receive_only(1, &mut b), Some((b.len(), false)), "{cmd:#x}");
            assert_eq!(b, original);
        }
    }
    #[test]
    fn local_cable_dhcp_arp_dns_and_udp_checksums() {
        let ring = ByteRing::<16384>::new();
        let mut c = Cable::new();
        c.bind(&ring);
        let mut sink = [0; 4096];
        assert_eq!(ring.pop(&mut sink), 3 * udpframe::HEADER);
        let mut f = [0; 1518];
        let mut r = [0; 1518];
        let mut discover = [0; 244];
        discover[..3].copy_from_slice(&[1, 1, 6]);
        discover[4..8].copy_from_slice(&[1, 2, 3, 4]);
        discover[28..34].copy_from_slice(&[2, 0, 0, 0, 0, 2]);
        discover[236..].copy_from_slice(&[99, 130, 83, 99, 53, 1, 1, 255]);
        let n = udp(
            &mut f,
            [255; 6],
            [2, 0, 0, 0, 0, 2],
            [0; 4],
            [255; 4],
            68,
            67,
            &discover,
        );
        let n = c.from_guest(&f[..n], &ring, &mut r);
        let (_, _, sport, dport, data) = parse_udp(&r[..n]).unwrap();
        assert_eq!((sport, dport), (67, 68));
        assert_eq!(&data[4..8], &[1, 2, 3, 4]);
        assert_eq!(&data[16..20], &GUEST);
        assert_eq!(&data[240..243], &[53, 1, 2]);
        // A real DHCP REQUEST receives ACK rather than a second offer.
        discover[242] = 3;
        let n = udp(
            &mut f,
            [255; 6],
            [2, 0, 0, 0, 0, 2],
            [0; 4],
            [255; 4],
            68,
            67,
            &discover,
        );
        let n = c.from_guest(&f[..n], &ring, &mut r);
        assert_eq!(parse_udp(&r[..n]).unwrap().4[242], 5);
        let query = [
            0x12, 0x34, 1, 0, 0, 1, 0, 0, 0, 0, 0, 0, 3, b'n', b't', b'p', 7, b'e', b'x', b'a',
            b'm', b'p', b'l', b'e', 0, 0, 1, 0, 1,
        ];
        let n = udp(
            &mut f,
            MAC,
            [2, 0, 0, 0, 0, 2],
            GUEST,
            GATEWAY,
            32123,
            53,
            &query,
        );
        assert_eq!(c.from_guest(&f[..n], &ring, &mut r), 0);
        let n = ring.pop(&mut sink);
        let h = Header::decode(&sink[..n]).unwrap();
        assert_eq!(h.kind, hv_core::guestnet::DNS);
        assert_eq!(&sink[udpframe::HEADER..n], b"ntp.example");
        assert_eq!(
            c.to_guest(
                Header {
                    kind: hv_core::guestnet::DNS_RESULT,
                    port: h.port.wrapping_add(1),
                    len: 0,
                    peer: [203, 0, 113, 1],
                    peer_port: 0
                },
                &[],
                &mut r
            ),
            0
        );
        let n = c.to_guest(
            Header {
                kind: hv_core::guestnet::DNS_RESULT,
                peer: [203, 0, 113, 1],
                peer_port: 0,
                ..h
            },
            &[],
            &mut r,
        );
        let (_, _, sport, dport, data) = parse_udp(&r[..n]).unwrap();
        assert_eq!((sport, dport), (53, 32123));
        assert_eq!(&data[..2], &[0x12, 0x34]);
        assert_eq!(&data[data.len() - 4..], &[203, 0, 113, 1]);
        // Outbound payload/checksum/truncation filtering.
        let b = rs(4, &[]);
        let n = udp(
            &mut f,
            MAC,
            [2, 0, 0, 0, 0, 2],
            GUEST,
            [203, 0, 113, 20],
            PORTS[0],
            41001,
            &b,
        );
        c.from_guest(&f[..n], &ring, &mut r);
        let count = ring.pop(&mut sink);
        let h = Header::decode(&sink).unwrap();
        assert_eq!(h.peer, [203, 0, 113, 20]);
        assert_eq!(&sink[udpframe::HEADER..count], &b);
        f[42] ^= 1;
        c.from_guest(&f[..n], &ring, &mut r);
        assert_eq!(ring.len(), 0);
        f[42] ^= 1;
        let truncated = 14 + u16be(&f[16..18]) as usize - 1;
        c.from_guest(&f[..truncated], &ring, &mut r);
        assert_eq!(ring.len(), 0);
        // ARP resolves the virtual gateway but never claims the guest IP.
        f[..60].fill(0);
        f[6..12].copy_from_slice(&[2, 0, 0, 0, 0, 2]);
        f[12..22].copy_from_slice(&[8, 6, 0, 1, 8, 0, 6, 4, 0, 1]);
        f[22..28].copy_from_slice(&[2, 0, 0, 0, 0, 2]);
        f[28..32].copy_from_slice(&GUEST);
        f[38..42].copy_from_slice(&GATEWAY);
        assert_eq!(c.from_guest(&f[..60], &ring, &mut r), 60);
        assert_eq!(&r[28..32], &GATEWAY);
        f[38..42].copy_from_slice(&GUEST);
        assert_eq!(c.from_guest(&f[..60], &ring, &mut r), 0);
    }
    #[test]
    fn malformed_inputs_and_queue_pressure_stay_bounded() {
        let ring = ByteRing::<2048>::new();
        let mut c = Cable::new();
        let mut reply = [0; 1518];
        ring.push(&[1; 2040]);
        c.bind(&ring);
        assert_eq!(c.bound, 0);
        ring.pop(&mut reply);
        ring.pop(&mut reply);
        c.bind(&ring);
        assert_eq!(c.bound, 3);
        for n in 0..300 {
            let f = [0xff; 300];
            c.from_guest(&f[..n], &ring, &mut reply);
            let mut b = [0; 300];
            let _ = receive_only(n % 3, &mut b[..n]);
        }
        c.restart();
        assert_eq!(
            c.to_guest(
                Header {
                    kind: udpframe::RECV,
                    len: 16,
                    port: 50001,
                    peer: [203, 0, 113, 20],
                    peer_port: 41001
                },
                &rs(3, &[]),
                &mut reply
            ),
            0
        );
    }

    fn eth(ethertype: [u8; 2]) -> std::vec::Vec<u8> {
        let mut f = std::vec![0; 42];
        f[12] = ethertype[0];
        f[13] = ethertype[1];
        f
    }
    fn ip_tcp(src_port: u16) -> std::vec::Vec<u8> {
        let mut f = std::vec![0; 38];
        f[12] = 8;
        f[23] = 6; // protocol: TCP
        f[34..36].copy_from_slice(&src_port.to_be_bytes());
        f
    }
    #[test]
    fn relay_arp_takes_any_well_formed_arp_frame() {
        // Too short to hold even an Ethernet header, or the ARP body.
        assert!(!is_relay_arp(&[0; 13]));
        assert!(!is_relay_arp(&eth([8, 6])[..41]));
        // Any other ethertype is not ARP.
        assert!(!is_relay_arp(&eth([0x08, 0x35])));
        assert!(!is_relay_arp(&eth([8, 0])));
        // ARP, regardless of what it names: Cable and the relay share one
        // gateway identity, so there is no address left to tell them apart.
        assert!(is_relay_arp(&eth([8, 6])));
    }
    #[test]
    fn relay_tcp_takes_only_ohs_own_ports() {
        // Too short, wrong ethertype, or not TCP: untouched.
        assert!(!is_relay_tcp(&[0; 20]));
        assert!(!is_relay_tcp(&eth([8, 6])));
        let mut udp = ip_tcp(2323);
        udp[23] = 17; // protocol: UDP
        assert!(!is_relay_tcp(&udp));
        // OHS's network console, RAM loader and skin ports.
        assert!(is_relay_tcp(&ip_tcp(2323)));
        assert!(is_relay_tcp(&ip_tcp(9701)));
        assert!(is_relay_tcp(&ip_tcp(9702)));
        // Any other TCP source port: not ours, including the guess this
        // file carried for the loader before the coordinator named it.
        assert!(!is_relay_tcp(&ip_tcp(2324)));
        assert!(!is_relay_tcp(&ip_tcp(7301)));
    }
}
