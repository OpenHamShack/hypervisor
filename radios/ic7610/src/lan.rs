//! Virtual cable for the stock IC-7610 Main Ethernet stack, ported from the
//! IC-9700's `ic9700::lan` bridge (`radios/ic9700/src/lan.rs`) to this
//! radio. Ethernet/DHCP/ARP terminate on an isolated documentation subnet;
//! UDP payloads use the host's existing guest socket transport. No firmware
//! bytes, hooks or protocol server live here: Main's own native UDP server
//! (notes/ic7610-reference/interfaces-lan.md) does login, capability and
//! stream-grant negotiation and decides for itself when to open its AF
//! gate. This bridge only carries bytes, the same way a real Ethernet
//! cable would. The emulator has no RF path, so TX is not policed here
//! (matching the IC-9700 bridge since the removal of its TX gate,
//! 21 Dec 2026); only structurally malformed frames are dropped.
//!
//! Wire shapes below (the three fixed UDP ports, the outer transport
//! envelope, the login/capability/stream selector bytes, the CI-V framing
//! marker) are the documented, shared Icom LAN protocol
//! (notes/ic7610-reference/interfaces-lan.md, itself independent of
//! icom-emu) already proven out for this radio family by
//! `crates/rsba1` (MIT-derived from kappanhang, Copyright (c) 2020
//! Norbert Varga HA2NON, Akos Marton ES1AKOS) and by the IC-9700 bridge
//! this file ports. Nothing here reads icom-emu source.
use hv_core::{
    bytering::ByteRing,
    udpframe::{self, Header},
};

/// Control, serial (CI-V) and audio, in that order - the native producer's
/// configured defaults (interfaces-lan.md "Configuration and ownership").
pub const PORTS: [u16; 3] = [50001, 50002, 50003];
pub const GUEST: [u8; 4] = [192, 0, 2, 2];
pub const GATEWAY: [u8; 4] = [192, 0, 2, 1];
const MAC: [u8; 6] = [2, 0, 0, 0, 0, 2];
pub const CABLE_MAC: [u8; 6] = MAC;

/// How often (in `bind()` calls) an already-requested fixed port gets its
/// BIND re-sent - the same startup-race/later-loss cushion as the IC-9700
/// bridge (see its own `REBIND_TICKS` for the measured race).
const REBIND_TICKS: u32 = 1000;

pub struct Cable {
    mac: [u8; 6],
    ports: [u16; 8],
    bound: usize,
    rebind_tick: u32,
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
            rebind_tick: 0,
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
    /// Fixed native-server listeners, then bounded ephemeral sockets
    /// (DNS/NTP). Enqueue binds ahead of their first send; a bind the host
    /// could not satisfy is retried periodically (see `ic9700::lan::Cable::
    /// bind`, whose comment records the startup race this guards against).
    pub fn bind<const N: usize>(&mut self, out: &ByteRing<N>) {
        self.rebind_tick = self.rebind_tick.wrapping_add(1);
        let nudge = self.rebind_tick % REBIND_TICKS == 0;
        for port in PORTS {
            if self.ports[..self.bound].contains(&port) {
                if nudge {
                    self.push_bind(out, port);
                }
                continue;
            }
            if !self.bind_one(out, port) {
                break;
            }
        }
    }
    fn push_bind<const N: usize>(&self, out: &ByteRing<N>, port: u16) -> bool {
        if out.free() < udpframe::HEADER {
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
        true
    }
    fn bind_one<const N: usize>(&mut self, out: &ByteRing<N>, port: u16) -> bool {
        if self.ports[..self.bound].contains(&port) {
            return true;
        }
        if port == 0 || hv_core::guestnet::reserved(port) || self.bound == self.ports.len() {
            return false;
        }
        if !self.push_bind(out, port) {
            return false;
        }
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
        // Never expose other guest services or accept traffic this bridge
        // did not ask the host to route. DNS/NTP are the only outbound
        // ancillary services besides the three fixed ports.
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
    /// a structurally well-formed record enters the firmware; whether its
    /// login/capability/stream-grant contents are accepted, and whether the
    /// receive AF gate then opens, is entirely the native server's own
    /// decision (notes/ic7610-reference/interfaces-lan.md).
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

/// Structural shielding only, for bytes about to enter the firmware's own
/// parser - never a selector/content policy, and in particular never a
/// TX/RX distinction: this emulator has no RF path, so (as for the IC-9700
/// bridge since the removal of its TX gate, 21 Dec 2026) nothing here
/// decides what the native server may do with a well-formed record. Shapes
/// are the documented outer transport envelope (interfaces-lan.md
/// "Transport envelope and session establishment"), the login/capability/
/// stream-grant record lengths and class/selector bytes it documents, and
/// the CI-V 0xfe..0xfd framing `crates/rsba1` already validates for this
/// same wire protocol.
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
    // Audio and serial (CI-V): no framing marker this bridge should parse,
    // and no TX/RX distinction to police; only the outer envelope above
    // shields the parser. This used to pattern-match the exact bytes of
    // one specific "open" marker and a specific FE..FD CI-V framing shape
    // (22 bytes, b[16..19] == [0xc0, 1, 0], b[21] in {0, 4, 5}) - found
    // empirically against our own probe, not against the firmware's own
    // accept test. The firmware's real data-put acceptor
    // (notes/ic7610-reference/interfaces-lan.md "per-stream open
    // handshake": wire 0x10=0xc0, wire 0x11=0x05 for the open marker; the
    // 0xc1-prefixed multi-FE..FD-frame shape is its own separate case) is
    // the only thing that should decide whether a CI-V/audio data record
    // is valid - a second, narrower gate in front of it can only reject
    // real traffic the firmware would have accepted, exactly as the
    // IC-9700 bridge's tail[49]/b[113] TX guard once did for RX from a
    // real external client. Removed rather than widened: there is no
    // byte in a type-0 CI-V/audio record this bridge needs to understand
    // to move it.
    if port == 1 || port == 2 {
        return Some((b.len(), false));
    }
    if port == 0 {
        let ok = matches!(b.len(), 64 | 128 | 144)
            && b[20] == 1
            && b[16..20] == ((b.len() - 16) as u32).to_be_bytes()
            && matches!((b.len(), b[21]), (64, 1 | 2 | 4 | 5) | (128, 0) | (144, 3));
        return ok.then_some((b.len(), false));
    }
    None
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
    fn well_formed_frames_pass_unchanged_and_malformed_are_dropped() {
        // CI-V and audio (ports 1, 2): the outer transport envelope is the
        // only thing this bridge validates - whether a type-0 record's own
        // content (a complete FE..FD CI-V frame, a fragment of one, the
        // 0xc0/0x05 open marker, a raw audio payload) is something the
        // firmware's own data-put acceptor wants is entirely its call, not
        // this bridge's. See receive_only's comment for why a narrower
        // gate here was a bug, not a feature, once tested against a real
        // client other than our own probe.
        for frame in [
            &[0xfe, 0xfe, 0x98, 0xe0, 3, 0xfd][..], // read operating mode
            &[0xfe, 0xfe, 0x98, 0xe0, 0x29, 1, 3, 0xfd][..],
            &[0xfe, 0xfe, 0x98, 0xe0, 0x1c][..],       // a fragment - still just bytes to us
        ] {
            let mut b = serial(frame);
            let original = b.clone();
            assert_eq!(receive_only(1, &mut b), Some((b.len(), false)));
            assert_eq!(b, original, "frame reached the firmware modified");
        }
        for body in [
            &[0xc0, 0x05][..],      // the documented open marker (interfaces-lan.md)
            &[0xc0, 1, 0, 0][..],   // our own former probe's exact shape - still just bytes
        ] {
            let mut b = rs(0, body);
            let original = b.clone();
            assert_eq!(receive_only(1, &mut b), Some((b.len(), false)));
            assert_eq!(b, original, "frame reached the firmware modified");
        }
        // Audio has no framing marker to validate; the envelope alone gates it.
        let mut audio = rs(0, &[0; 24]);
        assert_eq!(receive_only(2, &mut audio), Some((audio.len(), false)));
        // A stream-grant request (selector 3, 144 bytes total) is accepted,
        // whatever it asks for: that decision belongs to the native server.
        let mut stream = rs(0, &[0; 128]);
        stream[16..20].copy_from_slice(&128u32.to_be_bytes());
        stream[20] = 1;
        stream[21] = 3;
        assert_eq!(receive_only(0, &mut stream), Some((144, false)));
        // A login request (selector 0, 128 bytes total).
        let mut login = rs(0, &[0; 112]);
        login[16..20].copy_from_slice(&112u32.to_be_bytes());
        login[20] = 1;
        login[21] = 0;
        assert_eq!(receive_only(0, &mut login), Some((128, false)));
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
        discover[28..34].copy_from_slice(&[2, 0, 0, 0, 0, 5]);
        discover[236..].copy_from_slice(&[99, 130, 83, 99, 53, 1, 1, 255]);
        let n = udp(
            &mut f,
            [255; 6],
            [2, 0, 0, 0, 0, 5],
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
        discover[242] = 3;
        let n = udp(
            &mut f,
            [255; 6],
            [2, 0, 0, 0, 0, 5],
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
            [2, 0, 0, 0, 0, 5],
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
        let b = rs(4, &[]);
        let n = udp(
            &mut f,
            MAC,
            [2, 0, 0, 0, 0, 5],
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
        f[..60].fill(0);
        f[6..12].copy_from_slice(&[2, 0, 0, 0, 0, 5]);
        f[12..22].copy_from_slice(&[8, 6, 0, 1, 8, 0, 6, 4, 0, 1]);
        f[22..28].copy_from_slice(&[2, 0, 0, 0, 0, 5]);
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
    /// The non-silent-audio record shape `crates/rsba1::Server::
    /// write_audio` emits (interfaces-lan.md "Receive audio and serial
    /// data"): a structurally well-formed, non-empty audio datagram
    /// reaches the host side unchanged, proving the bridge neither
    /// silences nor mangles a real receive-audio fragment once the
    /// native server decides to send one.
    #[test]
    fn non_silent_audio_record_reaches_the_host_unchanged() {
        let ring = ByteRing::<16384>::new();
        let mut c = Cable::new();
        c.bind(&ring);
        let mut sink = [0; 4096];
        ring.pop(&mut sink); // discard the three startup binds
        let mut f = [0; 1518];
        let mut r = [0; 1518];
        // A 48 kHz mono PCM16 fragment: 16-byte envelope + 8-byte audio
        // header + a clearly non-silent tone (interfaces-lan.md's audio
        // wire table: offset 0x10 first-fragment marker, 0x16..17 sample
        // byte count, 0x18.. encoded samples).
        let samples = 32;
        let mut body = std::vec![0u8; 8 + samples * 2];
        body[0] = 0x81;
        body[1] = 0x06; // 48 kHz, PCM16 mono (interfaces-lan.md codec/rate map)
        body[6..8].copy_from_slice(&((samples * 2) as u16).to_be_bytes());
        for (i, pair) in body[8..].chunks_exact_mut(2).enumerate() {
            let sample = (i as i16 + 1) * 1000; // never zero: never silent
            pair.copy_from_slice(&sample.to_le_bytes());
        }
        let audio = rs(0, &body);
        let n = udp(
            &mut f,
            MAC,
            [2, 0, 0, 0, 0, 5],
            GUEST,
            [203, 0, 113, 40],
            PORTS[2],
            41002,
            &audio,
        );
        assert_eq!(c.from_guest(&f[..n], &ring, &mut r), 0);
        let count = ring.pop(&mut sink);
        let h = Header::decode(&sink).unwrap();
        assert_eq!(h.port, PORTS[2]);
        assert_eq!(h.peer, [203, 0, 113, 40]);
        let delivered = &sink[udpframe::HEADER..count];
        assert_eq!(delivered, &audio[..]);
        let pcm = &delivered[16 + 8..];
        assert!(
            pcm.chunks_exact(2)
                .any(|b| i16::from_le_bytes([b[0], b[1]]) != 0),
            "a real receive-audio fragment must not arrive silenced"
        );
    }
}
