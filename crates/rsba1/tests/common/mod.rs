//! Packet constructors reproduce kappanhang's builders, independently of
//! the server's encoder. Dummy credentials only; no network or firmware.
#![allow(dead_code)] // shared by several test binaries, each using a part of it
use rsba1::{CONTROL, Config, Datagram, Peer, SERIAL, Server};

pub const USER: [u8; 16] = [0x5c, 0x22, 0x55, 0x5c, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0];
pub const PASS: [u8; 16] = [0x28, 0x2b, 0x5c, 0x44, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0];
pub const READ: &[u8] = &[0xfe, 0xfe, 0x94, 0xe0, 3, 0xfd];
pub const ANSWER: &[u8] = &[0xfe, 0xfe, 0xe0, 0x94, 3, 0, 0, 0x10, 0x14, 0, 0xfd];
pub fn seq(b: &[u8]) -> u16 {
    u16::from_le_bytes(b[6..8].try_into().unwrap())
}
pub fn packet(n: usize, kind: u16, outer: u16, local: u32, remote: u32) -> Vec<u8> {
    let mut b = vec![0; n];
    b[..4].copy_from_slice(&(n as u32).to_le_bytes());
    b[4..6].copy_from_slice(&kind.to_le_bytes());
    b[6..8].copy_from_slice(&outer.to_le_bytes());
    b[8..12].copy_from_slice(&local.to_be_bytes());
    b[12..16].copy_from_slice(&remote.to_be_bytes());
    b
}
pub struct Client {
    pub peer: Peer,
    pub sid: [u32; 2],
    pub remote: [u32; 2],
    pub outer: [u16; 2],
    pub inner: u16,
    pub token: [u8; 6],
    pub id: [u8; 16],
    pub serial_inner: u16,
    pub name: [u8; 7],
    pub capabilities: Vec<u8>,
}
impl Client {
    pub fn new(last: u8, interface: u8) -> Self {
        Self {
            peer: Peer {
                address: [192, 168, 1, last],
                port: CONTROL,
                interface,
            },
            sid: [
                (last as u32) << 16 | CONTROL as u32,
                (last as u32) << 16 | SERIAL as u32,
            ],
            remote: [0; 2],
            outer: [1; 2],
            inner: 0,
            token: [0; 6],
            id: [0; 16],
            serial_inner: 0,
            name: *b"IC-7300",
            capabilities: Vec::new(),
        }
    }
    pub fn peer(&self, k: usize) -> Peer {
        Peer {
            port: if k == 0 { CONTROL } else { SERIAL },
            ..self.peer
        }
    }
    pub fn send(&self, s: &mut Server, k: usize, b: &[u8], now: u64) {
        s.receive(now, if k == 0 { CONTROL } else { SERIAL }, self.peer(k), b);
    }
    pub fn base(&self, k: usize, n: usize, kind: u16, outer: u16) -> Vec<u8> {
        packet(n, kind, outer, self.sid[k], self.remote[k])
    }
    pub fn handshake(&mut self, s: &mut Server, k: usize, now: u64) {
        let p = packet(16, 3, 0, self.sid[k], 0);
        self.send(s, k, &p, now);
        self.send(s, k, &p, now);
        let replies = take(s);
        assert_eq!(replies.len(), 2);
        assert_eq!(replies[0].data(), replies[1].data());
        assert_eq!(&replies[0].data()[..8], &[16, 0, 0, 0, 4, 0, 0, 0]);
        assert_eq!(replies[0].peer, self.peer(k));
        self.remote[k] = u32::from_be_bytes(replies[0].data()[8..12].try_into().unwrap());
        let p = self.base(k, 16, 6, 1);
        self.send(s, k, &p, now);
        self.send(s, k, &p, now);
        let replies = take(s);
        assert_eq!(replies.len(), 2);
        assert_eq!(&replies[0].data()[..8], &[16, 0, 0, 0, 6, 0, 1, 0]);
    }
    pub fn control(&mut self, n: usize, op: u8) -> Vec<u8> {
        let mut p = self.base(0, n, 0, self.outer[0]);
        self.outer[0] = self.outer[0].wrapping_add(1);
        p[16..20].copy_from_slice(&((n - 16) as u32).to_be_bytes());
        p[20] = 1;
        p[21] = op;
        p[23..25].copy_from_slice(&self.inner.to_le_bytes());
        self.inner = self.inner.wrapping_add(1);
        p[26..32].copy_from_slice(&self.token);
        p
    }
    pub fn login(&mut self) -> Vec<u8> {
        let mut p = self.control(128, 0);
        p[26..28].copy_from_slice(&[0x12, 0x34]);
        p[64..80].copy_from_slice(&USER);
        p[80..96].copy_from_slice(&PASS);
        p[96..103].copy_from_slice(b"icom-pc");
        p
    }
    pub fn authenticate(&mut self, s: &mut Server, now: u64) {
        self.handshake(s, 0, now);
        let p = self.login();
        self.send(s, 0, &p, now);
        let replies = take(s);
        assert_eq!(replies.len(), 1);
        let r = replies[0].data();
        assert_eq!(&r[..8], &[96, 0, 0, 0, 0, 0, 1, 0]);
        assert_ne!(&r[48..52], &[0xff, 0xff, 0xff, 0xfe]);
        assert_eq!(&r[26..28], &[0x12, 0x34]);
        self.token.copy_from_slice(&r[26..32]);
        let p = self.control(64, 2);
        self.send(s, 0, &p, now);
        let replies = take(s);
        let cap = replies.iter().find(|d| d.data().len() == 168).unwrap();
        self.id.copy_from_slice(&cap.data()[66..82]);
        self.capabilities = cap.data().to_vec();
        let p = self.control(64, 5);
        self.send(s, 0, &p, now);
        let replies = take(s);
        assert_eq!(replies.len(), 1);
        assert_eq!(replies[0].data()[21], 5);
    }
    pub fn grant(&mut self, s: &mut Server, now: u64) {
        let mut p = self.control(144, 3);
        p[32..48].copy_from_slice(&self.id);
        p[64..70].copy_from_slice(b"IC-705"); // kappanhang hard-codes this name
        p[96..112].copy_from_slice(&USER);
        p[112..116].copy_from_slice(&[1, 0, 4, 4]); // RX only; no TX capability.
        p[116..120].copy_from_slice(&48000u32.to_be_bytes());
        p[120..124].copy_from_slice(&48000u32.to_be_bytes());
        p[124..128].copy_from_slice(&(SERIAL as u32).to_be_bytes());
        p[128..132].copy_from_slice(&50003u32.to_be_bytes());
        p[134..136].copy_from_slice(&300u16.to_be_bytes());
        self.send(s, 0, &p, now);
        let r = take(s);
        assert_eq!(r.len(), 1);
        assert_eq!(r[0].data().len(), 144);
        assert_eq!(r[0].data()[96], 1);
        assert_eq!(&r[0].data()[64..71], &self.name);
    }
    pub fn serial(&mut self, open: Option<bool>, civ: &[u8]) -> Vec<u8> {
        let n = if open.is_some() { 22 } else { 21 + civ.len() };
        let mut p = self.base(1, n, 0, self.outer[1]);
        self.outer[1] = self.outer[1].wrapping_add(1);
        p[16] = if open.is_some() { 0xc0 } else { 0xc1 };
        p[17] = (n - 21) as u8;
        p[19..21].copy_from_slice(&self.serial_inner.to_be_bytes());
        self.serial_inner = self.serial_inner.wrapping_add(1);
        if let Some(open) = open {
            p[21] = if open { 5 } else { 0 };
        } else {
            p[21..].copy_from_slice(civ);
        }
        p
    }
    pub fn start(&mut self, s: &mut Server, now: u64) {
        self.authenticate(s, now);
        self.grant(s, now);
        self.handshake(s, 1, now);
        let p = self.serial(Some(true), &[]);
        self.send(s, 1, &p, now);
        assert!(s.serial_open());
    }
}
pub fn take(s: &mut Server) -> Vec<Datagram> {
    std::iter::from_fn(|| s.datagram()).collect()
}
pub fn server() -> Server {
    Server::new(Config::new("user", "pass", 0x13572468).unwrap())
}
pub fn civ(s: &mut Server) -> Vec<u8> {
    let mut b = [0; 234];
    let n = s.read_civ(&mut b);
    b[..n].to_vec()
}
