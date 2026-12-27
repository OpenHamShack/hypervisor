//! A WPA2-PSK supplicant on the host, for firmware that has none of its
//! own. The CYW43436's firmware derives the key and runs the 4-way
//! handshake itself (`bsscfg:sup_wpa`, station.rs); the Pi 400's CYW43456
//! firmware (7.84.17.1, Raspberry Pi's brcmfmac43456-sdio.bin) answers
//! that variable with BCME_UNSUPPORTED and lists no "idsup" in its
//! capabilities (board, 14 Nov), so here the host does what that firmware
//! would: derive the PMK from the passphrase, answer the access point's
//! EAPOL-Key frames, and install the pairwise and group keys it gets.
//!
//! What is implemented is the one case the console needs - WPA2 personal,
//! CCMP pairwise and group, HMAC-SHA1 MICs (key descriptor version 2) - from
//! public specifications: IEEE 802.11-2020 12.7 (PRF, the 4-way and group
//! key handshakes, the EAPOL-Key frame and its KDEs), RFC 8018 (PBKDF2),
//! RFC 2104 (HMAC), FIPS 180-4 (SHA-1), FIPS 197 (AES) and RFC 3394 (key
//! wrap). The firmware's own side - the "wpaie" variable for the RSN
//! element it sends at association, and "wsec_key" for installing a key -
//! is laid out as 9front's ether4330.c (MIT) uses it; LICENSES/wifi-9front.txt.
//!
//! Not constant time: the secrets here are the PMK and the KCK/KEK, and an
//! attacker would have to time this host's handling of frames over the
//! air, which the radio's own latency swamps. This is not an audited
//! library, and an access point that offers only TKIP, SAE (WPA3) or
//! management frame protection as required is not joined.
use alloc::vec::Vec;

/// The RSN element this station sends: version 1, CCMP group cipher,
/// one pairwise suite (CCMP), one AKM (PSK), no capabilities. Message 2
/// must carry exactly what association sent.
pub const RSN_IE: [u8; 22] = [
    0x30, 20, 1, 0, 0x00, 0x0f, 0xac, 4, 1, 0, 0x00, 0x0f, 0xac, 4, 1, 0, 0x00, 0x0f, 0xac, 2, 0, 0,
];
const ETHERTYPE_EAPOL: u16 = 0x888e;
// Key information bits (802.11-2020 Figure 12-33).
const VERSION_2: u16 = 2;
const PAIRWISE: u16 = 1 << 3;
const INSTALL: u16 = 1 << 6;
const ACK: u16 = 1 << 7;
const MIC: u16 = 1 << 8;
const SECURE: u16 = 1 << 9;
const ENCRYPTED: u16 = 1 << 12;
/// Offsets in the EAPOL frame, after the 14-byte Ethernet header.
const E_INFO: usize = 5;
const E_REPLAY: usize = 9;
const E_NONCE: usize = 17;
const E_MIC: usize = 81;
const E_DATA_LEN: usize = 97;
const E_DATA: usize = 99;

/// A key for the firmware (the "wsec_key" variable).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Key {
    pub pairwise: bool,
    pub index: u32,
    pub key: [u8; 16],
}
impl Key {
    /// wl_wsec_key as the firmware takes it: index, length, 32 bytes of
    /// key, padding to 112, algorithm 4 (AES-CCM), flags (2 = primary, for
    /// a group key), then the receive IV fields left zero and, for the
    /// pairwise key, the peer's address at 156. 164 bytes.
    pub fn encode(&self, peer: [u8; 6]) -> [u8; 164] {
        let mut b = [0; 164];
        b[0..4].copy_from_slice(&self.index.to_le_bytes());
        b[4..8].copy_from_slice(&16u32.to_le_bytes());
        b[8..24].copy_from_slice(&self.key);
        b[112..116].copy_from_slice(&4u32.to_le_bytes());
        if self.pairwise {
            b[156..162].copy_from_slice(&peer);
        } else {
            b[116..120].copy_from_slice(&2u32.to_le_bytes());
        }
        b
    }
}

/// What a received EAPOL frame asks of the station.
#[derive(Debug, Default)]
pub struct Reply {
    /// An Ethernet frame to send to the access point, before any key below
    /// is installed (message 4 must go out unencrypted under the old keys).
    pub frame: Option<Vec<u8>>,
    pub keys: Vec<Key>,
    /// The 4-way handshake finished: the link may carry data.
    pub done: bool,
}

pub struct Supplicant {
    pmk: [u8; 32],
    mac: [u8; 6],
    seed: [u8; 32],
    counter: u64,
    /// The handshake in progress: the last message 1's ANonce and sender,
    /// our SNonce for it, and the PTK both give - temporary until a message
    /// 3 proves the access point holds it too (802.11-2020 12.7.6.2, the
    /// TPTK). Until then the keys in use stay as they are, so a message 1
    /// (which carries no MIC, and so may come from anyone) cannot break a
    /// working link's next group rekey.
    anonce: [u8; 32],
    snonce: [u8; 32],
    hs_ap: [u8; 6],
    tptk: Option<[u8; 48]>,
    /// The PTK in use, and the ANonce it came from: a retransmitted
    /// message 3 for it is answered again without installing anything.
    ptk: Option<[u8; 48]>,
    ptk_anonce: [u8; 32],
    /// The group key last installed: the same key again is acknowledged
    /// but not reinstalled, which would reset its receive counter.
    gtk: Option<Key>,
    /// The highest replay counter of a frame whose MIC was good, this
    /// association. Only MIC-checked frames move it (12.7.2): message 1
    /// has no MIC, so a forged one must not be able to raise it and lock
    /// the real access point out.
    replay: Option<u64>,
    pub ap: [u8; 6],
    /// The last refused frame's reason, for the log.
    pub last_refusal: &'static str,
    /// The last EAPOL-Key frame received, for the log.
    pub last: Seen,
}
/// One received EAPOL-Key frame as the log shows it: which message it
/// looked like, its key information bits, its replay counter and the
/// station's own counter when it arrived (None: none yet this association).
#[derive(Clone, Copy, Debug, Default)]
pub struct Seen {
    pub msg: &'static str,
    pub info: u16,
    pub replay: u64,
    pub ours: Option<u64>,
}
impl Supplicant {
    /// `seed` must be secret and random: the nonces come from it.
    pub fn new(mac: [u8; 6], seed: [u8; 32]) -> Self {
        Self {
            pmk: [0; 32],
            mac,
            seed,
            counter: 0,
            anonce: [0; 32],
            snonce: [0; 32],
            hs_ap: [0; 6],
            tptk: None,
            ptk: None,
            ptk_anonce: [0; 32],
            gtk: None,
            replay: None,
            ap: [0; 6],
            last_refusal: "",
            last: Seen::default(),
        }
    }
    /// A join: the PMK is derived here, once per join (4096 HMAC-SHA1
    /// rounds twice), and the last association's state forgotten.
    pub fn start(&mut self, ssid: &[u8], passphrase: &[u8]) {
        self.pmk = pmk(passphrase, ssid);
        self.associated();
    }
    /// A new association, whether ours or one the firmware made by itself
    /// (a roam, even back to the same access point): the access point
    /// starts a new 4-way handshake, and its replay counter for this
    /// association owes nothing to the last one's. On the Pi 400 the
    /// firmware re-associated every few minutes without being asked; the
    /// AP's new message 1 then came with a counter at or below the old
    /// association's, was refused as a replay four times, and the AP
    /// deauthenticated the console (reason 2) 35 s later - every time.
    pub fn associated(&mut self) {
        self.tptk = None;
        self.ptk = None;
        self.gtk = None;
        self.replay = None;
    }
    pub fn is_eapol(frame: &[u8]) -> bool {
        frame.len() >= 14 && u16::from_be_bytes([frame[12], frame[13]]) == ETHERTYPE_EAPOL
    }
    /// One received EAPOL frame (with its Ethernet header). A frame that
    /// is not for this handshake, fails its MIC or replays an old counter
    /// is dropped with an empty reply; `last_refusal` says why.
    pub fn receive(&mut self, frame: &[u8]) -> Reply {
        match self.handle(frame) {
            Ok(r) => r,
            Err(e) => {
                self.last_refusal = e;
                Reply::default()
            }
        }
    }
    fn handle(&mut self, frame: &[u8]) -> Result<Reply, &'static str> {
        let e = frame.get(14..).ok_or("short frame")?;
        if e.len() < E_DATA || e[1] != 3 || e[4] != 2 {
            return Err("not an RSN EAPOL-Key frame");
        }
        let body = u16::from_be_bytes([e[2], e[3]]) as usize;
        let e = e.get(..4 + body).ok_or("EAPOL body longer than the frame")?;
        let info = u16::from_be_bytes([e[E_INFO], e[E_INFO + 1]]);
        if info & 7 != VERSION_2 {
            return Err("key descriptor version is not 2 (HMAC-SHA1, AES key wrap)");
        }
        let replay = u64::from_be_bytes(e[E_REPLAY..E_REPLAY + 8].try_into().unwrap());
        let data_len = u16::from_be_bytes([e[E_DATA_LEN], e[E_DATA_LEN + 1]]) as usize;
        let data = e.get(E_DATA..E_DATA + data_len).ok_or("key data past the frame")?;
        let msg = match (info & PAIRWISE != 0, info & MIC != 0) {
            (true, false) => "msg 1",
            (true, true) => "msg 3",
            (false, _) => "group msg 1",
        };
        self.last = Seen { msg, info, replay, ours: self.replay };
        if info & ACK == 0 {
            return Err("not from the authenticator");
        }
        if self.replay.is_some_and(|r| replay <= r) {
            return Err("replayed counter");
        }
        let ap: [u8; 6] = frame[6..12].try_into().unwrap();
        if info & PAIRWISE != 0 && info & MIC == 0 {
            // Message 1. The same ANonce from the same AP again is a
            // retransmission (our message 2 was lost): answered with the
            // same SNonce, so a message 3 for either copy verifies. Any
            // other is a new handshake - the first, or a PTK rekey.
            let anonce: [u8; 32] = e[E_NONCE..E_NONCE + 32].try_into().unwrap();
            if self.tptk.is_none() || anonce != self.anonce || ap != self.hs_ap {
                self.anonce = anonce;
                self.hs_ap = ap;
                self.counter += 1;
                let mut b = [0u8; 14];
                b[..6].copy_from_slice(&self.mac);
                b[6..14].copy_from_slice(&self.counter.to_be_bytes());
                prf(&self.seed, b"Init Counter", &b, &mut self.snonce);
                self.tptk = Some(self.derive(ap));
            }
            let tptk = self.tptk.unwrap();
            let reply = self.eapol(ap, e[0], PAIRWISE | MIC, replay, &self.snonce.clone(), &RSN_IE, &tptk);
            return Ok(Reply { frame: Some(reply), ..Reply::default() });
        }
        let nonce: [u8; 32] = e[E_NONCE..E_NONCE + 32].try_into().unwrap();
        // Which PTK checks the MIC: message 3 of the handshake in progress
        // uses its TPTK; a message 3 repeating the one already completed
        // (our message 4 was lost) and every group message use the PTK in
        // use.
        let (key, from, fresh) = match self.tptk {
            Some(t) if info & PAIRWISE != 0 && nonce == self.anonce => (t, self.hs_ap, true),
            _ if info & PAIRWISE != 0 && self.ptk.is_some() && nonce == self.ptk_anonce => (self.ptk.unwrap(), self.ap, false),
            _ if info & PAIRWISE != 0 => return Err("message 3 with an ANonce from no message 1"),
            _ => (self.ptk.ok_or("no PTK yet")?, self.ap, false),
        };
        if ap != from {
            return Err("from another access point");
        }
        let mut copy = e.to_vec();
        copy[E_MIC..E_MIC + 16].fill(0);
        if !equal(&hmac_sha1(&key[..16], &copy)[..16], &e[E_MIC..E_MIC + 16]) {
            return Err("MIC does not match");
        }
        self.replay = Some(replay);
        if info & ENCRYPTED == 0 {
            return Err("key data not encrypted");
        }
        let plain = unwrap(key[16..32].try_into().unwrap(), data).ok_or("key data does not unwrap")?;
        let gtk = gtk(&plain).ok_or("no GTK in the key data")?;
        // A key already installed is not installed again (802.11-2020
        // 12.7.6.4 and 12.7.7.2: reinstalling resets its packet number,
        // which is what made replays possible on other supplicants).
        let new_gtk = self.gtk.as_ref() != Some(&gtk);
        if info & PAIRWISE != 0 {
            // Message 3. Its RSN element is the AP's own (checked only for
            // presence; a downgrade would also change the MIC key's inputs).
            if info & INSTALL == 0 {
                return Err("message 3 without install");
            }
            // Message 4 goes out under the keys in use, then the new ones
            // are installed (station.rs waits for it to leave).
            let reply = self.eapol(ap, e[0], PAIRWISE | MIC | SECURE, replay, &[0; 32], &[], &key);
            if !fresh {
                return Ok(Reply { frame: Some(reply), ..Reply::default() });
            }
            self.ptk = Some(key);
            self.ptk_anonce = self.anonce;
            self.tptk = None;
            self.ap = ap;
            let mut tk = [0; 16];
            tk.copy_from_slice(&key[32..48]);
            let mut keys = alloc::vec![Key { pairwise: true, index: 0, key: tk }];
            if new_gtk {
                keys.push(gtk.clone());
                self.gtk = Some(gtk);
            }
            return Ok(Reply { frame: Some(reply), keys, done: true });
        }
        // Group key message 1: a new GTK, answered with message 2.
        let reply = self.eapol(ap, e[0], MIC | SECURE, replay, &[0; 32], &[], &key);
        let mut keys = Vec::new();
        if new_gtk {
            keys.push(gtk.clone());
            self.gtk = Some(gtk);
        }
        Ok(Reply { frame: Some(reply), keys, done: false })
    }
    fn derive(&self, ap: [u8; 6]) -> [u8; 48] {
        let mut b = [0u8; 76];
        let (lo, hi) = if ap < self.mac { (ap, self.mac) } else { (self.mac, ap) };
        b[..6].copy_from_slice(&lo);
        b[6..12].copy_from_slice(&hi);
        let (lo, hi) = if self.anonce < self.snonce { (self.anonce, self.snonce) } else { (self.snonce, self.anonce) };
        b[12..44].copy_from_slice(&lo);
        b[44..76].copy_from_slice(&hi);
        let mut ptk = [0; 48];
        prf(&self.pmk, b"Pairwise key expansion", &b, &mut ptk);
        ptk
    }
    /// An EAPOL-Key frame from this station, its MIC computed with the KCK.
    fn eapol(&self, to: [u8; 6], version: u8, info: u16, replay: u64, nonce: &[u8; 32], data: &[u8], ptk: &[u8; 48]) -> Vec<u8> {
        let mut f = Vec::with_capacity(14 + E_DATA + data.len());
        f.extend_from_slice(&to);
        f.extend_from_slice(&self.mac);
        f.extend_from_slice(&ETHERTYPE_EAPOL.to_be_bytes());
        let mut e = alloc::vec![0u8; E_DATA + data.len()];
        e[0] = version;
        e[1] = 3;
        e[2..4].copy_from_slice(&((E_DATA - 4 + data.len()) as u16).to_be_bytes());
        e[4] = 2;
        e[E_INFO..E_INFO + 2].copy_from_slice(&(info | VERSION_2).to_be_bytes());
        e[E_REPLAY..E_REPLAY + 8].copy_from_slice(&replay.to_be_bytes());
        e[E_NONCE..E_NONCE + 32].copy_from_slice(nonce);
        e[E_DATA_LEN..E_DATA_LEN + 2].copy_from_slice(&(data.len() as u16).to_be_bytes());
        e[E_DATA..].copy_from_slice(data);
        let mic = hmac_sha1(&ptk[..16], &e);
        e[E_MIC..E_MIC + 16].copy_from_slice(&mic[..16]);
        f.extend_from_slice(&e);
        f
    }
}

/// The GTK KDE in decrypted key data: dd, length, 00-0f-ac, type 1, then
/// the key ID (bits 0-1) and a reserved byte before the key.
fn gtk(mut data: &[u8]) -> Option<Key> {
    while data.len() >= 2 {
        let (kind, len) = (data[0], data[1] as usize);
        let body = data.get(2..2 + len)?;
        if kind == 0xdd && len >= 6 + 16 && body[..4] == [0x00, 0x0f, 0xac, 1] {
            let mut key = [0; 16];
            key.copy_from_slice(&body[6..22]);
            return Some(Key { pairwise: false, index: (body[4] & 3) as u32, key });
        }
        // A bare 0xdd ends the data: the padding RFC 3394 needs.
        if kind == 0xdd && len == 0 {
            return None;
        }
        data = &data[2 + len..];
    }
    None
}

fn equal(a: &[u8], b: &[u8]) -> bool {
    a.len() == b.len() && a.iter().zip(b).fold(0, |d, (x, y)| d | (x ^ y)) == 0
}

pub fn pmk(passphrase: &[u8], ssid: &[u8]) -> [u8; 32] {
    let mut out = [0; 32];
    for (block, chunk) in out.chunks_mut(20).enumerate() {
        let mut salt = ssid.to_vec();
        salt.extend_from_slice(&(block as u32 + 1).to_be_bytes());
        let mut u = hmac_sha1(passphrase, &salt);
        let mut t = u;
        for _ in 1..4096 {
            u = hmac_sha1(passphrase, &u);
            for (t, u) in t.iter_mut().zip(u) {
                *t ^= u;
            }
        }
        chunk.copy_from_slice(&t[..chunk.len()]);
    }
    out
}

/// 802.11's PRF: HMAC-SHA1(K, A || 0 || B || i) for i = 0, 1, ...
pub fn prf(key: &[u8], label: &[u8], data: &[u8], out: &mut [u8]) {
    let mut m = label.to_vec();
    m.push(0);
    m.extend_from_slice(data);
    m.push(0);
    for (i, chunk) in out.chunks_mut(20).enumerate() {
        *m.last_mut().unwrap() = i as u8;
        chunk.copy_from_slice(&hmac_sha1(key, &m)[..chunk.len()]);
    }
}

pub fn hmac_sha1(key: &[u8], data: &[u8]) -> [u8; 20] {
    let mut k = [0u8; 64];
    if key.len() > 64 {
        k[..20].copy_from_slice(&sha1(key));
    } else {
        k[..key.len()].copy_from_slice(key);
    }
    let mut inner = Vec::with_capacity(64 + data.len());
    inner.extend(k.iter().map(|b| b ^ 0x36));
    inner.extend_from_slice(data);
    let mut outer = [0u8; 84];
    for (o, b) in outer.iter_mut().zip(k) {
        *o = b ^ 0x5c;
    }
    outer[64..].copy_from_slice(&sha1(&inner));
    sha1(&outer)
}

pub fn sha1(data: &[u8]) -> [u8; 20] {
    let mut h: [u32; 5] = [0x67452301, 0xefcdab89, 0x98badcfe, 0x10325476, 0xc3d2e1f0];
    let mut m = data.to_vec();
    m.push(0x80);
    while m.len() % 64 != 56 {
        m.push(0);
    }
    m.extend_from_slice(&((data.len() as u64) * 8).to_be_bytes());
    for block in m.chunks(64) {
        let mut w = [0u32; 80];
        for i in 0..16 {
            w[i] = u32::from_be_bytes(block[i * 4..i * 4 + 4].try_into().unwrap());
        }
        for i in 16..80 {
            w[i] = (w[i - 3] ^ w[i - 8] ^ w[i - 14] ^ w[i - 16]).rotate_left(1);
        }
        let [mut a, mut b, mut c, mut d, mut e] = h;
        for (i, w) in w.iter().enumerate() {
            let (f, k) = match i {
                0..20 => ((b & c) | (!b & d), 0x5a827999),
                20..40 => (b ^ c ^ d, 0x6ed9eba1),
                40..60 => ((b & c) | (b & d) | (c & d), 0x8f1bbcdc),
                _ => (b ^ c ^ d, 0xca62c1d6),
            };
            let t = a.rotate_left(5).wrapping_add(f).wrapping_add(e).wrapping_add(k).wrapping_add(*w);
            (e, d, c, b, a) = (d, c, b.rotate_left(30), a, t);
        }
        for (h, v) in h.iter_mut().zip([a, b, c, d, e]) {
            *h = h.wrapping_add(v);
        }
    }
    let mut out = [0; 20];
    for (o, h) in out.chunks_mut(4).zip(h) {
        o.copy_from_slice(&h.to_be_bytes());
    }
    out
}

/// RFC 3394 key unwrap with AES-128; `None` if the integrity check fails.
pub fn unwrap(kek: &[u8; 16], c: &[u8]) -> Option<Vec<u8>> {
    if c.len() < 24 || !c.len().is_multiple_of(8) {
        return None;
    }
    let keys = expand(kek);
    let n = c.len() / 8 - 1;
    let mut a: [u8; 8] = c[..8].try_into().unwrap();
    let mut r = c[8..].to_vec();
    for j in (0..6).rev() {
        for i in (1..=n).rev() {
            let t = (n * j + i) as u64;
            let mut b = [0u8; 16];
            for (x, y) in a.iter_mut().zip(t.to_be_bytes()) {
                *x ^= y;
            }
            b[..8].copy_from_slice(&a);
            b[8..].copy_from_slice(&r[(i - 1) * 8..i * 8]);
            let b = decrypt(&keys, b);
            a.copy_from_slice(&b[..8]);
            r[(i - 1) * 8..i * 8].copy_from_slice(&b[8..]);
        }
    }
    (a == [0xa6; 8]).then_some(r)
}

const fn mul(mut a: u8, mut b: u8) -> u8 {
    let mut p = 0;
    while b != 0 {
        if b & 1 != 0 {
            p ^= a;
        }
        a = (a << 1) ^ if a & 0x80 != 0 { 0x1b } else { 0 };
        b >>= 1;
    }
    p
}
const fn sbox_table() -> [u8; 256] {
    let mut t = [0u8; 256];
    let mut x = 0;
    while x < 256 {
        // The multiplicative inverse (x^254), then the affine map.
        let mut inv = 1u8;
        let mut p = x as u8;
        let mut e = 254u32;
        while e != 0 {
            if e & 1 != 0 {
                inv = mul(inv, p);
            }
            p = mul(p, p);
            e >>= 1;
        }
        let s = inv ^ inv.rotate_left(1) ^ inv.rotate_left(2) ^ inv.rotate_left(3) ^ inv.rotate_left(4) ^ 0x63;
        t[x] = s;
        x += 1;
    }
    t
}
const SBOX: [u8; 256] = sbox_table();
const INV_SBOX: [u8; 256] = {
    let mut t = [0u8; 256];
    let mut x = 0;
    while x < 256 {
        t[SBOX[x] as usize] = x as u8;
        x += 1;
    }
    t
};
fn expand(key: &[u8; 16]) -> [[u8; 16]; 11] {
    let mut k = [[0u8; 16]; 11];
    k[0] = *key;
    let mut rc = 1u8;
    for i in 1..11 {
        let p = k[i - 1];
        let mut t = [SBOX[p[13] as usize] ^ rc, SBOX[p[14] as usize], SBOX[p[15] as usize], SBOX[p[12] as usize]];
        rc = mul(rc, 2);
        for w in 0..4 {
            for j in 0..4 {
                t[j] ^= p[w * 4 + j];
                k[i][w * 4 + j] = t[j];
            }
        }
    }
    k
}
/// RFC 3394 key wrap: the access point's side, for the host model
/// (bsp/sim/wifisim), which plays one.
pub fn wrap(kek: &[u8; 16], p: &[u8]) -> Vec<u8> {
    let keys = expand(kek);
    let n = p.len() / 8;
    let mut a = [0xa6u8; 8];
    let mut r = p.to_vec();
    for j in 0..6 {
        for i in 1..=n {
            let mut b = [0u8; 16];
            b[..8].copy_from_slice(&a);
            b[8..].copy_from_slice(&r[(i - 1) * 8..i * 8]);
            let b = encrypt(&keys, b);
            a.copy_from_slice(&b[..8]);
            for (x, y) in a.iter_mut().zip(((n * j + i) as u64).to_be_bytes()) {
                *x ^= y;
            }
            r[(i - 1) * 8..i * 8].copy_from_slice(&b[8..]);
        }
    }
    let mut out = a.to_vec();
    out.extend_from_slice(&r);
    out
}
fn encrypt(k: &[[u8; 16]; 11], mut s: [u8; 16]) -> [u8; 16] {
    let add = |s: &mut [u8; 16], k: &[u8; 16]| s.iter_mut().zip(k).for_each(|(a, b)| *a ^= b);
    add(&mut s, &k[0]);
    for round in 1..11 {
        for b in s.iter_mut() {
            *b = SBOX[*b as usize];
        }
        let t = s;
        for c in 0..4 {
            for r in 0..4 {
                s[c * 4 + r] = t[((c + r) % 4) * 4 + r];
            }
        }
        if round != 10 {
            for c in 0..4 {
                let a = [s[c * 4], s[c * 4 + 1], s[c * 4 + 2], s[c * 4 + 3]];
                for r in 0..4 {
                    s[c * 4 + r] = mul(a[r], 2) ^ mul(a[(r + 1) % 4], 3) ^ a[(r + 2) % 4] ^ a[(r + 3) % 4];
                }
            }
        }
        add(&mut s, &k[round]);
    }
    s
}
fn decrypt(k: &[[u8; 16]; 11], mut s: [u8; 16]) -> [u8; 16] {
    let add = |s: &mut [u8; 16], k: &[u8; 16]| s.iter_mut().zip(k).for_each(|(a, b)| *a ^= b);
    add(&mut s, &k[10]);
    for round in (0..10).rev() {
        let t = s;
        for c in 0..4 {
            for r in 0..4 {
                s[((c + r) % 4) * 4 + r] = t[c * 4 + r];
            }
        }
        for b in s.iter_mut() {
            *b = INV_SBOX[*b as usize];
        }
        add(&mut s, &k[round]);
        if round != 0 {
            for c in 0..4 {
                let a = [s[c * 4], s[c * 4 + 1], s[c * 4 + 2], s[c * 4 + 3]];
                for r in 0..4 {
                    s[c * 4 + r] = mul(a[r], 14) ^ mul(a[(r + 1) % 4], 11) ^ mul(a[(r + 2) % 4], 13) ^ mul(a[(r + 3) % 4], 9);
                }
            }
        }
    }
    s
}

#[cfg(test)]
mod tests {
    use super::*;
    fn hex(s: &str) -> Vec<u8> {
        (0..s.len()).step_by(2).map(|i| u8::from_str_radix(&s[i..i + 2], 16).unwrap()).collect()
    }
    #[test]
    fn sha1_hmac_pbkdf2_vectors() {
        assert_eq!(sha1(b"abc").to_vec(), hex("a9993e364706816aba3e25717850c26c9cd0d89d"));
        // RFC 2202 case 2.
        assert_eq!(hmac_sha1(b"Jefe", b"what do ya want for nothing?").to_vec(), hex("effcdf6ae5eb2fa2d27416d5f184df9c259a7c79"));
        // IEEE 802.11-2020 J.4.2: passphrase "password", SSID "IEEE".
        assert_eq!(pmk(b"password", b"IEEE").to_vec(), hex("f42c6fc52df0ebef9ebb4b90b38a5f902e83fe1b135a70e23aed762e9710a12e"));
    }
    #[test]
    fn aes_and_key_wrap_vectors() {
        // FIPS 197 C.1.
        let k = expand(&hex("000102030405060708090a0b0c0d0e0f").try_into().unwrap());
        let c = encrypt(&k, hex("00112233445566778899aabbccddeeff").try_into().unwrap());
        assert_eq!(c.to_vec(), hex("69c4e0d86a7b0430d8cdb78070b4c55a"));
        assert_eq!(decrypt(&k, c).to_vec(), hex("00112233445566778899aabbccddeeff"));
        // RFC 3394 4.1.
        let kek = hex("000102030405060708090a0b0c0d0e0f").try_into().unwrap();
        let wrapped = hex("1fa68b0a8112b447aef34bd8fb5a7b829d3e862371d2cfe5");
        assert_eq!(unwrap(&kek, &wrapped).unwrap(), hex("00112233445566778899aabbccddeeff"));
        assert_eq!(wrap(&kek, &hex("00112233445566778899aabbccddeeff")), wrapped);
        let mut bad = wrapped.clone();
        bad[9] ^= 1;
        assert!(unwrap(&kek, &bad).is_none());
    }
}
