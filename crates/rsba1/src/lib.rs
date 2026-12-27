//! Control and CI-V for an Icom LAN client, without sockets or allocation.
//!
//! Protocol derived solely from kappanhang (MIT), Copyright (c) 2020
//! Norbert Varga HA2NON, Akos Marton ES1AKOS; see LICENSES/kappanhang-MIT.txt
//! and notes/rsba1.md. This is an independent server implementation of
//! its controlstream, serialstream, streamcommon, pkt0/7 and sequence buffers.
//! Receive audio follows kappanhang audiostream.go (16-bit LE mono, 48 kHz).
//! CI-V commands that can start transmission
//! never reach the radio: only the receive/control forms below are accepted.
#![no_std]

pub const CONTROL: u16 = 50001;
pub const SERIAL: u16 = 50002;
pub const AUDIO: u16 = 50003;
pub const MAX_PACKET: usize = 256;
pub const MAX_DATAGRAM: usize = 1388;
pub const AUDIO_SAMPLES: usize = 960;
pub const MAX_CIV: usize = 234;
const WINDOW: usize = 32;
const TIMEOUT: u64 = 10_000;
const RETAIN: u64 = 3_000;
// Model identity helpers follow the transport implementation.

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Peer {
    pub address: [u8; 4],
    pub port: u16,
    /// The interface on which the client arrived, also used for replies.
    pub interface: u8,
}

#[derive(Clone, Copy)]
pub struct Config {
    user: [u8; 16],
    password: [u8; 16],
    sid: u32,
}

impl Config {
    /// A listening endpoint with no usable login until card credentials
    /// are supplied. All-zero wire credentials can never authenticate it.
    pub const fn disabled(sid: u32) -> Self { Self { user: [0;16], password: [0;16], sid } }
    /// Only obfuscated credentials are saved, inside a CRC-protected COW
    /// file. This wire encoding is reversible; it is not encryption.
    pub fn record(&self) -> [u8;40] {
        let mut b = [0;40];
        b[..8].copy_from_slice(b"IHVRSB1\0");
        b[8..24].copy_from_slice(&self.user);
        b[24..40].copy_from_slice(&self.password);
        b
    }
    pub fn from_record(b: &[u8], sid: u32) -> Option<Self> {
        fn valid(b: &[u8]) -> bool {
            let n = b.iter().position(|&x| x==0).unwrap_or(b.len());
            n>0 && b[..n].iter().all(|x| (32..=126).contains(x)) && b[n..].iter().all(|&x| x==0)
        }
        if b.len()!=40 || &b[..8]!=b"IHVRSB1\0" || sid==0 || !valid(&b[8..24]) || !valid(&b[24..40]) { return None; }
        Some(Self { user: b[8..24].try_into().ok()?, password: b[24..40].try_into().ok()?, sid })
    }
    /// Printable ASCII, 1..16 bytes, as kappanhang's passcode encoder.
    /// No default credentials: the host supplies its private configuration.
    pub fn new(user: &str, password: &str, sid: u32) -> Option<Self> {
        fn valid(s: &str) -> bool {
            !s.is_empty() && s.len() <= 16 && s.bytes().all(|b| (32..=126).contains(&b))
        }
        (valid(user) && valid(password) && sid != 0).then(|| Self {
            user: passcode(user),
            password: passcode(password),
            sid,
        })
    }
}

/// kappanhang/passcode.go's substitution, including the position and wrap.
fn passcode(s: &str) -> [u8; 16] {
    const TABLE: &[u8; 95] = b"G]LBf #FNWE=gv`Ab9Y-h~|e}I)rsx!nZ^J>q,*T<:cOCu'y[5pHkVo42l0am{/Kd8+.P@?U37%w$&tj(SMi\"\\D16X;zQ_R";
    let mut out = [0; 16];
    for (i, b) in s.bytes().take(16).enumerate() {
        let mut p = b as usize + i;
        if p > 126 {
            p = 32 + p % 127;
        }
        out[i] = TABLE[p - 32];
    }
    out
}

#[derive(Clone, Copy)]
pub struct Datagram {
    pub port: u16,
    pub peer: Peer,
    len: usize,
    data: [u8; MAX_DATAGRAM],
}

impl Datagram {
    const EMPTY: Self = Self {
        port: 0,
        peer: Peer {
            address: [0; 4],
            port: 0,
            interface: 0,
        },
        len: 0,
        data: [0; MAX_DATAGRAM],
    };
    pub fn data(&self) -> &[u8] {
        &self.data[..self.len]
    }
}

#[derive(Clone, Copy)]
struct Packet {
    len: usize,
    data: [u8; MAX_PACKET],
    at: u64,
}
impl Packet {
    const EMPTY: Self = Self {
        len: 0,
        data: [0; MAX_PACKET],
        at: 0,
    };
    fn new(data: &[u8], at: u64) -> Self {
        let mut p = Self::EMPTY;
        p.len = data.len();
        p.data[..data.len()].copy_from_slice(data);
        p.at = at;
        p
    }
    fn seq(&self) -> u16 {
        le16(&self.data[6..8])
    }
}

struct Bytes {
    data: [u8; 2048],
    read: usize,
    len: usize,
}
impl Bytes {
    const fn new() -> Self {
        Self {
            data: [0; 2048],
            read: 0,
            len: 0,
        }
    }
    fn free(&self) -> usize {
        self.data.len() - self.len
    }
    fn push(&mut self, data: &[u8]) -> usize {
        let n = data.len().min(self.free());
        for &b in &data[..n] {
            self.data[(self.read + self.len) % self.data.len()] = b;
            self.len += 1;
        }
        n
    }
    fn pop(&mut self) -> Option<u8> {
        if self.len == 0 {
            return None;
        }
        let b = self.data[self.read];
        self.read = (self.read + 1) % self.data.len();
        self.len -= 1;
        Some(b)
    }
    fn clear(&mut self) {
        self.len = 0;
        self.read = 0;
    }
}

struct Stream {
    peer: Option<Peer>,
    remote: u32,
    ready: bool,
    tx: u16,
    rx: u16,
    history: [Packet; WINDOW],
    history_at: usize,
    pending: [Packet; WINDOW],
    gap_at: Option<u64>,
    last_rx: u64,
    idle_at: u64,
    data_at: u64,
    ping_at: u64,
    ping: u16,
}
impl Stream {
    const fn new() -> Self {
        Self {
            peer: None,
            remote: 0,
            ready: false,
            tx: 1,
            rx: 1,
            history: [Packet::EMPTY; WINDOW],
            history_at: 0,
            pending: [Packet::EMPTY; WINDOW],
            gap_at: None,
            last_rx: 0,
            idle_at: 0,
            data_at: 0,
            ping_at: 0,
            ping: 1,
        }
    }
    fn reset(&mut self) {
        self.peer = None;
        self.ready = false;
        self.tx = 1;
        self.rx = 1;
        self.history.iter_mut().for_each(|p| p.len = 0);
        self.pending.iter_mut().for_each(|p| p.len = 0);
        self.gap_at = None;
    }
}

pub struct Server {
    config: Config,
    radio: Radio,
    streams: [Stream; 3],
    audio_port: u16,
    audio_next: u64,
    audio_seq: u16,
    audio_history: [Datagram; WINDOW],
    audio_history_at: [u64; WINDOW],
    generation: u32,
    token: [u8; 6],
    logged_in: bool,
    authorized: bool,
    granted: bool,
    serial_port: u16,
    opened: bool,
    serial_seq: u16,
    to_radio: Bytes,
    from_radio: Bytes,
    input_frame: [u8; MAX_CIV],
    input_len: usize,
    output_frame: [u8; MAX_CIV],
    output_len: usize,
    output_since: u64,
    output_continuation: bool,
    output: [Datagram; WINDOW],
    output_read: usize,
    output_len_queue: usize,
}

impl Server {
    pub const fn new(config: Config) -> Self {
        Self::with_radio(config, Radio::Ic7300)
    }
    pub const fn with_radio(config: Config, radio: Radio) -> Self {
        Self {
            config,
            radio,
            streams: [Stream::new(), Stream::new(), Stream::new()],
            audio_port: AUDIO,
            audio_next: 0,
            audio_seq: 0,
            audio_history: [Datagram::EMPTY; WINDOW],
            audio_history_at: [0; WINDOW],
            generation: 0,
            token: [0; 6],
            logged_in: false,
            authorized: false,
            granted: false,
            serial_port: SERIAL,
            opened: false,
            serial_seq: 0,
            to_radio: Bytes::new(),
            from_radio: Bytes::new(),
            input_frame: [0; MAX_CIV],
            input_len: 0,
            output_frame: [0; MAX_CIV],
            output_len: 0,
            output_since: 0,
            output_continuation: false,
            output: [Datagram::EMPTY; WINDOW],
            output_read: 0,
            output_len_queue: 0,
        }
    }

    /// Changing login revokes every old token and stream.
    pub fn configure(&mut self, config: Config) { self.reset(); self.config = config; }
    /// A network-role migration revokes old sessions, retaining the login.
    pub fn disconnect(&mut self) { self.reset(); }

    pub fn serial_open(&self) -> bool {
        self.opened
    }
    pub fn civ_room(&self) -> usize {
        if self.opened {
            self.from_radio.free()
        } else {
            usize::MAX
        }
    }
    pub fn datagram(&mut self) -> Option<Datagram> {
        if self.output_len_queue == 0 {
            return None;
        }
        let d = self.output[self.output_read];
        self.output_read = (self.output_read + 1) % WINDOW;
        self.output_len_queue -= 1;
        Some(d)
    }
    /// A complete, permitted CI-V frame for the radio, or zero. Never
    /// splits a frame, even when the caller has a smaller output buffer.
    pub fn read_civ(&mut self, out: &mut [u8]) -> usize {
        let n = (0..self.to_radio.len)
            .find(|&i| self.to_radio.data[(self.to_radio.read + i) % 2048] == 0xfd)
            .map_or(0, |i| i + 1);
        if n > out.len() {
            return 0;
        }
        for b in &mut out[..n] {
            *b = self.to_radio.pop().unwrap();
        }
        n
    }
    /// Radio to client byte queue. The caller retains bytes not taken.
    pub fn write_civ(&mut self, data: &[u8]) -> usize {
        if !self.opened {
            return data.len();
        }
        self.from_radio.push(data)
    }

    fn sid(&self, k: usize) -> u32 {
        self.config
            .sid
            .wrapping_add(self.generation.wrapping_mul(3))
            .wrapping_add(k as u32)
    }
    fn header(&self, k: usize, size: usize, kind: u16, seq: u16, remote: u32) -> [u8; MAX_PACKET] {
        let mut b = [0; MAX_PACKET];
        b[..4].copy_from_slice(&(size as u32).to_le_bytes());
        b[4..6].copy_from_slice(&kind.to_le_bytes());
        b[6..8].copy_from_slice(&seq.to_le_bytes());
        b[8..12].copy_from_slice(&self.sid(k).to_be_bytes());
        b[12..16].copy_from_slice(&remote.to_be_bytes());
        b
    }
    fn emit(&mut self, k: usize, peer: Peer, b: &[u8]) {
        if self.output_len_queue == WINDOW {
            return;
        }
        let i = (self.output_read + self.output_len_queue) % WINDOW;
        let mut d = Datagram::EMPTY;
        d.peer = peer;
        d.port = [CONTROL, SERIAL, AUDIO][k];
        d.len = b.len();
        d.data[..b.len()].copy_from_slice(b);
        self.output[i] = d;
        self.output_len_queue += 1;
    }
    fn tracked(&mut self, k: usize, b: &mut [u8], now: u64) {
        let s = &mut self.streams[k];
        let Some(peer) = s.peer else {
            return;
        };
        b[6..8].copy_from_slice(&s.tx.to_le_bytes());
        s.tx = s.tx.wrapping_add(1);
        s.history[s.history_at] = Packet::new(b, now);
        s.history_at = (s.history_at + 1) % WINDOW;
        if b.len() > 16 {
            s.data_at = now;
        }
        s.idle_at = now + 100;
        self.emit(k, peer, b);
    }
    fn retransmit(&mut self, k: usize, peer: Peer, seq: u16, now: u64) {
        if k == 2 {
            let i = seq as usize % WINDOW;
            let d = self.audio_history[i];
            if d.len > 0 && le16(&d.data[6..8]) == seq
                && now.saturating_sub(self.audio_history_at[i]) <= RETAIN {
                self.emit(2, peer, d.data());
                self.emit(2, peer, d.data());
            }
            return;
        }
        let p = self.streams[k]
            .history
            .iter()
            .find(|p| p.len != 0 && p.seq() == seq && now.saturating_sub(p.at) <= RETAIN)
            .copied();
        let idle = self.header(k, 16, 0, seq, self.streams[k].remote);
        let data = p.as_ref().map_or(&idle[..16], |p| &p.data[..p.len]);
        self.emit(k, peer, data);
        self.emit(k, peer, data);
    }
    fn reset(&mut self) {
        for s in &mut self.streams {
            s.reset();
        }
        self.logged_in = false;
        self.authorized = false;
        self.granted = false;
        self.close_serial();
        self.generation = self.generation.wrapping_add(1) & 0x7fff_ffff;
        // Queued replies/CI-V belong to the old session as well.
        self.output_len_queue = 0;
    }
    fn close_serial(&mut self) {
        self.close_audio();
        self.opened = false;
        self.to_radio.clear();
        self.from_radio.clear();
        self.input_len = 0;
        self.output_len = 0;
        self.output_continuation = false;
        self.serial_seq = 0;
    }
    fn close_audio(&mut self) {
        self.streams[2].reset();
        self.audio_seq = 0;
        self.audio_history.iter_mut().for_each(|d| d.len = 0);
        // Remove audio already queued when the serial stream closes.
        let n = self.output_len_queue;
        for _ in 0..n {
            if let Some(d) = self.datagram()
                && d.port != AUDIO { self.emit(usize::from(d.port == SERIAL), d.peer, d.data()); }
        }
    }
    pub fn audio_open(&self) -> bool {
        self.granted && self.opened && self.streams[2].ready
    }
    pub fn audio_due(&self, now: u64) -> bool {
        self.audio_open() && now >= self.audio_next
    }
    /// One 20 ms block from the existing 48 kHz receive path. Kappanhang
    /// sends/accepts a 1364-byte part followed by a 556-byte part. Never
    /// catch up in a burst after a late poll, and never consume TX payloads.
    pub fn write_audio(&mut self, now: u64, pcm: &[i16; AUDIO_SAMPLES]) -> bool {
        if !self.audio_due(now) || self.output_len_queue > WINDOW - 6 { return false; }
        self.audio_next = now + 20;
        for (start, count) in [(0, 682), (682, 278)] {
            let n = 24 + count * 2;
            let mut b = [0; MAX_DATAGRAM];
            b[..16].copy_from_slice(&self.header(2, n, 0, self.streams[2].tx, self.streams[2].remote)[..16]);
            b[16] = 0x80;
            b[18..20].copy_from_slice(&self.audio_seq.to_be_bytes());
            b[22..24].copy_from_slice(&((count * 2) as u16).to_be_bytes());
            for (sample, bytes) in pcm[start..start + count].iter().zip(b[24..n].chunks_exact_mut(2)) {
                bytes.copy_from_slice(&sample.to_le_bytes());
            }
            let seq = self.streams[2].tx;
            self.streams[2].tx = seq.wrapping_add(1);
            self.audio_seq = self.audio_seq.wrapping_add(1);
            let i = seq as usize % WINDOW;
            let mut d = Datagram::EMPTY;
            d.port = AUDIO;
            d.peer = self.streams[2].peer.unwrap();
            d.len = n;
            d.data[..n].copy_from_slice(&b[..n]);
            self.audio_history[i] = d;
            self.audio_history_at[i] = now;
            self.emit(2, d.peer, d.data());
        }
        true
    }
    fn same_host(&self, peer: Peer) -> bool {
        self.streams[0]
            .peer
            .is_some_and(|p| p.address == peer.address && p.interface == peer.interface)
    }

    /// Monotonic milliseconds and one UDP datagram. Malformed/foreign
    /// sessions are ignored, including every port other than 50001/50002/50003.
    pub fn receive(&mut self, now: u64, port: u16, peer: Peer, data: &[u8]) {
        let k = match port {
            CONTROL => 0,
            SERIAL => 1,
            AUDIO => 2,
            _ => return,
        };
        if data.len() < 16 || data.len() > MAX_PACKET {
            return;
        }
        let kind = le16(&data[4..6]);
        let ping = kind == 7
            && data.len() == 21
            && data[1..4] == [0; 3]
            && (data[0] == 0 || data[0] == 21);
        // Range requests in kappanhang have a literal 0x18 length, even
        // when only one four-byte range follows the header (20 bytes).
        if !ping
            && !(kind == 1
                && data[0..4] == [24, 0, 0, 0]
                && data.len() >= 20
                && (data.len() - 16).is_multiple_of(4))
            && u32::from_le_bytes(data[..4].try_into().unwrap()) as usize != data.len()
        {
            return;
        }
        let remote = be32(&data[8..12]);
        let dest = be32(&data[12..16]);
        let seq = le16(&data[6..8]);
        if kind == 3 && data.len() == 16 {
            if k == 0 || (self.granted && self.same_host(peer) && peer.port == if k == 1 { self.serial_port } else { self.audio_port }) {
                let b = self.header(k, 16, 4, 0, remote);
                self.emit(k, peer, &b[..16]);
            }
            return;
        }
        if dest != self.sid(k) {
            return;
        }
        if kind == 6 && data.len() == 16 && seq == 1 {
            if k != 0 && !(self.granted && self.same_host(peer) && peer.port == if k == 1 { self.serial_port } else { self.audio_port }) {
                return;
            }
            if self.streams[k].peer.is_none() {
                let s = &mut self.streams[k];
                s.peer = Some(peer);
                s.remote = remote;
                s.ready = true;
                s.last_rx = now;
                s.idle_at = now + 1000;
                s.ping_at = now + 1000;
                if k == 2 { self.audio_next = now + 20; }
            }
            let b = self.header(k, 16, 6, 1, remote);
            self.emit(k, peer, &b[..16]);
            return;
        }
        if self.streams[k].peer != Some(peer) || self.streams[k].remote != remote {
            // Let the second control client finish its handshake/login so
            // kappanhang reaches handleRead and recognizes the 0x50 refusal.
            if k == 0 && self.streams[0].peer.is_some() && kind == 0 {
                if data.len() == 128 && data[20..22] == [1, 0] {
                    self.login_reply(peer, remote, data, now, false);
                } else if data.len() == 64 && data[20] == 1 {
                    let mut b = self.control_reply(80, data, remote);
                    b[48..52].fill(0xff);
                    self.emit(0, peer, &b[..80]);
                }
            }
            return;
        }
        if kind == 5 && data.len() == 16 {
            if k == 0 {
                self.reset();
            } else if k == 1 {
                self.close_serial();
                self.streams[1].reset();
            } else {
                self.close_audio();
            }
            return;
        }
        if ping {
            self.streams[k].last_rx = now;
            if data[16] == 0 {
                let mut b = self.header(k, 21, 7, seq, remote);
                b[16] = 1;
                b[17..21].copy_from_slice(&data[17..21]);
                self.emit(k, peer, &b[..21]);
            }
            return;
        }
        if kind == 1 {
            if data.len() == 16 {
                self.retransmit(k, peer, seq, now);
            } else {
                // A corrupt/malicious range must not monopolise core 3.
                let mut budget = WINDOW;
                for r in data[16..].chunks_exact(4) {
                    let (mut start, end) = (le16(&r[..2]), le16(&r[2..]));
                    loop {
                        if budget == 0 {
                            break;
                        }
                        budget -= 1;
                        self.retransmit(k, peer, start, now);
                        if start == end {
                            break;
                        }
                        start = start.wrapping_add(1);
                    }
                }
            }
            return;
        }
        if kind != 0 || !valid_tracked(k, data) {
            return;
        }
        self.streams[k].last_rx = now;
        let delta = seq.wrapping_sub(self.streams[k].rx);
        if delta >= 0x8000 {
            if k == 0 {
                // The login reply may itself have been lost before the
                // client started its periodic/retransmit machinery.
                let replies = self.streams[0].history;
                for p in replies {
                    if p.len > 32
                        && data.len() > 32
                        && p.data[21..26] == data[21..26]
                        && now.saturating_sub(p.at) <= RETAIN
                    {
                        self.emit(0, peer, &p.data[..p.len]);
                    }
                }
            }
            return;
        }
        if delta as usize >= WINDOW {
            return;
        }
        let i = seq as usize % WINDOW;
        self.streams[k].pending[i] = Packet::new(data, now);
        self.drain(k, now);
        self.request_gap(k, now);
    }

    fn request_gap(&mut self, k: usize, now: u64) {
        let s = &self.streams[k];
        if s.gap_at.is_some() {
            return;
        }
        let next = s
            .pending
            .iter()
            .filter(|p| p.len != 0)
            .map(|p| p.seq().wrapping_sub(s.rx))
            .min();
        let Some(delta) = next.filter(|d| *d > 0) else {
            return;
        };
        let Some(peer) = s.peer else {
            return;
        };
        let start = s.rx;
        let end = start.wrapping_add(delta.min(11) - 1);
        let mut b = self.header(
            k,
            if start == end { 16 } else { 24 },
            1,
            if start == end { start } else { 0 },
            s.remote,
        );
        let n = if start == end {
            16
        } else {
            b[16..18].copy_from_slice(&start.to_le_bytes());
            b[18..20].copy_from_slice(&end.to_le_bytes());
            20
        };
        self.emit(k, peer, &b[..n]);
        self.emit(k, peer, &b[..n]);
        self.streams[k].gap_at = Some(now);
    }
    fn drain(&mut self, k: usize, now: u64) {
        loop {
            let s = &mut self.streams[k];
            let i = s.rx as usize % WINDOW;
            let p = s.pending[i];
            if p.len == 0 || p.seq() != s.rx {
                break;
            }
            // A blocked byte queue or output socket leaves the packet in
            // the reorder buffer, so it is never executed partially.
            // One packet can finish the previous partial frame as well
            // as carry new frames. Reserve both, including NG replies.
            let serial_data = k == 1 && p.len > 21 && p.data[16] == 0xc1;
            if self.output_len_queue > WINDOW - 4
                || (serial_data
                    && (self.to_radio.free() < MAX_CIV * 2 || self.from_radio.free() < MAX_CIV * 2))
            {
                break;
            }
            s.pending[i].len = 0;
            s.rx = s.rx.wrapping_add(1);
            s.gap_at = None;
            if p.len > 16 {
                if k == 0 {
                    self.control(&p.data[..p.len], now);
                } else {
                    self.serial(&p.data[..p.len]);
                }
            }
            if self.streams[k].peer.is_none() {
                break;
            }
        }
    }
    fn control_reply(&self, n: usize, request: &[u8], remote: u32) -> [u8; MAX_PACKET] {
        let mut b = self.header(0, n, 0, 1, remote);
        b[16..20].copy_from_slice(&((n - 16) as u32).to_be_bytes());
        b[20] = 2;
        b[21..32].copy_from_slice(&request[21..32]);
        b
    }
    fn login_reply(&mut self, peer: Peer, remote: u32, r: &[u8], now: u64, own: bool) {
        let ok = self.config.user[0] != 0 && r[64..80] == self.config.user && r[80..96] == self.config.password;
        let mut b = self.control_reply(96, r, remote);
        if ok {
            b[28..32].copy_from_slice(&self.sid(0).wrapping_add(remote).to_be_bytes());
            b[64..71].copy_from_slice(b"icom-hv");
            b[80] = 1;
            if own {
                self.token.copy_from_slice(&b[26..32]);
                self.logged_in = true;
            }
        } else {
            b[48..52].copy_from_slice(&[0xff, 0xff, 0xff, 0xfe]);
        }
        if own {
            self.tracked(0, &mut b[..96], now);
        } else {
            self.emit(0, peer, &b[..96]);
        }
    }
    fn control(&mut self, r: &[u8], now: u64) {
        let peer = self.streams[0].peer.unwrap();
        let remote = self.streams[0].remote;
        if r.len() == 128 {
            self.login_reply(peer, remote, r, now, true);
            return;
        }
        if !self.logged_in || r[26..32] != self.token {
            return;
        }
        if r.len() == 64 {
            match r[21] {
                1 => {
                    self.reset();
                }
                2 | 5 => {
                    let mut b = self.control_reply(64, r, remote);
                    self.tracked(0, &mut b[..64], now);
                    if r[21] == 5 {
                        self.authorized = true;
                    }
                    if r[21] == 2 {
                        let mut b = self.control_reply(168, r, remote);
                        b[21] = 2;
                        b[65] = 1;
                        b[66..82].copy_from_slice(self.radio.id());
                        b[82..89].copy_from_slice(self.radio.name());
                        self.tracked(0, &mut b[..168], now);
                    }
                }
                _ => {}
            }
        } else if r.len() == 144
            && self.authorized
            && r[32..48] == *self.radio.id()
            && r[96..112] == self.config.user
        {
            let port = u32::from_be_bytes(r[124..128].try_into().unwrap());
            if port == 0 || port > u16::MAX as u32 {
                return;
            }
            let audio_port = be32(&r[128..132]);
            // Only the format demonstrated by the supplied MIT client.
            if !tx_guard::rsba1_receive_only(r[113])
                || r[112] != 1 || r[114] != 4 || be32(&r[116..120]) != 48000
                || audio_port == 0 || audio_port > u16::MAX as u32 {
                let mut b = self.control_reply(80, r, remote);
                b[48..52].fill(0xff);
                self.tracked(0, &mut b[..80], now);
                return;
            }
            self.close_serial();
            self.streams[1].reset();
            self.serial_port = port as u16;
            self.audio_port = audio_port as u16;
            self.granted = true;
            let mut b = self.control_reply(144, r, remote);
            b[20..26].fill(0);
            b[20] = 3;
            b[64..71].copy_from_slice(self.radio.name());
            b[96] = 1;
            b[100..107].copy_from_slice(b"icom-hv");
            self.tracked(0, &mut b[..144], now);
        }
    }
    fn serial(&mut self, r: &[u8]) {
        if !self.granted {
            return;
        }
        if r[16] == 0xc0 {
            if r[21] == 5 {
                self.opened = true;
            } else {
                self.close_serial();
            }
            return;
        }
        if !self.opened {
            return;
        }
        for &b in &r[21..] {
            if self.input_len == MAX_CIV {
                self.input_len = 0;
            }
            // Require a fresh FE FE start after malformed/oversized data.
            if self.input_len < 2 && b != 0xfe {
                self.input_len = 0;
                continue;
            }
            self.input_frame[self.input_len] = b;
            self.input_len += 1;
            if b != 0xfd {
                continue;
            }
            let f = &self.input_frame[..self.input_len];
            if permitted(f, self.radio) {
                self.to_radio.push(f);
            } else if f.len() >= 5 {
                self.from_radio.push(&[0xfe, 0xfe, f[3], self.radio.civ_address(), 0xfa, 0xfd]);
            }
            self.input_len = 0;
        }
    }

    /// Advance timers and drain queues, even when no datagrams arrive.
    pub fn poll(&mut self, now: u64) {
        if self.streams[0].peer.is_some()
            && now.saturating_sub(self.streams[0].last_rx)
                >= if self.logged_in { TIMEOUT } else { 5000 }
        {
            self.reset();
            return;
        }
        if self.streams[1].peer.is_some() && now.saturating_sub(self.streams[1].last_rx) >= TIMEOUT
        {
            self.close_serial();
            self.streams[1].reset();
        }
        if self.streams[2].peer.is_some() && now.saturating_sub(self.streams[2].last_rx) >= TIMEOUT { self.close_audio(); }
        for k in 0..3 {
            self.drain(k, now);
            if self.streams[k]
                .gap_at
                .is_some_and(|t| now.saturating_sub(t) >= 100)
            {
                // Retry; do not skip a command and execute a later one.
                self.streams[k].gap_at = None;
            }
            self.request_gap(k, now);
            if self.streams[k].peer.is_none()
                || (k == 0 && !self.logged_in)
                || self.output_len_queue > WINDOW - 4
            {
                continue;
            }
            let remote = self.streams[k].remote;
            if k != 2 && now >= self.streams[k].idle_at {
                let mut b = self.header(k, 16, 0, 0, remote);
                self.tracked(k, &mut b[..16], now);
                self.streams[k].idle_at = now
                    + if now.saturating_sub(self.streams[k].data_at) >= 1000 {
                        1000
                    } else {
                        100
                    };
            }
            if now >= self.streams[k].ping_at {
                let seq = self.streams[k].ping;
                self.streams[k].ping = seq.wrapping_add(1);
                self.streams[k].ping_at = now + 1000;
                let mut b = self.header(k, 21, 7, seq, remote);
                b[17..21].copy_from_slice(&(now as u32).to_le_bytes());
                self.emit(k, self.streams[k].peer.unwrap(), &b[..21]);
            }
        }
        if !self.opened {
            return;
        }
        if (self.output_len > 0 || self.output_continuation) && now.saturating_sub(self.output_since) >= 100 {
            self.output_len = 0;
            self.output_continuation = false;
        }
        while self.output_len_queue < WINDOW - 4 {
            let Some(b) = self.from_radio.pop() else {
                break;
            };
            if self.output_len == 0 {
                self.output_since = now;
            }
            if !self.output_continuation && self.output_len < 2 && b != 0xfe {
                self.output_len = 0;
                continue;
            }
            self.output_frame[self.output_len] = b;
            self.output_len += 1;
            if b != 0xfd && b != 0xfc && self.output_len != MAX_CIV {
                continue;
            }
            self.output_continuation = b != 0xfd && b != 0xfc;
            let n = self.output_len;
            let mut p = self.header(1, 21 + n, 0, 0, self.streams[1].remote);
            p[16] = 0xc1;
            p[17] = n as u8;
            p[19..21].copy_from_slice(&self.serial_seq.to_be_bytes());
            self.serial_seq = self.serial_seq.wrapping_add(1);
            p[21..21 + n].copy_from_slice(&self.output_frame[..n]);
            self.output_len = 0;
            self.tracked(1, &mut p[..21 + n], now);
        }
    }
}

fn le16(b: &[u8]) -> u16 {
    u16::from_le_bytes([b[0], b[1]])
}
fn be32(b: &[u8]) -> u32 {
    u32::from_be_bytes(b.try_into().unwrap())
}
fn valid_tracked(k: usize, b: &[u8]) -> bool {
    if b.len() == 16 {
        return true;
    }
    // TX gate removed (21 Dec 2026): k==2 is the modulation-audio
    // channel (the native IC-705/IC-7610 RS-BA1 server's TX audio) - it is
    // admitted like any other non-zero channel below, instead of being
    // unconditionally refused. There is no RF output for it to drive.
    if k == 0 {
        b.len() >= 64
            && matches!(
                (b.len(), b[20], b[21]),
                (128, 1, 0) | (64, 1, 1 | 2 | 5) | (144, 1, 3)
            )
            && b[16..20] == ((b.len() - 16) as u32).to_be_bytes()
    } else {
        b.len() >= 22
            && b[18] == 0
            && b[17] as usize == b.len() - 21
            && (b[16] == 0xc1 || (b[16] == 0xc0 && b.len() == 22 && matches!(b[21], 0 | 5)))
    }
}

/// An explicit receive/control subset, rather than forwarding arbitrary
/// writes to PTT, tuner, VOX, keyer or EEPROM commands. Unknown forms get NG.
fn permitted(f: &[u8], radio: Radio) -> bool {
    tx_guard::civ(f, radio.civ_address())
}

/// Shared receive-only policy for native LAN callers.
pub fn receive_civ(f: &[u8], address: u8) -> bool {
    tx_guard::civ(f, address)
}

/// The emulated radio behind the transport. Credentials and stream ownership
/// are independent of the model; receiver selection belongs to its firmware.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Radio { Ic7300, Ic7610 }

impl Radio {
    pub const fn name(self) -> &'static [u8; 7] {
        match self { Self::Ic7300 => b"IC-7300", Self::Ic7610 => b"IC-7610" }
    }
    pub const fn id(self) -> &'static [u8; 16] {
        match self { Self::Ic7300 => b"icom-hv-7300-civ", Self::Ic7610 => b"icom-hv-7610-civ" }
    }
    pub const fn civ_address(self) -> u8 {
        match self { Self::Ic7300 => 0x94, Self::Ic7610 => 0x98 }
    }
    pub const fn receivers(self) -> u8 {
        match self { Self::Ic7300 => 1, Self::Ic7610 => 2 }
    }
    pub const fn scope(self) -> bool { true }
}
