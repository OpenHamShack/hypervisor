//! A WebSocket client (RFC 6455), as small as a KiwiSDR needs: plain ws://,
//! text out, binary and text in, pings answered, no extensions.
//!
//! Written here rather than taken from a crate because the handshake is a
//! page of code and every WebSocket crate brings an HTTP and TLS stack the
//! emulator would carry for nothing. Reads keep their partial frame across
//! timeouts, so a source thread can poll it with a short read timeout and
//! still notice a stop or a retune between frames.

use std::io::{ErrorKind, Read, Write};
use std::net::{TcpStream, ToSocketAddrs};
use std::time::Duration;

pub enum Message {
    // A Kiwi sends everything as binary; kept for completeness.
    #[allow(dead_code)]
    Text(String),
    Binary(Vec<u8>),
}

pub struct Ws {
    sock: TcpStream,
    buf: Vec<u8>,
    /// A fragmented message being put together.
    partial: Option<(u8, Vec<u8>)>,
    seed: u64,
}

/// Why a connection ended, in words.
#[derive(Debug, PartialEq)]
pub enum WsError {
    Connect(String),
    Handshake(String),
    Closed(String),
    Io(String),
}

impl std::fmt::Display for WsError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            WsError::Connect(s) | WsError::Handshake(s) | WsError::Closed(s) | WsError::Io(s) => f.write_str(s),
        }
    }
}

fn random_seed() -> u64 {
    use std::hash::{BuildHasher, Hasher};
    let mut h = std::collections::hash_map::RandomState::new().build_hasher();
    h.write_u128(std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map(|d| d.as_nanos()).unwrap_or(0));
    h.finish()
}

fn next(seed: &mut u64) -> u64 {
    // xorshift64*: masking keys and the handshake nonce need to be
    // unpredictable to a proxy, not cryptographically strong.
    *seed ^= *seed >> 12;
    *seed ^= *seed << 25;
    *seed ^= *seed >> 27;
    seed.wrapping_mul(0x2545_f491_4f6c_dd1d)
}

impl Ws {
    pub fn connect(host: &str, port: u16, path: &str, user_agent: &str, timeout: Duration) -> Result<Ws, WsError> {
        let addr = (host, port)
            .to_socket_addrs()
            .map_err(|_| WsError::Connect(format!("can't find {host}")))?
            .next()
            .ok_or_else(|| WsError::Connect(format!("can't find {host}")))?;
        let mut sock = TcpStream::connect_timeout(&addr, timeout).map_err(|e| WsError::Connect(format!("can't reach {host}:{port} ({e})")))?;
        sock.set_nodelay(true).ok();
        sock.set_read_timeout(Some(timeout)).ok();
        sock.set_write_timeout(Some(timeout)).ok();
        let mut seed = random_seed();
        let nonce: Vec<u8> = (0..2).flat_map(|_| next(&mut seed).to_le_bytes()).collect();
        let key = base64(&nonce);
        let req = format!(
            "GET {path} HTTP/1.1\r\nHost: {host}:{port}\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n\
             Sec-WebSocket-Key: {key}\r\nSec-WebSocket-Version: 13\r\nUser-Agent: {user_agent}\r\n\r\n"
        );
        sock.write_all(req.as_bytes()).map_err(|e| WsError::Connect(e.to_string()))?;
        let mut buf = Vec::new();
        let mut chunk = [0u8; 4096];
        let end = loop {
            if let Some(i) = buf.windows(4).position(|w| w == b"\r\n\r\n") {
                break i;
            }
            if buf.len() > 16_384 {
                return Err(WsError::Handshake("the reply to the connection request is too long".into()));
            }
            let n = sock.read(&mut chunk).map_err(|e| WsError::Handshake(format!("no reply to the connection request ({e})")))?;
            if n == 0 {
                return Err(WsError::Handshake("the server closed the connection straight away".into()));
            }
            buf.extend_from_slice(&chunk[..n]);
        };
        let head = String::from_utf8_lossy(&buf[..end]).into_owned();
        let status = head.lines().next().unwrap_or("");
        if !status.contains(" 101 ") {
            return Err(WsError::Handshake(format!("the server refused the connection ({})", status.trim())));
        }
        let want = base64(&sha1(format!("{key}258EAFA5-E914-47DA-95CA-C5AB0DC85B11").as_bytes()));
        let accept = head
            .lines()
            .find_map(|l| l.split_once(':').filter(|(k, _)| k.trim().eq_ignore_ascii_case("sec-websocket-accept")))
            .map(|(_, v)| v.trim().to_string());
        if accept.as_deref() != Some(want.as_str()) {
            return Err(WsError::Handshake("the server's WebSocket reply doesn't check out".into()));
        }
        Ok(Ws { sock, buf: buf[end + 4..].to_vec(), partial: None, seed })
    }

    pub fn set_read_timeout(&self, d: Duration) {
        self.sock.set_read_timeout(Some(d)).ok();
    }

    fn send_frame(&mut self, op: u8, payload: &[u8]) -> Result<(), WsError> {
        let mut f = vec![0x80 | op];
        let n = payload.len();
        if n < 126 {
            f.push(0x80 | n as u8);
        } else if n < 65_536 {
            f.push(0x80 | 126);
            f.extend((n as u16).to_be_bytes());
        } else {
            f.push(0x80 | 127);
            f.extend((n as u64).to_be_bytes());
        }
        let mask = (next(&mut self.seed) as u32).to_be_bytes();
        f.extend(mask);
        f.extend(payload.iter().enumerate().map(|(i, b)| b ^ mask[i % 4]));
        self.sock.write_all(&f).map_err(|e| WsError::Io(e.to_string()))
    }

    pub fn send_text(&mut self, s: &str) -> Result<(), WsError> {
        self.send_frame(0x1, s.as_bytes())
    }

    pub fn close(&mut self) {
        let _ = self.send_frame(0x8, &1000u16.to_be_bytes());
    }

    /// One complete frame from the buffer, if there is one.
    fn frame(&mut self) -> Option<(bool, u8, Vec<u8>)> {
        let b = &self.buf;
        if b.len() < 2 {
            return None;
        }
        let (fin, op, masked) = (b[0] & 0x80 != 0, b[0] & 0x0f, b[1] & 0x80 != 0);
        let mut n = (b[1] & 0x7f) as usize;
        let mut o = 2;
        if n == 126 {
            if b.len() < 4 {
                return None;
            }
            n = u16::from_be_bytes([b[2], b[3]]) as usize;
            o = 4;
        } else if n == 127 {
            if b.len() < 10 {
                return None;
            }
            n = u64::from_be_bytes(b[2..10].try_into().unwrap()) as usize;
            o = 10;
        }
        let mask = if masked {
            if b.len() < o + 4 {
                return None;
            }
            o += 4;
            Some([b[o - 4], b[o - 3], b[o - 2], b[o - 1]])
        } else {
            None
        };
        if b.len() < o + n {
            return None;
        }
        let mut p = b[o..o + n].to_vec();
        if let Some(m) = mask {
            p.iter_mut().enumerate().for_each(|(i, x)| *x ^= m[i % 4]);
        }
        self.buf.drain(..o + n);
        Some((fin, op, p))
    }

    /// The next message, or None if nothing complete arrived before the
    /// read timeout.
    pub fn recv(&mut self) -> Result<Option<Message>, WsError> {
        loop {
            while let Some((fin, op, p)) = self.frame() {
                match op {
                    0x9 => self.send_frame(0xa, &p)?,
                    0xa => {}
                    0x8 => {
                        let why = if p.len() > 2 { String::from_utf8_lossy(&p[2..]).into_owned() } else { String::new() };
                        let _ = self.send_frame(0x8, p.get(..2).unwrap_or(&[]));
                        return Err(WsError::Closed(why));
                    }
                    0x0 => {
                        let Some((_, acc)) = &mut self.partial else { continue };
                        acc.extend_from_slice(&p);
                        if acc.len() > 16 << 20 {
                            return Err(WsError::Io("a message far bigger than expected".into()));
                        }
                        if fin {
                            let (op, acc) = self.partial.take().unwrap();
                            return Ok(Some(message(op, acc)));
                        }
                    }
                    0x1 | 0x2 if !fin => self.partial = Some((op, p)),
                    0x1 | 0x2 => return Ok(Some(message(op, p))),
                    _ => return Err(WsError::Io(format!("unknown frame type {op}"))),
                }
            }
            let mut chunk = [0u8; 16_384];
            match self.sock.read(&mut chunk) {
                Ok(0) => return Err(WsError::Closed(String::new())),
                Ok(n) => self.buf.extend_from_slice(&chunk[..n]),
                Err(e) if matches!(e.kind(), ErrorKind::WouldBlock | ErrorKind::TimedOut) => return Ok(None),
                Err(e) => return Err(WsError::Io(e.to_string())),
            }
        }
    }
}

fn message(op: u8, p: Vec<u8>) -> Message {
    if op == 0x1 {
        Message::Text(String::from_utf8_lossy(&p).into_owned())
    } else {
        Message::Binary(p)
    }
}

pub fn base64(b: &[u8]) -> String {
    const T: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    let mut s = String::new();
    for c in b.chunks(3) {
        let n = (c[0] as u32) << 16 | (*c.get(1).unwrap_or(&0) as u32) << 8 | *c.get(2).unwrap_or(&0) as u32;
        for k in 0..4 {
            if k <= c.len() {
                s.push(T[(n >> (18 - 6 * k) & 63) as usize] as char);
            } else {
                s.push('=');
            }
        }
    }
    s
}

/// SHA-1 (FIPS 180-4), for the handshake's accept check only.
pub fn sha1(data: &[u8]) -> [u8; 20] {
    let mut h: [u32; 5] = [0x6745_2301, 0xefcd_ab89, 0x98ba_dcfe, 0x1032_5476, 0xc3d2_e1f0];
    let mut m = data.to_vec();
    m.push(0x80);
    while m.len() % 64 != 56 {
        m.push(0);
    }
    m.extend(((data.len() as u64) * 8).to_be_bytes());
    for block in m.chunks(64) {
        let mut w = [0u32; 80];
        for i in 0..16 {
            w[i] = u32::from_be_bytes(block[i * 4..i * 4 + 4].try_into().unwrap());
        }
        for i in 16..80 {
            w[i] = (w[i - 3] ^ w[i - 8] ^ w[i - 14] ^ w[i - 16]).rotate_left(1);
        }
        let [mut a, mut b, mut c, mut d, mut e] = h;
        for (i, &wi) in w.iter().enumerate() {
            let (f, k) = match i {
                0..20 => ((b & c) | (!b & d), 0x5a82_7999),
                20..40 => (b ^ c ^ d, 0x6ed9_eba1),
                40..60 => ((b & c) | (b & d) | (c & d), 0x8f1b_bcdc),
                _ => (b ^ c ^ d, 0xca62_c1d6),
            };
            let t = a.rotate_left(5).wrapping_add(f).wrapping_add(e).wrapping_add(k).wrapping_add(wi);
            e = d;
            d = c;
            c = b.rotate_left(30);
            b = a;
            a = t;
        }
        for (x, y) in h.iter_mut().zip([a, b, c, d, e]) {
            *x = x.wrapping_add(y);
        }
    }
    let mut out = [0u8; 20];
    for (i, v) in h.iter().enumerate() {
        out[i * 4..i * 4 + 4].copy_from_slice(&v.to_be_bytes());
    }
    out
}

/// The server side, for the crate's own fake servers in tests.
#[cfg(test)]
pub mod server {
    use super::*;

    pub fn accept(sock: &mut TcpStream) -> String {
        let mut buf = Vec::new();
        let mut c = [0u8; 1];
        while !buf.ends_with(b"\r\n\r\n") {
            sock.read_exact(&mut c).unwrap();
            buf.push(c[0]);
        }
        let req = String::from_utf8(buf).unwrap();
        let key = req.lines().find_map(|l| l.strip_prefix("Sec-WebSocket-Key: ")).unwrap().trim().to_string();
        let accept = base64(&sha1(format!("{key}258EAFA5-E914-47DA-95CA-C5AB0DC85B11").as_bytes()));
        write!(sock, "HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Accept: {accept}\r\n\r\n").unwrap();
        req
    }

    /// Server frames are not masked.
    pub fn send(sock: &mut TcpStream, op: u8, p: &[u8]) -> std::io::Result<()> {
        let mut f = vec![0x80 | op];
        if p.len() < 126 {
            f.push(p.len() as u8);
        } else {
            f.push(126);
            f.extend((p.len() as u16).to_be_bytes());
        }
        f.extend_from_slice(p);
        sock.write_all(&f)
    }

    /// One client frame's text (clients always mask).
    pub fn recv_text(sock: &mut TcpStream) -> std::io::Result<String> {
        let mut h = [0u8; 2];
        sock.read_exact(&mut h)?;
        let mut n = (h[1] & 0x7f) as usize;
        if n == 126 {
            let mut e = [0u8; 2];
            sock.read_exact(&mut e)?;
            n = u16::from_be_bytes(e) as usize;
        }
        let mut m = [0u8; 4];
        sock.read_exact(&mut m)?;
        let mut p = vec![0u8; n];
        sock.read_exact(&mut p)?;
        p.iter_mut().enumerate().for_each(|(i, x)| *x ^= m[i % 4]);
        Ok(String::from_utf8_lossy(&p).into_owned())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::net::TcpListener;

    #[test]
    fn sha1_and_base64_match_the_rfcs_examples() {
        // RFC 6455 section 1.3's worked handshake.
        let key = "dGhlIHNhbXBsZSBub25jZQ==";
        assert_eq!(base64(&sha1(format!("{key}258EAFA5-E914-47DA-95CA-C5AB0DC85B11").as_bytes())), "s3pPLMBiTxaQ9kYGzzhZRbK+xOo=");
        assert_eq!(base64(b"f"), "Zg==");
        assert_eq!(base64(b"fo"), "Zm8=");
        assert_eq!(base64(b"foo"), "Zm9v");
        let empty = sha1(b"");
        assert_eq!(empty[..4], [0xda, 0x39, 0xa3, 0xee]);
    }

    #[test]
    fn talks_to_a_server_through_fragments_pings_and_timeouts() {
        let l = TcpListener::bind("127.0.0.1:0").unwrap();
        let port = l.local_addr().unwrap().port();
        let t = std::thread::spawn(move || {
            let (mut s, _) = l.accept().unwrap();
            let req = server::accept(&mut s);
            assert!(req.starts_with("GET /123/SND HTTP/1.1"));
            assert_eq!(server::recv_text(&mut s).unwrap(), "SET auth t=kiwi p=");
            server::send(&mut s, 0x9, b"hi").unwrap();
            // A pong comes back, masked.
            let mut h = [0u8; 2];
            s.read_exact(&mut h).unwrap();
            assert_eq!(h[0], 0x8a);
            let mut rest = [0u8; 6];
            s.read_exact(&mut rest).unwrap();
            std::thread::sleep(Duration::from_millis(150));
            // "MSG x=1" in two fragments, then a 300-byte binary frame.
            s.write_all(&[0x01, 4]).unwrap();
            s.write_all(b"MSG ").unwrap();
            s.write_all(&[0x80, 3]).unwrap();
            s.write_all(b"x=1").unwrap();
            server::send(&mut s, 0x2, &[7u8; 300]).unwrap();
            server::send(&mut s, 0x8, &[0x03, 0xe8, b'b', b'y', b'e']).unwrap();
            std::thread::sleep(Duration::from_millis(100));
        });
        let mut ws = Ws::connect("127.0.0.1", port, "/123/SND", "test", Duration::from_secs(5)).unwrap();
        ws.send_text("SET auth t=kiwi p=").unwrap();
        ws.set_read_timeout(Duration::from_millis(50));
        let mut got = Vec::new();
        let err = loop {
            match ws.recv() {
                Ok(None) => got.push("timeout".to_string()),
                Ok(Some(Message::Text(s))) => got.push(s),
                Ok(Some(Message::Binary(b))) => got.push(format!("bin {}", b.len())),
                Err(e) => break e,
            }
        };
        got.dedup();
        assert_eq!(got, ["timeout", "MSG x=1", "bin 300"]);
        assert_eq!(err, WsError::Closed("bye".into()));
        t.join().unwrap();
    }

    #[test]
    fn a_server_that_is_not_websocket_is_reported() {
        let l = TcpListener::bind("127.0.0.1:0").unwrap();
        let port = l.local_addr().unwrap().port();
        std::thread::spawn(move || {
            let (mut s, _) = l.accept().unwrap();
            let mut b = [0u8; 512];
            let _ = s.read(&mut b);
            s.write_all(b"HTTP/1.1 404 Not Found\r\n\r\n").unwrap();
        });
        let e = Ws::connect("127.0.0.1", port, "/", "t", Duration::from_secs(5)).err().unwrap();
        assert_eq!(e, WsError::Handshake("the server refused the connection (HTTP/1.1 404 Not Found)".into()));
    }
}
