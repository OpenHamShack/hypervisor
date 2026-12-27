//! Minimal LAN HTTP/1.x, fixed bounds, no redirects, chunking or credentials.
use super::Result;
use cardstore::settings::{Text, ipv4};
#[derive(Clone, Copy)]
pub struct Url {
    pub ip: [u8; 4],
    pub port: u16,
    pub authority: Text<32>,
    pub path: Text<160>,
}
impl Url {
    pub fn parse(text: &str) -> Result<Self> {
        let rest = text
            .strip_prefix("http://")
            .ok_or("stage 1 needs http://LAN-IPv4/path; HTTPS unavailable")?;
        let (authority, path) = rest.split_once('/').ok_or("update URL needs a path")?;
        let (host, port) = match authority.split_once(':') {
            Some((host, port)) => (
                host,
                port.parse::<u16>().map_err(|_| "invalid update port")?,
            ),
            None => (authority, 80),
        };
        let ip = ipv4(host)?;
        if port == 0
            || !(ip[0] == 10
                || (ip[0] == 172 && (16..=31).contains(&ip[1]))
                || (ip[0] == 192 && ip[1] == 168)
                || ip == [127, 0, 0, 1])
        {
            return Err("stage 1 update host must be a LAN IPv4 address");
        }
        if path.is_empty()
            || !path
                .bytes()
                .all(|b| b.is_ascii_alphanumeric() || b"/._-".contains(&b))
            || path
                .split('/')
                .any(|p| p == "." || p == ".." || p.is_empty())
        {
            return Err("invalid update URL path");
        }
        Ok(Self {
            ip,
            port,
            authority: Text::new(authority)?,
            path: Text::new(path)?,
        })
    }
    pub fn sibling(&self, name: &str) -> Result<Self> {
        let prefix = self.path.as_str().rsplit_once('/').map_or("", |(p, _)| p);
        let p = if prefix.is_empty() {
            alloc::string::String::from(name)
        } else {
            alloc::format!("{prefix}/{name}")
        };
        Ok(Self {
            path: Text::new(&p)?,
            ..*self
        })
    }
}
/// Response is fed incrementally into caller-owned staging memory.
pub struct Response {
    header: [u8; 2048],
    used: usize,
    pub received: usize,
    pub length: Option<usize>,
    limit: usize,
    expected: Option<usize>,
}
impl Response {
    pub fn new(limit: usize, expected: Option<usize>) -> Self {
        Self {
            header: [0; 2048],
            used: 0,
            received: 0,
            length: None,
            limit,
            expected,
        }
    }
    pub fn feed(&mut self, bytes: &[u8], out: &mut [u8]) -> Result<()> {
        let mut at = 0;
        while self.length.is_none() && at < bytes.len() {
            if self.used == self.header.len() {
                return Err("HTTP header too large");
            }
            self.header[self.used] = bytes[at];
            self.used += 1;
            at += 1;
            if self.header[..self.used].ends_with(b"\r\n\r\n") {
                self.parse()?;
            }
        }
        if let Some(n) = self.length {
            let b = &bytes[at..];
            let end = self.received.checked_add(b.len()).ok_or("HTTP overflow")?;
            if end > n || end > out.len() {
                return Err("HTTP body exceeds declared length");
            }
            out[self.received..end].copy_from_slice(b);
            self.received = end;
        }
        Ok(())
    }
    fn parse(&mut self) -> Result<()> {
        let text =
            core::str::from_utf8(&self.header[..self.used]).map_err(|_| "invalid HTTP header")?;
        let mut lines = text.split("\r\n");
        let status = lines.next().ok_or("missing HTTP status")?;
        if !(status.starts_with("HTTP/1.0 200 ") || status.starts_with("HTTP/1.1 200 ")) {
            return Err("HTTP status is not 200");
        }
        let mut length = None;
        for line in lines.filter(|s| !s.is_empty()) {
            let (name, value) = line.split_once(':').ok_or("invalid HTTP field")?;
            if name.eq_ignore_ascii_case("transfer-encoding")
                || name.eq_ignore_ascii_case("content-encoding")
            {
                return Err("encoded HTTP response refused");
            }
            if name.eq_ignore_ascii_case("content-length") {
                let value = value.trim();
                if length.is_some()
                    || value.is_empty()
                    || !value.bytes().all(|b| b.is_ascii_digit())
                {
                    return Err("invalid HTTP length");
                }
                length = Some(value.parse::<usize>().map_err(|_| "invalid HTTP length")?);
            }
        }
        let n = length.ok_or("HTTP Content-Length required")?;
        if n == 0 || n > self.limit || self.expected.is_some_and(|e| e != n) {
            return Err("unexpected HTTP length");
        }
        self.length = Some(n);
        Ok(())
    }
    pub fn complete(&self) -> bool {
        self.length == Some(self.received)
    }
    pub fn finish(&self) -> Result<usize> {
        if self.complete() {
            Ok(self.received)
        } else {
            Err("interrupted download; active release unchanged")
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn urls_are_lan_only_and_cannot_inject_requests_or_escape_the_release_directory() {
        let u = Url::parse("http://10.1.2.3:8080/releases/manifest.bin").unwrap();
        assert_eq!(u.port, 8080);
        assert_eq!(
            u.sibling("abcd.img").unwrap().path.as_str(),
            "releases/abcd.img"
        );
        for s in [
            "https://10.1.2.3/manifest.bin",
            "http://example.test/m",
            "http://8.8.8.8/m",
            "http://10.1.2.3:0/m",
            "http://10.1.2.3/../m",
            "http://10.1.2.3/m?x",
            "http://10.1.2.3/m\r\nX: yes",
            "http://user:secret@10.1.2.3/m",
        ] {
            assert!(Url::parse(s).is_err(), "{s}");
        }
    }
    #[test]
    fn malformed_overlong_redirected_or_encoded_responses_are_refused() {
        for head in [
            "HTTP/1.0 302 Found\r\nContent-Length: 3\r\n\r\nabc",
            "HTTP/1.0 200 OK\r\n\r\nabc",
            "HTTP/1.0 200 OK\r\nContent-Length: 3\r\nContent-Length: 3\r\n\r\nabc",
            "HTTP/1.0 200 OK\r\nContent-Length: 10000\r\n\r\n",
            "HTTP/1.0 200 OK\r\nContent-Length: 3\r\nTransfer-Encoding: chunked\r\n\r\nabc",
            "HTTP/1.0 200 OK\r\nContent-Length: 3\r\nContent-Encoding: gzip\r\n\r\nabc",
            "HTTP/1.0 200 OK\r\nContent-Length: 3\r\n\r\nabcd",
        ] {
            assert!(
                Response::new(10, Some(3))
                    .feed(head.as_bytes(), &mut [0; 10])
                    .is_err(),
                "{head}"
            );
        }
        assert!(
            Response::new(10, None)
                .feed(&[b'A'; 2049], &mut [0; 10])
                .is_err()
        );
        let wire = b"HTTP/1.1 200 OK\r\ncontent-length: 3\r\n\r\nabc";
        for split in 0..=wire.len() {
            let mut r = Response::new(3, Some(3));
            let mut out = [0; 3];
            r.feed(&wire[..split], &mut out).unwrap();
            r.feed(&wire[split..], &mut out).unwrap();
            assert_eq!(r.finish(), Ok(3));
            assert_eq!(&out, b"abc");
        }
    }
}
