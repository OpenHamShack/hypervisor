//! Just enough HTTP/1.1 to fetch one public document (the KiwiSDR
//! directory): a GET over plain TCP, Content-Length or chunked bodies, and
//! a few redirects. Plain http only, deliberately: the directory is served
//! over http, and a TLS stack would be the biggest dependency in the
//! emulator for one file. An https-only redirect is reported, not followed.

use std::io::{Read, Write};
use std::net::{TcpStream, ToSocketAddrs};
use std::time::Duration;

/// Bodies larger than this are refused (the directory is under 1 MB).
const LIMIT: usize = 8 << 20;

pub fn user_agent() -> String {
    format!("OpenHamShack-Emulator/{} (sdrsrc)", env!("CARGO_PKG_VERSION"))
}

/// "http://host[:port]/path" into its parts.
pub fn split_url(url: &str) -> Result<(String, u16, String), String> {
    let rest = url.strip_prefix("http://").ok_or_else(|| {
        if url.starts_with("https://") {
            "it needs a secure (https) connection, which this build doesn't make".to_string()
        } else {
            format!("\"{url}\" isn't a web address")
        }
    })?;
    let (hostport, path) = match rest.find('/') {
        Some(i) => (&rest[..i], &rest[i..]),
        None => (rest, "/"),
    };
    let (host, port) = match hostport.rsplit_once(':') {
        Some((h, p)) => (h, p.parse().map_err(|_| format!("bad port in \"{url}\""))?),
        None => (hostport, 80),
    };
    if host.is_empty() {
        return Err(format!("\"{url}\" has no host"));
    }
    Ok((host.to_string(), port, path.to_string()))
}

pub fn get(url: &str, timeout: Duration) -> Result<Vec<u8>, String> {
    let mut url = url.to_string();
    for _ in 0..4 {
        let (host, port, path) = split_url(&url)?;
        let addr = (host.as_str(), port)
            .to_socket_addrs()
            .map_err(|_| format!("can't find {host} (no internet connection?)"))?
            .next()
            .ok_or_else(|| format!("can't find {host}"))?;
        let mut s = TcpStream::connect_timeout(&addr, timeout).map_err(|e| format!("can't reach {host} ({e})"))?;
        s.set_read_timeout(Some(timeout)).ok();
        s.set_write_timeout(Some(timeout)).ok();
        let req = format!(
            "GET {path} HTTP/1.1\r\nHost: {host}\r\nUser-Agent: {}\r\nAccept: */*\r\nConnection: close\r\n\r\n",
            user_agent()
        );
        s.write_all(req.as_bytes()).map_err(|e| format!("{host} dropped the request ({e})"))?;
        let mut raw = Vec::new();
        s.take(LIMIT as u64 + 65_536)
            .read_to_end(&mut raw)
            .map_err(|e| format!("{host} stopped answering ({e})"))?;
        let (status, headers, body) = parse_response(&raw)?;
        if (300..400).contains(&status) {
            let loc = header(&headers, "location").ok_or("a redirect without a location")?;
            url = if loc.starts_with('/') { format!("http://{host}:{port}{loc}") } else { loc };
            continue;
        }
        if status != 200 {
            return Err(format!("{host} answered {status}"));
        }
        return Ok(body);
    }
    Err("too many redirects".into())
}

fn header(headers: &[(String, String)], name: &str) -> Option<String> {
    headers.iter().find(|(k, _)| k.eq_ignore_ascii_case(name)).map(|(_, v)| v.clone())
}

pub fn parse_response(raw: &[u8]) -> Result<(u16, Vec<(String, String)>, Vec<u8>), String> {
    let end = raw.windows(4).position(|w| w == b"\r\n\r\n").ok_or("the server's reply was cut short")?;
    let head = String::from_utf8_lossy(&raw[..end]);
    let mut lines = head.split("\r\n");
    let status: u16 = lines
        .next()
        .and_then(|l| l.split_whitespace().nth(1))
        .and_then(|c| c.parse().ok())
        .ok_or("the server's reply isn't HTTP")?;
    let headers: Vec<(String, String)> = lines
        .filter_map(|l| l.split_once(':').map(|(k, v)| (k.trim().to_string(), v.trim().to_string())))
        .collect();
    let body = &raw[end + 4..];
    let chunked = header(&headers, "transfer-encoding").is_some_and(|v| v.to_ascii_lowercase().contains("chunked"));
    let body = if chunked {
        dechunk(body)?
    } else if let Some(n) = header(&headers, "content-length").and_then(|v| v.parse::<usize>().ok()) {
        if body.len() < n {
            return Err("the download was cut short".into());
        }
        body[..n].to_vec()
    } else {
        body.to_vec()
    };
    if body.len() > LIMIT {
        return Err("the download is far bigger than expected".into());
    }
    Ok((status, headers, body))
}

fn dechunk(mut b: &[u8]) -> Result<Vec<u8>, String> {
    let mut out = Vec::new();
    loop {
        let eol = b.windows(2).position(|w| w == b"\r\n").ok_or("the download was cut short")?;
        let size = std::str::from_utf8(&b[..eol]).ok().and_then(|s| usize::from_str_radix(s.split(';').next()?.trim(), 16).ok());
        let size = size.ok_or("the download is garbled")?;
        b = &b[eol + 2..];
        if size == 0 {
            return Ok(out);
        }
        if b.len() < size + 2 || out.len() + size > LIMIT {
            return Err("the download was cut short".into());
        }
        out.extend_from_slice(&b[..size]);
        b = &b[size + 2..];
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::net::TcpListener;

    #[test]
    fn urls_split_and_https_is_refused_in_words() {
        assert_eq!(split_url("http://rx.example.net/list.js").unwrap(), ("rx.example.net".into(), 80, "/list.js".into()));
        assert_eq!(split_url("http://h:8073").unwrap(), ("h".into(), 8073, "/".into()));
        assert!(split_url("https://h/").unwrap_err().contains("secure"));
    }

    #[test]
    fn chunked_and_sized_bodies_decode() {
        let r = b"HTTP/1.1 200 OK\r\nTransfer-Encoding: chunked\r\n\r\n4\r\nWiki\r\n5;x=y\r\npedia\r\n0\r\n\r\n";
        assert_eq!(parse_response(r).unwrap().2, b"Wikipedia");
        let r = b"HTTP/1.0 200 OK\r\nContent-Length: 3\r\n\r\nabcdef";
        assert_eq!(parse_response(r).unwrap().2, b"abc");
        assert!(parse_response(b"HTTP/1.1 200 OK\r\nContent-Length: 9\r\n\r\nabc").is_err());
    }

    #[test]
    fn a_get_follows_a_redirect_and_sends_an_honest_user_agent() {
        let l = TcpListener::bind("127.0.0.1:0").unwrap();
        let port = l.local_addr().unwrap().port();
        let t = std::thread::spawn(move || {
            let mut agents = Vec::new();
            for reply in ["HTTP/1.1 301 Moved\r\nLocation: /b\r\n\r\n".to_string(), "HTTP/1.1 200 OK\r\nContent-Length: 2\r\n\r\nok".into()] {
                let (mut s, _) = l.accept().unwrap();
                let mut req = vec![0u8; 2048];
                let n = s.read(&mut req).unwrap();
                agents.push(String::from_utf8_lossy(&req[..n]).into_owned());
                s.write_all(reply.as_bytes()).unwrap();
            }
            agents
        });
        let body = get(&format!("http://127.0.0.1:{port}/a"), Duration::from_secs(5)).unwrap();
        assert_eq!(body, b"ok");
        let reqs = t.join().unwrap();
        assert!(reqs[0].starts_with("GET /a HTTP/1.1\r\n") && reqs[1].starts_with("GET /b "));
        assert!(reqs[0].contains("User-Agent: OpenHamShack-Emulator/"));
    }
}
