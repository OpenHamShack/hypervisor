//! Public Wi-Fi protocol fields. SSIDs are hex on the wire so spaces,
//! non-UTF8 bytes and line breaks cannot become control syntax.
use crate::image::invalid;
use std::io;

pub fn hex(b: &[u8]) -> String {
    b.iter().map(|b| format!("{b:02x}")).collect()
}
pub fn unhex(s: &str) -> io::Result<Vec<u8>> {
    if s.is_empty() || s.len() > 64 || s.len() % 2 != 0 || !s.is_ascii() {
        return Err(invalid("bad Wi-Fi SSID"));
    }
    (0..s.len())
        .step_by(2)
        .map(|i| u8::from_str_radix(&s[i..i + 2], 16).map_err(|_| invalid("bad Wi-Fi SSID")))
        .collect()
}
pub fn display(ssid: &[u8]) -> String {
    String::from_utf8_lossy(ssid)
        .chars()
        .map(|c| if c.is_control() { '�' } else { c })
        .collect()
}
#[derive(Clone, Debug)]
pub struct Status {
    pub mode: String,
    pub ssid: Vec<u8>,
    pub rssi: Option<i32>,
    pub address: std::net::Ipv4Addr,
    pub scanning: bool,
}
impl Status {
    pub fn parse(s: &str) -> io::Result<Self> {
        let field = |key| {
            s.split_ascii_whitespace()
                .find_map(|w| w.strip_prefix(key))
                .ok_or_else(|| invalid("incomplete Wi-Fi status"))
        };
        let ssid = field("ssid=")?;
        let rssi = field("rssi=")?;
        Ok(Self {
            mode: field("mode=")?.into(),
            ssid: if ssid == "-" {
                Vec::new()
            } else {
                unhex(ssid)?
            },
            rssi: if rssi == "unknown" {
                None
            } else {
                Some(rssi.parse().map_err(|_| invalid("bad Wi-Fi RSSI"))?)
            },
            address: field("address=")?
                .parse()
                .map_err(|_| invalid("bad Wi-Fi address"))?,
            scanning: field("scanning=")? == "1",
        })
    }
}
#[derive(Clone, Debug)]
pub struct Network {
    pub ssid: Vec<u8>,
    pub rssi: i16,
    pub channel: u16,
    pub security: String,
}
#[derive(Clone, Debug)]
pub struct Snapshot {
    pub status: Status,
    pub saved: Vec<Vec<u8>>,
    pub networks: Vec<Network>,
    pub scanning: bool,
}
pub fn scan(s: &str) -> io::Result<(bool, Vec<Network>)> {
    let mut words = s.split_ascii_whitespace().skip(1);
    let busy = match words.next() {
        Some("scanning=1") => true,
        Some("scanning=0") => false,
        _ => return Err(invalid("bad Wi-Fi scan")),
    };
    let mut networks = Vec::new();
    for word in words {
        if networks.len() == 32 {
            return Err(invalid("too many scan results"));
        }
        let mut w = word.split(',');
        let ssid = unhex(w.next().ok_or_else(|| invalid("bad Wi-Fi scan SSID"))?)?;
        let rssi = w
            .next()
            .and_then(|s| s.parse().ok())
            .ok_or_else(|| invalid("bad scan RSSI"))?;
        let channel = w
            .next()
            .and_then(|s| s.parse().ok())
            .ok_or_else(|| invalid("bad scan channel"))?;
        let security = w
            .next()
            .filter(|s| matches!(*s, "open" | "wpa2" | "unsupported"))
            .ok_or_else(|| invalid("bad scan security"))?
            .into();
        if w.next().is_some() {
            return Err(invalid("bad Wi-Fi scan fields"));
        }
        networks.push(Network {
            ssid,
            rssi,
            channel,
            security,
        });
    }
    Ok((busy, networks))
}

pub fn body(country: [u8; 2], ssid: &[u8], key: &[u8]) -> io::Result<Vec<u8>> {
    if !country.iter().all(u8::is_ascii_uppercase)
        || !(1..=32).contains(&ssid.len())
        || (!key.is_empty()
            && (!(8..=63).contains(&key.len()) || !key.iter().all(|b| (32..=126).contains(b))))
    {
        return Err(invalid(
            "use a two-letter country, 1-32 byte SSID, and 8-63 ASCII key (empty for open)",
        ));
    }
    let mut b = country.to_vec();
    b.push(ssid.len() as u8);
    b.extend_from_slice(ssid);
    b.push(key.len() as u8);
    b.extend_from_slice(key);
    Ok(b)
}
