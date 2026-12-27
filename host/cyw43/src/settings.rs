//! Kernel-owned credential file; no general file API may expose this tree.
use crate::{Result, station::Credential};
use alloc::{string::String, vec::Vec};
pub const ROOT: &str = "/settings/wifi";
pub const FILE: &str = "/settings/wifi/networks";
pub fn private(path: &str) -> bool {
    // Defence at the read boundary too: callers do not all use fs::resolve.
    let mut parts = path.split('/').filter(|s| !s.is_empty() && *s != ".");
    matches!(
        (parts.next(), parts.next()),
        (Some("settings"), Some("wifi"))
    )
}
#[derive(Clone)]
pub struct Saved {
    pub country: [u8; 2],
    pub networks: Vec<Credential>,
}
impl Saved {
    pub fn empty(country: [u8; 2]) -> Result<Self> {
        if !country.iter().all(u8::is_ascii_uppercase) {
            return Err("wifi: country must be two uppercase letters");
        }
        Ok(Self {
            country,
            networks: Vec::new(),
        })
    }
    pub fn remember(&mut self, c: Credential) {
        self.networks.retain(|old| old.ssid != c.ssid);
        self.networks.insert(0, c);
        self.networks.truncate(8);
    }
    pub fn forget(&mut self, ssid: &[u8]) {
        self.networks.retain(|c| c.ssid != ssid);
    }
    pub fn encode(&self) -> Vec<u8> {
        let mut b = b"ZWF1".to_vec();
        b.extend_from_slice(&self.country);
        b.push(self.networks.len() as u8);
        for c in &self.networks {
            b.push(c.ssid.len() as u8);
            b.extend_from_slice(&c.ssid);
            b.extend_from_slice(&c.pmk);
        }
        b
    }
    pub fn decode(b: &[u8]) -> Result<Self> {
        if b.len() < 7 || b[..4] != *b"ZWF1" || b[6] > 8 {
            return Err("wifi: invalid saved networks");
        }
        let mut s = Self::empty([b[4], b[5]])?;
        let mut at = 7;
        for _ in 0..b[6] {
            let n = *b.get(at).ok_or("wifi: short credential")? as usize;
            at += 1;
            if !(1..=32).contains(&n) {
                return Err("wifi: invalid saved SSID");
            }
            let ssid = b.get(at..at + n).ok_or("wifi: short SSID")?.to_vec();
            at += n;
            let pmk: [u8; 68] = b
                .get(at..at + 68)
                .ok_or("wifi: short passphrase")?
                .try_into()
                .unwrap();
            at += 68;
            let size = u16::from_le_bytes([pmk[0], pmk[1]]) as usize;
            if size > 63 || pmk[2..4] != [1, 0] || (size != 0 && size < 8) {
                return Err("wifi: invalid passphrase format");
            }
            let checked = Credential::new(&ssid, &pmk[4..4 + size])?;
            if checked.pmk != pmk || s.networks.iter().any(|c| c.ssid == ssid) {
                return Err("wifi: noncanonical credential");
            }
            s.networks.push(checked);
        }
        if at != b.len() {
            return Err("wifi: trailing credential bytes");
        }
        Ok(s)
    }
}
/// Text is only presentation; binary SSIDs never become paths or control lines.
pub fn display_ssid(b: &[u8]) -> String {
    b.iter()
        .map(|b| {
            if (0x20..=0x7e).contains(b) {
                *b as char
            } else {
                '?'
            }
        })
        .collect()
}
