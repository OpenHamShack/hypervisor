//! Card-owned Wi-Fi configuration. Credentials deliberately have no Debug.
use alloc::{string::String, vec::Vec};
use cyw43::station::Credential;

pub const PATH: &str = "radios/wifi.lst";
pub const MAX: usize = 8;
pub const MAX_BYTES: usize = 1280;
pub const ADD_MAX: usize = 99;
pub type Result<T> = core::result::Result<T, &'static str>;

#[derive(Clone)]
pub struct Profile {
    pub country: [u8; 2],
    pub credential: Credential,
}
impl Profile {
    pub fn new(country: [u8; 2], ssid: &[u8], key: &[u8]) -> Result<Self> {
        if !country.iter().all(u8::is_ascii_uppercase) {
            return Err("wifi: country must be two capitals");
        }
        Ok(Self {
            country,
            credential: Credential::new(ssid, key)?,
        })
    }
    pub fn encode(&self) -> Vec<u8> {
        let c = &self.credential;
        let n = u16::from_le_bytes([c.pmk[0], c.pmk[1]]) as usize;
        let mut b = self.country.to_vec();
        b.push(c.ssid.len() as u8);
        b.extend_from_slice(&c.ssid);
        b.push(n as u8);
        b.extend_from_slice(&c.pmk[4..4 + n]);
        b
    }
    pub fn decode(b: &[u8]) -> Result<Self> {
        let n = *b.get(2).ok_or("wifi: short network body")? as usize;
        let ssid = b.get(3..3 + n).ok_or("wifi: short SSID")?;
        let k = *b.get(3 + n).ok_or("wifi: short network body")? as usize;
        let key = b.get(4 + n..4 + n + k).ok_or("wifi: short network body")?;
        if b.len() != 4 + n + k {
            return Err("wifi: trailing network bytes");
        }
        Self::new([b[0], b[1]], ssid, key)
    }
}

#[derive(Clone)]
pub struct Config {
    pub networks: Vec<Profile>,
    // Explicitly forgotten defaults stay forgotten across picker/radio boots.
    forgotten: Vec<Vec<u8>>,
    pub ap_key: Vec<u8>,
}
impl Config {
    pub fn new(ap_key: &[u8]) -> Result<Self> {
        check_ap_key(ap_key)?;
        Ok(Self {
            networks: Vec::new(),
            forgotten: Vec::new(),
            ap_key: ap_key.to_vec(),
        })
    }
    pub fn builtin(&mut self, p: Profile) {
        let ssid = &p.credential.ssid;
        if self.forgotten.contains(ssid) {
            return;
        }
        if self.networks.iter().any(|n|n.credential.ssid==*ssid){return;}
        if self.networks.len()<MAX {self.networks.push(p);}
    }

    pub fn add(&mut self, p: Profile) -> Result<()> {
        let ssid = &p.credential.ssid;
        if let Some(i) = self
            .networks
            .iter()
            .position(|n| n.credential.ssid == *ssid)
        {
            self.networks[i] = p;
        } else {
            if self.networks.len() == MAX {
                return Err("wifi: eight networks already saved; forget one first");
            }
            self.forgotten.retain(|s| s != ssid);
            self.networks.push(p);
        }
        Ok(())
    }
    pub fn forget(&mut self, ssid: &[u8]) -> Result<()> {
        let at = self
            .networks
            .iter()
            .position(|p| p.credential.ssid == ssid)
            .ok_or("wifi: SSID is not saved")?;
        self.networks.remove(at);
        // Only eight distinct image defaults need remembering; fail instead
        // of silently resurrecting one. Ordinary card profiles need no marker.
        Ok(())
    }
    pub fn suppress_builtin(&mut self, ssid: &[u8]) -> Result<()> {
        if !self.forgotten.iter().any(|s| s == ssid) {
            if self.forgotten.len() == MAX {
                return Err("wifi: too many forgotten image defaults");
            }
            self.forgotten.push(ssid.to_vec());
        }
        Ok(())
    }
    pub fn encode(&self) -> Vec<u8> {
        let mut b = b"IHWIFI01".to_vec();
        b.extend([
            self.networks.len() as u8,
            self.forgotten.len() as u8,
            self.ap_key.len() as u8,
        ]);
        b.extend_from_slice(&self.ap_key);
        for p in &self.networks {
            let profile = p.encode();
            b.push(profile.len() as u8);
            b.extend(profile);
        }
        for s in &self.forgotten {
            b.push(s.len() as u8);
            b.extend_from_slice(s);
        }
        b.extend_from_slice(&hv_core::crc32::update(0, &b).to_le_bytes());
        b
    }
    pub fn decode(b: &[u8]) -> Result<Self> {
        if b.len() < 15
            || b.len() > MAX_BYTES
            || &b[..8] != b"IHWIFI01"
            || b[8] as usize > MAX
            || b[9] as usize > MAX
        {
            return Err("wifi: invalid network list");
        }
        let end = b.len() - 4;
        if hv_core::crc32::update(0, &b[..end]).to_le_bytes() != b[end..] {
            return Err("wifi: damaged network list");
        }
        let mut at = 11;
        let mut field = |n: usize| -> Result<&[u8]> {
            let v = b
                .get(at..at + n)
                .filter(|_| at + n <= end)
                .ok_or("wifi: short network list")?;
            at += n;
            Ok(v)
        };
        let mut c = Self::new(field(b[10] as usize)?)?;
        for _ in 0..b[8] {
            let n = field(1)?[0] as usize;
            let p = Profile::decode(field(n)?)?;
            if c.networks
                .iter()
                .any(|v| v.credential.ssid == p.credential.ssid)
            {
                return Err("wifi: duplicate SSID");
            }
            c.networks.push(p);
        }
        for _ in 0..b[9] {
            let n = field(1)?[0] as usize;
            let s = field(n)?;
            if !(1..=32).contains(&n)
                || c.forgotten.iter().any(|v| v == s)
                || c.networks.iter().any(|p| p.credential.ssid == s)
            {
                return Err("wifi: invalid forgotten SSID");
            }
            c.forgotten.push(s.to_vec());
        }
        if at != end {
            return Err("wifi: trailing list bytes");
        }
        Ok(c)
    }
}
pub fn check_ap_key(key: &[u8]) -> Result<()> {
    if key.is_empty() {
        return Err("wifi: recovery AP requires WPA2");
    }
    Credential::new(b"recovery", key).map(|_| ())
}

/// Also protects FAT case aliases, repeated separators and dot components.
pub fn private(path: &str) -> bool {
    path.split(['/', '\\']).any(|p| {
        let p = p.trim_end_matches([' ', '.']);
        p.eq_ignore_ascii_case("wifi.lst")
            || p.eq_ignore_ascii_case("wifi.ap")
            || p.to_ascii_lowercase().starts_with("wifi.lst.")
    })
}
pub fn hex(bytes: &[u8]) -> String {
    use core::fmt::Write;
    let mut s = String::new();
    for b in bytes {
        let _ = write!(s, "{b:02x}");
    }
    s
}
pub fn unhex(s: &[u8]) -> Result<Vec<u8>> {
    if s.is_empty() || s.len() > 64 || !s.len().is_multiple_of(2) {
        return Err("wifi: invalid hex SSID");
    }
    let nibble = |b: u8| match b {
        b'0'..=b'9' => Ok(b - b'0'),
        b'a'..=b'f' => Ok(b - b'a' + 10),
        b'A'..=b'F' => Ok(b - b'A' + 10),
        _ => Err("wifi: invalid hex SSID"),
    };
    s.chunks_exact(2)
        .map(|b| Ok(nibble(b[0])? * 16 + nibble(b[1])?))
        .collect()
}
