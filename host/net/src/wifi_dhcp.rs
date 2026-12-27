//! Small recovery-LAN DHCP server (RFC 2131/2132), eight bounded leases.
//! No router or DNS is advertised: this link only reaches the Pi itself.
use crate::wifi_manager::AP_ADDR;
use alloc::vec::Vec;

#[derive(Clone, Copy)]
struct Lease {
    mac: [u8; 6],
    until: u64,
}
pub struct Server {
    leases: [Lease; 8],
}
impl Default for Server {
    fn default() -> Self {
        Self::new()
    }
}
impl Server {
    pub const fn new() -> Self {
        Self {
            leases: [Lease {
                mac: [0; 6],
                until: 0,
            }; 8],
        }
    }
    pub fn reply(&mut self, b: &[u8], now: u64) -> Option<Vec<u8>> {
        if b.len() < 240
            || b[..3] != [1, 1, 6]
            || b[236..240] != [99, 130, 83, 99]
            || b[28] & 1 != 0
        {
            return None;
        }
        let mac: [u8; 6] = b[28..34].try_into().ok()?;
        if mac == [0; 6] {
            return None;
        }
        let (mut kind, mut requested, mut server) = (None, None, None);
        let mut at = 240;
        while at < b.len() {
            let tag = b[at];
            at += 1;
            if tag == 255 {
                break;
            }
            if tag == 0 {
                continue;
            }
            let n = *b.get(at)? as usize;
            at += 1;
            let v = b.get(at..at + n)?;
            at += n;
            match (tag, n) {
                (53, 1) => {
                    if kind.replace(v[0]).is_some() {
                        return None;
                    }
                }
                (50, 4) => requested = Some(<[u8; 4]>::try_from(v).ok()?),
                (54, 4) => server = Some(<[u8; 4]>::try_from(v).ok()?),
                _ => {}
            }
        }
        if server.is_some_and(|s| s != AP_ADDR) {
            return None;
        }
        let kind = kind?;
        let old = self.leases.iter().position(|l| l.mac == mac);
        if kind == 7 || kind == 4 {
            if let Some(i) = old {
                self.leases[i].until = 0;
            }
            return None;
        }
        if !matches!(kind, 1 | 3 | 8) {
            return None;
        }
        let i = old.or_else(|| self.leases.iter().position(|l| l.until <= now))?;
        let addr = [192, 168, 4, 100 + i as u8];
        let requested =
            requested.or_else(|| (b[12..16] != [0; 4]).then(|| b[12..16].try_into().unwrap()));
        let nak = kind == 3 && requested.is_some_and(|a| a != addr);
        let mut r = alloc::vec![0;240];
        r[..3].copy_from_slice(&[2, 1, 6]);
        r[4..12].copy_from_slice(&b[4..12]);
        r[10..12].copy_from_slice(&0x8000u16.to_be_bytes()); // broadcast, including NAK
        if !nak && kind != 8 {
            r[16..20].copy_from_slice(&addr);
            self.leases[i] = Lease {
                mac,
                until: now + 3_600_000,
            };
        }
        r[20..24].copy_from_slice(&AP_ADDR);
        r[28..44].copy_from_slice(&b[28..44]);
        r[236..240].copy_from_slice(&[99, 130, 83, 99]);
        r.extend_from_slice(&[
            53,
            1,
            if nak {
                6
            } else if kind == 1 {
                2
            } else {
                5
            },
            54,
            4,
        ]);
        r.extend_from_slice(&AP_ADDR);
        if !nak {
            r.extend_from_slice(&[1, 4, 255, 255, 255, 0]);
            if kind != 8 {
                r.extend_from_slice(&[51, 4]);
                r.extend_from_slice(&3600u32.to_be_bytes());
            }
        }
        r.push(255);
        r.resize(r.len().max(300), 0);
        Some(r)
    }
}
