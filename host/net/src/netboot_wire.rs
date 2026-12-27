//! No-allocation network-loader wire format, shared with the bare-metal loader.
//! The SD loader's RAM-boot source flag alone is not a write policy.
pub const MARKER: u32 = 0x4e42_5431;
pub const DESCRIPTOR: usize = 256;
pub const NOTE: usize = 0x72000;
pub const LOADER: usize = 0x4000000;
pub const STUB: usize = 4096;
pub const LOAD: usize = 0x80000;
pub const IMAGE_MAX: usize = 0x3000000 - LOAD;
pub const STAGING: usize = 0x30000000;
pub const READ_ONLY: &str = "netboot is read-only; export settings explicitly to the build host";
pub type Result<T> = core::result::Result<T, &'static str>;

pub fn crc(bytes: &[u8]) -> u32 {
    let mut value = !0u32;
    for byte in bytes {
        value ^= *byte as u32;
        for _ in 0..8 {
            value = (value >> 1) ^ (0xedb8_8320 & 0u32.wrapping_sub(value & 1));
        }
    }
    !value
}
fn word(b: &[u8], at: usize) -> u32 {
    u32::from_le_bytes(b[at..at + 4].try_into().unwrap())
}
pub fn marked(image: &[u8]) -> bool {
    image.len() >= 32 && word(image, 4) == MARKER && &image[8..16] == b"IHVIMG02"
}

pub struct Descriptor<'a> {
    pub picker_len: usize,
    pub picker_crc: u32,
    pub url: &'a str,
}
impl<'a> Descriptor<'a> {
    pub fn parse(b: &'a [u8]) -> Result<Self> {
        if b.len() != DESCRIPTOR || &b[..8] != b"IHVNBL01" || crc(&b[..252]) != word(b, 252) {
            return Err("invalid network loader descriptor");
        }
        let len = word(b, 8) as usize;
        let end = b[16..176].iter().position(|v| *v == 0).ok_or("unterminated boot URL")?;
        let url = core::str::from_utf8(&b[16..16 + end]).map_err(|_| "invalid boot URL")?;
        if !(32..=IMAGE_MAX).contains(&len) || !url.starts_with("http://") || !url.ends_with("/catalog.bin") || b[16 + end..252].iter().any(|v| *v != 0) {
            return Err("invalid network loader bounds or URL");
        }
        Ok(Self { picker_len: len, picker_crc: word(b, 12), url })
    }
}

/// Only this layer's dedicated staging region, never arbitrary physical memory.
pub fn mailbox(b: &[u8]) -> Option<(usize, usize, u32)> {
    if b.len() != 32 || &b[..8] != b"NCNETBT\x01" || crc(&b[..28]) != word(b, 28)
        || b[24..28] != [0; 4] || u64::from_le_bytes(b[8..16].try_into().ok()?) != STAGING as u64 {
        return None;
    }
    let len = word(b, 16) as usize;
    (32..=IMAGE_MAX).contains(&len).then_some((STAGING, len, word(b, 20)))
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Catalog {
    pub entries: [(usize, u32); 4],
}
impl Catalog {
    pub fn parse(b: &[u8]) -> Result<Self> {
        if b.len() != 40 || &b[..8] != b"IHVNBC01" {
            return Err("invalid netboot catalog");
        }
        let mut entries = [(0, 0); 4];
        for (i, entry) in entries.iter_mut().enumerate() {
            *entry = (word(b, 8 + 8 * i) as usize, word(b, 12 + 8 * i));
            if entry.0 > IMAGE_MAX - (1 << 20) || (entry.0 != 0 && entry.0 < 32) || (entry.0 == 0 && entry.1 != 0) {
                return Err("invalid netboot catalog image bounds");
            }
        }
        Ok(Self { entries })
    }
    pub fn mask(&self) -> u32 {
        self.entries.iter().enumerate().fold(0, |mask, (i, e)| mask | ((e.0 != 0) as u32) << i)
    }
}


/// Shared with zboot_slots::policy. Refresh this on every network handoff so
/// warm RAM cannot retain a USB/SD identity from the fixed-bank loader.
pub const POLICY: usize = 0x70060;
pub fn network_policy() -> [u8; 32] {
    let mut b = [0; 32];
    b[..8].copy_from_slice(b"IHVMODE2");
    b[8..12].copy_from_slice(&2u32.to_le_bytes());
    let checksum = crc(&b[..28]);
    b[28..].copy_from_slice(&checksum.to_le_bytes());
    b
}
