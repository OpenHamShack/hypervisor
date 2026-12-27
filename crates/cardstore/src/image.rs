//! Standalone v2 images shared by RAM boot, card and USB loaders.
//! The entry branches over a fixed descriptor; packers patch its offset
//! and length. All offsets are relative to LOAD (notes/payload.md).
use hv_core::crc32;

pub const LOAD: usize = 0x80000;
pub const CODE_MAX: usize = 16 << 20;
pub const BSS: usize = 0x3000000;
pub const IMAGE_MAX: usize = BSS - LOAD;
pub const PAYLOAD_MAX: usize = 16 << 20;
pub const HEADER_LEN: usize = 32;
pub const MAGIC: &[u8; 8] = b"IHVIMG02";
pub const RAW: &[u8; 4] = b"IHF2";
pub const ZLIB: &[u8; 4] = b"IHZ2";
pub const FLASH: u32 = 1;
pub const INSTALL: u32 = 2;
pub const STANDBY: u32 = 3;
pub const OLD_LAYOUT: &str = "old or unsupported image layout; rebuild the picker and every radio image together";

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Layout {
    pub code: usize,
    pub payload: usize,
    pub len: usize,
    pub kind: u32,
}

fn word(b: &[u8], at: usize) -> u32 {
    u32::from_le_bytes(b[at..at + 4].try_into().unwrap())
}

/// A bare launcher stored as a zboot slot kernel, without packed records.
pub fn validate_code(b: &[u8]) -> Result<(), &'static str> {
    if b.len() < HEADER_LEN || &b[8..16] != MAGIC {
        return Err(OLD_LAYOUT);
    }
    if b.len() > CODE_MAX || word(b, 16) as usize != b.len() || b[20..32].iter().any(|&v| v != 0) {
        return Err("invalid bare image code length");
    }
    Ok(())
}

impl Layout {
    /// Decode just the first 32 bytes before trusting any pointer.
    pub fn decode(b: &[u8]) -> Result<Self, &'static str> {
        if b.len() < HEADER_LEN || &b[8..16] != MAGIC {
            return Err(OLD_LAYOUT);
        }
        let s = Self { code: word(b, 16) as usize, payload: word(b, 20) as usize,
                       len: word(b, 24) as usize, kind: word(b, 28) };
        if !(HEADER_LEN..=CODE_MAX).contains(&s.code) {
            return Err("invalid image code length");
        }
        if s.payload != s.code.next_multiple_of(4096) || s.len > IMAGE_MAX || s.len < s.payload + 16 {
            return Err("invalid image payload bounds");
        }
        if !matches!(s.kind, FLASH | INSTALL | STANDBY) {
            return Err("image has no packed payload");
        }
        Ok(s)
    }
}

/// Check the full format before writing a card or asking zboot to run it.
/// CRCs cover carried bytes; hv separately bounds and checks inflation.
pub fn validate(b: &[u8], kind: u32) -> Result<Layout, &'static str> {
    validate_with(b, kind, || {})
}

/// Validate with bounded service points while checking large payload CRCs.
/// The callback must leave `b` immutable for the duration of validation.
pub fn validate_with(b: &[u8], kind: u32, mut service: impl FnMut()) -> Result<Layout, &'static str> {
    fn crc(bytes: &[u8], service: &mut impl FnMut()) -> u32 {
        let mut sum=0;
        for chunk in bytes.chunks(64*1024) {service();sum=crc32::update(sum,chunk);}
        sum
    }
    let s = Layout::decode(b)?;
    if s.len != b.len() || s.kind != kind {
        return Err("image length or payload kind mismatch");
    }
    if b[s.code..s.payload].iter().any(|&v| v != 0) {
        return Err("nonzero bytes in code alignment gap");
    }
    let mut at = s.payload;
    if kind == FLASH {
        if &b[at..at + 4] != RAW && &b[at..at + 4] != ZLIB {
            return Err(OLD_LAYOUT);
        }
        let n = word(b, at + 4) as usize;
        let end = at + 16 + n.next_multiple_of(16);
        if n > PAYLOAD_MAX || end > b.len() || word(b, at + 12) != 0x18000000 {
            return Err("invalid flash payload bounds");
        }
        if crc(&b[at + 16..at + 16 + n], &mut service) != word(b, at + 8) {
            return Err("flash payload CRC mismatch");
        }
        at = end;
    }
    while at + 16 <= b.len() {
        service();
        let n = word(b, at + 4) as usize;
        let end = at + 16 + n.next_multiple_of(16);
        if &b[at..at + 4] != b"IHVX" || end > b.len() {
            break;
        }
        if crc(&b[at + 16..at + 16 + n], &mut service) != word(b, at + 8) {
            return Err("extra record CRC mismatch");
        }
        if &b[at + 12..at + 16] == b"STOP" && n == 0 && end == b.len() {
            return Ok(s);
        }
        at = end;
    }
    Err("image has no final STOP record")
}

/// After appending picker/tag records, keep the descriptor's extent exact.
pub fn set_len(b: &mut [u8]) {
    let len = b.len() as u32;
    b[24..28].copy_from_slice(&len.to_le_bytes());
}

#[cfg(any(test, feature = "testkit"))]
pub fn code_fixture(size: usize) -> alloc::vec::Vec<u8> {
    let mut b = alloc::vec![0x5a; size];
    b[8..16].copy_from_slice(MAGIC);
    b[16..20].copy_from_slice(&(size as u32).to_le_bytes());
    b[20..32].fill(0);
    b
}

#[cfg(any(test, feature = "testkit"))]
pub fn fixture(size: usize, fill: u8) -> alloc::vec::Vec<u8> {
    let mut b = alloc::vec![fill; size.max(4096 + 32).next_multiple_of(16)];
    b[8..16].copy_from_slice(MAGIC);
    for (at, w) in [(16, 4096), (20, 4096), (28, FLASH)] {
        b[at..at + 4].copy_from_slice(&w.to_le_bytes());
    }
    b[4096..4112].fill(0);
    b[4096..4100].copy_from_slice(RAW);
    b[4108..4112].copy_from_slice(&0x18000000u32.to_le_bytes());
    let n = b.len();
    // Fill the rest with one opaque record and STOP.
    if n > 4128 {
        let data = b[4128..n - 16].to_vec();
        crate::handoff::put_record(&mut b[4112..], b"TEST", &data);
    }
    crate::handoff::put_record(&mut b[n - 16..], b"STOP", &[]);
    set_len(&mut b);
    b
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn full_16_mib_raw_flash_fits_after_a_full_code_slot() {
        let at = CODE_MAX;
        let mut b = alloc::vec![0u8; at + 16 + PAYLOAD_MAX + 16];
        b[8..16].copy_from_slice(MAGIC);
        b[16..20].copy_from_slice(&(CODE_MAX as u32).to_le_bytes());
        b[20..24].copy_from_slice(&(at as u32).to_le_bytes());
        b[28..32].copy_from_slice(&FLASH.to_le_bytes());
        b[at..at + 4].copy_from_slice(RAW);
        b[at + 4..at + 8].copy_from_slice(&(PAYLOAD_MAX as u32).to_le_bytes());
        b[at + 12..at + 16].copy_from_slice(&0x18000000u32.to_le_bytes());
        b[at + 16..at + 16 + PAYLOAD_MAX].fill(0xa5);
        let crc = crc32::update(0, &b[at + 16..at + 16 + PAYLOAD_MAX]);
        b[at + 8..at + 12].copy_from_slice(&crc.to_le_bytes());
        crate::handoff::put_record(&mut b[at + 16 + PAYLOAD_MAX..], b"STOP", &[]);
        set_len(&mut b);
        assert_eq!(validate(&b, FLASH).unwrap().payload, CODE_MAX);
        assert!(LOAD + b.len() < BSS);
        assert_eq!(crate::handoff::Mailbox { image: crate::handoff::STAGING as u64, len: b.len() as u32, crc: 0 }.check(), Ok(()));
    }

    #[test]
    fn rejects_old_layout_and_checks_extent_crc_and_stop() {
        assert_eq!(validate(&[0; 8192], FLASH), Err(OLD_LAYOUT));
        let b = fixture(8192, 7);
        assert_eq!(validate(&b, FLASH).unwrap().payload, 4096);
        for at in [8, 16, 20, 24, 28, 4096, 4108, 4150, b.len() - 1] {
            let mut bad = b.clone(); bad[at] ^= 1;
            assert!(validate(&bad, FLASH).is_err(), "corruption at {at}");
        }
        assert!(validate(&b[..b.len() - 16], FLASH).is_err());
    }
}

#[cfg(test)]
mod cooperative_tests {
    use super::*;
    #[test]
    fn large_record_validation_services_network_and_still_checks_payload_crc() {
        let mut b=fixture(5*1024*1024,0x29);
        let mut calls=0;
        assert_eq!(validate_with(&b,FLASH,||calls+=1),validate(&b,FLASH));
        assert!(calls>=5*1024*1024/(64*1024));
        b[100_000]^=1;
        assert_eq!(validate_with(&b,FLASH,||{}),Err("extra record CRC mismatch"));
    }
}
