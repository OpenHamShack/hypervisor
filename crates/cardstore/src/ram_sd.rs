//! A host-loaded RAM card: separate 16-byte descriptor and sector image.
//! No host addresses are encoded here. The loader chooses reserved backing
//! and validates the length before forming a slice of it.

pub const MAGIC: [u8; 8] = *b"IHVSD001";
pub const HEADER: usize = 16;
pub const SECTOR: usize = 512;

/// Use whole 512 KiB units, exactly representable by either CSD format.
/// (The existing model presents a 64 MiB card as SDSC, with byte addresses.)
pub fn length(header: &[u8], capacity: usize) -> Result<usize, &'static str> {
    if header.len() != HEADER || header[..8] != MAGIC {
        return Err("RAM SD descriptor magic/length");
    }
    let blocks = u32::from_le_bytes(header[8..12].try_into().unwrap());
    if blocks == 0 || blocks % 1024 != 0 || u64::from(blocks) * SECTOR as u64 > capacity as u64 {
        return Err("RAM SD capacity");
    }
    Ok(blocks as usize * SECTOR)
}

pub fn validate(header: &[u8], data: &[u8]) -> Result<u32, &'static str> {
    if length(header, data.len())? != data.len() {
        return Err("RAM SD image length");
    }
    let crc = u32::from_le_bytes(header[12..16].try_into().unwrap());
    if hv_core::crc32::update(0, data) != crc {
        return Err("RAM SD CRC");
    }
    Ok((data.len() / SECTOR) as u32)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn header(data: &[u8]) -> [u8; HEADER] {
        let mut h = [0; HEADER];
        h[..8].copy_from_slice(&MAGIC);
        h[8..12].copy_from_slice(&((data.len() / SECTOR) as u32).to_le_bytes());
        h[12..].copy_from_slice(&hv_core::crc32::update(0, data).to_le_bytes());
        h
    }

    #[test]
    fn synthetic_sectors_and_corruption() {
        let mut data = vec![0; 1024 * SECTOR];
        data[..4].copy_from_slice(b"card");
        let h = header(&data);
        assert_eq!(length(&h, 64 << 20), Ok(data.len()));
        assert_eq!(validate(&h, &data), Ok(1024));
        data[511] ^= 1;
        assert_eq!(validate(&h, &data), Err("RAM SD CRC"));
        assert!(validate(&h, &data[..data.len() - SECTOR]).is_err());
        assert_eq!(validate(&h, &[data.as_slice(), data.as_slice()].concat()), Err("RAM SD image length"));
    }

    #[test]
    fn reject_before_slicing_backing() {
        let mut h = header(&vec![0; 1024 * SECTOR]);
        assert!(length(&h[..15], 64 << 20).is_err());
        assert!(length(&h, 1024).is_err());
        for blocks in [0, 1, 1023, 131073, u32::MAX] {
            h[8..12].copy_from_slice(&blocks.to_le_bytes());
            assert!(length(&h, 64 << 20).is_err(), "{blocks}");
        }
        h[8..12].copy_from_slice(&131072u32.to_le_bytes());
        assert_eq!(length(&h, 64 << 20), Ok(64 << 20));
        h[0] ^= 1;
        assert!(length(&h, 64 << 20).is_err());
    }
}
