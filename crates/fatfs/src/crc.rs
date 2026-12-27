//! CRC-32 (IEEE, as zlib's), under the names the sibling kernel's `mathkit::crc`
//! gives it, which the ported files call. hv_core's is the one icom-hv already
//! checks images with, so a frame's CRC here and the control port's are
//! one function.

pub fn update(crc: u32, bytes: &[u8]) -> u32 {
    hv_core::crc32::update(crc, bytes)
}

pub fn crc32(bytes: &[u8]) -> u32 {
    update(0, bytes)
}
