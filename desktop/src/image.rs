use std::io::{self, ErrorKind};

pub const MAX_IMAGE: usize = 0x100_0000 - 0x8_0000;
pub const MAX_FRAME: usize = 32 << 20;

pub fn invalid(message: impl Into<String>) -> io::Error {
    io::Error::new(ErrorKind::InvalidData, message.into())
}

const CRC_TABLE: [u32; 256] = {
    let mut table = [0; 256];
    let mut i = 0;
    while i < 256 {
        let mut crc = i as u32;
        let mut bit = 0;
        while bit < 8 {
            crc = (crc >> 1) ^ (0xedb8_8320 & 0u32.wrapping_sub(crc & 1));
            bit += 1;
        }
        table[i] = crc;
        i += 1;
    }
    table
};

/// IEEE CRC-32, the same convention as zlib.crc32 and hv_core::crc32.
pub fn crc32(bytes: &[u8]) -> u32 {
    let mut crc = !0u32;
    for &b in bytes {
        crc = (crc >> 8) ^ CRC_TABLE[((crc ^ b as u32) & 255) as usize];
    }
    !crc
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Geometry {
    pub width: usize,
    pub height: usize,
    pub stride: usize,
}

impl Geometry {
    pub fn byte_len(self) -> io::Result<usize> {
        let n = self
            .stride
            .checked_mul(self.height)
            .ok_or_else(|| invalid("LCD size overflow"))?;
        if self.width == 0
            || self.height == 0
            || self.width > 4096
            || self.height > 4096
            || self.stride < self.width * 2
            || n > MAX_FRAME
        {
            return Err(invalid("LCD is unavailable or its geometry is invalid"));
        }
        Ok(n)
    }

    /// Guest RGB565 and the picker's 0x00RRGGBB framebuffer, both little endian.
    pub fn decode(self, raw: &[u8]) -> io::Result<Vec<u8>> {
        if raw.len() != self.byte_len()? {
            return Err(invalid("short LCD frame"));
        }
        let mut rgb = Vec::with_capacity(self.width * self.height * 3);
        for row in raw.chunks_exact(self.stride) {
            if self.stride >= self.width * 4 {
                for p in row[..self.width * 4].chunks_exact(4) {
                    rgb.extend_from_slice(&[p[2], p[1], p[0]]);
                }
            } else {
                for p in row[..self.width * 2].chunks_exact(2) {
                    let v = u16::from_le_bytes([p[0], p[1]]) as u32;
                    rgb.extend_from_slice(&[
                        ((v >> 11) * 255 / 31) as u8,
                        (((v >> 5) & 63) * 255 / 63) as u8,
                        ((v & 31) * 255 / 31) as u8,
                    ]);
                }
            }
        }
        Ok(rgb)
    }
}

pub fn valid_tag(tag: &str) -> bool {
    !tag.is_empty()
        && tag.len() <= 64
        && tag
            .bytes()
            .all(|c| c.is_ascii_alphanumeric() || b"._-".contains(&c))
}

fn record(kind: &[u8; 4], data: &[u8]) -> Vec<u8> {
    let mut out = b"IHVX".to_vec();
    out.extend_from_slice(&(data.len() as u32).to_le_bytes());
    out.extend_from_slice(&crc32(data).to_le_bytes());
    out.extend_from_slice(kind);
    out.extend_from_slice(data);
    out.resize(out.len().next_multiple_of(16), 0);
    out
}

/// Match tools/tag_image.py without changing the selected file on disk.
pub fn tagged(mut image: Vec<u8>, tag: &str) -> io::Result<Vec<u8>> {
    if !valid_tag(tag) || image.is_empty() || image.len() > MAX_IMAGE {
        return Err(invalid("invalid image size or run tag"));
    }
    let stop = record(b"STOP", b"");
    let has_stop = image.ends_with(&stop);
    if has_stop {
        image.truncate(image.len() - stop.len());
    }
    image.extend(record(b"SESS", tag.as_bytes()));
    if has_stop {
        image.extend(stop);
    }
    if image.len() > MAX_IMAGE {
        return Err(invalid("tagged image runs into .bss"));
    }
    Ok(image)
}
