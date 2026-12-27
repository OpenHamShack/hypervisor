//! Adapted from SQ6EMM's vendored MIT ic705_decode.py (2026 Dawid SQ6EMM).
//! See LICENSES/SQ6EMM-MIT.txt. Domain counters restart; aux1/2 share feedback.
use crate::{Code, Result, err, require};

pub fn feedback_decode(data: &[u8], base: usize, mut previous: u8) -> (Vec<u8>, u8) {
    let out = data
        .iter()
        .enumerate()
        .map(|(i, c)| {
            previous = c ^ previous.wrapping_add((base + i) as u8).wrapping_sub(0x19);
            previous
        })
        .collect();
    (out, previous)
}
pub fn feedback_encode(data: &[u8], base: usize, mut previous: u8) -> (Vec<u8>, u8) {
    let out = data
        .iter()
        .enumerate()
        .map(|(i, p)| {
            let c = p ^ previous.wrapping_add((base + i) as u8).wrapping_sub(0x19);
            previous = *p;
            c
        })
        .collect();
    (out, previous)
}
pub fn feedback_reverse(data: &[u8], base: usize, mut last: u8) -> (Vec<u8>, u8) {
    let mut out = vec![0; data.len()];
    for i in (0..data.len()).rev() {
        out[i] = last;
        last = (data[i] ^ last)
            .wrapping_sub((base + i) as u8)
            .wrapping_add(0x19);
    }
    (out, last)
}
/// Independent decoder used to verify the core compressor and decoder.
pub fn lzss_decode(data: &[u8], length: usize) -> Result<(Vec<u8>, usize)> {
    require(
        length > 0 && length <= 64 * 1024 * 1024,
        Code::E_CODEC,
        "unreasonable LZSS length",
    )?;
    let mut ring = [0; 4096];
    let (mut cursor, mut pos) = (0xfee, 0);
    let mut out = Vec::with_capacity(length);
    while out.len() < length {
        let flags = *data
            .get(pos)
            .ok_or_else(|| err(Code::E_CODEC, "truncated LZSS flags"))?;
        pos += 1;
        for bit in 0..8 {
            if out.len() == length {
                break;
            }
            let first = *data
                .get(pos)
                .ok_or_else(|| err(Code::E_CODEC, "truncated LZSS token"))?;
            pos += 1;
            let (index, count) = if flags & (1 << bit) != 0 {
                (0, 1)
            } else {
                let hi = *data
                    .get(pos)
                    .ok_or_else(|| err(Code::E_CODEC, "truncated LZSS reference"))?
                    as usize;
                pos += 1;
                (
                    first as usize | ((hi & 0xf0) << 4),
                    ((hi & 15) + 3).min(length - out.len()),
                )
            };
            for j in 0..count {
                let value = if flags & (1 << bit) != 0 {
                    first
                } else {
                    ring[(index + j) & 4095]
                };
                out.push(value);
                ring[cursor] = value;
                cursor = (cursor + 1) & 4095;
            }
        }
    }
    Ok((out, pos))
}
