//! The two reversible coding stages of an Icom RZ/A1-family update file,
//! ported to Rust from Dawid SQ6EMM's `icom_rza1_decode.py`:
//!
//! 1. An autokey byte transform keyed by one per-model byte, KEY:
//!    `plain[i] = stored[i] ^ ((plain[i-1] + base + i - KEY) & 255)`.
//!    The feedback is the previous *plain* byte, so a known plain byte fixes
//!    every byte after it (forwards) and before it (backwards). Erased flash
//!    is 0xFF, and the update carries runs of it, which is what makes both
//!    the KEY and the first feedback byte recoverable from the file itself.
//! 2. Okumura LZSS: a 4096-byte ring starting at 0xFEE, flags LSB first,
//!    match length `(hi & 15) + 3`, ring index `lo | (hi & 0xF0) << 4`,
//!    ended by an output length rather than a marker.
//!
//! What is ported: the transform both ways, the backwards recovery from an
//! 0xFF anchor, the KEY from the padding ramp, and the LZSS decoder. What is
//! not: the original's search for where the main domain starts and which
//! header word is its length. `crate::container` reads those from the
//! header's own length fields instead (tools/fw_image.py's equations), so
//! nothing here sweeps or guesses an offset.
//!
//! ---
//!
//! Original notice, reproduced as its licence requires
//! (also LICENSES/SQ6EMM-MIT.txt):
//!
//! MIT License
//!
//! Copyright (c) 2026 Dawid SQ6EMM <sq6emm@hamradio.pl>
//!
//! Permission is hereby granted, free of charge, to any person obtaining a copy
//! of this software and associated documentation files (the "Software"), to deal
//! in the Software without restriction, including without limitation the rights
//! to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
//! copies of the Software, and to permit persons to whom the Software is
//! furnished to do so, subject to the following conditions:
//!
//! The above copyright notice and this permission notice shall be included in all
//! copies or substantial portions of the Software.
//!
//! THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
//! IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
//! FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
//! AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
//! LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
//! OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
//! SOFTWARE.

/// The keystream byte for position `i` of a domain whose counter starts at
/// `base`, given the previous plain byte.
#[inline]
fn pad(previous: u8, base: usize, i: usize, key: u8) -> u8 {
    (previous as usize + base + i).wrapping_sub(key as usize) as u8
}

/// Decode forwards from the plain byte that precedes `stored[0]`.
pub fn autokey_decode(stored: &[u8], base: usize, key: u8, mut previous: u8) -> Vec<u8> {
    let mut out = Vec::with_capacity(stored.len());
    for (i, &c) in stored.iter().enumerate() {
        previous = c ^ pad(previous, base, i, key);
        out.push(previous);
    }
    out
}

/// The inverse of `autokey_decode`. The emulator never writes an update
/// file; the tests use this to build synthetic ones.
pub fn autokey_encode(plain: &[u8], base: usize, key: u8, mut previous: u8) -> Vec<u8> {
    let mut out = Vec::with_capacity(plain.len());
    for (i, &p) in plain.iter().enumerate() {
        out.push(p ^ pad(previous, base, i, key));
        previous = p;
    }
    out
}

/// The feedback byte that precedes `stored[0]`, given that the plain byte
/// at `stored.len() - 1` is `last` (an erased 0xFF the domain is known to
/// carry there). Walks backwards: each plain byte is the previous one's
/// feedback, so knowing one pins down all those before it.
pub fn feedback_before(stored: &[u8], base: usize, key: u8, last: u8) -> u8 {
    let mut p = last;
    for i in (0..stored.len()).rev() {
        p = ((stored[i] ^ p) as usize)
            .wrapping_sub(base + i)
            .wrapping_add(key as usize) as u8;
    }
    p
}

/// The feedback byte that makes `stored[0]` decode to `first`.
pub fn feedback_for_first(stored0: u8, base: usize, key: u8, first: u8) -> u8 {
    ((stored0 ^ first) as usize).wrapping_sub(base).wrapping_add(key as usize) as u8
}

/// KEY, from an encoded run of 0xFF: there `stored[pos] == (KEY - pos) & 255`
/// (pos the counter value, here the file offset), so consecutive stored
/// bytes fall by one and KEY is `stored + pos`. Sixteen in a row is what
/// the original requires before believing it. `None` if the first `search`
/// bytes hold no such run.
pub fn derive_key(raw: &[u8], search: usize) -> Option<u8> {
    let end = search.min(raw.len().saturating_sub(16));
    (0x20..end).find_map(|s| {
        let run = &raw[s..s + 16];
        run.windows(2)
            .all(|w| w[0].wrapping_sub(1) == w[1])
            .then(|| (run[0] as usize + s) as u8)
    })
}

/// Okumura LZSS, stopping at `expected` output bytes. Returns the output
/// and how many input bytes were consumed; an input that runs out first is
/// an error, never a short image.
pub fn lzss_decompress(data: &[u8], expected: usize) -> Result<(Vec<u8>, usize), String> {
    let mut ring = [0u8; 4096];
    let mut cursor = 0xFEE;
    let mut pos = 0;
    let mut flags: u16 = 0;
    let mut out = Vec::with_capacity(expected);
    let next = |pos: &mut usize| -> Result<u8, String> {
        let b = *data.get(*pos).ok_or("the compressed stream ends early")?;
        *pos += 1;
        Ok(b)
    };
    while out.len() < expected {
        flags >>= 1;
        if flags & 0x100 == 0 {
            flags = next(&mut pos)? as u16 | 0xFF00;
        }
        if flags & 1 != 0 {
            let b = next(&mut pos)?;
            out.push(b);
            ring[cursor] = b;
            cursor = (cursor + 1) & 4095;
        } else {
            let lo = next(&mut pos)? as usize;
            let hi = next(&mut pos)? as usize;
            let index = lo | ((hi & 0xF0) << 4);
            for j in 0..(hi & 0x0F) + 3 {
                if out.len() == expected {
                    break;
                }
                let v = ring[(index + j) & 4095];
                out.push(v);
                ring[cursor] = v;
                cursor = (cursor + 1) & 4095;
            }
        }
    }
    Ok((out, pos))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn erased_then(data: &[u8], erased: usize) -> Vec<u8> {
        let mut v = data.to_vec();
        v.extend(std::iter::repeat_n(0xFF, erased));
        v
    }

    #[test]
    fn decode_inverts_encode_for_any_key_base_and_feedback() {
        let plain: Vec<u8> = (0..3000u32).map(|i| (i * 37 % 251) as u8).collect();
        for (base, key, iv) in [(0x34, 0xF4, 0x89), (0x64, 0x19, 0), (0x38, 0x2B, 0xFF)] {
            let stored = autokey_encode(&plain, base, key, iv);
            assert_ne!(stored, plain);
            assert_eq!(autokey_decode(&stored, base, key, iv), plain);
        }
    }

    #[test]
    fn an_erased_last_byte_recovers_the_feedback_before_the_domain() {
        let plain = erased_then(b"\x18\xf0\x9f\xe5 bootstrap", 200);
        let stored = autokey_encode(&plain, 0x64, 0x19, 0x5A);
        assert_eq!(feedback_before(&stored, 0x64, 0x19, 0xFF), 0x5A);
        let iv = feedback_for_first(stored[0], 0x64, 0x19, plain[0]);
        assert_eq!(iv, 0x5A);
    }

    #[test]
    fn the_key_is_read_off_an_encoded_erased_run() {
        // An erased run starting at file offset 0x40: the header before it
        // and the domain base are this test's own choice, like a real file's.
        let mut raw = vec![0u8; 0x40];
        raw.extend(autokey_encode(&erased_then(&[1, 2, 3], 64), 0x40, 0xC7, 0x11));
        assert_eq!(derive_key(&raw, 0x8000), Some(0xC7));
        assert_eq!(derive_key(&[0u8; 0x100], 0x8000), None);
    }

    #[test]
    fn lzss_expands_literals_and_overlapping_ring_copies() {
        // Flags 0b...0111: three literals 'a' 'b' 'c', then a copy of six
        // from ring index 0xFEE (where 'a' landed): "abcabc", overlapping
        // its own output as Okumura's decoder allows.
        let stream = [0b0000_0111, b'a', b'b', b'c', 0xEE, 0xF3];
        let (out, used) = lzss_decompress(&stream, 9).unwrap();
        assert_eq!(out, b"abcabcabc");
        assert_eq!(used, stream.len());
        assert!(lzss_decompress(&stream, 20).is_err(), "a short stream is refused");
    }
}
