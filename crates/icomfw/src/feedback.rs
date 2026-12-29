//! The coding of the IC-7610's first releases (1.03 to 1.06, magic ending
//! 0x44), which is not SQ6EMM's autokey: it feeds back the previous
//! *stored* byte instead of the previous plain one,
//!
//! ```text
//! plain[i] = stored[i] ^ ((stored[i-1] + base + i - KEY) & 255)
//! ```
//!
//! with the counter starting at the header length in every domain, as the
//! autokey's does, and a KEY of each domain's own.
//!
//! Worked out here from the files themselves, not from any decoder: in an
//! erased run (plain 0xFF) the rule above makes `stored[i] + stored[i-1] +
//! base + i + 1` the same for every byte, which these releases show over
//! every bootstrap's padding (and the autokey releases do not: there it is
//! `stored[i] + i` that is constant). Decoding with the KEY that invariant
//! gives turns all four releases' domains into ARM bootstraps and
//! programs that expand cleanly, the same shape as the later releases'.
//!
//! Being self-synchronising, it needs no recovered feedback byte, except
//! for the very first byte of a domain, whose `stored[-1]` the file does
//! not say; `crate::import` settles that one from the bootstrap's shape.

/// KEY, from 16 consecutive erased bytes in the first `search` bytes of a
/// domain whose counter starts at `base`; `None` if there are none.
pub fn derive_key(stored: &[u8], base: usize, search: usize) -> Option<u8> {
    let k = |i: usize| (stored[i] as usize + stored[i - 1] as usize + base + i + 1) as u8;
    let end = search.min(stored.len().saturating_sub(16));
    (1..end).find_map(|s| (s..s + 16).all(|i| k(i) == k(s)).then(|| k(s)))
}

/// Decode a domain; the first byte is decoded as if a zero preceded it.
pub fn decode(stored: &[u8], base: usize, key: u8) -> Vec<u8> {
    let mut previous = 0u8;
    stored
        .iter()
        .enumerate()
        .map(|(i, &c)| {
            let p = c ^ (previous as usize + base + i).wrapping_sub(key as usize) as u8;
            previous = c;
            p
        })
        .collect()
}

/// The inverse, for the tests' synthetic files.
pub fn encode(plain: &[u8], base: usize, key: u8) -> Vec<u8> {
    let mut previous = 0u8;
    plain
        .iter()
        .enumerate()
        .map(|(i, &p)| {
            let c = p ^ (previous as usize + base + i).wrapping_sub(key as usize) as u8;
            previous = c;
            c
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_key_comes_off_an_erased_run_and_decoding_inverts_encoding() {
        let mut plain: Vec<u8> = (0..500u32).map(|i| (i * 31 % 253) as u8).collect();
        plain.extend([0xFF; 40]);
        plain.extend((0..300u32).map(|i| (i * 7) as u8));
        for (base, key) in [(0x34, 0xB0), (0x34, 0x02), (0x64, 0xFF)] {
            let stored = encode(&plain, base, key);
            assert_eq!(derive_key(&stored, base, 0x1000), Some(key));
            assert_eq!(decode(&stored, base, key), plain);
        }
        assert_eq!(derive_key(&encode(&plain[..500], 0x34, 9), 0x34, 0x1000), None);
    }
}
