//! Names: 8.3 short names, VFAT long names, and the aliases that join them.
//!
//! A name that fits 8.3 exactly, in one case per part ("README.TXT",
//! "notes.txt"), is stored short only, with the lower-case bits Windows NT
//! uses; anything else gets long-name entries and a generated alias
//! ("Funky Chunk.mp3" -> "FUNKYC~1.MP3"), as Windows makes them. Short
//! names are ASCII only: the OEM code page an old DOS tool would read them
//! in is unknown, so anything else goes into the long name.

use alloc::string::String;
use alloc::vec::Vec;

use crate::{Error, Result};

/// Characters a short name may hold, besides A-Z and 0-9.
const SHORT_EXTRA: &[u8] = b"$%'-_@~`!(){}^#&";

fn short_char(c: u8) -> bool {
    c.is_ascii_uppercase() || c.is_ascii_digit() || SHORT_EXTRA.contains(&c)
}

/// The name as UTF-16 for long-name entries, if a FAT volume can hold it.
pub fn long_units(name: &str) -> Result<Vec<u16>> {
    if name.is_empty() || name == "." || name == ".." {
        return Err(Error::Invalid);
    }
    // Windows quietly drops trailing dots and spaces; a name that differs
    // from what is stored would not be found again by the caller's own
    // spelling, so it is refused instead.
    if name.ends_with('.') || name.ends_with(' ') {
        return Err(Error::Invalid);
    }
    if name.chars().any(|c| (c as u32) < 0x20 || "\"*/:<>?\\|".contains(c)) {
        return Err(Error::Invalid);
    }
    let units: Vec<u16> = name.encode_utf16().collect();
    if units.len() > 255 {
        return Err(Error::NameTooLong);
    }
    Ok(units)
}

/// The 8.3 form of a name that is already one, and the NT case bits
/// (0x08 base lower case, 0x10 extension lower case) it needs.
pub fn exact_short(name: &str) -> Option<([u8; 11], u8)> {
    let (base, ext) = match name.rsplit_once('.') {
        Some((b, e)) => (b, e),
        None => (name, ""),
    };
    if base.is_empty() || base.len() > 8 || ext.len() > 3 || base.contains('.') {
        return None;
    }
    let mut out = [b' '; 11];
    let mut bits = 0;
    for (part, range, bit) in [(base, 0..8, 0x08u8), (ext, 8..11, 0x10)] {
        let lower = part.bytes().any(|c| c.is_ascii_lowercase());
        let upper = part.bytes().any(|c| c.is_ascii_uppercase());
        if lower && upper {
            return None;
        }
        if lower {
            bits |= bit;
        }
        for (i, c) in part.bytes().enumerate() {
            let c = c.to_ascii_uppercase();
            if !short_char(c) {
                return None;
            }
            out[range.start + i] = c;
        }
    }
    // 0xE5 marks a deleted entry; a name starting with it is stored 0x05.
    // Not reachable from ASCII, but cheap to be right about.
    Some((out, bits))
}

/// The basis an alias is made from (Windows' rules, simplified): upper
/// case, spaces and leading dots gone, other unrepresentable characters
/// as '_', the base cut to 8 and the last extension to 3.
pub fn basis(name: &str) -> ([u8; 8], usize, [u8; 3]) {
    let trimmed = name.trim_start_matches('.');
    let (base, ext) = match trimmed.rsplit_once('.') {
        Some((b, e)) if !b.is_empty() => (b, e),
        _ => (trimmed, ""),
    };
    let squash = |s: &str, out: &mut [u8]| -> usize {
        let mut n = 0;
        for c in s.chars() {
            if n == out.len() {
                break;
            }
            if c == ' ' || c == '.' {
                continue;
            }
            let b = if c.is_ascii() { (c as u8).to_ascii_uppercase() } else { b'_' };
            out[n] = if short_char(b) { b } else { b'_' };
            n += 1;
        }
        n
    };
    let mut b = [b' '; 8];
    let mut e = [b' '; 3];
    let mut n = squash(base, &mut b);
    squash(ext, &mut e);
    if n == 0 {
        b[0] = b'_';
        n = 1;
    }
    (b, n, e)
}

/// "BASIS~N.EXT" for tail number `n`.
pub fn alias(basis: &([u8; 8], usize, [u8; 3]), n: u32) -> [u8; 11] {
    let mut tail = [0u8; 8];
    let mut digits = 0;
    let mut v = n;
    loop {
        tail[7 - digits] = b'0' + (v % 10) as u8;
        digits += 1;
        v /= 10;
        if v == 0 || digits == 7 {
            break;
        }
    }
    let keep = basis.1.min(8 - digits - 1);
    let mut out = [b' '; 11];
    out[..keep].copy_from_slice(&basis.0[..keep]);
    out[keep] = b'~';
    out[keep + 1..keep + 1 + digits].copy_from_slice(&tail[8 - digits..]);
    out[8..].copy_from_slice(&basis.2);
    out
}

/// The checksum every long-name entry carries of its short entry's name:
/// an entry whose checksum does not match was orphaned (by a tool that
/// knows no long names) and is ignored.
pub fn checksum(short: &[u8; 11]) -> u8 {
    short.iter().fold(0u8, |sum, &c| sum.rotate_right(1).wrapping_add(c))
}

/// A short entry's name as text: "README.TXT", or "readme.txt" with the
/// NT lower-case bits.
pub fn short_text(raw: &[u8; 11], nt: u8) -> String {
    let mut s = String::new();
    let part = |bytes: &[u8], lower: bool, s: &mut String| {
        let end = bytes.iter().rposition(|&c| c != b' ').map_or(0, |i| i + 1);
        for (i, &c) in bytes[..end].iter().enumerate() {
            let c = if i == 0 && c == 0x05 { 0xE5 } else { c };
            let c = if lower { c.to_ascii_lowercase() } else { c };
            // Bytes above 127 are in an unknown OEM code page.
            s.push(if c.is_ascii() { c as char } else { '\u{FFFD}' });
        }
    };
    part(&raw[..8], nt & 0x08 != 0, &mut s);
    if raw[8..].iter().any(|&c| c != b' ') {
        s.push('.');
        part(&raw[8..], nt & 0x10 != 0, &mut s);
    }
    s
}

/// Compare as FAT does: without regard to case. Simple (one-to-one)
/// Unicode upper-casing, which is what Windows' own table holds.
pub fn same(a: &str, b: &str) -> bool {
    let up = |c: char| {
        let mut u = c.to_uppercase();
        match (u.next(), u.next()) {
            (Some(x), None) => x,
            _ => c,
        }
    };
    a.chars().map(up).eq(b.chars().map(up))
}

/// The long-name entries for `units`, in disk order (the last part first),
/// each 32 bytes.
pub fn long_entries(units: &[u16], sum: u8) -> Vec<[u8; 32]> {
    let parts = units.len().div_ceil(13);
    let mut out = Vec::with_capacity(parts);
    for p in (0..parts).rev() {
        let mut e = [0u8; 32];
        e[0] = (p + 1) as u8 | if p + 1 == parts { 0x40 } else { 0 };
        e[11] = 0x0F;
        e[13] = sum;
        let offsets = [1, 3, 5, 7, 9, 14, 16, 18, 20, 22, 24, 28, 30];
        for (k, &off) in offsets.iter().enumerate() {
            let i = p * 13 + k;
            // After the name: one NUL, then 0xFFFF padding.
            let u = match i.cmp(&units.len()) {
                core::cmp::Ordering::Less => units[i],
                core::cmp::Ordering::Equal => 0,
                core::cmp::Ordering::Greater => 0xFFFF,
            };
            e[off..off + 2].copy_from_slice(&u.to_le_bytes());
        }
        out.push(e);
    }
    out
}

/// The 13 UTF-16 units one long-name entry holds.
pub fn long_part(e: &[u8; 32]) -> [u16; 13] {
    let offsets = [1, 3, 5, 7, 9, 14, 16, 18, 20, 22, 24, 28, 30];
    core::array::from_fn(|k| u16::from_le_bytes([e[offsets[k]], e[offsets[k] + 1]]))
}

/// UTF-16 to text, stopping at a NUL; unpaired surrogates become U+FFFD.
pub fn utf16_text(units: &[u16]) -> String {
    let end = units.iter().position(|&u| u == 0).unwrap_or(units.len());
    char::decode_utf16(units[..end].iter().copied()).map(|r| r.unwrap_or('\u{FFFD}')).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn exact_short_names_and_case_bits() {
        assert_eq!(exact_short("README.TXT"), Some((*b"README  TXT", 0)));
        assert_eq!(exact_short("notes.txt"), Some((*b"NOTES   TXT", 0x18)));
        assert_eq!(exact_short("Notes.txt"), None);
        assert_eq!(exact_short("MAKEFILE"), Some((*b"MAKEFILE   ", 0)));
        assert_eq!(exact_short("a.b.c"), None);
        assert_eq!(exact_short("toolongname.txt"), None);
        assert_eq!(exact_short("x.long"), None);
        assert_eq!(exact_short("with space.mp3"), None);
    }

    #[test]
    fn aliases_follow_windows() {
        let b = basis("Funky Chunk.mp3");
        assert_eq!(&alias(&b, 1), b"FUNKYC~1MP3");
        assert_eq!(&alias(&b, 12), b"FUNKY~12MP3");
        let b = basis(".bashrc");
        assert_eq!(&alias(&b, 1), b"BASHRC~1   ");
        let b = basis("ünïcode.tar.gz");
        assert_eq!(&alias(&b, 3), b"_N_COD~3GZ ");
    }

    #[test]
    fn checksum_matches_the_specification_example() {
        // Computed by hand from the specification's algorithm.
        let mut sum = 0u8;
        for &c in b"FUNKYC~1MP3" {
            sum = (if sum & 1 != 0 { 0x80u8 } else { 0 }).wrapping_add(sum >> 1).wrapping_add(c);
        }
        assert_eq!(checksum(b"FUNKYC~1MP3"), sum);
    }

    #[test]
    fn long_entries_round_trip() {
        let units: Vec<u16> = "A rather long name, with ünïcode.flac".encode_utf16().collect();
        let es = long_entries(&units, 7);
        assert_eq!(es.len(), 3);
        assert_eq!(es[0][0], 0x43);
        let mut back = Vec::new();
        for e in es.iter().rev() {
            back.extend_from_slice(&long_part(e));
        }
        assert_eq!(utf16_text(&back), "A rather long name, with ünïcode.flac");
    }

    #[test]
    fn case_insensitive_compare() {
        assert!(same("Funky Chunk.MP3", "funky chunk.mp3"));
        assert!(same("ÜBER", "über"));
        assert!(!same("a", "b"));
    }
}
