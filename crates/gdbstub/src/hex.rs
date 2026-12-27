//! Hex as the protocol writes it: lower case on the way out, either case
//! on the way in.

pub const DIGITS: &[u8; 16] = b"0123456789abcdef";

pub fn val(c: u8) -> Option<u8> {
    match c {
        b'0'..=b'9' => Some(c - b'0'),
        b'a'..=b'f' => Some(c - b'a' + 10),
        b'A'..=b'F' => Some(c - b'A' + 10),
        _ => None,
    }
}

/// A big-endian hex number (addresses and lengths are written that way),
/// all of `s`, at most 8 digits.
pub fn u32_be(s: &[u8]) -> Option<u32> {
    if s.is_empty() || s.len() > 8 {
        return None;
    }
    s.iter().try_fold(0u32, |acc, &c| Some(acc << 4 | val(c)? as u32))
}

/// Pairs of hex digits into bytes: how many were written, or None if `s`
/// is odd, not hex, or longer than `out`.
pub fn bytes(s: &[u8], out: &mut [u8]) -> Option<usize> {
    if !s.len().is_multiple_of(2) || s.len() / 2 > out.len() {
        return None;
    }
    for (o, p) in out.iter_mut().zip(s.chunks_exact(2)) {
        *o = val(p[0])? << 4 | val(p[1])?;
    }
    Some(s.len() / 2)
}

/// A register value as target-order (little-endian) hex bytes: `n` bytes
/// of `s` into a u64.
pub fn le(s: &[u8], n: usize) -> Option<u64> {
    let mut b = [0u8; 8];
    if s.len() != n * 2 || n > 8 {
        return None;
    }
    bytes(s, &mut b[..n])?;
    Some(u64::from_le_bytes(b))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn numbers_and_bytes() {
        assert_eq!(u32_be(b"20052e30"), Some(0x2005_2e30));
        assert_eq!(u32_be(b"FFfF"), Some(0xffff));
        assert_eq!(u32_be(b""), None);
        assert_eq!(u32_be(b"123456789"), None, "more than 32 bits");
        assert_eq!(u32_be(b"12g"), None);
        let mut out = [0u8; 3];
        assert_eq!(bytes(b"00a1Ff", &mut out), Some(3));
        assert_eq!(out, [0, 0xa1, 0xff]);
        assert_eq!(bytes(b"0", &mut out), None);
        assert_eq!(bytes(b"0011223344", &mut out), None, "longer than the buffer");
        assert_eq!(le(b"302e0520", 4), Some(0x2005_2e30));
        assert_eq!(le(b"302e05", 4), None);
    }
}
