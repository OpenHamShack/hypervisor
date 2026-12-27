//! DEFLATE (RFC 1951) and its zlib wrapper (RFC 1950), decoded into a
//! caller's buffer with no allocation.
//!
//! Why here: a 16 MiB radio flash (the IC-705's and IC-9700's) does not fit
//! the 14.5 MB payload slot before .bss, and at the serial line's 88 KB/s
//! it would take three minutes a boot. zlib takes the IC-705's to under
//! half. The decoder is ours rather than a crate's so the hypervisor keeps
//! building without the network; it is the textbook canonical-Huffman
//! decoder (RFC 1951 3.2.2), checked on the build host against Python's
//! zlib output, and speed is not a concern (it runs once, at start-up).

/// Why a stream could not be decoded.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// The input ended inside the stream.
    Truncated,
    /// The output buffer is too small for what the stream holds.
    Overflow,
    /// A malformed header, code table, block type or back-reference.
    Corrupt,
    /// The zlib trailer's Adler-32 does not match what was decoded.
    Checksum,
}

struct Bits<'a> {
    src: &'a [u8],
    pos: usize,
    acc: u64,
    n: u32,
}

impl Bits<'_> {
    fn need(&mut self, k: u32) -> Result<(), Error> {
        while self.n < k {
            let b = *self.src.get(self.pos).ok_or(Error::Truncated)?;
            self.pos += 1;
            self.acc |= (b as u64) << self.n;
            self.n += 8;
        }
        Ok(())
    }
    fn get(&mut self, k: u32) -> Result<u32, Error> {
        if k == 0 {
            return Ok(0);
        }
        self.need(k)?;
        let v = (self.acc & ((1u64 << k) - 1)) as u32;
        self.acc >>= k;
        self.n -= k;
        Ok(v)
    }
    fn align(&mut self) {
        let drop = self.n % 8;
        self.acc >>= drop;
        self.n -= drop;
    }
}

/// A canonical Huffman code: symbols by code length, and how many of each.
struct Huff {
    count: [u16; 16],
    sym: [u16; 288],
}

impl Huff {
    fn new(lengths: &[u8]) -> Result<Huff, Error> {
        let mut h = Huff { count: [0; 16], sym: [0; 288] };
        for &l in lengths {
            h.count[l as usize] += 1;
        }
        h.count[0] = 0;
        let mut left = 1i32;
        for len in 1..16 {
            left = (left << 1) - h.count[len] as i32;
            if left < 0 {
                return Err(Error::Corrupt);
            }
        }
        let mut offs = [0u16; 16];
        for len in 1..15 {
            offs[len + 1] = offs[len] + h.count[len];
        }
        for (s, &l) in lengths.iter().enumerate() {
            if l != 0 {
                h.sym[offs[l as usize] as usize] = s as u16;
                offs[l as usize] += 1;
            }
        }
        Ok(h)
    }

    fn decode(&self, b: &mut Bits) -> Result<u16, Error> {
        let (mut code, mut first, mut index) = (0i32, 0i32, 0i32);
        for len in 1..16 {
            code |= b.get(1)? as i32;
            let count = self.count[len] as i32;
            if code - count < first {
                return Ok(self.sym[(index + (code - first)) as usize]);
            }
            index += count;
            first = (first + count) << 1;
            code <<= 1;
        }
        Err(Error::Corrupt)
    }
}

const LEN_BASE: [u16; 29] = [3, 4, 5, 6, 7, 8, 9, 10, 11, 13, 15, 17, 19, 23, 27, 31, 35, 43, 51, 59, 67, 83, 99, 115, 131, 163, 195, 227, 258];
const LEN_EXTRA: [u8; 29] = [0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2, 2, 3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5, 0];
const DIST_BASE: [u16; 30] = [1, 2, 3, 4, 5, 7, 9, 13, 17, 25, 33, 49, 65, 97, 129, 193, 257, 385, 513, 769, 1025, 1537, 2049, 3073, 4097, 6145, 8193, 12289, 16385, 24577];
const DIST_EXTRA: [u8; 30] = [0, 0, 0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 5, 5, 6, 6, 7, 7, 8, 8, 9, 9, 10, 10, 11, 11, 12, 12, 13, 13];

/// A raw DEFLATE stream into `out`. Returns the bytes written and the
/// input bytes consumed (whole bytes, after the final block).
pub fn inflate(src: &[u8], out: &mut [u8]) -> Result<(usize, usize), Error> {
    let mut b = Bits { src, pos: 0, acc: 0, n: 0 };
    let mut o = 0usize;
    loop {
        let last = b.get(1)?;
        match b.get(2)? {
            0 => {
                b.align();
                let len = b.get(16)?;
                let nlen = b.get(16)?;
                if len != !nlen & 0xffff {
                    return Err(Error::Corrupt);
                }
                for _ in 0..len {
                    let v = b.get(8)? as u8;
                    *out.get_mut(o).ok_or(Error::Overflow)? = v;
                    o += 1;
                }
            }
            1 => {
                let mut l = [0u8; 288];
                l[..144].fill(8);
                l[144..256].fill(9);
                l[256..280].fill(7);
                l[280..].fill(8);
                let lit = Huff::new(&l)?;
                let dist = Huff::new(&[5u8; 30])?;
                o = codes(&mut b, out, o, &lit, &dist)?;
            }
            2 => {
                let nlen = b.get(5)? as usize + 257;
                let ndist = b.get(5)? as usize + 1;
                let ncode = b.get(4)? as usize + 4;
                const ORDER: [usize; 19] = [16, 17, 18, 0, 8, 7, 9, 6, 10, 5, 11, 4, 12, 3, 13, 2, 14, 1, 15];
                let mut cl = [0u8; 19];
                for &i in &ORDER[..ncode] {
                    cl[i] = b.get(3)? as u8;
                }
                let clh = Huff::new(&cl)?;
                let mut lens = [0u8; 320];
                let mut i = 0;
                while i < nlen + ndist {
                    let s = clh.decode(&mut b)?;
                    let (v, rep) = match s {
                        0..=15 => (s as u8, 1),
                        16 => {
                            if i == 0 {
                                return Err(Error::Corrupt);
                            }
                            (lens[i - 1], 3 + b.get(2)? as usize)
                        }
                        17 => (0, 3 + b.get(3)? as usize),
                        _ => (0, 11 + b.get(7)? as usize),
                    };
                    if i + rep > nlen + ndist {
                        return Err(Error::Corrupt);
                    }
                    lens[i..i + rep].fill(v);
                    i += rep;
                }
                let lit = Huff::new(&lens[..nlen])?;
                let dist = Huff::new(&lens[nlen..nlen + ndist])?;
                o = codes(&mut b, out, o, &lit, &dist)?;
            }
            _ => return Err(Error::Corrupt),
        }
        if last == 1 {
            b.align();
            return Ok((o, b.pos - (b.n / 8) as usize));
        }
    }
}

fn codes(b: &mut Bits, out: &mut [u8], mut o: usize, lit: &Huff, dist: &Huff) -> Result<usize, Error> {
    loop {
        let s = lit.decode(b)? as usize;
        if s < 256 {
            *out.get_mut(o).ok_or(Error::Overflow)? = s as u8;
            o += 1;
        } else if s == 256 {
            return Ok(o);
        } else {
            let s = s - 257;
            if s >= 29 {
                return Err(Error::Corrupt);
            }
            let len = LEN_BASE[s] as usize + b.get(LEN_EXTRA[s] as u32)? as usize;
            let d = dist.decode(b)? as usize;
            if d >= 30 {
                return Err(Error::Corrupt);
            }
            let back = DIST_BASE[d] as usize + b.get(DIST_EXTRA[d] as u32)? as usize;
            if back > o {
                return Err(Error::Corrupt);
            }
            if o + len > out.len() {
                return Err(Error::Overflow);
            }
            // Overlapping copies repeat the run (a distance of 1 is a fill),
            // so byte by byte, forwards.
            for k in 0..len {
                out[o + k] = out[o + k - back];
            }
            o += len;
        }
    }
}

/// Adler-32 (RFC 1950 8.2).
pub fn adler32(data: &[u8]) -> u32 {
    let (mut a, mut b) = (1u32, 0u32);
    for chunk in data.chunks(5552) {
        for &x in chunk {
            a += x as u32;
            b += a;
        }
        a %= 65521;
        b %= 65521;
    }
    b << 16 | a
}

/// A zlib stream (what Python's `zlib.compress` writes) into `out`,
/// checked against its trailer. Returns the bytes written.
pub fn zlib(src: &[u8], out: &mut [u8]) -> Result<usize, Error> {
    if src.len() < 6 {
        return Err(Error::Truncated);
    }
    let (cmf, flg) = (src[0], src[1]);
    if cmf & 0x0f != 8 || !((cmf as u16) << 8 | flg as u16).is_multiple_of(31) || flg & 0x20 != 0 {
        return Err(Error::Corrupt);
    }
    let (n, used) = inflate(&src[2..], out)?;
    let t = src.get(2 + used..2 + used + 4).ok_or(Error::Truncated)?;
    if u32::from_be_bytes([t[0], t[1], t[2], t[3]]) != adler32(&out[..n]) {
        return Err(Error::Checksum);
    }
    Ok(n)
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;
    use std::process::Command;
    use std::vec::Vec;

    /// zlib's own output for `data` at `level`, from the build host's Python.
    fn py_zlib(data: &[u8], level: u32) -> Vec<u8> {
        let dir = std::env::temp_dir().join(std::format!("hv-inflate-{}-{level}", std::process::id()));
        std::fs::write(&dir, data).unwrap();
        let out = Command::new("python3")
            .args(["-c", &std::format!("import sys,zlib;sys.stdout.buffer.write(zlib.compress(open(sys.argv[1],'rb').read(),{level}))"), dir.to_str().unwrap()])
            .output()
            .expect("python3 on the build host");
        std::fs::remove_file(&dir).ok();
        assert!(out.status.success());
        out.stdout
    }

    fn sample() -> Vec<u8> {
        // Text-like runs, a long fill (as erased flash is), and noise that
        // forces dynamic tables and long distances.
        let mut v = Vec::new();
        for k in 0..20_000u32 {
            v.extend_from_slice(std::format!("line {k} of the IC-705 flash\n").as_bytes());
        }
        v.extend(std::iter::repeat_n(0xffu8, 100_000));
        let mut x = 0x1234_5678u32;
        for _ in 0..50_000 {
            x ^= x << 13;
            x ^= x >> 17;
            x ^= x << 5;
            v.push((x >> 24) as u8 & 0x3f);
        }
        v
    }

    #[test]
    fn decodes_what_zlib_writes_at_every_strategy() {
        let data = sample();
        for level in [0, 1, 6, 9] {
            let z = py_zlib(&data, level);
            let mut out = std::vec![0u8; data.len()];
            assert_eq!(zlib(&z, &mut out), Ok(data.len()), "level {level}");
            assert!(out == data, "level {level}");
        }
    }

    #[test]
    fn refuses_a_short_buffer_and_a_bad_checksum() {
        let data = sample();
        let mut z = py_zlib(&data, 6);
        let mut out = std::vec![0u8; data.len() - 1];
        assert_eq!(zlib(&z, &mut out), Err(Error::Overflow));
        let n = z.len();
        z[n - 1] ^= 1;
        let mut out = std::vec![0u8; data.len()];
        assert_eq!(zlib(&z, &mut out), Err(Error::Checksum));
        assert_eq!(zlib(&z[..n / 2], &mut out), Err(Error::Truncated));
    }
}
