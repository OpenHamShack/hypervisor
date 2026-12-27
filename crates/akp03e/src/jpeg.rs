//! A fixed 64x64 baseline JPEG encoder for the AKP03E's key screens,
//! which take nothing else. Ported unchanged in its arithmetic from
//! a sibling kernel project's own JPEG encoder, with its
//! `Surface` replaced by a plain 64x64 pixel array and its one rotation
//! flag by [`Turn`], since which way the AKP03E's screens are mounted is
//! the one fact here that was measured differently by two drivers.
//!
//! The sibling kernel's notes: 4:4:4 preserves coloured lettering; one Annex K
//! luminance Huffman table serves all three components. Integer
//! separable DCT needs no floating point or heap.

const BASIS: [[i32; 8]; 8] = [
    [11585, 11585, 11585, 11585, 11585, 11585, 11585, 11585],
    [16069, 13623, 9102, 3196, -3196, -9102, -13623, -16069],
    [15137, 6270, -6270, -15137, -15137, -6270, 6270, 15137],
    [13623, -3196, -16069, -9102, 9102, 16069, 3196, -13623],
    [11585, -11585, -11585, 11585, 11585, -11585, -11585, 11585],
    [9102, -16069, 3196, 13623, -13623, -3196, 16069, -9102],
    [6270, -15137, 15137, -6270, -6270, 15137, -15137, 6270],
    [3196, -9102, 13623, -16069, 16069, -13623, 9102, -3196],
];
/// JPEG's fixed zigzag scan order (Annex A), not a choice either side of
/// this module makes - libs/gfx/tests/jpeg.rs's independent decoder shares it
/// rather than retyping it, since getting this one wrong would just fail
/// to decode any baseline JPEG, standard library included; it isn't an
/// assumption that could silently cancel out an encoder bug the way a
/// shared transform or Huffman walk could.
pub const ZIG: [usize; 64] = [
    0, 1, 8, 16, 9, 2, 3, 10, 17, 24, 32, 25, 18, 11, 4, 5, 12, 19, 26, 33, 40, 48, 41, 34, 27, 20,
    13, 6, 7, 14, 21, 28, 35, 42, 49, 56, 57, 50, 43, 36, 29, 22, 15, 23, 30, 37, 44, 51, 58, 59,
    52, 45, 38, 31, 39, 46, 53, 60, 61, 54, 47, 55, 62, 63,
];
// Annex K's example luminance quantizer at quality 85, in natural order.
const Q: [u8; 64] = [
    5, 3, 3, 5, 7, 12, 15, 18, 4, 4, 4, 6, 8, 17, 18, 17, 4, 4, 5, 7, 12, 17, 21, 17, 4, 5, 7, 9,
    15, 26, 24, 19, 5, 7, 11, 17, 20, 33, 31, 23, 7, 11, 17, 19, 24, 31, 34, 28, 15, 19, 23, 26,
    31, 36, 36, 30, 22, 28, 29, 29, 34, 30, 31, 30,
];
const DC_COUNTS: [u8; 16] = [0, 1, 5, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0, 0, 0];
const AC_COUNTS: [u8; 16] = [0, 2, 1, 3, 3, 2, 4, 3, 5, 5, 4, 4, 0, 0, 1, 125];
const AC_VALUES: [u8; 162] = [
    0x01, 0x02, 0x03, 0x00, 0x04, 0x11, 0x05, 0x12, 0x21, 0x31, 0x41, 0x06, 0x13, 0x51, 0x61, 0x07,
    0x22, 0x71, 0x14, 0x32, 0x81, 0x91, 0xa1, 0x08, 0x23, 0x42, 0xb1, 0xc1, 0x15, 0x52, 0xd1, 0xf0,
    0x24, 0x33, 0x62, 0x72, 0x82, 0x09, 0x0a, 0x16, 0x17, 0x18, 0x19, 0x1a, 0x25, 0x26, 0x27, 0x28,
    0x29, 0x2a, 0x34, 0x35, 0x36, 0x37, 0x38, 0x39, 0x3a, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48, 0x49,
    0x4a, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58, 0x59, 0x5a, 0x63, 0x64, 0x65, 0x66, 0x67, 0x68, 0x69,
    0x6a, 0x73, 0x74, 0x75, 0x76, 0x77, 0x78, 0x79, 0x7a, 0x83, 0x84, 0x85, 0x86, 0x87, 0x88, 0x89,
    0x8a, 0x92, 0x93, 0x94, 0x95, 0x96, 0x97, 0x98, 0x99, 0x9a, 0xa2, 0xa3, 0xa4, 0xa5, 0xa6, 0xa7,
    0xa8, 0xa9, 0xaa, 0xb2, 0xb3, 0xb4, 0xb5, 0xb6, 0xb7, 0xb8, 0xb9, 0xba, 0xc2, 0xc3, 0xc4, 0xc5,
    0xc6, 0xc7, 0xc8, 0xc9, 0xca, 0xd2, 0xd3, 0xd4, 0xd5, 0xd6, 0xd7, 0xd8, 0xd9, 0xda, 0xe1, 0xe2,
    0xe3, 0xe4, 0xe5, 0xe6, 0xe7, 0xe8, 0xe9, 0xea, 0xf1, 0xf2, 0xf3, 0xf4, 0xf5, 0xf6, 0xf7, 0xf8,
    0xf9, 0xfa,
];

struct Writer<'a> {
    out: &'a mut [u8],
    at: usize,
    bits: u32,
    count: u8,
}
impl Writer<'_> {
    fn byte(&mut self, b: u8) -> Option<()> {
        *self.out.get_mut(self.at)? = b;
        self.at += 1;
        Some(())
    }
    fn bytes(&mut self, bytes: &[u8]) -> Option<()> {
        for &b in bytes {
            self.byte(b)?;
        }
        Some(())
    }
    fn marker(&mut self, id: u8, data: &[u8]) -> Option<()> {
        self.bytes(&[255, id])?;
        self.bytes(&((data.len() + 2) as u16).to_be_bytes())?;
        self.bytes(data)
    }
    fn bits(&mut self, value: u16, count: u8) -> Option<()> {
        self.bits = (self.bits << count) | (value as u32 & ((1 << count) - 1));
        self.count += count;
        while self.count >= 8 {
            self.count -= 8;
            let b = (self.bits >> self.count) as u8;
            self.byte(b)?;
            if b == 255 {
                self.byte(0)?;
            }
        }
        Some(())
    }
    fn number(&mut self, n: i32) -> Option<u8> {
        let size = (32 - n.unsigned_abs().leading_zeros()) as u8;
        self.bits(if n < 0 { (n - 1) as u16 } else { n as u16 }, size)?;
        Some(size)
    }
}
fn huffman(counts: &[u8; 16], values: &[u8]) -> [(u16, u8); 256] {
    let mut table = [(0, 0); 256];
    let (mut code, mut at) = (0, 0);
    for (i, &count) in counts.iter().enumerate() {
        for _ in 0..count {
            table[values[at] as usize] = (code, i as u8 + 1);
            code += 1;
            at += 1;
        }
        code <<= 1;
    }
    table
}
fn dct(samples: &[i32; 64]) -> [i32; 64] {
    let mut tmp = [0i32; 64];
    for y in 0..8 {
        for u in 0..8 {
            tmp[y * 8 + u] = (0..8).map(|x| samples[y * 8 + x] * BASIS[u][x]).sum();
        }
    }
    let mut result = [0; 64];
    for v in 0..8 {
        for u in 0..8 {
            let sum: i64 = (0..8)
                .map(|y| tmp[y * 8 + u] as i64 * BASIS[v][y] as i64)
                .sum();
            let divisor = (1i64 << 30) * Q[v * 8 + u] as i64;
            result[v * 8 + u] = ((sum + sum.signum() * divisor / 2) / divisor) as i32;
        }
    }
    result
}

/// How the picture is turned on its way into the JPEG, so that it reads
/// upright on the key: the screens are mounted turned in the case.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Turn {
    None,
    /// A quarter turn clockwise: what the sibling kernel's driver sends, and what
    /// the maintainer's own AKP03E shows upright (hv's run of 23 Nov; the
    /// companion stream-deck app's turn came out upside down on it).
    Clockwise,
    Half,
    /// A quarter turn anticlockwise: what the companion stream-deck app sends, which
    /// was set by looking at the maintainer's own AKP03E (controller.js KEY_IMAGE).
    Anticlockwise,
}

impl Turn {
    /// The source pixel for output pixel (x, y).
    pub const fn source(self, x: usize, y: usize) -> (usize, usize) {
        match self {
            Turn::None => (x, y),
            Turn::Clockwise => (y, 63 - x),
            Turn::Half => (63 - x, 63 - y),
            Turn::Anticlockwise => (63 - y, x),
        }
    }
}

/// Encode an upright 64x64 picture (0xRRGGBB, row by row) into
/// caller-owned storage, turned by `turn`. None if `out` is too small.
pub fn encode64(pixels: &[u32; 64 * 64], turn: Turn, out: &mut [u8]) -> Option<usize> {
    let mut w = Writer {
        out,
        at: 0,
        bits: 0,
        count: 0,
    };
    w.bytes(&[255, 216])?;
    w.marker(0xe0, b"JFIF\0\x01\x01\0\0\x01\0\x01\0\0")?;
    let mut quant = [0; 65];
    for i in 0..64 {
        quant[i + 1] = Q[ZIG[i]];
    }
    w.marker(0xdb, &quant)?;
    w.marker(
        0xc0,
        &[8, 0, 64, 0, 64, 3, 1, 0x11, 0, 2, 0x11, 0, 3, 0x11, 0],
    )?;
    let mut dc = [0; 29];
    dc[1..17].copy_from_slice(&DC_COUNTS);
    for i in 0..12 {
        dc[17 + i] = i as u8;
    }
    w.marker(0xc4, &dc)?;
    let mut ac = [0; 179];
    ac[0] = 0x10;
    ac[1..17].copy_from_slice(&AC_COUNTS);
    ac[17..].copy_from_slice(&AC_VALUES);
    w.marker(0xc4, &ac)?;
    w.marker(0xda, &[3, 1, 0, 2, 0, 3, 0, 0, 63, 0])?;
    let dc = huffman(&DC_COUNTS, &[0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11]);
    let ac = huffman(&AC_COUNTS, &AC_VALUES);
    let mut last = [0; 3];
    for by in (0..64).step_by(8) {
        for bx in (0..64).step_by(8) {
            let mut samples = [[0; 64]; 3];
            for y in 0..8 {
                for x in 0..8 {
                    let (sx, sy) = turn.source(bx + x, by + y);
                    let p = pixels[sy * 64 + sx];
                    let (r, g, b) = (
                        ((p >> 16) & 255) as i32,
                        ((p >> 8) & 255) as i32,
                        (p & 255) as i32,
                    );
                    samples[0][y * 8 + x] =
                        ((19595 * r + 38470 * g + 7471 * b + 32768) >> 16) - 128;
                    samples[1][y * 8 + x] = (-11059 * r - 21709 * g + 32768 * b + 32768) >> 16;
                    samples[2][y * 8 + x] = (32768 * r - 27439 * g - 5329 * b + 32768) >> 16;
                }
            }
            for c in 0..3 {
                let coeff = dct(&samples[c]);
                let delta = coeff[0] - last[c];
                last[c] = coeff[0];
                let size = (32 - delta.unsigned_abs().leading_zeros()) as usize;
                let (code, n) = dc[size];
                w.bits(code, n)?;
                w.number(delta)?;
                let mut run = 0;
                for k in 1..64 {
                    let value = coeff[ZIG[k]];
                    if value == 0 {
                        run += 1;
                        continue;
                    }
                    while run >= 16 {
                        let (code, n) = ac[0xf0];
                        w.bits(code, n)?;
                        run -= 16;
                    }
                    let size = (32 - value.unsigned_abs().leading_zeros()) as usize;
                    let (code, n) = ac[run * 16 + size];
                    w.bits(code, n)?;
                    w.number(value)?;
                    run = 0;
                }
                if run != 0 {
                    let (code, n) = ac[0];
                    w.bits(code, n)?;
                }
            }
        }
    }
    if w.count != 0 {
        let pad = 8 - w.count;
        w.bits((1 << pad) - 1, pad)?;
    }
    w.bytes(&[255, 217])?;
    Some(w.at)
}
