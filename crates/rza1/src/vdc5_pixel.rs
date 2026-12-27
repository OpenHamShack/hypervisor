//! Pixel decoding shared by LCD readback and the GPU compositor: every
//! graphics format of RZ/A1H VDC5 (R01UH0403EJ0700 §35.1.2 (10), (11),
//! (14); §35.1.15) and the alpha-blend arithmetic of §35.1.14.
use super::vdc5::PixelFormat;

/// Alpha blending in a rectangular area (GRn_ARC_*, §35.1.10): the
/// rectangle relative to the plane's area origin, and the alpha the fade
/// has reached this frame. GR0 and OIR have none (Table 35.18 note 1).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Alpha {
    pub value: u8,
    /// GRn_ARC_MUL: the rectangle's alpha times the pixel's own (§35.1.16).
    pub multiply: bool,
    pub x: i32,
    pub y: i32,
    pub w: u32,
    pub h: u32,
}
impl Alpha {
    pub fn contains(self, x: u32, y: u32) -> bool {
        let (x, y) = (x as i32 - self.x, y as i32 - self.y);
        x >= 0 && y >= 0 && (x as u32) < self.w && (y as u32) < self.h
    }
    /// `c` with the rectangle's alpha inside it; unchanged outside.
    pub fn apply(self, c: u32, x: u32, y: u32) -> u32 {
        if !self.contains(x, y) { return c; }
        let a = if self.multiply { ((c >> 24) * self.value as u32 + 127) / 255 } else { self.value as u32 };
        (c & 0xffffff) | a << 24
    }
}

/// §35.1.2 (14) bit extension, as the manual states it: a 5-bit channel
/// is R × 263 ÷ 32 and a 6-bit one G × 259 ÷ 64, "round off to an
/// integer" (taken as rounding to nearest: truncating would make 31 254,
/// and white not white). hv replicated the top bits until 24 Dec 2026,
/// which differs by one for 7 of the 32 five-bit codes; both keep the
/// top bits, so RGB565 survives a round trip through 8 bits either way.
pub fn expand5(x: u32) -> u32 { (x * 263 + 16) / 32 }
pub fn expand6(x: u32) -> u32 { (x * 259 + 32) / 64 }

/// VDC5 colour registers (GRn_AB9..AB11, the CLUT1 colours and the chroma
/// key's replacement) pack A:G:B:R, high byte first; the compositor works
/// in A:R:G:B.
pub fn agbr_to_argb(v: u32) -> u32 {
    (v & 0xff00_0000) | (v & 0xff) << 16 | (v >> 16 & 0xff) << 8 | (v >> 8 & 0xff)
}

/// One pixel as the plane's format gives it: A:R:G:B after bit extension
/// and palette lookup, and its CLUT index for CLUT-index chroma key
/// (§35.1.12; `None` for direct colour).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Px {
    pub argb: u32,
    pub index: Option<u8>,
}

/// Pixel `x` of one line of a frame buffer, `line` starting at the line's
/// first byte (an 8-byte-aligned address: GRn_BASE's low three bits and
/// LN_OFF's low five are fixed at zero). `palette` is the plane's active
/// CLUT table (CLUT8/CLUT4); `clut1` is GRn_AB10/AB11 as A:R:G:B, which is
/// both CLUT1's two colours and αRGB1555/RGBα5551's two alphas (A0, A1).
///
/// Bytes are taken in display order: the 64-bit bus beat with RDSWA's
/// byte/halfword/word swaps applied, most significant byte first (Figure
/// 35.4/35.5), so display byte `i` of a beat is memory byte `i ^ (7 ^ swap)`.
/// RGB565 with RDSWA 6 is then plain little-endian halfwords and CLUT8 with
/// RDSWA 7 ascending bytes. Sub-byte pixels take the high bits first:
/// CLUT4's pixel 0 is the first display byte's top nibble.
pub fn decode(format: PixelFormat, swap: u8, line: &[u8], x: u32, palette: &[u32], clut1: [u32; 2]) -> Px {
    use PixelFormat::*;
    let byte = |i: usize| line.get(i ^ (7 ^ swap as usize)).copied().unwrap_or(0) as u32;
    let x = x as usize;
    let direct = |argb| Px { argb, index: None };
    let lut = |i: u32| Px { argb: palette.get(i as usize).copied().unwrap_or(0), index: Some(i as u8) };
    match format {
        Rgb565 => {
            let v = byte(2 * x) << 8 | byte(2 * x + 1);
            direct(0xff00_0000 | expand5(v >> 11) << 16 | expand6(v >> 5 & 63) << 8 | expand5(v & 31))
        }
        Argb1555 => {
            let v = byte(2 * x) << 8 | byte(2 * x + 1);
            let a = clut1[(v >> 15) as usize] & 0xff00_0000;
            direct(a | expand5(v >> 10 & 31) << 16 | expand5(v >> 5 & 31) << 8 | expand5(v & 31))
        }
        Rgba5551 => {
            let v = byte(2 * x) << 8 | byte(2 * x + 1);
            let a = clut1[(v & 1) as usize] & 0xff00_0000;
            direct(a | expand5(v >> 11) << 16 | expand5(v >> 6 & 31) << 8 | expand5(v >> 1 & 31))
        }
        Argb4444 => {
            let v = byte(2 * x) << 8 | byte(2 * x + 1);
            direct(((v >> 12) * 17) << 24 | ((v >> 8 & 15) * 17) << 16 | ((v >> 4 & 15) * 17) << 8 | ((v & 15) * 17))
        }
        Argb8888 => direct(byte(4 * x) << 24 | byte(4 * x + 1) << 16 | byte(4 * x + 2) << 8 | byte(4 * x + 3)),
        // The top display byte is fixed 0x00 and ignored: always opaque.
        Rgb888 => direct(0xff00_0000 | byte(4 * x + 1) << 16 | byte(4 * x + 2) << 8 | byte(4 * x + 3)),
        Rgba8888 => direct(byte(4 * x + 3) << 24 | byte(4 * x) << 16 | byte(4 * x + 1) << 8 | byte(4 * x + 2)),
        Clut8 => lut(byte(x)),
        Clut4 => lut(byte(x / 2) >> (if x.is_multiple_of(2) { 4 } else { 0 }) & 15),
        Clut1 => {
            let bit = byte(x / 8) >> (7 - x % 8) & 1;
            Px { argb: clut1[bit as usize], index: Some(bit as u8) }
        }
        // YCbCr is GR0/GR1 only, and no radio uses it; reserved codes
        // read nothing the manual defines.
        YCbCr422 | YCbCr444 | Reserved(_) => direct(0),
    }
}

/// `decode` for a byte-addressed pixel of an 8-bit-or-wider format: the
/// view the GPU compositor (gfx3d) uses, which addresses a plane by byte.
pub fn pixel(format: PixelFormat, swap: u8, bytes: &[u8], offset: usize, palette: &[u32]) -> u32 {
    let bpp = (format.bits_per_pixel() / 8).max(1) as usize;
    let beat = offset & !7;
    let line = bytes.get(beat..).unwrap_or(&[]);
    decode(format, swap, line, ((offset - beat) / bpp) as u32, palette, [0, 0]).argb
}

/// §35.1.14 with GRn_ACALC_MD 0: each channel (current × α + lower ×
/// (255 − α)) ÷ 256, rounded up when there is a fraction. Note the 256,
/// not 255: hv blended with ÷255 rounded to nearest until 24 Dec 2026,
/// which differs from it by one in some channels. α 255 and α 0 still give
/// exactly the current and the lower pixel.
pub fn over(src: u32, dst: u32) -> u32 {
    let a = src >> 24;
    if a == 255 { return src; }
    if a == 0 { return dst | 0xff00_0000; }
    let mut out = 0xff00_0000;
    for sh in [0, 8, 16] {
        out |= ((src >> sh & 255) * a + (dst >> sh & 255) * (255 - a)).div_ceil(256) << sh;
    }
    out
}

/// GRn_ACALC_MD 1, alpha premultiplied in the current graphics. The manual
/// prints (current + lower × (255 − α)) ÷ 256, which would divide the
/// current pixel by 256 too and can only be a slip in the formula: what is
/// modelled is current + lower × (255 − α) ÷ 256 (rounded up, at most 255),
/// the standard premultiplied "over". Unverified on silicon.
pub fn over_premultiplied(src: u32, dst: u32) -> u32 {
    let a = src >> 24;
    let mut out = 0xff00_0000;
    for sh in [0, 8, 16] {
        out |= ((src >> sh & 255) + ((dst >> sh & 255) * (255 - a)).div_ceil(256)).min(255) << sh;
    }
    out
}

pub fn rgb565(c: u32) -> u16 {
    (((c >> 8) & 0xf800) | ((c >> 5) & 0x7e0) | ((c >> 3) & 31)) as u16
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn rdswa_orders_every_byte_of_a_64_bit_read() {
        let bytes = [0, 1, 2, 3, 4, 5, 6, 7];
        let palette = core::array::from_fn::<_, 256, _>(|i| 0xff00_0000 | i as u32);
        // Memory byte addresses, from most to least significant display byte.
        let orders = [
            [7,6,5,4,3,2,1,0], [6,7,4,5,2,3,0,1],
            [5,4,7,6,1,0,3,2], [4,5,6,7,0,1,2,3],
            [3,2,1,0,7,6,5,4], [2,3,0,1,6,7,4,5],
            [1,0,3,2,5,4,7,6], [0,1,2,3,4,5,6,7],
        ];
        for (swap, order) in orders.into_iter().enumerate() {
            for (x, index) in order.into_iter().enumerate() {
                assert_eq!(pixel(PixelFormat::Clut8, swap as u8, &bytes, x, &palette), palette[index]);
            }
            for x in 0..4 {
                let raw = u16::from_be_bytes([bytes[order[x*2]], bytes[order[x*2+1]]]);
                assert_eq!(rgb565(pixel(PixelFormat::Rgb565, swap as u8, &bytes, x*2, &[])), raw);
            }
        }
        let rgb = [0, 0xf8, 0xe0, 7, 0x1f, 0, 0xff, 0xff];
        assert_eq!((0..4).map(|x| pixel(PixelFormat::Rgb565, 6, &rgb, x*2, &[])).collect::<Vec<_>>(),
            [0xffff0000, 0xff00ff00, 0xff0000ff, 0xffffffff]);
    }

    #[test]
    fn the_manuals_bit_extension_rounds_and_still_round_trips_rgb565() {
        // R × 263 ÷ 32 rounded is not the replicate-the-top-bits expansion
        // other emulators use: 3 becomes 25 (replicating gives 24). It does
        // keep every code's top bits, so an opaque RGB565 picture reads
        // back unchanged as RGB565.
        assert_eq!((expand5(3), expand5(20), expand5(31)), (25, 164, 255));
        assert_eq!((expand6(11), expand6(48), expand6(63)), (45, 194, 255));
        assert!((0..32).all(|x| expand5(x) >> 3 == x) && (0..64).all(|x| expand6(x) >> 2 == x));
        assert_eq!((expand5(0), expand6(0)), (0, 0));
    }

    #[test]
    fn argb4444_and_rectangular_constant_or_multiplied_alpha() {
        let c = pixel(PixelFormat::Argb4444, 6, &[0x0f, 0x8f], 0, &[]);
        assert_eq!(c, 0x88ff00ff);
        let a = Alpha { value: 128, multiply: false, x: 1, y: 2, w: 3, h: 4 };
        assert_eq!(a.apply(c, 1, 2), 0x80ff00ff);
        assert_eq!(a.apply(c, 0, 2), c);
        assert_eq!(a.apply(c, 4, 2), c);
        assert_eq!(a.apply(c, 1, 6), c);
        assert_eq!(Alpha { multiply: true, ..a }.apply(c, 1, 2), 0x44ff00ff);
    }

    /// Eight bytes in display order (RDSWA 7 reads memory ascending).
    fn beat(display: [u8; 8]) -> [u8; 8] { display }

    #[test]
    fn every_16_and_32_bit_format_decodes_its_channels_where_figure_35_4_puts_them() {
        let none = [0u32; 0];
        // A0 = 0x40, A1 = 0xc0 (GRn_AB10/AB11's alpha bytes), colours unused here.
        let a01 = [0x4000_0000, 0xc000_0000];
        // αRGB1555 1_11111_00000_10000 then 0_00001_11111_00000.
        let b = beat([0xfc, 0x10, 0x07, 0xe0, 0, 0, 0, 0]);
        assert_eq!(decode(PixelFormat::Argb1555, 7, &b, 0, &none, a01).argb, 0xc0ff_0084);
        assert_eq!(decode(PixelFormat::Argb1555, 7, &b, 1, &none, a01).argb, 0x4008_ff00);
        // RGBα5551: 11111_00000_10000_1 then 00001_11111_00000_0.
        let b = beat([0xf8, 0x21, 0x0f, 0xc0, 0, 0, 0, 0]);
        assert_eq!(decode(PixelFormat::Rgba5551, 7, &b, 0, &none, a01).argb, 0xc0ff_0084);
        assert_eq!(decode(PixelFormat::Rgba5551, 7, &b, 1, &none, a01).argb, 0x4008_ff00);
        // αRGB8888, RGB888 (top byte ignored) and RGBα8888.
        let b = beat([0x80, 0x11, 0x22, 0x33, 0x55, 0x44, 0x66, 0x77]);
        assert_eq!(decode(PixelFormat::Argb8888, 7, &b, 0, &none, a01).argb, 0x8011_2233);
        assert_eq!(decode(PixelFormat::Rgb888, 7, &b, 1, &none, a01).argb, 0xff44_6677);
        assert_eq!(decode(PixelFormat::Rgba8888, 7, &b, 0, &none, a01).argb, 0x3380_1122);
    }

    #[test]
    fn clut4_and_clut1_take_the_high_bits_first_and_clut1_uses_ab10_ab11() {
        let palette = core::array::from_fn::<_, 256, _>(|i| 0xff00_0000 | (i as u32 * 0x010101));
        let b = beat([0x1f, 0xa5, 0, 0, 0, 0, 0, 0x81]);
        let px: Vec<_> = (0..4).map(|x| decode(PixelFormat::Clut4, 7, &b, x, &palette, [0; 2])).collect();
        assert_eq!(px.iter().map(|p| p.index.unwrap()).collect::<Vec<_>>(), [1, 15, 10, 5]);
        assert_eq!(px[1].argb, 0xff0f_0f0f, "through the palette");
        // CLUT1: byte 0 = 0001_1111, MSB first; byte 7 = 1000_0001.
        let c01 = [0x11_22_33_44, 0xff_aa_bb_cc];
        let bits: Vec<_> = (0..8).map(|x| decode(PixelFormat::Clut1, 7, &b, x, &palette, c01).index.unwrap()).collect();
        assert_eq!(bits, [0, 0, 0, 1, 1, 1, 1, 1]);
        assert_eq!(decode(PixelFormat::Clut1, 7, &b, 56, &palette, c01).argb, 0xff_aa_bb_cc);
        assert_eq!(decode(PixelFormat::Clut1, 7, &b, 57, &palette, c01).argb, 0x11_22_33_44);
        assert_eq!(agbr_to_argb(0x80_10_20_30), 0x80_30_10_20, "A:G:B:R to A:R:G:B");
    }

    #[test]
    fn blending_divides_by_256_and_rounds_up_as_section_35_1_14_says() {
        // (10 × 1 + 0 × 254) ÷ 256 = 0.04, rounded up 1 (÷255 to nearest said 0);
        // (200 × 128 + 100 × 127) ÷ 256 = 149.6, up to 150.
        assert_eq!(over(0x01_00_00_0a, 0xff00_0000) & 0xff, 1);
        assert_eq!(over(0x80_c8_00_00, 0xff_64_00_00) >> 16 & 0xff, 150);
        // The ends are exact.
        for c in [0u32, 1, 127, 254, 255] {
            assert_eq!(over(0xff00_0000 | c, 0xff00_00ff) & 0xff, c);
            assert_eq!(over(c, 0xff00_0000 | c) & 0xff, c);
        }
        // Premultiplied: current + lower × (255 − α) ÷ 256: 0x40 + 255 × 127 ÷ 256 (126.5, up to 127).
        assert_eq!(over_premultiplied(0x80_40_00_00, 0xff_ff_00_00) >> 16 & 0xff, 0x40 + 127);
        assert_eq!(over_premultiplied(0xff_ff_ff_ff, 0xff_ff_ff_ff), 0xffff_ffff, "clamped");
    }
}
