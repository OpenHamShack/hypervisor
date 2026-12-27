//! Texels in micro-tiles, whichever GPU reads them.
//!
//! Both V3D generations read 32-bit textures as **micro-tiles** ("utiles"):
//! 4x4 texels, 64 bytes, row-major inside. Where the micro-tiles go
//! differs: the Zero's V3D 2.1 snakes them through 4 KB T-format tiles
//! (host/bcm2710-gfx tiling.rs), and the Pi 400's V3D 4.2 stacks them in UIF
//! columns of 8x8 blocks (host/bcm2711-gfx tex.rs). So the front end writes
//! textures - the model's, and above all the guest's LCD, every frame -
//! through `Utiles`, which says only where micro-tile (ux, uy) starts,
//! and each backend says that for its own layout. The conversion inner
//! loops are the same for both, and stay where they were tuned.
//!
//! Rows count from the first in memory, which is texture coordinate t = 0.

/// A 32-bit texture layout built of micro-tiles.
pub trait Utiles {
    /// The image's size in texels (not the padding).
    fn size(&self) -> (u32, u32);
    /// Micro-tiles across and down, padding included.
    fn utiles(&self) -> (u32, u32);
    /// Word (texel) offset of micro-tile (ux, uy)'s first texel.
    fn utile_word(&self, ux: u32, uy: u32) -> usize;
    /// The whole layout's bytes.
    fn bytes(&self) -> usize;

    /// Word offset of texel (x, y).
    fn offset(&self, x: u32, y: u32) -> usize {
        self.utile_word(x / 4, y / 4) + ((y % 4) * 4 + x % 4) as usize
    }

    /// Every texel from `texel(x, y)`, padding included (clamped to the
    /// image's edge, so a bilinear sample at the border has no seam).
    fn fill(&self, dst: &mut [u32], mut texel: impl FnMut(u32, u32) -> u32)
    where
        Self: Sized,
    {
        let (w, h) = self.size();
        let (ua, ud) = self.utiles();
        for uy in 0..ud {
            for ux in 0..ua {
                let at = self.utile_word(ux, uy);
                for k in 0..16u32 {
                    let (x, y) = (ux * 4 + k % 4, uy * 4 + k / 4);
                    dst[at + k as usize] = texel(x.min(w - 1), y.min(h - 1));
                }
            }
        }
    }
}

/// LT ("linear tile"): micro-tiles in plain raster order, padded to whole
/// micro-tiles. Both GPUs read a small texture this way, and the front
/// end's tests use it as the plainest layout there is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Lt {
    pub w: u32,
    pub h: u32,
}

impl Utiles for Lt {
    fn size(&self) -> (u32, u32) {
        (self.w, self.h)
    }
    fn utiles(&self) -> (u32, u32) {
        (self.w.div_ceil(4), self.h.div_ceil(4))
    }
    fn utile_word(&self, ux: u32, uy: u32) -> usize {
        ((uy * self.w.div_ceil(4) + ux) * 16) as usize
    }
    fn bytes(&self) -> usize {
        (self.w.div_ceil(4) * self.h.div_ceil(4) * 64) as usize
    }
}

/// One RGB565 texel of the radio's 3D model as an opaque 0xAARRGGBB
/// texel, each channel widened by repeating its top bits so white stays
/// white. The model's art is ours, not VDC5's, so it keeps the expansion
/// both GPUs' goldens were measured with; the LCD uses `lcd_rgb565`.
#[inline(always)]
pub fn rgb565(v: u16) -> u32 {
    let v = v as u32;
    let r = (v >> 11) & 31;
    let g = (v >> 5) & 63;
    let b = v & 31;
    0xff00_0000 | (r << 3 | r >> 2) << 16 | (g << 2 | g >> 4) << 8 | (b << 3 | b >> 2)
}

/// One pixel of a VDC5 RGB565 plane (little-endian in memory, as VDC5
/// reads the IC-7300's and IC-9700's planes) as VDC5 itself widens it to
/// 8 bits a channel (R01UH0403EJ0700 §35.1.2 (14), rza1 `expand5` /
/// `expand6`), so the LCD on HDMI is the shade hv's own composed path
/// (LCD_READBACK, screenshots) gives it, whether one plane is shown or
/// several. Until 24 Dec 2026 this was `rgb565`'s bit repetition, one
/// higher or lower in 7 of the 32 five-bit codes; the top bits, and so
/// every RGB565 screenshot, are the same either way.
///
/// The IC-7610's LCD (compose_7610, rza1 vdc5_7610) is a separate model
/// that was not part of that change and keeps the repetition.
#[inline(always)]
pub fn lcd_rgb565(v: u16) -> u32 {
    #[cfg(not(feature = "ic7610-display"))]
    {
        use rza1::vdc5_pixel::{expand5, expand6};
        let v = v as u32;
        0xff00_0000 | expand5(v >> 11 & 31) << 16 | expand6(v >> 5 & 63) << 8 | expand5(v & 31)
    }
    #[cfg(feature = "ic7610-display")]
    {
        rgb565(v)
    }
}

/// Convert an RGB565 plane (`stride` bytes a line) into a texture of the
/// same size in layout `t`. One micro-tile at a time: its 64 bytes are
/// written whole, and the four source rows it reads are each 8 bytes. The
/// plane's size must be the texture's, a multiple of 4 each way (the
/// IC-7300's 480x272 is). The plane is the LCD's, so it is widened as
/// VDC5 widens it (`lcd_rgb565`).
#[inline]
pub fn rgb565_into<L: Utiles>(src: &[u8], stride: usize, t: &L, dst: &mut [u32]) {
    let (w, h) = t.size();
    debug_assert!(w % 4 == 0 && h % 4 == 0);
    for uy in 0..h / 4 {
        for ux in 0..w / 4 {
            let at = t.utile_word(ux, uy);
            let out = &mut dst[at..at + 16];
            for r in 0..4 {
                let row = (uy * 4 + r) as usize * stride + ux as usize * 8;
                let p = &src[row..row + 8];
                for c in 0..4 {
                    out[(r * 4 + c) as usize] = lcd_rgb565(u16::from_le_bytes([p[2 * c as usize], p[2 * c as usize + 1]]));
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The LCD is widened as VDC5 does, the model by bit repetition: the
    /// same top bits, so an RGB565 screenshot cannot tell them apart, but
    /// 8-bit texels differ where the rounding does (5-bit 3: 25 against 24;
    /// 6-bit 11: 45 against 44).
    #[test]
    #[cfg(not(feature = "ic7610-display"))]
    fn the_lcd_rounds_as_vdc5_and_the_model_repeats_bits() {
        assert_eq!(lcd_rgb565(3 << 11), 0xff19_0000);
        assert_eq!(rgb565(3 << 11), 0xff18_0000);
        assert_eq!(lcd_rgb565(11 << 5), 0xff00_2d00);
        assert_eq!(rgb565(11 << 5), 0xff00_2c00);
        for v in [0u16, 0xffff, 0xf800, 0x07e0, 0x001f] {
            assert_eq!(lcd_rgb565(v), rgb565(v));
        }
    }

    #[test]
    fn rgb565_widens_to_full_range() {
        assert_eq!(rgb565(0xffff), 0xffff_ffff);
        assert_eq!(rgb565(0x0000), 0xff00_0000);
        assert_eq!(rgb565(0xf800), 0xffff_0000);
        assert_eq!(rgb565(0x07e0), 0xff00_ff00);
        assert_eq!(rgb565(0x001f), 0xff00_00ff);
        // Mid grey stays grey: 16/31 and 32/63.
        assert_eq!(rgb565(16 << 11 | 32 << 5 | 16), 0xff84_8284);
    }

    #[test]
    fn lt_is_micro_tiles_in_raster_order() {
        let t = Lt { w: 16, h: 16 };
        assert_eq!(t.bytes(), 16 * 16 * 4);
        assert_eq!(t.offset(4, 0), 16);
        assert_eq!(t.offset(0, 4), 64);
        assert_eq!(t.offset(5, 6), 64 + 16 + 2 * 4 + 1);
        assert_eq!(Lt { w: 4, h: 1 }.bytes(), 64);
    }

    #[test]
    fn a_plane_converts_texel_for_texel() {
        let (w, h, stride) = (480u32, 272u32, 1024usize);
        let mut src = vec![0u8; stride * h as usize];
        for y in 0..h {
            for x in 0..w {
                let v = ((x * 37 + y * 101) & 0xffff) as u16;
                let o = y as usize * stride + x as usize * 2;
                src[o..o + 2].copy_from_slice(&v.to_le_bytes());
            }
        }
        let t = Lt { w, h };
        let mut dst = vec![0u32; t.bytes() / 4];
        rgb565_into(&src, stride, &t, &mut dst);
        for y in 0..h {
            for x in 0..w {
                let v = ((x * 37 + y * 101) & 0xffff) as u16;
                assert_eq!(dst[t.offset(x, y)], lcd_rgb565(v), "({x}, {y})");
            }
        }
    }

    #[test]
    fn fill_clamps_the_padding_to_the_edge() {
        let t = Lt { w: 38, h: 38 };
        let mut dst = vec![0u32; t.bytes() / 4];
        t.fill(&mut dst, |x, y| x << 16 | y);
        assert_eq!(dst[t.offset(37, 5)], 37 << 16 | 5);
        assert_eq!(dst[t.offset(39, 5)], 37 << 16 | 5);
        assert_eq!(dst[t.offset(2, 39)], 2 << 16 | 37);
    }
}
