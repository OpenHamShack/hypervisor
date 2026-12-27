//! 32-bit textures in T format, and the guest's LCD converted into one.
//!
//! The TMU reads every non-raster texture as 64-byte micro-tiles (4x4
//! texels at four bytes); in T format sixteen of those make a 1 KB
//! sub-tile, four sub-tiles a 4 KB tile (32x32 texels), and tiles run in
//! rows that snake: left to right on even rows, right to left on odd
//! ones, with the sub-tiles of a tile in the order BL, TL, TR, BR on even
//! rows and TR, BR, BL, TL on odd ones. This is the sibling kernel's `tiling`
//! (libs/v3d/src/tiling.rs, after Mesa's vc4_tiling.c), which draws on
//! the chip, cut down to the one depth used here. Raster RGBA32R is not an
//! option: the sibling kernel found it broken on the board (docs/arena-demo.md).
//!
//! Small images are LT instead ("linear tile"): micro-tiles in plain
//! raster order. The TMU picks the layout from the size, so the image must
//! be laid out to match: Mesa's rule, which draws, is LT when a side is at
//! most four micro-tiles (16 texels here); the guide's is LT below one
//! 4 KB tile a side. For the power-of-two sizes used here they agree
//! (16 is LT by both, 32 T by both), and `for_size` refuses the sizes
//! where they would not.
//!
//! Rows count from the first in memory, which is texture coordinate t = 0.

/// A T-format texture of `w` x `h` 32-bit texels, padded to whole 32x32
/// tiles. The TMU is told the real size; the padding is never sampled
/// (clamped coordinates).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct T32 {
    pub w: u32,
    pub h: u32,
    pub tiles_across: u32,
    pub tiles_down: u32,
    /// LT: micro-tiles in raster order (then `tiles_*` count micro-tiles).
    pub lt: bool,
}

const EVEN_SUBTILES: [u32; 4] = [0, 3, 1, 2];
const ODD_SUBTILES: [u32; 4] = [2, 1, 3, 0];

impl T32 {
    pub const fn new(w: u32, h: u32) -> T32 {
        T32 { w, h, tiles_across: w.div_ceil(32), tiles_down: h.div_ceil(32), lt: false }
    }

    /// LT layout, padded to whole micro-tiles.
    pub const fn new_lt(w: u32, h: u32) -> T32 {
        T32 { w, h, tiles_across: w.div_ceil(4), tiles_down: h.div_ceil(4), lt: true }
    }

    /// The layout the TMU will read an image of this size in, where both
    /// readings of its rule agree; None for a side of 17 to 31 texels with
    /// the other side bigger than 16.
    pub fn for_size(w: u32, h: u32) -> Option<T32> {
        if w <= 16 || h <= 16 {
            Some(T32::new_lt(w, h))
        } else if w >= 32 && h >= 32 {
            Some(T32::new(w, h))
        } else {
            None
        }
    }

    pub const fn bytes(&self) -> usize {
        (self.tiles_across * self.tiles_down * if self.lt { 64 } else { 4096 }) as usize
    }

    /// Micro-tiles across and down, padding included.
    const fn utiles(&self) -> (u32, u32) {
        if self.lt { (self.tiles_across, self.tiles_down) } else { (self.tiles_across * 8, self.tiles_down * 8) }
    }

    /// Word (texel) offset of the micro-tile holding texel (x, y), x and y
    /// multiples of 4.
    #[inline]
    fn utile_word(&self, ux: u32, uy: u32) -> usize {
        if self.lt {
            return ((uy * self.tiles_across + ux) * 16) as usize;
        }
        let (tx, ty) = (ux / 8, uy / 8);
        let odd = ty & 1 == 1;
        let tx = if odd { self.tiles_across - 1 - tx } else { tx };
        let sub = ((uy >> 2) & 1) << 1 | (ux >> 2) & 1;
        let place = if odd { ODD_SUBTILES[sub as usize] } else { EVEN_SUBTILES[sub as usize] };
        (((ty * self.tiles_across + tx) * 4096 + place * 1024 + ((uy & 3) * 4 + (ux & 3)) * 64) / 4) as usize
    }
}

/// The front end writes textures (the LCD's, the model's) through this.
impl Utiles for T32 {
    fn size(&self) -> (u32, u32) {
        (self.w, self.h)
    }
    fn utiles(&self) -> (u32, u32) {
        T32::utiles(self)
    }
    #[inline]
    fn utile_word(&self, ux: u32, uy: u32) -> usize {
        T32::utile_word(self, ux, uy)
    }
    fn bytes(&self) -> usize {
        T32::bytes(self)
    }
}

/// The RGB565 conversions are the front end's (gfx3d::texel), the same
/// for both GPUs' layouts.
pub use gfx3d::texel::{Utiles, rgb565};

#[cfg(test)]
mod tests {
    use super::*;

    /// The sibling kernel's `Tiled::offset` for T format, verbatim but for the
    /// depth fixed at four bytes: the reference this module must match.
    fn reference(padded_w: u32, x: u32, y: u32) -> usize {
        let (uw, uh, cpp) = (4u32, 4u32, 4u32);
        let (ux, uy) = (x / uw, y / uh);
        let inside = (y % uh) * uw * cpp + (x % uw) * cpp;
        let utiles_across = padded_w / uw;
        let tiles_across = utiles_across / 8;
        let (tx, ty) = (ux / 8, uy / 8);
        let odd = ty & 1 == 1;
        let tx = if odd { tiles_across - 1 - tx } else { tx };
        let sub = (((uy >> 2) & 1) << 1 | (ux >> 2) & 1) as usize;
        let place = if odd { ODD_SUBTILES[sub] } else { EVEN_SUBTILES[sub] };
        ((ty * tiles_across + tx) * 4096 + place * 1024 + ((uy & 3) * 4 + (ux & 3)) * 64 + inside) as usize
    }

    #[test]
    fn offsets_match_the_sibling_kernels_t_format() {
        for (w, h) in [(480, 272), (64, 64), (96, 64), (33, 70)] {
            let t = T32::new(w, h);
            for y in 0..t.tiles_down * 32 {
                for x in 0..t.tiles_across * 32 {
                    assert_eq!(t.offset(x, y) * 4, reference(t.tiles_across * 32, x, y), "{w}x{h} at ({x}, {y})");
                }
            }
        }
    }

    #[test]
    fn small_images_are_lt_micro_tiles_in_raster_order() {
        let t = T32::for_size(16, 16).unwrap();
        assert!(t.lt);
        assert_eq!(t.bytes(), 16 * 16 * 4);
        assert_eq!(t.offset(4, 0), 16, "the second micro-tile");
        assert_eq!(t.offset(0, 4), 64, "the second row of them");
        assert_eq!(t.offset(5, 6), 64 + 16 + 2 * 4 + 1);
        let t = T32::for_size(4, 1).unwrap();
        assert_eq!(t.bytes(), 64);
        assert!(!T32::for_size(32, 32).unwrap().lt);
        assert!(!T32::for_size(512, 512).unwrap().lt);
        assert_eq!(T32::for_size(24, 64), None);
        assert!(T32::for_size(64, 8).unwrap().lt);
    }

    #[test]
    fn the_lcd_texture_is_whole_tiles() {
        let t = T32::new(480, 272);
        assert_eq!((t.tiles_across, t.tiles_down), (15, 9));
        assert_eq!(t.bytes(), 15 * 9 * 4096);
    }

    #[test]
    fn every_padded_texel_has_its_own_word() {
        let t = T32::new(96, 70);
        let mut seen = vec![false; t.bytes() / 4];
        for y in 0..t.tiles_down * 32 {
            for x in 0..t.tiles_across * 32 {
                let o = t.offset(x, y);
                assert!(!seen[o]);
                seen[o] = true;
            }
        }
        assert!(seen.iter().all(|&s| s));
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
        let t = T32::new(w, h);
        let mut dst = vec![0u32; t.bytes() / 4];
        gfx3d::texel::rgb565_into(&src, stride, &t, &mut dst);
        for y in 0..h {
            for x in 0..w {
                let v = ((x * 37 + y * 101) & 0xffff) as u16;
                assert_eq!(dst[t.offset(x, y)], gfx3d::texel::lcd_rgb565(v), "({x}, {y})");
            }
        }
    }

    #[test]
    fn fill_clamps_the_padding_to_the_edge() {
        let t = T32::new(40, 40);
        let mut dst = vec![0u32; t.bytes() / 4];
        t.fill(&mut dst, |x, y| x << 16 | y);
        assert_eq!(dst[t.offset(39, 5)], 39 << 16 | 5);
        assert_eq!(dst[t.offset(63, 5)], 39 << 16 | 5);
        assert_eq!(dst[t.offset(2, 63)], 2 << 16 | 39);
    }
}
