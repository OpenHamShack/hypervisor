//! Textures for the 4.2 TMU: where each texel of each mip level goes in
//! memory, and the two records a lookup names (texture state, sampler
//! state). the sibling kernel's libs/v3d42 tex.rs at d5b5266ca, with a chain's
//! levels in an array rather than a Vec, and its layouts given to the
//! front end as `gfx3d::texel::Utiles` (render.rs).
//!
//! All of it found by observation (13 Nov captures, tools/pi400-capture
//! `tri scene layout` and `more`): textures whose texels encode their own
//! x, y and level were uploaded through Mesa, and the buffers the GPU then
//! read were dumped byte for byte (tri's dump.rs), so every texel's
//! address is known for every level of chains from 1024x1024 down and of
//! long, thin and non-power-of-two sizes. What that showed, for 32-bit
//! texels:
//!
//! - **Micro-tiles** ("utiles") are 4x4 texels, 64 bytes, row-major.
//! - A level 4 texels wide or high, or less, is **LT**: utiles row-major
//!   across the level, padded to whole utiles.
//! - Up to 8 wide it is **UB-linear, one wide**; up to 16, **two wide**:
//!   8x8 "UB" blocks (2x2 utiles, row-major, 256 bytes) row-major, one or
//!   two to a row.
//! - Wider is **UIF**: columns four UBs (32 texels) wide and as tall as
//!   the level (padded to whole UBs), UBs row-major inside a column,
//!   columns one after another. When a column is 32 UBs tall or more
//!   (a level 256 texels high or more), every odd column has its byte
//!   offset XORed with 16 KB - its two halves swapped (seen at 256, 512
//!   and 1024; never at 128 or below).
//! - A chain is laid out **smallest level first**, each level directly
//!   below the next larger, level 0 last; the texture's address is level
//!   0's, and the TMU finds level N by stepping back over the sizes of
//!   levels 1..N. Mesa page-aligns level 0; we align it to 32 KB so a
//!   XORed level never starts with its 16 KB bit set (both readings of
//!   the XOR - from the level's start or the absolute address - then
//!   agree).
//!
//! The records' fields are those whose values moved with the inputs
//! across 20 textures (sizes, levels, filters, wraps); `texture_state`
//! and `sampler_state` say which bit is which and what is copied as seen.

pub const UTILE: u32 = 4;
pub const UB: u32 = 8;
pub const UB_BYTES: usize = 256;
pub const COLUMN_UBS: u32 = 4;
/// A UIF level this many UB rows tall or more is XORed.
pub const XOR_ROWS: u32 = 32;
pub const XOR_BYTES: usize = 16 << 10;
pub const LEVEL0_ALIGN: usize = 32 << 10;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Tiling {
    Lt,
    UbLinear1,
    UbLinear2,
    Uif { xor: bool },
}

/// One level's layout.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Level {
    pub w: u32,
    pub h: u32,
    pub tiling: Tiling,
    pub padded_w: u32,
    pub padded_h: u32,
}

impl Level {
    pub fn of(w: u32, h: u32) -> Level {
        let (tiling, pw, ph) = if w <= UTILE || h <= UTILE {
            (Tiling::Lt, w.next_multiple_of(UTILE), h.next_multiple_of(UTILE))
        } else if w <= UB {
            (Tiling::UbLinear1, UB, h.next_multiple_of(UB))
        } else if w <= 2 * UB {
            (Tiling::UbLinear2, 2 * UB, h.next_multiple_of(UB))
        } else {
            let ph = h.next_multiple_of(UB);
            (Tiling::Uif { xor: ph / UB >= XOR_ROWS }, w.next_multiple_of(UB * COLUMN_UBS), ph)
        };
        Level { w, h, tiling, padded_w: pw, padded_h: ph }
    }

    pub fn bytes(&self) -> usize {
        (self.padded_w * self.padded_h * 4) as usize
    }

    /// Byte offset of texel (x, y) from the level's start; y counts
    /// rows from the first in memory.
    pub fn offset(&self, x: u32, y: u32) -> usize {
        // Inside a utile, and the utile inside a UB.
        let in_utile = ((y % UTILE) * UTILE + x % UTILE) as usize * 4;
        let utile_in_ub = (((y % UB) / UTILE) * 2 + (x % UB) / UTILE) as usize * 64;
        match self.tiling {
            Tiling::Lt => {
                let across = self.padded_w / UTILE;
                (((y / UTILE) * across + x / UTILE) as usize) * 64 + in_utile
            }
            Tiling::UbLinear1 | Tiling::UbLinear2 => {
                let across = self.padded_w / UB;
                (((y / UB) * across + x / UB) as usize) * UB_BYTES + utile_in_ub + in_utile
            }
            Tiling::Uif { xor } => {
                let rows = self.padded_h / UB;
                let column = x / (UB * COLUMN_UBS);
                let ub = column * COLUMN_UBS * rows + (y / UB) * COLUMN_UBS + (x / UB) % COLUMN_UBS;
                let mut at = ub as usize * UB_BYTES;
                if xor && column % 2 == 1 {
                    at ^= XOR_BYTES;
                }
                at + utile_in_ub + in_utile
            }
        }
    }
}

/// How many levels a full chain of a w x h texture has.
pub fn chain_levels(w: u32, h: u32) -> u8 {
    (32 - w.max(h).leading_zeros()) as u8
}

/// Levels a chain can have: 4096 texels a side at most.
pub const MAX_LEVELS: usize = 13;

/// A chain's place in its buffer: level 0's offset (`base`), each level's
/// start, and the whole size. (the sibling kernel's holds the levels in a Vec;
/// here in an array, the renderer having no heap.)
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Chain {
    levels: [(usize, Level); MAX_LEVELS],
    n: usize,
    pub base: usize,
    pub bytes: usize,
}

impl Chain {
    pub fn of(w: u32, h: u32, levels: u8) -> Chain {
        let levels = (levels as usize).clamp(1, MAX_LEVELS);
        let level = |l: usize| Level::of((w >> l).max(1), (h >> l).max(1));
        let tail: usize = (1..levels).map(|l| level(l).bytes()).sum();
        let base = if levels > 1 { tail.next_multiple_of(LEVEL0_ALIGN) } else { 0 };
        let mut at = base;
        let mut out = [(0, level(0)); MAX_LEVELS];
        for (i, o) in out.iter_mut().enumerate().take(levels) {
            let l = level(i);
            if i > 0 {
                at -= l.bytes();
            }
            *o = (at, l);
        }
        Chain { levels: out, n: levels, base, bytes: base + level(0).bytes() }
    }

    /// Each level's offset in the chain and its layout, level 0 first.
    pub fn levels(&self) -> &[(usize, Level)] {
        &self.levels[..self.n]
    }

    /// The chain's bytes, from `texel(level, x, y)` as a little-endian
    /// word. Padding repeats the edge texel, as the Zero's chains do.
    #[cfg(test)]
    pub fn lay_out(&self, texel: impl FnMut(u8, u32, u32) -> u32) -> Vec<u8> {
        let mut out = vec![0u8; self.bytes];
        self.lay_out_into(&mut out, texel);
        out
    }

    /// As `lay_out`, into `out` (at least `bytes` long): the GPU's own
    /// memory.
    pub fn lay_out_into(&self, out: &mut [u8], mut texel: impl FnMut(u8, u32, u32) -> u32) {
        for (i, &(at, l)) in self.levels().iter().enumerate() {
            for y in 0..l.padded_h {
                for x in 0..l.padded_w {
                    let v = texel(i as u8, x.min(l.w - 1), y.min(l.h - 1));
                    let o = at + l.offset(x, y);
                    out[o..o + 4].copy_from_slice(&v.to_le_bytes());
                }
            }
        }
    }
}

/// Channel sources for the texture state's swizzle: what the TMU returns
/// as R, G, B and A.
pub mod swizzle {
    pub const ZERO: u8 = 0;
    pub const ONE: u8 = 1;
    /// The texel's first byte in memory, second, third, fourth.
    pub const X: u8 = 2;
    pub const Y: u8 = 3;
    pub const Z: u8 = 4;
    pub const W: u8 = 5;
    /// RGBA bytes in memory, as GL's RGBA8.
    pub const RGBA: [u8; 4] = [X, Y, Z, W];
    /// B, G, R, A bytes in memory - our 0xAARRGGBB words - returned as
    /// R, G, B, A.
    pub const BGRA: [u8; 4] = [Z, Y, X, W];
}

pub const STATE_BYTES: usize = 24;

fn put(b: &mut [u8], start: u32, size: u32, value: u64) {
    for i in 0..size {
        if value >> i & 1 != 0 {
            let bit = start + i;
            b[(bit / 8) as usize] |= 1 << (bit % 8);
        }
    }
}

/// The texture state record for an RGBA8 texture whose level 0 is at
/// `address` (a chain laid out by `Chain`). Bit positions:
/// address 0-31; the chain's bytes in 64-byte units 32-57; width 58-71,
/// height 72-85, depth (1) 86-99; 100-106 hold 4 for every RGBA8 texture
/// seen (copied as seen); 107 set when level 0 is UIF; the R, G, B, A
/// swizzles in three bits each from 108; the last level 120-123; 132
/// set when level 0 is XORed, 134 when it is UIF (both copied as seen
/// with the layouts they went with).
pub fn texture_state(address: u32, chain: &Chain, w: u32, h: u32, swz: [u8; 4]) -> [u8; STATE_BYTES] {
    let mut b = [0u8; STATE_BYTES];
    let l0 = chain.levels()[0].1;
    let uif = matches!(l0.tiling, Tiling::Uif { .. });
    let xor = matches!(l0.tiling, Tiling::Uif { xor: true });
    put(&mut b, 0, 32, address as u64);
    put(&mut b, 32, 26, (chain.bytes / 64) as u64);
    put(&mut b, 58, 14, w as u64);
    put(&mut b, 72, 14, h as u64);
    put(&mut b, 86, 14, 1);
    put(&mut b, 100, 7, 4);
    put(&mut b, 107, 1, uif as u64);
    for (i, s) in swz.iter().enumerate() {
        put(&mut b, 108 + 3 * i as u32, 3, *s as u64);
    }
    put(&mut b, 120, 4, (chain.levels().len() - 1) as u64);
    put(&mut b, 132, 1, xor as u64);
    put(&mut b, 134, 1, uif as u64);
    b
}

/// How a lookup filters and wraps.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Sampler {
    /// Bilinear within a level (magnification and minification).
    pub linear: bool,
    /// Between levels: linear (trilinear) or the nearest level.
    pub mip_linear: bool,
    pub clamp: bool,
    /// The texture has more than one level.
    pub mipmapped: bool,
}

/// The sampler state record. Bits 0-2: magnification, minification and
/// mip filters, each set for nearest (a NEAREST texture 7, LINEAR with
/// the nearest level 4, trilinear 0); the largest level of detail in
/// 4.8 fixed point at 20-31 (15.0 for a chain, 1/256 for one level, as
/// seen); the S and T wraps in three bits each from 48 (0 repeat, 1
/// clamp to the edge).
pub fn sampler_state(s: Sampler) -> [u8; STATE_BYTES] {
    let mut b = [0u8; STATE_BYTES];
    let nearest = !s.linear as u64;
    put(&mut b, 0, 1, nearest);
    put(&mut b, 1, 1, nearest);
    put(&mut b, 2, 1, (!s.mip_linear || !s.linear) as u64);
    put(&mut b, 20, 12, if s.mipmapped { 0xF00 } else { 1 });
    put(&mut b, 48, 3, s.clamp as u64);
    put(&mut b, 51, 3, s.clamp as u64);
    b
}

/// The two uniforms a lookup's `wrtmuc` writes: the texture state's
/// address with 3 (as Mesa writes for a four-channel 16-bit return, read
/// with two `ldtmu`), and the sampler state's with 4 - or 0 in a shader
/// that discards, as Mesa writes it there.
pub fn lookup_uniforms(texture_state: u32, sampler_state: u32, discards: bool) -> [u32; 2] {
    [texture_state | 3, sampler_state | if discards { 0 } else { 4 }]
}

#[cfg(test)]
mod tests {
    use super::*;

    fn words(b: &[u8]) -> Vec<u32> {
        b.chunks(4).map(|c| u32::from_le_bytes(c.try_into().unwrap())).collect()
    }

    #[test]
    fn levels_take_the_tiling_their_size_gives() {
        assert_eq!(Level::of(4, 16).tiling, Tiling::Lt);
        assert_eq!(Level::of(16, 4).tiling, Tiling::Lt);
        assert_eq!(Level::of(8, 32).tiling, Tiling::UbLinear1);
        assert_eq!(Level::of(16, 64).tiling, Tiling::UbLinear2);
        assert_eq!(Level::of(32, 8).tiling, Tiling::Uif { xor: false });
        assert_eq!(Level::of(128, 128).tiling, Tiling::Uif { xor: false });
        assert_eq!(Level::of(256, 256).tiling, Tiling::Uif { xor: true });
        assert_eq!(Level::of(512, 128).tiling, Tiling::Uif { xor: false });
        // Padded to whole utiles, UBs and columns.
        assert_eq!(Level::of(2, 8).bytes(), 128);
        assert_eq!(Level::of(1, 1).bytes(), 64);
        assert_eq!(Level::of(20, 12).bytes(), 32 * 16 * 4);
        assert_eq!(Level::of(100, 60).bytes(), 128 * 64 * 4);
        assert_eq!(Level::of(33, 17).bytes(), 64 * 24 * 4);
    }

    /// Texel addresses as the 13 Nov layout capture found them, in
    /// texels from the level's start (UB-granular where noted).
    #[test]
    fn texels_land_where_the_capture_found_them() {
        let t = |l: Level, x, y| l.offset(x, y) / 4;
        // 256x256 level 0: utiles, UBs, columns, and the XORed column 1.
        let l = Level::of(256, 256);
        assert_eq!([t(l, 0, 0), t(l, 4, 0), t(l, 0, 4), t(l, 8, 0), t(l, 16, 0), t(l, 0, 8)], [0, 16, 32, 64, 128, 256]);
        assert_eq!(t(l, 32, 0) / 64, 192);
        assert_eq!(t(l, 32, 128) / 64, 128);
        assert_eq!(t(l, 64, 0) / 64, 256);
        assert_eq!(t(l, 96, 0) / 64, 448);
        // 1024x1024's level 1 (512x512): column 1 at UB 320, column 3 at 832.
        let l = Level::of(512, 512);
        assert_eq!([t(l, 32, 0) / 64, t(l, 96, 0) / 64, t(l, 64, 0) / 64], [320, 832, 512]);
        // 128x128 is not XORed: columns at 64, 128, 192.
        let l = Level::of(128, 128);
        assert_eq!([t(l, 32, 0) / 64, t(l, 64, 0) / 64, t(l, 96, 0) / 64], [64, 128, 192]);
        // 16x64 (UB-linear, two wide) and 8x32 (one wide).
        let l = Level::of(16, 64);
        assert_eq!([t(l, 8, 0) / 64, t(l, 0, 8) / 64, t(l, 8, 8) / 64], [1, 2, 3]);
        let l = Level::of(8, 32);
        assert_eq!([t(l, 4, 0), t(l, 0, 8)], [16, 64]);
        // 16x4 and 2x8 (LT).
        let l = Level::of(16, 4);
        assert_eq!([t(l, 4, 0), t(l, 8, 0), t(l, 12, 0)], [16, 32, 48]);
        let l = Level::of(2, 8);
        assert_eq!([t(l, 1, 1), t(l, 0, 4)], [5, 16]);
        // 100x60: columns of 8 UB rows (32 UBs); 33x17: of 3.
        assert_eq!(t(Level::of(100, 60), 32, 0) / 64, 32);
        assert_eq!(t(Level::of(33, 17), 32, 0) / 64, 12);
    }

    #[test]
    fn chains_step_down_from_level_0_as_the_capture_found() {
        // 1024x1024: level 1 1 MB below level 0, level 2 0x140000, ... and
        // the smallest levels 64 bytes apart.
        let c = Chain::of(1024, 1024, 11);
        let back = |l: usize| c.base - c.levels()[l].0;
        assert_eq!([back(1), back(2), back(3), back(4), back(5), back(6), back(7), back(8), back(9), back(10)], [0x100000, 0x140000, 0x150000, 0x154000, 0x155000, 0x155400, 0x155500, 0x155540, 0x155580, 0x1555c0]);
        // 1024x32: the long thin ones.
        let c = Chain::of(1024, 32, 11);
        let back = |l: usize| c.base - c.levels()[l].0;
        assert_eq!([back(1), back(2), back(3), back(4), back(5), back(10)], [0x8000, 0xa000, 0xa800, 0xac00, 0xae00, 0xb040]);
        // 64x16 and 16x64.
        let c = Chain::of(64, 16, 7);
        assert_eq!(c.levels().iter().skip(1).map(|(a, _)| c.base - a).collect::<Vec<_>>(), [0x400, 0x500, 0x580, 0x5c0, 0x600, 0x640]);
        let c = Chain::of(16, 64, 7);
        assert_eq!(c.base - c.levels()[3].0, 0x580);
        // Level 0 32 KB aligned; one level alone starts at 0.
        assert_eq!(Chain::of(256, 256, 9).base % LEVEL0_ALIGN, 0);
        assert_eq!(Chain::of(20, 12, 1).base, 0);
    }

    #[test]
    fn a_laid_out_chain_puts_each_texel_once() {
        let c = Chain::of(64, 16, 7);
        let b = c.lay_out(|l, x, y| x | y << 8 | (l as u32) << 16 | 0xAB << 24);
        for (i, &(at, l)) in c.levels().iter().enumerate() {
            for y in 0..l.h {
                for x in 0..l.w {
                    let o = at + l.offset(x, y);
                    assert_eq!(u32::from_le_bytes(b[o..o + 4].try_into().unwrap()), x | y << 8 | (i as u32) << 16 | 0xAB << 24);
                }
            }
        }
    }

    /// The records Mesa wrote for the layout capture's textures, word for
    /// word, from the same inputs. Mesa's level 0 is page aligned where
    /// ours is 32 KB aligned, so the array stride is compared as Mesa's
    /// chain size, given here.
    #[test]
    fn records_match_the_words_mesa_wrote() {
        let state = |addr: u32, w: u32, h: u32, levels: u8, bytes: usize| {
            let mut c = Chain::of(w, h, levels);
            c.bytes = bytes;
            words(&texture_state(addr, &c, w, h, swizzle::RGBA))
        };
        // 256x256, nine levels.
        assert_eq!(state(0x65000, 256, 256, 9, 0x56000), [0x00065000, 0x00001580, 0x00410004, 0x08b1a840, 0x00000050, 0]);
        // 64x16, seven levels; 16x64; 8x128; 4x4 three levels.
        assert_eq!(state(0xab000, 64, 16, 7, 0x2000), [0x000ab000, 0x00000080, 0x00401001, 0x06b1a840, 0x00000040, 0]);
        assert_eq!(state(0xb0000, 16, 64, 7, 0x2000), [0x000b0000, 0x40000080, 0x00404000, 0x06b1a040, 0, 0]);
        assert_eq!(state(0xb8000, 8, 128, 8, 0x2000), [0x000b8000, 0x20000080, 0x00408000, 0x07b1a040, 0, 0]);
        assert_eq!(state(0xc9000, 4, 4, 3, 0x1040), [0x000c9000, 0x10000041, 0x00400400, 0x02b1a040, 0, 0]);
        // 100x60 and 20x12, one level each.
        assert_eq!(state(0xbd000, 100, 60, 1, 0x8000), [0x000bd000, 0x90000200, 0x00403c01, 0x00b1a840, 0x00000040, 0]);
        assert_eq!(state(0xad000, 20, 12, 1, 0x800), [0x000ad000, 0x50000020, 0x00400c00, 0x00b1a840, 0x00000040, 0]);
        // 1024x1024 (XORed level 0) and 512x128 (not).
        assert_eq!(state(0x57b000, 1024, 1024, 11, 0x556000), [0x0057b000, 0x00015580, 0x00440010, 0x0ab1a840, 0x00000050, 0]);
        assert_eq!(state(0x9d4000, 512, 128, 10, 0x56000), [0x009d4000, 0x00001580, 0x00408008, 0x09b1a840, 0x00000040, 0]);
        // Samplers: NEAREST_MIPMAP_NEAREST clamped; NEAREST clamped;
        // LINEAR_MIPMAP_NEAREST repeated; trilinear repeated; LINEAR alone.
        let s = |linear, mip_linear, clamp, mipmapped| words(&sampler_state(Sampler { linear, mip_linear, clamp, mipmapped }));
        assert_eq!(s(false, false, true, true)[..2], [0xf0000007, 0x00090000]);
        assert_eq!(s(false, false, true, false)[..2], [0x00100007, 0x00090000]);
        assert_eq!(s(true, false, false, true)[..2], [0xf0000004, 0]);
        assert_eq!(s(true, true, false, true)[..2], [0xf0000000, 0]);
        assert_eq!(s(true, false, true, false)[..2], [0x00100004, 0x00090000]);
        assert_eq!(lookup_uniforms(0x1160, 0x1198, false), [0x1163, 0x119c]);
        assert_eq!(lookup_uniforms(0x15e0, 0x11b0, true), [0x15e3, 0x11b0]);
    }
}
