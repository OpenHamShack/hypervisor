//! The radio's model on the Zero's V3D 2.1: where its textures go. The
//! model itself - vertices, indices, the draws, the material's texels -
//! is the front end's (gfx3d::model), the same for both Pis; this is the
//! part that is not.
//!
//! Textures are laid out as the TMU reads them (T, or LT when small) in
//! RGBA8888, with their mip chains, and given to a draw as the TMU's two
//! configuration words.

use crate::tiling::T32;
pub use gfx3d::model::{Draw, MAX_DRAWS, Textures, VERTEX_BYTES, load};
use gfx3d::texel::Utiles;

/// The Zero's textures: placed 4 KB aligned in GPU memory whose first
/// word is at bus address `bus`.
pub struct Vc4Textures<'a> {
    pub words: &'a mut [u32],
    pub bus: u32,
    used: usize,
}

/// The front end's upload, with the Zero's textures.
pub type Upload<'a> = gfx3d::model::Upload<'a, Vc4Textures<'a>>;

/// An upload into these slices of GPU memory, the textures' first word
/// at bus address `textures_bus`.
pub fn upload<'a>(vertices: &'a mut [u8], indices: &'a mut [u8], textures: &'a mut [u32], textures_bus: u32) -> Upload<'a> {
    gfx3d::model::Upload::new(vertices, indices, Vc4Textures { words: textures, bus: textures_bus, used: 0 })
}

impl Vc4Textures<'_> {
    /// `bytes` of texture memory, 4 KB aligned: its words and bus address.
    fn take(&mut self, bytes: usize) -> Result<(&mut [u32], u32), &'static str> {
        let at = self.used.next_multiple_of(1024);
        let end = at + bytes / 4;
        if end > self.words.len() {
            return Err("model: the textures do not fit the texture memory");
        }
        self.used = end;
        Ok((&mut self.words[at..end], self.bus + at as u32 * 4))
    }
}

impl Textures for Vc4Textures<'_> {
    fn chain(&mut self, w: u32, h: u32, levels: u32, bilinear: bool, texel: &mut dyn FnMut(u32, u32, u32) -> u32) -> Result<[u32; 2], &'static str> {
        let chain = mip_chain(w, h, levels).ok_or("model: a texture size the TMU's layout rule leaves in doubt")?;
        let (words, bus) = self.take(chain.bytes)?;
        for l in 0..levels {
            let (t, at) = chain.level(l);
            t.fill(&mut words[at / 4..(at + t.bytes()) / 4], |x, y| texel(l, x, y));
        }
        let mut cfg = crate::cl::texture_config(bus + chain.lod0 as u32, crate::cl::texture::RGBA8888, w, h, bilinear);
        if levels > 1 {
            crate::cl::mip_levels(&mut cfg, levels, bilinear);
        }
        Ok(cfg)
    }

    fn solid(&mut self, colour: u32) -> Result<[u32; 2], &'static str> {
        let t = T32::new_lt(4, 4);
        let (words, bus) = self.take(t.bytes())?;
        words.fill(colour);
        Ok(crate::cl::texture_config(bus, crate::cl::texture::RGBA8888, 4, 4, false))
    }

    fn bytes(&self) -> usize {
        self.used * 4
    }
}

/// A mip chain's place in memory, as the TMU reads one: level 0 at the
/// top, 4 KB aligned (it is the address the texture is given), and each
/// smaller level packed straight below the one before it, each in the
/// layout its own size gets (T, or LT when small). This is the order
/// the sibling kernel's `v3d::mip` lays chains out in, and its mipmapped worlds
/// draw on this board; Mesa's vc4 does the same.
pub struct MipChain {
    w: u32,
    h: u32,
    /// Where level 0 starts, and the whole chain's bytes.
    pub lod0: usize,
    pub bytes: usize,
}

/// The chain for a `w` x `h` power-of-two texture with `levels` levels
/// (1: level 0 alone); None if a level's size is one the layout rule
/// leaves in doubt (never, for powers of two).
pub fn mip_chain(w: u32, h: u32, levels: u32) -> Option<MipChain> {
    let size = |l: u32| ((w >> l).max(1), (h >> l).max(1));
    let mut tail = 0;
    for l in 0..levels {
        let (lw, lh) = size(l);
        let t = T32::for_size(lw, lh)?;
        if l > 0 {
            tail += t.bytes();
        }
    }
    let lod0 = tail.next_multiple_of(4096);
    Some(MipChain { w, h, lod0, bytes: lod0 + T32::for_size(w, h)?.bytes() })
}

impl MipChain {
    /// Level `l`'s layout and its byte offset in the chain.
    pub fn level(&self, l: u32) -> (T32, usize) {
        let size = |l: u32| ((self.w >> l).max(1), (self.h >> l).max(1));
        let mut at = self.lod0;
        for k in 1..=l {
            let (lw, lh) = size(k);
            at -= T32::for_size(lw, lh).unwrap().bytes();
        }
        let (lw, lh) = size(l);
        (T32::for_size(lw, lh).unwrap(), at)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    // Imports used only by the asset-loading tests below; gated with them so a
    // default (asset-free) build has no unused imports.
    #[cfg(feature = "model3d")]
    use crate::tiling::rgb565;
    #[cfg(feature = "model3d")]
    use gfx3d::model::{fixed, metal_dimming, scale};
    #[cfg(feature = "model3d")]
    use radio3d::{Model, mat as flags};

    // Loads the IC-7300's embedded 3D asset; gated on `model3d`.
    #[cfg(feature = "model3d")]
    fn upload_radio() -> (Model<'static>, Vec<u8>, Vec<u8>, Vec<u32>, [Draw; MAX_DRAWS], usize, usize) {
        let m = Model::parse(ic7300::model::ASSET).unwrap();
        let mut v = vec![0u8; 4 << 20];
        let mut i = vec![0u8; 2 << 20];
        let mut t = vec![0u32; (10 << 20) / 4];
        let mut up = upload(&mut v, &mut i, &mut t, 0xce00_0000);
        load(&m, &mut up, [0x1234_5000, 0x0110_1e05], true, true).unwrap();
        let (draws, n, tb) = (up.draws, up.n, up.texture_bytes());
        (m, v, i, t, draws, n, tb)
    }

    #[cfg(feature = "model3d")]
    #[test]
    fn a_texture_carries_its_materials_base_factor() {
        let (m, _, _, t, draws, n, _) = upload_radio();
        // The first textured draw: its texel (0, 0) is the file's times
        // the factor.
        let bi = (0..n).find(|&b| m.material(m.batch(b).material as usize).flags & flags::TEXTURED != 0).unwrap();
        let mat = m.material(m.batch(bi).material as usize);
        let tex = m.texture(mat.texture as usize);
        let (w, h, data) = tex.level(0);
        let layout = T32::for_size(w, h).unwrap();
        // P0 is level 0's address; the smaller levels are below it.
        let word = (draws[bi].texture[0] & !0xfff).wrapping_sub(0xce00_0000) as usize / 4;
        let k = metal_dimming(mat.metallic);
        let f = [fixed(mat.base[0] * k), fixed(mat.base[1] * k), fixed(mat.base[2] * k)];
        for (x, y) in [(0, 0), (w - 1, h / 2)] {
            let o = (y * w + x) as usize * 2;
            let want = scale(rgb565(u16::from_le_bytes([data[o], data[o + 1]])), f);
            assert_eq!(t[word + layout.offset(x, y)], want);
        }
    }

    #[cfg(feature = "model3d")]
    #[test]
    fn every_mip_level_is_the_files_below_level_0() {
        let (m, _, _, t, draws, n, _) = upload_radio();
        let bi = (0..n).find(|&b| {
            let mat = m.material(m.batch(b).material as usize);
            mat.flags & flags::TEXTURED != 0 && m.texture(mat.texture as usize).width >= 64
        }).unwrap();
        let mat = m.material(m.batch(bi).material as usize);
        let tex = m.texture(mat.texture as usize);
        let [p0, p1] = draws[bi].texture;
        assert_eq!(p0 & 15, tex.levels - 1, "MIPLVLS: the levels below level 0");
        assert_eq!(p1 >> 4 & 7, 4, "linear within a level, nearest level");
        let chain = mip_chain(tex.width, tex.height, tex.levels).unwrap();
        let base = (p0 & !0xfff).wrapping_sub(0xce00_0000) as usize - chain.lod0;
        let k = metal_dimming(mat.metallic);
        let f = [fixed(mat.base[0] * k), fixed(mat.base[1] * k), fixed(mat.base[2] * k)];
        let mut prev_end = chain.lod0;
        for l in 1..tex.levels {
            let (lt, at) = chain.level(l);
            assert!(at + lt.bytes() <= prev_end, "level {l} overlaps the one above");
            prev_end = at;
            let (w, h, data) = tex.level(l);
            for (x, y) in [(0, 0), (w - 1, h - 1)] {
                let o = (y * w + x) as usize * 2;
                let want = scale(rgb565(u16::from_le_bytes([data[o], data[o + 1]])), f);
                assert_eq!(t[(base + at) / 4 + lt.offset(x, y)], want, "level {l} ({w}x{h}) at {x},{y}");
            }
        }
    }

    #[test]
    fn a_chain_puts_level_0_on_a_page_and_packs_the_rest_below() {
        let c = mip_chain(256, 64, 9).unwrap();
        // 128x32 (T: 4x1 tiles, 16 KB), 64x16 (LT, 4 KB), 32x8, 16x4, 8x2,
        // 4x1, 2x1, 1x1 (LT, whole 4x4 micro-tiles: 1 KB, 256, 128, 64,
        // 64, 64).
        assert_eq!(c.level(1).1, c.lod0 - 16384);
        assert_eq!(c.level(2).1, c.lod0 - 16384 - 4096);
        assert_eq!(c.lod0 % 4096, 0);
        assert_eq!(c.lod0, (16384 + 4096 + 1024 + 256 + 128 + 64 * 3usize).next_multiple_of(4096));
        assert_eq!(c.bytes, c.lod0 + 8 * 2 * 4096, "level 0: 8x2 T tiles");
        assert_eq!(mip_chain(256, 64, 1).unwrap().lod0, 0);
    }

}
