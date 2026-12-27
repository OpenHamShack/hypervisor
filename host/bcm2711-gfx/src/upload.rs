//! What the renderer puts in GPU memory for V3D 4.2, as the front end
//! asks for it: textures and their records (`Tex42`, gfx3d's `Textures`),
//! the LCD's layout (`Lcd`, gfx3d's `Utiles`), and the radio's vertex as
//! attribute records. Host-testable: render.rs hands these slices of the
//! board's GPU memory; the tests, vectors.

use crate::{cle, tex};
use gfx3d::model::Textures;
use gfx3d::texel::Utiles;

/// The LCD texture's layout: one level (tex.rs) as micro-tiles, of the
/// powers of two at least the LCD's size, with the picture in its top
/// left corner.
///
/// Why not the LCD's own size, as on the Zero: a UIF level 256 or more
/// texels high has its odd columns' halves swapped (tex.rs), and every
/// size the sibling kernel saw do that had columns a whole number of 32 KB. The
/// IC-7300's 272 rows make columns of 34 KB, where the TMU's XOR would
/// cross into the next column - its layout there is not known (Mesa pads
/// such levels by rules not learnt here). A power of two is a size seen
/// and proved; the screen's texture coordinates are scaled to the
/// picture's corner instead (render.rs, `prepare`), and the padding is
/// never sampled but by the half texel at the picture's far edges.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Lcd {
    pub level: tex::Level,
    pub w: u32,
    pub h: u32,
}

impl Lcd {
    pub fn new(w: u32, h: u32) -> Lcd {
        Lcd { level: tex::Level::of(w.next_power_of_two(), h.next_power_of_two()), w, h }
    }

    /// The texture's size, as the TMU is told it.
    pub fn texture_size(&self) -> (u32, u32) {
        (self.level.w, self.level.h)
    }
}

impl Utiles for Lcd {
    fn size(&self) -> (u32, u32) {
        (self.w, self.h)
    }
    fn utiles(&self) -> (u32, u32) {
        (self.level.padded_w / 4, self.level.padded_h / 4)
    }
    #[inline]
    fn utile_word(&self, ux: u32, uy: u32) -> usize {
        self.level.offset(ux * 4, uy * 4) / 4
    }
    fn bytes(&self) -> usize {
        self.level.bytes()
    }
}

/// Textures for the 4.2 TMU: chains laid out in `mem` (whose first byte
/// is at GPU address `addr`), their texture and sampler records in
/// `records` (at `records_addr`), and the two uniform words a draw's
/// lookup reads.
pub struct Tex42<'a> {
    pub mem: &'a mut [u8],
    pub addr: u32,
    pub records: &'a mut [u8],
    pub records_addr: u32,
    used: usize,
    nrec: usize,
}

impl<'a> Tex42<'a> {
    pub fn new(mem: &'a mut [u8], addr: u32, records: &'a mut [u8], records_addr: u32) -> Self {
        Tex42 { mem, addr, records, records_addr, used: 0, nrec: 0 }
    }

    /// Leave `n` records' room at the start (made elsewhere).
    pub fn skip(&mut self, n: usize) {
        self.nrec += n;
    }

    /// A texture whose level 0 is at `address`, laid out as `chain`: its
    /// records, and the lookup's uniform words.
    pub fn record(&mut self, address: u32, chain: &tex::Chain, w: u32, h: u32, linear: bool) -> Result<[u32; 2], &'static str> {
        let at = self.nrec * 64;
        if at + 64 > self.records.len() {
            return Err("model: too many textures for their records");
        }
        self.nrec += 1;
        let state = tex::texture_state(address, chain, w, h, tex::swizzle::BGRA);
        let sampler = tex::sampler_state(tex::Sampler { linear, mip_linear: false, clamp: true, mipmapped: chain.levels().len() > 1 });
        self.records[at..at + tex::STATE_BYTES].copy_from_slice(&state);
        self.records[at + 32..at + 32 + tex::STATE_BYTES].copy_from_slice(&sampler);
        let r = self.records_addr + at as u32;
        Ok(tex::lookup_uniforms(r, r + 32, false))
    }
}

impl Textures for Tex42<'_> {
    /// Level 0 32 KB aligned (tex.rs: so an XORed level's halves are
    /// where the TMU looks for them). Minified with the nearest level,
    /// bilinear within it: the Zero's LINEAR_MIPMAP_NEAREST.
    fn chain(&mut self, w: u32, h: u32, levels: u32, bilinear: bool, texel: &mut dyn FnMut(u32, u32, u32) -> u32) -> Result<[u32; 2], &'static str> {
        let chain = tex::Chain::of(w, h, levels as u8);
        let at = self.used.next_multiple_of(tex::LEVEL0_ALIGN);
        if at + chain.bytes > self.mem.len() {
            return Err("model: the textures do not fit the texture memory");
        }
        chain.lay_out_into(&mut self.mem[at..], |l, x, y| texel(l as u32, x, y));
        self.used = at + chain.bytes;
        self.record(self.addr + (at + chain.base) as u32, &chain, w, h, bilinear)
    }

    fn solid(&mut self, colour: u32) -> Result<[u32; 2], &'static str> {
        self.chain(4, 4, 1, false, &mut |_, _, _| colour)
    }

    fn bytes(&self) -> usize {
        self.used
    }
}

/// The radio's vertex (gfx3d::model: x, y, z, w, s, t, light; 28 bytes)
/// as the six attribute arrays the programs read: the position for both
/// vertex-side shaders; then for the vertex shader alone u and v, the
/// light three times and w, which become the fragment shader's u, v and
/// colour (B, G, R, A). The same 28 bytes the Zero reads, untouched.
pub fn attributes(address: u32) -> [cle::AttributeRecord; 6] {
    let stride = gfx3d::model::VERTEX_BYTES as u32;
    let a = |off: u32, n: u8, cs: u8| cle::AttributeRecord { address: address + off, vec_size: n, type_: cle::AttributeRecord::TYPE_FLOAT, cs_values: cs, vs_values: n, stride, max_index: 0xFF_FFFF, normalized: false };
    [a(0, 3, 3), a(16, 2, 0), a(24, 1, 0), a(24, 1, 0), a(24, 1, 0), a(12, 1, 0)]
}


#[cfg(test)]
mod tests {
    use super::*;
    // Used only by the asset-loading test below; gated with it so a default
    // (asset-free) build has no unused imports.
    #[cfg(feature = "model3d")]
    use gfx3d::model::{self, Upload};
    #[cfg(feature = "model3d")]
    use radio3d::Model;

    #[test]
    fn the_lcds_micro_tiles_are_where_the_tmu_reads_its_texels() {
        // The IC-7300's 480x272 (UIF, XORed: 34 UB rows) and the IC-9700's.
        for (w, h) in [(480, 272), (800, 480), (16, 64)] {
            let l = Lcd::new(w, h);
            assert_eq!(l.texture_size(), (w.next_power_of_two(), h.next_power_of_two()));
            let mut seen = vec![false; l.bytes() / 4];
            for y in 0..l.level.padded_h {
                for x in 0..l.level.padded_w {
                    assert_eq!(l.offset(x, y) * 4, l.level.offset(x, y), "{w}x{h} ({x}, {y})");
                    assert!(!seen[l.offset(x, y)]);
                    seen[l.offset(x, y)] = true;
                }
            }
        }
    }

    // Loads the IC-7300's embedded 3D asset; gated on `model3d` so the default
    // public build (no asset) compiles it out.
    #[cfg(feature = "model3d")]
    #[test]
    #[allow(clippy::drop_non_drop)] // `drop` ends the borrow where a reader expects it to end.
    fn the_ic7300_uploads_with_records_the_tmu_reads() {
        let m = Model::parse(ic7300::model::ASSET).unwrap();
        let (mut v, mut i) = (vec![0u8; 4 << 20], vec![0u8; 2 << 20]);
        let (mut t, mut r) = (vec![0u8; 24 << 20], vec![0u8; 64 << 10]);
        let mut up = Upload::new(&mut v, &mut i, Tex42::new(&mut t, 0x1400_0000, &mut r, 0x1202_0000));
        up.textures.skip(2);
        model::load(&m, &mut up, [0x1202_0003, 0x1202_0024], true, true).unwrap();
        assert!(up.texture_bytes() <= 24 << 20, "{} bytes", up.texture_bytes());
        let (draws, n) = (up.draws, up.n);
        drop(up);
        // A mipmapped texture: its words name its records, the record its
        // level 0, and level 0's texel (0, 0) is the material's.
        let bi = (0..n).find(|&b| {
            let mat = m.material(m.batch(b).material as usize);
            mat.flags & radio3d::mat::TEXTURED != 0 && m.texture(mat.texture as usize).width >= 64
        }).unwrap();
        let [p0, p1] = draws[bi].texture;
        assert_eq!(p0 & 0x1f, 3, "texture state, four 16-bit channels");
        assert_eq!(p1 & 0x1f, 4, "sampler state");
        let rec = (p0 & !0x1f) as usize - 0x1202_0000;
        let word = |o: usize| u32::from_le_bytes(r[o..o + 4].try_into().unwrap());
        let level0 = word(rec) as usize - 0x1400_0000;
        assert_eq!(level0 % tex::LEVEL0_ALIGN, 0);
        let mat = m.material(m.batch(bi).material as usize);
        let tx = m.texture(mat.texture as usize);
        assert_eq!(word(rec + 4) >> 26 | (word(rec + 8) & 0xff) << 6, tx.width, "width at bit 58");
        assert_eq!((word(rec + 12) >> 24) & 15, tx.levels - 1, "the last level at bit 120");
        let (_, _, data) = tx.level(0);
        let want = model::scale(gfx3d::texel::rgb565(u16::from_le_bytes([data[0], data[1]])), model::base_factor(&mat));
        assert_eq!(u32::from_le_bytes(t[level0..level0 + 4].try_into().unwrap()), want);
        // The sampler: bilinear, nearest level, clamped.
        let s = (p1 & !0x1f) as usize - 0x1202_0000;
        assert_eq!(word(s) & 7, 4);
        assert_eq!(word(s + 4) >> 16 & 0x3f, 0b1001);
    }

    #[test]
    fn the_vertex_is_read_as_position_uv_light_and_w() {
        let a = attributes(0x1300_0000);
        let at: Vec<(u32, u8, u8, u8)> = a.iter().map(|r| (r.address - 0x1300_0000, r.vec_size, r.cs_values, r.vs_values)).collect();
        assert_eq!(at, [(0, 3, 3, 3), (16, 2, 0, 2), (24, 1, 0, 1), (24, 1, 0, 1), (24, 1, 0, 1), (12, 1, 0, 1)]);
        assert!(a.iter().all(|r| r.stride == 28));
        // Six varyings, as build.rs made the vertex shader copy through.
        assert_eq!(a[1..].iter().map(|r| r.vs_values).sum::<u8>(), crate::shaders::VARYINGS);
    }
}
