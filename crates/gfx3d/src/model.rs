//! The radio's 3D asset (IHVMDL01, notes/radio-asset.md, read by
//! crates/radio3d) turned into what the GPU draws: the vertex shader's
//! 28-byte input, the indices as they are, a texture a material, and one
//! draw a batch.
//!
//! - Vertices: (x, y, z, 1), (u, v) / 65535, and a light level. The light
//!   is fixed in the model's frame and nothing moves yet, so it is baked
//!   once here, Lambert from the vertex normal - not per frame, which in
//!   soft float would cost tens of milliseconds for the 95,600 vertices.
//!   When knobs turn, only their nodes' vertices need it again.
//! - Textures: the file's RGB565 levels, raster, top row first, with the
//!   material's base factor multiplied in here - in integer, once - rather
//!   than in the shader: the factor undoes the range stretch the packer
//!   applied to dark textures, and the product is all the shader needs.
//!   With their mip chains, so minified parts read the level that fits
//!   instead of sparkling between texels of level 0. Where each texel of
//!   each level goes in memory is the GPU's business (`Textures`): the
//!   Zero's V3D 2.1 and the Pi 400's 4.2 lay chains out differently.
//! - Untextured materials get a 4x4 texture of their colour (their
//!   emission, if they glow), so every draw runs the one shader. Emissive
//!   and screen materials are unlit.
//! - The screen material is bound to the live LCD's texture.
//!
//! Both GPUs read the same vertex: the Zero's shaders take it whole, and
//! the Pi 400's attribute records pick its fields out.

use crate::texel::rgb565;
use radio3d::{Model, mat as flags};

/// The shader's vertex: position xyzw, s, t, light.
pub const VERTEX_BYTES: usize = 28;
pub const MAX_DRAWS: usize = 256;

/// One draw: where its vertices and indices start (byte offsets into the
/// uploads), how many indices, the largest, and its texture: the two
/// words the fragment shader's uniforms give its lookup (the TMU's
/// configuration on V3D 2.1, the texture and sampler records' addresses
/// on 4.2).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Draw {
    pub vertex_offset: usize,
    pub index_offset: usize,
    pub count: u32,
    pub max_index: u32,
    pub texture: [u32; 2],
    pub screen: bool,
}

/// Where a GPU puts textures, and the two uniform words a draw then
/// samples one with.
pub trait Textures {
    /// A `w` x `h` power-of-two texture of `levels` mip levels (1: level 0
    /// alone), filtered bilinearly within a level or not; `texel(level,
    /// x, y)` gives each texel as 0xAARRGGBB, x and y inside the level.
    fn chain(&mut self, w: u32, h: u32, levels: u32, bilinear: bool, texel: &mut dyn FnMut(u32, u32, u32) -> u32) -> Result<[u32; 2], &'static str>;
    /// A 4x4 texture of one colour, nearest.
    fn solid(&mut self, colour: u32) -> Result<[u32; 2], &'static str>;
    /// Texture memory used so far.
    fn bytes(&self) -> usize;
}

/// Where the model goes: slices of GPU memory for the geometry, the
/// GPU's textures, and the draws made.
pub struct Upload<'a, T> {
    pub vertices: &'a mut [u8],
    pub indices: &'a mut [u8],
    pub textures: T,
    pub draws: [Draw; MAX_DRAWS],
    pub n: usize,
}

impl<'a, T: Textures> Upload<'a, T> {
    pub fn new(vertices: &'a mut [u8], indices: &'a mut [u8], textures: T) -> Self {
        Upload { vertices, indices, textures, draws: [Draw::default(); MAX_DRAWS], n: 0 }
    }

    pub fn texture_bytes(&self) -> usize {
        self.textures.bytes()
    }
}

/// The key light, from the viewer's upper left, and a dimmer fill from
/// the right, in the model's frame (+Z out of the front panel).
pub const KEY: [f32; 3] = [-0.364, 0.572, 0.735];
pub const FILL: [f32; 3] = [0.6, 0.15, 0.786];

/// Light for a normal (i8, x127): an ambient floor, the key and the fill,
/// at most 1.
pub fn light(n: [i8; 3]) -> f32 {
    let n = [n[0] as f32 / 127.0, n[1] as f32 / 127.0, n[2] as f32 / 127.0];
    let d = |l: [f32; 3]| (n[0] * l[0] + n[1] * l[1] + n[2] * l[2]).max(0.0);
    (0.3 + 0.75 * d(KEY) + 0.2 * d(FILL)).min(1.0)
}

/// How much of its colour a metal shows under this renderer's light.
/// A metal has no diffuse colour: what Blender shows of it is the room
/// reflected, a mid grey for the preview's studio. Lit as a diffuse
/// surface by the key light instead, the IC-7300's bright metals - the
/// main dial's skirt, the MIC socket's ring - came out flat white on the
/// board (run 20261122-144440), where the references have them grey. So
/// a metal's colour is halved: a stand-in for the environment it would
/// reflect, until the shader does reflections.
pub fn metal_dimming(metallic: f32) -> f32 {
    1.0 - 0.5 * metallic.clamp(0.0, 1.0)
}

/// A colour channel 0..1 as 0..256 fixed point.
pub fn fixed(c: f32) -> u32 {
    (c.clamp(0.0, 1.0) * 256.0 + 0.5) as u32
}

/// `texel` (0xAARRGGBB) times a base factor in 0..256 fixed point.
pub fn scale(texel: u32, f: [u32; 3]) -> u32 {
    let ch = |sh: u32, k: u32| (((texel >> sh) & 255) * k / 256) << sh;
    0xff00_0000 | ch(16, f[0]) | ch(8, f[1]) | ch(0, f[2])
}

/// Everything in `m` into `up`; `lcd` is the LCD texture's uniform words.
/// Returns the vertices and triangles uploaded.
pub fn load<T: Textures>(m: &Model, up: &mut Upload<T>, lcd: [u32; 2], bilinear: bool, mips: bool) -> Result<(usize, usize), &'static str> {
    if m.batches() > MAX_DRAWS {
        return Err("model: more batches than draws");
    }
    if m.vertex_count() * VERTEX_BYTES > up.vertices.len() || m.index_count() * 2 > up.indices.len() {
        return Err("model: the geometry does not fit its memory");
    }
    // A material's texture words, made the first time a batch uses it.
    let mut made: [Option<[u32; 2]>; 512] = [None; 512];
    if m.materials() > made.len() {
        return Err("model: too many materials");
    }
    for bi in 0..m.batches() {
        let b = m.batch(bi);
        let mat = m.material(b.material as usize);
        let screen = mat.flags & flags::SCREEN != 0;
        let unlit = screen || mat.flags & flags::EMISSIVE != 0;
        let texture = match made[b.material as usize] {
            Some(t) => t,
            None => {
                let t = if screen { lcd } else { material_texture(m, &mat, &mut up.textures, bilinear, mips)? };
                made[b.material as usize] = Some(t);
                t
            }
        };
        for k in 0..b.vertex_count as usize {
            let i = b.first_vertex as usize + k;
            let v = m.vertex(i);
            let l = if unlit { 1.0 } else { light(v.normal) };
            let words = [v.position[0], v.position[1], v.position[2], 1.0, v.uv[0] as f32 / 65535.0, v.uv[1] as f32 / 65535.0, l];
            let out = &mut up.vertices[i * VERTEX_BYTES..(i + 1) * VERTEX_BYTES];
            for (o, w) in out.chunks_exact_mut(4).zip(words) {
                o.copy_from_slice(&w.to_le_bytes());
            }
        }
        let idx = m.index_bytes(&b);
        let at = b.first_index as usize * 2;
        up.indices[at..at + idx.len()].copy_from_slice(idx);
        up.draws[up.n] = Draw {
            vertex_offset: b.first_vertex as usize * VERTEX_BYTES,
            index_offset: at,
            count: b.index_count,
            max_index: b.vertex_count.saturating_sub(1),
            texture,
            screen,
        };
        up.n += 1;
    }
    Ok((m.vertex_count(), m.index_count() / 3))
}

/// A material's base factor for its texture, metals dimmed.
pub fn base_factor(mat: &radio3d::Material) -> [u32; 3] {
    let k = metal_dimming(mat.metallic);
    [fixed(mat.base[0] * k), fixed(mat.base[1] * k), fixed(mat.base[2] * k)]
}

fn material_texture<T: Textures>(m: &Model, mat: &radio3d::Material, tex_out: &mut T, bilinear: bool, mips: bool) -> Result<[u32; 2], &'static str> {
    if mat.flags & flags::TEXTURED != 0 && mat.texture != radio3d::NONE {
        let f = base_factor(mat);
        let tex = m.texture(mat.texture as usize);
        let (w, h, _) = tex.level(0);
        let levels = if mips { tex.levels } else { 1 };
        // The level's slice found once, not per texel: the backends ask
        // level by level.
        let mut cur = (0, tex.level(0));
        return tex_out.chain(w, h, levels, bilinear, &mut |l, x, y| {
            if cur.0 != l {
                cur = (l, tex.level(l));
            }
            let (lw, _, data) = cur.1;
            let o = (y * lw + x) as usize * 2;
            scale(rgb565(u16::from_le_bytes([data[o], data[o + 1]])), f)
        });
    }
    let glow = mat.flags & flags::EMISSIVE != 0 && mat.emission.iter().any(|&c| c > 0.0);
    let c = if glow { [mat.emission[0], mat.emission[1], mat.emission[2]] } else { [mat.base[0], mat.base[1], mat.base[2]] };
    let colour = 0xff00_0000 | (fixed(c[0]).min(255)) << 16 | (fixed(c[1]).min(255)) << 8 | fixed(c[2]).min(255);
    tex_out.solid(colour)
}

// Every test here loads the IC-7300's embedded 3D asset through radio3d, so
// the module is gated on `model3d` (which pulls ic7300's own asset); the
// default public build has no asset and compiles these out.
#[cfg(all(test, feature = "model3d"))]
mod tests {
    use super::*;

    /// Textures kept as plain texel arrays, for the loader's tests: the
    /// words are an index into `chains`.
    #[derive(Default)]
    pub struct Plain {
        pub chains: Vec<(u32, u32, Vec<Vec<u32>>)>,
    }

    impl Textures for Plain {
        fn chain(&mut self, w: u32, h: u32, levels: u32, _: bool, texel: &mut dyn FnMut(u32, u32, u32) -> u32) -> Result<[u32; 2], &'static str> {
            let mut ls = Vec::new();
            for l in 0..levels {
                let (lw, lh) = ((w >> l).max(1), (h >> l).max(1));
                ls.push((0..lw * lh).map(|i| texel(l, i % lw, i / lw)).collect());
            }
            self.chains.push((w, h, ls));
            Ok([self.chains.len() as u32 - 1, levels])
        }
        fn solid(&mut self, colour: u32) -> Result<[u32; 2], &'static str> {
            self.chains.push((4, 4, vec![vec![colour; 16]]));
            Ok([self.chains.len() as u32 - 1, 1])
        }
        fn bytes(&self) -> usize {
            self.chains.iter().flat_map(|c| &c.2).map(|l| l.len() * 4).sum()
        }
    }

    fn upload_radio() -> (Model<'static>, Vec<u8>, [Draw; MAX_DRAWS], usize, Plain) {
        let m = Model::parse(ic7300::model::ASSET).unwrap();
        let mut v = vec![0u8; 4 << 20];
        let mut i = vec![0u8; 2 << 20];
        let mut up = Upload::new(&mut v, &mut i, Plain::default());
        load(&m, &mut up, [0x1234_5000, 0x0110_1e05], true, true).unwrap();
        let (draws, n) = (up.draws, up.n);
        let t = up.textures;
        (m, v, draws, n, t)
    }

    #[test]
    fn the_ic7300_fits_and_every_batch_is_a_draw() {
        let (m, _, draws, n, _) = upload_radio();
        assert_eq!(n, m.batches());
        assert!(m.vertex_count() * VERTEX_BYTES <= 4 << 20);
        // Exactly one draw is the screen, and it samples the LCD.
        let screens: Vec<_> = draws[..n].iter().filter(|d| d.screen).collect();
        assert_eq!(screens.len(), 1);
        assert_eq!(screens[0].texture, [0x1234_5000, 0x0110_1e05]);
        // Every draw's indices stay inside its vertices.
        for (bi, d) in draws[..n].iter().enumerate() {
            let b = m.batch(bi);
            for k in 0..b.index_count as usize {
                assert!(m.index(&b, k) as u32 <= d.max_index);
            }
        }
    }

    #[test]
    fn vertices_are_the_shaders_input() {
        let (m, v, _, _, _) = upload_radio();
        let f = |i: usize, k: usize| f32::from_le_bytes(v[i * 28 + k * 4..i * 28 + k * 4 + 4].try_into().unwrap());
        for i in [0, 1234, m.vertex_count() - 1] {
            let x = m.vertex(i);
            assert_eq!([f(i, 0), f(i, 1), f(i, 2), f(i, 3)], [x.position[0], x.position[1], x.position[2], 1.0]);
            assert!((f(i, 4) - x.uv[0] as f32 / 65535.0).abs() < 1e-6);
            assert!((0.3..=1.0).contains(&f(i, 6)));
        }
        // The screen's vertices are unlit.
        let node = m.node(m.find_node("lcd_screen").unwrap());
        let b = m.batch(node.first_batch as usize);
        assert_eq!(f(b.first_vertex as usize, 6), 1.0);
    }

    #[test]
    fn every_level_carries_the_materials_base_factor() {
        let (m, _, draws, n, t) = upload_radio();
        let bi = (0..n).find(|&b| {
            let mat = m.material(m.batch(b).material as usize);
            mat.flags & flags::TEXTURED != 0 && m.texture(mat.texture as usize).width >= 64
        }).unwrap();
        let mat = m.material(m.batch(bi).material as usize);
        let tex = m.texture(mat.texture as usize);
        let (w, h, ls) = &t.chains[draws[bi].texture[0] as usize];
        assert_eq!((*w, *h, ls.len() as u32), (tex.width, tex.height, tex.levels));
        let f = base_factor(&mat);
        for (l, level) in ls.iter().enumerate() {
            let (lw, lh, data) = tex.level(l as u32);
            for (x, y) in [(0, 0), (lw - 1, lh - 1)] {
                let o = (y * lw + x) as usize * 2;
                assert_eq!(level[(y * lw + x) as usize], scale(rgb565(u16::from_le_bytes([data[o], data[o + 1]])), f), "level {l}");
            }
        }
    }

    #[test]
    fn light_is_brightest_facing_the_key() {
        assert_eq!(light([0, 0, 127]), (0.3f32 + 0.75 * 0.735 + 0.2 * 0.786).min(1.0));
        assert_eq!(light([0, 0, -127]), 0.3);
        assert!(light([-46, 73, 93]) >= light([0, 127, 0]));
    }
}
