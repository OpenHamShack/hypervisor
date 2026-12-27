//! The Zero's renderer must draw exactly what it drew before the front
//! end was shared with the Pi 400's (crates/gfx3d): the same bytes in
//! GPU memory, so the same pixels. Nothing on the build host can run
//! V3D, but everything V3D reads is made by the CPU, so this test builds
//! it all - the IC-7300's vertices, indices and textures, the shader
//! state records and uniforms, the binning list, render lists for a whole
//! frame and for a damaged set of tiles, the face-on camera's uniforms, a
//! knob turned and pushed with its relit vertices, and the LCD composited
//! into its texture - and holds a hash of each to the value the code had
//! before the split (commit 4d991fa, measured on the board as
//! notes/render.md records).
//!
//! A hash that changes is a change in what the Zero draws. If that is
//! intended, say so in the commit and update the value; if not, it is the
//! bug this test is for.

use crate::{cl, compose, math, model, motion, tiling};
use radio3d::Model;

/// FNV-1a, 64 bits: a fingerprint, not a defence.
fn fnv(bytes: &[u8]) -> u64 {
    let mut h = 0xcbf2_9ce4_8422_2325u64;
    for &b in bytes {
        h ^= b as u64;
        h = h.wrapping_mul(0x0000_0100_0000_01b3);
    }
    h
}

fn words(w: &[u32]) -> Vec<u8> {
    w.iter().flat_map(|x| x.to_le_bytes()).collect()
}

/// The GPU memory's bus address and the renderer's offsets in it, as
/// render.rs had them at 4d991fa (its `mod at`).
const BUS: u32 = 0xcc00_0000;
const UNIFORMS: usize = 0x5000;
const VERTEX_UNIFORMS: usize = 0x7000;
const VERTEX_BLOCK: usize = 80;
const STATE: usize = 0x8000;
const CODE: usize = 0x1000;
const TILE_STATE: usize = 0x3_0000;
const VERTICES: usize = 0x10_0000;
const INDICES: usize = 0x50_0000;
const TILE_ALLOC: usize = 0x70_0000;
const TILE_ALLOC_SIZE: usize = 0x30_0000;
const TEXTURES: usize = 0xc0_0000;
const FRAMES: usize = 0x180_0000;
const LCD_TEXTURE: usize = FRAMES + 3 * 0x80_0000;

fn bus(off: usize) -> u32 {
    BUS + off as u32
}

/// What the Zero's setup and one frame put in GPU memory, hashed.
#[derive(Debug, PartialEq, Eq)]
pub struct Image {
    pub vertices: u64,
    pub indices: u64,
    pub textures: u64,
    pub draws: usize,
    pub states: u64,
    pub fragment_uniforms: u64,
    pub binning: u64,
    pub render_whole: u64,
    pub render_damaged: u64,
    pub frame_uniforms: u64,
    pub moved_uniforms: u64,
    pub relit: u64,
    pub lcd: u64,
}

#[cfg(feature = "model3d")]
const GOLDEN: Image = Image {
    vertices: 0x6bb4bb4ad4a70f1e,
    indices: 0xe9280ad8689352cb,
    textures: 0xce5b1a731dcc03f9,
    draws: 146,
    states: 0xbed0ce33c9fc0f67,
    fragment_uniforms: 0x307b734a2894e7f1,
    binning: 0xbc48f0b6d28876dd,
    render_whole: 0x3d9ee2f081f0089a,
    render_damaged: 0x1c0209a70db2b11e,
    frame_uniforms: 0x2fb765c05ae8574,
    moved_uniforms: 0xe4f0ed8766ec6dd1,
    relit: 0xe97f9bddf87ed14a,
    // Changed 24 Dec 2026 (feature/ihv-vdclayers): the LCD texture is
    // widened from RGB565 as VDC5 does (gfx3d `lcd_rgb565`), not by bit
    // repetition, so some 8-bit texels are one apart; 0x95e7b5d4020fff13
    // before. The model's textures, and every other value, are unchanged.
    lcd: 0xcce332aecae557b0,
};

/// A synthetic VDC5 plane: 480x272 RGB565, every pixel distinct enough
/// to catch a texel in the wrong place.
#[cfg(feature = "model3d")]
fn plane() -> Vec<u8> {
    let mut p = vec![0u8; 480 * 272 * 2];
    for y in 0..272u32 {
        for x in 0..480u32 {
            let v = (x * 7 + y * 131) as u16 ^ (y as u16) << 11;
            let o = (y * 480 + x) as usize * 2;
            p[o..o + 2].copy_from_slice(&v.to_le_bytes());
        }
    }
    p
}

// Reads the IC-7300's embedded 3D asset; gated on `model3d` so the default
// public build (no asset) compiles it out. The test-scene golden below needs
// no asset and still runs.
#[cfg(feature = "model3d")]
#[test]
fn the_zero_draws_what_it_drew_before_the_split() {
    let image = zero_image();
    if image != GOLDEN {
        panic!("the Zero's GPU memory changed:\n{image:#x?}");
    }
}

/// Built with the Zero's code as render.rs's setup and first frame use it.
#[cfg(feature = "model3d")]
#[allow(clippy::drop_non_drop)] // `drop` ends the borrow where a reader expects it to end.
fn zero_image() -> Image {
    let m = Model::parse(ic7300::model::ASSET).unwrap();
    let (w, h) = (1920u16, 1080u16);
    let mut vertices = vec![0u8; 0x40_0000];
    let mut indices = vec![0u8; 0x20_0000];
    let mut textures = vec![0u32; 0xc0_0000 / 4];
    let lcd_tex = tiling::T32::new(480, 272);
    let lcd = cl::texture_config(bus(LCD_TEXTURE), cl::texture::RGBA8888, 480, 272, true);
    let mut up = model::upload(&mut vertices, &mut indices, &mut textures, bus(TEXTURES));
    model::load(&m, &mut up, lcd, true, true).unwrap();
    let (n, draws) = (up.n, up.draws);
    let tex_bytes = up.texture_bytes();
    drop(up);

    let frag = bus(CODE);
    let vert = bus(CODE + crate::shaders::LIT_TEXTURE.len() * 8);
    let coord = vert + crate::shaders::VERTEX.len() as u32 * 8;
    let single = !cl::is_threaded(&crate::shaders::LIT_TEXTURE);
    let mut node_of = [0u8; model::MAX_DRAWS];
    for nd in 0..m.nodes() {
        let node = m.node(nd);
        for b in node.first_batch as usize..(node.first_batch + node.batches) as usize {
            node_of[b] = nd as u8;
        }
    }
    let mut states = vec![0u8; n * cl::GL_STATE_BYTES];
    let mut funif = Vec::new();
    let mut list = Vec::new();
    for (i, d) in draws[..n].iter().enumerate() {
        funif.extend_from_slice(&d.texture);
        let state = STATE + i * cl::GL_STATE_BYTES;
        let vu = bus(VERTEX_UNIFORMS + node_of[i] as usize * VERTEX_BLOCK);
        cl::gl_state(&mut states[i * cl::GL_STATE_BYTES..], single, (frag, bus(UNIFORMS + i * 16)), (vert, vu), (coord, vu), &cl::attributes(bus(VERTICES + d.vertex_offset)));
        list.push(cl::Draw { state: bus(state), attributes: 2, indices: bus(INDICES + d.index_offset), count: d.count, max_index: d.max_index });
    }
    let frame = cl::Frame { width: w, height: h, tile_alloc: bus(TILE_ALLOC), tile_alloc_size: TILE_ALLOC_SIZE as u32, tile_state: bus(TILE_STATE), clear_colour: 0xff1a_1d22 };
    let mut bin = vec![0u8; 0x1_0000];
    let mut c = cl::Cl::new(&mut bin);
    frame.binning_list(&mut c, &list);
    let bin_len = c.finish().unwrap();
    let mut whole = vec![0u8; 0x4000];
    let mut c = cl::Cl::new(&mut whole);
    frame.render_list(&mut c, bus(FRAMES));
    let whole_len = c.finish().unwrap();
    let mut tiles = crate::damage::Tiles::EMPTY;
    tiles.add_rect(crate::damage::Rect { x0: 700, y0: 300, x1: 1300, y1: 700 });
    tiles.add_rect(crate::damage::Rect { x0: 1800, y0: 1000, x1: 1830, y1: 1030 });
    let mut damaged = vec![0u8; 0x4000];
    let mut c = cl::Cl::new(&mut damaged);
    frame.render_list_of(&mut c, bus(FRAMES + 0x80_0000), &tiles);
    let damaged_len = c.finish().unwrap();

    // The face-on camera, and the uniforms of one moving node.
    let guard = frame.guard_band();
    let screen = math::to_guard_band(w, h, guard);
    let (p, v) = motion::face_on(m.bounds, w as f32 / h as f32);
    let mm = math::mul(&screen, &math::mul(&p, &v));
    let frame_words = cl::vertex_uniforms(&mm, guard);
    let dial = m.find_node("main_dial").or_else(|| (1..m.nodes()).max_by_key(|&k| m.node(k).batches)).unwrap();
    let nd = m.node(dial);
    let own = motion::node_matrix(nd.pivot, nd.axis, 0.3, nd.travel);
    let moved = cl::vertex_uniforms(&math::mul(&mm, &own), guard);

    // That node relit for its angle, as render.rs's `relight` writes it.
    let r = motion::Relight::new(nd.axis, 0.3);
    let lights = motion::LightTable::new();
    let mut relit = Vec::new();
    for bi in nd.first_batch as usize..(nd.first_batch + nd.batches) as usize {
        let b = m.batch(bi);
        let f = m.material(b.material as usize).flags;
        if f & (radio3d::mat::SCREEN | radio3d::mat::EMISSIVE) != 0 {
            continue;
        }
        for k in 0..b.vertex_count as usize {
            relit.extend_from_slice(&lights.bits(r.level(m.vertex(b.first_vertex as usize + k).normal)).to_le_bytes());
        }
    }

    // The LCD, as convert() composites it.
    let src = plane();
    let layer = compose::Layer { pa: 0, stride: 960, w: 480, h: 272, format: compose::Format::Rgb565, blend: false, x: 0, y: 0, ..Default::default() };
    let mut lcd_words = vec![0u32; lcd_tex.bytes() / 4];
    compose::compose(&[layer], &lcd_tex, &mut lcd_words, |_| &src[..]);

    Image {
        vertices: fnv(&vertices[..m.vertex_count() * model::VERTEX_BYTES]),
        indices: fnv(&indices[..m.index_count() * 2]),
        textures: fnv(&words(&textures[..tex_bytes / 4])),
        draws: n,
        states: fnv(&states),
        fragment_uniforms: fnv(&words(&funif)),
        binning: fnv(&bin[..bin_len]),
        render_whole: fnv(&whole[..whole_len]),
        render_damaged: fnv(&damaged[..damaged_len]),
        frame_uniforms: fnv(&words(&frame_words)),
        moved_uniforms: fnv(&words(&moved)),
        relit: fnv(&relit),
        lcd: fnv(&words(&lcd_words)),
    }
}

/// The test box (no model in the payload), as scene::load lays it out.
#[test]
#[allow(clippy::drop_non_drop)] // `drop` ends the borrow where a reader expects it to end.
fn the_zero_draws_the_test_scene_as_before() {
    let mut vertices = vec![0u8; 0x1000];
    let mut indices = vec![0u8; 0x1000];
    let mut textures = vec![0u32; 0x4000];
    let lcd = cl::texture_config(bus(LCD_TEXTURE), cl::texture::RGBA8888, 480, 272, true);
    let mut up = model::upload(&mut vertices, &mut indices, &mut textures, bus(TEXTURES));
    let (nv, nt) = crate::scene::load(&mut up, lcd).unwrap();
    let d: Vec<u8> = up.draws[..up.n].iter().flat_map(|d| [d.vertex_offset as u32, d.index_offset as u32, d.count, d.max_index, d.texture[0], d.texture[1], d.screen as u32]).flat_map(|w| w.to_le_bytes()).collect();
    drop(up);
    let got = (nv, nt, fnv(&vertices), fnv(&indices), fnv(&words(&textures)), fnv(&d));
    assert_eq!(got, (28, 14, 0xeaa5_5910_422b_e46d, 0x0b78_ca60_6780_5467, 0xaf66_8166_bece_be4a, 0x4626_ec29_3d0c_a189), "{got:#x?}");
}
