//! V3D control lists and the GL shader state record, written into fixed
//! memory: the records the sibling kernel's `v3d` crate writes (libs/v3d/src/
//! lib.rs and vertex.rs, from Broadcom's VideoCore IV 3D Architecture
//! Reference Guide, chapter 9), with the same bytes, but into a slice
//! instead of a Vec - the renderer core has no heap, and its lists are
//! built once and patched, not rebuilt every frame.
//!
//! The V3D renders in two passes over lists in memory: binning (thread 0)
//! sorts every primitive into per-tile lists in tile allocation memory;
//! rendering (thread 1) visits each 64x64 tile, branches into its list
//! (drawing into the on-chip tile buffer, depth included) and stores the
//! tile to the frame buffer. The depth buffer never leaves the chip.

pub mod record {
    pub const HALT: u8 = 0;
    pub const NOP: u8 = 1;
    pub const FLUSH: u8 = 4;
    pub const START_TILE_BINNING: u8 = 6;
    pub const BRANCH_TO_SUBLIST: u8 = 17;
    pub const STORE_MS_TILE: u8 = 24;
    pub const STORE_MS_TILE_EOF: u8 = 25;
    pub const STORE_TILE_GENERAL: u8 = 28;
    pub const INDEXED_PRIMITIVES: u8 = 32;
    pub const PRIMITIVE_LIST_FORMAT: u8 = 56;
    pub const GL_SHADER_STATE: u8 = 64;
    pub const CONFIGURATION_BITS: u8 = 96;
    pub const CLIP_WINDOW: u8 = 102;
    pub const VIEWPORT_OFFSET: u8 = 103;
    pub const Z_CLIPPING: u8 = 104;
    pub const CLIPPER_XY_SCALING: u8 = 105;
    pub const CLIPPER_Z_SCALING: u8 = 106;
    pub const TILE_BINNING_CONFIG: u8 = 112;
    pub const TILE_RENDERING_CONFIG: u8 = 113;
    pub const CLEAR_COLOURS: u8 = 114;
    pub const TILE_COORDINATES: u8 = 115;
}

pub const TILE: u32 = 64;
pub const MODE_TRIANGLES: u8 = 4;
/// Bytes of tile state per tile, which the binner needs.
pub const TILE_STATE_BYTES: u32 = 48;
/// The first block of each tile's list, at tile index x 32 in tile
/// allocation memory.
pub const TILE_ALLOC_BLOCK: u32 = 32;
pub const FB_RGBA8888: u16 = 1 << 2;
pub const BIN_AUTO_INIT_STATE: u8 = 1 << 2;
pub const EARLY_Z: u8 = 1 << 0;
pub const EARLY_Z_UPDATE: u8 = 1 << 1;
/// Depth test: less than (the GL default; cleared to the far plane).
pub const DEPTH_LESS: u8 = 1;

/// A list being written into `buf`. Writing past its end is recorded,
/// not a panic: `finish` says whether it all fitted.
pub struct Cl<'a> {
    buf: &'a mut [u8],
    len: usize,
    overflow: bool,
}

impl<'a> Cl<'a> {
    pub fn new(buf: &'a mut [u8]) -> Self {
        Cl { buf, len: 0, overflow: false }
    }

    pub fn len(&self) -> usize {
        self.len
    }

    pub fn is_empty(&self) -> bool {
        self.len == 0
    }

    pub fn bytes(&self) -> &[u8] {
        &self.buf[..self.len]
    }

    /// The length written, or None if the list did not fit.
    pub fn finish(&self) -> Option<usize> {
        (!self.overflow).then_some(self.len)
    }

    fn put(&mut self, b: &[u8]) -> &mut Self {
        match self.buf.get_mut(self.len..self.len + b.len()) {
            Some(d) => {
                d.copy_from_slice(b);
                self.len += b.len();
            }
            None => self.overflow = true,
        }
        self
    }
    fn u8(&mut self, v: u8) -> &mut Self {
        self.put(&[v])
    }
    fn u16(&mut self, v: u16) -> &mut Self {
        self.put(&v.to_le_bytes())
    }
    fn u32(&mut self, v: u32) -> &mut Self {
        self.put(&v.to_le_bytes())
    }

    pub fn halt(&mut self) -> &mut Self {
        self.u8(record::HALT)
    }
    pub fn nop(&mut self) -> &mut Self {
        self.u8(record::NOP)
    }
    pub fn flush(&mut self) -> &mut Self {
        self.u8(record::FLUSH)
    }
    pub fn start_tile_binning(&mut self) -> &mut Self {
        self.u8(record::START_TILE_BINNING)
    }
    pub fn branch_to_sublist(&mut self, addr: u32) -> &mut Self {
        self.u8(record::BRANCH_TO_SUBLIST).u32(addr)
    }
    /// Store the tile buffer to the frame buffer; `end_of_frame` on the
    /// last tile makes the render flush counter (RFC) step.
    pub fn store_multisample(&mut self, end_of_frame: bool) -> &mut Self {
        self.u8(if end_of_frame { record::STORE_MS_TILE_EOF } else { record::STORE_MS_TILE })
    }
    /// With all-zero fields it stores nothing: used once to make the
    /// clear take effect before the first real tile.
    pub fn store_tile_general(&mut self, flags: u16, addr_and_flags: u32) -> &mut Self {
        self.u8(record::STORE_TILE_GENERAL).u16(flags).u32(addr_and_flags)
    }
    pub fn indexed_primitives(&mut self, mode: u8, index_16bit: bool, count: u32, indices: u32, max_index: u32) -> &mut Self {
        self.u8(record::INDEXED_PRIMITIVES).u8(mode | (index_16bit as u8) << 4).u32(count).u32(indices).u32(max_index)
    }
    pub fn primitive_list_format(&mut self, format: u8) -> &mut Self {
        self.u8(record::PRIMITIVE_LIST_FORMAT).u8(format)
    }
    /// GL mode: the low three address bits carry the attribute count
    /// (0 meaning 8); the record must be 16-byte aligned.
    pub fn gl_shader_state(&mut self, addr: u32, attributes: u8) -> &mut Self {
        debug_assert!(addr.is_multiple_of(16) && (1..=8).contains(&attributes));
        self.u8(record::GL_SHADER_STATE).u32(addr | (attributes & 7) as u32)
    }
    pub fn z_clipping(&mut self, min: f32, max: f32) -> &mut Self {
        self.u8(record::Z_CLIPPING).u32(min.to_bits()).u32(max.to_bits())
    }
    pub fn clipper_xy_scaling(&mut self, x: f32, y: f32) -> &mut Self {
        self.u8(record::CLIPPER_XY_SCALING).u32(x.to_bits()).u32(y.to_bits())
    }
    pub fn clipper_z_scaling(&mut self, scale: f32, offset: f32) -> &mut Self {
        self.u8(record::CLIPPER_Z_SCALING).u32(scale.to_bits()).u32(offset.to_bits())
    }
    /// Face culling off (both faces drawn), the depth test, and early Z.
    /// Byte 2's "early Z updates" bit is always set, as the sibling kernel (and
    /// Mesa, and every bare-metal demo known to draw) has it.
    pub fn config_bits(&mut self, depth: Option<u8>, early_z: bool) -> &mut Self {
        let b1 = match depth {
            Some(f) => f << 4 | 1 << 7,
            None => 7 << 4,
        };
        let b2 = EARLY_Z_UPDATE | if early_z && depth.is_some() { EARLY_Z } else { 0 };
        self.u8(record::CONFIGURATION_BITS).u8(3).u8(b1).u8(b2)
    }
    pub fn clip_window(&mut self, left: u16, bottom: u16, width: u16, height: u16) -> &mut Self {
        self.u8(record::CLIP_WINDOW).u16(left).u16(bottom).u16(width).u16(height)
    }
    /// The viewport centre in 12.4 fixed point: shaded positions are
    /// relative to it.
    pub fn viewport_offset(&mut self, x: i16, y: i16) -> &mut Self {
        self.u8(record::VIEWPORT_OFFSET).u16(x as u16).u16(y as u16)
    }
    pub fn tile_binning_config(&mut self, alloc: u32, alloc_size: u32, state: u32, w_tiles: u8, h_tiles: u8, flags: u8) -> &mut Self {
        self.u8(record::TILE_BINNING_CONFIG).u32(alloc).u32(alloc_size).u32(state).u8(w_tiles).u8(h_tiles).u8(flags)
    }
    pub fn tile_rendering_config(&mut self, fb: u32, width: u16, height: u16, flags: u16) -> &mut Self {
        self.u8(record::TILE_RENDERING_CONFIG).u32(fb).u16(width).u16(height).u16(flags)
    }
    /// Colour (given twice: the record is 64 bits for HDR), 24-bit depth
    /// with an 8-bit VG mask, stencil.
    pub fn clear_colours(&mut self, colour: u32, z: u32, vg_mask: u8, stencil: u8) -> &mut Self {
        self.u8(record::CLEAR_COLOURS).u32(colour).u32(colour).u32(z & 0xff_ffff | (vg_mask as u32) << 24).u8(stencil)
    }
    pub fn tile_coordinates(&mut self, column: u8, row: u8) -> &mut Self {
        self.u8(record::TILE_COORDINATES).u8(column).u8(row)
    }
}

/// The frame the lists draw: its size and where everything is (bus
/// addresses).
#[derive(Clone, Copy, Debug)]
pub struct Frame {
    pub width: u16,
    pub height: u16,
    pub tile_alloc: u32,
    pub tile_alloc_size: u32,
    pub tile_state: u32,
    pub clear_colour: u32,
}

/// One draw: a GL shader state record and its indexed triangles.
#[derive(Clone, Copy, Debug)]
pub struct Draw {
    pub state: u32,
    pub attributes: u8,
    pub indices: u32,
    pub count: u32,
    pub max_index: u32,
}

/// Where the frame buffer's address sits in a render list: after the
/// clear colours (14 bytes) and the tile rendering config's opcode.
pub const RENDER_LIST_FB: usize = 15;

impl Frame {
    pub fn tiles(&self) -> (u8, u8) {
        (self.width.div_ceil(TILE as u16) as u8, self.height.div_ceil(TILE as u16) as u8)
    }

    /// The guard band each way, in pixels: how far from the centre the
    /// clipper lets a vertex land (the sibling kernel's `vertex::guard_band`, whose
    /// comment has the board's reasons: 12.4 positions reach 2048 pixels,
    /// varyings need 128 of that kept clear, the clipper caps at 1023).
    pub fn guard_band(&self) -> (f32, f32) {
        const VARYING_MARGIN: u32 = 128;
        let half = |size: u16| {
            let padded = (size as u32).div_ceil(64) as f32 * 64.0;
            let reach = (2048 - VARYING_MARGIN) as f32;
            1023f32.min(reach / 2.0).min(reach - padded / 2.0)
        };
        (half(self.width), half(self.height))
    }

    /// The binning list for GL draws, depth-tested (Less) with early Z.
    /// The viewport is centred, so the guard band is symmetric.
    pub fn binning_list(&self, cl: &mut Cl, draws: &[Draw]) {
        let (tw, th) = self.tiles();
        let guard = self.guard_band();
        cl.tile_binning_config(self.tile_alloc, self.tile_alloc_size, self.tile_state, tw, th, BIN_AUTO_INIT_STATE)
            .start_tile_binning()
            .primitive_list_format(0x32) // 16-bit indices, triangles
            .clip_window(0, 0, self.width, self.height)
            .config_bits(Some(DEPTH_LESS), true)
            .viewport_offset((self.width / 2) as i16 * 16, (self.height / 2) as i16 * 16)
            .z_clipping(0.0, 1.0)
            .clipper_xy_scaling(guard.0 * 16.0, guard.1 * 16.0)
            .clipper_z_scaling(0.5, 0.5);
        for d in draws {
            cl.gl_shader_state(d.state, d.attributes).indexed_primitives(MODE_TRIANGLES, true, d.count, d.indices, d.max_index);
        }
        cl.flush();
    }

    /// The rendering list for the frame buffer at bus address `fb`
    /// (packed rows, RGBA8888): clear, then every tile - coordinates, its
    /// binned list, store - with end-of-frame on the last.
    pub fn render_list(&self, cl: &mut Cl, fb: u32) {
        let (tw, th) = self.tiles();
        self.render_list_of(cl, fb, &crate::damage::Tiles::all(tw, th));
    }

    /// The rendering list for only the tiles in `tiles`: the rest of the
    /// frame buffer is left as it is (damage.rs). End-of-frame goes on
    /// the last tile visited, so the render flush counter still steps
    /// once. Nothing at all is written for an empty set, not even the
    /// header: there is no frame to end, so the caller must not run it.
    pub fn render_list_of(&self, cl: &mut Cl, fb: u32, tiles: &crate::damage::Tiles) {
        let (tw, th) = self.tiles();
        let mut left = (0..th).flat_map(|r| (0..tw).map(move |c| (c, r))).filter(|&(c, r)| tiles.has(c, r)).count();
        if left == 0 {
            return;
        }
        cl.clear_colours(self.clear_colour, 0xff_ffff, 0, 0)
            .tile_rendering_config(fb, self.width, self.height, FB_RGBA8888)
            .tile_coordinates(0, 0)
            .store_tile_general(0, 0);
        for row in 0..th {
            for col in 0..tw {
                if !tiles.has(col, row) {
                    continue;
                }
                left -= 1;
                let block = self.tile_alloc + (row as u32 * tw as u32 + col as u32) * TILE_ALLOC_BLOCK;
                cl.tile_coordinates(col, row).branch_to_sublist(block).store_multisample(left == 0);
            }
        }
    }
}

/// One vertex attribute array of a GL shader state record.
#[derive(Clone, Copy, Debug)]
pub struct Attribute {
    pub address: u32,
    pub bytes: u8,
    pub stride: u8,
    pub vertex_offset: u8,
    pub coordinate_offset: u8,
}

/// Bytes a vertex: position (x, y, z, w), texture (s, t), light - the
/// layout of the sibling kernel's GL vertex path (`vertex::INPUT_STRIDE`).
pub const VERTEX_BYTES: u8 = 28;

/// The two arrays over one interleaved vertex buffer at `address`: the
/// coordinate shader fetches the position alone, the vertex shader the
/// texture coordinates and light as well.
pub fn attributes(address: u32) -> [Attribute; 2] {
    [
        Attribute { address, bytes: 16, stride: VERTEX_BYTES, vertex_offset: 0, coordinate_offset: 0 },
        Attribute { address: address + 16, bytes: 12, stride: VERTEX_BYTES, vertex_offset: 16, coordinate_offset: 0 },
    ]
}

/// A GL shader state record (36 bytes + 8 an attribute array), as
/// the sibling kernel's `vertex::ShaderState::append_to` writes it: fragment
/// shader single-threaded flag, clipping on (mandatory for the guard
/// band), three varyings; the vertex stage reads both arrays (28 bytes),
/// the coordinate stage the first (16).
pub fn gl_state(out: &mut [u8], fragment_single_threaded: bool, fragment: (u32, u32), vertex: (u32, u32), coordinate: (u32, u32), attrs: &[Attribute; 2]) {
    let len = 36 + 8 * attrs.len();
    let out = &mut out[..len];
    out.fill(0);
    out[0] = fragment_single_threaded as u8 | 4;
    out[3] = 3;
    out[4..8].copy_from_slice(&fragment.0.to_le_bytes());
    out[8..12].copy_from_slice(&fragment.1.to_le_bytes());
    for (base, (code, uniforms), select, bytes) in [(12, vertex, 3u8, 28u8), (24, coordinate, 1, 16)] {
        out[base + 2] = select;
        out[base + 3] = bytes;
        out[base + 4..base + 8].copy_from_slice(&code.to_le_bytes());
        out[base + 8..base + 12].copy_from_slice(&uniforms.to_le_bytes());
    }
    for (i, a) in attrs.iter().enumerate() {
        let base = 36 + i * 8;
        out[base..base + 4].copy_from_slice(&a.address.to_le_bytes());
        out[base + 4..base + 8].copy_from_slice(&[a.bytes - 1, a.stride, a.vertex_offset, a.coordinate_offset]);
    }
}

/// Bytes of a GL state record with two attribute arrays, rounded to the
/// 16 the list's pointer needs.
pub const GL_STATE_BYTES: usize = 64;

/// Whether a shader switches threads (thrsw or lthrsw, signals 2 and 6):
/// the state record must say single-threaded exactly when it does not.
pub fn is_threaded(code: &[u64]) -> bool {
    code.iter().any(|w| matches!(w >> 60, 2 | 6))
}

/// Texture types (P0 bits 7:4, with bit 4 in P1 bit 31).
pub mod texture {
    /// 32-bit texels in T or LT format.
    pub const RGBA8888: u32 = 0;
}

/// The two TMU configuration uniforms for a 2D texture at bus address
/// `base` (4 KB aligned), clamped both ways, no mipmaps; `bilinear` or
/// nearest. Layout as the guide's tables 15 and 16, by way of
/// the sibling kernel's `texture_config` (whose filter field is nearest, 0b1001).
pub fn texture_config(base: u32, ty: u32, w: u32, h: u32, bilinear: bool) -> [u32; 2] {
    let p0 = base & !0xfff | (ty & 0xf) << 4;
    let filter = if bilinear { 0 } else { 0b1001 };
    let p1 = (ty >> 4) << 31 | (h & 0x7ff) << 20 | (w & 0x7ff) << 8 | filter << 4 | 1 << 2 | 1;
    [p0, p1]
}

/// Make `cfg` (from `texture_config`, whose address is level 0's) a mip
/// chain of `levels`: MIPLVLS (P0 bits 3:0, the levels below level 0),
/// and minification across them - linear within the nearest level
/// (GL's LINEAR_MIPMAP_NEAREST, 4), or nearest within it for a nearest
/// texture (NEAREST_MIPMAP_NEAREST, 2); magnification as before. The
/// encodings are the sibling kernel's (libs/engine render/rgba.rs), which draws
/// with them on this board. Not trilinear: the radio's textures carry
/// ambient occlusion and grain, which a level step does not show, and
/// trilinear reads two levels for every minified pixel.
pub fn mip_levels(cfg: &mut [u32; 2], levels: u32, bilinear: bool) {
    cfg[0] = cfg[0] & !0xf | (levels - 1).min(15);
    let min = if bilinear { 4 } else { 2 };
    cfg[1] = cfg[1] & !0xf0 | (!bilinear as u32) << 7 | min << 4;
}

/// The vertex and coordinate shaders' twenty uniforms: the row-major
/// world-to-clip matrix, the guard band's x and y scale in sixteenths of
/// a pixel, and z's scale and offset (GL's -W..W to depth 0..1).
pub fn vertex_uniforms(matrix: &[[f32; 4]; 4], guard: (f32, f32)) -> [u32; 20] {
    let mut out = [0; 20];
    let rest = [guard.0 * 16.0, guard.1 * 16.0, 0.5, 0.5];
    for (dst, v) in out.iter_mut().zip(matrix.iter().flatten().chain(rest.iter())) {
        *dst = v.to_bits();
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn written(f: impl Fn(&mut Cl)) -> Vec<u8> {
        let mut buf = [0u8; 64];
        let mut cl = Cl::new(&mut buf);
        f(&mut cl);
        cl.bytes().to_vec()
    }

    #[test]
    fn record_sizes_match_the_reference_guide() {
        // Sizes include the one-byte code (Reference Guide table 9-1).
        assert_eq!(written(|c| { c.tile_binning_config(0, 0, 0, 0, 0, 0); }).len(), 16);
        assert_eq!(written(|c| { c.tile_rendering_config(0, 0, 0, 0); }).len(), 11);
        assert_eq!(written(|c| { c.clear_colours(0, 0, 0, 0); }).len(), 14);
        assert_eq!(written(|c| { c.indexed_primitives(4, true, 0, 0, 0); }).len(), 14);
        assert_eq!(written(|c| { c.clip_window(0, 0, 0, 0); }).len(), 9);
        assert_eq!(written(|c| { c.config_bits(None, false); }).len(), 4);
        assert_eq!(written(|c| { c.store_tile_general(0, 0); }).len(), 7);
        assert_eq!(written(|c| { c.tile_coordinates(0, 0); }).len(), 3);
        assert_eq!(written(|c| { c.gl_shader_state(0x10, 2); }).len(), 5);
        assert_eq!(written(|c| { c.branch_to_sublist(0); }).len(), 5);
        assert_eq!(written(|c| { c.z_clipping(0.0, 1.0); }).len(), 9);
        assert_eq!(written(|c| { c.viewport_offset(0, 0); }).len(), 5);
    }

    #[test]
    fn fields_are_little_endian_in_place_as_the_sibling_kernel_writes_them() {
        assert_eq!(written(|c| { c.tile_binning_config(0x1122_3344, 0x8000, 0xaabb_ccdd, 30, 17, BIN_AUTO_INIT_STATE); }),
                   [112, 0x44, 0x33, 0x22, 0x11, 0, 0x80, 0, 0, 0xdd, 0xcc, 0xbb, 0xaa, 30, 17, 4]);
        assert_eq!(written(|c| { c.indexed_primitives(MODE_TRIANGLES, true, 9, 0x100, 6); }),
                   [32, 0x14, 9, 0, 0, 0, 0, 1, 0, 0, 6, 0, 0, 0]);
        // Early Z only with a depth test; its update bit always.
        assert_eq!(written(|c| { c.config_bits(None, true); }), [96, 3, 0x70, EARLY_Z_UPDATE]);
        assert_eq!(written(|c| { c.config_bits(Some(DEPTH_LESS), true); }), [96, 3, 0x90, EARLY_Z_UPDATE | EARLY_Z]);
        // The attribute count rides in the address's low bits.
        assert_eq!(written(|c| { c.gl_shader_state(0x1230, 2); }), [64, 0x32, 0x12, 0, 0]);
    }

    #[test]
    fn a_list_that_does_not_fit_says_so() {
        let mut buf = [0u8; 10];
        let mut cl = Cl::new(&mut buf);
        cl.tile_rendering_config(0, 0, 0, 0);
        assert_eq!(cl.finish(), None);
        let mut cl = Cl::new(&mut buf);
        cl.tile_coordinates(1, 2).nop();
        assert_eq!(cl.finish(), Some(4));
    }

    fn frame(w: u16, h: u16) -> Frame {
        Frame { width: w, height: h, tile_alloc: 0x10_0000, tile_alloc_size: 0x20_0000, tile_state: 0x40_0000, clear_colour: 0xff00_0000 }
    }

    #[test]
    fn a_1080p_render_list_visits_every_tile_once_and_ends_the_frame_once() {
        let f = frame(1920, 1080);
        assert_eq!(f.tiles(), (30, 17));
        let mut buf = vec![0u8; 8192];
        let mut cl = Cl::new(&mut buf);
        f.render_list(&mut cl, 0xcd00_0000);
        let r = cl.bytes();
        assert_eq!(r[RENDER_LIST_FB..RENDER_LIST_FB + 4], 0xcd00_0000u32.to_le_bytes());
        // Header (14 + 11 + 3 + 7), then 3 + 5 + 1 a tile.
        assert_eq!(r.len(), 35 + 30 * 17 * 9);
        let tiles = &r[35..];
        for (i, t) in tiles.chunks(9).enumerate() {
            let (col, row) = (i % 30, i / 30);
            assert_eq!(&t[..3], [record::TILE_COORDINATES, col as u8, row as u8]);
            assert_eq!(t[3], record::BRANCH_TO_SUBLIST);
            assert_eq!(u32::from_le_bytes(t[4..8].try_into().unwrap()), 0x10_0000 + i as u32 * 32);
            assert_eq!(t[8], if i == 30 * 17 - 1 { record::STORE_MS_TILE_EOF } else { record::STORE_MS_TILE });
        }
    }

    #[test]
    fn a_partial_render_list_visits_only_its_tiles_and_ends_the_frame_on_the_last() {
        use crate::damage::{Rect, Tiles};
        let f = frame(1920, 1080);
        let mut t = Tiles::EMPTY;
        t.add_rect(Rect { x0: 100, y0: 100, x1: 200, y1: 140 }); // columns 1-3, rows 1-2
        t.add_rect(Rect { x0: 1900, y0: 1070, x1: 1901, y1: 1071 }); // the last tile
        let mut buf = vec![0u8; 8192];
        let mut cl = Cl::new(&mut buf);
        f.render_list_of(&mut cl, 0xcd00_0000, &t);
        let r = cl.bytes();
        assert_eq!(r.len(), 35 + 7 * 9);
        let tiles: Vec<_> = r[35..].chunks(9).map(|t| (t[1], t[2], t[8])).collect();
        let ms = record::STORE_MS_TILE;
        assert_eq!(tiles, [(1, 1, ms), (2, 1, ms), (3, 1, ms), (1, 2, ms), (2, 2, ms), (3, 2, ms), (29, 16, record::STORE_MS_TILE_EOF)]);
        for t in r[35..].chunks(9) {
            let (col, row) = (t[1] as u32, t[2] as u32);
            assert_eq!(u32::from_le_bytes(t[4..8].try_into().unwrap()), 0x10_0000 + (row * 30 + col) * 32);
        }
        // Nothing to draw: nothing written.
        let mut cl = Cl::new(&mut buf);
        f.render_list_of(&mut cl, 0xcd00_0000, &Tiles::EMPTY);
        assert!(cl.is_empty());
    }

    #[test]
    fn the_guard_band_is_the_sibling_kernels() {
        // 960 each way at 1080p and at 720p: the 1920-pixel varying reach
        // halved caps both before the clipper's 1023.
        assert_eq!(frame(1920, 1080).guard_band(), (960.0, 960.0));
        assert_eq!(frame(1280, 720).guard_band(), (960.0, 960.0));
    }

    #[test]
    fn the_binning_list_centres_the_viewport_and_ends_with_a_flush() {
        let f = frame(1280, 720);
        let mut buf = [0u8; 256];
        let mut cl = Cl::new(&mut buf);
        f.binning_list(&mut cl, &[Draw { state: 0x2000, attributes: 2, indices: 0x3000, count: 6, max_index: 3 }]);
        let b = cl.bytes();
        assert_eq!(b[0], record::TILE_BINNING_CONFIG);
        assert_eq!(&b[13..16], [20, 12, BIN_AUTO_INIT_STATE]);
        let at = b.iter().position(|&x| x == record::VIEWPORT_OFFSET).unwrap();
        assert_eq!(b[at + 1..at + 5], [0x00, 0x28, 0x80, 0x16]); // 640 x 16, 360 x 16
        assert_eq!(*b.last().unwrap(), record::FLUSH);
    }

    #[test]
    fn a_gl_state_record_is_laid_out_as_the_sibling_kernels() {
        let mut out = [0xaau8; GL_STATE_BYTES];
        gl_state(&mut out, false, (0x100, 0x200), (0x300, 0x400), (0x500, 0x400), &attributes(0x8000));
        assert_eq!(out[0], 4, "two-threaded fragment shader, clipping on");
        assert_eq!(out[3], 3, "three varyings");
        assert_eq!(u32::from_le_bytes(out[4..8].try_into().unwrap()), 0x100);
        assert_eq!(&out[12..16], [0, 0, 3, 28]);
        assert_eq!(&out[24..28], [0, 0, 1, 16]);
        assert_eq!(u32::from_le_bytes(out[36..40].try_into().unwrap()), 0x8000);
        assert_eq!(&out[40..44], [15, 28, 0, 0]);
        assert_eq!(u32::from_le_bytes(out[44..48].try_into().unwrap()), 0x8010);
        assert_eq!(&out[48..52], [11, 28, 16, 0]);
        assert_eq!(out[52], 0xaa, "nothing written past the record");
    }

    #[test]
    fn texture_words() {
        let [p0, p1] = texture_config(0xcd12_3fff, texture::RGBA8888, 480, 272, false);
        assert_eq!(p0, 0xcd12_3000);
        assert_eq!(p1, 272 << 20 | 480 << 8 | 0b1001 << 4 | 1 << 2 | 1);
        let [_, p1] = texture_config(0xcd12_3000, texture::RGBA8888, 480, 272, true);
        assert_eq!(p1 & 0xf0, 0, "bilinear: both filter fields linear");
    }

    #[test]
    fn the_shipped_shaders_declare_their_threading() {
        use crate::shaders::*;
        assert!(is_threaded(&LIT_TEXTURE), "the texture wait switches threads");
        assert!(!is_threaded(&VERTEX) && !is_threaded(&COORDINATE));
    }
}
