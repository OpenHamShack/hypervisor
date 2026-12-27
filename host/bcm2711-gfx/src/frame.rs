//! A 3D frame on V3D 4.2: draws binned with their state, rendered with a
//! depth buffer that lives only in the tile buffer, stored to a raster
//! RGBA8 frame buffer - only the tiles that changed.
//!
//! The sibling kernel's libs/v3d42 frame.rs and job.rs (d5b5266ca), which are the
//! shape of Mesa's submission for the same draws on the Pi 400 (13 Nov
//! captures): the render list's common configuration asks for a 24-bit
//! depth buffer, early Z and the early depth clear; depth is never
//! stored; the binning list sets the viewport and clipper once, then per
//! draw the shader record, the index buffer and the triangles. The
//! binning list and the generic tile list are built once here, since the
//! radio's draws never change; only the render list is per frame.
//!
//! **Damage.** On the Zero a render list names each tile it renders
//! (`Tile Coordinates`), so leaving tiles out is free. A 4.2 render list
//! instead walks *supertiles* (`Supertile Coordinates`), rendering every
//! tile of each it names through the generic tile list, and a tile it
//! never reaches keeps its pixels. So the frame is cut into supertiles as
//! small as the hardware takes - one tile where the frame allows it - and
//! a frame's list names the supertiles holding a damaged tile.
//! `Tiling::damaged` rounds a damage set up to whole supertiles; with 1x1
//! supertiles that is exactly the set.

use crate::cle::{self, CfgBits, ControlList};
use gfx3d::damage::Tiles;

pub const TILE: u32 = 64;
const _: () = assert!(TILE == gfx3d::damage::TILE);
/// Tile state ("TSDA") per tile, from v3d_tile_alloc_sizes.
pub const TILE_STATE_BYTES: u32 = 256;
/// The supertile counts' field widths (8 bits each, "Multicore Rendering
/// Supertile Cfg"): Mesa keeps each under 256.
pub const MAX_SUPERTILES_EACH: u32 = 255;

/// The frame in tiles and supertiles.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Tiling {
    pub tiles_x: u16,
    pub tiles_y: u16,
    pub supertile_w: u8,
    pub supertile_h: u8,
    pub supertiles_x: u8,
    pub supertiles_y: u8,
}

impl Tiling {
    /// Mesa's sizing (emit_render_layer): supertiles grown, alternately
    /// wider and taller, until there are at most `max_total` of them and
    /// fewer than 256 each way. Mesa's `max_total` is 256 (its
    /// V3D_MAX_SUPERTILES); `damage_tiling` asks for single tiles.
    pub fn of(width: u16, height: u16, max_total: u32) -> Tiling {
        let tiles_x = (width as u32).div_ceil(TILE) as u16;
        let tiles_y = (height as u32).div_ceil(TILE) as u16;
        let (mut w, mut h) = (1u32, 1u32);
        let (sx, sy) = loop {
            let sx = (tiles_x as u32).div_ceil(w);
            let sy = (tiles_y as u32).div_ceil(h);
            // Mesa: "it doesn't allow 1xV3D_MAX_SUPERTILES or
            // V3D_MAX_SUPERTILESx1 frame configurations".
            if sx <= MAX_SUPERTILES_EACH && sy <= MAX_SUPERTILES_EACH && sx * sy <= max_total {
                break (sx, sy);
            }
            if w < h { w += 1 } else { h += 1 }
        };
        Tiling { tiles_x, tiles_y, supertile_w: w as u8, supertile_h: h as u8, supertiles_x: sx as u8, supertiles_y: sy as u8 }
    }

    pub fn tiles(&self) -> u32 {
        self.tiles_x as u32 * self.tiles_y as u32
    }

    pub fn tile_state_bytes(&self) -> u32 {
        self.tiles() * TILE_STATE_BYTES
    }

    /// Whether supertile (sx, sy) holds a tile of `tiles`.
    pub fn supertile_damaged(&self, tiles: &Tiles, sx: u8, sy: u8) -> bool {
        let (w, h) = (self.supertile_w as u16, self.supertile_h as u16);
        (0..h).any(|dy| (0..w).any(|dx| {
            let (c, r) = (sx as u16 * w + dx, sy as u16 * h + dy);
            c < self.tiles_x && r < self.tiles_y && c < 256 && r < 256 && tiles.has(c as u8, r as u8)
        }))
    }

    /// The tiles a frame rendering `tiles` actually renders: every tile
    /// of each supertile that holds one of them.
    pub fn damaged(&self, tiles: &Tiles) -> Tiles {
        let mut out = Tiles::EMPTY;
        for sy in 0..self.supertiles_y {
            for sx in 0..self.supertiles_x {
                if self.supertile_damaged(tiles, sx, sy) {
                    let x0 = sx as i32 * self.supertile_w as i32 * TILE as i32;
                    let y0 = sy as i32 * self.supertile_h as i32 * TILE as i32;
                    out.add_rect(gfx3d::damage::Rect { x0, y0, x1: x0 + self.supertile_w as i32 * TILE as i32 - 1, y1: y0 + self.supertile_h as i32 * TILE as i32 - 1 });
                }
            }
        }
        out
    }
}

/// An RGBA8 raster frame buffer.
#[derive(Clone, Copy, Debug)]
pub struct Target {
    pub width: u16,
    pub height: u16,
    pub stride_bytes: u32,
    /// GPU address of the first pixel.
    pub address: u32,
}

/// The clear colour as the tile buffer holds an RGBA8 target: R in the
/// low byte (Mesa packs it as R8G8B8A8_UNORM), from our 0xAARRGGBB.
pub fn internal_rgba8(argb: u32) -> u32 {
    let a = argb >> 24;
    let r = (argb >> 16) & 0xFF;
    let g = (argb >> 8) & 0xFF;
    let b = argb & 0xFF;
    r | (g << 8) | (b << 16) | (a << 24)
}

/// The frame's fixed state: the target's size, clear colour, depth, and
/// how clip coordinates map to the screen.
#[derive(Clone, Copy, Debug)]
pub struct Setup {
    pub width: u16,
    pub height: u16,
    /// 0xAARRGGBB.
    pub clear: u32,
    /// The target holds B, G, R, A bytes (0xAARRGGBB words) rather than
    /// R, G, B, A: the store swaps red and blue.
    pub bgra: bool,
    /// Half the viewport's width and height in pixels.
    pub half: (f32, f32),
    /// The frame's rows run down (our screen) rather than up (GL).
    pub y_down: bool,
}

impl Setup {
    /// x and y scales for the vertex-side shaders' uniforms and the
    /// clipper: half sizes in 1/256 pixel, y negated for a screen whose
    /// rows run down.
    pub fn scales(&self) -> (f32, f32) {
        (self.half.0 * 256.0, if self.y_down { -self.half.1 * 256.0 } else { self.half.1 * 256.0 })
    }
}

/// The generic tile list each supertile's tiles run: the binned
/// primitives, then the colour stored to `target` and cleared for the
/// next tile. Depth was cleared by the early clear at the tile's start.
/// One per frame buffer, since the store names the buffer.
pub fn generic_list(l: &mut ControlList, s: &Setup, target: &Target) {
    l.tile_coordinates_implicit();
    l.end_of_loads();
    l.prim_list_format(cle::PRIM_TRIANGLES, false);
    l.set_instance_id(0);
    l.branch_to_implicit_tile_list(0);
    l.store_tile_buffer_general(&cle::Store {
        buffer: cle::buffer::RENDER_TARGET_0,
        memory_format: cle::MemoryFormat::Raster,
        output_format: cle::OutputFormat::Rgba8,
        height_in_ub_or_stride: target.stride_bytes,
        height: 0,
        rb_swap: s.bgra,
        clear_after: false,
        address: target.address,
    });
    l.clear_tile_buffers(true, false);
    l.end_of_tile_marker();
    l.return_from_sub_list();
}

/// The render list for the supertiles of `t` holding a tile of `tiles`
/// (None: all of them, whatever the frame's size), running the generic
/// list at `generic` (start, end) on tile lists binned at `tile_alloc`.
/// Nothing at all for an empty set: the caller must not run it.
pub fn render_list(rcl: &mut ControlList, s: &Setup, t: &Tiling, tile_alloc: u32, generic: (u32, u32), tiles: Option<&Tiles>) {
    if tiles.is_some_and(|t| t.is_empty()) {
        return;
    }
    rcl.tile_rendering_mode_cfg_common(&cle::CommonCfg {
        width: s.width,
        height: s.height,
        render_targets: 1,
        max_bpp: cle::InternalBpp::Bpp32,
        multisample: false,
        double_buffer: false,
        early_z_disable: false,
        early_zs_clear: true,
        depth_type: cle::DepthType::Depth24,
    });
    rcl.tile_rendering_mode_cfg_clear_colors_part1(0, internal_rgba8(s.clear), 0);
    rcl.tile_rendering_mode_cfg_color(&[(cle::InternalBpp::Bpp32, cle::InternalType::Norm8, cle::Clamp::None)]);
    rcl.tile_rendering_mode_cfg_zs_clear(1.0, 0);
    rcl.tile_list_initial_block_size(true);
    rcl.multicore_rendering_tile_list_set_base(tile_alloc, 0);
    rcl.multicore_rendering_supertile_cfg(&cle::SupertileCfg {
        supertile_w: t.supertile_w,
        supertile_h: t.supertile_h,
        frame_w_supertiles: t.supertiles_x,
        frame_h_supertiles: t.supertiles_y,
        frame_w_tiles: t.tiles_x,
        frame_h_tiles: t.tiles_y,
        bin_tile_lists: 1,
    });
    // Mesa's two dummy tiles before the first real one: the first clears
    // the tile buffer.
    for i in 0..2 {
        rcl.tile_coordinates(0, 0);
        rcl.end_of_loads();
        rcl.store_none();
        if i == 0 {
            rcl.clear_tile_buffers(true, false);
        }
        rcl.end_of_tile_marker();
    }
    rcl.flush_vcd_cache();
    rcl.start_address_of_generic_tile_list(generic.0, generic.1);
    for y in 0..t.supertiles_y {
        for x in 0..t.supertiles_x {
            if tiles.is_none_or(|d| t.supertile_damaged(d, x, y)) {
                rcl.supertile_coordinates(x, y);
            }
        }
    }
    rcl.end_of_rendering();
}

/// The binning list's head: the binner's configuration and the state
/// every draw shares, as Mesa's emits it for a first draw.
pub fn binning_head(bcl: &mut ControlList, s: &Setup) {
    bcl.number_of_layers(1);
    bcl.tile_binning_mode_cfg(s.width, s.height, 1, cle::InternalBpp::Bpp32, false, false);
    bcl.flush_vcd_cache();
    bcl.occlusion_query_counter(0);
    bcl.start_tile_binning();
    let (xs, ys) = s.scales();
    bcl.clip_window(0, 0, s.width, s.height);
    bcl.point_size(1.0);
    bcl.line_width(1.0);
    bcl.clipper_xy_scaling(xs, ys.abs());
    bcl.clipper_z_scale_and_offset(0.5, 0.5);
    bcl.clipper_z_min_max(0.0, 1.0);
    bcl.viewport_offset(s.width as f32 / 2.0, s.height as f32 / 2.0);
    bcl.blend_enables(0);
    bcl.color_write_masks(0);
    bcl.zero_all_flat_shade_flags();
    bcl.zero_all_non_perspective_flags();
    bcl.zero_all_centroid_flags();
    bcl.sample_state(0xF, 1.0);
    bcl.vcm_cache_size(4, 4);
}

/// Every draw's state: opaque, both faces, depth LESS with writes and
/// early Z - what the Zero's binning list sets (cl.rs, `config_bits`).
pub const OPAQUE: CfgBits = CfgBits { forward: true, reverse: true, clockwise: false, depth_func: 1, z_updates: true, early_z: true, blend: false };

/// One indexed draw: the shader record, the index buffer and the
/// triangles (the state, the same for all, goes before the first).
pub fn draw(bcl: &mut ControlList, record: u32, attributes: u8, indices: u32, index_bytes: u32, count: u32) {
    bcl.gl_shader_state(record, attributes);
    bcl.index_buffer_setup(indices, index_bytes);
    bcl.indexed_prim_list(cle::PRIM_TRIANGLES, count, 0);
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cle::{op, opcodes};

    fn setup() -> Setup {
        Setup { width: 1920, height: 1080, clear: 0xff1a_1d22, bgra: true, half: (960.0, 540.0), y_down: true }
    }

    #[test]
    fn full_hd_is_30_by_17_tiles() {
        // Mesa's sizing: 2x2 supertiles, 15 x 9.
        assert_eq!(Tiling::of(1920, 1080, 256), Tiling { tiles_x: 30, tiles_y: 17, supertile_w: 2, supertile_h: 2, supertiles_x: 15, supertiles_y: 9 });
        // Damage's: single tiles.
        assert_eq!(Tiling::of(1920, 1080, u32::MAX), Tiling { tiles_x: 30, tiles_y: 17, supertile_w: 1, supertile_h: 1, supertiles_x: 30, supertiles_y: 17 });
        // 4K: 60 x 34 single tiles, each count under 256.
        let t = Tiling::of(3840, 2160, u32::MAX);
        assert_eq!((t.supertiles_x, t.supertiles_y, t.supertile_w), (60, 34, 1));
    }

    #[test]
    fn a_render_list_names_only_damaged_supertiles() {
        let s = setup();
        let mut tiles = Tiles::EMPTY;
        tiles.add_rect(gfx3d::damage::Rect { x0: 704, y0: 300, x1: 760, y1: 310 });
        for (max, want) in [(u32::MAX, 1), (256, 1)] {
            let t = Tiling::of(1920, 1080, max);
            let mut l = ControlList::new();
            render_list(&mut l, &s, &t, 0x100_0000, (0x2000, 0x2040), Some(&tiles));
            let ops = opcodes(&l.bytes).unwrap();
            assert_eq!(ops.iter().filter(|&&o| o == op::SUPERTILE_COORDINATES).count(), want);
            assert_eq!(*ops.last().unwrap(), op::END_OF_RENDERING);
        }
        // Rounded up to whole supertiles: (11, 4) is in the 2x2 supertile
        // (5, 2), tiles 10-11 by 4-5.
        let t = Tiling::of(1920, 1080, 256);
        assert_eq!(t.damaged(&tiles).count(), 4);
        assert_eq!(Tiling::of(1920, 1080, u32::MAX).damaged(&tiles), tiles);
        // A whole frame names every supertile; none, nothing at all.
        let mut l = ControlList::new();
        let ts = Tiling::of(1920, 1080, u32::MAX);
        render_list(&mut l, &s, &ts, 0x100_0000, (0x2000, 0x2040), Some(&Tiles::all(30, 17)));
        assert_eq!(opcodes(&l.bytes).unwrap().iter().filter(|&&o| o == op::SUPERTILE_COORDINATES).count(), 510);
        let mut l = ControlList::new();
        render_list(&mut l, &s, &ts, 0x100_0000, (0x2000, 0x2040), Some(&Tiles::EMPTY));
        assert!(l.is_empty());
    }

    /// The render list's head as Mesa's for the cube (13 Nov capture),
    /// byte for byte, at our size and clear colour.
    #[test]
    fn the_render_lists_head_is_mesas() {
        let s = Setup { width: 64, height: 64, clear: 0xFF20_60C0, bgra: false, half: (32.0, 32.0), y_down: false };
        let mut l = ControlList::new();
        render_list(&mut l, &s, &Tiling::of(64, 64, 256), 0x10000, (0x2000, 0x2040), None);
        assert_eq!(&l.bytes[..9], &[0x79, 0x00, 0x40, 0x00, 0x40, 0x00, 0x80, 0x08, 0x00]);
        assert_eq!(&l.bytes[9..18], &[0x79, 0x03, 0x20, 0x60, 0xc0, 0xff, 0, 0, 0]);
    }

    #[test]
    fn the_generic_list_stores_to_its_buffer_and_clears_the_colour() {
        let mut g = ControlList::new();
        generic_list(&mut g, &setup(), &Target { width: 1920, height: 1080, stride_bytes: 7680, address: 0x3e80_0000 });
        assert_eq!(opcodes(&g.bytes).unwrap(), [op::TILE_COORDINATES_IMPLICIT, op::END_OF_LOADS, op::PRIM_LIST_FORMAT, op::SET_INSTANCE_ID, op::BRANCH_TO_IMPLICIT_TILE_LIST, op::STORE_TILE_BUFFER_GENERAL, op::CLEAR_TILE_BUFFERS, op::END_OF_TILE_MARKER, op::RETURN_FROM_SUB_LIST]);
        let c = g.bytes.iter().position(|&b| b == op::CLEAR_TILE_BUFFERS).unwrap();
        assert_eq!(g.bytes[c + 1], 1, "the colour only: depth had the early clear");
    }
}
