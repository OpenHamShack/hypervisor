//! Control-list packets for V3D 4.2, encoded from Mesa's
//! `src/broadcom/cle/v3d_packet.xml` (MIT; LICENSES/mesa-v3d-MIT.txt).
//!
//! A packet is one opcode byte followed by fields packed little-endian
//! from bit 0 of the byte after the opcode - the XML's `start` is counted
//! from there, and Mesa's generator adds 8 for the opcode. A packet's
//! length is the opcode plus enough bytes for the highest field bit. The
//! field positions below are copied from the XML by hand, with the XML's
//! names in the comments, so a reader can check each against the file;
//! `minus_one` fields are encoded as value - 1, as the generator does.
//!
//! The sibling kernel's libs/v3d42 cle.rs at d5b5266ca. One change: a list is
//! built straight into the GPU memory it runs from (`Bytes`, a borrowed
//! slice), not into a Vec copied there - the renderer has no heap. A
//! list that outgrows its slice stops growing and `finish` says so.

/// Opcodes ("code" in the XML).
pub mod op {
    pub const HALT: u8 = 0;
    pub const NOP: u8 = 1;
    pub const FLUSH: u8 = 4;
    pub const START_TILE_BINNING: u8 = 6;
    pub const END_OF_RENDERING: u8 = 13;
    pub const BRANCH: u8 = 16;
    pub const BRANCH_TO_SUB_LIST: u8 = 17;
    pub const RETURN_FROM_SUB_LIST: u8 = 18;
    pub const FLUSH_VCD_CACHE: u8 = 19;
    pub const START_ADDRESS_OF_GENERIC_TILE_LIST: u8 = 20;
    pub const BRANCH_TO_IMPLICIT_TILE_LIST: u8 = 21;
    pub const SUPERTILE_COORDINATES: u8 = 23;
    pub const CLEAR_TILE_BUFFERS: u8 = 25;
    pub const END_OF_LOADS: u8 = 26;
    pub const END_OF_TILE_MARKER: u8 = 27;
    pub const STORE_TILE_BUFFER_GENERAL: u8 = 29;
    pub const INDEXED_PRIM_LIST: u8 = 32;
    pub const VERTEX_ARRAY_PRIMS: u8 = 36;
    pub const INDEX_BUFFER_SETUP: u8 = 44;
    pub const SET_INSTANCE_ID: u8 = 54;
    pub const PRIM_LIST_FORMAT: u8 = 56;
    pub const GL_SHADER_STATE: u8 = 64;
    pub const VCM_CACHE_SIZE: u8 = 71;
    pub const BLEND_ENABLES: u8 = 83;
    pub const BLEND_CFG: u8 = 84;
    pub const COLOR_WRITE_MASKS: u8 = 87;
    pub const ZERO_ALL_CENTROID_FLAGS: u8 = 88;
    pub const SAMPLE_STATE: u8 = 91;
    pub const OCCLUSION_QUERY_COUNTER: u8 = 92;
    pub const CFG_BITS: u8 = 96;
    pub const ZERO_ALL_FLAT_SHADE_FLAGS: u8 = 97;
    pub const ZERO_ALL_NON_PERSPECTIVE_FLAGS: u8 = 99;
    pub const POINT_SIZE: u8 = 104;
    pub const LINE_WIDTH: u8 = 105;
    pub const CLIP_WINDOW: u8 = 107;
    pub const VIEWPORT_OFFSET: u8 = 108;
    pub const CLIPPER_Z_MIN_MAX: u8 = 109;
    pub const CLIPPER_XY_SCALING: u8 = 110;
    pub const CLIPPER_Z_SCALE_AND_OFFSET: u8 = 111;
    pub const NUMBER_OF_LAYERS: u8 = 119;
    pub const TILE_BINNING_MODE_CFG: u8 = 120;
    pub const TILE_RENDERING_MODE_CFG: u8 = 121;
    pub const MULTICORE_RENDERING_SUPERTILE_CFG: u8 = 122;
    pub const MULTICORE_RENDERING_TILE_LIST_SET_BASE: u8 = 123;
    pub const TILE_COORDINATES: u8 = 124;
    pub const TILE_COORDINATES_IMPLICIT: u8 = 125;
    pub const TILE_LIST_INITIAL_BLOCK_SIZE: u8 = 126;
}

/// "Memory Format" (the XML's enum).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum MemoryFormat {
    Raster = 0,
    Lineartile = 1,
    UbLinear1 = 2,
    UbLinear2 = 3,
    UifNoXor = 4,
    UifXor = 5,
}

/// "Output Image Format": the ones a frame buffer or depth buffer uses.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum OutputFormat {
    Rgba8 = 27,
    Bgr565 = 7,
    D32f = 40,
    D24 = 41,
    D24s8 = 43,
}

/// "Internal Type" of a render target in the tile buffer.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum InternalType {
    I8 = 0,
    U8 = 1,
    Norm8 = 2,
    I16 = 4,
    U16 = 5,
    F16 = 6,
    I32 = 8,
    U32 = 9,
    F32 = 10,
}

/// "Internal BPP".
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum InternalBpp {
    Bpp32 = 0,
    Bpp64 = 1,
    Bpp128 = 2,
}

/// "Internal Depth Type".
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum DepthType {
    Depth32f = 0,
    Depth24 = 1,
    Depth16 = 2,
}

/// "Render Target Clamp".
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Clamp {
    None = 0,
    Norm = 1,
    Pos = 2,
    Int = 3,
}

/// "Buffer to Store" / "Buffer to Load": the tile buffer's slots. Mesa's
/// v3dx_rcl.c names them RENDER_TARGET_0..3, NONE, Z, STENCIL, ZSTENCIL.
pub mod buffer {
    pub const RENDER_TARGET_0: u8 = 0;
    pub const NONE: u8 = 8;
    pub const Z: u8 = 9;
    pub const STENCIL: u8 = 10;
    pub const ZSTENCIL: u8 = 11;
}

/// "Primitive" for Prim List Format.
pub const PRIM_TRIANGLES: u8 = 4;

/// A tile buffer store ("Store Tile Buffer General").
#[derive(Clone, Copy, Debug)]
pub struct Store {
    pub buffer: u8,
    pub memory_format: MemoryFormat,
    pub output_format: OutputFormat,
    /// Height in UIF blocks for UIF formats; the byte stride for raster.
    pub height_in_ub_or_stride: u32,
    /// Only for Y flips; 0 otherwise, as Mesa leaves it.
    pub height: u16,
    pub rb_swap: bool,
    pub clear_after: bool,
    pub address: u32,
}

/// What `tile_rendering_mode_cfg_common` needs.
#[derive(Clone, Copy, Debug)]
pub struct CommonCfg {
    pub width: u16,
    pub height: u16,
    pub render_targets: u8,
    pub max_bpp: InternalBpp,
    pub multisample: bool,
    pub double_buffer: bool,
    pub early_z_disable: bool,
    pub early_zs_clear: bool,
    pub depth_type: DepthType,
}

/// "Multicore Rendering Supertile Cfg".
#[derive(Clone, Copy, Debug)]
pub struct SupertileCfg {
    pub supertile_w: u8,
    pub supertile_h: u8,
    pub frame_w_supertiles: u8,
    pub frame_h_supertiles: u8,
    pub frame_w_tiles: u16,
    pub frame_h_tiles: u16,
    pub bin_tile_lists: u8,
}

/// "Cfg Bits": which faces draw, the depth test and what draws update.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CfgBits {
    pub forward: bool,
    pub reverse: bool,
    pub clockwise: bool,
    /// GL's order: NEVER 0, LESS 1, EQUAL 2, LEQUAL 3, ... ALWAYS 7.
    pub depth_func: u8,
    pub z_updates: bool,
    pub early_z: bool,
    pub blend: bool,
}

/// OR `value` into `size` bits at bit `start` of `bytes`. A value too
/// wide for its field is a bug in the caller, so it panics rather than
/// silently corrupting a neighbour. A free function so the fixed-size
/// records (shader and attribute records) pack into arrays: they once
/// went through a ControlList's Vec, an allocation per draw that the Pi
/// 400's per-frame build paid hundreds of times (14 Nov).
pub fn put_bits(bytes: &mut [u8], start: u32, size: u32, value: u64) {
    assert!(size == 64 || value >> size == 0, "field of {size} bits given {value:#x}");
    let mut v = value;
    let mut bit = start;
    let mut left = size;
    while left > 0 {
        let byte = (bit / 8) as usize;
        let shift = bit % 8;
        let take = (8 - shift).min(left);
        let mask = ((1u16 << take) - 1) as u8;
        bytes[byte] |= ((v as u8) & mask) << shift;
        v >>= take;
        bit += take;
        left -= take;
    }
}

/// A list's bytes, in a slice of memory it does not own: what Vec<u8>
/// was to the original, as far as the encoders use one.
pub struct Bytes<'a> {
    buf: &'a mut [u8],
    len: usize,
    overflow: bool,
}

impl<'a> Bytes<'a> {
    pub fn over(buf: &'a mut [u8]) -> Self {
        Bytes { buf, len: 0, overflow: false }
    }
    pub fn push(&mut self, b: u8) {
        if self.len < self.buf.len() {
            self.buf[self.len] = b;
            self.len += 1;
        } else {
            self.overflow = true;
        }
    }
    /// Grow to `n` bytes with zeros (never shrinks).
    pub fn resize(&mut self, n: usize, v: u8) {
        if n > self.buf.len() {
            self.overflow = true;
            return;
        }
        if n > self.len {
            self.buf[self.len..n].fill(v);
        }
        self.len = n;
    }
    pub fn clear(&mut self) {
        self.len = 0;
        self.overflow = false;
    }
    pub fn truncate(&mut self, n: usize) {
        self.len = self.len.min(n);
    }
}

impl core::ops::Deref for Bytes<'_> {
    type Target = [u8];
    fn deref(&self) -> &[u8] {
        &self.buf[..self.len]
    }
}

impl core::ops::DerefMut for Bytes<'_> {
    fn deref_mut(&mut self) -> &mut [u8] {
        &mut self.buf[..self.len]
    }
}

impl<const N: usize> PartialEq<[u8; N]> for Bytes<'_> {
    fn eq(&self, other: &[u8; N]) -> bool {
        **self == other[..]
    }
}

impl core::fmt::Debug for Bytes<'_> {
    fn fmt(&self, f: &mut core::fmt::Formatter) -> core::fmt::Result {
        (**self).fmt(f)
    }
}

/// A control list being built, into the memory it will run from.
/// Little-endian throughout.
pub struct ControlList<'a> {
    pub bytes: Bytes<'a>,
}

impl<'a> ControlList<'a> {
    pub fn over(buf: &'a mut [u8]) -> Self {
        ControlList { bytes: Bytes::over(buf) }
    }

    /// A list in memory of its own, for the tests.
    #[cfg(test)]
    pub fn new() -> ControlList<'static> {
        ControlList::over(std::vec![0u8; 1 << 16].leak())
    }

    pub fn len(&self) -> usize {
        self.bytes.len
    }

    pub fn is_empty(&self) -> bool {
        self.bytes.len == 0
    }

    /// The list's length, or None if it did not fit its memory.
    pub fn finish(&self) -> Option<usize> {
        (!self.bytes.overflow).then_some(self.bytes.len)
    }

    /// Start a packet: the opcode and `len - 1` zero bytes for its fields.
    /// Returns the index of the first field byte (usize::MAX once the
    /// list has overflowed: its fields are then not written).
    fn packet(&mut self, code: u8, len: usize) -> usize {
        self.bytes.push(code);
        let at = self.bytes.len;
        self.bytes.resize(at + len - 1, 0);
        if self.bytes.overflow { usize::MAX } else { at }
    }

    /// OR `value` into `size` bits at bit `start` of the field bytes
    /// beginning at `at` (`put_bits`).
    fn bits(&mut self, at: usize, start: u32, size: u32, value: u64) {
        if at != usize::MAX {
            put_bits(&mut self.bytes[at..], start, size, value);
        }
    }

    fn simple(&mut self, code: u8) -> &mut Self {
        self.packet(code, 1);
        self
    }

    pub fn halt(&mut self) -> &mut Self {
        self.simple(op::HALT)
    }
    pub fn nop(&mut self) -> &mut Self {
        self.simple(op::NOP)
    }
    /// "Flush": ends a binning list (Mesa's bcl_epilogue).
    pub fn flush(&mut self) -> &mut Self {
        self.simple(op::FLUSH)
    }
    pub fn start_tile_binning(&mut self) -> &mut Self {
        self.simple(op::START_TILE_BINNING)
    }
    pub fn end_of_rendering(&mut self) -> &mut Self {
        self.simple(op::END_OF_RENDERING)
    }
    pub fn return_from_sub_list(&mut self) -> &mut Self {
        self.simple(op::RETURN_FROM_SUB_LIST)
    }
    pub fn flush_vcd_cache(&mut self) -> &mut Self {
        self.simple(op::FLUSH_VCD_CACHE)
    }
    pub fn end_of_loads(&mut self) -> &mut Self {
        self.simple(op::END_OF_LOADS)
    }
    pub fn end_of_tile_marker(&mut self) -> &mut Self {
        self.simple(op::END_OF_TILE_MARKER)
    }
    pub fn tile_coordinates_implicit(&mut self) -> &mut Self {
        self.simple(op::TILE_COORDINATES_IMPLICIT)
    }

    /// "Branch": address, 32 bits at 0.
    pub fn branch(&mut self, address: u32) -> &mut Self {
        let at = self.packet(op::BRANCH, 5);
        self.bits(at, 0, 32, address as u64);
        self
    }
    pub fn branch_to_sub_list(&mut self, address: u32) -> &mut Self {
        let at = self.packet(op::BRANCH_TO_SUB_LIST, 5);
        self.bits(at, 0, 32, address as u64);
        self
    }
    /// "Start Address of Generic Tile List": start at 0, end at 32.
    pub fn start_address_of_generic_tile_list(&mut self, start: u32, end: u32) -> &mut Self {
        let at = self.packet(op::START_ADDRESS_OF_GENERIC_TILE_LIST, 9);
        self.bits(at, 0, 32, start as u64);
        self.bits(at, 32, 32, end as u64);
        self
    }
    /// "Branch to Implicit Tile List": tile list set number, 8 bits.
    pub fn branch_to_implicit_tile_list(&mut self, set: u8) -> &mut Self {
        let at = self.packet(op::BRANCH_TO_IMPLICIT_TILE_LIST, 2);
        self.bits(at, 0, 8, set as u64);
        self
    }
    /// "Supertile Coordinates": column at 0, row at 8, 8 bits each.
    pub fn supertile_coordinates(&mut self, column: u8, row: u8) -> &mut Self {
        let at = self.packet(op::SUPERTILE_COORDINATES, 3);
        self.bits(at, 0, 8, column as u64);
        self.bits(at, 8, 8, row as u64);
        self
    }
    /// "Clear Tile Buffers": all render targets at bit 0, Z/stencil at 1.
    pub fn clear_tile_buffers(&mut self, render_targets: bool, z_stencil: bool) -> &mut Self {
        let at = self.packet(op::CLEAR_TILE_BUFFERS, 2);
        self.bits(at, 0, 1, render_targets as u64);
        self.bits(at, 1, 1, z_stencil as u64);
        self
    }
    /// "Store Tile Buffer General".
    pub fn store_tile_buffer_general(&mut self, s: &Store) -> &mut Self {
        let at = self.packet(op::STORE_TILE_BUFFER_GENERAL, 13);
        self.bits(at, 0, 4, s.buffer as u64); // Buffer to Store
        self.bits(at, 4, 3, s.memory_format as u64); // Memory Format
        // bit 7 Flip Y, 8-9 Dither Mode, 10-11 Decimate mode (sample 0): 0
        self.bits(at, 12, 6, s.output_format as u64); // Output Image Format
        self.bits(at, 18, 1, s.clear_after as u64); // Clear buffer being stored
        // bit 19 Channel Reverse: 0
        self.bits(at, 20, 1, s.rb_swap as u64); // R/B swap
        self.bits(at, 28, 20, s.height_in_ub_or_stride as u64); // Height in UB or Stride
        self.bits(at, 48, 16, s.height as u64); // Height
        self.bits(at, 64, 32, s.address as u64); // Address
        self
    }
    /// A store of nothing ("Buffer to Store" NONE): what the initial tile
    /// clear and a job with nothing to store emit.
    pub fn store_none(&mut self) -> &mut Self {
        let at = self.packet(op::STORE_TILE_BUFFER_GENERAL, 13);
        self.bits(at, 0, 4, buffer::NONE as u64);
        self
    }
    /// "Set InstanceID": 32 bits at 0.
    pub fn set_instance_id(&mut self, id: u32) -> &mut Self {
        let at = self.packet(op::SET_INSTANCE_ID, 5);
        self.bits(at, 0, 32, id as u64);
        self
    }
    /// "Prim List Format": primitive type, 6 bits at 0; strip/fan at 7.
    pub fn prim_list_format(&mut self, primitive: u8, strip_or_fan: bool) -> &mut Self {
        let at = self.packet(op::PRIM_LIST_FORMAT, 2);
        self.bits(at, 0, 6, primitive as u64);
        self.bits(at, 7, 1, strip_or_fan as u64);
        self
    }
    /// "Occlusion Query Counter": address, 32 bits; 0 disables.
    pub fn occlusion_query_counter(&mut self, address: u32) -> &mut Self {
        let at = self.packet(op::OCCLUSION_QUERY_COUNTER, 5);
        self.bits(at, 0, 32, address as u64);
        self
    }
    /// "Number of Layers": 8 bits, minus one.
    pub fn number_of_layers(&mut self, layers: u8) -> &mut Self {
        let at = self.packet(op::NUMBER_OF_LAYERS, 2);
        self.bits(at, 0, 8, (layers - 1) as u64);
        self
    }
    /// "Tile Binning Mode Cfg" (the 4.2 form, max_ver 42). The tile
    /// allocation memory is not in it any more: 4.2 takes that through
    /// registers (Mesa v3d_job.c: "the tile alloc/state setup moved to
    /// register writes instead of binner packets").
    pub fn tile_binning_mode_cfg(&mut self, width: u16, height: u16, render_targets: u8, max_bpp: InternalBpp, multisample: bool, double_buffer: bool) -> &mut Self {
        let at = self.packet(op::TILE_BINNING_MODE_CFG, 9);
        self.bits(at, 2, 2, job_consts::INITIAL_BLOCK_ENUM as u64); // tile allocation initial block size
        self.bits(at, 4, 2, job_consts::OVERFLOW_BLOCK_ENUM as u64); // tile allocation block size
        self.bits(at, 8, 4, (render_targets - 1) as u64); // Number of Render Targets, minus one
        self.bits(at, 12, 2, max_bpp as u64); // Maximum BPP of all render targets
        self.bits(at, 14, 1, multisample as u64);
        self.bits(at, 15, 1, double_buffer as u64);
        self.bits(at, 32, 16, (width - 1) as u64); // Width (in pixels), minus one
        self.bits(at, 48, 16, (height - 1) as u64); // Height (in pixels), minus one
        self
    }
    /// "Tile Rendering Mode Cfg (Common)", sub-id 0. Mesa: "Common config
    /// must be the first TILE_RENDERING_MODE_CFG and Z_STENCIL_CLEAR_VALUES
    /// must be last".
    pub fn tile_rendering_mode_cfg_common(&mut self, c: &CommonCfg) -> &mut Self {
        let at = self.packet(op::TILE_RENDERING_MODE_CFG, 9);
        self.bits(at, 0, 4, 0); // sub-id
        self.bits(at, 4, 4, (c.render_targets - 1) as u64); // Number of Render Targets, minus one
        self.bits(at, 8, 16, c.width as u64); // Image Width (pixels)
        self.bits(at, 24, 16, c.height as u64); // Image Height (pixels)
        self.bits(at, 40, 2, c.max_bpp as u64); // Maximum BPP of all render targets
        self.bits(at, 42, 1, c.multisample as u64);
        self.bits(at, 43, 1, c.double_buffer as u64);
        // bit 45 Early-Z Test and Update Direction: 0 (LT/LE)
        self.bits(at, 46, 1, c.early_z_disable as u64);
        self.bits(at, 47, 4, c.depth_type as u64); // Internal Depth Type
        self.bits(at, 51, 1, c.early_zs_clear as u64); // Early Depth/Stencil Clear
        self
    }
    /// "Tile Rendering Mode Cfg (Color)", sub-id 1: the four render
    /// targets' internal BPP (2 bits), type (4) and clamp (2), 8 bits each
    /// from bit 4.
    pub fn tile_rendering_mode_cfg_color(&mut self, targets: &[(InternalBpp, InternalType, Clamp)]) -> &mut Self {
        assert!(targets.len() <= 4);
        let at = self.packet(op::TILE_RENDERING_MODE_CFG, 9);
        self.bits(at, 0, 4, 1);
        for (i, (bpp, ty, clamp)) in targets.iter().enumerate() {
            let base = 4 + 8 * i as u32;
            self.bits(at, base, 2, *bpp as u64);
            self.bits(at, base + 2, 4, *ty as u64);
            self.bits(at, base + 6, 2, *clamp as u64);
        }
        self
    }
    /// "Tile Rendering Mode Cfg (ZS Clear Values)", sub-id 2: stencil at
    /// 8 (8 bits), Z as a float at 16.
    pub fn tile_rendering_mode_cfg_zs_clear(&mut self, z: f32, stencil: u8) -> &mut Self {
        let at = self.packet(op::TILE_RENDERING_MODE_CFG, 9);
        self.bits(at, 0, 4, 2);
        self.bits(at, 8, 8, stencil as u64);
        self.bits(at, 16, 32, z.to_bits() as u64);
        self
    }
    /// "Tile Rendering Mode Cfg (Clear Colors Part1)", sub-id 3: render
    /// target number at 4, the clear colour's low 32 bits at 8 and the
    /// next 24 at 40. Enough for a 32 bpp target; parts 2 and 3 carry the
    /// rest for wider ones.
    pub fn tile_rendering_mode_cfg_clear_colors_part1(&mut self, target: u8, low32: u32, next24: u32) -> &mut Self {
        let at = self.packet(op::TILE_RENDERING_MODE_CFG, 9);
        self.bits(at, 0, 4, 3);
        self.bits(at, 4, 4, target as u64);
        self.bits(at, 8, 32, low32 as u64);
        self.bits(at, 40, 24, (next24 & 0xFF_FFFF) as u64);
        self
    }
    /// "Tile List Initial Block Size": size enum at 0 (2 bits), auto
    /// chained at 2.
    pub fn tile_list_initial_block_size(&mut self, auto_chained: bool) -> &mut Self {
        let at = self.packet(op::TILE_LIST_INITIAL_BLOCK_SIZE, 2);
        self.bits(at, 0, 2, job_consts::INITIAL_BLOCK_ENUM as u64);
        self.bits(at, 2, 1, auto_chained as u64);
        self
    }
    /// "Multicore Rendering Tile List Set Base": set number at 0 (4
    /// bits), address bits 31:6 at 6 - the address goes in whole, so it
    /// must be 64-byte aligned.
    pub fn multicore_rendering_tile_list_set_base(&mut self, address: u32, set: u8) -> &mut Self {
        assert!(address & 63 == 0, "tile list base must be 64-byte aligned");
        let at = self.packet(op::MULTICORE_RENDERING_TILE_LIST_SET_BASE, 5);
        self.bits(at, 0, 4, set as u64);
        self.bits(at, 6, 26, (address >> 6) as u64);
        self
    }
    /// "Multicore Rendering Supertile Cfg".
    pub fn multicore_rendering_supertile_cfg(&mut self, c: &SupertileCfg) -> &mut Self {
        let at = self.packet(op::MULTICORE_RENDERING_SUPERTILE_CFG, 9);
        self.bits(at, 0, 8, (c.supertile_w - 1) as u64); // Supertile Width in Tiles, minus one
        self.bits(at, 8, 8, (c.supertile_h - 1) as u64); // Supertile Height in Tiles, minus one
        self.bits(at, 16, 8, c.frame_w_supertiles as u64);
        self.bits(at, 24, 8, c.frame_h_supertiles as u64);
        self.bits(at, 32, 12, c.frame_w_tiles as u64);
        self.bits(at, 44, 12, c.frame_h_tiles as u64);
        // bit 56 Multicore Enable, 60 Supertile Raster Order: 0
        self.bits(at, 61, 3, (c.bin_tile_lists - 1) as u64); // Number of Bin Tile Lists, minus one
        self
    }
    /// "Tile Coordinates": column at 0, row at 12, 12 bits each.
    pub fn tile_coordinates(&mut self, column: u16, row: u16) -> &mut Self {
        let at = self.packet(op::TILE_COORDINATES, 4);
        self.bits(at, 0, 12, column as u64);
        self.bits(at, 12, 12, row as u64);
        self
    }

    // The packets a draw needs, in the order Mesa's emit_state and draw
    // emit them. Field positions from the XML as above.

    /// "clip_window": left at 0, bottom at 16, width at 32, height at 48 (16 bits each).
    pub fn clip_window(&mut self, left: u16, bottom: u16, width: u16, height: u16) -> &mut Self {
        let at = self.packet(op::CLIP_WINDOW, 9);
        self.bits(at, 0, 16, left as u64);
        self.bits(at, 16, 16, bottom as u64);
        self.bits(at, 32, 16, width as u64);
        self.bits(at, 48, 16, height as u64);
        self
    }
    /// "Cfg Bits" (4.2): forward facing at 0, reverse facing at 1,
    /// clockwise at 2, depth-test function 14:12 (ALWAYS 7), Z updates
    /// at 15, early Z at 16/17, blend at 19. Everything else off.
    pub fn cfg_bits(&mut self, forward: bool, reverse: bool, clockwise: bool, depth_func: u8, z_updates: bool) -> &mut Self {
        self.cfg_bits_full(&CfgBits { forward, reverse, clockwise, depth_func, z_updates, early_z: false, blend: false })
    }
    /// The same packet with early Z and blending: Mesa's cube (13 Nov
    /// capture) sets early Z at 16 and its updates at 17 with its depth
    /// test (LEQUAL, 3) and writes; a blended draw sets 19. Bytes held to
    /// the captured ones in the tests.
    pub fn cfg_bits_full(&mut self, c: &CfgBits) -> &mut Self {
        let at = self.packet(op::CFG_BITS, 4);
        self.bits(at, 0, 1, c.forward as u64);
        self.bits(at, 1, 1, c.reverse as u64);
        self.bits(at, 2, 1, c.clockwise as u64);
        self.bits(at, 12, 3, c.depth_func as u64);
        self.bits(at, 15, 1, c.z_updates as u64);
        self.bits(at, 16, 1, c.early_z as u64);
        self.bits(at, 17, 1, (c.early_z && c.z_updates) as u64);
        self.bits(at, 19, 1, c.blend as u64);
        self
    }
    /// "Blend Cfg" (4.2, opcode 84, seen in the 13 Nov captures): alpha
    /// mode, source and destination factors, then colour's, four bits
    /// each from bit 0, then the render-target mask. Factors are GL's
    /// order - ZERO 0, ONE 1, SRC_COLOR 2, its inverse 3, DST_COLOR 4, 5,
    /// SRC_ALPHA 6, 7, DST_ALPHA 8, 9 - every one seen decoded beside its
    /// bytes; the mode 0 is ADD.
    pub fn blend_cfg(&mut self, src: u8, dst: u8, targets: u8) -> &mut Self {
        let at = self.packet(op::BLEND_CFG, 5);
        self.bits(at, 4, 4, src as u64);
        self.bits(at, 8, 4, dst as u64);
        self.bits(at, 16, 4, src as u64);
        self.bits(at, 20, 4, dst as u64);
        self.bits(at, 24, 4, targets as u64);
        self
    }
    /// "Index Buffer Setup" (opcode 44): the buffer's address and size,
    /// 32 bits each - the indexed draw's source on 4.2.
    pub fn index_buffer_setup(&mut self, address: u32, size: u32) -> &mut Self {
        let at = self.packet(op::INDEX_BUFFER_SETUP, 9);
        self.bits(at, 0, 32, address as u64);
        self.bits(at, 32, 32, size as u64);
        self
    }
    /// "Indexed Prim List" (opcode 32): mode at 0, index type at 6 (1 for
    /// 16-bit), length at 8, the first index's byte offset into the
    /// buffer at 40 (seen as 4 when the draw skipped two indices).
    pub fn indexed_prim_list(&mut self, mode: u8, length: u32, offset_bytes: u32) -> &mut Self {
        let at = self.packet(op::INDEXED_PRIM_LIST, 10);
        self.bits(at, 0, 6, mode as u64);
        self.bits(at, 6, 2, 1);
        self.bits(at, 8, 31, length as u64);
        self.bits(at, 40, 32, offset_bytes as u64);
        self
    }
    pub fn point_size(&mut self, size: f32) -> &mut Self {
        let at = self.packet(op::POINT_SIZE, 5);
        self.bits(at, 0, 32, size.to_bits() as u64);
        self
    }
    pub fn line_width(&mut self, width: f32) -> &mut Self {
        let at = self.packet(op::LINE_WIDTH, 5);
        self.bits(at, 0, 32, width.to_bits() as u64);
        self
    }
    /// "Clipper XY Scaling" (4.2): half width and half height of the
    /// viewport in 1/256ths of a pixel, floats.
    pub fn clipper_xy_scaling(&mut self, half_width_256: f32, half_height_256: f32) -> &mut Self {
        let at = self.packet(op::CLIPPER_XY_SCALING, 9);
        self.bits(at, 0, 32, half_width_256.to_bits() as u64);
        self.bits(at, 32, 32, half_height_256.to_bits() as u64);
        self
    }
    /// "Clipper Z Scale and Offset": scale at 0, offset at 32, floats.
    pub fn clipper_z_scale_and_offset(&mut self, scale: f32, offset: f32) -> &mut Self {
        let at = self.packet(op::CLIPPER_Z_SCALE_AND_OFFSET, 9);
        self.bits(at, 0, 32, scale.to_bits() as u64);
        self.bits(at, 32, 32, offset.to_bits() as u64);
        self
    }
    /// "Clipper Z min/max clipping planes": min at 0, max at 32.
    pub fn clipper_z_min_max(&mut self, min: f32, max: f32) -> &mut Self {
        let at = self.packet(op::CLIPPER_Z_MIN_MAX, 9);
        self.bits(at, 0, 32, min.to_bits() as u64);
        self.bits(at, 32, 32, max.to_bits() as u64);
        self
    }
    /// "Viewport Offset": fine X (u14.8, 22 bits) at 0, coarse X (10
    /// bits, signed) at 22, fine Y at 32, coarse Y at 54. The centre of
    /// the viewport in pixels; coarse is in 64-pixel blocks and stays 0
    /// for a viewport inside the frame.
    pub fn viewport_offset(&mut self, centre_x: f32, centre_y: f32) -> &mut Self {
        let at = self.packet(op::VIEWPORT_OFFSET, 9);
        self.bits(at, 0, 22, (centre_x * 256.0) as u64);
        self.bits(at, 32, 22, (centre_y * 256.0) as u64);
        self
    }
    /// "Blend Enables": a mask of render targets, 8 bits.
    pub fn blend_enables(&mut self, mask: u8) -> &mut Self {
        let at = self.packet(op::BLEND_ENABLES, 2);
        self.bits(at, 0, 8, mask as u64);
        self
    }
    /// "Color Write Masks": 4 bits per render target of channels NOT written.
    pub fn color_write_masks(&mut self, mask: u32) -> &mut Self {
        let at = self.packet(op::COLOR_WRITE_MASKS, 5);
        self.bits(at, 0, 32, mask as u64);
        self
    }
    pub fn zero_all_flat_shade_flags(&mut self) -> &mut Self {
        self.simple(op::ZERO_ALL_FLAT_SHADE_FLAGS)
    }
    pub fn zero_all_non_perspective_flags(&mut self) -> &mut Self {
        self.simple(op::ZERO_ALL_NON_PERSPECTIVE_FLAGS)
    }
    pub fn zero_all_centroid_flags(&mut self) -> &mut Self {
        self.simple(op::ZERO_ALL_CENTROID_FLAGS)
    }
    /// "Sample State": mask (4 bits) at 0, coverage as an f187 (the top
    /// half of an f32) at 16.
    pub fn sample_state(&mut self, mask: u8, coverage: f32) -> &mut Self {
        let at = self.packet(op::SAMPLE_STATE, 5);
        self.bits(at, 0, 4, mask as u64);
        self.bits(at, 16, 16, (coverage.to_bits() >> 16) as u64);
        self
    }
    /// "VCM Cache Size": 16-vertex batches for binning at 0 and rendering at 4, 4 bits each.
    pub fn vcm_cache_size(&mut self, binning: u8, rendering: u8) -> &mut Self {
        let at = self.packet(op::VCM_CACHE_SIZE, 2);
        self.bits(at, 0, 4, binning as u64);
        self.bits(at, 4, 4, rendering as u64);
        self
    }
    /// "GL Shader State": the record's address (32-byte aligned, bits
    /// 31:5) with the attribute array count in the low 5 bits.
    pub fn gl_shader_state(&mut self, record: u32, attribute_arrays: u8) -> &mut Self {
        assert!(record & 31 == 0, "a shader record must be 32-byte aligned");
        let at = self.packet(op::GL_SHADER_STATE, 5);
        self.bits(at, 0, 5, attribute_arrays as u64);
        self.bits(at, 5, 27, (record >> 5) as u64);
        self
    }
    /// "Vertex Array Prims": mode at 0 (8 bits), length at 8, first vertex at 40.
    pub fn vertex_array_prims(&mut self, mode: u8, length: u32, first: u32) -> &mut Self {
        let at = self.packet(op::VERTEX_ARRAY_PRIMS, 10);
        self.bits(at, 0, 8, mode as u64);
        self.bits(at, 8, 32, length as u64);
        self.bits(at, 40, 32, first as u64);
        self
    }
}

/// The "GL Shader State Record" (4.2, 36 bytes) and the attribute
/// records that follow it (16 bytes each), as structs rather than
/// packets: no opcode, fields from bit 0. Only what the triangle sets.
#[derive(Clone, Copy, Debug)]
pub struct ShaderRecord {
    pub fs_code: u32,
    pub fs_uniforms: u32,
    pub vs_code: u32,
    pub vs_uniforms: u32,
    pub cs_code: u32,
    pub cs_uniforms: u32,
    pub default_attributes: u32,
    pub fs_varyings: u8,
    /// Output VPM segment sizes (in 8-word sectors) of the coordinate
    /// and vertex shaders; their input segment size is 1 when the
    /// shaders do not keep separate input and output blocks.
    pub cs_output_segments: u8,
    pub vs_output_segments: u8,
    /// "4-way threadable" for the fragment shader and for the two
    /// vertex-side shaders (Mesa sets it for programs compiled at four
    /// threads; a register file of 16 per thread, which these use).
    pub fs_4way: bool,
    pub vs_4way: bool,
    /// "Start in final thread section" for the coordinate and vertex
    /// shaders: set when their only thread switch is the program's end,
    /// as Mesa sets it for ours (13 Nov capture). The fragment shader's
    /// stays clear: it takes its last switch itself before the TLB.
    pub vs_final: bool,
    /// "Fragment shader uses real pixel centre W in addition to centroid
    /// W2" (bit 12): set by Mesa whenever its fragment shader
    /// interpolates varyings (reads W from rf0), clear for the triangle's.
    pub fs_uses_w: bool,
}

impl ShaderRecord {
    pub const BYTES: usize = 36;

    // `1 - 1` spells out a "minus one" field encoding; keep it readable.
    #[allow(clippy::eq_op)]
    pub fn pack(&self) -> [u8; Self::BYTES] {
        let mut l = [0u8; Self::BYTES];
        let b = |l: &mut [u8; Self::BYTES], start: u32, size: u32, v: u64| put_bits(l, start, size, v);
        b(&mut l, 1, 1, 1); // Enable clipping
        b(&mut l, 12, 1, self.fs_uses_w as u64);
        // Early-Z test left on, the scoreboard left on, as Mesa has them
        // for a plain colour-writing fragment shader.
        b(&mut l, 18, 1, 1); // Disable implicit point/line varyings
        b(&mut l, 24, 8, self.fs_varyings as u64);
        b(&mut l, 32, 4, self.cs_output_segments as u64); // Coordinate Shader output VPM segment size
        b(&mut l, 36, 4, 0); // Min Coord Shader output segments in addition to VCM cache size (Ve)
        b(&mut l, 40, 4, 1); // Coordinate Shader input VPM segment size
        b(&mut l, 44, 4, 1 - 1); // Min Coord Shader input segments required in play (As), minus one
        b(&mut l, 48, 4, self.vs_output_segments as u64);
        b(&mut l, 52, 4, 0);
        // The input segment as large as the output: input and output share
        // the block, and our vertex shaders read at most what they write.
        b(&mut l, 56, 4, self.vs_output_segments.max(1) as u64);
        b(&mut l, 60, 4, 1 - 1);
        b(&mut l, 64, 32, self.default_attributes as u64);
        // Each program: 4-way threadable or not (2-way, Mesa's floor on
        // 4.2; Mesa sets 4-way for all three of this draw's), "start in
        // final thread section" for the vertex-side two as Mesa sets it
        // (an earlier comment here had Mesa clearing it for every program:
        // the capture of 13 Nov shows otherwise), and NaNs propagated.
        b(&mut l, 96, 1, self.fs_4way as u64);
        b(&mut l, 98, 1, 1); // Fragment Shader Propagate NaNs
        b(&mut l, 99, 29, (self.fs_code >> 3) as u64);
        b(&mut l, 128, 32, self.fs_uniforms as u64);
        b(&mut l, 160, 1, self.vs_4way as u64);
        b(&mut l, 161, 1, self.vs_final as u64);
        b(&mut l, 162, 1, 1);
        b(&mut l, 163, 29, (self.vs_code >> 3) as u64);
        b(&mut l, 192, 32, self.vs_uniforms as u64);
        b(&mut l, 224, 1, self.vs_4way as u64);
        b(&mut l, 225, 1, self.vs_final as u64);
        b(&mut l, 226, 1, 1);
        b(&mut l, 227, 29, (self.cs_code >> 3) as u64);
        b(&mut l, 256, 32, self.cs_uniforms as u64);
        l
    }
}

/// "GL Shader State Attribute Record": one vertex attribute array.
#[derive(Clone, Copy, Debug)]
pub struct AttributeRecord {
    pub address: u32,
    /// Components, 1-4 (4 is encoded as 0 in the two-bit field).
    pub vec_size: u8,
    /// "Attribute float" is 2.
    pub type_: u8,
    pub cs_values: u8,
    pub vs_values: u8,
    pub stride: u32,
    pub max_index: u32,
    /// Integers read as 0..1 (bit 38): a colour of four bytes.
    pub normalized: bool,
}

impl AttributeRecord {
    pub const BYTES: usize = 16;
    pub const TYPE_FLOAT: u8 = 2;
    /// "Attribute byte" (13 Nov capture: a GL_UNSIGNED_BYTE colour read
    /// as type 4 with the normalised bit 38 set).
    pub const TYPE_BYTE: u8 = 4;

    pub fn pack(&self) -> [u8; Self::BYTES] {
        let mut l = [0u8; Self::BYTES];
        put_bits(&mut l, 0, 32, self.address as u64);
        put_bits(&mut l, 32, 2, (self.vec_size & 3) as u64);
        put_bits(&mut l, 34, 3, self.type_ as u64);
        put_bits(&mut l, 38, 1, self.normalized as u64);
        put_bits(&mut l, 40, 4, self.cs_values as u64);
        put_bits(&mut l, 44, 4, self.vs_values as u64);
        put_bits(&mut l, 64, 32, self.stride as u64);
        put_bits(&mut l, 96, 32, self.max_index as u64);
        l
    }
}

/// Mesa's tile allocation block sizes (v3d_limits.h): the initial block
/// 128 bytes, overflow blocks 64, encoded as the packet's enum (size >> 7).
pub mod job_consts {
    pub const INITIAL_BLOCK_SIZE: u32 = 128;
    pub const OVERFLOW_BLOCK_SIZE: u32 = 64;
    pub const INITIAL_BLOCK_ENUM: u8 = (INITIAL_BLOCK_SIZE >> 7) as u8;
    pub const OVERFLOW_BLOCK_ENUM: u8 = (OVERFLOW_BLOCK_SIZE >> 7) as u8;
}

/// The byte length of a packet by opcode, for walking a list - the same
/// table the encoders use, kept here so a test can check every packet
/// it emits is the length the XML gives it. None for an opcode this
/// crate does not encode.
pub fn packet_len(code: u8) -> Option<usize> {
    Some(match code {
        op::HALT | op::NOP | op::FLUSH | op::START_TILE_BINNING | op::END_OF_RENDERING | op::RETURN_FROM_SUB_LIST | op::FLUSH_VCD_CACHE | op::END_OF_LOADS | op::END_OF_TILE_MARKER | op::TILE_COORDINATES_IMPLICIT => 1,
        op::ZERO_ALL_CENTROID_FLAGS | op::ZERO_ALL_FLAT_SHADE_FLAGS | op::ZERO_ALL_NON_PERSPECTIVE_FLAGS => 1,
        op::BLEND_CFG => 5,
        op::INDEX_BUFFER_SETUP => 9,
        op::INDEXED_PRIM_LIST => 10,
        op::BRANCH_TO_IMPLICIT_TILE_LIST | op::CLEAR_TILE_BUFFERS | op::PRIM_LIST_FORMAT | op::NUMBER_OF_LAYERS | op::TILE_LIST_INITIAL_BLOCK_SIZE | op::VCM_CACHE_SIZE | op::BLEND_ENABLES => 2,
        op::SUPERTILE_COORDINATES => 3,
        op::TILE_COORDINATES | op::CFG_BITS => 4,
        op::BRANCH | op::BRANCH_TO_SUB_LIST | op::SET_INSTANCE_ID | op::OCCLUSION_QUERY_COUNTER | op::MULTICORE_RENDERING_TILE_LIST_SET_BASE | op::GL_SHADER_STATE | op::COLOR_WRITE_MASKS | op::SAMPLE_STATE | op::POINT_SIZE | op::LINE_WIDTH => 5,
        op::START_ADDRESS_OF_GENERIC_TILE_LIST | op::TILE_BINNING_MODE_CFG | op::TILE_RENDERING_MODE_CFG | op::MULTICORE_RENDERING_SUPERTILE_CFG | op::CLIP_WINDOW | op::VIEWPORT_OFFSET | op::CLIPPER_Z_MIN_MAX | op::CLIPPER_XY_SCALING | op::CLIPPER_Z_SCALE_AND_OFFSET => 9,
        op::VERTEX_ARRAY_PRIMS => 10,
        op::STORE_TILE_BUFFER_GENERAL => 13,
        _ => return None,
    })
}

/// Walk a list: the opcode of each packet in order, or the offset of the
/// first byte that is not a packet this crate knows.
#[cfg(test)]
pub fn opcodes(bytes: &[u8]) -> Result<Vec<u8>, usize> {
    let mut out = Vec::new();
    let mut i = 0;
    while i < bytes.len() {
        let code = bytes[i];
        let len = packet_len(code).ok_or(i)?;
        if i + len > bytes.len() {
            return Err(i);
        }
        out.push(code);
        i += len;
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bits_pack_little_endian_across_byte_edges() {
        let mut l = ControlList::new();
        let at = l.packet(op::NOP, 9);
        l.bits(at, 4, 12, 0xABC);
        // 0xABC at bit 4: low nibble C into byte 0's high nibble, 0xAB into byte 1.
        assert_eq!(&l.bytes[at..at + 2], &[0xC0, 0xAB]);
        l.bits(at, 60, 4, 0xF);
        assert_eq!(l.bytes[at + 7], 0xF0);
    }

    #[test]
    #[should_panic]
    fn bits_refuse_a_value_wider_than_its_field() {
        let mut l = ControlList::new();
        let at = l.packet(op::NOP, 2);
        l.bits(at, 0, 4, 0x10);
    }

    #[test]
    fn store_general_lays_out_as_the_xml() {
        let mut l = ControlList::new();
        l.store_tile_buffer_general(&Store {
            buffer: buffer::RENDER_TARGET_0,
            memory_format: MemoryFormat::Raster,
            output_format: OutputFormat::Rgba8,
            height_in_ub_or_stride: 7680,
            height: 0,
            rb_swap: true,
            clear_after: false,
            address: 0x3E89_0000,
        });
        assert_eq!(l.len(), 13);
        assert_eq!(l.bytes[0], op::STORE_TILE_BUFFER_GENERAL);
        let f = &l.bytes[1..];
        let word = |at: usize| u32::from_le_bytes([f[at], f[at + 1], f[at + 2], f[at + 3]]);
        // Buffer 0, raster 0, rgba8 (27) at bit 12, R/B swap at 20.
        assert_eq!(word(0) & 0xFFF, 0);
        assert_eq!((word(0) >> 12) & 0x3F, 27);
        assert_eq!((word(0) >> 20) & 1, 1);
        assert_eq!((word(0) >> 18) & 1, 0);
        // Stride: 20 bits at 28, so bits 28-31 of word 0 and 32-47 of word 1.
        let stride = (word(0) >> 28) | ((word(4) & 0xFFFF) << 4);
        assert_eq!(stride, 7680);
        assert_eq!(word(4) >> 16, 0); // Height
        assert_eq!(word(8), 0x3E89_0000); // Address at 64
    }

    #[test]
    fn tile_list_set_base_carries_the_whole_aligned_address() {
        let mut l = ControlList::new();
        l.multicore_rendering_tile_list_set_base(0x0100_0040, 0);
        let f = &l.bytes[1..];
        assert_eq!(u32::from_le_bytes([f[0], f[1], f[2], f[3]]), 0x0100_0040);
    }

    #[test]
    fn rendering_config_common_and_colour() {
        let mut l = ControlList::new();
        l.tile_rendering_mode_cfg_common(&CommonCfg {
            width: 1920,
            height: 1080,
            render_targets: 1,
            max_bpp: InternalBpp::Bpp32,
            multisample: false,
            double_buffer: false,
            early_z_disable: true,
            early_zs_clear: false,
            depth_type: DepthType::Depth32f,
        });
        let f = &l.bytes[1..];
        assert_eq!(f[0] & 0xF, 0); // sub-id
        assert_eq!(f[0] >> 4, 0); // one render target, minus one
        assert_eq!(u16::from_le_bytes([f[1], f[2]]), 1920);
        assert_eq!(u16::from_le_bytes([f[3], f[4]]), 1080);
        assert_eq!(f[5] & 0x3, 0); // bpp 32 at bit 40
        assert_eq!((f[5] >> 6) & 1, 1); // early-Z disable at 46
        l.tile_rendering_mode_cfg_color(&[(InternalBpp::Bpp32, InternalType::Norm8, Clamp::None)]);
        let f = &l.bytes[10..];
        assert_eq!(f[0] & 0xF, 1);
        assert_eq!((f[0] >> 4) & 3, 0); // bpp 32 in bits 4-5
        assert_eq!((f[0] >> 6) | ((f[1] & 3) << 2), 2); // type 8 (=2) in bits 6-9
        assert_eq!((f[1] >> 2) & 3, 0); // clamp none in 10-11
        assert_eq!(&f[2..], &[0; 6]); // targets 1-3 absent
    }

    #[test]
    fn minus_one_fields_and_lengths() {
        let mut l = ControlList::new();
        l.number_of_layers(1).tile_list_initial_block_size(true).supertile_coordinates(3, 4).tile_coordinates(29, 16).clear_tile_buffers(true, false);
        assert_eq!(opcodes(&l.bytes).unwrap(), [op::NUMBER_OF_LAYERS, op::TILE_LIST_INITIAL_BLOCK_SIZE, op::SUPERTILE_COORDINATES, op::TILE_COORDINATES, op::CLEAR_TILE_BUFFERS]);
        assert_eq!(l.bytes[1], 0); // one layer, minus one
        assert_eq!(l.bytes[3], 0b101); // initial block 128 (enum 1), auto chained
        assert_eq!(&l.bytes[5..7], &[3, 4]);
        // Tile coordinates 29, 16: 12-bit fields.
        assert_eq!(u32::from_le_bytes([l.bytes[8], l.bytes[9], l.bytes[10], 0]), 29 | (16 << 12));
        assert_eq!(l.bytes[12], 1);
    }

    #[test]
    fn binning_config_encodes_sizes_minus_one() {
        let mut l = ControlList::new();
        l.tile_binning_mode_cfg(1920, 1080, 1, InternalBpp::Bpp32, false, false);
        let f = &l.bytes[1..];
        assert_eq!(f[0], (job_consts::INITIAL_BLOCK_ENUM << 2) | (job_consts::OVERFLOW_BLOCK_ENUM << 4));
        assert_eq!(f[1], 0); // one render target, bpp 32
        assert_eq!(u16::from_le_bytes([f[4], f[5]]), 1919);
        assert_eq!(u16::from_le_bytes([f[6], f[7]]), 1079);
    }

    #[test]
    #[allow(clippy::identity_op)] // `(0 << n)` terms document the fields left clear.
    fn draw_packets_and_records_lay_out_as_the_xml() {
        let mut l = ControlList::new();
        l.gl_shader_state(0x0100_0040, 1).vertex_array_prims(4, 3, 0).viewport_offset(912.0, 492.0).sample_state(0xF, 1.0).cfg_bits(true, true, false, 7, false);
        assert_eq!(opcodes(&l.bytes).unwrap(), [op::GL_SHADER_STATE, op::VERTEX_ARRAY_PRIMS, op::VIEWPORT_OFFSET, op::SAMPLE_STATE, op::CFG_BITS]);
        let w = |at: usize| u32::from_le_bytes([l.bytes[at], l.bytes[at + 1], l.bytes[at + 2], l.bytes[at + 3]]);
        assert_eq!(w(1), 0x0100_0040 | 1);
        assert_eq!(l.bytes[6], 4);
        assert_eq!(w(7), 3);
        assert_eq!(w(11), 0);
        assert_eq!(w(16) & 0x3F_FFFF, 912 * 256);
        assert_eq!(w(20) & 0x3F_FFFF, 492 * 256);
        assert_eq!(w(25), 0x3F80_000F);
        assert_eq!(u32::from_le_bytes([l.bytes[30], l.bytes[31], l.bytes[32], 0]), 0b11 | (7 << 12));
        let r = ShaderRecord { fs_code: 0x1000, fs_uniforms: 0x2000, vs_code: 0x3000, vs_uniforms: 0x4000, cs_code: 0x5000, cs_uniforms: 0x6000, default_attributes: 0x7000, fs_varyings: 0, cs_output_segments: 1, vs_output_segments: 1, fs_4way: false, vs_4way: false, vs_final: false, fs_uses_w: false }.pack();
        let rw = |at: usize| u32::from_le_bytes(r[at..at + 4].try_into().unwrap());
        assert_eq!(rw(8), 0x7000);
        assert_eq!(rw(12), 0x1000 | 0b100); // fs code with the propagate-NaNs bit 2
        assert_eq!(rw(16), 0x2000);
        assert_eq!(rw(20), 0x3000 | 0b100);
        assert_eq!(rw(28), 0x5000 | 0b100);
        assert_eq!(rw(32), 0x6000);
        assert_eq!(r[4], 1 | (0 << 4)); // cs output segments 1, Ve 0
        assert_eq!(r[5], 1 | (0 << 4)); // cs input segments 1, As - 1 = 0
        let a = AttributeRecord { address: 0x8000, vec_size: 4, type_: AttributeRecord::TYPE_FLOAT, cs_values: 4, vs_values: 4, stride: 16, max_index: 0xFF_FFFF, normalized: false }.pack();
        let aw = |at: usize| u32::from_le_bytes(a[at..at + 4].try_into().unwrap());
        assert_eq!(aw(0), 0x8000);
        assert_eq!(aw(4), (2 << 2) | (4 << 8) | (4 << 12));
        assert_eq!(aw(8), 16);
        assert_eq!(aw(12), 0xFF_FFFF);
    }

    /// Packets as Mesa's submissions held them (13 Nov captures; the
    /// raw bytes from tri's dump, the field values from V3D_DEBUG=cl).
    #[test]
    fn draw_packets_match_the_bytes_mesa_sent() {
        let mut l = ControlList::new();
        // The cube: forward faces only, LEQUAL, Z writes, early Z.
        l.cfg_bits_full(&CfgBits { forward: true, reverse: false, clockwise: false, depth_func: 3, z_updates: true, early_z: true, blend: false });
        assert_eq!(l.bytes, [0x60, 0x01, 0xb0, 0x03]);
        // A blended quad, both faces, no depth test.
        let mut l = ControlList::new();
        l.cfg_bits_full(&CfgBits { forward: true, reverse: true, clockwise: false, depth_func: 7, z_updates: false, early_z: false, blend: true });
        assert_eq!(l.bytes, [0x60, 0x03, 0x70, 0x08]);
        let mut l = ControlList::new();
        l.blend_cfg(6, 7, 15).blend_cfg(1, 1, 15);
        assert_eq!(l.bytes, [0x54, 0x60, 0x07, 0x76, 0x0f, 0x54, 0x10, 0x01, 0x11, 0x0f]);
        let mut l = ControlList::new();
        l.index_buffer_setup(0xf000, 4096).indexed_prim_list(PRIM_TRIANGLES, 36, 0).indexed_prim_list(PRIM_TRIANGLES, 6, 4);
        assert_eq!(l.bytes, [0x2c, 0x00, 0xf0, 0, 0, 0x00, 0x10, 0, 0, 0x20, 0x44, 0x24, 0, 0, 0, 0, 0, 0, 0, 0x20, 0x44, 0x06, 0, 0, 0, 0x04, 0, 0, 0]);
        assert_eq!(opcodes(&l.bytes).unwrap(), [op::INDEX_BUFFER_SETUP, op::INDEXED_PRIM_LIST, op::INDEXED_PRIM_LIST]);
        // The cube's shader record's first eight bytes: clipping, the
        // real-W bit, no implicit varyings, four varyings, segments.
        let r = ShaderRecord { fs_code: 0, fs_uniforms: 0, vs_code: 0, vs_uniforms: 0, cs_code: 0, cs_uniforms: 0, default_attributes: 0, fs_varyings: 4, cs_output_segments: 1, vs_output_segments: 1, fs_4way: true, vs_4way: true, vs_final: true, fs_uses_w: true }.pack();
        assert_eq!(r[..8], [0x02, 0x10, 0x04, 0x04, 0x01, 0x01, 0x01, 0x01]);
        // A colour of four normalised bytes, stride 20.
        let a = AttributeRecord { address: 0x21010, vec_size: 4, type_: AttributeRecord::TYPE_BYTE, cs_values: 0, vs_values: 4, stride: 20, max_index: 0xFF_FFFF, normalized: true }.pack();
        assert_eq!(a, [0x10, 0x10, 0x02, 0x00, 0x50, 0x40, 0, 0, 0x14, 0, 0, 0, 0xff, 0xff, 0xff, 0x00]);
    }

    #[test]
    fn opcode_walk_stops_at_an_unknown_packet() {
        let mut l = ControlList::new();
        l.nop().halt();
        l.bytes.push(200);
        assert_eq!(opcodes(&l.bytes), Err(2));
        let mut short = ControlList::new();
        short.branch(1);
        short.bytes.truncate(3);
        assert_eq!(opcodes(&short.bytes), Err(0));
    }
}
