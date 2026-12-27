//! Reader for a radio's 3D asset (`IHVMDL01`, notes/radio-asset.md): textures, materials,
//! nodes (the static body, one per control, the LCD), draw batches, vertices and indices.
//!
//! Zero-copy and `no_std`: `Model::parse` validates every count, offset and index once, up
//! front, against the file's own length, and after that every accessor is plain slicing that
//! cannot fail. A file is either wholly usable or refused, so the renderer never discovers a bad
//! batch in the middle of a frame. The writer is tools/asset/pack_radio.py.
//!
//! Radio-agnostic: nothing here knows the IC-7300. What a node *is* to the radio (which fpctl
//! control, how far it turns) is the radio crate's generated table (radios/<radio>/src/model.rs).

#![cfg_attr(not(test), no_std)]

pub mod panel;
pub mod leds;

pub const MAGIC: &[u8; 8] = b"IHVMDL01";
pub const VERSION: u32 = 1;
pub const HEADER: usize = 128;
/// "No texture" in a material.
pub const NONE: u32 = u32::MAX;

pub const TEX_RECORD: usize = 32;
pub const MAT_RECORD: usize = 80;
pub const NODE_RECORD: usize = 64;
pub const BATCH_RECORD: usize = 20;
pub const VERTEX: usize = 20;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    Header,
    Checksum,
    Section,
    Texture,
    Material,
    Node,
    Batch,
}

/// FNV-1a, 64-bit: the same as the sibling kernel's `v3d::pack::hash`. It catches a torn or truncated
/// transfer, not tampering.
pub fn fnv64(bytes: &[u8]) -> u64 {
    bytes.iter().fold(0xcbf2_9ce4_8422_2325, |h, &b| (h ^ b as u64).wrapping_mul(0x0100_0000_01b3))
}

fn u32_at(b: &[u8], at: usize) -> u32 {
    u32::from_le_bytes(b[at..at + 4].try_into().unwrap())
}
fn f32_at(b: &[u8], at: usize) -> f32 {
    f32::from_le_bytes(b[at..at + 4].try_into().unwrap())
}
fn f32x3(b: &[u8], at: usize) -> [f32; 3] {
    [f32_at(b, at), f32_at(b, at + 4), f32_at(b, at + 8)]
}
fn name(b: &[u8]) -> &str {
    let end = b.iter().position(|&c| c == 0).unwrap_or(b.len());
    core::str::from_utf8(&b[..end]).unwrap_or("?")
}

/// Texel formats. Only RGB565 so far: V3D's TMU type 4, raster order in the file, top row
/// first; the renderer tiles it at upload.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Format {
    Rgb565,
}

#[derive(Clone, Copy, Debug)]
pub struct Texture<'a> {
    pub format: Format,
    pub width: u32,
    pub height: u32,
    /// Level 0 first, each level half the last (at least 1), down to 1x1.
    pub levels: u32,
    pub data: &'a [u8],
}

impl<'a> Texture<'a> {
    /// Level `n`'s width, height and texels.
    pub fn level(&self, n: u32) -> (u32, u32, &'a [u8]) {
        let mut at = 0;
        for l in 0..n {
            at += level_bytes(self.width, self.height, l);
        }
        let (w, h) = ((self.width >> n).max(1), (self.height >> n).max(1));
        (w, h, &self.data[at..at + level_bytes(self.width, self.height, n)])
    }
}

fn level_bytes(w: u32, h: u32, l: u32) -> usize {
    ((w >> l).max(1) * (h >> l).max(1) * 2) as usize
}

pub mod mat {
    /// The material samples `texture` (colour = base * texel).
    pub const TEXTURED: u32 = 1;
    /// The LCD: the renderer feeds it the live framebuffer; it is emissive, not lit.
    pub const SCREEN: u32 = 2;
    pub const EMISSIVE: u32 = 4;
}

#[derive(Clone, Copy, Debug)]
pub struct Material<'a> {
    pub name: &'a str,
    pub flags: u32,
    /// Index into the textures, or `NONE`.
    pub texture: u32,
    /// sRGB-encoded RGBA factor; multiplies the texel when textured.
    pub base: [f32; 4],
    pub emission: [f32; 3],
    pub roughness: f32,
    pub metallic: f32,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum NodeKind {
    Static,
    /// Pushes along `-axis` by `travel`.
    Key,
    /// Turns about `axis` through `pivot`; may also push by `travel`.
    Knob,
    Screen,
}

#[derive(Clone, Copy, Debug)]
pub struct Node<'a> {
    pub name: &'a str,
    pub kind: NodeKind,
    pub first_batch: u32,
    pub batches: u32,
    pub pivot: [f32; 3],
    pub axis: [f32; 3],
    /// Metres.
    pub travel: f32,
}

/// One draw: `index_count` u16 indices from `first_index`, relative to `first_vertex`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Batch {
    pub material: u32,
    pub first_index: u32,
    pub index_count: u32,
    pub first_vertex: u32,
    pub vertex_count: u32,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Vertex {
    pub position: [f32; 3],
    /// Unit normal times 127.
    pub normal: [i8; 3],
    /// 0..65535 = 0..1; v = 0 is the image's top row.
    pub uv: [u16; 2],
}

#[derive(Clone, Copy, Debug)]
pub struct Model<'a> {
    bytes: &'a [u8],
    sections: [(usize, usize); 7],
    pub bounds: ([f32; 3], [f32; 3]),
}

const S_TEX: usize = 0;
const S_MAT: usize = 1;
const S_NODE: usize = 2;
const S_BATCH: usize = 3;
const S_VERT: usize = 4;
const S_IDX: usize = 5;
const S_TEXEL: usize = 6;

impl<'a> Model<'a> {
    pub fn parse(bytes: &'a [u8]) -> Result<Self, Error> {
        if bytes.len() < HEADER || &bytes[..8] != MAGIC || u32_at(bytes, 8) != VERSION
            || u32_at(bytes, 12) as usize != HEADER || u32_at(bytes, 16) as usize != bytes.len()
            || u32_at(bytes, 20) != 0
        {
            return Err(Error::Header);
        }
        if fnv64(&bytes[..120]) != u64::from_le_bytes(bytes[120..128].try_into().unwrap())
            || fnv64(&bytes[HEADER..]) != u64::from_le_bytes(bytes[24..32].try_into().unwrap())
        {
            return Err(Error::Checksum);
        }
        let size = [TEX_RECORD, MAT_RECORD, NODE_RECORD, BATCH_RECORD, VERTEX, 2, 1];
        let mut sections = [(0, 0); 7];
        for (i, s) in sections.iter_mut().enumerate() {
            let (off, count) = (u32_at(bytes, 32 + 8 * i) as usize, u32_at(bytes, 36 + 8 * i) as usize);
            let end = count.checked_mul(size[i]).and_then(|n| n.checked_add(off)).ok_or(Error::Section)?;
            if off < HEADER || end > bytes.len() || off % 4 != 0 {
                return Err(Error::Section);
            }
            *s = (off, count);
        }
        let b = |at| f32_at(bytes, at);
        let m = Model { bytes, sections, bounds: ([b(96), b(100), b(104)], [b(108), b(112), b(116)]) };
        m.validate()?;
        Ok(m)
    }

    fn validate(&self) -> Result<(), Error> {
        let (texel_off, texel_len) = self.sections[S_TEXEL];
        for i in 0..self.textures() {
            let r = self.record(S_TEX, TEX_RECORD, i);
            let (fmt, w, h, levels) = (u32_at(r, 0), u32_at(r, 4), u32_at(r, 8), u32_at(r, 12));
            let (off, len) = (u32_at(r, 16) as usize, u32_at(r, 20) as usize);
            let ok = fmt == 1 && w.is_power_of_two() && h.is_power_of_two() && w <= 2048 && h <= 2048
                && levels == 32 - w.max(h).leading_zeros()
                && len == (0..levels).map(|l| level_bytes(w, h, l)).sum::<usize>()
                && off >= texel_off && off + len <= texel_off + texel_len;
            if !ok {
                return Err(Error::Texture);
            }
        }
        for i in 0..self.materials() {
            let t = self.material(i).texture;
            let textured = self.material(i).flags & mat::TEXTURED != 0;
            if textured != (t != NONE) || (t != NONE && t as usize >= self.textures()) {
                return Err(Error::Material);
            }
        }
        let (nb, nv, ni) = (self.sections[S_BATCH].1, self.sections[S_VERT].1, self.sections[S_IDX].1);
        for i in 0..nb {
            let b = self.batch(i);
            let ok = (b.material as usize) < self.materials()
                && b.index_count.is_multiple_of(3)
                && (b.first_index as usize).checked_add(b.index_count as usize).is_some_and(|e| e <= ni)
                && (b.first_vertex as usize).checked_add(b.vertex_count as usize).is_some_and(|e| e <= nv)
                && b.vertex_count <= 65536
                && self.indices(&b).all(|x| (x as u32) < b.vertex_count);
            if !ok {
                return Err(Error::Batch);
            }
        }
        // Batches belong to exactly one node each, in order: the nodes partition them.
        let mut next = 0;
        for i in 0..self.nodes() {
            let r = self.record(S_NODE, NODE_RECORD, i);
            if u32_at(r, 24) > 3 || u32_at(r, 28) as usize != next {
                return Err(Error::Node);
            }
            next += u32_at(r, 32) as usize;
        }
        if next != nb {
            return Err(Error::Node);
        }
        Ok(())
    }

    fn record(&self, s: usize, size: usize, i: usize) -> &'a [u8] {
        let at = self.sections[s].0 + i * size;
        &self.bytes[at..at + size]
    }

    pub fn textures(&self) -> usize {
        self.sections[S_TEX].1
    }
    pub fn materials(&self) -> usize {
        self.sections[S_MAT].1
    }
    pub fn nodes(&self) -> usize {
        self.sections[S_NODE].1
    }
    pub fn batches(&self) -> usize {
        self.sections[S_BATCH].1
    }
    pub fn vertex_count(&self) -> usize {
        self.sections[S_VERT].1
    }
    pub fn index_count(&self) -> usize {
        self.sections[S_IDX].1
    }

    pub fn texture(&self, i: usize) -> Texture<'a> {
        let r = self.record(S_TEX, TEX_RECORD, i);
        let (off, len) = (u32_at(r, 16) as usize, u32_at(r, 20) as usize);
        Texture { format: Format::Rgb565, width: u32_at(r, 4), height: u32_at(r, 8), levels: u32_at(r, 12),
                  data: &self.bytes[off..off + len] }
    }

    pub fn material(&self, i: usize) -> Material<'a> {
        let r = self.record(S_MAT, MAT_RECORD, i);
        Material {
            name: name(&r[..24]),
            flags: u32_at(r, 24),
            texture: u32_at(r, 28),
            base: [f32_at(r, 32), f32_at(r, 36), f32_at(r, 40), f32_at(r, 44)],
            emission: f32x3(r, 48),
            roughness: f32_at(r, 60),
            metallic: f32_at(r, 64),
        }
    }

    pub fn node(&self, i: usize) -> Node<'a> {
        let r = self.record(S_NODE, NODE_RECORD, i);
        let kind = match u32_at(r, 24) {
            1 => NodeKind::Key,
            2 => NodeKind::Knob,
            3 => NodeKind::Screen,
            _ => NodeKind::Static,
        };
        Node { name: name(&r[..24]), kind, first_batch: u32_at(r, 28), batches: u32_at(r, 32),
               pivot: f32x3(r, 36), axis: f32x3(r, 48), travel: f32_at(r, 60) }
    }

    pub fn find_node(&self, name: &str) -> Option<usize> {
        (0..self.nodes()).find(|&i| self.node(i).name == name)
    }

    pub fn batch(&self, i: usize) -> Batch {
        let r = self.record(S_BATCH, BATCH_RECORD, i);
        Batch { material: u32_at(r, 0), first_index: u32_at(r, 4), index_count: u32_at(r, 8),
                first_vertex: u32_at(r, 12), vertex_count: u32_at(r, 16) }
    }

    /// A batch's vertices as raw 20-byte records, for copying straight into a vertex buffer.
    pub fn vertex_bytes(&self, b: &Batch) -> &'a [u8] {
        let at = self.sections[S_VERT].0 + b.first_vertex as usize * VERTEX;
        &self.bytes[at..at + b.vertex_count as usize * VERTEX]
    }

    pub fn vertex(&self, i: usize) -> Vertex {
        let r = self.record(S_VERT, VERTEX, i);
        Vertex {
            position: f32x3(r, 0),
            normal: [r[12] as i8, r[13] as i8, r[14] as i8],
            uv: [u16::from_le_bytes([r[16], r[17]]), u16::from_le_bytes([r[18], r[19]])],
        }
    }

    /// A batch's indices as little-endian u16 bytes.
    pub fn index_bytes(&self, b: &Batch) -> &'a [u8] {
        let at = self.sections[S_IDX].0 + b.first_index as usize * 2;
        &self.bytes[at..at + b.index_count as usize * 2]
    }

    fn indices(&self, b: &Batch) -> impl Iterator<Item = u16> + 'a {
        self.index_bytes(b).chunks_exact(2).map(|c| u16::from_le_bytes([c[0], c[1]]))
    }

    /// A batch's indices, relative to its first vertex.
    pub fn index(&self, b: &Batch, i: usize) -> u16 {
        let s = self.index_bytes(b);
        u16::from_le_bytes([s[2 * i], s[2 * i + 1]])
    }
}

#[cfg(test)]
mod tests;
