//! The reader against files written here from notes/radio-asset.md, independently of
//! tools/asset/pack_radio.py (radios/ic7300's tests read the real asset that one writes).

use super::*;
use std::vec::Vec;

/// A one-triangle model: a 2x2 RGB565 texture (two levels), a textured material and the
/// screen's, the scenery node and a screen node, one batch each.
struct File {
    mats: Vec<u8>,
    nodes: Vec<u8>,
    batches: Vec<u8>,
    verts: Vec<u8>,
    idx: Vec<u8>,
    texels: Vec<u8>,
}

fn put(v: &mut Vec<u8>, words: &[u32]) {
    for w in words {
        v.extend_from_slice(&w.to_le_bytes());
    }
}
fn putf(v: &mut Vec<u8>, fs: &[f32]) {
    for f in fs {
        v.extend_from_slice(&f.to_le_bytes());
    }
}
fn named(s: &str) -> Vec<u8> {
    let mut v = s.as_bytes().to_vec();
    v.resize(24, 0);
    v
}

impl File {
    fn new() -> File {
        let mut f = File { mats: Vec::new(), nodes: Vec::new(), batches: Vec::new(),
                           verts: Vec::new(), idx: Vec::new(), texels: Vec::new() };
        // Level 0: red, green / blue, white. Level 1: one grey texel.
        for t in [0xf800u16, 0x07e0, 0x001f, 0xffff, 0x8410] {
            f.texels.extend_from_slice(&t.to_le_bytes());
        }
        for (name, flags, tex) in [("panel", mat::TEXTURED, 0), ("lcd_screen", mat::SCREEN, NONE)] {
            f.mats.extend(named(name));
            put(&mut f.mats, &[flags, tex]);
            putf(&mut f.mats, &[0.5, 0.5, 0.5, 1.0, 0.0, 0.0, 0.0, 0.7, 0.0]);
            f.mats.resize(f.mats.len() + 12, 0);
        }
        for (name, kind, first) in [("scenery", 0, 0), ("lcd_screen", 3, 1)] {
            f.nodes.extend(named(name));
            put(&mut f.nodes, &[kind, first, 1]);
            putf(&mut f.nodes, &[0.0; 7]);
        }
        for (i, p) in [[0.0f32, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]].iter().enumerate() {
            putf(&mut f.verts, p);
            f.verts.extend_from_slice(&[0, 0, 127, 0]);
            f.verts.extend_from_slice(&(if i == 1 { 65535u16 } else { 0 }).to_le_bytes());
            f.verts.extend_from_slice(&(if i == 2 { 65535u16 } else { 0 }).to_le_bytes());
        }
        for i in [0u16, 1, 2] {
            f.idx.extend_from_slice(&i.to_le_bytes());
        }
        // Both batches draw the same triangle; the second with the screen's material.
        put(&mut f.batches, &[0, 0, 3, 0, 3, 1, 0, 3, 0, 3]);
        f
    }

    fn bytes(&self) -> Vec<u8> {
        let align = |v: &mut Vec<u8>, k: usize| v.resize(v.len().div_ceil(k) * k, 0);
        let mut out = vec![0u8; HEADER];
        let mut sec = Vec::new();
        let texel_at = {
            // Layout: tables, then texels; the texture record needs the texels' offset first.
            let mut n = HEADER;
            for (len, k) in [(TEX_RECORD, 16), (self.mats.len(), 16), (self.nodes.len(), 16),
                             (self.batches.len(), 16), (self.verts.len(), 16), (self.idx.len(), 16)] {
                n = n.div_ceil(k) * k + len;
            }
            n.div_ceil(64) * 64
        };
        let mut tex = Vec::new();
        put(&mut tex, &[1, 2, 2, 2, texel_at as u32, self.texels.len() as u32, 0, 0]);
        let parts: [(&[u8], usize, usize); 7] = [
            (&tex, 1, 16),
            (&self.mats, self.mats.len() / MAT_RECORD, 16),
            (&self.nodes, self.nodes.len() / NODE_RECORD, 16),
            (&self.batches, self.batches.len() / BATCH_RECORD, 16),
            (&self.verts, self.verts.len() / VERTEX, 16),
            (&self.idx, self.idx.len() / 2, 16),
            (&self.texels, self.texels.len(), 64),
        ];
        for (blob, count, k) in parts {
            align(&mut out, k);
            sec.push((out.len() as u32, count as u32));
            out.extend_from_slice(blob);
        }
        assert_eq!(sec[6].0 as usize, texel_at);
        sec.push((0, 0));
        out[..8].copy_from_slice(MAGIC);
        let total = out.len() as u32;
        for (at, w) in [(8, VERSION), (12, HEADER as u32), (16, total), (20, 0)] {
            out[at..at + 4].copy_from_slice(&w.to_le_bytes());
        }
        for (i, (o, c)) in sec.iter().enumerate() {
            out[32 + 8 * i..36 + 8 * i].copy_from_slice(&o.to_le_bytes());
            out[36 + 8 * i..40 + 8 * i].copy_from_slice(&c.to_le_bytes());
        }
        let mut b = Vec::new();
        putf(&mut b, &[0.0, 0.0, 0.0, 1.0, 1.0, 0.0]);
        out[96..120].copy_from_slice(&b);
        seal(&mut out);
        out
    }
}

/// Recompute both checksums, so a test can reach the structural checks behind them.
fn seal(out: &mut [u8]) {
    let body = fnv64(&out[HEADER..]);
    out[24..32].copy_from_slice(&body.to_le_bytes());
    let head = fnv64(&out[..120]);
    out[120..128].copy_from_slice(&head.to_le_bytes());
}

#[test]
fn reads_what_the_spec_describes() {
    let bytes = File::new().bytes();
    let m = Model::parse(&bytes).unwrap();
    assert_eq!((m.textures(), m.materials(), m.nodes(), m.batches()), (1, 2, 2, 2));
    assert_eq!(m.bounds, ([0.0; 3], [1.0, 1.0, 0.0]));

    let t = m.texture(0);
    assert_eq!((t.width, t.height, t.levels), (2, 2, 2));
    assert_eq!(t.level(0), (2, 2, &[0x00, 0xf8, 0xe0, 0x07, 0x1f, 0x00, 0xff, 0xff][..]));
    assert_eq!(t.level(1), (1, 1, &[0x10, 0x84][..]));

    let screen = m.find_node("lcd_screen").unwrap();
    let n = m.node(screen);
    assert_eq!((n.kind, n.first_batch, n.batches), (NodeKind::Screen, 1, 1));
    let b = m.batch(n.first_batch as usize);
    let mt = m.material(b.material as usize);
    assert_eq!((mt.name, mt.flags, mt.texture), ("lcd_screen", mat::SCREEN, NONE));
    assert_eq!(m.material(0).roughness, 0.7);

    assert_eq!(m.vertex(1), Vertex { position: [1.0, 0.0, 0.0], normal: [0, 0, 127], uv: [65535, 0] });
    assert_eq!((0..3).map(|i| m.index(&b, i)).collect::<Vec<_>>(), [0, 1, 2]);
    assert_eq!(m.vertex_bytes(&b).len(), 3 * VERTEX);
}

#[test]
fn a_torn_file_is_refused() {
    let mut bytes = File::new().bytes();
    let last = bytes.len() - 1;
    bytes[last] ^= 1;
    assert_eq!(Model::parse(&bytes).err(), Some(Error::Checksum));
    assert_eq!(Model::parse(&bytes[..bytes.len() - 1]).err(), Some(Error::Header));
}

#[test]
fn every_reference_is_checked_before_use() {
    // An index past its batch's vertices.
    let mut f = File::new();
    f.idx[4] = 3;
    assert_eq!(Model::parse(&f.bytes()).err(), Some(Error::Batch));

    // A batch past the index array.
    let mut f = File::new();
    f.batches[8] = 4;
    assert_eq!(Model::parse(&f.bytes()).err(), Some(Error::Batch));

    // A material naming a texture that is not there.
    let mut f = File::new();
    f.mats[28] = 1;
    assert_eq!(Model::parse(&f.bytes()).err(), Some(Error::Material));

    // Nodes that leave a batch to nobody.
    let mut f = File::new();
    f.nodes[NODE_RECORD + 32] = 0;
    assert_eq!(Model::parse(&f.bytes()).err(), Some(Error::Node));

    // A texture whose mip chain is short.
    let mut f = File::new();
    f.texels.truncate(8);
    assert_eq!(Model::parse(&f.bytes()).err(), Some(Error::Texture));
}
