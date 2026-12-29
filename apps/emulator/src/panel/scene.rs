//! A radio's model, turned into what the window draws: the same vertices,
//! textures and draws the Pi's renderer makes (gfx3d::model::load, through
//! a `Textures` that keeps plain texel arrays), held in ordinary vectors
//! for a PC GPU or the CPU to read.
//!
//! What the Pi does and this keeps: the material's base factor and the
//! metal dimming multiplied into every texel of every mip level, the light
//! baked per vertex from the normal at rest, unlit screens and emissive
//! parts, and a knob relit on the CPU when it turns (motion::Relight), so
//! the PC's radio is lit exactly as the Pi's is rather than by a shader of
//! its own that would drift from it.
use super::Table;
use gfx3d::model::{self, Textures, Upload, VERTEX_BYTES};
use radio3d::{Model, NodeKind, mat};
use std::ops::Range;

/// One texture with its mip chain, 0xAARRGGBB texels, level 0 first.
pub struct Chain {
    pub w: u32,
    pub h: u32,
    pub levels: Vec<Vec<u32>>,
}

impl Chain {
    pub fn level(&self, l: usize) -> (u32, u32, &[u32]) {
        let l = l.min(self.levels.len() - 1);
        ((self.w >> l).max(1), (self.h >> l).max(1), &self.levels[l])
    }
}

/// gfx3d's texture sink: chains kept as arrays, the words an index.
#[derive(Default)]
struct Collect {
    chains: Vec<Chain>,
}

/// The texture words gfx3d's loader is given for the screen, which no
/// chain ever has.
const LCD_WORDS: [u32; 2] = [u32::MAX, u32::MAX];

impl Textures for Collect {
    fn chain(&mut self, w: u32, h: u32, levels: u32, _: bool, texel: &mut dyn FnMut(u32, u32, u32) -> u32) -> Result<[u32; 2], &'static str> {
        let mut ls = Vec::with_capacity(levels as usize);
        for l in 0..levels {
            let (lw, lh) = ((w >> l).max(1), (h >> l).max(1));
            ls.push((0..lw * lh).map(|i| texel(l, i % lw, i / lw)).collect());
        }
        self.chains.push(Chain { w, h, levels: ls });
        Ok([self.chains.len() as u32 - 1, levels])
    }
    fn solid(&mut self, colour: u32) -> Result<[u32; 2], &'static str> {
        self.chains.push(Chain { w: 4, h: 4, levels: vec![vec![colour; 16]] });
        Ok([self.chains.len() as u32 - 1, 1])
    }
    fn bytes(&self) -> usize {
        self.chains.iter().flat_map(|c| &c.levels).map(|l| l.len() * 4).sum()
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Tex {
    Chain(usize),
    /// The live LCD.
    Lcd,
}

/// One draw: a batch of the model.
#[derive(Clone, Debug)]
pub struct Draw {
    /// Into `Scene::indices`, which are absolute vertex numbers.
    pub indices: Range<usize>,
    pub tex: Tex,
    pub node: usize,
    /// An LED lens (radio3d::panel::LedSurface): drawn in the lamp's
    /// colour for these channels rather than its texture.
    pub led: Option<u8>,
}

#[derive(Clone, Debug)]
pub struct Node {
    pub pivot: [f32; 3],
    pub axis: [f32; 3],
    pub travel: f32,
    /// The vertices of its lit batches, which a turn relights.
    pub lit: Vec<Range<usize>>,
}

pub struct Scene {
    pub bounds: ([f32; 3], [f32; 3]),
    pub positions: Vec<[f32; 3]>,
    pub uvs: Vec<[f32; 2]>,
    /// The vertex's light, 0..1, as gfx3d bakes it; a turned knob's are
    /// rewritten by `relight`.
    pub light: Vec<f32>,
    normals: Vec<[i8; 3]>,
    pub indices: Vec<u32>,
    pub draws: Vec<Draw>,
    pub chains: Vec<Chain>,
    pub nodes: Vec<Node>,
}

/// Whether `bytes` is a model this radio's control table can drive: it
/// parses, and the nodes the table names are there and of the right kind.
/// The table is generated against one model's node order (`ctl_<NAME>` in
/// name order, notes/radio-asset.md), so another model of the same radio
/// built by the same tools lines up, and one of another radio does not.
pub fn check(bytes: &[u8], table: &Table) -> Result<(), String> {
    let m = Model::parse(bytes).map_err(|e| format!("not a radio model ({e:?})"))?;
    let kind = |n: usize| (n < m.nodes()).then(|| m.node(n).kind);
    for c in table.controls {
        let want: &[NodeKind] = match c.kind {
            radio3d::panel::Kind::Touch => &[NodeKind::Screen],
            radio3d::panel::Kind::Key if c.r_out > 0.0 => &[NodeKind::Knob],
            radio3d::panel::Kind::Key => &[NodeKind::Key, NodeKind::Knob],
            // An encoder with no knob of its own (the IC-705's PBT, which
            // its TWIN PBT key works) sits on that key's node.
            _ if c.r_out == 0.0 => &[NodeKind::Key, NodeKind::Knob],
            _ => &[NodeKind::Knob],
        };
        if !kind(c.node as usize).is_some_and(|k| want.contains(&k)) {
            return Err(format!("its node {} is not {}'s; is it a model of another radio?", c.node, c.name));
        }
    }
    let s = table.screen;
    if (s.material as usize) >= m.materials() || m.material(s.material as usize).flags & mat::SCREEN == 0 {
        return Err("it has no screen where this radio's table puts it".into());
    }
    Ok(())
}

impl Scene {
    pub fn build(bytes: &[u8], table: &Table) -> Result<Scene, String> {
        check(bytes, table)?;
        let m = Model::parse(bytes).map_err(|e| format!("{e:?}"))?;
        let mut vbytes = vec![0u8; m.vertex_count() * VERTEX_BYTES];
        let mut ibytes = vec![0u8; m.index_count() * 2];
        let mut up = Upload::new(&mut vbytes, &mut ibytes, Collect::default());
        model::load(&m, &mut up, LCD_WORDS, true, true)?;
        let n = up.n;
        let draws_made = up.draws;
        let chains = std::mem::take(&mut up.textures.chains);

        let f = |i: usize, k: usize| f32::from_le_bytes(vbytes[i * VERTEX_BYTES + k * 4..][..4].try_into().unwrap());
        let count = m.vertex_count();
        let positions = (0..count).map(|i| [f(i, 0), f(i, 1), f(i, 2)]).collect();
        let uvs = (0..count).map(|i| [f(i, 4), f(i, 5)]).collect();
        let light = (0..count).map(|i| f(i, 6)).collect();
        let normals = (0..count).map(|i| m.vertex(i).normal).collect();

        let mut node_of = vec![0usize; m.batches()];
        let mut nodes = Vec::with_capacity(m.nodes());
        for ni in 0..m.nodes() {
            let nd = m.node(ni);
            let batches = nd.first_batch as usize..(nd.first_batch + nd.batches) as usize;
            let mut lit = Vec::new();
            for b in batches.clone() {
                if let Some(slot) = node_of.get_mut(b) {
                    *slot = ni;
                }
                let batch = m.batch(b);
                if m.material(batch.material as usize).flags & (mat::SCREEN | mat::EMISSIVE) == 0 {
                    lit.push(batch.first_vertex as usize..(batch.first_vertex + batch.vertex_count) as usize);
                }
            }
            nodes.push(Node { pivot: nd.pivot, axis: nd.axis, travel: nd.travel, lit });
        }

        let mut indices = Vec::with_capacity(m.index_count());
        let mut draws = Vec::with_capacity(n);
        for (bi, d) in draws_made[..n].iter().enumerate() {
            let base = (d.vertex_offset / VERTEX_BYTES) as u32;
            let start = indices.len();
            for k in 0..d.count as usize {
                let at = d.index_offset + 2 * k;
                indices.push(base + u16::from_le_bytes([ibytes[at], ibytes[at + 1]]) as u32);
            }
            let tex = if d.screen { Tex::Lcd } else { Tex::Chain(d.texture[0] as usize) };
            // As the Pi's update_leds: a binding counts only while it still
            // names an unlit lens, so a rebuilt asset cannot paint a lamp
            // colour over some other part.
            let led = table.leds.iter().find(|l| l.batch as usize == bi).and_then(|l| {
                (m.material(m.batch(bi).material as usize).name == "led_off").then_some(l.channels)
            });
            draws.push(Draw { indices: start..indices.len(), tex, node: node_of[bi], led });
        }
        Ok(Scene { bounds: m.bounds, positions, uvs, light, normals, indices, draws, chains, nodes })
    }

    /// Light node `node`'s vertices for a turn of `angle` radians, as the
    /// Pi's renderer does (motion::Relight). Returns the ranges rewritten.
    pub fn relight(&mut self, node: usize, angle: f32) -> &[Range<usize>] {
        let nd = &self.nodes[node];
        let r = gfx3d::motion::Relight::new(nd.axis, angle);
        for range in &nd.lit {
            for i in range.clone() {
                self.light[i] = r.level(self.normals[i]) as f32 / 65536.0;
            }
        }
        &self.nodes[node].lit
    }
}
