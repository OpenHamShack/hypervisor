//! Faster forms of `raster`'s path cover, giving the same bytes.
//!
//! `raster` stays the definition: these compute exactly what it does, and
//! the tests check that pixel for pixel against it. The board needs them
//! because the band scope and waterfall made the firmware draw about
//! twenty times more, and every operation of `raster` is soft float at
//! EL2 (notes/drawcost.md has the profile). Three things change, none of
//! them the arithmetic that decides a pixel:
//!
//! - **Which edges are tested.** `row_hits` tests every edge of the path
//!   at every sample line. Here the edges are sorted by their top once,
//!   when the tessellator builds them, and each sample line visits only
//!   the edges that span it (an active-edge list carried down the cover
//!   rows). `(y0 <= fy) != (y1 <= fy)` is `ymin <= fy < ymax` for numbers
//!   that are not NaN, and the comparisons are made on the floats' bits
//!   as ordered integers, which agree with float comparison everywhere
//!   except +0 against -0, and `fy` is never zero.
//! - **How a crossing is counted.** The crossing's x is the same f32
//!   expression as `row_hits`. Every sample position is an odd number of
//!   eighths (x + 1/8, 3/8, 5/8, 7/8), so `ex <= fx` is
//!   `ceil(8 * ex) <= 8 * fx`, with 8 * ex exact. A crossing then lands in
//!   a per-sample difference array instead of a sorted list, and one pass
//!   adds it up: the same winding at every sample, without the sort.
//! - **The blend.** For a given paint and coverage (1..16 samples), every
//!   channel of the result depends only on that channel's stored value
//!   (`load`, the blend and `store` are per channel, and the formats here
//!   keep no channel derived from another). So each (coverage, channel,
//!   stored value) is computed once per operation by the very same f32
//!   expression and then looked up. That is memoisation, not a new
//!   formula, so it cannot differ.
//!
//! Paths whose coordinates are not all finite and below 2^20 in size keep
//! the reference code: their crossings could overflow or be NaN, where
//! the reference's sort order (and so its answer) is not worth imitating.

use super::raster::{self, Colour, Edge, Fmt};
use super::{MAX_DIM, MAX_EDGES};

/// f32 as an integer with the same order, for numbers that are not NaN
/// (-0 sorts just below +0, where floats call them equal).
#[inline]
pub fn key(f: f32) -> i32 {
    let b = f.to_bits() as i32;
    if b < 0 { b ^ 0x7fff_ffff } else { b }
}

/// The largest coordinate the fast sweep takes: crossings stay far from
/// f32 overflow, and 8 * x fits an i32 with room to spare.
const LIMIT: f32 = 1_048_576.0;

/// Whether the fast sweep may draw these edges: all finite and below
/// `LIMIT`, on the bits (NaN's bits are above infinity's).
pub fn sweepable(edges: &[Edge]) -> bool {
    let lim = LIMIT.to_bits();
    edges.iter().all(|e| [e.x0, e.y0, e.x1, e.y1].iter().all(|v| v.to_bits() & 0x7fff_ffff < lim))
}

/// Order edges by their top, as the sweep needs them. Their order means
/// nothing to the reference's answer for edges that are `sweepable` (its
/// winding is a sum over them), and adding one translation to all of
/// them keeps them in order (rounding is monotonic), so the cache may
/// keep them sorted before they are moved into place.
pub fn sort(edges: &mut [Edge]) {
    edges.sort_unstable_by_key(|e| key(e.y0).min(key(e.y1)));
}

/// `sweepable`, and sorted if so: a path ready for `Sweep`.
pub fn prepare(edges: &mut [Edge]) -> bool {
    let ok = sweepable(edges);
    if ok {
        sort(edges);
    }
    ok
}

const SAMPLES: usize = 4 * MAX_DIM as usize;

/// The active-edge state of one cover operation, carried from row to row
/// (rows, and the four sample lines in each, only ever go down), and the
/// row's scratch.
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Sweep {
    active: [u16; MAX_EDGES],
    n_active: usize,
    next: usize,
    delta: [i32; SAMPLES + 1],
    pub hits: [u8; MAX_DIM as usize],
}

impl Sweep {
    pub const fn new() -> Sweep {
        Sweep { active: [0; MAX_EDGES], n_active: 0, next: 0, delta: [0; SAMPLES + 1], hits: [0; MAX_DIM as usize] }
    }

    /// Before an operation's first row.
    pub fn reset(&mut self) {
        self.n_active = 0;
        self.next = 0;
    }

    /// Coverage (0..16) of pixels x0..x0+width of row y into `self.hits`.
    /// `edges` must have been through `prepare`, and the rows of one
    /// operation must come in order (`reset` before the first).
    pub fn row(&mut self, edges: &[Edge], x0: i32, y: i32, width: usize) {
        let hits = &mut self.hits[..width];
        hits.fill(0);
        let ns = 4 * width;
        // The sample at index j (pixel j / 4, sample j % 4) is at
        // fx = x0 + j / 4 + (j % 4 + 0.5) / 4, so 8 * fx = base + 2 j.
        let base = 8 * x0 + 1;
        for sj in 0..4 {
            // The same expression as row_hits: the same f32.
            let fy = y as f32 + (sj as f32 + 0.5) / 4.0;
            let ky = key(fy);
            while self.next < edges.len() {
                let e = &edges[self.next];
                if key(e.y0).min(key(e.y1)) > ky {
                    break;
                }
                self.active[self.n_active] = self.next as u16;
                self.n_active += 1;
                self.next += 1;
            }
            self.delta[..=ns].fill(0);
            let mut total = 0i32;
            let mut k = 0;
            while k < self.n_active {
                let e = &edges[self.active[k] as usize];
                if key(e.y0).max(key(e.y1)) <= ky {
                    // Above this line, so above every later one: retired.
                    self.n_active -= 1;
                    self.active[k] = self.active[self.n_active];
                    continue;
                }
                k += 1;
                // A vertical edge crosses at x0: x1 - x0 is a zero, the
                // product a zero, and x0 plus a zero is x0 (or a zero,
                // where ceil gives 0 the same).
                let ex = if e.x0.to_bits() == e.x1.to_bits() { e.x0 } else { e.x0 + (fy - e.y0) / (e.y1 - e.y0) * (e.x1 - e.x0) };
                let d = if e.y1 > e.y0 { 1 } else { -1 };
                total += d;
                // The first sample with 8 * fx >= ceil(8 * ex) has passed
                // this crossing, and so has every sample after it.
                let c = raster::ceil(ex * 8.0);
                let j = if c <= base { 0 } else { ((c - base + 1) / 2) as usize };
                if j < ns {
                    self.delta[j] += d;
                }
            }
            if total == 0 && self.n_active == 0 {
                continue;
            }
            let mut wind = total;
            for (j, &dj) in self.delta[..ns].iter().enumerate() {
                wind -= dj;
                hits[j >> 2] += (wind != 0) as u8;
            }
        }
    }
}

/// Channel results of a blend, computed on first use: what a channel
/// becomes for given inputs (coverage or source values and the channel's
/// stored value), under one paint, mode and pair of formats - the
/// operation's "context". A direct-mapped cache keyed by the inputs and
/// tagged by context. Text is drawn as one cover per glyph, mostly in a
/// handful of colours, so the results are kept across operations: an
/// operation in a context seen lately takes that context's tag back, and
/// its glyph pays for nothing it shares with the last one. A miss only
/// means computing the result again by the reference expression.
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Memo {
    tag: u16,
    next_tag: u16,
    ctx: [(Ctx, u16); MEMO_CTXS],
    ctx_next: usize,
    /// (tag << 48) | (key << 16) | result.
    t: [u64; MEMO_SIZE],
}

const MEMO_SIZE: usize = 1 << 14;
const MEMO_CTXS: usize = 8;

/// What decides a blend besides its inputs: kind (cover or image), the
/// destination and source formats, over or replace, and the paint's bits.
#[derive(Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Ctx {
    pub kind: u8,
    pub fmt: u8,
    pub ifmt: u8,
    pub over: bool,
    pub paint: [u32; 4],
}

impl Ctx {
    pub fn new(kind: u8, fmt: Fmt, ifmt: Fmt, over: bool, paint: Colour) -> Ctx {
        Ctx { kind, fmt: fmt as u8, ifmt: ifmt as u8, over, paint: paint.map(f32::to_bits) }
    }
}

/// A memo key: the channel (0..4, a r g b) and up to three 8-bit inputs.
#[inline]
pub fn mkey(ch: usize, i0: u32, i1: u32, i2: u32) -> u32 {
    (ch as u32) << 24 | i0 << 16 | i1 << 8 | i2
}

impl Memo {
    pub const fn new() -> Memo {
        const NONE: Ctx = Ctx { kind: 0xff, fmt: 0, ifmt: 0, over: false, paint: [0; 4] };
        Memo { tag: 1, next_tag: 2, ctx: [(NONE, 0); MEMO_CTXS], ctx_next: 0, t: [0; MEMO_SIZE] }
    }

    /// An operation in context `c`: its earlier results if it had a tag
    /// still, else a fresh tag (nothing cached under it yet).
    pub fn start(&mut self, c: Ctx) {
        if let Some(&(_, tag)) = self.ctx.iter().find(|e| e.0 == c) {
            self.tag = tag;
            return;
        }
        if self.next_tag == 0 {
            // Tags wrapped: forget everything, contexts included.
            self.t.fill(0);
            for e in self.ctx.iter_mut() {
                e.1 = 0;
                e.0.kind = 0xff;
            }
            self.next_tag = 1;
        }
        self.tag = self.next_tag;
        self.next_tag = self.next_tag.wrapping_add(1);
        self.ctx[self.ctx_next] = (c, self.tag);
        self.ctx_next = (self.ctx_next + 1) % MEMO_CTXS;
    }

    #[inline]
    pub fn get(&mut self, key: u32, f: impl FnOnce() -> u32) -> u32 {
        let want = (self.tag as u64) << 32 | key as u64;
        let i = (key.wrapping_mul(0x9e37_79b1) >> (32 - 14)) as usize;
        let e = self.t[i];
        if e >> 16 == want {
            return (e & 0xffff) as u32;
        }
        let r = f();
        self.t[i] = want << 16 | r as u64;
        r
    }
}

/// The channels a format stores: (shift, width mask) by channel index
/// a, r, g, b; None for one it does not keep.
fn layout(fmt: Fmt) -> [Option<(u32, u32)>; 4] {
    match fmt {
        Fmt::Rgb565 => [None, Some((11, 31)), Some((5, 63)), Some((0, 31))],
        Fmt::A8 => [Some((0, 255)), None, None, None],
        Fmt::Argb32 => [Some((24, 255)), Some((16, 255)), Some((8, 255)), Some((0, 255))],
    }
}

/// `raster::cover_row`'s blend of one channel, written out per channel:
/// what `load`, the blend and `store` do to it, in the same operations.
fn cover_channel(fmt: Fmt, ch: usize, v: u32, hits: u32, paint: Colour) -> u32 {
    let mut px = [0u8; 4];
    let (sh, _) = layout(fmt)[ch].unwrap_or((0, 0));
    let word = v << sh;
    px[..fmt.bpp()].copy_from_slice(&word.to_le_bytes()[..fmt.bpp()]);
    let a = paint[0] * hits as f32 / 16.0;
    let mut d = raster::load(fmt, &px);
    for k in 1..4 {
        d[k] = paint[k] * a + d[k] * (1.0 - a);
    }
    d[0] = a + d[0] * (1.0 - a);
    raster::store(fmt, &mut px, d);
    let (sh, m) = layout(fmt)[ch].unwrap_or((0, 0));
    let out = u32::from_le_bytes(px);
    (out >> sh) & m
}

/// `raster::cover_row` with the fast sweep and the memoised blend.
#[allow(clippy::too_many_arguments)]
pub fn cover_row(row: &mut [u8], fmt: Fmt, x0: i32, y: i32, edges: &[Edge], paint: Colour, sweep: &mut Sweep, memo: &mut Memo) {
    let bpp = fmt.bpp();
    let width = row.len() / bpp;
    sweep.row(edges, x0, y, width);
    let lay = layout(fmt);
    for (i, dp) in row.chunks_exact_mut(bpp).enumerate() {
        let hits = sweep.hits[i] as u32;
        if hits == 0 {
            continue;
        }
        let mut b = [0u8; 4];
        b[..bpp].copy_from_slice(dp);
        let w = u32::from_le_bytes(b);
        let mut out = 0u32;
        for (ch, l) in lay.iter().enumerate() {
            if let Some((sh, m)) = *l {
                let v = (w >> sh) & m;
                out |= memo.get(mkey(ch, hits, 0, v), || cover_channel(fmt, ch, v, hits, paint)) << sh;
            }
        }
        dp.copy_from_slice(&out.to_le_bytes()[..bpp]);
    }
}

/// `raster::image_row`'s colour work for one destination channel: the
/// source pixel loaded and multiplied by the paint, then over or replace,
/// exactly as there, with only the inputs this channel depends on set:
/// the source's alpha `sa`, its value `sc` in this channel, and the
/// destination's `d` (read only when blending over).
#[allow(clippy::too_many_arguments)]
fn image_channel(fmt: Fmt, ifmt: Fmt, ch: usize, sa: u32, sc: u32, d: u32, paint: Colour, over: bool) -> u32 {
    let ilay = layout(ifmt);
    let mut sw = 0u32;
    if let Some((sh, _)) = ilay[0] {
        sw |= sa << sh;
    }
    if ch != 0
        && let Some((sh, _)) = ilay[ch] {
        sw |= sc << sh;
    }
    let mut c = raster::load(ifmt, &sw.to_le_bytes());
    for k in 0..4 {
        c[k] *= paint[k];
    }
    let (sh, m) = layout(fmt)[ch].unwrap_or((0, 0));
    let mut dp = [0u8; 4];
    dp[..fmt.bpp()].copy_from_slice(&(d << sh).to_le_bytes()[..fmt.bpp()]);
    if over {
        raster::blend_over(fmt, &mut dp, c);
    } else {
        if fmt != Fmt::A8 {
            for k in 1..4 {
                c[k] *= c[0];
            }
        }
        raster::store(fmt, &mut dp, c);
    }
    (u32::from_le_bytes(dp) >> sh) & m
}

/// One destination row of an image draw whose source column depends on
/// the destination column alone and whose source row is the same across
/// the row (no rotation or shear: `ImageXform::m[1]` and `m[2]` zero), so
/// the columns are worked out once per operation (`ucol`) and the source
/// row is read from guest memory in one piece (`src`, columns ulo..uhi).
/// A source column outside ulo..uhi is outside the image: not drawn, as
/// in the reference.
#[allow(clippy::too_many_arguments)]
pub fn image_row(row: &mut [u8], fmt: Fmt, ifmt: Fmt, src: &[u8], ulo: i32, uhi: i32, ucol: &[i32], paint: Colour, over: bool, memo: &mut Memo) {
    let (bpp, ibpp) = (fmt.bpp(), ifmt.bpp());
    let (lay, ilay) = (layout(fmt), layout(ifmt));
    for (dp, &u) in row.chunks_exact_mut(bpp).zip(ucol) {
        if u < ulo || u >= uhi {
            continue;
        }
        let o = (u - ulo) as usize * ibpp;
        let mut sb = [0u8; 4];
        sb[..ibpp].copy_from_slice(&src[o..o + ibpp]);
        let sw = u32::from_le_bytes(sb);
        let mut db = [0u8; 4];
        db[..bpp].copy_from_slice(dp);
        let dw = u32::from_le_bytes(db);
        let sa = ilay[0].map_or(0, |(sh, m)| (sw >> sh) & m);
        let mut out = 0u32;
        for (ch, l) in lay.iter().enumerate() {
            let Some((sh, m)) = *l else { continue };
            let sc = if ch == 0 { 0 } else { ilay[ch].map_or(0, |(ish, im)| (sw >> ish) & im) };
            let d = if over { (dw >> sh) & m } else { 0 };
            out |= memo.get(mkey(ch, sa, sc, d), || image_channel(fmt, ifmt, ch, sa, sc, d, paint, over)) << sh;
        }
        dp.copy_from_slice(&out.to_le_bytes()[..bpp]);
    }
}

/// `raster::bbox` for edges that went through `prepare` (all finite):
/// the same box, with the minimum and maximum taken on the ordered
/// integers rather than by soft-float comparison. Where the two could
/// pick differently, between -0 and +0, floor and ceil give 0 either way.
pub fn bbox(edges: &[Edge], cw: i32, ch: i32) -> Option<(i32, i32, i32, i32)> {
    if edges.is_empty() {
        return None;
    }
    let (mut bx0, mut by0, mut bx1, mut by1) = (i32::MAX, i32::MAX, i32::MIN, i32::MIN);
    for e in edges {
        let (kx0, kx1, ky0, ky1) = (key(e.x0), key(e.x1), key(e.y0), key(e.y1));
        bx0 = bx0.min(kx0.min(kx1));
        bx1 = bx1.max(kx0.max(kx1));
        by0 = by0.min(ky0.min(ky1));
        by1 = by1.max(ky0.max(ky1));
    }
    let f = |k: i32| f32::from_bits(if k < 0 { (k ^ 0x7fff_ffff) as u32 } else { k as u32 });
    let (x0, y0) = (raster::floor(f(bx0)).max(0), raster::floor(f(by0)).max(0));
    let (x1, y1) = (raster::ceil(f(bx1)).min(cw), raster::ceil(f(by1)).min(ch));
    (x1 > x0 && y1 > y0).then_some((x0, y0, x1, y1))
}

/// Paths the tessellator has already flattened, without their
/// translation. The firmware draws text a glyph to a path, each glyph's
/// outline in its own coordinates and its place in the matrix's
/// translation, so the same glyph recurs at many places, and flattening
/// one in soft float cost about 130 us. The untranslated edges are a
/// function of the matrix's linear part and of the list after its leading
/// register writes (`raster::tessellate` skips those and starts at the
/// origin), so an entry keyed by exactly those words and the four
/// coefficients' bits gives back exactly the edges a new flattening
/// would, and `raster::translate` then adds what `EdgeSink` would have.
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct TessCache {
    entries: [TessEntry; TESS_ENTRIES],
    next: usize,
    pub hits: u64,
    pub misses: u64,
}

const TESS_ENTRIES: usize = 48;
/// The largest list and path an entry keeps: a glyph is 50-200 words
/// and 30-150 edges; longer paths are rarely the same twice.
pub const TESS_WORDS: usize = 320;
pub const TESS_EDGES: usize = 256;

#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
struct TessEntry {
    hash: u32,
    lin: [u32; 4],
    nw: usize,
    words: [u32; TESS_WORDS],
    n: usize,
    e: [Edge; TESS_EDGES],
}

impl TessCache {
    pub const fn new() -> TessCache {
        const E: TessEntry = TessEntry {
            hash: 0,
            lin: [0; 4],
            nw: usize::MAX,
            words: [0; TESS_WORDS],
            n: 0,
            e: [Edge { x0: 0.0, y0: 0.0, x1: 0.0, y1: 0.0 }; TESS_EDGES],
        };
        TessCache { entries: [E; TESS_ENTRIES], next: 0, hits: 0, misses: 0 }
    }

    /// The part of a list that decides its geometry: after the leading
    /// register writes.
    pub fn geometry(words: &[u32]) -> &[u32] {
        let mut i = 0;
        while i < words.len() && words[i] >> 24 == 0x19 {
            i += 2 + ((words[i] >> 16) & 0xff) as usize;
        }
        &words[i.min(words.len())..]
    }

    fn hash(lin: &[u32; 4], g: &[u32]) -> u32 {
        let mut h = 0x811c_9dc5u32;
        for &w in lin.iter().chain(g) {
            h = (h ^ w).wrapping_mul(0x0100_0193);
        }
        h
    }

    /// Copy the cached untranslated edges of (`lin`, `g`) into `out`, and
    /// give their number; None if not cached.
    pub fn get(&mut self, lin: &[u32; 4], g: &[u32], out: &mut [Edge]) -> Option<usize> {
        let h = Self::hash(lin, g);
        for e in &self.entries {
            if e.hash == h && e.nw == g.len() && e.lin == *lin && e.words[..e.nw] == *g {
                out[..e.n].copy_from_slice(&e.e[..e.n]);
                self.hits += 1;
                return Some(e.n);
            }
        }
        self.misses += 1;
        None
    }

    /// Keep a flattening (untranslated, as `sort` left it).
    pub fn put(&mut self, lin: &[u32; 4], g: &[u32], edges: &[Edge]) {
        if g.len() > TESS_WORDS || edges.len() > TESS_EDGES {
            return;
        }
        let e = &mut self.entries[self.next];
        self.next = (self.next + 1) % TESS_ENTRIES;
        e.hash = Self::hash(lin, g);
        e.lin = *lin;
        e.nw = g.len();
        e.words[..g.len()].copy_from_slice(g);
        e.n = edges.len();
        e.e[..edges.len()].copy_from_slice(edges);
    }
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;
    use std::vec::Vec;

    struct Rnd(u32);
    impl Rnd {
        fn n(&mut self, m: u32) -> u32 {
            self.0 = self.0.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            (self.0 >> 8) % m
        }
        fn byte(&mut self) -> u8 {
            self.n(256) as u8
        }
    }

    /// Random closed paths of several subpaths, both windings, with
    /// vertices on a grid fine or coarse enough to put vertices and
    /// crossings exactly on sample positions and pixel edges.
    fn path(r: &mut Rnd, w: u32, h: u32) -> Vec<Edge> {
        let mut edges = Vec::new();
        for _ in 0..1 + r.n(3) {
            let q = [1.0, 2.0, 8.0, 64.0, 1000.0][r.n(5) as usize];
            let n = 2 + r.n(30) as usize;
            let pts: Vec<(f32, f32)> = (0..n)
                .map(|_| {
                    let x = r.n((w + 8) * q as u32) as f32 / q - 4.0;
                    let y = r.n((h + 8) * q as u32) as f32 / q - 4.0;
                    (x, y)
                })
                .collect();
            for k in 0..n {
                let (a, b) = (pts[k], pts[(k + 1) % n]);
                edges.push(Edge { x0: a.0, y0: a.1, x1: b.0, y1: b.1 });
            }
        }
        edges
    }

    fn paint(r: &mut Rnd) -> Colour {
        let mut c = [0f32; 4];
        for v in c.iter_mut() {
            *v = match r.n(4) {
                0 => 1.0,
                1 => 0.0,
                _ => r.n(1001) as f32 / 1000.0,
            };
        }
        c
    }

    /// The whole cover, row by row through one Sweep, against
    /// `raster::cover_row` on the same destination bytes.
    #[test]
    fn fast_cover_matches_reference_byte_for_byte() {
        let mut r = Rnd(0x5eed_0001);
        let mut sweep = std::boxed::Box::new(Sweep::new());
        let mut memo = std::boxed::Box::new(Memo::new());
        for case in 0..600 {
            let fmt = [Fmt::Rgb565, Fmt::A8, Fmt::Argb32][case % 3];
            let (w, h) = (1 + r.n(48) as usize, 1 + r.n(24) as usize);
            let mut edges = path(&mut r, w as u32, h as u32);
            assert!(prepare(&mut edges));
            let p = paint(&mut r);
            let (x0, y0) = (r.n(5) as i32 - 2, r.n(5) as i32 - 2);
            sweep.reset();
            memo.start(Ctx::new(0, fmt, fmt, true, p));
            for y in y0..y0 + h as i32 {
                let row: Vec<u8> = (0..w * fmt.bpp()).map(|_| r.byte()).collect();
                let (mut a, mut b) = (row.clone(), row);
                raster::cover_row(&mut a, fmt, x0, y, &edges, p);
                cover_row(&mut b, fmt, x0, y, &edges, p, &mut sweep, &mut memo);
                assert_eq!(a, b, "case {case} {fmt:?} row {y}");
            }
        }
    }

    /// Glyph-like paths through the tessellator (Beziers, a scale that
    /// is not a power of two), and more edges than `row_hits` takes, where
    /// the reference counts per pixel.
    #[test]
    fn fast_cover_matches_on_curves_and_long_paths() {
        let mut r = Rnd(0x5eed_0002);
        let mut sweep = std::boxed::Box::new(Sweep::new());
        let mut memo = std::boxed::Box::new(Memo::new());
        for case in 0..60 {
            let mut words = Vec::new();
            let segs = if case % 4 == 0 { 300 } else { 12 };
            let f = |v: f32| v.to_bits();
            words.extend([0x5800_0002, f(3.3), f(2.1)]);
            for _ in 0..segs {
                let c = r.n(3);
                let mut pt = || f(r.n(4000) as f32 / 100.0 - 2.0);
                match c {
                    0 => words.extend([0x5800_0004, pt(), pt()]),
                    1 => words.extend([0x5800_000a, pt(), pt(), pt(), pt()]),
                    _ => words.extend([0x5800_000c, pt(), pt(), pt(), pt(), pt(), pt()]),
                }
            }
            let mut e = std::vec![Edge::default(); crate::openvg::MAX_EDGES];
            let s = 0.7 + r.n(100) as f32 / 97.0;
            let mut sink = raster::EdgeSink::new([s, 0.13, 1.25, -0.05, s, 0.5], &mut e);
            raster::tessellate(&words, &mut sink);
            let n = sink.n;
            if case % 4 == 0 {
                assert!(n > raster::ROW_CROSSINGS, "{n} edges");
            }
            let edges = &mut e[..n];
            assert!(prepare(edges));
            let p = paint(&mut r);
            let fmt = [Fmt::Rgb565, Fmt::A8, Fmt::Argb32][case % 3];
            sweep.reset();
            memo.start(Ctx::new(0, fmt, fmt, true, p));
            for y in -1..44 {
                let row: Vec<u8> = (0..48 * fmt.bpp()).map(|_| r.byte()).collect();
                let (mut a, mut b) = (row.clone(), row);
                raster::cover_row(&mut a, fmt, -2, y, edges, p);
                cover_row(&mut b, fmt, -2, y, edges, p, &mut sweep, &mut memo);
                assert_eq!(a, b, "case {case} row {y}");
            }
        }
    }

    #[test]
    fn key_orders_like_floats() {
        let v = [-1e30f32, -3.5, -1.0, -1e-40, -0.0, 0.0, 1e-40, 0.125, 1.0, 7.75, 1e30];
        for a in v {
            for b in v {
                if !(a == 0.0 && b == 0.0) {
                    assert_eq!(key(a) <= key(b), a <= b, "{a} {b}");
                }
            }
        }
        // Not finite or too large: the reference keeps those paths.
        let mut e = [Edge { x0: f32::NAN, ..Edge::default() }];
        assert!(!prepare(&mut e));
        let mut e = [Edge { x1: 2e6, ..Edge::default() }];
        assert!(!prepare(&mut e));
    }
}
