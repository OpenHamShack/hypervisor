//! The RZ/A1H's "Renesas Graphics Processor for OpenVG", the 2D engine
//! the firmware draws its whole UI with, into guest RAM.
//!
//! Ported from icom-emu hw/rza1/openvg.c, whose file comment has the
//! derivation. In short:
//!
//! - **The interrupt is what boot needs first.** The driver's bring-up
//!   (slv5_periph_configure) waits, with no timeout, on event flags only
//!   the engine's ISR sets: status bit 0, then bit 1, delivered on GIC 130
//!   (INT0; the firmware also unmasks 131-133, which nothing here raises).
//!   The ISR reads status (+0x4018 from 0xE8100000), masks it with the
//!   enable it wrote (+0x4014), and acknowledges through +0x401c. Bit 6
//!   (FIFO above the high watermark) is never set: it would tell the driver
//!   the FIFO is full, and the driver only looks once its own free-slot
//!   count runs low, which this model never makes it.
//! - **Rendering.** The command FIFO (+0x4000) carries packetised register
//!   writes (`0xAnnn_rrrr` + n+1 data words) and execute words (0xDA: a 2D
//!   fill or blit; 0xD8 + two operands: a draw, an image or a path's
//!   cover). Path geometry - every vector-font glyph - goes instead through
//!   the tessellator at 0xE8102000: the driver writes a command list to
//!   RAM, sets +0x070 to its address and +0x000 to 7, and reads the result
//!   bounding box back from +0x098/+0x09c before it pushes the cover draw.
//!   All of this was decoded by icom-emu from ~10,600 captured words; the
//!   IP is third-party and Renesas documents none of it. See `raster` for
//!   what each operation does to pixels.
//!
//! **Execution is split across `update` calls.** A FIFO write only queues
//! the word (a write cannot reach guest RAM); `update`, which runs after
//! every access and at `next_event_ns`, executes queued work up to a cost
//! budget (`set_budget`, in pixel-ish units) and asks to be woken again
//! `SLICE_NS` later while work remains, so one full-screen fill does not
//! hold the guest in one trap. Where the host gives the model a clock, a
//! slice also ends after `set_slice_time` of it: the units were set when
//! a pixel of everything cost about the same, and after the fast paths a
//! cover row's units (width times edges) overstate it twentyfold while a
//! blit's do not, so a slice of covers ran for 3-5 ms at EL2, twenty UI
//! ticks the guest could not take. Completion status (bits 0 and 1) is set when
//! the queue drains, as the hardware's would be after the work rather than
//! icom-emu's "on every word". A tessellator kick is synchronous instead:
//! the driver reads its bounding box straight after, so the next `update`
//! drains the queue (a queued cover draw may still need the coverage slot
//! the kick is about to rebuild) and then runs it.
//!
//! **Completion.** The engine starts on queued words `BATCH_NS` after the
//! first of them reaches an idle FIFO, not after each write. Until then
//! the model completed on every word, since each write's `update` drained
//! the one word it had, so the guest took INT0 and ran its handler (four
//! trapped accesses, two of them the GIC's) for every word of every
//! command: 1.3 million interrupts in four minutes with the band scope on.
//! The driver writes about 15 words an operation, each a trap of a
//! microsecond or two apart, so a window a little longer than that gives
//! about one interrupt per operation, as an engine that takes time over
//! its work would. Real hardware is not instant either, and the driver
//! is written for it: nothing it does depends on a word completing
//! before it writes the next (the tessellator's box, which it does read
//! straight back, stays synchronous). What the engine draws, and in what
//! order, is unchanged; only when INT0 rises moves.
//!
//! The ranges map as one device, `map::OPENVG_BASE` (the tessellator's
//! page) for `SIZE` bytes: tessellator registers at +0x000..0x200, the
//! FIFO and interrupt registers at +0x2000..0x2100. The FIFO watermark
//! registers at 0xE8120064/68 are handled separately for observed writes.
//! Their undocumented resets and IRQ boundaries are not synthesized; readback
//! returns the last value written (an assumption since 13 Dec 2026, see
//! openvg_watermarks.rs `read`);
//! the SoC rejects a FIFO write that could reach either configured boundary.
//! The separate 0xE8120000 window reads the same `gpu_reg` state that
//! FIFO packets write and rendering consumes (0x110 bit 0 selects blending).
//! The project's clean-room model is the evidence for these semantics:
//! model reset is zero, then the last consumed FIFO write, including all
//! data bits. This is a model reset, not a published silicon reset claim.
//! The FIFO watermark offsets are separate control state, not GPU state.

use hv_core::mmio::{Ctx, Device, GuestMem, Io};

pub mod fast;

pub const SIZE: u32 = 0x2100;
/// Offset of the FIFO/interrupt block (0xE8104000) in the mapping.
pub const CTRL: u32 = 0x2000;
const TESS_SIZE: u32 = 0x200;

const CMD: u32 = 0x00;
const INTEN: u32 = 0x14;
const INTSTS: u32 = 0x18;
const INTCLR: u32 = 0x1c;

/// The two "operation complete" bits the driver's waits need (see the
/// module comment).
pub const INT_DONE: u32 = 0b11;

/// How long the guest runs between two slices of queued work. A model
/// scheduling granularity, not a measured engine figure (see `BATCH_NS`).
pub const SLICE_NS: u64 = 50_000;
/// How long the first word written to an idle FIFO waits before the
/// engine starts: see the module comment, "Completion".
///
/// PROVENANCE (U): this is an **emulator scheduling window**, not a batch
/// latency measured from stock R-GP-VG2 traffic. It was chosen to coalesce
/// the per-word interrupt storm into ~one INT per operation (the driver
/// writes ~15 words an operation, 1-2 us apart; without it hv took 1.3M
/// interrupts in four minutes with the scope on). Together with `SLICE_NS`
/// it sets how fast hv's VG engine *appears* to run - so a `disp vg` batch
/// measured under hv (a start window plus slice pacing) is a model timing
/// artifact, NOT the real engine's speed. Do not read hv's VG batch/slice
/// timing as a radio drawing-rate figure.
pub const BATCH_NS: u64 = 50_000;
/// Default cost per slice: about a 256x256 fill.
pub const DEFAULT_BUDGET: u32 = 65_536;
/// Columns of an image draw's row drawn in one step. A slice can only end
/// between steps, and a whole row was one: at about 0.3 us a pixel by
/// the fast path, a 480-pixel row is 140 us, so a "50 us" slice of image
/// draws ran to three times that. On the IC-9700 a piece of 128 still
/// took up to 150 us (1.2 us a pixel, where an operation's first rows
/// fill the blend memo), so 32: under 40 us at that worst. The pixels of
/// a row are independent of each other (nearest sampling, one blend
/// each), so drawing them in pieces draws the same bytes. Fills and
/// blits stay whole rows: 15 us and 2 us at the LCD's width, and a blit
/// within one row (a horizontal scroll) is one memmove that pieces would
/// have to order by direction.
pub const IMAGE_STEP: i32 = 32;

const NUM_REGS: usize = 0x9000 / 4;
const QUEUE: usize = 4096;
const MAX_LIST: usize = 2048;
const COV_SLOTS: usize = 4;
pub(crate) const MAX_DIM: i32 = 2048;
/// Edges one tessellated path can hold.
pub(crate) const MAX_EDGES: usize = 4096;
const ROW: usize = MAX_DIM as usize * 4;

pub mod raster {
    //! What the engine does to pixels, as pure functions over pixel
    //! slices, so they are tested on the host and the device only moves
    //! rows between guest RAM and these.
    //!
    //! Formats (the surface format word): 3 = RGB565, 0xb = A8, 0x41 =
    //! 32-bit ARGB (byte order icom-emu's guess, a=bits 31:24). Colours are
    //! [a, r, g, b] in 0..1, not premultiplied; A8 loads as white with
    //! alpha, so multiplying by the paint gives a tinted glyph.
    //!
    //! No `std` floats: floor and ceil are written out, because core has
    //! none and the hypervisor is `no_std`.

    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    #[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
    #[cfg_attr(feature = "snapshot", snapshot(version = 1))]
    pub enum Fmt {
        Rgb565,
        A8,
        Argb32,
    }

    impl Fmt {
        pub fn from_word(w: u32) -> Option<Fmt> {
            match w {
                0x03 => Some(Fmt::Rgb565),
                0x0b => Some(Fmt::A8),
                0x41 => Some(Fmt::Argb32),
                _ => None,
            }
        }
        pub fn bpp(self) -> usize {
            match self {
                Fmt::Rgb565 => 2,
                Fmt::A8 => 1,
                Fmt::Argb32 => 4,
            }
        }
    }

    pub type Colour = [f32; 4];

    pub fn floor(x: f32) -> i32 {
        let t = x as i32;
        if (t as f32) > x { t - 1 } else { t }
    }

    pub fn ceil(x: f32) -> i32 {
        let t = x as i32;
        if (t as f32) < x { t + 1 } else { t }
    }

    pub fn fabs(x: f32) -> f32 {
        f32::from_bits(x.to_bits() & 0x7fff_ffff)
    }

    pub fn load(fmt: Fmt, p: &[u8]) -> Colour {
        match fmt {
            Fmt::Rgb565 => {
                let v = p[0] as u32 | (p[1] as u32) << 8;
                [1.0, ((v >> 11) & 31) as f32 / 31.0, ((v >> 5) & 63) as f32 / 63.0, (v & 31) as f32 / 31.0]
            }
            Fmt::A8 => [p[0] as f32 / 255.0, 1.0, 1.0, 1.0],
            Fmt::Argb32 => {
                let v = u32::from_le_bytes([p[0], p[1], p[2], p[3]]);
                [
                    (v >> 24) as f32 / 255.0,
                    ((v >> 16) & 0xff) as f32 / 255.0,
                    ((v >> 8) & 0xff) as f32 / 255.0,
                    (v & 0xff) as f32 / 255.0,
                ]
            }
        }
    }

    fn q(x: f32, m: u32) -> u32 {
        if x < 0.0 {
            0
        } else if x > 1.0 {
            m
        } else {
            (x * m as f32 + 0.5) as u32
        }
    }

    pub fn store(fmt: Fmt, p: &mut [u8], c: Colour) {
        match fmt {
            Fmt::Rgb565 => {
                let v = q(c[1], 31) << 11 | q(c[2], 63) << 5 | q(c[3], 31);
                p[0] = v as u8;
                p[1] = (v >> 8) as u8;
            }
            Fmt::A8 => p[0] = q(c[0], 255) as u8,
            Fmt::Argb32 => {
                let v = q(c[0], 255) << 24 | q(c[1], 255) << 16 | q(c[2], 255) << 8 | q(c[3], 255);
                p[..4].copy_from_slice(&v.to_le_bytes());
            }
        }
    }

    /// Source-over: `c` (with its alpha) onto the pixel at `p`.
    pub fn blend_over(fmt: Fmt, p: &mut [u8], c: Colour) {
        let mut d = load(fmt, p);
        for k in 1..4 {
            d[k] = c[k] * c[0] + d[k] * (1.0 - c[0]);
        }
        d[0] = c[0] + d[0] * (1.0 - c[0]);
        store(fmt, p, d);
    }

    /// A 2D fill: the raw colour word, already in the destination format,
    /// repeated (the engine does not convert it).
    pub fn fill(row: &mut [u8], fmt: Fmt, colour: u32) {
        let b = colour.to_le_bytes();
        for px in row.chunks_exact_mut(fmt.bpp()) {
            px.copy_from_slice(&b[..fmt.bpp()]);
        }
    }

    /// A 2D blit row: copied as is in one format, converted between two.
    pub fn convert(src: &[u8], sfmt: Fmt, dst: &mut [u8], dfmt: Fmt) {
        if sfmt == dfmt {
            dst.copy_from_slice(&src[..dst.len()]);
            return;
        }
        for (s, d) in src.chunks_exact(sfmt.bpp()).zip(dst.chunks_exact_mut(dfmt.bpp())) {
            store(dfmt, d, load(sfmt, s));
        }
    }

    /// An image draw's mapping, inverse: src = M * (dst - origin) + t,
    /// nearest sampling.
    #[derive(Clone, Copy, Debug, PartialEq)]
    #[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
    #[cfg_attr(feature = "snapshot", snapshot(version = 1))]
    pub struct ImageXform {
        pub m: [f32; 4],
        pub t: [f32; 2],
        pub origin: (i32, i32),
    }

    impl ImageXform {
        pub fn src(&self, x: i32, y: i32) -> (i32, i32) {
            let fx = (x - self.origin.0) as f32;
            let fy = (y - self.origin.1) as f32;
            (floor(self.m[0] * fx + self.m[1] * fy + self.t[0]), floor(self.m[2] * fx + self.m[3] * fy + self.t[1]))
        }
    }

    /// One destination row of an image draw, pixels x0.. of line y.
    /// `sample(u, v)` gives the image's colour there, or None outside it.
    /// `over`: source-over, else replace; a replaced pixel in a format
    /// with nowhere to keep alpha is stored premultiplied over black.
    #[allow(clippy::too_many_arguments)]
    pub fn image_row(
        row: &mut [u8],
        fmt: Fmt,
        x0: i32,
        y: i32,
        xf: &ImageXform,
        paint: Colour,
        over: bool,
        mut sample: impl FnMut(i32, i32) -> Option<Colour>,
    ) {
        for (i, dp) in row.chunks_exact_mut(fmt.bpp()).enumerate() {
            let (u, v) = xf.src(x0 + i as i32, y);
            let Some(mut c) = sample(u, v) else { continue };
            for k in 0..4 {
                c[k] *= paint[k];
            }
            if over {
                blend_over(fmt, dp, c);
            } else {
                if fmt != Fmt::A8 {
                    for k in 1..4 {
                        c[k] *= c[0];
                    }
                }
                store(fmt, dp, c);
            }
        }
    }

    #[derive(Clone, Copy, Debug, Default, PartialEq)]
    #[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
    #[cfg_attr(feature = "snapshot", snapshot(version = 1))]
    pub struct Edge {
        pub x0: f32,
        pub y0: f32,
        pub x1: f32,
        pub y1: f32,
    }

    /// Samples (of 16, a 4x4 grid) inside the path, non-zero rule.
    pub fn coverage(edges: &[Edge], x: i32, y: i32) -> u32 {
        let mut hits = 0;
        for sj in 0..4 {
            let fy = y as f32 + (sj as f32 + 0.5) / 4.0;
            for si in 0..4 {
                let fx = x as f32 + (si as f32 + 0.5) / 4.0;
                let mut wind = 0i32;
                for e in edges {
                    if (e.y0 <= fy) != (e.y1 <= fy) {
                        let ex = e.x0 + (fy - e.y0) / (e.y1 - e.y0) * (e.x1 - e.x0);
                        if ex > fx {
                            wind += if e.y1 > e.y0 { 1 } else { -1 };
                        }
                    }
                }
                hits += (wind != 0) as u32;
            }
        }
        hits
    }

    /// Crossings one sample row can hold for `row_hits`; a path with more
    /// edges than this takes the per-pixel `coverage` instead.
    pub const ROW_CROSSINGS: usize = 1024;
    const ROW_PIXELS: usize = super::MAX_DIM as usize;

    /// `coverage` for every pixel of a row at once, with the same answer
    /// sample for sample: each of the four sample lines finds where the
    /// edges cross it once (the same expression, so the same f32), sorts
    /// those crossings, and sweeps them left to right, rather than testing
    /// every edge at all sixteen samples of every pixel. On the board the
    /// per-pixel form, in soft float, cost about 3.4 us a pixel on the
    /// firmware's glyphs (100-160 edges each) and held EL2 for up to
    /// 226 ms in one slice; this is O(edges + pixels) a sample line.
    /// False if the path has too many edges for the scratch space.
    fn row_hits(edges: &[Edge], x0: i32, y: i32, hits: &mut [u8]) -> bool {
        if edges.len() > ROW_CROSSINGS || hits.len() > ROW_PIXELS {
            return false;
        }
        hits.fill(0);
        let mut xs = [(0f32, 0i32); ROW_CROSSINGS];
        for sj in 0..4 {
            let fy = y as f32 + (sj as f32 + 0.5) / 4.0;
            let mut n = 0;
            let mut total = 0i32;
            for e in edges {
                if (e.y0 <= fy) != (e.y1 <= fy) {
                    let ex = e.x0 + (fy - e.y0) / (e.y1 - e.y0) * (e.x1 - e.x0);
                    let d = if e.y1 > e.y0 { 1 } else { -1 };
                    xs[n] = (ex, d);
                    total += d;
                    n += 1;
                }
            }
            if n == 0 {
                continue;
            }
            let xs = &mut xs[..n];
            xs.sort_unstable_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(core::cmp::Ordering::Equal));
            // Winding at fx = the crossings strictly to its right.
            let (mut p, mut wind) = (0, total);
            for (i, h) in hits.iter_mut().enumerate() {
                let x = x0 + i as i32;
                for si in 0..4 {
                    let fx = x as f32 + (si as f32 + 0.5) / 4.0;
                    while p < n && xs[p].0 <= fx {
                        wind -= xs[p].1;
                        p += 1;
                    }
                    *h += (wind != 0) as u8;
                }
            }
        }
        true
    }

    #[cfg(test)]
    pub fn row_hits_for_test(edges: &[Edge], x0: i32, y: i32, hits: &mut [u8]) -> bool {
        row_hits(edges, x0, y, hits)
    }

    /// One row of a path's cover draw: paint times coverage, over.
    pub fn cover_row(row: &mut [u8], fmt: Fmt, x0: i32, y: i32, edges: &[Edge], paint: Colour) {
        let width = row.len() / fmt.bpp();
        let mut hits_buf = [0u8; ROW_PIXELS];
        let swept = width <= ROW_PIXELS && row_hits(edges, x0, y, &mut hits_buf[..width]);
        for (i, dp) in row.chunks_exact_mut(fmt.bpp()).enumerate() {
            let hits = if swept { hits_buf[i] as u32 } else { coverage(edges, x0 + i as i32, y) };
            if hits == 0 {
                continue;
            }
            let a = paint[0] * hits as f32 / 16.0;
            let mut d = load(fmt, dp);
            for k in 1..4 {
                d[k] = paint[k] * a + d[k] * (1.0 - a);
            }
            d[0] = a + d[0] * (1.0 - a);
            store(fmt, dp, d);
        }
    }

    /// Path edges in surface coordinates, built through a 2x3 matrix.
    ///
    /// With `split`, the edges are left without the matrix's translation
    /// (m[2], m[5]): what `translate` then adds is exactly the last
    /// addition `line` would have made, so the result is the same to the
    /// bit, and a path drawn again elsewhere (text: the same glyph at
    /// another place) need not be flattened again (`fast::TessCache`).
    pub struct EdgeSink<'a> {
        pub m: [f32; 6],
        pub edges: &'a mut [Edge],
        pub n: usize,
        pub split: bool,
        /// The last point transformed, by its bits, and where it went: an
        /// edge starts where the one before it ended.
        last: Option<([u32; 2], (f32, f32))>,
    }

    /// Bezier weights at t = i/8, i = 1..8, as `bezier`'s expressions
    /// form them: `u * u * u * px` is ((u * u) * u) * px, so ((u * u) * u)
    /// is computed once here rather than at every point of every curve.
    /// [cubic: u^3, 3u^2t, 3ut^2, t^3; quadratic: u^2, 2ut, t^2].
    const BEZIER: [[f32; 7]; 8] = {
        let mut k = [[0f32; 7]; 8];
        let mut i = 0;
        while i < 8 {
            let t = (i + 1) as f32 / 8.0;
            let u = 1.0 - t;
            k[i] = [u * u * u, 3.0 * u * u * t, 3.0 * u * t * t, t * t * t, u * u, 2.0 * u * t, t * t];
            i += 1;
        }
        k
    };

    impl<'a> EdgeSink<'a> {
        pub fn new(m: [f32; 6], edges: &'a mut [Edge]) -> EdgeSink<'a> {
            EdgeSink { m, edges, n: 0, split: false, last: None }
        }

        fn point(&mut self, x: f32, y: f32) -> (f32, f32) {
            let bits = [x.to_bits(), y.to_bits()];
            if let Some((b, p)) = self.last
                && b == bits {
                return p;
            }
            let m = &self.m;
            let p = if self.split {
                (m[0] * x + m[1] * y, m[3] * x + m[4] * y)
            } else {
                (m[0] * x + m[1] * y + m[2], m[3] * x + m[4] * y + m[5])
            };
            self.last = Some((bits, p));
            p
        }

        pub fn line(&mut self, x0: f32, y0: f32, x1: f32, y1: f32) {
            // A zero-length edge (the implicit close before a path's first
            // MOVE_TO) never changes the winding, but icom-emu counted it in
            // the bounding box, which then always reached the path's
            // origin. Dropped: the same pixels, a tighter cover box.
            if x0 == x1 && y0 == y1 {
                return;
            }
            if self.n >= self.edges.len() {
                return;
            }
            let (ax, ay) = self.point(x0, y0);
            let (bx, by) = self.point(x1, y1);
            self.edges[self.n] = Edge { x0: ax, y0: ay, x1: bx, y1: by };
            self.n += 1;
        }

        /// A quadratic (`q3` None) or cubic Bezier from (px, py), as 8 lines.
        pub fn bezier(&mut self, px: f32, py: f32, q1: [f32; 2], q2: [f32; 2], q3: Option<[f32; 2]>) {
            let (mut lx, mut ly) = (px, py);
            for k in &BEZIER {
                let (x, y) = match q3 {
                    Some(q3) => (
                        k[0] * px + k[1] * q1[0] + k[2] * q2[0] + k[3] * q3[0],
                        k[0] * py + k[1] * q1[1] + k[2] * q2[1] + k[3] * q3[1],
                    ),
                    None => (k[4] * px + k[5] * q1[0] + k[6] * q2[0], k[4] * py + k[5] * q1[1] + k[6] * q2[1]),
                };
                self.line(lx, ly, x, y);
                lx = x;
                ly = y;
            }
        }
    }

    /// Where `tessellate` puts what it flattens.
    pub trait Sink {
        fn line(&mut self, x0: f32, y0: f32, x1: f32, y1: f32);
        fn bezier(&mut self, px: f32, py: f32, q1: [f32; 2], q2: [f32; 2], q3: Option<[f32; 2]>);
    }

    impl Sink for EdgeSink<'_> {
        fn line(&mut self, x0: f32, y0: f32, x1: f32, y1: f32) {
            EdgeSink::line(self, x0, y0, x1, y1)
        }
        fn bezier(&mut self, px: f32, py: f32, q1: [f32; 2], q2: [f32; 2], q3: Option<[f32; 2]>) {
            EdgeSink::bezier(self, px, py, q1, q2, q3)
        }
    }

    /// The translation `EdgeSink::split` left out, added to every edge.
    pub fn translate(edges: &mut [Edge], tx: f32, ty: f32) {
        for e in edges {
            *e = Edge { x0: e.x0 + tx, y0: e.y0 + ty, x1: e.x1 + tx, y1: e.y1 + ty };
        }
    }

    /// The geometry of a tessellator command list (`words`, up to its end
    /// marker), flattened into `sink`. Encoding, from icom-emu's captures:
    /// `0x19nnRRRR` + nn+1 words is a register write (skipped here; the
    /// device applies them first); `0x580000tt` + coordinates is one path
    /// segment, tt the OpenVG segment command (odd = relative);
    /// `0x59020008 x y w h` a rectangle (how images are tessellated);
    /// anything else is skipped a word at a time. Arcs are drawn as their
    /// chord: no glyph the firmware draws has one.
    pub fn tessellate(words: &[u32], sink: &mut impl Sink) {
        let n = words.len();
        let f = |i: usize| f32::from_bits(words[i]);
        let (mut sx, mut sy, mut px, mut py, mut qx, mut qy) = (0f32, 0f32, 0f32, 0f32, 0f32, 0f32);
        let mut i = 0;
        while i < n {
            let x = words[i];
            if x >> 24 == 0x19 {
                i += 2 + ((x >> 16) & 0xff) as usize;
                continue;
            }
            if x == 0x5902_0008 && i + 4 < n {
                let r = [f(i + 1), f(i + 2), f(i + 3), f(i + 4)];
                sink.line(r[0], r[1], r[0] + r[2], r[1]);
                sink.line(r[0] + r[2], r[1], r[0] + r[2], r[1] + r[3]);
                sink.line(r[0] + r[2], r[1] + r[3], r[0], r[1] + r[3]);
                sink.line(r[0], r[1] + r[3], r[0], r[1]);
                i += 5;
                continue;
            }
            if x >> 8 != 0x58_0000 {
                i += 1;
                continue;
            }
            let t = x & 0xfe;
            let na = match t {
                0 => 0,
                2 | 4 => 2,
                6 | 8 => 1,
                10 => 4,
                12 => 6,
                14 => 2,
                16 => 4,
                _ => 5,
            };
            if i + na >= n {
                break;
            }
            let mut a = [0f32; 6];
            for (k, slot) in a.iter_mut().enumerate().take(na) {
                *slot = f(i + 1 + k);
            }
            if x & 1 != 0 {
                for (k, v) in a.iter_mut().enumerate().take(na) {
                    if t == 6 {
                        *v += px;
                    } else if t == 8 {
                        *v += py;
                    } else if t >= 18 {
                        if k == 3 {
                            *v += px;
                        } else if k == 4 {
                            *v += py;
                        }
                    } else {
                        *v += if k & 1 != 0 { py } else { px };
                    }
                }
            }
            match t {
                0 => {
                    sink.line(px, py, sx, sy);
                    (px, qx, py, qy) = (sx, sx, sy, sy);
                }
                2 => {
                    // MOVE_TO closes the subpath before it.
                    sink.line(px, py, sx, sy);
                    (sx, px, qx) = (a[0], a[0], a[0]);
                    (sy, py, qy) = (a[1], a[1], a[1]);
                }
                4 | 6 | 8 | 18 | 20 | 22 | 24 => {
                    let nx = if t == 8 { px } else if t >= 18 { a[3] } else { a[0] };
                    let ny = if t == 6 {
                        py
                    } else if t == 8 {
                        a[0]
                    } else if t >= 18 {
                        a[4]
                    } else {
                        a[1]
                    };
                    sink.line(px, py, nx, ny);
                    (px, qx, py, qy) = (nx, nx, ny, ny);
                }
                10 | 14 => {
                    let q1 = if t == 10 { [a[0], a[1]] } else { [2.0 * px - qx, 2.0 * py - qy] };
                    let q2 = if t == 10 { [a[2], a[3]] } else { [a[0], a[1]] };
                    sink.bezier(px, py, q1, q2, None);
                    (qx, qy, px, py) = (q1[0], q1[1], q2[0], q2[1]);
                }
                12 | 16 => {
                    let (q1, q2, q3) = if t == 12 {
                        ([a[0], a[1]], [a[2], a[3]], [a[4], a[5]])
                    } else {
                        ([2.0 * px - qx, 2.0 * py - qy], [a[0], a[1]], [a[2], a[3]])
                    };
                    sink.bezier(px, py, q1, q2, Some(q3));
                    (qx, qy, px, py) = (q2[0], q2[1], q3[0], q3[1]);
                }
                _ => {}
            }
            i += 1 + na;
        }
        sink.line(px, py, sx, sy);
    }

    /// The pixel box the edges cover, clipped to (0,0)-(cw,ch): (x0, y0,
    /// x1, y1) exclusive, or None when empty.
    pub fn bbox(edges: &[Edge], cw: i32, ch: i32) -> Option<(i32, i32, i32, i32)> {
        if edges.is_empty() {
            return None;
        }
        let (mut bx0, mut by0, mut bx1, mut by1) = (1e9f32, 1e9f32, -1e9f32, -1e9f32);
        for e in edges {
            bx0 = bx0.min(e.x0.min(e.x1));
            bx1 = bx1.max(e.x0.max(e.x1));
            by0 = by0.min(e.y0.min(e.y1));
            by1 = by1.max(e.y0.max(e.y1));
        }
        let (x0, y0) = (floor(bx0).max(0), floor(by0).max(0));
        let (x1, y1) = (ceil(bx1).min(cw), ceil(by1).min(ch));
        (x1 > x0 && y1 > y0).then_some((x0, y0, x1, y1))
    }
}

use raster::{Colour, Edge, Fmt};

#[derive(Clone, Copy, Debug)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
struct Surf {
    addr: u32,
    stride: i32,
    fmt: Fmt,
}

impl Surf {
    fn at(&self, x: i32, y: i32) -> u32 {
        (self.addr as i64 + y as i64 * self.stride as i64 + x as i64 * self.fmt.bpp() as i64) as u32
    }
}

/// One operation being executed, row by row. Everything it needs was
/// decoded when it started; the FIFO is not read again until it is done.
#[derive(Clone, Copy, Debug)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
enum Kind {
    Fill { colour: u32 },
    Blit { src: Surf, sx: i32, sy: i32 },
    Image { img: Surf, iw: i32, ih: i32, xf: raster::ImageXform, paint: Colour, over: bool },
    Cover { slot: usize, paint: Colour },
}

#[derive(Clone, Copy, Debug)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
struct Op {
    kind: Kind,
    dst: Surf,
    /// Destination rectangle: x0..x0+w, rows y..y_end.
    x0: i32,
    w: i32,
    y: i32,
    y_end: i32,
    /// Blit source row offset from the destination row.
    sy_off: i32,
    /// Columns of row `y` already drawn: an image row is drawn in pieces
    /// of `OpenVg::image_step` (`run_inner`).
    col: i32,
}

/// Where the engine's time goes, for the run report. Host ticks come from
/// `OpenVg::clock`, which the hypervisor points at its counter (zero, and
/// so free, in tests).
#[derive(Clone, Copy, Debug, Default)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Prof {
    /// Per operation kind (fill, blit, image, cover): operations, pixels
    /// and ticks.
    pub kind: [(u64, u64, u64); 4],
    /// Cover rows, the edges those rows were swept against, and rows of
    /// paths the fast sweep does not take (`fast::sweepable`).
    pub cover_rows: u64,
    pub cover_edge_rows: u64,
    pub cover_slow_rows: u64,
    /// Image rows drawn by `fast::image_row`.
    pub image_fast_rows: u64,
    /// With `OpenVg::check`: rows drawn both ways, and rows that differed.
    pub checked_rows: u64,
    pub check_mismatches: u64,
    /// With `OpenVg::check`: tessellator kicks redone by the reference,
    /// and kicks whose edges or box differed from the cache's.
    pub checked_kicks: u64,
    pub check_kick_mismatches: u64,
    /// Tessellator kicks, edges built, and ticks (list read included).
    pub tess: (u64, u64, u64),
    /// FIFO words decoded, and the ticks the decoding took.
    pub decode: (u64, u64),
    /// Times INT0 went high.
    pub irqs: u64,
    /// Runs with no budget (a tessellator kick draining the queue first,
    /// or a queue past half full): how many, their ticks, the longest;
    /// and the longest the queue grew.
    pub drains: (u64, u64, u64),
    pub max_queue: usize,
    /// Tessellator kicks that found work queued and left it queued.
    pub kicks_undrained: u64,
    /// The longest single step per operation kind (the unit a slice
    /// cannot end inside) and its width in pixels; the longest kick; the
    /// longest budgeted slice. A slice is only checked between steps, so
    /// these say whether 50 us slices can be 50 us.
    pub step_max: [(u64, u32); 4],
    pub kick_max: u64,
    pub slice_max: u64,
}

pub const KIND_NAMES: [&str; 4] = ["fill", "blit", "image", "cover"];

impl Kind {
    fn index(&self) -> usize {
        match self {
            Kind::Fill { .. } => 0,
            Kind::Blit { .. } => 1,
            Kind::Image { .. } => 2,
            Kind::Cover { .. } => 3,
        }
    }
}

fn no_clock() -> u64 {
    0
}

#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
struct Coverage {
    buf: u32,
    n: usize,
    /// The edges are `fast::sweepable` and sorted: the fast cover takes them.
    fast: bool,
    e: [Edge; MAX_EDGES],
}

#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 3))]
pub struct OpenVg {
    irq: u32,
    /// STBCR10 MSTP100: the engine's clock is stopped (`set_module_stopped`).
    stopped: bool,
    ctrl: [u8; 0x100],
    tess_reg: [u32; (TESS_SIZE / 4) as usize],
    tl_reg: [u32; 0x1000],
    gpu_reg: [u32; NUM_REGS],
    cov: [Coverage; COV_SLOTS],
    intsts: u32,
    inten: u32,
    queue: [u32; QUEUE],
    q_head: usize,
    q_len: usize,
    watermarks: super::openvg_watermarks::Watermarks,
    pkt_reg: u32,
    pkt_left: u32,
    d8_ops: [u32; 2],
    d8_left: u8,
    dst_fmt_in_208: bool,
    img_xform: bool,
    op: Option<Op>,
    kick: bool,
    busy: bool,
    budget: u32,
    image_step: i32,
    /// Queued words wait this long after the first of them before the
    /// engine starts on them (`set_batch`); `start_at` is when.
    batch_ns: u64,
    start_at: u64,
    slice_ticks: u64,
    slice_ns: u64,
    last_now: u64,
    driven: Option<bool>,
    list: [u32; MAX_LIST],
    dbuf: [u8; ROW],
    sbuf: [u8; ROW],
    sweep: fast::Sweep,
    memo: fast::Memo,
    /// For an image draw without rotation or shear: the source column of
    /// each destination column, and the span of them inside the image.
    ucol: [i32; MAX_DIM as usize],
    img_span: Option<(i32, i32)>,
    cbuf: [u8; ROW],
    pub tess_cache: fast::TessCache,
    check_e: [Edge; MAX_EDGES],
    check_e2: [Edge; MAX_EDGES],
    /// Draw everything by `raster` alone (the fast paths off), for
    /// comparing the two on the board and in tests.
    pub reference: bool,
    /// Draw by the fast paths and by `raster` both, and count the rows
    /// where they differ (`Prof::check_mismatches`): the board's own
    /// proof, on the firmware's real drawing, that they agree.
    pub check: bool,
    pub words: u64,
    pub ops: u64,
    pub kicks: u64,
    pub prof: Prof,
    /// The host's clock, for `prof`; the hypervisor sets it.
    #[cfg_attr(feature = "snapshot", snapshot(binding))]
    pub clock: fn() -> u64,
    /// `clock` ticks spent drawing and tessellating, ever: work a real
    /// radio's GPU does beside its CPU, which the hypervisor may keep off
    /// the guest's clock (hv's stolen time).
    pub spent: u64,
}

impl OpenVg {
    /// Read the existing renderer's FIFO register file through its MMIO
    /// alias. Only aligned words within that file are supported. Watermark
    /// readback remains unmodelled; it must not alias zero-filled GPU state.
    pub fn read_state(&self, addr: u32, size: u8) -> Option<u32> {
        let offset = addr.checked_sub(super::map::OPENVG_STATE_BASE)?;
        if matches!(offset, 0x64 | 0x68) {
            return self.watermarks.read(addr, size);
        }
        if size != 4 || offset & 3 != 0 {
            return None;
        }
        self.gpu_reg.get((offset / 4) as usize).copied()
    }

    /// `irq`: INT0's GIC ID (`map::OPENVG_INT0_IRQ`). About 330 KB, most
    /// of it path edges: keep it in a static.
    pub fn configure_watermark(&mut self, addr: u32, size: u8, value: u32) -> bool {
        self.watermarks.configure(addr, size, value, self.q_len)
    }
    pub fn watermark_allows_word(&self) -> bool {
        self.watermarks.allows_depth(self.q_len + 1)
    }
    pub const fn new(irq: u32) -> OpenVg {
        #[allow(clippy::large_const_arrays)] // a const so `[C; 4]` can copy it; a static could not be
        const C: Coverage = Coverage { buf: 0, n: 0, fast: false, e: [Edge { x0: 0.0, y0: 0.0, x1: 0.0, y1: 0.0 }; MAX_EDGES] };
        OpenVg {
            irq,
            stopped: false,
            ctrl: [0; 0x100],
            tess_reg: [0; (TESS_SIZE / 4) as usize],
            tl_reg: [0; 0x1000],
            gpu_reg: [0; NUM_REGS],
            cov: [C, C, C, C],
            intsts: 0,
            inten: 0,
            queue: [0; QUEUE],
            q_head: 0,
            q_len: 0,
            watermarks: super::openvg_watermarks::Watermarks::new(),
            pkt_reg: 0,
            pkt_left: 0,
            d8_ops: [0; 2],
            d8_left: 0,
            dst_fmt_in_208: false,
            img_xform: false,
            op: None,
            kick: false,
            busy: false,
            budget: DEFAULT_BUDGET,
            image_step: IMAGE_STEP,
            batch_ns: BATCH_NS,
            start_at: 0,
            slice_ticks: 0,
            slice_ns: 0,
            last_now: 0,
            driven: None,
            list: [0; MAX_LIST],
            dbuf: [0; ROW],
            sbuf: [0; ROW],
            sweep: fast::Sweep::new(),
            memo: fast::Memo::new(),
            ucol: [0; MAX_DIM as usize],
            img_span: None,
            cbuf: [0; ROW],
            tess_cache: fast::TessCache::new(),
            check_e: [Edge { x0: 0.0, y0: 0.0, x1: 0.0, y1: 0.0 }; MAX_EDGES],
            check_e2: [Edge { x0: 0.0, y0: 0.0, x1: 0.0, y1: 0.0 }; MAX_EDGES],
            reference: false,
            check: false,
            words: 0,
            ops: 0,
            kicks: 0,
            prof: Prof { kind: [(0, 0, 0); 4], cover_rows: 0, cover_edge_rows: 0, cover_slow_rows: 0, image_fast_rows: 0, checked_rows: 0, check_mismatches: 0, checked_kicks: 0, check_kick_mismatches: 0, tess: (0, 0, 0), decode: (0, 0), irqs: 0, drains: (0, 0, 0), max_queue: 0, kicks_undrained: 0, step_max: [(0, 0); 4], kick_max: 0, slice_max: 0 },
            clock: no_clock,
            spent: 0,
        }
    }

    /// How long words wait in the FIFO before the engine takes them up
    /// (0: at once, after the write that queued them).
    pub fn set_batch(&mut self, ns: u64) {
        self.batch_ns = ns;
    }

    /// Host clock ticks one `update` may spend (0: no limit but the units),
    /// and the same in guest nanoseconds, so the next slice is asked for
    /// `SLICE_NS` after this one can have ended rather than after it began:
    /// see the module comment, "Execution".
    pub fn set_slice_time(&mut self, ticks: u64, ns: u64) {
        self.slice_ticks = ticks;
        self.slice_ns = ns;
    }

    /// Cost units one `update` may spend (a pixel filled or copied is 1).
    pub fn set_budget(&mut self, units: u32) {
        self.budget = units.max(1);
    }

    /// Columns of an image row per step (`IMAGE_STEP`; tests use fewer).
    pub fn set_image_step(&mut self, cols: i32) {
        self.image_step = cols.max(1);
    }

    /// The CPG's STBCR10 MSTP100 changed (the SoC calls this). With its
    /// clock stopped the engine does nothing: queued words stay queued, a
    /// tessellator kick waits, no completion is raised and INT0 keeps the
    /// level it had (manual §10.7.21 says the same of MTU2: a request
    /// pending at the stop cannot be cleared). The SoC refuses register
    /// accesses meanwhile (Table 5.5 note 5, mstp.rs), so nothing new
    /// arrives either. Work queued when the clock went is a guest that
    /// skipped STBREQ2/STBACK2, which no longer acknowledges a busy engine.
    pub fn set_module_stopped(&mut self, stopped: bool) {
        self.stopped = stopped;
    }

    pub fn module_stopped(&self) -> bool {
        self.stopped
    }

    /// Nothing queued and no operation running: what STBACK2 bit 0 waits
    /// for (stbc.rs).
    pub fn idle(&self) -> bool {
        !self.busy() && self.q_len == 0
    }

    /// Queued words or an operation in progress.
    /// FIFO words queued and not yet consumed (test observers).
    pub fn queued(&self) -> usize {
        self.q_len
    }
    pub fn busy(&self) -> bool {
        self.busy || self.kick
    }

    fn surf(&self, reg: u32) -> Option<Surf> {
        let r = (reg / 4) as usize;
        let mut fmt = self.gpu_reg[r + 2];
        if reg == 0x010 && self.dst_fmt_in_208 {
            // A8 glyph targets get a two-word packet; their format is the one
            // in 0x208.
            fmt = self.gpu_reg[0x208 / 4];
        }
        Some(Surf { addr: self.gpu_reg[r], stride: self.gpu_reg[r + 1] as i32, fmt: Fmt::from_word(fmt)? })
    }

    fn f(&self, reg: u32) -> f32 {
        f32::from_bits(self.gpu_reg[(reg / 4) as usize])
    }

    fn paint(&self) -> Colour {
        [self.f(0x0f0), self.f(0x0f4), self.f(0x0f8), self.f(0x0fc)]
    }

    fn start_2d(&mut self) -> Option<Op> {
        let size = self.gpu_reg[0x814 / 4];
        let dpos = self.gpu_reg[0x818 / 4];
        let spos = self.gpu_reg[0x81c / 4];
        let (w, h) = ((size >> 16) as i32 + 1, (size & 0xffff) as i32 + 1);
        let (dx, dy) = ((dpos >> 16) as i32, (dpos & 0xffff) as i32);
        let dst = self.surf(0x010)?;
        if w > MAX_DIM || h > MAX_DIM {
            return None;
        }
        let kind = if self.gpu_reg[0x110 / 4] & 1 == 0 {
            Kind::Fill { colour: self.gpu_reg[0x80c / 4] }
        } else {
            Kind::Blit { src: self.surf(0x200)?, sx: (spos >> 16) as i32, sy: (spos & 0xffff) as i32 }
        };
        let sy_off = match kind {
            Kind::Blit { sy, .. } => sy - dy,
            _ => 0,
        };
        Some(Op { kind, dst, x0: dx, w, y: dy, y_end: dy + h, sy_off, col: 0 })
    }

    fn start_draw(&mut self) -> Option<Op> {
        let dst = self.surf(0x010)?;
        let (x0, y0) = ((self.d8_ops[0] >> 16) as i32, (self.d8_ops[0] & 0xffff) as i32);
        let paint = self.paint();
        if !self.img_xform {
            // Image draws always (re)write [tx, ty, 1.0] to 0x80c right
            // before the kick; path draws never do. So this is a path's
            // cover, whose geometry went to the tessellator.
            let (x1, y1) = ((self.d8_ops[1] >> 16) as i32 + 1, (self.d8_ops[1] & 0xffff) as i32 + 1);
            let slot = self.cov.iter().rposition(|c| c.buf != 0 && c.buf == self.gpu_reg[0x20 / 4])?;
            if x1 <= x0 || y1 <= y0 || x1 - x0 > MAX_DIM || y1 - y0 > MAX_DIM {
                return None;
            }
            return Some(Op { kind: Kind::Cover { slot, paint }, dst, x0, w: x1 - x0, y: y0, y_end: y1, sy_off: 0, col: 0 });
        }
        let img = self.surf(0x200)?;
        let isize = self.gpu_reg[0x210 / 4];
        let (iw, ih) = ((isize >> 16) as i32 + 1, (isize & 0xffff) as i32 + 1);
        let m = [self.f(0x21c), self.f(0x220), self.f(0x238), self.f(0x23c)];
        let det = m[0] * m[3] - m[1] * m[2];
        if iw > MAX_DIM || ih > MAX_DIM || raster::fabs(det) < 1e-6 {
            return None;
        }
        let mut paint = paint;
        // The fragment program picks the image mode. NORMAL ignores the
        // paint (0xf0 is left stale, which drew the main frequency digits
        // black on black before icom-emu knew); MULTIPLY tints by it (the
        // splash fades). An RGB565 target's NORMAL program starts
        // 0x61000092 and its MULTIPLY 0xd00201d2. An ARGB target's
        // programs share a prologue word 0x61000112, and the second word
        // decides: 0x61000093 loads the image for NORMAL, 0xd00201d3 is
        // MULTIPLY. Testing only the first word took the ARGB NORMAL form
        // for MULTIPLY, dimming images by the last paint after a screen
        // change; IC-7300 1.11 hits it (its backing pixmap is ARGB), later
        // releases do not. Found by the 7300 Emulator session, 25 Nov.
        if image_mode_normal(self.gpu_reg[0x8000 / 4], self.gpu_reg[0x8004 / 4]) {
            paint = [1.0; 4];
        }
        let bpp = dst.fmt.bpp() as i32;
        let x1 = (dst.stride.abs() / bpp).min((self.d8_ops[1] >> 16) as i32 + 1);
        let y1 = (self.d8_ops[1] & 0xffff) as i32 + 1;
        if x1 <= x0 || y1 <= y0 || x1 - x0 > MAX_DIM || y1 - y0 > MAX_DIM {
            return None;
        }
        let xf = raster::ImageXform { m, t: [self.f(0x80c), self.f(0x810)], origin: (x0, y0) };
        let over = self.gpu_reg[0x110 / 4] & 1 != 0;
        Some(Op { kind: Kind::Image { img, iw, ih, xf, paint, over }, dst, x0, w: x1 - x0, y: y0, y_end: y1, sy_off: 0, col: 0 })
    }

    /// An operation has just been decoded: per-operation state reset, and
    /// counted.
    fn count_op(&mut self) {
        self.sweep.reset();
        match self.op {
            Some(Op { kind: Kind::Cover { paint, .. }, dst, .. }) => self.memo.start(fast::Ctx::new(0, dst.fmt, dst.fmt, true, paint)),
            Some(Op { kind: Kind::Image { img, paint, over, .. }, dst, .. }) => {
                self.memo.start(fast::Ctx::new(1, dst.fmt, img.fmt, over, paint))
            }
            _ => {}
        }
        self.img_span = None;
        if let Some(Op { kind: Kind::Image { iw, xf, .. }, x0, w, y, .. }) = self.op {
            // A source column that depends on the destination column
            // alone: with m[1] zero, m[1] * fy is a zero and adds nothing
            // to the column (fast.rs), whatever the row.
            if xf.m[1] == 0.0 && xf.m[2] == 0.0 {
                let (mut lo, mut hi) = (i32::MAX, i32::MIN);
                for (i, u) in self.ucol[..w as usize].iter_mut().enumerate() {
                    *u = xf.src(x0 + i as i32, y).0;
                    lo = lo.min(*u);
                    hi = hi.max(*u);
                }
                self.img_span = Some((lo.max(0), hi.saturating_add(1).min(iw)));
            }
        }
        if let Some(op) = &self.op {
            let k = &mut self.prof.kind[op.kind.index()];
            k.0 += 1;
            k.1 += op.w as u64 * (op.y_end - op.y).max(0) as u64;
        }
    }

    /// Decode one FIFO word; an execute word starts an operation.
    fn consume(&mut self, w: u32) {
        if self.d8_left > 0 {
            self.d8_ops[2 - self.d8_left as usize] = w;
            self.d8_left -= 1;
            if self.d8_left == 0 {
                self.op = self.start_draw();
                self.count_op();
                self.img_xform = false;
            }
            return;
        }
        if self.pkt_left > 0 {
            if let Some(r) = self.gpu_reg.get_mut((self.pkt_reg / 4) as usize) {
                *r = w;
            }
            self.pkt_reg += 4;
            self.pkt_left -= 1;
            return;
        }
        match w >> 24 {
            0xa0..=0xaf => {
                self.pkt_reg = w & 0xffff;
                self.pkt_left = ((w >> 16) & 0xfff) + 1;
                if self.pkt_reg == 0x010 {
                    self.dst_fmt_in_208 = self.pkt_left < 3;
                }
                if self.pkt_reg == 0x80c && self.pkt_left == 3 {
                    self.img_xform = true;
                }
            }
            0xda => {
                self.ops += 1;
                self.op = self.start_2d();
                self.count_op();
            }
            0xd8 => {
                self.ops += 1;
                self.d8_left = 2;
            }
            _ => {} // 0, 0x0800xxxx, 0x09000000...: no-ops here
        }
    }

    /// One row of the current operation, or columns `c0..c1` of it for
    /// an image draw (`IMAGE_STEP`); returns its cost.
    fn step_row(&mut self, mem: &mut dyn GuestMem, op: &Op, c0: i32, c1: i32) -> u32 {
        let y = op.y;
        let n = op.w as usize * op.dst.fmt.bpp();
        let addr = op.dst.at(op.x0, y);
        match op.kind {
            Kind::Fill { colour } => {
                raster::fill(&mut self.dbuf[..n], op.dst.fmt, colour);
                let _ = mem.write(addr, &self.dbuf[..n]);
                op.w as u32
            }
            Kind::Blit { src, sx, .. } if src.fmt == op.dst.fmt && !self.reference => {
                // A copy in one format: one move within guest memory.
                let _ = mem.copy(addr, src.at(sx, y + op.sy_off), n, &mut self.sbuf[..n]);
                op.w as u32
            }
            Kind::Blit { src, sx, .. } => {
                let sn = op.w as usize * src.fmt.bpp();
                if mem.read(src.at(sx, y + op.sy_off), &mut self.sbuf[..sn]).is_ok() {
                    raster::convert(&self.sbuf[..sn], src.fmt, &mut self.dbuf[..n], op.dst.fmt);
                    let _ = mem.write(addr, &self.dbuf[..n]);
                }
                op.w as u32
            }
            Kind::Image { .. } | Kind::Cover { .. } => {
                // The piece as an operation of its own, columns c0..c1:
                // for a cover, and an image's first piece, the whole row.
                let piece = Op { x0: op.x0 + c0, w: c1 - c0, ..*op };
                let (op, n, addr) = (&piece, (c1 - c0) as usize * op.dst.fmt.bpp(), op.dst.at(op.x0 + c0, y));
                if mem.read(addr, &mut self.dbuf[..n]).is_err() {
                    return op.w as u32;
                }
                if self.check {
                    self.cbuf[..n].copy_from_slice(&self.dbuf[..n]);
                }
                if let Kind::Cover { slot, .. } = op.kind {
                    self.prof.cover_rows += 1;
                    self.prof.cover_edge_rows += self.cov[slot].n as u64;
                }
                let fast = !self.reference && self.draw_fast(mem, op, n, c0);
                if !fast {
                    draw_reference(&self.cov, mem, op, &mut self.dbuf[..n]);
                } else if self.check {
                    draw_reference(&self.cov, mem, op, &mut self.cbuf[..n]);
                    self.prof.checked_rows += 1;
                    if self.cbuf[..n] != self.dbuf[..n] {
                        self.prof.check_mismatches += 1;
                    }
                }
                let _ = mem.write(addr, &self.dbuf[..n]);
                match op.kind {
                    Kind::Cover { slot, .. } => op.w as u32 * (1 + self.cov[slot].n as u32 / 4),
                    _ => 4 * op.w as u32,
                }
            }
        }
    }

    /// One row of an image draw or cover by `fast`, into `dbuf`: false
    /// if this operation is not one it takes (it then leaves `dbuf` as
    /// it was). `op` is the piece being drawn, whose first column is
    /// column `c0` of the operation `ucol` was made for.
    fn draw_fast(&mut self, mem: &mut dyn GuestMem, op: &Op, n: usize, c0: i32) -> bool {
        let y = op.y;
        match op.kind {
            Kind::Image { img, ih, xf, paint, over, .. } => {
                let Some((ulo, uhi)) = self.img_span else { return false };
                // The source row, the same for the whole row (m[2] zero),
                // read in one piece.
                let v = xf.src(op.x0, y).1;
                if v < 0 || v >= ih || ulo >= uhi {
                    // Nothing of the image on this row.
                    self.prof.image_fast_rows += (c0 == 0) as u64;
                    return true;
                }
                let len = (uhi - ulo) as usize * img.fmt.bpp();
                if mem.read(img.at(ulo, v), &mut self.sbuf[..len]).is_err() {
                    return false;
                }
                let cols = c0 as usize..(c0 + op.w) as usize;
                fast::image_row(&mut self.dbuf[..n], op.dst.fmt, img.fmt, &self.sbuf[..len], ulo, uhi,
                                &self.ucol[cols], paint, over, &mut self.memo);
                self.prof.image_fast_rows += (c0 == 0) as u64;
                true
            }
            Kind::Cover { slot, paint } => {
                let c = &self.cov[slot];
                if !c.fast {
                    self.prof.cover_slow_rows += 1;
                    return false;
                }
                fast::cover_row(&mut self.dbuf[..n], op.dst.fmt, op.x0, y, &c.e[..c.n], paint, &mut self.sweep, &mut self.memo);
                true
            }
            _ => false,
        }
    }

    /// Run queued work until it is done or `budget` is spent (None: no
    /// limit).
    fn run(&mut self, mem: &mut dyn GuestMem, budget: Option<u32>) {
        let t0 = (self.clock)();
        self.run_inner(mem, budget, t0);
        let dt = (self.clock)() - t0;
        self.spent += dt;
        if budget.is_none() {
            self.prof.drains.0 += 1;
            self.prof.drains.1 += dt;
            self.prof.drains.2 = self.prof.drains.2.max(dt);
        } else {
            self.prof.slice_max = self.prof.slice_max.max(dt);
        }
    }

    fn run_inner(&mut self, mem: &mut dyn GuestMem, budget: Option<u32>, t0: u64) {
        let mut spent = 0u32;
        loop {
            if budget.is_some_and(|b| spent >= b || (self.slice_ticks != 0 && (self.clock)() - t0 >= self.slice_ticks)) {
                return;
            }
            if let Some(mut op) = self.op {
                let c0 = op.col;
                let c1 = match op.kind {
                    Kind::Image { .. } => (c0 + self.image_step).min(op.w),
                    _ => op.w,
                };
                let t = (self.clock)();
                spent += self.step_row(mem, &op, c0, c1);
                let dt = (self.clock)() - t;
                let k = op.kind.index();
                self.prof.kind[k].2 += dt;
                if dt > self.prof.step_max[k].0 {
                    self.prof.step_max[k] = (dt, (c1 - c0) as u32);
                }
                if c1 < op.w {
                    op.col = c1;
                } else {
                    op.col = 0;
                    op.y += 1;
                }
                self.op = if op.y < op.y_end { Some(op) } else { None };
                continue;
            }
            if self.q_len == 0 {
                break;
            }
            let w = self.queue[self.q_head];
            self.q_head = (self.q_head + 1) % QUEUE;
            self.q_len -= 1;
            let t = (self.clock)();
            self.consume(w);
            self.prof.decode.0 += 1;
            self.prof.decode.1 += (self.clock)() - t;
            spent += 1;
        }
        if self.busy {
            self.busy = false;
            self.intsts |= INT_DONE;
        }
    }

    /// Whether queued work, or the operation in progress, could draw a
    /// cover from coverage slot `slot`, which now holds the edges for its
    /// old buffer and is about to hold `buf`'s. The queue is decoded
    /// ahead, without effect, as `consume` would take it, following only
    /// the coverage-buffer register (0x020): a draw (0xD8) completing
    /// while it names either buffer counts, cover or not. Queued work
    /// draws into surfaces and reads images and coverage, never the
    /// tessellator's command lists, which the driver writes with the CPU;
    /// so the list read before this check is the list the drained
    /// order would have read.
    fn queue_needs(&self, slot: usize, buf: u32) -> bool {
        let old = self.cov[slot].buf;
        let hit = |r: u32| r != 0 && (r == old || r == buf);
        if let Some(Op { kind: Kind::Cover { slot: s, .. }, .. }) = self.op
            && s == slot {
            return true;
        }
        let (mut pkt_reg, mut pkt_left, mut d8_left) = (self.pkt_reg, self.pkt_left, self.d8_left);
        let mut reg20 = self.gpu_reg[0x020 / 4];
        for k in 0..self.q_len {
            let w = self.queue[(self.q_head + k) % QUEUE];
            if d8_left > 0 {
                d8_left -= 1;
                if d8_left == 0 && hit(reg20) {
                    return true;
                }
            } else if pkt_left > 0 {
                if pkt_reg == 0x020 {
                    reg20 = w;
                }
                pkt_reg += 4;
                pkt_left -= 1;
            } else {
                match w >> 24 {
                    0xa0..=0xaf => {
                        pkt_reg = w & 0xffff;
                        pkt_left = ((w >> 16) & 0xfff) + 1;
                    }
                    0xd8 => d8_left = 2,
                    _ => {}
                }
            }
        }
        false
    }

    /// The tessellator: build the edges of the list at +0x070 into the
    /// coverage slot for its buffer, and report the box.
    fn tess_kick(&mut self, mem: &mut dyn GuestMem) {
        let t = (self.clock)();
        let drained = self.spent;
        self.tess_kick_inner(mem);
        let dt = (self.clock)() - t;
        self.prof.tess.0 += 1;
        self.prof.tess.2 += dt;
        self.prof.kick_max = self.prof.kick_max.max(dt);
        // A drain inside the kick counted itself already.
        self.spent = drained + dt;
    }

    fn tess_kick_inner(&mut self, mem: &mut dyn GuestMem) {
        self.kicks += 1;
        let addr = self.tess_reg[0x070 / 4];
        let mut bytes = [0u8; 4 * 64];
        let mut n = 0;
        // Read in small pieces up to the end marker, so a list near the
        // end of RAM still reads.
        'read: while n < MAX_LIST {
            let k = (MAX_LIST - n).min(64);
            if mem.read(addr + 4 * n as u32, &mut bytes[..4 * k]).is_err() {
                break;
            }
            for i in 0..k {
                let w = u32::from_le_bytes([bytes[4 * i], bytes[4 * i + 1], bytes[4 * i + 2], bytes[4 * i + 3]]);
                if w == 0x1400_0001 {
                    break 'read;
                }
                self.list[n] = w;
                n += 1;
            }
        }
        let words = &self.list[..n];
        // Register writes first (the coverage buffer and matrix lead the
        // list, but order does not matter to the geometry).
        let mut i = 0;
        while i < n {
            let x = words[i];
            if x >> 24 == 0x19 {
                let cnt = ((x >> 16) & 0xff) as usize + 1;
                for k in 0..cnt.min(n - i - 1) {
                    self.tl_reg[((((x & 0xffff) + 4 * k as u32) & 0x3fff) / 4) as usize] = words[i + 1 + k];
                }
                i += 1 + cnt;
            } else {
                i += 1;
            }
        }
        let tl = |r: u32| f32::from_bits(self.tl_reg[(r / 4) as usize]);
        let m = [tl(0x3110), tl(0x3114), tl(0x3118), tl(0x3120), tl(0x3124), tl(0x3128)];
        let buf = self.tl_reg[0x2078 / 4];
        // The driver ping-pongs two coverage buffers; a slot per address.
        let slot = self
            .cov
            .iter()
            .position(|c| c.buf == buf)
            .or_else(|| self.cov.iter().rposition(|c| c.buf == 0))
            .unwrap_or(0);
        // Queued work runs first if any of it could draw from the slot
        // about to be rebuilt, so every cover keeps the edges it had in
        // program order (`queue_needs`). The driver ping-pongs two
        // coverage buffers, so the glyph queued before this one is drawn
        // from the other and the queue can wait: a drain on every kick
        // ran the last glyph's cover, and with batching often a blit or
        // a fill queued behind it, inside the kick's trap.
        if self.op.is_some() || self.q_len != 0 {
            if self.queue_needs(slot, buf) {
                self.run(mem, None);
            } else {
                self.prof.kicks_undrained += 1;
            }
        }
        let words = &self.list[..n];
        let c = &mut self.cov[slot];
        c.buf = buf;
        if self.reference {
            let mut sink = raster::EdgeSink::new(m, &mut c.e);
            raster::tessellate(words, &mut sink);
            (c.n, c.fast) = (sink.n, false);
        } else {
            // Flattened without the translation, which is added after:
            // from the cache when this shape was drawn lately, anywhere.
            let lin = [m[0], m[1], m[3], m[4]].map(f32::to_bits);
            let g = fast::TessCache::geometry(words);
            if let Some(n) = self.tess_cache.get(&lin, g, &mut c.e) {
                c.n = n;
            } else {
                let mut sink = raster::EdgeSink::new(m, &mut c.e);
                sink.split = true;
                raster::tessellate(words, &mut sink);
                c.n = sink.n;
                fast::sort(&mut c.e[..c.n]);
                self.tess_cache.put(&lin, g, &c.e[..c.n]);
            }
            raster::translate(&mut c.e[..c.n], m[2], m[5]);
            c.fast = fast::sweepable(&c.e[..c.n]);
            if !c.fast {
                // Out of the fast sweep's range: the reference draws it,
                // from edges in the reference's own order (which can
                // matter to it when a crossing is NaN).
                let mut sink = raster::EdgeSink::new(m, &mut c.e);
                raster::tessellate(words, &mut sink);
                c.n = sink.n;
            }
        }
        self.prof.tess.1 += c.n as u64;
        let clip = self.tl_reg[0x2090 / 4];
        let (cw, ch) = ((clip >> 16) as i32, (clip & 0xffff) as i32);
        let bb = if c.fast { fast::bbox(&c.e[..c.n], cw, ch) } else { raster::bbox(&c.e[..c.n], cw, ch) };
        if self.check && !self.reference {
            // A fresh flattening by the reference, set beside this one as
            // a set of edges (their order is the sweep's own), and the
            // box by the reference.
            let mut sink = raster::EdgeSink::new(m, &mut self.check_e);
            raster::tessellate(words, &mut sink);
            let n = sink.n;
            let bits = |e: &Edge| [e.x0, e.y0, e.x1, e.y1].map(f32::to_bits);
            self.check_e2[..c.n].copy_from_slice(&c.e[..c.n]);
            self.check_e[..n].sort_unstable_by_key(bits);
            self.check_e2[..c.n].sort_unstable_by_key(bits);
            let same = n == c.n
                && self.check_e[..n].iter().zip(&self.check_e2[..n]).all(|(a, b)| bits(a) == bits(b))
                && raster::bbox(&self.check_e[..n], cw, ch) == bb;
            self.prof.checked_kicks += 1;
            self.prof.check_kick_mismatches += !same as u64;
        }
        match bb {
            Some((x0, y0, x1, y1)) => {
                self.tess_reg[0x09c / 4] = (x0 as u32) << 16 | y0 as u32;
                self.tess_reg[0x098 / 4] = (x1 as u32) << 16 | y1 as u32;
            }
            None => {
                self.tess_reg[0x098 / 4] = 0;
                self.tess_reg[0x09c / 4] = 0x07ff_07ff;
            }
        }
        self.tess_reg[0x0fc / 4] = 0;
    }
}

/// One row of an image draw or cover by `raster`, the definition.
fn draw_reference(cov: &[Coverage], mem: &mut dyn GuestMem, op: &Op, row: &mut [u8]) {
    let y = op.y;
    match op.kind {
        Kind::Image { img, iw, ih, xf, paint, over } => {
            let bpp = img.fmt.bpp();
            raster::image_row(row, op.dst.fmt, op.x0, y, &xf, paint, over, |u, v| {
                if u < 0 || v < 0 || u >= iw || v >= ih {
                    return None;
                }
                let mut px = [0u8; 4];
                mem.read(img.at(u, v), &mut px[..bpp]).ok()?;
                Some(raster::load(img.fmt, &px))
            });
        }
        Kind::Cover { slot, paint } => {
            let c = &cov[slot];
            raster::cover_row(row, op.dst.fmt, op.x0, y, &c.e[..c.n], paint);
        }
        _ => {}
    }
}

impl Device for OpenVg {
    fn name(&self) -> &'static str {
        "openvg"
    }

    fn read(&mut self, _ctx: &Ctx, offset: u32, size: u8) -> u32 {
        if offset < TESS_SIZE {
            return self.tess_reg[(offset / 4) as usize] >> (8 * (offset & 3));
        }
        let Some(o) = offset.checked_sub(CTRL) else { return 0 };
        match o {
            INTSTS => self.intsts,
            INTEN => self.inten,
            _ => {
                let mut v = 0u32;
                for i in 0..size as usize {
                    v |= (*self.ctrl.get(o as usize + i).unwrap_or(&0) as u32) << (8 * i);
                }
                v
            }
        }
    }

    fn write(&mut self, ctx: &Ctx, offset: u32, size: u8, value: u32) {
        if offset < TESS_SIZE {
            self.tess_reg[(offset / 4) as usize] = value;
            if offset == 0 && value == 7 {
                self.kick = true;
            }
            return;
        }
        let Some(o) = offset.checked_sub(CTRL) else { return };
        match o {
            CMD => {
                self.words += 1;
                if self.q_len < QUEUE {
                    self.queue[(self.q_head + self.q_len) % QUEUE] = value;
                    self.q_len += 1;
                    self.prof.max_queue = self.prof.max_queue.max(self.q_len);
                }
                if !self.busy {
                    self.start_at = ctx.now_ns + self.batch_ns;
                }
                self.busy = true;
            }
            INTEN => self.inten = value,
            INTCLR => self.intsts &= !value,
            INTSTS => {} // read-only; the driver acknowledges through INTCLR
            _ => {
                for i in 0..size as usize {
                    if let Some(b) = self.ctrl.get_mut(o as usize + i) {
                        *b = (value >> (8 * i)) as u8;
                    }
                }
            }
        }
    }

    fn update(&mut self, ctx: &Ctx, io: &mut Io) {
        self.last_now = ctx.now_ns;
        if self.stopped {
            return;
        }
        if self.kick {
            self.kick = false;
            self.tess_kick(io.mem);
        }
        // A queue past half full is catching up with a driver that writes
        // faster than the budget: drain it rather than ever drop a word.
        let budget = if self.q_len > QUEUE / 2 { None } else { Some(self.budget) };
        if self.busy && (ctx.now_ns >= self.start_at || budget.is_none()) {
            self.run(io.mem, budget);
        }
        let level = self.intsts & self.inten != 0;
        if self.driven != Some(level) {
            self.driven = Some(level);
            self.prof.irqs += level as u64;
            io.irq.set_level(self.irq, level);
        }
    }

    fn next_event_ns(&self) -> Option<u64> {
        (self.busy() && !self.stopped).then_some(if self.last_now < self.start_at { self.start_at } else { self.last_now + self.slice_ns + SLICE_NS })
    }
}

#[cfg(test)]
mod tests {
    /// The swept row and the per-pixel samples agree exactly, on closed
    /// polygons with fractional vertices in both windings, including
    /// vertices and crossings that land on sample positions.
    #[test]
    fn swept_coverage_matches_per_pixel_coverage() {
        use super::raster::{coverage, cover_row, Edge, Fmt};
        let mut seed = 0x1234_5678u32;
        let mut rnd = |m: u32| {
            seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            (seed >> 8) % m
        };
        for case in 0..40 {
            let n = 3 + rnd(40) as usize;
            let pts: Vec<(f32, f32)> = (0..n)
                .map(|_| {
                    let q = if case % 3 == 0 { 8.0 } else { 64.0 };
                    (rnd(40 * q as u32) as f32 / q, rnd(24 * q as u32) as f32 / q)
                })
                .collect();
            let edges: Vec<Edge> = (0..n)
                .map(|k| {
                    let (a, b) = (pts[k], pts[(k + 1) % n]);
                    Edge { x0: a.0, y0: a.1, x1: b.0, y1: b.1 }
                })
                .collect();
            for y in 0..24 {
                let mut hits = [0u8; 40];
                assert!(super::raster::row_hits_for_test(&edges, 0, y, &mut hits));
                for x in 0..40 {
                    assert_eq!(hits[x] as u32, coverage(&edges, x as i32, y), "case {case} at ({x}, {y})");
                }
                // And through cover_row: same pixels as painting by coverage.
                let mut a = [0u8; 80];
                cover_row(&mut a, Fmt::Rgb565, 0, y, &edges, [1.0; 4]);
                let painted = a.chunks(2).filter(|p| p != &[0, 0]).count();
                assert_eq!(painted, (0..40).filter(|&x| coverage(&edges, x, y) != 0).count());
            }
        }
    }

    extern crate std;
    use super::raster::*;
    use super::*;
    use hv_core::mmio::testkit::{Irqs, Ram};
    use std::boxed::Box;
    use std::vec::Vec;

    const RAM: u32 = 0x2000_0000;
    const FB: u32 = RAM + 0x1000;
    const IRQ: u32 = 130;

    struct Rig {
        vg: Box<OpenVg>,
        irq: Irqs,
        ram: Ram,
        now: u64,
    }

    impl Rig {
        fn new() -> Rig {
            Rig { vg: Box::new(OpenVg::new(IRQ)), irq: Irqs::default(), ram: Ram::new(RAM, 0x8_0000), now: 0 }
        }
        fn upd(&mut self) {
            let c = Ctx { now_ns: self.now };
            self.vg.update(&c, &mut Io { irq: &mut self.irq, mem: &mut self.ram });
        }
        fn wr(&mut self, off: u32, v: u32) {
            self.vg.write(&Ctx { now_ns: self.now }, off, 4, v);
            self.upd();
        }
        fn rd(&mut self, off: u32) -> u32 {
            let v = self.vg.read(&Ctx { now_ns: self.now }, off, 4);
            self.upd();
            v
        }
        fn fifo(&mut self, words: &[u32]) {
            for &w in words {
                self.wr(CTRL + CMD, w);
            }
        }
        /// A register packet: header, then the data words.
        fn pkt(&mut self, reg: u32, data: &[u32]) {
            self.fifo(&[0xa000_0000 | ((data.len() as u32 - 1) << 16) | reg]);
            self.fifo(data);
        }
        fn settle(&mut self) {
            while let Some(t) = self.vg.next_event_ns() {
                self.now = t;
                self.upd();
            }
        }
        fn px16(&self, addr: u32) -> u16 {
            let o = (addr - RAM) as usize;
            u16::from_le_bytes([self.ram.bytes[o], self.ram.bytes[o + 1]])
        }
        fn poke(&mut self, addr: u32, bytes: &[u8]) {
            let o = (addr - RAM) as usize;
            self.ram.bytes[o..o + bytes.len()].copy_from_slice(bytes);
        }
        /// A 64x32 RGB565 destination, stride 128 bytes.
        fn dst565(&mut self) {
            self.pkt(0x010, &[FB, 128, 3]);
        }
    }

    #[test]
    fn bring_up_waits_are_released_by_int0() {
        let mut r = Rig::new();
        r.wr(CTRL + INTEN, 0x74f);
        assert!(!r.irq.high(IRQ));
        // The bring-up's first command list (any words): done, both bits,
        // once the engine has taken it up.
        r.fifo(&[0, 0x0800_0000]);
        assert!(!r.irq.high(IRQ), "not before the batch window");
        r.settle();
        assert!(r.irq.high(IRQ));
        assert_eq!(r.rd(CTRL + INTSTS) & INT_DONE, INT_DONE);
        // The ISR: read status, ack it through INTCLR.
        let st = r.rd(CTRL + INTSTS);
        r.wr(CTRL + INTCLR, st);
        assert!(!r.irq.high(IRQ));
        r.upd();
        assert!(!r.irq.high(IRQ), "no re-raise without new work");
        assert_eq!(r.vg.next_event_ns(), None);
    }

    /// Words written close together are taken up together, and complete
    /// once: one INT0 for the burst, not one per word, which cost the
    /// guest an interrupt and its handler's four traps a word.
    #[test]
    fn a_burst_of_words_completes_once() {
        let mut r = Rig::new();
        r.wr(CTRL + INTEN, 0x74f);
        for k in 0..20 {
            r.now += 1_500;
            r.wr(CTRL + CMD, if k % 2 == 0 { 0xa000_0110 } else { 0 });
            assert!(!r.irq.high(IRQ));
        }
        assert_eq!(r.vg.next_event_ns(), Some(1_500 + BATCH_NS));
        r.settle();
        assert!(r.irq.high(IRQ));
        assert_eq!(r.vg.prof.irqs, 1);
        // With no batching, as before: done after every word.
        r.wr(CTRL + INTCLR, INT_DONE);
        r.vg.set_batch(0);
        r.wr(CTRL + CMD, 0);
        assert!(r.irq.high(IRQ));
    }

    /// A 1x1 fill - the smallest rectangle the size register can encode
    /// (`w = (size >> 16) + 1`, `h = (size & 0xffff) + 1`, so neither
    /// field can reach 0) - completes and raises INT0 exactly as a large
    /// one does: completion is "the queue has drained" (`run_inner`),
    /// which does not depend on how much work a row cost.
    #[test]
    fn fill_1x1_completes_and_raises_int0() {
        let mut r = Rig::new();
        r.wr(CTRL + INTEN, INT_DONE);
        r.dst565();
        r.pkt(0x814, &[0, 0, 0]); // size 0 => 1x1, at (0,0), src (0,0)
        r.pkt(0x80c, &[0xf800, 0]); // red, raw RGB565
        r.pkt(0x110, &[0]); // fill, not blit
        r.fifo(&[0xda00_0000, 0]);
        r.settle();
        assert_eq!(r.px16(FB), 0xf800, "the one pixel was drawn");
        assert!(r.irq.high(IRQ), "a 1x1 fill batch must raise INT0");
    }

    /// A 1x1 blit between formats (so the slower, converting path runs,
    /// not the same-format memmove): same claim as the fill above.
    #[test]
    fn blit_1x1_completes_and_raises_int0() {
        let mut r = Rig::new();
        r.wr(CTRL + INTEN, INT_DONE);
        r.dst565();
        let src = RAM + 0x4_0000;
        r.poke(src, &[0x00, 0x00, 0xff, 0xff]); // one opaque-red ARGB32 pixel (LE a,r,g,b)
        r.pkt(0x200, &[src, 4, 0x41]);
        r.pkt(0x814, &[0, 0, 0]); // 1x1 at (0,0)
        r.pkt(0x110, &[1]); // blit, not fill
        r.fifo(&[0xda00_0000, 0]);
        r.settle();
        assert_eq!(r.px16(FB), 0xf800, "converted to RGB565");
        assert!(r.irq.high(IRQ), "a 1x1 blit batch must raise INT0");
    }

    /// The regression the 1x1 tests above guard against: a normal-sized
    /// fill (the common case every other test here already draws) must
    /// keep completing and raising INT0 once a size is no longer special.
    #[test]
    fn a_normal_sized_fill_still_completes_and_raises_int0() {
        let mut r = Rig::new();
        r.wr(CTRL + INTEN, INT_DONE);
        r.dst565();
        r.pkt(0x814, &[(31 << 16) | 15, 0, 0]); // 32x16 at (0,0)
        r.pkt(0x80c, &[0xf800, 0]);
        r.pkt(0x110, &[0]);
        r.fifo(&[0xda00_0000, 0]);
        r.settle();
        assert_eq!(r.px16(FB + 15 * 128 + 62), 0xf800, "the far corner was drawn");
        assert!(r.irq.high(IRQ), "a normal-sized fill batch must still raise INT0");
    }

    /// INTSTS still gets the completion bits with INTEN masking them off
    /// (the work still happened; the driver just is not told), and the
    /// GIC line only rises once the mask is lifted - not retroactively.
    #[test]
    fn int0_is_not_raised_while_inten_masks_it() {
        let mut r = Rig::new();
        r.dst565();
        r.pkt(0x814, &[0, 0, 0]);
        r.pkt(0x80c, &[0xf800, 0]);
        r.pkt(0x110, &[0]);
        r.fifo(&[0xda00_0000, 0]);
        r.settle();
        assert_eq!(r.px16(FB), 0xf800, "drawing does not depend on INTEN");
        assert_eq!(r.rd(CTRL + INTSTS) & INT_DONE, INT_DONE, "the batch completed");
        assert!(!r.irq.high(IRQ), "INTEN was never set: the GIC line must stay low");
        r.wr(CTRL + INTEN, INT_DONE);
        assert!(r.irq.high(IRQ), "unmasking a pending completion raises it");
    }

    /// 0-size for a fill or blit is unreachable (the size register's
    /// fields are stored as `n - 1`, so the minimum either decodes to is
    /// 1): the degenerate case the hardware can actually receive is a
    /// `0xD8` draw (image or cover) whose box collapses, decoded from two
    /// corner points rather than a size and so able to describe an empty
    /// or inverted rectangle. `start_draw` drops it (`x1 <= x0 || y1 <=
    /// y0`) the same way it drops a cover naming a buffer with no
    /// coverage built for it just below: nothing is drawn, but the words
    /// are still consumed, so the batch still drains and INT0 still
    /// rises - a silicon engine given a no-op draw would not refuse to
    /// finish it either.
    #[test]
    fn a_degenerate_zero_size_draw_is_dropped_but_the_batch_still_completes() {
        let mut r = Rig::new();
        r.wr(CTRL + INTEN, INT_DONE);
        r.dst565();
        r.pkt(0x020, &[0]); // no coverage slot holds buffer 0: the lookup fails
        r.pkt(0x0f0, &[f(1.0), f(1.0), f(1.0), f(1.0)]);
        r.fifo(&[0xd800_0000, (5 << 16) | 5, (4 << 16) | 4, 0]); // (x1,y1) decodes to (5,5): x1<=x0, y1<=y0
        r.settle();
        assert_eq!(r.px16(FB + 5 * 128 + 10), 0, "nothing was drawn");
        assert!(r.irq.high(IRQ), "a dropped degenerate draw must still complete its batch");
    }

    #[test]
    #[allow(clippy::identity_op)] // `| 0` spells the packet's zero fields
    fn fill_then_blit_with_conversion() {
        let mut r = Rig::new();
        r.dst565();
        r.pkt(0x814, &[(9 << 16) | 3, (2 << 16) | 1, 0]); // 10x4 at (2,1)
        r.pkt(0x80c, &[0xf800, 0]); // red, raw RGB565
        r.pkt(0x110, &[0]);
        r.fifo(&[0xda00_0000]);
        r.settle();
        assert_eq!(r.px16(FB + 128 + 4), 0xf800);
        assert_eq!(r.px16(FB + 4 * 128 + 2 * 11), 0xf800);
        assert_eq!(r.px16(FB + 128 + 2), 0, "left of the rectangle");
        assert_eq!(r.px16(FB + 5 * 128 + 4), 0, "below it");
        // Blit 2x1 ARGB32 (opaque green, opaque white) to (0,0).
        let src = RAM + 0x4_0000;
        r.poke(src, &[0, 0xff, 0, 0xff, 0xff, 0xff, 0xff, 0xff]);
        r.pkt(0x200, &[src, 8, 0x41]);
        r.pkt(0x814, &[(1 << 16) | 0, 0, 0]);
        r.pkt(0x110, &[1]);
        r.fifo(&[0xda00_0000]);
        r.settle();
        assert_eq!(r.px16(FB), 0x07e0);
        assert_eq!(r.px16(FB + 2), 0xffff);
    }

    #[test]
    fn long_work_is_split_across_updates() {
        let mut r = Rig::new();
        r.vg.set_budget(64 * 4); // four rows of 64 per slice
        r.wr(CTRL + INTEN, 1);
        r.dst565();
        r.pkt(0x814, &[(63 << 16) | 31, 0, 0]);
        r.pkt(0x80c, &[0x001f, 0]);
        r.pkt(0x110, &[0]);
        // The set-up packets completed (and raised INT0); acknowledge them.
        r.wr(CTRL + INTCLR, INT_DONE);
        r.wr(CTRL + CMD, 0xda00_0000);
        let mut slices = 0;
        while let Some(t) = r.vg.next_event_ns() {
            assert!(!r.irq.high(IRQ), "not done until the last row");
            assert_eq!(t, r.now + SLICE_NS);
            r.now = t;
            r.upd();
            slices += 1;
        }
        assert!(slices >= 7, "32 rows in slices of ~4: {slices}");
        assert!(r.irq.high(IRQ));
        assert_eq!(r.px16(FB + 31 * 128 + 126), 0x001f);
    }

    /// An image row drawn in pieces, each piece in an update of its own
    /// (a slice ending inside a row), draws what the reference draws in
    /// whole rows: the pieces are seamless, for every piece width.
    #[test]
    fn image_rows_in_pieces_draw_what_whole_rows_draw() {
        let setup = |r: &mut Rig| {
            let img = RAM + 0x4_0000;
            let pixels: Vec<u8> = (0..60 * 2 * 24).map(|i| (i * 37 % 251) as u8).collect();
            r.poke(img, &pixels);
            r.pkt(0x010, &[FB, 128, 3]);
            r.pkt(0x200, &[img, 120, 3, 0, (59 << 16) | 23]);
            r.pkt(0x21c, &[f(-1.0), f(0.0)]); // mirrored
            r.pkt(0x238, &[f(0.0), f(0.5)]);
            r.pkt(0x0f0, &[f(0.75), f(1.0), f(0.5), f(1.0)]);
            r.pkt(0x8000, &[0xd002_01d2]);
            r.pkt(0x110, &[1]);
            r.pkt(0x80c, &[f(59.0), f(0.0), f(1.0)]);
            r.fifo(&[0xd800_0000, (2 << 16) | 3, (62 << 16) | 27]);
        };
        let mut whole = Rig::new();
        whole.vg.reference = true;
        setup(&mut whole);
        whole.settle();
        // The box is inclusive: 61 columns, 25 rows.
        for step in [1, 7, 60, 61, 128] {
            let mut r = Rig::new();
            r.vg.check = true;
            r.vg.set_image_step(step);
            r.vg.set_budget(1);
            setup(&mut r);
            let mut updates = 0;
            while let Some(t) = r.vg.next_event_ns() {
                r.now = t;
                r.upd();
                updates += 1;
            }
            assert!(r.ram.bytes == whole.ram.bytes, "pieces of {step}: RAM differs");
            assert_eq!(r.vg.prof.image_fast_rows, 25, "pieces of {step}: rows by the fast path");
            assert_eq!(r.vg.prof.check_mismatches, 0);
            // 25 rows of 61, a piece an update.
            assert!(updates >= 25 * 61usize.div_ceil(step as usize), "pieces of {step}: {updates} updates");
        }
    }

    /// A slice ends when its host time is spent, whatever its units, and
    /// the next is asked for a gap after the slice can have ended.
    #[test]
    fn slices_are_bounded_by_host_time() {
        use core::sync::atomic::{AtomicU64, Ordering};
        static T: AtomicU64 = AtomicU64::new(0);
        // Every reading of the clock is one tick later.
        fn tick() -> u64 {
            T.fetch_add(1, Ordering::Relaxed)
        }
        let mut r = Rig::new();
        r.vg.clock = tick;
        r.vg.set_slice_time(12, 7_000);
        r.dst565();
        r.pkt(0x814, &[(63 << 16) | 31, 0, 0]);
        r.pkt(0x80c, &[0x001f, 0]);
        r.pkt(0x110, &[0]);
        r.fifo(&[0xda00_0000]);
        let mut slices = 0;
        while let Some(t) = r.vg.next_event_ns() {
            if slices > 0 {
                assert_eq!(t, r.now + 7_000 + SLICE_NS);
            }
            r.now = t;
            r.upd();
            slices += 1;
        }
        // 32 rows of 64 (2,048 units, one slice by units alone), a few
        // rows per 12 ticks.
        assert!(slices >= 8, "{slices} slices");
        assert_eq!(r.px16(FB + 31 * 128 + 126), 0x001f);
    }

    fn f(x: f32) -> u32 {
        x.to_bits()
    }

    #[test]
    fn glyph_path_through_the_tessellator_and_cover() {
        let mut r = Rig::new();
        // A tessellator list in RAM: identity matrix, coverage buffer,
        // clip 64x32, then a 10x10 square at (4,4) as MOVE_TO + 3 LINE_TO
        // (+ an implicit close), then the end marker.
        let cov = RAM + 0x6_0000;
        let list: Vec<u32> = std::vec![
            0x1902_3110,
            f(1.0),
            f(0.0),
            f(0.0),
            0x1902_3120,
            f(0.0),
            f(1.0),
            f(0.0),
            0x1900_2078,
            cov,
            0x1900_2090,
            (64 << 16) | 32,
            0x5800_0002,
            f(4.0),
            f(4.0),
            0x5800_0004,
            f(14.0),
            f(4.0),
            0x5800_0005, // LINE_TO relative: (0, +10)
            f(0.0),
            f(10.0),
            0x5800_0004,
            f(4.0),
            f(14.0),
            0x1400_0001,
        ];
        let at = RAM + 0x5_0000;
        let bytes: Vec<u8> = list.iter().flat_map(|w| w.to_le_bytes()).collect();
        r.poke(at, &bytes);
        r.wr(0x070, at);
        r.wr(0x000, 7);
        assert_eq!(r.rd(0x09c), (4 << 16) | 4, "box min");
        assert_eq!(r.rd(0x098), (14 << 16) | 14, "box max, exclusive");
        // The cover draw: paint opaque white, coverage buffer in 0x020.
        r.dst565();
        r.pkt(0x020, &[cov]);
        r.pkt(0x0f0, &[f(1.0), f(1.0), f(1.0), f(1.0)]);
        r.fifo(&[0xd800_0000, (4 << 16) | 4, (13 << 16) | 13]);
        r.settle();
        assert_eq!(r.px16(FB + 4 * 128 + 8), 0xffff, "inside");
        assert_eq!(r.px16(FB + 13 * 128 + 26), 0xffff, "last pixel inside");
        assert_eq!(r.px16(FB + 14 * 128 + 28), 0, "outside");
        assert_eq!(r.px16(FB + 3 * 128 + 8), 0);
    }

    #[test]
    fn a8_image_draw_tinted_by_paint() {
        let mut r = Rig::new();
        // A 2x2 A8 image: opaque, clear / clear, opaque.
        let img = RAM + 0x4_0000;
        r.poke(img, &[0xff, 0, 0, 0, 0, 0xff]);
        r.dst565();
        r.pkt(0x200, &[img, 4, 0x0b, 0, (1 << 16) | 1]);
        r.pkt(0x21c, &[f(1.0), f(0.0)]);
        r.pkt(0x238, &[f(0.0), f(1.0)]);
        r.pkt(0x0f0, &[f(1.0), f(0.0), f(1.0), f(0.0)]); // green paint
        r.pkt(0x8000, &[0xd002_01d2]); // MULTIPLY
        r.pkt(0x110, &[1]); // source-over
        r.pkt(0x80c, &[f(0.0), f(0.0), f(1.0)]);
        r.fifo(&[0xd800_0000, (10 << 16) | 5, (11 << 16) | 6]);
        r.settle();
        let p = |x: u32, y: u32| FB + y * 128 + 2 * x;
        assert_eq!(r.px16(p(10, 5)), 0x07e0);
        assert_eq!(r.px16(p(11, 5)), 0);
        assert_eq!(r.px16(p(11, 6)), 0x07e0);
        assert_eq!(r.px16(p(12, 5)), 0, "outside the cover box");
    }

    /// An image draw whose source is in RAM outside the SoC, as the
    /// IC-9700 keeps the ARGB pieces of its buttons (the FIL box, the TX
    /// box, the BSR and MENU keys) in its CS3 SDRAM at 0x0c000000: through
    /// the hypervisor's bus map the pixels arrive; through a map without
    /// that window - the bus masters' view until 23 Nov - the read fails
    /// and the engine draws nothing, which is what the radio showed.
    #[test]
    fn image_from_external_ram_is_drawn() {
        use hv_core::mmio::testkit::Mapped;
        use hv_core::mmio::BusMap;
        const EXT: &[(u32, u32)] = &[(0x0c00_0000, 8 << 20)];
        let map = BusMap { ram: (RAM, 0x8_0000, 0x10_0000), flash: (0x1800_0000, 0, 0), ext: EXT, ext_pa: 0x20_0000, ext_align: 2 << 20 };
        let draw = |map: BusMap<'static>| {
            let mut mem = Mapped::new(map, 0x10_0000, 0x90_0000);
            // A 2x2 ARGB32 image at the address the firmware used for one
            // (QEMU's FIFO trace): opaque grey, clear / clear, opaque red.
            let img = 0x0c04_0480u32;
            let px: [u32; 4] = [0xff80_8080, 0, 0, 0xffff_0000];
            let bytes: Vec<u8> = px.iter().flat_map(|p| p.to_le_bytes()).collect();
            if let Ok(r) = mem.range(img, 16, true) {
                mem.bytes[r].copy_from_slice(&bytes);
            }
            let mut vg = Box::new(OpenVg::new(IRQ));
            vg.set_batch(0);
            let mut irq = Irqs::default();
            let mut words = Vec::new();
            let mut pkt = |reg: u32, data: &[u32]| {
                words.push(0xa000_0000 | ((data.len() as u32 - 1) << 16) | reg);
                words.extend_from_slice(data);
            };
            pkt(0x010, &[FB, 128, 3]);
            pkt(0x200, &[img, 8, 0x41, 0, (1 << 16) | 1]);
            pkt(0x21c, &[f(1.0), f(0.0)]);
            pkt(0x238, &[f(0.0), f(1.0)]);
            pkt(0x8000, &[0x6100_0092]); // NORMAL: the image's own colour
            pkt(0x110, &[1]); // source-over
            pkt(0x80c, &[f(0.0), f(0.0), f(1.0)]);
            words.extend_from_slice(&[0xd800_0000, (4 << 16) | 2, (5 << 16) | 3]);
            for w in words {
                vg.write(&Ctx { now_ns: 0 }, CTRL + CMD, 4, w);
                vg.update(&Ctx { now_ns: 0 }, &mut Io { irq: &mut irq, mem: &mut mem });
            }
            let mut out = [0u16; 4];
            for (k, (x, y)) in [(4u32, 2u32), (5, 2), (4, 3), (5, 3)].into_iter().enumerate() {
                let mut b = [0u8; 2];
                mem.read(FB + y * 128 + 2 * x, &mut b).unwrap();
                out[k] = u16::from_le_bytes(b);
            }
            out
        };
        assert_eq!(draw(map), [0x8410, 0, 0, 0xf800]);
        assert_eq!(draw(BusMap { ext: &[], ..map }), [0; 4], "without the window: nothing, as before");
    }

    /// Random drawing - fills, blits between formats, image draws under
    /// translations, scales, flips and (by the reference only) rotations,
    /// glyph-like paths through the tessellator and their covers, in all
    /// three formats, over and replace, with random paint - run on an
    /// engine with the fast paths and on one drawing by `raster` alone.
    /// Guest RAM must come out the same to the byte.
    #[test]
    fn fast_paths_draw_what_the_reference_draws() {
        let mut seed = 0x0dd5_eed5u32;
        let mut rnd = |m: u32| {
            seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            (seed >> 8) % m
        };
        let fmts = [3u32, 0x0b, 0x41];
        let bpp = |f: u32| match f {
            3 => 2,
            0x0b => 1,
            _ => 4,
        };
        let mut a = Rig::new();
        let mut b = Rig::new();
        // Image rows in pieces narrower than most of the draws below, so
        // the pieces' seams are compared too.
        a.vg.set_image_step(7);
        // The engine as it was: the reference raster, every word taken up
        // as it is written (so kicks and covers in program order).
        b.vg.reference = true;
        b.vg.set_batch(0);
        // The board's checking mode, run here too: it must find nothing.
        a.vg.check = true;
        let init: Vec<u8> = (0..0x8_0000).map(|_| rnd(256) as u8).collect();
        a.ram.bytes.copy_from_slice(&init);
        b.ram.bytes.copy_from_slice(&init);
        let both = |a: &mut Rig, b: &mut Rig, off: u32, v: u32| {
            a.wr(off, v);
            b.wr(off, v);
        };
        let mut fast_rows = 0;
        let mut last_list: Vec<u32> = Vec::new();
        for step in 0..400 {
            let mut words: Vec<(u32, u32)> = Vec::new();
            let mut fifo = |w: &[u32]| words.extend(w.iter().map(|&w| (CTRL + CMD, w)));
            let pkt = |fifo: &mut dyn FnMut(&[u32]), reg: u32, data: &[u32]| {
                fifo(&[0xa000_0000 | ((data.len() as u32 - 1) << 16) | reg]);
                fifo(data);
            };
            // A 64x40 destination in a random format.
            let df = fmts[rnd(3) as usize];
            let dst = FB + 0x8000 * rnd(4);
            pkt(&mut fifo, 0x010, &[dst, 64 * bpp(df), df]);
            let pv = |rnd: &mut dyn FnMut(u32) -> u32| match rnd(4) {
                0 => f(1.0),
                1 => f(0.0),
                _ => f(rnd(1001) as f32 / 1000.0),
            };
            let paint = [pv(&mut rnd), pv(&mut rnd), pv(&mut rnd), pv(&mut rnd)];
            pkt(&mut fifo, 0x0f0, &paint);
            pkt(&mut fifo, 0x110, &[rnd(2)]);
            match step % 4 {
                0 => {
                    let size = (rnd(40) << 16) | rnd(30);
                    pkt(&mut fifo, 0x814, &[size, (rnd(20) << 16) | rnd(10), (rnd(20) << 16) | rnd(10)]);
                    pkt(&mut fifo, 0x80c, &[rnd(u32::MAX), 0]);
                    if rnd(3) == 0 {
                        // Within the destination itself (a scroll): rows overlap.
                        pkt(&mut fifo, 0x200, &[dst, 64 * bpp(df), df]);
                    } else {
                        let sf = fmts[rnd(3) as usize];
                        pkt(&mut fifo, 0x200, &[RAM + 0x4_0000 + 0x8000 * rnd(2), 64 * bpp(sf), sf]);
                    }
                    fifo(&[0xda00_0000]);
                }
                1 | 2 => {
                    let sf = fmts[rnd(3) as usize];
                    let (iw, ih) = (1 + rnd(48), 1 + rnd(30));
                    let img = RAM + 0x4_0000 + 0x8000 * rnd(2);
                    pkt(&mut fifo, 0x200, &[img, 64 * bpp(sf), sf, 0, ((iw - 1) << 16) | (ih - 1)]);
                    let scale = |rnd: &mut dyn FnMut(u32) -> u32| [1.0f32, -1.0, 0.5, 2.0, 0.37, 1.7][rnd(6) as usize];
                    let (sx, sy) = (scale(&mut rnd), scale(&mut rnd));
                    let zero = |rnd: &mut dyn FnMut(u32) -> u32| if rnd(2) == 0 { 0.0f32 } else { -0.0 };
                    let rot = rnd(8) == 0;
                    let (m1, m2) = if rot { (0.3f32, -0.2f32) } else { (zero(&mut rnd), zero(&mut rnd)) };
                    pkt(&mut fifo, 0x21c, &[f(sx), f(m1)]);
                    pkt(&mut fifo, 0x238, &[f(m2), f(sy)]);
                    pkt(&mut fifo, 0x8000, &[if rnd(2) == 0 { 0x6100_0092 } else { 0xd002_01d2 }]);
                    let t = |rnd: &mut dyn FnMut(u32) -> u32| match rnd(4) {
                        0 => 0.0f32,
                        1 => -0.0,
                        2 => rnd(40) as f32 - 10.0,
                        _ => rnd(4000) as f32 / 100.0 - 10.0,
                    };
                    pkt(&mut fifo, 0x80c, &[f(t(&mut rnd)), f(t(&mut rnd)), f(1.0)]);
                    let (x0, y0) = (rnd(30), rnd(20));
                    fifo(&[0xd800_0000, (x0 << 16) | y0, ((x0 + rnd(40)) << 16) | (y0 + rnd(20))]);
                }
                _ if rnd(2) == 0 && !last_list.is_empty() => {
                    // The same path again (as the firmware redraws a
                    // glyph), into the other coverage buffer.
                    let cov = RAM + 0x6_0000 + 0x1000 * rnd(2);
                    let mut list = last_list.clone();
                    list[9] = cov;
                    match rnd(3) {
                        // Moved: the same shape elsewhere, from the cache.
                        0 => list[3] = f(rnd(9) as f32 / 4.0),
                        // Scaled: must not find the old flattening.
                        1 => list[1] = f(1.0 + rnd(5) as f32 / 3.0),
                        _ => {}
                    }
                    let at = RAM + 0x5_0000;
                    let bytes: Vec<u8> = list.iter().flat_map(|w| w.to_le_bytes()).collect();
                    a.poke(at, &bytes);
                    b.poke(at, &bytes);
                    words.push((0x070, at));
                    words.push((0x000, 7));
                    let mut fifo = |w: &[u32]| words.extend(w.iter().map(|&w| (CTRL + CMD, w)));
                    pkt(&mut fifo, 0x020, &[cov]);
                    let (x0, y0) = (rnd(20), rnd(10));
                    fifo(&[0xd800_0000, (x0 << 16) | y0, ((x0 + 10 + rnd(50)) << 16) | (y0 + 5 + rnd(30))]);
                }
                _ => {
                    // A path list in RAM; the kick is a register write.
                    let cov = RAM + 0x6_0000;
                    let mut list = std::vec![0x1902_3110, f(1.0 + rnd(3) as f32 / 7.0), f(0.0), f(rnd(5) as f32 / 3.0),
                                             0x1902_3120, f(0.0), f(1.0), f(rnd(9) as f32 / 4.0),
                                             0x1900_2078, cov, 0x1900_2090, (64 << 16) | 40];
                    for _ in 0..1 + rnd(3) {
                        list.extend([0x5800_0002, f(rnd(500) as f32 / 8.0), f(rnd(320) as f32 / 8.0)]);
                        for _ in 0..2 + rnd(12) {
                            let kind = rnd(3);
                            let mut pt = |m: u32| f(rnd(m * 16) as f32 / 16.0);
                            match kind {
                                0 => list.extend([0x5800_0004, pt(64), pt(40)]),
                                1 => list.extend([0x5800_000a, pt(64), pt(40), pt(64), pt(40)]),
                                _ => list.extend([0x5800_000c, pt(64), pt(40), pt(64), pt(40), pt(64), pt(40)]),
                            }
                        }
                    }
                    list.push(0x1400_0001);
                    last_list = list.clone();
                    let at = RAM + 0x5_0000;
                    let bytes: Vec<u8> = list.iter().flat_map(|w| w.to_le_bytes()).collect();
                    a.poke(at, &bytes);
                    b.poke(at, &bytes);
                    words.push((0x070, at));
                    words.push((0x000, 7));
                    let mut fifo = |w: &[u32]| words.extend(w.iter().map(|&w| (CTRL + CMD, w)));
                    pkt(&mut fifo, 0x020, &[cov]);
                    let (x0, y0) = (rnd(20), rnd(10));
                    fifo(&[0xd800_0000, (x0 << 16) | y0, ((x0 + 10 + rnd(50)) << 16) | (y0 + 5 + rnd(30))]);
                }
            }
            for (off, v) in words {
                both(&mut a, &mut b, off, v);
            }
            // Often leave the batch queued, so the next steps' kicks find
            // covers (and blits, fills) still waiting, in either buffer.
            if rnd(3) == 0 || step == 399 {
                a.settle();
                b.settle();
                assert!(a.ram.bytes == b.ram.bytes, "step {step}: RAM differs");
            }
            fast_rows = a.vg.prof.image_fast_rows + a.vg.prof.cover_rows - a.vg.prof.cover_slow_rows;
        }
        assert!(b.vg.prof.image_fast_rows == 0);
        let p = &a.vg.prof;
        assert!(p.checked_rows > 1000 && p.check_mismatches == 0, "{p:?}");
        assert!(p.checked_kicks > 50 && p.check_kick_mismatches == 0, "{p:?}");
        assert!(a.vg.tess_cache.hits > 10, "repeated paths came from the cache: {}", a.vg.tess_cache.hits);
        assert!(a.vg.prof.kicks_undrained > 20 && a.vg.prof.drains.0 > 20, "kicks both left work queued and drained it: {:?}", a.vg.prof);
        assert!(a.vg.prof.image_fast_rows > 1000 && fast_rows > 3000, "the fast paths were taken: {:?}", a.vg.prof);
    }

    /// `EdgeSink` as it was first written, every point computed in full:
    /// the oracle for the hoisted Bezier weights and the reused points.
    struct OrigSink {
        m: [f32; 6],
        edges: Vec<Edge>,
    }

    impl Sink for OrigSink {
        fn line(&mut self, x0: f32, y0: f32, x1: f32, y1: f32) {
            if x0 == x1 && y0 == y1 {
                return;
            }
            let m = &self.m;
            self.edges.push(Edge {
                x0: m[0] * x0 + m[1] * y0 + m[2],
                y0: m[3] * x0 + m[4] * y0 + m[5],
                x1: m[0] * x1 + m[1] * y1 + m[2],
                y1: m[3] * x1 + m[4] * y1 + m[5],
            });
        }
        fn bezier(&mut self, px: f32, py: f32, q1: [f32; 2], q2: [f32; 2], q3: Option<[f32; 2]>) {
            let (mut lx, mut ly) = (px, py);
            for i in 1..=8 {
                let t = i as f32 / 8.0;
                let u = 1.0 - t;
                let (x, y) = match q3 {
                    Some(q3) => (
                        u * u * u * px + 3.0 * u * u * t * q1[0] + 3.0 * u * t * t * q2[0] + t * t * t * q3[0],
                        u * u * u * py + 3.0 * u * u * t * q1[1] + 3.0 * u * t * t * q2[1] + t * t * t * q3[1],
                    ),
                    None => (u * u * px + 2.0 * u * t * q1[0] + t * t * q2[0], u * u * py + 2.0 * u * t * q1[1] + t * t * q2[1]),
                };
                self.line(lx, ly, x, y);
                lx = x;
                ly = y;
            }
        }
    }

    /// Flattening with the weights hoisted, the points reused and (split)
    /// the translation added afterwards gives the original's edges, bit
    /// for bit, on random curves under random matrices.
    #[test]
    fn edge_sink_matches_the_original_flattening() {
        let mut seed = 0x7e55_e11au32;
        let mut rnd = |m: u32| {
            seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            (seed >> 8) % m
        };
        let bits = |e: &Edge| [e.x0, e.y0, e.x1, e.y1].map(f32::to_bits);
        for case in 0..300 {
            let mut words = Vec::new();
            let fv = |v: f32| v.to_bits();
            for _ in 0..1 + rnd(3) {
                words.extend([0x5800_0002 | rnd(2), fv(rnd(9000) as f32 / 77.0 - 20.0), fv(rnd(9000) as f32 / 61.0 - 30.0)]);
                for _ in 0..1 + rnd(20) {
                    let t = [4u32, 6, 8, 10, 12, 14, 16, 0][rnd(8) as usize] | rnd(2);
                    let na = match t & 0xfe {
                        0 => 0,
                        4 | 14 => 2,
                        6 | 8 => 1,
                        10 | 16 => 4,
                        _ => 6,
                    };
                    words.push(0x5800_0000 | t);
                    for _ in 0..na {
                        words.push(fv(rnd(20000) as f32 / 333.0 - 30.0));
                    }
                }
            }
            let pick = |r: u32| [1.0f32, 0.0, -0.0, 0.75, -1.25, 3.1e-3, 17.5, 0.1][r as usize];
            let m = [pick(rnd(8)), pick(rnd(8)), rnd(5000) as f32 / 7.0 - 300.0, pick(rnd(8)), pick(rnd(8)), rnd(5000) as f32 / 9.0 - 200.0];
            let mut want = OrigSink { m, edges: Vec::new() };
            tessellate(&words, &mut want);
            let mut e = std::vec![Edge::default(); 4096];
            let mut sink = EdgeSink::new(m, &mut e);
            tessellate(&words, &mut sink);
            let n = sink.n;
            assert_eq!(n, want.edges.len(), "case {case}");
            assert!(e[..n].iter().zip(&want.edges).all(|(a, b)| bits(a) == bits(b)), "case {case}");
            let mut sink = EdgeSink::new(m, &mut e);
            sink.split = true;
            tessellate(&words, &mut sink);
            translate(&mut e[..n], m[2], m[5]);
            assert!(e[..n].iter().zip(&want.edges).all(|(a, b)| bits(a) == bits(b)), "split, case {case}");
        }
    }

    #[test]
    fn raster_coverage_and_formats() {
        // Half a pixel covered: 8 of 16 samples.
        let sq = [
            Edge { x0: 0.0, y0: 0.0, x1: 0.5, y1: 0.0 },
            Edge { x0: 0.5, y0: 0.0, x1: 0.5, y1: 1.0 },
            Edge { x0: 0.5, y0: 1.0, x1: 0.0, y1: 1.0 },
            Edge { x0: 0.0, y0: 1.0, x1: 0.0, y1: 0.0 },
        ];
        assert_eq!(coverage(&sq, 0, 0), 8);
        assert_eq!(coverage(&sq, 1, 0), 0);
        assert_eq!(bbox(&sq, 100, 100), Some((0, 0, 1, 1)));
        // 50% white over black in RGB565.
        let mut row = [0u8; 2];
        cover_row(&mut row, Fmt::Rgb565, 0, 0, &sq, [1.0; 4]);
        assert_eq!(u16::from_le_bytes(row), (16 << 11) | (32 << 5) | 16);
        // Round trips and the floor/ceil the hypervisor uses.
        let mut p = [0u8; 4];
        store(Fmt::Argb32, &mut p, [1.0, 0.5, 0.25, 0.0]);
        assert_eq!(u32::from_le_bytes(p), 0xff80_4000);
        assert_eq!((floor(-0.5), floor(1.5), ceil(1.2), ceil(-1.5)), (-1, 1, 2, -1));
    }
}

/// Whether the fragment program at 0x8000 (first two words) draws an image
/// as VG_DRAW_IMAGE_NORMAL, ignoring the paint; otherwise it is MULTIPLY.
fn image_mode_normal(w0: u32, w1: u32) -> bool {
    w0 == 0x6100_0092 || (w0 == 0x6100_0112 && w1 == 0x6100_0093)
}

#[cfg(test)]
mod image_mode_tests {
    use super::image_mode_normal;

    #[test]
    fn rgb565_and_argb_programs_pick_the_right_mode() {
        assert!(image_mode_normal(0x6100_0092, 0));
        assert!(!image_mode_normal(0xd002_01d2, 0));
        assert!(image_mode_normal(0x6100_0112, 0x6100_0093));
        assert!(!image_mode_normal(0x6100_0112, 0xd002_01d3));
    }
}
