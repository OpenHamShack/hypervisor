//! Which 64x64 tiles of each frame buffer are out of date: the renderer
//! redraws only those.
//!
//! **Why.** Face-on the camera never moves, and from frame to frame
//! almost nothing on the radio does: the LCD's picture, a knob or key
//! while it is worked, the pointer's arrow. A whole 1080p frame of the
//! IC-7300 is about 20 ms of V3D render (notes/render.md), over the 16.7
//! of a 60 Hz frame however the binning is overlapped; the LCD's tiles
//! are about a sixth of the frame. V3D renders tile by tile from a list
//! we write ourselves, one `Tile Coordinates` record a tile, so a tile
//! left out of the list is simply never touched in the frame buffer and
//! keeps what was last rendered there (the sibling kernel's gpu-features 1.11).
//!
//! **Three frame buffers.** Each keeps its own picture, so a change has
//! to reach each of them: everything that changes is marked out of date
//! in all three, and a buffer's marks are cleared when it is rendered.
//! A buffer is then always right as of the last time it was drawn plus
//! its own marks, whichever order the display hands the buffers back.
//!
//! Host-testable; render.rs decides what changed.

use crate::math::{self, Mat4, Vec3};

/// A tile's side in pixels. Both GPUs render 64x64 tiles here: V3D 2.1
/// always, and V3D 4.2 for one 32-bit target without multisampling (the
/// only kind this renderer draws; Mesa's v3d_choose_tile_size).
pub const TILE: u32 = 64;

/// Tiles across and down at most: 1920x1080 is 30x17, and a row is a
/// word.
pub const MAX_COLS: usize = 32;
pub const MAX_ROWS: usize = 32;

/// A set of tiles, a bit a tile, a word a row.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Tiles {
    rows: [u32; MAX_ROWS],
}

impl Tiles {
    pub const EMPTY: Tiles = Tiles { rows: [0; MAX_ROWS] };

    pub fn all(cols: u8, rows: u8) -> Tiles {
        let mut t = Tiles::EMPTY;
        let mask = if cols as usize >= 32 { u32::MAX } else { (1u32 << cols) - 1 };
        for r in t.rows.iter_mut().take(rows as usize) {
            *r = mask;
        }
        t
    }

    pub fn has(&self, col: u8, row: u8) -> bool {
        (row as usize) < MAX_ROWS && (col as usize) < MAX_COLS && self.rows[row as usize] >> col & 1 != 0
    }

    pub fn is_empty(&self) -> bool {
        self.rows.iter().all(|&r| r == 0)
    }

    pub fn count(&self) -> u32 {
        self.rows.iter().map(|r| r.count_ones()).sum()
    }

    pub fn add(&mut self, other: &Tiles) {
        for (a, b) in self.rows.iter_mut().zip(other.rows) {
            *a |= b;
        }
    }

    /// Every tile `r` touches.
    pub fn add_rect(&mut self, r: Rect) {
        if r.is_empty() {
            return;
        }
        let tile = TILE as i32;
        // Euclidean, so a rect wholly left of or above the frame lands on
        // tile -1, not 0.
        let (c0, c1) = (r.x0.div_euclid(tile).max(0), (r.x1 - 1).div_euclid(tile).min(MAX_COLS as i32 - 1));
        let (r0, r1) = (r.y0.div_euclid(tile).max(0), (r.y1 - 1).div_euclid(tile).min(MAX_ROWS as i32 - 1));
        if c0 > c1 || r0 > r1 {
            return;
        }
        let mask = ((u64::MAX >> (63 - (c1 - c0)) as u64) << c0) as u32;
        for row in &mut self.rows[r0 as usize..=r1 as usize] {
            *row |= mask;
        }
    }
}

/// A rectangle of pixels, `x0..x1` by `y0..y1` (ends exclusive), row 0
/// at the top as the frame buffer has it.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub struct Rect {
    pub x0: i32,
    pub y0: i32,
    pub x1: i32,
    pub y1: i32,
}

impl Rect {
    pub fn is_empty(&self) -> bool {
        self.x1 <= self.x0 || self.y1 <= self.y0
    }

    /// The smallest rectangle round `points` (pixels), grown by `margin`
    /// each way.
    pub fn around(points: impl IntoIterator<Item = (f32, f32)>, margin: i32) -> Rect {
        let (mut x0, mut y0, mut x1, mut y1) = (f32::MAX, f32::MAX, f32::MIN, f32::MIN);
        for (x, y) in points {
            x0 = x0.min(x);
            y0 = y0.min(y);
            x1 = x1.max(x);
            y1 = y1.max(y);
        }
        if x0 > x1 {
            return Rect::default();
        }
        Rect { x0: x0 as i32 - 1 - margin, y0: y0 as i32 - 1 - margin, x1: x1 as i32 + 2 + margin, y1: y1 as i32 + 2 + margin }
    }
}

/// The out-of-date tiles of each frame buffer.
pub struct Damage<const N: usize> {
    pending: [Tiles; N],
    cols: u8,
    rows: u8,
}

impl<const N: usize> Damage<N> {
    /// Every buffer wholly out of date: nothing has been drawn yet.
    pub fn new(cols: u8, rows: u8) -> Self {
        Damage { pending: [Tiles::all(cols, rows); N], cols, rows }
    }

    /// Something changed: out of date in every buffer.
    pub fn mark(&mut self, t: &Tiles) {
        for p in &mut self.pending {
            p.add(t);
        }
    }

    pub fn mark_rect(&mut self, r: Rect) {
        let mut t = Tiles::EMPTY;
        t.add_rect(r);
        self.mark(&t);
    }

    pub fn mark_all(&mut self) {
        self.mark(&Tiles::all(self.cols, self.rows));
    }

    /// What buffer `b` needs drawn now; it is up to date after that.
    pub fn take(&mut self, b: usize) -> Tiles {
        let t = self.pending[b];
        let all = Tiles::all(self.cols, self.rows);
        let mut clipped = Tiles::EMPTY;
        for ((c, a), p) in clipped.rows.iter_mut().zip(all.rows).zip(t.rows) {
            *c = a & p;
        }
        self.pending[b] = Tiles::EMPTY;
        clipped
    }

    /// A buffer's draw failed: it is wholly out of date again.
    pub fn lose(&mut self, b: usize) {
        self.pending[b] = Tiles::all(self.cols, self.rows);
    }
}

/// Where a part can be on screen, through the fixed camera `clip`, at a
/// `size` frame: the box `min..max` (model space), swept round `axis`
/// through `pivot` when it turns, and along `-axis` by `travel` when it
/// is pushed. A knob is a cylinder about its axis, so every angle it can
/// turn to is inside one box; keys only translate.
pub fn part_rect(clip: &Mat4, size: (u32, u32), min: Vec3, max: Vec3, spin: Option<(Vec3, Vec3)>, push: Option<(Vec3, f32)>) -> Rect {
    let mut corners = [[0.0f32; 3]; 16];
    let mut n = 0;
    match spin {
        Some((pivot, axis)) => {
            // The box's extent along the axis, and its greatest distance
            // from it: the cylinder that holds the box at any angle.
            let (mut lo, mut hi, mut r2) = (f32::MAX, f32::MIN, 0.0f32);
            for c in box_corners(min, max) {
                let d = math::sub(c, pivot);
                let a = math::dot(d, axis);
                let off = math::sub(d, scale(axis, a));
                lo = lo.min(a);
                hi = hi.max(a);
                r2 = r2.max(math::dot(off, off));
            }
            let r = math::sqrt(r2);
            let u = perpendicular(axis);
            let w = math::cross(axis, u);
            for a in [lo, hi] {
                for (su, sw) in [(-1.0, -1.0), (-1.0, 1.0), (1.0, -1.0), (1.0, 1.0)] {
                    corners[n] = math::add(math::add(pivot, scale(axis, a)), math::add(scale(u, su * r), scale(w, sw * r)));
                    n += 1;
                }
            }
        }
        None => {
            for c in box_corners(min, max) {
                corners[n] = c;
                n += 1;
            }
        }
    }
    if let Some((axis, travel)) = push {
        for i in 0..n {
            corners[n + i] = math::sub(corners[i], scale(axis, travel));
        }
        n *= 2;
    }
    let pts = corners[..n].iter().filter_map(|&c| project(clip, c, size));
    // Two pixels for the bilinear filter's reach and rounding.
    Rect::around(pts, 2)
}

fn box_corners(min: Vec3, max: Vec3) -> [Vec3; 8] {
    let mut out = [[0.0; 3]; 8];
    for (i, o) in out.iter_mut().enumerate() {
        *o = [if i & 1 == 0 { min[0] } else { max[0] }, if i & 2 == 0 { min[1] } else { max[1] }, if i & 4 == 0 { min[2] } else { max[2] }];
    }
    out
}

fn scale(v: Vec3, k: f32) -> Vec3 {
    [v[0] * k, v[1] * k, v[2] * k]
}

/// Some unit vector at right angles to unit `a`.
fn perpendicular(a: Vec3) -> Vec3 {
    let t = if a[0].abs() < 0.9 { [1.0, 0.0, 0.0] } else { [0.0, 1.0, 0.0] };
    let p = math::cross(a, t);
    let l = math::sqrt(math::dot(p, p));
    scale(p, 1.0 / l)
}

/// A model-space point to pixels (row 0 at the top), as input::pick does
/// it for the pointer.
fn project(clip: &Mat4, p: Vec3, size: (u32, u32)) -> Option<(f32, f32)> {
    let c = math::transform(clip, [p[0], p[1], p[2], 1.0]);
    if c[3] <= 0.0 {
        return None;
    }
    let (x, y) = (c[0] / c[3], c[1] / c[3]);
    Some(((x + 1.0) / 2.0 * size.0 as f32, (1.0 - y) / 2.0 * size.1 as f32))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_rect_marks_the_tiles_it_touches_and_no_more() {
        let mut t = Tiles::EMPTY;
        t.add_rect(Rect { x0: 63, y0: 0, x1: 65, y1: 1 });
        assert!(t.has(0, 0) && t.has(1, 0) && !t.has(2, 0) && !t.has(0, 1));
        assert_eq!(t.count(), 2);
        let mut t = Tiles::EMPTY;
        t.add_rect(Rect { x0: 64, y0: 64, x1: 128, y1: 128 });
        assert_eq!(t.count(), 1);
        assert!(t.has(1, 1));
        // Off the frame on every side, and empty: nothing, and no panic.
        let mut t = Tiles::EMPTY;
        t.add_rect(Rect { x0: -500, y0: -500, x1: -1, y1: 10 });
        t.add_rect(Rect { x0: 5000, y0: 0, x1: 6000, y1: 10 });
        t.add_rect(Rect { x0: 10, y0: 10, x1: 10, y1: 20 });
        assert!(t.is_empty());
        // Partly off: clipped to the grid.
        t.add_rect(Rect { x0: -100, y0: -100, x1: 10, y1: 10 });
        assert_eq!(t.count(), 1);
        let mut t = Tiles::EMPTY;
        t.add_rect(Rect { x0: 0, y0: 0, x1: 1 << 20, y1: 1 << 20 });
        assert_eq!(t, Tiles::all(32, 32));
    }

    #[test]
    fn a_change_reaches_every_buffer_once() {
        let mut d = Damage::<3>::new(30, 17);
        for b in 0..3 {
            assert_eq!(d.take(b).count(), 30 * 17, "first draw is whole");
            assert!(d.take(b).is_empty(), "then up to date");
        }
        d.mark_rect(Rect { x0: 0, y0: 0, x1: 10, y1: 10 });
        assert_eq!(d.take(1).count(), 1);
        d.mark_rect(Rect { x0: 200, y0: 0, x1: 210, y1: 10 });
        // Buffer 0 missed both changes, buffer 1 only the second.
        assert_eq!(d.take(0).count(), 2);
        assert_eq!(d.take(1).count(), 1);
        assert_eq!(d.take(2).count(), 2);
        d.lose(2);
        assert_eq!(d.take(2).count(), 30 * 17);
    }

    #[test]
    fn marks_outside_the_frame_are_not_drawn() {
        let mut d = Damage::<1>::new(20, 12);
        d.take(0);
        d.mark_all();
        d.mark_rect(Rect { x0: 1300, y0: 0, x1: 2000, y1: 2000 });
        assert_eq!(d.take(0).count(), 20 * 12);
    }

    fn face_on() -> Mat4 {
        let (p, v) = crate::motion::face_on(([-0.12, 0.0, -0.25], [0.12, 0.11, 0.03]), 16.0 / 9.0);
        math::mul(&p, &v)
    }

    #[test]
    fn a_knob_is_covered_at_every_angle() {
        // A knob 30 mm across, standing 20 mm proud, at (0.05, 0.05).
        let clip = face_on();
        let (pivot, axis) = ([0.05, 0.05, 0.0], [0.0, 0.0, 1.0]);
        let (min, max) = ([0.035, 0.035, 0.0], [0.065, 0.065, 0.02]);
        let r = part_rect(&clip, (1920, 1080), min, max, Some((pivot, axis)), None);
        // The box's corners turned by any angle stay inside.
        for k in 0..36 {
            let a = k as f32 * 10.0 * math::PI / 180.0;
            for c in box_corners(min, max) {
                let p = crate::motion::rotate(axis, a, math::sub(c, pivot));
                let (x, y) = project(&clip, math::add(p, pivot), (1920, 1080)).unwrap();
                assert!(x >= r.x0 as f32 && x < r.x1 as f32 && y >= r.y0 as f32 && y < r.y1 as f32, "{k}: {x},{y} {r:?}");
            }
        }
        // And it is not much more than the knob: the diagonal's circle,
        // about 21 mm each way, on a 0.25 m wide frame of 1920 pixels.
        assert!(r.x1 - r.x0 < 400, "{r:?}");
    }

    #[test]
    fn a_pushed_key_stays_inside() {
        let clip = face_on();
        let (min, max) = ([0.0, 0.0, 0.0], [0.01, 0.006, 0.004]);
        let r = part_rect(&clip, (1920, 1080), min, max, None, Some(([0.0, 0.0, 1.0], 0.001)));
        let rest = part_rect(&clip, (1920, 1080), min, max, None, None);
        assert!(r.x0 <= rest.x0 && r.y0 <= rest.y0 && r.x1 >= rest.x1 && r.y1 >= rest.y1);
    }
}
