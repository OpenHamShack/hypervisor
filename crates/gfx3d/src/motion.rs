//! The radio's moving parts, as the renderer draws them: a matrix per
//! node, the light on a knob as it turns, the camera that frames the
//! panel, and the pointer's cursor. Host-testable; render.rs applies it.
//!
//! **A transform per node, not per vertex.** Every draw (one per batch)
//! belongs to one asset node, and each node gets its own block of vertex
//! uniforms: the frame's matrix times the node's own, written once a
//! frame. The QPUs then move a turned knob's 9,000 vertices for nothing;
//! doing it on the CPU would be soft-float arithmetic per vertex. The
//! static body is node 0 and uses the plain frame matrix.
//!
//! **Light.** It is baked per vertex (model.rs) from the normal at rest,
//! which is right for keys (they only translate) and wrong for a knob
//! turned under a fixed light: its shading would turn with it. So a
//! knob's vertices are relit when its angle changes, in integers: turning
//! the knob by θ and lighting the rotated normal is lighting the normal
//! at rest with the lights turned by -θ, so the lights are turned once
//! (a few soft-float operations) and each vertex is three small integer
//! dot products and a table lookup - the main dial, the biggest knob at
//! 9,276 vertices, costs a fraction of a millisecond, and only in frames
//! where some knob moved.

use crate::math::{self, Mat4, Vec3};

/// The camera's vertical field of view, face-on. Narrow, so the panel is
/// nearly flat-on edge to edge (a knob 32 mm proud is drawn about 6%
/// larger than it would be orthographically: enough to read as depth, too
/// little to make the panel's ends look skewed), and so depth precision
/// is plentiful: the eye is half a metre out.
pub const FACE_ON_FOVY_DEG: f32 = 15.0;
/// Room left round the radio, as a fraction of its size.
pub const MARGIN: f32 = 0.03;

/// The fixed face-on camera: straight down -Z at the middle of the
/// radio's front, as far back as makes the whole front (`bounds`, model
/// space) fit an `aspect` frame with `MARGIN` to spare. Returns the
/// projection and the view.
pub fn face_on(bounds: (Vec3, Vec3), aspect: f32) -> (Mat4, Mat4) {
    let (min, max) = bounds;
    let c = [(min[0] + max[0]) / 2.0, (min[1] + max[1]) / 2.0];
    let (hw, hh) = ((max[0] - min[0]) / 2.0 * (1.0 + MARGIN), (max[1] - min[1]) / 2.0 * (1.0 + MARGIN));
    let fovy = FACE_ON_FOVY_DEG * math::PI / 180.0;
    let t = math::tan(fovy / 2.0);
    // Fit the outline at the front face, z = 0. Parts proud of it are
    // drawn a little larger: the main dial, 32 mm out at the right-hand
    // edge, reaches about 0.4% further, inside the margin.
    let d = (hh / t).max(hw / (t * aspect));
    let proj = math::perspective(fovy, aspect, d * 0.5, d - min[2] + 0.1);
    let view = math::look_at([c[0], c[1], d], [c[0], c[1], 0.0], [0.0, 1.0, 0.0]);
    (proj, view)
}

/// Turn `v` about unit `axis` by `angle` radians (right-handed).
pub fn rotate(axis: Vec3, angle: f32, v: Vec3) -> Vec3 {
    let (s, c) = (math::sin(angle), math::cos(angle));
    let k = axis;
    let kxv = math::cross(k, v);
    let kv = math::dot(k, v) * (1.0 - c);
    [v[0] * c + kxv[0] * s + k[0] * kv, v[1] * c + kxv[1] * s + k[1] * kv, v[2] * c + kxv[2] * s + k[2] * kv]
}

/// A node's matrix: turned by `angle` about `axis` through `pivot`, then
/// pushed `push` metres along -axis (a key's travel, or a knob's push).
pub fn node_matrix(pivot: Vec3, axis: Vec3, angle: f32, push: f32) -> Mat4 {
    let (s, c) = (math::sin(angle), math::cos(angle));
    let k = axis;
    let t = 1.0 - c;
    let r = [
        [c + k[0] * k[0] * t, k[0] * k[1] * t - k[2] * s, k[0] * k[2] * t + k[1] * s],
        [k[1] * k[0] * t + k[2] * s, c + k[1] * k[1] * t, k[1] * k[2] * t - k[0] * s],
        [k[2] * k[0] * t - k[1] * s, k[2] * k[1] * t + k[0] * s, c + k[2] * k[2] * t],
    ];
    let mut m = [[0.0; 4]; 4];
    for i in 0..3 {
        let rp = r[i][0] * pivot[0] + r[i][1] * pivot[1] + r[i][2] * pivot[2];
        m[i] = [r[i][0], r[i][1], r[i][2], pivot[i] - rp - axis[i] * push];
    }
    m[3][3] = 1.0;
    m
}

/// model::light in integers, for one turn of a knob.
pub struct Relight {
    key: [i32; 3],
    fill: [i32; 3],
}

/// Light levels in 1/256ths, as the floats the vertex carries.
pub struct LightTable([u32; 257]);

impl LightTable {
    pub fn new() -> LightTable {
        let mut t = [0u32; 257];
        for (i, v) in t.iter_mut().enumerate() {
            *v = (i as f32 / 256.0).to_bits();
        }
        LightTable(t)
    }

    /// The float bits for a level in 1/65536ths.
    pub fn bits(&self, level: u32) -> u32 {
        self.0[((level + 128) >> 8).min(256) as usize]
    }
}

impl Default for LightTable {
    fn default() -> Self {
        Self::new()
    }
}

const AMBIENT: u32 = (0.3 * 65536.0) as u32;

impl Relight {
    /// The lights as a knob turned by `angle` about `axis` sees them.
    pub fn new(axis: Vec3, angle: f32) -> Relight {
        let q = |l: Vec3, w: f32| {
            let l = rotate(axis, -angle, l);
            // A normal is i8 x 127: scale so the dot product is in 1/65536ths.
            let k = w * 65536.0 / 127.0;
            [(l[0] * k) as i32, (l[1] * k) as i32, (l[2] * k) as i32]
        };
        Relight { key: q(crate::model::KEY, 0.75), fill: q(crate::model::FILL, 0.2) }
    }

    /// The light for a normal at rest, in 1/65536ths, at most 65536.
    pub fn level(&self, n: [i8; 3]) -> u32 {
        let d = |l: [i32; 3]| (n[0] as i32 * l[0] + n[1] as i32 * l[1] + n[2] as i32 * l[2]).max(0) as u32;
        (AMBIENT + d(self.key) + d(self.fill)).min(65536)
    }
}

/// The pointer's arrow, 11 x 17: B black edge, W white, space clear.
const ARROW: [&[u8]; 17] = [
    b"B",
    b"BB",
    b"BWB",
    b"BWWB",
    b"BWWWB",
    b"BWWWWB",
    b"BWWWWWB",
    b"BWWWWWWB",
    b"BWWWWWWWB",
    b"BWWWWWWWWB",
    b"BWWWWWBBBBB",
    b"BWWBWWB",
    b"BWB BWWB",
    b"BB  BWWB",
    b"B    BWWB",
    b"     BWWB",
    b"      BB",
];

/// Draw the arrow with its tip at (x, y) into a `w` x `h` frame of 32-bit
/// pixels, rows `pitch` words apart, clipped to the frame. Black and white
/// are the same in either channel order. Into the finished frame by the
/// CPU rather than as geometry: about 120 pixels, a few microseconds, and
/// no depth test or extra draw for the GPU.
pub fn draw_cursor(fb: &mut [u32], w: usize, h: usize, pitch: usize, x: i32, y: i32) {
    for (dy, row) in ARROW.iter().enumerate() {
        let py = y + dy as i32;
        if py < 0 || py >= h as i32 {
            continue;
        }
        for (dx, &c) in row.iter().enumerate() {
            let px = x + dx as i32;
            if px < 0 || px >= w as i32 || c == b' ' {
                continue;
            }
            fb[py as usize * pitch + px as usize] = if c == b'B' { 0xff00_0000 } else { 0xffff_ffff };
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn apply(m: &Mat4, p: Vec3) -> Vec3 {
        let r = math::transform(m, [p[0], p[1], p[2], 1.0]);
        [r[0], r[1], r[2]]
    }

    fn near(a: Vec3, b: Vec3) -> bool {
        (0..3).all(|k| (a[k] - b[k]).abs() < 1e-5)
    }

    #[test]
    fn a_node_turns_about_its_pivot_and_pushes_along_its_axis() {
        let pivot = [0.0896, 0.0355, 0.0];
        let z = [0.0, 0.0, 1.0];
        // A quarter turn anticlockwise (seen from the front) takes the
        // point to the right of the pivot to the point above it.
        let m = node_matrix(pivot, z, math::PI / 2.0, 0.0);
        assert!(near(apply(&m, [0.0996, 0.0355, 0.01]), [0.0896, 0.0455, 0.01]));
        assert!(near(apply(&m, pivot), pivot));
        // Pushed: into the panel by the travel.
        let k = node_matrix(pivot, z, 0.0, 0.001);
        assert!(near(apply(&k, [0.1, 0.03, 0.003]), [0.1, 0.03, 0.002]));
        assert!(near(apply(&node_matrix(pivot, z, 0.0, 0.0), [0.1, 0.2, 0.3]), [0.1, 0.2, 0.3]));
    }

    #[test]
    fn rotate_agrees_with_the_matrix() {
        let axis = math::normalize([0.2, 0.3, 0.9]);
        let m = node_matrix([0.0; 3], axis, 0.7, 0.0);
        let v = [0.3, -0.5, 0.2];
        assert!(near(rotate(axis, 0.7, v), apply(&m, v)));
    }

    #[test]
    fn relighting_at_rest_matches_the_baked_light() {
        let r = Relight::new([0.0, 0.0, 1.0], 0.0);
        let t = LightTable::new();
        for n in [[0i8, 0, 127], [0, 127, 0], [-46, 73, 93], [90, -90, 0], [0, 0, -127], [127, 0, 0]] {
            let want = crate::model::light(n);
            let got = f32::from_bits(t.bits(r.level(n)));
            assert!((got - want).abs() <= 1.0 / 256.0 + 1e-3, "{n:?}: {got} vs {want}");
        }
    }

    #[test]
    fn a_turned_knob_is_lit_as_its_turned_normal() {
        // A side of the knob facing right, turned a quarter anticlockwise,
        // faces up: it must be lit as an upward normal is at rest.
        let r = Relight::new([0.0, 0.0, 1.0], math::PI / 2.0);
        let rest = Relight::new([0.0, 0.0, 1.0], 0.0);
        let (a, b) = (r.level([127, 0, 0]), rest.level([0, 127, 0]));
        assert!(a.abs_diff(b) < 300, "{a} vs {b}");
        // And the face (normal along the axis) does not change.
        assert_eq!(r.level([0, 0, 127]), rest.level([0, 0, 127]));
    }

    #[test]
    fn face_on_framing_fits_the_radio_with_its_margin_and_fills_the_width() {
        let bounds = ([-0.12f32, -0.008, -0.248], [0.12f32, 0.094, 0.0321]);
        let (proj, view) = face_on(bounds, 16.0 / 9.0);
        let m = math::mul(&proj, &view);
        let ndc = |p: Vec3| {
            let c = math::transform(&m, [p[0], p[1], p[2], 1.0]);
            (c[0] / c[3], c[1] / c[3], c[2] / c[3])
        };
        // The front's corners land just inside the frame.
        let (x0, y0, _) = ndc([bounds.0[0], bounds.0[1], 0.0]);
        let (x1, y1, _) = ndc([bounds.1[0], bounds.1[1], 0.0]);
        assert!((x1 - 1.0 / (1.0 + MARGIN)).abs() < 1e-3 && (x0 + x1).abs() < 1e-4, "{x0} {x1}");
        assert!(y1 < 1.0 && y0 > -1.0 && (y0 + y1).abs() < 1e-4, "{y0} {y1}");
        // The IC-7300 is wider than 16:9: the width is what limits it.
        assert!(y1 < x1 - 0.1, "{y1}");
        // Proud knobs and the case behind are inside the depth range.
        for z in [bounds.1[2], 0.0, bounds.0[2]] {
            let (_, _, d) = ndc([0.0, 0.04, z]);
            assert!(d > -1.0 && d < 1.0, "z {z}: {d}");
        }
    }

    #[test]
    fn the_cursor_is_drawn_tip_first_and_clipped() {
        let (w, h) = (20usize, 12usize);
        let mut fb = vec![0u32; w * h];
        draw_cursor(&mut fb, w, h, w, 15, 2);
        assert_eq!(fb[2 * w + 15], 0xff00_0000, "the tip");
        assert_eq!(fb[5 * w + 16], 0xffff_ffff, "inside");
        assert_eq!(fb[2 * w + 14], 0, "left of the tip");
        // Off the right and bottom edges, nothing is written out of bounds.
        draw_cursor(&mut fb, w, h, w, 19, 11);
        draw_cursor(&mut fb, w, h, w, -5, -5);
        assert_eq!(fb.len(), w * h);
    }
}

// This module plays the IC-7300's demo through the embedded 3D asset, so it
// is gated on `model3d` (which pulls ic7300's own asset); the default public
// build has no asset and compiles it out.
#[cfg(all(test, feature = "model3d"))]
mod played {
    use crate::math;
    use input::gesture::Gestures;
    use input::pick;
    use input::pointer::{Script, Source};
    use ic7300::model::{ASSET, CONTROLS, SCREEN};

    /// The IC-7300's demo script through the renderer's own camera maths,
    /// at the frame rates the board runs at.
    #[test]
    fn the_demo_turns_the_dial_a_whole_turn_through_the_renderers_camera() {
        let m = radio3d::Model::parse(ASSET).unwrap();
        let (proj, view) = super::face_on(m.bounds, 16.0 / 9.0);
        let clip = math::mul(&proj, &view);
        for pattern in [&[16u64][..], &[33], &[17, 50, 16, 33, 100, 16, 16]] {
            let mut s = Script::new(&ic7300::demo::SCRIPT, &CONTROLS, &SCREEN);
            let mut g = Gestures::new(&CONTROLS, &SCREEN);
            let mut out: Vec<String> = Vec::new();
            let mut now = 0;
            let mut k = 0;
            while !s.done() {
                let frame_ms = pattern[k % pattern.len()];
                k += 1;
                let smp = s.sample(now, &clip, (1920, 1080));
                let r = pick::ray(&clip, (smp.x, smp.y), (1920, 1080));
                g.frame(now, &smp, r.as_ref());
                g.flush(|l| {
                    out.push(String::from_utf8(l.to_vec()).unwrap());
                    true
                });
                now += frame_ms;
            }
            let dial: i32 = out.iter().filter_map(|l| l.strip_prefix("enc MAIN_DIAL ")).map(|n| n.parse::<i32>().unwrap()).filter(|&n| n > 0).sum();
            assert_eq!(dial, 50, "{pattern:?}: {out:?}");
        }
    }
}
