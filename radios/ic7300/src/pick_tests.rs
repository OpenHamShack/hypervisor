//! The IC-7300's control table under input::pick: through a face-on
//! camera like the renderer's, the middle of every control picks that
//! control, the concentric pairs split by ring, and the LCD's corners
//! are its corner pixels. A mistake in the generated table (a knob's
//! radius, a key's box that swallows its neighbour) shows here.

use crate::model::{CONTROLS, SCREEN};
use input::pick::{self, is_push};
use radio3d::panel::Kind;

type Mat4 = [[f32; 4]; 4];
const OUT: (u32, u32) = (1920, 1080);

fn camera(eye: [f32; 3], target: [f32; 3], fovy_deg: f32) -> Mat4 {
    let f = 1.0 / (fovy_deg.to_radians() / 2.0).tan();
    let (n, fa) = (0.05f32, 3.0f32);
    let proj = [
        [f / (16.0 / 9.0), 0.0, 0.0, 0.0],
        [0.0, f, 0.0, 0.0],
        [0.0, 0.0, (fa + n) / (n - fa), 2.0 * fa * n / (n - fa)],
        [0.0, 0.0, -1.0, 0.0],
    ];
    let sub = |a: [f32; 3], b: [f32; 3]| [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
    let norm = |a: [f32; 3]| {
        let l = (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt();
        [a[0] / l, a[1] / l, a[2] / l]
    };
    let cross = |a: [f32; 3], b: [f32; 3]| [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
    let dot = |a: [f32; 3], b: [f32; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    let fw = norm(sub(target, eye));
    let s = norm(cross(fw, [0.0, 1.0, 0.0]));
    let u = cross(s, fw);
    let view = [
        [s[0], s[1], s[2], -dot(s, eye)],
        [u[0], u[1], u[2], -dot(u, eye)],
        [-fw[0], -fw[1], -fw[2], dot(fw, eye)],
        [0.0, 0.0, 0.0, 1.0],
    ];
    let mut m = [[0.0; 4]; 4];
    for i in 0..4 {
        for j in 0..4 {
            m[i][j] = (0..4).map(|k| proj[i][k] * view[k][j]).sum();
        }
    }
    m
}

fn views() -> [Mat4; 2] {
    [
        camera([0.0, 0.043, 0.55], [0.0, 0.043, 0.0], 15.0),
        // From the front left and above, as the optional sway goes.
        camera([-0.18, 0.15, 0.36], [-0.008, 0.05, -0.03], 30.0),
    ]
}

fn pick_at(m: &Mat4, p: [f32; 3]) -> Option<&'static str> {
    let at = pick::project(m, p, OUT)?;
    let r = pick::ray(m, at, OUT)?;
    pick::pick(&CONTROLS, &SCREEN, &r).map(|h| CONTROLS[h.control].name)
}

#[test]
// 0.7071 is a deliberate four-digit cos 45: the exact constant would move
// the probe point by a sub-pixel and this test pins the picks as they are.
#[allow(clippy::approx_constant)]
fn every_control_is_picked_at_its_middle() {
    for m in views() {
        for c in CONTROLS.iter().filter(|c| !is_push(c)) {
            let p = match c.kind {
                // Halfway across a knob's ring (the whole disc for an inner knob), on its top.
                Kind::Encoder | Kind::Pot => {
                    let r = (c.r_in + c.r_out) / 2.0;
                    [c.pivot[0] + r * 0.7071, c.pivot[1] + r * 0.7071, c.max[2]]
                }
                _ => [(c.min[0] + c.max[0]) / 2.0, (c.min[1] + c.max[1]) / 2.0, c.max[2]],
            };
            assert_eq!(pick_at(&m, p), Some(c.name), "{} at {p:?}", c.name);
        }
    }
}

#[test]
fn the_concentric_pairs_split_where_the_table_says() {
    let m = views()[0];
    for (inner, outer) in [("PBT_IN", "PBT_OUT"), ("AF", "RF_SQL")] {
        let o = CONTROLS.iter().find(|c| c.name == outer).unwrap();
        let i = CONTROLS.iter().find(|c| c.name == inner).unwrap();
        assert_eq!(o.pivot, i.pivot);
        assert!((o.r_in - i.r_out).abs() < 1e-6, "{outer}'s ring starts where {inner} ends");
        let at = |r: f32, z: f32| pick_at(&m, [o.pivot[0] - r, o.pivot[1], z]);
        assert_eq!(at(o.r_in * 0.9, i.max[2]), Some(inner));
        assert_eq!(at(o.r_in + (o.r_out - o.r_in) * 0.5, o.max[2]), Some(outer));
        assert_eq!(at(o.r_out * 1.15, 0.0), None);
    }
}

#[test]
fn the_pushes_belong_to_their_knobs() {
    for (knob, push) in [("MULTI", "MULTI_PUSH"), ("PBT_IN", "PBT_CLR")] {
        let k = CONTROLS.iter().find(|c| c.name == knob).unwrap();
        assert_eq!(pick::push_of(&CONTROLS, k).map(|i| CONTROLS[i].name), Some(push));
    }
    let dial = CONTROLS.iter().find(|c| c.name == "MAIN_DIAL").unwrap();
    assert_eq!(pick::push_of(&CONTROLS, dial), None);
}

#[test]
fn the_lcds_corners_are_its_corner_pixels() {
    for m in views() {
        let [tl, tr, _, bl] = SCREEN.corners;
        for (x, y) in [(2u16, 2u16), (477, 2), (2, 269), (477, 269), (240, 136)] {
            let u = (x as f32 + 0.5) / 480.0;
            let v = (y as f32 + 0.5) / 272.0;
            let p: [f32; 3] = core::array::from_fn(|k| tl[k] + (tr[k] - tl[k]) * u + (bl[k] - tl[k]) * v);
            let at = pick::project(&m, p, OUT).unwrap();
            let h = pick::pick(&CONTROLS, &SCREEN, &pick::ray(&m, at, OUT).unwrap()).unwrap();
            assert_eq!((CONTROLS[h.control].kind, h.lcd), (Kind::Touch, Some((x, y))));
        }
    }
}
