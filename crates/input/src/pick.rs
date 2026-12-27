//! What is under a point on the screen: a ray from the camera through it,
//! tested against the controls' pick shapes from the radio's table
//! (radio3d::panel), nearest first.
//!
//! - **Keys** are their box (`min`..`max`).
//! - **Knobs** (`r_out` > 0) are a cylinder of radius `r_out` about
//!   `axis` through `pivot`, as tall as their box along the axis. A hit
//!   on the top counts only outside `r_in`, so the outer ring of a
//!   concentric pair (PBT_OUT round PBT_IN, RF_SQL round AF) is the
//!   annulus the table gives it; a hit on the side always counts. The
//!   inner knob is the taller, so face-on it wins its own disc by being
//!   nearer, and from an angle the ring's side and the inner knob's side
//!   still sort by distance.
//! - **The LCD** is its quad (`Screen::corners`); a hit there carries the
//!   LCD pixel, which is what fpctl's `touch` takes.
//! - The pushes on a knob (MULTI_PUSH, PBT_CLR: a key with a radius)
//!   share the knob's place and are not picked; a press on the knob that
//!   does not turn it is the push (gesture.rs).
//!
//! The ray is made from the inverse of the matrix the frame was drawn
//! with, so it follows whatever the camera does (the fixed face-on view,
//! or the optional sway) without picking knowing which.

use crate::math::{self, Mat4, Vec3};
use radio3d::panel::{Control, Kind, Screen};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Ray {
    pub origin: Vec3,
    /// Unit length.
    pub dir: Vec3,
}

impl Ray {
    pub fn at(&self, t: f32) -> Vec3 {
        math::add(self.origin, math::scale(self.dir, t))
    }
}

/// From a point on the display, in its pixels (top left 0, 0; `size` the
/// display's: the renderer draws smaller and the HVS scales it up, so the
/// display's size is the one a pointer moves over), to a ray in model
/// space through `clip`, the frame's GL clip-from-model matrix.
pub fn ray(clip: &Mat4, at: (f32, f32), size: (u32, u32)) -> Option<Ray> {
    let inv = math::invert(clip)?;
    let x = (at.0 + 0.5) / size.0 as f32 * 2.0 - 1.0;
    let y = 1.0 - (at.1 + 0.5) / size.1 as f32 * 2.0;
    let un = |z: f32| {
        let p = math::transform(&inv, [x, y, z, 1.0]);
        (p[3] != 0.0).then(|| [p[0] / p[3], p[1] / p[3], p[2] / p[3]])
    };
    let (near, far) = (un(-1.0)?, un(1.0)?);
    let d = math::sub(far, near);
    (math::dot(d, d) > 0.0).then(|| Ray { origin: near, dir: math::normalize(d) })
}

/// Where model point `p` lands on the display, in its pixels; None if it
/// is behind the camera. The inverse of `ray`: what a scripted pointer
/// aims with.
pub fn project(clip: &Mat4, p: Vec3, size: (u32, u32)) -> Option<(f32, f32)> {
    let c = math::transform(clip, [p[0], p[1], p[2], 1.0]);
    if c[3] <= 0.0 {
        return None;
    }
    let (x, y) = (c[0] / c[3], c[1] / c[3]);
    Some(((x + 1.0) / 2.0 * size.0 as f32 - 0.5, (1.0 - y) / 2.0 * size.1 as f32 - 0.5))
}

/// A push on a knob (MULTI_PUSH, PBT_CLR): picked as its knob.
pub fn is_push(c: &Control) -> bool {
    c.kind == Kind::Key && c.r_out > 0.0
}

/// The push key that shares knob `c`'s node, if it has one.
pub fn push_of(controls: &[Control], c: &Control) -> Option<usize> {
    controls.iter().position(|k| is_push(k) && k.node == c.node)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Hit {
    /// Index into the table.
    pub control: usize,
    /// Distance along the ray.
    pub t: f32,
    /// For the LCD, the pixel.
    pub lcd: Option<(u16, u16)>,
}

/// The nearest control the ray hits.
pub fn pick(controls: &[Control], screen: &Screen, ray: &Ray) -> Option<Hit> {
    let mut best: Option<Hit> = None;
    for (i, c) in controls.iter().enumerate() {
        let hit = match c.kind {
            _ if is_push(c) => None,
            Kind::Touch => lcd_hit(screen, ray, false).map(|(t, px)| Hit { control: i, t, lcd: Some(px) }),
            Kind::Key => box_hit(c.min, c.max, ray).map(|t| Hit { control: i, t, lcd: None }),
            Kind::Encoder | Kind::Pot => knob_hit(c, ray).map(|t| Hit { control: i, t, lcd: None }),
        };
        if let Some(h) = hit
            && best.is_none_or(|b| h.t < b.t) {
            best = Some(h);
        }
    }
    best
}

/// Slab test: the distance at which the ray enters the box.
fn box_hit(min: Vec3, max: Vec3, ray: &Ray) -> Option<f32> {
    let (mut t0, mut t1) = (0.0f32, f32::MAX);
    for k in 0..3 {
        let (o, d) = (ray.origin[k], ray.dir[k]);
        if d == 0.0 {
            if o < min[k] || o > max[k] {
                return None;
            }
            continue;
        }
        let (a, b) = ((min[k] - o) / d, (max[k] - o) / d);
        let (a, b) = if a < b { (a, b) } else { (b, a) };
        t0 = t0.max(a);
        t1 = t1.min(b);
        if t0 > t1 {
            return None;
        }
    }
    Some(t0)
}

/// A knob's frame: two unit vectors across its axis, u to the right and
/// v up as seen from the front when the axis is +Z, so that an angle
/// atan2(v, u) is anticlockwise-positive, the same sense as a
/// right-handed turn about the axis.
fn basis(axis: Vec3) -> (Vec3, Vec3) {
    let up = if math::abs(axis[1]) < 0.9 { [0.0, 1.0, 0.0] } else { [1.0, 0.0, 0.0] };
    let u = math::normalize(math::cross(up, axis));
    (u, math::cross(axis, u))
}

/// How far the knob's box reaches along its axis from the pivot, below
/// and above: the cylinder's ends.
fn extent(c: &Control) -> (f32, f32) {
    let (mut lo, mut hi) = (f32::MAX, f32::MIN);
    for k in 0..8 {
        let p = [
            if k & 1 == 0 { c.min[0] } else { c.max[0] },
            if k & 2 == 0 { c.min[1] } else { c.max[1] },
            if k & 4 == 0 { c.min[2] } else { c.max[2] },
        ];
        let z = math::dot(math::sub(p, c.pivot), c.axis);
        lo = lo.min(z);
        hi = hi.max(z);
    }
    (lo, hi)
}

/// The ray in the knob's frame: (x, y, z) with z along the axis.
fn local(c: &Control, ray: &Ray) -> (Vec3, Vec3) {
    let (u, v) = basis(c.axis);
    let o = math::sub(ray.origin, c.pivot);
    let d = ray.dir;
    ([math::dot(o, u), math::dot(o, v), math::dot(o, c.axis)], [math::dot(d, u), math::dot(d, v), math::dot(d, c.axis)])
}

fn knob_hit(c: &Control, ray: &Ray) -> Option<f32> {
    let (lo, hi) = extent(c);
    let (o, d) = local(c, ray);
    let r2 = c.r_out * c.r_out;
    let mut best: Option<f32> = None;
    let mut take = |t: f32| {
        if t >= 0.0 && best.is_none_or(|b| t < b) {
            best = Some(t);
        }
    };
    // The top.
    if d[2] != 0.0 {
        let t = (hi - o[2]) / d[2];
        let (x, y) = (o[0] + t * d[0], o[1] + t * d[1]);
        let q = x * x + y * y;
        if q <= r2 && q >= c.r_in * c.r_in {
            take(t);
        }
    }
    // The side: (ox + t dx)^2 + (oy + t dy)^2 = r^2.
    let a = d[0] * d[0] + d[1] * d[1];
    if a > 1e-12 {
        let b = 2.0 * (o[0] * d[0] + o[1] * d[1]);
        let k = o[0] * o[0] + o[1] * o[1] - r2;
        let disc = b * b - 4.0 * a * k;
        if disc >= 0.0 {
            let s = math::sqrt(disc);
            for t in [(-b - s) / (2.0 * a), (-b + s) / (2.0 * a)] {
                let z = o[2] + t * d[2];
                if (lo..=hi).contains(&z) {
                    take(t);
                }
            }
        }
    }
    best
}

/// Where the ray crosses the plane of the knob's top, as an angle about
/// its axis (anticlockwise-positive, radians) and a distance from it
/// (metres). This is what a drag turns the knob by: the plane is fixed,
/// so a pointer that slides off the knob's edge keeps turning it.
pub fn knob_angle(c: &Control, ray: &Ray) -> Option<(f32, f32)> {
    let (_, hi) = extent(c);
    let (o, d) = local(c, ray);
    if math::abs(d[2]) < 1e-6 {
        return None;
    }
    let t = (hi - o[2]) / d[2];
    if t < 0.0 {
        return None;
    }
    let (x, y) = (o[0] + t * d[0], o[1] + t * d[1]);
    Some((math::atan2(y, x), math::sqrt(x * x + y * y)))
}

/// Where the ray crosses the LCD's plane, as the distance and the pixel.
/// Off the glass it is None, or with `clamp` the nearest edge pixel - a
/// finger dragged off the screen's edge stays on it, as on the radio.
pub fn lcd_hit(s: &Screen, ray: &Ray, clamp: bool) -> Option<(f32, (u16, u16))> {
    let [tl, tr, _, bl] = s.corners;
    let (across, down) = (math::sub(tr, tl), math::sub(bl, tl));
    let n = math::cross(across, down);
    let dn = math::dot(ray.dir, n);
    if dn == 0.0 {
        return None;
    }
    let t = math::dot(math::sub(tl, ray.origin), n) / dn;
    if t < 0.0 {
        return None;
    }
    let p = math::sub(ray.at(t), tl);
    let u = math::dot(p, across) / math::dot(across, across);
    let v = math::dot(p, down) / math::dot(down, down);
    if !clamp && !((0.0..1.0).contains(&u) && (0.0..1.0).contains(&v)) {
        return None;
    }
    let (w, h) = (s.pixels.0 as f32, s.pixels.1 as f32);
    let px = |f: f32, n: f32| (f * n).clamp(0.0, n - 1.0) as u16;
    Some((t, (px(u, w), px(v, h))))
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use radio3d::panel::{Control, Kind, Screen};

    /// GL's perspective and look-at, as the renderer builds its camera.
    pub fn camera(eye: Vec3, target: Vec3, fovy_deg: f32, aspect: f32) -> Mat4 {
        let f = 1.0 / (fovy_deg.to_radians() / 2.0).tan();
        let (near, far) = (0.05f32, 3.0f32);
        let proj = [
            [f / aspect, 0.0, 0.0, 0.0],
            [0.0, f, 0.0, 0.0],
            [0.0, 0.0, (far + near) / (near - far), 2.0 * far * near / (near - far)],
            [0.0, 0.0, -1.0, 0.0],
        ];
        let fw = math::normalize(math::sub(target, eye));
        let s = math::normalize(math::cross(fw, [0.0, 1.0, 0.0]));
        let u = math::cross(s, fw);
        let view = [
            [s[0], s[1], s[2], -math::dot(s, eye)],
            [u[0], u[1], u[2], -math::dot(u, eye)],
            [-fw[0], -fw[1], -fw[2], math::dot(fw, eye)],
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

    pub const FULL_HD: (u32, u32) = (1920, 1080);

    /// Straight on from 60 cm, as the renderer's fixed camera.
    pub fn face_on() -> Mat4 {
        camera([0.0, 0.043, 0.6], [0.0, 0.043, 0.0], 15.0, 16.0 / 9.0)
    }

    /// The renderer's old three-quarter view, at the far end of its sway.
    pub fn three_quarter() -> Mat4 {
        let (az, el) = ((-33.0f32).to_radians(), 14.0f32.to_radians());
        let target = [-0.008, 0.05, -0.03];
        let r = 0.42;
        let eye = [target[0] + r * az.sin() * el.cos(), target[1] + r * el.sin(), target[2] + r * az.cos() * el.cos()];
        camera(eye, target, 30.0, 16.0 / 9.0)
    }

    fn key(name: &'static str, min: Vec3, max: Vec3) -> Control {
        Control {
            name,
            kind: Kind::Key,
            id: 0,
            node: 1,
            pivot: [(min[0] + max[0]) / 2.0, (min[1] + max[1]) / 2.0, 0.0],
            axis: [0.0, 0.0, 1.0],
            min,
            max,
            r_in: 0.0,
            r_out: 0.0,
            detents_per_rev: 0,
            range_deg: 0.0,
        }
    }

    fn knob(name: &'static str, kind: Kind, node: u16, at: [f32; 2], r: (f32, f32), height: f32) -> Control {
        Control {
            name,
            kind,
            id: 0,
            node,
            pivot: [at[0], at[1], 0.0],
            axis: [0.0, 0.0, 1.0],
            min: [at[0] - r.1, at[1] - r.1, 0.0],
            max: [at[0] + r.1, at[1] + r.1, height],
            r_in: r.0,
            r_out: r.1,
            detents_per_rev: 24,
            range_deg: 0.0,
        }
    }

    /// A small panel shaped like the IC-7300's left side: a key, the
    /// concentric PBT pair with its push, and an LCD 96 x 54.4 mm.
    pub fn panel() -> ([Control; 5], Screen) {
        let lcd = Screen {
            corners: [[-0.053, 0.08, -0.0009], [0.043, 0.08, -0.0009], [0.043, 0.0256, -0.0009], [-0.053, 0.0256, -0.0009]],
            pixels: (480, 272),
            node: 9,
            material: 0,
        };
        let mut push = knob("PBT_CLR", Kind::Key, 18, [-0.0767, 0.0736], (0.0, 0.010), 0.0148);
        push.detents_per_rev = 0;
        let mut touch = key("TOUCH", [-0.053, 0.0256, -0.000901], [0.043, 0.08, -0.000899]);
        touch.kind = Kind::Touch;
        (
            [
                key("MENU", [-0.053, 0.0102, -0.000001], [-0.037, 0.0166, 0.003071]),
                push,
                knob("PBT_IN", Kind::Encoder, 18, [-0.0767, 0.0736], (0.0, 0.010), 0.0148),
                knob("PBT_OUT", Kind::Encoder, 19, [-0.0767, 0.0736], (0.010, 0.01325), 0.0065),
                touch,
            ],
            lcd,
        )
    }

    fn at(m: &Mat4, p: Vec3) -> Option<Hit> {
        let (c, s) = panel();
        let px = project(m, p, FULL_HD).unwrap();
        pick(&c, &s, &ray(m, px, FULL_HD).unwrap())
    }

    fn name(h: Option<Hit>) -> Option<&'static str> {
        h.map(|h| panel().0[h.control].name)
    }

    #[test]
    fn the_screens_centre_is_straight_ahead_of_a_face_on_camera() {
        let m = face_on();
        let r = ray(&m, (959.5, 539.5), FULL_HD).unwrap();
        assert!((r.dir[2] + 1.0).abs() < 1e-5, "{:?}", r.dir);
        assert!(r.origin[0].abs() < 1e-5 && (r.origin[1] - 0.043).abs() < 1e-4, "{:?}", r.origin);
        // And project() undoes ray(): a point along it lands back there.
        let p = project(&m, r.at(0.3), FULL_HD).unwrap();
        assert!((p.0 - 959.5).abs() < 0.01 && (p.1 - 539.5).abs() < 0.01, "{p:?}");
    }

    #[test]
    fn a_point_on_the_top_left_of_the_screen_is_up_and_left() {
        let m = face_on();
        let r = ray(&m, (0.0, 0.0), FULL_HD).unwrap();
        assert!(r.dir[0] < 0.0 && r.dir[1] > 0.0 && r.dir[2] < 0.0);
    }

    #[test]
    fn keys_and_knobs_are_hit_where_they_are_drawn() {
        for m in [face_on(), three_quarter()] {
            assert_eq!(name(at(&m, [-0.045, 0.0134, 0.003])), Some("MENU"));
            assert_eq!(name(at(&m, [-0.0767, 0.0736, 0.0148])), Some("PBT_IN"));
            // Just off the key: nothing (the panel itself is not a control).
            assert_eq!(name(at(&m, [-0.045, 0.0220, 0.0])), None);
        }
    }

    #[test]
    fn concentric_knobs_split_by_ring_radius() {
        let m = face_on();
        // On the outer ring's top, between the radii: the outer knob.
        assert_eq!(name(at(&m, [-0.0767 + 0.0116, 0.0736, 0.0065])), Some("PBT_OUT"));
        assert_eq!(name(at(&m, [-0.0767, 0.0736 - 0.0120, 0.0065])), Some("PBT_OUT"));
        // Inside the inner radius: the inner knob, whose top is nearer.
        assert_eq!(name(at(&m, [-0.0767 + 0.008, 0.0736, 0.0148])), Some("PBT_IN"));
        assert_eq!(name(at(&m, [-0.0767 - 0.003, 0.0736 + 0.004, 0.0148])), Some("PBT_IN"));
        // Outside both.
        assert_eq!(name(at(&m, [-0.0767 + 0.0140, 0.0736, 0.0])), None);
    }

    #[test]
    fn from_an_angle_the_inner_knobs_side_hides_the_rings_far_part() {
        // From the left, aim at the ring's top on the far (right) side of
        // the inner knob, low enough that the taller inner knob is in the
        // way: the inner knob is what is hit.
        let m = camera([-0.35, 0.0736, 0.12], [-0.0767, 0.0736, 0.0], 30.0, 16.0 / 9.0);
        assert_eq!(name(at(&m, [-0.0767 + 0.0116, 0.0736, 0.0065])), Some("PBT_IN"));
        // The near side of the ring is still the ring.
        assert_eq!(name(at(&m, [-0.0767 - 0.0116, 0.0736, 0.0065])), Some("PBT_OUT"));
    }

    #[test]
    fn the_push_on_a_knob_is_never_picked_but_belongs_to_it() {
        let (c, _) = panel();
        assert!(is_push(&c[1]) && !is_push(&c[2]) && !is_push(&c[0]));
        assert_eq!(push_of(&c, &c[2]), Some(1));
        assert_eq!(push_of(&c, &c[3]), None);
    }

    #[test]
    fn a_hit_on_the_lcd_is_its_pixel() {
        for m in [face_on(), three_quarter()] {
            let (c, s) = panel();
            // Pixel (x, y) is centred at the corners' interpolation.
            for (x, y) in [(0u16, 0u16), (240, 136), (479, 271), (17, 250)] {
                let u = (x as f32 + 0.5) / 480.0;
                let v = (y as f32 + 0.5) / 272.0;
                let p = [-0.053 + u * 0.096, 0.08 - v * 0.0544, -0.0009];
                let px = project(&m, p, FULL_HD).unwrap();
                let h = pick(&c, &s, &ray(&m, px, FULL_HD).unwrap()).unwrap();
                assert_eq!(c[h.control].kind, Kind::Touch);
                assert_eq!(h.lcd, Some((x, y)), "pixel {x},{y} at {px:?}");
            }
        }
    }

    #[test]
    fn off_the_glass_the_lcd_clamps_only_when_asked() {
        let (_, s) = panel();
        let m = face_on();
        let px = project(&m, [0.06, 0.1, -0.0009], FULL_HD).unwrap();
        let r = ray(&m, px, FULL_HD).unwrap();
        assert_eq!(lcd_hit(&s, &r, false), None);
        assert_eq!(lcd_hit(&s, &r, true).map(|h| h.1), Some((479, 0)));
    }

    #[test]
    fn a_knobs_angle_is_anticlockwise_from_three_oclock() {
        let (c, _) = panel();
        let m = face_on();
        for deg in [0.0f32, 45.0, 90.0, 180.0, -60.0] {
            let a = deg.to_radians();
            let p = [-0.0767 + 0.006 * a.cos(), 0.0736 + 0.006 * a.sin(), 0.0148];
            let r = ray(&m, project(&m, p, FULL_HD).unwrap(), FULL_HD).unwrap();
            let (got, radius) = knob_angle(&c[2], &r).unwrap();
            assert!(math::wrap(got - a).abs() < 1e-3, "{deg}: {}", got.to_degrees());
            assert!((radius - 0.006).abs() < 1e-5);
        }
    }
}
