//! The little 3D maths the renderer needs, without libm: EL2 is built
//! soft-float (it must never touch the FP registers on core 0, where they
//! hold the guest's VFP state), so every operation here is a library call
//! and the code does a few hundred of them a frame - the camera matrix -
//! never one a vertex. The vertices are transformed by the QPUs.

pub type Vec3 = [f32; 3];
/// Row-major: a point p goes to M p, each row dotted with (x, y, z, w),
/// which is how the vertex shader reads its uniforms.
pub type Mat4 = [[f32; 4]; 4];

pub const PI: f32 = core::f32::consts::PI;

/// sin(x) to about 1e-6 over any range a camera angle takes.
pub fn sin(x: f32) -> f32 {
    // Reduce to [-pi, pi], then to [-pi/2, pi/2] by symmetry.
    let tau = 2.0 * PI;
    let mut x = x - tau * floor(x / tau + 0.5);
    if x > PI / 2.0 {
        x = PI - x;
    } else if x < -PI / 2.0 {
        x = -PI - x;
    }
    let x2 = x * x;
    // Taylor to x^11: error below 6e-8 at pi/2.
    x * (1.0 - x2 / 6.0 * (1.0 - x2 / 20.0 * (1.0 - x2 / 42.0 * (1.0 - x2 / 72.0 * (1.0 - x2 / 110.0)))))
}

pub fn cos(x: f32) -> f32 {
    sin(x + PI / 2.0)
}

pub fn floor(x: f32) -> f32 {
    let t = x as i64 as f32;
    if t > x { t - 1.0 } else { t }
}

pub fn sqrt(x: f32) -> f32 {
    if x <= 0.0 {
        return 0.0;
    }
    // A first guess from the exponent, then Newton's method.
    let mut y = f32::from_bits((x.to_bits() >> 1) + 0x1fc0_0000);
    for _ in 0..4 {
        y = 0.5 * (y + x / y);
    }
    y
}

pub fn tan(x: f32) -> f32 {
    sin(x) / cos(x)
}

pub fn add(a: Vec3, b: Vec3) -> Vec3 {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

pub fn sub(a: Vec3, b: Vec3) -> Vec3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

pub fn dot(a: Vec3, b: Vec3) -> f32 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

pub fn cross(a: Vec3, b: Vec3) -> Vec3 {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}

pub fn normalize(a: Vec3) -> Vec3 {
    let l = sqrt(dot(a, a));
    if l == 0.0 { a } else { [a[0] / l, a[1] / l, a[2] / l] }
}

pub fn mul(a: &Mat4, b: &Mat4) -> Mat4 {
    let mut m = [[0.0; 4]; 4];
    for (i, row) in m.iter_mut().enumerate() {
        for (j, v) in row.iter_mut().enumerate() {
            *v = a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j] + a[i][3] * b[3][j];
        }
    }
    m
}

pub fn transform(m: &Mat4, p: [f32; 4]) -> [f32; 4] {
    let mut out = [0.0; 4];
    for (o, row) in out.iter_mut().zip(m) {
        *o = row[0] * p[0] + row[1] * p[1] + row[2] * p[2] + row[3] * p[3];
    }
    out
}

/// GL's perspective projection: `fovy` radians vertically, z from -near
/// to -far in view space onto -W..W.
pub fn perspective(fovy: f32, aspect: f32, near: f32, far: f32) -> Mat4 {
    let f = 1.0 / tan(fovy / 2.0);
    [
        [f / aspect, 0.0, 0.0, 0.0],
        [0.0, f, 0.0, 0.0],
        [0.0, 0.0, (far + near) / (near - far), 2.0 * far * near / (near - far)],
        [0.0, 0.0, -1.0, 0.0],
    ]
}

/// GL's look-at view matrix: the eye at the origin looking down -z, y up.
pub fn look_at(eye: Vec3, target: Vec3, up: Vec3) -> Mat4 {
    let f = normalize(sub(target, eye));
    let s = normalize(cross(f, up));
    let u = cross(s, f);
    [
        [s[0], s[1], s[2], -dot(s, eye)],
        [u[0], u[1], u[2], -dot(u, eye)],
        [-f[0], -f[1], -f[2], dot(f, eye)],
        [0.0, 0.0, 0.0, 1.0],
    ]
}

/// From GL clip space (x and y -1..1 across the screen, y up) to the
/// space the vertex shader expects: x and y in units of the guard band
/// (Frame::guard_band, which is wider than the screen) and y down, since
/// V3D's first row - the frame buffer's first, the HVS's top - is y = 0.
pub fn to_guard_band(width: u16, height: u16, guard: (f32, f32)) -> Mat4 {
    [
        [width as f32 / 2.0 / guard.0, 0.0, 0.0, 0.0],
        [0.0, -(height as f32) / 2.0 / guard.1, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sine_and_cosine_are_accurate_across_turns() {
        for i in -2000..2000 {
            let x = i as f32 * 0.01;
            assert!((sin(x) - x.sin()).abs() < 2e-6, "sin {x}");
            assert!((cos(x) - x.cos()).abs() < 2e-6, "cos {x}");
        }
    }

    #[test]
    fn square_roots() {
        for x in [1e-4f32, 0.25, 2.0, 3.0, 100.0, 12345.0] {
            assert!((sqrt(x) - x.sqrt()).abs() / x.sqrt() < 1e-6, "{x}");
        }
        assert_eq!(sqrt(0.0), 0.0);
    }

    #[test]
    fn a_point_ahead_of_the_camera_lands_in_the_middle_of_the_screen() {
        let view = look_at([0.0, 0.0, 5.0], [0.0, 0.0, 0.0], [0.0, 1.0, 0.0]);
        let proj = perspective(PI / 4.0, 16.0 / 9.0, 0.1, 100.0);
        let m = mul(&proj, &view);
        let c = transform(&m, [0.0, 0.0, 0.0, 1.0]);
        assert!(c[0].abs() < 1e-6 && c[1].abs() < 1e-6);
        let z = c[2] / c[3] * 0.5 + 0.5;
        assert!(z > 0.0 && z < 1.0, "inside the depth range: {z}");
        // Up in the world is up on the screen: y negative after the guard
        // band's flip, i.e. above the centre row.
        let g = mul(&to_guard_band(1920, 1080, (960.0, 960.0)), &m);
        let up = transform(&g, [0.0, 1.0, 0.0, 1.0]);
        assert!(up[1] / up[3] < 0.0);
        // The screen's top edge is the frustum's: 540 of 960 guard pixels.
        let half = tan(PI / 8.0) * 5.0;
        let top = transform(&g, [0.0, half, 0.0, 1.0]);
        assert!((top[1] / top[3] * 960.0 + 540.0).abs() < 0.01);
    }
}
