//! What is drawn: meshes as the vertex shader takes them (position, then
//! texture s and t, then a light level baked per vertex) and 16-bit
//! indices, written into GPU memory once.
//!
//! Until the radio's own model arrives this is first light's test scene:
//! a box of about the IC-7300's proportions with the live LCD on a quad
//! just proud of its front, where the radio's screen is.

/// A mesh being written: vertices and indices into fixed slices.
pub struct Mesh<'a> {
    pub vertices: &'a mut [f32],
    pub indices: &'a mut [u16],
    pub nv: usize,
    pub ni: usize,
}

/// Floats a vertex.
pub const VERTEX_FLOATS: usize = 7;

impl<'a> Mesh<'a> {
    pub fn new(vertices: &'a mut [f32], indices: &'a mut [u16]) -> Self {
        Mesh { vertices, indices, nv: 0, ni: 0 }
    }

    pub fn vertex(&mut self, p: [f32; 3], st: [f32; 2], light: f32) -> u16 {
        let at = self.nv * VERTEX_FLOATS;
        self.vertices[at..at + VERTEX_FLOATS].copy_from_slice(&[p[0], p[1], p[2], 1.0, st[0], st[1], light]);
        self.nv += 1;
        (self.nv - 1) as u16
    }

    /// A quad from four corners in order round its edge (top left, top
    /// right, bottom right, bottom left as seen from its front), the
    /// texture's top left at the first.
    pub fn quad(&mut self, c: [[f32; 3]; 4], st: [[f32; 2]; 4], light: f32) {
        let b = self.nv as u16;
        for (p, t) in c.iter().zip(st.iter()) {
            self.vertex(*p, *t, light);
        }
        self.indices[self.ni..self.ni + 6].copy_from_slice(&[b, b + 1, b + 2, b, b + 2, b + 3]);
        self.ni += 6;
    }
}

/// Lambert with an ambient floor, for a face facing `n` lit from `l`
/// (both unit length): baked per vertex, since the light is fixed in the
/// world and only the camera moves.
pub fn light(n: [f32; 3], l: [f32; 3]) -> f32 {
    let d = n[0] * l[0] + n[1] * l[1] + n[2] * l[2];
    0.35 + 0.65 * d.max(0.0)
}

/// The radio body's size (x, y, z half-extents, metres-ish), its front
/// at z = 0, and the screen's rectangle on it (left, top, width, height).
pub const BODY: [f32; 3] = [1.2, 0.48, 1.2];
pub const SCREEN: [f32; 4] = [-0.62, 0.36, 0.96, 0.544];

/// The light, from the upper left front.
pub const SUN: [f32; 3] = [-0.408_248, 0.408_248, 0.816_497];

/// The box: six faces, each tiled once with the body texture.
pub fn body(m: &mut Mesh) {
    let [x, y, z] = BODY;
    let st = [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]];
    let faces: [([[f32; 3]; 4], [f32; 3]); 6] = [
        ([[-x, y, 0.0], [x, y, 0.0], [x, -y, 0.0], [-x, -y, 0.0]], [0.0, 0.0, 1.0]),
        ([[x, y, -2.0 * z], [-x, y, -2.0 * z], [-x, -y, -2.0 * z], [x, -y, -2.0 * z]], [0.0, 0.0, -1.0]),
        ([[-x, y, -2.0 * z], [x, y, -2.0 * z], [x, y, 0.0], [-x, y, 0.0]], [0.0, 1.0, 0.0]),
        ([[-x, -y, 0.0], [x, -y, 0.0], [x, -y, -2.0 * z], [-x, -y, -2.0 * z]], [0.0, -1.0, 0.0]),
        ([[x, y, 0.0], [x, y, -2.0 * z], [x, -y, -2.0 * z], [x, -y, 0.0]], [1.0, 0.0, 0.0]),
        ([[-x, y, -2.0 * z], [-x, y, 0.0], [-x, -y, 0.0], [-x, -y, -2.0 * z]], [-1.0, 0.0, 0.0]),
    ];
    for (c, n) in faces {
        m.quad(c, st, light(n, SUN));
    }
}

/// The LCD: unlit (it makes its own light), a hair in front of the body
/// so depth never has to separate them.
pub fn screen(m: &mut Mesh) {
    let [l, t, w, h] = SCREEN;
    let z = 0.004;
    m.quad(
        [[l, t, z], [l + w, t, z], [l + w, t - h, z], [l, t - h, z]],
        [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]],
        1.0,
    );
}

/// The body texture: dark grey with a faint panel grid, 64 x 64.
pub fn body_texel(x: u32, y: u32) -> u32 {
    let edge = x.is_multiple_of(32) || y.is_multiple_of(32);
    let v = if edge { 0x30 } else { 0x48 + ((x * 7 + y * 13) % 5) };
    0xff00_0000 | v << 16 | v << 8 | (v + 6)
}

/// The test card shown until the guest has an LCD: colour bars over a
/// grey ramp, with a 16-pixel grid, at the LCD's 480 x 272.
pub fn test_card(x: u32, y: u32) -> u32 {
    const BARS: [u32; 8] = [0xffffff, 0xffff00, 0x00ffff, 0x00ff00, 0xff00ff, 0xff0000, 0x0000ff, 0x000000];
    if x.is_multiple_of(16) || y.is_multiple_of(16) {
        return 0xff40_4040;
    }
    if y < 180 {
        0xff00_0000 | BARS[(x / 60) as usize % 8]
    } else {
        // A ramp over the IC-7300's 480 columns, held white past them on a
        // wider LCD.
        let g = (x * 255 / 479).min(255);
        0xff00_0000 | g << 16 | g << 8 | g
    }
}

/// The test scene into GPU memory as draws: the box with the body
/// texture, the screen with the LCD's (`lcd`, its uniform words). Returns
/// the vertices and triangles.
pub fn load<T: crate::model::Textures>(up: &mut crate::model::Upload<T>, lcd: [u32; 2]) -> Result<(usize, usize), &'static str> {
    let (mut v, mut i) = ([0f32; 7 * 28], [0u16; 42]);
    let mut m = Mesh::new(&mut v, &mut i);
    body(&mut m);
    let body_count = m.ni;
    screen(&mut m);
    let (nv, ni) = (m.nv, m.ni);
    for (o, f) in up.vertices.chunks_exact_mut(4).zip(&v[..nv * VERTEX_FLOATS]) {
        o.copy_from_slice(&f.to_le_bytes());
    }
    for (o, k) in up.indices.chunks_exact_mut(2).zip(&i[..ni]) {
        o.copy_from_slice(&k.to_le_bytes());
    }
    let body = up.textures.chain(64, 64, 1, true, &mut |_, x, y| body_texel(x, y))?;
    up.draws[0] = crate::model::Draw { vertex_offset: 0, index_offset: 0, count: body_count as u32, max_index: 23, texture: body, screen: false };
    up.draws[1] = crate::model::Draw { vertex_offset: 0, index_offset: body_count * 2, count: (ni - body_count) as u32, max_index: nv as u32 - 1, texture: lcd, screen: true };
    up.n = 2;
    Ok((nv, ni / 3))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_test_scene_is_two_meshes_of_whole_quads() {
        let (mut v, mut i) = ([0f32; 7 * 64], [0u16; 64]);
        let mut m = Mesh::new(&mut v, &mut i);
        body(&mut m);
        assert_eq!((m.nv, m.ni), (24, 36));
        screen(&mut m);
        assert_eq!((m.nv, m.ni), (28, 42));
        assert!(m.indices[..m.ni].iter().all(|&k| (k as usize) < m.nv));
        // w is 1 for every vertex.
        assert!(m.vertices.chunks(7).take(28).all(|c| c[3] == 1.0));
    }

    #[test]
    fn the_screen_sits_on_the_front_face() {
        let [l, t, w, h] = SCREEN;
        assert!(l >= -BODY[0] && l + w <= BODY[0] && t <= BODY[1] && t - h >= -BODY[1]);
        assert!((w / h - 480.0 / 272.0).abs() < 0.01, "the LCD's own shape");
    }

    #[test]
    fn faces_towards_the_light_are_brighter() {
        assert!(light([0.0, 0.0, 1.0], SUN) > light([1.0, 0.0, 0.0], SUN));
        assert_eq!(light([0.0, 0.0, -1.0], SUN), 0.35);
    }
}
