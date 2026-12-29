//! The radio drawn on the CPU, for a window with no OpenGL: Windows'
//! Direct3D 12 fallback (main.rs), which is what a VM, a Remote Desktop
//! session or a PC on Microsoft's basic display driver gets. Losing the
//! radio's body there would leave exactly those users with the bare screen.
//!
//! The same scene and camera as the GPU path (scene.rs, gl.rs), drawn as
//! a GPU would: a depth buffer, perspective-correct texture coordinates,
//! the mip level that fits each triangle sampled bilinearly, and the
//! per-vertex light. Rows are split between threads. It is redrawn only
//! when something on the panel moves or the view is resized; the live LCD
//! is drawn over it by egui as a textured quad (main.rs), so a new frame
//! from the radio costs nothing here. The screen's own triangles are left
//! black underneath.
use super::scene::{Scene, Tex};
use super::{CLEAR, Pose};
use gfx3d::math::{self, Mat4};

/// A triangle in view pixels, ready to fill.
#[derive(Clone, Copy)]
struct Tri {
    /// x, y, depth (z / w), 1 / w, u / w, v / w, light / w, per corner.
    p: [[f32; 7]; 3],
    tex: Option<usize>,
    colour: u32,
    level: usize,
}

/// Draw `scene` through `clip` into a `w` x `h` RGBA image.
pub fn render(scene: &Scene, clip: &Mat4, poses: &[Pose], leds: radio3d::leds::Leds, w: usize, h: usize) -> Vec<u8> {
    let tris = setup(scene, clip, poses, leds, w, h);
    let mut rgba = vec![0u8; w * h * 4];
    for px in rgba.chunks_exact_mut(4) {
        px.copy_from_slice(&[CLEAR[0], CLEAR[1], CLEAR[2], 255]);
    }
    let threads = std::thread::available_parallelism().map_or(1, |n| n.get()).clamp(1, 16);
    let band = h.div_ceil(threads).max(1);
    std::thread::scope(|s| {
        for (k, rows) in rgba.chunks_mut(band * w * 4).enumerate() {
            let tris = &tris;
            s.spawn(move || fill(scene, tris, rows, w, k * band));
        }
    });
    rgba
}

fn setup(scene: &Scene, clip: &Mat4, poses: &[Pose], leds: radio3d::leds::Leds, w: usize, h: usize) -> Vec<Tri> {
    // Every node's matrix: the camera's, times its own if it moves.
    let mut node_m = vec![*clip; scene.nodes.len()];
    for p in poses {
        node_m[p.node] = math::mul(clip, &p.matrix(scene));
    }
    let mut tris = Vec::with_capacity(scene.indices.len() / 3);
    for d in &scene.draws {
        let m = &node_m[d.node];
        let (tex, colour) = match (d.led, d.tex) {
            (Some(ch), _) => (None, leds.colour(ch)),
            // Black under the LCD that egui draws over it.
            (None, Tex::Lcd) => (None, 0xff00_0000),
            (None, Tex::Chain(c)) => (Some(c), 0),
        };
        for t in scene.indices[d.indices.clone()].chunks_exact(3) {
            let mut p = [[0f32; 7]; 3];
            let mut behind = false;
            for (k, &vi) in t.iter().enumerate() {
                let v = vi as usize;
                let pos = scene.positions[v];
                let c = math::transform(m, [pos[0], pos[1], pos[2], 1.0]);
                if c[3] <= 1e-6 {
                    behind = true;
                    break;
                }
                let iw = 1.0 / c[3];
                let uv = scene.uvs[v];
                p[k] = [
                    (c[0] * iw + 1.0) * 0.5 * w as f32,
                    (1.0 - c[1] * iw) * 0.5 * h as f32,
                    c[2] * iw,
                    iw,
                    uv[0] * iw,
                    uv[1] * iw,
                    scene.light[v] * iw,
                ];
            }
            if behind {
                continue;
            }
            let area = (p[1][0] - p[0][0]) * (p[2][1] - p[0][1]) - (p[2][0] - p[0][0]) * (p[1][1] - p[0][1]);
            if area.abs() < 1e-6 {
                continue;
            }
            // The mip level whose texels are about a pixel each over this
            // triangle (it is near enough flat-on that one level fits all
            // of it).
            let level = match tex {
                Some(c) => {
                    let ch = &scene.chains[c];
                    let uv = |k: usize| [p[k][4] / p[k][3], p[k][5] / p[k][3]];
                    let (a, b, cc) = (uv(0), uv(1), uv(2));
                    let texels = ((b[0] - a[0]) * (cc[1] - a[1]) - (cc[0] - a[0]) * (b[1] - a[1])).abs() * (ch.w * ch.h) as f32;
                    let lod = 0.5 * (texels / area.abs()).max(1.0).log2();
                    (lod.floor() as usize).min(ch.levels.len() - 1)
                }
                None => 0,
            };
            tris.push(Tri { p, tex, colour, level });
        }
    }
    tris
}

/// Fill rows `y0..` of the image held in `rows` with every triangle.
fn fill(scene: &Scene, tris: &[Tri], rows: &mut [u8], w: usize, y0: usize) {
    let h = rows.len() / (w * 4);
    let mut depth = vec![f32::INFINITY; w * h];
    for t in tris {
        let p = &t.p;
        let min_x = p.iter().map(|v| v[0]).fold(f32::MAX, f32::min).floor().max(0.0) as usize;
        let max_x = (p.iter().map(|v| v[0]).fold(f32::MIN, f32::max).ceil() as isize).min(w as isize - 1);
        let min_y = (p.iter().map(|v| v[1]).fold(f32::MAX, f32::min).floor() as isize).max(y0 as isize);
        let max_y = (p.iter().map(|v| v[1]).fold(f32::MIN, f32::max).ceil() as isize).min((y0 + h) as isize - 1);
        if max_x < min_x as isize || max_y < min_y {
            continue;
        }
        let area = (p[1][0] - p[0][0]) * (p[2][1] - p[0][1]) - (p[2][0] - p[0][0]) * (p[1][1] - p[0][1]);
        let inv = 1.0 / area;
        let edge = |a: &[f32; 7], b: &[f32; 7], x: f32, y: f32| (b[0] - a[0]) * (y - a[1]) - (b[1] - a[1]) * (x - a[0]);
        for y in min_y..=max_y {
            let py = y as f32 + 0.5;
            let row = (y as usize - y0) * w;
            for x in min_x..=max_x as usize {
                let px = x as f32 + 0.5;
                // Barycentrics, either winding: both faces are drawn and
                // the depth test sorts them, as on the GPU with culling off.
                let b0 = edge(&p[1], &p[2], px, py) * inv;
                let b1 = edge(&p[2], &p[0], px, py) * inv;
                let b2 = 1.0 - b0 - b1;
                if b0 < 0.0 || b1 < 0.0 || b2 < 0.0 {
                    continue;
                }
                let z = b0 * p[0][2] + b1 * p[1][2] + b2 * p[2][2];
                let at = row + x;
                if !(-1.0..=1.0).contains(&z) || z >= depth[at] {
                    continue;
                }
                depth[at] = z;
                let iw = b0 * p[0][3] + b1 * p[1][3] + b2 * p[2][3];
                let lerp = |k: usize| (b0 * p[0][k] + b1 * p[1][k] + b2 * p[2][k]) / iw;
                let light = lerp(6).clamp(0.0, 1.0);
                let c = match t.tex {
                    Some(c) => sample(&scene.chains[c], t.level, lerp(4), lerp(5)),
                    None => t.colour,
                };
                let o = at * 4;
                let ch = |sh: u32| (((c >> sh) & 255) as f32 * light + 0.5) as u8;
                rows[o..o + 4].copy_from_slice(&[ch(16), ch(8), ch(0), 255]);
            }
        }
    }
}

/// Level `l` of `chain` at (u, v), bilinear, clamped to the edge.
fn sample(chain: &super::scene::Chain, l: usize, u: f32, v: f32) -> u32 {
    let (w, h, t) = chain.level(l);
    let x = (u * w as f32 - 0.5).clamp(0.0, w as f32 - 1.0);
    let y = (v * h as f32 - 0.5).clamp(0.0, h as f32 - 1.0);
    let (x0, y0) = (x as u32, y as u32);
    let (x1, y1) = ((x0 + 1).min(w - 1), (y0 + 1).min(h - 1));
    let (fx, fy) = (x - x0 as f32, y - y0 as f32);
    let at = |x: u32, y: u32| t[(y * w + x) as usize];
    let (a, b, c, d) = (at(x0, y0), at(x1, y0), at(x0, y1), at(x1, y1));
    let mix = |sh: u32| {
        let g = |p: u32| ((p >> sh) & 255) as f32;
        let top = g(a) + (g(b) - g(a)) * fx;
        let bottom = g(c) + (g(d) - g(c)) * fx;
        ((top + (bottom - top) * fy + 0.5) as u32).min(255) << sh
    };
    0xff00_0000 | mix(16) | mix(8) | mix(0)
}
