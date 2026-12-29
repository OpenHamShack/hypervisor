//! A small radio for the panel's tests, written here from
//! notes/radio-asset.md rather than with tools/asset (so the tests need no
//! private asset): a back plate, a key, three knobs - two of them a
//! concentric pair - and a screen, each part one flat face of its own
//! colour, so a picture of it says which part is where. Its controls carry
//! the IC-7300's fpctl names and ids, so its lines drive a real table.
use radio3d::panel::{Control, Kind, Screen};
use radio3d::{HEADER, MAGIC, fnv64, mat};

pub const RED: [f32; 3] = [1.0, 0.0, 0.0];
pub const BLUE: [f32; 3] = [0.0, 0.0, 1.0];
pub const GREEN: [f32; 3] = [0.0, 1.0, 0.0];
pub const YELLOW: [f32; 3] = [1.0, 1.0, 0.0];
pub const CYAN: [f32; 3] = [0.0, 1.0, 1.0];

/// A face: x0..x1, y0..y1 at z, one material.
struct Face {
    x: [f32; 2],
    y: [f32; 2],
    z: f32,
    mat: u32,
}

struct Part {
    name: &'static str,
    kind: u32,
    pivot: [f32; 3],
    travel: f32,
    faces: Vec<Face>,
}

fn sq(c: [f32; 2], r: f32, z: f32, mat: u32) -> Face {
    Face { x: [c[0] - r, c[0] + r], y: [c[1] - r, c[1] + r], z, mat }
}

/// Where things are (metres): the AF/RF pair and MULTI low left and
/// right of the screen, the main dial on the right, MENU on the left.
pub const MENU: ([f32; 2], [f32; 2]) = ([-0.07, -0.05], [0.035, 0.045]);
pub const AF: [f32; 2] = [-0.08, 0.012];
pub const DIAL: [f32; 2] = [0.07, 0.03];
pub const MULTI: [f32; 2] = [0.035, 0.012];
pub const LCD: ([f32; 2], [f32; 2]) = ([-0.03, 0.03], [0.015, 0.045]);

fn parts() -> Vec<Part> {
    let knob = |name, c: [f32; 2], r, z, mat| Part { name, kind: 2, pivot: [c[0], c[1], 0.0], travel: 0.001, faces: vec![sq(c, r, z, mat)] };
    vec![
        // The plate sits behind the screen, which is recessed into it.
        Part { name: "scenery", kind: 0, pivot: [0.0; 3], travel: 0.0,
               faces: vec![Face { x: [-0.1, 0.1], y: [0.0, 0.06], z: -0.002, mat: 0 }] },
        knob("ctl_AF", AF, 0.006, 0.012, 2),
        knob("ctl_MAIN_DIAL", DIAL, 0.015, 0.02, 3),
        Part { name: "ctl_MENU", kind: 1, pivot: [-0.06, 0.04, 0.0], travel: 0.001,
               faces: vec![Face { x: MENU.0, y: MENU.1, z: 0.003, mat: 1 }] },
        knob("ctl_MULTI", MULTI, 0.005, 0.008, 4),
        knob("ctl_RF_SQL", AF, 0.01, 0.009, 5),
        Part { name: "lcd_screen", kind: 3, pivot: [0.0; 3], travel: 0.0,
               faces: vec![Face { x: LCD.0, y: LCD.1, z: -0.0009, mat: 6 }] },
    ]
}

/// The file.
pub fn bytes() -> Vec<u8> {
    let put = |v: &mut Vec<u8>, w: u32| v.extend_from_slice(&w.to_le_bytes());
    let putf = |v: &mut Vec<u8>, f: f32| v.extend_from_slice(&f.to_le_bytes());
    let named = |v: &mut Vec<u8>, s: &str| {
        let mut n = s.as_bytes().to_vec();
        n.resize(24, 0);
        v.extend(n);
    };
    // One 2x2 grey texture with its 1x1 level, for the plate.
    let mut texels = Vec::new();
    for t in [0x8410u16, 0x8410, 0x8410, 0x8410, 0x8410] {
        texels.extend_from_slice(&t.to_le_bytes());
    }
    let mut mats = Vec::new();
    let colours = [[0.5, 0.5, 0.5], RED, BLUE, GREEN, YELLOW, CYAN, [1.0, 1.0, 1.0]];
    for (i, c) in colours.iter().enumerate() {
        named(&mut mats, ["plate", "red", "blue", "green", "yellow", "cyan", "lcd"][i]);
        let (flags, tex) = match i {
            0 => (mat::TEXTURED, 0),
            6 => (mat::SCREEN, radio3d::NONE),
            _ => (0, radio3d::NONE),
        };
        put(&mut mats, flags);
        put(&mut mats, tex);
        for f in [c[0], c[1], c[2], 1.0, 0.0, 0.0, 0.0, 0.5, 0.0] {
            putf(&mut mats, f);
        }
        mats.resize(mats.len() + 12, 0);
    }
    let (mut nodes, mut batches, mut verts, mut idx) = (Vec::new(), Vec::new(), Vec::new(), Vec::new());
    let (mut nb, mut nv, mut ni) = (0u32, 0u32, 0u32);
    let (mut lo, mut hi) = ([f32::MAX; 3], [f32::MIN; 3]);
    for p in parts() {
        named(&mut nodes, p.name);
        put(&mut nodes, p.kind);
        put(&mut nodes, nb);
        put(&mut nodes, p.faces.len() as u32);
        for f in p.pivot.into_iter().chain([0.0, 0.0, 1.0, p.travel]) {
            putf(&mut nodes, f);
        }
        for f in &p.faces {
            // Counter-clockwise seen from the front: (x0,y0) (x1,y0) (x1,y1) (x0,y1).
            for (k, (x, y)) in [(f.x[0], f.y[0]), (f.x[1], f.y[0]), (f.x[1], f.y[1]), (f.x[0], f.y[1])].into_iter().enumerate() {
                for (a, v) in [x, y, f.z].into_iter().enumerate() {
                    putf(&mut verts, v);
                    lo[a] = lo[a].min(v);
                    hi[a] = hi[a].max(v);
                }
                verts.extend_from_slice(&[0, 0, 127, 0]);
                let (u, v) = ([0u16, 65535, 65535, 0][k], [65535u16, 65535, 0, 0][k]);
                verts.extend_from_slice(&u.to_le_bytes());
                verts.extend_from_slice(&v.to_le_bytes());
            }
            for i in [0u16, 1, 2, 0, 2, 3] {
                idx.extend_from_slice(&i.to_le_bytes());
            }
            for w in [f.mat, ni, 6, nv, 4] {
                put(&mut batches, w);
            }
            nb += 1;
            nv += 4;
            ni += 6;
        }
    }
    // Layout: header, the six tables on 16-byte boundaries, then the texels on 64.
    let mut out = vec![0u8; HEADER];
    let align = |v: &mut Vec<u8>, k: usize| v.resize(v.len().div_ceil(k) * k, 0);
    let mut sections = Vec::new();
    let tex_at = out.len();
    out.resize(out.len() + 32, 0);
    sections.push((tex_at, 1));
    for (data, count) in [(&mats, colours.len()), (&nodes, 7), (&batches, nb as usize), (&verts, nv as usize), (&idx, ni as usize)] {
        align(&mut out, 16);
        sections.push((out.len(), count));
        out.extend_from_slice(data);
    }
    align(&mut out, 64);
    let texel_at = out.len();
    sections.push((texel_at, texels.len()));
    out.extend_from_slice(&texels);
    let mut rec = Vec::new();
    for w in [1, 2, 2, 2, texel_at as u32, texels.len() as u32, 0, 0] {
        put(&mut rec, w);
    }
    out[tex_at..tex_at + 32].copy_from_slice(&rec);
    let n = out.len() as u32;
    out[..8].copy_from_slice(MAGIC);
    out[8..12].copy_from_slice(&1u32.to_le_bytes());
    out[12..16].copy_from_slice(&(HEADER as u32).to_le_bytes());
    out[16..20].copy_from_slice(&n.to_le_bytes());
    for (i, (off, count)) in sections.iter().chain([&(0, 0)]).enumerate() {
        out[32 + 8 * i..36 + 8 * i].copy_from_slice(&(*off as u32).to_le_bytes());
        out[36 + 8 * i..40 + 8 * i].copy_from_slice(&(*count as u32).to_le_bytes());
    }
    for (i, f) in lo.into_iter().chain(hi).enumerate() {
        out[96 + 4 * i..100 + 4 * i].copy_from_slice(&f.to_le_bytes());
    }
    let body = fnv64(&out[HEADER..]);
    out[24..32].copy_from_slice(&body.to_le_bytes());
    let head = fnv64(&out[..120]);
    out[120..128].copy_from_slice(&head.to_le_bytes());
    out
}

fn id(kind: parts::fpctl::Kind, name: &str) -> u8 {
    ic7300::fpctl::TABLES.lookup(kind, name).unwrap() as u8
}

/// Its control table, as tools/asset would generate it.
pub fn table() -> super::Table {
    use parts::fpctl::Kind as K;
    let z = [0.0, 0.0, 1.0];
    let ctl = |name, kind, id, node, c: [f32; 2], r_in, r_out, top: f32, detents, range| Control {
        name, kind, id, node, pivot: [c[0], c[1], 0.0], axis: z,
        min: [c[0] - r_out, c[1] - r_out, 0.0], max: [c[0] + r_out, c[1] + r_out, top],
        r_in, r_out, detents_per_rev: detents, range_deg: range,
    };
    let controls = vec![
        Control { name: "MENU", kind: Kind::Key, id: id(K::Key, "MENU"), node: 3, pivot: [-0.06, 0.04, 0.0], axis: z,
                  min: [MENU.0[0], MENU.1[0], 0.0], max: [MENU.0[1], MENU.1[1], 0.003],
                  r_in: 0.0, r_out: 0.0, detents_per_rev: 0, range_deg: 0.0 },
        ctl("MAIN_DIAL", Kind::Encoder, id(K::Encoder, "MAIN_DIAL"), 2, DIAL, 0.0, 0.015, 0.02, 50, 0.0),
        ctl("MULTI", Kind::Encoder, id(K::Encoder, "MULTI"), 4, MULTI, 0.0, 0.005, 0.008, 24, 0.0),
        ctl("MULTI_PUSH", Kind::Key, id(K::Key, "MULTI_PUSH"), 4, MULTI, 0.0, 0.005, 0.008, 0, 0.0),
        ctl("AF", Kind::Pot, id(K::Pot, "AF"), 1, AF, 0.0, 0.006, 0.012, 0, 270.0),
        ctl("RF_SQL", Kind::Pot, id(K::Pot, "RF_SQL"), 5, AF, 0.006, 0.01, 0.009, 0, 270.0),
        Control { name: "TOUCH", kind: Kind::Touch, id: 0, node: 6, pivot: [0.0; 3], axis: z,
                  min: [LCD.0[0], LCD.1[0], -0.0009], max: [LCD.0[1], LCD.1[1], -0.0009],
                  r_in: 0.0, r_out: 0.0, detents_per_rev: 0, range_deg: 0.0 },
    ];
    let screen = Screen {
        corners: [[LCD.0[0], LCD.1[1], -0.0009], [LCD.0[1], LCD.1[1], -0.0009], [LCD.0[1], LCD.1[0], -0.0009], [LCD.0[0], LCD.1[0], -0.0009]],
        pixels: (480, 272),
        node: 6,
        material: 6,
    };
    super::Table { controls: Box::leak(controls.into_boxed_slice()), screen: Box::leak(Box::new(screen)), leds: &[] }
}
