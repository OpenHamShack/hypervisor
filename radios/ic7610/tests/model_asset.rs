//! The generated 3D model table (src/model.rs) against the two things it must agree with:
//! fpctl's own tables, which own the control ids, and the asset it describes, read through
//! radio3d. pack_radio.py takes the ids from fpctl.rs's text; this is what notices if fpctl
//! changes and the asset is not rebuilt.
//!
//! The whole file reads the embedded 3D asset through radio3d, so it is gated
//! on `model3d`: in the default (public) build the asset is absent and these
//! tests are compiled out rather than run against an empty slice.
#![cfg(feature = "model3d")]

use ic7610::fpctl::TABLES;
use ic7610::model::{ASSET, CONTROLS, Kind, SCREEN, UNMATCHED};
use radio3d::{Model, NodeKind, mat};
use std::collections::BTreeSet;

#[test]
fn every_fpctl_control_is_on_the_model_or_explained() {
    let mut seen = BTreeSet::new();
    for c in &CONTROLS {
        let list = match c.kind {
            Kind::Key => TABLES.keys,
            Kind::Encoder => TABLES.encoders,
            Kind::Pot => TABLES.pots,
            Kind::Touch => {
                assert_eq!(c.name, "TOUCH");
                continue;
            }
        };
        assert_eq!(list[c.id as usize], c.name, "{} has fpctl's id", c.name);
        assert!(seen.insert((c.kind as u8, c.id)), "{} listed twice", c.name);
    }
    for (name, why) in UNMATCHED {
        assert!(TABLES.keys.contains(&name) && !why.is_empty(), "{name}");
        assert!(!CONTROLS.iter().any(|c| c.name == name), "{name} is both matched and not");
    }
    let total = TABLES.keys.len() + TABLES.encoders.len() + TABLES.pots.len();
    assert_eq!(seen.len() + UNMATCHED.len(), total, "every fpctl control accounted for");
    assert_eq!(CONTROLS.iter().filter(|c| c.kind == Kind::Touch).count(), 1);
}

#[test]
fn the_table_matches_the_asset() {
    let m = Model::parse(ASSET).expect("the committed asset parses");
    for c in &CONTROLS {
        let n = m.node(c.node as usize);
        let want = match c.kind {
            Kind::Touch => NodeKind::Screen,
            Kind::Key if c.r_out > 0.0 => NodeKind::Knob, // MUTE_MAIN, MUTE_SUB, PBT_CLR, MULTI_PUSH
            Kind::Key => NodeKind::Key,
            Kind::Encoder | Kind::Pot => NodeKind::Knob,
        };
        assert_eq!(n.kind, want, "{}", c.name);
        if c.kind != Kind::Touch {
            assert_eq!((n.pivot, n.axis), (c.pivot, c.axis), "{}", c.name);
        }
        // The pick box holds every vertex the node draws.
        for b in n.first_batch..n.first_batch + n.batches {
            let b = m.batch(b as usize);
            for v in b.first_vertex..b.first_vertex + b.vertex_count {
                let p = m.vertex(v as usize).position;
                assert!((0..3).all(|k| c.min[k] <= p[k] && p[k] <= c.max[k]), "{} {p:?}", c.name);
            }
        }
        if c.kind == Kind::Encoder {
            assert!(c.detents_per_rev > 0, "{}", c.name);
        }
        if c.kind == Kind::Pot {
            assert!(c.range_deg > 0.0, "{}", c.name);
        }
    }
}

#[test]
fn the_screen_is_one_quad_mapped_onto_the_whole_framebuffer() {
    let m = Model::parse(ASSET).unwrap();
    // The texture is the framebuffer VDC5 scans out, so the model's screen is its size.
    assert_eq!((SCREEN.pixels.0 as u32, SCREEN.pixels.1 as u32), (ic7610::LCD_WIDTH, ic7610::LCD_HEIGHT));
    let n = m.node(SCREEN.node as usize);
    assert_eq!((n.name, n.kind, n.batches), ("lcd_screen", NodeKind::Screen, 1));
    let b = m.batch(n.first_batch as usize);
    assert_eq!(b.material, SCREEN.material as u32);
    let mt = m.material(b.material as usize);
    assert_eq!((mt.flags & mat::SCREEN, mt.texture), (mat::SCREEN, radio3d::NONE));
    // No other material is the screen.
    assert_eq!((0..m.materials()).filter(|&i| m.material(i).flags & mat::SCREEN != 0).count(), 1);

    // Each corner vertex carries the uv of its pixel corner: TL (0,0), TR (1,0), BR (1,1),
    // BL (0,1), with v = 0 the framebuffer's top row.
    let uvs = [[0, 0], [65535, 0], [65535, 65535], [0, 65535]];
    assert_eq!(b.vertex_count, 4);
    for (corner, uv) in SCREEN.corners.iter().zip(uvs) {
        let v = (0..4).map(|i| m.vertex((b.first_vertex + i) as usize)).find(|v| v.uv == uv).unwrap();
        assert_eq!(&v.position, corner, "uv {uv:?}");
    }
    // Upright and the right way round as seen from the front (+Z): TL is above BL and left
    // of TR; and its size is the panel's.
    let [tl, tr, br, bl] = SCREEN.corners;
    assert!(tl[1] > bl[1] && tl[0] < tr[0] && (br[0] - bl[0] - (tr[0] - tl[0])).abs() < 1e-6);
    let (w, h) = (tr[0] - tl[0], tl[1] - bl[1]);
    // Not the framebuffer's 800:480: the 7610's 7-inch panel is 154.1 x 85.9 mm, so its
    // pixels are 0.193 mm wide and 0.179 mm tall (ic7610.controls.md), and the screen is that.
    assert!((w - 0.1541).abs() < 0.0005 && (h - 0.0859).abs() < 0.0005, "{w} x {h}");
    // Its triangles face the viewer.
    for t in 0..b.index_count as usize / 3 {
        let p = |i| m.vertex((b.first_vertex + m.index(&b, 3 * t + i) as u32) as usize).position;
        let (a, b2, c) = (p(0), p(1), p(2));
        let z = (b2[0] - a[0]) * (c[1] - a[1]) - (b2[1] - a[1]) * (c[0] - a[0]);
        assert!(z > 0.0, "counter-clockwise from the front");
    }
}

#[test]
fn concentric_knobs_split_their_pick_area() {
    let get = |n| CONTROLS.iter().find(|c| c.name == n).unwrap();
    // AF inside RF/SQL for each receiver, KEY SPEED inside PITCH, and twin PBT's IN inside OUT.
    for (inner, outer) in [("AF_MAIN", "RF_SQL_MAIN"), ("AF_SUB", "RF_SQL_SUB"), ("KEY_SPEED", "PITCH"), ("PBT_IN", "PBT_OUT")] {
        let (i, o) = (get(inner), get(outer));
        assert_eq!(i.pivot, o.pivot);
        assert_eq!((i.r_in, o.r_in), (0.0, i.r_out), "{outer} starts where {inner} ends");
        assert!(o.r_out > o.r_in);
    }
    // The pushes share their knob's part.
    assert_eq!(get("MULTI_PUSH").node, get("MULTI").node);
    assert_eq!(get("MUTE_MAIN").node, get("AF_MAIN").node);
    assert_eq!(get("MUTE_SUB").node, get("AF_SUB").node);
    assert_eq!(get("PBT_CLR").node, get("PBT_IN").node);
}
