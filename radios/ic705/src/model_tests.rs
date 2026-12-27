//! The generated model table (model.rs) against the radio's fpctl tables,
//! and picking through it, as the renderer and the input code use them.

use crate::fpctl::TABLES;
use crate::model::{CONTROLS, SCREEN};
#[cfg(feature = "model3d")]
use crate::model::ASSET;
use parts::fpctl::Kind as FKind;
use radio3d::panel::Kind;

#[test]
fn every_control_is_the_fpctl_control_of_its_name() {
    for c in CONTROLS.iter().filter(|c| c.kind != Kind::Touch) {
        let k = match c.kind {
            Kind::Key => FKind::Key,
            Kind::Encoder => FKind::Encoder,
            Kind::Pot | Kind::Touch => FKind::Pot,
        };
        assert_eq!(TABLES.lookup(k, c.name), Some(c.id as usize), "{}", c.name);
    }
    // Every fpctl key and encoder but the microphone's PTT has a part.
    for (i, k) in TABLES.keys.iter().enumerate() {
        let has = CONTROLS.iter().any(|c| c.kind == Kind::Key && c.id as usize == i);
        assert_eq!(has, *k != "PTT", "{k}");
    }
    assert_eq!(CONTROLS.iter().filter(|c| c.kind == Kind::Encoder).count(), 4);
    assert_eq!(SCREEN.pixels, (480, 272));
}

#[cfg(feature = "model3d")]
#[test]
fn the_asset_parses_and_its_screen_node_is_the_table_s() {
    let m = radio3d::Model::parse(ASSET).expect("asset");
    assert!((SCREEN.node as usize) < m.nodes());
    let _ = m.node(SCREEN.node as usize);
}
