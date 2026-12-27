//! Generate and assemble the renderer's V3D 4.2 programs on the build
//! host, into $OUT_DIR/shaders.rs: one `pub const NAME: [u64; N]` each.
//! As for the Zero (bcm2710-gfx's build.rs), the renderer carries words
//! and no assembler, and a program that breaks the QPU's timing or thread
//! rules (qpu42's `shaders::check`) fails the build, not the board.
//!
//! The programs are the sibling kernel's for a textured, coloured draw on the Pi
//! 400 (qpu42::shaders), chosen as they are:
//! - the coordinate shader: the transform pair's, position only;
//! - the vertex shader: the transform pair's, with six varyings copied
//!   through - u, v, and a colour (B, G, R, A) that the shader record's
//!   attribute records fill with the vertex's light three times and its
//!   w (1.0) for alpha;
//! - the fragment shader: one texturing stage, the texel times that
//!   colour, opaque.
//!   So the radio's vertex (gfx3d::model, 28 bytes) is drawn unchanged, by
//!   programs that have already drawn on this board.

use qpu42::qpu::{self, Instr, sig};
use qpu42::shaders::{self, Finish, Stage};
use std::fmt::Write as _;
use std::path::Path;

/// u, v, then the light as B, G, R and w as A.
const VARYINGS: u8 = 6;

fn ended(p: &[Instr]) -> Vec<Instr> {
    p.iter().cloned().chain([Instr::nop().with_sig(sig::THRSW), Instr::nop(), Instr::nop()]).collect()
}

fn main() {
    let out = std::env::var("OUT_DIR").unwrap();
    let stage = Stage { white: false, bias: false };
    assert_eq!(stage.varyings(), VARYINGS);
    let fs = shaders::stage_fs(&[stage], Finish { pair_blend: (1, 0), alpha: 0 });
    shaders::check(&fs, true).unwrap_or_else(|h| panic!("fragment shader: {h:?}"));
    let vs = shaders::transform_vs(VARYINGS);
    let cs = shaders::transform_cs();
    for (name, p) in [("vertex", &vs), ("coordinate", &cs)] {
        shaders::check(&ended(p), false).unwrap_or_else(|h| panic!("{name} shader: {h:?}"));
    }
    let programs = [
        ("FRAGMENT", shaders::pack(&fs).expect("fragment shader")),
        ("VERTEX", qpu::assemble(&vs).expect("vertex shader")),
        ("COORDINATE", qpu::assemble(&cs).expect("coordinate shader")),
    ];
    let mut rs = String::new();
    writeln!(rs, "pub const VARYINGS: u8 = {VARYINGS};").unwrap();
    for (name, bytes) in programs {
        writeln!(rs, "pub const {name}: [u64; {}] = [", bytes.len() / 8).unwrap();
        for w in bytes.chunks(8) {
            writeln!(rs, "    {:#018x},", u64::from_le_bytes(w.try_into().unwrap())).unwrap();
        }
        writeln!(rs, "];").unwrap();
    }
    std::fs::write(Path::new(&out).join("shaders.rs"), rs).unwrap();
    println!("cargo:rerun-if-changed=build.rs");
}
