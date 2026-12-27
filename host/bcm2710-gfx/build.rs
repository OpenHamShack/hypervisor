//! Assemble the renderer's QPU shaders on the build host, into
//! $OUT_DIR/shaders.rs: one `pub const NAME: [u64; N]` per shader.
//!
//! The fragment shaders are files in shaders/. The vertex and coordinate
//! shaders are generated, by the code the sibling kernel generates its own with
//! (libs/v3d/src/vertex.rs, `shader` and `projection_shader`, at
//! bf589f39e), copied here word for word so the text assembled is the
//! text that has drawn on the board. An assembly error fails the build
//! with the line, which is the point of doing it here.

use std::fmt::Write as _;
use std::path::Path;

fn main() {
    let out = std::env::var("OUT_DIR").unwrap();
    let mut rs = String::new();
    let mut shaders: Vec<(String, String)> = Vec::new();
    for entry in std::fs::read_dir("shaders").unwrap() {
        let path = entry.unwrap().path();
        if path.extension().is_some_and(|e| e == "qasm") {
            println!("cargo:rerun-if-changed={}", path.display());
            let name = path.file_stem().unwrap().to_str().unwrap().to_uppercase();
            shaders.push((name, std::fs::read_to_string(&path).unwrap()));
        }
    }
    shaders.push(("VERTEX".into(), vertex_shader(false)));
    shaders.push(("COORDINATE".into(), vertex_shader(true)));
    shaders.sort();
    for (name, src) in &shaders {
        let words = qpu::assemble(src).unwrap_or_else(|e| panic!("shader {name}, line {}: {}\n{src}", e.line, e.message));
        writeln!(rs, "pub const {name}: [u64; {}] = [", words.len()).unwrap();
        for w in words {
            writeln!(rs, "    {w:#018x},").unwrap();
        }
        writeln!(rs, "];").unwrap();
    }
    std::fs::write(Path::new(&out).join("shaders.rs"), rs).unwrap();
    println!("cargo:rerun-if-changed=build.rs");
    println!("cargo:rerun-if-changed=shaders");
}

/// The sibling kernel's `vertex::shader`: the GL vertex (or coordinate) shader for
/// 28-byte vertices of position (x, y, z, w), texture (s, t) and light.
/// One SIMD lane is a vertex.
fn vertex_shader(coordinate: bool) -> String {
    // vw_setup and two nops cover the VPM read setup latency.
    let mut src = format!("ldi vr_setup, {:#x}\nldi vw_setup, 0x1a00\nnop\nnop\n", if coordinate { 0x401a00 } else { 0x701a00 });
    for r in 0..if coordinate { 4 } else { 7 } {
        src.push_str(&format!("mov ra{r}, vpm\n"));
    }
    src.push_str(&projection_shader(coordinate));
    if !coordinate {
        src.push_str("mov vpm, ra4\nmov vpm, ra5\nmov vpm, ra6\n");
    }
    src.push_str("thrend\nnop\nnop\n");
    src
}

/// The sibling kernel's `vertex::projection_shader`: ra0..3 hold the homogeneous
/// position; twenty uniforms supply the row-major matrix, the guard band
/// scale for x and y (in sixteenths of a pixel) and z's scale and offset.
/// The comments in the original say why each step is as it is (the
/// Newton-Raphson refinement of 1/W in particular).
fn projection_shader(coordinate: bool) -> String {
    let mut src = String::new();
    for row in 0..4 {
        src.push_str(&format!(
            "\
mov r0, unif
mov r2, unif ; fmul r1, ra0, r0
mov r0, unif ; fmul r2, ra1, r2
fadd r1, r1, r2 ; fmul r0, ra2, r0
mov r2, unif
fadd r1, r1, r0 ; fmul r2, ra3, r2
fadd rb{row}, r1, r2
"
        ));
    }
    src.push_str("nop\nmov sfu_recip, rb3\n");
    if coordinate {
        src.push_str("mov vpm, rb0\nmov vpm, rb1\nmov vpm, rb2\nmov vpm, rb3\n");
    } else {
        src.push_str("nop\nnop\n");
    }
    src.push_str("nop ; fmul r1, rb3, r4\nfsub r1, 2.0, r1\nnop ; fmul ra8, r4, r1\nnop\n");
    for (axis, dst) in [(0, "ra9"), (1, "r3")] {
        src.push_str(&format!(
            "\
mov r0, unif
nop ; fmul r1, rb{axis}, ra8
nop ; fmul r1, r1, r0
fadd r2, r1, 0.5
fsub.setf r0, r1, 0
fsub.ifn r2, r1, 0.5
ftoi {dst}, r2
"
        ));
    }
    src.push_str(
        "\
ldi r0, 16
shl r3, r3, r0
shl r1, ra9, r0
shr r1, r1, r0
or vpm, r1, r3
mov r0, unif
nop ; fmul r1, rb2, ra8
mov r2, unif ; fmul r1, r1, r0
fadd vpm, r1, r2
mov vpm, ra8
",
    );
    src
}
