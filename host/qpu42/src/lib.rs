//! The Pi 400's QPU (V3D 4.2): an assembler and the shader generators the
//! renderer's programs come from, run on the build host by
//! host/bcm2711-gfx's build.rs.
//!
//! Borrowed from the sibling kernel (same owner) at d5b5266ca, word for
//! word: libs/v3d42/src/qpu.rs (the instruction encoding, read off
//! Mesa's programs as the Pi 400 ran them, and Mesa's MIT qpu_pack.c for
//! the first words - LICENSES/mesa-v3d-MIT.txt) and shaders.rs (the
//! transform pair and the texturing fragment shader, each Mesa's shape
//! for the same draw on that board, with `check` holding them to the
//! timing and thread rules). Those programs drew the sibling kernel's scenes on
//! the Pi 400 and matched its simulator to 99.7-100% of pixels
//! (docs/pi400.md 5k), so they are kept as they are rather than
//! rewritten; the renderer picks its vertex's fields out with attribute
//! records instead (bcm2711-gfx render.rs).
#![no_std]

extern crate alloc;

pub mod qpu;
pub mod shaders;
