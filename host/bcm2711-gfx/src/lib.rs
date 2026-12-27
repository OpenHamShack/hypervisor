//! The renderer on the Pi 400's own GPU, for core 1: the radio drawn in
//! 3D by VideoCore VI's V3D 4.2 with the guest's live LCD as its
//! screen's texture, on the firmware's frame buffer, while the guest
//! runs on core 0.
//!
//! The front end - the frame loop, the model, the LCD, damage, the
//! camera, input - is crates/gfx3d, the Zero's own; this crate is the
//! `Gpu` behind it (`render::V3d42`) and nothing else.
//!
//! Borrowed from the sibling kernel (same owner) at d5b5266ca, which
//! drew its games on this GPU on this board bare-metal: libs/v3d42's
//! register map and driver sequence (`regs`, `driver`, `ident`; facts
//! from Linux's register header, a one-off decision recorded in
//! LICENSES/v3d42-hardware-facts.txt), its control-list packets
//! (`cle`, from Mesa's MIT packet XML), its texture layouts and records
//! (`tex`, found by observation), its frame shape (`frame`) and, at
//! build time, its QPU assembler and shaders (host/qpu42), and the
//! power-up and bridge from kernel/src/gpu42.rs. Changed only where this
//! crate has no heap (lists and chains in fixed memory) and for damage
//! (one-tile supertiles, frame.rs). Host-testable parts build anywhere;
//! the rest only for the board.
#![cfg_attr(not(test), no_std)]

pub mod cle;
pub mod driver;
pub mod frame;
pub mod ident;
pub mod regs;
pub mod tex;
pub mod upload;

// The front end core 0 talks to (the LCD it publishes, the statistics),
// under the names the Zero's renderer gives them.
pub use gfx3d::{compose, share};

#[cfg(target_arch = "aarch64")]
pub mod display;
#[cfg(target_arch = "aarch64")]
pub mod render;

#[cfg(test)]
extern crate alloc;
#[cfg(test)]
mod fake;

/// The shaders, generated and assembled at build time (build.rs).
pub mod shaders {
    include!(concat!(env!("OUT_DIR"), "/shaders.rs"));
}
