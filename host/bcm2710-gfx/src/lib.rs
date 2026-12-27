//! The renderer on the Pi's own GPU, for core 1: the radio drawn in 3D by
//! V3D with the guest's live LCD as its screen's texture, put on HDMI by
//! the HVS, while the guest runs on core 0.
//!
//! Ported from the sibling kernel (same owner), which drives the same
//! GPU on the same board bare-metal: its control lists, GL shader state
//! and vertex shaders (libs/v3d), its QPU assembler (host/qpu here, used
//! at build time), its T-format layout, its V3D bring-up and job running
//! (kernel/src/gpu.rs) and what it learnt of the HVS's display list
//! (docs/hvs.md). None of its games, UI or allocator came: this crate has
//! no heap, and writes into the fixed GPU memory bcm2710::memmap gives it.
//!
//! The front end - the frame loop, the model's geometry, LCD
//! compositing, damage, the camera and input - is crates/gfx3d, shared
//! with the Pi 400's renderer (host/bcm2711-gfx); this crate is the
//! Zero's GPU behind it (`render::Vc4`). Host-testable parts (`cl`,
//! `tiling`, `hvs`'s encoding) build anywhere; the rest only for the board.
#![cfg_attr(not(test), no_std)]

pub mod cl;
pub mod hvs;
pub mod model;
pub mod tiling;

// The front end, shared with the Pi 400 (crates/gfx3d), under the names
// it had when it lived here.
pub use gfx3d::{compose, damage, math, motion, scene, share, time};

#[cfg(test)]
mod golden;

#[cfg(target_arch = "aarch64")]
pub mod render;
#[cfg(target_arch = "aarch64")]
pub mod v3d;

/// The shaders, assembled at build time (build.rs).
pub mod shaders {
    include!(concat!(env!("OUT_DIR"), "/shaders.rs"));
}
