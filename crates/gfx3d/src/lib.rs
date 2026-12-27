//! The 3D radio's renderer, less the GPU: everything both Pis draw it
//! with alike. The guest's LCD composited (`compose`, `texel`), the model
//! turned into vertices, indices and texels (`model`, `scene`), the
//! face-on camera and the moving knobs and keys (`motion`, `math`), the
//! tiles out of date (`damage`), what core 0 and the renderer's core
//! share (`share`), and the frame loop (`renderer`), generic over a
//! `renderer::Gpu`.
//!
//! The backends: host/bcm2710-gfx (the Zero 2 W, VideoCore IV's V3D 2.1
//! and the HVS) and host/bcm2711-gfx (the Pi 400, VideoCore VI's V3D 4.2
//! and the firmware's frame buffer). They were split here so the Pi 400
//! draws the same radio from the same code: what moved came from
//! bcm2710-gfx unchanged, and bcm2710-gfx's golden.rs holds the Zero to
//! the bytes it put in GPU memory before.
#![cfg_attr(not(test), no_std)]

#[macro_use]
pub mod renderer;
#[cfg_attr(feature = "ic7610-display", path = "compose_7610.rs")] pub mod compose;
pub mod damage;
pub mod math;
pub mod model;
pub mod motion;
pub mod scene;
#[cfg_attr(feature = "ic7610-display", path = "share_7610.rs")] pub mod share;
pub mod texel;
pub mod time;
