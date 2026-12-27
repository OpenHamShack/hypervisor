//! CYW43436 SDIO station driver. No board addresses, clocks or filesystem:
//! the kernel supplies Host; wifisim supplies the same command boundary.
#![no_std]
extern crate alloc;
pub mod chip;
pub mod protocol;
pub mod sdio;
pub mod settings;
pub mod station;
pub mod ap;
pub type Result<T> = core::result::Result<T, &'static str>;
#[cfg(feature = "cr4")]
pub mod hostsup;
