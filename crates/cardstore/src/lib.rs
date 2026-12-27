//! icom-hv on board 1's SD card: a picker that zboot starts by default,
//! the radios beside it, and their saved settings (store.rs has the
//! layout, ops.rs the operations, handoff.rs what crosses a reset).
//!
//! ```text
//! power-on -> firmware -> boot0 -> zboot -> our slot: the picker
//!     picker: page on HDMI; pick over tcp 7302/7303 or wait ~10 s
//!         -> radio image from the card into RAM, plus its saved EEPROM
//!         -> zboot's network-boot mailbox, watchdog reset
//!     zboot: "net OK" -> the radio, as a RAM boot is started
//!     radio: saves its EEPROM to the card when it changes;
//!            `radio pick` -> note for the picker, watchdog reset -> zboot
//! ```
//!
//! zboot is not changed at all: it boots our slot because its boot-state
//! record says so, and a radio because the mailbox does, the two ways it
//! already starts kernels.

#![cfg_attr(not(test), no_std)]

#[cfg(any(test, feature = "testkit"))]
extern crate alloc;

pub mod bootstate;
pub mod command;
pub mod handoff;
pub mod image;
pub mod ram_sd;
pub mod ops;
pub mod picker;
pub mod store;

pub mod settings;

pub mod cadence;
/// Per-boot timing records, with no firmware data.
pub mod boots;

#[cfg(feature = "snapshot")]
pub mod snapshot;
