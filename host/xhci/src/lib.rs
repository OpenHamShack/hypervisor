//! USB on the BCM2711 (the Pi 4 and Pi 400): the PCIe root complex, the
//! VIA VL805 xHCI controller behind it, and the walk down the USB tree to
//! a device. Ported from the sibling kernel (same owner:
//! pcie.rs, xhci.rs and usb.rs nearly unchanged, tree.rs from its
//! usbhost.rs), which ran it on the Pi 400 on 12 November. hv's additions
//! are marked where they are: an interrupt OUT endpoint and 1 KB report
//! buffers (for the AKP03E stream controller), the HID descriptor's
//! fields, and the walk cut into steps so the network core can do it a
//! port at a time.
//!
//! And hv's USB stick (msc.rs): SCSI over Bulk-Only Transport on the
//! xHCI's bulk endpoints, read only.
//!
//! Pure and no_std with no dependencies: registers go through [`Bus`] and
//! time through [`Clock`], so the host tests run every sequence against
//! models of the root complex and the controller (tests/).

#![cfg_attr(not(test), no_std)]

pub mod msc;
pub mod msc_xhci;
pub mod pcie;
pub mod tree;
pub mod usb;
#[cfg(feature = "usb-audio")]
pub mod audio_identity;
pub mod xhci;

/// 32-bit register access, as a trait so the same sequences run on the
/// board (volatile MMIO) and in the host tests (a model).
pub trait Bus {
    fn read(&self, addr: usize) -> u32;
    fn write(&self, addr: usize, value: u32);
}

/// Microseconds from any fixed start.
pub trait Clock {
    fn micros(&self) -> u64;
}

#[cfg(feature = "usb-audio")]
pub mod audio;
#[cfg(feature = "usb-audio")]
pub mod audio_controls;
#[cfg(feature = "usb-audio")]
pub mod audio_tap;
#[cfg(feature = "usb-audio")]
pub mod audio_tone;
#[cfg(feature = "usb-audio")]
pub mod audio_tree;

#[cfg(feature = "usb-gps")]
pub mod cdc_acm;

pub mod key_input;
