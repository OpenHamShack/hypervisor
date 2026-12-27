//! The hypervisor's network, on core 3: the host's Ethernet (a USB adapter
//! on the Zero, GENET on the Pi 400), TCP/IP
//! (smoltcp) with an address by DHCP, and two TCP services whose bytes
//! reach the radio on core 0 through lock-free rings (`links`, which says
//! what the ports are for).
#![cfg_attr(not(test), no_std)]

#[cfg(any(test, feature = "pi400"))]
extern crate alloc;

#[cfg(feature = "rtos")]
pub mod rtos;

pub mod ctl;
pub mod perf;
pub mod pick;
pub mod panel;

pub mod ctl_stream;
pub mod progress;
#[cfg(any(test, feature = "pi400"))]
pub mod card_io;
#[cfg(any(test, feature = "pi400"))]
pub mod netboot_wire;
#[cfg(any(test, feature = "pi400"))]
pub mod netboot;
#[cfg(any(test, feature = "pi400"))]
pub mod upload;
#[cfg(any(test, feature = "pi400"))]
pub mod debug_config;
pub mod tcp_close;
pub mod pointer_service;
pub mod roles;
pub mod links;
pub mod rf_status;
pub mod audio;
// The time of day from the network, for the radio's clock (the Pi's).
#[cfg(any(test, feature = "pi400"))]
pub mod sntp;
// The Pi's own card: installing to it and confirming a trial (the Pi
// 400's; tested on the build host whatever the features).
#[cfg(any(test, feature = "pi400"))]
pub mod cardinstall;
#[cfg(any(test, feature = "pi400"))]
pub mod cardcheck;
// The radios on that card, for the Pi 4's picker (radios.rs).
#[cfg(any(test, feature = "pi400"))]
pub mod radios;
#[cfg(any(test, feature = "pi400"))]
pub mod guest_sd;
#[cfg(any(test, feature = "sd-image"))]
pub mod sdimage;
// A USB stick of firmware files and the radio's SD card made from
// it (stick.rs; usb3.rs drives the stick).
#[cfg(any(test, feature = "pi400"))]
pub mod stick;
#[cfg(any(test, feature = "pi400"))]
pub mod iq;
#[cfg(any(test, feature = "stick-install"))]
pub mod stickinstall;
#[cfg(all(target_arch = "aarch64", feature = "pi400"))]
mod arena;
#[cfg(any(test, feature = "wifi"))]
pub mod wifi;
#[cfg(any(test, feature = "wifi"))]
pub mod wifi_config;
#[cfg(any(test, feature = "wifi"))]
pub mod wifi_manager;
#[cfg(any(test, feature = "wifi"))]
pub mod wifi_dhcp;
#[cfg(test)]
mod wifi_tests;
// USB on the Pi 4 and Pi 400, for the stream controller.
#[cfg(all(target_arch = "aarch64", feature = "usb"))]
pub mod usb3;
#[cfg(any(test, all(target_arch = "aarch64", feature = "pi400")))]
mod heap;
// The guest's UDP sockets on the host's addresses (the IC-705's WLAN).
#[cfg(any(test, feature = "guest-lan"))]
pub mod guest_udp;
#[cfg(any(test, feature = "guest-udp"))]
pub mod aux705;
#[cfg(feature = "ohs9700-relay")]
pub mod ohs9700_relay;

// core3.rs is the Zero's loop and the services both hosts share; the Pi
// 400's loop (genet3.rs) is its child module, so it shares them without
// making them public.
#[cfg(target_arch = "aarch64")]
mod core3;
#[cfg(all(target_arch = "aarch64", not(feature = "pi400")))]
pub use core3::start;
#[cfg(all(target_arch = "aarch64", feature = "pi400"))]
pub use core3::genet3::start;
#[cfg(all(target_arch = "aarch64", feature = "pi400"))]
pub use core3::genet3::{boot_load, boot_store, flash_state, save_eeprom, save_flash, undo_flash};
#[cfg(all(target_arch = "aarch64", feature = "stick-install"))]
pub(crate) use core3::genet3::{card, install_reset};
#[cfg(any(test, feature = "guest-lan"))]
pub mod guest_tcp;
#[cfg(feature = "guest-lan")]
pub mod guest_stack;
#[cfg(any(test, feature = "guest-lan"))]
pub mod guest_dns;

#[cfg(feature = "usb-eth")]
pub mod usb_ether;
#[cfg(feature = "usb-eth")]
pub mod genet_ctl;
#[cfg(all(feature = "usb-eth", target_arch = "aarch64"))]
pub mod usbeth3;

pub mod usb_service;

// IC-705 USB port A, including all TCP clients and the deck's CI-V reads.
#[cfg(feature = "guest-udp")]
pub mod civ705;
#[cfg(feature = "rsba1")]
pub mod rsba1;
#[cfg(feature = "usb-audio")]
pub mod usb_audio;
#[cfg(feature = "usb-audio")]
pub mod usb_speakers;
#[cfg(all(target_arch = "aarch64", feature = "usb-audio"))]
mod usb_audio3;
#[cfg(feature = "wifi-radio")]
pub mod wifi_radio;
#[cfg(feature = "wifi-radio")]
pub mod radio_dhcp;

#[cfg(feature = "wifi-radio")]
pub mod radio_network;

#[cfg(any(test, feature = "pi400"))]
pub mod settings;
pub mod access;

pub mod login;

#[cfg(feature="usb-eth")]
pub mod ping;

#[cfg(feature="usb-gps")]
pub mod gps;
#[cfg(all(target_arch="aarch64",feature="usb-gps"))]
mod usb_gps3;

#[cfg(feature="pidebug")]
pub mod debug;

#[cfg(test)]
mod cardhealth;
#[cfg(feature = "usb-gadget")]
pub mod usb_gadget;
/// Passive per-boot timing history.
pub mod boots;

#[cfg(feature = "serial7300")]
pub mod serial7300;
#[cfg(feature = "usb-key")]
pub mod key_input;
#[cfg(all(target_arch = "aarch64", feature = "usb-key"))]
mod usb_key3;
#[cfg(feature = "ic9700-regrank")]
pub mod regrank;

#[cfg(any(test, feature = "pi400"))]
pub mod update_identity;
#[cfg(any(test, feature = "self-update"))]
pub mod update;

#[cfg(test)]
mod unbrickable;
