//! Board parts shared between radios: what icom-emu keeps in hw/parts (the
//! RX-8803 real-time clock, the bit-banged I2C its EEPROMs hang off, the
//! front-panel control verbs every machine shares), the building blocks of
//! a radio's audio (`audio`) and the live receiver's stream (`rflink`).
//! Each part arrives as an `hv_core::mmio::Device` or a peer of one, ported
//! from the icom-emu model of the same name or written from the part's data
//! sheet (the LAN8710A Ethernet PHY and the MDIO frames it is reached by,
//! which icom-emu does not model), and none of them knows how it is wired:
//! the radio's board code connects them.
#![cfg_attr(not(any(test, feature = "host-audio")), no_std)]

pub mod audio;
pub mod bitbang_i2c;
pub mod eeprom24;
pub mod eeprom_set;
pub mod fpctl;
pub mod lan8710;
pub mod rflink;
pub mod rflan;
pub mod iq;
pub mod rx8130;
pub mod rx8803;
pub mod smi;
pub mod dstar;
pub mod rtty;
