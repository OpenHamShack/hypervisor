//! IC-7610 Main/SUB boards; the optional dual profile executes both CPUs.
//! Board behaviour credited to icom-emu's MIT IC-7610 board files supplied
//! in ic7610-hw.tar (25 Nov 2026); see notes/ic7610.md for limitations.

#![cfg_attr(not(any(test, feature = "pchost")), no_std)]

// Only the `pchost` module needs an allocator (the app's composited LCD
// frame); every other module stays allocation-free.
extern crate alloc;

pub mod board;
pub mod serial;
mod companion;
pub mod frontpanel;
mod rf_version;
pub mod rf_scope;
pub mod fpctl;
#[cfg(feature = "ethernet")]
pub mod lan;
pub mod model;

pub const NAME: &str = "IC-7610";
pub const SOC: rza1::SocParams = rza1::SocParams {
    ram_size: 10 << 20,
    flash_size: 16 << 20,
    flash_part: rza1::spibsc::FlashPart::IS25LP128,
    gic_irqs: 587,
    ssif_frame_hz: 96_000,
    lcd_frame_hz: 60,
    // Not yet checked: does the IC-7610's firmware re-arm REN and set
    // SSIFCR's requests? Lenient until it is (rza1 SocParams).
    strict_dma_ren: false,
    strict_ssif_requests: false,
    scif_flag_lag: 0,
    module_stops: false,
};
pub const RESET_PC: u32 = rza1::map::FLASH0_BASE;
pub const MAIN_ENTRY: u32 = 0x2000_5000;
pub const SLOT_A: u32 = 0x1801_0000;
// A single decompressed-length word precedes the LZSS stream (+4).
pub const IMAGE_LEN_AT: u32 = 0;
pub const EXT_RAM: &[(u32, u32)] = &[(0x0c00_0000, 16 << 20)];
pub const LCD_ORIGIN: (u32, u32) = (0, 0);
pub const PROBES: &[(u32, &str)] = &[
    (0x2004_3cf0, "software standby"),
    (0x2004_5fd0, "main application"),
    (0x2007_47fc, "operate routine"),
    (0x2005_a92c, "operate export builder"),
];
pub const REPORT_MEMORY: &[(u32, u32, &str)] = &[
    (0x2020_14f0, 16, "power/operate state"),
    (0x2020_0698, 2, "command busy"),
];

/// The LCD's size in pixels (800 x 480, touch).
pub const LCD_WIDTH: u32 = 800;
pub const LCD_HEIGHT: u32 = 480;

pub mod receive;

/// D2 1.44/1.45 queue header and diagnostic bytes, read-only captures.
pub const DEBUG_RANGES: &[(usize,u32,u32)] = &[(1,0x20269f48,64)];
pub mod settings;
pub mod audio;

pub mod gate_trace;

#[cfg(feature = "pchost")]
pub mod pchost;
#[cfg(feature = "pchost")]
pub mod rx210;
#[cfg(feature = "pchost")]
mod rx210_mtu;
#[cfg(feature = "pchost")]
pub mod rx210_fcu;
#[cfg(feature = "pchost")]
pub mod frontcpu;
#[cfg(feature = "pchost")]
pub mod uc6528;
#[cfg(feature = "pchost")]
pub mod lzss;
