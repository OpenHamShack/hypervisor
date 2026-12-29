//! Host-only bridge: a PC CPU engine executes instructions for each of the
//! IC-7610's two Cortex-A9s; the production Rust `Board` handles every
//! device access and DMA against the same memory. Behind the `pchost`
//! feature so a board image never carries it - the same shape as
//! ic705/ic7300/ic9700's `pchost.rs`, just doubled, because this radio is
//! the one with two application CPUs sharing a CS2 mailbox.
//!
//! Every fact here is the SoC's (RZ/A1 memory map, the ARM reset state) or
//! the board's own (its SDRAM, its CS2 link); nothing is read out of, or
//! assumes anything about, the firmware a user supplies.
//!
//! SUB's load address and vector base are not guessed or hardcoded: they
//! are the same `MAIN_ENTRY` (0x2000_5000) this crate already publishes
//! for Main, because that is where *every* RZ/A1 image this family loads
//! directly into RAM starts (notes from `hv/src/v1check.rs` and the
//! `v1_proofs` commit `ef2b10c8`: "Icom's own RAM loader and the OHS
//! loader both enter the expanded slot-A image at the vector table
//! 0x2000_5000 (= VBAR)"). The initial stack pointer is the generic
//! ARM/Cortex "not yet set" sentinel `0xffff_fff0` already used as a
//! placeholder elsewhere in this tree (`hv_core::diagnostics`), not
//! anything of this radio's firmware. Neither is release-specific, so
//! neither needs a file from the user.
//!
//! SUB's *entry point* is not the same address: `tools/ic7610_pc_rtf.sh`
//! passes `--sub-load 0x20005000 --sub-vbar 0x20005000` but a distinct
//! `--sub-entry 0x20005040` - some fixed offset into this particular
//! SUB image's own startup code after its vector table, not a RZ/A1 or
//! board fact. Guessing it would be exactly the kind of firmware-specific
//! constant this module must not hold, so it is not here: the caller
//! supplies it (apps/emulator's `ic7610::Config`, from a small text file
//! beside the firmware, documented in apps/emulator/README.md). The guest
//! program-counter each CPU idles at - used only to let a parked CPU skip
//! wall-clock time it would otherwise spend spinning in a wait loop - is
//! the same kind of release-specific fact and travels the same way;
//! without it, both CPUs simply run every quantum instead of parking,
//! which costs wall-clock speed at the Fastest clock, never correctness.
extern crate alloc;

use crate::board::Board;
use alloc::vec::Vec;
use core::slice;
use hv_core::mmio::{Ctx, GuestMem};
use parts::fpctl::Radio as _;

/// Main's RAM, flash and CS3 SDRAM; SUB/display's own RAM, unused flash
/// window and CS3 window are the same shape (its own separate backing).
pub const RAM: (u32, usize) = (0x2000_0000, 10 << 20);
pub const FLASH: (u32, usize) = (0x1800_0000, 16 << 20);
pub const EXT: (u32, usize) = (0x0c00_0000, 16 << 20);
/// The CS2 mailbox page both CPUs share - one allocation, two `Host`s.
pub const CS2: (u32, usize) = (0x0800_0000, 64 << 10);
/// SUB's high vector/boot-ROM shadow window.
pub const HIGH: (u32, usize) = (0xffff_0000, 64 << 10);
/// Reset: SVC mode, IRQ/FIQ masked, ARM state - the same for both CPUs.
pub const RESET_CPSR: u32 = 0xd3;
/// Main boots from its own SPI flash, like the other three radios.
pub const MAIN_RESET_PC: u32 = FLASH.0;
/// SUB has no boot ROM of its own in this harness: its program is loaded
/// straight into RAM at the one address every RAM-resident image in this
/// family starts at (see the module doc). Vector base is the same address.
/// The entry point into the loaded image's own startup code is not: see
/// the module doc for why that one address is the caller's to supply.
pub const SUB_LOAD: u32 = crate::MAIN_ENTRY;
pub const SUB_VBAR: u32 = crate::MAIN_ENTRY;
/// Generic ARM/Cortex "no stack set yet" sentinel, not this firmware's.
pub const SUB_SP: u32 = 0xffff_fff0;
/// Main's physical EEPROM.
pub const EEPROM_BYTES: usize = 16384;
/// The Front CPU profile's fixed size (`frontpanel::PROFILE_BYTES`).
pub const FRONT_PROFILE_BYTES: usize = crate::frontpanel::PROFILE_BYTES;
/// The panel SUB composites, in pixels.
pub const LCD_WIDTH: usize = 800;
pub const LCD_HEIGHT: usize = 480;

struct Memory {
    ram: *mut u8,
    flash: *mut u8,
    ext: *mut u8,
    cs2: *mut u8,
    high: *mut u8,
}
impl Memory {
    fn at(&self, a: u32, n: usize, write: bool) -> Result<*mut u8, ()> {
        for (base, size, p, ro) in [
            (RAM.0, RAM.1, self.ram, false),
            (FLASH.0, FLASH.1, self.flash, true),
            (EXT.0, EXT.1, self.ext, false),
            (CS2.0, CS2.1, self.cs2, false),
            (HIGH.0, HIGH.1, self.high, false),
        ] {
            if let Some(off) = a.checked_sub(base) {
                if off as usize + n <= size && (!ro || !write) {
                    if p.is_null() {
                        return Err(());
                    }
                    return Ok(unsafe { p.add(off as usize) });
                }
            }
        }
        Err(())
    }
}
impl GuestMem for Memory {
    fn read(&mut self, a: u32, out: &mut [u8]) -> Result<(), ()> {
        unsafe {
            out.copy_from_slice(slice::from_raw_parts(
                self.at(a, out.len(), false)?,
                out.len(),
            ))
        };
        Ok(())
    }
    fn write(&mut self, a: u32, data: &[u8]) -> Result<(), ()> {
        unsafe {
            slice::from_raw_parts_mut(self.at(a, data.len(), true)?, data.len())
                .copy_from_slice(data)
        };
        Ok(())
    }
}

/// Signed PCM16, mono post-AF speaker mix. The DSP/fabric source is
/// behavioral; this does not execute a receive DSP firmware image.
pub const PCM_RATE: u32 = 48_000;
pub const PCM_CHANNELS: u16 = 1;

/// One CPU side: Main (its own EEPROM and Front CPU link) or SUB/display
/// (the VDC5 scanout the app composites). Both read this radio's one
/// `Board` model, which already knows which it is.
pub struct Host {
    speaker: std::sync::Arc<parts::audio::host::PcmRing<131072>>,
    pub board: Board,
    mem: Memory,
    /// The most recent access no Board model answered, (address, write),
    /// for a caller that wants to report it; never sticky and never
    /// fatal. `radios/ic7610/examples/firmware_host.rs`'s `model_read`/
    /// `model_write` - what `tools/ic7610_pc_rtf.sh`'s `pc_run` actually
    /// runs against - treat an unmodelled register as a silent 0 and keep
    /// going, the same as ic705/ic7300's `pchost.rs` and unlike the
    /// IC-9700's (`radio::Loaded::fault`'s doc comment: "the 9700's Board
    /// latches the first access it has no model for, and pc_run stops
    /// there"). This radio's own pc_run does not stop, so neither should
    /// this bridge: two application CPUs cooperating over live hardware
    /// have more unimplemented corners than a single-CPU radio's Board
    /// (SUB is the newer of the two models here), and halting a boot over
    /// one would make the app far less useful than the harness it mirrors.
    pub last_bad_access: Option<(u32, bool)>,
}

/// Callers keep every backing allocation alive (and at the same address)
/// for as long as the `Host` lives. `cs2` is the one allocation shared
/// with this `Host`'s peer; `high` may be shared too or left separate (SUB
/// does not use it). `eeprom` is Main's 16 KiB image, ignored for
/// `display`. `front_profile`, Main only: the private Front CPU profile
/// beside the firmware.
#[allow(clippy::too_many_arguments)]
pub fn new_host(
    ram: *mut u8,
    flash: *mut u8,
    ext: *mut u8,
    cs2: *mut u8,
    high: *mut u8,
    display: bool,
    eeprom: &[u8],
    front_profile: Option<&[u8]>,
) -> Host {
    let mut board = if display {
        Board::new_display()
    } else {
        let mut b = Board::new(eeprom, 0, &[]);
        b.use_shared_cs2();
        b
    };
    if let Some(profile) = front_profile {
        assert!(
            board.configure_front_panel(profile),
            "invalid Front CPU profile"
        );
    }
    let speaker = std::sync::Arc::new(parts::audio::host::PcmRing::new());
    if !display {
        board.parts.audio.set_host_speaker(speaker.clone());
        board.set_host_speaker(speaker.clone());
    }
    Host {
        speaker,
        board,
        mem: Memory { ram, flash, ext, cs2, high },
        last_bad_access: None,
    }
}

pub fn read(h: &mut Host, ns: u64, addr: u32, size: u8) -> u32 {
    match h.board.read(&Ctx { now_ns: ns }, addr, size, &mut h.mem) {
        Some((value, _)) => value & (u32::MAX >> (32 - u32::from(size) * 8)),
        None => {
            h.last_bad_access = Some((addr, false));
            0
        }
    }
}
pub fn write(h: &mut Host, ns: u64, addr: u32, size: u8, value: u32) {
    if h.board
        .write(&Ctx { now_ns: ns }, addr, size, value, &mut h.mem)
        .is_none()
    {
        h.last_bad_access = Some((addr, true));
    }
}
/// 0 if the most recent access was answered; otherwise bit 32 set, bit 33
/// for a write, and the address in the low word (the same shape as
/// `ic9700::pchost::fault`, so a caller that wants to show one can format
/// it the same way) - but, unlike the 9700's, this is informational only:
/// nothing in this module stops on it. Not sticky, since nothing here
/// should accumulate a permanent "ever happened" flag for what is, on
/// this radio, routine and expected.
pub fn fault(h: &Host) -> u64 {
    h.last_bad_access
        .map_or(0, |(addr, write)| (1 << 32) | (u64::from(write) << 33) | u64::from(addr))
}
pub fn tick(h: &mut Host, ns: u64) -> bool {
    h.board.run_due(&Ctx { now_ns: ns }, &mut h.mem);
    h.board.irq_line()
}
pub fn next_event_ns(h: &Host) -> u64 {
    h.board.next_event_ns().unwrap_or(u64::MAX)
}
pub fn irq(h: &Host) -> bool {
    h.board.irq_line()
}

/// Every front-panel key, encoder or touch, by `parts::fpctl`'s ids - Main
/// only; `Board::panel()` on the display Board supports nothing.
pub fn panel_key(h: &mut Host, ns: u64, id: usize, down: bool) {
    h.board.panel().key(ns, id, down);
    h.board.apply_lines(&Ctx { now_ns: ns }, &mut h.mem);
}
pub fn panel_turn(h: &mut Host, ns: u64, id: usize, n: i32) {
    h.board.panel().turn(ns, id, n);
    h.board.apply_lines(&Ctx { now_ns: ns }, &mut h.mem);
}
pub fn panel_touch(h: &mut Host, ns: u64, at: Option<(i32, i32)>) {
    h.board.panel().touch(ns, at);
    h.board.apply_lines(&Ctx { now_ns: ns }, &mut h.mem);
}

pub fn civ_feed(h: &mut Host, frame: &[u8]) -> usize {
    h.board.civ_feed(frame)
}
pub fn civ_take(h: &mut Host) -> Option<u8> {
    h.board.civ_take()
}

/// Composite the display Board's VDC5 scanout the way the real panel would
/// show it, in linear RGB565, or `None` while nothing is enabled yet - the
/// same `gfx3d::compose` path `radios/ic7610/examples/firmware_host.rs`'s
/// `model_composite` uses, kept here so the app needs no C ABI for it.
pub fn composite(sub: &mut Host) -> Option<Vec<u16>> {
    use gfx3d::{compose, texel::{Lt, Utiles}};
    let t = Lt { w: LCD_WIDTH as u32, h: LCD_HEIGHT as u32 };
    let layers = compose::from_vdc5_mapped(
        &sub.board.soc.dev.vdc5.scanout(),
        (t.w, t.h),
        |a, n| sub.mem.at(a, n, false).ok().map(|p| p as usize),
        |plane| {
            sub.board
                .soc
                .dev
                .vdc5_clut
                .colors(plane, sub.board.soc.dev.vdc5.clut_banks()[plane as usize])
                .as_ptr() as usize
        },
    );
    let mut pixels = alloc::vec![0u32; t.bytes() / 4];
    let shown = compose::panel_frame(
        &layers,
        &t,
        &mut pixels,
        |l| unsafe { slice::from_raw_parts(l.pa as *const u8, l.span()) },
        |l| {
            if l.palette == 0 {
                &[]
            } else {
                unsafe { slice::from_raw_parts(l.palette as *const u32, 256) }
            }
        },
    );
    if !shown {
        return None;
    }
    let mut out = alloc::vec![0u16; LCD_WIDTH * LCD_HEIGHT];
    compose::rgb565_linear(&t, &pixels, &mut out);
    Some(out)
}

/// Drain the existing board speaker mix, oldest first, like ic705::pchost::pcm.
/// A stalled consumer loses the oldest samples to bound playback latency.
pub fn pcm(h: &mut Host, out: &mut [i16]) -> usize {
    h.speaker.pop(out)
}

/// Cumulative samples discarded on overflow (the newest audio is retained).
pub fn pcm_dropped(h: &Host) -> u64 { h.speaker.dropped() }

#[cfg(test)]
mod speaker_tests {
    use super::*;
    #[test]
    fn behavioral_receive_samples_keep_order_and_ssif_has_independent_cursor() {
        let mut ram = alloc::vec![0; RAM.1];
        let mut flash = alloc::vec![0xff; FLASH.1];
        let mut ext = alloc::vec![0; EXT.1];
        let mut cs2 = alloc::vec![0; CS2.1];
        let mut h = new_host(ram.as_mut_ptr(), flash.as_mut_ptr(), ext.as_mut_ptr(),
            cs2.as_mut_ptr(), core::ptr::null_mut(), false, &[], None);
        h.board.parts.audio.controls(0, false, [255, 0]);
        // External DSP is behavioral: its output enters feed(), not an ARM
        // store to a codec. TX registers are counted/discarded by this model.
        let input = [123i16, -456, 789, -1234];
        h.board.parts.audio.feed(0, PCM_RATE, &input);
        let base = rza1::map::SSIF0_BASE;
        write(&mut h, 0, base, 4, 1);
        for x in input {
            for _ in 0..2 {
                assert_eq!(read(&mut h, 0, base + 0x1c, 4) as i32 >> 16, x as i32);
                assert_eq!(read(&mut h, 0, base + 0x1c, 4), 0);
            }
        }
        let mut out = [0; 8];
        assert_eq!(pcm(&mut h, &mut out), input.len());
        assert_eq!(&out[..input.len()], &input);
        assert_eq!(PCM_RATE, 48_000);
        assert_eq!(PCM_CHANNELS, 1);
        assert_eq!(pcm(&mut h, &mut out), 0);
        let weak = std::sync::Arc::downgrade(&h.speaker);
        drop(h);
        assert!(weak.upgrade().is_none());
    }
}
