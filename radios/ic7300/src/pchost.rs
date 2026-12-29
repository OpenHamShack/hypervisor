//! Host-only bridge: a PC CPU engine executes instructions; the production
//! Rust `Board` handles every device access and DMA against the same
//! memory. Behind the `pchost` feature so a board image never carries it.
//!
//! Shared by two callers, as ic705's pchost is, so the Board-driving glue
//! lives in exactly one place:
//! - `examples/firmware_host.rs`: a C ABI over these functions, and the
//!   module `pc_run` includes.
//!   Its exported functions behave exactly as they did before this move.
//! - `apps/emulator`: the in-process desktop app, which calls these
//!   directly and also drives the full front-panel protocol
//!   (`Board::panel`) through `panel_key`/`panel_turn`/`panel_touch`.
//!
//! Every fact here is the SoC's (RZ/A1 memory map, the ARM reset state) or
//! the board's own; nothing is read out of, or assumes anything about, the
//! firmware a user supplies.
use crate::board::Board;
use core::slice;
use hv_core::mmio::{Ctx, GuestMem};
use parts::fpctl::Radio;
pub use rza1::map::{FLASH0_BASE, RAM_BASE};

/// On-chip RAM and the SPI flash, where `Memory` puts them: (base, bytes).
pub const RAM: (u32, usize) = (RAM_BASE, crate::SOC.ram_size as usize);
pub const FLASH: (u32, usize) = (FLASH0_BASE, crate::SOC.flash_size as usize);
/// Reset: SVC mode, IRQ/FIQ masked, ARM state, executing from flash.
pub const RESET_CPSR: u32 = 0xd3;
pub const RESET_PC: u32 = FLASH0_BASE;
/// The physical settings EEPROM the board needs at power-on.
pub const EEPROM_BYTES: usize = crate::eeprom::SIZE;

pub struct Memory {
    pub ram: *mut u8,
    pub flash: *mut u8,
}
impl Memory {
    fn at(&self, addr: u32, len: usize, write: bool) -> Result<*mut u8, ()> {
        for (base, size, ptr, readonly) in [
            (RAM.0, RAM.1, self.ram, false),
            (FLASH.0, FLASH.1, self.flash, true),
        ] {
            if let Some(offset) = addr.checked_sub(base) {
                if (offset as usize)
                    .checked_add(len)
                    .is_some_and(|end| end <= size)
                    && !(write && readonly)
                {
                    return Ok(unsafe { ptr.add(offset as usize) });
                }
            }
        }
        Err(())
    }
}
impl GuestMem for Memory {
    fn read(&mut self, addr: u32, out: &mut [u8]) -> Result<(), ()> {
        out.copy_from_slice(unsafe {
            slice::from_raw_parts(self.at(addr, out.len(), false)?, out.len())
        });
        Ok(())
    }
    fn write(&mut self, addr: u32, data: &[u8]) -> Result<(), ()> {
        unsafe { slice::from_raw_parts_mut(self.at(addr, data.len(), true)?, data.len()) }
            .copy_from_slice(data);
        Ok(())
    }
}

/// Signed PCM16, mono post-AF speaker mix. The DSP/fabric source is
/// behavioral; this does not execute a receive DSP firmware image.
pub const PCM_RATE: u32 = 48_000;
pub const PCM_CHANNELS: u16 = 1;

pub struct Host {
    speaker: std::sync::Arc<parts::audio::host::PcmRing<131072>>,
    pub board: Board,
    pub mem: Memory,
}

/// Callers keep the `RAM.1` RAM and `FLASH.1` flash allocations alive (and
/// at the same address) for as long as the Host lives.
pub fn new_host(ram: *mut u8, flash: *mut u8, eeprom: &[u8]) -> Host {
    let speaker = std::sync::Arc::new(parts::audio::host::PcmRing::new());
    let mut board = Board::new(eeprom, 1_767_225_600, &[]);
    board.parts.dsp.audio.set_host_speaker(speaker.clone());
    Host {
        speaker,
        board,
        mem: Memory { ram, flash },
    }
}

pub fn read(h: &mut Host, ns: u64, addr: u32, size: u8) -> u32 {
    h.board
        .read(&Ctx { now_ns: ns }, addr, size, &mut h.mem)
        .map_or(0, |r| r.0)
}
pub fn write(h: &mut Host, ns: u64, addr: u32, size: u8, value: u32) {
    h.board
        .write(&Ctx { now_ns: ns }, addr, size, value, &mut h.mem);
}
/// Service the board's own schedule; returns the IRQ line afterwards.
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
/// Whether the guest's watchdog has asked for a chip reset.
pub fn take_reset_request(h: &mut Host) -> bool {
    h.board.take_reset_request()
}

pub fn stat(h: &Host, which: u32) -> u64 {
    let board = &h.board;
    match which {
        0 => u64::from(board.parts.dsp.rx_freq_hz()),
        20 => board.soc.dev.vdc5.scanout().layers[2].map_or(0, |l| u64::from(l.addr)),
        _ => 0,
    }
}

/// Every front-panel key, encoder or touch by `crate::fpctl`'s ids, then
/// the lines (POWER) applied, exactly as the Pi's fpctl socket does it.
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

/// A VDC5 scanout register, read through the board as the CPU would.
pub fn lcd_register(h: &mut Host, ns: u64, addr: u32) -> u32 {
    read(h, ns, addr, 4)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cpu_and_board_share_ram_but_dma_cannot_write_flash_or_escape() {
        let mut ram = vec![0; RAM.1];
        let mut flash = vec![0x5a; FLASH.1];
        let mut mem = Memory {
            ram: ram.as_mut_ptr(),
            flash: flash.as_mut_ptr(),
        };
        mem.write(0x209f_fffe, &[1, 2]).unwrap();
        assert_eq!(&ram[ram.len() - 2..], &[1, 2]);
        ram[0] = 7;
        let mut out = [0; 2];
        mem.read(0x2000_0000, &mut out).unwrap();
        assert_eq!(out, [7, 0]);
        mem.read(0x187f_fffe, &mut out).unwrap();
        assert_eq!(out, [0x5a; 2]);
        assert!(mem.write(0x1800_0000, &[0]).is_err());
        assert!(mem.read(0x209f_ffff, &mut out).is_err());
        assert!(mem.read(u32::MAX, &mut out).is_err());
    }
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
    fn ssif_receive_clock_drives_host_mix_with_known_source_and_af() {
        let mut ram = vec![0; RAM.1];
        let mut flash = vec![0xff; FLASH.1];
        let mut h = new_host(ram.as_mut_ptr(), flash.as_mut_ptr(), &[]);
        h.board.parts.dsp.audio.set_config(crate::dsp_audio::Config {
            af: [crate::dsp_audio::Tone::new(1000, 100), crate::dsp_audio::Tone::OFF],
            fmt: None, noise: 0,
        });
        // Behavioral DSP control words, followed by the real SSIF register
        // interface. ARM playback isn't wired to this model's speaker.
        for word in [0x0040_0400, 0x2700_8000, 0x4200_0080] {
            h.board.parts.dsp.command(word);
            h.board.parts.dsp.next_word();
            h.board.parts.dsp.next_word();
        }
        let base = rza1::map::SSIF0_BASE;
        write(&mut h, 0, base, 4, 1);
        for frame in 0..1920u64 {
            let ns = (frame + 1) * 1_000_000_000 / 96_000;
            read(&mut h, ns, base + 0x1c, 4);
            read(&mut h, ns, base + 0x1c, 4);
        }
        let mut out = [0; 1000];
        assert_eq!(pcm(&mut h, &mut out), 960, "20 ms at 48 kHz");
        for (i, &actual) in out[..960].iter().enumerate().skip(300) {
            // Independent floating-point source and pair-average expectation;
            // fixed-point oscillator/envelope/gain rounding permits 4 LSB.
            let sine = |frame: usize| (2.0 * core::f64::consts::PI * frame as f64 / 96.0).sin();
            let expected = 32767.0 * (3276.0 / 32768.0) * 0.798954
                * (sine(2*i) + sine(2*i+1)) / 2.0;
            assert!((actual as f64 - expected).abs() < 4.0, "sample {i}: {actual}, expected {expected}");
        }
        assert_eq!((PCM_RATE, PCM_CHANNELS), (48_000, 1));
        assert_eq!(pcm(&mut h, &mut out), 0);
        let weak = std::sync::Arc::downgrade(&h.speaker);
        drop(h);
        assert!(weak.upgrade().is_none());
    }
}
