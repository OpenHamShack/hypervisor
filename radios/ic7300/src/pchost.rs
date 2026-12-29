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
    outside: std::boxed::Box<Outside>,
}

/// The DSP Program, DSP Data and FPGA versions a release's main program
/// checks at power-up, as its update header names them ("3.09", "2.00",
/// "3.13"): it puts up "DSP/FPGA firmware is wrong version" over the
/// operate screen when the DSP reports others, and the model defaults to
/// those of 1.14 and later. Call before the CPU starts.
pub fn set_release_units(h: &mut Host, program: &str, data: &str, fpga: &str) {
    h.board.parts.dsp.set_versions(program, data, fpga);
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
        outside: std::boxed::Box::default(),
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

/// The EEPROM as the guest has left it, for a host that keeps it between
/// runs (apps/emulator saves it per radio so settings survive a restart).
pub fn eeprom(h: &Host) -> &[u8] {
    h.board.parts.eeprom.contents()
}

pub fn stat(h: &Host, which: u32) -> u64 {
    let board = &h.board;
    match which {
        0 => u64::from(board.parts.dsp.rx_freq_hz()),
        20 => board.soc.dev.vdc5.scanout().layers[2].map_or(0, |l| u64::from(l.addr)),
        _ => 0,
    }
}

/// The radio's USB CI-V port: the CP2102 bridge's UART, which is what a
/// PC sees as the 7300's COM port (notes/ic7300-serial.md: SCIF1 when the
/// firmware's "CI-V USB Port" is Unlink, the [REMOTE] wire's SCIF0 when
/// Link; the Board follows P6_11 either way). Bytes go in only as whole
/// frames and every answer comes from the firmware's own UART, paced by
/// the baud rate it programmed; nothing here composes a reply. The
/// [REMOTE] jack is deliberately not offered: a PC has no way to reach it
/// on a real 7300 except through a CT-17, and the USB port is what every
/// program that drives a 7300 is set up for.
pub fn usb_civ_feed(h: &mut Host, data: &[u8]) -> usize {
    h.board.serial_feed(crate::serial::Port::Usb, data)
}
pub fn usb_civ_take(h: &mut Host) -> Option<u8> {
    h.board.serial_take(crate::serial::Port::Usb)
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
/// Pot `id` set to `value` (0..255), as fpctl's `pot` does: the 3D panel's
/// AF and RF/SQL knobs, which have no other way in.
pub fn panel_pot(h: &mut Host, ns: u64, id: usize, value: u8) {
    h.board.panel().pot(ns, id, value);
    h.board.apply_lines(&Ctx { now_ns: ns }, &mut h.mem);
}
/// Pot `id` as the radio has it, so the panel draws a knob where it is and
/// a drag starts from there; None if the radio does not say.
pub fn panel_pot_value(h: &mut Host, id: usize) -> Option<u8> {
    h.board.panel().pot_value(id)
}
/// The firmware's panel lamps (TX/RX and the like), for the panel's LEDs.
pub fn panel_leds(h: &mut Host) -> radio3d::leds::Leds {
    h.board.panel().leds()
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

// ---- a receiver on the PC (apps/emulator's Receiver panel) ---------------
//
// The 7300 has no demodulator of its own here: its live receiver (rf.rs, a
// port of icom-emu's rf.c) takes audio, level, VFO and spectrum already
// made, as rf_bridge.py sent them. So the PC's I/Q goes through a chain
// here and comes out as exactly those frames, into rf_feed. Going through
// the frames rather than round them keeps everything rf.rs does with a
// live source - the S-meter calibration it seeds, the fall back to the
// synthetic signals when the source goes quiet - with no second copy.

/// The chain's sweeps are of the source's whole band; the FPGA's live
/// scope picks out the window it shows by frequency.
const SWEEP_BINS: usize = 1024;

#[derive(Default)]
struct Outside {
    chain: parts::iq::OutsideChain<2048, SWEEP_BINS>,
    connected: bool,
    tick_at: u64,
    frames: std::vec::Vec<u8>,
}

/// rf.rs's frames for whatever the chain makes.
struct Frames<'a>(&'a mut std::vec::Vec<u8>);

impl Frames<'_> {
    fn frame(&mut self, typ: u8, payload: impl IntoIterator<Item = u8>) {
        let at = self.0.len();
        self.0.extend_from_slice(&[b'R', b'F', typ, 0, 0, 0, 0, 0]);
        self.0.extend(payload);
        let n = (self.0.len() - at - 8) as u32;
        self.0[at + 4..at + 8].copy_from_slice(&n.to_le_bytes());
    }
}

impl parts::rflink::RfSink for Frames<'_> {
    fn audio(&mut self, rate: u32, pcm: &[i16]) {
        self.frame(b'A', rate.to_le_bytes().into_iter().chain(pcm.iter().flat_map(|v| v.to_le_bytes())));
    }
    fn level(&mut self, dbm10: i32) {
        self.frame(b'L', dbm10.to_le_bytes());
    }
    fn vfo(&mut self, hz: i64) {
        self.frame(b'V', (hz as f64).to_le_bytes());
    }
    fn spectrum(&mut self, _: u64, start_mhz: i64, bin_mhz: i64, dbm10: &[i16]) {
        let head = [(start_mhz as f64 / 1000.0).to_le_bytes(), (bin_mhz as f64 / 1000.0).to_le_bytes()];
        let n = (dbm10.len() as u32).to_le_bytes();
        self.frame(b'S', head.into_iter().flatten().chain(n).chain(dbm10.iter().flat_map(|v| v.to_le_bytes())));
    }
    fn reference(&mut self, dbm10: i32) {
        self.frame(b'R', (dbm10 as f64 / 10.0).to_le_bytes());
    }
    fn off(&mut self) {
        self.frame(b'O', []);
    }
}

impl parts::iq::Adapter for Frames<'_> {
    fn calibration(&self) -> parts::iq::Calibration {
        parts::iq::Calibration::RELATIVE
    }
}

fn send(h: &mut Host, ns: u64) {
    let ctx = Ctx { now_ns: ns };
    if !h.outside.connected {
        h.board.rf_connect();
        h.outside.connected = true;
    }
    let frames = core::mem::take(&mut h.outside.frames);
    h.board.rf_feed(&ctx, &frames, &mut h.mem);
    h.outside.frames = frames;
    h.outside.frames.clear();
    // rf.rs's housekeeping wants calling about every 100 ms; the lines it
    // writes back are for rf_bridge.py, which is not here to read them.
    if ns >= h.outside.tick_at {
        h.outside.tick_at = ns + 100_000_000;
        h.board.rf_tick(&ctx, &mut h.mem, true);
    }
    while h.board.rf_out_take().is_some() {}
}

/// One slice of I/Q from the PC's receiver.
pub fn rf_iq(h: &mut Host, slice: &parts::iq::Slice, iq: &[[i16; 2]]) {
    let scope = parts::iq::ScopeConfig::new(slice.centre_hz, slice.rate);
    let o = &mut *h.outside;
    o.chain.run(slice, scope, iq, &mut Frames(&mut o.frames));
    send(h, slice.now_ns);
}

/// A row of the receiver's own waterfall for the scope (see
/// ic705::pchost::rf_spectrum).
pub fn rf_spectrum(h: &mut Host, ns: u64, start_hz: f64, bin_hz: f64, floor_dbm10: i32, dbm10: &[i16]) {
    let Some((start, bin)) = parts::rflink::spectrum_coordinates(start_hz, bin_hz) else { return };
    let mut f = Frames(&mut h.outside.frames);
    parts::rflink::RfSink::reference(&mut f, floor_dbm10);
    parts::rflink::RfSink::spectrum(&mut f, ns, start, bin, dbm10);
    send(h, ns);
}

/// The receiver went: back to the synthetic signals.
pub fn rf_off(h: &mut Host) {
    h.outside.chain.clear();
    if core::mem::take(&mut h.outside.connected) {
        h.board.rf_disconnect();
    }
}
