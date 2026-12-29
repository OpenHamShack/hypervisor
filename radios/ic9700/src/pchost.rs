//! Host-only bridge: a PC CPU engine executes instructions; the production
//! Rust `Board` handles every device access and DMA against the same
//! memory. Behind the `pchost` feature so a board image never carries it.
//!
//! Shared by two callers, as ic705's and ic7300's pchost are:
//! - `examples/dsp_peer_host.rs`: the dlopen'ed cdylib the C5517 peer
//!   tooling drives, and the module `pc_run` includes. It keeps its own C ABI, its DSP-peer binding, its
//!   wire capture and its register-catalogue sink; only the plain Board
//!   glue moved here, with no change to what the Board sees.
//! - `apps/emulator`: the in-process desktop app, which calls these
//!   directly and also drives the full front-panel protocol
//!   (`Board::panel`) through `panel_key`/`panel_turn`/`panel_touch`.
//!
//! Every fact here is the SoC's (RZ/A1 memory map, the ARM reset state) or
//! the board's own (its SDRAM, its two EEPROMs); nothing is read out of, or
//! assumes anything about, the firmware a user supplies.
use crate::board::Board;
use core::slice;
use hv_core::mmio::{Ctx, GuestMem};
use parts::fpctl::Radio;
pub use rza1::map::{FLASH0_BASE, RAM_BASE};

/// On-chip RAM, the SPI flash and the CS3 SDRAM (`crate::EXT_RAM`), where
/// `Memory` puts them: (base, bytes).
pub const RAM: (u32, usize) = (RAM_BASE, crate::SOC.ram_size as usize);
pub const FLASH: (u32, usize) = (FLASH0_BASE, crate::SOC.flash_size as usize);
pub const EXT_RAM: (u32, usize) = (crate::EXT_RAM[0].0, crate::EXT_RAM[0].1 as usize);
/// Reset: SVC mode, IRQ/FIQ masked, ARM state, executing from flash.
pub const RESET_CPSR: u32 = 0xd3;
pub const RESET_PC: u32 = crate::RESET_PC;
/// Both EEPROMs' raw halves in device order, as `Board::new` takes them.
pub const EEPROM_BYTES: usize = 4 * crate::eeprom::HALF;

pub struct Memory {
    pub ram: *mut u8,
    pub flash: *mut u8,
    pub ext: *mut u8,
}
impl Memory {
    fn at(&self, a: u32, n: usize, write: bool) -> Result<*mut u8, ()> {
        for (base, size, p, ro) in [
            (RAM.0, RAM.1, self.ram, false),
            (FLASH.0, FLASH.1, self.flash, true),
            (EXT_RAM.0, EXT_RAM.1, self.ext, false),
        ] {
            if let Some(off) = a.checked_sub(base) {
                if off as usize + n <= size && (!ro || !write) {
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

pub struct Host {
    speaker: std::sync::Arc<parts::audio::host::PcmRing<131072>>,
    pub board: Board,
    pub mem: Memory,
    /// The first access no Board model answered, (address, write). Sticky:
    /// the CPU harness stops there, since execution cannot meaningfully
    /// continue past a register the radio does not have.
    pub bad_access: Option<(u32, bool)>,
    outside: std::boxed::Box<parts::iq::OutsideChain<2048, { crate::fpga::BINS }>>,
}

/// Callers keep the `RAM.1`, `FLASH.1` and `EXT_RAM.1` allocations alive
/// (and at the same address) for as long as the Host lives. `eeprom` is
/// `EEPROM_BYTES` of raw halves.
pub fn new_host(ram: *mut u8, flash: *mut u8, ext: *mut u8, eeprom: &[u8]) -> Host {
    let speaker = std::sync::Arc::new(parts::audio::host::PcmRing::new());
    let mut board = Board::new(eeprom, 0, &[]);
    board.parts.audio.set_host_speaker(speaker.clone());
    Host {
        speaker,
        board,
        mem: Memory { ram, flash, ext },
        bad_access: None,
        outside: std::boxed::Box::default(),
    }
}

/// The unit identities a release's Main checks, from its update header
/// (`Board::set_release_units`). Call before the CPU starts.
pub fn set_release_units(h: &mut Host, dsp: &str, fpga: &str, sub_region: &str) {
    h.board.set_release_units(dsp, fpga, sub_region);
}

/// Mark the settings as "was on at power-off", so the firmware comes up
/// operating rather than waiting in standby for a POWER press: the same
/// power-on fixture as examples/pc_run.rs and c55x_arm_peer.py --was-on.
/// Applied to the caller's in-memory copy only, never to a file.
pub fn power_on_settings(settings: &mut [u8]) {
    let (half, offset, bit) = crate::eeprom::WAS_ON;
    settings[half * crate::eeprom::HALF + offset] |= bit;
}

/// The EEPROM as the guest has left it, all four halves raw in device
/// order (`EEPROM_BYTES`, what `new_host` takes), for a host that keeps it
/// between runs.
pub fn eeprom(h: &Host) -> std::vec::Vec<u8> {
    let mut out = std::vec![0; EEPROM_BYTES];
    h.board.parts.eeprom.raw(&mut out);
    out
}

pub fn read(h: &mut Host, ns: u64, addr: u32, size: u8) -> u32 {
    if let Some(value) = h.board.fast_access(ns, addr, false, 0) {
        return value & (u32::MAX >> (32 - u32::from(size) * 8));
    }
    match h.board.read(&Ctx { now_ns: ns }, addr, size, &mut h.mem) {
        Some(result) => result.0,
        None => {
            h.bad_access.get_or_insert((addr, false));
            0 // The CPU harness stops at this access; execution cannot resume.
        }
    }
}
pub fn write(h: &mut Host, ns: u64, addr: u32, size: u8, value: u32) {
    if h.board.fast_access(ns, addr, true, value).is_some() {
        return;
    }
    if h.board
        .write(&Ctx { now_ns: ns }, addr, size, value, &mut h.mem)
        .is_none()
    {
        h.bad_access.get_or_insert((addr, true));
    }
}
/// 0 if every access so far was answered; otherwise bit 32 set, bit 33 for
/// a write, and the address in the low word.
pub fn fault(h: &Host) -> u64 {
    h.bad_access
        .map_or(0, |(addr, write)| (1 << 32) | (u64::from(write) << 33) | u64::from(addr))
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

/// The radio's LAN socket, serviced the way hv's `netlink_ether9700`
/// services it on the Pi: the stock firmware's own Ethernet stack runs
/// RS-BA1 (login, CI-V, audio, retransmission), `lan::Cable` is the
/// virtual cable and router that answers its DHCP and ARP, and the UDP
/// payloads go to and from the host's sockets as `udpframe`s in two
/// rings (apps/emulator's interfaces::udp owns the sockets). Nothing here
/// speaks RS-BA1. `up` is the cable plugged in; `budget` bounds the frames
/// moved each way per call, so a flood cannot hold up the CPU loop.
#[cfg(feature = "ethernet")]
pub fn lan_service<const N: usize>(
    h: &mut Host,
    cable: &mut crate::lan::Cable,
    up: bool,
    from_guest: &hv_core::bytering::ByteRing<N>,
    to_guest: &hv_core::bytering::ByteRing<N>,
    budget: usize,
) {
    use hv_core::udpframe::{self, Header};
    h.board.lan_link(up);
    if up {
        cable.bind(from_guest);
    }
    let mut frame = [0; rza1::ether::FRAME_MAX];
    let mut reply = [0; rza1::ether::FRAME_MAX];
    for _ in 0..budget {
        let n = h.board.lan_take(&mut frame);
        if n == 0 {
            break;
        }
        if !up {
            continue;
        }
        let k = cable.from_guest(&frame[..n], from_guest, &mut reply);
        if k > 0 {
            h.board.lan_feed(&reply[..k], &mut h.mem);
        }
    }
    let mut datagram = [0; udpframe::MAX_DATA];
    for _ in 0..budget {
        if to_guest.len() < udpframe::HEADER {
            break;
        }
        let mut head = [0; udpframe::HEADER];
        to_guest.pop(&mut head);
        let Some(head) = Header::decode(&head) else {
            // A ring out of step cannot be resynchronised; start again.
            to_guest.clear();
            break;
        };
        let n = head.len as usize;
        if to_guest.pop(&mut datagram[..n]) != n || !up {
            continue;
        }
        let k = cable.to_guest(head, &datagram[..n], &mut frame);
        if k > 0 {
            h.board.lan_feed(&frame[..k], &mut h.mem);
        }
    }
}

pub fn civ_feed(h: &mut Host, frame: &[u8]) -> usize {
    h.board.civ_feed(frame)
}
pub fn civ_take(h: &mut Host) -> Option<u8> {
    h.board.civ_take()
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
    fn dr_ply_register_words_reach_host_in_order_at_48khz() {
        use rza1::map::{SSIF0_BASE, SSIF_STRIDE};
        let mut ram = vec![0; RAM.1];
        let mut flash = vec![0xff; FLASH.1];
        let mut ext = vec![0; EXT_RAM.1];
        let mut h = new_host(ram.as_mut_ptr(), flash.as_mut_ptr(), ext.as_mut_ptr(), &[]);
        // Reset starts SSIF clocks stopped. The synthetic driver must
        // enable STBCR11, just as the firmware does before SSICR.
        write(&mut h, 0, rza1::map::CPG_BASE + rza1::mstp::stbcr(11), 1, 0);
        h.board.parts.audio.set_config(crate::audio::Config::SILENT);
        h.board.parts.audio.set_af(crate::audio::MAIN, 255);
        // Real receive-only recorder playback route; never DR_MOD/SSIF0 TX.
        let tdr = SSIF0_BASE + 3 * SSIF_STRIDE + 0x18;
        let rdr = SSIF0_BASE + SSIF_STRIDE + 0x1c;
        write(&mut h, 0, SSIF0_BASE + 3 * SSIF_STRIDE, 4, 2);
        write(&mut h, 0, SSIF0_BASE + SSIF_STRIDE, 4, 1);
        let input = [1000i16, -2000, 3000, -4000];
        for (i, x) in input.into_iter().enumerate() {
            let ns = i as u64 * 62_500;
            let word = (x as u16 as u32) << 16;
            for w in [word, word, word, word, 0, 0, 0, 0, 0, 0, 0, 0] {
                write(&mut h, ns, tdr, 4, w);
            }
            for _ in 0..12 { read(&mut h, ns + 62_500, rdr, 4); }
        }
        let mut out = [0; 16];
        assert_eq!(pcm(&mut h, &mut out), 12);
        assert_eq!(&out[..12], &[1000,1000,1000,-2000,-2000,-2000,3000,3000,3000,-4000,-4000,-4000]);
        assert_eq!(PCM_RATE, 48_000);
        assert_eq!(PCM_CHANNELS, 1);
        assert_eq!(pcm_dropped(&h), 0);
        assert_eq!(pcm(&mut h, &mut out), 0);
    }
}

// ---- a receiver on the PC (apps/emulator's Receiver panel) ---------------
//
// MAIN's receive adapter (the one rf_bridge.py's frames reach) fed through
// a chain of our own, with the scope axes and receiver routing brought up
// to date first exactly as rf_feed does.

/// One slice of I/Q from the PC's receiver, for MAIN.
pub fn rf_iq(h: &mut Host, slice: &parts::iq::Slice, iq: &[[i16; 2]]) {
    let parts = &mut h.board.parts;
    crate::receive::sync_scope_axes(&mut parts.fpga, &mut h.mem);
    crate::receiver_words::sync_routing(parts);
    let scope = crate::receive::tuning(&parts.fpga, slice.dial_hz, slice.mode).scope;
    let mut adapter = crate::receive::Receive(&mut parts.audio, &mut parts.fpga);
    h.outside.run(slice, scope, iq, &mut adapter);
}

/// A row of the receiver's own waterfall for MAIN's scope (see
/// ic705::pchost::rf_spectrum).
pub fn rf_spectrum(h: &mut Host, ns: u64, start_hz: f64, bin_hz: f64, floor_dbm10: i32, dbm10: &[i16]) {
    let Some((start, bin)) = parts::rflink::spectrum_coordinates(start_hz, bin_hz) else { return };
    let parts = &mut h.board.parts;
    crate::receive::sync_scope_axes(&mut parts.fpga, &mut h.mem);
    let mut adapter = crate::receive::Receive(&mut parts.audio, &mut parts.fpga);
    parts::rflink::RfSink::reference(&mut adapter, floor_dbm10);
    parts::rflink::RfSink::spectrum(&mut adapter, ns, start, bin, dbm10);
}

/// The receiver went: back to the radio's own signals.
pub fn rf_off(h: &mut Host) {
    h.outside.clear();
    let parts = &mut h.board.parts;
    parts::rflink::RfSink::off(&mut crate::receive::Receive(&mut parts.audio, &mut parts.fpga));
}
