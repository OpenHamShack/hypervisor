//! Host-only bridge: a PC CPU engine executes instructions; the production
//! Rust `Board` handles every device access and DMA against the same
//! memory. Behind the `pchost` feature because it pulls in `std` and
//! `armhost`, neither wanted in a firmware image.
//!
//! Shared by two callers, so the Board-driving logic lives in exactly one
//! place:
//! - `examples/firmware_host.rs`: a dlopen'ed cdylib with a plain C ABI.
//!   Its exported functions are thin pointer/slice wrappers over the plain
//!   Rust functions here, kept narrow and unchanged on purpose; `pc_run`
//!   includes it as its `host` module.
//! - `apps/emulator`: the in-process desktop app, which calls these
//!   functions directly (no C ABI, no dlopen) and additionally drives the
//!   full front-panel protocol (`Board::panel`) rather than the handful of
//!   non-keying controls the C ABI exposes.
use crate::board::Board;
use crate::receive::{POINTS, Receive};
use hv_core::mmio::{Ctx, GuestMem};
use hv_core::pcm::Ring;
use parts::fpctl::Radio;
use parts::iq::{Chain, Mode, ScopeConfig, Tuning};
use std::slice;

#[path = "../../../crates/parts/tests/support/dstar.rs"]
mod dv_fixture;

/// On-chip RAM and the main SPI flash, where `Memory` puts them (base,
/// bytes), so a CPU engine maps the same two spans the Board sees. Named
/// here rather than in each caller so the desktop app takes every radio's
/// map from that radio, never from another's.
pub const RAM: (u32, usize) = (0x2000_0000, 10 << 20);
pub const FLASH: (u32, usize) = (0x1800_0000, 16 << 20);
/// Reset: SVC mode, IRQ/FIQ masked, ARM state, executing from flash.
pub const RESET_CPSR: u32 = 0xd3;
pub const RESET_PC: u32 = FLASH.0;
/// The FPGA configuration flash `new_host`'s `aux` points at.
pub const AUX_BYTES: usize = 2 << 20;

pub struct Memory {
    pub ram: *mut u8,
    pub flash: *mut u8,
}
impl Memory {
    fn at(&self, a: u32, n: usize, write: bool) -> Result<*mut u8, ()> {
        for (base, size, p, ro) in [
            (RAM.0, RAM.1, self.ram, false),
            (FLASH.0, FLASH.1, self.flash, true),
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
            out.copy_from_slice(slice::from_raw_parts(self.at(a, out.len(), false)?, out.len()))
        };
        Ok(())
    }
    fn write(&mut self, a: u32, data: &[u8]) -> Result<(), ()> {
        unsafe {
            slice::from_raw_parts_mut(self.at(a, data.len(), true)?, data.len()).copy_from_slice(data)
        };
        Ok(())
    }
}

#[cfg(test)]
mod memory_tests {
    use super::*;

    #[test]
    fn dma_writes_are_visible_and_flash_rejects_them() {
        let mut bytes = vec![0u8; 4096];
        let mut memory = Memory { ram: bytes.as_mut_ptr(), flash: core::ptr::null_mut() };
        assert_eq!(memory.write(0x2000_0000, &[1, 2]), Ok(()));
        let mut readback = [0; 2];
        assert_eq!(memory.read(0x2000_0000, &mut readback), Ok(()));
        assert_eq!(readback, [1, 2]);
        assert_eq!(memory.write(0x1800_0000, &[3]), Err(()));
    }
}

pub struct Host {
    pub board: Board,
    pub mem: Memory,
    chain: Chain<2048, POINTS>,
    sample: u64,
    input_at: u64,
    enabled: bool,
    dv_input: Option<(std::vec::Vec<[i32; 2]>, usize)>,
    tuning: input::civ::Tuning,
    speaker: std::sync::Arc<Ring<131072>>,
    outside: std::boxed::Box<parts::iq::OutsideChain<2048, POINTS>>,
}

pub fn new_host(ram: *mut u8, flash: *mut u8, aux: *mut u8, eeprom: &[u8]) -> Host {
    let speaker = std::sync::Arc::new(Ring::new());
    let mut board = Board::new(eeprom, 1_795_355_158, &[unsafe { slice::from_raw_parts(aux, AUX_BYTES) }]);
    board.parts.audio.set_host_speaker(speaker.clone());
    Host {
        chain: Chain::new(48_000, 14_100_000),
        sample: 0,
        input_at: 0,
        enabled: false,
        dv_input: None,
        tuning: input::civ::Tuning::new(),
        speaker,
        outside: std::boxed::Box::default(),
        board,
        mem: Memory { ram, flash },
    }
}

/// The unit identities a release's main program checks, from its update
/// header (`Board::set_release_units`). Call before the CPU starts.
pub fn set_release_units(h: &mut Host, sub: &str, region: Option<u8>, dv: &str, if_dsp: [&str; 3]) {
    h.board.set_release_units(sub, region, dv, if_dsp);
}

pub fn set_wlan_versions(h: &mut Host, versions: [u8; 12]) {
    h.board.set_wlan_versions(versions);
}

/// Read the physical EEPROM halves in device order, without mutating the
/// guest. Writes only if `out` is at least `crate::board::EEPROM_BYTES`.
pub fn eeprom(h: &Host, out: &mut [u8]) -> usize {
    let needed = crate::board::EEPROM_BYTES;
    if out.len() >= needed {
        let eeprom = &h.board.parts.eeprom;
        for (dst, half) in out[..needed].chunks_mut(parts::eeprom_set::HALF).zip(&eeprom.half) {
            dst.copy_from_slice(half.contents());
        }
    }
    needed
}

pub fn read(h: &mut Host, ns: u64, addr: u32, size: u8) -> u32 {
    h.board.read(&Ctx { now_ns: ns }, addr, size, &mut h.mem).map_or(0, |r| r.0)
}
pub fn write(h: &mut Host, ns: u64, addr: u32, size: u8, value: u32) {
    h.board.write(&Ctx { now_ns: ns }, addr, size, value, &mut h.mem);
}

/// Service the board's own schedule and, if the receiver is enabled, feed
/// it another 10 ms of synthetic I/Q (there is no RF front end on a PC).
/// Returns the IRQ line after servicing.
pub fn tick(h: &mut Host, ns: u64) -> bool {
    if h.enabled && ns >= h.input_at {
        h.input_at = ns + 10_000_000;
        let hz = h.tuning.hz.unwrap_or(h.board.parts.ifdsp.frequency.unwrap_or(14_100_000) as u64);
        let d = &h.board.parts.ifdsp;
        h.chain.configure(Tuning {
            hz: hz as i64,
            mode: Mode::civ(h.tuning.mode.unwrap_or(1)),
            scope: ScopeConfig::new(hz as i64 + d.scope_offset as i64, ((d.scope_word >> 8) & 1023).max(1) * 1000),
        });
        let p = &mut h.board.parts;
        let mut adapter = Receive { dsp: &mut p.ifdsp, dv: &mut p.dv, audio: &mut p.audio };
        adapter.calibration_from(&mut h.mem);
        for _ in 0..480 {
            let a = std::f64::consts::TAU * h.sample as f64 / 48000.0;
            let raw = if let Some((iq, pos)) = h.dv_input.as_mut() {
                let sample = iq.get(*pos).copied().unwrap_or([0, 0]);
                *pos += 1;
                sample
            } else {
                [
                    (4000.0 * ((a * 750.0).cos() + 0.6 * (a * 2250.0).cos())) as i32,
                    (4000.0 * ((a * 750.0).sin() + 0.6 * (a * 2250.0).sin())) as i32,
                ]
            };
            h.chain.receive(raw, &mut adapter);
            h.sample += 1;
        }
        h.chain.finish(&mut adapter);
        if h.dv_input.as_ref().is_some_and(|(iq, pos)| *pos >= iq.len()) {
            // Same adapter boundary as an RF disconnect; never insert an
            // end pattern into the deliberately truncated loss fixture.
            parts::rflink::RfSink::off(&mut adapter);
            h.enabled = false;
        }
    }
    h.board.run_due(&Ctx { now_ns: ns }, &mut h.mem);
    h.board.irq_line()
}
pub fn next_event_ns(h: &Host) -> u64 {
    h.board.next_event_ns().unwrap_or(u64::MAX)
}
pub fn irq(h: &Host) -> bool {
    h.board.irq_line()
}

/// The WLAN module's UDP, serviced as hv's `netlink_udp705` does on the
/// Pi: the firmware's own RS-BA1 server runs on its sockets through the
/// NWP model (`wlan::sock`), and only `udpframe`s cross to the host's
/// real sockets (apps/emulator's interfaces::udp), including the CONFIG
/// frame that gives the station its address. `config`, when given, is
/// that frame's body (address, mask, gateway, DNS; all zero for no
/// network), fed first, as the Pi's stack publishes one whenever its
/// interface changes. `budget` bounds the frames moved each way per call.
pub fn udp_service<const N: usize>(
    h: &mut Host,
    ns: u64,
    config: Option<&[u8; 16]>,
    from_guest: &hv_core::bytering::ByteRing<N>,
    to_guest: &hv_core::bytering::ByteRing<N>,
    budget: usize,
) {
    use hv_core::udpframe;
    let mut f = [0u8; udpframe::MAX];
    if let Some(config) = config {
        let head = udpframe::Header { kind: hv_core::guestnet::CONFIG, len: 0, port: 0, peer: [0; 4], peer_port: 0 };
        let n = udpframe::put(&mut f, head, config);
        h.board.udp_feed(&Ctx { now_ns: ns }, &mut h.mem, &f[..n]);
    }
    for _ in 0..budget {
        if from_guest.free() < udpframe::MAX {
            break;
        }
        let k = h.board.udp_take(&mut f);
        if k == 0 {
            break;
        }
        from_guest.push(&f[..k]);
    }
    for _ in 0..budget {
        if to_guest.len() < udpframe::HEADER {
            break;
        }
        to_guest.pop(&mut f[..udpframe::HEADER]);
        let Some(head) = udpframe::Header::decode(&f) else {
            to_guest.clear();
            break;
        };
        let len = head.len as usize;
        if to_guest.pop(&mut f[udpframe::HEADER..udpframe::HEADER + len]) != len {
            continue;
        }
        h.board.udp_feed(&Ctx { now_ns: ns }, &mut h.mem, &f[..udpframe::HEADER + len]);
    }
}

pub fn civ_feed(h: &mut Host, data: &[u8]) -> usize {
    h.board.civ_feed(data)
}
pub fn civ_take(h: &mut Host) -> Option<u8> {
    h.board.civ_take().inspect(|&b| h.tuning.feed(b, 0xa4))
}

pub fn enable(h: &mut Host) {
    h.enabled = true;
}
pub fn pcm(h: &mut Host, out: &mut [i16]) -> usize {
    h.speaker.pop(out)
}

pub fn stat(h: &mut Host, which: u32) -> u64 {
    let p = &h.board.parts;
    match which {
        0 => p.ifdsp.frequency.unwrap_or(0) as u64,
        1 => p.audio.speaker().0,
        2 => p.ifdsp.level as u64,
        3 => p.audio.scope.rows,
        4 => p.ifdsp.af_word as u64,
        5 => p.ifdsp.rx_word as u64,
        6 => p.ifdsp.scope_word as u64,
        7 => h.sample,
        8 => h.tuning.hz.unwrap_or(0),
        9 => h.tuning.mode.unwrap_or(0xff) as u64,
        10 => p.dv.rx_headers,
        11 => p.dv.rx_frames,
        12 => p.dv.rx_ends,
        13 => p.dv.dropped,
        14 => p.dv.operating.iter().enumerate().fold(0, |v, (i, b)| v | ((*b as u64) << (8 * i))),
        15 => u64::from(p.dv.receiver.active()),
        16 => u64::from(h.dv_input.as_ref().is_some_and(|(iq, pos)| *pos >= iq.len())),
        20 => h.board.soc.dev.vdc5.scanout().layers[2].map_or(0, |l| l.addr as u64),
        21 => h.board.soc.dev.vdc5.scanout().layers[2].map_or(0, |l| l.stride as u64),
        30 => p.ifdsp.commands,
        31 => p.ifdsp.polls,
        32 => p.ifdsp.replies,
        33 => p.flash.clocked,
        34 => p.flash.reads,
        35 => u64::from(p.flash.releases),
        36 => u64::from(p.flash.pauses),
        37 => u64::from(p.flash.dsp_running()),
        38 => u64::from(p.flash.conf_done()),
        _ => 0,
    }
}
pub fn scope_key(h: &mut Host, ns: u64, down: bool) {
    h.board.parts.sub.key(ns, 8, down);
}

/// Host fixture enters through the same I/Q Chain as file playback.
pub fn dv_enable(h: &mut Host) {
    dv_start(h, false);
}
pub fn dv_start(h: &mut Host, loss: bool) {
    h.dv_input = Some((dv_fixture::acceptance_iq(loss), 0));
    h.chain = Chain::new(dv_fixture::RATE, dv_fixture::CENTRE);
    h.input_at = 0;
    h.enabled = true;
}

/// The C ABI's receive acceptance uses only these non-keying panel controls.
/// Narrower than the full front-panel protocol on purpose: this is what
/// `firmware_host`'s C ABI has always exposed, unchanged by this move.
pub fn legacy_panel_key(h: &mut Host, ns: u64, key: u8, down: bool) -> bool {
    if !matches!(key, 3 | 8 | 9 | 10) {
        return false;
    }
    h.board.parts.sub.key(ns, usize::from(key), down);
    true
}
pub fn legacy_touch(h: &mut Host, ns: u64, x: i32, y: i32, down: bool) {
    h.board.parts.touch.set(ns, down.then_some((x, y)));
}

/// Every front-panel key or encoder by `crate::fpctl`'s id (the desktop
/// app's control surface; the C ABI keeps the narrower pair above so what
/// it exposes does not quietly widen).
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
/// Pot `id` set to `value` (0..255), as fpctl's `pot` does: for a radio
/// with pots; the IC-705 has none (its AF and RF/SQL are an encoder).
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

/// The VDC5 scanout registers and guest RAM, as `tests/firmware_lcd.py`
/// reads them, for `lcd::capture` to decode without reaching into `Host`.
pub fn lcd_register(h: &mut Host, ns: u64, addr: u32) -> u32 {
    read(h, ns, addr, 4)
}

// ---- a receiver on the PC (apps/emulator's Receiver panel) ---------------
//
// The same receive adapter as the fixture above, fed from the PC's KiwiSDR,
// rtl_tcp or recording through its own chain, so the fixture's chain and
// its sample clock are left exactly as the acceptance tests know them.

/// One slice of I/Q from the PC's receiver.
pub fn rf_iq(h: &mut Host, slice: &parts::iq::Slice, iq: &[[i16; 2]]) {
    let d = &h.board.parts.ifdsp;
    let scope = ScopeConfig::new(
        d.frequency.map_or(slice.dial_hz, i64::from) + d.display_scope_offset_hz(),
        ((d.scope_word >> 8) & 1023).max(1) * 1000,
    );
    let p = &mut h.board.parts;
    let mut adapter = Receive { dsp: &mut p.ifdsp, dv: &mut p.dv, audio: &mut p.audio };
    adapter.calibration_from(&mut h.mem);
    h.outside.run(slice, scope, iq, &mut adapter);
}

/// A row of the receiver's own waterfall for the scope: the first bin's
/// lower edge and the bin width in Hz, the bins in dBm x 10, and the dBm
/// to draw at the scope's bottom.
pub fn rf_spectrum(h: &mut Host, ns: u64, start_hz: f64, bin_hz: f64, floor_dbm10: i32, dbm10: &[i16]) {
    let Some((start, bin)) = parts::rflink::spectrum_coordinates(start_hz, bin_hz) else { return };
    let p = &mut h.board.parts;
    let mut adapter = Receive { dsp: &mut p.ifdsp, dv: &mut p.dv, audio: &mut p.audio };
    parts::rflink::RfSink::reference(&mut adapter, floor_dbm10);
    parts::rflink::RfSink::spectrum(&mut adapter, ns, start, bin, dbm10);
}

/// The receiver went: back to the radio's own quiet.
pub fn rf_off(h: &mut Host) {
    h.outside.clear();
    let p = &mut h.board.parts;
    parts::rflink::RfSink::off(&mut Receive { dsp: &mut p.ifdsp, dv: &mut p.dv, audio: &mut p.audio });
}
