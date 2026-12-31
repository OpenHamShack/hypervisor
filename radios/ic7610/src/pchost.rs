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
/// The spans of CS2, as (offset, bytes), that an engine may map straight
/// onto the shared allocation for one side, so mailbox traffic skips
/// `read`/`write`. SUB maps all of it. Main leaves out the page holding
/// the version diodes' row register (`board::VERSION_STRAP_ROWS`), which
/// is the FPGA's and not mailbox memory: mapped, it read back the
/// mailbox's zero whatever the diodes, which makes a Japanese radio. Main
/// reads it only while it scans the diodes at power-up, so the page costs
/// nothing once the radio runs.
pub fn cs2_direct(display: bool) -> &'static [(usize, usize)] {
    const PAGE: usize = 0x1000;
    const STRAPS: usize = (crate::board::VERSION_STRAP_ROWS - CS2.0) as usize & !(PAGE - 1);
    if display {
        &[(0, CS2.1)]
    } else {
        &[(0, STRAPS), (STRAPS + PAGE, CS2.1 - STRAPS - PAGE)]
    }
}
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
    /// Heap-resident from `Board::new` on (see its doc comment); kept
    /// boxed so a `Host` stays a few words and can itself be returned,
    /// moved and dropped on a default-sized thread.
    pub board: Box<Board>,
    mem: Memory,
    /// When the live receiver's housekeeping is next due (rf_iq).
    rf_tick_at: u64,
    rf_frame: Vec<u8>,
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
/// `display`.
///
/// Main's Front CPU runs its own program, found in Main's flash image
/// (`lzss::front_program`): keys, knobs and touch all go through it. A
/// flash image without the program (a test's blank one) leaves the panel
/// unconfigured, every control unsupported.
pub fn new_host(
    ram: *mut u8,
    flash: *mut u8,
    ext: *mut u8,
    cs2: *mut u8,
    high: *mut u8,
    display: bool,
    eeprom: &[u8],
) -> Host {
    let mut board = if display {
        Board::new_display()
    } else {
        let mut b = Board::new(eeprom, 0, &[]);
        b.use_shared_cs2();
        if !flash.is_null() {
            let image = unsafe { slice::from_raw_parts(flash, FLASH.1) };
            if let Ok(program) = crate::lzss::front_program(image) {
                b.attach_front_cpu(&program);
            }
        }
        b
    };
    let speaker = std::sync::Arc::new(parts::audio::host::PcmRing::new());
    if !display {
        board.parts.audio.set_host_speaker(speaker.clone());
        board.set_host_speaker(speaker.clone());
    }
    Host {
        speaker,
        board,
        mem: Memory { ram, flash, ext, cs2, high },
        rf_tick_at: 0,
        rf_frame: Vec::new(),
        last_bad_access: None,
    }
}

/// The RF FPGA's version record ("d.dd"), which Main checks at power-on:
/// the release's own, from its update (`rf_version`'s module comment).
/// Main only; false, and nothing changed, for anything but "d.dd".
pub fn set_rf_version(h: &mut Host, version: &str) -> bool {
    h.board.parts.rf_version.set_identity(version)
}

/// The CPU clock both engines are run at, at guest time `ns`, for Main's
/// service-tick budget (`Board::set_main_work_clock`, which says why the
/// LAN needs it). Call it before the first instruction and again whenever
/// the clock changes; Main only, SUB's board ignores it.
pub fn set_instruction_ns(h: &mut Host, ns: u64, instruction_ns: u64) {
    h.board.set_main_work_clock(ns, instruction_ns.clamp(1, u64::from(u32::MAX)) as u32);
}

/// Main's EEPROM as the guest has left it (`EEPROM_BYTES`), for a host
/// that keeps it between runs. SUB's board has none; it reads Main's.
pub fn eeprom(h: &Host) -> &[u8] {
    h.board.parts.eeprom.contents()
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
/// Whether a WFI in software standby (STBCR1.STBY) has been ended by an
/// IRQn pin flag the GIC does not pass on (`armhost::Machine::standby_wake`).
pub fn standby_wake(h: &Host) -> bool {
    h.board.soc.dev.cpg.software_standby() && h.board.soc.dev.extirq.standby_wake()
}
/// Whether Main's Front CPU is the real program (false: the imitation).
pub fn front_cpu_running(h: &Host) -> bool {
    h.board.front_cpu().is_some()
}

/// Main's Front CPU, caught up to `now`, for a host to run on a thread of
/// its own for one window of guest time (`frontcpu::Link`'s doc comment
/// says what that changes); `None` when there is no program to run. It
/// must come back through `take_back_front` before anything else here is
/// asked of the panel.
pub fn lend_front(h: &mut Host, now: u64) -> Option<Box<crate::frontcpu::FrontCpu>> {
    h.board.lend_front_cpu(now)
}
/// The Front CPU back from `lend_front`, run to `at`, the window's end.
pub fn take_back_front(h: &mut Host, cpu: Box<crate::frontcpu::FrontCpu>, at: u64) {
    h.board.take_back_front_cpu(cpu, at);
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

/// The [REMOTE] jack's CI-V wire (SCIF3), as the Pi's TCP 7300 serves it.
pub fn civ_feed(h: &mut Host, frame: &[u8]) -> usize {
    h.board.civ_feed(frame)
}
pub fn civ_take(h: &mut Host) -> Option<u8> {
    h.board.civ_take()
}
/// The USB CI-V port (SCIF6 when the firmware's "CI-V USB Port" is
/// Unlink, the [REMOTE] wire when Link; notes/ic7610-serial.md), which is
/// the COM port a PC sees on a real 7610 and the Pi's TCP 7309. Every
/// byte back is the firmware's own UART output.
pub fn usb_civ_feed(h: &mut Host, frame: &[u8]) -> usize {
    h.board.serial_feed(crate::serial::Port::Usb, frame)
}
pub fn usb_civ_take(h: &mut Host) -> Option<u8> {
    h.board.serial_take(crate::serial::Port::Usb)
}

/// Main's Ethernet, serviced as ic9700::pchost::lan_service does it (see
/// there): `lan::Cable` answers the firmware's DHCP and ARP and turns its
/// UDP into `udpframe`s in two rings whose host sockets the app owns. The
/// firmware's own server speaks RS-BA1; nothing here does. `up` is the
/// cable plugged in; `budget` bounds the frames moved each way per call.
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

/// Composite the display Board's VDC5 scanout the way the real panel would
/// show it, in linear RGB565, or `None` while nothing is enabled yet - the
/// same `gfx3d::compose` path `radios/ic7610/examples/firmware_host.rs`'s
/// `model_composite` uses, kept here so the app needs no C ABI for it.
pub fn composite(sub: &mut Host) -> Option<Vec<u16>> {
    let mut planes = Planes::default();
    copy_planes(sub, &mut planes);
    compose_planes(&planes)
}

/// The planes SUB's VDC5 is showing, copied out of its memory with their
/// palettes, so a host can composite them on another thread while SUB
/// runs on (compositing an 800 x 480 stack of up to four planes costs
/// several milliseconds, as much as a whole slice of guest time on the
/// Fastest clock). Kept between frames so the copies reuse their buffers.
#[derive(Default)]
pub struct Planes {
    /// As shown; each one's `pa` is its index into `bytes`, and its
    /// `palette` one more than its index into `palettes` (0: none).
    layers: gfx3d::compose::Layers,
    bytes: [Vec<u8>; gfx3d::compose::MAX_LAYERS],
    palettes: [Vec<u32>; gfx3d::compose::MAX_LAYERS],
}

/// Copy what SUB's display shows into `out`, at this instant.
pub fn copy_planes(sub: &mut Host, out: &mut Planes) {
    let t = (LCD_WIDTH as u32, LCD_HEIGHT as u32);
    let mut layers = gfx3d::compose::from_vdc5_mapped(
        &sub.board.soc.dev.vdc5.scanout(),
        t,
        |a, n| sub.mem.at(a, n, false).ok().map(|p| p as usize),
        |plane| plane as usize + 1,
    );
    for (i, layer) in layers.iter_mut().enumerate() {
        let Some(l) = layer else { continue };
        let bytes = unsafe { slice::from_raw_parts(l.pa as *const u8, l.span()) };
        out.bytes[i].clear();
        out.bytes[i].extend_from_slice(bytes);
        l.pa = i;
        if l.palette != 0 {
            let plane = (l.palette - 1) as u8;
            let colors = sub.board.soc.dev.vdc5_clut.colors(plane, sub.board.soc.dev.vdc5.clut_banks()[plane as usize]);
            out.palettes[i].clear();
            out.palettes[i].extend_from_slice(colors);
            l.palette = i + 1;
        }
    }
    out.layers = layers;
}

/// `copy_planes`'s picture as the panel shows it, in linear RGB565, or
/// `None` if no plane was enabled.
pub fn compose_planes(planes: &Planes) -> Option<Vec<u16>> {
    use gfx3d::{compose, texel::{Lt, Utiles}};
    let t = Lt { w: LCD_WIDTH as u32, h: LCD_HEIGHT as u32 };
    let mut pixels = alloc::vec![0u32; t.bytes() / 4];
    let shown = compose::panel_frame(
        &planes.layers,
        &t,
        &mut pixels,
        |l| &planes.bytes[l.pa][..l.span()],
        |l| if l.palette == 0 { &[] } else { &planes.palettes[l.palette - 1] },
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
            cs2.as_mut_ptr(), core::ptr::null_mut(), false, &[]);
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

// ---- a receiver on the PC (apps/emulator's Receiver panel) ---------------
//
// The 7610 already takes wideband I/Q: receive::Link's RF I frame, with a
// chain per receiver tuned from Main's own VFO records. So the PC's samples
// go in as exactly those frames, addressed to both receivers (either may be
// inside the source's band), through rf_feed. Call on Main's Host.

fn rf_send(h: &mut Host, ns: u64) {
    let ctx = Ctx { now_ns: ns };
    if !h.board.rf_connected() {
        h.board.rf_connect();
    }
    let frame = core::mem::take(&mut h.rf_frame);
    h.board.rf_feed(&ctx, &frame, &mut h.mem);
    h.rf_frame = frame;
    h.rf_frame.clear();
    // Link's housekeeping (staleness, the scope's publication) wants
    // calling about every 100 ms; what it writes back is for rf_bridge.py.
    if ns >= h.rf_tick_at {
        h.rf_tick_at = ns + 100_000_000;
        h.board.rf_tick(&ctx, &mut h.mem, true);
    }
    while h.board.rf_out_take().is_some() {}
}

fn rf_header(out: &mut Vec<u8>, typ: u8, len: usize) {
    out.extend_from_slice(&[b'R', b'F', typ, 0]);
    out.extend_from_slice(&(len as u32).to_le_bytes());
}

/// One slice of I/Q from the PC's receiver. The 7610's chains tune
/// themselves from Main's VFOs, so the dial and mode in `slice` are not
/// needed here; the scope is always drawn from the samples.
pub fn rf_iq(h: &mut Host, slice: &parts::iq::Slice, iq: &[[i16; 2]]) {
    h.board.rf_full_scale(slice.full_scale_dbm10);
    h.board.rf_dial(Some((slice.dial_hz, slice.mode)));
    h.board.rf_sweeps(slice.sweeps);
    // Frames stay well under rflink::MAX_PAYLOAD.
    for part in iq.chunks(4096) {
        let f = &mut h.rf_frame;
        rf_header(f, b'I', 12 + part.len() * 4);
        f.extend_from_slice(&slice.rate.to_le_bytes());
        f.extend_from_slice(&(slice.centre_hz as f64).to_le_bytes());
        for &[i, q] in part {
            f.extend_from_slice(&i.to_le_bytes());
            f.extend_from_slice(&q.to_le_bytes());
        }
    }
    rf_send(h, slice.now_ns);
}

/// A row of the receiver's own waterfall for the selected receiver's
/// scope (see ic705::pchost::rf_spectrum).
pub fn rf_spectrum(h: &mut Host, ns: u64, start_hz: f64, bin_hz: f64, floor_dbm10: i32, dbm10: &[i16]) {
    let f = &mut h.rf_frame;
    rf_header(f, b'R', 8);
    f.extend_from_slice(&(floor_dbm10 as f64 / 10.0).to_le_bytes());
    rf_header(f, b'S', 20 + dbm10.len() * 2);
    f.extend_from_slice(&start_hz.to_le_bytes());
    f.extend_from_slice(&bin_hz.to_le_bytes());
    f.extend_from_slice(&(dbm10.len() as u32).to_le_bytes());
    for v in dbm10 {
        f.extend_from_slice(&v.to_le_bytes());
    }
    rf_send(h, ns);
}

/// The receiver went: back to the radio's own signals.
pub fn rf_off(h: &mut Host) {
    if h.board.rf_connected() {
        h.board.rf_disconnect();
    }
}
