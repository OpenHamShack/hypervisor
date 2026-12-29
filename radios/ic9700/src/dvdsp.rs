//! The DV DSP (IC502, a TMS320C5517: Icom's D-STAR vocoder and modem) on
//! RSPI0, as main's link driver sees it. Not the DSP itself: the frames it
//! answers, and its request line.
//!
//! Sources: icom-emu's ic9700 bring-up notes (gates 13, 25: the frame
//! format and which commands get answers), icom-docs' peripheral map, and
//! the bytes icom-emu's QEMU exchanged with the firmware in 20 s from reset
//! (private/ic9700/ref). Corrections from the DSP-side audit are recorded in
//! notes/ic9700-dsp-commands.md; the QEMU peer is not a hardware oracle.
//!
//! - **Frames**, both ways: a length L, then L bytes: an opcode, its data,
//!   and 0xFF. 0xFF where a length is due is idle.
//! - **Full duplex.** Each byte main clocks out (SPDR, by DMA or one at a
//!   time) brings one of ours back: the next byte of what we have queued,
//!   or 0xFF.
//! - **The request line** (CPLD +0xa bit 1) rises when a frame is queued
//!   and falls after four receive clocks, before the frame is drained
//!   (notes/ic9700-fpga-regs.md). Main polls it and, with nothing of its own to
//!   send, clocks dummy 0xFFs to read the length, then the frame by DMA.
//! - **At reset** the DSP sends its status unprompted, once it is up
//!   (`03 00 01 ff` asks again later): op 0x00, eight bytes of the public
//!   version (documented as "1.10-000"), eight of its
//!   internal firmware version (E1.50's check compares its "3.62" prefix,
//!   version-table +0x2a), four of self-test flags. Main waits up to 2 s.
//! - **Remaining reply approximations.** The operating command still gets
//!   zero status, and DV packets still get immediate sequence echoes. The
//!   real DSP schedules feedback from processing state. Settings are received
//!   without processing; this stub does not implement the complete command set.
//!   The queue-room query tracks enable/cache state and reserves one empty
//!   ring slot, but there are no queue consumers or occupancy model yet.

use rza1::spi::SpiTarget;

const QUEUE: usize = 128;
// The existing QEMU model reported the physical slot count as free space.
// Equal producer/consumer indices mean empty, so one slot must stay unused.
const DV_QUEUE_SLOTS: u8 = 8;
/// Storage covers normal CPU requests. The larger DSP PCM request and full
/// parser resynchronization remain unmodelled; see the command audit.
const FRAME_MAX: usize = 0x30;
// Functional control scheduling: ISR reception, parsing, dispatch/reply and
// sleep can straddle main-loop rendezvous (DSP 0x968e/0x925f/0x84ad/0x18775).
// No sample clock exists here. Do not spin the active DV wait loop forever.
#[cfg(feature = "dsp-c5517")]
const CONTROL_TURNS: u8 = 4;
/// Cap on one boot burst (16.7M steps): a boot that never reaches its
/// rendezvous still returns to the ARM rather than hanging hv.
#[cfg(feature = "dsp-c5517")]
const BOOT_SLICES: u32 = 4096;

/// Whether `boot_burst`'s loop should feed the Pi's hardware watchdog for
/// the slice it just ran, given the C5517's retired-instruction count
/// before and after that slice. Deliberately not "always, since the loop
/// is still running": the burst's own cap (`BOOT_SLICES`) bounds *guest*
/// instructions, not host time, so if `peer.run` itself ever hung inside
/// hv's interpreter (a real bug, not the documented ~140 s boot), this
/// must say no and let the hardware watchdog's own ~15 s window reset the
/// board, the same as a hang anywhere else. A completed slice from
/// `Progress::Yield` always retires up to a full `SLICE` of steps (see
/// `c55x::peer::run_inner`: idle/boundary/reset/error all return before
/// `Yield` would), so in practice this is never false while the burst
/// loop is actually iterating - the function exists to make that
/// guarantee explicit and host-testable rather than assumed. No feature
/// gate: it is pure arithmetic, kept out of `dsp-c5517` so it builds and
/// is exercised by every `cargo test` run, not only one with that
/// feature enabled.
#[cfg_attr(not(test), allow(dead_code))] // exists to be host-testable, as the comment above says
fn should_feed_burst_watchdog(steps_before: u64, steps_after: u64) -> bool {
    steps_after != steps_before
}

#[cfg(test)]
mod burst_watchdog_feed_tests {
    use super::should_feed_burst_watchdog;

    #[test]
    fn feeds_only_when_the_slice_retired_an_instruction() {
        assert!(!should_feed_burst_watchdog(100, 100), "no progress: do not feed");
        assert!(should_feed_burst_watchdog(100, 101), "one step: feed");
        assert!(should_feed_burst_watchdog(100, 4196), "a full slice: feed");
    }

    #[test]
    fn a_counter_wraparound_still_reads_as_progress() {
        // u64 steps cannot realistically wrap in one boot, but the rule
        // should not quietly go the wrong way if it ever did.
        assert!(should_feed_burst_watchdog(u64::MAX, 0));
    }
}

/// Host diagnostic binding to an executing DSP, replacing frame replies.
#[cfg(feature = "dsp-peer-capture")]
#[derive(Clone, Copy)]
pub enum PeerEvent {
    Control(u8),
    Request,
    Transfer(u64, u8),
}

#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 2))]
pub struct DvDsp {
    /// A selected native peer never falls back to frame replies, including
    /// absent images and terminal faults. It cannot be snapshotted yet.
    #[cfg(feature = "dsp-c5517")]
    #[cfg_attr(feature = "snapshot", snapshot(binding))]
    native: Option<core::cell::RefCell<Result<c55x::peer::Peer<'static>, c55x::peer::Error>>>,
    #[cfg(feature = "dsp-c5517")]
    #[cfg_attr(feature = "snapshot", snapshot(binding))]
    native_clock: fn() -> u64,
    #[cfg(feature = "dsp-c5517")]
    #[cfg_attr(feature = "snapshot", snapshot(binding))]
    native_timing: core::cell::Cell<(u64, u64, u64)>,
    #[cfg(feature = "dsp-c5517")]
    #[cfg_attr(feature = "snapshot", snapshot(binding))]
    native_cost: core::cell::Cell<u64>,
    #[cfg(feature = "dsp-c5517")]
    #[cfg_attr(feature = "snapshot", snapshot(binding))]
    native_work: core::cell::Cell<u8>,
    #[cfg(feature = "dsp-peer-capture")]
    #[cfg_attr(feature = "snapshot", snapshot(binding))]
    pub peer: Option<fn(PeerEvent) -> u32>,
    /// Host-only observation of actual ARM-clocked bytes, including DMA.
    #[cfg(feature = "dsp-peer-capture")]
    #[cfg_attr(feature = "snapshot", snapshot(binding))]
    pub wire_observer: Option<fn(u64, u8, u8)>,
    /// Host-only observation of the executing C5517's own I2S0/I2S2
    /// control/rate/mask registers, sampled after every RSPI0 wire byte
    /// (c5517-usage-survey task): whether anything reconfigures either
    /// port outside DV/DD. Only meaningful with a native peer; args are
    /// (ns, i2s0_control, i2s0_rate, i2s0_mask, i2s2_control, i2s2_rate,
    /// i2s2_mask). No sample data or external clock is read or implied.
    #[cfg(all(feature = "dsp-c5517", feature = "dsp-peer-capture"))]
    #[cfg_attr(feature = "snapshot", snapshot(binding))]
    pub i2s_observer: Option<fn(u64, u16, u16, u16, u16, u16, u16)>,
    /// Bytes for main, in order.
    out: [u8; QUEUE],
    head: usize,
    len: usize,
    /// Main's frame being received: its length (0 = waiting for one) and
    /// the bytes so far.
    rx_len: usize,
    rx: [u8; FRAME_MAX],
    rx_n: usize,
    /// The complete internal version in the status, padded to 8.
    version: [u8; 8],
    /// Operating bytes persist across the shorter form of command 0x01.
    operating: [u8; 6],
    /// The DSP leaves this byte stale when both DV paths are disabled.
    queue_room: u8,
    /// Frames main sent, by opcode (for the report), and frames answered.
    pub frames_in: u32,
    pub answered: u32,
    pub last_op: u8,
    request_clocks: u8,
    reset: bool,
    power_down: bool,
}

impl DvDsp {
    /// Run beside ARM activity, including after a final wire byte or PD
    /// change. Give control work four completed main-loop turns; yielded
    /// slices retain their turn. Idle Board callbacks then do no DSP work.
    /// This is functional CPU scheduling, not an extra SPI clock or pin edge.
    #[cfg(feature = "dsp-c5517")]
    pub fn advance(&self) {
        if let Some(native) = &self.native {
            let start = (self.native_clock)();
            if let Ok(peer) = &mut *native.borrow_mut() {
                let left = self.native_work.get();
                if peer.booting() || left != 0 {
                    match peer.run(c55x::peer::SLICE) {
                        Ok(c55x::peer::Progress::Yield) => (),
                        Ok(_) => self.native_work.set(left.saturating_sub(1)),
                        Err(_) => self.native_work.set(0),
                    }
                }
            }
            self.native_elapsed(start);
        }
    }
    /// Run a released DSP's boot to its first main-loop rendezvous now,
    /// rather than one slice per Board service. On silicon the C5517 is up
    /// within milliseconds of nRESET and E1.50 gives it 2 s (0x202080b0)
    /// for the unprompted status; one slice per service gave it about
    /// 40,000 steps per guest second under QEMU (11 Dec: ~150 slices in
    /// 3 s, E1.50 gave up), where the boot needs about 3.5 million. The
    /// caller stops the guest clock around this: its cost is not native_cost,
    /// which hv only excludes after the trap, by when a later read in the
    /// same trap has already observed the late host time. Returns whether
    /// anything ran.
    ///
    /// `feed` is the caller's hook onto the Pi's *hardware* watchdog, which
    /// this loop blocks for however long the real boot takes (measured:
    /// ~140 s of host time) without hv ever returning to the `housekeeping`
    /// tick that normally re-arms it. hv's own wall-budget and crash-watch
    /// are excluded from this span by the caller already
    /// (`exclude_from_crash_watch` / `exclude_from_wall_budget`,
    /// `~/.config/ohs/hv-c5517-coemu.md`); the hardware timer has no such
    /// exclusion and its own ~15 s window always wins the race unless fed
    /// from here (`~/.config/ohs/hv-dv-real-dsp.md`, "Pi path"). `feed` is called
    /// once per slice, but **only** when `should_feed_burst_watchdog`
    /// below says the slice just retired - a genuine hang inside `peer.run`
    /// itself (hv/the interpreter stuck, not the DSP boot merely taking its
    /// documented real time) then never reaches the call at all, so the
    /// hardware watchdog's own ~15 s window still resets the board for a
    /// real hang here exactly as it would anywhere else. Returns whether
    /// anything ran.
    #[cfg(feature = "dsp-c5517")]
    pub fn boot_burst(&self, mut feed: impl FnMut()) -> bool {
        let Some(native) = &self.native else { return false };
        let Ok(peer) = &mut *native.borrow_mut() else { return false };
        if self.reset || !peer.booting() { return false; }
        let mut steps = peer.stats().steps;
        for _ in 0..BOOT_SLICES {
            match peer.run(c55x::peer::SLICE) {
                Ok(c55x::peer::Progress::Yield) if peer.booting() => {
                    let now = peer.stats().steps;
                    if should_feed_burst_watchdog(steps, now) {
                        feed();
                    }
                    steps = now;
                }
                _ => break,
            }
        }
        true
    }
    #[cfg(feature = "dsp-c5517")]
    pub fn bind_native_clock(&mut self, clock: fn() -> u64) { self.native_clock = clock; }
    /// Calls, total host ticks, largest callback. Host counter frequency is
    /// supplied by hv; it is never treated as the C5517 clock.
    #[cfg(feature = "dsp-c5517")]
    pub fn native_timing(&self) -> (u64, u64, u64) { self.native_timing.get() }
    #[cfg(feature = "dsp-c5517")]
    pub fn take_native_cost(&self) -> u64 { self.native_cost.replace(0) }
    #[cfg(feature = "dsp-c5517")]
    fn native_elapsed(&self, start: u64) {
        let elapsed = (self.native_clock)().saturating_sub(start);
        let (calls, total, max) = self.native_timing.get();
        self.native_timing.set((calls + 1, total.saturating_add(elapsed), max.max(elapsed)));
        self.native_cost.set(self.native_cost.get().saturating_add(elapsed));
    }
    /// Attach read-only private IC331 backing while reset is held. Board
    /// construction always selects this when dsp-c5517 is enabled.
    #[cfg(feature = "dsp-c5517")]
    pub fn firmware(&mut self, backing: &'static [u8]) {
        assert!(self.reset, "attach C5517 while reset is held");
        self.native = Some(core::cell::RefCell::new(c55x::peer::Peer::from_flash(backing)));
        self.native_work.set(0);
        self.head = 0;
        self.len = 0;
        self.request_clocks = 0;
    }
    #[cfg(feature = "dsp-c5517")]
    pub fn native_fault(&self) -> Option<c55x::peer::Error> {
        self.native.as_ref().and_then(|n| match &*n.borrow() {
            Ok(peer) => peer.fault(), Err(error) => Some(*error),
        })
    }
    #[cfg(feature = "dsp-c5517")]
    pub fn native_state(&self) -> Option<(c55x::peer::Stats, u32, bool)> {
        self.native.as_ref().and_then(|n| n.borrow().as_ref().ok()
            .map(|peer| (peer.stats(), peer.pc(), peer.is_idle())))
    }
    /// Report another internal version from now on (see `new`). Identity
    /// only: nothing the DSP does depends on it.
    pub fn set_version(&mut self, version: &str) {
        self.version = [0; 8];
        for (d, s) in self.version.iter_mut().zip(version.bytes()) {
            *d = s;
        }
    }
    /// `version`: the complete internal status version, including its suffix.
    pub fn new(version: &str) -> DvDsp {
        let mut v = [0u8; 8];
        for (d, s) in v.iter_mut().zip(version.bytes()) {
            *d = s;
        }
        let mut d = DvDsp {
            #[cfg(feature = "dsp-c5517")]
            native: None,
            #[cfg(feature = "dsp-c5517")]
            native_clock: || 0,
            #[cfg(feature = "dsp-c5517")]
            native_timing: core::cell::Cell::new((0, 0, 0)),
            #[cfg(feature = "dsp-c5517")]
            native_cost: core::cell::Cell::new(0),
            #[cfg(feature = "dsp-c5517")]
            native_work: core::cell::Cell::new(0),
            #[cfg(feature = "dsp-peer-capture")]
            peer: None,
            #[cfg(feature = "dsp-peer-capture")]
            wire_observer: None,
            #[cfg(all(feature = "dsp-c5517", feature = "dsp-peer-capture"))]
            i2s_observer: None,
            out: [0; QUEUE], head: 0, len: 0, rx_len: 0, rx: [0; FRAME_MAX], rx_n: 0, version: v, operating: [0; 6], queue_room: 0, frames_in: 0, answered: 0, last_op: 0, request_clocks: 0, reset: false, power_down: false };
        d.status();
        d
    }

    /// Notification of a newly queued frame, released by receive clocks.
    pub fn request(&self) -> bool {
        #[cfg(feature = "dsp-c5517")]
        if let Some(native) = &self.native {
            let start = (self.native_clock)();
            let result = match &mut *native.borrow_mut() {
                Ok(peer) => matches!(peer.run(c55x::peer::SLICE),
                    Ok(c55x::peer::Progress::Boundary | c55x::peer::Progress::Idle)) && peer.request(),
                Err(_) => false,
            };
            self.native_elapsed(start);
            return result;
        }
        #[cfg(feature = "dsp-peer-capture")]
        if let Some(peer) = self.peer { return peer(PeerEvent::Request) != 0; }
        self.request_clocks != 0
    }

    pub fn power_down(&self) -> bool { self.power_down }

    /// CS2 +0 has independent reset and power-down outputs. The frame stub
    /// retains PD as metadata; an executing peer drives GPIO16 and INT0.
    pub fn set_control(&mut self, control: u8) {
        #[cfg(feature = "dsp-c5517")]
        let changed = self.power_down != (control & crate::cpld::DSP_PD != 0)
            || self.reset != (control & crate::cpld::DSP_NRESET == 0);
        self.power_down = control & crate::cpld::DSP_PD != 0;
        #[cfg(feature = "dsp-c5517")]
        if let Some(native) = &mut self.native {
            let start = (self.native_clock)();
            self.reset = control & crate::cpld::DSP_NRESET == 0;
            if let Ok(peer) = native.get_mut() { let _ = peer.control(control); }
            if changed { self.native_work.set(if self.reset { 0 } else { CONTROL_TURNS }); }
            self.native_elapsed(start);
            return;
        }
        self.set_reset(control & crate::cpld::DSP_NRESET == 0);
        #[cfg(feature = "dsp-peer-capture")]
        if let Some(peer) = self.peer { peer(PeerEvent::Control(control)); }
    }

    /// CPLD +0 bit 5 is released by main at 0x2020c850 before waiting
    /// for the startup status. I: active-low reset, applied here to the
    /// frame-level peer only. No DSP core or startup duration is inferred.
    pub fn set_reset(&mut self, asserted: bool) {
        #[cfg(feature = "dsp-c5517")]
        if self.native.is_some() {
            self.set_control(if asserted { 0 } else { crate::cpld::DSP_NRESET }
                | if self.power_down { crate::cpld::DSP_PD } else { 0 });
            return;
        }
        if self.reset == asserted { return; }
        self.reset = asserted;
        if asserted {
            self.head = 0;
            self.len = 0;
            self.rx_len = 0;
            self.rx_n = 0;
            self.request_clocks = 0;
            self.operating.fill(0);
            self.queue_room = 0;
        } else {
            self.status();
        }
    }

    /// TEST ONLY (hv `test-dspreply`): queue one complete DSP-to-main frame
    /// (`L op data.. FF`) as if the DSP had produced it, raising the request
    /// line for it. Main reads one frame per request, so callers queue one at
    /// a time and let stock drain it. Refuses (returns false) anything that is
    /// not a well-formed frame of a reply opcode main's dispatcher 0x2020bf10
    /// accepts, so a script cannot feed a shape stock would resync on.
    pub fn inject(&mut self, frame: &[u8]) -> bool {
        const OPS: [u8; 7] = [0x02, 0x04, 0x06, 0x08, 0x09, 0x0c, 0x41];
        let ok = frame.len() >= 3 && frame.len() <= FRAME_MAX
            && frame[0] as usize == frame.len() - 1
            && frame[frame.len() - 1] == 0xff
            && OPS.contains(&frame[1])
            && self.len + frame.len() <= QUEUE;
        if ok { self.queue(frame); }
        ok
    }

    fn queue(&mut self, frame: &[u8]) {
        if self.len + frame.len() > QUEUE {
            return;
        }
        for &b in frame {
            self.out[(self.head + self.len) % QUEUE] = b;
            self.len += 1;
        }
        self.answered += 1;
        self.request_clocks = 4;
    }

    fn status(&mut self) {
        let mut f = [0u8; 23];
        f[0] = 0x16;
        f[1] = 0x00;
        // Our supplied firmware documentation records the public version.
        // This is a protocol identity field, not a vocoder implementation.
        // E1.32 carries internal 3.51, displayed as 1.06; 1.40+ carries
        // 3.62 / 1.10. Source: ic9700-releases.md, R/P (release/unit table).
        f[2..10].copy_from_slice(if self.version.starts_with(b"3.51") {
            b"1.06-000"
        } else {
            b"1.10-000"
        });
        f[10..18].copy_from_slice(&self.version);
        f[22] = 0xff;
        self.queue(&f);
    }

    fn frame(&mut self) {
        #[cfg(any(feature = "fpga-trace", feature = "tx-path"))]
        crate::control_trace::emit("dsp", &self.rx[..self.rx_n]);
        self.frames_in += 1;
        let (op, data) = (self.rx[0], &self.rx[1..self.rx_n]);
        self.last_op = op;
        // The real dispatcher compares (length, opcode), not opcode alone.
        // Length includes opcode and terminator. The short operating frame
        // omits the last cached byte; both forms reach the same handler.
        match (op, self.rx_n + 1) {
            (0x00, 0x03) => {
                self.operating.fill(0);
                self.queue_room = 0;
                self.status();
            }
            (0x01, n) if n == 0x08 || n == 0x08 - 1 => {
                self.operating[..data.len()].copy_from_slice(data);
                self.queue(&[0x04, 0x02, 0x00, 0x00, 0xff]);
            }
            (0x70 | 0x77, 0x10) => {
                let b0 = data[0];
                self.queue(&[0x03, op + 1, b0, 0xff]);
            }
            (0x72, 0x02) => {
                // words 0x41A8/0x41A9 come from the operating cache. Only
                // an enabled path refreshes word 0x3F66 in scheduler 0x8550.
                if self.operating[3] & 0x80 != 0 || self.operating[1] & 0x10 != 0 {
                    self.queue_room = DV_QUEUE_SLOTS - 1;
                }
                self.queue(&[0x03, 0x73, self.queue_room, 0xff]);
            }
            _ => {}
        }
    }

    fn take(&mut self, mosi: u8) {
        if self.rx_len == 0 {
            if mosi != 0xff && mosi != 0 && (mosi as usize) <= FRAME_MAX {
                self.rx_len = mosi as usize;
                self.rx_n = 0;
            }
            return;
        }
        self.rx[self.rx_n] = mosi;
        self.rx_n += 1;
        if self.rx_n == self.rx_len {
            self.rx_len = 0;
            // A frame whose last byte is not 0xFF is a bad one; main's own
            // check would reject it too.
            if self.rx_n >= 2 && self.rx[self.rx_n - 1] == 0xff {
                self.rx_n -= 1;
                self.frame();
            }
        }
    }
}

impl SpiTarget for DvDsp {
    fn select(&mut self, _: u64, _: u8) {}
    fn deselect(&mut self, _: u64) {}
    fn transfer(&mut self, _now: u64, mosi: u8) -> u8 {
        #[cfg(feature = "dsp-c5517")]
        if let Some(native) = &mut self.native {
            let start = (self.native_clock)();
            self.native_work.set(CONTROL_TURNS);
            let mut i2s: Option<((u16, u16, u16), (u16, u16, u16))> = None;
            let miso = match native.get_mut() {
                Ok(peer) => {
                    let out = peer.transfer(mosi).unwrap_or(0xff);
                    #[cfg(feature = "dsp-peer-capture")]
                    { i2s = Some((peer.i2s_state(0).unwrap_or((0, 0, 0)), peer.i2s_state(1).unwrap_or((0, 0, 0)))); }
                    out
                }
                Err(_) => 0xff,
            };
            self.native_elapsed(start);
            #[cfg(feature = "dsp-peer-capture")]
            if let Some(observer) = self.wire_observer { observer(_now, mosi, miso); }
            #[cfg(feature = "dsp-peer-capture")]
            if let (Some(observer), Some(((c0, r0, m0), (c2, r2, m2)))) = (self.i2s_observer, i2s) {
                observer(_now, c0, r0, m0, c2, r2, m2);
            }
            return miso;
        }
        #[cfg(feature = "dsp-peer-capture")]
        if let Some(peer) = self.peer {
            let miso = peer(PeerEvent::Transfer(_now, mosi)) as u8;
            if let Some(observer) = self.wire_observer { observer(_now, mosi, miso); }
            return miso;
        }
        if self.reset { return 0xff; }
        self.request_clocks = self.request_clocks.saturating_sub(1);
        let miso = if self.len > 0 {
            let b = self.out[self.head];
            self.head = (self.head + 1) % QUEUE;
            self.len -= 1;
            b
        } else {
            0xff
        };
        self.take(mosi);
        #[cfg(feature = "dsp-peer-capture")]
        if let Some(observer) = self.wire_observer {
            observer(_now, mosi, miso);
        }
        miso
    }
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;
    use std::vec::Vec;

    fn xfer(d: &mut DvDsp, mosi: &[u8]) -> Vec<u8> {
        mosi.iter().map(|&b| d.transfer(0, b)).collect()
    }

    /// QEMU's boot transactions, with the corrected DSP identity fields.
    #[test]
    fn the_boot_exchanges_as_qemu_had_them() {
        let mut d = DvDsp::new("3.62");
        assert!(d.request(), "the status waits at reset");
        // Byte mode: one dummy for the length, then the frame by DMA.
        assert_eq!(xfer(&mut d, &[0xff]), [0x16]);
        let mut want = std::vec![0u8; 22];
        want[1..9].copy_from_slice(b"1.10-000");
        want[9..13].copy_from_slice(b"3.62");
        want[21] = 0xff;
        assert_eq!(xfer(&mut d, &[0xff; 22]), want);
        assert!(!d.request());
        // 3.835 s: the operating bits; nothing comes back during it.
        let op01 = [0x08, 0x01, 0x10, 0x00, 0x00, 0x0c, 0x00, 0x01, 0xff];
        assert_eq!(xfer(&mut d, &op01), [0xff; 9]);
        assert!(d.request(), "the answer waits");
        // 3.837 s: main sends 0x30 and hears the answer in the same exchange.
        let op30 = [0x12, 0x30, 0x60, 0, 0, 0, 0x2a, 0xf8, 0, 0x0a, 0, 0x50, 0, 0x50, 0, 0, 0, 0x01, 0xff];
        let got = xfer(&mut d, &op30);
        assert_eq!(&got[..5], &[0x04, 0x02, 0x00, 0x00, 0xff]);
        assert!(got[5..].iter().all(|&b| b == 0xff));
        let op31 = [0x0c, 0x31, 0x02, 0x78, 0x00, 0x01, 0x00, 0x03, 0x00, 0x05, 0x00, 0x02, 0xff];
        assert_eq!(xfer(&mut d, &op31), [0xff; 13]);
        assert!(!d.request());
        assert_eq!(d.frames_in, 3);
    }

    #[test]
    fn injected_reply_is_read_like_a_real_one_and_bad_shapes_are_refused() {
        let mut d = DvDsp::new("3.62-000");
        xfer(&mut d, &[0xff; 23]); // the power-up status stock reads first
        assert!(!d.inject(&[0x05, 0x09, 0x01, 0x23, 0xff]), "length byte must count op..FF");
        assert!(!d.inject(&[0x04, 0x71, 0x00, 0x00, 0xff]), "a TX ack is not a receive report");
        assert!(!d.inject(&[0x04, 0x09, 0x01, 0x23, 0x00]), "missing terminator");
        assert!(d.inject(&[0x04, 0x06, 0x17, 0x00, 0xff]));
        assert!(d.request());
        assert_eq!(xfer(&mut d, &[0xff; 5]), [0x04, 0x06, 0x17, 0x00, 0xff]);
    }

    #[test]
    fn status_on_request_and_dv_frames_acked() {
        let mut d = DvDsp::new("3.62");
        xfer(&mut d, &[0xff; 23]);
        xfer(&mut d, &[0x03, 0x00, 0x01, 0xff]);
        assert_eq!(xfer(&mut d, &[0xff])[0], 0x16);
        xfer(&mut d, &[0xff; 22]);
        let mut f = std::vec![0x10, 0x70, 0x5a];
        f.extend([0u8; 13]);
        f.push(0xff);
        xfer(&mut d, &f);
        assert_eq!(xfer(&mut d, &[0xff; 4]), [0x03, 0x71, 0x5a, 0xff]);
    }

    #[test]
    fn both_version_fields_survive_initial_and_requested_status() {
        let mut d = DvDsp::new("test-tag");
        let initial = xfer(&mut d, &[0xff; 23]);
        assert_eq!(&initial[2..10], b"1.10-000");
        assert_eq!(&initial[10..18], b"test-tag");
        assert_eq!(&initial[18..22], &[0; 4]);
        assert!(!d.request());
        xfer(&mut d, &[0x03, 0x00, 0x5a, 0xff]);
        assert!(d.request());
        assert_eq!(xfer(&mut d, &[0xff; 23]), initial);
        assert!(!d.request());
    }

    #[test]
    fn opcode_alone_and_a_lone_terminator_cannot_produce_a_reply() {
        let mut d = DvDsp::new("test-tag");
        xfer(&mut d, &[0xff; 23]);
        // A complete status request primes the receive buffer with opcode 0.
        xfer(&mut d, &[0x03, 0x00, 0x5a, 0xff]);
        xfer(&mut d, &[0xff; 23]);
        let answered = d.answered;
        xfer(&mut d, &[0x01, 0xff]);
        assert!(!d.request(), "must not redispatch the previous opcode");
        for op in [0x00, 0x01, 0x70, 0x77] {
            xfer(&mut d, &[0x02, op, 0xff]);
            assert!(!d.request(), "short request for {op:#x}");
        }
        xfer(&mut d, &[0x03, 0x72, 0x5a, 0xff]);
        assert!(!d.request(), "queue query has no payload");
        assert_eq!(d.answered, answered);
        xfer(&mut d, &[0x03, 0x00, 0x5a, 0xff]);
        assert!(d.request(), "a subsequent valid frame still works");
    }

    #[test]
    fn short_operating_frame_preserves_the_omitted_cached_byte() {
        let mut d = DvDsp::new("test-tag");
        xfer(&mut d, &[0xff; 23]);
        // Invented operating data, deliberately different in every field.
        xfer(&mut d, &[0x08, 0x01, 1, 2, 3, 4, 5, 6, 0xff]);
        xfer(&mut d, &[0xff; 5]);
        xfer(&mut d, &[0x08 - 1, 0x01, 9, 8, 7, 6, 5, 0xff]);
        assert_eq!(d.operating, [9, 8, 7, 6, 5, 6]);
        assert!(d.request());
    }
}

#[cfg(all(test, feature = "dsp-peer-capture"))]
mod executing_peer_tests {
    extern crate std;
    use super::*;
    std::thread_local! {
        static CONTROL: std::cell::Cell<u8> = const { std::cell::Cell::new(0) };
    }
    fn peer(event: PeerEvent) -> u32 {
        match event {
            PeerEvent::Control(v) => { CONTROL.with(|c| c.set(v)); 0 }
            PeerEvent::Request => 0,
            PeerEvent::Transfer(_, byte) => u32::from(!byte),
        }
    }
    #[test]
    fn executing_peer_replaces_stub_request_and_wire_but_receives_both_pins() {
        let mut d = DvDsp::new("");
        assert!(d.request());
        d.peer = Some(peer);
        d.set_control(crate::cpld::DSP_NRESET | crate::cpld::DSP_PD);
        assert_eq!(CONTROL.with(|c| c.get()), 0x28);
        assert!(!d.request(), "stub status must not leak into executing peer");
        assert_eq!(d.transfer(17, 0xa5), 0x5a);
        d.set_control(crate::cpld::DSP_NRESET);
        assert_eq!(CONTROL.with(|c| c.get()), 0x20);
        assert!(!d.power_down());
    }
}
