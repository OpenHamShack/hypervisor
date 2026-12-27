//! The IC-9700's front unit (IC501, an RL78 on the display board) at the
//! far end of SCIF4, as a byte stream: what the main CPU transmits goes in
//! through `cpu_write`, what the unit sends comes out of `take_byte`.
//! `Board::pins` also connects P5_6/FRES (SM10-1/4/17) to `set_reset`:
//! the sub CPU's reset is a different net, P5_10/SCRES (notes/ic9700-
//! subreset.md's correction; see board.rs and subcpu.rs).
//!
//! Register-level model, checked against bounded execution of E1.50's
//! RL78/G14 image (notes/ic9700-front-mcu.md). The wire uses
//! FE <offset> <data> FD; FD-FF go as FF 0D-0F, and a register
//! file the unit writes into main's copy by offset:
//!
//! ```text
//! 07-0c  version, ASCII "200000" (2.00-000: main's power-up check)
//! 0d-11  key bits, 1 = held
//! 14-15  touch X, 16-17 touch Y: BE16 pixels, 9999 = not touching
//! 18-19  MAIN DIAL, a BE16 counter (12 counts a detent)
//! 1b     MULTI, a u8 counter
//! 1c/1d  AF and RF/SQL of the MAIN band; 1e/1f the SUB band's (0..255)
//! ```
//!
//! Main's F0 gets F1 and a full 32-register snapshot (front PCs 38eb,
//! 3ac2, 3adc). Touch reports include status at 13 and XY at 14..17.
//! A stationary held touch is silent; main consumes its retained level.
//! Host controls supply calibrated pixels and counters, bypassing the
//! electrical scanner. This is not a cycle-accurate MCU or update loader.
//!
//! Host frames are paced at least 1 ms apart. A key byte or touch stays reported for
//! at least 100 ms of guest time (main's key scanner visits one of the five key bytes per pass of
//! its main loop, about 8 ms), and big turns spread: the dial by at most
//! 200 counts per 100 ms (a frame of more than about 240 is lost to main's
//! byte-wide carry), MULTI by one count per 100 ms (in a list main moves
//! one row per move whatever its size).

use core::fmt::Write;
use parts::fpctl::{Error, Reply, parse_hex, parse_i32, parse_u32, parse_level};

/// Frames go out at least this far apart (icom-emu FRONTPANEL_ACK_DELAY_NS).
pub const FRAME_GAP_NS: u64 = 1_000_000;
/// A key byte or the touch tag stays reported at least this long
/// (FP_MIN_REPORT_NS): about the shortest finger tap, a few UI passes.
/// Measured taps on the radio lasted 150-350 ms, but that is a finger, not
/// a rule of the unit, which sends a key state only when it changes.
pub const MIN_REPORT_NS: u64 = 100_000_000;
/// Encoder turns are spread over windows this long (FP_TURN_GAP_NS).
pub const TURN_GAP_NS: u64 = 100_000_000;

const QUEUE: usize = 16;
const HOLD_SLOTS: usize = 8;
/// The firmware accepts up to 33 bytes after FE: the offset and 32 data.
const FRAME_MAX: usize = 33;

pub const OFF_VERSION: usize = 0x07;
pub const OFF_KEYS: usize = 0x0d;
pub const OFF_TOUCH: usize = 0x14;
pub const OFF_DIAL: usize = 0x18;
pub const OFF_MULTI: usize = 0x1b;
pub const OFF_AF_MAIN: usize = 0x1c;
pub const OFF_RF_SQL_MAIN: usize = 0x1d;
pub const OFF_AF_SUB: usize = 0x1e;
pub const OFF_RF_SQL_SUB: usize = 0x1f;
/// Touch X and Y while no finger is down.
pub const NO_TOUCH: u16 = 9999;
const OFF_KEYS_END: usize = 0x11;

const IDENTIFY: u8 = 0xf0;
const ACK_IDENTIFY: u8 = 0xf1;
const OFF_TOUCH_STATUS: usize = 0x13;
// Front 3f23: TPS0=5, TMR00=0, TDR00=1999 at nominal fCLK=32 MHz.
// 3f60 increments secondary counters every other TM00 interrupt.
const TIMER_TICK_NS: u64 = 2_000_000;
const STARTUP_SAMPLE_NS: u64 = 18 * TIMER_TICK_NS; // 3dda..3dea
const IDENTIFY_RETRY_NS: u64 = 5 * TIMER_TICK_NS; // 3acc
const IDENTIFY_TIMEOUT_NS: u64 = 75 * 2 * TIMER_TICK_NS; // 3cae

/// The unit's version, as main reads it from registers 07-0c.
#[derive(Clone, Copy, Debug)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Config {
    /// "200000" (2.00-000) in every official release's header.
    pub version: [u8; 6],
}

impl Default for Config {
    fn default() -> Self {
        Config { version: *b"200000" }
    }
}

/// The register file as main initialises its copy (main @0x2007bff4,
/// front_cpu.py's IDLE): version text spaces, no key, no touch, counters 0,
/// the pots at 01/80 (AF minimum; RF/SQL at the RF-gain/squelch boundary).
const IDLE: [u8; 32] = {
    let mut f = [0u8; 32];
    let mut i = 1;
    while i < 13 {
        f[i] = 0x20;
        i += 1;
    }
    f[0x14] = 0x27;
    f[0x15] = 0x0f;
    f[0x16] = 0x27;
    f[0x17] = 0x0f;
    f[0x1c] = 0x01;
    f[0x1d] = 0x80;
    f[0x1e] = 0x01;
    f[0x1f] = 0x80;
    f
};

#[derive(Clone, Copy)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
struct Hold {
    off: usize,
    bit: u8,
    due_ns: u64,
}

#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 5))]
pub struct FrontPanel {
    cfg: Config,
    fp: [u8; 32],
    /// The identify has been answered with the version.
    booted: bool,
    /// Main P5.6 / FRES drives DISPLAY IC501's active-low RESET input.
    reset_asserted: bool,
    identify_due_ns: Option<u64>,
    identify_until_ns: Option<u64>,

    queue: [[u8; FRAME_MAX]; QUEUE],
    qlen: [u8; QUEUE],
    head: usize,
    count: usize,
    /// When the head frame may start, while frames wait and none is on the
    /// wire.
    ready_ns: Option<u64>,
    /// The frame on the wire, escaped, and how much of it has been taken.
    wire: [u8; 2 + 2 * FRAME_MAX],
    wire_len: usize,
    wire_pos: usize,
    /// When each key byte and the touch tag last went out.
    reported_ns: [Option<u64>; 0x20],

    /// The main CPU's frame being received: None = waiting for FE, Some(0)
    /// = the type byte is next.
    rx_pos: Option<usize>,
    rx_type: u8,
    rx_data: [u8; 32],
    rx_escape: bool,
    /// Number of accepted raw corners in the current service sequence.
    calibration_point: u8,
    calibration_samples: [u16; 8],
    /// Committed coordinate section of front data flash. Some represents
    /// a valid tag; its proprietary tag bytes are never built into hv.
    /// Kept across FRES/reset and included in the existing snapshot format.
    saved_calibration: Option<[u8; 16]>,
    /// The CPU's control bytes (its frames with type < 0x20).
    ctl: [u8; 32],

    holds: [Option<Hold>; HOLD_SLOTS],
    turn_left: [i32; 0x20],
    turn_sent: [i32; 0x20],
    turn_window_ns: Option<u64>,
    turn_due_ns: Option<u64>,

    /// Frames lost to a full queue.
    pub dropped_frames: u32,
}

impl FrontPanel {
    pub fn new(cfg: Config) -> FrontPanel {
        let mut f = FrontPanel {
            cfg,
            fp: [0; 32],
            booted: false,
            reset_asserted: false,
            identify_due_ns: None,
            identify_until_ns: None,
            queue: [[0; FRAME_MAX]; QUEUE],
            qlen: [0; QUEUE],
            head: 0,
            count: 0,
            ready_ns: None,
            wire: [0; 2 + 2 * FRAME_MAX],
            wire_len: 0,
            wire_pos: 0,
            reported_ns: [None; 0x20],
            rx_pos: None,
            rx_type: 0,
            rx_data: [0; 32],
            rx_escape: false,
            calibration_point: 0,
            calibration_samples: [0; 8],
            saved_calibration: None,
            ctl: [0; 32],
            holds: [None; HOLD_SLOTS],
            turn_left: [0; 0x20],
            turn_sent: [0; 0x20],
            turn_window_ns: None,
            turn_due_ns: None,
            dropped_frames: 0,
        };
        f.reset();
        f
    }

    /// Power-on state: the report from `Config`, nothing queued or held.
    pub fn reset(&mut self) {
        self.reset_at(0);
    }

    fn reset_at(&mut self, now_ns: u64) {
        self.fp = IDLE;
        self.fp[OFF_VERSION..OFF_VERSION + 6].copy_from_slice(&self.cfg.version);
        // Boot-code version, independent of the application version at 07.
        self.fp[1..7].copy_from_slice(b"100000");
        self.booted = false;
        self.reset_asserted = false;
        self.identify_due_ns = Some(now_ns + STARTUP_SAMPLE_NS);
        self.identify_until_ns = Some(now_ns + STARTUP_SAMPLE_NS + IDENTIFY_TIMEOUT_NS);
        self.head = 0;
        self.count = 0;
        self.ready_ns = None;
        self.wire_len = 0;
        self.wire_pos = 0;
        self.reported_ns = [None; 0x20];
        self.rx_pos = None;
        self.rx_type = 0;
        self.rx_escape = false;
        self.calibration_point = 0;
        self.calibration_samples = [0; 8];
        self.ctl = [0; 32];
        // Control defaults and consumers: front 29ee, 3cd3, 2d9b.
        self.ctl[4..12].copy_from_slice(&[0x67, 0x80, 0x90, 0xa7, 0xaf, 0xc3, 0xca, 0xdc]);
        self.ctl[12..16].copy_from_slice(&[0x86, 0xaa, 0x20, 8]);
        self.holds = [None; HOLD_SLOTS];
        self.turn_left = [0; 0x20];
        self.turn_sent = [0; 0x20];
        self.turn_window_ns = None;
        self.turn_due_ns = None;
    }

    /// P5_6/FRES (SM MAIN sheet 1, DISPLAY sheet 17; J9301/6), not the sub
    /// CPU's reset (that is P5_10/SCRES): assertion discards the
    /// MCU's volatile protocol/input state; no UART work runs while low.
    pub fn set_reset(&mut self, now_ns: u64, asserted: bool) {
        if asserted != self.reset_asserted {
            self.reset_at(now_ns);
            self.reset_asserted = asserted;
        }
    }

    // ---- the wire ------------------------------------------------------

    /// A byte the main CPU transmitted on SCIF4.
    ///
    /// Front RX ISR 39b9: FD..FF escaping, at most a type plus 16 data
    /// bytes; invalid escapes/overflow discard the whole frame. Register
    /// writes crossing the 16-byte file are rejected atomically (38eb).
    pub fn cpu_write(&mut self, now_ns: u64, byte: u8) {
        if self.reset_asserted { return; }
        if byte == 0xfe {
            self.rx_pos = Some(0);
            self.rx_escape = false;
            return;
        }
        let Some(pos) = self.rx_pos else { return };
        if byte == 0xfd {
            self.rx_pos = None;
            if pos == 0 || self.rx_escape { return; }
            let t = self.rx_type as usize;
            let n = pos - 1;
            if t < 16 && n > 0 && t + n <= 16 {
                let old_mode = self.ctl[0];
                self.ctl[t..t + n].copy_from_slice(&self.rx_data[..n]);
                if self.ctl[0] != old_mode { self.mode_changed(now_ns); }
            }
            if self.rx_type == IDENTIFY {
                self.stop_identify();
                self.queue_frame(now_ns, ACK_IDENTIFY as usize, 0);
                self.queue_frame(now_ns, 0, 32);
                self.booted = true;
            } else if self.rx_type == ACK_IDENTIFY {
                let pending = self.identify_until_ns.is_some();
                self.stop_identify();
                if pending { self.queue_frame(now_ns, 0, 32); }
                self.booted = true;
            }
            return;
        }
        if byte == 0xff {
            if self.rx_escape { self.rx_pos = None; }
            else { self.rx_escape = true; }
            return;
        }
        if pos == 17 {
            self.rx_pos = None;
            return;
        }
        let decoded = if self.rx_escape {
            if !(0x0d..=0x0f).contains(&byte) {
                self.rx_pos = None;
                return;
            }
            self.rx_escape = false;
            byte + 0xf0
        } else { byte };
        if pos == 0 { self.rx_type = decoded; }
        else { self.rx_data[pos - 1] = decoded; }
        self.rx_pos = Some(pos + 1);
    }

    /// 38eb clears identify-pending for either F0 or F1. An unsent retry
    /// must not follow the acknowledgement or survive the timeout.
    fn stop_identify(&mut self) {
        self.identify_due_ns = None;
        self.identify_until_ns = None;
        let mut keep = 0;
        for i in 0..self.count {
            let from = (self.head + i) % QUEUE;
            if self.queue[from][0] == IDENTIFY { continue; }
            let to = (self.head + keep) % QUEUE;
            self.queue[to] = self.queue[from];
            self.qlen[to] = self.qlen[from];
            keep += 1;
        }
        self.count = keep;
        if keep == 0 { self.ready_ns = None; }
    }

    /// Front mode/status paths 44dc, 449d and 4959. Host input remains
    /// calibrated pixels in normal use; raw service samples use touch_raw.
    fn mode_changed(&mut self, now_ns: u64) {
        let mode = self.ctl[0];
        self.fp[OFF_TOUCH_STATUS] = mode;
        self.fp[OFF_TOUCH..OFF_TOUCH + 4].copy_from_slice(&[0x27, 0x0f, 0x27, 0x0f]);
        self.queue_frame(now_ns, OFF_TOUCH_STATUS, 5);
        if mode == 1 {
            self.calibration_point = 0;
            self.calibration_samples = [0; 8];
            self.fp[0] = 1;
        } else if self.fp[0] == 1 {
            self.fp[0] = 0;
        } else { return; }
        self.fp[0x10] &= 0x1f;
        self.queue_frame(now_ns, 0, 1);
        self.queue_frame(now_ns, 0x10, 1);
    }

    /// Whether `take_byte` has a byte for the CPU at `now_ns`.
    pub fn has_byte(&self, now_ns: u64) -> bool {
        if self.reset_asserted { return false; }
        self.wire_pos < self.wire_len || self.head_startable(now_ns).is_ok()
    }

    /// The next byte for SCIF4's receiver, if one is due. The caller takes
    /// one byte per byte time of the line (the SCIF's pacing); this model
    /// paces only between frames.
    pub fn take_byte(&mut self, now_ns: u64) -> Option<u8> {
        if self.reset_asserted { return None; }
        if self.wire_pos == self.wire_len {
            match self.head_startable(now_ns) {
                Ok(()) => self.start_frame(now_ns),
                Err(Some(later)) => {
                    self.ready_ns = Some(later);
                    return None;
                }
                Err(None) => return None,
            }
        }
        let b = self.wire[self.wire_pos];
        self.wire_pos += 1;
        if self.wire_pos == self.wire_len {
            self.ready_ns = (self.count > 0).then_some(now_ns + FRAME_GAP_NS);
        }
        Some(b)
    }

    /// Ok if the head frame may go now; Err(Some(t)) if it must wait until
    /// t, Err(None) if nothing waits.
    fn head_startable(&self, now_ns: u64) -> Result<(), Option<u64>> {
        let Some(ready) = self.ready_ns else { return Err(None) };
        if self.count == 0 {
            return Err(None);
        }
        if now_ns < ready {
            return Err(Some(ready));
        }
        let off = self.queue[self.head][0] as usize;
        if Self::paced(off)
            && let Some(t) = self.reported_ns[off]
            && now_ns < t + MIN_REPORT_NS {
            return Err(Some(t + MIN_REPORT_NS));
        }
        Ok(())
    }

    /// Key bytes and the touch: each value must last long enough for main
    /// to see it.
    fn paced(off: usize) -> bool {
        (OFF_KEYS..=OFF_KEYS_END).contains(&off) || off == OFF_TOUCH_STATUS
    }

    fn start_frame(&mut self, now_ns: u64) {
        let f = self.queue[self.head];
        let len = self.qlen[self.head] as usize;
        self.head = (self.head + 1) % QUEUE;
        self.count -= 1;
        let off = f[0] as usize;
        if Self::paced(off) {
            self.reported_ns[off] = Some(now_ns);
        }
        let mut n = 0;
        self.wire[n] = 0xfe;
        n += 1;
        for &b in &f[..len] {
            // FD..FF only: E1.50 decodes FB and FC sent raw, but not FF 0B
            // or FF 0C (its AF level stayed put under QEMU, 3 December).
            if b >= 0xfd {
                self.wire[n] = 0xff;
                self.wire[n + 1] = b.wrapping_add(0x10);
                n += 2;
            } else {
                self.wire[n] = b;
                n += 1;
            }
        }
        self.wire[n] = 0xfd;
        self.wire_len = n + 1;
        self.wire_pos = 0;
        self.ready_ns = None;
    }

    /// Queue `[off][fp[off..off+n]]` as the report is now, or a command
    /// without payload when off >= 32. Touch, dial, knob and pot frames carry
    /// absolute values, so one still waiting at the queue's tail for the
    /// same offset and length is replaced instead of queued again: drags and
    /// fast spins coalesce. Only the tail, so a touch and its release (5
    /// and 1 bytes) never merge or reorder - replacing any waiting frame
    /// lost taps in icom-emu whenever the firmware fell behind. Key frames
    /// always queue, so a press and its release both arrive.
    fn queue_frame(&mut self, now_ns: u64, off: usize, n: usize) {
        // 3c65 gives identify-pending exclusive priority over reports.
        // Startup samples still update fp, ready for the eventual full file.
        if off < 32 && self.identify_until_ns.is_some() { return; }
        let mut f = [0u8; FRAME_MAX];
        f[0] = off as u8;
        let mut len = 1;
        if off < 32 {
            let n = n.min(32 - off);
            f[1..1 + n].copy_from_slice(&self.fp[off..off + n]);
            len += n;
        }
        if (OFF_TOUCH_STATUS..0x20).contains(&off) && self.count > 0 {
            let k = (self.head + self.count - 1) % QUEUE;
            let touch_edge = off == OFF_TOUCH_STATUS
                && (self.queue[k][2..4] == NO_TOUCH.to_be_bytes())
                    != (f[2..4] == NO_TOUCH.to_be_bytes());
            if self.queue[k][0] as usize == off && self.qlen[k] as usize == len && !touch_edge {
                self.queue[k] = f;
                return;
            }
        }
        if self.count == QUEUE {
            self.dropped_frames += 1;
            return;
        }
        let k = (self.head + self.count) % QUEUE;
        self.queue[k] = f;
        self.qlen[k] = len as u8;
        self.count += 1;
        if self.ready_ns.is_none() && self.wire_pos == self.wire_len {
            self.ready_ns = Some(now_ns + FRAME_GAP_NS);
        }
    }

    // ---- time ----------------------------------------------------------

    /// Run what is due at `now_ns`: held keys' releases and encoder turns
    /// still owed.
    pub fn step(&mut self, now_ns: u64) {
        if self.reset_asserted { return; }
        if self.identify_until_ns.is_some_and(|t| now_ns >= t) {
            self.stop_identify();
            self.queue_frame(now_ns, 0, 32);
        } else if self.identify_due_ns.is_some_and(|t| now_ns >= t) {
            // A stalled UART retains one pending retry, rather than
            // building an unbounded burst of expired timer events.
            if !(0..self.count).any(|i| self.queue[(self.head + i) % QUEUE][0] == IDENTIFY) {
                self.queue_frame(now_ns, IDENTIFY as usize, 0);
            }
            self.identify_due_ns = Some(now_ns + IDENTIFY_RETRY_NS);
        }
        for i in 0..HOLD_SLOTS {
            if let Some(h) = self.holds[i]
                && h.due_ns <= now_ns {
                self.holds[i] = None;
                self.fp[h.off] &= !(1 << h.bit);
                self.queue_frame(now_ns, h.off, 1);
            }
        }
        if self.turn_due_ns.is_some_and(|t| t <= now_ns) {
            self.turn_due_ns = None;
            self.turn_step(now_ns);
        }
    }

    /// When `step` or `take_byte` next has something to do although
    /// nothing has called in: a hold's end, a turn window, or the next
    /// frame becoming due (the glue raises the receiver's interest then).
    pub fn next_event_ns(&self) -> Option<u64> {
        if self.reset_asserted { return None; }
        // The head frame waits on its ready time or on its offset's minimum
        // report time, whichever is later.
        let frame = if self.wire_pos == self.wire_len && self.count > 0 {
            let off = self.queue[self.head][0] as usize;
            let rep = if Self::paced(off) {
                self.reported_ns[off].map_or(0, |t| t + MIN_REPORT_NS)
            } else {
                0
            };
            self.ready_ns.map(|r| r.max(rep))
        } else {
            None
        };
        [frame, self.identify_due_ns, self.identify_until_ns, self.turn_due_ns,
         self.holds.iter().flatten().map(|h| h.due_ns).min()]
            .into_iter()
            .flatten()
            .min()
    }

    // ---- named controls ----------------------------------------------

    /// A key, by its report byte and bit. The report carries levels, so down
    /// and up are just the bit.
    /// A timed release still pending for this bit is dropped: the latest
    /// command for a key wins.
    pub fn key(&mut self, now_ns: u64, off: usize, bit: u8, down: bool) {
        self.drop_holds(off, 1 << bit);
        let previous = self.fp[off];
        if down {
            self.fp[off] |= 1 << bit;
        } else {
            self.fp[off] &= !(1 << bit);
        }
        if self.fp[off] != previous { self.queue_frame(now_ns, off, 1); }
    }

    /// Finger down or moved at LCD pixel (x, y), clamped to 480x272; None
    /// lifts it (X and Y 9999). Main acts on the press, not the release.
    pub fn touch(&mut self, now_ns: u64, at: Option<(i32, i32)>) {
        if self.ctl[0] == 1 {
            // A virtual resistive panel: invert screen coordinates into
            // a synthetic 12-bit ADC range for the stock calibration UI.
            let raw = at.map(|(x, y)| (
                ((479 - x.clamp(0, 479)) * 4095 / 479) as u16,
                ((271 - y.clamp(0, 271)) * 4095 / 271) as u16,
            ));
            self.touch_raw(now_ns, raw);
            return;
        }
        let (x, y) = match at {
            Some((x, y)) => (x.clamp(0, 479) as u16, y.clamp(0, 271) as u16),
            None => (NO_TOUCH, NO_TOUCH),
        };
        let previous = self.fp;
        self.fp[0x14..0x16].copy_from_slice(&x.to_be_bytes());
        self.fp[0x16..0x18].copy_from_slice(&y.to_be_bytes());
        if self.fp != previous { self.queue_frame(now_ns, OFF_TOUCH_STATUS, 5); }
    }

    /// UC6528 raw-coordinate injection in service mode. Acceptance windows,
    /// progress and committed BE16 samples follow 48c5/47f5/4959. Flash
    /// controller timing/failure and the ADC itself are not emulated.
    pub fn touch_raw(&mut self, now_ns: u64, at: Option<(u16, u16)>) {
        if self.ctl[0] != 1 { return; }
        let (x, y) = at.unwrap_or((NO_TOUCH, NO_TOUCH));
        let previous = self.fp;
        self.fp[OFF_TOUCH..OFF_TOUCH + 2].copy_from_slice(&x.to_be_bytes());
        self.fp[OFF_TOUCH + 2..OFF_TOUCH + 4].copy_from_slice(&y.to_be_bytes());
        if self.fp != previous { self.queue_frame(now_ns, OFF_TOUCH_STATUS, 5); }
        let point = self.calibration_point;
        if point >= 4 { return; }
        let x_ok = if point & 1 == 0 { (3449..=4095).contains(&x) }
            else { x <= 697 };
        let y_ok = if point < 2 { (3053..=4095).contains(&y) }
            else { y <= 917 };
        if x_ok && y_ok {
            let index = point as usize * 2;
            self.calibration_samples[index..index + 2].copy_from_slice(&[x, y]);
            self.calibration_point += 1;
            let done = self.calibration_point == 4;
            if done {
                let mut record = [0; 16];
                for (word, bytes) in self.calibration_samples.iter().zip(record.chunks_exact_mut(2)) {
                    bytes.copy_from_slice(&word.to_be_bytes());
                }
                self.saved_calibration = Some(record);
            }
            self.fp[0x10] = (self.fp[0x10] & 0x1f)
                | (self.calibration_point.min(3) << 6) | if done { 0x20 } else { 0 };
            self.queue_frame(now_ns, 0x10, 1);
        }
    }

    /// Export only the saved coordinate section (TL, TR, BL, BR; BE16 X/Y).
    /// This semantic NVM record survives FRES and snapshots. Pixel injection
    /// still supplies calibrated screen coordinates directly.
    pub fn calibration_record(&self) -> Option<[u8; 16]> {
        self.saved_calibration
    }

    /// Restore a semantic record supplied by the host. None is erased or
    /// invalid-tag storage. Reject invalid quadrants as front 4999..4aa5
    /// does; fallback means no saved record, not invented ROM coefficients.
    /// This is not an importer for a physical 4 KiB data-flash dump.
    pub fn restore_calibration_record(&mut self, record: Option<[u8; 16]>) -> bool {
        let valid = record.is_none_or(|r| {
            r.chunks_exact(2).enumerate().all(|(i, bytes)| {
                let word = u16::from_be_bytes([bytes[0], bytes[1]]);
                if matches!(i, 0 | 1 | 3 | 4) { (0x800..=0xfff).contains(&word) }
                else { word < 0x800 }
            })
        });
        self.saved_calibration = if valid { record } else { None };
        valid
    }

    pub fn pot(&mut self, now_ns: u64, off: usize, value: u8) {
        if self.fp[off] != value {
            self.fp[off] = value;
            self.queue_frame(now_ns, off, 1);
        }
    }

    /// Step a knob at once: the dial's BE16 counter, a u8 counter, or a pot
    /// (clamped). For input that is already one detent at a time (a
    /// wheel); `turn` is the one that spreads big turns.
    pub fn knob(&mut self, now_ns: u64, off: usize, n: i32) {
        let previous = self.fp;
        let width = if off == OFF_DIAL { 2 } else { 1 };
        if off == OFF_DIAL {
            let v = u16::from_be_bytes([self.fp[0x18], self.fp[0x19]]).wrapping_add(n as u16);
            self.fp[0x18..0x1a].copy_from_slice(&v.to_be_bytes());
        } else if off >= OFF_AF_MAIN {
            self.fp[off] = (self.fp[off] as i32).saturating_add(n).clamp(0, 255) as u8;
        } else {
            self.fp[off] = self.fp[off].wrapping_add(n as u8);
        }
        if self.fp != previous { self.queue_frame(now_ns, off, width); }
    }

    /// Turn an encoder `n` counts so that every count arrives: the dial by
    /// at most 200 counts and MULTI by one in any TURN_GAP_NS (module
    /// comment); a turn that fits the current window goes out at once.
    pub fn turn(&mut self, now_ns: u64, off: usize, n: i32) {
        self.turn_left[off] += n;
        if self.turn_due_ns.is_none() {
            self.turn_step(now_ns);
        }
    }

    fn turn_step(&mut self, now_ns: u64) {
        if self.turn_window_ns.is_none_or(|w| now_ns >= w + TURN_GAP_NS) {
            self.turn_window_ns = Some(now_ns);
            self.turn_sent = [0; 0x20];
        }
        let mut more = false;
        for off in [OFF_DIAL, OFF_MULTI] {
            let chunk = if off == OFF_DIAL { 200 } else { 1 };
            // Counts in a window are summed regardless of direction, which
            // errs on the safe side.
            let room = chunk - self.turn_sent[off];
            let n = self.turn_left[off].clamp(-room, room);
            if n != 0 {
                self.turn_left[off] -= n;
                self.turn_sent[off] += n.abs();
                self.knob(now_ns, off, n);
            }
            more |= self.turn_left[off] != 0;
        }
        if more {
            self.turn_due_ns = self.turn_window_ns.map(|w| w + TURN_GAP_NS);
        }
    }

    /// Set a report bit and clear it `ms` of guest time from now (the
    /// byte-level `hold`). A second hold of the same bit moves its release,
    /// sooner or later: webpanel.py holds a key for a long safety time when
    /// the finger lands and then, for a quick tap, sends a short hold to end
    /// it. False, with nothing changed, when every hold slot is taken.
    pub fn hold_bit(&mut self, now_ns: u64, off: usize, bit: u8, ms: u32) -> bool {
        let due_ns = now_ns + ms as u64 * 1_000_000;
        let slot = self
            .holds
            .iter()
            .position(|h| h.is_some_and(|h| h.off == off && h.bit == bit))
            .or_else(|| self.holds.iter().position(|h| h.is_none()));
        let Some(slot) = slot else { return false };
        self.holds[slot] = Some(Hold { off, bit, due_ns });
        if self.fp[off] & (1 << bit) == 0 {
            self.fp[off] |= 1 << bit;
            self.queue_frame(now_ns, off, 1);
        }
        true
    }

    /// Forget timed releases of the bits in `mask` at `off`: a later write
    /// to the bit decides its level, not an older timer.
    fn drop_holds(&mut self, off: usize, mask: u8) {
        for h in self.holds.iter_mut() {
            if h.is_some_and(|h| h.off == off && mask & (1 << h.bit) != 0) {
                *h = None;
            }
        }
    }

    /// The byte-level verbs, on the report by offset (hex) and bit; None
    /// for a verb that is not one of them. Offsets and lengths outside the
    /// 32-byte report are `err range`, as fpctl_check.py expects of
    /// `bit 40 0 1`.
    pub fn byte_verb(&mut self, now_ns: u64, verb: &str, args: &[&str], reply: &mut Reply) -> Option<Result<(), Error>> {
        const VERBS: [&str; 8] = ["get", "w", "bit", "hold", "add8", "add16", "touch", "release"];
        let v = VERBS.iter().find(|v| verb.eq_ignore_ascii_case(v))?;
        let res = match *v {
            "get" => self.v_get(args, reply),
            "w" => self.v_write(now_ns, args),
            "bit" => self.v_bit(now_ns, args),
            "hold" => self.v_hold(now_ns, args),
            "add8" => self.v_add(now_ns, args, 1),
            "add16" => self.v_add(now_ns, args, 2),
            "touch" => self.v_touch(now_ns, args),
            _ if args.is_empty() => {
                self.touch(now_ns, None);
                Ok(())
            }
            _ => Err(Error::Usage),
        };
        Some(res)
    }

    fn v_get(&self, args: &[&str], reply: &mut Reply) -> Result<(), Error> {
        if !args.is_empty() {
            return Err(Error::Usage);
        }
        let _ = reply.write_str(" ");
        for b in self.fp {
            let _ = write!(reply, "{b:02x}");
        }
        Ok(())
    }

    fn v_write(&mut self, now_ns: u64, args: &[&str]) -> Result<(), Error> {
        let [off, hex] = args else { return Err(Error::Usage) };
        let off = offset(off, 1)?;
        let hex = hex.as_bytes();
        if hex.is_empty() || hex.len() % 2 != 0 {
            return Err(Error::Usage);
        }
        let n = hex.len() / 2;
        if off + n > 32 {
            return Err(Error::Range);
        }
        let mut data = [0u8; 32];
        for (i, pair) in hex.chunks(2).enumerate() {
            let s = core::str::from_utf8(pair).map_err(|_| Error::Usage)?;
            data[i] = u8::from_str_radix(s, 16).map_err(|_| Error::Usage)?;
        }
        for i in 0..n {
            self.drop_holds(off + i, 0xff);
        }
        if self.fp[off..off + n] != data[..n] {
            self.fp[off..off + n].copy_from_slice(&data[..n]);
            self.queue_frame(now_ns, off, n);
        }
        Ok(())
    }

    fn v_bit(&mut self, now_ns: u64, args: &[&str]) -> Result<(), Error> {
        let [off, bit, v] = args else { return Err(Error::Usage) };
        let (off, bit) = (offset(off, 1)?, bit_no(bit)?);
        self.key(now_ns, off, bit, parse_level(v)?);
        Ok(())
    }

    fn v_hold(&mut self, now_ns: u64, args: &[&str]) -> Result<(), Error> {
        let [off, bit, ms] = args else { return Err(Error::Usage) };
        let (off, bit, ms) = (offset(off, 1)?, bit_no(bit)?, parse_u32(ms)?);
        if self.hold_bit(now_ns, off, bit, ms) { Ok(()) } else { Err(Error::Busy) }
    }

    /// add8 (a byte) or add16 (a BE16), wrapping: these are the counters
    /// the firmware differences, so a wrap is a turn, not an overflow. Not
    /// spread like `turn`: fp.py and webpanel.py chunk their own turns.
    fn v_add(&mut self, now_ns: u64, args: &[&str], width: usize) -> Result<(), Error> {
        let [off, n] = args else { return Err(Error::Usage) };
        let (off, n) = (offset(off, width)?, parse_i32(n)?);
        let previous = self.fp;
        if width == 1 {
            self.fp[off] = self.fp[off].wrapping_add(n as u8);
        } else {
            let v = u16::from_be_bytes([self.fp[off], self.fp[off + 1]]).wrapping_add(n as u16);
            self.fp[off..off + 2].copy_from_slice(&v.to_be_bytes());
        }
        if self.fp != previous { self.queue_frame(now_ns, off, width); }
        Ok(())
    }

    fn v_touch(&mut self, now_ns: u64, args: &[&str]) -> Result<(), Error> {
        let [x, y] = args else { return Err(Error::Usage) };
        self.touch(now_ns, Some((parse_i32(x)?, parse_i32(y)?)));
        Ok(())
    }

    /// The report as the panel holds it now.
    pub fn report(&self) -> [u8; 32] {
        self.fp
    }

    /// Whether the identify has been answered.
    pub fn booted(&self) -> bool {
        self.booted
    }

    /// Main's own register frames as it last sent them (types below 0x20:
    /// its state at 00, 01 = 1 once it is up, 03).
    pub fn ctl(&self) -> &[u8; 32] {
        &self.ctl
    }
}

/// A hex report offset with room for `width` bytes after it.
fn offset(s: &str, width: usize) -> Result<usize, Error> {
    let off = parse_hex(s)? as usize;
    if off + width > 32 { Err(Error::Range) } else { Ok(off) }
}

fn bit_no(s: &str) -> Result<u8, Error> {
    let b = parse_u32(s)?;
    if b > 7 { Err(Error::Range) } else { Ok(b as u8) }
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;
    use std::vec::Vec;

    const MS: u64 = 1_000_000;

    fn drain(f: &mut FrontPanel, now: u64) -> Vec<u8> {
        let mut v = Vec::new();
        while let Some(b) = f.take_byte(now) {
            v.push(b);
        }
        v
    }

    fn send(f: &mut FrontPanel, now: u64, bytes: &[u8]) {
        for &b in bytes {
            f.cpu_write(now, b);
        }
    }

    fn identified() -> FrontPanel {
        let mut f = FrontPanel::new(Config::default());
        send(&mut f, 0, &[0xfe, 0xf0, 0xfd]);
        drain(&mut f, MS);
        drain(&mut f, 2 * MS);
        f
    }

    #[test]
    fn autonomous_startup_retries_then_reports_without_an_ack() {
        let mut f = FrontPanel::new(Config::default());
        assert_eq!(f.next_event_ns(), Some(STARTUP_SAMPLE_NS));
        f.step(STARTUP_SAMPLE_NS - 1);
        assert_eq!(drain(&mut f, STARTUP_SAMPLE_NS - 1), []);
        let end = STARTUP_SAMPLE_NS + IDENTIFY_TIMEOUT_NS;
        for t in (STARTUP_SAMPLE_NS..end).step_by(IDENTIFY_RETRY_NS as usize) {
            f.step(t);
            assert_eq!(drain(&mut f, t + FRAME_GAP_NS), [0xfe, 0xf0, 0xfd]);
        }
        f.step(end);
        let mut expected = Vec::from([0xfe, 0]);
        expected.extend(f.report());
        expected.push(0xfd);
        assert_eq!(drain(&mut f, end + FRAME_GAP_NS), expected);
        assert_eq!(f.next_event_ns(), None);
        assert!(!f.booted(), "timeout is not acknowledgement");
    }

    #[test]
    fn initial_inputs_are_retained_for_full_report_until_identify_finishes() {
        let mut f = FrontPanel::new(Config::default());
        f.key(0, OFF_KEYS, 2, true);
        f.pot(0, OFF_AF_MAIN, 42);
        assert_eq!(drain(&mut f, MS), []);
        f.step(STARTUP_SAMPLE_NS);
        assert_eq!(drain(&mut f, STARTUP_SAMPLE_NS + MS), [0xfe, 0xf0, 0xfd]);
        send(&mut f, STARTUP_SAMPLE_NS + MS, &[0xfe, 0xf1, 0xfd]);
        let mut file = [0; 32];
        apply(&mut file, &drain(&mut f, STARTUP_SAMPLE_NS + 2 * MS));
        assert_eq!(file[OFF_KEYS], 4);
        assert_eq!(file[OFF_AF_MAIN], 42);
    }

    #[test]
    fn incoming_identify_or_ack_cancels_unsent_retry_and_starts_full_report() {
        for command in [IDENTIFY, ACK_IDENTIFY] {
            let mut f = FrontPanel::new(Config::default());
            f.step(STARTUP_SAMPLE_NS);
            send(&mut f, STARTUP_SAMPLE_NS, &[0xfe, command, 0xfd]);
            let mut expected = Vec::new();
            if command == IDENTIFY {
                expected.extend([0xfe, 0xf1, 0xfd]);
            }
            expected.extend([0xfe, 0]);
            expected.extend(f.report());
            expected.push(0xfd);
            let mut got = drain(&mut f, STARTUP_SAMPLE_NS + MS);
            got.extend(drain(&mut f, STARTUP_SAMPLE_NS + 2 * MS));
            assert_eq!(got, expected);
            f.step(1000 * MS);
            assert_eq!(drain(&mut f, 1000 * MS), []);
            assert_eq!(f.next_event_ns(), None);
            assert!(f.booted());
        }
    }

    #[test]
    fn reset_release_restarts_identify_timers_at_the_release_time() {
        let mut f = identified();
        f.set_reset(500 * MS, true);
        f.step(1000 * MS);
        assert_eq!(f.next_event_ns(), None);
        f.set_reset(1000 * MS, false);
        assert_eq!(f.next_event_ns(), Some(1000 * MS + STARTUP_SAMPLE_NS));
        f.step(1000 * MS + STARTUP_SAMPLE_NS);
        assert_eq!(drain(&mut f, 1001 * MS + STARTUP_SAMPLE_NS), [0xfe, 0xf0, 0xfd]);
    }

    /// Main's receive side (front-panel.md): FE starts, FF escapes (the
    /// next byte + 0xF0), FD ends; data lands at the frame's offset.
    fn apply(file: &mut [u8; 32], wire: &[u8]) -> Vec<u8> {
        let mut types = Vec::new();
        let mut frame: Vec<u8> = Vec::new();
        let mut esc = false;
        for &b in wire {
            match b {
                0xfe => frame.clear(),
                0xfd => {
                    types.push(frame[0]);
                    if (frame[0] as usize) < 0x20 {
                        let o = frame[0] as usize;
                        file[o..o + frame.len() - 1].copy_from_slice(&frame[1..]);
                    }
                }
                0xff => esc = true,
                _ if esc => {
                    frame.push(b.wrapping_add(0xf0));
                    esc = false;
                }
                _ => frame.push(b),
            }
        }
        types
    }

    /// Bounded E1.50 front execution: 38eb -> 3ac2 -> 3adc.
    #[test]
    fn identify_gets_f1_and_the_full_register_file() {
        let mut f = FrontPanel::new(Config::default());
        send(&mut f, 0, &[0xfe, 0xf0, 0xfd]);
        assert!(!f.has_byte(0), "1 ms turnaround");
        assert_eq!(drain(&mut f, MS), [0xfe, 0xf1, 0xfd]);
        let mut expected = Vec::from([0xfe, 0]);
        expected.extend(f.report());
        expected.push(0xfd);
        assert_eq!(drain(&mut f, 2 * MS), expected);
        assert_eq!(&f.report()[1..13], b"100000200000");
        assert!(f.booted());
        send(&mut f, 3 * MS, &[0xfe, 0xf1, 0xfd]);
        send(&mut f, 3 * MS, &[0xfe, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x67, 0x80, 0xfd]);
        send(&mut f, 3 * MS, &[0xfe, 0x01, 0x01, 0xfd]);
        assert_eq!(f.next_event_ns(), None);
        assert_eq!(drain(&mut f, 10 * MS), []);
        assert_eq!(f.ctl()[1], 1);
    }

    #[test]
    fn fres_aborts_partial_wire_receive_and_timed_inputs_until_released() {
        let mut f = FrontPanel::new(Config::default());
        send(&mut f, 0, &[0xfe, 0xf0, 0xfd]);
        assert_eq!(f.take_byte(MS), Some(0xfe));
        f.hold_bit(MS, OFF_KEYS, 2, 500);
        send(&mut f, MS, &[0xfe, 3, 0xff]);
        f.set_reset(MS, true);
        send(&mut f, 2 * MS, &[0x0f, 0xfd, 0xfe, 0xf0, 0xfd]);
        f.step(1000 * MS);
        assert!(!f.booted());
        assert!(!f.has_byte(1000 * MS));
        assert_eq!(f.next_event_ns(), None);
        assert_eq!(drain(&mut f, 1000 * MS), []);
        f.set_reset(1000 * MS, false);
        send(&mut f, 1000 * MS, &[0x0f, 0xfd]); // old partial write was lost
        assert_eq!(f.ctl()[3], 0);
        assert_eq!(f.report()[OFF_KEYS], 0);
        send(&mut f, 1000 * MS, &[0xfe, 0xf0, 0xfd]);
        assert_eq!(drain(&mut f, 1001 * MS), [0xfe, 0xf1, 0xfd]);
    }

    #[test]
    fn control_writes_decode_escapes_and_reject_malformed_frames_atomically() {
        let mut f = FrontPanel::new(Config::default());
        for value in 0u8..=255 {
            let mut wire = Vec::from([0xfe, 3]);
            if value >= 0xfd { wire.extend([0xff, value & 15]); }
            else { wire.push(value); }
            wire.push(0xfd);
            send(&mut f, 0, &wire);
            assert_eq!(f.ctl()[3], value, "control payload {value:x}");
        }
        let before = *f.ctl();
        for wire in [
            Vec::from([0xfe, 3, 0xff, 0x0b, 0xfd]),
            Vec::from([0xfe, 3, 0xff, 0x0c, 0xfd]),
            Vec::from([0xfe, 3, 1, 0xff, 0xfd]),
            [Vec::from([0xfe, 3]), (0..17).collect(), Vec::from([0xfd])].concat(),
            Vec::from([0xfe, 15, 1, 2, 0xfd]),
            Vec::from([0xfe, 0x10, 1, 0xfd]),
        ] {
            send(&mut f, 0, &wire);
            assert_eq!(f.ctl(), &before);
        }
        send(&mut f, 0, &[0xfe, 3, 9, 0xfe, 3, 42, 0xfd]);
        assert_eq!(f.ctl()[3], 42, "FE recovers from an incomplete frame");
    }

    #[test]
    fn service_touch_reports_raw_status_progress_and_done() {
        let mut f = identified();
        send(&mut f, 0, &[0xfe, 0, 1, 0xfd]);
        assert_eq!(f.report()[0], 1);
        assert_eq!(f.report()[0x13], 1);
        f.touch_raw(0, Some((2000, 2000))); // outside the first corner window
        assert_eq!(f.report()[0x10] & 0xe0, 0);
        for ((x, y), expected) in [((3800, 3500), 0x40), ((300, 3500), 0x80),
                                   ((3800, 500), 0xc0), ((300, 500), 0xe0)] {
            f.touch_raw(0, Some((x, y)));
            assert_eq!(f.report()[0x10] & 0xe0, expected);
            assert_eq!(&f.report()[0x14..0x16], &x.to_be_bytes());
        }
        send(&mut f, 0, &[0xfe, 0, 0, 0xfd]);
        assert_eq!(f.report()[0], 0);
        assert_eq!(f.report()[0x10] & 0xe0, 0);
        assert_eq!(f.report()[0x13], 0);
        assert_eq!(&f.report()[0x14..0x18], &[0x27, 0x0f, 0x27, 0x0f]);
    }

    #[test]
    fn completed_calibration_persists_but_an_aborted_replacement_does_not() {
        let mut f = identified();
        send(&mut f, 0, &[0xfe, 0, 1, 0xfd]);
        assert_eq!(f.calibration_record(), None);
        let corners = [(3800u16, 3500u16), (300, 3500), (3800, 500), (300, 500)];
        for corner in corners { f.touch_raw(0, Some(corner)); }
        let expected: Vec<u8> = corners.into_iter()
            .flat_map(|(x, y)| [x.to_be_bytes(), y.to_be_bytes()].concat()).collect();
        assert_eq!(f.calibration_record().unwrap().as_slice(), expected);
        f.set_reset(MS, true);
        f.set_reset(2 * MS, false);
        assert_eq!(f.calibration_record().unwrap().as_slice(), expected);
        send(&mut f, 2 * MS, &[0xfe, 0, 1, 0xfd]);
        f.touch_raw(2 * MS, Some((3700, 3400)));
        send(&mut f, 2 * MS, &[0xfe, 0, 0, 0xfd]);
        f.reset();
        assert_eq!(f.calibration_record().unwrap().as_slice(), expected);
        let mut fresh = FrontPanel::new(Config::default());
        assert!(fresh.restore_calibration_record(f.calibration_record()));
        assert_eq!(fresh.calibration_record(), f.calibration_record());
    }

    #[test]
    fn calibration_restore_checks_all_eight_quadrant_boundaries() {
        let mut f = identified();
        let words = [3601u16, 3301, 401, 3299, 3599, 601, 399, 599];
        for i in 0..8 {
            for word in [0, 0x7ff, 0x800, 0xfff, 0x1000, 0xffff] {
                let mut record = [0; 16];
                for (j, value) in words.iter().enumerate() {
                    record[j * 2..j * 2 + 2].copy_from_slice(
                        &if i == j { word } else { *value }.to_be_bytes());
                }
                let valid = if matches!(i, 0 | 1 | 3 | 4) { (0x800..=0xfff).contains(&word) }
                    else { word < 0x800 };
                assert_eq!(f.restore_calibration_record(Some(record)), valid, "word {i}, {word:x}");
                assert_eq!(f.calibration_record(), valid.then_some(record));
            }
        }
        assert!(f.restore_calibration_record(None));
        assert_eq!(f.calibration_record(), None);
    }

    #[test]
    #[cfg(feature = "snapshot")]
    fn snapshot_preserves_partial_calibration_and_its_previous_committed_record() {
        use hv_core::snapshot::{Result, State, Write};
        struct Bytes(Vec<u8>);
        impl Write for Bytes {
            fn bytes(&mut self, b: &[u8]) -> Result<()> { self.0.extend_from_slice(b); Ok(()) }
        }
        let mut a = identified();
        send(&mut a, 0, &[0xfe, 0, 1, 0xfd]);
        for at in [(3800, 3500), (300, 3500), (3800, 500), (300, 500)] {
            a.touch_raw(0, Some(at));
        }
        let old = a.calibration_record();
        send(&mut a, 0, &[0xfe, 0, 0, 0xfd, 0xfe, 0, 1, 0xfd]);
        a.touch_raw(0, Some((3700, 3400)));
        a.touch_raw(0, Some((400, 3400)));
        let mut saved = Bytes(Vec::new());
        a.save(&mut saved).unwrap();
        let mut b = FrontPanel::new(Config::default());
        b.load(&mut &saved.0[..]).unwrap();
        assert_eq!(b.calibration_record(), old);
        for f in [&mut a, &mut b] {
            f.touch_raw(0, Some((3700, 600)));
            f.touch_raw(0, Some((400, 600)));
            assert_ne!(f.calibration_record(), old);
            f.set_reset(MS, true);
            f.set_reset(2 * MS, false);
        }
        assert_eq!(a.calibration_record(), b.calibration_record());
        assert_eq!(a.report(), b.report());
    }

    #[test]
    fn a_queued_touch_release_keeps_the_press_and_its_status() {
        let mut f = identified();
        f.touch(0, Some((123, 87)));
        f.touch(0, None);
        assert_eq!(drain(&mut f, MS), [0xfe, 0x13, 0, 0, 123, 0, 87, 0xfd]);
        assert_eq!(drain(&mut f, MS + MIN_REPORT_NS),
                   [0xfe, 0x13, 0, 0x27, 0x0f, 0x27, 0x0f, 0xfd]);
    }

    #[test]
    fn touch_is_xy_big_endian_and_9999_when_lifted() {
        let mut f = identified();
        let mut file = IDLE;
        f.touch(0, Some((30, 38)));
        let wire = drain(&mut f, MS);
        assert_eq!(wire, [0xfe, 0x13, 0, 0, 30, 0, 38, 0xfd]);
        apply(&mut file, &wire);
        assert_eq!(&file[0x14..0x18], [0, 30, 0, 38]);
        f.touch(MS, Some((30, 38)));
        assert_eq!(f.next_event_ns(), None, "stationary held touch is silent (450c)");
        f.touch(MS, None);
        assert_eq!(drain(&mut f, 50 * MS), [], "a touch lasts 100 ms");
        apply(&mut file, &drain(&mut f, MS + MIN_REPORT_NS));
        assert_eq!(&file[0x14..0x18], [0x27, 0x0f, 0x27, 0x0f]);
    }

    #[test]
    fn knobs_escape_fd_through_ff_and_only_send_changes() {
        for off in [OFF_AF_MAIN, OFF_RF_SQL_MAIN] {
            for value in 0xfa..=0xff {
                let mut f = identified();
                f.pot(0, off, value);
                let wire = drain(&mut f, MS);
                let data = if value < 0xfd { Vec::from([value]) } else { Vec::from([0xff, value - 0xf0]) };
                let expected = [Vec::from([0xfe, off as u8]), data, Vec::from([0xfd])].concat();
                assert_eq!(wire, expected, "register {off:x}, value {value:x}");
                let mut file = IDLE;
                apply(&mut file, &wire);
                assert_eq!(file[off], value);
                f.pot(2 * MS, off, value);
                assert_eq!(f.next_event_ns(), None, "unchanged knob is silent");
            }
        }
    }

    #[test]
    fn every_measured_key_sends_one_down_and_one_zero_up_frame() {
        for (off, bits) in [(0x0d, 0xffu8), (0x0e, 0xff), (0x0f, 0xff), (0x10, 0x1c)] {
            for bit in 0..8 {
                if bits & (1 << bit) == 0 { continue; }
                let mut f = identified();
                f.key(0, off, bit, true);
                f.key(0, off, bit, true); // repeat must not queue another down
                f.key(0, off, bit, false); // even a zero-duration host tap survives
                f.key(0, off, bit, false);
                assert_eq!(drain(&mut f, MS), [0xfe, off as u8, 1 << bit, 0xfd]);
                let due = f.next_event_ns().unwrap();
                assert_eq!(due, MS + MIN_REPORT_NS);
                assert_eq!(drain(&mut f, due - 1), []);
                assert_eq!(drain(&mut f, due), [0xfe, off as u8, 0, 0xfd]);
                assert_eq!(f.next_event_ns(), None);
            }
        }
    }

    #[test]
    fn a_timed_tap_sends_its_up_frame_once_and_long_holds_survive() {
        for duration in [50, 150, 300, 1000] {
            let mut f = identified();
            assert!(f.hold_bit(0, 0x0d, 3, duration));
            assert_eq!(drain(&mut f, MS), [0xfe, 0x0d, 8, 0xfd]);
            f.step(duration as u64 * MS);
            let up = f.next_event_ns().unwrap();
            // Up when the hold ends (plus at most the frame gap), never
            // before the minimum report time of the down frame.
            assert!(up >= MS + MIN_REPORT_NS && up >= duration as u64 * MS, "{duration} ms: up at {up}");
            assert!(up <= (duration as u64 * MS).max(MS + MIN_REPORT_NS) + FRAME_GAP_NS, "{duration} ms: up at {up}");
            assert_eq!(drain(&mut f, up), [0xfe, 0x0d, 0, 0xfd]);
            assert_eq!(f.next_event_ns(), None, "no re-send while released");
        }
    }

    #[test]
    fn big_turns_are_spread() {
        let mut f = identified();
        f.turn(0, OFF_DIAL, 12 * 40);
        f.turn(0, OFF_MULTI, -3);
        let mut file = IDLE;
        let mut t = 0;
        let mut moves = 0;
        loop {
            f.step(t);
            let w = drain(&mut f, t);
            moves += apply(&mut file, &w).iter().filter(|&&o| o == 0x18).count();
            match f.next_event_ns() {
                Some(n) => t = n,
                None => break,
            }
        }
        assert_eq!(u16::from_be_bytes([file[0x18], file[0x19]]), 480);
        assert_eq!(moves, 3, "200, 200, 80");
        assert_eq!(file[OFF_MULTI], (-3i32) as u8);
        assert!(t >= 2 * TURN_GAP_NS);
    }
}
