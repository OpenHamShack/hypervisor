//! The IC-7300's front-panel MCU (IC501, an RL78) at the far end of SCIF3,
//! as a byte stream: what the main CPU transmits goes in through
//! `cpu_write`, what the panel sends comes out of `take_byte`. Ported from
//! icom-emu's machines/ic7300/hw/frontpanel.c; the protocol is in icom-emu's
//! notes/front-panel-report.md.
//!
//! The panel reports keys, dials, pots and touch as one 32-byte register
//! file, sent as frames `FE <offset> <data...> FD` whenever something
//! changes; the firmware copies the data into its copy of the file at that
//! offset and polls the copy once per main-loop pass. 0xFF escapes a data
//! byte on the wire (the receiver takes the next byte minus 0x10), so FD,
//! FE and FF go out as FF 0D, FF 0E and FF 0F. The layout (bytes):
//!
//! ```text
//! 01-0c  front-CPU version, ASCII (1-3 shown as d.dd)
//! 0d-11  key bits, set = held
//! 13     touch tag: 0 = touching, at 14-15 (X) and 16-17 (Y), BE16 pixels
//! 18-19  MAIN DIAL, a BE16 counter; 1b/1c TWIN PBT and 1d MULTI, u8 counters
//! 1e/1f  AF and RF/SQL pots, 0..255
//! ```
//!
//! The main CPU's side of the boot handshake is answered as icom-emu does:
//! an `F0` identify frame gets `F0` back, the first data frame (type < 0x20)
//! gets the whole report (which latches the version), later ones a 1-byte
//! echo of the panel's own byte at that offset. `F1` (a keep-alive the F0
//! reply requests) is never answered: answering it re-requested it, and
//! QEMU ran an endless F1 ping-pong. The CPU's own data frames are kept in
//! `ctl`, whose byte 1 bits 0/1/2 drive POWER / green RX / red TX.
//! See notes/ic7300-leds.md for the firmware writers.
//!
//! What changed from the C, and why. icom-emu could not deliver a reply one
//! byte per receive interrupt - QEMU's TCG ran the firmware's drain loop
//! (`while (FDR) byte = FRDR`, which keeps only the last byte) faster than
//! any timer it tried - so it wrote the firmware's frame-assembly state
//! straight into guest RAM at v1.42's addresses and delivered only the FD.
//! Here the firmware runs natively, and the SCIF model in front of this one
//! paces receive at the line's byte time, as a real UART would, so the
//! whole frame goes over the wire and the model knows no guest address.
//! If that ever proves wrong on the board, the RAM-poke fallback belongs in
//! the board glue (it needs fw_profile's per-release addresses), not here.
//!
//! Pacing, as in the C: frames go out at least 1 ms apart (a stand-in for
//! an MCU's turnaround, not a measured figure), and a key byte or the touch
//! tag stays as last reported for at least 100 ms of guest time before the
//! next change to it goes out, because the firmware samples the report
//! once per pass and a press and release a millisecond apart would fall
//! between two polls. Named encoder turns are spread so that no encoder
//! moves by more than the firmware's per-poll clamp in any 100 ms.
//!
//! Not ported: QEMU's window input (mouse as touchscreen, keyboard map,
//! wheel). Input reaches this model through fpctl or, later, the Pi's own
//! input drivers, which call `key`, `touch`, `knob`, `turn` and `pot`.
//!
//! The byte-level control verbs (`get`, `w`, `bit`, `hold`, `add8`,
//! `add16`, `touch`, `release`: `byte_verb`) work on the report directly,
//! by offset and bit. fp.py and webpanel.py speak them, so they keep their
//! syntax and replies, as fp.py's docstring gives them.

use core::fmt::Write;
use parts::fpctl::{Error, Reply, parse_hex, parse_i32, parse_u32, parse_level};

/// Frames go out at least this far apart (icom-emu FRONTPANEL_ACK_DELAY_NS).
pub const FRAME_GAP_NS: u64 = 1_000_000;
/// A key byte or the touch tag stays reported at least this long
/// (FP_MIN_REPORT_NS): about the shortest finger tap, a few UI passes.
pub const MIN_REPORT_NS: u64 = 100_000_000;
/// Encoder turns are spread over windows this long (FP_TURN_GAP_NS).
pub const TURN_GAP_NS: u64 = 100_000_000;

const QUEUE: usize = 16;
const HOLD_SLOTS: usize = 8;
/// The firmware accepts up to 33 bytes after FE: the offset and 32 data.
const FRAME_MAX: usize = 33;

pub const OFF_KEYS: usize = 0x0d;
pub const OFF_TOUCH: usize = 0x13;
pub const OFF_DIAL: usize = 0x18;
pub const OFF_PBT_IN: usize = 0x1b;
pub const OFF_PBT_OUT: usize = 0x1c;
pub const OFF_MULTI: usize = 0x1d;
pub const OFF_AF: usize = 0x1e;
pub const OFF_RF_SQL: usize = 0x1f;

const IDENTIFY: u8 = 0xf0;

/// The panel's power-on report.
#[derive(Clone, Copy, Debug)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Config {
    /// ASCII, space-padded; bytes 0-2 are shown as d.dd. icom-emu's "100".
    pub version: [u8; 12],
    /// AF pot at power-on (icom-emu 0x80).
    pub af: u8,
    /// RF/SQL at power-on. icom-emu's 0x60 keeps the squelch open (the
    /// firmware's threshold is 0x66), which its pixel-exact boot benchmark
    /// depends on.
    pub rf_sql: u8,
}

impl Default for Config {
    fn default() -> Self {
        Config { version: *b"100         ", af: 0x80, rf_sql: 0x60 }
    }
}

#[derive(Clone, Copy)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
struct Hold {
    off: usize,
    bit: u8,
    due_ns: u64,
}

#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct FrontPanel {
    cfg: Config,
    fp: [u8; 32],
    /// The full report has gone (the first data frame's answer).
    booted: bool,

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
    reported_ns: [Option<u64>; OFF_TOUCH + 1],

    /// The main CPU's frame being received: None = waiting for FE, Some(0)
    /// = the type byte is next.
    rx_pos: Option<usize>,
    rx_type: u8,
    rx_data: [u8; 32],
    /// The CPU's control bytes (its frames with type < 0x20).
    ctl: [u8; 32],

    holds: [Option<Hold>; HOLD_SLOTS],
    /// Updated only where holds change; queried on every ordinary EL2 exit.
    hold_due_ns: Option<u64>,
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
            queue: [[0; FRAME_MAX]; QUEUE],
            qlen: [0; QUEUE],
            head: 0,
            count: 0,
            ready_ns: None,
            wire: [0; 2 + 2 * FRAME_MAX],
            wire_len: 0,
            wire_pos: 0,
            reported_ns: [None; OFF_TOUCH + 1],
            rx_pos: None,
            rx_type: 0,
            rx_data: [0; 32],
            ctl: [0; 32],
            holds: [None; HOLD_SLOTS],
            hold_due_ns: None,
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
        self.fp = [0; 32];
        self.fp[1..13].copy_from_slice(&self.cfg.version);
        self.fp[OFF_TOUCH] = 0xff;
        self.fp[OFF_AF] = self.cfg.af;
        self.fp[OFF_RF_SQL] = self.cfg.rf_sql;
        self.booted = false;
        self.head = 0;
        self.count = 0;
        self.ready_ns = None;
        self.wire_len = 0;
        self.wire_pos = 0;
        self.reported_ns = [None; OFF_TOUCH + 1];
        self.rx_pos = None;
        self.rx_type = 0;
        self.ctl = [0; 32];
        self.holds = [None; HOLD_SLOTS];
        self.hold_due_ns = None;
        self.turn_left = [0; 0x20];
        self.turn_sent = [0; 0x20];
        self.turn_window_ns = None;
        self.turn_due_ns = None;
    }

    // ---- the wire ------------------------------------------------------

    /// A byte the main CPU transmitted on SCIF3.
    ///
    /// Only enough of the frame is parsed to find its type and, for a data
    /// frame, its bytes; escapes are not decoded, as in the C, because
    /// whether the CPU's encoder escapes is not known and the one byte this
    /// model uses (the LED byte at offset 1) comes before any escape could
    /// shift it.
    pub fn cpu_write(&mut self, now_ns: u64, byte: u8) {
        match (byte, self.rx_pos) {
            (0xfe, _) => self.rx_pos = Some(0),
            (_, None) => {}
            (_, Some(0)) => {
                self.rx_type = byte;
                self.rx_pos = Some(1);
            }
            (0xfd, Some(pos)) => {
                let t = self.rx_type as usize;
                if t < self.ctl.len() {
                    let n = (pos - 1).min(self.ctl.len() - t);
                    self.ctl[t..t + n].copy_from_slice(&self.rx_data[..n]);
                }
                if self.rx_type == IDENTIFY {
                    self.queue_frame(now_ns, IDENTIFY as usize, 0);
                } else if t < 0x20 {
                    if !self.booted {
                        self.booted = true;
                        self.queue_frame(now_ns, 0, 32);
                    } else {
                        // An echo of the panel's own byte, not a 0: a 0 at
                        // 0x13 reads as a touch, at 0x1e as AF = 0.
                        self.queue_frame(now_ns, t, 1);
                    }
                }
                self.rx_pos = None;
            }
            (_, Some(pos)) => {
                if pos <= self.rx_data.len() {
                    self.rx_data[pos - 1] = byte;
                    self.rx_pos = Some(pos + 1);
                }
            }
        }
    }

    /// Whether `take_byte` has a byte for the CPU at `now_ns`.
    pub fn has_byte(&self, now_ns: u64) -> bool {
        self.wire_pos < self.wire_len || self.head_startable(now_ns).is_ok()
    }

    /// The next byte for SCIF3's receiver, if one is due. The caller takes
    /// one byte per byte time of the line (the SCIF's pacing); this model
    /// paces only between frames.
    pub fn take_byte(&mut self, now_ns: u64) -> Option<u8> {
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
        if (OFF_KEYS..=OFF_TOUCH).contains(&off)
            && let Some(t) = self.reported_ns[off]
            && now_ns < t + MIN_REPORT_NS {
            return Err(Some(t + MIN_REPORT_NS));
        }
        Ok(())
    }

    fn start_frame(&mut self, now_ns: u64) {
        let f = self.queue[self.head];
        let len = self.qlen[self.head] as usize;
        self.head = (self.head + 1) % QUEUE;
        self.count -= 1;
        let off = f[0] as usize;
        if (OFF_KEYS..=OFF_TOUCH).contains(&off) {
            self.reported_ns[off] = Some(now_ns);
        }
        let mut n = 0;
        self.wire[n] = 0xfe;
        n += 1;
        for &b in &f[..len] {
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

    /// Queue `[off][fp[off..off+n]]` as the report is now, or the identify
    /// reply when off is 0xF0. Touch, dial, knob and pot frames carry
    /// absolute values, so one still waiting at the queue's tail for the
    /// same offset and length is replaced instead of queued again: drags and
    /// fast spins coalesce. Only the tail, so a touch and its release (5
    /// and 1 bytes) never merge or reorder - replacing any waiting frame
    /// lost taps in icom-emu whenever the firmware fell behind. Key frames
    /// always queue, so a press and its release both arrive.
    fn queue_frame(&mut self, now_ns: u64, off: usize, n: usize) {
        let mut f = [0u8; FRAME_MAX];
        f[0] = off as u8;
        let mut len = 1;
        if off != IDENTIFY as usize {
            let n = n.min(32 - off);
            f[1..1 + n].copy_from_slice(&self.fp[off..off + n]);
            len += n;
        }
        if (OFF_TOUCH..0x20).contains(&off) && self.count > 0 {
            let k = (self.head + self.count - 1) % QUEUE;
            if self.queue[k][0] as usize == off && self.qlen[k] as usize == len {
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
        if self.hold_due_ns.is_some_and(|t| t <= now_ns) {
            for i in 0..HOLD_SLOTS {
                if let Some(h) = self.holds[i]
                    && h.due_ns <= now_ns {
                    self.holds[i] = None;
                    self.fp[h.off] &= !(1 << h.bit);
                    self.queue_frame(now_ns, h.off, 1);
                }
            }
            self.reschedule_holds();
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
        // The head frame waits on its ready time or on its offset's minimum
        // report time, whichever is later.
        let frame = if self.wire_pos == self.wire_len && self.count > 0 {
            let off = self.queue[self.head][0] as usize;
            let rep = if (OFF_KEYS..=OFF_TOUCH).contains(&off) {
                self.reported_ns[off].map_or(0, |t| t + MIN_REPORT_NS)
            } else {
                0
            };
            self.ready_ns.map(|r| r.max(rep))
        } else {
            None
        };
        [frame, self.turn_due_ns, self.hold_due_ns]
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
        if down {
            self.fp[off] |= 1 << bit;
        } else {
            self.fp[off] &= !(1 << bit);
        }
        self.queue_frame(now_ns, off, 1);
    }

    /// Finger down or moved at LCD pixel (x, y), clamped to 480x272; None
    /// lifts it. Tag 0 (Icom Docs bcccd119: the main CPU's reader at
    /// 0x200640c8 hands back X/Y only when the tag it asks for matches, and
    /// applies no transform on tag 0 - the calibration already lives in the
    /// RL78, which we model as pixels here).
    pub fn touch(&mut self, now_ns: u64, at: Option<(i32, i32)>) {
        match at {
            Some((x, y)) => {
                let x = x.clamp(0, 479) as u16;
                let y = y.clamp(0, 271) as u16;
                self.fp[OFF_TOUCH] = 0;
                self.fp[0x14..0x16].copy_from_slice(&x.to_be_bytes());
                self.fp[0x16..0x18].copy_from_slice(&y.to_be_bytes());
                self.queue_frame(now_ns, OFF_TOUCH, 5);
            }
            None => {
                self.fp[OFF_TOUCH] = 0xff;
                self.queue_frame(now_ns, OFF_TOUCH, 1);
            }
        }
    }

    /// Finger down or moved at raw 12-bit touch-controller coordinates
    /// (0..4095 each), reported under tag 1 instead of tag 0; None lifts it
    /// exactly as `touch(None)` does. Tag 1 is the calibration screen's raw
    /// path (Icom Docs bcccd119): the RL78 reports the uncalibrated ADC
    /// reading so the calibration menu has something to map against, rather
    /// than the pixel coordinates tag 0 carries once calibration exists.
    /// Without this, the calibration screen only ever sees the main CPU's
    /// reader return its 9999 "wrong tag" sentinel (it asks for tag 1 there
    /// and nothing before this change ever reported one), so the menu could
    /// never be calibrated.
    pub fn touch_raw(&mut self, now_ns: u64, at: Option<(u16, u16)>) {
        match at {
            Some((x, y)) => {
                let x = x.clamp(0, 4095);
                let y = y.clamp(0, 4095);
                self.fp[OFF_TOUCH] = 1;
                self.fp[0x14..0x16].copy_from_slice(&x.to_be_bytes());
                self.fp[0x16..0x18].copy_from_slice(&y.to_be_bytes());
                self.queue_frame(now_ns, OFF_TOUCH, 5);
            }
            None => self.touch(now_ns, None),
        }
    }

    pub fn pot(&mut self, now_ns: u64, off: usize, value: u8) {
        self.fp[off] = value;
        self.queue_frame(now_ns, off, 1);
    }

    /// Step a knob at once: the dial's BE16 counter, a u8 counter, or a pot
    /// (clamped). For input that is already one detent at a time (a
    /// wheel); `turn` is the one that spreads big turns.
    pub fn knob(&mut self, now_ns: u64, off: usize, n: i32) {
        if off == OFF_DIAL {
            let v = u16::from_be_bytes([self.fp[0x18], self.fp[0x19]]).wrapping_add(n as u16);
            self.fp[0x18..0x1a].copy_from_slice(&v.to_be_bytes());
            self.queue_frame(now_ns, OFF_DIAL, 2);
        } else if off >= OFF_AF {
            self.fp[off] = (self.fp[off] as i32 + n).clamp(0, 255) as u8;
            self.queue_frame(now_ns, off, 1);
        } else {
            self.fp[off] = self.fp[off].wrapping_add(n as u8);
            self.queue_frame(now_ns, off, 1);
        }
    }

    /// Turn an encoder `n` counts so that every count arrives. The firmware
    /// takes the difference between two polls, clamped (MAIN DIAL ±255,
    /// TWIN PBT ±15), so a turn of more in one frame loses the rest, and two
    /// frames between the same polls add up before the clamp. No encoder
    /// moves by more than its step (dial 200, MULTI 10 - its clamp is not
    /// known, 10 is what fp.py always used - PBT 15) in any TURN_GAP_NS; a
    /// small turn that fits the current window goes out at once.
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
        for off in OFF_DIAL..=OFF_MULTI {
            let chunk = match off {
                OFF_DIAL => 200,
                OFF_MULTI => 10,
                _ => 15,
            };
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
        self.reschedule_holds();
        self.fp[off] |= 1 << bit;
        self.queue_frame(now_ns, off, 1);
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
        self.reschedule_holds();
    }

    fn reschedule_holds(&mut self) {
        self.hold_due_ns = self.holds.iter().flatten().map(|h| h.due_ns).min();
    }

    /// The byte-level verbs, on the report by offset (hex) and bit; None
    /// for a verb that is not one of them. Offsets and lengths outside the
    /// 32-byte report are `err range`, as fpctl_check.py expects of
    /// `bit 40 0 1`.
    pub fn byte_verb(&mut self, now_ns: u64, verb: &str, args: &[&str], reply: &mut Reply) -> Option<Result<(), Error>> {
        const VERBS: [&str; 9] =
            ["get", "w", "bit", "hold", "add8", "add16", "touch", "touchraw", "release"];
        let v = VERBS.iter().find(|v| verb.eq_ignore_ascii_case(v))?;
        let res = match *v {
            "get" => self.v_get(args, reply),
            "w" => self.v_write(now_ns, args),
            "bit" => self.v_bit(now_ns, args),
            "hold" => self.v_hold(now_ns, args),
            "add8" => self.v_add(now_ns, args, 1),
            "add16" => self.v_add(now_ns, args, 2),
            "touch" => self.v_touch(now_ns, args),
            "touchraw" => self.v_touch_raw(now_ns, args),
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
        self.fp[off..off + n].copy_from_slice(&data[..n]);
        self.queue_frame(now_ns, off, n);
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
        if width == 1 {
            self.fp[off] = self.fp[off].wrapping_add(n as u8);
        } else {
            let v = u16::from_be_bytes([self.fp[off], self.fp[off + 1]]).wrapping_add(n as u16);
            self.fp[off..off + 2].copy_from_slice(&v.to_be_bytes());
        }
        self.queue_frame(now_ns, off, width);
        Ok(())
    }

    fn v_touch(&mut self, now_ns: u64, args: &[&str]) -> Result<(), Error> {
        let [x, y] = args else { return Err(Error::Usage) };
        self.touch(now_ns, Some((parse_i32(x)?, parse_i32(y)?)));
        Ok(())
    }

    /// Calibration-screen raw touch: `touchraw <x> <y>` in 12-bit ADC units
    /// (tag 1), rather than `touch`'s calibrated LCD pixels (tag 0).
    fn v_touch_raw(&mut self, now_ns: u64, args: &[&str]) -> Result<(), Error> {
        let [x, y] = args else { return Err(Error::Usage) };
        let (x, y) = (parse_u32(x)?, parse_u32(y)?);
        self.touch_raw(now_ns, Some((x as u16, y as u16)));
        Ok(())
    }

    /// The report as the panel holds it now.
    pub fn report(&self) -> [u8; 32] {
        self.fp
    }

    /// Whether the main CPU's side of the boot handshake is done: its
    /// first data frame came in and the whole report went back.
    pub fn booted(&self) -> bool {
        self.booted
    }

    pub fn power_led(&self) -> bool {
        self.leds().on & radio3d::leds::POWER != 0
    }

    /// Outputs latched by a completed CPU frame, never host input or RF output.
    pub fn leds(&self) -> radio3d::leds::Leds {
        radio3d::leds::Leds::ic7300(self.ctl[1])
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

    /// Take every byte available at `now`.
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

    /// The firmware's receive side, from notes/front-panel-report.md: FE
    /// starts a frame, FF escapes (next byte - 0x10), FD ends it, and the
    /// data lands in the register file at the frame's offset.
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
                    frame.push(b.wrapping_sub(0x10));
                    esc = false;
                }
                _ => frame.push(b),
            }
        }
        types
    }

    #[test]
    fn firmware_led_frames_latch_only_on_completion_and_reset_to_dark() {
        let mut f = FrontPanel::new(Config::default());
        assert_eq!(f.leds(), radio3d::leds::Leds::ic7300(0));
        for value in 0..8 {
            // Same offset writes as the firmware's changed-range sender.
            send(&mut f, 0, &[0xfe, 1, value | 0x80]);
            assert_eq!(f.leds().on, if value == 0 { 0 } else { value - 1 });
            send(&mut f, 0, &[0xfd]);
            assert_eq!(f.leds(), radio3d::leds::Leds::ic7300(value));
            send(&mut f, 0, &[0xfe, 2, 0, 0xfd, 0xfe, 0xf1, 0xfd]);
            assert_eq!(f.leds().on, value);
        }
        // A full-file write has its type at offset zero, before the LED byte.
        send(&mut f, 0, &[0xfe, 0, 0, 3, 0, 0, 0xfd]);
        assert_eq!(f.leds().on, 3); // POWER + open-squelch RX
        send(&mut f, 0, &[0xfe, 1, 5]); // interrupted TX transition
        assert_eq!(f.leds().on, 3);
        send(&mut f, 0, &[0xfe, 0xf0, 0xfd]);
        assert_eq!(f.leds().on, 3);
        // Input report byte 1 is a version byte, not an output latch.
        f.byte_verb(0, "w", &["01", "04"], &mut Reply::new()).unwrap().unwrap();
        assert_eq!(f.leds().on, 3);
        f.reset();
        assert_eq!(f.leds().on, 0);
    }

    #[test]
    fn boot_handshake_identify_then_full_report() {
        let mut f = FrontPanel::new(Config::default());
        send(&mut f, 0, &[0xfe, 0xf0, 0xfd]);
        assert!(!f.has_byte(0), "1 ms turnaround");
        assert_eq!(f.next_event_ns(), Some(MS));
        assert_eq!(drain(&mut f, MS), [0xfe, 0xf0, 0xfd]);
        // The keep-alive is never answered.
        send(&mut f, 2 * MS, &[0xfe, 0xf1, 0xfd]);
        assert_eq!(f.next_event_ns(), None);
        // The CPU's first data frame: LED on, gets the whole report.
        send(&mut f, 3 * MS, &[0xfe, 0x01, 0x01, 0x00, 0xfd]);
        assert!(f.power_led());
        let mut file = [0u8; 32];
        let wire = drain(&mut f, 4 * MS);
        assert_eq!(apply(&mut file, &wire), [0x00]);
        assert_eq!(&file[1..4], b"100");
        assert_eq!(file[OFF_TOUCH], 0xff);
        assert_eq!((file[OFF_AF], file[OFF_RF_SQL]), (0x80, 0x60));
        // Later data frames get a 1-byte echo of the panel's own byte.
        send(&mut f, 5 * MS, &[0xfe, 0x01, 0x00, 0x00, 0x00, 0xfd]);
        assert!(!f.power_led());
        assert_eq!(drain(&mut f, 6 * MS), [0xfe, 0x01, b'1', 0xfd]);
    }

    #[test]
    fn bytes_that_frame_are_escaped() {
        let mut f = FrontPanel::new(Config::default());
        f.pot(0, OFF_AF, 0xff);
        f.knob(0, OFF_DIAL, -2); // 0xfffe
        let wire = drain(&mut f, MS);
        assert_eq!(wire, [0xfe, 0x1e, 0xff, 0x0f, 0xfd]);
        let wire2 = drain(&mut f, 2 * MS);
        assert_eq!(wire2, [0xfe, 0x18, 0xff, 0x0f, 0xff, 0x0e, 0xfd]);
        let mut file = [0u8; 32];
        apply(&mut file, &[wire, wire2].concat());
        assert_eq!((file[0x1e], file[0x18], file[0x19]), (0xff, 0xff, 0xfe));
    }

    #[test]
    fn a_quick_press_is_held_100ms_on_the_guest_clock() {
        let mut f = FrontPanel::new(Config::default());
        f.key(0, 0x0d, 3, true); // MENU
        f.key(0, 0x0d, 3, false);
        assert_eq!(drain(&mut f, MS), [0xfe, 0x0d, 0x08, 0xfd]);
        assert_eq!(drain(&mut f, 50 * MS), []);
        assert_eq!(f.next_event_ns(), Some(MS + MIN_REPORT_NS));
        assert_eq!(drain(&mut f, MS + MIN_REPORT_NS), [0xfe, 0x0d, 0x00, 0xfd]);
    }

    #[test]
    fn touch_moves_coalesce_but_never_across_a_release() {
        let mut f = FrontPanel::new(Config::default());
        f.touch(0, Some((10, 20)));
        f.touch(0, Some((300, 200)));
        f.touch(0, None);
        f.touch(0, Some((5, 6)));
        f.touch(0, Some((600, -4)));
        let mut file = [0u8; 32];
        let mut types = Vec::new();
        let mut t = 0;
        while let Some(n) = f.next_event_ns() {
            t = n.max(t);
            types.extend(apply(&mut file, &drain(&mut f, t)));
            if types.len() == 1 {
                assert_eq!(&file[0x13..0x18], [0, 1, 44, 0, 200], "the drag's last point");
            }
        }
        assert_eq!(types.len(), 3, "touch, release, touch");
        assert_eq!(&file[0x13..0x18], [0, 1, 223, 0, 0], "clamped to 479,0");
    }

    /// Icom Docs bcccd119: the main CPU's touch reader returns coordinates
    /// only for the tag it asks for - 0 (calibrated pixels) normally, 1
    /// (raw 12-bit) on the calibration screen - and the 9999 sentinel on
    /// any other tag, including the 0xff release tag. `touch_raw` is the
    /// RL78 side of that: without it the calibration screen could only ever
    /// see 9999, because nothing ever reported tag 1.
    #[test]
    fn touch_raw_reports_tag_1_pixel_touch_stays_tag_0() {
        let mut f = FrontPanel::new(Config::default());
        let mut file = [0u8; 32];

        f.touch(0, Some((100, 50)));
        let t0 = f.next_event_ns().unwrap();
        apply(&mut file, &drain(&mut f, t0));
        assert_eq!(&file[0x13..0x18], [0, 0, 100, 0, 50], "tag 0: calibrated pixels");

        // 3000 is well past the 480x272 LCD touch() clamps to: raw mode
        // carries the ADC's own range, not screen pixels.
        f.touch_raw(t0, Some((3000, 10)));
        let t1 = f.next_event_ns().unwrap();
        apply(&mut file, &drain(&mut f, t1));
        assert_eq!(&file[0x13..0x18], [1, 0x0b, 0xb8, 0, 10],
            "tag 1: raw 12-bit, not clamped to the LCD");

        f.touch_raw(t1, None);
        let t2 = f.next_event_ns().unwrap();
        apply(&mut file, &drain(&mut f, t2));
        assert_eq!(file[0x13], 0xff, "release: the same lift tag regardless of mode");
    }

    #[test]
    fn touch_raw_clamps_to_12_bits() {
        let mut f = FrontPanel::new(Config::default());
        f.touch_raw(0, Some((9000, 60000)));
        let t = f.next_event_ns().unwrap();
        let mut file = [0u8; 32];
        apply(&mut file, &drain(&mut f, t));
        assert_eq!(&file[0x13..0x18], [1, 0x0f, 0xff, 0x0f, 0xff], "clamped to 4095,4095");
    }

    #[test]
    fn big_turns_are_spread_so_every_count_arrives() {
        let mut f = FrontPanel::new(Config::default());
        f.turn(0, OFF_DIAL, 500);
        f.turn(0, OFF_MULTI, -25);
        let mut file = [0u8; 32];
        let mut t = 0;
        let mut dial_moves = Vec::new();
        let mut last = 0u16;
        loop {
            f.step(t);
            apply(&mut file, &drain(&mut f, t));
            let d = u16::from_be_bytes([file[0x18], file[0x19]]);
            if d != last {
                dial_moves.push(d.wrapping_sub(last) as i16);
                last = d;
            }
            match f.next_event_ns() {
                Some(n) => t = n,
                None => break,
            }
        }
        assert_eq!(dial_moves, [200, 200, 100]);
        assert_eq!(file[OFF_MULTI], (-25i32) as u8);
        assert!(t >= 2 * TURN_GAP_NS);
    }

    #[test]
    fn a_full_queue_drops_and_counts() {
        let mut f = FrontPanel::new(Config::default());
        for i in 0..20 {
            f.key(0, 0x0f, 0, i % 2 == 0);
        }
        assert_eq!(f.dropped_frames, 4);
    }
    fn reference_deadline(f: &FrontPanel) -> Option<u64> {
        // The head frame waits on its ready time or on its offset's minimum
        // report time, whichever is later.
        let frame = if f.wire_pos == f.wire_len && f.count > 0 {
            let off = f.queue[f.head][0] as usize;
            let rep = if (OFF_KEYS..=OFF_TOUCH).contains(&off) {
                f.reported_ns[off].map_or(0, |t| t + MIN_REPORT_NS)
            } else {
                0
            };
            f.ready_ns.map(|r| r.max(rep))
        } else {
            None
        };
        [frame, f.turn_due_ns, f.holds.iter().flatten().map(|h| h.due_ns).min()]
            .into_iter()
            .flatten()
            .min()
    }

    fn reference_step(f: &mut FrontPanel, now_ns: u64) {
        for i in 0..HOLD_SLOTS {
            if let Some(h) = f.holds[i]
                && h.due_ns <= now_ns {
                f.holds[i] = None;
                f.fp[h.off] &= !(1 << h.bit);
                f.queue_frame(now_ns, h.off, 1);
            }
        }
        if f.turn_due_ns.is_some_and(|t| t <= now_ns) {
            f.turn_due_ns = None;
            f.turn_step(now_ns);
        }
    }

    #[test]
    fn cached_deadline_and_wire_match_uncached_holds_and_steps() {
        let (mut a, mut b) = (FrontPanel::new(Config::default()), FrontPanel::new(Config::default()));
        let mut state = 0xc075_2f81u64;
        let mut now = 0;
        for i in 0..30_000 {
            state = state.wrapping_mul(6364136223846793005).wrapping_add(1);
            now += state % 2_000_000;
            let off = OFF_KEYS + (state >> 8) as usize % 3;
            let bit = (state >> 16) as u8 & 7;
            match i % 12 {
                0..=3 => {
                    // Replacements move both earlier and later; enough holds
                    // accumulate to exercise full-table refusal as well.
                    let ms = ((state >> 32) % 300) as u32;
                    assert_eq!(a.hold_bit(now, off, bit, ms), b.hold_bit(now, off, bit, ms));
                }
                4 => { a.key(now, off, bit, false); b.key(now, off, bit, false); }
                5 => {
                    a.step(now); reference_step(&mut b, now);
                }
                6 => assert_eq!(a.take_byte(now), b.take_byte(now)),
                7 => { a.cpu_write(now, IDENTIFY); b.cpu_write(now, IDENTIFY); }
                8 => { a.turn(now, OFF_DIAL, 3); b.turn(now, OFF_DIAL, 3); }
                9 => {
                    // A byte write cancels every timed release at that offset.
                    assert_eq!(a.v_write(now, &["0d", "00"]), b.v_write(now, &["0d", "00"]));
                }
                10 if i % 997 == 10 => { a.reset(); b.reset(); }
                _ => {
                    a.step(now + 400_000_000); reference_step(&mut b, now + 400_000_000);
                }
            }
            assert_eq!(a.hold_due_ns, a.holds.iter().flatten().map(|h| h.due_ns).min());
            assert_eq!(a.next_event_ns(), reference_deadline(&b), "step {i}");
            assert_eq!(a.fp, b.fp);
            assert_eq!((a.head, a.count, a.ready_ns), (b.head, b.count, b.ready_ns));
            assert_eq!(a.queue, b.queue);
            assert_eq!(a.qlen, b.qlen);
            assert_eq!(a.wire, b.wire);
            assert_eq!((a.wire_len, a.wire_pos), (b.wire_len, b.wire_pos));
            assert_eq!(a.dropped_frames, b.dropped_frames);
        }
    }

}
