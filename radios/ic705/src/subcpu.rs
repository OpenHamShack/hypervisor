//! The IC-705's sub CPU (IC901, an STM32L051) on SCIF3: the radio-side
//! housekeeper that reports the sixteen front keys, nine analogue readings
//! (ALC, Vd, the DC-input sense...) and its own version strings.
//!
//! Written from the documentation (icom-docs ic705/front-panel.md, "The
//! sub-CPU report"; common/links/front-panel.md, "The sub-CPU link";
//! icom-emu machines/ic705/notes/bring-up.md, gates 3 and 15) and from the
//! QEMU machine's link as 705E140 sees it (the reference trace, notes/
//! ic705.md). None of icom-emu's subcpu.c was read.
//!
//! The link, as the firmware drives it:
//! - SCIF3 clock-synchronous (SMR 0x80), the main CPU the clock master.
//! - Main to sub: the CPU pulls P7_11 low to ask, waits for the sub CPU to
//!   drop SCACK (P7_9) in acknowledgement, sends a frame by DMA (ch15 into
//!   FTDR) and lets P7_11 go. Frames are `FC offset data.. FE` (and `FB ..
//!   FE`), with `FF n` standing for a byte n + 0xF0. Callers can wait for
//!   DMA/TEND, first data and receive completion; see notes/ic705-subcpu.md.
//! - Sub to main: `FC offset values.. FE`, copied into the status mirror
//!   at 0x20499553 only at the terminator. Reset and command replies carry
//!   a complete snapshot, as do ordinary reports when the master listens.
//!   The main CPU supplies the clock with RE enabled and takes a byte per
//!   RXI. No reception or interrupt is fabricated with RE/RIE disabled.
//!
//! What the block must hold for 705E140 to accept the sub CPU (bring-up.md,
//! "Sub CPU accepted"): bytes 3-8 "120E00" and 9-14 "101E00", which it
//! formats as "1.20-E00" (checked against its own region) and "1.01-E00"
//! ("0.00-000" reads as "sub CPU not operating normally"). The readings
//! are 14-bit values as two 7-bit bytes from byte 31; the sixth (Vd) at
//! 379 reads 7.4 V, the seventh at 150 keeps transmit allowed (<= 6 or
//! >= 983 greys the TX icon), the eighth at 0 means battery power. Byte 0
//! > is 0x39, as BI1BIF's J1.40 trace and the QEMU machine have it; its
//! > meaning is not known. Keys are bytes 51 and 52, a bit each, set while
//! > held.

pub const LEN: usize = 54;
/// Keys: byte 51 bit n is key n, byte 52 bit n key 8 + n.
pub const KEYS_AT: usize = 51;

/// The firmware's own byte 0, as the real part sends it (meaning unknown).
const BYTE0: u8 = 0x39;

/// Minimum injected request-to-acknowledgement delay in stress mode.
const ACK_MIN_NS: u64 = 500;

/// One complete background refresh about twenty times a second, matching
/// the former per-byte pass cadence. Commands and key changes expedite it.
pub const FRAME_NS: u64 = 50_000_000;

/// The least time a key is reported held. A press and its release that
/// come closer together than this (hv takes fpctl lines at its 10 Hz
/// housekeeping tick, so a quick tap on a stream-deck controller arrived
/// as `key MENU 1` and `key MENU 0` at one guest instant) would otherwise
/// never be reported at all: this block carries a key's level, not its
/// edges, so the release overwrote the press before any frame carried
/// it, and the 705 ignored every quick tap. 100 ms is a short finger's
/// press, and well past the firmware's own debounce of the 2 ms reads.
pub const MIN_HOLD_NS: u64 = 100_000_000;

#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct SubCpu {
    pub status: [u8; LEN],
    /// When the next status snapshot can be sent.
    next_ns: u64,
    /// The main CPU's request line (P7_11, low = asking).
    request: bool,
    receiving_command: bool,
    /// High while ready, low after acknowledging a fresh request. A
    /// completed frame returns it high until the next request edge; a
    /// held request must not consume a second acknowledgement on a timer.
    scack: bool,
    ack_ns: Option<u64>,
    /// Bytes of the frame the main CPU is sending.
    rx: [u8; 64],
    rx_len: usize,
    in_frame: bool,
    esc: bool,
    pub frames_from_cpu: u64,
    pub frames_to_cpu: u64,
    /// When the whole block had first gone out, for the report.
    pub first_pass_ns: Option<u64>,
    now_ns: u64,
    /// The last power-state report (`FC 02 xx FE`): 04 early, 05, then 15
    /// once up (bring-up.md, "POWER key and power-off").
    pub power_state: Option<u8>,
    /// Per key: when it went down, and the release it owes once it has
    /// been down MIN_HOLD_NS.
    down_at: [u64; 16],
    release_due: u16,
    stress: Option<Stress>,
}

/// Conservative test ceilings, inside the driver's 200 us handshake,
/// 2 ms data-ready windows. Receive has a 50 us rearm timer, not an
/// abort timeout. The CPU owns the byte clock, which is not randomized.
/// These are model policy,
/// not measurements of the STM32. A complete snapshot removes the old
/// dependency on an identity burst during the caller's settling interval.
/// Keep the acknowledgement in the microsecond range of the reference
/// link, leaving the rest of the 200 us window for main-CPU service.
/// Stress varies it and regularly selects this ceiling.
pub const STRESS_ACK_NS: u64 = 5_000;
pub const STRESS_REPLY_NS: u64 = 500_000;
pub const STRESS_FRAME_NS: u64 = 75_000_000;

#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
struct Stress {
    rng: u64,
    samples: u64,
    maxima: [u64; 3],
}
impl Stress {
    fn delay(&mut self, kind: usize, lo: u64, hi: u64) -> u64 {
        self.rng ^= self.rng << 13;
        self.rng ^= self.rng >> 7;
        self.rng ^= self.rng << 17;
        self.samples += 1;
        // Regularly exercise the ceiling too, without probabilistic coverage.
        let delay = if self.samples.is_multiple_of(8) {
            hi
        } else {
            lo + self.rng % (hi - lo + 1)
        };
        self.maxima[kind] = self.maxima[kind].max(delay);
        delay
    }
}

/// A 14-bit reading as the block carries it: high 7 bits, low 7 bits.
const fn reading(v: u16) -> [u8; 2] {
    [(v >> 7) as u8 & 0x7f, v as u8 & 0x7f]
}

impl Default for SubCpu {
    fn default() -> Self {
        Self::new()
    }
}

impl SubCpu {
    pub fn new() -> SubCpu {
        let mut status = [0u8; LEN];
        status[0] = BYTE0;
        status[3..9].copy_from_slice(b"120E00");
        status[9..15].copy_from_slice(b"101E00");
        // The readings from byte 31, two bytes each: (index, value).
        for (i, v) in [(5, 379u16), (6, 150)] {
            let at = 31 + 2 * i;
            status[at..at + 2].copy_from_slice(&reading(v));
        }
        SubCpu {
            status,
            next_ns: 0,
            request: false,
            receiving_command: false,
            scack: true,
            ack_ns: None,
            rx: [0; 64],
            rx_len: 0,
            in_frame: false,
            esc: false,
            frames_from_cpu: 0,
            frames_to_cpu: 0,
            first_pass_ns: None,
            now_ns: 0,
            power_state: None,
            down_at: [0; 16],
            release_due: 0,
            stress: None,
        }
    }

    /// Enable reproducible latency injection before the first board service.
    /// It changes only timing; frame contents and guest firmware are untouched.
    pub fn set_stress(&mut self, seed: u64) {
        self.stress = Some(Stress {
            rng: seed.max(1),
            samples: 0,
            maxima: [0; 3],
        });
    }

    /// The firmware version reported from now on, as an update header
    /// names it: "1.20-E00" puts "120E00" in bytes 3-8, which the main
    /// program formats back and compares with the one it was built with.
    /// Anything not of that shape changes nothing.
    pub fn set_version(&mut self, version: &str) {
        let v = version.as_bytes();
        let digit = |i: usize| v.get(i).is_some_and(u8::is_ascii_digit);
        if v.len() == 8 && v[1] == b'.' && v[4] == b'-' && [0, 2, 3, 6, 7].into_iter().all(digit) {
            self.status[3..9].copy_from_slice(&[v[0], v[2], v[3], v[5], v[6], v[7]]);
        }
    }

    /// Report the same firmware version built for another region ('E'
    /// or 'J'). Japanese updates carry no sub CPU image and leave its
    /// header field empty, as the radio keeps the sub CPU's own program;
    /// their main programs want it built for 'J'.
    pub fn set_region(&mut self, region: u8) {
        self.status[6] = region;
    }

    pub fn stress_stats(&self) -> Option<(u64, [u64; 3])> {
        self.stress.as_ref().map(|s| (s.samples, s.maxima))
    }

    fn delay(&mut self, kind: usize, normal: u64, lo: u64, hi: u64) -> u64 {
        self.stress
            .as_mut()
            .map_or(normal, |s| s.delay(kind, lo, hi))
    }

    /// SCACK (P7_9) at guest time `now_ns`: high while idle, low to
    /// acknowledge a fresh request; high again once its frame is complete.
    pub fn scack(&self, now_ns: u64) -> bool {
        match self.ack_ns {
            Some(t) if now_ns >= t => false,
            _ => self.scack,
        }
    }

    /// P7_11 as the CPU drives it (low = request). A falling edge is
    /// acknowledged at once (or after the stress delay); a release makes
    /// SCACK ready and cancels any unobserved acknowledgement.
    pub fn set_request_line(&mut self, high: bool) {
        self.set_request_line_at(self.now_ns, high);
    }

    pub fn set_request_line_at(&mut self, now_ns: u64, high: bool) {
        let asking = !high;
        if asking && !self.request {
            self.receiving_command = true;
            let delay = self.delay(0, 0, ACK_MIN_NS, STRESS_ACK_NS);
            self.scack = delay != 0;
            self.ack_ns = (delay != 0).then_some(now_ns + delay);
        } else if !asking {
            self.receiving_command = false;
            self.scack = true;
            self.ack_ns = None;
        }
        self.request = asking;
    }

    /// Key `n` (0-15) held or released.
    /// Key `n` (0-15) held or released at guest time `now_ns`. A release
    /// sooner than [`MIN_HOLD_NS`] after the press takes effect then.
    pub fn key(&mut self, now_ns: u64, n: usize, down: bool) {
        if down {
            self.release_due &= !(1 << n);
            if !self.key_down(n) {
                self.down_at[n] = now_ns;
            }
        } else if self.key_down(n) && now_ns < self.down_at[n] + MIN_HOLD_NS {
            self.release_due |= 1 << n;
            return;
        }
        self.set_key(n, down);
    }

    fn set_key(&mut self, n: usize, down: bool) {
        let (byte, bit) = (KEYS_AT + n / 8, n % 8);
        self.next_ns = self.next_ns.min(self.now_ns);
        if down {
            self.status[byte] |= 1 << bit;
        } else {
            self.status[byte] &= !(1 << bit);
        }
    }

    /// The releases that were owed and are now due.
    fn releases(&mut self, now_ns: u64) {
        for n in 0..16 {
            if self.release_due & (1 << n) != 0 && now_ns >= self.down_at[n] + MIN_HOLD_NS {
                self.release_due &= !(1 << n);
                self.now_ns = now_ns;
                self.set_key(n, false);
            }
        }
    }

    pub fn key_down(&self, n: usize) -> bool {
        self.status[KEYS_AT + n / 8] & (1 << (n % 8)) != 0
    }

    /// Reading `i` (0-8) to `v` (14 bits).
    pub fn set_reading(&mut self, i: usize, v: u16) {
        let at = 31 + 2 * i;
        self.status[at..at + 2].copy_from_slice(&reading(v));
    }

    /// A byte the CPU sent.
    pub fn cpu_byte(&mut self, now_ns: u64, b: u8) {
        match b {
            0xfb | 0xfc => {
                self.in_frame = true;
                self.receiving_command = true;
                self.esc = false;
                self.rx_len = 0;
                self.rx[0] = b;
                self.rx_len = 1;
            }
            0xfe if self.in_frame => {
                self.in_frame = false;
                self.receiving_command = false;
                self.frames_from_cpu += 1;
                if self.rx[0] == 0xfc && self.rx_len == 3 && self.rx[1] == 0x02 {
                    self.power_state = Some(self.rx[2]);
                }
                // Finishing this command is not a new request. Stay ready
                // even if TX cleanup/release is serviced much later.
                self.scack = true;
                self.ack_ns = None;
                self.next_ns = now_ns + self.delay(1, 0, 0, STRESS_REPLY_NS);
            }
            0xff if self.in_frame => self.esc = true,
            _ if self.in_frame && self.rx_len < self.rx.len() => {
                let v = if self.esc { b.wrapping_add(0xf0) } else { b };
                self.esc = false;
                self.rx[self.rx_len] = v;
                self.rx_len += 1;
            }
            _ => {}
        }
    }

    /// The next frame for the CPU if one is due at `now_ns`, encoded.
    /// Returns the bytes and their count.
    pub fn frame(&mut self, now_ns: u64) -> Option<([u8; 2 * LEN + 3], usize)> {
        self.releases(now_ns);
        if !self.can_report() || now_ns < self.next_ns {
            return None;
        }
        self.now_ns = now_ns;
        let mut out = [0; 2 * LEN + 3];
        out[0] = 0xfc;
        out[1] = 0;
        let mut n = 2;
        // Every read ends at its first terminator. Keep complete status
        // together, including unsolicited reports. A four-byte report can
        // finish before the driver's 50 us receive-rearm compare; a new
        // sender can then inherit that compare during its acknowledge wait.
        // A full snapshot spans the rearm at the real SCIF byte rate.
        for &v in &self.status {
            if v >= 0xfb {
                out[n] = 0xff;
                out[n + 1] = v - 0xf0;
                n += 2;
            } else {
                out[n] = v;
                n += 1;
            }
        }
        out[n] = 0xfe;
        n += 1;
        self.first_pass_ns.get_or_insert(now_ns);
        let interval = self.delay(2, FRAME_NS, FRAME_NS, STRESS_FRAME_NS);
        self.next_ns = now_ns + interval;
        self.frames_to_cpu += 1;
        Some((out, n))
    }

    /// The clock master has requested the command direction. Do not race
    /// unsolicited status against its handshake/TX busy state.
    pub fn can_report(&self) -> bool {
        !self.request && !self.receiving_command
    }

    /// Active-low P5_4: the firmware waits for this before starting a read.
    /// Availability precedes RE. Once the frame is loaded, Board includes
    /// its entire SCIF backlog, until the terminator is drained. Only then
    /// can availability clear until the next snapshot is due.
    pub fn data_ready(&self, now_ns: u64) -> bool {
        self.can_report() && now_ns >= self.next_ns
    }

    /// Data availability has its own deadline even while the master has
    /// disabled RE. It must not depend on a frame being clocked into SCIF.
    pub fn ready_event_ns(&self, now_ns: u64) -> Option<u64> {
        (self.can_report() && now_ns < self.next_ns).then_some(self.next_ns)
    }

    pub fn next_event_ns(&self) -> u64 {
        self.next_ns
    }

    /// The acknowledgement deadline is independent of receive room and
    /// status cadence. Port reads observe the pin; they do not service it.
    pub fn ack_event_ns(&self) -> Option<u64> {
        self.ack_ns.filter(|_| self.scack)
    }

    /// Apply a due drop, so the pending event clears once it has fired.
    pub fn settle(&mut self, now_ns: u64) {
        if self.ack_ns.is_some_and(|t| now_ns >= t) {
            self.scack = false;
            self.ack_ns = None;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn decode(frame: &[u8]) -> (usize, Vec<u8>) {
        assert_eq!(frame[0], 0xfc);
        assert_eq!(frame[frame.len() - 1], 0xfe);
        let mut values = Vec::new();
        let mut escaped = false;
        for &b in &frame[2..frame.len() - 1] {
            if escaped {
                values.push(b + 0xf0);
                escaped = false;
            } else if b == 0xff {
                escaped = true;
            } else {
                assert!(b < 0xfb);
                values.push(b);
            }
        }
        assert!(!escaped);
        (frame[1] as usize, values)
    }

    #[test]
    fn reset_and_command_snapshots_complete_the_entire_mirror_in_one_receive() {
        let mut s = SubCpu::new();
        let (f, n) = s.frame(0).unwrap();
        assert_eq!(decode(&f[..n]), (0, s.status.to_vec()));
        for k in 1..20 { s.frame(k * FRAME_NS); }
        let t = 20 * FRAME_NS;
        for b in [0xfc, 2, 4, 0xfe] { s.cpu_byte(t, b); }
        let (f, n) = s.frame(t).unwrap();
        assert_eq!(decode(&f[..n]), (0, s.status.to_vec()));
        let (f, n) = s.frame(s.next_event_ns()).unwrap();
        assert_eq!(decode(&f[..n]), (0, s.status.to_vec()));
    }

    /// What a release names reaches the main CPU in the very next
    /// snapshot; a malformed name, or a region alone, changes only what it
    /// must.
    #[test]
    fn the_reported_version_is_the_one_a_release_names() {
        let mut s = SubCpu::new();
        let reported = |s: &mut SubCpu| {
            let (f, n) = s.frame(s.next_event_ns()).unwrap();
            decode(&f[..n]).1[3..15].to_vec()
        };
        s.set_version("1.19-E00");
        assert_eq!(reported(&mut s), b"119E00101E00");
        for bad in ["", "1.19", "1.19-E0", "1x19-E00", "1.1a-E00", "1.19-E0x"] {
            s.set_version(bad);
        }
        assert_eq!(reported(&mut s), b"119E00101E00");
        let mut s = SubCpu::new();
        s.set_region(b'J');
        assert_eq!(reported(&mut s), b"120J00101E00");
    }

    #[test]
    fn a_snapshot_escapes_every_byte_without_overflow_or_early_termination() {
        let mut s = SubCpu::new();
        for (i, b) in s.status.iter_mut().enumerate() { *b = 0xfb + (i % 5) as u8; }
        let (f, n) = s.frame(0).unwrap();
        assert_eq!(n, 2 * LEN + 3);
        assert_eq!(decode(&f[..n]), (0, s.status.to_vec()));
    }

    #[test]
    fn a_held_request_never_creates_a_phantom_acknowledgement() {
        for seed in 0..=256 {
            let mut s = SubCpu::new();
            if seed != 0 { s.set_stress(seed); }
            let mut t = 0;
            for _ in 0..3 {
                assert!(s.scack(t), "ready before a fresh request");
                s.set_request_line_at(t, false);
                t += STRESS_ACK_NS;
                s.settle(t);
                assert!(!s.scack(t), "acknowledged within a quarter of the budget");
                for b in [0xfc, 1, 2, 0xfe] { s.cpu_byte(t, b); }
                t += 1_000_000;
                s.settle(t);
                assert!(s.scack(t), "ready remains visible after delayed TX cleanup");
                assert_eq!(s.ack_event_ns(), None);
                assert!(s.frame(t).is_none(), "no report until the request is released");
                s.set_request_line_at(t, true);
            }
        }
    }

    #[test]
    fn releasing_a_request_cancels_its_pending_acknowledgement() {
        let mut s = SubCpu::new();
        s.set_stress(8);
        s.set_request_line_at(0, false);
        let due = s.ack_event_ns().unwrap();
        s.set_request_line_at(due - 1, true);
        s.settle(due + 1_000_000);
        assert!(s.scack(due + 1_000_000));
        assert_eq!(s.ack_event_ns(), None);
        assert!(s.can_report());
    }

    #[test]
    fn a_key_change_expedites_a_complete_snapshot() {
        let mut s = SubCpu::new();
        s.frame(0).unwrap();
        s.key(0, 3, true);
        let (f, n) = s.frame(0).unwrap();
        assert_eq!(decode(&f[..n]), (0, s.status.to_vec()));
        assert!(s.key_down(3));
    }

    #[test]
    fn a_tap_shorter_than_a_frame_is_still_reported_held() {
        // A press and release at one instant, as a stream controller's
        // quick tap reaches hv's fpctl at its 10 Hz tick.
        let mut s = SubCpu::new();
        s.frame(0).unwrap();
        let t0 = 10 * FRAME_NS;
        s.key(t0, 3, true);
        s.key(t0, 3, false);
        assert!(s.key_down(3), "held until it has been down MIN_HOLD_NS");
        let (f, n) = s.frame(t0).unwrap();
        assert_eq!(decode(&f[..n]).1[KEYS_AT], 0x08, "the press goes out");
        // Every frame until MIN_HOLD_NS carries it held; then the release,
        // ahead of the pass.
        let mut t = t0;
        let mut seen = None;
        while seen.is_none() && t < t0 + MIN_HOLD_NS + 4 * FRAME_NS {
            t += FRAME_NS;
            if let Some((f, n)) = s.frame(t) {
                let key = decode(&f[..n]).1[KEYS_AT];
                {
                    if key == 0 {
                        seen = Some((t, key));
                    } else {
                        assert!(t < t0 + MIN_HOLD_NS, "held only until MIN_HOLD_NS");
                    }
                }
            }
            if t < t0 + MIN_HOLD_NS {
                assert!(s.key_down(3), "{t}");
            }
        }
        let (at, v) = seen.expect("the release's frame");
        let seen = Some(v);
        assert!(
            at >= t0 + MIN_HOLD_NS && at < t0 + MIN_HOLD_NS + 2 * FRAME_NS,
            "{at}"
        );
        assert_eq!(seen, Some(0), "and the release goes out ahead of the pass");
    }

    #[test]
    fn a_held_key_releases_at_once_and_a_new_press_cancels_an_owed_release() {
        let mut s = SubCpu::new();
        s.key(0, 7, true);
        s.key(MIN_HOLD_NS, 7, false);
        assert!(!s.key_down(7), "held long enough: released at once");
        s.key(MIN_HOLD_NS, 7, true);
        s.key(MIN_HOLD_NS + 1, 7, false);
        s.key(MIN_HOLD_NS + 2, 7, true);
        s.frame(3 * MIN_HOLD_NS);
        assert!(
            s.key_down(7),
            "pressed again: the owed release is forgotten"
        );
    }

    #[test]
    fn availability_clears_after_a_snapshot_until_the_next_one_is_due() {
        let mut s = SubCpu::new();
        s.set_stress(1);
        for b in [0xfc, 2, 4, 0xfe] {
            s.cpu_byte(0, b);
        }
        let due = s.next_event_ns();
        assert!(!s.data_ready(due - 1));
        assert!(s.frame(due).is_some());
        assert!(s.next_event_ns() > due);
        assert!(!s.data_ready(due + 1), "next snapshot is not due yet");
        assert!(s.data_ready(s.next_event_ns()));
    }

    #[test]
    fn requesting_the_command_direction_holds_unsolicited_status_until_completion() {
        let mut s = SubCpu::new();
        s.set_stress(8);
        s.set_request_line_at(0, false);
        assert!(!s.can_report());
        assert!(!s.data_ready(1_000_000));
        assert!(s.frame(1_000_000).is_none());
        for b in [0xfc, 2, 4, 0xfe] {
            s.cpu_byte(1_000_000, b);
        }
        assert!(!s.can_report(), "wait for TX cleanup to release the request");
        s.set_request_line_at(1_000_000, true);
        assert!(s.can_report());
        assert!(s.frame(s.next_event_ns()).is_some());
    }

    #[test]
    fn special_control_refreshes_the_snapshot_after_driver_restart() {
        let mut s = SubCpu::new();
        let mut t = 0;
        for _ in 0..9 {
            s.frame(t).unwrap();
            t = s.next_event_ns();
        }
        // Synthetic special-control payload; only framing matters here.
        for b in [0xfb, 1, 1, 0xfe] {
            s.cpu_byte(t, b);
        }
        let (f, n) = s.frame(t).unwrap();
        assert_eq!(decode(&f[..n]), (0, s.status.to_vec()));
    }

    #[test]
    fn repeated_commands_preserve_status_freshness() {
        let mut s = SubCpu::new();
        let mut seen = [false; LEN];
        let mut t = 0;
        let mut command_at = 0;
        while t < 500_000_000 {
            if t >= command_at {
                for b in [0xfc, 2, 4, 0xfe] {
                    s.cpu_byte(t, b);
                }
                command_at += 2_000_000;
            }
            if let Some((f, _n)) = s.frame(t) {
                let (_, values) = decode(&f[.._n]);
                for off in f[1] as usize..f[1] as usize + values.len() { seen[off] = true; }
            }
            t = s.next_event_ns().min(command_at).max(t + 1);
        }
        assert!(
            seen.iter().all(|&v| v),
            "all versions, sensors and keys must progress"
        );
        assert!(s.first_pass_ns.is_some());
    }

    #[test]
    // The second bound of each pair is the absolute window the SUB must
    // honour even if the STRESS_* constants are loosened later.
    #[allow(clippy::redundant_comparisons)]
    fn seeded_stress_respects_all_windows_including_escaped_receive_frames() {
        for seed in 1..=256 {
            let mut s = SubCpu::new();
            s.set_stress(seed);
            s.set_request_line_at(0, false);
            let ack = s.ack_event_ns().unwrap();
            assert!(ack <= STRESS_ACK_NS && ack < 200_000);
            s.settle(ack);
            assert!(!s.scack(ack));
            s.set_request_line_at(ack, true);
            s.status[1] = 0xfd; // Exercise escaping inside the snapshot too.
            for b in [0xfc, 2, 4, 0xfe] {
                s.cpu_byte(ack, b);
            }
            let start = ack;
            let t = s.next_event_ns();
            assert!(t - start <= STRESS_REPLY_NS && t - start < 2_000_000);
            let (frame, n) = s.frame(t).unwrap();
            assert_eq!(decode(&frame[..n]), (0, s.status.to_vec()));
            assert!(t - start < 2_000_000);
            assert!(s.stress_stats().unwrap().0 >= 3);
        }
    }

    #[test]
    fn ordinary_and_key_reports_also_span_the_receive_rearm() {
        let mut s = SubCpu::new();
        s.frame(0).unwrap();
        s.status[20] = 0xfd;
        let (f, n) = s.frame(FRAME_NS).unwrap();
        assert_eq!(decode(&f[..n]), (0, s.status.to_vec()));
        assert!(n as u64 * 4_000 > 50_000, "no stale RX rearm can reach the next command");
        s.key(FRAME_NS, 8, true);
        let (f, n) = s.frame(FRAME_NS).unwrap();
        assert_eq!(decode(&f[..n]).1[KEYS_AT + 1], 1);
        assert!(n as u64 * 4_000 > 50_000);
    }
}
