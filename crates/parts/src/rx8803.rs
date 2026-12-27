//! The Epson RX-8803LC real-time clock, an I2C target: the IC-7300's IC351
//! on RIIC1 at 0x32 (the IC-9700 has one too). Ported from icom-emu's
//! hw/parts/rx8803.c, with the RX-8803 register and timing corrections
//! sourced below. The firmware reads 00h-06h (at boot, then on each update
//! interrupt) and checks each is valid BCD, so a clock that never answers, or answers garbage, sends it
//! down its correction path.
//!
//! Time is passed in, never read from a host clock: the model is told the
//! Unix time that corresponds to some guest time (`new`, `set_unix_time`)
//! and counts from there on the guest's clock, which every call carries.
//! icom-emu read the host's wall clock at each read instead, which under
//! -icount let the radio's seconds pass at wall speed while the rest of the
//! machine ran slower. On the Pi the glue gives it whatever it knows (a
//! build-time stamp, NTP once there is a network).
//!
//! One deliberate difference: writing the time registers sets the clock,
//! as on the chip, so the radio's own SET > Time works. icom-emu threw the
//! write away at the next read, which was harmless with the host's clock
//! behind it and is not when this is the only clock the board has. The
//! RX-8803 time writes take effect at the data byte; only a seconds write
//! restarts the divider. RESET stops counting and clears the fraction,
//! preserving the calendar, until explicitly released. Bank 10h adds a
//! live read-only BCD hundredths counter and aliases the basic registers.
//! V: Epson ETM34E-06 §§8.1.3, 8.2.7(5), 8.4.2, 8.6.4 and 8.10;
//! E1.50 driver PCs and specification limits: notes/ic9700-lowbits.md.
//!
//! Also modelled: the update interrupt (/INT low for about 7.8 ms on each
//! second, or each minute with USEL, while UIE is set, and the UF flag),
//! which the IC-9700 (IRQ4) and the IC-7300 (IRQ1, on P1_1) both wait on:
//! icom-emu's note that the IC-7300 left /INT unconnected was wrong, and
//! with it unwired the 7300's clock stood still after its boot read. VLF
//! (voltage low) always reads 0: a freshly started radio should never look
//! like one whose clock lost power. Alarm, timer, capture/event and offset
//! functions remain storage; there is no electrical CE or backup model.
//!
//! UF records updates even with UIE clear. Clearing UIE cancels an active
//! update pulse immediately (RX-8803 application manual, section 8.4).

pub const I2C_ADDR: u8 = 0x32;

/// Where a chip of this family keeps things. The RX-8803's basic bank is
/// 00h-0Fh; the RX8130CE (the IC-705's) has the same calendar, extension,
/// flag and control registers 10h higher, in a 40h-byte map
/// (`parts::rx8130`). RX-8803-specific RESET and bank behavior does not
/// apply to that layout.
#[derive(Clone, Copy, Debug)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Layout {
    /// Address space size; RX-8803 auto-increment wraps within each bank.
    pub regs: usize,
    /// Seconds; minutes, hours, week, day, month and year follow.
    pub sec: usize,
    pub ext: usize,
    pub flag: usize,
    pub ctrl: usize,
}

pub const RX8803: Layout = Layout { regs: 0x30, sec: 0x00, ext: 0x0d, flag: 0x0e, ctrl: 0x0f };

const REGS: usize = 0x40;
const FLAG_VLF: u8 = 1 << 1;
const FLAG_UF: u8 = 1 << 5;
const EXT_USEL: u8 = 1 << 5;
const CTRL_UIE: u8 = 1 << 5;
const CTRL_RESET: u8 = 1;

const NS: u64 = 1_000_000_000;
/// The update interrupt's low time (tRTN, about 7.8 ms per the datasheet
/// for the per-second case). Nothing traced depends on the exact width.
pub const INT_LOW_NS: u64 = 7_812_500;

#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 2))]
pub struct Rx8803 {
    l: Layout,
    regs: [u8; REGS],
    ptr: usize,
    addr_byte: bool,
    /// The clock: Unix time `base_unix` at guest time `base_ns`.
    base_unix: i64,
    base_ns: u64,
    time_written: bool,
    /// Last supplied bus time, for callers using the untimed byte API.
    bus_ns: u64,
    /// Whole-second origin of the calendar latched for a write. Keeping
    /// the register bytes until the transfer ends permits e.g. changing
    /// Nov 22 to Jan 31 without normalizing the intermediate Nov 31.
    write_base_ns: u64,
    /// The last update edge handled, in guest ns.
    last_edge_ns: u64,
    int_low_until_ns: u64,
    /// The latest time `step` was given: a pulse that ended before it is
    /// no longer an event.
    stepped_ns: u64,
    /// Times the guest has set the clock (its SET > Time, or the firmware
    /// correcting it): whoever else sets it (hv's network time) can tell
    /// the radio's own setting from its own, and keep the radio's offset.
    pub writes: u32,
    /// Times the guest has read the time (a START for read): whether a
    /// change made from outside can show on the radio at all.
    pub reads: u32,
}

impl Rx8803 {
    /// A clock reading `unix` seconds at guest time `now_ns`.
    pub fn new(now_ns: u64, unix: i64) -> Rx8803 {
        Self::with_layout(RX8803, now_ns, unix)
    }

    /// Another chip of the family (`parts::rx8130`).
    pub fn with_layout(l: Layout, now_ns: u64, unix: i64) -> Rx8803 {
        let mut r = Rx8803 {
            l,
            regs: [0; REGS],
            ptr: 0,
            addr_byte: false,
            base_unix: unix,
            base_ns: now_ns,
            time_written: false,
            bus_ns: now_ns,
            write_base_ns: now_ns,
            last_edge_ns: now_ns,
            int_low_until_ns: 0,
            stepped_ns: now_ns,
            writes: 0,
            reads: 0,
        };
        r.capture(now_ns);
        r
    }

    /// Registers to power-on values; the time keeps running (it is the
    /// chip's battery-backed counter, not the radio's).
    pub fn reset(&mut self, now_ns: u64) {
        if self.stopped() {
            self.base_ns = now_ns;
        }
        self.regs = [0; REGS];
        self.ptr = 0;
        self.addr_byte = false;
        self.time_written = false;
        self.bus_ns = now_ns;
        self.write_base_ns = now_ns;
        self.int_low_until_ns = 0;
        self.last_edge_ns = now_ns;
        self.stepped_ns = now_ns;
        self.capture(now_ns);
    }

    /// Set the clock from outside (NTP, a stamp).
    pub fn set_unix_time(&mut self, now_ns: u64, unix: i64) {
        self.base_unix = unix;
        self.base_ns = now_ns;
    }

    /// Set the clock to `unix_ns` (Unix time in nanoseconds) at guest time
    /// `now_ns`, keeping the fraction: the seconds then turn over when the
    /// real ones do, where `set_unix_time` would start a whole second at
    /// `now_ns` and leave the clock up to a second behind. A time with no
    /// whole second yet behind it at `now_ns` (only at guest time 0) starts
    /// at the next second.
    pub fn set_unix_ns(&mut self, now_ns: u64, unix_ns: i128) {
        let secs = unix_ns.div_euclid(NS as i128) as i64;
        let frac = unix_ns.rem_euclid(NS as i128) as u64;
        if let Some(base) = now_ns.checked_sub(frac) {
            self.set_unix_time(base, secs);
        } else {
            self.set_unix_time(now_ns + (NS - frac), secs + 1);
        }
    }

    /// Unix time at guest time `now_ns`.
    pub fn unix_time(&self, now_ns: u64) -> i64 {
        self.base_unix + if self.stopped() { 0 } else { (now_ns.saturating_sub(self.base_ns) / NS) as i64 }
    }

    fn is_rx8803(&self) -> bool {
        self.l.sec == RX8803.sec && self.l.ctrl == RX8803.ctrl
    }

    fn stopped(&self) -> bool {
        self.is_rx8803() && self.regs[self.l.ctrl] & CTRL_RESET != 0
    }

    fn fraction_ns(&self, now_ns: u64) -> u64 {
        if self.stopped() { 0 } else { now_ns.saturating_sub(self.base_ns) % NS }
    }

    // ---- I2C target -----------------------------------------------------

    /// A START (or repeated START) addressed to this chip. The chip latches
    /// the time on any START; a read is the only way to see it.
    pub fn start(&mut self, now_ns: u64, read: bool) {
        self.step(now_ns);
        self.bus_ns = now_ns;
        self.apply_written(now_ns);
        if read || self.is_rx8803() {
            self.capture(now_ns);
        }
        if read {
            self.reads = self.reads.wrapping_add(1);
        } else {
            self.addr_byte = true;
            self.write_base_ns = now_ns - self.fraction_ns(now_ns);
        }
    }

    /// A byte written to the chip; always acknowledged. The first byte of a
    /// write is the register pointer.
    pub fn write(&mut self, byte: u8) -> bool {
        self.write_at(self.bus_ns, byte)
    }

    /// A byte at its bus time (the controllers use this form).
    pub fn write_at(&mut self, now_ns: u64, byte: u8) -> bool {
        self.step(now_ns);
        self.bus_ns = now_ns;
        if self.addr_byte {
            self.ptr = byte as usize % self.l.regs;
            self.addr_byte = false;
            return true;
        }
        let ptr = self.register();
        self.increment();
        // Hundredths and the capture counters are read-only (ETM34E-06
        // §§8.1.3–8.1.4). Event capture itself is not modeled.
        if self.is_rx8803() && matches!(ptr, 0x10 | 0x20 | 0x21) {
            return true;
        }
        let calendar = (self.l.sec..=self.l.sec + 6).contains(&ptr);
        let mut v = byte;
        if ptr == self.l.flag {
            // Flag bits are cleared by writing 0; a 1 leaves them as they are.
            v &= self.regs[self.l.flag];
        }
        if ptr == self.l.ctrl && self.is_rx8803() {
            let was_stopped = self.stopped();
            let stopping = v & CTRL_RESET != 0;
            if stopping && !was_stopped {
                self.base_unix = self.unix_time(now_ns);
            }
            if stopping || was_stopped {
                self.base_ns = now_ns;
                self.write_base_ns = now_ns;
                self.last_edge_ns = now_ns;
                self.int_low_until_ns = 0;
            }
        }
        self.regs[ptr] = v;
        if ptr == self.l.ctrl && v & CTRL_UIE == 0 {
            // UIE controls /INT, not the update event or its sticky flag.
            // Do not let re-enabling UIE resurrect the cancelled pulse.
            self.int_low_until_ns = 0;
        }
        if calendar {
            if self.is_rx8803() {
                if let Some(unix) = self.written_calendar() {
                    if ptr == self.l.sec {
                        self.write_base_ns = now_ns;
                        self.last_edge_ns = now_ns;
                    }
                    self.base_unix = unix;
                    self.base_ns = self.write_base_ns;
                    self.time_written = true;
                }
            } else {
                self.time_written = true;
            }
        }
        true
    }

    /// A byte read from the chip.
    pub fn read(&mut self) -> u8 {
        self.read_at(self.bus_ns)
    }

    pub fn read_at(&mut self, now_ns: u64) -> u8 {
        self.step(now_ns);
        self.bus_ns = now_ns;
        let ptr = self.register();
        let v = if self.is_rx8803() && ptr == 0x10 {
            // Unlike the calendar latch, hundredths keep running during
            // access (ETM34E-06 §8.10).
            bcd((self.fraction_ns(now_ns) / 10_000_000) as u8)
        } else {
            self.regs[ptr]
        };
        self.increment();
        v
    }

    fn register(&self) -> usize {
        if self.is_rx8803() {
            match self.ptr {
                0x11..=0x17 => self.ptr - 0x11,
                0x18..=0x1f => self.ptr - 0x10,
                _ => self.ptr,
            }
        } else {
            self.ptr
        }
    }

    fn increment(&mut self) {
        self.ptr = if self.is_rx8803() {
            (self.ptr & !0x0f) | ((self.ptr + 1) & 0x0f)
        } else {
            (self.ptr + 1) % self.l.regs
        };
    }

    /// The STOP that ends a transaction.
    pub fn stop(&mut self, now_ns: u64) {
        self.step(now_ns);
        self.bus_ns = now_ns;
        self.apply_written(now_ns);
    }

    // ---- the update interrupt ---------------------------------------------

    /// Handle an update edge that has passed by `now_ns` (several passed
    /// count as one: the flag and the pulse are the same either way).
    pub fn step(&mut self, now_ns: u64) {
        self.stepped_ns = self.stepped_ns.max(now_ns);
        if self.stopped() {
            return;
        }
        let Some(edge) = self.last_edge_before(now_ns) else { return };
        if edge <= self.last_edge_ns {
            return;
        }
        self.last_edge_ns = edge;
        self.regs[self.l.flag] |= FLAG_UF;
        if self.regs[self.l.ctrl] & CTRL_UIE != 0 {
            self.int_low_until_ns = edge + INT_LOW_NS;
        }
    }

    /// /INT, open drain, idle high: whether it is pulled low at `now_ns`.
    pub fn int_low(&self, now_ns: u64) -> bool {
        now_ns < self.int_low_until_ns
    }

    /// The next guest time `step` or `int_low` changes anything: the end of
    /// a pulse, or the next update edge while UIE is set.
    pub fn next_event_ns(&self) -> Option<u64> {
        if self.stopped() {
            return None;
        }
        // A pulse's end is an event only until a step has seen it: once it
        // has, returning it would ask to be woken in the past for ever (the
        // IC-9700, the first board to wire /INT, spent 430 ms a second in
        // twelve million timer events that way; the IC-705, 300 ms).
        let pulse = (self.int_low_until_ns > self.last_edge_ns && self.int_low_until_ns > self.stepped_ns).then_some(self.int_low_until_ns);
        let edge = (self.regs[self.l.ctrl] & CTRL_UIE != 0).then(|| self.next_edge_after(self.last_edge_ns));
        [pulse, edge].into_iter().flatten().filter(|&t| t > self.last_edge_ns).min()
    }

    fn per_minute(&self) -> bool {
        self.regs[self.l.ext] & EXT_USEL != 0
    }

    /// The latest whole-second (or whole-minute) edge at or before `t`.
    fn last_edge_before(&self, t: u64) -> Option<u64> {
        let since = t.checked_sub(self.base_ns)?;
        let mut s = since / NS;
        if self.per_minute() {
            let u = self.base_unix + s as i64;
            let back = u.rem_euclid(60) as u64;
            s = s.checked_sub(back)?;
        }
        Some(self.base_ns + s * NS)
    }

    fn next_edge_after(&self, t: u64) -> u64 {
        let since = t.saturating_sub(self.base_ns);
        let s = since / NS + 1;
        let s = if self.per_minute() {
            let u = self.base_unix + s as i64;
            s + ((60 - u.rem_euclid(60)) % 60) as u64
        } else {
            s
        };
        self.base_ns + s * NS
    }

    // ---- the calendar ------------------------------------------------------

    fn capture(&mut self, now_ns: u64) {
        let t = civil(self.unix_time(now_ns));
        let s = self.l.sec;
        self.regs[s] = bcd(t.sec);
        self.regs[s + 1] = bcd(t.min);
        self.regs[s + 2] = bcd(t.hour);
        // One-hot day of week: Sunday 01h, doubling to Saturday 40h.
        self.regs[s + 3] = 1 << t.wday;
        self.regs[s + 4] = bcd(t.day);
        self.regs[s + 5] = bcd(t.month);
        self.regs[s + 6] = bcd((t.year.rem_euclid(100)) as u8);
        self.regs[self.l.flag] &= !FLAG_VLF;
    }

    fn apply_written(&mut self, now_ns: u64) {
        if !self.time_written {
            return;
        }
        self.time_written = false;
        if !self.is_rx8803() {
            let Some(unix) = self.written_calendar() else { return };
            self.base_unix = unix;
            self.base_ns = now_ns;
            self.last_edge_ns = now_ns;
        }
        self.writes = self.writes.wrapping_add(1);
    }

    fn written_calendar(&self) -> Option<i64> {
        let (r, s) = (&self.regs, self.l.sec);
        let f = |i: usize| unbcd(r[s + i]);
        let (Some(sec), Some(min), Some(hour), Some(day), Some(month), Some(yy)) =
            (f(0), f(1), f(2), f(4), f(5), f(6))
        else {
            return None; // invalid calendar behavior is unspecified; keep ours
        };
        if sec > 59 || min > 59 || hour > 23 || !(1..=12).contains(&month) || !(1..=31).contains(&day) {
            return None;
        }
        let days = days_from_civil(2000 + yy as i64, month as u32, day as u32);
        Some(days * 86_400 + hour as i64 * 3600 + min as i64 * 60 + sec as i64)
    }
}

struct Civil {
    year: i64,
    month: u8,
    day: u8,
    hour: u8,
    min: u8,
    sec: u8,
    /// 0 = Sunday.
    wday: u8,
}

fn civil(unix: i64) -> Civil {
    let days = unix.div_euclid(86_400);
    let secs = unix.rem_euclid(86_400);
    let (year, month, day) = civil_from_days(days);
    Civil {
        year,
        month: month as u8,
        day: day as u8,
        hour: (secs / 3600) as u8,
        min: (secs / 60 % 60) as u8,
        sec: (secs % 60) as u8,
        // 1970-01-01 was a Thursday.
        wday: (days + 4).rem_euclid(7) as u8,
    }
}

/// Days since 1970-01-01 to (year, month, day), proleptic Gregorian. Counts
/// in 400-year eras from 0000-03-01, so leap days fall at the end of each
/// year and the month lengths follow a fixed pattern from March.
fn civil_from_days(z: i64) -> (i64, u32, u32) {
    let z = z + 719_468; // days from 0000-03-01 to 1970-01-01
    let era = z.div_euclid(146_097);
    let doe = z.rem_euclid(146_097); // day of era, 0..146096
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365; // 0..399
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100); // 0..365, from March
    let mp = (5 * doy + 2) / 153; // month from March, 0..11
    let day = (doy - (153 * mp + 2) / 5 + 1) as u32;
    let month = if mp < 10 { mp + 3 } else { mp - 9 } as u32;
    let year = yoe + era * 400 + if month <= 2 { 1 } else { 0 };
    (year, month, day)
}

/// The inverse of `civil_from_days`.
fn days_from_civil(y: i64, m: u32, d: u32) -> i64 {
    let y = if m <= 2 { y - 1 } else { y };
    let era = y.div_euclid(400);
    let yoe = y.rem_euclid(400);
    let mp = if m > 2 { m - 3 } else { m + 9 } as i64;
    let doy = (153 * mp + 2) / 5 + d as i64 - 1;
    let doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    era * 146_097 + doe - 719_468
}

fn bcd(v: u8) -> u8 {
    ((v / 10) << 4) | (v % 10)
}

fn unbcd(v: u8) -> Option<u8> {
    let (h, l) = (v >> 4, v & 0xf);
    (h < 10 && l < 10).then_some(h * 10 + l)
}

#[cfg(test)]
mod tests {
    use super::*;
    const FLAG: usize = RX8803.flag;

    const S: u64 = NS;

    /// The firmware's read: pointer 0, repeated START for read, 7 bytes.
    fn read_time(r: &mut Rx8803, now: u64) -> [u8; 7] {
        r.start(now, false);
        r.write(0x00);
        r.start(now, true);
        let mut b = [0; 7];
        for x in &mut b {
            *x = r.read();
        }
        r.stop(now);
        b
    }

    fn write_regs(r: &mut Rx8803, now: u64, at: u8, bytes: &[u8]) {
        r.start(now, false);
        r.write(at);
        for &b in bytes {
            assert!(r.write(b));
        }
        r.stop(now);
    }

    // 2026-11-22 13:45:58 UTC, a Sunday.
    const T0: i64 = 1_795_355_158;

    #[test]
    fn reads_bcd_calendar_from_the_given_time() {
        let mut r = Rx8803::new(5 * S, T0);
        assert_eq!(read_time(&mut r, 5 * S), [0x58, 0x45, 0x13, 0x01, 0x22, 0x11, 0x26]);
        // Three guest seconds later, across the minute.
        assert_eq!(read_time(&mut r, 8 * S + 1), [0x01, 0x46, 0x13, 0x01, 0x22, 0x11, 0x26]);
    }

    #[test]
    fn calendar_edges() {
        for (unix, want) in [
            (0, [0x00, 0x00, 0x00, 0x10, 0x01, 0x01, 0x70]),           // Thursday
            (951_782_400, [0x00, 0x00, 0x00, 0x04, 0x29, 0x02, 0x00]), // 2000-02-29, a Tuesday
            (4_102_444_799, [0x59, 0x59, 0x23, 0x10, 0x31, 0x12, 0x99]), // 2099-12-31
        ] {
            let mut r = Rx8803::new(0, unix);
            assert_eq!(read_time(&mut r, 0), want, "{unix}");
        }
        for d in [-800_000i64, -1, 0, 59, 60, 10_957, 2_932_896] {
            let (y, m, dd) = civil_from_days(d);
            assert_eq!(days_from_civil(y, m, dd), d);
        }
    }

    #[test]
    fn set_from_outside_keeps_the_fraction_and_does_not_count_as_a_write() {
        let mut r = Rx8803::new(0, T0);
        // At guest 10.3 s, the real time is T0 + 100.9 s.
        r.set_unix_ns(10 * S + 300_000_000, (T0 as i128 + 100) * S as i128 + 900_000_000);
        assert_eq!(r.unix_time(10 * S + 300_000_000), T0 + 100);
        // 0.1 s later the real second turns over, and so does the clock.
        assert_eq!(r.unix_time(10 * S + 399_999_999), T0 + 100);
        assert_eq!(r.unix_time(10 * S + 400_000_000), T0 + 101);
        assert_eq!(read_time(&mut r, 10 * S + 400_000_000)[0], bcd_sec(T0 + 101));
        assert_eq!(r.writes, 0);
        // Before a whole second has passed on the guest's clock: from the next second.
        let mut r = Rx8803::new(0, T0);
        r.set_unix_ns(100, T0 as i128 * S as i128 + 500_000_000);
        assert_eq!(r.unix_time(100), T0 + 1);
        assert_eq!(r.unix_time(100 + 500_000_000 + S), T0 + 2);
    }

    fn bcd_sec(unix: i64) -> u8 {
        let s = unix.rem_euclid(60) as u8;
        ((s / 10) << 4) | (s % 10)
    }

    #[test]
    fn writing_the_time_sets_the_clock() {
        let mut r = Rx8803::new(0, T0);
        // SET > Time: 2027-01-31 23:59:59 (week byte is the firmware's).
        write_regs(&mut r, 10 * S + 400_000_000, 0x00, &[0x59, 0x59, 0x23, 0x01, 0x31, 0x01, 0x27]);
        assert_eq!(read_time(&mut r, 11 * S), [0x59, 0x59, 0x23, 0x01, 0x31, 0x01, 0x27], "second restarted");
        assert_eq!(read_time(&mut r, 11 * S + 400_000_000), [0x00, 0x00, 0x00, 0x02, 0x01, 0x02, 0x27]);
        assert_eq!(r.writes, 1);
        // Garbage leaves the clock alone, and is not a setting.
        write_regs(&mut r, 12 * S, 0x00, &[0x99]);
        assert_eq!(read_time(&mut r, 12 * S)[1], 0x00);
        assert_eq!(r.writes, 1);
    }

    #[test]
    fn a_pulse_that_has_ended_is_not_an_event() {
        let mut r = Rx8803::new(0, T0);
        write_regs(&mut r, 0, 0x0f, &[CTRL_UIE]);
        r.step(S);
        assert_eq!(r.next_event_ns(), Some(S + INT_LOW_NS), "the pulse's end");
        r.step(S + INT_LOW_NS);
        assert_eq!(r.next_event_ns(), Some(2 * S), "then only the next edge, never a time already past");
        r.step(S + 500_000_000);
        assert_eq!(r.next_event_ns(), Some(2 * S));
    }

    #[test]
    fn flags_clear_by_writing_zero_and_vlf_reads_zero() {
        let mut r = Rx8803::new(0, T0);
        write_regs(&mut r, 0, 0x0f, &[CTRL_UIE]);
        r.step(S);
        r.start(S, false);
        r.write(FLAG as u8);
        r.start(S, true);
        assert_eq!(r.read() & (FLAG_UF | FLAG_VLF), FLAG_UF);
        write_regs(&mut r, S, FLAG as u8, &[0xff]);
        assert_eq!(r.regs[FLAG] & FLAG_UF, FLAG_UF, "a 1 leaves it");
        write_regs(&mut r, S, FLAG as u8, &[0x00]);
        assert_eq!(r.regs[FLAG] & FLAG_UF, 0);
    }

    #[test]
    fn update_interrupt_pulses_each_second_or_minute() {
        let mut r = Rx8803::new(0, T0);
        assert_eq!(r.next_event_ns(), None, "UIE off: nothing to do");
        write_regs(&mut r, 0, 0x0f, &[CTRL_UIE]);
        assert_eq!(r.next_event_ns(), Some(S));
        r.step(S);
        assert!(r.int_low(S) && r.int_low(S + INT_LOW_NS - 1) && !r.int_low(S + INT_LOW_NS));
        assert_eq!(r.next_event_ns(), Some(S + INT_LOW_NS));
        r.step(S + INT_LOW_NS);
        assert_eq!(r.next_event_ns(), Some(2 * S), "the pulse's end, once seen, is not asked for again");
        // Per minute: T0 is :58, so the next minute edge is 2 s in.
        write_regs(&mut r, S, 0x0d, &[EXT_USEL]);
        assert_eq!(r.next_edge_after(S), 2 * S);
        r.step(2 * S - 1);
        assert!(!r.int_low(2 * S - 1));
        r.step(2 * S);
        assert!(r.int_low(2 * S));
        assert_eq!(r.next_edge_after(2 * S), 62 * S);
    }

    #[test]
    fn update_flag_can_be_polled_with_interrupt_output_disabled() {
        // The shared model must also keep the RX8130's relocated flag.
        for layout in [RX8803, crate::rx8130::LAYOUT] {
            for ext in [0, EXT_USEL] {
                let mut r = Rx8803::with_layout(layout, 0, T0);
                write_regs(&mut r, 0, layout.ext as u8, &[ext]);
                // T0 is :58. In minute mode the first update is at 2 s.
                let edge = if ext == 0 { S } else { 2 * S };
                assert_eq!(r.next_event_ns(), None, "UIE off needs no IRQ wakeup");
                let mut flag = |now| {
                    r.start(now, false);
                    r.write(layout.flag as u8);
                    r.start(now, true);
                    let value = r.read();
                    r.stop(now);
                    assert!(!r.int_low(now));
                    value & FLAG_UF
                };
                assert_eq!(flag(edge - 1), 0);
                // No step/wakeup between reads: the START must catch up.
                assert_eq!(flag(edge), FLAG_UF);
                assert_eq!(flag(edge + 1), FLAG_UF, "UF is sticky");
                write_regs(&mut r, edge + 1, layout.flag as u8, &[0]);
                assert_eq!(r.regs[layout.flag] & FLAG_UF, 0);
            }
        }
    }

    #[test]
    fn stock_shutdown_cancels_the_pulse_without_erasing_the_update() {
        let mut r = Rx8803::new(0, T0);
        write_regs(&mut r, 0, 0x0f, &[0xe0]); // E1.50 normal setup
        r.step(S);
        assert!(r.int_low(S));
        let shutdown = S + INT_LOW_NS / 4;
        write_regs(&mut r, shutdown, 0x0f, &[0xc0]); // E1.50 shutdown
        assert!(!r.int_low(shutdown), "UIE=0 releases /INT immediately");
        assert_eq!(r.next_event_ns(), None, "no stale pulse-end wakeup");
        assert_eq!(r.regs[FLAG] & FLAG_UF, FLAG_UF, "UIE does not clear UF");
        let resume = shutdown + 1;
        write_regs(&mut r, resume, 0x0f, &[0xe0]);
        assert!(!r.int_low(resume), "enabling UIE does not replay a cancelled pulse");
        assert_eq!(r.next_event_ns(), Some(2 * S));
        r.step(2 * S);
        assert!(r.int_low(2 * S), "the next update still pulses with UF already set");
    }

    #[test]
    fn enabling_interrupt_output_does_not_replay_a_disabled_update() {
        let mut r = Rx8803::new(0, T0);
        // No wakeups while disabled; enable during a former edge's pulse
        // window. Only the following second is eligible to pull /INT low.
        let enable = S + INT_LOW_NS / 2;
        write_regs(&mut r, enable, 0x0f, &[0xe0]);
        r.step(enable);
        assert_eq!(r.regs[FLAG] & FLAG_UF, FLAG_UF);
        assert!(!r.int_low(enable));
        assert_eq!(r.next_event_ns(), Some(2 * S));
        r.step(2 * S);
        assert!(r.int_low(2 * S));
    }

    #[test]
    fn the_pointer_wraps_in_the_basic_bank() {
        let mut r = Rx8803::new(0, T0);
        write_regs(&mut r, 0, 0x0f, &[0x00, 0xab]);
        assert_eq!(r.regs[0], 0xab, "wrapped from 0Fh to 00h");
    }

    fn read_regs(r: &mut Rx8803, now: u64, at: u8, n: usize) -> Vec<u8> {
        r.start(now, false);
        r.write(at);
        r.start(now, true);
        let bytes = (0..n).map(|_| r.read()).collect();
        r.stop(now);
        bytes
    }

    #[test]
    fn reset_holds_the_calendar_and_divider_until_explicit_release() {
        let mut r = Rx8803::new(0, T0);
        write_regs(&mut r, 0, 0x07, &[0x5a]);
        write_regs(&mut r, 400_000_000, 0x0f, &[0xe1]);
        // STOP, a new read, and guest time do not release RESET.
        assert_eq!(read_time(&mut r, 20 * S), [0x58, 0x45, 0x13, 1, 0x22, 0x11, 0x26]);
        assert_eq!(read_regs(&mut r, 20 * S, 0x10, 2), [0, 0x58]);
        assert_eq!(read_regs(&mut r, 20 * S, 0x07, 1), [0x5a]);
        assert_eq!(read_regs(&mut r, 20 * S, 0x0e, 2), [0, 0xe1]);
        assert!(!r.int_low(20 * S));
        assert_eq!(r.next_event_ns(), None);
        let release = 20 * S + 300_000_000;
        write_regs(&mut r, release, 0x0f, &[0xe0]);
        assert_eq!(r.next_event_ns(), Some(release + S));
        assert_eq!(read_time(&mut r, release + S - 1)[0], 0x58);
        r.step(release + S);
        assert!(r.int_low(release + S));
        assert_eq!(read_time(&mut r, release + S)[0], 0x59);
    }

    #[test]
    fn e150_recovery_can_set_the_calendar_while_reset_is_held() {
        let mut r = Rx8803::new(0, T0);
        // Same control sequence as MAIN 0x200caa08/0x200cb0d4.
        write_regs(&mut r, 0, 0x00, &[0, 0, 0, 0x40, 1, 1, 0]);
        write_regs(&mut r, 0, 0x0f, &[0xc1]);
        write_regs(&mut r, 10 * S, 0x00, &[0x59, 0x59, 0x23, 0x10, 0x31, 0x12, 0x26]);
        assert_eq!(read_time(&mut r, 50 * S)[..3], [0x59, 0x59, 0x23]);
        write_regs(&mut r, 50 * S, 0x0f, &[0xe0]);
        write_regs(&mut r, 50 * S, 0x0d, &[0]);
        assert_eq!(read_time(&mut r, 51 * S), [0, 0, 0, 0x20, 1, 1, 0x27]);
        // Shutdown's c0 disables /INT, but does not stop the calendar.
        write_regs(&mut r, 51 * S, 0x0f, &[0xc0]);
        assert!(!r.int_low(51 * S));
        assert_eq!(read_time(&mut r, 52 * S)[0], 1);
    }

    #[test]
    fn seconds_restart_at_the_data_byte_and_not_at_stop() {
        let mut r = Rx8803::new(0, T0);
        r.start(10 * S + 100_000_000, false);
        r.write_at(10 * S + 200_000_000, 0x00);
        r.write_at(10 * S + 400_000_000, 0x20);
        r.stop(10 * S + 800_000_000);
        assert_eq!(read_regs(&mut r, 11 * S + 390_000_000, 0x10, 2), [0x99, 0x20]);
        assert_eq!(read_regs(&mut r, 11 * S + 400_000_000, 0x10, 2), [0, 0x21]);
        assert_eq!(r.writes, 1);
    }

    #[test]
    fn partial_calendar_writes_preserve_phase_and_use_current_time() {
        let mut r = Rx8803::new(0, T0);
        // No intervening calendar read: at 10.4 s the seconds are :08.
        write_regs(&mut r, 10 * S + 400_000_000, 0x01, &[0x12]);
        assert_eq!(read_regs(&mut r, 10 * S + 990_000_000, 0x10, 3), [0x99, 0x08, 0x12]);
        assert_eq!(read_time(&mut r, 11 * S)[..3], [0x09, 0x12, 0x13]);
        write_regs(&mut r, 11 * S + 750_000_000, 0x06, &[0x27]);
        assert_eq!(read_regs(&mut r, 11 * S + 990_000_000, 0x10, 2), [0x99, 0x09]);
        assert_eq!(read_time(&mut r, 12 * S), [0x10, 0x12, 0x13, 0x02, 0x22, 0x11, 0x27]);
    }

    #[test]
    fn extension_bank_aliases_and_wrap_leave_ram_and_read_only_counters_alone() {
        let mut r = Rx8803::new(0, T0);
        write_regs(&mut r, 0, 0x07, &[0xa5]);
        assert_eq!(read_regs(&mut r, 390_000_000, 0x10, 8), [0x39, 0x58, 0x45, 0x13, 1, 0x22, 0x11, 0x26]);
        write_regs(&mut r, 400_000_000, 0x10, &[0xff, 0x20]);
        assert_eq!(read_regs(&mut r, 500_000_000, 0x10, 2), [0x10, 0x20]);
        write_regs(&mut r, 500_000_000, 0x1f, &[0xc1, 0x99]);
        assert_eq!(read_regs(&mut r, 500_000_000, 0x1f, 2), [0xc1, 0]);
        assert_eq!(read_regs(&mut r, 500_000_000, 0x07, 1), [0xa5]);
        write_regs(&mut r, 500_000_000, 0x20, &[0xff, 0xff]);
        assert_eq!(read_regs(&mut r, 500_000_000, 0x20, 2), [0, 0]);
        write_regs(&mut r, 500_000_000, 0x18, &[0x12, 0x34]);
        assert_eq!(read_regs(&mut r, 500_000_000, 0x08, 2), [0x12, 0x34]);
    }

    #[test]
    fn hundredths_run_during_a_latched_calendar_read() {
        let mut r = Rx8803::new(0, T0);
        r.start(990_000_000, false);
        r.write(0x10);
        r.start(990_000_000, true);
        assert_eq!(r.read_at(990_000_000), 0x99);
        assert_eq!(r.read_at(S + 10_000_000), 0x58, "calendar remains latched");
        for _ in 0..14 { r.read_at(S + 10_000_000); }
        assert_eq!(r.read_at(S + 10_000_000), 0x01, "bank wraps to live hundredths");
        r.stop(S + 10_000_000);
        assert_eq!(read_regs(&mut r, S + 10_000_000, 0x10, 2), [0x01, 0x59]);
    }

    #[test]
    fn update_flags_run_with_uie_off_and_disabling_uie_cancels_a_pulse() {
        let mut r = Rx8803::new(0, T0);
        assert_eq!(read_regs(&mut r, S, 0x0e, 1), [FLAG_UF]);
        assert!(!r.int_low(S));
        write_regs(&mut r, S, 0x0e, &[0]);
        write_regs(&mut r, S, 0x0f, &[CTRL_UIE]);
        r.step(2 * S);
        assert!(r.int_low(2 * S));
        write_regs(&mut r, 2 * S + 1, 0x0f, &[0]);
        assert!(!r.int_low(2 * S + 1));
        assert_eq!(r.regs[FLAG], FLAG_UF);
    }

    #[cfg(feature = "snapshot")]
    #[test]
    fn snapshot_restores_a_stopped_clock_and_pending_transfer() {
        use hv_core::snapshot::State;
        let mut r = Rx8803::new(0, T0);
        write_regs(&mut r, 400_000_000, 0x0f, &[0xe1]);
        r.start(S, false);
        r.write(0x11);
        r.write_at(S + 100_000_000, 0x20);
        let mut bytes = [0u8; 1024];
        r.save(&mut &mut bytes[..]).unwrap();
        let mut restored = <Rx8803 as State>::read(&mut &bytes[..]).unwrap();
        restored.stop(2 * S);
        assert_eq!(read_regs(&mut restored, 10 * S, 0x10, 2), [0, 0x20]);
        assert_eq!(restored.writes, 1);
        write_regs(&mut restored, 10 * S, 0x0f, &[0xe0]);
        assert_eq!(restored.next_event_ns(), Some(11 * S));
        assert_eq!(read_time(&mut restored, 11 * S)[0], 0x21);
    }
}

/// The chip on a controller's bus. Its own methods take no address (the
/// board decides what is on which bus); the bus form answers only at
/// `I2C_ADDR` and ACKs everything once addressed, as the part does.
impl hv_core::i2c::I2cTarget for Rx8803 {
    fn start(&mut self, now_ns: u64, addr: u8, read: bool) -> bool {
        if addr != I2C_ADDR {
            return false;
        }
        Rx8803::start(self, now_ns, read);
        true
    }
    fn write(&mut self, byte: u8) -> bool {
        Rx8803::write(self, byte)
    }
    fn read(&mut self, _ack: bool) -> u8 {
        Rx8803::read(self)
    }
    fn write_at(&mut self, now_ns: u64, byte: u8) -> bool {
        Rx8803::write_at(self, now_ns, byte)
    }
    fn read_at(&mut self, now_ns: u64, _ack: bool) -> u8 {
        Rx8803::read_at(self, now_ns)
    }
    fn stop(&mut self, now_ns: u64) {
        Rx8803::stop(self, now_ns)
    }
}

#[cfg(test)]
mod i2c_tests {
    use super::*;
    use hv_core::i2c::{I2cPair, I2cTarget};

    #[test]
    fn shares_a_bus_by_address() {
        // An EEPROM and the RTC on one bus, the RTC read the firmware's way.
        let mut bus = I2cPair::new(crate::eeprom24::Eeprom24::<256>::new(0x50, 8, 0), Rx8803::new(0, 0));
        assert!(I2cTarget::start(&mut bus, 0, I2C_ADDR, false));
        assert!(I2cTarget::write(&mut bus, 0x00));
        assert!(I2cTarget::start(&mut bus, 0, I2C_ADDR, true));
        let sec = I2cTarget::read(&mut bus, false);
        I2cTarget::stop(&mut bus, 0);
        assert_eq!(sec, 0x00, "BCD seconds at the epoch");
        assert!(!I2cTarget::start(&mut bus, 0, 0x33, false));
    }

    #[test]
    fn paired_bus_forwards_byte_times_to_the_clock() {
        let mut bus = I2cPair::new(crate::eeprom24::Eeprom24::<256>::new(0x50, 8, 0), Rx8803::new(0, 0));
        assert!(bus.start(0, I2C_ADDR, false));
        assert!(bus.write_at(100_000_000, 0x00));
        assert!(bus.write_at(400_000_000, 0x20));
        bus.stop(800_000_000);
        assert!(bus.start(900_000_000, I2C_ADDR, false));
        assert!(bus.write_at(900_000_000, 0x10));
        assert!(bus.start(900_000_000, I2C_ADDR, true));
        assert_eq!(bus.read_at(990_000_000, false), 0x59);
        bus.stop(990_000_000);
    }
}
