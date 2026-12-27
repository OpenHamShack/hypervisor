//! The IC-705's Sony GNSS receiver on SCIF2 (P4_14/P4_15).
//!
//! Command/reply facts supplied with the GNSS task: each @command line gets
//! [command] Done + CRLF, including the GVI version query. No undocumented
//! version payload is invented. A configured stand-in emits a stationary
//! GPS fix after GSP; GSTP and BUP stop it. No position means no NMEA.

use core::fmt::{self, Write};

mod position;
pub use position::Position;

const REPLY_NS: u64 = 2_000_000;
const SECOND: u64 = 1_000_000_000;

// Separate bounded queues keep a delayed reader from accumulating fixes or
// truncating command answers. A batch already on the wire finishes before
// an answer so a command cannot split an NMEA sentence.
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
struct Output {
    bytes: [u8; OUTPUT_BYTES],
    len: usize,
    pos: usize,
}

impl Output {
    const fn new() -> Self {
        Self {
            bytes: [0; OUTPUT_BYTES],
            len: 0,
            pos: 0,
        }
    }

    fn empty(&self) -> bool {
        self.len == self.pos
    }

    fn take(&mut self) -> Option<u8> {
        if self.empty() {
            return None;
        }
        let b = self.bytes[self.pos];
        self.pos += 1;
        if self.empty() {
            self.pos = 0;
            self.len = 0;
        }
        Some(b)
    }

    fn clear(&mut self) {
        self.len = 0;
        self.pos = 0;
    }

    fn compact(&mut self) {
        self.bytes.copy_within(self.pos..self.len, 0);
        self.len -= self.pos;
        self.pos = 0;
    }

    fn sentence(&mut self, body: fmt::Arguments<'_>) {
        self.write_str("$").unwrap();
        let start = self.len;
        self.write_fmt(body).unwrap();
        let checksum = self.bytes[start..self.len].iter().fold(0, |a, b| a ^ b);
        write!(self, "*{checksum:02X}\r\n").unwrap();
    }
}

impl Write for Output {
    fn write_str(&mut self, s: &str) -> fmt::Result {
        let end = self.len + s.len();
        if end > self.bytes.len() {
            return Err(fmt::Error);
        }
        self.bytes[self.len..end].copy_from_slice(s.as_bytes());
        self.len = end;
        Ok(())
    }
}

#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Gnss {
    line: [u8; 64],
    len: usize,
    line_overflow: bool,
    replies: Output,
    reply_at: u64,
    nmea: Output,
    nmea_at: u64,
    position: Option<Position>, #[cfg(feature="usb-gps")] live: Option<(gps::Snapshot,u64,u64)>,
    started: bool,
    fix_at: Option<u64>,
    pub commands: u64,
    /// Full reply queue: drop a whole answer, never a partial line.
    pub reply_overflows: u64,
}

impl Default for Gnss {
    fn default() -> Self {
        Self::new()
    }
}

impl Gnss {
    pub const fn new() -> Self {
        Self {
            line: [0; 64],
            len: 0,
            line_overflow: false,
            replies: Output::new(),
            reply_at: 0,
            nmea: Output::new(),
            nmea_at: 0,
            position: None, #[cfg(feature="usb-gps")] live: None,
            started: false,
            fix_at: None,
            commands: 0,
            reply_overflows: 0,
        }
    }

    /// Board build setting, validated by build.rs. Absent means no fix.
    pub fn configured() -> Self {
        let mut g = Self::new();
        g.position = option_env!("IC705_GNSS_POSITION").and_then(Position::parse);
        g
    }

    /// Also the entry point for a future Pi location source. No host code
    /// or extra traps are needed; changing a position schedules one timer.
    pub fn set_position(&mut self, now_ns: u64, position: Option<Position>) {
        self.position = position;
        self.fix_at = (self.started && position.is_some()).then_some(now_ns + SECOND);
        if self.nmea.pos == 0 {
            self.nmea.clear();
        }
    }

    pub fn cpu_byte(&mut self, now_ns: u64, b: u8) {
        match b {
            b'\r' | b'\n' => {
                if !self.line_overflow && self.len > 1 && self.line[0] == b'@' {
                    self.commands += 1;
                    let word = self.line[1..self.len]
                        .split(|c| c.is_ascii_whitespace())
                        .next()
                        .unwrap();
                    match word {
                        b"GSP" => {
                            self.started = true;
                            self.fix_at = self.position.map(|_| now_ns + SECOND); #[cfg(feature="usb-gps")] if self.live_active() {self.fix_at=Some(now_ns+SECOND);}
                        }
                        b"GSTP" | b"BUP" => {
                            self.started = false;
                            self.fix_at = None;
                            if self.nmea.pos == 0 {
                                self.nmea.clear();
                            }
                        }
                        _ => {}
                    }
                    if self.replies.empty() {
                        self.reply_at = now_ns + REPLY_NS;
                    }
                    self.replies.compact();
                    if self.replies.len + word.len() + 9 <= 256 {
                        self.replies.write_str("[").unwrap();
                        // Commands are byte strings, not necessarily UTF-8.
                        for &b in word {
                            self.replies.bytes[self.replies.len] = b;
                            self.replies.len += 1;
                        }
                        self.replies.write_str("] Done\r\n").unwrap();
                    } else {
                        self.reply_overflows += 1;
                    }
                }
                self.len = 0;
                self.line_overflow = false;
            }
            _ if self.len < self.line.len() => {
                self.line[self.len] = b;
                self.len += 1;
            }
            _ => self.line_overflow = true,
        }
    }

    /// Called from board service with the live RTC, not a cached boot time.
    /// Late service skips missed epochs; a blocked UART holds only one batch.
    pub fn step(&mut self, now_ns: u64, rtc_unix: i64) {
        let Some(at) = self.fix_at.filter(|&at| now_ns >= at) else {
            return;
        };
        self.fix_at = Some(at + ((now_ns - at) / SECOND + 1) * SECOND);
        if !self.nmea.empty() {
            return;
        }
        #[cfg(feature="usb-gps")] if self.live_sample(now_ns) {return;} let Some(position) = self.position else {
            return;
        };
        self.nmea_at = now_ns;
        let lat = Coordinate(position.lat_e6, false);
        let lon = Coordinate(position.lon_e6, true);
        let time = UtcTime(rtc_unix);
        // Four synthetic satellites, unit DOP, zero MSL altitude/geoid and
        // stationary speed/course: this is a configured fix, not a receiver.
        self.nmea.sentence(format_args!(
            "GPGGA,{time},{lat},{lon},1,04,1.0,0.0,M,0.0,M,,"
        ));
        self.nmea
            .sentence(format_args!("GPGSA,A,3,01,02,03,04,,,,,,,,,1.0,1.0,1.0"));
        self.nmea.sentence(format_args!(
            "GPRMC,{time},A,{lat},{lon},0.0,0.0,{},,,A",
            UtcDate(rtc_unix)
        ));
    }

    pub fn take(&mut self, now_ns: u64) -> Option<u8> {
        if self.nmea.pos != 0 {
            return self.nmea.take();
        }
        if !self.replies.empty() {
            return if now_ns >= self.reply_at {
                self.replies.take()
            } else {
                None
            };
        }
        self.nmea.take()
    }

    /// Output waits for UART room; the periodic timer still advances once
    /// a second with a stalled or disabled receiver, without busy wakeups.
    pub fn next_event_ns(&self, can_receive: bool) -> Option<u64> {
        let output = if !can_receive {
            None
        } else if self.nmea.pos != 0 {
            Some(self.nmea_at)
        } else if !self.replies.empty() {
            Some(self.reply_at)
        } else if !self.nmea.empty() {
            Some(self.nmea_at)
        } else {
            None
        };
        output.into_iter().chain(self.fix_at).min()
    }
}

struct Coordinate(i32, bool);
impl fmt::Display for Coordinate {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        // Round to 0.0001 minute, carrying across degrees at the poles.
        let minutes = (u64::from(self.0.unsigned_abs()) * 60 + 50) / 100;
        let degrees = minutes / 600_000;
        let hemisphere = match (self.1, self.0 < 0) {
            (false, false) => 'N',
            (false, true) => 'S',
            (true, false) => 'E',
            (true, true) => 'W',
        };
        write!(
            f,
            "{degrees:0width$}{:02}.{:04},{hemisphere}",
            minutes / 10_000 % 60,
            minutes % 10_000,
            width = if self.1 { 3 } else { 2 }
        )
    }
}

struct UtcTime(i64);
impl fmt::Display for UtcTime {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let seconds = self.0.rem_euclid(86_400);
        write!(
            f,
            "{:02}{:02}{:02}.00",
            seconds / 3600,
            seconds / 60 % 60,
            seconds % 60
        )
    }
}

struct UtcDate(i64);
impl fmt::Display for UtcDate {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        // Same Gregorian era calculation as parts::rx8803, kept local so
        // adding GNSS does not alter the shared RTC or other radio images.
        let z = self.0.div_euclid(86_400) + 719_468;
        let era = z.div_euclid(146_097);
        let doe = z.rem_euclid(146_097);
        let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
        let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
        let mp = (5 * doy + 2) / 153;
        let day = doy - (153 * mp + 2) / 5 + 1;
        let month = if mp < 10 { mp + 3 } else { mp - 9 };
        let year = yoe + era * 400 + i64::from(month <= 2);
        write!(f, "{day:02}{month:02}{:02}", year.rem_euclid(100))
    }
}

#[cfg(test)]
mod tests;

#[cfg(not(feature="usb-gps"))]
const OUTPUT_BYTES:usize=256;
#[cfg(feature="usb-gps")]
const OUTPUT_BYTES:usize=gps::BATCH;
#[cfg(feature="usb-gps")]
impl Gnss {
    fn live_active(&self)->bool {self.live.as_ref().is_some_and(|(s,_,_)|s.connected&&s.fix)}
    /// Keep the configured position as the fallback, including after a
    /// USB unplug. Updates do not push the one-second deadline forward.
    pub fn set_live(&mut self,now_ns:u64,host_us:u64,s:gps::Snapshot) {
        let was=self.live_active(); self.live=Some((s,host_us,now_ns));
        if was!=self.live_active() {
            if self.nmea.pos==0 {self.nmea.clear();}
            self.fix_at=(self.started&&(self.live_active()||self.position.is_some())).then_some(now_ns+SECOND);
        }
    }
    fn live_sample(&mut self,now_ns:u64)->bool {
        let Some((s,host,guest))=&self.live else {return false;};
        let now=host+now_ns.saturating_sub(*guest)/1000;
        if !s.fresh_fix(now) {return false;}
        self.nmea_at=now_ns; self.nmea.len=s.batch(now,&mut self.nmea.bytes);
        true
    }
}

// Position is also compiled by build.rs, where runtime dependencies do
// not exist. Keep its wire codec on the runtime side of that boundary.
#[cfg(feature = "snapshot")]
impl hv_core::snapshot::State for Position {
    fn save(&self, w: &mut dyn hv_core::snapshot::Write) -> hv_core::snapshot::Result<()> {
        1u32.save(w)?;
        self.lat_e6.save(w)?;
        self.lon_e6.save(w)
    }
    fn read(r: &mut dyn hv_core::snapshot::Read) -> hv_core::snapshot::Result<Self> {
        hv_core::snapshot::version(r, 1)?;
        Self::new(i32::read(r)?, i32::read(r)?).ok_or("invalid snapshot GNSS position")
    }
}
