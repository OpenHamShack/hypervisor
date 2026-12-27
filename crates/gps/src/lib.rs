//! Bounded NMEA 0183 receiver, written from u-blox's public protocol V14
//! (GPS.G7-SW-12001-B1, §§21–24). No driver or gpsd source was used.
#![no_std]

pub const FRESH_US: u64 = 5_000_000;
pub const LINE: usize = 128;
pub const SENTENCES: usize = 20;
pub const BATCH: usize = LINE * SENTENCES;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Satellite {
    pub talker: [u8; 2],
    pub id: u16,
    pub elevation: Option<u8>,
    pub azimuth: Option<u16>,
    pub snr: Option<u8>,
    pub used: bool,
}

#[derive(Clone, Copy)]
pub struct Sentence {
    bytes: [u8; LINE],
    len: usize,
    pub at_us: u64,
}
impl Sentence {
    const EMPTY: Self = Self {
        bytes: [0; LINE],
        len: 0,
        at_us: 0,
    };
    pub fn bytes(&self) -> &[u8] {
        &self.bytes[..self.len]
    }
    fn key(&self) -> &[u8] {
        &self.bytes[1..6]
    }
}

#[derive(Clone, Copy)]
pub struct Snapshot {
    pub connected: bool,
    pub fix: bool,
    pub lat_e6: i32,
    pub lon_e6: i32,
    pub altitude_mm: Option<i32>,
    pub hdop_centi: Option<u32>,
    pub speed_milliknots: Option<u32>,
    pub course_centi: Option<u32>,
    pub used: u8,
    pub in_view: u8,
    pub satellites: [Satellite; 48],
    pub utc_us: Option<i64>,
    pub time_at_us: u64,
    pub position_at_us: u64,
    pub sentences: [Sentence; SENTENCES],
}
impl Snapshot {
    pub const EMPTY: Self = Self {
        connected: false,
        fix: false,
        lat_e6: 0,
        lon_e6: 0,
        altitude_mm: None,
        hdop_centi: None,
        speed_milliknots: None,
        course_centi: None,
        used: 0,
        in_view: 0,
        satellites: [Satellite {
            talker: [0; 2],
            id: 0,
            elevation: None,
            azimuth: None,
            snr: None,
            used: false,
        }; 48],
        utc_us: None,
        time_at_us: 0,
        position_at_us: 0,
        sentences: [Sentence::EMPTY; SENTENCES],
    };
    pub fn fresh_fix(&self, now: u64) -> bool {
        self.connected && self.fix && now.saturating_sub(self.position_at_us) < FRESH_US
    }
    pub fn time(&self, now: u64) -> Option<i64> {
        (self.fresh_fix(now) && now.saturating_sub(self.time_at_us) < FRESH_US)
            .then_some(self.utc_us)
            .flatten()
            .map(|t| t + now.saturating_sub(self.time_at_us) as i64)
    }
    pub fn grid(&self) -> Option<[u8; 6]> {
        (self.connected && self.fix)
            .then(|| grid(self.lat_e6, self.lon_e6))
            .flatten()
    }
    /// Latest accepted sentences, unmodified, without replaying stale data.
    pub fn batch(&self, now: u64, out: &mut [u8]) -> usize {
        let mut n = 0;
        for s in &self.sentences {
            if s.len > 0 && now.saturating_sub(s.at_us) < FRESH_US && n + s.len <= out.len() {
                out[n..n + s.len].copy_from_slice(s.bytes());
                n += s.len;
            }
        }
        n
    }
}

/// Six-character Maidenhead. Clamp the closed +90/+180 edges to the
/// last subsquare; integer division keeps western/southern edges exact.
pub fn grid(lat_e6: i32, lon_e6: i32) -> Option<[u8; 6]> {
    if !(-90_000_000..=90_000_000).contains(&lat_e6)
        || !(-180_000_000..=180_000_000).contains(&lon_e6)
    {
        return None;
    }
    let x = (lon_e6 as i64 + 180_000_000).min(359_999_999) * 24;
    let y = (lat_e6 as i64 + 90_000_000).min(179_999_999) * 24;
    Some([
        b'A' + (x / 480_000_000) as u8,
        b'A' + (y / 240_000_000) as u8,
        b'0' + (x / 48_000_000 % 10) as u8,
        b'0' + (y / 24_000_000 % 10) as u8,
        b'a' + (x / 2_000_000 % 24) as u8,
        b'a' + (y / 1_000_000 % 24) as u8,
    ])
}

pub struct Parser {
    line: [u8; LINE],
    len: usize,
    pub state: Snapshot,
    pub last: Sentence,
    pub accepted: u32,
    pub rejected: u32,
}
impl Default for Parser {
    fn default() -> Self {
        Self::new()
    }
}
impl Parser {
    pub const fn new() -> Self {
        Self {
            line: [0; LINE],
            len: 0,
            state: Snapshot::EMPTY,
            last: Sentence::EMPTY,
            accepted: 0,
            rejected: 0,
        }
    }
    pub fn connect(&mut self) {
        *self = Self::new();
        self.state.connected = true;
    }
    pub fn disconnect(&mut self) {
        *self = Self::new();
    }
    pub fn expire(&mut self, now: u64) -> bool {
        if self.state.fix && !self.state.fresh_fix(now) {
            self.state.fix = false;
            self.state.utc_us = None;
            self.state.used = 0;
            return true;
        }
        false
    }
    /// Returns true only after a supported, checksum-valid, well-formed
    /// complete sentence changed state. '$' resynchronises after garbage.
    pub fn byte(&mut self, now: u64, b: u8) -> bool {
        if b == b'$' {
            self.len = 1;
            self.line[0] = b;
            return false;
        }
        if b == b'\r' {
            return false;
        }
        if b == b'\n' {
            let n = self.len;
            self.len = 0;
            if n == 0 {
                return false;
            }
            let line = self.line;
            if let Some(body) = checked(&line[..n])
                && self.parse(now, body) {
                self.save(now, &line[..n]);
                self.accepted += 1;
                return true;
            }
            self.rejected += 1;
            return false;
        }
        if self.len > 0 {
            if (32..=126).contains(&b) && self.len < LINE - 2 {
                self.line[self.len] = b;
                self.len += 1;
            } else {
                self.len = 0;
                self.rejected += 1;
            }
        }
        false
    }
    fn save(&mut self, now: u64, line: &[u8]) {
        let key = &line[1..6];
        // GSV series have one cache entry per talker/message number.
        let msg = if &key[2..] == b"GSV" {
            line.split(|b| *b == b',').nth(2)
        } else {
            None
        };
        let slot = self
            .state
            .sentences
            .iter()
            .position(|s| {
                s.len > 0
                    && s.key() == key
                    && (msg.is_none() || s.bytes().split(|b| *b == b',').nth(2) == msg)
            })
            .or_else(|| self.state.sentences.iter().position(|s| s.len == 0))
            .unwrap_or_else(|| {
                self.state
                    .sentences
                    .iter()
                    .enumerate()
                    .min_by_key(|(_, s)| s.at_us)
                    .unwrap()
                    .0
            });
        let s = &mut self.state.sentences[slot];
        *s = Sentence::EMPTY;
        s.bytes[..line.len()].copy_from_slice(line);
        s.bytes[line.len()..line.len() + 2].copy_from_slice(b"\r\n");
        s.len = line.len() + 2;
        s.at_us = now;
        self.last = *s;
    }
    fn parse(&mut self, now: u64, body: &[u8]) -> bool {
        let Ok(body) = core::str::from_utf8(body) else {
            return false;
        };
        let mut fields = [""; 32];
        let mut count = 0;
        for f in body.split(',') {
            if count == fields.len() {
                return false;
            }
            fields[count] = f;
            count += 1;
        }
        let f = &fields[..count];
        if f[0].len() != 5 || !f[0].bytes().all(|b| b.is_ascii_uppercase()) {
            return false;
        }
        let talker = [f[0].as_bytes()[0], f[0].as_bytes()[1]];
        let mut s = self.state;
        match &f[0][2..] {
            "RMC" if count >= 10 => {
                if f[2] != "A" && f[2] != "V" {
                    return false;
                }
                let valid = f[2] == "A" && !matches!(f.get(12), Some(&"N" | &"E" | &"S" | &"M"));
                if valid {
                    let Some((lat, lon)) = coordinates(f[3], f[4], f[5], f[6]) else {
                        return false;
                    };
                    let Some(utc) = utc(f[1], f[9]) else {
                        return false;
                    };
                    s.lat_e6 = lat;
                    s.lon_e6 = lon;
                    s.position_at_us = now;
                    s.utc_us = Some(utc);
                    s.time_at_us = now;
                } else {
                    s.utc_us = None;
                    s.used = 0;
                }
                s.fix = valid;
                s.speed_milliknots = decimal(f[7], 3).and_then(|n| u32::try_from(n).ok());
                s.course_centi = decimal(f[8], 2)
                    .and_then(|n| u32::try_from(n).ok())
                    .filter(|n| *n <= 36000);
            }
            "GGA" if count >= 13 => {
                let Some(q) = number(f[6]).filter(|q| *q <= 8) else {
                    return false;
                };
                if q != 0 {
                    let Some((lat, lon)) = coordinates(f[2], f[3], f[4], f[5]) else {
                        return false;
                    };
                    s.lat_e6 = lat;
                    s.lon_e6 = lon;
                    s.position_at_us = now;
                } else {
                    s.utc_us = None;
                }
                s.fix = q != 0;
                s.used = number(f[7]).filter(|n| *n <= 99).unwrap_or(0) as u8;
                s.hdop_centi = decimal(f[8], 2).and_then(|n| u32::try_from(n).ok());
                s.altitude_mm = (f[10] == "M")
                    .then(|| decimal(f[9], 3))
                    .flatten()
                    .and_then(|n| i32::try_from(n).ok());
            }
            "GSA" if count >= 18 => {
                let Some(mode) = number(f[2]).filter(|n| (1..=3).contains(n)) else {
                    return false;
                };
                if mode == 1 {
                    s.fix = false;
                    s.utc_us = None;
                }
                for sat in &mut s.satellites {
                    if sat.talker == talker || talker == *b"GN" {
                        sat.used = false;
                    }
                }
                let mut used = 0;
                for id in &f[3..15] {
                    if let Some(id) = number(id).filter(|n| *n > 0 && *n <= 999) {
                        used += 1;
                        if let Some(sat) = satellite(&mut s, talker, id as u16) {
                            sat.used = true;
                        }
                    }
                }
                s.used = used;
                s.hdop_centi = decimal(f[16], 2).and_then(|n| u32::try_from(n).ok());
            }
            "GSV" if count >= 4 => {
                let (Some(total), Some(msg), Some(view)) =
                    (number(f[1]), number(f[2]), number(f[3]))
                else {
                    return false;
                };
                if total == 0 || total > 16 || msg == 0 || msg > total || view > 99 {
                    return false;
                }
                if msg == 1 {
                    for sentence in &mut s.sentences {
                        if sentence.len > 0 && sentence.key() == f[0].as_bytes() {
                            *sentence = Sentence::EMPTY;
                        }
                    }
                    for sat in &mut s.satellites {
                        if sat.talker == talker {
                            sat.elevation = None;
                            sat.azimuth = None;
                            sat.snr = None;
                        }
                    }
                }
                s.in_view = view as u8;
                for group in f[4..].chunks_exact(4) {
                    let Some(id) = number(group[0]).filter(|n| *n > 0 && *n <= 999) else {
                        continue;
                    };
                    if let Some(sat) = satellite(&mut s, talker, id as u16) {
                        sat.elevation = number(group[1]).filter(|n| *n <= 90).map(|n| n as u8);
                        sat.azimuth = number(group[2]).filter(|n| *n < 360).map(|n| n as u16);
                        sat.snr = number(group[3]).filter(|n| *n <= 99).map(|n| n as u8);
                    }
                }
            }
            "VTG" if count >= 9 => {
                if f[2] != "T" || f[6] != "N" || f[8] != "K" {
                    return false;
                }
                s.course_centi = decimal(f[1], 2)
                    .and_then(|n| u32::try_from(n).ok())
                    .filter(|n| *n <= 36000);
                s.speed_milliknots = decimal(f[5], 3).and_then(|n| u32::try_from(n).ok());
                if f.get(9) == Some(&"N") {
                    s.speed_milliknots = None;
                    s.course_centi = None;
                }
            }
            _ => return false,
        }
        s.connected = true;
        self.state = s;
        true
    }
}

fn satellite(s: &mut Snapshot, talker: [u8; 2], id: u16) -> Option<&mut Satellite> {
    let i = s
        .satellites
        .iter()
        .position(|x| x.id == id && (x.talker == talker || x.talker == *b"GN" || talker == *b"GN"))
        .or_else(|| s.satellites.iter().position(|x| x.id == 0))?;
    let sat = &mut s.satellites[i];
    sat.id = id;
    sat.talker = talker;
    Some(sat)
}
fn number(s: &str) -> Option<u32> {
    (!s.is_empty() && s.bytes().all(|b| b.is_ascii_digit()))
        .then(|| s.parse().ok())
        .flatten()
}
fn decimal(s: &str, digits: u32) -> Option<i64> {
    let (negative, s) = s.strip_prefix('-').map_or((false, s), |s| (true, s));
    let (whole, frac) = s.split_once('.').unwrap_or((s, ""));
    let whole = number(whole)? as i64;
    if !frac.bytes().all(|b| b.is_ascii_digit()) {
        return None;
    }
    let mut n = whole.checked_mul(10i64.pow(digits))?;
    for (i, b) in frac.bytes().take(digits as usize).enumerate() {
        n += (b - b'0') as i64 * 10i64.pow(digits - i as u32 - 1);
    }
    Some(if negative { -n } else { n })
}
fn coordinate(s: &str, hemi: &str, longitude: bool) -> Option<i32> {
    if s.split('.').next()?.len() != if longitude { 5 } else { 4 } {
        return None;
    }
    let n = decimal(s, 6)?;
    let degrees = n / 100_000_000;
    let minutes = n % 100_000_000;
    let limit = if longitude { 180 } else { 90 };
    if n < 0 || minutes >= 60_000_000 || degrees > limit || (degrees == limit && minutes != 0) {
        return None;
    }
    let sign = match (longitude, hemi) {
        (true, "E") | (false, "N") => 1,
        (true, "W") | (false, "S") => -1,
        _ => return None,
    };
    Some(((degrees * 1_000_000 + (minutes + 30) / 60) * sign) as i32)
}
fn coordinates(lat: &str, ns: &str, lon: &str, ew: &str) -> Option<(i32, i32)> {
    Some((coordinate(lat, ns, false)?, coordinate(lon, ew, true)?))
}
fn utc(time: &str, date: &str) -> Option<i64> {
    if time.split('.').next()?.len() != 6 {
        return None;
    }
    let t = decimal(time, 6)?;
    let h = t / 10_000_000_000;
    let m = t / 100_000_000 % 100;
    let sec = t / 1_000_000 % 100;
    if h > 23 || m > 59 || sec > 59 || t < 0 || date.len() != 6 {
        return None;
    }
    let date = number(date)?;
    let day = date / 10000;
    let month = date / 100 % 100;
    let year = if date % 100 >= 80 { 1900 } else { 2000 } + (date % 100) as i64;
    let max = match month {
        1 | 3 | 5 | 7 | 8 | 10 | 12 => 31,
        4 | 6 | 9 | 11 => 30,
        2 if year % 4 == 0 => 29,
        2 => 28,
        _ => return None,
    };
    if day == 0 || day > max {
        return None;
    }
    let y = year - i64::from(month <= 2);
    let era = y.div_euclid(400);
    let yoe = y - era * 400;
    let mp = month as i64 + if month > 2 { -3 } else { 9 };
    let days = era * 146097 + yoe * 365 + yoe / 4 - yoe / 100 + (153 * mp + 2) / 5 + day as i64
        - 1
        - 719468;
    Some((days * 86400 + h * 3600 + m * 60 + sec) * 1_000_000 + t % 1_000_000)
}
pub fn checked(line: &[u8]) -> Option<&[u8]> {
    if line.first() != Some(&b'$') {
        return None;
    }
    let star = line.iter().position(|b| *b == b'*')?;
    if star < 6 || star + 3 != line.len() {
        return None;
    }
    let hex = |b: u8| (b as char).to_digit(16).map(|n| n as u8);
    let expected = hex(line[star + 1])? * 16 + hex(line[star + 2])?;
    (line[1..star].iter().fold(0, |a, b| a ^ b) == expected).then_some(&line[1..star])
}

#[cfg(test)]
mod tests;
