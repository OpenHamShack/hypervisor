//! Raw CI-V framing and the desktop's deliberately limited send policy.
use crate::image::invalid;
use std::{
    collections::VecDeque,
    io::{self, Write},
    time::{SystemTime, UNIX_EPOCH},
};

pub const CONTROLLER: u8 = 0xe0;
pub const MAX_FRAME: usize = 1024;

/// Defaults named by `info`, as in tools/net_probe.py. Unknown radios stay
/// receive-only; never guess an address or use the broadcast address.
pub fn radio_address(radio: &str) -> Option<u8> {
    match radio.to_ascii_lowercase().replace('-', "").as_str() {
        "ic7300" => Some(0x94),
        "ic9700" => Some(0xa2),
        "ic705" => Some(0xa4),
        "ic7610" => Some(0x98),
        _ => None,
    }
}

pub fn hex(bytes: &[u8]) -> String {
    bytes
        .iter()
        .map(|b| format!("{b:02X}"))
        .collect::<Vec<_>>()
        .join(" ")
}

pub fn parse_hex(text: &str) -> io::Result<Vec<u8>> {
    if text.len() > MAX_FRAME * 3 {
        return Err(invalid("hex entry too long"));
    }
    let digits: String = text.chars().filter(|c| !c.is_ascii_whitespace()).collect();
    if !digits.len().is_multiple_of(2) || !digits.bytes().all(|c| c.is_ascii_hexdigit()) {
        return Err(invalid(
            "enter pairs of hex digits, optionally separated by spaces",
        ));
    }
    (0..digits.len())
        .step_by(2)
        .map(|i| u8::from_str_radix(&digits[i..i + 2], 16).map_err(|_| invalid("invalid hex")))
        .collect()
}

pub fn frame(to: u8, body: &[u8]) -> Vec<u8> {
    let mut bytes = vec![0xfe, 0xfe, to, CONTROLLER];
    bytes.extend_from_slice(body);
    bytes.push(0xfd);
    bytes
}

fn body(bytes: &[u8]) -> io::Result<&[u8]> {
    if !(6..=MAX_FRAME).contains(&bytes.len())
        || !bytes.starts_with(&[0xfe, 0xfe])
        || bytes.last() != Some(&0xfd)
        || bytes[2..bytes.len() - 1]
            .iter()
            .any(|b| matches!(b, 0xfc..=0xfe))
    {
        return Err(invalid(
            "expected exactly one FE FE TO FROM COMMAND … FD frame",
        ));
    }
    Ok(&bytes[4..bytes.len() - 1])
}

/// Observations from the existing, explicitly connected CI-V console. Never sends
/// requests or treats controller echoes / another radio's packets as telemetry.
#[derive(Default)]
pub struct Readout {
    pub frequency: Option<u64>,
    pub mode: Option<&'static str>,
}
impl Readout {
    pub fn receive(&mut self, bytes: &[u8], radio: u8) {
        let Ok(payload) = body(bytes) else { return };
        if bytes[3] != radio || ![CONTROLLER, 0].contains(&bytes[2]) { return; }
        match payload {
            [0x00 | 0x03, data @ ..] if data.len() == 5 => {
                if let Some(hz) = bcd(data).filter(|hz| *hz > 0) { self.frequency = Some(hz); }
            }
            [0x01 | 0x04, value, ..] => self.mode = Some(mode(*value)),
            _ => {}
        }
    }
    pub fn band(&self) -> &'static str {
        match self.frequency.unwrap_or(0) {
            1_800_000..=2_000_000 => "160 m", 3_500_000..=4_000_000 => "80 m",
            7_000_000..=7_300_000 => "40 m", 10_100_000..=10_150_000 => "30 m",
            14_000_000..=14_350_000 => "20 m", 18_068_000..=18_168_000 => "17 m",
            21_000_000..=21_450_000 => "15 m", 24_890_000..=24_990_000 => "12 m",
            28_000_000..=29_700_000 => "10 m", 50_000_000..=54_000_000 => "6 m",
            144_000_000..=148_000_000 => "2 m", 430_000_000..=450_000_000 => "70 cm",
            1_240_000_000..=1_300_000_000 => "23 cm", _ => "Band not reported",
        }
    }
}

/// Enforce the shared RX policy again immediately before socket writes.
/// The desktop also requires its discovered radio address and controller E0.
pub fn validate_send(bytes: &[u8], radio: u8) -> io::Result<()> {
    let b = body(bytes)?;
    if ![0x94, 0xa2, 0xa4, 0x98].contains(&radio) || bytes[2] != radio || bytes[3] != CONTROLLER {
        return Err(invalid(
            "refused: use the info radio address and controller E0",
        ));
    }
    let _ = b;
    let allowed = tx_guard::civ(bytes, radio);
    if allowed {
        Ok(())
    } else {
        Err(invalid(
            "refused: TX/tuner or unaudited CI-V command; nothing may transmit",
        ))
    }
}

pub fn send_checked(w: &mut impl Write, bytes: &[u8], radio: u8) -> io::Result<()> {
    validate_send(bytes, radio)?;
    w.write_all(bytes)
}

fn bcd(bytes: &[u8]) -> Option<u64> {
    bytes.iter().rev().try_fold(0u64, |n, b| {
        if b & 15 > 9 || b >> 4 > 9 {
            None
        } else {
            n.checked_mul(100)?
                .checked_add(((b >> 4) * 10 + (b & 15)) as u64)
        }
    })
}
fn bcd_be(bytes: &[u8]) -> Option<u64> {
    bcd(&bytes.iter().rev().copied().collect::<Vec<_>>())
}

#[derive(Debug, PartialEq, Eq)]
pub enum Packet {
    Frame(Vec<u8>),
    Collision(Vec<u8>),
    Invalid(Vec<u8>),
}
impl Packet {
    pub fn bytes(&self) -> &[u8] {
        match self {
            Self::Frame(b) | Self::Collision(b) | Self::Invalid(b) => b,
        }
    }
}

#[derive(Default)]
pub struct Framer {
    pending: Vec<u8>,
}
impl Framer {
    /// TCP boundaries have no significance. FC aborts the partial frame; a
    /// fresh FE FE resynchronises even after noise or a missing terminator.
    pub fn feed(&mut self, bytes: &[u8]) -> Vec<Packet> {
        let mut packets = Vec::new();
        for &byte in bytes {
            self.pending.push(byte);
            let n = self.pending.len();
            if byte == 0xfc {
                packets.push(Packet::Collision(std::mem::take(&mut self.pending)));
            } else if n > 2 && self.pending.ends_with(&[0xfe, 0xfe]) {
                let prefix = self.pending.drain(..n - 2).collect();
                packets.push(Packet::Invalid(prefix));
            } else if byte == 0xfd || n == MAX_FRAME {
                let raw = std::mem::take(&mut self.pending);
                packets.push(if body(&raw).is_ok() {
                    Packet::Frame(raw)
                } else {
                    Packet::Invalid(raw)
                });
            }
        }
        packets
    }
    pub fn reset(&mut self) {
        self.pending.clear();
    }
}

fn mode(value: u8) -> &'static str {
    match value {
        0 => "LSB",
        1 => "USB",
        2 => "AM",
        3 => "CW",
        4 => "RTTY",
        5 => "FM",
        6 => "WFM",
        7 => "CW-R",
        8 => "RTTY-R",
        0x17 => "DV",
        0x22 => "DD",
        0x23 => "PSK",
        _ => "unknown mode",
    }
}
fn selector(cmd: u8, sub: u8) -> &'static str {
    match (cmd, sub) {
        (0x14, 0x01) => "AF level",
        (0x14, 0x02) => "RF gain",
        (0x14, 0x03) => "squelch",
        (0x14, 0x06) => "NR level",
        (0x14, 0x07) => "inner PBT",
        (0x14, 0x08) => "outer PBT",
        (0x14, 0x09) => "CW pitch",
        (0x14, 0x0a) => "RF power",
        (0x14, 0x0b) => "mic gain",
        (0x14, 0x0c) => "key speed",
        (0x14, 0x0d) => "notch position",
        (0x15, 0x01) => "squelch status",
        (0x15, 0x02) => "S meter",
        (0x15, 0x11) => "power meter",
        (0x15, 0x12) => "SWR",
        (0x15, 0x13) => "ALC",
        (0x15, 0x14) => "compression",
        (0x15, 0x15) => "voltage",
        (0x15, 0x16) => "current",
        (0x16, 0x02) => "preamp",
        (0x16, 0x12) => "AGC",
        (0x16, 0x22) => "NB",
        (0x16, 0x40) => "NR",
        (0x16, 0x41) => "auto notch",
        (0x16, 0x46) => "VOX",
        (0x16, 0x47) => "break-in",
        (0x16, 0x48) => "manual notch",
        (0x16, 0x50) => "dial lock",
        (0x16, 0x56) => "twin peak",
        (0x16, 0x65) => "IP+",
        _ => "selector",
    }
}

pub fn decode(bytes: &[u8]) -> String {
    let Ok(b) = body(bytes) else {
        return "incomplete/noise".into();
    };
    match b {
        [0xfb] => "OK (FB)".into(),
        [0xfa] => "NG (FA)".into(),
        [0x00 | 0x03 | 0x05] => "read frequency".into(),
        [cmd @ (0x00 | 0x03 | 0x05), data @ ..] => match bcd(data).filter(|_| data.len() == 5) {
            Some(hz) => format!("frequency {hz} Hz ({cmd:02X})"),
            None => "frequency: invalid BCD/length".into(),
        },
        [0x01 | 0x04 | 0x06] => "read mode".into(),
        [0x01 | 0x04 | 0x06, m, filter @ ..] => format!(
            "mode {} ({m:02X}){}",
            mode(*m),
            filter
                .first()
                .map(|v| format!(" filter {v}"))
                .unwrap_or_default()
        ),
        [cmd @ (0x14..=0x16), sub, data @ ..] => {
            let value = if data.is_empty() {
                "read".into()
            } else {
                let action = if bytes[3] == CONTROLLER {
                    "set"
                } else {
                    "value"
                };
                format!(
                    "{action} {}",
                    bcd_be(data)
                        .map(|n| n.to_string())
                        .unwrap_or_else(|| hex(data))
                )
            };
            format!("{cmd:02X}/{sub:02X} {}: {value}", selector(*cmd, *sub))
        }
        [0x1a, 0x05, hi, lo, data @ ..] => format!(
            "1A/05 menu {hi:02X}{lo:02X}: {}{}",
            if data.is_empty() {
                "read"
            } else if bytes[3] == CONTROLLER {
                "set "
            } else {
                "value "
            },
            hex(data)
        ),
        [0x1a, sub, data @ ..] => format!(
            "1A/{sub:02X} {}: {}{}",
            match sub {
                0 => "memory",
                1 => "band stack",
                3 => "filter width",
                4 => "AGC time",
                6 => "data mode",
                _ => "setting",
            },
            if data.is_empty() {
                "read"
            } else if bytes[3] == CONTROLLER {
                "set "
            } else {
                "value "
            },
            hex(data)
        ),
        [cmd, ..] => format!("command {cmd:02X}"),
        _ => "empty frame".into(),
    }
}

/// A bounded display history. Export writes the complete retained history,
/// independent of the current display filter, and refuses existing files.
#[derive(Default)]
pub struct Log {
    pub lines: VecDeque<String>,
    bytes: usize,
    pub evicted: u64,
    pub refused: u64,
    pub ng: u64,
}
impl Log {
    pub fn clear(&mut self) {
        self.lines.clear();
        self.bytes = 0;
    }
    pub fn push(&mut self, direction: &str, raw: &[u8], meaning: &str) {
        if direction == "REFUSED" {
            self.refused += 1;
        }
        if direction == "RX" && body(raw).ok() == Some(&[0xfa][..]) {
            self.ng += 1;
        }
        let stamp = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap_or_default();
        let s = stamp.as_secs();
        let addr = if body(raw).is_ok() {
            format!("{:02X} → {:02X}", raw[3], raw[2])
        } else {
            "-- → --".into()
        };
        let line = format!(
            "{:02}:{:02}:{:02}.{:03} UTC {direction:7} {addr} {meaning} | {}",
            (s / 3600) % 24,
            (s / 60) % 60,
            s % 60,
            stamp.subsec_millis(),
            hex(raw)
        );
        self.bytes += line.len();
        self.lines.push_back(line);
        while self.bytes > 1 << 20 || self.lines.len() > 8192 {
            self.bytes -= self.lines.pop_front().unwrap().len();
            self.evicted += 1;
        }
    }
    pub fn receive(&mut self, packet: Packet) {
        let (direction, meaning) = match &packet {
            Packet::Frame(b) => (if b[3] == CONTROLLER { "ECHO" } else { "RX" }, decode(b)),
            Packet::Collision(_) => ("RX", "collision (FC), partial frame discarded".into()),
            Packet::Invalid(_) => ("RX", "incomplete/noise, resynchronising".into()),
        };
        self.push(direction, packet.bytes(), &meaning);
    }
    pub fn save(&self, path: &std::path::Path) -> io::Result<()> {
        let mut file = std::io::BufWriter::new(
            std::fs::OpenOptions::new()
                .write(true)
                .create_new(true)
                .open(path)?,
        );
        writeln!(
            file,
            "CI-V desktop log; UTC times; {} oldest entries evicted",
            self.evicted
        )?;
        for line in &self.lines {
            writeln!(file, "{line}")?;
        }
        file.flush()
    }
}
