//! Read-only control-port access and the hex viewer's data model.
use crate::image::{crc32, invalid};
use std::{
    io::{self, BufRead, BufReader, Read, Write},
    net::{IpAddr, SocketAddr, TcpStream},
    sync::{
        Arc,
        atomic::{AtomicBool, Ordering},
    },
    thread,
    time::Duration,
};

pub const CHUNK: usize = 32 * 1024;
pub const MAX_VIEW: usize = 32 * 1024 * 1024;
pub const MAX_RANGE: usize = 512 * 1024 * 1024;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Region {
    Flash,
    Eeprom,
    Ram,
    Lcd,
    Log,
}
impl Region {
    pub const ALL: [Self; 5] = [Self::Flash, Self::Eeprom, Self::Ram, Self::Lcd, Self::Log];
    pub fn name(self) -> &'static str {
        match self {
            Self::Flash => "flash",
            Self::Eeprom => "eeprom",
            Self::Ram => "ram",
            Self::Lcd => "lcd",
            Self::Log => "log",
        }
    }
}

pub fn number(s: &str) -> io::Result<usize> {
    let s = s.trim();
    if let Some(hex) = s.strip_prefix("0x").or_else(|| s.strip_prefix("0X")) {
        usize::from_str_radix(hex, 16)
    } else {
        s.parse()
    }
    .map_err(|_| invalid("use decimal or 0x-prefixed hex"))
}

pub fn check_range(offset: usize, length: usize) -> io::Result<()> {
    if length == 0 || length > MAX_RANGE || offset.checked_add(length).is_none() {
        return Err(invalid(
            "range must be 1 byte to 512 MiB without address overflow",
        ));
    }
    Ok(())
}

/// Generic transport makes the complete command/header/binary exchange testable
/// without sockets. The only command this module can construct is `read`.
pub fn read_chunk(
    stream: impl Read + Write,
    region: Region,
    offset: usize,
    length: usize,
) -> io::Result<Vec<u8>> {
    if length == 0 || length > CHUNK || offset.checked_add(length).is_none() {
        return Err(invalid("invalid control-port chunk"));
    }
    let mut stream = BufReader::new(stream);
    writeln!(stream.get_mut(), "read {} {offset} {length}", region.name())?;
    stream.get_mut().flush()?;
    let mut head = Vec::new();
    stream.by_ref().take(1025).read_until(b'\n', &mut head)?;
    if head.len() > 1024 || head.last() != Some(&b'\n') {
        return Err(invalid("missing or oversized read header"));
    }
    let head = std::str::from_utf8(&head).map_err(|_| invalid("non-text read header"))?;
    let words: Vec<_> = head.split_ascii_whitespace().collect();
    if words.first() != Some(&"ok") {
        return Err(invalid(head.trim()));
    }
    if words.len() != 3 || words[1].parse::<usize>().ok() != Some(length) {
        return Err(invalid("read length mismatch"));
    }
    let sum = u32::from_str_radix(words[2], 16).map_err(|_| invalid("bad read CRC"))?;
    let mut bytes = vec![0; length];
    stream.read_exact(&mut bytes)?;
    if crc32(&bytes) != sum {
        return Err(invalid(
            "read CRC mismatch: live bytes may have changed; retry",
        ));
    }
    Ok(bytes)
}

/// Calls the sink only for verified, complete chunks. Used both for display and
/// streaming file export; failed ranges are never presented as complete.
pub fn chunks(
    offset: usize,
    length: usize,
    mut read: impl FnMut(usize, usize) -> io::Result<Vec<u8>>,
    mut sink: impl FnMut(&[u8], usize) -> io::Result<()>,
) -> io::Result<()> {
    check_range(offset, length)?;
    let mut done = 0;
    while done < length {
        let size = CHUNK.min(length - done);
        let bytes = read(offset + done, size)?;
        if bytes.len() != size {
            return Err(invalid("short memory chunk"));
        }
        done += size;
        sink(&bytes, done)?;
    }
    Ok(())
}

#[derive(Clone)]
pub struct Control {
    pub ip: IpAddr,
    pub stop: Arc<AtomicBool>,
}
impl Control {
    pub fn new(ip: IpAddr) -> Self {
        Self {
            ip,
            stop: Arc::new(AtomicBool::new(false)),
        }
    }
    pub fn cancelled(&self) -> io::Result<()> {
        if self.stop.load(Ordering::Relaxed) {
            Err(io::Error::new(io::ErrorKind::Interrupted, "read cancelled"))
        } else {
            Ok(())
        }
    }
    pub fn read(&self, region: Region, offset: usize, length: usize) -> io::Result<Vec<u8>> {
        // The board accepts a single control client. Yield between chunks and
        // retry refused connections while the live LCD/info worker owns it.
        for attempt in 0..=30 {
            self.cancelled()?;
            match TcpStream::connect_timeout(
                &SocketAddr::new(self.ip, 7305),
                Duration::from_secs(2),
            ) {
                Ok(stream) => {
                    stream.set_read_timeout(Some(Duration::from_secs(2)))?;
                    stream.set_write_timeout(Some(Duration::from_secs(2)))?;
                    return read_chunk(stream, region, offset, length);
                }
                Err(e) if e.kind() == io::ErrorKind::ConnectionRefused && attempt < 30 => {
                    thread::sleep(Duration::from_millis(100))
                }
                Err(e) => return Err(e),
            }
        }
        unreachable!()
    }
}

#[derive(Clone, Debug)]
pub struct Watch {
    pub region: Region,
    pub address: usize,
    pub length: usize,
    pub bytes: Vec<u8>,
    pub changed: Vec<bool>,
    pub error: String,
}
impl Watch {
    pub fn new(region: Region, address: usize, length: usize) -> io::Result<Self> {
        check_range(address, length)?;
        if length > 64 {
            return Err(invalid("watch length must be 1 to 64 bytes"));
        }
        Ok(Self {
            region,
            address,
            length,
            bytes: Vec::new(),
            changed: Vec::new(),
            error: String::new(),
        })
    }
    pub fn update(&mut self, result: io::Result<Vec<u8>>) {
        match result {
            Ok(bytes) if bytes.len() == self.length => {
                self.changed = bytes
                    .iter()
                    .enumerate()
                    .map(|(i, b)| self.bytes.get(i).is_some_and(|old| old != b))
                    .collect();
                self.bytes = bytes;
                self.error.clear();
            }
            Ok(_) => self.error = "short watch read".into(),
            Err(e) => self.error = e.to_string(),
        }
    }
}

pub fn pattern(query: &str, hex: bool) -> io::Result<Vec<u8>> {
    let bytes = if hex {
        let digits: String = query.chars().filter(|c| !c.is_ascii_whitespace()).collect();
        if !digits.is_ascii() || digits.len() % 2 != 0 {
            return Err(invalid("hex search needs pairs of digits"));
        }
        digits
            .as_bytes()
            .chunks(2)
            .map(|pair| {
                u8::from_str_radix(std::str::from_utf8(pair).unwrap(), 16)
                    .map_err(|_| invalid("invalid hex search"))
            })
            .collect::<io::Result<Vec<_>>>()?
    } else {
        query.as_bytes().to_vec()
    };
    if bytes.is_empty() {
        return Err(invalid("enter bytes or text to search"));
    }
    Ok(bytes)
}

/// Next match, wrapping to the start. Searches the entire loaded range,
/// including matches that crossed a control-port chunk boundary.
pub fn search(bytes: &[u8], needle: &[u8], start: usize) -> Option<usize> {
    if needle.is_empty() || needle.len() > bytes.len() {
        return None;
    }
    let limit = bytes.len() - needle.len() + 1;
    let start = start.min(limit);
    (start..limit)
        .chain(0..start)
        .find(|&i| &bytes[i..i + needle.len()] == needle)
}

pub fn ascii(byte: u8) -> char {
    if (0x20..=0x7e).contains(&byte) {
        byte as char
    } else {
        '.'
    }
}
