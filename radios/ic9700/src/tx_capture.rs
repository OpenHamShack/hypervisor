//! Bounded host-only DR_MOD evidence. No output device or modulation route.
//! PCM24 mono, 48 kHz: word 0 of each four-word 96 kHz stereo frame pair.
use core::fmt::Write;
use parts::fpctl::{Error, Reply};
pub const RATE: usize = 48_000;
pub const MAX_SAMPLES: usize = RATE * 5;
pub const HEADER: usize = 44;
pub const MAX_BYTES: usize = HEADER + 3 * MAX_SAMPLES + 1;
pub const CHUNK: usize = 128;

pub struct Capture {
    bytes: [u8; MAX_BYTES],
    samples: usize,
    active: bool,
    full: bool,
    generation: u32,
    second_frame: bool,
}
impl Default for Capture { fn default() -> Self { Self::new() } }
impl Capture {
    pub const fn new() -> Self {
        Self { bytes: [0; MAX_BYTES], samples: 0, active: false,
            full: false, generation: 0, second_frame: false }
    }
    pub fn active(&self) -> bool { self.active }
    pub fn full(&self) -> bool { self.full }
    pub fn samples(&self) -> usize { self.samples }
    pub fn generation(&self) -> u32 { self.generation }
    pub fn start(&mut self) -> Result<(), Error> {
        if self.active { return Err(Error::Usage); }
        self.samples = 0;
        self.full = false;
        self.second_frame = false;
        self.generation = self.generation.wrapping_add(1);
        self.active = true;
        Ok(())
    }
    pub fn stop(&mut self) { self.active = false; self.header(); }
    /// SSIF controller starts its slot stream at L on an actual TEN edge.
    pub fn restart_slots(&mut self) { self.second_frame = false; }
    pub fn word(&mut self, slot: u32, word: u32) {
        if slot != 0 { return; }
        let keep = !self.second_frame;
        self.second_frame = !self.second_frame;
        if !self.active || !keep { return; }
        let at = HEADER + self.samples * 3;
        self.bytes[at..at + 3].copy_from_slice(&(word >> 8).to_le_bytes()[..3]);
        self.samples += 1;
        if self.samples == MAX_SAMPLES { self.full = true; self.stop(); }
    }
    fn header(&mut self) {
        let n = (self.samples * 3) as u32;
        self.bytes[HEADER + n as usize] = 0;
        self.bytes[..HEADER].copy_from_slice(&[
            b'R', b'I', b'F', b'F', 0,0,0,0, b'W',b'A',b'V',b'E',
            b'f',b'm',b't',b' ', 16,0,0,0, 1,0, 1,0,
            0x80,0xbb,0,0, 0x80,0x32,2,0, 3,0, 24,0,
            b'd',b'a',b't',b'a', 0,0,0,0,
        ]);
        self.bytes[4..8].copy_from_slice(&(36 + n + (n & 1)).to_le_bytes());
        self.bytes[40..44].copy_from_slice(&n.to_le_bytes());
    }
    pub fn wav(&self) -> Option<&[u8]> {
        (!self.active && self.generation != 0).then_some(&self.bytes[..self.length()])
    }
    fn length(&self) -> usize { HEADER + (self.samples * 3).next_multiple_of(2) }
    /// Core-0 serialised command/chunk reads avoid exposing mutable memory
    /// across cores. Generation/length accompany every chunk for downloads.
    pub fn command(&mut self, args: &[&str], out: &mut Reply) -> Result<(), Error> {
        match args {
            ["start"] => self.start()?,
            ["stop"] => self.stop(),
            ["status"] => {},
            ["read", off] => {
                let off: usize = off.parse().map_err(|_| Error::Usage)?;
                let bytes = self.wav().ok_or(Error::Usage)?;
                if off > bytes.len() { return Err(Error::Usage); }
                let end = off.saturating_add(CHUNK).min(bytes.len());
                let _ = write!(out, " txcap offset={off} data=");
                for b in &bytes[off..end] { let _ = write!(out, "{b:02x}"); }
            }
            _ => return Err(Error::Usage),
        }
        let _ = write!(out, " txcap active={} samples={} full={} generation={} length={}",
            self.active as u8, self.samples, self.full as u8, self.generation,
            self.length());
        Ok(())
    }
}

/// Guest-ohs raw console reserves RS (0x1e) followed by a host command line.
/// All other bytes pass immediately, without line buffering, to the guest.
pub struct ConsoleControl {
    line: [u8; 64],
    n: usize,
    command: bool,
    overflow: bool,
}
impl ConsoleControl {
    pub const fn new() -> Self { Self { line: [0; 64], n: 0, command: false, overflow: false } }
    pub fn feed(&mut self, b: u8, capture: &mut Capture, reply: &mut Reply) -> (bool, bool) {
        if !self.command {
            if b != 0x1e { return (true, false); }
            self.command = true; self.n = 0; self.overflow = false;
            return (false, false);
        }
        if b != b'\n' {
            if self.n < self.line.len() { self.line[self.n] = b; self.n += 1; }
            else { self.overflow = true; }
            return (false, false);
        }
        self.command = false;
        let mut words = [""; 4];
        let mut n = 0;
        if !self.overflow {
            if let Ok(line) = core::str::from_utf8(&self.line[..self.n]) {
                for w in line.split_ascii_whitespace() {
                    if n == words.len() { self.overflow = true; break; }
                    words[n] = w; n += 1;
                }
            } else { self.overflow = true; }
        }
        let result = if !self.overflow && words[..n] == ["tx", "status"] {
            tx_guard::guest_tx_log(reply).map_err(|_| Error::Usage)
        } else if !self.overflow && n > 0 && words[0] == "txpath" && cfg!(feature = "tx-path") {
            #[cfg(feature = "tx-path")]
            { crate::tx_path::control(&words[1..n], reply) }
            #[cfg(not(feature = "tx-path"))]
            { Err(Error::Usage) }
        } else if !self.overflow && n > 0 && words[0] == "txcap" {
            capture.command(&words[1..n], reply)
        } else { Err(Error::Usage) };
        if let Err(e) = result { *reply = Reply::error(e); }
        (false, true)
    }
}
