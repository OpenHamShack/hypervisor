//! A small all-stop RSP client. No memory/register writes, arbitrary monitor
//! commands, or MMIO opt-in. Shares the board's framing and register definition.
use crate::image::invalid;
use gdbstub::{
    packet::{self, Decoder, Event, Out},
    regs::{G_HEX, Regs},
};
use std::{
    io::{self, Read, Write},
    sync::{
        Arc,
        atomic::{AtomicBool, Ordering},
    },
    time::{Duration, Instant},
};

pub use gdbstub::regs::Regs as Registers;

struct Bytes(Vec<u8>);
impl Out for Bytes {
    fn put(&mut self, bytes: &[u8]) {
        self.0.extend_from_slice(bytes);
    }
}
pub fn frame(payload: &[u8]) -> Vec<u8> {
    let mut out = Bytes(Vec::new());
    packet::send(&mut out, payload);
    out.0
}
pub fn registers(payload: &[u8]) -> io::Result<Regs> {
    if payload.len() != G_HEX {
        return Err(invalid(
            "unexpected register layout (expected r0–r15, CPSR, d0–d31, FPSCR)",
        ));
    }
    let mut regs = Regs::default();
    regs.read_g(payload)
        .ok_or_else(|| invalid("invalid register packet"))?;
    Ok(regs)
}
pub fn unhex(payload: &[u8]) -> io::Result<Vec<u8>> {
    if payload.len() % 2 != 0 {
        return Err(invalid("odd-length memory reply"));
    }
    let mut bytes = vec![0; payload.len() / 2];
    gdbstub::hex::bytes(payload, &mut bytes).ok_or_else(|| invalid("invalid hex reply"))?;
    Ok(bytes)
}
pub fn is_stop(payload: &[u8]) -> bool {
    payload.len() >= 3
        && matches!(payload[0], b'T' | b'S')
        && payload[1..3].iter().all(u8::is_ascii_hexdigit)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Breakpoint {
    pub address: u32,
    pub kind: u8,
}
impl Breakpoint {
    pub fn new(address: u32, kind: u8) -> io::Result<Self> {
        if !matches!(kind, 2..=4) || address % if kind == 4 { 4 } else { 2 } != 0 {
            return Err(invalid(
                "breakpoint needs aligned address and kind 2 (Thumb16), 3 (Thumb32) or 4 (ARM)",
            ));
        }
        Ok(Self { address, kind })
    }
}

pub struct Rsp<S> {
    stream: S,
    decoder: Decoder,
    no_ack: bool,
    last: Vec<u8>,
    retries: u8,
    memory_chunk: usize,
    pub stop: Arc<AtomicBool>,
    pub running: bool,
}
impl<S: Read + Write> Rsp<S> {
    pub fn new(stream: S, stop: Arc<AtomicBool>) -> Self {
        Self {
            stream,
            decoder: Decoder::new(),
            no_ack: false,
            last: Vec::new(),
            retries: 0,
            memory_chunk: (packet::MAX - 1) / 2,
            stop,
            running: false,
        }
    }
    fn send(&mut self, payload: &[u8]) -> io::Result<()> {
        self.last = frame(payload);
        self.retries = 0;
        self.stream.write_all(&self.last)?;
        self.stream.flush()
    }
    /// A socket timeout is just an idle poll; the decoder retains partial frames.
    pub fn poll(&mut self) -> io::Result<Option<Vec<u8>>> {
        let mut byte = [0];
        let end = Instant::now() + Duration::from_millis(100);
        loop {
            if Instant::now() >= end {
                return Ok(None);
            }
            match self.stream.read(&mut byte) {
                Ok(0) => {
                    return Err(io::Error::new(
                        io::ErrorKind::UnexpectedEof,
                        "GDB connection closed",
                    ));
                }
                Ok(_) => {}
                Err(e)
                    if matches!(
                        e.kind(),
                        io::ErrorKind::WouldBlock | io::ErrorKind::TimedOut
                    ) =>
                {
                    return Ok(None);
                }
                Err(e) if e.kind() == io::ErrorKind::Interrupted => continue,
                Err(e) => return Err(e),
            }
            match self.decoder.feed(byte[0]) {
                Some(Event::Packet) => {
                    if !self.no_ack {
                        self.stream.write_all(b"+")?;
                        self.stream.flush()?;
                    }
                    return Ok(Some(self.decoder.packet().to_vec()));
                }
                Some(Event::BadChecksum) => {
                    self.stream.write_all(b"-")?;
                    self.stream.flush()?;
                    self.retries += 1;
                    if self.retries > 3 {
                        return Err(invalid("repeated bad GDB checksums"));
                    }
                }
                Some(Event::Nack) => {
                    self.retries += 1;
                    if self.retries > 3 || self.last.is_empty() {
                        return Err(invalid("GDB refused packet repeatedly"));
                    }
                    self.stream.write_all(&self.last)?;
                    self.stream.flush()?;
                }
                Some(Event::TooLong) => return Err(invalid("oversized GDB packet")),
                _ => {}
            }
        }
    }
    fn reply(&mut self, timeout: Duration, cancellable: bool) -> io::Result<Vec<u8>> {
        let end = Instant::now() + timeout;
        loop {
            if cancellable && self.stop.load(Ordering::Relaxed) {
                return Err(io::Error::new(
                    io::ErrorKind::Interrupted,
                    "debugger closing",
                ));
            }
            if Instant::now() >= end {
                return Err(io::Error::new(
                    io::ErrorKind::TimedOut,
                    "GDB reply timed out",
                ));
            }
            if let Some(payload) = self.poll()? {
                // Monitor commands can emit O<hex> console packets before OK.
                if payload.starts_with(b"O") && payload != b"OK" {
                    unhex(&payload[1..])?;
                    continue;
                }
                if payload.len() == 3
                    && payload[0] == b'E'
                    && payload[1..].iter().all(u8::is_ascii_hexdigit)
                {
                    return Err(invalid(format!(
                        "Stub refused: {}",
                        String::from_utf8_lossy(&payload)
                    )));
                }
                return Ok(payload);
            }
        }
    }
    fn request(&mut self, payload: &[u8]) -> io::Result<Vec<u8>> {
        self.send(payload)?;
        self.reply(Duration::from_secs(3), true)
    }
    fn ok(&mut self, payload: &[u8]) -> io::Result<()> {
        if self.request(payload)? == b"OK" {
            Ok(())
        } else {
            Err(invalid("GDB command not supported or unexpected reply"))
        }
    }
    pub fn attach(&mut self) -> io::Result<Vec<u8>> {
        let supported = self.request(b"qSupported:swbreak+")?;
        for value in supported.split(|b| *b == b';') {
            if let Some(size) = value.strip_prefix(b"PacketSize=") {
                let size = std::str::from_utf8(size)
                    .ok()
                    .and_then(|s| usize::from_str_radix(s, 16).ok())
                    .filter(|n| *n >= G_HEX)
                    .ok_or_else(|| invalid("stub packet limit cannot hold its registers"))?;
                self.memory_chunk = ((size.min(packet::MAX) - 1) / 2).min(2047);
            }
        }
        if supported
            .split(|b| *b == b';')
            .any(|s| s == b"QStartNoAckMode+")
        {
            self.ok(b"QStartNoAckMode")?;
            self.no_ack = true;
        }
        // These settings survive detach in hv, so explicitly restore safe reads
        // and virtual addresses even if an earlier debugger changed them.
        self.ok(b"qRcmd,6d6d696f206f6666")?; // mmio off
        self.ok(b"qRcmd,61646472207661")?; // addr va
        let stop = self.request(b"?")?;
        if !is_stop(&stop) {
            return Err(invalid("GDB did not report a halted guest"));
        }
        self.running = false;
        Ok(stop)
    }
    fn halted(&self) -> io::Result<()> {
        if self.running {
            Err(invalid("halt the CPU first"))
        } else {
            Ok(())
        }
    }
    pub fn read_registers(&mut self) -> io::Result<Regs> {
        self.halted()?;
        registers(&self.request(b"g")?)
    }
    pub fn memory(
        &mut self,
        address: u32,
        length: usize,
        mut progress: impl FnMut(usize),
    ) -> io::Result<Vec<u8>> {
        self.halted()?;
        if length == 0
            || length > crate::memory::MAX_VIEW
            || address as u64 + length as u64 > 1u64 << 32
        {
            return Err(invalid(
                "GDB memory range must be 1 byte to 32 MiB in 32-bit address space",
            ));
        }
        let mut bytes = Vec::with_capacity(length);
        while bytes.len() < length {
            let size = self.memory_chunk.min(length - bytes.len());
            let reply = self.request(
                format!("m{:x},{size:x}", address as u64 + bytes.len() as u64).as_bytes(),
            )?;
            let part = unhex(&reply)?;
            if part.is_empty() || part.len() > size {
                return Err(invalid("empty or oversized GDB memory reply"));
            }
            bytes.extend_from_slice(&part);
            progress(bytes.len());
            // A short reply is an unmapped boundary, never fill with zeroes.
            if part.len() < size {
                return Err(invalid(format!(
                    "Unmapped memory after {} bytes; requested {length}",
                    bytes.len()
                )));
            }
        }
        Ok(bytes)
    }
    pub fn breakpoint(&mut self, bp: Breakpoint, set: bool) -> io::Result<()> {
        self.halted()?;
        Breakpoint::new(bp.address, bp.kind)?;
        self.ok(format!(
            "{}0,{:x},{}",
            if set { 'Z' } else { 'z' },
            bp.address,
            bp.kind
        )
        .as_bytes())
    }
    pub fn resume(&mut self, step: bool) -> io::Result<()> {
        self.halted()?;
        self.send(if step { b"s" } else { b"c" })?;
        self.running = true;
        Ok(())
    }
    pub fn interrupt(&mut self) -> io::Result<()> {
        self.stream.write_all(&[3])?;
        self.stream.flush()
    }
    pub fn stopped(&mut self, payload: &[u8]) -> io::Result<()> {
        if !is_stop(payload) {
            return Err(invalid(format!(
                "unexpected running reply: {}",
                String::from_utf8_lossy(payload)
            )));
        }
        self.running = false;
        Ok(())
    }
    /// D is valid even while running. Ignore an outstanding step/interrupt stop
    /// packet on the way to OK. Closing the socket remains hv's fallback detach.
    pub fn detach(&mut self) -> io::Result<()> {
        self.send(b"D")?;
        for _ in 0..3 {
            let reply = self.reply(Duration::from_secs(1), false)?;
            if reply == b"OK" {
                self.running = true;
                return Ok(());
            }
            if !is_stop(&reply) {
                break;
            }
        }
        Err(invalid("detach was not acknowledged; closing GDB socket"))
    }
}

#[derive(Debug)]
pub struct Instruction {
    pub address: u32,
    pub text: String,
    pub current: bool,
}
pub fn disassemble(bytes: &[u8], base: u32, pc: u32, thumb: bool) -> Vec<Instruction> {
    let mut decoder = armdis::Decoder::new(if thumb {
        armdis::Mode::Thumb
    } else {
        armdis::Mode::Arm
    });
    let mut at = 0;
    let mut rows = Vec::new();
    while at < bytes.len() {
        let address = base.wrapping_add(at as u32);
        // PC is the reliable Thumb boundary; earlier halfwords are displayed as
        // raw context, avoiding a guessed 32-bit instruction spanning the PC.
        if thumb && address < pc {
            if let Some(pair) = bytes.get(at..at + 2) {
                rows.push(Instruction {
                    address,
                    text: format!(
                        ".short 0x{:04x}  ; before PC",
                        u16::from_le_bytes([pair[0], pair[1]])
                    ),
                    current: false,
                });
                at += 2;
                continue;
            } else {
                break;
            }
        }
        let insn = decoder.decode(&bytes[at..], address);
        if insn.len == 0 {
            break;
        }
        rows.push(Instruction {
            address,
            text: insn.text.as_str().into(),
            current: address == pc,
        });
        at += insn.len as usize;
    }
    rows
}
