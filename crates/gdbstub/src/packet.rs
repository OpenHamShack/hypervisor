//! Packet framing: `$payload#cs`, where cs is the payload's byte sum mod
//! 256 in two hex digits, `}` escapes the next byte (XOR 0x20), a lone
//! 0x03 between packets is the user's interrupt, and `+`/`-` acknowledge.
//!
//! Decoding is a byte-at-a-time state machine, because the bytes arrive
//! from a ring in whatever pieces TCP made of them. The payload is kept
//! unescaped; the checksum is over the bytes as sent.
//!
//! Encoding streams: `Writer` emits the `$`, escapes and sums as the reply
//! is written (it is a `core::fmt::Write`), and `finish` adds `#cs`. A
//! register dump or a memory read is written straight to the wire this
//! way, without a buffer the size of the reply.
//!
//! Retransmission is not done. GDB's `-` asks for the last packet again,
//! but the transport is TCP, which never corrupts a byte, so a `-` cannot
//! happen short of a bug; the stub asks GDB to stop acknowledging at all
//! (QStartNoAckMode) as soon as it connects.

use crate::hex;

/// The largest payload taken or sent: what qSupported's PacketSize
/// announces (in hex there: 0x1000). A memory read answers at most
/// (MAX - 1) / 2 bytes.
pub const MAX: usize = 4096;

/// What a byte completed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Event {
    /// A whole packet with a good checksum: `Decoder::packet` has it.
    Packet,
    /// A whole packet whose checksum was wrong.
    BadChecksum,
    /// A packet longer than `MAX`: dropped, and answered with an error.
    TooLong,
    /// 0x03 outside a packet: stop the target.
    Interrupt,
    Ack,
    Nack,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum State {
    Idle,
    Data,
    Cs1,
    Cs2,
}

pub struct Decoder {
    buf: [u8; MAX],
    len: usize,
    state: State,
    sum: u8,
    cs: u8,
    escape: bool,
    overflow: bool,
    /// The checksum's first digit was not hex.
    bad_cs: bool,
}

impl Decoder {
    pub const fn new() -> Decoder {
        Decoder { buf: [0; MAX], len: 0, state: State::Idle, sum: 0, cs: 0, escape: false, overflow: false, bad_cs: false }
    }

    /// The payload of the last `Event::Packet`, unescaped.
    pub fn packet(&self) -> &[u8] {
        &self.buf[..self.len]
    }

    /// Forget any packet half-received (a new client).
    pub fn reset(&mut self) {
        self.state = State::Idle;
        self.len = 0;
    }

    pub fn feed(&mut self, b: u8) -> Option<Event> {
        match self.state {
            State::Idle => match b {
                b'$' => {
                    self.start();
                    None
                }
                0x03 => Some(Event::Interrupt),
                b'+' => Some(Event::Ack),
                b'-' => Some(Event::Nack),
                // Anything else between packets is noise: skipped.
                _ => None,
            },
            State::Data => {
                match b {
                    // A '$' inside a packet means the last one was cut
                    // short: start again from here.
                    b'$' => self.start(),
                    b'#' if !self.escape => self.state = State::Cs1,
                    _ => {
                        self.sum = self.sum.wrapping_add(b);
                        let c = if self.escape {
                            self.escape = false;
                            b ^ 0x20
                        } else if b == b'}' {
                            self.escape = true;
                            return None;
                        } else {
                            b
                        };
                        if self.len < MAX {
                            self.buf[self.len] = c;
                            self.len += 1;
                        } else {
                            self.overflow = true;
                        }
                    }
                }
                None
            }
            State::Cs1 => {
                self.state = State::Cs2;
                self.bad_cs = hex::val(b).is_none();
                self.cs = hex::val(b).unwrap_or(0) << 4;
                None
            }
            State::Cs2 => {
                self.state = State::Idle;
                let bad_digit = self.bad_cs || hex::val(b).is_none();
                let cs = self.cs | hex::val(b).unwrap_or(0);
                Some(if self.overflow {
                    Event::TooLong
                } else if bad_digit || cs != self.sum {
                    Event::BadChecksum
                } else {
                    Event::Packet
                })
            }
        }
    }

    fn start(&mut self) {
        self.state = State::Data;
        self.len = 0;
        self.sum = 0;
        self.escape = false;
        self.overflow = false;
    }
}

impl Default for Decoder {
    fn default() -> Self {
        Self::new()
    }
}

/// Where framed bytes go: the ring to the network core, or a test's Vec.
pub trait Out {
    fn put(&mut self, bytes: &[u8]);
}

/// One packet being written: `$` already out, the payload escaped and
/// summed as it goes, `finish` for the `#cs`.
pub struct Writer<'a> {
    out: &'a mut dyn Out,
    sum: u8,
}

impl<'a> Writer<'a> {
    pub fn new(out: &'a mut dyn Out) -> Writer<'a> {
        out.put(b"$");
        Writer { out, sum: 0 }
    }

    pub fn bytes(&mut self, data: &[u8]) {
        // Runs of bytes that need no escape go out in one piece.
        let mut start = 0;
        for (i, &b) in data.iter().enumerate() {
            // '*' would start a run-length repeat; the others frame.
            if matches!(b, b'$' | b'#' | b'}' | b'*') {
                self.raw(&data[start..i]);
                self.raw(&[b'}', b ^ 0x20]);
                start = i + 1;
            }
        }
        self.raw(&data[start..]);
    }

    /// `data` as hex digit pairs.
    pub fn hex(&mut self, data: &[u8]) {
        let mut chunk = [0u8; 64];
        for part in data.chunks(32) {
            for (i, &b) in part.iter().enumerate() {
                chunk[2 * i] = hex::DIGITS[(b >> 4) as usize];
                chunk[2 * i + 1] = hex::DIGITS[(b & 15) as usize];
            }
            self.raw(&chunk[..2 * part.len()]);
        }
    }

    /// A little-endian value of `n` bytes as hex: a register.
    pub fn le(&mut self, v: u64, n: usize) {
        self.hex(&v.to_le_bytes()[..n]);
    }

    pub fn finish(self) {
        let s = self.sum;
        self.out.put(&[b'#', hex::DIGITS[(s >> 4) as usize], hex::DIGITS[(s & 15) as usize]]);
    }

    /// Bytes known to need no escaping.
    fn raw(&mut self, b: &[u8]) {
        self.sum = b.iter().fold(self.sum, |s, &x| s.wrapping_add(x));
        self.out.put(b);
    }
}

impl core::fmt::Write for Writer<'_> {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        self.bytes(s.as_bytes());
        Ok(())
    }
}

/// A whole packet with a fixed payload.
pub fn send(out: &mut dyn Out, payload: &[u8]) {
    let mut w = Writer::new(out);
    w.bytes(payload);
    w.finish();
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use std::vec::Vec;

    impl Out for Vec<u8> {
        fn put(&mut self, bytes: &[u8]) {
            self.extend_from_slice(bytes);
        }
    }

    fn feed_all(d: &mut Decoder, s: &[u8]) -> Vec<Event> {
        s.iter().filter_map(|&b| d.feed(b)).collect()
    }

    #[test]
    fn a_packet_its_ack_and_an_interrupt() {
        let mut d = Decoder::new();
        assert_eq!(feed_all(&mut d, b"+$g#67"), [Event::Ack, Event::Packet]);
        assert_eq!(d.packet(), b"g");
        assert_eq!(feed_all(&mut d, b"\x03-"), [Event::Interrupt, Event::Nack]);
        // The checksum's digits in either case.
        assert_eq!(feed_all(&mut d, b"$qSupported#37"), [Event::Packet]);
        assert_eq!(feed_all(&mut d, b"$m0,4#FD"), [Event::Packet]);
        assert_eq!(d.packet(), b"m0,4");
    }

    #[test]
    fn a_bad_checksum_and_a_resync() {
        let mut d = Decoder::new();
        assert_eq!(feed_all(&mut d, b"$g#68"), [Event::BadChecksum]);
        assert_eq!(feed_all(&mut d, b"$g#6x"), [Event::BadChecksum]);
        assert_eq!(feed_all(&mut d, b"$g#x7"), [Event::BadChecksum]);
        // A packet cut short by a new one: the new one counts.
        assert_eq!(feed_all(&mut d, b"$m2000$g#67"), [Event::Packet]);
        assert_eq!(d.packet(), b"g");
    }

    #[test]
    fn escapes_both_ways() {
        let payload = b"X20000000,4:\x24\x23\x7d\x2a";
        let mut wire = Vec::new();
        send(&mut wire, payload);
        assert_eq!(&wire[..], b"$X20000000,4:}\x04}\x03}\x5d}\x0a#d6".as_slice());
        let mut d = Decoder::new();
        assert_eq!(feed_all(&mut d, &wire), [Event::Packet]);
        assert_eq!(d.packet(), payload);
    }

    #[test]
    fn checksum_is_the_byte_sum_of_what_is_sent() {
        let mut wire = Vec::new();
        send(&mut wire, b"OK");
        assert_eq!(wire, b"$OK#9a");
        let mut wire = Vec::new();
        let mut w = Writer::new(&mut wire);
        w.le(0x2005_2e30, 4);
        w.finish();
        assert_eq!(wire, b"$302e0520#c1");
    }

    #[test]
    fn an_overlong_packet_is_refused_not_overrun() {
        let mut d = Decoder::new();
        let mut s = Vec::from(&b"$M0,1:"[..]);
        s.resize(MAX + 100, b'0');
        s.extend_from_slice(b"#00");
        assert_eq!(feed_all(&mut d, &s), [Event::TooLong]);
        assert_eq!(feed_all(&mut d, b"$g#67"), [Event::Packet]);
    }
}
