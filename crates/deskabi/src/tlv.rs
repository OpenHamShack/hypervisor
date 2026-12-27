//! TLV: the encoding for records that must grow without an ABI change.
//!
//! A stream of `tag u16, len u16, value[len]`, little endian, packed with
//! no padding. A reader skips any tag it does not know, using `len`, so a
//! newer hv can add tags that an older Desk app passes over. That is the
//! one kind of change that does not bump the ABI (lib.rs, "When to bump").
//!
//! Two conventions are built on it:
//! - **Fields** ([`fields`]): named, typed values for INSPECT, DEVICES and
//!   GET_SYSREGS. What a device or register *is* lives in hv's models, so
//!   the Desk side must be able to show fields it has never heard of.
//! - **Trace filters** ([`crate::trace::TraceFilter`]): TRACE_SET's
//!   payload, so a later filter kind is a new tag.

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Malformed;

/// Writes TLVs into a borrowed buffer. Once something does not fit, it
/// and everything after it are left out and [`Writer::overflowed`] says
/// so: the reader then has a well-formed, truncated stream.
pub struct Writer<'a> {
    buf: &'a mut [u8],
    len: usize,
    overflow: bool,
}

impl<'a> Writer<'a> {
    pub fn new(buf: &'a mut [u8]) -> Writer<'a> {
        Writer { buf, len: 0, overflow: false }
    }

    pub fn len(&self) -> usize {
        self.len
    }

    pub fn is_empty(&self) -> bool {
        self.len == 0
    }

    pub fn overflowed(&self) -> bool {
        self.overflow
    }

    pub fn bytes(&self) -> &[u8] {
        &self.buf[..self.len]
    }

    /// One TLV whose value is the parts concatenated.
    pub fn put(&mut self, tag: u16, parts: &[&[u8]]) -> bool {
        let n: usize = parts.iter().map(|p| p.len()).sum();
        if self.overflow || n > u16::MAX as usize || self.len + 4 + n > self.buf.len() {
            self.overflow = true;
            return false;
        }
        self.buf[self.len..self.len + 2].copy_from_slice(&tag.to_le_bytes());
        self.buf[self.len + 2..self.len + 4].copy_from_slice(&(n as u16).to_le_bytes());
        self.len += 4;
        for p in parts {
            self.buf[self.len..self.len + p.len()].copy_from_slice(p);
            self.len += p.len();
        }
        true
    }
}

/// Iterates `(tag, value)` over a stream; a record that runs past the end
/// is an error, after which the iterator stops.
pub struct Reader<'a> {
    buf: &'a [u8],
}

impl<'a> Reader<'a> {
    pub fn new(buf: &'a [u8]) -> Reader<'a> {
        Reader { buf }
    }
}

impl<'a> Iterator for Reader<'a> {
    type Item = Result<(u16, &'a [u8]), Malformed>;

    fn next(&mut self) -> Option<Self::Item> {
        if self.buf.is_empty() {
            return None;
        }
        if self.buf.len() < 4 {
            self.buf = &[];
            return Some(Err(Malformed));
        }
        let tag = u16::from_le_bytes([self.buf[0], self.buf[1]]);
        let n = u16::from_le_bytes([self.buf[2], self.buf[3]]) as usize;
        if self.buf.len() < 4 + n {
            self.buf = &[];
            return Some(Err(Malformed));
        }
        let v = &self.buf[4..4 + n];
        self.buf = &self.buf[4 + n..];
        Some(Ok((tag, v)))
    }
}

/// Named, typed fields: each TLV's tag is its kind, and its value is
/// `name_len u8, name (UTF-8, at most 63 bytes), payload`.
///
/// | Tag | Kind | Payload |
/// | --- | --- | --- |
/// | 0x01 | U32 | u32, shown in decimal |
/// | 0x02 | U64 | u64, decimal |
/// | 0x03 | I64 | i64, decimal |
/// | 0x04 | BOOL | u8, 0 or 1 |
/// | 0x05 | STR | UTF-8 text |
/// | 0x06 | BYTES | raw bytes, shown as hex |
/// | 0x07 | HEX32 | u32, shown in hex (a register) |
/// | 0x08 | HEX64 | u64, in hex |
/// | 0x10 | BEGIN | none: a group of the fields up to its END, named |
/// | 0x11 | END | none (name empty) |
///
/// Any other tag is `Value::Unknown`: shown as "?" by a reader that
/// does not know it, never an error.
pub mod fields {
    use super::{Malformed, Reader as Tlv, Writer as TlvWriter};

    pub const U32: u16 = 0x01;
    pub const U64: u16 = 0x02;
    pub const I64: u16 = 0x03;
    pub const BOOL: u16 = 0x04;
    pub const STR: u16 = 0x05;
    pub const BYTES: u16 = 0x06;
    pub const HEX32: u16 = 0x07;
    pub const HEX64: u16 = 0x08;
    pub const BEGIN: u16 = 0x10;
    pub const END: u16 = 0x11;
    pub const NAME_MAX: usize = 63;

    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    pub enum Value<'a> {
        U32(u32),
        U64(u64),
        I64(i64),
        Bool(bool),
        Str(&'a str),
        Bytes(&'a [u8]),
        Hex32(u32),
        Hex64(u64),
        Begin,
        End,
        Unknown(u16, &'a [u8]),
    }

    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    pub struct Field<'a> {
        pub name: &'a str,
        pub value: Value<'a>,
    }

    pub struct Writer<'a> {
        pub tlv: TlvWriter<'a>,
    }

    impl<'a> Writer<'a> {
        pub fn new(buf: &'a mut [u8]) -> Writer<'a> {
            Writer { tlv: TlvWriter::new(buf) }
        }

        fn field(&mut self, tag: u16, name: &str, payload: &[u8]) -> bool {
            let mut n = name.len().min(NAME_MAX);
            while !name.is_char_boundary(n) {
                n -= 1;
            }
            self.tlv.put(tag, &[&[n as u8], &name.as_bytes()[..n], payload])
        }

        pub fn u32(&mut self, name: &str, v: u32) -> bool {
            self.field(U32, name, &v.to_le_bytes())
        }
        pub fn u64(&mut self, name: &str, v: u64) -> bool {
            self.field(U64, name, &v.to_le_bytes())
        }
        pub fn i64(&mut self, name: &str, v: i64) -> bool {
            self.field(I64, name, &v.to_le_bytes())
        }
        pub fn bool(&mut self, name: &str, v: bool) -> bool {
            self.field(BOOL, name, &[v as u8])
        }
        pub fn str(&mut self, name: &str, v: &str) -> bool {
            self.field(STR, name, v.as_bytes())
        }
        pub fn bytes(&mut self, name: &str, v: &[u8]) -> bool {
            self.field(BYTES, name, v)
        }
        pub fn hex32(&mut self, name: &str, v: u32) -> bool {
            self.field(HEX32, name, &v.to_le_bytes())
        }
        pub fn hex64(&mut self, name: &str, v: u64) -> bool {
            self.field(HEX64, name, &v.to_le_bytes())
        }
        pub fn begin(&mut self, name: &str) -> bool {
            self.field(BEGIN, name, &[])
        }
        pub fn end(&mut self) -> bool {
            self.field(END, "", &[])
        }

        pub fn len(&self) -> usize {
            self.tlv.len()
        }
        pub fn is_empty(&self) -> bool {
            self.tlv.is_empty()
        }
        pub fn overflowed(&self) -> bool {
            self.tlv.overflowed()
        }
    }

    pub struct Reader<'a> {
        tlv: Tlv<'a>,
    }

    impl<'a> Reader<'a> {
        pub fn new(buf: &'a [u8]) -> Reader<'a> {
            Reader { tlv: Tlv::new(buf) }
        }
    }

    fn fixed<const N: usize>(p: &[u8]) -> Result<[u8; N], Malformed> {
        p.try_into().map_err(|_| Malformed)
    }

    pub fn decode(tag: u16, v: &[u8]) -> Result<Field<'_>, Malformed> {
        let n = *v.first().ok_or(Malformed)? as usize;
        if n > NAME_MAX || v.len() < 1 + n {
            return Err(Malformed);
        }
        let name = core::str::from_utf8(&v[1..1 + n]).map_err(|_| Malformed)?;
        let p = &v[1 + n..];
        let value = match tag {
            U32 => Value::U32(u32::from_le_bytes(fixed(p)?)),
            U64 => Value::U64(u64::from_le_bytes(fixed(p)?)),
            I64 => Value::I64(i64::from_le_bytes(fixed(p)?)),
            BOOL => match p {
                [0] => Value::Bool(false),
                [1] => Value::Bool(true),
                _ => return Err(Malformed),
            },
            STR => Value::Str(core::str::from_utf8(p).map_err(|_| Malformed)?),
            BYTES => Value::Bytes(p),
            HEX32 => Value::Hex32(u32::from_le_bytes(fixed(p)?)),
            HEX64 => Value::Hex64(u64::from_le_bytes(fixed(p)?)),
            BEGIN if p.is_empty() => Value::Begin,
            END if p.is_empty() => Value::End,
            BEGIN | END => return Err(Malformed),
            t => Value::Unknown(t, p),
        };
        Ok(Field { name, value })
    }

    impl<'a> Iterator for Reader<'a> {
        type Item = Result<Field<'a>, Malformed>;

        fn next(&mut self) -> Option<Self::Item> {
            Some(self.tlv.next()?.and_then(|(t, v)| decode(t, v)))
        }
    }
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::fields::{self, Field, Value};
    use super::*;
    use std::vec::Vec;

    #[test]
    fn fields_round_trip_with_groups_and_unknown_kinds_passed_over() {
        let mut buf = [0u8; 256];
        let mut w = fields::Writer::new(&mut buf);
        w.begin("ostm0");
        w.hex32("OSTMnCMP", 0x0001_86a0);
        w.u64("count", 12345);
        w.i64("drift", -4);
        w.bool("running", true);
        w.str("mode", "interval");
        w.bytes("fifo", &[1, 2, 3]);
        w.end();
        // A kind this reader has never heard of, from a newer hv.
        w.tlv.put(0x7f, &[&[3], b"new", &[9, 9]]);
        w.u32("after", 1);
        assert!(!w.overflowed());
        let n = w.len();
        let got: Vec<Field> = fields::Reader::new(&buf[..n]).map(|f| f.unwrap()).collect();
        let vals: Vec<(&str, Value)> = got.iter().map(|f| (f.name, f.value)).collect();
        assert_eq!(
            vals,
            [
                ("ostm0", Value::Begin),
                ("OSTMnCMP", Value::Hex32(0x186a0)),
                ("count", Value::U64(12345)),
                ("drift", Value::I64(-4)),
                ("running", Value::Bool(true)),
                ("mode", Value::Str("interval")),
                ("fifo", Value::Bytes(&[1, 2, 3])),
                ("", Value::End),
                ("new", Value::Unknown(0x7f, &[9, 9])),
                ("after", Value::U32(1)),
            ]
        );
    }

    #[test]
    fn a_full_buffer_truncates_cleanly() {
        let mut buf = [0u8; 30];
        let mut w = fields::Writer::new(&mut buf);
        assert!(w.u64("first", 1));
        assert!(!w.u64("second, which does not fit", 2));
        assert!(!w.u32("x", 3), "nothing after an overflow, even if it would fit");
        assert!(w.overflowed());
        let n = w.len();
        assert_eq!(fields::Reader::new(&buf[..n]).count(), 1);
    }

    #[test]
    fn malformed_streams_are_errors_not_panics() {
        // Runs past the end.
        assert_eq!(Reader::new(&[1, 0, 9, 0, 1]).next(), Some(Err(Malformed)));
        assert_eq!(Reader::new(&[1, 0]).next(), Some(Err(Malformed)));
        // A name longer than the value; bad UTF-8; a U32 of five bytes; a
        // BOOL of 2.
        for v in [&[1u8, 0, 2, 0, 5, b'a'][..], &[5, 0, 3, 0, 1, 0xff, b'x'], &[1, 0, 6, 0, 0, 1, 2, 3, 4, 5], &[4, 0, 2, 0, 0, 2]] {
            let r: Vec<_> = fields::Reader::new(v).collect();
            assert_eq!(r, [Err(Malformed)], "{:?}", v);
        }
        // Every truncation of a good stream is an error or a shorter stream.
        let mut buf = [0u8; 64];
        let mut w = fields::Writer::new(&mut buf);
        w.str("a", "bc");
        w.hex64("d", 5);
        let n = w.len();
        for cut in 0..n {
            for f in fields::Reader::new(&buf[..cut]) {
                let _ = f;
            }
        }
    }
}
