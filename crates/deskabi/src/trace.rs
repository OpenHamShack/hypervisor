//! The trace record and its filter.
//!
//! A record is 32 bytes, fixed, in the trace flight ring (64 MB, 2 M
//! records: about 7 s of everything at 300,000 traps a second, minutes
//! once filtered):
//!
//! ```text
//! +0  time_ns u64   guest time
//! +8  seq u32       the record's number (the ring fills it in)
//! +12 pc u32        guest PC of the instruction responsible
//! +16 kind u8       below
//! +17 size u8       access size in bytes (1, 2, 4, 8); 0 if none
//! +18 device u8     hv's device index (DEVICES), 0xff for none
//! +19 flags u8      per kind
//! +20 addr u32      guest physical address; the GIC ID for IRQ kinds;
//!                   the vector offset for EXCEPTION; the tap for TAP
//! +24 value u32     the data; the CPSR for EXCEPTION; the byte for TAP
//! +28 extra u32     per kind: the high word of an 8-byte access; the
//!                   priority for IRQ_RAISE; the direction for TAP
//! ```
//!
//! | kind | name | notes |
//! | --- | --- | --- |
//! | 1 | MMIO_READ | value is what the model returned |
//! | 2 | MMIO_WRITE | |
//! | 3 | IRQ_RAISED | a device raised `addr` |
//! | 4 | IRQ_ACKED | the guest acknowledged it (read of the IAR) |
//! | 5 | IRQ_ENDED | the guest ended it (EOI) |
//! | 6 | EXCEPTION | taken by the guest |
//! | 7 | WFI | the guest waited; value is the guest ns until its next deadline |
//! | 8 | TAP | one byte on a tapped link |
//! | 9 | MARK | TRACE_MARK's value, so two runs line up |
//!
//! The filter is applied in hv, on the trap path: with tracing off it
//! costs one test (`classes == 0`); with it on, a filtered-out access
//! costs [`TraceFilter::wants`], a handful of compares.

use crate::flight::Words;
use crate::tlv;

pub mod kind {
    pub const MMIO_READ: u8 = 1;
    pub const MMIO_WRITE: u8 = 2;
    pub const IRQ_RAISED: u8 = 3;
    pub const IRQ_ACKED: u8 = 4;
    pub const IRQ_ENDED: u8 = 5;
    pub const EXCEPTION: u8 = 6;
    pub const WFI: u8 = 7;
    pub const TAP: u8 = 8;
    pub const MARK: u8 = 9;
}

pub const NO_DEVICE: u8 = 0xff;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct TraceRecord {
    pub time_ns: u64,
    pub seq: u32,
    pub pc: u32,
    pub kind: u8,
    pub size: u8,
    pub device: u8,
    pub flags: u8,
    pub addr: u32,
    pub value: u32,
    pub extra: u32,
}

impl TraceRecord {
    pub fn to_words(&self) -> Words {
        [
            self.time_ns,
            self.seq as u64 | (self.pc as u64) << 32,
            self.kind as u64
                | (self.size as u64) << 8
                | (self.device as u64) << 16
                | (self.flags as u64) << 24
                | (self.addr as u64) << 32,
            self.value as u64 | (self.extra as u64) << 32,
        ]
    }

    pub fn from_words(w: &Words) -> TraceRecord {
        TraceRecord {
            time_ns: w[0],
            seq: w[1] as u32,
            pc: (w[1] >> 32) as u32,
            kind: w[2] as u8,
            size: (w[2] >> 8) as u8,
            device: (w[2] >> 16) as u8,
            flags: (w[2] >> 24) as u8,
            addr: (w[2] >> 32) as u32,
            value: w[3] as u32,
            extra: (w[3] >> 32) as u32,
        }
    }
}

pub const RANGES: usize = 4;

/// TRACE_SET's filter. A record is kept when its kind's class bit is
/// set, and its device's bit (device 63 and above share bit 63; no
/// device always passes), and, when any address ranges are given, its
/// address is in one, and, when a PC range is given, its PC is in it.
/// Ranges are inclusive. `classes == 0` is tracing off.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct TraceFilter {
    /// Bit k: keep kind k.
    pub classes: u32,
    pub devices: u64,
    pub ranges: [(u32, u32); RANGES],
    pub n_ranges: u8,
    pub pc: Option<(u32, u32)>,
}

impl Default for TraceFilter {
    fn default() -> Self {
        TraceFilter::OFF
    }
}

/// TRACE_SET payload tags (a TLV stream; unknown tags are refused by
/// the server, since a filter silently ignored records the wrong things).
pub mod tag {
    /// u32: the class mask.
    pub const CLASSES: u16 = 1;
    /// u64: the device mask. Absent: every device.
    pub const DEVICES: u16 = 2;
    /// u32 lo, u32 hi: an address range; up to four.
    pub const ADDR_RANGE: u16 = 3;
    /// u32 lo, u32 hi.
    pub const PC_RANGE: u16 = 4;
}

impl TraceFilter {
    pub const OFF: TraceFilter = TraceFilter { classes: 0, devices: !0, ranges: [(0, 0); RANGES], n_ranges: 0, pc: None };

    pub fn all() -> TraceFilter {
        TraceFilter { classes: !0, ..TraceFilter::OFF }
    }

    pub fn is_on(&self) -> bool {
        self.classes != 0
    }

    pub fn wants(&self, kind: u8, device: u8, addr: u32, pc: u32) -> bool {
        if kind >= 32 || self.classes >> kind & 1 == 0 {
            return false;
        }
        if device != NO_DEVICE && self.devices >> device.min(63) & 1 == 0 {
            return false;
        }
        let n = (self.n_ranges as usize).min(RANGES);
        if n > 0 && !self.ranges[..n].iter().any(|&(lo, hi)| (lo..=hi).contains(&addr)) {
            return false;
        }
        self.pc.is_none_or(|(lo, hi)| (lo..=hi).contains(&pc))
    }

    pub fn encode(&self, w: &mut tlv::Writer) -> bool {
        let mut ok = w.put(tag::CLASSES, &[&self.classes.to_le_bytes()]);
        if self.devices != !0 {
            ok &= w.put(tag::DEVICES, &[&self.devices.to_le_bytes()]);
        }
        for &(lo, hi) in &self.ranges[..(self.n_ranges as usize).min(RANGES)] {
            ok &= w.put(tag::ADDR_RANGE, &[&lo.to_le_bytes(), &hi.to_le_bytes()]);
        }
        if let Some((lo, hi)) = self.pc {
            ok &= w.put(tag::PC_RANGE, &[&lo.to_le_bytes(), &hi.to_le_bytes()]);
        }
        ok
    }

    /// None for anything malformed: a bad TLV, a value of the wrong
    /// size, an unknown tag, a fifth range, a range with lo > hi.
    pub fn decode(b: &[u8]) -> Option<TraceFilter> {
        let mut f = TraceFilter::OFF;
        let pair = |v: &[u8]| -> Option<(u32, u32)> {
            if v.len() != 8 {
                return None;
            }
            let lo = u32::from_le_bytes(v[..4].try_into().ok()?);
            let hi = u32::from_le_bytes(v[4..].try_into().ok()?);
            (lo <= hi).then_some((lo, hi))
        };
        for r in tlv::Reader::new(b) {
            let (t, v) = r.ok()?;
            match t {
                tag::CLASSES => f.classes = u32::from_le_bytes(v.try_into().ok()?),
                tag::DEVICES => f.devices = u64::from_le_bytes(v.try_into().ok()?),
                tag::ADDR_RANGE => {
                    if f.n_ranges as usize == RANGES {
                        return None;
                    }
                    f.ranges[f.n_ranges as usize] = pair(v)?;
                    f.n_ranges += 1;
                }
                tag::PC_RANGE => f.pc = Some(pair(v)?),
                _ => return None,
            }
        }
        Some(f)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_trace_record_survives_its_words() {
        let r = TraceRecord {
            time_ns: 123_456_789,
            seq: 42,
            pc: 0x2005_2e30,
            kind: kind::MMIO_WRITE,
            size: 4,
            device: 7,
            flags: 0x80,
            addr: 0xe800_8000,
            value: 0xdead_beef,
            extra: 1,
        };
        assert_eq!(TraceRecord::from_words(&r.to_words()), r);
    }

    #[test]
    fn the_filter_keeps_only_what_it_names() {
        let mut f = TraceFilter { classes: 1 << kind::MMIO_WRITE, devices: 1 << 5, ..TraceFilter::OFF };
        f.ranges[0] = (0xe800_8000, 0xe800_80ff);
        f.n_ranges = 1;
        assert!(f.wants(kind::MMIO_WRITE, 5, 0xe800_8004, 0));
        assert!(!f.wants(kind::MMIO_READ, 5, 0xe800_8004, 0), "class");
        assert!(!f.wants(kind::MMIO_WRITE, 6, 0xe800_8004, 0), "device");
        assert!(!f.wants(kind::MMIO_WRITE, 5, 0xe800_8100, 0), "address");
        f.pc = Some((0x2000_0000, 0x2000_ffff));
        assert!(!f.wants(kind::MMIO_WRITE, 5, 0xe800_8004, 0x1000), "pc");
        assert!(f.wants(kind::MMIO_WRITE, 5, 0xe800_8004, 0x2000_0010));
        assert!(!TraceFilter::OFF.wants(kind::MMIO_WRITE, 0, 0, 0));
        assert!(TraceFilter::all().wants(kind::IRQ_RAISED, NO_DEVICE, 154, 0));
        assert!(!TraceFilter::all().wants(40, 0, 0, 0));
    }

    #[test]
    fn the_filter_survives_its_tlv_and_refuses_what_it_cannot_honour() {
        let mut f = TraceFilter { classes: 0b110, devices: 0xf0, ..TraceFilter::OFF };
        f.ranges[0] = (1, 2);
        f.ranges[1] = (10, 20);
        f.n_ranges = 2;
        f.pc = Some((100, 200));
        let mut buf = [0u8; 128];
        let mut w = tlv::Writer::new(&mut buf);
        assert!(f.encode(&mut w));
        let n = w.len();
        assert_eq!(TraceFilter::decode(&buf[..n]), Some(f));
        assert_eq!(TraceFilter::decode(&[]), Some(TraceFilter::OFF));

        let enc = |parts: &[(u16, &[u8])]| {
            let mut buf = [0u8; 128];
            let mut w = tlv::Writer::new(&mut buf);
            for (t, v) in parts {
                w.put(*t, &[v]);
            }
            let n = w.len();
            TraceFilter::decode(&buf[..n])
        };
        assert_eq!(enc(&[(99, &[0; 4])]), None, "unknown tag");
        assert_eq!(enc(&[(tag::CLASSES, &[0; 3])]), None, "short value");
        assert_eq!(enc(&[(tag::PC_RANGE, &[9, 0, 0, 0, 1, 0, 0, 0])]), None, "lo > hi");
        let r: &[u8] = &[0; 8];
        assert_eq!(enc(&[(tag::ADDR_RANGE, r); 5]), None, "five ranges");
        assert!(enc(&[(tag::ADDR_RANGE, r); 4]).is_some());
    }
}
