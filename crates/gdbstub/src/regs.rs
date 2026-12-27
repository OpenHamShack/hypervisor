//! The registers GDB sees, and the target description naming them.
//!
//! The numbering is the one GDB has always used for ARM, kept so that
//! anything assuming it (Ghidra's connector, older scripts using `p19`)
//! still works: r0-r12, sp, lr, pc as 0-15, cpsr as 25 (16-24 were the
//! FPA registers, long gone and absent here), then the VFP block d0-d31 as
//! 26-57 and fpscr as 58. A `g` packet holds the registers present, in
//! that order, with no gap for 16-24 (the protocol packs the described
//! registers by number).
//!
//! The guest is a Cortex-A9 with VFPv3-D32 and NEON, so the VFP feature
//! lists 32 double registers and the (empty) NEON feature tells GDB to
//! offer q0-q15 and s0-s31 as views of them.

use crate::hex;
use crate::packet::Writer;

pub const PC: u32 = 15;
pub const CPSR: u32 = 25;
pub const D0: u32 = 26;
pub const FPSCR: u32 = 58;

/// Hex characters in a `g` reply: 17 words, 32 doubles, a word.
pub const G_HEX: usize = (16 + 1) * 8 + 32 * 16 + 8;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Regs {
    /// r0-r15 as the current mode sees them (its banked sp and lr).
    pub r: [u32; 16],
    pub cpsr: u32,
    pub d: [u64; 32],
    pub fpscr: u32,
}

impl Regs {
    /// The `g` reply's payload.
    pub fn write_g(&self, w: &mut Writer) {
        for &r in &self.r {
            w.le(r as u64, 4);
        }
        w.le(self.cpsr as u64, 4);
        for &d in &self.d {
            w.le(d, 8);
        }
        w.le(self.fpscr as u64, 4);
    }

    /// A `G` packet's payload. GDB always sends all of them; a short one
    /// (an older GDB without the VFP block) sets what it covers.
    pub fn read_g(&mut self, s: &[u8]) -> Option<()> {
        let mut at = 0;
        let mut take = |n: usize| -> Option<Option<u64>> {
            if at >= s.len() {
                return Some(None);
            }
            let v = hex::le(s.get(at..at + 2 * n)?, n)?;
            at += 2 * n;
            Some(Some(v))
        };
        let mut next = Regs { ..*self };
        for r in next.r.iter_mut() {
            if let Some(v) = take(4)? {
                *r = v as u32;
            }
        }
        if let Some(v) = take(4)? {
            next.cpsr = v as u32;
        }
        for d in next.d.iter_mut() {
            if let Some(v) = take(8)? {
                *d = v;
            }
        }
        if let Some(v) = take(4)? {
            next.fpscr = v as u32;
        }
        if at != s.len() {
            return None;
        }
        *self = next;
        Some(())
    }

    /// Register `n` by GDB's number: its value and size in bytes.
    pub fn get(&self, n: u32) -> Option<(u64, usize)> {
        Some(match n {
            0..=15 => (self.r[n as usize] as u64, 4),
            CPSR => (self.cpsr as u64, 4),
            D0..=57 => (self.d[(n - D0) as usize], 8),
            FPSCR => (self.fpscr as u64, 4),
            _ => return None,
        })
    }

    pub fn set(&mut self, n: u32, v: u64) -> Option<()> {
        match n {
            0..=15 => self.r[n as usize] = v as u32,
            CPSR => self.cpsr = v as u32,
            D0..=57 => self.d[(n - D0) as usize] = v,
            FPSCR => self.fpscr = v as u32,
            _ => return None,
        }
        Some(())
    }
}

macro_rules! dregs {
    ($($n:literal)*) => {
        concat!($("<reg name=\"d", $n, "\" bitsize=\"64\" type=\"ieee_double\" group=\"float\"/>"),*)
    };
}

/// The target description (qXfer:features:read:target.xml). Written for
/// this stub from GDB's documented feature names ("ARM Features" in the
/// manual): the core feature must name r0-r12, sp, lr, pc and cpsr; the
/// VFP feature d0-d31 and fpscr.
pub const TARGET_XML: &str = concat!(
    "<?xml version=\"1.0\"?><!DOCTYPE target SYSTEM \"gdb-target.dtd\">",
    "<target version=\"1.0\"><architecture>arm</architecture>",
    "<feature name=\"org.gnu.gdb.arm.core\">",
    "<reg name=\"r0\" bitsize=\"32\" type=\"uint32\" regnum=\"0\"/>",
    "<reg name=\"r1\" bitsize=\"32\" type=\"uint32\"/>",
    "<reg name=\"r2\" bitsize=\"32\" type=\"uint32\"/>",
    "<reg name=\"r3\" bitsize=\"32\" type=\"uint32\"/>",
    "<reg name=\"r4\" bitsize=\"32\" type=\"uint32\"/>",
    "<reg name=\"r5\" bitsize=\"32\" type=\"uint32\"/>",
    "<reg name=\"r6\" bitsize=\"32\" type=\"uint32\"/>",
    "<reg name=\"r7\" bitsize=\"32\" type=\"uint32\"/>",
    "<reg name=\"r8\" bitsize=\"32\" type=\"uint32\"/>",
    "<reg name=\"r9\" bitsize=\"32\" type=\"uint32\"/>",
    "<reg name=\"r10\" bitsize=\"32\" type=\"uint32\"/>",
    "<reg name=\"r11\" bitsize=\"32\" type=\"uint32\"/>",
    "<reg name=\"r12\" bitsize=\"32\" type=\"uint32\"/>",
    "<reg name=\"sp\" bitsize=\"32\" type=\"data_ptr\"/>",
    "<reg name=\"lr\" bitsize=\"32\"/>",
    "<reg name=\"pc\" bitsize=\"32\" type=\"code_ptr\"/>",
    "<reg name=\"cpsr\" bitsize=\"32\" regnum=\"25\"/>",
    "</feature>",
    "<feature name=\"org.gnu.gdb.arm.vfp\">",
    dregs!(0 1 2 3 4 5 6 7 8 9 10 11 12 13 14 15 16 17 18 19 20 21 22 23 24 25 26 27 28 29 30 31),
    "<reg name=\"fpscr\" bitsize=\"32\" type=\"int\" group=\"float\"/>",
    "</feature>",
    "<feature name=\"org.gnu.gdb.arm.neon\"/>",
    "</target>"
);

#[cfg(test)]
mod tests {
    use super::*;
    use std::vec::Vec;

    #[test]
    fn g_round_trips_in_target_order() {
        let mut r = Regs::default();
        for i in 0..16 {
            r.r[i] = 0x1111_1111 * i as u32;
        }
        r.r[15] = 0x2005_2e30;
        r.cpsr = 0x6000_0033;
        r.d[0] = 0x3ff0_0000_0000_0000; // 1.0
        r.d[31] = 0x0102_0304_0506_0708;
        r.fpscr = 0x0300_0000;
        let mut wire = Vec::new();
        let mut w = Writer::new(&mut wire);
        r.write_g(&mut w);
        w.finish();
        let payload = &wire[1..wire.len() - 3];
        assert_eq!(payload.len(), G_HEX);
        // pc, then cpsr, little-endian.
        assert_eq!(&payload[15 * 8..17 * 8], b"302e052033000060");
        assert_eq!(&payload[17 * 8..17 * 8 + 16], b"000000000000f03f");
        let mut back = Regs::default();
        back.read_g(payload).unwrap();
        assert_eq!(back, r);
    }

    #[test]
    fn a_short_g_sets_only_the_core() {
        let mut r = Regs { fpscr: 7, ..Default::default() };
        let mut s = Vec::new();
        for i in 0..17u32 {
            s.extend_from_slice(std::format!("{:08x}", (i + 1).swap_bytes()).as_bytes());
        }
        r.read_g(&s).unwrap();
        assert_eq!((r.r[0], r.r[15], r.cpsr, r.fpscr), (1, 16, 17, 7));
        // Half a register is refused, and nothing changes.
        let before = r;
        assert!(r.read_g(&s[..s.len() - 2]).is_none());
        assert_eq!(r, before);
    }

    #[test]
    fn registers_by_number() {
        let mut r = Regs::default();
        r.set(13, 0x2040_0000).unwrap();
        r.set(CPSR, 0x1f).unwrap();
        r.set(D0 + 2, 0xdead_beef_0000_0001).unwrap();
        assert_eq!(r.get(13), Some((0x2040_0000, 4)));
        assert_eq!(r.get(25), Some((0x1f, 4)));
        assert_eq!(r.get(28), Some((0xdead_beef_0000_0001, 8)));
        assert_eq!(r.get(16), None, "the old FPA numbers are absent");
        assert!(r.set(59, 0).is_none());
    }

    #[test]
    fn the_description_names_what_gdb_requires() {
        let x = TARGET_XML;
        for name in ["\"r0\"", "\"r12\"", "\"sp\"", "\"lr\"", "\"pc\"", "\"cpsr\"", "\"d0\"", "\"d31\"", "\"fpscr\""] {
            assert!(x.contains(name), "{name}");
        }
        assert_eq!(x.matches("<reg ").count(), 17 + 33);
        assert!(x.contains("regnum=\"25\""));
    }
}
