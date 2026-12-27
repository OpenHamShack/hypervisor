//! Guest virtual to guest physical through the guest's own tables: the
//! ARMv7 short-descriptor format a Cortex-A9 uses (TTBCR.EAE = 0).
//!
//! Why walk in software when the CPU's AT instruction would translate: a
//! debugger reads and writes pages the guest may not (a breakpoint's
//! neighbour in a read-only code page, a privileged page from a user
//! thread's context), and AT S1E1R/W answers with the guest's own
//! permissions. The walk ignores permissions and domains entirely: only
//! whether a mapping exists. It reads the tables by guest physical
//! address, through whatever the caller gives it.
//!
//! The split between TTBR0 and TTBR1 is TTBCR.N: with N > 0, a VA whose
//! top N bits are not all zero uses TTBR1, and TTBR0's table shrinks to
//! cover what is left (its base aligned to 2^(14-N)). Level 1 gives a
//! fault, a page table, a 1 MB section or a 16 MB supersection (the
//! supersection's extended address bits are ignored: the guest's physical
//! space is 32 bits); level 2 a fault, a 64 KB large page or a 4 KB small
//! page. A level-1 type of 0b11 is a section with PXN set, where PXN is
//! implemented, and a fault on a CPU without it; it is taken as a section.

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Mmu {
    /// SCTLR: bit 0 is M, the MMU on.
    pub sctlr: u32,
    /// TTBCR: N in bits 2:0, EAE in bit 31.
    pub ttbcr: u32,
    pub ttbr0: u32,
    pub ttbr1: u32,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// Nothing mapped there: the level (1 or 2) and the descriptor.
    Fault { level: u8, desc: u32 },
    /// The table entry's address could not be read.
    Unreadable(u32),
    /// The guest uses the long-descriptor format, which this does not walk.
    LongDescriptor,
}

impl Mmu {
    pub fn on(&self) -> bool {
        self.sctlr & 1 != 0
    }

    /// `va` to the guest physical address, reading table words with
    /// `read` (a guest physical address to its word).
    pub fn translate(&self, va: u32, read: &mut dyn FnMut(u32) -> Option<u32>) -> Result<u32, Error> {
        if !self.on() {
            return Ok(va);
        }
        if self.ttbcr & (1 << 31) != 0 {
            return Err(Error::LongDescriptor);
        }
        let n = self.ttbcr & 7;
        let l1_addr = if n != 0 && va >> (32 - n) != 0 {
            (self.ttbr1 & !0x3fff) | (va >> 20) << 2
        } else {
            (self.ttbr0 & !((1u32 << (14 - n)) - 1)) | (va >> 20) << 2
        };
        let l1 = read(l1_addr).ok_or(Error::Unreadable(l1_addr))?;
        match l1 & 3 {
            0 => Err(Error::Fault { level: 1, desc: l1 }),
            1 => {
                let l2_addr = (l1 & !0x3ff) | ((va >> 12) & 0xff) << 2;
                let l2 = read(l2_addr).ok_or(Error::Unreadable(l2_addr))?;
                match l2 & 3 {
                    0 => Err(Error::Fault { level: 2, desc: l2 }),
                    1 => Ok((l2 & 0xffff_0000) | (va & 0xffff)),
                    _ => Ok((l2 & 0xffff_f000) | (va & 0xfff)),
                }
            }
            _ if l1 & (1 << 18) != 0 => Ok((l1 & 0xff00_0000) | (va & 0x00ff_ffff)),
            _ => Ok((l1 & 0xfff0_0000) | (va & 0x000f_ffff)),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::HashMap;

    /// A guest's tables in a map of physical words.
    struct Tables(HashMap<u32, u32>);

    impl Tables {
        fn read(&self) -> impl FnMut(u32) -> Option<u32> + '_ {
            |pa| self.0.get(&pa).copied().or(Some(0))
        }
    }

    #[test]
    fn mmu_off_is_the_identity() {
        let m = Mmu::default();
        assert_eq!(m.translate(0x2005_2e30, &mut |_| None), Ok(0x2005_2e30));
    }

    #[test]
    fn sections_supersections_and_pages() {
        // Level 1 at 0x2000_4000, N = 0. 0x200xxxxx: a flat section, as
        // an RTOS maps its RAM. 0x6000_0000: a 16 MB supersection onto
        // 0x2000_0000. 0x0010_0000: a page table at 0x2000_8000 with a
        // small page (0x0010_3000 -> 0x2040_1000) and a large page
        // (0x0012_0000 -> 0x2050_0000).
        let mut t = HashMap::new();
        let base = 0x2000_4000;
        t.insert(base | 0x200 << 2, 0x2000_0000 | 0xc0e | 2);
        for i in 0..16u32 {
            t.insert(base | (0x600 + i) << 2, 0x2000_0000 | 1 << 18 | 2);
        }
        t.insert(base | 0x001 << 2, 0x2000_8000 | 1);
        t.insert(0x2000_8000 | 0x03 << 2, 0x2040_1000 | 0x32);
        for i in 0..16u32 {
            t.insert(0x2000_8000 | (0x20 + i) << 2, 0x2050_0000 | 1);
        }
        let tables = Tables(t);
        let m = Mmu { sctlr: 1, ttbcr: 0, ttbr0: base | 0x59, ttbr1: 0 };
        let mut r = tables.read();
        assert_eq!(m.translate(0x2005_2e30, &mut r), Ok(0x2005_2e30));
        assert_eq!(m.translate(0x60ab_cdef, &mut r), Ok(0x20ab_cdef));
        assert_eq!(m.translate(0x0010_3abc, &mut r), Ok(0x2040_1abc));
        assert_eq!(m.translate(0x0012_fffc, &mut r), Ok(0x2050_fffc));
        assert_eq!(m.translate(0x0010_4000, &mut r), Err(Error::Fault { level: 2, desc: 0 }));
        assert_eq!(m.translate(0x3000_0000, &mut r), Err(Error::Fault { level: 1, desc: 0 }));
    }

    #[test]
    fn ttbcr_n_splits_between_the_two_tables() {
        // N = 2: VAs from 0x4000_0000 up use TTBR1; TTBR0's table is 4 KB,
        // its base aligned to 4 KB rather than 16.
        let mut t = HashMap::new();
        t.insert(0x2000_1000 | 0x123 << 2, 0x1230_0000 | 2);
        t.insert(0x2001_0000 | 0xc00 << 2, 0x2000_0000 | 2);
        let tables = Tables(t);
        let m = Mmu { sctlr: 1, ttbcr: 2, ttbr0: 0x2000_1000, ttbr1: 0x2001_0000 };
        let mut r = tables.read();
        assert_eq!(m.translate(0x1234_5678, &mut r), Ok(0x1234_5678));
        assert_eq!(m.translate(0xc001_0000, &mut r), Ok(0x2001_0000));
    }

    #[test]
    fn what_cannot_be_walked_says_why() {
        let m = Mmu { sctlr: 1, ttbcr: 1 << 31, ..Default::default() };
        assert_eq!(m.translate(0, &mut |_| Some(0)), Err(Error::LongDescriptor));
        let m = Mmu { sctlr: 1, ttbr0: 0x4000, ..Default::default() };
        assert_eq!(m.translate(0x0010_0000, &mut |_| None), Err(Error::Unreadable(0x4004)));
    }
}
