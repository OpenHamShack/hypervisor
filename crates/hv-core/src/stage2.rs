//! Stage-2 translation for a 32-bit guest: a level-1 table of four 1 GB
//! entries, each either invalid or pointing at a level-2 table of 2 MB
//! blocks.
//!
//! Why 2 MB blocks: the guest's memory map is a handful of large, aligned
//! regions (an RZ/A1H's 10 MB of RAM at 0x20000000, its flash window at
//! 0x18000000), and every peripheral is deliberately left unmapped so each
//! access traps. A block can be split into 4 KB pages (`split`) where one
//! page needs its own permissions: the IC-7300's boot loader runs a routine
//! it copies to 0x20004650 and then jumps to 0x20005000, both in RAM's
//! first block, and only the second may trap.
//!
//! VTCR_EL2 for this layout: T0SZ=32 (a 4 GB IPA space), SL0=1 (start at
//! level 1), 4 KB granule, inner-shareable write-back walks.

pub const BLOCK: u64 = 2 << 20;
pub const GIB: u64 = 1 << 30;

/// VTCR_EL2: T0SZ=32, SL0=01, IRGN0=ORGN0=WB-WA, SH0=inner, TG0=4K, PS=32-bit.
#[allow(clippy::identity_op)] // `(0 << n)` terms document the fields left clear.
pub const VTCR: u64 = (1 << 31) | (0 << 16) | (0 << 14) | (3 << 12) | (1 << 10) | (1 << 8) | (1 << 6) | 32;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mem {
    /// Normal, inner and outer write-back: RAM and the flash copy.
    Normal,
    /// Device-nGnRE: for a region passed straight through to hardware.
    Device,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Attr {
    pub mem: Mem,
    pub write: bool,
    /// Instruction fetches from it fault to EL2 (stage-2 XN).
    pub no_exec: bool,
}

/// A stage-2 block descriptor for `pa`.
pub fn block(pa: u64, a: Attr) -> u64 {
    (pa & 0x0000_ffff_ffe0_0000) | attrs(a) | 1
}

/// A stage-2 level-3 page descriptor for `pa`.
pub fn page(pa: u64, a: Attr) -> u64 {
    (pa & 0x0000_ffff_ffff_f000) | attrs(a) | 3
}

fn attrs(a: Attr) -> u64 {
    // MemAttr[5:2]: 0b1111 Normal WB/WB, 0b0001 Device-nGnRE.
    let memattr: u64 = match a.mem {
        Mem::Normal => 0xf,
        Mem::Device => 0x1,
    };
    // S2AP[7:6]: 01 read-only, 11 read-write.
    let s2ap: u64 = if a.write { 3 } else { 1 };
    let sh: u64 = 3; // inner shareable
    let af = 1 << 10;
    let xn = if a.no_exec { 2 << 53 } else { 0 };
    xn | af | (sh << 8) | (s2ap << 6) | (memattr << 2)
}

pub fn table(pa: u64) -> u64 {
    (pa & 0x0000_ffff_ffff_f000) | 3
}

/// The tables themselves. Statically allocated by the binary (they must be
/// 4 KB aligned and at a known physical address; we run identity-mapped).
#[repr(C, align(4096))]
pub struct Tables {
    pub l1: [u64; 512],
    pub l2: [[u64; 512]; 4],
    /// Level-3 tables for split blocks.
    pub l3: [[u64; 512]; L3_TABLES],
    n_l3: usize,
}

pub const PAGE: u64 = 4096;
/// Level-3 tables for split blocks and single mapped pages: the main
/// image's entry page and, on a host with a virtual GIC, the guest's GIC
/// CPU-interface page (`map_page`), with room to spare.
///
/// `stage2-ram-pages` (the IC-9700): every 2 MB block of guest RAM is
/// split, so that `fetchcoh` can give each 4 KB page its own execute and
/// write permission - ten 2 MB blocks of internal and CS3 RAM, plus the
/// usual spares.
pub const L3_TABLES: usize = if cfg!(feature = "stage2-ram-pages") {
    16
} else if cfg!(feature = "stage2-extra-table") {
    5
} else {
    4
};

/// Explicit host pages shared at consecutive guest IPAs. No surrounding
/// 2 MiB block is exposed. Both roots use Normal WB, inner-shareable, RW/XN,
/// matching EL2's RAM mapping. Publish payload before flags with release/DSB
/// barriers; stage 2 must validate native cache coherency before enabling CS2.
#[derive(Clone, Copy)]
pub struct SharedPages<'a> {
    pub(crate) ipa: u64,
    pages: &'a [u64],
}
impl<'a> SharedPages<'a> {
    pub fn new(ipa: u64, pages: &'a [u64]) -> Result<Self, &'static str> {
        if pages.is_empty() || pages.len() > (4 * GIB / PAGE) as usize || !ipa.is_multiple_of(PAGE) || pages.iter().any(|p| p % PAGE != 0 || *p >= 1 << 48) {
            return Err("stage2: invalid shared pages");
        }
        if ipa.checked_add(pages.len() as u64 * PAGE).is_none_or(|end| end > 4 * GIB) {
            return Err("stage2: shared pages beyond the IPA space");
        }
        Ok(Self { ipa, pages })
    }

    pub fn end(&self) -> u64 { self.ipa + self.pages.len() as u64 * PAGE }

    /// Resolve a contiguous host span, for DMA/debugger/graphics. A span
    /// across non-contiguous pages is handled pagewise by GuestRam.
    pub fn pa(&self, ipa: u64, len: usize) -> Option<u64> {
        let off = ipa.checked_sub(self.ipa)?;
        if ipa >= self.end() || (len as u64) > self.end() - ipa { return None; }
        let first = (off / PAGE) as usize;
        let last = ((off + len.saturating_sub(1) as u64) / PAGE) as usize;
        for n in first..=last {
            if self.pages[n] != self.pages[first] + (n - first) as u64 * PAGE { return None; }
        }
        Some(self.pages[first] + off % PAGE)
    }

    /// Pre-entry only: tables must already be at their final addresses.
    /// Validate both roots before changing either; refuse existing mappings
    /// and insufficient L3 capacity. Active roots need a separate BBM/TLBI
    /// protocol and are deliberately not supported by this facility.
    pub fn map_into(&self, a: &mut Tables, b: &mut Tables) -> Result<(), &'static str> {
        self.check(a)?;
        self.check(b)?;
        let attr = Attr { mem: Mem::Normal, write: true, no_exec: true };
        for (n, &pa) in self.pages.iter().enumerate() {
            let ipa = self.ipa + n as u64 * PAGE;
            a.map_page(ipa, pa, attr)?;
            b.map_page(ipa, pa, attr)?;
        }
        Ok(())
    }

    fn check(&self, t: &Tables) -> Result<(), &'static str> {
        let mut needed = 0;
        let mut previous = u64::MAX;
        for n in 0..self.pages.len() {
            let ipa = self.ipa + n as u64 * PAGE;
            let e = t.l2[(ipa / GIB) as usize][((ipa % GIB) / BLOCK) as usize];
            if e & 3 == 1 { return Err("stage2: shared page overlaps a block"); }
            if e & 3 == 3 {
                let l3 = t.l3.iter().find(|x| table(x.as_ptr() as u64) == e).ok_or("stage2: foreign table")?;
                if l3[((ipa % BLOCK) / PAGE) as usize] & 1 != 0 {
                    return Err("stage2: shared page already mapped");
                }
            } else if ipa / BLOCK != previous {
                needed += 1;
            }
            previous = ipa / BLOCK;
        }
        if needed + t.n_l3 > L3_TABLES { return Err("stage2: out of level-3 tables"); }
        Ok(())
    }
}

impl Tables {
    pub const fn new() -> Tables {
        Tables { l1: [0; 512], l2: [[0; 512]; 4], l3: [[0; 512]; L3_TABLES], n_l3: 0 }
    }

    /// Map `[ipa, ipa+len)` to `[pa, pa+len)` in 2 MB blocks. Both must be
    /// 2 MB aligned and `len` a multiple of 2 MB; a region the guest sees as
    /// smaller (10 MB of RAM is five blocks exactly) is fine, one that is
    /// not would expose host memory, so it is refused rather than rounded.
    pub fn map(&mut self, ipa: u64, pa: u64, len: u64, a: Attr) -> Result<(), &'static str> {
        if !ipa.is_multiple_of(BLOCK) || !pa.is_multiple_of(BLOCK) || !len.is_multiple_of(BLOCK) {
            return Err("stage2: region not 2 MB aligned");
        }
        if ipa + len > 4 * GIB {
            return Err("stage2: beyond the 4 GB IPA space");
        }
        let l2_base = self.l2.as_ptr() as u64;
        let mut off = 0;
        while off < len {
            let at = ipa + off;
            let g = (at / GIB) as usize;
            self.l1[g] = table(l2_base + (g as u64) * 4096);
            self.l2[g][((at % GIB) / BLOCK) as usize] = block(pa + off, a);
            off += BLOCK;
        }
        Ok(())
    }

    /// Changes the attributes of every block in `[ipa, ipa+len)` and keeps
    /// the output address. A block already split into pages has each of
    /// its mapped pages changed instead: before RAM was split page by page
    /// (`stage2-ram-pages`) a split block was skipped, and a caller making
    /// all of RAM non-executable again (a guest reboot) silently left most
    /// of it executable. The caller does break-before-make's TLB
    /// invalidate afterwards (`arch::tlbi_ipa`).
    pub fn set_attr(&mut self, ipa: u64, len: u64, a: Attr) {
        let mut off = 0;
        while off < len {
            let at = ipa + off;
            let e = *self.l2_entry(at);
            if e & 3 == 1 {
                *self.l2_entry(at) = block(e, a);
            } else if e & 3 == 3 {
                let l3 = (e & 0x0000_ffff_ffff_f000) as usize;
                if let Some(t) = self.l3.iter_mut().find(|t| t.as_ptr() as usize == l3) {
                    for p in t.iter_mut().filter(|p| **p & 3 == 3) {
                        *p = page(*p, a);
                    }
                }
            }
            off += BLOCK;
        }
    }

    fn l2_entry(&mut self, ipa: u64) -> &mut u64 {
        &mut self.l2[(ipa / GIB) as usize][((ipa % GIB) / BLOCK) as usize]
    }

    /// Replace the 2 MB block holding `ipa` by a level-3 table of 512 pages
    /// with the same output addresses and attributes. The caller invalidates
    /// the TLB afterwards if the guest is already running.
    pub fn split(&mut self, ipa: u64) -> Result<(), &'static str> {
        let e = *self.l2_entry(ipa);
        if e & 3 == 3 {
            return Ok(()); // already a table
        }
        if e & 1 == 0 {
            return Err("stage2: splitting an unmapped block");
        }
        if self.n_l3 == L3_TABLES {
            return Err("stage2: out of level-3 tables");
        }
        let i = self.n_l3;
        self.n_l3 += 1;
        let pa = e & 0x0000_ffff_ffe0_0000;
        let attrs = e & !0x0000_ffff_ffff_f003; // upper and lower attributes
        for (n, p) in self.l3[i].iter_mut().enumerate() {
            *p = (pa + n as u64 * PAGE) | attrs | 3; // a page descriptor is 0b11
        }
        let t = table(self.l3[i].as_ptr() as u64);
        *self.l2_entry(ipa) = t;
        Ok(())
    }

    /// Map the one 4 KB page at `ipa` to `pa`, in a 2 MB region that is
    /// otherwise unmapped (every other page in it keeps trapping): a
    /// device passed straight through, such as a GIC's virtual CPU
    /// interface in place of the guest's own CPU interface.
    pub fn map_page(&mut self, ipa: u64, pa: u64, a: Attr) -> Result<(), &'static str> {
        if !ipa.is_multiple_of(PAGE) || !pa.is_multiple_of(PAGE) {
            return Err("stage2: page not 4 KB aligned");
        }
        if ipa >= 4 * GIB {
            return Err("stage2: beyond the 4 GB IPA space");
        }
        let g = (ipa / GIB) as usize;
        if self.l1[g] & 3 != 3 {
            self.l1[g] = table(self.l2.as_ptr() as u64 + (g as u64) * 4096);
        }
        let e = *self.l2_entry(ipa);
        let l3 = if e & 3 == 3 {
            let at = (e & 0x0000_ffff_ffff_f000) as usize;
            self.l3.iter().position(|t| t.as_ptr() as usize == at).ok_or("stage2: foreign table")?
        } else if e & 1 == 0 {
            if self.n_l3 == L3_TABLES {
                return Err("stage2: out of level-3 tables");
            }
            let i = self.n_l3;
            self.n_l3 += 1;
            self.l3[i] = [0; 512];
            *self.l2_entry(ipa) = table(self.l3[i].as_ptr() as u64);
            i
        } else {
            return Err("stage2: a page inside a mapped block (split it first)");
        };
        self.l3[l3][((ipa % BLOCK) / PAGE) as usize] = page(pa, a);
        Ok(())
    }

    /// Set the attributes of the 4 KB page at `ipa`, whose block must have
    /// been split.
    pub fn set_page_attr(&mut self, ipa: u64, a: Attr) -> Result<(), &'static str> {
        let e = *self.l2_entry(ipa);
        if e & 3 != 3 {
            return Err("stage2: page attributes on an unsplit block");
        }
        let l3 = (e & 0x0000_ffff_ffff_f000) as usize;
        let i = self.l3.iter().position(|t| t.as_ptr() as usize == l3).ok_or("stage2: foreign table")?;
        let p = &mut self.l3[i][((ipa % BLOCK) / PAGE) as usize];
        *p = page(*p, a);
        Ok(())
    }

    /// Software walk for diagnostics/tests; never dereferences a descriptor
    /// supplied by a guest. Tables must not move after they are populated.
    pub fn translate(&self, ipa: u64) -> Option<u64> {
        if ipa >= 4 * GIB { return None; }
        let g = (ipa / GIB) as usize;
        if self.l1[g] != table(self.l2[g].as_ptr() as u64) { return None; }
        let e = self.l2[g][((ipa % GIB) / BLOCK) as usize];
        match e & 3 {
            1 => Some((e & 0x0000_ffff_ffe0_0000) + ipa % BLOCK),
            3 => {
                let l3 = self.l3.iter().find(|x| table(x.as_ptr() as u64) == e)?;
                let p = l3[((ipa % BLOCK) / PAGE) as usize];
                (p & 3 == 3).then_some((p & 0x0000_ffff_ffff_f000) + ipa % PAGE)
            }
            _ => None,
        }
    }

    pub fn l1_addr(&self) -> u64 {
        self.l1.as_ptr() as u64
    }
}

impl Default for Tables {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn read_only_normal_block() {
        let d = block(0x0900_0000, Attr { mem: Mem::Normal, write: false, no_exec: false });
        assert_eq!(d & 3, 1, "block");
        assert_eq!(d & 0xffff_ffe0_0000, 0x0900_0000);
        assert_eq!((d >> 6) & 3, 1, "S2AP read-only");
        assert_eq!((d >> 2) & 0xf, 0xf, "normal WB");
        assert_ne!(d & (1 << 10), 0, "AF set, or the first access faults");
        assert_eq!(d >> 53 & 3, 0);
    }

    #[test]
    fn xn_and_device() {
        let d = block(0x0800_0000, Attr { mem: Mem::Device, write: true, no_exec: true });
        assert_eq!((d >> 6) & 3, 3);
        assert_eq!((d >> 2) & 0xf, 1);
        assert_eq!(d >> 53 & 3, 2);
    }

    #[test]
    fn map_fills_blocks_and_refuses_misalignment() {
        let mut t = Box::new(Tables::new());
        let rw = Attr { mem: Mem::Normal, write: true, no_exec: false };
        t.map(0x2000_0000, 0x0800_0000, 10 << 20, rw).unwrap();
        assert_eq!(t.l1[0] & 3, 3);
        let first = (0x2000_0000 % GIB / BLOCK) as usize;
        for i in 0..5 {
            assert_eq!(t.l2[0][first + i] & 0xffff_ffe0_0000, 0x0800_0000 + i as u64 * BLOCK);
        }
        assert_eq!(t.l2[0][first + 5], 0, "nothing past the region");
        assert!(t.map(0x2010_0000, 0, BLOCK, rw).is_err());
        assert!(t.map(0, 0, 3 << 20, rw).is_err());
        assert_eq!(t.l1[3], 0, "the peripheral gigabyte stays unmapped");
    }

    #[test]
    fn split_keeps_mapping_and_one_page_changes() {
        let mut t = Box::new(Tables::new());
        let x = Attr { mem: Mem::Normal, write: true, no_exec: false };
        t.map(0x2000_0000, 0x0800_0000, 10 << 20, x).unwrap();
        let before = t.l2[0][256];
        t.split(0x2000_5000).unwrap();
        let l3 = &t.l3[0];
        assert_eq!(t.l2[0][256], table(l3.as_ptr() as u64));
        // Page n maps PA base + n * 4K, with the block's attributes.
        assert_eq!(l3[5] & 0xffff_ffff_f000, 0x0800_5000);
        assert_eq!(l3[5] & !0xffff_ffff_f000, (before & !0xffff_ffe0_0000) | 2);
        t.set_page_attr(0x2000_5000, Attr { no_exec: true, ..x }).unwrap();
        assert_eq!(t.l3[0][5] & 0xffff_ffff_f000, 0x0800_5000);
        assert_eq!(t.l3[0][5] >> 53 & 3, 2);
        assert_eq!(t.l3[0][5] & 3, 3);
        assert_eq!(t.l3[0][4] >> 53 & 3, 0, "its neighbour is untouched");
        t.split(0x2000_5000).unwrap(); // idempotent
        assert!(t.set_page_attr(0x2020_0000, x).is_err(), "the next block was not split");
        assert!(t.split(0x2100_0000).is_err());
    }

    #[test]
    fn set_attr_keeps_output_address() {
        let mut t = Box::new(Tables::new());
        let x = Attr { mem: Mem::Normal, write: true, no_exec: true };
        t.map(0x2000_0000, 0x0800_0000, 4 << 20, x).unwrap();
        t.set_attr(0x2000_0000, 4 << 20, Attr { no_exec: false, ..x });
        let first = (0x2000_0000 % GIB / BLOCK) as usize;
        assert_eq!(t.l2[0][first + 1], block(0x0820_0000, Attr { no_exec: false, ..x }));
    }

    /// A split block's pages follow a range attribute change too, with
    /// their output addresses kept: a reboot making split RAM
    /// non-executable again must reach every page, not only whole blocks.
    #[test]
    fn set_attr_reaches_the_pages_of_a_split_block() {
        let mut t = Box::new(Tables::new());
        let x = Attr { mem: Mem::Normal, write: true, no_exec: false };
        t.map(0x2000_0000, 0x0800_0000, 4 << 20, x).unwrap();
        t.split(0x2000_0000).unwrap();
        t.set_attr(0x2000_0000, 4 << 20, Attr { no_exec: true, ..x });
        for n in [0, 5, 511] {
            assert_eq!(t.l3[0][n], page(0x0800_0000 + n as u64 * PAGE, Attr { no_exec: true, ..x }));
        }
        let first = (0x2000_0000 % GIB / BLOCK) as usize;
        assert_eq!(t.l2[0][first + 1], block(0x0820_0000, Attr { no_exec: true, ..x }));
        assert_eq!(t.translate(0x2000_5123), Some(0x0800_5123));
    }

    #[test]
    fn one_device_page_in_an_unmapped_region() {
        let mut t = Tables::new();
        let dev = Attr { mem: Mem::Device, write: true, no_exec: true };
        t.map_page(0xe820_2000, 0xff84_6000, dev).unwrap();
        let l2 = t.l1[3];
        assert_eq!(l2 & 3, 3, "a table for the fourth gigabyte");
        let e = t.l2[3][((0xe820_2000u64 % GIB) / BLOCK) as usize];
        assert_eq!(e & 3, 3, "a level-3 table under it");
        let i = t.l3.iter().position(|x| x.as_ptr() as u64 == e & 0xffff_ffff_f000).unwrap();
        let p = t.l3[i][(0x2000 / PAGE) as usize + (0xe820_0000u64 % BLOCK / PAGE) as usize];
        assert_eq!(p & 0xffff_ffff_f000, 0xff84_6000);
        assert_eq!(p & 3, 3, "a page");
        assert_eq!((p >> 2) & 0xf, 1, "device");
        assert_eq!(t.l3[i].iter().filter(|&&d| d != 0).count(), 1, "its neighbours still trap");
        // Another page in the same 2 MB reuses the table.
        t.map_page(0xe820_3000, 0xff84_7000, dev).unwrap();
        assert_eq!(t.l3[i].iter().filter(|&&d| d != 0).count(), 2);
        // Not inside a mapped block.
        t.map(0x2000_0000, 0x0800_0000, BLOCK, dev).unwrap();
        assert!(t.map_page(0x2000_1000, 0, dev).is_err());
    }
}

#[cfg(test)]
mod shared_tests {
    use super::*;
    use crate::{guest::{GuestRam, VmId}, mmio::{BusMap, GuestMem}};

    #[test]
    fn two_guests_private_dma_and_cpu_maps_with_only_explicit_shared_pages() {
        #[repr(align(4096))]
        struct Backing([u8; 3 * 4096]);
        let mut backing = Box::new(Backing([0; 3 * 4096]));
        let base = backing.0.as_mut_ptr() as u64;
        // Deliberately non-contiguous host pages.
        let pages = [base + 8192, base];
        let shared = [SharedPages::new(0x0800_0000, &pages).unwrap()];
        let mut roots = [Box::new(Tables::new()), Box::new(Tables::new())];
        let rw = Attr { mem: Mem::Normal, write: true, no_exec: false };
        let map = |pa| BusMap { ram: (0x2000_0000, BLOCK as u32, pa),
            flash: (0x1800_0000, BLOCK as u32, pa + BLOCK), ext: &[(0x0c00_0000, BLOCK as u32)],
            ext_pa: pa + 2 * BLOCK, ext_align: BLOCK };
        let maps = [map(0x0800_0000), map(0x1000_0000)];
        for (t, m) in roots.iter_mut().zip(maps) {
            for (ipa, pa) in [(m.ram.0, m.ram.2), (m.flash.0, m.flash.2), (m.ext[0].0, m.ext_pa)] {
                t.map(ipa as u64, pa, BLOCK, rw).unwrap();
            }
        }
        let [a, b] = &mut roots;
        shared[0].map_into(a, b).unwrap();
        assert_ne!(VmId(1).vttbr(a), VmId(2).vttbr(b));
        assert_ne!(a.l1_addr(), b.l1_addr());
        let mut mem = [unsafe { GuestRam::new(maps[0], &shared) }, unsafe { GuestRam::new(maps[1], &shared) }];
        for ipa in [0x2000_0123, 0x1800_0045, 0x0c00_0099] {
            let pa = [mem[0].pa(ipa, 4, false).unwrap(), mem[1].pa(ipa, 4, false).unwrap()];
            assert_ne!(pa[0], pa[1]);
            for n in 0..2 { assert_eq!(roots[n].translate(ipa as u64), Some(pa[n])); }
        }
        for (n, pa) in pages.iter().enumerate() {
            let ipa = 0x0800_0000 + n as u64 * PAGE;
            for g in 0..2 {
                assert_eq!(roots[g].translate(ipa + 3), Some(pa + 3));
                assert_eq!(mem[g].pa(ipa as u32 + 3, 1, true), Ok(pa + 3));
                let d = roots[g].l3[0][n];
                assert_eq!((d >> 6) & 3, 3);
                assert_eq!((d >> 53) & 3, 2);
                assert_eq!((d >> 2) & 15, 15);
                assert_eq!((d >> 8) & 3, 3);
            }
        }
        mem[0].write(0x0800_0ffe, &[1, 2, 3, 4]).unwrap();
        let mut bytes = [0; 4];
        mem[1].read(0x0800_0ffe, &mut bytes).unwrap();
        assert_eq!(bytes, [1, 2, 3, 4]);
        for root in &roots {
            assert_eq!(root.translate(0x07ff_f000), None);
            assert_eq!(root.translate(0x0800_2000), None);
        }
        assert!(mem[0].pa(0x1800_0000, 4, true).is_err());
    }

    #[test]
    fn cs2_is_exactly_sixteen_pages_and_failures_leave_both_roots_unchanged() {
        let pages: [u64; 16] = core::array::from_fn(|n| 0x3000_0000 + n as u64 * PAGE);
        let s = SharedPages::new(0x0800_0000, &pages).unwrap();
        let mut a = Box::new(Tables::new());
        let mut b = Box::new(Tables::new());
        s.map_into(&mut a, &mut b).unwrap();
        for t in [&a, &b] {
            assert_eq!(t.l3[0].iter().filter(|&&p| p != 0).count(), 16);
            assert_eq!(t.translate(0x0800_ffff), Some(0x3000_ffff));
            assert_eq!(t.translate(0x0801_0000), None);
        }
        let mut empty = Box::new(Tables::new());
        assert!(s.map_into(&mut empty, &mut b).is_err());
        assert_eq!(empty.n_l3, 0);
        assert!(empty.l1.iter().all(|&p| p == 0));
        assert!(SharedPages::new(1, &pages).is_err());
        assert!(SharedPages::new(0, &[1]).is_err());
        assert!(SharedPages::new(4 * GIB - PAGE, &pages).is_err());
        assert!(SharedPages::new(0, &[]).is_err());
        let attr = Attr { mem: Mem::Normal, write: true, no_exec: false };
        for n in 0..L3_TABLES { b.map_page((n as u64 + 1) * BLOCK, 0, attr).ok(); }
        let outside = SharedPages::new(0x4000_0000, &pages).unwrap();
        assert!(outside.map_into(&mut empty, &mut b).is_err());
        assert_eq!(empty.n_l3, 0);
        // Block collision also fails before touching the other root.
        b.map(0x4000_0000, 0, BLOCK, attr).unwrap();
        assert!(outside.map_into(&mut empty, &mut b).is_err());
        assert_eq!(empty.n_l3, 0);
    }
}
