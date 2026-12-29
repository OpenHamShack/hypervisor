//! Memory: host-backed regions, the short-descriptor translation (DDI 0406C
//! B3.5) and a small translation cache in front of both.
//!
//! The cache maps a 4 KiB virtual page straight to a host pointer (or to a
//! physical page for device accesses) with the permissions already resolved
//! for both privilege levels, so a hit is one compare. It holds no ASIDs and
//! no memory attributes: every TLB maintenance operation and every write to a
//! translation register empties it, which is always safe and costs nothing
//! the firmware notices (it changes its tables a handful of times at boot).
use crate::{Abort, Bus, Cpu, Res};
use alloc::vec::Vec;

#[derive(Clone, Copy)]
pub struct Region {
    pub base: u32,
    pub size: u32,
    pub ptr: *mut u8,
}

pub(crate) const PR: u8 = 1;
pub(crate) const PW: u8 = 2;
pub(crate) const UR: u8 = 4;
pub(crate) const UW: u8 = 8;
pub(crate) const PX: u8 = 16;
pub(crate) const UX: u8 = 32;
const ALL: u8 = 63;

#[derive(Clone, Copy)]
struct Entry {
    tag: u32,
    perm: u8,
    host: *mut u8,
    ppage: u32,
}
const EMPTY: Entry = Entry { tag: u32::MAX, perm: 0, host: core::ptr::null_mut(), ppage: 0 };
const TLB_SIZE: usize = 1024;

struct Backing {
    region: Region,
}

pub(crate) struct Mmu {
    tlb: [Entry; TLB_SIZE],
    regions: Vec<Backing>,
    /// The page instructions are being fetched from, for the current
    /// privilege: its tag, host pointer (null: fetch through the bus) and
    /// physical page, and whether a watched address lies in it.
    pub(crate) fpage: u32,
    pub(crate) fhost: *const u8,
    /// The memo page for fhost (null when fetching through the bus), and
    /// the instruction set it was chosen for.
    pub(crate) fmemo: *mut crate::decode::Op,
    pub(crate) fthumb: bool,
    fppage: u32,
    pub fwatch: bool,
    /// The last few fetch pages, so that calls and returns between pages
    /// (about one guest instruction in ten on the 705) do not each repeat
    /// the translation, the memo lookup and the scan of the watch list.
    /// Cleared with the fetch page; host-backed pages only.
    frecent: [Fetch; FRECENT],
}

#[derive(Clone, Copy)]
struct Fetch {
    /// Virtual page << 1 | Thumb (u32::MAX: empty).
    key: u32,
    host: *const u8,
    memo: *mut crate::decode::Op,
    ppage: u32,
    watch: bool,
}
const FRECENT: usize = 8;
const NO_FETCH: Fetch = Fetch { key: u32::MAX, host: core::ptr::null(), memo: core::ptr::null_mut(), ppage: 0, watch: false };

struct Walk {
    ppage: u32,
    perm: u8,
    /// Section-level (fault codes differ for pages), and the domain.
    page: bool,
    domain: u32,
    /// DACR field: 1 client, 3 manager, 0/2 fault.
    dkind: u32,
}

fn fault(fs: u32, addr: u32, write: bool, domain: u32) -> Abort {
    Abort { fs, addr, write, domain }
}

impl Mmu {
    pub fn new() -> Self {
        Self {
            tlb: [EMPTY; TLB_SIZE],
            regions: Vec::new(),
            fpage: u32::MAX,
            fhost: core::ptr::null(),
            fmemo: core::ptr::null_mut(),
            fthumb: false,
            fppage: 0,
            fwatch: false,
            frecent: [NO_FETCH; FRECENT],
        }
    }
    pub fn add(&mut self, r: Region) {
        assert!(self.regions.len() < 8, "too many regions");
        assert!(r.base & 0xfff == 0 && r.size & 0xfff == 0);
        self.regions.push(Backing { region: r });
    }
    pub fn flush(&mut self) {
        self.tlb = [EMPTY; TLB_SIZE];
        self.fetch_invalidate();
    }
    pub fn fetch_invalidate(&mut self) {
        self.fpage = u32::MAX;
        self.frecent = [NO_FETCH; FRECENT];
    }
    /// Host pointer for a physical page, if a region backs it.
    fn backing(&self, ppage: u32) -> *mut u8 {
        let pa = ppage << 12;
        for b in &self.regions {
            let r = &b.region;
            if pa.wrapping_sub(r.base) < r.size {
                return unsafe { r.ptr.add((pa - r.base) as usize) };
            }
        }
        core::ptr::null_mut()
    }
}

/// Access permissions from AP[2:0] (B3.7.1), as PR/PW/UR/UW bits.
fn ap_perm(afe: bool, apx: u32, ap: u32) -> u8 {
    if afe {
        // Simplified model: AP[0] is the access flag, checked by the caller.
        match (apx << 1) | (ap >> 1) {
            0 => PR | PW,
            1 => PR | PW | UR | UW,
            2 => PR,
            _ => PR | UR,
        }
    } else {
        match (apx << 2) | ap {
            1 => PR | PW,
            2 => PR | PW | UR,
            3 => PR | PW | UR | UW,
            5 => PR,
            6 | 7 => PR | UR,
            _ => 0,
        }
    }
}

impl Cpu {
    fn phys_read32<B: Bus>(&mut self, bus: &mut B, pa: u32) -> u32 {
        let h = self.mmu.backing(pa >> 12);
        if h.is_null() {
            self.block_exit = true;
            bus.instruction_offset(self.block_offset);
            bus.read(pa, 4)
        } else {
            unsafe { u32::from_le((h.add((pa & 0xfff) as usize) as *const u32).read_unaligned()) }
        }
    }

    /// The translation table walk. Errors are translation and access-flag
    /// faults; domain and permission checks are the caller's.
    fn walk<B: Bus>(&mut self, bus: &mut B, va: u32, write: bool) -> Res<Walk> {
        let c = &self.cp15;
        let sctlr = c.sctlr;
        if sctlr & 1 == 0 {
            return Ok(Walk { ppage: va >> 12, perm: ALL, page: false, domain: 0, dkind: 3 });
        }
        let afe = sctlr & (1 << 29) != 0;
        let n = c.ttbcr & 7;
        let l1 = if n != 0 && va >> (32 - n) != 0 {
            (c.ttbr1 & 0xffff_c000) | ((va >> 18) & 0x3ffc)
        } else {
            (c.ttbr0 & (0xffff_ffff << (14 - n))) | ((va >> 18) & (0x3ffc >> n))
        };
        let dacr = c.dacr;
        let d1 = self.phys_read32(bus, l1);
        let (ppage, ap, apx, xn, page, domain) = match d1 & 3 {
            1 => {
                let domain = (d1 >> 5) & 15;
                let l2 = (d1 & 0xffff_fc00) | ((va >> 10) & 0x3fc);
                let d2 = self.phys_read32(bus, l2);
                match d2 & 3 {
                    0 => return Err(fault(0x7, va, write, domain)),
                    1 => (((d2 & 0xffff_0000) | (va & 0xf000)) >> 12, (d2 >> 4) & 3, (d2 >> 9) & 1, (d2 >> 15) & 1, true, domain),
                    _ => (d2 >> 12, (d2 >> 4) & 3, (d2 >> 9) & 1, d2 & 1, true, domain),
                }
            }
            2 => {
                let (pa, domain) = if d1 & (1 << 18) != 0 {
                    ((d1 & 0xff00_0000) | (va & 0x00ff_f000), 0)
                } else {
                    ((d1 & 0xfff0_0000) | (va & 0x000f_f000), (d1 >> 5) & 15)
                };
                (pa >> 12, (d1 >> 10) & 3, (d1 >> 15) & 1, (d1 >> 4) & 1, false, domain)
            }
            _ => return Err(fault(0x5, va, write, 0)),
        };
        if afe && ap & 1 == 0 {
            return Err(fault(if page { 0x6 } else { 0x3 }, va, write, domain));
        }
        let dkind = (dacr >> (2 * domain)) & 3;
        let mut perm = if dkind == 3 { ALL } else { ap_perm(afe, apx, ap) };
        if dkind != 3 && xn == 0 {
            if perm & PR != 0 {
                perm |= PX;
            }
            if perm & UR != 0 {
                perm |= UX;
            }
        }
        Ok(Walk { ppage, perm, page, domain, dkind })
    }

    /// Fill the cache for `va` and check `need`.
    #[cold]
    fn fill<B: Bus>(&mut self, bus: &mut B, va: u32, need: u8, write: bool) -> Res<(*mut u8, u32)> {
        let w = self.walk(bus, va, write)?;
        if w.dkind == 0 || w.dkind == 2 {
            return Err(fault(if w.page { 0xb } else { 0x9 }, va, write, w.domain));
        }
        let host = self.mmu.backing(w.ppage);
        let idx = (va >> 12) as usize & (TLB_SIZE - 1);
        self.mmu.tlb[idx] = Entry { tag: va >> 12, perm: w.perm, host, ppage: w.ppage };
        if w.perm & need == 0 {
            return Err(fault(if w.page { 0xf } else { 0xd }, va, write, w.domain));
        }
        Ok((host, w.ppage))
    }

    /// Host page pointer (or null) and physical page for an access.
    #[inline(always)]
    fn lookup<B: Bus>(&mut self, bus: &mut B, va: u32, need: u8, write: bool) -> Res<(*mut u8, u32)> {
        let e = &self.mmu.tlb[(va >> 12) as usize & (TLB_SIZE - 1)];
        if e.tag == va >> 12 && e.perm & need != 0 {
            return Ok((e.host, e.ppage));
        }
        self.fill(bus, va, need, write)
    }

    /// Host memory for `bytes` at `va` within one page, when the
    /// translation cache already holds it with `need` and it is not a
    /// device. Multi-register transfers use it to check one translation
    /// instead of one per register; anything else takes the per-access
    /// path, which also raises the precise abort. A store through here to a
    /// page direct dispatch is also fetching from is still visible to it:
    /// the memo rereads every instruction's bytes from host memory on every
    /// fetch, so self-modifying code needs no separate invalidation.
    #[inline(always)]
    pub(crate) fn host_span(&self, va: u32, bytes: u32, need: u8) -> Option<*mut u8> {
        if (va & 0xfff) + bytes > 0x1000 {
            return None;
        }
        let e = &self.mmu.tlb[(va >> 12) as usize & (TLB_SIZE - 1)];
        if e.tag != va >> 12 || e.perm & need == 0 || e.host.is_null() {
            return None;
        }
        Some(unsafe { e.host.add((va & 0xfff) as usize) })
    }

    #[inline(always)]
    pub(crate) fn rd<B: Bus>(&mut self, bus: &mut B, va: u32, size: u32, user: bool) -> Res<u32> {
        let off = va & 0xfff;
        if va & (size - 1) != 0 {
            self.unaligned(va, false)?;
        }
        if off + size > 0x1000 {
            return self.rd_split(bus, va, size, user);
        }
        let (host, ppage) = self.lookup(bus, va, if user { UR } else { PR }, false)?;
        if host.is_null() {
            bus.instruction_offset(self.block_offset);
            let v = bus.read(ppage << 12 | off, size as u8);
            if bus.stop_after_access() { self.block_exit = true; }
            return Ok(v);
        }
        unsafe {
            let p = host.add(off as usize);
            Ok(match size {
                1 => *p as u32,
                2 => u16::from_le((p as *const u16).read_unaligned()) as u32,
                _ => u32::from_le((p as *const u32).read_unaligned()),
            })
        }
    }

    #[inline(always)]
    pub(crate) fn wr<B: Bus>(&mut self, bus: &mut B, va: u32, size: u32, v: u32, user: bool) -> Res<()> {
        let off = va & 0xfff;
        if va & (size - 1) != 0 {
            self.unaligned(va, true)?;
        }
        if off + size > 0x1000 {
            return self.wr_split(bus, va, size, v, user);
        }
        let (host, ppage) = self.lookup(bus, va, if user { UW } else { PW }, true)?;
        if host.is_null() {
            bus.instruction_offset(self.block_offset);
            // A device sees only the bytes stored: STRH/STRB of a register
            // must not hand it the register's upper bits.
            let v = if size == 4 { v } else { v & ((1 << (8 * size)) - 1) };
            bus.write(ppage << 12 | off, size as u8, v);
            if bus.stop_after_access() { self.block_exit = true; }
            return Ok(());
        }
        unsafe {
            let p = host.add(off as usize);
            match size {
                1 => *p = v as u8,
                2 => (p as *mut u16).write_unaligned((v as u16).to_le()),
                _ => (p as *mut u32).write_unaligned(v.to_le()),
            }
        }
        Ok(())
    }

    /// An unaligned access crossing a page: byte by byte, all translations
    /// checked before anything is written.
    #[cold]
    fn rd_split<B: Bus>(&mut self, bus: &mut B, va: u32, size: u32, user: bool) -> Res<u32> {
        let mut v = 0;
        for i in 0..size {
            v |= self.rd(bus, va.wrapping_add(i), 1, user)? << (8 * i);
        }
        Ok(v)
    }
    #[cold]
    fn wr_split<B: Bus>(&mut self, bus: &mut B, va: u32, size: u32, v: u32, user: bool) -> Res<()> {
        let need = if user { UW } else { PW };
        self.lookup(bus, va, need, true)?;
        self.lookup(bus, va.wrapping_add(size - 1), need, true)?;
        for i in 0..size {
            self.wr(bus, va.wrapping_add(i), 1, v >> (8 * i), user)?;
        }
        Ok(())
    }

    /// Alignment fault for the accesses that always require it (LDM/STM,
    /// LDRD/STRD, exclusives, VFP loads): DFSR status 1.
    #[inline(always)]
    /// An unaligned LDR/STR/LDRH/STRH: allowed (ARMv7 does it in hardware)
    /// unless SCTLR.A asks for the alignment fault (A3.2.1). The split
    /// helpers re-enter rd/wr with single bytes, which never get here.
    #[cold]
    fn unaligned(&self, va: u32, write: bool) -> Res<()> {
        if self.cp15.sctlr & 2 != 0 { Err(fault(0x1, va, write, 0)) } else { Ok(()) }
    }

    pub(crate) fn align(&self, va: u32, bytes: u32, write: bool) -> Res<()> {
        if va & (bytes - 1) != 0 { Err(fault(0x1, va, write, 0)) } else { Ok(()) }
    }

    /// The address an access would reach, for ATS1C* (PAR) and debuggers.
    pub(crate) fn translate<B: Bus>(&mut self, bus: &mut B, va: u32, write: bool, user: bool) -> Res<u32> {
        let need = match (write, user) {
            (false, false) => PR,
            (true, false) => PW,
            (false, true) => UR,
            (true, true) => UW,
        };
        let (_, ppage) = self.lookup(bus, va, need, write)?;
        Ok(ppage << 12 | (va & 0xfff))
    }

    #[cold]
    pub(crate) fn fetch_fill<B: Bus>(&mut self, bus: &mut B, va: u32) -> Res<()> {
        let key = (va >> 12) << 1 | self.t as u32;
        let slot = (va >> 12) as usize % FRECENT;
        let f = self.mmu.frecent[slot];
        if f.key == key {
            self.mmu.fpage = va >> 12;
            self.mmu.fhost = f.host;
            self.mmu.fmemo = f.memo;
            self.mmu.fthumb = self.t;
            self.mmu.fppage = f.ppage;
            self.mmu.fwatch = f.watch;
            return Ok(());
        }
        let need = if self.privileged() { PX } else { UX };
        let (host, ppage) = self.lookup(bus, va, need, false)?;
        self.mmu.fpage = va >> 12;
        self.mmu.fhost = host;
        self.mmu.fmemo = if host.is_null() { core::ptr::null_mut() } else { self.memo.page(ppage, self.t) };
        self.mmu.fthumb = self.t;
        self.mmu.fppage = ppage;
        let page = va >> 12;
        self.mmu.fwatch = self.watched_page(page);
        if !host.is_null() {
            self.mmu.frecent[slot] = Fetch { key, host, memo: self.mmu.fmemo, ppage, watch: self.mmu.fwatch };
        }
        Ok(())
    }

    #[inline(always)]
    pub(crate) fn fetch32<B: Bus>(&mut self, bus: &mut B, va: u32) -> Res<u32> {
        if va >> 12 != self.mmu.fpage {
            self.fetch_fill(bus, va)?;
        }
        let off = va & 0xfff;
        if self.mmu.fhost.is_null() {
            self.block_exit = true;
            bus.instruction_offset(self.block_offset);
            return Ok(bus.read(self.mmu.fppage << 12 | off, 4));
        }
        Ok(unsafe { u32::from_le((self.mmu.fhost.add(off as usize) as *const u32).read_unaligned()) })
    }

    #[inline(always)]
    pub(crate) fn fetch16<B: Bus>(&mut self, bus: &mut B, va: u32) -> Res<u32> {
        if va >> 12 != self.mmu.fpage {
            self.fetch_fill(bus, va)?;
        }
        let off = va & 0xfff;
        if self.mmu.fhost.is_null() {
            self.block_exit = true;
            bus.instruction_offset(self.block_offset);
            return Ok(bus.read(self.mmu.fppage << 12 | off, 2));
        }
        Ok(unsafe { u16::from_le((self.mmu.fhost.add(off as usize) as *const u16).read_unaligned()) as u32 })
    }
}
