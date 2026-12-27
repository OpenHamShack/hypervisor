//! The device trait every peripheral model implements, and the bus that
//! routes a trapped guest access to one.
//!
//! A device sees offsets from its own base and sizes of 1, 2 or 4 bytes;
//! it never sees an address, so the same model serves a SoC that puts it
//! somewhere else. It is told the guest's time with every access (`Ctx`):
//! a timer computes its count from it rather than being ticked, so a guest
//! that polls a counter costs one trap per poll and nothing in between. Interrupt outputs will be added here when the virtual
//! GIC arrives (milestone 2); nothing in milestone 1 raises one.

/// What a device may know about the moment of an access.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Ctx {
    /// Guest time in nanoseconds: the host's counter since the guest
    /// started. (Real time, for now; a paused or throttled guest clock
    /// would be applied here and nowhere else.)
    pub now_ns: u64,
}

/// Where interrupt lines go: the virtual GIC, or a test's recorder.
pub trait IrqSink {
    /// Drive a level-sensitive line (a UART's RX-full, a status a handler
    /// must clear in the device).
    fn set_level(&mut self, irq: u32, high: bool);
    /// One edge: a compare match, a transfer-end pulse. The GIC latches it
    /// as pending whether or not the line is ever seen high.
    fn pulse(&mut self, irq: u32);
}

/// TEST ONLY (feature `write-watch`, hv's fw_try --test-ramwatch): who
/// writes a watched range of guest RAM when the writer is not the CPU.
///
/// The CPU's writes are caught with the A72's watchpoints, but those see
/// only the guest's own stores; a DMA channel, the E-DMAC or the 2D engine
/// writes guest RAM from hv's models through `GuestRam`, invisibly to any
/// watchpoint. So `GuestRam::write`/`copy` report every write here, with
/// their caller's return address (which model, symbolised against hv's ELF
/// afterwards) and a tag a model may set for what the address cannot say
/// (the DMAC's channel number). Without the feature every call below is
/// empty, so the models carry their tagging calls at no cost.
pub mod bus_watch {
    use core::sync::atomic::{AtomicU32, AtomicUsize, Ordering::Relaxed};
    /// Set by a bus master around its writes: 0x100 | channel for the DMAC.
    pub static MASTER: AtomicU32 = AtomicU32::new(0);
    static HOOK: AtomicUsize = AtomicUsize::new(0);
    /// (guest address, bytes, caller's return address, MASTER), after the
    /// bytes are in guest RAM.
    pub type Hook = fn(u32, usize, usize, u32);

    pub fn set_hook(h: Hook) {
        HOOK.store(h as usize, Relaxed);
    }
    #[inline(always)]
    pub fn master(_tag: u32) {
        #[cfg(feature = "write-watch")]
        MASTER.store(_tag, Relaxed);
    }
    /// The return address of the function this is inlined into, read before
    /// that function has called anything (so x30 still holds it).
    #[inline(always)]
    pub fn caller() -> usize {
        #[cfg(all(feature = "write-watch", target_arch = "aarch64"))]
        {
            let lr: usize;
            unsafe { core::arch::asm!("mov {}, x30", out(reg) lr, options(nomem, nostack, preserves_flags)) };
            lr
        }
        #[cfg(not(all(feature = "write-watch", target_arch = "aarch64")))]
        0
    }
    #[inline(always)]
    pub fn note(_addr: u32, _len: usize, _caller: usize) {
        #[cfg(feature = "write-watch")]
        {
            let h = HOOK.load(Relaxed);
            if h != 0 {
                let h: Hook = unsafe { core::mem::transmute::<usize, Hook>(h) };
                h(_addr, _len, _caller, MASTER.load(Relaxed));
            }
        }
    }
}

/// The guest's physical memory, for devices that master the bus. Only
/// memory, never another device: an address outside guest RAM (or flash,
/// for reads) fails rather than recursing into the bus.
pub trait GuestMem {
    fn read(&mut self, addr: u32, buf: &mut [u8]) -> Result<(), ()>;
    fn write(&mut self, addr: u32, buf: &[u8]) -> Result<(), ()>;
    /// `len` bytes from `src` to `dst`, as a `read` into `buf` and a
    /// `write` from it would leave them (the two may overlap). Memory the
    /// host can address directly overrides this with one memmove: a 2D
    /// engine's blit is mostly this, and the bounce made it three copies.
    fn copy(&mut self, dst: u32, src: u32, len: usize, buf: &mut [u8]) -> Result<(), ()> {
        self.read(src, &mut buf[..len])?;
        self.write(dst, &buf[..len])
    }
    /// Whether `addr` is plain memory, for a master that paces memory and
    /// devices differently (the DMAC runs a RAM fill at 50 MB/s). This is
    /// a question, not a transfer: an implementation that lets a device
    /// window through `read` (the IC-9700's FPGA sweep SRAM, whose reads
    /// are counted as the firmware's) answers for that window here, or the
    /// probe counts a byte nobody moved and the device is paced as RAM.
    fn is_memory(&mut self, addr: u32) -> bool {
        self.read(addr, &mut [0]).is_ok()
    }
}

/// Where the guest's memory lives in the host's, as a bus master (the 2D
/// engine, the DMA controller) reaches it: the SoC's RAM, the radio's RAM
/// outside the SoC, and flash, read-only. The hypervisor's `GuestMem` is
/// this and a pointer copy; it is here, beside the trait, so the address
/// arithmetic is tested on the host.
///
/// The external windows are packed into their backing as the hypervisor
/// maps them for the CPU: in order from `ext_pa`, each rounded up to
/// `ext_align` (a stage-2 block). A bus master's view that left them out,
/// while the CPU's had them, is how the IC-9700's buttons went undrawn:
/// see hv's `GuestRam`.
#[derive(Clone, Copy, Debug)]
pub struct BusMap<'a> {
    /// (guest base, bytes, host physical address)
    pub ram: (u32, u32, u64),
    pub flash: (u32, u32, u64),
    /// (guest base, bytes), packed from `ext_pa`.
    pub ext: &'a [(u32, u32)],
    pub ext_pa: u64,
    pub ext_align: u64,
}

impl BusMap<'_> {
    /// The host address of guest `addr..addr + len`, which must lie in
    /// one window (and not in flash, to be written).
    pub fn pa(&self, addr: u32, len: usize, write: bool) -> Option<u64> {
        let within = |base: u32, size: u32| {
            let off = addr.wrapping_sub(base);
            (off < size && len as u64 <= (size - off) as u64).then_some(off as u64)
        };
        if let Some(off) = within(self.ram.0, self.ram.1) {
            return Some(self.ram.2 + off);
        }
        let mut pa = self.ext_pa;
        for &(base, size) in self.ext {
            if let Some(off) = within(base, size) {
                return Some(pa + off);
            }
            pa += (size as u64).next_multiple_of(self.ext_align);
        }
        match within(self.flash.0, self.flash.1) {
            Some(off) if !write => Some(self.flash.2 + off),
            _ => None,
        }
    }
}

/// What `Device::update` may act on.
pub struct Io<'a> {
    pub irq: &'a mut dyn IrqSink,
    pub mem: &'a mut dyn GuestMem,
}

pub trait Device {
    fn name(&self) -> &'static str;
    fn read(&mut self, ctx: &Ctx, offset: u32, size: u8) -> u32;
    fn write(&mut self, ctx: &Ctx, offset: u32, size: u8, value: u32);
    /// `out.len()` reads of one register in a row, as a DMA channel
    /// draining a FIFO makes them: the same as that many `read`s, which is
    /// what it does unless the device has something cheaper (SSIF's audio
    /// link asks its far end for a whole block at once).
    fn read_many(&mut self, ctx: &Ctx, offset: u32, size: u8, out: &mut [u32]) {
        for v in out {
            *v = self.read(ctx, offset, size);
        }
    }
    /// `vals.len()` writes of one register in a row, likewise.
    fn write_many(&mut self, ctx: &Ctx, offset: u32, size: u8, vals: &[u32]) {
        for &v in vals {
            self.write(ctx, offset, size, v);
        }
    }
    /// Bring outputs up to date at `ctx.now_ns` (see the module comment).
    fn update(&mut self, _ctx: &Ctx, _io: &mut Io) {}
    /// The next guest time at which `update` must run although nothing has
    /// accessed the device; None while nothing is scheduled.
    fn next_event_ns(&self) -> Option<u64> {
        None
    }
}

pub struct Mapping<'a> {
    pub base: u32,
    pub size: u32,
    pub dev: &'a mut dyn Device,
}

/// Up to N devices. Looked up linearly: N is a few dozen at most, and a
/// trap costs far more than the search.
pub struct Bus<'a, const N: usize> {
    maps: [Option<Mapping<'a>>; N],
}

impl<'a, const N: usize> Bus<'a, N> {
    pub fn new() -> Self {
        Bus { maps: [const { None }; N] }
    }

    pub fn attach(&mut self, base: u32, size: u32, dev: &'a mut dyn Device) -> Result<(), &'static str> {
        for m in self.maps.iter().flatten() {
            if base < m.base.wrapping_add(m.size) && m.base < base.wrapping_add(size) {
                return Err("mmio: overlapping devices");
            }
        }
        let slot = self.maps.iter_mut().find(|m| m.is_none()).ok_or("mmio: bus full")?;
        *slot = Some(Mapping { base, size, dev });
        Ok(())
    }

    fn find(&mut self, addr: u32) -> Option<&mut Mapping<'a>> {
        self.maps.iter_mut().flatten().find(|m| addr.wrapping_sub(m.base) < m.size)
    }

    /// The device's value, or None if nothing is mapped there (the caller
    /// logs it and the guest reads zero).
    pub fn read(&mut self, ctx: &Ctx, addr: u32, size: u8) -> Option<(u32, &'static str)> {
        let m = self.find(addr)?;
        let off = addr - m.base;
        Some((m.dev.read(ctx, off, size), m.dev.name()))
    }

    pub fn write(&mut self, ctx: &Ctx, addr: u32, size: u8, value: u32) -> Option<&'static str> {
        let m = self.find(addr)?;
        let off = addr - m.base;
        m.dev.write(ctx, off, size, value);
        Some(m.dev.name())
    }
}

impl<const N: usize> Default for Bus<'_, N> {
    fn default() -> Self {
        Self::new()
    }
}

/// Plain storage, `N` bytes: reads return what was written. Most of a
/// boot loader's register traffic is set-up a model can simply hold; a
/// device with behaviour wraps one of these and overrides the registers
/// that matter.
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct RegFile<const N: usize> {
    pub bytes: [u8; N],
}

impl<const N: usize> RegFile<N> {
    pub const fn new() -> Self {
        RegFile { bytes: [0; N] }
    }

    pub fn get(&self, offset: u32, size: u8) -> u32 {
        let o = offset as usize;
        let mut v = 0u32;
        for i in 0..size as usize {
            if o + i < N {
                v |= (self.bytes[o + i] as u32) << (8 * i);
            }
        }
        v
    }

    pub fn set(&mut self, offset: u32, size: u8, value: u32) {
        let o = offset as usize;
        for i in 0..size as usize {
            if o + i < N {
                self.bytes[o + i] = (value >> (8 * i)) as u8;
            }
        }
    }
}

impl<const N: usize> Default for RegFile<N> {
    fn default() -> Self {
        Self::new()
    }
}

/// A recording `Io` for device tests: lines' levels, pulses in order, and
/// a flat RAM at `base`.
#[cfg(any(test, feature = "testkit"))]
pub mod testkit {
    extern crate std;
    use super::{GuestMem, IrqSink};
    use std::vec::Vec;

    #[derive(Default)]
    pub struct Irqs {
        pub levels: std::collections::BTreeMap<u32, bool>,
        pub pulses: Vec<u32>,
    }
    impl Irqs {
        pub fn high(&self, irq: u32) -> bool {
            self.levels.get(&irq).copied().unwrap_or(false)
        }
    }
    impl IrqSink for Irqs {
        fn set_level(&mut self, irq: u32, high: bool) {
            self.levels.insert(irq, high);
        }
        fn pulse(&mut self, irq: u32) {
            self.pulses.push(irq);
        }
    }

    pub struct Ram {
        pub base: u32,
        pub bytes: Vec<u8>,
    }
    impl Ram {
        pub fn new(base: u32, size: usize) -> Ram {
            Ram { base, bytes: std::vec![0; size] }
        }
        fn range(&self, addr: u32, len: usize) -> Result<core::ops::Range<usize>, ()> {
            let o = addr.checked_sub(self.base).ok_or(())? as usize;
            if o + len <= self.bytes.len() { Ok(o..o + len) } else { Err(()) }
        }
    }
    impl GuestMem for Ram {
        fn read(&mut self, addr: u32, buf: &mut [u8]) -> Result<(), ()> {
            let r = self.range(addr, buf.len())?;
            buf.copy_from_slice(&self.bytes[r]);
            Ok(())
        }
        fn write(&mut self, addr: u32, buf: &[u8]) -> Result<(), ()> {
            let r = self.range(addr, buf.len())?;
            self.bytes[r].copy_from_slice(buf);
            Ok(())
        }
        /// A memmove, as the hypervisor's guest RAM does it, so tests see
        /// the same overlap behaviour.
        fn copy(&mut self, dst: u32, src: u32, len: usize, _buf: &mut [u8]) -> Result<(), ()> {
            let (s, d) = (self.range(src, len)?, self.range(dst, len)?);
            self.bytes.copy_within(s, d.start);
            Ok(())
        }
    }

    /// Guest memory through a `BusMap`, as the hypervisor's bus masters
    /// see it, over host memory `pa..pa + bytes.len()`.
    pub struct Mapped {
        pub map: super::BusMap<'static>,
        pub pa: u64,
        pub bytes: Vec<u8>,
    }
    impl Mapped {
        pub fn new(map: super::BusMap<'static>, pa: u64, size: usize) -> Mapped {
            Mapped { map, pa, bytes: std::vec![0; size] }
        }
        pub fn range(&self, addr: u32, len: usize, write: bool) -> Result<core::ops::Range<usize>, ()> {
            let o = self.map.pa(addr, len, write).ok_or(())?.checked_sub(self.pa).ok_or(())? as usize;
            if o + len <= self.bytes.len() { Ok(o..o + len) } else { Err(()) }
        }
    }
    impl GuestMem for Mapped {
        fn read(&mut self, addr: u32, buf: &mut [u8]) -> Result<(), ()> {
            let r = self.range(addr, buf.len(), false)?;
            buf.copy_from_slice(&self.bytes[r]);
            Ok(())
        }
        fn write(&mut self, addr: u32, buf: &[u8]) -> Result<(), ()> {
            let r = self.range(addr, buf.len(), true)?;
            self.bytes[r].copy_from_slice(buf);
            Ok(())
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    struct Echo(RegFile<16>);
    impl Device for Echo {
        fn name(&self) -> &'static str {
            "echo"
        }
        fn read(&mut self, _: &Ctx, o: u32, s: u8) -> u32 {
            self.0.get(o, s)
        }
        fn write(&mut self, _: &Ctx, o: u32, s: u8, v: u32) {
            self.0.set(o, s, v)
        }
    }

    #[test]
    fn routes_by_offset_and_refuses_overlap() {
        let mut a = Echo(RegFile::new());
        let mut b = Echo(RegFile::new());
        let mut c = Echo(RegFile::new());
        let mut bus: Bus<4> = Bus::new();
        bus.attach(0x1000, 16, &mut a).unwrap();
        bus.attach(0xfcfe_0000, 16, &mut b).unwrap();
        assert!(bus.attach(0x1008, 16, &mut c).is_err());
        let t = Ctx::default();
        bus.write(&t, 0x1004, 4, 0xdead_beef);
        assert_eq!(bus.read(&t, 0x1004, 2), Some((0xbeef, "echo")));
        assert_eq!(bus.read(&t, 0x1006, 1), Some((0xad, "echo")));
        assert_eq!(bus.read(&t, 0xfcfe_0004, 4).unwrap().0, 0);
        assert_eq!(bus.read(&t, 0x1010, 4), None);
        assert_eq!(bus.read(&t, 0xffff_fff0, 4), None);
    }

    /// The bus masters' map: RAM, every external window packed after
    /// block rounding, flash read-only, and nothing across a window's end.
    #[test]
    fn bus_map_reaches_ram_external_ram_and_flash() {
        const EXT: &[(u32, u32)] = &[(0x0c00_0000, 8 << 20), (0x1000_0000, 1 << 20)];
        let m = BusMap {
            ram: (0x2000_0000, 10 << 20, 0x0800_0000),
            flash: (0x1800_0000, 16 << 20, 0x0a00_0000),
            ext: EXT,
            ext_pa: 0x0b00_0000,
            ext_align: 2 << 20,
        };
        assert_eq!(m.pa(0x2000_0010, 4, true), Some(0x0800_0010));
        assert_eq!(m.pa(0x0c00_0000, 4, false), Some(0x0b00_0000));
        assert_eq!(m.pa(0x0c7f_fffc, 4, true), Some(0x0b7f_fffc));
        assert_eq!(m.pa(0x0c7f_fffe, 4, false), None, "across the window's end");
        assert_eq!(m.pa(0x1000_0004, 4, true), Some(0x0b80_0004), "the second window packed after the first");
        assert_eq!(m.pa(0x1800_0100, 2, false), Some(0x0a00_0100));
        assert_eq!(m.pa(0x1800_0100, 2, true), None, "flash is read-only");
        assert_eq!(m.pa(0x0d00_0000, 1, false), None);
        assert_eq!(BusMap { ext: &[], ..m }.pa(0x0c00_0000, 4, false), None);
    }
}
