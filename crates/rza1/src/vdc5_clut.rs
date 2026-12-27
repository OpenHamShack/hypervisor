//! Shared VDC5 double-buffered palette RAM. CPU accesses the inactive bank.
use hv_core::mmio::{Ctx, Device, RegFile};

pub const CLUT_BASE: u32 = 0xfcff_6000;
/// GR0..GR3's tables, 0x400 bytes each from 0xFCFF6000, then GR_OIR's at
/// 0xFCFF7000 (GR_OIR_CLUTT, §36.2), just below the register window at
/// 0xFCFF7400: one window for all five.
pub const CLUT_SIZE: u32 = 0x1400;
const PLANES: usize = 5;

/// Channel 0 GR0..3 and OIR palette RAM, A:R:G:B entries (manual 35.1.15).
/// Kept separate from the register window at 0xFCFF7400.
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 2))]
pub struct Clut {
    regs: [[RegFile<0x400>; 2]; PLANES],
    colors: [[[u32; 256]; 2]; PLANES],
}
impl Default for Clut {
    fn default() -> Self {
        Self { regs: core::array::from_fn(|_| core::array::from_fn(|_| RegFile::new())), colors: [[[0; 256]; 2]; PLANES] }
    }
}
impl Clut {
    /// The CPU's view, given the bank each plane is displaying (GRn_CLUT
    /// CLT_SEL as latched; a plane left out of `selected` shows bank 0).
    pub fn port<const N: usize>(&mut self, selected: [usize; N]) -> ClutPort<'_> {
        let mut s = [0; PLANES];
        for (d, v) in s.iter_mut().zip(selected) { *d = v; }
        ClutPort { clut: self, selected: s }
    }
    /// Plane `plane`'s table `bank` (plane 4 is OIR).
    pub fn colors(&self, plane: u8, bank: usize) -> &[u32; 256] { &self.colors[plane as usize][bank] }
}
// The bare Device view selects bank 0 for scanout, bank 1 for CPU access.
impl Device for Clut {
    fn name(&self) -> &'static str { "vdc5-clut" }
    fn read(&mut self, ctx: &Ctx, off: u32, size: u8) -> u32 { self.port([0; PLANES]).read(ctx, off, size) }
    fn write(&mut self, ctx: &Ctx, off: u32, size: u8, value: u32) { self.port([0; PLANES]).write(ctx, off, size, value); }
}
pub struct ClutPort<'a> { clut: &'a mut Clut, selected: [usize; PLANES] }
impl Device for ClutPort<'_> {
    fn name(&self) -> &'static str { "vdc5-clut" }
    fn read(&mut self, _: &Ctx, off: u32, size: u8) -> u32 {
        let plane = (off / 0x400) as usize;
        if plane >= PLANES { return 0; }
        self.clut.regs[plane][self.selected[plane] ^ 1].get(off % 0x400, size)
    }
    fn write(&mut self, _: &Ctx, off: u32, size: u8, value: u32) {
        let plane = (off / 0x400) as usize;
        if plane >= PLANES || size == 0 { return; }
        let bank = self.selected[plane] ^ 1;
        let regs = &mut self.clut.regs[plane][bank];
        let off = off % 0x400;
        regs.set(off, size, value);
        for word in off / 4..=(off + size as u32 - 1).min(0x3ff) / 4 {
            self.clut.colors[plane][bank][word as usize] = regs.get(word * 4, 4);
        }
    }
}
