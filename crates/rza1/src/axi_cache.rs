//! AXIBUSCTL3..8 cache attributes, R01UH0403EJ0700 5.10.5-10.
//! GuestMem is coherent: these attributes have configuration readback only.
use hv_core::mmio::{Ctx, Device};

const MASKS: [u32; 6] = [
    0x0f00_0f0f,
    0x0f0f_0f00,
    0x0f0f_0003,
    0x0f0f_0f00,
    0x0f0f_0f00,
    0x0f0f_0f0f,
];
#[derive(Default)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct AxiCache {
    values: [u32; 6],
}
impl AxiCache {
    pub const fn new() -> Self {
        Self { values: [0; 6] }
    }
}
impl Device for AxiCache {
    fn name(&self) -> &'static str {
        "axi-cache"
    }
    fn read(&mut self, _: &Ctx, offset: u32, size: u8) -> u32 {
        assert!(offset.is_multiple_of(4) && offset < 24 && size == 4);
        self.values[(offset / 4) as usize]
    }
    fn write(&mut self, _: &Ctx, offset: u32, size: u8, value: u32) {
        assert!(offset.is_multiple_of(4) && offset < 24 && size == 4);
        let n = (offset / 4) as usize;
        self.values[n] = value & MASKS[n];
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn reset_and_reserved_masks_are_per_bus_master() {
        let mut c = AxiCache::new();
        let ctx = Ctx { now_ns: 0 };
        for (n, mask) in MASKS.into_iter().enumerate() {
            assert_eq!(c.read(&ctx, n as u32 * 4, 4), 0);
            c.write(&ctx, n as u32 * 4, 4, u32::MAX);
            assert_eq!(c.read(&ctx, n as u32 * 4, 4), mask);
        }
    }
}
