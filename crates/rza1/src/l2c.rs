//! The PL310 L2 cache controller, as a register file.
//!
//! Ported from icom-emu hw/rza1/l2c.c: the ID and type registers answer the
//! architected PL310 values, cache maintenance operations (0x700-0x7ff)
//! complete at once and read back 0 (a driver polls them for completion;
//! storage there hung the earlier Unicorn emulator), everything else holds
//! what was written. Nothing is cached: the guest's memory is the A53's,
//! cached by the A53's own L2.

use hv_core::mmio::{Ctx, Device, RegFile};

const CACHE_ID: u32 = 0x4100_00c8;
const CACHE_TYPE: u32 = 0x1c10_0100;
/// AUX_CTRL at reset: 8-way, 16 KiB ways. A real IC-9700 reads 0x02020000
/// (companion firmware project probe 4222749, 2 Dec 2026); E1.50 reads it for the way
/// count (0x20106c3c) and never writes it. hv read 0 before.
const AUX_RESET: u32 = 0x0202_0000;
/// Address filtering (0xc00 start / 0xc04 end). The PL310 architectural reset
/// is 0, but by the time any guest sees the block the RZ/A1H has it configured
/// to route the SPI flash XIP region (start = FLASH0_BASE 0x18000000, bit 0 =
/// filtering enabled; end = 0x3ff00000, just below the peripheral space), so
/// hv presents that configured state the way it presents the real AUX value.
/// A driver that checks the filter before enabling L2 (the companion firmware
/// project's supported() gate) read 0 here before and refused. The exact end bound is
/// taken from that gate pending a radio-census confirmation like AUX's.
const FILTER_START_RESET: u32 = 0x1800_0001;
const FILTER_END_RESET: u32 = 0x3ff0_0000;

#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct L2c {
    regs: RegFile<0x1000>,
}

impl L2c {
    pub fn new() -> L2c {
        let mut regs = RegFile::new();
        regs.set(0x104, 4, AUX_RESET);
        regs.set(0xc00, 4, FILTER_START_RESET);
        regs.set(0xc04, 4, FILTER_END_RESET);
        L2c { regs }
    }
}

impl Default for L2c {
    fn default() -> Self {
        Self::new()
    }
}

impl Device for L2c {
    fn name(&self) -> &'static str {
        "l2c"
    }

    fn read(&mut self, _: &Ctx, offset: u32, size: u8) -> u32 {
        match offset {
            0x000 => CACHE_ID,
            0x004 => CACHE_TYPE,
            0x700..=0x7ff => 0,
            _ => self.regs.get(offset, size),
        }
    }

    fn write(&mut self, _: &Ctx, offset: u32, size: u8, value: u32) {
        match offset {
            0x000 | 0x004 | 0x700..=0x7ff => {}
            _ => self.regs.set(offset, size, value),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    const T: Ctx = Ctx { now_ns: 0 };

    #[test]
    fn ids_maintenance_and_storage() {
        let mut l = L2c::new();
        assert_eq!(l.read(&T, 0, 4), CACHE_ID);
        l.write(&T, 0x77c, 4, 0xffff);
        assert_eq!(l.read(&T, 0x77c, 4), 0, "maintenance completes at once");
        // base.dat's only access: power control (0xf80) written 1, read back.
        l.write(&T, 0xf80, 4, 1);
        assert_eq!(l.read(&T, 0xf80, 4), 1);
    }

    /// A driver's "is this a PL310 we can enable?" gate (the companion firmware
    /// project's supported(), relayed 24 Dec 2026): the architected ID, the aux way
    /// field, zero RAM-latency low bits, and the SPI-flash address filter.
    /// hv returned 0 for the filter before this was given reset values, so the
    /// gate refused and the L2-on path never ran.
    fn gate_supported(l: &mut L2c) -> bool {
        l.read(&T, 0x000, 4) & 0xff00_03ff == 0x4100_00c8
            && l.read(&T, 0x104, 4) & 0x000f_0000 == 0x0002_0000
            && l.read(&T, 0x108, 4) & 0x777 == 0
            && l.read(&T, 0x10c, 4) & 0x777 == 0
            && l.read(&T, 0xc00, 4) == 0x1800_0001
            && l.read(&T, 0xc04, 4) == 0x3ff0_0000
    }

    #[test]
    fn supported_gate_passes_at_reset_and_fails_on_a_wrong_filter() {
        assert!(gate_supported(&mut L2c::new()), "reset state must satisfy the enable gate");

        // The pre-fix behaviour: a zero address filter (and, for completeness,
        // a wrong end bound) each make the gate refuse.
        let mut l = L2c::new();
        l.write(&T, 0xc00, 4, 0);
        assert!(!gate_supported(&mut l), "a zero filter start must fail the gate");
        let mut l = L2c::new();
        l.write(&T, 0xc04, 4, 0x3fe0_0000);
        assert!(!gate_supported(&mut l), "a wrong filter end must fail the gate");
    }

    /// Replay the companion firmware project's exact enable -> range maintenance -> outer clean
    /// -> teardown register sequence and check the model lets every poll
    /// complete. Offsets are from 0x3FFFF000; by-way background bits and the
    /// cache sync read back 0 (instant completion), PA ops are atomic.
    #[test]
    fn enable_maintenance_teardown_sequence_completes() {
        let mut l = L2c::new();
        assert!(gate_supported(&mut l));

        // Enable: RMW aux/tag/data/prefetch, invalidate all by way, sync,
        // clear interrupts, then set and read back the control enable.
        let aux = l.read(&T, 0x104, 4) & !((0x7 << 28) | (0xf << 21) | (1 << 13) | (1 << 12) | (1 << 10) | 1);
        l.write(&T, 0x104, 4, aux);
        let tag = l.read(&T, 0x108, 4) & !0x777;
        l.write(&T, 0x108, 4, tag);
        let data = l.read(&T, 0x10c, 4) & !0x777;
        l.write(&T, 0x10c, 4, data);
        let prefetch = l.read(&T, 0xf60, 4) & !((0x7 << 28) | (1 << 27) | (1 << 23) | 0x1f);
        l.write(&T, 0xf60, 4, prefetch);
        l.write(&T, 0x77c, 4, 0xff);
        assert_eq!(l.read(&T, 0x77c, 4) & 0xff, 0, "invalidate-by-way completes");
        l.write(&T, 0x730, 4, 0);
        assert_eq!(l.read(&T, 0x730, 4) & 1, 0, "cache sync completes");
        l.write(&T, 0x214, 4, 0);
        l.write(&T, 0x220, 4, 0x1ff);
        l.write(&T, 0x100, 4, 1);
        assert_eq!(l.read(&T, 0x100, 4) & 1, 1, "control enable reads back set");

        // Range maintenance: clean / clean&invalidate / invalidate by PA per
        // 32-byte line (atomic, no per-op poll), then a sync.
        for line in (0x2000_0000u32..0x2000_0080).step_by(32) {
            l.write(&T, 0x7b0, 4, line);
            l.write(&T, 0x7f0, 4, line);
            l.write(&T, 0x770, 4, line);
        }
        l.write(&T, 0x730, 4, 0);
        assert_eq!(l.read(&T, 0x730, 4) & 1, 0);

        // Outer clean all by way, then sync.
        l.write(&T, 0x7bc, 4, 0xff);
        assert_eq!(l.read(&T, 0x7bc, 4) & 0xff, 0, "clean-by-way completes");
        l.write(&T, 0x730, 4, 0);

        // Teardown: clean&invalidate all by way, sync, clear the enable.
        assert_eq!(l.read(&T, 0x100, 4) & 1, 1, "still enabled before teardown");
        l.write(&T, 0x7fc, 4, 0xff);
        assert_eq!(l.read(&T, 0x7fc, 4) & 0xff, 0, "clean&invalidate-by-way completes");
        l.write(&T, 0x730, 4, 0);
        l.write(&T, 0x100, 4, 0);
        assert_eq!(l.read(&T, 0x100, 4) & 1, 0, "control enable reads back clear");
    }
}
