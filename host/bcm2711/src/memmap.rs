//! Physical memory: who owns which part of the Pi 400's 4 GB.
//!
//! **Conservative on purpose.** The Pi 400 has eight times the Zero's RAM,
//! but everything we own stays in the first gigabyte, in the Zero's own
//! layout, address for address:
//!
//! - The VideoCore reaches ARM RAM only through its legacy bus alias,
//!   0xC000_0000 up, which on the BCM2711 covers the first gigabyte and no
//!   more (datasheet 1.2.4): the mailbox buffer, a framebuffer and anything
//!   the firmware or a legacy DMA engine touches must be below 1 GB.
//! - hv places the guest by fixed constants (GUEST_RAM_PA, GUEST_FLASH_PA)
//!   that the Zero's map defines; keeping them makes the Pi 400 a host
//!   change and nothing else, and every check in this file the Zero's.
//! - Nothing needs more yet: the guest's whole footprint is under 80 MB.
//!
//! What lies above is listed, not used: the rest of the first gigabyte up
//! to the VideoCore's split (948 MB on this card), and the RAM above 1 GB,
//! which no legacy bus master can see. Neither is mapped at EL2.
//!
//! | Physical | Size | Owner | What |
//! |---|---|---|---|
//! | 0x0000_0000 | 4 KB | firmware | the Arm stub's spin table for cores 1-3 (0xd8 + 8 x core) |
//! | 0x0007_0000 | 64 KB | zboot | its hand-off record (0x70020) and the netboot mailbox (0x71000) |
//! | 0x0008_0000 | <= 16 MiB | hypervisor | the image: code, read-only data, data (hv/link.ld) |
//! | ALIGN(code end, 4 KiB) | <= 16 MiB flash + records | hypervisor | the packed payload, ending before 0x0300_0000 |
//! | 0x0300_0000 | < 80 MiB | hypervisor | .bss: stacks, EL2 and stage-2 tables, the board's state |
//! | 0x0400_0000 | - | (zboot) | where zboot runs while it loads us; dead once it jumps, and .bss stays below it today |
//! | 0x0800_0000 | 10 MB | guest | the radio's RAM (zboot's staged card program sat here: dead too) |
//! | 0x0a00_0000 | 16 MB | guest | the radio's flash, read-only |
//! | 0x0b00_0000 | 16 MB | guest | RAM outside the radio's SoC (the IC-9700's CS3 SDRAM) |
//! | 0x0c00_0000 | 64 MB | - | free (the Zero's GPU arena; too small for V3D 4.2's 128 MB) |
//! | 0x1000_0000 | 2 x 16 MB | guest | a radio's other flashes ([`AUX_FLASH`]) |
//! | 0x1200_0000 | 128 MB | renderer | GPU memory ([`GPU`]) for the V3D 4.2 renderer |
//! | 0x3000_0000 | 48 MiB | network core | a boot image received on the control port, for zboot's mailbox ([`BOOT_STAGING`]) |
//! | 0x1b00_0000 | 64 MB | guest | the radio's SD card, its blocks in RAM ([`SD_CARD`]) |
//! | 0x1f00_0000 | 16 MB | network core | a radio's saved flash for its start ([`FLASH_STAGING`]) |
//! | 0x2000_0000 | 64 MB | network core | an image for the Pi's own card, as it arrives ([`INSTALL_STAGING`]) |
//! | 0x2400_0000 | 192 MB | network core | the heap of an install to the Pi's own card ([`INSTALL_HEAP`]) |
//! | 0x3300_0000 | to the split | - | free |
//! | 0x4000_0000 | 3 GB less the peripherals | - | RAM no legacy master reaches: unmapped |
//! | 0xfc00_0000 | 64 MB | peripherals | PCIe and GENET, the legacy window at 0xfe00_0000, the ARM-local block and the GIC-400 at 0xff80_0000 |
//!
//! **The GPU arena and V3D 4.2.** The Zero's renderer hands V3D 3.x bus
//! addresses (bcm2710's `bus`, the 0xC000_0000 alias). The sibling kernel found the
//! Pi 400's V3D 4.2 is different: with its MMU off it addresses memory by
//! ARM physical address, and a job pointed at the 0xC000_0000 alias hung
//! (docs/pi400.md, section 7). So here [`bus`] - the name the renderer
//! calls on both hosts - is the identity, and the firmware's alias is
//! [`vc_bus`], used by the mailbox alone. 128 MB, the size the V3D 4.2
//! port (gfx42) asked for, contiguous and below 1 GB. The arena is mapped Normal non-cacheable at EL2
//! for the Zero's reason (bcm2710::memmap): the GPU writes behind the
//! ARM's caches, and a cacheable alias could land an evicted line on top.

/// The renderer's GPU memory, 2 MB aligned so the EL2 map can make it
/// non-cacheable block by block.
pub const GPU: core::ops::Range<usize> = 0x1200_0000..0x1a00_0000;

/// The guest's RAM and flash backing, as hv's main.rs places them.
pub const GUEST_RAM: usize = 0x0800_0000;

pub const GUEST_FLASH: usize = 0x0a00_0000;
/// Backing for the radio's external RAM (`radio::EXT_RAM`).
pub const GUEST_EXT_RAM: core::ops::Range<usize> = 0x0b00_0000..0x0c00_0000;

/// A radio's flashes other than its boot flash, one slot per AUXF record
/// id (notes/payload.md), 16 MiB each, as on the Zero.
pub const AUX_SLOTS: usize = 2;
pub const AUX_SLOT_SIZE: usize = 16 << 20;

pub const AUX_FLASH: [core::ops::Range<usize>; AUX_SLOTS] =
    [0x1000_0000..0x1100_0000, 0x1100_0000..0x1200_0000];

/// Where the control port (bcm2710-net ctl.rs, tcp 7305) puts a boot
/// image before the reset into zboot's mailbox. Not the Zero's
/// 0x1200_0000 (cardstore's `handoff::STAGING`): that is inside this
/// host's GPU arena, which the renderer is still using while an image
/// arrives. Above the install heap instead, still inside
/// zboot's 0x0500_0000..0x3f00_0000 window. zboot copies it to 0x80000,
/// with 48 MiB available for the code, payload and records.
pub const BOOT_STAGING: core::ops::Range<usize> = 0x3000_0000..0x3300_0000;

/// The radio's SD card as a RAM disk (hv's fwup.rs; the Zero's
/// `SD_CARD`, 64 MiB), moved above the GPU arena for the same reason.
pub const SD_CARD: core::ops::Range<usize> = 0x1b00_0000..0x1f00_0000;

/// A radio's saved flash (the card's `radios/NAME.flash`, host/net
/// radios.rs), decoded here by the picker's core 3 beside the image it
/// stages, kept across the reset like BOOT_STAGING, and copied over the
/// image's own flash by the radio's hv at start (its `FLSA` record). 16
/// MiB, the largest part; and while a radio runs, where core 3 snapshots
/// the flash to save it. Nothing used it before: it was the free
/// 16 MB above the SD card.
pub const FLASH_STAGING: core::ops::Range<usize> = 0x1f00_0000..0x2000_0000;

/// Where the control port (`install`, host/net cardinstall.rs) receives
/// an image for the Pi's own card, and where `card get` stages a file it
/// sends back. Separate from BOOT_STAGING so card transfers and a pending
/// radio boot cannot overwrite each other. 64 MiB, enough for zboot's
/// maximum 63.5 MiB program.
pub const INSTALL_STAGING: core::ops::Range<usize> = 0x2000_0000..0x2400_0000;

/// The heap the network core's install to the Pi's own card works in
/// (host/net arena.rs): zboot's slot code and the FAT code under it hold
/// whole files in memory - the new frame, the program it replaces as it
/// is copied to `.old`, and each read back - so an install of the longest
/// program needs about four times its length: 192 MB is three times the
/// longest and room for any card the Pi has today (zboot's own heap is
/// 256 MB for the same code). Above everything else, so the lowest split
/// hv accepts ([`ARM_END_MIN`]) rose to its end.
pub const INSTALL_HEAP: core::ops::Range<usize> = 0x2400_0000..0x3000_0000;

/// Everything this table gives an owner, for the overlap check.
pub const REGIONS: [(&str, core::ops::Range<usize>); 15] = [
    ("spin table", 0..0x1000),
    ("zboot records", 0x0007_0000..0x0008_0000),
    ("image and payload", 0x0008_0000..0x0300_0000),
    (".bss and stacks", 0x0300_0000..GUEST_RAM),
    ("guest RAM", GUEST_RAM..GUEST_RAM + (10 << 20)),
    ("guest flash", GUEST_FLASH..GUEST_FLASH + (16 << 20)),
    ("guest external RAM", GUEST_EXT_RAM),
    ("aux flash 0", 0x1000_0000..0x1100_0000),
    ("aux flash 1", 0x1100_0000..0x1200_0000),
    ("GPU", GPU),
    ("boot staging", BOOT_STAGING),
    ("SD card", SD_CARD),
    ("flash staging", FLASH_STAGING),
    ("install staging", INSTALL_STAGING),
    ("install heap", INSTALL_HEAP),
];

/// The lowest VideoCore split we accept. The Pi 400's card gives the ARM
/// 948 MB (0x3b40_0000, the sibling kernel's `ARM memory 948 MB at 0x0`); this is
/// lower so that a card with a larger gpu_mem still runs, and hv checks
/// the firmware's own answer (mbox::arm_memory) against [`REGIONS`] at
/// boot rather than trusting either number. 816 MiB since v2 boot staging;
/// gpu_mem must leave at least that much ARM RAM.
pub const ARM_END_MIN: usize = 0x3300_0000;

/// The first gigabyte: all of RAM a legacy bus master can address.
pub const BUS_WINDOW: usize = 0x4000_0000;

/// The VideoCore firmware's (mailbox, legacy DMA) view of ARM RAM at
/// `pa`: the alias that bypasses its L2, as on the Zero. None above the
/// first gigabyte, where the alias does not reach and the Zero's
/// arithmetic would silently fold the address onto someone else's memory.
pub const fn vc_bus(pa: usize) -> Option<u32> {
    if pa < BUS_WINDOW { Some(pa as u32 | 0xc000_0000) } else { None }
}

/// The GPU's (V3D 4.2's, and the HVS's) view of ARM RAM at `pa`: the
/// physical address itself (module docs). Only meaningful below 4 GB, and
/// everything of ours is below 1 GB.
pub const fn bus(pa: usize) -> u32 {
    pa as u32
}

/// MAIR_EL2: the Zero's: 0 Normal write-back, 1 Device-nGnRnE, 2 Normal
/// non-cacheable for [`GPU`].
pub const MAIR_EL2: u64 = 0x0044_00ff;

/// The gigabytes of the 4 GB EL2 address space that get a level-2 table
/// (2 MB blocks): RAM in the first, the peripherals in the last. The
/// others are left unmapped ([`el2_l1`]).
pub const EL2_TABLE_GIGS: [usize; 2] = [0, 3];

/// The level-1 descriptor for a gigabyte with no table. The second
/// gigabyte (0x4000_0000, RAM no legacy master reaches, unused) is where
/// EL2 sees the PCIe outbound window, as one Device block: the window is
/// at 0x6_0000_0000 in the BCM2711's 35-bit map (datasheet 1.2.1), out
/// of reach of EL2's 32-bit addresses, and the VL805's registers - the
/// Pi 4's USB - are its first page (host/xhci pcie.rs). Nothing else
/// here: the ARM-local block is inside the last gigabyte's table. (The
/// physical side needs [`EL2_PS`].)
pub const fn el2_l1(gig: usize) -> u64 {
    const AF: u64 = 1 << 10;
    const XN: u64 = 1 << 54;
    if gig == 1                                { PCIE_WINDOW_PA | XN | AF | (1 << 2) | 1 } else { 0 }
}

/// Where EL2 sees the PCIe outbound window, and where it is.
pub const PCIE_WINDOW_VA: usize = 0x4000_0000;
pub const PCIE_WINDOW_PA: u64 = 0x6_0000_0000;

/// TCR_EL2.PS: 36-bit physical addresses for the PCIe window (the A72 has 40).
pub const EL2_PS: u64 = 1 << 16;

/// The EL2 identity map's level-2 descriptor for the 2 MB at `pa`, in a
/// gigabyte of [`EL2_TABLE_GIGS`]: Device for the peripherals, Normal
/// non-cacheable for the GPU arena, Normal write-back for the ARM's part
/// of the first gigabyte, and invalid (0) for everything else - the RAM
/// between the first gigabyte and the peripherals is not ours.
pub const fn el2_block(pa: u64) -> u64 {
    const AF: u64 = 1 << 10;
    const XN: u64 = 1 << 54;
    const INNER_SHAREABLE: u64 = 3 << 8;
    if pa >= crate::MAIN_PERIPH as u64 && pa < 1 << 32 {
        pa | XN | AF | (1 << 2) | 1
    } else if pa >= GPU.start as u64 && pa < GPU.end as u64 {
        pa | XN | AF | INNER_SHAREABLE | (2 << 2) | 1
    } else if pa < BUS_WINDOW as u64 {
        pa | AF | INNER_SHAREABLE | 1
    } else {
        0
    }
}

/// Where hv's regions end, against the firmware's split: whether they fit.
pub fn fits_below(arm_end: usize) -> bool {
    REGIONS.iter().all(|(_, r)| r.end <= arm_end)
}

// Removed slot-only code; this gap preserves standalone panic locations.






















































































































































































































#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn no_two_regions_overlap_and_all_fit_below_the_split() {
        for (i, (a, ra)) in REGIONS.iter().enumerate() {
            assert!(ra.start < ra.end && ra.end <= ARM_END_MIN, "{a}");
            for (b, rb) in &REGIONS[i + 1..] {
                assert!(ra.end <= rb.start || rb.end <= ra.start, "{a} overlaps {b}");
            }
        }
        assert!(fits_below(0x3b40_0000));
        assert!(!fits_below(0x1100_0000));
    }

    #[test]
    fn everything_the_videocore_touches_has_a_bus_address() {
        for (name, r) in &REGIONS {
            assert!(vc_bus(r.end - 1).is_some(), "{name}");
        }
        assert_eq!(vc_bus(0x0100_0000), Some(0xc100_0000));
        assert_eq!(vc_bus(BUS_WINDOW), None, "the alias stops at 1 GB");
    }

    #[test]
    #[allow(clippy::assertions_on_constants)] // Layout invariants, pinned in a test so a failure names the test.
    fn the_gpu_arena_is_128_mb_of_whole_blocks_below_1_gb_addressed_physically() {
        assert_eq!(GPU.end - GPU.start, 128 << 20);
        assert_eq!(GPU.start % (2 << 20), 0);
        assert!(GPU.end <= BUS_WINDOW);
        assert_eq!(bus(GPU.start), GPU.start as u32);
        // V3D's hub and core, its bridge, and the HVS are device memory.
        for a in [0xfec0_0000u64, 0xfec1_1000, 0xfe40_0000] {
            assert_eq!((el2_block(a & !0x1f_ffff) >> 2) & 7, 1, "{a:#x}");
        }
    }

    #[test]
    #[allow(clippy::assertions_on_constants)] // Layout invariants, pinned in a test so a failure names the test.
    fn the_guest_sits_where_the_zeros_does() {
        // hv's GUEST_RAM_PA and GUEST_FLASH_PA are one pair of constants
        // for both hosts.
        assert_eq!(GUEST_RAM, 0x0800_0000);
        assert_eq!(GUEST_FLASH, 0x0a00_0000);
        assert!(GUEST_EXT_RAM.start >= GUEST_FLASH + (16 << 20) && GUEST_EXT_RAM.end <= GPU.start);
        for r in &AUX_FLASH {
            assert_eq!(r.end - r.start, AUX_SLOT_SIZE);
            assert_eq!(r.start % (2 << 20), 0);
            assert_eq!((el2_block(r.start as u64) >> 2) & 7, 0);
        }
    }

    #[test]
    #[allow(clippy::assertions_on_constants)] // Layout invariants, pinned in a test so a failure names the test.
    fn blocks_take_the_attribute_of_their_region() {
        let attr = |pa: u64| (el2_block(pa) >> 2) & 7;
        assert_eq!(attr(0), 0);
        assert_eq!(attr(GUEST_RAM as u64), 0);
        assert_eq!(attr(GPU.start as u64), 2);
        assert_eq!(attr(GPU.end as u64), 0);
        assert_eq!(attr(crate::PERIPH as u64), 1);
        assert_eq!(attr(0xff80_0000), 1, "the local block and the GIC");
        assert_eq!(el2_block(0x4000_0000), 0, "above 1 GB: not mapped");
        assert_eq!(el2_block(0xfa00_0000), 0);
        // The PCIe window, a gigabyte of Device at the second level-1
        // entry, its output address the window's own.
        let d = el2_l1(PCIE_WINDOW_VA >> 30);
        assert_eq!((d & 3, (d >> 2) & 7, d & 0xf_ffff_c000_0000), (1, 1, PCIE_WINDOW_PA));
        assert!(PCIE_WINDOW_PA < 1 << (32 + 4 * (EL2_PS >> 16)), "inside the physical size TCR_EL2.PS gives");
        assert!(!EL2_TABLE_GIGS.contains(&(PCIE_WINDOW_VA >> 30)));
        // Every gigabyte with valid blocks has a table.
        for gig in 0..4u64 {
            let any = (0..512).any(|i| el2_block(gig << 30 | i << 21) != 0);
            assert_eq!(any, EL2_TABLE_GIGS.contains(&(gig as usize)), "gigabyte {gig}");
        }
    }

    #[test]
    fn the_gic_and_the_uart_are_in_the_device_range() {
        for a in [crate::gic::GICD, crate::gic::GICC, crate::gic::GICH, crate::gic::GICV, crate::PERIPH + 0x20_1000] {
            assert_eq!((el2_block(a as u64 & !0x1f_ffff) >> 2) & 7, 1, "{a:#x}");
        }
    }
}
