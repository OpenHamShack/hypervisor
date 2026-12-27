//! Physical memory: who owns which part of the Zero 2 W's 512 MB.
//!
//! The firmware splits the RAM in two at boot (config.txt's gpu_mem): the
//! ARM's part from 0 up, the VideoCore's above it. The VideoCore's part
//! holds its own firmware and heap and the framebuffer zboot asked for;
//! we never write it. Everything below is in the ARM's part, identity-
//! mapped at EL2 on both cores:
//!
//! | Physical | Size | Owner | What |
//! |---|---|---|---|
//! | 0x0000_0000 | 4 KB | firmware | the secondary cores' spin table (0xd8 + 8 x core) |
//! | 0x0007_0000 | 64 KB | zboot | its records for whoever runs next (the framebuffer at 0x70100) |
//! | 0x0008_0000 | <= 16 MiB | hypervisor | the image: code, read-only data, data (link.ld) |
//! | ALIGN(code end, 4 KiB) | <= 16 MiB flash + records | hypervisor | the packed payload, ending before 0x0300_0000 |
//! | 0x0300_0000 | < 80 MiB | hypervisor | .bss: both cores' stacks, EL2 and stage-2 tables, the board's state |
//! | 0x0800_0000 | 10 MB | guest | the radio's RAM (stage 2 maps it at the guest's 0x2000_0000) |
//! | 0x0a00_0000 | 16 MB | guest | the radio's flash, read-only |
//! | 0x0b00_0000 | 16 MB | guest | RAM outside the radio's SoC, if it has some: the IC-9700's CS3 SDRAM ([`GUEST_EXT_RAM`]) |
//! | 0x0c00_0000 | 64 MB | renderer | GPU memory: everything V3D and the HVS read or write ([`GPU`]) |
//! | 0x1000_0000 | 2 x 16 MB | guest | a radio's other flashes, by AUXF id: its board binds each to a device ([`AUX_FLASH`]) |
//! | 0x1200_0000 | 48 MiB | network core | a boot image received on the control port, for zboot's mailbox (the card's picker stages here too: never both at once) ([`BOOT_STAGING`]) |
//! | 0x1600_0000 | 64 MB | guest | the radio's SD card, its blocks in RAM ([`SD_CARD`]) |
//! | 0x1a00_0000 | to the split | - | free |
//!
//! The renderer's GPU memory is ordinary ARM RAM handed to the GPU by bus
//! address (`bus`), not memory from the VideoCore's part: asking the
//! firmware for some (the mailbox's memory allocation tags) would tie the
//! layout to gpu_mem and to the firmware's allocator, while V3D and the
//! HVS read and write any RAM through the 0xC000_0000 alias. It is mapped
//! Normal non-cacheable at EL2 on both cores (`el2_block`), for the reason
//! the sibling kernel gives for its GPU arena (kernel/src/gpu.rs,
//! alloc_arena): the GPU writes tile state, tile lists and frames behind
//! the ARM's caches, and a cacheable alias would let an evicted line - even
//! one only speculatively read, on either core - land on top of them.
//! Core 0 never touches the range, but it shares the map, and a mismatched
//! alias is exactly the kind of bug no test would find.
//!
//! The renderer's own CPU state (its stack, the scene, the statistics it
//! publishes) is ordinary cacheable .bss, so both cores see it coherently.

/// The renderer's GPU memory: [`GPU`]`.start` up, 2 MB aligned so the EL2
/// map can make it non-cacheable block by block.
pub const GPU: core::ops::Range<usize> = 0x0c00_0000..0x1000_0000;

/// The guest's RAM and flash backing, as hv's main.rs places them (its
/// GUEST_RAM_PA and GUEST_FLASH_PA), for the record and for checks.
pub const GUEST_RAM: usize = 0x0800_0000;
pub const GUEST_FLASH: usize = 0x0a00_0000;
/// Backing for the radio's external RAM (`radio::EXT_RAM`: the IC-9700
/// keeps 8 MiB of SDRAM on CS3 at 0x0c000000), its windows packed from
/// here in order, each rounded up to 2 MB. The gap between the guest's
/// flash and the GPU memory is exactly the 16 MB it may use.
pub const GUEST_EXT_RAM: core::ops::Range<usize> = 0x0b00_0000..0x0c00_0000;

/// A radio's flashes other than its boot flash, one slot per AUXF record
/// id (notes/payload.md), 16 MiB each. hv inflates each record into its
/// slot and passes the radio's board the slices; what a slot is, is the
/// radio's business: the IC-705 binds id 0 to the FPGA/IF-DSP flash on
/// RSPI4 (2 MiB, never in the guest's address space), the IC-9700 its
/// IC331 behind SPIBSC1 (9 MB, which the guest sees as an XIP window).
/// Above the GPU memory, where nothing else lives: the audio rings, the
/// network's buffers and the renderer's CPU state are all in .bss, below
/// 0x0800_0000.
pub const AUX_SLOTS: usize = 2;
pub const AUX_SLOT_SIZE: usize = 16 << 20;
pub const AUX_FLASH: [core::ops::Range<usize>; AUX_SLOTS] =
    [0x1000_0000..0x1100_0000, 0x1100_0000..0x1200_0000];

/// Where the control port (bcm2710-net ctl.rs) puts a boot image before
/// the reset: cardstore's `handoff::STAGING`, which the picker uses too.
/// 48 MiB holds the whole image below its NOLOAD region, with margin.
pub const BOOT_STAGING: core::ops::Range<usize> = 0x1200_0000..0x1500_0000;

/// The radio's SD card: a RAM disk written from the build host over the control
/// port and inserted into the guest's SDHI. 64 MiB: enough for a FAT32
/// card holding a 15.6 MB IC-9700 update file and the folders the radio
/// makes, and it fits below the lowest VideoCore split. A RAM card, not
/// board 1's own SD card, so a try never writes the card the board boots
/// from.
pub const SD_CARD: core::ops::Range<usize> = 0x1600_0000..0x1a00_0000;

/// Everything this table gives an owner, for the overlap check: the
/// firmware's and zboot's pages, the image and payload, .bss up to the
/// guest, the guest's RAM and flash, the GPU memory and the second flash.
pub const REGIONS: [(&str, core::ops::Range<usize>); 12] = [
    ("spin table", 0..0x1000),
    ("zboot records", 0x0007_0000..0x0008_0000),
    ("image and payload", 0x0008_0000..0x0300_0000),
    (".bss and stacks", 0x0300_0000..GUEST_RAM),
    ("guest RAM", GUEST_RAM..GUEST_RAM + (10 << 20)),
    ("guest flash", GUEST_FLASH..GUEST_FLASH + (16 << 20)),
    ("guest external RAM", GUEST_EXT_RAM),
    ("GPU", GPU),
    ("aux flash 0", 0x1000_0000..0x1100_0000),
    ("aux flash 1", 0x1100_0000..0x1200_0000),
    ("boot staging", BOOT_STAGING),
    ("SD card", SD_CARD),
];

/// The lowest VideoCore split seen on the boards (gpu_mem leaves the ARM
/// 0x1b00_0000 on board 1); every region must end below it.
pub const ARM_END_MIN: usize = 0x1b00_0000;

/// The GPU's view of ARM RAM: the alias that bypasses the VideoCore's L2,
/// which is what an ARM-side writer that does not maintain that cache
/// needs (the sibling kernel's board/src/mbox.rs). V3D's binner also needs its
/// three memories inside one 256 MB window of these addresses; [`GPU`] is,
/// at 0xCC00_0000..0xD000_0000.
pub const fn bus(pa: usize) -> u32 {
    pa as u32 | 0xc000_0000
}

/// MAIR_EL2: attribute 0 Normal write-back, 1 Device-nGnRnE (as hv's
/// main.rs has always had them), 2 Normal non-cacheable for [`GPU`].
pub const MAIR_EL2: u64 = 0x0044_00ff;

/// The gigabytes of EL2's 4 GB map that get a level-2 table of 2 MB
/// blocks ([`el2_block`]): only the first, RAM and the peripherals.
pub const EL2_TABLE_GIGS: [usize; 1] = [0];

/// The level-1 descriptor for a gigabyte with no table: the second is the
/// BCM2836 local block, one device block; the rest unmapped.
pub const fn el2_l1(gig: usize) -> u64 {
    const AF: u64 = 1 << 10;
    const XN: u64 = 1 << 54;
    if gig == 1 { 0x4000_0000 | XN | AF | (1 << 2) | 1 } else { 0 }
}

/// TCR_EL2.PS: the Zero's EL2 names nothing above 4 GB (the Pi 4's
/// PCIe window is the reason bcm2711's is wider).
pub const EL2_PS: u64 = 0;

/// The EL2 identity map's level-2 block descriptor for the 2 MB at `pa`:
/// device memory from the peripherals up, non-cacheable for the
/// renderer's GPU memory, write-back inner-shareable RAM otherwise.
pub const fn el2_block(pa: u64) -> u64 {
    const AF: u64 = 1 << 10;
    const XN: u64 = 1 << 54;
    const INNER_SHAREABLE: u64 = 3 << 8;
    if pa >= crate::PERIPH as u64 {
        pa | XN | AF | (1 << 2) | 1
    } else if pa >= GPU.start as u64 && pa < GPU.end as u64 {
        pa | XN | AF | INNER_SHAREABLE | (2 << 2) | 1
    } else {
        pa | AF | INNER_SHAREABLE | 1
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_gpu_memory_is_whole_blocks_inside_one_256mb_bus_window() {
        assert_eq!(GPU.start % (2 << 20), 0);
        assert_eq!(GPU.end % (2 << 20), 0);
        assert_eq!(bus(GPU.start) >> 28, bus(GPU.end - 1) >> 28);
    }

    #[test]
    #[allow(clippy::assertions_on_constants)] // Layout invariants, pinned in a test so a failure names the test.
    fn the_gpu_memory_does_not_overlap_the_guests() {
        assert!(GUEST_FLASH + (16 << 20) <= GPU.start);
        assert!(GUEST_RAM + (10 << 20) <= GUEST_FLASH);
        assert!(GUEST_EXT_RAM.start >= GUEST_FLASH + (16 << 20) && GUEST_EXT_RAM.end <= GPU.start);
        assert_eq!(GUEST_EXT_RAM.start % (2 << 20), 0);
    }

    #[test]
    fn no_two_regions_overlap_and_all_fit_below_the_split() {
        for (i, (a, ra)) in REGIONS.iter().enumerate() {
            assert!(ra.start < ra.end && ra.end <= ARM_END_MIN, "{a}");
            for (b, rb) in &REGIONS[i + 1..] {
                assert!(ra.end <= rb.start || rb.end <= ra.start, "{a} overlaps {b}");
            }
        }
        // The aux flashes are ordinary cacheable RAM at EL2, like the
        // guest's, whole 2 MB blocks so a radio may map one at stage 2.
        for r in &AUX_FLASH {
            assert_eq!(r.end - r.start, AUX_SLOT_SIZE);
            assert_eq!(r.start % (2 << 20), 0);
            assert_eq!((el2_block(r.start as u64) >> 2) & 7, 0);
            assert!(REGIONS.iter().any(|(_, g)| g == r), "listed in REGIONS");
        }
    }

    #[test]
    fn blocks_take_the_attribute_of_their_region() {
        let attr = |pa: u64| (el2_block(pa) >> 2) & 7;
        assert_eq!(attr(0), 0);
        assert_eq!(attr(GUEST_RAM as u64), 0);
        assert_eq!(attr(GPU.start as u64), 2);
        assert_eq!(attr(GPU.end as u64 - (2 << 20)), 2);
        assert_eq!(attr(GPU.end as u64), 0);
        assert_eq!(attr(crate::PERIPH as u64), 1);
        // The ordinary RAM blocks are exactly what main.rs wrote before
        // this module existed.
        assert_eq!(el2_block(0x0020_0000), 0x0020_0000 | (1 << 10) | (3 << 8) | 1);
        assert_eq!(el2_block(0x3f00_0000), 0x3f00_0000 | (1 << 54) | (1 << 10) | (1 << 2) | 1);
    }
}
