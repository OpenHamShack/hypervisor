//! The slot map: where a sibling-kernel Desk slot (notes/desk-radios.md
//! section 2) sits in physical memory, and where each of its parts sits
//! inside it. Both the kernel - which places the slots, loads an image
//! for one, and writes the window's config - and hv - linked for one
//! slot, and checking the config against this same map at entry
//! (notes/deskabi.md "Where LOAD puts things") - compile from this one
//! definition, so a region's offset can never read two ways.
//!
//! Offsets below are from the slot's own base. [`SLOTS_BASE`] and
//! [`base`] are where real hardware places them (gigabyte 2, which
//! the sibling kernel's EL1 map leaves out and its allocator never hands out); a
//! host short of RAM for testing (QEMU's raspi4b, 2 GB) may place slots
//! elsewhere and keep that choice to itself, since nothing past a slot's
//! own base depends on where the slot starts.

use core::ops::Range;

use crate::header::IMAGE_MAX;
use crate::layout::{TRACE_SIZE, WINDOW_SIZE};

/// Real hardware: the slots fill gigabyte 2.
pub const SLOTS_BASE: usize = 0x8000_0000;
/// Each slot's span: 512 MB.
pub const SLOT_SIZE: usize = 0x2000_0000;
/// One radio each.
pub const SLOTS: u32 = 2;

/// Slot `slot`'s base, on real hardware.
pub const fn base(slot: u32) -> usize {
    SLOTS_BASE + slot as usize * SLOT_SIZE
}

/// A region sized for a whole guest flash, RAM or similar part.
pub const REGION_16M: usize = 16 << 20;

/// hv's image, .bss, stacks and tables: at most [`IMAGE_MAX`].
pub const IMAGE: Range<usize> = 0..IMAGE_MAX as usize;
/// Where the EL2 tables sit in the image (hv/link-desk.ld).
pub const TABLES: usize = 0x1000;
/// The shared window ([`WINDOW_SIZE`]).
pub const WINDOW: usize = 0x200_0000;
/// The trace ring ([`TRACE_SIZE`]), outside the window: apps map it
/// read-only.
pub const TRACE: usize = 0x300_0000;
/// The guest's RAM.
pub const GUEST_RAM: usize = 0x700_0000;
/// The guest's boot flash, required (notes/deskabi.md "Where LOAD puts
/// things").
pub const GUEST_FLASH: usize = 0x800_0000;
/// RAM outside the radio's SoC (the IC-9700's CS3 SDRAM).
pub const GUEST_EXT_RAM: usize = 0x900_0000;
/// A radio's other flashes, one slot per AUXF record id
/// (notes/payload.md).
pub const AUX_FLASH: [usize; 2] = [0xa00_0000, 0xb00_0000];
/// The radio's SD card, its blocks in RAM (imageswap's SD_CARD).
pub const SD: usize = 0xc00_0000;
pub const SD_SIZE: usize = 64 << 20;
/// The start of the free area: the EEPROM's conventional place
/// (notes/deskabi.md), and room for whatever comes after it.
pub const FREE: usize = 0x1000_0000;

/// Every part of a slot, in order, for the overlap check.
pub const REGIONS: [(&str, Range<usize>); 10] = [
    ("hv image", IMAGE),
    ("window", WINDOW..WINDOW + WINDOW_SIZE),
    ("trace", TRACE..TRACE + TRACE_SIZE),
    ("guest RAM", GUEST_RAM..GUEST_RAM + REGION_16M),
    ("guest flash", GUEST_FLASH..GUEST_FLASH + REGION_16M),
    ("guest external RAM", GUEST_EXT_RAM..GUEST_EXT_RAM + REGION_16M),
    ("aux flash 0", AUX_FLASH[0]..AUX_FLASH[0] + REGION_16M),
    ("aux flash 1", AUX_FLASH[1]..AUX_FLASH[1] + REGION_16M),
    ("SD card", SD..SD + SD_SIZE),
    ("free", FREE..SLOT_SIZE),
];

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn two_slots_fill_gigabyte_2_and_their_parts_tile_a_slot() {
        assert_eq!(base(0), 0x8000_0000);
        assert_eq!(base(1), 0xa000_0000);
        assert_eq!(base(SLOTS), 0xc000_0000, "the slots end where gigabyte 3 starts");
        let mut end = 0;
        for (name, r) in &REGIONS {
            assert_eq!(r.start, end, "{name} does not start where the last part ended");
            assert!(r.start < r.end && r.start % (2 << 20) == 0, "{name}");
            end = r.end;
        }
        assert_eq!(end, SLOT_SIZE);
    }

    #[test]
    fn the_fixed_offsets_notes_deskabi_names() {
        // "Where LOAD puts things": the offsets a reader of the note sees
        // without the crate, kept honest against the constants above.
        assert_eq!((GUEST_FLASH, FREE, AUX_FLASH, SD, GUEST_RAM, GUEST_EXT_RAM), (0x800_0000, 0x1000_0000, [0xa00_0000, 0xb00_0000], 0xc00_0000, 0x700_0000, 0x900_0000));
    }
}
