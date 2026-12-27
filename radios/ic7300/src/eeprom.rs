//! The IC-7300's settings EEPROM: which part, where, and how its contents
//! arrive. The bytes themselves never enter git.
//!
//! The part is a GT24C128B (16 KiB, two-byte word addresses, 64-byte
//! pages) on RIIC2 at 7-bit address 0x50: the firmware's STI handler
//! (FUN_2001d9bc in v1.42) writes ICDRT = 0xa0 or 0xa1, 0x50 << 1 | R/W
//! (icom-emu machines/ic7300/hw/ic7300.c).
//!
//! Contents. A blank EEPROM boots, but down the wrong branch: without the
//! format signatures at 0x3e80/0x3fc0 and the flag byte at 0x3e00, the
//! cold-boot decision (FUN_2002b29c) takes its power-state/watchdog path
//! and the feature tasks are never created. icom-emu builds a working image with
//! machines/ic7300/tools/build_riic_eeprom_image.py, starting from the
//! firmware's own factory defaults (captured by running an All Reset) and
//! pinning the few values the boot path and the transmitter need (a TX
//! calibration block, "Opening Message" on, "Band Edge Beep" not
//! inhibiting every PTT). Those are Icom's bytes, so the hypervisor takes
//! the finished image at run time: `eeprom()` with that file's contents,
//! packed into the board image from private/ the same way the flash is.
//!
//! Blank is 0x00, not a new part's 0xff, to match icom-emu's empty EEPROM:
//! the firmware reads 0 as valid defaults (region code 0 is USA/Japan) and
//! that is the configuration every QEMU comparison was made against.

use parts::eeprom24::Eeprom24;

/// RIIC channel the EEPROM is on.
pub const RIIC_CHANNEL: u32 = 2;
/// 7-bit I2C address.
pub const I2C_ADDR: u8 = 0x50;
/// GT24C128B: 16 KiB.
pub const SIZE: usize = 16 * 1024;
/// GT24C128B write page.
pub const PAGE: usize = 64;
/// What a blank image reads as (see the module comment).
pub const BLANK: u8 = 0x00;

pub type Eeprom = Eeprom24<SIZE>;

/// The EEPROM with `image` (build_riic_eeprom_image.py's output, or one
/// the radio saved) from offset 0; anything the image does not cover reads
/// blank. With an empty image, a blank part.
pub fn eeprom(image: &[u8]) -> Eeprom {
    let mut e = Eeprom::new(I2C_ADDR, PAGE, BLANK);
    e.load(image);
    e
}

#[cfg(test)]
mod tests {
    use super::*;
    use hv_core::i2c::I2cTarget;

    #[test]
    fn image_reads_back_at_the_firmwares_offsets() {
        // A stand-in image (not Icom's): a marker where the firmware looks
        // for its format signature, read the way its driver does: address
        // 0xa0 with the word address, restart, 0xa1, sixteen bytes.
        let mut image = vec![0u8; 0x3f00];
        image[0x3e80..0x3e90].copy_from_slice(b"NOT-ICOM-BYTES!!");
        let mut e = eeprom(&image);
        assert_eq!(e.contents()[0x3fc0], BLANK, "beyond the image: blank");
        assert!(e.start(0, I2C_ADDR, false));
        assert!(e.write(0x3e) && e.write(0x80));
        assert!(e.start(0, I2C_ADDR, true));
        let got: Vec<u8> = (0..16).map(|i| e.read(i < 15)).collect();
        e.stop(0);
        assert_eq!(got, b"NOT-ICOM-BYTES!!");
        assert!(!e.take_dirty());
    }
}
