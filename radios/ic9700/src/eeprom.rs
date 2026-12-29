//! The IC-9700's settings EEPROMs: two GT24C1024 (128 KiB each, IC191 and
//! IC192) on RIIC0, which answer as four 64 KiB halves at 0x50-0x53 (each
//! part's A16 is a device-address bit). The bytes never enter git.
//!
//! The firmware writes through RIIC0 and reads at boot by bit-banging
//! RIIC0's own pins (the board joins both paths to the same four parts:
//! parts::bitbang_i2c). Its logical settings address L is spread over the
//! two parts in 64-byte blocks (bring-up.md, gate 22):
//!
//! ```text
//! phys = ((L >> 6) & 1) << 17 | (L >> 7) << 6 | (L & 0x3f)
//! device = 0x50 | phys >> 16,  word address = phys & 0xffff
//! ```
//!
//! so the image this takes is the four halves in device order, 0x50 first
//! (icom-emu's seed0..3.bin, concatenated): 256 KiB. The settings signature
//! is logical 0x3fcc0 (half 3, 0xfe40) and the "was on" flag logical
//! 0x3fb40 bit 7 (half 3, 0xfd80): with it set the radio powers itself up,
//! as after a firmware update's reset, with no POWER press.
//!
//! Blank is 0x00, as icom-emu's empty EEPROM images are (QEMU's reads of an
//! unset drive): the reference boots were made that way, and a 0xff part
//! would read as "was on". A blank EEPROM boots factory defaults (Japanese
//! menus) and waits in standby for a POWER press.
//!
//! **Saved on board 1's card** (hv's `card` feature, notes/card.md) as a
//! run-length form, not the raw 256 KiB: the card store keeps at most 64 KiB
//! a save, and these parts are mostly erased (the English seed is 242,548
//! bytes of 0xff of 262,144, about 13 KiB as runs). `contents` gives that
//! form, `eeproms` takes either it or a raw image, so a save the picker
//! hands back boots as the image did (the seed's form is 21,890 bytes). A
//! form that would not fit (runs over 64 KiB, a part far fuller than any
//! seed) is not made, and the last one that fitted stays: never one cut
//! short.

use hv_core::i2c::{I2cPair, I2cTarget};
use parts::eeprom24::Eeprom24;

pub const RIIC_CHANNEL: usize = 0;
pub const HALF: usize = 64 * 1024;
/// GT24C1024 write page.
pub const PAGE: usize = 256;
pub const BLANK: u8 = 0x00;

pub type Half = Eeprom24<HALF>;
type Bus = I2cPair<I2cPair<Half, Half>, I2cPair<Half, Half>>;

/// The run-length form's magic, then its length (u32) and pairs of (count
/// 1..=255, byte) covering all 256 KiB.
const RLE_MAGIC: &[u8; 8] = b"IC97RLE1";
/// What a card save holds (cardstore's SAVE_MAX).
pub const SAVE_MAX: usize = 64 * 1024;

/// The four halves on one bus, and their contents in the save form, kept
/// current when they change (`take_dirty`).
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Eeproms {
    bus: Bus,
    save: [u8; SAVE_MAX],
    save_len: usize,
}

/// Where "the radio was on" is: (half, offset, bit).
pub const WAS_ON: (usize, usize, u8) = (3, 0xfd80, 0x80);

fn half(dev: u8, image: &[u8]) -> Half {
    let mut e = Half::new(dev, PAGE, BLANK);
    let k = (dev - 0x50) as usize * HALF;
    if image.len() > k {
        e.load(&image[k..image.len().min(k + HALF)]);
    }
    e
}

/// The four halves from `image`: the raw halves (up to 256 KiB; what it
/// does not cover is blank), or a card save's run-length form.
pub fn eeproms(image: &[u8]) -> Eeproms {
    let mut e = Eeproms {
        bus: I2cPair::new(I2cPair::new(half(0x50, &[]), half(0x51, &[])), I2cPair::new(half(0x52, &[]), half(0x53, &[]))),
        save: [0; SAVE_MAX],
        save_len: 0,
    };
    if !e.load_save(image) {
        for dev in 0x50..=0x53u8 {
            let k = (dev - 0x50) as usize * HALF;
            if image.len() > k {
                half_at(&mut e, dev).load(&image[k..image.len().min(k + HALF)]);
            }
        }
    }
    e.encode();
    e
}

impl Eeproms {
    /// A save's run-length form into the halves; false if `b` is not one
    /// (or is damaged, when nothing is loaded).
    fn load_save(&mut self, b: &[u8]) -> bool {
        if b.len() < 12 || &b[..8] != RLE_MAGIC {
            return false;
        }
        let n = u32::from_le_bytes(b[8..12].try_into().unwrap()) as usize;
        if n > b.len() || !n.is_multiple_of(2) || n < 12 {
            return false;
        }
        let pairs = &b[12..n];
        if pairs.chunks(2).map(|p| p[0] as usize).sum::<usize>() != 4 * HALF {
            return false;
        }
        // Half by half through one buffer: the runs cross half boundaries.
        let mut buf = [0u8; HALF];
        let (mut at, mut h) = (0usize, 0u8);
        for p in pairs.chunks(2) {
            for _ in 0..p[0] {
                buf[at] = p[1];
                at += 1;
                if at == HALF {
                    half_at(self, 0x50 + h).load(&buf);
                    h += 1;
                    at = 0;
                }
            }
        }
        true
    }

    /// The save form of the halves now. One that would not fit leaves the
    /// last one that did: an older save is better than none, and hv's card
    /// code saves whatever `contents` holds.
    fn encode(&mut self) {
        let mut n = 12;
        self.runs(&mut |_, _| n += 2);
        if n > SAVE_MAX {
            return;
        }
        let mut save = core::mem::replace(&mut self.save, [0; SAVE_MAX]);
        let mut k = 12;
        self.runs(&mut |count, b| {
            save[k] = count;
            save[k + 1] = b;
            k += 2;
        });
        save[..8].copy_from_slice(RLE_MAGIC);
        save[8..12].copy_from_slice(&(n as u32).to_le_bytes());
        self.save = save;
        self.save_len = n;
    }

    /// Every run of equal bytes over the four halves in order, at most 255
    /// long.
    fn runs(&mut self, f: &mut dyn FnMut(u8, u8)) {
        let (mut run_b, mut run_n) = (0u8, 0usize);
        for h in 0..4u8 {
            for &b in half_at(self, 0x50 + h).contents().iter() {
                if run_n > 0 && (b != run_b || run_n == 255) {
                    f(run_n as u8, run_b);
                    run_n = 0;
                }
                run_b = b;
                run_n += 1;
            }
        }
        f(run_n as u8, run_b);
    }

    /// The four halves in device order, raw (the form `eeproms` loads),
    /// into `out` (`4 * HALF` bytes). For a host that keeps the EEPROM in a
    /// file of its own rather than on the card.
    pub fn raw(&self, out: &mut [u8]) {
        let halves = [&self.bus.a.a, &self.bus.a.b, &self.bus.b.a, &self.bus.b.b];
        for (dst, half) in out.chunks_mut(HALF).zip(halves) {
            dst.copy_from_slice(half.contents());
        }
    }

    /// Whether the guest wrote anything since the last call; the save form
    /// is brought up to date when it did.
    pub fn take_dirty(&mut self) -> bool {
        let mut any = false;
        for dev in 0x50..=0x53u8 {
            any |= half_at(self, dev).take_dirty();
        }
        if any {
            self.encode();
        }
        any
    }

    /// The save form, for the card: always the whole 64 KiB, zero after the
    /// form's own length (its header says where it ends), because the card
    /// store takes only a save of exactly the size its entry was made with
    /// ("the EEPROM is not the size its store entry says", the first save
    /// tried on board 1).
    pub fn contents(&self) -> &[u8] {
        &self.save[..]
    }
}

impl I2cTarget for Eeproms {
    fn start(&mut self, now_ns: u64, addr: u8, read: bool) -> bool {
        let ack = self.bus.start(now_ns, addr, read);
        #[cfg(feature = "i2c-trace")]
        {
            let mut row = [0; 11];
            row[..8].copy_from_slice(&now_ns.to_le_bytes());
            row[8..].copy_from_slice(&[addr, read as u8, ack as u8]);
            crate::control_trace::emit("eeprom-a", &row);
        }
        ack
    }
    fn write(&mut self, byte: u8) -> bool {
        let ack = self.bus.write(byte);
        #[cfg(feature = "i2c-trace")]
        crate::control_trace::emit("eeprom-w", &[byte, ack as u8]);
        ack
    }
    fn read(&mut self, ack: bool) -> u8 {
        let byte = self.bus.read(ack);
        #[cfg(feature = "i2c-trace")]
        crate::control_trace::emit("eeprom-r", &[byte, ack as u8]);
        byte
    }
    fn stop(&mut self, now_ns: u64) {
        self.bus.stop(now_ns);
        #[cfg(feature = "i2c-trace")]
        crate::control_trace::emit("eeprom-p", &now_ns.to_le_bytes());
    }
}

/// The half answering at `dev`, for reports and tests.
pub fn half_at(e: &mut Eeproms, dev: u8) -> &mut Half {
    match dev {
        0x50 => &mut e.bus.a.a,
        0x51 => &mut e.bus.a.b,
        0x52 => &mut e.bus.b.a,
        _ => &mut e.bus.b.b,
    }
}

/// Logical settings address to (device, word address).
pub fn locate(l: u32) -> (u8, u16) {
    let phys = ((l >> 6) & 1) << 17 | (l >> 7) << 6 | (l & 0x3f);
    (0x50 | (phys >> 16) as u8, phys as u16)
}

/// Whether the image says the radio was on: it then powers up at reset.
pub fn was_on(e: &mut Eeproms) -> bool {
    let (h, off, bit) = WAS_ON;
    half_at(e, 0x50 + h as u8).contents()[off] & bit != 0
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;
    use hv_core::i2c::I2cTarget;
    use std::vec;

    #[test]
    fn the_mapping_puts_the_flags_where_the_notes_say() {
        assert_eq!(locate(0x3fcc0), (0x53, 0xfe40));
        assert_eq!(locate(0x3fb40), (0x53, 0xfd80));
        assert_eq!(locate(0x00040), (0x52, 0x0000));
    }

    /// What a host keeps between runs reads back as the halves the guest
    /// left, guest writes included, in the form `eeproms` loads.
    #[test]
    fn the_raw_halves_round_trip_with_what_the_guest_wrote() {
        let mut image = vec![0xffu8; 4 * HALF];
        image[2 * HALF + 9] = 0x11;
        let mut e = eeproms(&image);
        assert!(e.start(0, 0x53, false));
        assert!(e.write(0x01) && e.write(0x02) && e.write(0x77));
        e.stop(0);
        let mut out = vec![0u8; 4 * HALF];
        e.raw(&mut out);
        image[3 * HALF + 0x0102] = 0x77;
        assert_eq!(out, image);
        let mut again = vec![0u8; 4 * HALF];
        eeproms(&out).raw(&mut again);
        assert_eq!(again, image);
    }

    #[test]
    fn four_halves_on_one_bus() {
        let mut image = vec![0u8; 4 * HALF];
        image[3 * HALF + 0xfd80] = 0xef;
        image[HALF + 7] = 0x5a;
        let mut e = eeproms(&image);
        assert!(was_on(&mut e));
        assert!(e.start(0, 0x51, false));
        assert!(e.write(0x00) && e.write(0x07));
        assert!(e.start(0, 0x51, true));
        assert_eq!(e.read(false), 0x5a);
        e.stop(0);
        assert!(!e.start(0, 0x54, true));
        let mut blank = eeproms(&[]);
        assert!(!was_on(&mut blank));
    }

    /// A card save boots as the image it was taken from, and a write is in
    /// the next save.
    #[test]
    fn the_save_form_round_trips_and_follows_writes() {
        let mut image = vec![0xffu8; 4 * HALF];
        image[3 * HALF + 0xfe40..3 * HALF + 0xfe50].copy_from_slice(b"SX3913 V5.41-E00");
        image[3 * HALF + 0xfd80] = 0xef;
        image[7] = 0x12;
        let mut e = eeproms(&image);
        assert_eq!(e.contents().len(), SAVE_MAX, "the store's size, always");
        assert!(e.save_len < 4096, "{} bytes", e.save_len);
        let mut back = eeproms(e.contents());
        assert!(was_on(&mut back));
        for dev in 0x50..=0x53u8 {
            let k = (dev - 0x50) as usize * HALF;
            assert_eq!(&half_at(&mut back, dev).contents()[..], &image[k..k + HALF], "half {dev:#x}");
        }
        assert!(!e.take_dirty());
        assert!(e.start(0, 0x52, false));
        assert!(e.write(0x10) && e.write(0x00) && e.write(0x5a));
        e.stop(0);
        assert!(e.take_dirty());
        let mut again = eeproms(e.contents());
        assert_eq!(half_at(&mut again, 0x52).contents()[0x1000], 0x5a);
        // A damaged save is not loaded as one (it is then a raw image).
        let mut bad = e.contents().to_vec();
        bad[12] -= 1;
        let mut d = eeproms(&bad);
        assert!(!was_on(&mut d));
    }
}
