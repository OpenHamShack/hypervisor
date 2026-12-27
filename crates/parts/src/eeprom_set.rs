//! Four 64 KiB EEPROM halves answering at 0x50-0x53 on one bus (two
//! GT24C1024s, each part's A16 a device-address bit), with a run-length
//! form of all four for a card store that keeps at most 64 KiB a save.
//!
//! The IC-9700 and the IC-705 carry the same pair of parts, and both need
//! them saved on board 1's card. The save form is the IC-9700's
//! (radios/ic9700/src/eeprom.rs, where the reasoning is): a magic, the
//! form's length, then (count 1..=255, byte) pairs over the 256 KiB. The
//! magic is the radio's own, so one radio's save never loads into another
//! radio's parts, and a form that would not fit leaves the last one that
//! did rather than one cut short.

use crate::eeprom24::Eeprom24;
use hv_core::i2c::I2cTarget;

pub const HALF: usize = 64 * 1024;
pub const BYTES: usize = 4 * HALF;
/// GT24C1024 write page.
pub const PAGE: usize = 256;
/// What a card save holds (cardstore's SAVE_MAX).
pub const SAVE_MAX: usize = 64 * 1024;

pub type Half = Eeprom24<HALF>;

#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct EepromSet {
    pub half: [Half; 4],
    /// The half that acknowledged the last start.
    sel: Option<usize>,
    #[cfg_attr(feature = "snapshot", snapshot(binding))]
    magic: &'static [u8; 8],
    save: [u8; SAVE_MAX],
    save_len: usize,
}

impl EepromSet {
    /// Blank parts reading `blank`, then `image`: a save in this set's form
    /// (`magic`), or the raw halves in device order (what it does not cover
    /// stays blank).
    pub fn new(magic: &'static [u8; 8], blank: u8, image: &[u8]) -> EepromSet {
        let mut e = EepromSet {
            half: core::array::from_fn(|i| Half::new(0x50 + i as u8, PAGE, blank)),
            sel: None,
            magic,
            save: [0; SAVE_MAX],
            save_len: 0,
        };
        if !e.load_save(image) {
            for (i, h) in e.half.iter_mut().enumerate() {
                let k = i * HALF;
                if image.len() > k {
                    h.load(&image[k..image.len().min(k + HALF)]);
                }
            }
        }
        e.encode();
        e
    }

    fn load_save(&mut self, b: &[u8]) -> bool {
        if b.len() < 12 || &b[..8] != self.magic {
            return false;
        }
        let n = u32::from_le_bytes([b[8], b[9], b[10], b[11]]) as usize;
        if n > b.len() || !n.is_multiple_of(2) || n < 12 {
            return false;
        }
        let pairs = &b[12..n];
        if pairs.chunks(2).map(|p| p[0] as usize).sum::<usize>() != BYTES {
            return false;
        }
        // Half by half through one buffer: runs cross half boundaries.
        let mut buf = [0u8; HALF];
        let (mut at, mut h) = (0usize, 0usize);
        for p in pairs.chunks(2) {
            for _ in 0..p[0] {
                buf[at] = p[1];
                at += 1;
                if at == HALF {
                    self.half[h].load(&buf);
                    h += 1;
                    at = 0;
                }
            }
        }
        true
    }

    fn encode(&mut self) {
        let mut n = 12;
        runs(&self.half, &mut |_, _| n += 2);
        if n > SAVE_MAX {
            return;
        }
        // Straight into the save, a field apart from the halves: no 64 KiB
        // copy on the stack.
        let save = &mut self.save;
        save.fill(0);
        let mut k = 12;
        runs(&self.half, &mut |count, b| {
            save[k] = count;
            save[k + 1] = b;
            k += 2;
        });
        save[..8].copy_from_slice(self.magic);
        save[8..12].copy_from_slice(&(n as u32).to_le_bytes());
        self.save_len = n;
    }

    /// Whether the guest wrote anything since the last call; the save form
    /// is brought up to date when it did.
    pub fn take_dirty(&mut self) -> bool {
        let mut any = false;
        for h in self.half.iter_mut() {
            any |= h.take_dirty();
        }
        if any {
            self.encode();
        }
        any
    }

    /// The save form, always the whole 64 KiB (zero after the form's own
    /// length): the card store takes only a save of the size its entry was
    /// made with.
    pub fn contents(&self) -> &[u8] {
        &self.save[..]
    }

    /// The save form's own length.
    pub fn save_len(&self) -> usize {
        self.save_len
    }
}

/// Every run of equal bytes over the four halves in order, at most 255.
fn runs(halves: &[Half; 4], f: &mut dyn FnMut(u8, u8)) {
    let (mut run_b, mut run_n) = (0u8, 0usize);
    for h in halves {
        for &b in h.contents().iter() {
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

impl I2cTarget for EepromSet {
    fn start(&mut self, now_ns: u64, addr: u8, read: bool) -> bool {
        let i = addr.wrapping_sub(0x50) as usize;
        if let Some(s) = self.sel.filter(|&s| s != i) {
            self.half[s].stop(now_ns);
        }
        self.sel = (i < 4 && self.half[i].start(now_ns, addr, read)).then_some(i);
        self.sel.is_some()
    }
    fn write(&mut self, b: u8) -> bool {
        self.sel.is_some_and(|s| self.half[s].write(b))
    }
    fn read(&mut self, ack: bool) -> u8 {
        self.sel.map_or(0xff, |s| self.half[s].read(ack))
    }
    fn stop(&mut self, now_ns: u64) {
        if let Some(s) = self.sel.take() {
            self.half[s].stop(now_ns);
        }
    }
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;
    use std::boxed::Box;
    use std::vec;

    const MAGIC: &[u8; 8] = b"TESTRLE1";

    fn read(e: &mut EepromSet, dev: u8, at: u16) -> u8 {
        assert!(e.start(0, dev, false));
        assert!(e.write((at >> 8) as u8) && e.write(at as u8));
        assert!(e.start(0, dev, true));
        let b = e.read(false);
        e.stop(0);
        b
    }

    #[test]
    fn four_halves_from_a_raw_image() {
        let mut image = vec![0u8; BYTES];
        image[HALF + 7] = 0x5a;
        image[3 * HALF + 0xfd80] = 0xef;
        let mut e = Box::new(EepromSet::new(MAGIC, 0, &image));
        assert_eq!(read(&mut e, 0x51, 7), 0x5a);
        assert_eq!(read(&mut e, 0x53, 0xfd80), 0xef);
        assert!(!e.start(0, 0x54, true), "nobody at 0x54");
    }

    /// A save boots as the parts it was taken from, a write is in the next
    /// save, and another radio's save (another magic) is not taken for one.
    #[test]
    fn the_save_form_round_trips_and_follows_writes() {
        let mut image = vec![0xffu8; BYTES];
        for (i, b) in image[..4096].iter_mut().enumerate() {
            *b = (i * 13) as u8;
        }
        let mut e = Box::new(EepromSet::new(MAGIC, 0, &image));
        assert_eq!(e.contents().len(), SAVE_MAX);
        assert!(!e.take_dirty());
        assert!(e.start(0, 0x52, false));
        for b in [0x12, 0x34, 0xa5] {
            assert!(e.write(b));
        }
        e.stop(0);
        assert!(e.take_dirty());
        let save = e.contents().to_vec();
        let mut back = Box::new(EepromSet::new(MAGIC, 0, &save));
        assert_eq!(read(&mut back, 0x52, 0x1234), 0xa5);
        assert_eq!(read(&mut back, 0x50, 100), (100 * 13) as u8);
        let other = Box::new(EepromSet::new(b"OTHRRLE1", 0, &save));
        assert_eq!(&other.half[0].contents()[..8], MAGIC, "not this radio's save: taken as raw bytes");
    }

    /// Parts too full for a save keep the last save that fitted.
    #[test]
    fn a_form_that_would_not_fit_keeps_the_last() {
        let mut e = Box::new(EepromSet::new(MAGIC, 0, &[]));
        let blank_len = e.save_len();
        let noisy: std::vec::Vec<u8> = (0..HALF).map(|i| (i * 31 + i / 7) as u8).collect();
        e.half[0].load(&noisy);
        e.half[0].take_dirty();
        // A guest write marks it dirty; the form would be ~128 KiB.
        assert!(e.start(0, 0x50, false) && e.write(0) && e.write(0) && e.write(1));
        e.stop(0);
        assert!(e.take_dirty());
        assert_eq!(e.save_len(), blank_len, "the blank parts' save stays");
    }
}
