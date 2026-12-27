//! The store: what icom-hv keeps in its zboot system slot.
//!
//! Why a system slot and not the boot FAT or the host OS's data partition:
//! zboot boots kernels only from the two system slots (the FAT holds the
//! loaders; the data partition is the host OS's littlefs), so the picker
//! has to be in one, and a slot is 64 MiB of plain sectors that nothing
//! else writes while the picker is what zboot starts. The radios live in
//! the rest of the picker's own slot as fixed regions, so the picker reads
//! them with nothing but sector reads, no filesystem, and installing one
//! radio never moves or rewrites another. The host OS keeps the other
//! slot, untouched, as the fallback zboot returns to.
//!
//! ```text
//! sector (from the slot's start)
//!   0                 zboot's slot header: the picker's kernel extent
//!   1 ..= 2048        the picker (hv built with `launcher`), at most 1 MiB
//!   2304, 2305        the directory, two copies (the newer valid one wins)
//!   2560 + 384 i      radio i's saved EEPROM: copy 0, and copy 1 at +192
//!                     (a header sector and up to 64 KiB each)
//!   4096 + 30720 i    radio i's image, as tools/pack_image.py builds it,
//!                     at most 15 MiB (i = 0..4)
//!   126976 ..         free
//!   131071            zboot's signature record sector, kept zero
//! ```
//!
//! A replacement stages into a free radio region, copies the saved EEPROM,
//! then switches the directory. A full store refuses replacement before any
//! write. The radio's name and settings survive a rebuild of the hypervisor;
//! its physical index may change when its image is replaced.

use crate::bootstate::{PROOF_SECTOR, SECTOR, crc};

pub const KERNEL: u64 = 1;
pub const KERNEL_MAX_SECTORS: u64 = 2048;
pub const DIRECTORY: [u64; 2] = [2304, 2305];
pub const SAVE_BASE: u64 = 2560;
pub const SAVE_STRIDE: u64 = 384;
pub const SAVE_COPY: u64 = 192;
/// The largest EEPROM a save holds: a 24C512, more than any of the radios
/// planned has (the IC-7300's is 16 KiB).
pub const SAVE_MAX: usize = 64 * 1024;
pub const IMAGE_BASE: u64 = 4096;
pub const IMAGE_SECTORS: u64 = 30720;
pub const IMAGE_MAX: usize = IMAGE_SECTORS as usize * SECTOR;
/// Radios the store holds: IC-7300, IC-705, IC-9700 and one more.
pub const RADIOS: usize = 4;

const _: () = assert!(IMAGE_BASE + RADIOS as u64 * IMAGE_SECTORS <= PROOF_SECTOR);
const _: () = assert!(SAVE_BASE + RADIOS as u64 * SAVE_STRIDE <= IMAGE_BASE);
const _: () = assert!(SAVE_COPY > (SAVE_MAX / SECTOR) as u64);
const _: () = assert!(KERNEL + KERNEL_MAX_SECTORS <= DIRECTORY[0]);

pub fn image_sector(index: usize) -> u64 {
    IMAGE_BASE + index as u64 * IMAGE_SECTORS
}

pub fn save_sector(index: usize, copy: usize) -> u64 {
    SAVE_BASE + index as u64 * SAVE_STRIDE + copy as u64 * SAVE_COPY
}

const DIR_MAGIC: &[u8; 8] = b"IHVSTOR\x01";
const ENTRY: usize = 96;
const ENTRIES_AT: usize = 24;
pub const NAME: usize = 16;
pub const LABEL: usize = 32;
/// No default chosen yet.
pub const NONE: u8 = 0xff;

/// Fixed-width ASCII, NUL padded: what the directory and the records carry
/// names in.
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct Text<const N: usize>(pub [u8; N]);

impl<const N: usize> Default for Text<N> {
    fn default() -> Self {
        Self([0; N])
    }
}

impl<const N: usize> Text<N> {
    /// None if `s` is too long or not printable ASCII without spaces in a
    /// name (names are what `radio pick NAME` matches).
    pub fn new(s: &str) -> Option<Self> {
        if s.len() > N || !s.bytes().all(|b| (0x20..0x7f).contains(&b)) {
            return None;
        }
        let mut t = [0; N];
        t[..s.len()].copy_from_slice(s.as_bytes());
        Some(Self(t))
    }

    pub fn as_str(&self) -> &str {
        let n = self.0.iter().position(|&b| b == 0).unwrap_or(N);
        core::str::from_utf8(&self.0[..n]).unwrap_or("")
    }
}

impl<const N: usize> core::fmt::Debug for Text<N> {
    fn fmt(&self, f: &mut core::fmt::Formatter) -> core::fmt::Result {
        write!(f, "{:?}", self.as_str())
    }
}

/// A short name is a lower-case identifier: `ic7300`, `ic9700`.
pub fn valid_name(s: &str) -> bool {
    !s.is_empty() && s.len() <= NAME && s.bytes().all(|b| b.is_ascii_lowercase() || b.is_ascii_digit() || b == b'-')
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub struct Entry {
    pub name: Text<NAME>,
    /// What the picker shows: `IC-7300`.
    pub label: Text<LABEL>,
    pub image_len: u32,
    pub image_crc: u32,
    /// The size of the radio's EEPROM, which is what its saves hold.
    pub eeprom_len: u32,
}

impl Entry {
    pub fn present(&self) -> bool {
        self.image_len != 0
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Directory {
    pub sequence: u64,
    /// The radio the picker starts by itself: the last one chosen.
    pub default: u8,
    pub entries: [Entry; RADIOS],
}

impl Directory {
    pub const EMPTY: Self = Self {
        sequence: 0,
        default: NONE,
        entries: [Entry {
            name: Text([0; NAME]),
            label: Text([0; LABEL]),
            image_len: 0,
            image_crc: 0,
            eeprom_len: 0,
        }; RADIOS],
    };

    pub fn encode(&self) -> [u8; SECTOR] {
        let mut b = [0; SECTOR];
        b[..8].copy_from_slice(DIR_MAGIC);
        b[8..16].copy_from_slice(&self.sequence.to_le_bytes());
        b[16] = self.default;
        for (i, e) in self.entries.iter().enumerate() {
            let o = ENTRIES_AT + i * ENTRY;
            b[o..o + NAME].copy_from_slice(&e.name.0);
            b[o + 16..o + 16 + LABEL].copy_from_slice(&e.label.0);
            b[o + 48..o + 52].copy_from_slice(&e.image_len.to_le_bytes());
            b[o + 52..o + 56].copy_from_slice(&e.image_crc.to_le_bytes());
            b[o + 56..o + 60].copy_from_slice(&e.eeprom_len.to_le_bytes());
        }
        let c = crc(&b[..508]);
        b[508..].copy_from_slice(&c.to_le_bytes());
        b
    }

    pub fn decode(b: &[u8]) -> Option<Self> {
        if b.len() != SECTOR || &b[..8] != DIR_MAGIC || crc(&b[..508]) != u32::from_le_bytes(b[508..].try_into().ok()?) {
            return None;
        }
        let mut d = Self::EMPTY;
        d.sequence = u64::from_le_bytes(b[8..16].try_into().ok()?);
        d.default = b[16];
        for (i, e) in d.entries.iter_mut().enumerate() {
            let o = ENTRIES_AT + i * ENTRY;
            let w = |at: usize| u32::from_le_bytes(b[o + at..o + at + 4].try_into().unwrap());
            e.name.0.copy_from_slice(&b[o..o + NAME]);
            e.label.0.copy_from_slice(&b[o + 16..o + 16 + LABEL]);
            e.image_len = w(48);
            e.image_crc = w(52);
            e.eeprom_len = w(56);
            if e.image_len as usize > IMAGE_MAX || e.eeprom_len as usize > SAVE_MAX {
                return None;
            }
        }
        if d.default != NONE && !d.entries.get(d.default as usize).is_some_and(Entry::present) {
            d.default = NONE;
        }
        Some(d)
    }

    pub fn find(&self, name: &str) -> Option<usize> {
        self.entries.iter().position(|e| e.present() && e.name.as_str() == name)
    }

    /// Where a radio called `name` goes: its own index if it is installed,
    /// else the first free one.
    pub fn place(&self, name: &str) -> Option<usize> {
        self.find(name).or_else(|| self.entries.iter().position(|e| !e.present()))
    }

    /// The radio to start by itself: the last chosen, else the first.
    pub fn start_by_default(&self) -> Option<usize> {
        if self.default != NONE {
            return Some(self.default as usize);
        }
        self.entries.iter().position(Entry::present)
    }
}

/// The newer valid directory of the two copies, and which copy it is.
pub fn select_directory(a: &[u8], b: &[u8]) -> Option<(usize, Directory)> {
    match (Directory::decode(a), Directory::decode(b)) {
        (Some(a), Some(b)) if b.sequence > a.sequence => Some((1, b)),
        (Some(a), _) => Some((0, a)),
        (None, Some(b)) => Some((1, b)),
        _ => None,
    }
}

const SAVE_MAGIC: &[u8; 8] = b"IHVSAVE\x01";

/// The header sector in front of a saved EEPROM.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Save {
    pub sequence: u64,
    pub len: u32,
    pub crc: u32,
    /// Whose EEPROM: a save is only ever loaded into the radio it came from.
    pub name: Text<NAME>,
}

impl Save {
    pub fn encode(&self) -> [u8; SECTOR] {
        let mut b = [0; SECTOR];
        b[..8].copy_from_slice(SAVE_MAGIC);
        b[8..16].copy_from_slice(&self.sequence.to_le_bytes());
        b[16..20].copy_from_slice(&self.len.to_le_bytes());
        b[20..24].copy_from_slice(&self.crc.to_le_bytes());
        b[24..24 + NAME].copy_from_slice(&self.name.0);
        let c = crc(&b[..508]);
        b[508..].copy_from_slice(&c.to_le_bytes());
        b
    }

    pub fn decode(b: &[u8]) -> Option<Self> {
        if b.len() != SECTOR || &b[..8] != SAVE_MAGIC || crc(&b[..508]) != u32::from_le_bytes(b[508..].try_into().ok()?) {
            return None;
        }
        let mut name = Text([0; NAME]);
        name.0.copy_from_slice(&b[24..24 + NAME]);
        let s = Self {
            sequence: u64::from_le_bytes(b[8..16].try_into().ok()?),
            len: u32::from_le_bytes(b[16..20].try_into().ok()?),
            crc: u32::from_le_bytes(b[20..24].try_into().ok()?),
            name,
        };
        (s.len as usize <= SAVE_MAX && s.len > 0).then_some(s)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn entry(name: &str) -> Entry {
        Entry {
            name: Text::new(name).unwrap(),
            label: Text::new("IC-7300").unwrap(),
            image_len: 3_484_704,
            image_crc: 0x1234_5678,
            eeprom_len: 16384,
        }
    }

    #[test]
    fn directory_round_trips() {
        let mut d = Directory::EMPTY;
        d.sequence = 9;
        d.entries[0] = entry("ic7300");
        d.entries[2] = entry("ic9700");
        d.default = 2;
        assert_eq!(Directory::decode(&d.encode()), Some(d));
        assert_eq!(d.find("ic9700"), Some(2));
        assert_eq!(d.find("ic705"), None);
        assert_eq!(d.place("ic705"), Some(1), "first free index");
        assert_eq!(d.place("ic9700"), Some(2), "a radio keeps its index");
        assert_eq!(d.start_by_default(), Some(2));
    }

    #[test]
    fn a_default_that_is_not_installed_is_dropped() {
        let mut d = Directory::EMPTY;
        d.entries[1] = entry("ic705");
        d.default = 3;
        let back = Directory::decode(&d.encode()).unwrap();
        assert_eq!(back.default, NONE);
        assert_eq!(back.start_by_default(), Some(1), "then the first installed");
        assert_eq!(Directory::EMPTY.start_by_default(), None);
    }

    #[test]
    fn the_newer_directory_wins_and_a_torn_one_loses() {
        let mut old = Directory::EMPTY;
        old.sequence = 4;
        let mut new = old;
        new.sequence = 5;
        new.entries[0] = entry("ic7300");
        assert_eq!(select_directory(&old.encode(), &new.encode()), Some((1, new)));
        let mut torn = new.encode();
        torn[200] ^= 0x40;
        assert_eq!(select_directory(&old.encode(), &torn), Some((0, old)));
        assert_eq!(select_directory(&[0; 512], &[0; 512]), None);
    }

    #[test]
    fn names_are_short_lower_case_identifiers() {
        assert!(valid_name("ic7300"));
        assert!(valid_name("hostos"));
        assert!(!valid_name("IC-7300"));
        assert!(!valid_name(""));
        assert!(!valid_name("a-name-much-too-long"));
        assert_eq!(Text::<16>::new("ic705").unwrap().as_str(), "ic705");
    }

    #[test]
    fn the_regions_stay_clear_of_each_other_and_of_zboots_sectors() {
        // Every save copy and every image region inside the slot, after
        // the directory, and none overlapping another.
        let mut spans: Vec<(u64, u64)> = vec![(0, 1), (KERNEL, KERNEL_MAX_SECTORS), (DIRECTORY[0], 2), (PROOF_SECTOR, 1)];
        for i in 0..RADIOS {
            for c in 0..2 {
                spans.push((save_sector(i, c), 1 + (SAVE_MAX / SECTOR) as u64));
            }
            spans.push((image_sector(i), IMAGE_SECTORS));
        }
        spans.sort();
        for w in spans.windows(2) {
            assert!(w[0].0 + w[0].1 <= w[1].0, "{:?} overlaps {:?}", w[0], w[1]);
        }
        assert!(spans.last().unwrap().0 + spans.last().unwrap().1 <= crate::bootstate::SLOT_SECTORS);
    }

    #[test]
    fn save_header_round_trips() {
        let s = Save { sequence: 3, len: 16384, crc: 7, name: Text::new("ic7300").unwrap() };
        assert_eq!(Save::decode(&s.encode()), Some(s));
        assert_eq!(Save::decode(&Save { len: 0, ..s }.encode()), None);
    }
}
