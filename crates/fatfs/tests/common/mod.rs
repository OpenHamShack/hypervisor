//! Disk images for the tests: sparse, so a 64 GB "stick" costs only the
//! sectors written to it, and with failures that can be switched on to
//! play a stick pulled out mid-write.
#![allow(dead_code)]

use fatfs::{BlockDevice, Error, Result, SECTOR};
use std::collections::BTreeMap;

pub struct Sparse {
    pub sectors: u64,
    map: BTreeMap<u64, Box<[u8; SECTOR]>>,
    /// Writes that succeed before every later one fails (the stick pulled).
    pub writes_left: Option<usize>,
    pub writes: usize,
    pub reads: usize,
}

impl Sparse {
    pub fn new(sectors: u64) -> Self {
        Sparse { sectors, map: BTreeMap::new(), writes_left: None, writes: 0, reads: 0 }
    }

    /// A copy, for replaying the same image many ways.
    pub fn snapshot(&self) -> Self {
        Sparse { sectors: self.sectors, map: self.map.clone(), writes_left: None, writes: 0, reads: 0 }
    }

    pub fn sector(&self, lba: u64) -> [u8; SECTOR] {
        self.map.get(&lba).map(|b| **b).unwrap_or([0; SECTOR])
    }

    pub fn put(&mut self, lba: u64, data: &[u8; SECTOR]) {
        if data.iter().all(|&b| b == 0) {
            self.map.remove(&lba);
        } else {
            self.map.insert(lba, Box::new(*data));
        }
    }

    /// Sectors actually stored (not all zero).
    pub fn stored(&self) -> usize {
        self.map.len()
    }
}

impl BlockDevice for Sparse {
    // This synthetic medium commits complete sectors to its retained map.
    // Failures happen before an overwrite; torn USB sectors are tested with
    // the real Card journal in host/net's native IC-9700 tests instead.
    fn atomic_sector_writes(&self) -> bool { true }
    fn sectors(&self) -> u64 {
        self.sectors
    }
    fn read(&mut self, lba: u64, buf: &mut [u8]) -> Result<()> {
        assert_eq!(buf.len() % SECTOR, 0, "partial-sector read");
        let n = (buf.len() / SECTOR) as u64;
        if lba + n > self.sectors {
            return Err(Error::Io);
        }
        self.reads += 1;
        for (i, chunk) in buf.chunks_mut(SECTOR).enumerate() {
            chunk.copy_from_slice(&self.sector(lba + i as u64));
        }
        Ok(())
    }
    fn write(&mut self, lba: u64, buf: &[u8]) -> Result<()> {
        assert_eq!(buf.len() % SECTOR, 0, "partial-sector write");
        let n = (buf.len() / SECTOR) as u64;
        if lba + n > self.sectors {
            return Err(Error::Io);
        }
        // A pull lands between whole requests: what a stick has acknowledged
        // it has, and nothing after.
        if let Some(left) = self.writes_left.as_mut() {
            if *left == 0 {
                return Err(Error::Io);
            }
            *left -= 1;
        }
        self.writes += 1;
        for (i, chunk) in buf.chunks(SECTOR).enumerate() {
            self.put(lba + i as u64, chunk.try_into().unwrap());
        }
        Ok(())
    }
}

/// A small deterministic generator, for test data and corruption.
pub struct Rng(pub u64);
impl Rng {
    pub fn next(&mut self) -> u64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        self.0
    }
    pub fn below(&mut self, n: u64) -> u64 {
        self.next() % n.max(1)
    }
    pub fn bytes(&mut self, n: usize) -> Vec<u8> {
        (0..n).map(|_| self.next() as u8).collect()
    }
}

/// Bytes whose every position is recognisable: a misplaced sector shows.
pub fn pattern(len: usize, seed: u32) -> Vec<u8> {
    (0..len as u32).map(|i| (i.wrapping_mul(2_654_435_761) ^ seed).wrapping_add(i >> 9) as u8).collect()
}

/// A formatted FAT32 volume on a sparse device (512-byte clusters keep
/// the image small yet above FAT32's 65525-cluster floor).
pub fn fat32(sectors: u64) -> Sparse {
    let mut d = Sparse::new(sectors);
    let o = fatfs::format::Options { spc: 1, fat16: false, label: *b"TESTSTICK  ", serial: 7, hidden: 0 };
    fatfs::format::format(&mut d, &o).unwrap();
    d
}

pub fn fat16(sectors: u64, spc: u8) -> Sparse {
    let mut d = Sparse::new(sectors);
    let o = fatfs::format::Options { spc, fat16: true, label: *b"SMALL      ", serial: 9, hidden: 0 };
    fatfs::format::format(&mut d, &o).unwrap();
    d
}

// The sibling kernel's copy goes on with `fatfs::check` (Layout, Check, check,
// clean_bits) for its FAT tests; that module is not ported here (lib.rs)
// and only the exFAT tests use this file, so those lines are left out.
