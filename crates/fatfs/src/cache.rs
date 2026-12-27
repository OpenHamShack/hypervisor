//! Metadata sectors (FAT and directories), cached and written back in order.
//!
//! A USB stick answers a command in about a millisecond whatever its
//! length, so reading the same FAT sector again for every cluster of a
//! file would cost far more than the data. Changed sectors stay here until
//! `flush`, which writes the FAT before anything else: an entry is never on
//! the disk before the clusters it names are allocated.
//!
//! FAT sectors are kept once, as the first FAT's, and written to every copy
//! on flush. A power cut between copies can leave them different; only
//! unreachable allocation or retirement is then incomplete. Callers must
//! repair mirrors before treating them as identical again.

use crate::{BlockDevice, Result, SECTOR};
use alloc::boxed::Box;
use alloc::vec::Vec;

struct Slot {
    lba: u64,
    data: Box<[u8; SECTOR]>,
    dirty: bool,
    used: u64,
}

pub(crate) struct Cache {
    slots: Vec<Slot>,
    cap: usize,
    tick: u64,
    /// The FAT copy that is cached (first sector), its length in sectors,
    /// and where every copy starts that a flush writes to.
    fat_start: u64,
    fat_len: u64,
    fat_copies: Vec<u64>,
    /// Sectors written back so far, so an operation can tell whether any
    /// of its changes reached the disk.
    pub written: u64,
}

impl Cache {
    /// `fat_copies`: the first sector of each FAT copy written on flush
    /// (all of them when mirrored, only the active one when not).
    pub fn new(cap: usize, fat_start: u64, fat_len: u64, fat_copies: Vec<u64>) -> Self {
        Cache { slots: Vec::new(), cap: cap.max(4), tick: 0, fat_start, fat_len, fat_copies, written: 0 }
    }

    fn in_fat(&self, lba: u64) -> bool {
        lba >= self.fat_start && lba < self.fat_start + self.fat_len
    }

    fn slot<D: BlockDevice>(&mut self, dev: &mut D, lba: u64) -> Result<usize> {
        self.tick += 1;
        if let Some(i) = self.slots.iter().position(|s| s.lba == lba) {
            self.slots[i].used = self.tick;
            return Ok(i);
        }
        let mut data = Box::new([0u8; SECTOR]);
        dev.read(lba, &mut data[..])?;
        if self.slots.len() < self.cap {
            self.slots.push(Slot { lba, data, dirty: false, used: self.tick });
            return Ok(self.slots.len() - 1);
        }
        // The least recently used goes; if it holds a change, everything
        // is written first, so the order on the disk stays FAT first.
        let victim = (0..self.slots.len()).min_by_key(|&i| self.slots[i].used).unwrap_or(0);
        if self.slots[victim].dirty {
            self.flush(dev)?;
        }
        self.slots[victim] = Slot { lba, data, dirty: false, used: self.tick };
        Ok(victim)
    }

    pub fn read<D: BlockDevice>(&mut self, dev: &mut D, lba: u64) -> Result<&[u8; SECTOR]> {
        let i = self.slot(dev, lba)?;
        Ok(&self.slots[i].data)
    }

    pub fn modify<D: BlockDevice>(&mut self, dev: &mut D, lba: u64) -> Result<&mut [u8; SECTOR]> {
        let i = self.slot(dev, lba)?;
        self.slots[i].dirty = true;
        Ok(&mut self.slots[i].data)
    }

    /// Write every change: FAT sectors (to each copy) first, then the rest,
    /// each group in sector order. A sector stays marked changed until its
    /// write has succeeded, so a failed flush can be tried again.
    pub fn flush<D: BlockDevice>(&mut self, dev: &mut D) -> Result<()> {
        let mut order: Vec<usize> = (0..self.slots.len()).filter(|&i| self.slots[i].dirty).collect();
        order.sort_by_key(|&i| (!self.in_fat(self.slots[i].lba), self.slots[i].lba));
        // Data must be durable before metadata can publish it.
        dev.flush()?;
        let mut metadata = false;
        for i in order {
            if !self.in_fat(self.slots[i].lba) && !metadata {
                dev.flush()?;
                metadata = true;
            }
            let lba = self.slots[i].lba;
            if self.in_fat(lba) {
                let k = lba - self.fat_start;
                for c in 0..self.fat_copies.len() {
                    dev.write(self.fat_copies[c] + k, &self.slots[i].data[..])?;
                }
            } else {
                dev.write(lba, &self.slots[i].data[..])?;
            }
            self.slots[i].dirty = false;
            self.written += 1;
        }
        dev.flush()?;
        while self.slots.len() > self.cap {
            let victim = (0..self.slots.len()).min_by_key(|&i| self.slots[i].used).unwrap_or(0);
            self.slots.swap_remove(victim);
        }
        Ok(())
    }

    /// Drop sectors without writing them: clusters just freed (a removed
    /// directory's sectors must not be written over the file that gets
    /// them next) or about to be written directly.
    pub fn forget(&mut self, first: u64, count: u64) {
        self.slots.retain(|s| s.lba < first || s.lba >= first + count);
    }

    /// Drop everything: after a failed write, what the disk holds is not
    /// known any more, and the next operation should read it afresh.
    pub fn clear(&mut self) {
        self.slots.clear();
    }
}

