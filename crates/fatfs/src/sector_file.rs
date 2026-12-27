//! Fixed-size, sector-aligned files used as disk images. The mapping remains
//! valid only while the file's directory entry and FAT chain are unchanged.
use crate::{BlockDevice, Error, Result, SECTOR};
use alloc::vec::Vec;

pub struct SectorFile<R = Vec<(u64, u64)>> {
    pub(crate) runs: R,
    pub(crate) sectors: u64,
    pub(crate) writable: bool,
}

impl<R: AsRef<[(u64, u64)]>> SectorFile<R> {
    /// Move the mapping out of a temporary allocation into fixed storage.
    /// Useful on hosts whose operation arena must become empty between jobs.
    pub fn into_fixed<const N: usize>(self) -> Result<SectorFile<[(u64, u64); N]>> {
        let used = self.runs.as_ref();
        if used.len() > N {
            return Err(Error::Unsupported);
        }
        let mut runs = [(0, 0); N];
        runs[..used.len()].copy_from_slice(used);
        Ok(SectorFile {
            runs,
            sectors: self.sectors,
            writable: self.writable,
        })
    }

    /// Offline provisioning only: a single physical run, relative to the volume.
    pub fn contiguous_extent(&self) -> Option<crate::layout::Extent> {
        let mut runs = self.runs.as_ref().iter().filter(|(_, n)| *n != 0);
        let &(first, count) = runs.next()?;
        (runs.next().is_none() && count == self.sectors).then_some(crate::layout::Extent { first, count })
    }

    pub fn sectors(&self) -> u64 {
        self.sectors
    }
    pub fn writable(&self) -> bool {
        self.writable
    }

    fn transfer<D: BlockDevice + ?Sized>(
        &self,
        dev: &mut D,
        mut lba: u64,
        buf: &mut [u8],
        write: bool,
    ) -> Result<()> {
        let count = (buf.len() / SECTOR) as u64;
        if !buf.len().is_multiple_of(SECTOR) || lba.checked_add(count).is_none_or(|n| n > self.sectors) {
            return Err(Error::Io);
        }
        if write && !self.writable {
            return Err(Error::ReadOnly);
        }
        let mut done = 0;
        for &(start, len) in self.runs.as_ref() {
            if lba >= len {
                lba -= len;
                continue;
            }
            let n = (len - lba).min(((buf.len() - done) / SECTOR) as u64);
            let end = done + n as usize * SECTOR;
            if start
                .checked_add(lba + n)
                .is_none_or(|end| end > dev.sectors())
            {
                return Err(Error::Io);
            }
            if write {
                dev.write(start + lba, &buf[done..end])?;
            } else {
                dev.read(start + lba, &mut buf[done..end])?;
            }
            done = end;
            if done == buf.len() {
                return Ok(());
            }
            lba = 0;
        }
        if done == buf.len() {
            Ok(())
        } else {
            Err(Error::Corrupt)
        }
    }

    pub fn read<D: BlockDevice + ?Sized>(
        &self,
        dev: &mut D,
        lba: u64,
        buf: &mut [u8],
    ) -> Result<()> {
        self.transfer(dev, lba, buf, false)
    }

    /// Overwrite existing sectors without changing the outer file's allocation
    /// or timestamps. The caller must exclude replacement/removal of that file.
    /// Each acknowledged write is flushed to the backing device.
    pub fn write<D: BlockDevice + ?Sized>(&self, dev: &mut D, lba: u64, buf: &[u8]) -> Result<()> {
        // Chunking avoids an allocation proportional to an audio recording.
        if !buf.len().is_multiple_of(SECTOR)
            || lba
                .checked_add((buf.len() / SECTOR) as u64)
                .is_none_or(|n| n > self.sectors)
        {
            return Err(Error::Io);
        }
        if !self.writable {
            return Err(Error::ReadOnly);
        }
        for (i, data) in buf.chunks(SECTOR).enumerate() {
            let mut sector = [0; SECTOR];
            sector.copy_from_slice(data);
            self.transfer(dev, lba + i as u64, &mut sector, true)?;
        }
        dev.flush()
    }
}
