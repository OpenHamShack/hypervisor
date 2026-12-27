//! First-use creation for fixed-size guest card images.
//! Called only on core 3; runtime sectors use the shared sdimage worker.
//! The nested FAT and all its files belong to the unmodified guest firmware.
use fatfs::{BlockDevice, Error, SECTOR, Volume};

pub const PATH: &str = "radios/ic7610.sd";

/// A modest standard-capacity card. Allocate only on first use, with bounded
/// scratch RAM. Never repair, resize or replace an existing image.
pub const DEFAULT_BYTES: usize = 64 << 20;
const PENDING: &str = "radios/ic7610.sd.new";

pub fn ensure<D: BlockDevice>(dev: D) -> fatfs::Result<()> {
    ensure_at(dev, PATH, PENDING, *b"IC-7610    ", 0x7610)
}

/// The caller supplies only a compiled-in radio profile, never guest input.
pub(crate) fn ensure_at<D: BlockDevice>(mut dev: D, path: &str, pending: &str,
    label: [u8; 11], serial: u32) -> fatfs::Result<()> {
    let Volume::Fat(mut fat) = Volume::open_data(&mut dev)? else {
        return Err(Error::Unsupported);
    };
    match fat.stat(path) {
        Ok(_) => return Ok(()),
        Err(Error::NotFound) => {}
        Err(e) => return Err(e),
    }
    // A cut during creation leaves evidence, not a card we silently format.
    match fat.stat(pending) {
        Ok(_) => return Err(Error::Exists),
        Err(Error::NotFound) => {}
        Err(e) => return Err(e),
    }
    if fat.free_bytes()? < DEFAULT_BYTES as u64 + 65536 {
        return Err(Error::NoSpace);
    }
    let zeros = alloc::vec![0; 64 << 10];
    for _ in 0..DEFAULT_BYTES / zeros.len() {
        fat.append(pending, &zeros)?;
    }
    let file = fat.sector_file(pending)?.into_fixed::<256>()?;
    let first = fat.into_device().first;
    // `dev` may contain an MBR. The mapping is relative to that partition.
    let mut nested = Nested {
        dev: &mut dev,
        first,
        file,
    };
    fatfs::format::format(
        &mut nested,
        &fatfs::format::Options {
            spc: 4,
            fat16: true,
            label,
            serial,
            hidden: 0,
        },
    )?;
    let Volume::Fat(mut fat) = Volume::open_data(dev)? else {
        return Err(Error::Unsupported);
    };
    fat.rename(pending, path)?;
    fat.flush()
}

struct Nested<'a, D> {
    dev: &'a mut D,
    first: u64,
    file: fatfs::sector_file::SectorFile<[(u64, u64); 256]>,
}
impl<D: BlockDevice> BlockDevice for Nested<'_, D> {
    fn sectors(&self) -> u64 {
        self.file.sectors()
    }
    fn read(&mut self, lba: u64, b: &mut [u8]) -> fatfs::Result<()> {
        let count = self.dev.sectors() - self.first;
        self.file.read(
            &mut fatfs::Part {
                dev: &mut *self.dev,
                first: self.first,
                count,
            },
            lba,
            b,
        )
    }
    fn write(&mut self, lba: u64, b: &[u8]) -> fatfs::Result<()> {
        let count = self.dev.sectors() - self.first;
        self.file.write(
            &mut fatfs::Part {
                dev: &mut *self.dev,
                first: self.first,
                count,
            },
            lba,
            b,
        )
    }
    fn flush(&mut self) -> fatfs::Result<()> {
        self.dev.flush()
    }
}

pub fn blocks<D: BlockDevice>(dev: D) -> fatfs::Result<u32> {
    let Volume::Fat(mut fat) = Volume::open_data(dev)? else {
        return Err(Error::Unsupported);
    };
    let e = fat.stat(PATH)?;
    if e.dir || e.size == 0 || e.size % SECTOR as u64 != 0 {
        return Err(Error::Invalid);
    }
    u32::try_from(e.size / SECTOR as u64).map_err(|_| Error::TooBig)
}

pub fn sector<D: BlockDevice>(
    dev: D,
    lba: u32,
    data: &mut [u8; SECTOR],
    write: bool,
) -> fatfs::Result<()> {
    let Volume::Fat(mut fat) = Volume::open_data(dev)? else {
        return Err(Error::Unsupported);
    };
    let pos = lba as u64 * SECTOR as u64;
    if write {
        fat.overwrite_sectors(PATH, pos, data)
    } else if fat.read_at(PATH, pos, data)? == SECTOR {
        Ok(())
    } else {
        Err(Error::Invalid)
    }
}

#[cfg(test)]
#[path = "guest_sd_tests.rs"]
pub(crate) mod tests;
