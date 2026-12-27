//! FAT16/FAT32 for the Pi's own SD card: a sibling kernel project's `fatfs`,
//! the part of it that
//! zboot's slot code (crates/zboot-slots) uses, so an install from icom-hv
//! writes the card's boot partition with the very code zboot and
//! that kernel write it with.
//!
//! **Why a copy and not a path dependency on the sibling kernel project.**
//! icom-hv builds on
//! the test host for its merge checks and from worktrees here; a path into another
//! repository's working tree would build whatever that tree held that
//! minute, half-written work included. The same owner wrote both, so the
//! code is ported, and the files are kept as close to the
//! original as compiles, so `diff -r` against the sibling kernel's copy shows what moved:
//!
//! - `fat.rs`: adds `write_verified_if_changed` for wear-limited settings.
//! - `cache.rs`, `name.rs`, `part.rs`, `format.rs`: unchanged.
//! - `zbootab.rs` (the companion bare-metal OS's own zbootab code, which fatfs's
//!   `ab` includes by `#[path]`): unchanged but for its CRC import, which
//!   names [`crc`] here rather than the sibling kernel's `mathkit`.
//! - `exfat.rs`, `exfat/write.rs` (and the tests `exfat.rs`,
//!   `exfat_write.rs`, `exfat_image/`, `common/`): unchanged, taken on 24
//!   Nov 2026 for a USB stick of firmware files on the Pi 4 (host/net
//!   usb3.rs), which at 64 GB and over is exFAT as it comes. Only read
//!   there: the stick is never written. The writer comes along so the
//!   file stays the original and its tests run here as they do there.
//! - this file: the sibling kernel's lib.rs without NTFS, `boot` and `check`, which
//!   nothing here uses; `Volume` has its FAT and exFAT arms, so the slot
//!   code's `Volume::open` reads as it does there.
//! - `ab`: only `Card`, the adapter zbootab's reader is opened through.
//!   The boot0 install and update policy beside it in the sibling kernel is zboot's
//!   alone.
//!
//! The original's notes on how it is built still hold: everything goes
//! through 512-byte sectors; metadata goes through a write-back cache that
//! is flushed in a fixed order (data, then FAT, then directory entries); a
//! corrupt image is `Error::Corrupt`, never a panic or an endless loop.
#![no_std]

extern crate alloc;
#[cfg(test)]
extern crate std;

pub mod ab;
pub mod card;
pub mod check;
pub mod layout;
mod cache;
pub mod crc;
pub mod exfat;
pub mod fat;
pub mod format;
mod name;
pub mod part;
pub mod sector_file;
pub mod write_guard;

use alloc::string::String;
use alloc::vec::Vec;

pub const SECTOR: usize = 512;

/// Sectors of 512 bytes. A read or write is a whole number of sectors
/// (`buf.len()` a multiple of `SECTOR`); a driver splits it into whatever
/// its hardware takes at once.
pub trait BlockDevice {
    fn sectors(&self) -> u64;
    fn read(&mut self, lba: u64, buf: &mut [u8]) -> Result<()>;
    fn write(&mut self, lba: u64, buf: &[u8]) -> Result<()>;
    /// A card implementation keeps these across remounts until reboot.
    fn poison(&mut self) {}
    fn legacy_writes(&self) -> bool { true }
    /// Checked repair admission; ordinary devices have no repair capability.
    fn repair_card(&mut self) -> Result<bool> { Err(Error::ReadOnly) }
    fn write_locked(&self) -> bool { false }
    /// Each successful sector overwrite is durable and recoverable after a
    /// torn write. Plain devices must not claim this merely because they have
    /// a flush method. Used by native guest cards before enabling writes.
    fn atomic_sector_writes(&self) -> bool { false }
    /// A raw guest image retains physical runs until reboot. Allocation repairs
    /// must not invalidate those runs underneath a live guest.
    fn pin_mapping(&mut self) {}
    fn begin_transaction(&mut self) -> Result<()> { Ok(()) }
    fn end_transaction(&mut self) -> Result<()> { Ok(()) }
    /// True when the device restored the complete transaction, false for a
    /// plain device that retains FAT's historical ordered cleanup behavior.
    fn abort_transaction(&mut self) -> Result<bool> { Ok(false) }
    /// Only fixed-slot install/confirmation may use this capability.
    fn boot_write(&mut self, lba: u64, buf: &[u8]) -> Result<()> { self.write(lba, buf) }
    /// Make what was written durable (a stick's own write cache).
    fn flush(&mut self) -> Result<()> {
        Ok(())
    }
    /// An acknowledged write failed durable verification. Device wrappers
    /// can latch the same write lock as for a transport error.
    fn verification_failed(&mut self) { self.poison(); }
}

impl<D: BlockDevice + ?Sized> BlockDevice for &mut D {
    fn sectors(&self) -> u64 {
        (**self).sectors()
    }
    fn read(&mut self, lba: u64, buf: &mut [u8]) -> Result<()> {
        (**self).read(lba, buf)
    }
    fn write(&mut self, lba: u64, buf: &[u8]) -> Result<()> {
        (**self).write(lba, buf)
    }
    fn flush(&mut self) -> Result<()> {
        (**self).flush()
    }
    fn verification_failed(&mut self) { (**self).verification_failed(); }
    fn poison(&mut self) { (**self).poison() }
    fn legacy_writes(&self) -> bool { (**self).legacy_writes() }
    fn repair_card(&mut self) -> Result<bool> { (**self).repair_card() }
    fn write_locked(&self) -> bool { (**self).write_locked() }
    fn atomic_sector_writes(&self) -> bool { (**self).atomic_sector_writes() }
    fn pin_mapping(&mut self) { (**self).pin_mapping() }
    fn begin_transaction(&mut self) -> Result<()> { (**self).begin_transaction() }
    fn end_transaction(&mut self) -> Result<()> { (**self).end_transaction() }
    fn abort_transaction(&mut self) -> Result<bool> { (**self).abort_transaction() }
    fn boot_write(&mut self, lba:u64, buf:&[u8]) -> Result<()> { (**self).boot_write(lba,buf) }

}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// The device failed (or went away).
    Io,
    /// Device acknowledged a write but durable readback differs.
    Verify,
    /// Device writes disabled after a transport or verification failure.
    WriteLocked,
    /// Undo journal exhausted; replay required before further writes.
    JournalFull,
    /// The volume's structures do not make sense.
    Corrupt,
    NotFound,
    Exists,
    NotDir,
    IsDir,
    NotEmpty,
    NoSpace,
    NameTooLong,
    /// A path or name the file system cannot hold.
    Invalid,
    /// Mounted read-only: NTFS always, or exFAT when dirty/damaged.
    ReadOnly,
    /// A file system or a variant of one this does not handle.
    Unsupported,
    /// Past the 4 GB a FAT file can hold.
    TooBig,
    /// NTFS needs Windows to finish or repair its metadata.
    Dirty,
    Hibernated,
    Compressed,
    Encrypted,
    Reparse,
}

impl Error {
    pub fn describe(self) -> &'static str {
        match self {
            Error::Io => "I/O error",
            Error::Verify => "card read-back mismatch; writes disabled until reboot",
            Error::WriteLocked => "card writes locked after an error; writes disabled until reboot; check the card",
            Error::JournalFull => "card journal full; writes disabled until reboot (replay required)",
            Error::Corrupt => "file system corrupt",
            Error::NotFound => "not found",
            Error::Exists => "already exists",
            Error::NotDir => "not a directory",
            Error::IsDir => "is a directory",
            Error::NotEmpty => "directory not empty",
            Error::NoSpace => "no space left",
            Error::NameTooLong => "name too long",
            Error::Invalid => "invalid path",
            Error::ReadOnly => "read-only file system",
            Error::Unsupported => "unsupported file system",
            Error::TooBig => "file too large",
            Error::Dirty => "NTFS volume is dirty or needs repair; check it in Windows and safely eject",
            Error::Hibernated => "NTFS volume is hibernated (Windows Fast Startup); fully shut down Windows and safely eject",
            Error::Compressed => "NTFS compressed file: LZNT1 reading is not supported",
            Error::Encrypted => "NTFS encrypted file: EFS reading is not supported",
            Error::Reparse => "NTFS reparse point: links and WOF files are not supported",
        }
    }
}

pub type Result<T> = core::result::Result<T, Error>;

/// A directory entry as listed.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Entry {
    pub name: String,
    pub dir: bool,
    pub size: u64,
}

/// Part of a device: a partition, seen as a device of its own whose
/// sector 0 is the partition's first. Out-of-range sectors are an I/O
/// error, so a corrupt BPB cannot reach outside its partition.
pub struct Part<D> {
    pub dev: D,
    pub first: u64,
    pub count: u64,
}

impl<D: BlockDevice> Part<D> {
    fn check(&self, lba: u64, len: usize) -> Result<u64> {
        let n = (len / SECTOR) as u64;
        if !len.is_multiple_of(SECTOR) || lba.checked_add(n).is_none_or(|end| end > self.count) {
            return Err(Error::Io);
        }
        self.first.checked_add(lba).ok_or(Error::Io)
    }
}

impl<D: BlockDevice> BlockDevice for Part<D> {
    fn sectors(&self) -> u64 {
        self.count
    }
    fn read(&mut self, lba: u64, buf: &mut [u8]) -> Result<()> {
        let at = self.check(lba, buf.len())?;
        self.dev.read(at, buf)
    }
    fn write(&mut self, lba: u64, buf: &[u8]) -> Result<()> {
        let at = self.check(lba, buf.len())?;
        self.dev.write(at, buf)
    }
    fn flush(&mut self) -> Result<()> {
        self.dev.flush()
    }
    fn verification_failed(&mut self) { self.dev.verification_failed(); }
    fn poison(&mut self) { self.dev.poison() }
    fn write_locked(&self) -> bool { self.dev.write_locked() }
    fn atomic_sector_writes(&self) -> bool { self.dev.atomic_sector_writes() }
    fn pin_mapping(&mut self) { self.dev.pin_mapping() }
    fn legacy_writes(&self) -> bool { self.dev.legacy_writes() }
    fn begin_transaction(&mut self) -> Result<()> { self.dev.begin_transaction() }
    fn end_transaction(&mut self) -> Result<()> { self.dev.end_transaction() }
    fn abort_transaction(&mut self) -> Result<bool> { self.dev.abort_transaction() }

}

/// A mounted volume. The sibling kernel's has an NTFS arm as well, refused here at
/// `open`. Non-exhaustive so that the slot code's match, written for all
/// three, compiles here unchanged.
#[non_exhaustive]
pub enum Volume<D: BlockDevice> {
    Fat(fat::Fat<Part<D>>),
    ExFat(exfat::ExFat<Part<D>>),
}

/// Read-only file descriptor. It may be used across remounts of the
/// *same unchanged device*, preserving the cluster cursor for long files.
/// Never reuse it after device removal or a filesystem write.
#[derive(Clone, Copy)]
pub enum Reader { Fat(fat::Reader), ExFat(exfat::Reader) }

impl<D: BlockDevice> Volume<D> {
    /// The first FAT, exFAT or NTFS partition on `dev` (MBR, GPT or a bare
    /// volume), as the sibling kernel's; FAT and exFAT mount here.
    pub fn open(mut dev: D) -> Result<Self> {
        let found = part::find(&mut dev)?;
        let p = Part { dev, first: found.first, count: found.count };
        match found.kind {
            part::Kind::Fat => Ok(Volume::Fat(fat::Fat::mount(p)?)),
            part::Kind::ExFat => Ok(Volume::ExFat(exfat::ExFat::mount(p)?)),
            _ => Err(Error::Unsupported),
        }
    }

    /// Card data partition; legacy generic media remain readable. The physical
    /// card guard refuses legacy writes, including all old installer paths.
    pub fn open_data(mut dev: D) -> Result<Self> {
        match layout::Layout::read(&mut dev) {
            Ok(l) => Ok(Self::Fat(fat::Fat::mount(Part { dev, first:l.data.first, count:l.data.count })?)),
            Err(Error::Unsupported) => Self::open(dev),
            Err(e) => { dev.poison(); Err(e) },
        }
    }

    /// "FAT16", "FAT32" or "exFAT".
    pub fn kind(&self) -> &'static str {
        match self {
            Volume::Fat(f) => f.kind_name(),
            Volume::ExFat(_) => "exFAT",
        }
    }

    pub fn read_only(&self) -> bool {
        match self {
            Volume::Fat(_) => false,
            Volume::ExFat(f) => f.read_only(),
        }
    }

    pub fn free(&mut self) -> Result<u64> {
        match self {
            Volume::Fat(f) => f.free_bytes(),
            Volume::ExFat(f) => f.free_bytes(),
        }
    }

    /// The whole file; refuses one over `limit` bytes rather than
    /// allocating for it.
    pub fn read(&mut self, path: &str, limit: usize) -> Result<Vec<u8>> {
        let size = self.stat(path)?;
        if size.dir {
            return Err(Error::IsDir);
        }
        if size.size > limit as u64 {
            return Err(Error::TooBig);
        }
        let mut out = alloc::vec![0u8; size.size as usize];
        let n = self.read_at(path, 0, &mut out)?;
        out.truncate(n);
        Ok(out)
    }

    pub fn append(&mut self, path: &str, data: &[u8]) -> Result<()> {
        match self {
            Volume::Fat(f) => f.append(path, data),
            Volume::ExFat(f) => f.append(path, data),
        }
    }

    pub fn remove(&mut self, path: &str) -> Result<()> {
        match self {
            Volume::Fat(f) => f.remove(path),
            Volume::ExFat(f) => f.remove(path),
        }
    }

    pub fn mkdir(&mut self, path: &str) -> Result<()> {
        match self {
            Volume::Fat(f) => f.mkdir(path),
            Volume::ExFat(f) => f.mkdir(path),
        }
    }

    pub fn rename(&mut self, from: &str, to: &str) -> Result<()> {
        match self {
            Volume::Fat(f) => f.rename(from, to),
            Volume::ExFat(f) => f.rename(from, to),
        }
    }

    /// Set the clock new and changed entries are stamped with: local
    /// time, seconds since 1970. Without it they say 1 January 1980.
    pub fn set_time(&mut self, local_secs: u64) {
        match self {
            Volume::Fat(f) => f.set_time(local_secs),
            Volume::ExFat(f) => f.set_time(local_secs),
        }
    }

    pub fn label(&mut self) -> Option<String> {
        match self {
            Volume::Fat(f) => f.label(),
            Volume::ExFat(f) => f.label(),
        }
    }

    /// Bytes in all.
    pub fn size(&self) -> u64 {
        match self {
            Volume::Fat(f) => f.total_bytes(),
            Volume::ExFat(f) => f.total_bytes(),
        }
    }

    pub fn read_dir(&mut self, path: &str) -> Result<Vec<Entry>> {
        match self {
            Volume::Fat(f) => f.read_dir(path),
            Volume::ExFat(f) => f.read_dir(path),
        }
    }

    pub fn stat(&mut self, path: &str) -> Result<Entry> {
        match self {
            Volume::Fat(f) => f.stat(path),
            Volume::ExFat(f) => f.stat(path),
        }
    }

    pub fn reader(&mut self, path: &str) -> Result<Reader> {
        match self { Self::Fat(f) => f.reader(path).map(Reader::Fat), Self::ExFat(f) => f.reader(path).map(Reader::ExFat) }
    }

    pub fn read_file(&mut self, file: &mut Reader, pos: u64, buf: &mut [u8]) -> Result<usize> {
        match (self, file) {
            (Self::Fat(f), Reader::Fat(r)) => f.read_file(r, pos, buf),
            (Self::ExFat(f), Reader::ExFat(r)) => f.read_file(r, pos, buf),
            _ => Err(Error::Invalid),
        }
    }

    pub fn read_at(&mut self, path: &str, pos: u64, buf: &mut [u8]) -> Result<usize> {
        match self {
            Volume::Fat(f) => f.read_at(path, pos, buf),
            Volume::ExFat(f) => f.read_at(path, pos, buf),
        }
    }

    pub fn write(&mut self, path: &str, data: &[u8]) -> Result<()> {
        match self {
            Volume::Fat(f) => f.write(path, data),
            Volume::ExFat(f) => f.write(path, data),
        }
    }

    pub fn flush(&mut self) -> Result<()> {
        match self {
            Volume::Fat(f) => f.flush(),
            Volume::ExFat(f) => f.flush(),
        }
    }

    pub fn into_device(self) -> D {
        match self {
            Volume::Fat(f) => f.into_device().dev,
            Volume::ExFat(f) => f.into_device().dev,
        }
    }
}

/// Split a path into its components; `.` is dropped and `..` refused (no
/// caller needs it, and the kernel's per-app folder rule forbids it).
pub(crate) fn components(path: &str) -> Result<Vec<&str>> {
    let mut out = Vec::new();
    for c in path.split('/') {
        match c {
            "" | "." => {}
            ".." => return Err(Error::Invalid),
            c => out.push(c),
        }
    }
    Ok(out)
}
