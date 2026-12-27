//! Where on a stick the file system is: MBR, GPT, or none at all.
//!
//! Sticks come three ways. Most have an MBR with one partition; some
//! (formatted on a Mac, or by Windows as GPT) have a GPT; and some are a
//! "superfloppy", the file system starting at sector 0 with no table. The
//! partition types in a table are hints that tools get wrong (exFAT and
//! NTFS share 0x07; Linux tools label FAT as 0x83 now and then), so each
//! candidate's first sector is looked at, and the first FAT, exFAT or NTFS one
//! is used. Extended MBR partitions are not followed: a stick with its
//! only FAT volume in a logical partition is rare enough to say so.

use crate::{BlockDevice, Error, Result, SECTOR};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    Fat,
    ExFat,
    Ntfs,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Table {
    None,
    Mbr,
    Gpt,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Found {
    pub first: u64,
    pub count: u64,
    pub kind: Kind,
    pub table: Table,
}

fn u16at(b: &[u8], at: usize) -> u16 {
    u16::from_le_bytes([b[at], b[at + 1]])
}
fn u32at(b: &[u8], at: usize) -> u32 {
    u32::from_le_bytes([b[at], b[at + 1], b[at + 2], b[at + 3]])
}
fn u64at(b: &[u8], at: usize) -> u64 {
    u32at(b, at) as u64 | (u32at(b, at + 4) as u64) << 32
}

/// What a volume boot sector says it is, from the fields every FAT BPB
/// must have sane, or the exFAT / NTFS signature.
pub fn probe(b: &[u8; SECTOR]) -> Option<Kind> {
    if &b[3..11] == b"EXFAT   " {
        return Some(Kind::ExFat);
    }
    if &b[3..11] == b"NTFS    " {
        return Some(Kind::Ntfs);
    }
    if u16at(b, 510) != 0xAA55 {
        return None;
    }
    let jump = b[0] == 0xEB || b[0] == 0xE9;
    let bps = u16at(b, 11);
    let spc = b[13];
    let reserved = u16at(b, 14);
    let fats = b[16];
    let total = if u16at(b, 19) != 0 { u16at(b, 19) as u32 } else { u32at(b, 32) };
    let fat_size = if u16at(b, 22) != 0 { u16at(b, 22) as u32 } else { u32at(b, 36) };
    let ok = jump
        && matches!(bps, 512 | 1024 | 2048 | 4096)
        && spc != 0
        && spc.is_power_of_two()
        && reserved != 0
        && (1..=4).contains(&fats)
        && total != 0
        && fat_size != 0;
    ok.then_some(Kind::Fat)
}

fn candidate<D: BlockDevice>(dev: &mut D, first: u64, count: u64, table: Table) -> Option<Found> {
    let end = first.checked_add(count)?;
    if first == 0 && table != Table::None || count == 0 || end > dev.sectors() {
        return None;
    }
    let mut b = [0u8; SECTOR];
    dev.read(first, &mut b).ok()?;
    probe(&b).map(|kind| Found { first, count, kind, table })
}

/// The first FAT, exFAT or NTFS volume on the device.
pub fn find<D: BlockDevice>(dev: &mut D) -> Result<Found> {
    let sectors = dev.sectors();
    if sectors == 0 {
        return Err(Error::Io);
    }
    let mut mbr = [0u8; SECTOR];
    dev.read(0, &mut mbr)?;
    // A boot sector at sector 0 is a superfloppy. Checked before the MBR:
    // a FAT boot sector also ends in 55 AA, and its boot code where the
    // partition entries would be can look like one.
    if let Some(kind) = probe(&mbr) {
        return Ok(Found { first: 0, count: sectors, kind, table: Table::None });
    }
    if u16at(&mbr, 510) != 0xAA55 {
        return Err(Error::Unsupported);
    }
    let entries: [&[u8]; 4] = core::array::from_fn(|i| &mbr[446 + i * 16..462 + i * 16]);
    if entries.iter().any(|e| e[4] == 0xEE) {
        return gpt(dev);
    }
    let mut parts = [(0u8, 0u64, 0u64); 4];
    for (i, e) in entries.iter().enumerate() {
        parts[i] = (e[4], u32at(e, 8) as u64, u32at(e, 12) as u64);
    }
    for (ty, first, count) in parts {
        // Empty, and extended (CHS and LBA) containers.
        if matches!(ty, 0 | 0x05 | 0x0F | 0x85) {
            continue;
        }
        if let Some(f) = candidate(dev, first, count, Table::Mbr) {
            return Ok(f);
        }
    }
    Err(Error::Unsupported)
}

/// GPT: the header at sector 1, then its table of entries. The header's
/// CRCs are not checked: what decides is whether a partition's first
/// sector is a boot sector, which a corrupt table cannot fake, and a
/// stick with a scuffed backup header still reads.
fn gpt<D: BlockDevice>(dev: &mut D) -> Result<Found> {
    let mut h = [0u8; SECTOR];
    dev.read(1, &mut h)?;
    if &h[0..8] != b"EFI PART" {
        return Err(Error::Corrupt);
    }
    let table = u64at(&h, 72);
    let count = u32at(&h, 80).min(1024) as u64;
    let size = u32at(&h, 84) as u64;
    if !(128..=SECTOR as u64).contains(&size) || !(SECTOR as u64).is_multiple_of(size) {
        return Err(Error::Corrupt);
    }
    let per = SECTOR as u64 / size;
    let mut s = [0u8; SECTOR];
    for i in 0..count {
        if i % per == 0 {
            dev.read(table.checked_add(i / per).ok_or(Error::Corrupt)?, &mut s)?;
        }
        let e = &s[((i % per) * size) as usize..][..128];
        if e[..16].iter().all(|&b| b == 0) {
            continue;
        }
        let (first, last) = (u64at(e, 32), u64at(e, 40));
        let Some(count) = last.checked_sub(first).and_then(|n| n.checked_add(1)) else { continue };
        if let Some(f) = candidate(dev, first, count, Table::Gpt) {
            return Ok(f);
        }
    }
    Err(Error::Unsupported)
}
