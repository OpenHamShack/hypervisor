//! Making a FAT16 or FAT32 volume.
//!
//! The tests build their images with this; the console will want it too,
//! to format a stick that a PC left unreadable. The layout follows the
//! specification's defaults (32 reserved sectors and two FATs for FAT32,
//! a 512-entry root for FAT16), the boot sector says "MSWIN4.1" because the
//! specification asks for that for compatibility, and FAT sizes are
//! rounded up rather than solved exactly, which wastes at most a sector
//! or two of FAT.

use crate::{BlockDevice, Error, Result, SECTOR};
use alloc::vec;

#[derive(Clone, Copy, Debug)]
pub struct Options {
    /// Sectors per cluster (a power of two, 1..=128).
    pub spc: u8,
    pub fat16: bool,
    pub label: [u8; 11],
    pub serial: u32,
    /// Sectors before the volume on its disk (the partition's start), for
    /// the BPB's hidden-sectors field.
    pub hidden: u32,
}

impl Options {
    /// Windows' default cluster size for a volume of `sectors`.
    pub fn for_size(sectors: u64) -> Self {
        let gb = sectors >> 21;
        let spc = match gb {
            0..8 => 8,
            8..16 => 16,
            16..32 => 32,
            _ => 64,
        };
        Options { spc, fat16: false, label: *b"NO NAME    ", serial: 0x1234_5678, hidden: 0 }
    }
}

fn put16(b: &mut [u8], at: usize, v: u16) {
    b[at..at + 2].copy_from_slice(&v.to_le_bytes());
}
fn put32(b: &mut [u8], at: usize, v: u32) {
    b[at..at + 4].copy_from_slice(&v.to_le_bytes());
}

fn zero<D: BlockDevice>(dev: &mut D, first: u64, count: u64) -> Result<()> {
    let chunk = vec![0u8; 64 * SECTOR];
    let mut done = 0;
    while done < count {
        let n = (count - done).min(64);
        dev.write(first + done, &chunk[..n as usize * SECTOR])?;
        done += n;
    }
    Ok(())
}

/// Format the whole device. `Error::Invalid` when the cluster size does
/// not give a cluster count the chosen type allows.
pub fn format<D: BlockDevice>(dev: &mut D, o: &Options) -> Result<()> {
    let total = dev.sectors().min(u32::MAX as u64);
    let spc = o.spc as u64;
    if spc == 0 || !o.spc.is_power_of_two() || spc > 128 {
        return Err(Error::Invalid);
    }
    let (reserved, root_sectors, entry) = if o.fat16 { (4u64, 32u64, 2u64) } else { (32, 0, 4) };
    let fats = 2u64;
    let fat_len = ((total.saturating_sub(reserved + root_sectors)) / spc + 2).saturating_mul(entry).div_ceil(SECTOR as u64);
    let data_start = reserved + fats * fat_len + root_sectors;
    if data_start >= total {
        return Err(Error::Invalid);
    }
    let clusters = (total - data_start) / spc;
    let ok = if o.fat16 { (4085..65525).contains(&clusters) } else { (65525..0x0FFF_FFF5).contains(&clusters) };
    if !ok {
        return Err(Error::Invalid);
    }

    let mut b = [0u8; SECTOR];
    b[..3].copy_from_slice(&[0xEB, if o.fat16 { 0x3C } else { 0x58 }, 0x90]);
    b[3..11].copy_from_slice(b"MSWIN4.1");
    put16(&mut b, 11, SECTOR as u16);
    b[13] = o.spc;
    put16(&mut b, 14, reserved as u16);
    b[16] = fats as u8;
    put16(&mut b, 17, if o.fat16 { 512 } else { 0 });
    if total < 0x10000 {
        put16(&mut b, 19, total as u16);
    } else {
        put32(&mut b, 32, total as u32);
    }
    b[21] = 0xF8;
    put16(&mut b, 24, 63);
    put16(&mut b, 26, 255);
    put32(&mut b, 28, o.hidden);
    let ext = if o.fat16 {
        put16(&mut b, 22, fat_len as u16);
        36
    } else {
        put32(&mut b, 36, fat_len as u32);
        put32(&mut b, 44, 2); // root cluster
        put16(&mut b, 48, 1); // FSInfo
        put16(&mut b, 50, 6); // backup boot sector
        64
    };
    b[ext] = 0x80;
    b[ext + 2] = 0x29;
    put32(&mut b, ext + 3, o.serial);
    b[ext + 7..ext + 18].copy_from_slice(&o.label);
    b[ext + 18..ext + 26].copy_from_slice(if o.fat16 { b"FAT16   " } else { b"FAT32   " });
    b[510] = 0x55;
    b[511] = 0xAA;

    zero(dev, 0, data_start + if o.fat16 { 0 } else { spc })?;
    dev.write(0, &b)?;
    if !o.fat16 {
        dev.write(6, &b)?;
        let mut fsinfo = [0u8; SECTOR];
        put32(&mut fsinfo, 0, 0x4161_5252);
        put32(&mut fsinfo, 484, 0x6141_7272);
        put32(&mut fsinfo, 488, clusters as u32 - 1);
        put32(&mut fsinfo, 492, 3);
        put32(&mut fsinfo, 508, 0xAA55_0000);
        dev.write(1, &fsinfo)?;
        dev.write(7, &fsinfo)?;
    }
    // The first FAT sector: media and end marks (FAT[1] with the clean
    // and no-error bits set), and FAT32's root directory's cluster.
    let mut f = [0u8; SECTOR];
    if o.fat16 {
        put16(&mut f, 0, 0xFFF8);
        put16(&mut f, 2, 0xFFFF);
    } else {
        put32(&mut f, 0, 0x0FFF_FFF8);
        put32(&mut f, 4, 0x0FFF_FFFF);
        put32(&mut f, 8, 0x0FFF_FFFF);
    }
    for i in 0..fats {
        dev.write(reserved + i * fat_len, &f)?;
    }
    // A label entry in the root, as Windows writes one.
    if &o.label != b"NO NAME    " {
        let mut s = [0u8; SECTOR];
        s[..11].copy_from_slice(&o.label);
        s[11] = 0x08;
        dev.write(reserved + fats * fat_len, &s)?;
    }
    dev.flush()
}
