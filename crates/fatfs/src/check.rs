//! Bounded, read-only FAT checks and an offline-authored boot CRC manifest.
//! CRCs detect accidental damage; they are not authentication.
use crate::{
    BlockDevice, Error, Part, Result, SECTOR,
    crc::{crc32, update},
    layout::{Extent, Layout},
};
use alloc::{format, string::String, vec, vec::Vec};

pub const MANIFEST_AT: [u64; 2] = [8, 1024];
pub const MAX_FILES: usize = 511;
pub const ERROR_AT: [u64; 2] = [3, 4];
pub const MAX_CLUSTERS: u32 = 8 * 1024 * 1024;
fn u16at(b: &[u8], n: usize) -> u16 {
    u16::from_le_bytes(b[n..n + 2].try_into().unwrap())
}
fn u32at(b: &[u8], n: usize) -> u32 {
    u32::from_le_bytes(b[n..n + 4].try_into().unwrap())
}
fn u64at(b: &[u8], n: usize) -> u64 {
    u64::from_le_bytes(b[n..n + 8].try_into().unwrap())
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct BootFile {
    pub name: String,
    pub primary: Extent,
    pub spare: Extent,
    pub len: u32,
    pub crc: u32,
}
impl BootFile {
    fn encode(&self) -> Result<[u8; SECTOR]> {
        if self.name.is_empty() || self.name.len() > 191 || self.name.as_bytes().contains(&0) {
            return Err(Error::Invalid);
        }
        let mut b = [0; SECTOR];
        b[..self.name.len()].copy_from_slice(self.name.as_bytes());
        for (at, e) in [(192, self.primary), (208, self.spare)] {
            b[at..at + 8].copy_from_slice(&e.first.to_le_bytes());
            b[at + 8..at + 16].copy_from_slice(&e.count.to_le_bytes());
        }
        b[224..228].copy_from_slice(&self.len.to_le_bytes());
        b[228..232].copy_from_slice(&self.crc.to_le_bytes());
        let crc = crc32(&b[..508]);
        b[508..].copy_from_slice(&crc.to_le_bytes());
        Ok(b)
    }
    fn decode(b: &[u8; SECTOR], l: Layout) -> Option<Self> {
        if crc32(&b[..508]) != u32at(b, 508) || b[232..508].iter().any(|v| *v != 0) {
            return None;
        }
        let n = b[..192].iter().position(|v| *v == 0)?;
        if n == 0 || b[n..192].iter().any(|v| *v != 0) {
            return None;
        }
        let name = core::str::from_utf8(&b[..n]).ok()?;
        if name
            .split('/')
            .any(|s| s.is_empty() || s == "." || s == "..")
        {
            return None;
        }
        let primary = Extent {
            first: u64at(b, 192),
            count: u64at(b, 200),
        };
        let spare = Extent {
            first: u64at(b, 208),
            count: u64at(b, 216),
        };
        let len = u32at(b, 224);
        if len == 0 || primary.count != (len as u64).div_ceil(512) || primary.count != spare.count {
            return None;
        }
        for e in [primary, spare] {
            if !l.boot.contains(e.first, e.count)
                || [l.slots[0], l.slots[1], l.state, l.recovery]
                    .iter()
                    .any(|x| overlap(e, *x))
            {
                return None;
            }
        }
        if overlap(primary, spare) {
            return None;
        }
        Some(Self {
            name: name.into(),
            primary,
            spare,
            len,
            crc: u32at(b, 228),
        })
    }
}
fn overlap(a: Extent, b: Extent) -> bool {
    a.first < b.end().unwrap_or(0) && b.first < a.end().unwrap_or(0)
}
/// Offline provisioning only. Runtime never changes the manifest or spare.
pub fn write_manifest<D: BlockDevice>(d: &mut D, l: Layout, files: &[BootFile]) -> Result<()> {
    if files.is_empty() || files.len() > MAX_FILES {
        return Err(Error::TooBig);
    }
    let mut rows = Vec::new();
    let mut sum = 0;
    for f in files {
        let b = f.encode()?;
        sum = update(sum, &b);
        rows.push(b);
    }
    let mut h = [0; SECTOR];
    h[..8].copy_from_slice(b"IHVCRC03");
    h[8..16].copy_from_slice(&l.id.to_le_bytes());
    h[16..20].copy_from_slice(&(rows.len() as u32).to_le_bytes());
    h[20..24].copy_from_slice(&sum.to_le_bytes());
    let crc = crc32(&h[..508]);
    h[508..].copy_from_slice(&crc.to_le_bytes());
    for at in MANIFEST_AT {
        for (i, b) in rows.iter().enumerate() {
            d.write(at + 1 + i as u64, b)?;
        }
        d.write(at, &h)?;
    }
    d.flush()
}
fn manifest_copy<D: BlockDevice>(d: &mut D, l: Layout, at: u64) -> Result<Vec<BootFile>> {
    let mut h = [0; SECTOR];
    d.read(at, &mut h)?;
    if &h[..8] != b"IHVCRC03"
        || u64at(&h, 8) != l.id
        || crc32(&h[..508]) != u32at(&h, 508)
        || h[24..508].iter().any(|v| *v != 0)
    {
        return Err(Error::Corrupt);
    }
    let n = u32at(&h, 16) as usize;
    if n == 0 || n > MAX_FILES {
        return Err(Error::Corrupt);
    }
    let mut files = Vec::new();
    let mut sum = 0;
    for i in 0..n {
        let mut b = [0; SECTOR];
        d.read(at + 1 + i as u64, &mut b)?;
        sum = update(sum, &b);
        let f = BootFile::decode(&b, l).ok_or(Error::Corrupt)?;
        if files.iter().any(|o: &BootFile| {
            o.name.eq_ignore_ascii_case(&f.name)
                || [o.primary, o.spare]
                    .iter()
                    .any(|e| overlap(*e, f.primary) || overlap(*e, f.spare))
        }) {
            return Err(Error::Corrupt);
        }
        files.push(f);
    }
    if sum != u32at(&h, 20) {
        return Err(Error::Corrupt);
    }
    Ok(files)
}
pub fn manifest<D: BlockDevice>(d: &mut D, l: Layout) -> Result<(Vec<BootFile>, bool)> {
    let a = manifest_copy(d, l, MANIFEST_AT[0]);
    let b = manifest_copy(d, l, MANIFEST_AT[1]);
    match (a, b) {
        (Ok(a), Ok(b)) if a == b => Ok((a, false)),
        (Ok(a), Err(Error::Corrupt)) | (Err(Error::Corrupt), Ok(a)) => Ok((a, true)),
        (Err(Error::Io), _) | (_, Err(Error::Io)) => Err(Error::Io),
        _ => Err(Error::Corrupt),
    }
}
pub fn extent_crc<D: BlockDevice>(d: &mut D, e: Extent, len: u32) -> Result<u32> {
    if len as u64 > e.count * 512 {
        return Err(Error::Corrupt);
    }
    let mut sum = 0;
    let mut left = len as usize;
    let mut b = [0; 16384];
    let mut at = e.first;
    while left > 0 {
        let n = left.min(b.len());
        let sectors = n.div_ceil(512);
        d.read(at, &mut b[..sectors * 512])?;
        sum = update(sum, &b[..n]);
        left -= n;
        at += sectors as u64;
    }
    Ok(sum)
}
/// A write intent is persisted BEFORE touching a target. A failed/torn/uncertain
/// operation leaves this record for the next boot; never try an error-log write
/// after the device has failed. Even a torn intent is treated as suspect.
pub fn last_error<D: BlockDevice>(d: &mut D) -> Result<bool> {
    let mut b = [0; SECTOR];
    for at in ERROR_AT {
        d.read(at, &mut b)?;
        if b.iter().any(|v| *v != 0) {
            return Ok(true);
        }
    }
    Ok(false)
}
pub(crate) fn intent<D: BlockDevice>(d: &mut D, active: bool) -> Result<()> {
    let mut b = [0; SECTOR];
    if active {
        b[..8].copy_from_slice(b"IHVERR03");
        b[8] = 1;
        let sum = crc32(&b[..508]);
        b[508..].copy_from_slice(&sum.to_le_bytes());
    }
    for at in ERROR_AT {
        d.write(at, &b)?;
        d.flush()?;
        let mut c = [0; SECTOR];
        d.read(at, &mut c)?;
        if c != b {
            return Err(Error::Verify);
        }
    }
    Ok(())
}

#[derive(Clone, Copy, Debug)]
pub struct Geometry {
    pub extent: Extent,
    pub fat32: bool,
    pub spc: u32,
    pub fats: u64,
    pub fat_len: u64,
    pub data: u64,
    pub clusters: u32,
    pub root: u32,
    pub root16: u64,
    pub root_sectors: u32,
    pub dirty: bool,
}
impl Geometry {
    pub fn read<D: BlockDevice>(d: &mut D, e: Extent) -> Result<Self> {
        let mut b = [0; SECTOR];
        d.read(e.first, &mut b)?;
        if b[510..] != [0x55, 0xaa]
            || u16at(&b, 11) != 512
            || b[13] == 0
            || !b[13].is_power_of_two()
            || b[13] > 128
            || b[16] != 2
        {
            return Err(Error::Corrupt);
        }
        let spc = b[13] as u32;
        let reserved = u16at(&b, 14) as u64;
        let total = if u16at(&b, 19) != 0 {
            u16at(&b, 19) as u64
        } else {
            u32at(&b, 32) as u64
        };
        let fat_len = if u16at(&b, 22) != 0 {
            u16at(&b, 22) as u64
        } else {
            u32at(&b, 36) as u64
        };
        let root_sectors = (u16at(&b, 17) as u32 * 32).div_ceil(512);
        let start = reserved + 2 * fat_len + root_sectors as u64;
        if reserved == 0 || fat_len == 0 || total != e.count || start >= total {
            return Err(Error::Corrupt);
        }
        let clusters = ((total - start) / spc as u64) as u32;
        let fat32 = clusters >= 65525;
        if !(4085..=MAX_CLUSTERS).contains(&clusters) {
            return Err(Error::Unsupported);
        }
        if fat_len * 512 / (if fat32 { 4 } else { 2 }) < clusters as u64 + 2
            || fat32
                && (u16at(&b, 22) != 0
                    || u16at(&b, 17) != 0
                    || u16at(&b, 40) != 0
                    || u16at(&b, 42) != 0)
        {
            return Err(Error::Corrupt);
        }
        let root = if fat32 { u32at(&b, 44) } else { 0 };
        if fat32 && !(2..clusters + 2).contains(&root) {
            return Err(Error::Corrupt);
        }
        Ok(Self {
            extent: e,
            fat32,
            spc,
            fats: e.first + reserved,
            fat_len,
            data: e.first + start,
            clusters,
            root,
            root16: e.first + reserved + 2 * fat_len,
            root_sectors,
            dirty: b[if fat32 { 65 } else { 37 }] & 1 != 0,
        })
    }
    pub fn mirrors<D: BlockDevice>(&self, d: &mut D) -> Result<bool> {
        let mut a = [0; 16384];
        let mut b = a;
        let mut at = 0;
        while at < self.fat_len {
            let n = (self.fat_len - at).min(32) as usize * 512;
            d.read(self.fats + at, &mut a[..n])?;
            d.read(self.fats + self.fat_len + at, &mut b[..n])?;
            if a[..n] != b[..n] {
                return Ok(false);
            }
            at += (n / 512) as u64;
        }
        Ok(true)
    }
    pub fn dirty<D: BlockDevice>(&self, d: &mut D) -> Result<bool> {
        let mut dirty = self.dirty;
        for i in 0..2 {
            let mut b = [0; SECTOR];
            d.read(self.fats + i * self.fat_len, &mut b)?;
            dirty |= if self.fat32 {
                u32at(&b, 4) & 0x0c000000 != 0x0c000000
            } else {
                u16at(&b, 2) & 0xc000 != 0xc000
            };
        }
        Ok(dirty)
    }
}
#[derive(Default, Debug)]
pub struct Quick {
    pub problems: Vec<String>,
    pub files: Vec<BootFile>,
    pub bad_files: Vec<usize>,
    pub last_error: bool,
}
impl Quick {
    pub fn clean(&self) -> bool {
        self.problems.is_empty()
    }
}
pub fn quick<D: BlockDevice>(d: &mut D, l: Layout) -> Result<Quick> {
    let mut q = Quick::default();
    let mut bundle = [0; SECTOR];
    d.read(l.state.first - 1, &mut bundle)?;
    if bundle != l.encode() {
        q.problems
            .push("boot bundle descriptor differs from layout".into());
    }
    q.last_error = last_error(d)? || crate::card::journal_pending(d, l)?;
    if q.last_error {
        q.problems
            .push("last card write failed or was interrupted".into());
    }
    for (label, e) in [("boot", l.boot), ("data", l.data)] {
        match Geometry::read(d, e) {
            Ok(g) => {
                if !g.mirrors(d)? {
                    q.problems.push(format!("{label}: FAT copies differ"));
                }
                if g.dirty(d)? {
                    q.problems.push(format!("{label}: volume dirty"));
                }
            }
            Err(Error::Io) => return Err(Error::Io),
            Err(e) => q.problems.push(format!("{label}: {}", e.describe())),
        }
    }
    match manifest(d, l) {
        Ok((files, degraded)) => {
            q.files = files;
            if degraded {
                q.problems
                    .push("boot CRC manifest has a damaged copy".into());
            }
        }
        Err(Error::Io) => return Err(Error::Io),
        Err(_) => q
            .problems
            .push("boot CRC manifest missing or damaged; offline reflash required".into()),
    }
    for (i, f) in q.files.iter().enumerate() {
        if extent_crc(d, f.primary, f.len)? != f.crc {
            q.bad_files.push(i);
            q.problems.push(format!("boot file CRC: {}", f.name));
        }
    }
    // Verify the names, sizes and allocation the firmware actually follows,
    // separately from the raw CRCs (which remain useful if the FAT is broken).
    if !q.files.is_empty() {
        let mounted = crate::fat::Fat::mount(Part {
            dev: &mut *d,
            first: l.boot.first,
            count: l.boot.count,
        });
        let mut f = match mounted {
            Ok(f) => f,
            Err(Error::Io) => return Err(Error::Io),
            Err(_) => {
                q.problems.push("boot FAT cannot be mounted".into());
                return Ok(q);
            }
        };
        for b in &q.files {
            let valid = f.stat(&b.name).and_then(|s| {
                if s.dir || s.size != b.len as u64 {
                    return Err(Error::Corrupt);
                }
                let e = f.contiguous_file_extent(&b.name)?;
                if e.first + l.boot.first != b.primary.first || e.count != b.primary.count {
                    return Err(Error::Corrupt);
                }
                Ok(())
            });
            if let Err(e) = valid {
                if e == Error::Io {
                    return Err(e);
                }
                q.problems
                    .push(format!("boot file directory/allocation: {}", b.name));
            }
        }
    }
    Ok(q)
}

/// Inspection cannot acquire a write or poison capability on its caller.
pub struct ReadOnly<D>(pub D);
impl<D: BlockDevice> BlockDevice for ReadOnly<D> {
    fn sectors(&self) -> u64 {
        self.0.sectors()
    }
    fn read(&mut self, lba: u64, b: &mut [u8]) -> Result<()> {
        self.0.read(lba, b)
    }
    fn write(&mut self, _: u64, _: &[u8]) -> Result<()> {
        Err(Error::ReadOnly)
    }
}

#[derive(Clone, Debug, Default)]
pub struct Scan {
    pub problems: Vec<String>,
    pub lost: Vec<u32>,
    pub files: u32,
}
impl Scan {
    pub fn consistent(&self) -> bool {
        self.problems.is_empty() && self.lost.is_empty()
    }
    fn problem(&mut self, s: &str) {
        if self.problems.len() < 32 {
            self.problems.push(s.into());
        }
    }
}
fn marked(bits: &mut [u8], c: u32) -> bool {
    let at = c as usize / 8;
    let mask = 1 << (c % 8);
    let old = bits[at] & mask != 0;
    bits[at] |= mask;
    old
}
fn chain(g: Geometry, table: &[u32], used: &mut [u8], mut c: u32, s: &mut Scan) -> Vec<u32> {
    let mut out = Vec::new();
    loop {
        if !(2..g.clusters + 2).contains(&c) {
            s.problem("FAT chain points outside volume");
            break;
        }
        if marked(used, c) {
            s.problem("cross-linked or looping FAT chain");
            break;
        }
        out.push(c);
        let next = table[c as usize];
        if next >= if g.fat32 { 0x0ffffff8 } else { 0xfff8 } {
            break;
        }
        if next == 0 || next == 1 || next == if g.fat32 { 0x0ffffff7 } else { 0xfff7 } {
            s.problem("FAT chain enters free/reserved/bad cluster");
            break;
        }
        c = next;
    }
    out
}
impl Geometry {
    pub fn scan<D: BlockDevice>(&self, d: &mut D, copy: usize) -> Result<Scan> {
        if copy > 1 {
            return Err(Error::Invalid);
        }
        let g = *self;
        let mut s = Scan::default();
        let width = if g.fat32 { 4 } else { 2 };
        let n = g.clusters as usize + 2;
        let mut table = Vec::new();
        table.try_reserve_exact(n).map_err(|_| Error::Unsupported)?;
        let mut b = [0; SECTOR];
        let mut at = 0;
        while table.len() < n {
            d.read(g.fats + copy as u64 * g.fat_len + at, &mut b)?;
            for i in (0..512).step_by(width) {
                if table.len() == n {
                    break;
                }
                table.push(if g.fat32 {
                    u32at(&b, i) & 0x0fffffff
                } else {
                    u16at(&b, i) as u32
                });
            }
            at += 1;
        }
        let eoc = if g.fat32 { 0x0ffffff8 } else { 0xfff8 };
        let bad = eoc - 1;
        if table[0] < eoc || (table[1] | if g.fat32 { 0x0c000000 } else { 0xc000 }) < eoc {
            s.problem("FAT reserved entries damaged");
        }
        for &v in &table[2..] {
            if v != 0 && v != bad && v < eoc && !(2..g.clusters + 2).contains(&v) {
                s.problem("invalid FAT entry");
            }
        }
        let mut used = vec![0u8; n.div_ceil(8)];
        // Breadth first, with a global visitation bitmap; bounded even for a
        // directory that points at itself, its parent or a file's clusters.
        let mut dirs = vec![(g.root, 0u32, 0u16)];
        let mut cursor = 0;
        while cursor < dirs.len() {
            let (first, parent, depth) = dirs[cursor];
            cursor += 1;
            if cursor > 65536 || depth > 64 {
                s.problem("directory scan limit exceeded");
                break;
            }
            let clusters = if !g.fat32 && first == 0 {
                Vec::new()
            } else {
                chain(g, &table, &mut used, first, &mut s)
            };
            if clusters.len() as u64 * g.spc as u64 > 4096 {
                s.problem("directory too large");
                continue;
            }
            let mut sectors = Vec::new();
            if !g.fat32 && first == 0 {
                for i in 0..g.root_sectors {
                    sectors.push(g.root16 + i as u64);
                }
            } else {
                for c in clusters {
                    for i in 0..g.spc {
                        sectors.push(g.data + (c - 2) as u64 * g.spc as u64 + i as u64);
                    }
                }
            }
            let mut ended = false;
            let mut lfn = 0u8;
            let mut lfn_sum = 0u8;
            let mut names = alloc::collections::BTreeSet::new();
            let mut slots = 0;
            for sector in sectors {
                d.read(sector, &mut b)?;
                for e in b.chunks_exact(32) {
                    slots += 1;
                    if slots > 65536 {
                        s.problem("directory too large");
                        ended = true;
                        break;
                    }
                    if ended {
                        continue;
                    }
                    if e[0] == 0 {
                        if lfn != 0 {
                            s.problem("orphan long filename");
                        }
                        ended = true;
                        continue;
                    }
                    if e[0] == 0xe5 {
                        if lfn != 0 {
                            s.problem("interrupted long filename");
                            lfn = 0;
                        }
                        continue;
                    }
                    if e[11] == 0x0f {
                        let seq = e[0] & 0x1f;
                        if e[0] & 0x40 != 0 {
                            if lfn != 0 {
                                s.problem("overlapping long filename");
                            }
                            lfn = seq;
                            lfn_sum = e[13];
                        }
                        if seq == 0
                            || seq > 20
                            || e[0] & 0xa0 != 0
                            || seq != (lfn & 0x7f)
                            || e[13] != lfn_sum
                            || e[12] != 0
                            || u16at(e, 26) != 0
                        {
                            s.problem("invalid long filename entry");
                        }
                        lfn = seq.saturating_sub(1) | 0x80;
                        continue;
                    }
                    if lfn != 0 {
                        let sum = e[..11]
                            .iter()
                            .fold(0u8, |s, v| s.rotate_right(1).wrapping_add(*v));
                        if lfn != 0x80 || sum != lfn_sum {
                            s.problem("long filename checksum/sequence");
                        }
                        lfn = 0;
                    }
                    if e[11] & 0xc0 != 0
                        || e[12] & !0x18 != 0
                        || e[..11]
                            .iter()
                            .any(|c| *c < 0x20 || b"\"*+,/:;<=>?[\\]|".contains(c))
                    {
                        s.problem("invalid short directory entry");
                    }
                    if !names.insert(e[..11].to_vec()) {
                        s.problem("duplicate directory name");
                    }
                    let c = ((u16at(e, 20) as u32) << 16) | u16at(e, 26) as u32;
                    let size = u32at(e, 28);
                    let dir = e[11] & 0x10 != 0;
                    if e[0] == b'.' {
                        let dot = &e[..11] == b".          ";
                        let dotdot = &e[..11] == b"..         ";
                        if !dir
                            || size != 0
                            || (!dot && !dotdot)
                            || dot && c != first
                            || dotdot && c != parent
                        {
                            s.problem("invalid dot directory entry");
                        }
                        continue;
                    }
                    if e[11] & 8 != 0 {
                        if dir || c != 0 || size != 0 || depth != 0 {
                            s.problem("invalid volume label");
                        }
                        continue;
                    }
                    if dir {
                        if size != 0 || c < 2 || c >= g.clusters + 2 {
                            s.problem("invalid directory cluster/size");
                        } else {
                            dirs.push((c, if first == g.root { 0 } else { first }, depth + 1));
                        }
                    } else {
                        s.files += 1;
                        let count = if c == 0 {
                            0
                        } else {
                            chain(g, &table, &mut used, c, &mut s).len()
                        };
                        let expected = (size as u64).div_ceil(512 * g.spc as u64);
                        if count as u64 != expected {
                            s.problem("directory file size disagrees with FAT chain");
                        }
                    }
                }
            }
            if lfn != 0 && !ended {
                s.problem("unfinished long filename");
            }
        }
        for c in 2..g.clusters + 2 {
            let v = table[c as usize];
            if v != 0 && v != bad && used[c as usize / 8] & (1 << (c % 8)) == 0 {
                s.lost.push(c);
            }
        }
        Ok(s)
    }
}
#[derive(Debug)]
pub struct VolumeReport {
    pub geometry: Option<Geometry>,
    pub copies: [Scan; 2],
    pub mirrors: bool,
    pub dirty: bool,
}
impl VolumeReport {
    pub fn source(&self) -> Option<usize> {
        if self.mirrors {
            None
        } else {
            match (self.copies[0].consistent(), self.copies[1].consistent()) {
                (true, false) => Some(0),
                (false, true) => Some(1),
                _ => None,
            }
        }
    }
    pub fn readable(&self) -> bool {
        self.geometry.is_some()
            && (self.mirrors && self.copies[0].problems.is_empty() || self.source().is_some())
    }
}
pub fn full<D: BlockDevice>(d: &mut D, e: Extent) -> Result<VolumeReport> {
    let g = match Geometry::read(d, e) {
        Ok(g) => g,
        Err(Error::Io) => return Err(Error::Io),
        Err(e) => {
            let mut scan = Scan::default();
            scan.problem(e.describe());
            return Ok(VolumeReport {
                geometry: None,
                copies: [scan.clone(), scan],
                mirrors: false,
                dirty: true,
            });
        }
    };
    let mirrors = g.mirrors(d)?;
    let a = g.scan(d, 0)?;
    let b = if mirrors { a.clone() } else { g.scan(d, 1)? };
    let mut r = VolumeReport {
        geometry: Some(g),
        copies: [a, b],
        mirrors,
        dirty: g.dirty(d)?,
    };
    if g.fat32 {
        let mut boot = [0; SECTOR];
        d.read(e.first, &mut boot)?;
        let backup = u16at(&boot, 50) as u64;
        let info = u16at(&boot, 48) as u64;
        let reserved = g.fats - e.first;
        if backup == 0 || backup >= reserved || info == 0 || info >= reserved || backup == info {
            for s in &mut r.copies {
                s.problem("invalid reserved-sector mapping");
            }
        } else {
            let mut b = [0; SECTOR];
            d.read(e.first + backup, &mut b)?;
            if boot[..65] != b[..65] || boot[66..90] != b[66..90] || b[510..] != [0x55, 0xaa] {
                for s in &mut r.copies {
                    s.problem("boot sector and backup disagree");
                }
            }
            d.read(e.first + info, &mut b)?;
            if u32at(&b, 0) != 0x41615252
                || u32at(&b, 484) != 0x61417272
                || u32at(&b, 508) != 0xaa550000
                || u32at(&b, 488) != u32::MAX && u32at(&b, 488) > g.clusters
            {
                for s in &mut r.copies {
                    s.problem("invalid FAT32 FSInfo");
                }
            }
        }
    }
    Ok(r)
}

/// Read the selected FAT through the normal parser without changing either copy.
struct CopyView<'a, D> {
    dev: &'a mut D,
    g: Geometry,
    copy: usize,
}
impl<D: BlockDevice> BlockDevice for CopyView<'_, D> {
    fn sectors(&self) -> u64 {
        self.dev.sectors()
    }
    fn read(&mut self, at: u64, b: &mut [u8]) -> Result<()> {
        for (i, s) in b.chunks_exact_mut(SECTOR).enumerate() {
            let mut lba = at + i as u64;
            if (self.g.fats..self.g.fats + self.g.fat_len).contains(&lba) {
                lba += self.copy as u64 * self.g.fat_len;
            }
            self.dev.read(lba, s)?;
        }
        Ok(())
    }
    fn write(&mut self, _: u64, _: &[u8]) -> Result<()> {
        Err(Error::ReadOnly)
    }
}
fn boot_mapping<D: BlockDevice>(
    d: &mut D,
    l: Layout,
    q: &Quick,
    g: Geometry,
    copy: usize,
) -> Result<()> {
    let view = CopyView { dev: d, g, copy };
    let mut f = crate::fat::Fat::mount(Part {
        dev: view,
        first: l.boot.first,
        count: l.boot.count,
    })?;
    let mut rescue = f.contiguous_file_extent("RESCUE.BIN")?;
    rescue.first += l.boot.first;
    for b in &q.files {
        let stat = f.stat(&b.name)?;
        let mut e = f.contiguous_file_extent(&b.name)?;
        e.first += l.boot.first;
        if stat.dir
            || stat.size != b.len as u64
            || e != b.primary
            || !rescue.contains(b.spare.first, b.spare.count)
        {
            return Err(Error::Corrupt);
        }
    }
    Ok(())
}
fn verified<D: BlockDevice>(d: &mut D, lba: u64, b: &[u8; SECTOR]) -> Result<()> {
    d.write(lba, b)?;
    d.flush()?;
    let mut c = [0; SECTOR];
    d.read(lba, &mut c)?;
    if &c != b {
        return Err(Error::Verify);
    }
    Ok(())
}
/// Apply ONLY a completely proven repair set. All candidates and spare CRCs
/// are validated before the first write. Never infer a winner from FAT number.
/// Must be called at initial admission on the raw device, before handing out
/// the confined runtime Card. An error ends this attempt; the caller latches.
pub fn repair<D: BlockDevice>(
    d: &mut D,
    l: Layout,
    q: &Quick,
    volumes: &[VolumeReport],
) -> Result<bool> {
    if volumes.len() != 2 || q.files.is_empty() {
        return Err(Error::ReadOnly);
    }
    let mut descriptor = [0; SECTOR];
    d.read(l.state.first - 1, &mut descriptor)?;
    if descriptor != l.encode() {
        return Err(Error::ReadOnly);
    }
    let (files, degraded) = manifest(d, l)?;
    if degraded || files != q.files {
        return Err(Error::ReadOnly);
    }
    for r in volumes {
        if !r.readable() {
            return Err(Error::ReadOnly);
        }
        let g = r.geometry.ok_or(Error::ReadOnly)?;
        if g.dirty || r.dirty && r.source().is_none() {
            return Err(Error::ReadOnly);
        }
        if let Some(src) = r.source() {
            let mut b = [0; SECTOR];
            d.read(g.fats + src as u64 * g.fat_len, &mut b)?;
            let clean = if g.fat32 {
                u32at(&b, 4) & 0x0c000000 == 0x0c000000
            } else {
                u16at(&b, 2) & 0xc000 == 0xc000
            };
            if !clean {
                return Err(Error::ReadOnly);
            }
        }
    }
    let boot = &volumes[0];
    let bg = boot.geometry.unwrap();
    let copy = boot.source().unwrap_or(0);
    if !boot.copies[copy].lost.is_empty() {
        return Err(Error::ReadOnly);
    }
    boot_mapping(d, l, q, bg, copy)?;
    for b in &q.files {
        if extent_crc(d, b.spare, b.len)? != b.crc {
            return Err(Error::ReadOnly);
        }
    }
    // Validate all originals in a pending undo transaction before considering
    // other repairs. Replay is the caller's separate, preflighted operation.
    if crate::card::journal_pending(d, l)? {
        return Err(Error::Dirty);
    }
    let changed = volumes.iter().any(|r| r.source().is_some())
        || !volumes[1].copies[0].lost.is_empty()
        || !q.bad_files.is_empty();
    if !changed {
        return Ok(false);
    }
    intent(d, true)?;
    for r in volumes {
        if let Some(src) = r.source() {
            let g = r.geometry.unwrap();
            let mut b = [0; SECTOR];
            for i in 0..g.fat_len {
                d.read(g.fats + src as u64 * g.fat_len + i, &mut b)?;
                verified(d, g.fats + (1 - src) as u64 * g.fat_len + i, &b)?;
            }
        }
    }
    for &i in &q.bad_files {
        let b = &q.files[i];
        for n in 0..b.primary.count {
            let mut sector = [0; SECTOR];
            d.read(b.spare.first + n, &mut sector)?;
            verified(d, b.primary.first + n, &sector)?;
        }
    }
    let data = &volumes[1];
    let lost = &data.copies[0].lost;
    if data.mirrors && !lost.is_empty() {
        // A torn FAT-sector write can damage neighbours. The existing undo
        // journal protects every data FAT sector, including both copies.
        let g = data.geometry.unwrap();
        let width = if g.fat32 { 4 } else { 2 };
        let mut card = crate::card::Card::open(&mut *d)?;
        card.begin_transaction()?;
        for copy in 0..2 {
            let mut index = 0;
            while index < lost.len() {
                let sector = lost[index] as u64 * width / 512;
                let at = g.fats + copy * g.fat_len + sector;
                let mut b = [0; SECTOR];
                card.read(at, &mut b)?;
                while index < lost.len() && lost[index] as u64 * width / 512 == sector {
                    let off = (lost[index] as u64 * width % 512) as usize;
                    for v in &mut b[off..off + width as usize] {
                        *v = 0;
                    }
                    index += 1;
                }
                card.write(at, &b)?;
            }
        }
        card.end_transaction()?;
    }
    Ok(true)
}
/// Clear only after a successful full recheck. A sticky in-memory error is
/// deliberately never cleared by this routine.
pub fn acknowledge<D: BlockDevice>(d: &mut D) -> Result<()> {
    intent(d, false)
}

/// Whole radio-image CRC, separate from the payload's own record CRCs. The
/// sidecar is published after the image, so a cut never blesses stale bytes.
pub fn image_crc<D: BlockDevice>(f: &mut crate::fat::Fat<D>, path: &str) -> Result<(u32, u32)> {
    let size = f.stat(path)?.size;
    if size == 0 || size > 48 << 20 {
        return Err(Error::Corrupt);
    }
    let mut reader = f.reader(path)?;
    let mut b = [0; 16384];
    let mut at = 0;
    let mut crc = 0;
    while at < size {
        let n = (size - at).min(b.len() as u64) as usize;
        if f.read_file(&mut reader, at, &mut b[..n])? != n {
            return Err(Error::Corrupt);
        }
        crc = update(crc, &b[..n]);
        at += n as u64;
    }
    Ok((size as u32, crc))
}
pub fn seal_image<D: BlockDevice>(f: &mut crate::fat::Fat<D>, path: &str) -> Result<()> {
    let (len, crc) = image_crc(f, path)?;
    let mut b = [0; 20];
    b[..8].copy_from_slice(b"IHVRCRC3");
    b[8..12].copy_from_slice(&len.to_le_bytes());
    b[12..16].copy_from_slice(&crc.to_le_bytes());
    let sum = crc32(&b[..16]);
    b[16..].copy_from_slice(&sum.to_le_bytes());
    f.write_verified(&format!("{path}.crc"), &b)
}
pub fn verify_image<D: BlockDevice>(f: &mut crate::fat::Fat<D>, path: &str) -> Result<bool> {
    let sidecar = format!("{path}.crc");
    let e = match f.stat(&sidecar) {
        Ok(e) => e,
        Err(Error::NotFound) => return Ok(false),
        Err(e) => return Err(e),
    };
    if e.dir || e.size != 20 {
        return Ok(false);
    }
    let mut b = [0; 20];
    if f.read_at(&sidecar, 0, &mut b)? != 20
        || &b[..8] != b"IHVRCRC3"
        || crc32(&b[..16]) != u32at(&b, 16)
    {
        return Ok(false);
    }
    let (len, sum) = image_crc(f, path)?;
    Ok(len == u32at(&b, 8) && sum == u32at(&b, 12))
}

/// Allocation-free loader check. The picker additionally checks directory names
/// and allocation with the full FAT reader. A nonzero result forbids loader
/// writes; it must still try intact fixed banks and immutable recovery.
pub fn quick_fixed<D: BlockDevice>(d: &mut D, l: Layout) -> Result<u32> {
    let mut flags = 0;
    let mut bundle = [0; SECTOR];
    d.read(l.state.first - 1, &mut bundle)?;
    if bundle != l.encode() {
        flags |= 1;
    }
    if last_error(d)? || crate::card::journal_pending(d, l)? {
        flags |= 8;
    }
    for e in [l.boot, l.data] {
        match Geometry::read(d, e) {
            Ok(g) => {
                if !g.mirrors(d)? {
                    flags |= 2;
                }
                if g.dirty(d)? {
                    flags |= 4;
                }
            }
            Err(Error::Io) => return Err(Error::Io),
            Err(_) => flags |= 2,
        }
    }
    let mut headers = [[0; SECTOR]; 2];
    let mut valid = [false; 2];
    for i in 0..2 {
        d.read(MANIFEST_AT[i], &mut headers[i])?;
        let h = &headers[i];
        let n = u32at(h, 16) as usize;
        if &h[..8] != b"IHVCRC03"
            || u64at(h, 8) != l.id
            || crc32(&h[..508]) != u32at(h, 508)
            || n == 0
            || n > MAX_FILES
            || h[24..508].iter().any(|v| *v != 0)
        {
            continue;
        }
        let mut sum = 0;
        let mut good = true;
        for j in 0..n {
            let mut b = [0; SECTOR];
            d.read(MANIFEST_AT[i] + 1 + j as u64, &mut b)?;
            sum = update(sum, &b);
            good &= crc32(&b[..508]) == u32at(&b, 508);
        }
        valid[i] = good && sum == u32at(h, 20);
    }
    if !valid.iter().all(|v| *v) || valid[0] && valid[1] && headers[0] != headers[1] {
        flags |= 1;
    }
    let Some(copy) = valid.iter().position(|v| *v) else {
        return Ok(flags | 1);
    };
    for j in 0..u32at(&headers[copy], 16) {
        let mut b = [0; SECTOR];
        d.read(MANIFEST_AT[copy] + 1 + j as u64, &mut b)?;
        let e = Extent {
            first: u64at(&b, 192),
            count: u64at(&b, 200),
        };
        let len = u32at(&b, 224);
        if len == 0 || e.count != (len as u64).div_ceil(512) || !l.boot.contains(e.first, e.count) {
            flags |= 1;
            continue;
        }
        if extent_crc(d, e, len)? != u32at(&b, 228) {
            flags |= 16;
        }
    }
    Ok(flags)
}
