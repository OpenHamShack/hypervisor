//! FAT16 and FAT32, read and write.
//!
//! Write order, which is what makes a stick pulled out mid-write
//! recoverable rather than wrong (see `cache.rs` for how it is kept):
//!
//! 1. The volume is marked dirty (FAT[1]'s clean bit cleared, and the
//!    boot sector's NT dirty bit set), so a PC checks it if what follows
//!    does not finish.
//! 2. File data goes to newly allocated clusters, written straight to the
//!    device.
//! 3. The FAT: those clusters allocated and chained.
//! 4. Directory entries: the file's size and first cluster.
//! 5. Only then are clusters the entry no longer names (a replaced file's
//!    old chain, a removed file's) freed.
//! 6. FSInfo (free count and hint), and the volume marked clean again.
//!
//! A cut between any two leaves at worst lost clusters, or a chain longer
//! than its file, which `chkdsk`/`fsck.fat` reclaim; never an entry naming
//! clusters that are free or another file's. Replacing a file writes the
//! new one beside the old (copy on write), so a cut leaves one or the
//! other, never a mixture - at the price of needing room for both.
//!
//! A volume that was already dirty when mounted is never marked clean: it
//! was a PC that left it inconsistent, and only a PC's check should say
//! otherwise.

use alloc::string::String;
use alloc::vec;
use alloc::vec::Vec;

use crate::cache::Cache;
use crate::name;
use crate::{BlockDevice, Entry, Error, Result, SECTOR, components};

const ATTR_RO: u8 = 0x01;
const ATTR_VOLUME: u8 = 0x08;
const ATTR_DIR: u8 = 0x10;
const ATTR_ARCHIVE: u8 = 0x20;
const ATTR_LFN: u8 = 0x0F;
/// The most entries a FAT directory may have (2 MB of them).
const MAX_SLOTS: u32 = 65536;
/// Sectors of metadata kept in memory.
const CACHE_SECTORS: usize = 64;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Dir {
    /// FAT16's fixed root directory region.
    Root16,
    Chain(u32),
}

/// A directory slot: in a cluster (0 for FAT16's root region), which
/// sector of it, and which of the sector's 16 entries.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Pos {
    cluster: u32,
    sector: u32,
    index: u32,
}

/// An entry found in a directory: its short entry as on the disk, the
/// name it goes by, and every slot it occupies (long-name parts first).
#[derive(Clone, Debug)]
struct Found {
    raw: [u8; 32],
    name: String,
    slots: Vec<Pos>,
}

impl Found {
    fn pos(&self) -> Pos {
        *self.slots.last().unwrap()
    }
    fn is_dir(&self) -> bool {
        self.raw[11] & ATTR_DIR != 0
    }
    fn cluster(&self) -> u32 {
        (u16::from_le_bytes([self.raw[20], self.raw[21]]) as u32) << 16 | u16::from_le_bytes([self.raw[26], self.raw[27]]) as u32
    }
    fn size(&self) -> u32 {
        u32::from_le_bytes([self.raw[28], self.raw[29], self.raw[30], self.raw[31]])
    }
}

fn set_cluster(e: &mut [u8; 32], c: u32) {
    e[20..22].copy_from_slice(&((c >> 16) as u16).to_le_bytes());
    e[26..28].copy_from_slice(&(c as u16).to_le_bytes());
}

fn u16at(b: &[u8], at: usize) -> u16 {
    u16::from_le_bytes([b[at], b[at + 1]])
}
fn u32at(b: &[u8], at: usize) -> u32 {
    u32::from_le_bytes([b[at], b[at + 1], b[at + 2], b[at + 3]])
}

/// DOS date and time from local seconds since 1970.
pub(crate) fn dos_time(secs: u64) -> (u16, u16) {
    let days = (secs / 86400) as i64;
    let rem = secs % 86400;
    // Civil date from days (Howard Hinnant's algorithm).
    let z = days + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z - era * 146_097;
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let day = (doy - (153 * mp + 2) / 5 + 1) as u16;
    let month = if mp < 10 { mp + 3 } else { mp - 9 } as u16;
    let year = yoe + era * 400 + if month <= 2 { 1 } else { 0 };
    if !(1980..=2107).contains(&year) {
        return (0x21, 0);
    }
    let date = ((year - 1980) as u16) << 9 | month << 5 | day;
    let time = ((rem / 3600) as u16) << 11 | (((rem / 60) % 60) as u16) << 5 | ((rem % 60) / 2) as u16;
    (date, time)
}

/// A read-only file with its cluster cursor. Keep only while the volume
/// is unchanged; no allocation, and offsets remain 64 bit.
#[derive(Clone, Copy)]
pub struct Reader { first: u32, size: u64, cursor: Option<(u32, u32, u32)> }

pub struct Fat<D> {
    dev: D,
    fat32: bool,
    spc: u32,
    /// The FAT that is read (the active one), and its length.
    fat_start: u64,
    fat_len: u64,
    root_start: u64,
    root_sectors: u32,
    root_cluster: u32,
    data_start: u64,
    /// Data clusters; valid numbers are 2..clusters + 2.
    clusters: u32,
    fsinfo: Option<u64>,
    free: Option<u32>,
    next_free: u32,
    cache: Cache,
    /// The last cluster found by position in a file: (first cluster,
    /// index, cluster). A file read front to back then walks its chain
    /// once, not once per read.
    cursor: Option<(u32, u32, u32)>,
    stamp: (u16, u16),
    /// Dirty when mounted: never marked clean by us.
    was_dirty: bool,
    /// Network data shares a boot volume: never rewrite its BPB or FAT[1].
    state_marks: bool,
    /// We have marked it dirty and not yet clean again.
    marked: bool,
    /// When the operation's first change was about to be made: sectors
    /// written back by then, the free count and the allocation hint.
    undo: (u64, Option<u32>, u32),
}

impl<D: BlockDevice> Fat<D> {
    pub fn mount(mut dev: D) -> Result<Self> {
        let mut b = [0u8; SECTOR];
        dev.read(0, &mut b)?;
        if u16at(&b, 510) != 0xAA55 {
            return Err(Error::Corrupt);
        }
        if u16at(&b, 11) != SECTOR as u16 {
            return Err(Error::Unsupported);
        }
        let spc = b[13] as u32;
        let reserved = u16at(&b, 14) as u64;
        let fats = b[16] as u64;
        let root_entries = u16at(&b, 17) as u32;
        let total = if u16at(&b, 19) != 0 { u16at(&b, 19) as u64 } else { u32at(&b, 32) as u64 };
        let fat_len = if u16at(&b, 22) != 0 { u16at(&b, 22) as u64 } else { u32at(&b, 36) as u64 };
        if spc == 0 || !spc.is_power_of_two() || reserved == 0 || !(1..=4).contains(&fats) || fat_len == 0 {
            return Err(Error::Corrupt);
        }
        if total > dev.sectors() {
            return Err(Error::Corrupt);
        }
        let root_sectors = (root_entries * 32).div_ceil(SECTOR as u32);
        let data_start = reserved + fats * fat_len + root_sectors as u64;
        if data_start >= total {
            return Err(Error::Corrupt);
        }
        let clusters = ((total - data_start) / spc as u64).min(0x0FFF_FFF5) as u32;
        if clusters < 4085 {
            // FAT12: floppies and the smallest cards, not sticks.
            return Err(Error::Unsupported);
        }
        let fat32 = clusters >= 65525;
        let entry_bytes = if fat32 { 4 } else { 2 };
        if fat_len * SECTOR as u64 / entry_bytes < clusters as u64 + 2 {
            return Err(Error::Corrupt);
        }
        let (mut active, mut mirrored, mut root_cluster, mut fsinfo) = (0u64, true, 0u32, None);
        if fat32 {
            if root_entries != 0 || u16at(&b, 22) != 0 || u16at(&b, 42) != 0 {
                return Err(Error::Corrupt);
            }
            let flags = u16at(&b, 40);
            if flags & 0x80 != 0 {
                mirrored = false;
                active = (flags & 0x0F) as u64;
                if active >= fats {
                    return Err(Error::Corrupt);
                }
            }
            root_cluster = u32at(&b, 44);
            if root_cluster < 2 || root_cluster >= clusters + 2 {
                return Err(Error::Corrupt);
            }
            let at = u16at(&b, 48) as u64;
            if at >= 1 && at < reserved {
                fsinfo = Some(at);
            }
        } else if root_entries == 0 {
            return Err(Error::Corrupt);
        }
        let fat_start = reserved + active * fat_len;
        let copies = if mirrored { (0..fats).map(|i| reserved + i * fat_len).collect() } else { vec![fat_start] };
        let nt_dirty = b[if fat32 { 65 } else { 37 }] & 1 != 0;
        let mut fs = Fat {
            dev,
            fat32,
            spc,
            fat_start,
            fat_len,
            root_start: reserved + fats * fat_len,
            root_sectors,
            root_cluster,
            data_start,
            clusters,
            fsinfo: None,
            free: None,
            next_free: 2,
            cache: Cache::new(CACHE_SECTORS, fat_start, fat_len, copies),
            cursor: None,
            stamp: (0x21, 0),
            was_dirty: false,
            state_marks: true,
            marked: false,
            undo: (0, None, 2),
        };
        let clean_bit = if fat32 { 0x0800_0000 } else { 0x8000 };
        fs.was_dirty = nt_dirty || fs.fat_raw(1)? & clean_bit == 0;
        if let Some(at) = fsinfo {
            let mut s = [0u8; SECTOR];
            fs.dev.read(at, &mut s)?;
            if u32at(&s, 0) == 0x4161_5252 && u32at(&s, 484) == 0x6141_7272 && u32at(&s, 508) == 0xAA55_0000 {
                fs.fsinfo = Some(at);
                let (free, next) = (u32at(&s, 488), u32at(&s, 492));
                // A count left by an unclean unmount may be wrong; it is
                // counted afresh when wanted rather than refusing writes
                // on its word.
                if free <= clusters && !fs.was_dirty {
                    fs.free = Some(free);
                }
                if (2..clusters + 2).contains(&next) {
                    fs.next_free = next;
                }
            }
        }
        Ok(fs)
    }

    pub fn kind_name(&self) -> &'static str {
        if self.fat32 { "FAT32" } else { "FAT16" }
    }

    /// Whether the volume was dirty (not cleanly unmounted) when mounted.
    pub fn was_dirty(&self) -> bool {
        self.was_dirty
    }

    /// Do not write boot-sector/FAT[1] clean flags for data on a boot volume.
    /// Recount free clusters: FSInfo can be stale after an interrupted write.
    pub fn preserve_boot_state(&mut self) {
        self.state_marks = false;
        self.free = None;
    }

    pub fn device(&mut self) -> &mut D {
        &mut self.dev
    }

    /// The device back, for unmounting. Call `flush` first: changes still
    /// in the cache are dropped.
    pub fn into_device(self) -> D {
        self.dev
    }

    pub fn set_time(&mut self, local_secs: u64) {
        self.stamp = dos_time(local_secs);
    }

    fn cluster_bytes(&self) -> u64 {
        self.spc as u64 * SECTOR as u64
    }

    pub fn total_bytes(&self) -> u64 {
        self.clusters as u64 * self.cluster_bytes()
    }

    pub fn free_bytes(&mut self) -> Result<u64> {
        if self.free.is_none() {
            let mut free = 0;
            let per = SECTOR as u32 / if self.fat32 { 4 } else { 2 };
            let mut c = 0u32;
            while c < self.clusters + 2 {
                let lba = self.fat_start + (c / per) as u64;
                let s = self.cache.read(&mut self.dev, lba)?;
                for k in 0..per {
                    let n = c + k;
                    if n < 2 || n >= self.clusters + 2 {
                        continue;
                    }
                    let v = if self.fat32 { u32at(s, k as usize * 4) & 0x0FFF_FFFF } else { u16at(s, k as usize * 2) as u32 };
                    free += (v == 0) as u32;
                }
                c += per;
            }
            self.free = Some(free);
        }
        Ok(self.free.unwrap_or(0) as u64 * self.cluster_bytes())
    }

    fn valid(&self, c: u32) -> bool {
        c >= 2 && c < self.clusters + 2
    }

    /// Callers pass valid clusters; one that is not (from a corrupt entry
    /// that slipped past the checks) maps past any device's end, so it
    /// reads as an I/O error rather than wrapping onto real sectors.
    fn cluster_lba(&self, c: u32) -> u64 {
        match (c as u64).checked_sub(2) {
            Some(n) if c < self.clusters + 2 => self.data_start + n * self.spc as u64,
            _ => u64::MAX >> 1,
        }
    }

    fn fat_raw(&mut self, c: u32) -> Result<u32> {
        let (bytes, per) = if self.fat32 { (4, 128) } else { (2, 256) };
        let lba = self.fat_start + (c / per) as u64;
        if lba >= self.fat_start + self.fat_len {
            return Err(Error::Corrupt);
        }
        let s = self.cache.read(&mut self.dev, lba)?;
        let at = (c % per) as usize * bytes;
        Ok(if self.fat32 { u32at(s, at) } else { u16at(s, at) as u32 })
    }

    fn set_fat_raw(&mut self, c: u32, v: u32) -> Result<()> {
        let (bytes, per) = if self.fat32 { (4, 128) } else { (2, 256) };
        let lba = self.fat_start + (c / per) as u64;
        let s = self.cache.modify(&mut self.dev, lba)?;
        let at = (c % per) as usize * bytes;
        if self.fat32 {
            s[at..at + 4].copy_from_slice(&v.to_le_bytes());
        } else {
            s[at..at + 2].copy_from_slice(&(v as u16).to_le_bytes());
        }
        Ok(())
    }

    fn eoc(&self) -> u32 {
        if self.fat32 { 0x0FFF_FFFF } else { 0xFFFF }
    }

    fn entry(&mut self, c: u32) -> Result<u32> {
        let v = self.fat_raw(c)?;
        Ok(if self.fat32 { v & 0x0FFF_FFFF } else { v })
    }

    /// FAT32's top four bits are reserved and kept as found.
    fn set_entry(&mut self, c: u32, v: u32) -> Result<()> {
        let v = if self.fat32 { self.fat_raw(c)? & 0xF000_0000 | v & 0x0FFF_FFFF } else { v };
        self.set_fat_raw(c, v)
    }

    /// The cluster after `c` in its chain; None at the end. Anything that
    /// is neither a cluster nor an end mark (free, bad, out of range) in
    /// the middle of a chain is corruption.
    fn next(&mut self, c: u32) -> Result<Option<u32>> {
        let v = self.entry(c)?;
        let end = if self.fat32 { 0x0FFF_FFF8 } else { 0xFFF8 };
        if v >= end {
            return Ok(None);
        }
        if !self.valid(v) {
            return Err(Error::Corrupt);
        }
        Ok(Some(v))
    }

    /// The `index`th cluster of the chain from `first`.
    fn cluster_at(&mut self, first: u32, index: u32) -> Result<u32> {
        let (mut c, mut i) = match self.cursor {
            Some((f, ci, cc)) if f == first && ci <= index => (cc, ci),
            _ => (first, 0),
        };
        if !self.valid(c) {
            return Err(Error::Corrupt);
        }
        while i < index {
            c = self.next(c)?.ok_or(Error::Corrupt)?;
            i += 1;
        }
        self.cursor = Some((first, index, c));
        Ok(c)
    }

    /// Mark the volume dirty before the first change of an operation.
    fn begin(&mut self) -> Result<()> {
        if self.marked {
            return Ok(());
        }
        self.dev.begin_transaction()?;
        self.marked = true;
        if self.state_marks {
            self.set_state(false)?;
            self.cache.flush(&mut self.dev)?;
        }
        self.undo = (self.cache.written, self.free, self.next_free);
        Ok(())
    }

    fn set_state(&mut self, clean: bool) -> Result<()> {
        let bit = if self.fat32 { 0x0800_0000 } else { 0x8000 };
        let v = self.fat_raw(1)?;
        self.set_fat_raw(1, if clean { v | bit } else { v & !bit })?;
        let at = if self.fat32 { 65 } else { 37 };
        let boot = self.cache.modify(&mut self.dev, 0)?;
        if clean {
            boot[at] &= !1;
        } else {
            boot[at] |= 1;
        }
        Ok(())
    }

    /// End an operation: write everything back in order, FSInfo, and the
    /// clean mark. After an I/O error nothing more is written and the
    /// cache is dropped: the volume stays marked dirty, as it should.
    fn finish<T>(&mut self, r: Result<T>) -> Result<T> {
        if matches!(r, Err(Error::Io | Error::Verify | Error::WriteLocked | Error::JournalFull | Error::Corrupt)) {
            self.dev.poison();
            self.cache.clear();
            self.cursor = None;
            self.free = None;
            self.marked = false;
            return r;
        }
        if r.is_err() && self.marked {
            // A journal can undo cache evictions as well as buffered changes.
            // In particular, ENOSPC must not commit orphaned allocation chains.
            self.cache.clear();
            self.cursor=None;
            match self.dev.abort_transaction() {
                Ok(true) => {
                    self.free=self.undo.1;
                    self.next_free=self.undo.2;
                    self.marked=false;
                    return r;
                },
                Ok(false) => {},
                Err(e) => {self.dev.poison();self.marked=false;return Err(e);},
            }
        }
        if r.is_err() {
            // Refused part way (a full directory after the data was
            // written, say): what is not on the disk yet is dropped, so
            // clusters allocated for it are not left lost. If none of the
            // operation's changes had been written back, the free count
            // and hint from before it are right again; otherwise the count
            // is unknown and will be counted afresh (FSInfo says so).
            self.cache.clear();
            self.cursor = None;
            let (written, free, next) = self.undo;
            if self.marked && self.cache.written == written {
                self.free = free;
                self.next_free = next;
            } else if self.marked {
                self.free = None;
            }
        }
        let done = (|| {
            self.cache.flush(&mut self.dev)?;
            if !self.marked {
                return Ok(());
            }
            if let Some(at) = self.fsinfo {
                let free = self.free.unwrap_or(0xFFFF_FFFF);
                let next = self.next_free;
                let s = self.cache.modify(&mut self.dev, at)?;
                s[488..492].copy_from_slice(&free.to_le_bytes());
                s[492..496].copy_from_slice(&next.to_le_bytes());
            }
            if self.state_marks && !self.was_dirty {
                self.set_state(true)?;
            }
            self.cache.flush(&mut self.dev)?;
            self.dev.end_transaction()?;
            self.marked = false;
            Ok(())
        })();
        match done {
            Ok(()) => r,
            Err(e) => {
                self.dev.poison();
                self.cache.clear();
                self.marked = false;
                Err(e)
            }
        }
    }

    /// Everything durable: what `eject` does.
    pub fn flush(&mut self) -> Result<()> {
        let r = self.finish(Ok(()));
        r.and_then(|_| self.dev.flush())
    }

    // Directories.

    fn first_pos(&self, dir: Dir) -> Pos {
        match dir {
            Dir::Root16 => Pos { cluster: 0, sector: 0, index: 0 },
            Dir::Chain(c) => Pos { cluster: c, sector: 0, index: 0 },
        }
    }

    fn pos_lba(&self, p: Pos) -> u64 {
        if p.cluster == 0 { self.root_start + p.sector as u64 } else { self.cluster_lba(p.cluster) + p.sector as u64 }
    }

    /// The slot after `p`; None at the end of the directory.
    fn next_pos(&mut self, p: Pos) -> Result<Option<Pos>> {
        if p.index + 1 < 16 {
            return Ok(Some(Pos { index: p.index + 1, ..p }));
        }
        let sectors = if p.cluster == 0 { self.root_sectors } else { self.spc };
        if p.sector + 1 < sectors {
            return Ok(Some(Pos { sector: p.sector + 1, index: 0, ..p }));
        }
        if p.cluster == 0 {
            return Ok(None);
        }
        Ok(self.next(p.cluster)?.map(|c| Pos { cluster: c, sector: 0, index: 0 }))
    }

    fn slot(&mut self, p: Pos) -> Result<[u8; 32]> {
        let lba = self.pos_lba(p);
        let s = self.cache.read(&mut self.dev, lba)?;
        let mut e = [0u8; 32];
        e.copy_from_slice(&s[p.index as usize * 32..][..32]);
        Ok(e)
    }

    fn put_slot(&mut self, p: Pos, e: &[u8; 32]) -> Result<()> {
        let lba = self.pos_lba(p);
        let s = self.cache.modify(&mut self.dev, lba)?;
        s[p.index as usize * 32..][..32].copy_from_slice(e);
        Ok(())
    }

    fn dir_of(&self, cluster: u32) -> Dir {
        match (cluster, self.fat32) {
            (0, false) => Dir::Root16,
            (0, true) => Dir::Chain(self.root_cluster),
            (c, _) => Dir::Chain(c),
        }
    }

    /// The directory an entry names. Its "." and ".." aside (which scan
    /// skips), no entry may name cluster 0 or one off the volume; a
    /// corrupt one is refused here rather than read as the root, or as
    /// sectors outside the data region.
    fn sub_dir(&self, f: &Found) -> Result<Dir> {
        let c = f.cluster();
        if !self.valid(c) {
            return Err(Error::Corrupt);
        }
        Ok(Dir::Chain(c))
    }

    fn root(&self) -> Dir {
        self.dir_of(0)
    }

    /// Every entry of a directory, with long names put together, until
    /// `stop` says so. Long-name parts out of order, or whose checksum is
    /// not their short entry's, are ignored (the short name is used).
    fn scan(&mut self, dir: Dir, mut stop: impl FnMut(&Found) -> bool) -> Result<Option<Found>> {
        let mut p = Some(self.first_pos(dir));
        let mut lfn: Vec<u16> = Vec::new();
        let mut lfn_slots: Vec<Pos> = Vec::new();
        let (mut expect, mut sum) = (0u8, 0u8);
        let mut seen = 0u32;
        while let Some(pos) = p {
            seen += 1;
            if seen > MAX_SLOTS {
                return Err(Error::Corrupt);
            }
            let e = self.slot(pos)?;
            if e[0] == 0 {
                break;
            }
            p = self.next_pos(pos)?;
            if e[0] == 0xE5 {
                expect = 0;
                continue;
            }
            if e[11] & 0x3F == ATTR_LFN {
                let ord = e[0] & 0x3F;
                if e[0] & 0x40 != 0 && (1..=20).contains(&ord) {
                    lfn = vec![0xFFFF; ord as usize * 13];
                    lfn_slots.clear();
                    sum = e[13];
                } else if expect == 0 || ord != expect || e[13] != sum {
                    expect = 0;
                    continue;
                }
                if (1..=20).contains(&ord) && lfn.len() >= ord as usize * 13 {
                    lfn[(ord as usize - 1) * 13..][..13].copy_from_slice(&name::long_part(&e));
                    lfn_slots.push(pos);
                    expect = ord - 1;
                    // A complete name awaits its short entry with expect
                    // at 0 and slots recorded; mark that with sum kept.
                    if expect == 0 {
                        expect = 0xFF;
                    }
                } else {
                    expect = 0;
                }
                continue;
            }
            let complete = expect == 0xFF;
            expect = 0;
            if e[11] & ATTR_VOLUME != 0 || e[0] == b'.' {
                continue;
            }
            let mut short = [0u8; 11];
            short.copy_from_slice(&e[..11]);
            let (name, mut slots) = if complete && name::checksum(&short) == sum {
                (name::utf16_text(&lfn), core::mem::take(&mut lfn_slots))
            } else {
                (name::short_text(&short, e[12]), Vec::new())
            };
            slots.push(pos);
            let mut raw = e;
            if !self.fat32 {
                // FAT16 has no high cluster word; whatever an old OS left
                // there (OS/2 kept EA handles in it) is not a cluster.
                raw[20] = 0;
                raw[21] = 0;
            }
            let f = Found { raw, name, slots };
            if stop(&f) {
                return Ok(Some(f));
            }
        }
        Ok(None)
    }

    fn find(&mut self, dir: Dir, want: &str) -> Result<Option<Found>> {
        self.scan(dir, |f| name::same(&f.name, want))
    }

    /// What a path names: None for the root.
    fn lookup(&mut self, path: &str) -> Result<Option<Found>> {
        let parts = components(path)?;
        let mut dir = self.root();
        let mut found = None;
        for (i, part) in parts.iter().enumerate() {
            let f = self.find(dir, part)?.ok_or(Error::NotFound)?;
            if i + 1 < parts.len() {
                if !f.is_dir() {
                    return Err(Error::NotDir);
                }
                dir = self.sub_dir(&f)?;
            }
            found = Some(f);
        }
        Ok(found)
    }

    fn lookup_dir(&mut self, path: &str) -> Result<Dir> {
        match self.lookup(path)? {
            None => Ok(self.root()),
            Some(f) if f.is_dir() => self.sub_dir(&f),
            Some(_) => Err(Error::NotDir),
        }
    }

    /// The directory a path's last component would be in, and that name.
    fn parent<'a>(&mut self, path: &'a str) -> Result<(Dir, &'a str)> {
        let parts = components(path)?;
        let (&last, rest) = parts.split_last().ok_or(Error::Invalid)?;
        let mut dir = self.root();
        for part in rest {
            let f = self.find(dir, part)?.ok_or(Error::NotFound)?;
            if !f.is_dir() {
                return Err(Error::NotDir);
            }
            dir = self.sub_dir(&f)?;
        }
        Ok((dir, last))
    }

    pub fn read_dir(&mut self, path: &str) -> Result<Vec<Entry>> {
        let dir = self.lookup_dir(path)?;
        let mut out = Vec::new();
        self.scan(dir, |f| {
            out.push(Entry { name: f.name.clone(), dir: f.is_dir(), size: if f.is_dir() { 0 } else { f.size() as u64 } });
            false
        })?;
        Ok(out)
    }

    pub fn stat(&mut self, path: &str) -> Result<Entry> {
        Ok(match self.lookup(path)? {
            None => Entry { name: String::new(), dir: true, size: 0 },
            Some(f) => Entry { name: f.name.clone(), dir: f.is_dir(), size: if f.is_dir() { 0 } else { f.size() as u64 } },
        })
    }

    pub fn label(&mut self) -> Option<String> {
        let root = self.root();
        let mut p = Some(self.first_pos(root));
        let mut n = 0;
        while let Some(pos) = p {
            n += 1;
            let e = self.slot(pos).ok()?;
            if e[0] == 0 || n > MAX_SLOTS {
                break;
            }
            if e[0] != 0xE5 && e[11] & 0x3F != ATTR_LFN && e[11] & ATTR_VOLUME != 0 {
                let mut raw = [0u8; 11];
                raw.copy_from_slice(&e[..11]);
                let s: String = raw.iter().map(|&c| if c.is_ascii() { c as char } else { '\u{FFFD}' }).collect();
                let s = String::from(s.trim_end());
                return (!s.is_empty()).then_some(s);
            }
            p = self.next_pos(pos).ok()?;
        }
        None
    }

    // Reading.

    /// Map a preallocated disk-image file to sectors relative to this volume's
    /// device. Keep its FAT chain fixed until the mapping is discarded. No
    /// metadata is written; fragmented chains are supported and bounded.
    pub fn sector_file(&mut self, path: &str) -> Result<crate::sector_file::SectorFile> {
        let f = self.lookup(path)?.ok_or(Error::IsDir)?;
        if f.is_dir() { return Err(Error::IsDir); }
        let size = f.size() as u64;
        if size == 0 || !size.is_multiple_of(SECTOR as u64) { return Err(Error::Invalid); }
        let sectors = size / SECTOR as u64;
        let count = sectors.div_ceil(self.spc as u64);
        if count > self.clusters as u64 { return Err(Error::Corrupt); }
        let mut runs: Vec<(u64, u64)> = Vec::new();
        let mut cluster = f.cluster();
        let mut left = sectors;
        for i in 0..count {
            if !self.valid(cluster) { return Err(Error::Corrupt); }
            let at = self.cluster_lba(cluster);
            let n = left.min(self.spc as u64);
            match runs.last_mut() {
                Some((start, len)) if *start + *len == at => *len += n,
                _ => runs.push((at, n)),
            }
            left -= n;
            match (self.next(cluster)?, i + 1 == count) {
                (None, true) => {},
                (Some(next), false) => cluster = next,
                _ => return Err(Error::Corrupt),
            }
        }
        Ok(crate::sector_file::SectorFile { runs, sectors, writable: f.raw[11] & ATTR_RO == 0 })
    }

    /// Read-only manifest mapping, including a final partial sector. Refuse
    /// fragmentation or a chain whose length disagrees with the file size.
    pub fn contiguous_file_extent(&mut self, path: &str) -> Result<crate::layout::Extent> {
        let f=self.lookup(path)?.ok_or(Error::IsDir)?;
        if f.is_dir() || f.size()==0 {return Err(Error::Invalid);}
        let sectors=(f.size() as u64).div_ceil(512);
        let count=sectors.div_ceil(self.spc as u64);
        if count>self.clusters as u64 {return Err(Error::Corrupt);}
        let first=f.cluster();let mut c=first;
        for i in 0..count {
            if !self.valid(c) {return Err(Error::Corrupt);}
            match (self.next(c)?,i+1==count) {
                (None,true)=>{},(Some(n),false) if n==c+1=>c=n,
                _=>return Err(Error::Corrupt),
            }
        }
        Ok(crate::layout::Extent{first:self.cluster_lba(first),count:sectors})
    }

    pub fn reader(&mut self, path: &str) -> Result<Reader> {
        let f = self.lookup(path)?.ok_or(Error::IsDir)?;
        if f.is_dir() { return Err(Error::IsDir); }
        Ok(Reader { first: f.cluster(), size: f.size() as u64, cursor: None })
    }

    pub fn read_file(&mut self, file: &mut Reader, pos: u64, buf: &mut [u8]) -> Result<usize> {
        if pos >= file.size { return Ok(0); }
        let want = (file.size-pos).min(buf.len() as u64) as usize;
        self.cursor = file.cursor;
        let result = self.read_data(file.first, pos, &mut buf[..want]);
        file.cursor = self.cursor;
        result.map(|_| want)
    }

    pub fn read_at(&mut self, path: &str, pos: u64, buf: &mut [u8]) -> Result<usize> {
        let f = self.lookup(path)?.ok_or(Error::IsDir)?;
        if f.is_dir() {
            return Err(Error::IsDir);
        }
        let size = f.size() as u64;
        if pos >= size || buf.is_empty() {
            return Ok(0);
        }
        let want = (size - pos).min(buf.len() as u64) as usize;
        self.read_data(f.cluster(), pos, &mut buf[..want])?;
        Ok(want)
    }

    /// Overwrite complete sectors of an existing fixed-size disk image.
    /// No allocation, resize, or directory/FAT changes. A failed write has
    /// ordinary block-device semantics; it is not a copy-on-write file save.
    pub fn overwrite_sectors(&mut self, path: &str, pos: u64, data: &[u8]) -> Result<()> {
        let f = self.lookup(path)?.ok_or(Error::NotFound)?;
        if f.is_dir() { return Err(Error::IsDir); }
        if !pos.is_multiple_of(SECTOR as u64) || !data.len().is_multiple_of(SECTOR)
            || pos.checked_add(data.len() as u64).is_none_or(|end| end > f.size() as u64)
        { return Err(Error::Invalid); }
        let cb = self.cluster_bytes();
        for (i, sector) in data.chunks_exact(SECTOR).enumerate() {
            let off = pos + (i * SECTOR) as u64;
            let cluster = self.cluster_at(f.cluster(), (off / cb) as u32)?;
            self.dev.write(self.cluster_lba(cluster) + off % cb / SECTOR as u64, sector)?;
        }
        self.dev.flush()
    }

    /// File bytes from `pos` of the chain at `first`: runs of adjacent
    /// clusters are read in one request, straight into `buf` wherever
    /// whole sectors line up.
    fn read_data(&mut self, first: u32, mut pos: u64, buf: &mut [u8]) -> Result<()> {
        let cb = self.cluster_bytes();
        let mut done = 0;
        while done < buf.len() {
            let index = (pos / cb) as u32;
            let c = self.cluster_at(first, index)?;
            let within = pos % cb;
            let left = (buf.len() - done) as u64;
            // How many clusters from here are adjacent on the disk.
            let mut run = 1u32;
            let mut last = c;
            while (run as u64) * cb - within < left {
                match self.next(last)? {
                    Some(n) if n == last + 1 => {
                        last = n;
                        run += 1;
                    }
                    _ => break,
                }
            }
            self.cursor = Some((first, index + run - 1, last));
            let lba = self.cluster_lba(c) + within / SECTOR as u64;
            let span = (run as u64 * cb - within).min(left) as usize;
            let head = (within % SECTOR as u64) as usize;
            if head != 0 || span < SECTOR {
                let mut s = [0u8; SECTOR];
                self.dev.read(lba, &mut s)?;
                let n = (SECTOR - head).min(span);
                buf[done..done + n].copy_from_slice(&s[head..head + n]);
                done += n;
                pos += n as u64;
                continue;
            }
            let whole = span / SECTOR * SECTOR;
            self.dev.read(lba, &mut buf[done..done + whole])?;
            done += whole;
            pos += whole as u64;
        }
        Ok(())
    }

    // Allocation.

    /// `n` free clusters, chained in order and ended; nothing is changed
    /// if there are not that many.
    fn select_free(&mut self, n: u32) -> Result<Vec<u32>> {
        if n == 0 {
            return Ok(Vec::new());
        }
        if self.free.is_some_and(|f| f < n) {
            return Err(Error::NoSpace);
        }
        let mut got = Vec::new();
        let per = SECTOR as u32 / if self.fat32 { 4 } else { 2 };
        let mut c = if self.valid(self.next_free) { self.next_free } else { 2 };
        let mut scanned = 0u32;
        while (got.len() as u32) < n && scanned < self.clusters {
            // A sector of the FAT at a time.
            let lba = self.fat_start + (c / per) as u64;
            let s = self.cache.read(&mut self.dev, lba)?;
            let mut k = c % per;
            while k < per && (got.len() as u32) < n && scanned < self.clusters {
                let at = k as usize;
                let v = if self.fat32 { u32at(s, at * 4) & 0x0FFF_FFFF } else { u16at(s, at * 2) as u32 };
                if v == 0 && c >= 2 && c < self.clusters + 2 {
                    got.push(c);
                }
                scanned += 1;
                c += 1;
                k += 1;
                if c >= self.clusters + 2 {
                    c = 2;
                    break;
                }
            }
        }
        if (got.len() as u32) < n {
            // Counted now, at no extra cost.
            if scanned >= self.clusters {
                self.free = Some(got.len() as u32);
            }
            return Err(Error::NoSpace);
        }
        Ok(got)
    }

    /// Allocate only after selection has found the complete free chain.
    fn link_free(&mut self, got: &[u32]) -> Result<()> {
        for (i, &c) in got.iter().enumerate() {
            let v = got.get(i + 1).copied().unwrap_or(self.eoc());
            self.set_entry(c, v)?;
        }
        if let Some(f) = self.free.as_mut() {
            *f -= got.len() as u32;
        }
        let Some(&last) = got.last() else { return Ok(()) };
        self.next_free = if last + 1 < self.clusters + 2 { last + 1 } else { 2 };
        Ok(())
    }

    fn allocate(&mut self, n: u32) -> Result<Vec<u32>> {
        let got = self.select_free(n)?;
        self.link_free(&got)?;
        Ok(got)
    }

    fn free_chain(&mut self, first: u32) -> Result<()> {
        let mut c = first;
        let mut steps = 0;
        while self.valid(c) && steps <= self.clusters {
            steps += 1;
            let v = self.entry(c)?;
            if v == 0 {
                break; // already free: a chain cut short by corruption
            }
            self.set_entry(c, 0)?;
            let lba = self.cluster_lba(c);
            self.cache.forget(lba, self.spc as u64);
            if let Some(f) = self.free.as_mut() {
                *f += 1;
            }
            c = v;
        }
        if self.cursor.is_some_and(|(f, _, _)| f == first) {
            self.cursor = None;
        }
        Ok(())
    }

    /// Write `data` into the chain `chain` from byte `off` of its first
    /// cluster. Partial sectors at the start are read and patched; the
    /// last sector is padded with zeros (it is past the end of the file).
    fn write_data(&mut self, chain: &[u32], mut off: u64, data: &[u8]) -> Result<()> {
        let cb = self.cluster_bytes();
        let mut done = 0;
        while done < data.len() {
            let ci = (off / cb) as usize;
            let c = *chain.get(ci).ok_or(Error::Corrupt)?;
            let within = off % cb;
            let mut run = 1;
            while ci + run < chain.len() && chain[ci + run] == c + run as u32 {
                run += 1;
            }
            let lba = self.cluster_lba(c) + within / SECTOR as u64;
            let span = (run as u64 * cb - within).min((data.len() - done) as u64) as usize;
            let head = (within % SECTOR as u64) as usize;
            self.cache.forget(lba, span.div_ceil(SECTOR) as u64 + 1);
            if head != 0 || span < SECTOR {
                let mut s = [0u8; SECTOR];
                if head != 0 {
                    self.dev.read(lba, &mut s)?;
                }
                let n = (SECTOR - head).min(span);
                s[head..head + n].copy_from_slice(&data[done..done + n]);
                self.dev.write(lba, &s)?;
                done += n;
                off += n as u64;
                continue;
            }
            let whole = span / SECTOR * SECTOR;
            self.dev.write(lba, &data[done..done + whole])?;
            done += whole;
            off += whole as u64;
        }
        Ok(())
    }

    fn zero_cluster(&mut self, c: u32) -> Result<()> {
        let lba = self.cluster_lba(c);
        self.cache.forget(lba, self.spc as u64);
        let zeros = vec![0u8; self.cluster_bytes() as usize];
        self.dev.write(lba, &zeros)
    }

    // Creating entries.

    /// Room for `n` entries in a row in `dir`, growing it by a cluster if
    /// there is none (FAT16's root cannot grow).
    fn free_run(&mut self, dir: Dir, n: usize) -> Result<Vec<Pos>> {
        let mut run: Vec<Pos> = Vec::new();
        let mut p = self.first_pos(dir);
        let mut seen = 0u32;
        loop {
            seen += 1;
            if seen > MAX_SLOTS {
                return Err(Error::NoSpace);
            }
            let e = self.slot(p)?;
            if e[0] == 0 || e[0] == 0xE5 {
                run.push(p);
                if run.len() == n {
                    return Ok(run);
                }
            } else {
                run.clear();
            }
            match self.next_pos(p)? {
                Some(q) => p = q,
                None => {
                    let Dir::Chain(_) = dir else { return Err(Error::NoSpace) };
                    let c = self.allocate(1)?[0];
                    self.zero_cluster(c)?;
                    self.set_entry(p.cluster, c)?;
                    p = Pos { cluster: c, sector: 0, index: 0 };
                }
            }
        }
    }

    /// A new entry named `name` in `dir`, from `raw` (attributes, times,
    /// cluster and size; the name bytes are replaced).
    fn add_entry(&mut self, dir: Dir, name: &str, mut raw: [u8; 32]) -> Result<()> {
        let units = name::long_units(name)?;
        // Short names in use, so neither an exact name nor an alias
        // collides with one a long name hides.
        let mut shorts: Vec<[u8; 11]> = Vec::new();
        let mut p = Some(self.first_pos(dir));
        let mut seen = 0;
        while let Some(pos) = p {
            seen += 1;
            let e = self.slot(pos)?;
            if e[0] == 0 || seen > MAX_SLOTS {
                break;
            }
            if e[0] != 0xE5 && e[11] & 0x3F != ATTR_LFN {
                let mut s = [0u8; 11];
                s.copy_from_slice(&e[..11]);
                shorts.push(s);
            }
            p = self.next_pos(pos)?;
        }
        let exact = name::exact_short(name).filter(|(s, _)| !shorts.contains(s));
        let (short, nt, long) = match exact {
            Some((s, nt)) => (s, nt, Vec::new()),
            None => {
                let basis = name::basis(name);
                let s = (1..1_000_000).map(|n| name::alias(&basis, n)).find(|a| !shorts.contains(a)).ok_or(Error::Exists)?;
                (s, 0, name::long_entries(&units, name::checksum(&s)))
            }
        };
        raw[..11].copy_from_slice(&short);
        raw[12] = nt;
        let slots = self.free_run(dir, long.len() + 1)?;
        for (i, e) in long.iter().enumerate() {
            self.put_slot(slots[i], e)?;
        }
        self.put_slot(*slots.last().unwrap(), &raw)
    }

    fn new_raw(&self, attr: u8, cluster: u32, size: u32) -> [u8; 32] {
        let mut e = [0u8; 32];
        e[11] = attr;
        let (date, time) = self.stamp;
        e[14..16].copy_from_slice(&time.to_le_bytes());
        e[16..18].copy_from_slice(&date.to_le_bytes());
        e[18..20].copy_from_slice(&date.to_le_bytes());
        e[22..24].copy_from_slice(&time.to_le_bytes());
        e[24..26].copy_from_slice(&date.to_le_bytes());
        set_cluster(&mut e, cluster);
        e[28..32].copy_from_slice(&size.to_le_bytes());
        e
    }

    fn touch(&self, e: &mut [u8; 32]) {
        let (date, time) = self.stamp;
        e[11] |= ATTR_ARCHIVE;
        e[18..20].copy_from_slice(&date.to_le_bytes());
        e[22..24].copy_from_slice(&time.to_le_bytes());
        e[24..26].copy_from_slice(&date.to_le_bytes());
    }

    fn delete_slots(&mut self, slots: &[Pos]) -> Result<()> {
        for &p in slots {
            let mut e = self.slot(p)?;
            e[0] = 0xE5;
            self.put_slot(p, &e)?;
        }
        Ok(())
    }

    fn verify_error(&mut self) -> Error {
        self.dev.verification_failed();
        Error::Verify
    }

    // Operations: each ends with `finish`.

    /// Create or replace a file with `data`.
    pub fn write(&mut self, path: &str, data: &[u8]) -> Result<()> {
        let r = self.write_inner(path, data, false);
        self.finish(r)
    }

    /// Copy on write with durable readback before the directory publishes it.
    /// Publication changes one short directory entry in one sector; this
    /// assumes atomic sector writes, not arbitrary torn-sector recovery.
    pub fn write_verified(&mut self, path: &str, data: &[u8]) -> Result<()> {
        let r = self.write_inner(path, data, true);
        self.finish(r)?;
        // Re-read the published directory and chain too: a device that
        // acknowledges a lost metadata write must not yield success.
        self.cache.clear();
        self.cursor = None;
        if self.stat(path)?.size != data.len() as u64 { return Err(self.verify_error()); }
        let mut check = [0; SECTOR];
        for (i, expected) in data.chunks(SECTOR).enumerate() {
            let n = self.read_at(path, (i * SECTOR) as u64, &mut check[..expected.len()])?;
            if n != expected.len() || check[..n] != *expected { return Err(self.verify_error()); }
        }
        Ok(())
    }

    /// Receive a replacement without holding a whole file in an allocation.
    /// `source` fills each bounded buffer, then receives one empty buffer at
    /// EOF to validate the complete object before publication. Until then,
    /// free cluster numbers are reserved only in RAM: no FAT, directory, BPB
    /// or FSInfo writes, including when the chain exceeds the cache. An error
    /// in receipt, data I/O or validation drops that reservation without I/O.
    /// The caller must exclusively own this volume for the whole operation.
    /// Publication still requires atomic metadata sectors, as write_verified.
    pub fn write_stream_verified(
        &mut self, path: &str, len: usize,
        mut source: impl FnMut(usize, &mut [u8]) -> Result<()>,
    ) -> Result<()> {
        if len == 0 || len > u32::MAX as usize { return Err(Error::Invalid); }
        let (dir, name) = self.parent(path)?;
        name::long_units(name)?;
        let old = self.find(dir, name)?;
        if old.as_ref().is_some_and(|f| f.is_dir()) { return Err(Error::IsDir); }
        if old.as_ref().is_some_and(|f| f.raw[11] & ATTR_RO != 0) { return Err(Error::ReadOnly); }
        self.preserve_boot_state();
        let chain = self.select_free((len as u64).div_ceil(self.cluster_bytes()) as u32)?;
        let r = (|| {
            let mut buffer = vec![0; (64 * 1024).min(len)];
            let mut expected_crc = 0;
            for off in (0..len).step_by(buffer.len()) {
                let n = buffer.len().min(len - off);
                let bytes = &mut buffer[..n];
                source(off, bytes)?;
                expected_crc = crate::crc::update(expected_crc, bytes);
                self.write_data(&chain, off as u64, bytes)?;
                self.dev.flush()?;
                let cb = self.cluster_bytes();
                for (i, expected) in bytes.chunks(SECTOR).enumerate() {
                    let pos = off as u64 + (i * SECTOR) as u64;
                    let c = chain[(pos / cb) as usize];
                    let mut check = [0; SECTOR];
                    self.dev.read(self.cluster_lba(c) + pos % cb / SECTOR as u64, &mut check)?;
                    if check[..expected.len()] != *expected { return Err(self.verify_error()); }
                }
            }
            source(len, &mut [])?;
            let first = chain[0];
            // Only verified, validated bytes may cause metadata writes.
            // There is no concurrent allocator on this exclusively held volume.
            self.begin()?;
            self.link_free(&chain)?;
            match old {
                Some(f) => {
                    let mut raw = f.raw;
                    set_cluster(&mut raw, first);
                    raw[28..32].copy_from_slice(&(len as u32).to_le_bytes());
                    self.touch(&mut raw);
                    self.put_slot(f.pos(), &raw)?;
                    self.cache.flush(&mut self.dev)?;
                    let mut check = [0; SECTOR];
                    self.dev.read(self.pos_lba(f.pos()), &mut check)?;
                    let at = f.pos().index as usize * 32;
                    if check[at..at + 32] != raw { return Err(self.verify_error()); }
                    if self.valid(f.cluster()) { self.free_chain(f.cluster())?; }
                }
                None => self.add_entry(dir, name, self.new_raw(ATTR_ARCHIVE, first, len as u32))?,
            }
            self.finish(Ok(()))?;
            self.cache.clear();
            self.cursor = None;
            if self.stat(path)?.size != len as u64 { return Err(self.verify_error()); }
            let mut reader = self.reader(path)?;
            let mut crc = 0;
            for off in (0..len).step_by(buffer.len()) {
                let n = buffer.len().min(len - off);
                if self.read_file(&mut reader, off as u64, &mut buffer[..n])? != n { return Err(self.verify_error()); }
                crc = crate::crc::update(crc, &buffer[..n]);
            }
            if crc != expected_crc { return Err(self.verify_error()); }
            Ok(())
        })();
        // Fatal integrity/media errors must latch even before publication.
        // finish's fatal path only poisons and discards RAM; it does no I/O.
        // Ordinary source cancellation still drops only the RAM reservation.
        if self.marked || matches!(r, Err(Error::Io | Error::Verify | Error::WriteLocked | Error::JournalFull | Error::Corrupt)) {
            self.finish(r)
        } else { r }
    }

    /// Verified replacement, omitting all writes when the on-disk bytes already
    /// match. Settings callers can repeat a command without wearing the card.
    /// Read errors propagate: an unreadable file is not treated as absent.
    pub fn write_verified_if_changed(&mut self, path: &str, data: &[u8]) -> Result<()> {
        let same_size = match self.stat(path) {
            Ok(e) => !e.dir && e.size == data.len() as u64,
            Err(Error::NotFound) => false,
            Err(e) => return Err(e),
        };
        if same_size {
            let mut check = [0; SECTOR];
            let mut same = true;
            for (i, expected) in data.chunks(SECTOR).enumerate() {
                let n = self.read_at(path, (i * SECTOR) as u64, &mut check[..expected.len()])?;
                if n != expected.len() || check[..n] != *expected {
                    same = false;
                    break;
                }
            }
            if same { return Ok(()); }
        }
        self.write_verified(path, data)
    }

    fn write_inner(&mut self, path: &str, data: &[u8], verify: bool) -> Result<()> {
        if data.len() as u64 > u32::MAX as u64 {
            return Err(Error::TooBig);
        }
        let (dir, name) = self.parent(path)?;
        name::long_units(name)?;
        let old = self.find(dir, name)?;
        if old.as_ref().is_some_and(|f| f.is_dir()) {
            return Err(Error::IsDir);
        }
        if old.as_ref().is_some_and(|f| f.raw[11] & ATTR_RO != 0) {
            return Err(Error::ReadOnly);
        }
        self.begin()?;
        let n = (data.len() as u64).div_ceil(self.cluster_bytes()) as u32;
        let chain = self.allocate(n)?;
        self.write_data(&chain, 0, data)?;
        if verify {
            self.dev.flush()?;
            let mut done = 0;
            for &c in &chain {
                for i in 0..self.spc {
                    if done == data.len() { break; }
                    let mut b = [0; SECTOR];
                    self.dev.read(self.cluster_lba(c) + i as u64, &mut b)?;
                    let n = (data.len() - done).min(SECTOR);
                    if b[..n] != data[done..done + n] { return Err(self.verify_error()); }
                    done += n;
                }
            }
        }
        let first = chain.first().copied().unwrap_or(0);
        match old {
            Some(f) => {
                let mut raw = f.raw;
                set_cluster(&mut raw, first);
                raw[28..32].copy_from_slice(&(data.len() as u32).to_le_bytes());
                self.touch(&mut raw);
                self.put_slot(f.pos(), &raw)?;
                // The entry names the new chain on the disk before the old
                // one is given up.
                self.cache.flush(&mut self.dev)?;
                if verify {
                    let mut sector = [0; SECTOR];
                    self.dev.read(self.pos_lba(f.pos()), &mut sector)?;
                    let at = f.pos().index as usize * 32;
                    if sector[at..at + 32] != raw { return Err(self.verify_error()); }
                }
                if self.valid(f.cluster()) {
                    self.free_chain(f.cluster())?;
                }
            }
            None => {
                let raw = self.new_raw(ATTR_ARCHIVE, first, data.len() as u32);
                self.add_entry(dir, name, raw)?;
            }
        }
        Ok(())
    }

    /// Add `data` to the end of a file, creating it if it is not there.
    pub fn append(&mut self, path: &str, data: &[u8]) -> Result<()> {
        let r = self.append_inner(path, data);
        self.finish(r)
    }

    fn append_inner(&mut self, path: &str, data: &[u8]) -> Result<()> {
        let (dir, name) = self.parent(path)?;
        let Some(f) = self.find(dir, name)? else { return self.write_inner(path, data, false) };
        if f.is_dir() {
            return Err(Error::IsDir);
        }
        if f.raw[11] & ATTR_RO != 0 {
            return Err(Error::ReadOnly);
        }
        let size = f.size() as u64;
        let new_size = size + data.len() as u64;
        if new_size > u32::MAX as u64 {
            return Err(Error::TooBig);
        }
        if data.is_empty() {
            return Ok(());
        }
        let cb = self.cluster_bytes();
        self.begin()?;
        let mut raw = f.raw;
        if !self.valid(f.cluster()) {
            // An empty file: it has no clusters yet.
            let chain = self.allocate(new_size.div_ceil(cb) as u32)?;
            self.write_data(&chain, 0, data)?;
            set_cluster(&mut raw, chain[0]);
        } else {
            // The cluster the size ends in. A chain longer than its file
            // (left by a cut mid-append) is cut back to fit first.
            let count = size.div_ceil(cb).max(1);
            let last = self.cluster_at(f.cluster(), (count - 1) as u32)?;
            if let Some(tail) = self.next(last)? {
                self.set_entry(last, self.eoc())?;
                self.free_chain(tail)?;
            }
            // A size ending on a cluster boundary leaves no room in the
            // last cluster; an empty file with a cluster has all of it.
            let used = size - (count - 1) * cb;
            let room = (cb - used) as usize;
            let head = room.min(data.len());
            if head > 0 {
                self.write_data(&[last], used, &data[..head])?;
            }
            let rest = &data[head..];
            if !rest.is_empty() {
                let chain = self.allocate((rest.len() as u64).div_ceil(cb) as u32)?;
                self.write_data(&chain, 0, rest)?;
                self.set_entry(last, chain[0])?;
            }
        }
        raw[28..32].copy_from_slice(&(new_size as u32).to_le_bytes());
        self.touch(&mut raw);
        self.put_slot(f.pos(), &raw)?;
        Ok(())
    }

    pub fn mkdir(&mut self, path: &str) -> Result<()> {
        let r = self.mkdir_inner(path);
        self.finish(r)
    }

    fn mkdir_inner(&mut self, path: &str) -> Result<()> {
        let (dir, name) = self.parent(path)?;
        name::long_units(name)?;
        if self.find(dir, name)?.is_some() {
            return Err(Error::Exists);
        }
        self.begin()?;
        let c = self.allocate(1)?[0];
        self.zero_cluster(c)?;
        // "." and "..", written with the new cluster as its data, before
        // the FAT names it.
        let mut s = [0u8; SECTOR];
        let mut dot = self.new_raw(ATTR_DIR, c, 0);
        dot[..11].copy_from_slice(b".          ");
        let parent_cluster = match dir {
            Dir::Chain(p) if p != self.root_cluster || !self.fat32 => p,
            _ => 0,
        };
        let mut dotdot = self.new_raw(ATTR_DIR, parent_cluster, 0);
        dotdot[..11].copy_from_slice(b"..         ");
        s[..32].copy_from_slice(&dot);
        s[32..64].copy_from_slice(&dotdot);
        let lba = self.cluster_lba(c);
        self.dev.write(lba, &s)?;
        let raw = self.new_raw(ATTR_DIR, c, 0);
        self.add_entry(dir, name, raw)
    }

    pub fn remove(&mut self, path: &str) -> Result<()> {
        let r = self.remove_inner(path);
        self.finish(r)
    }

    fn remove_inner(&mut self, path: &str) -> Result<()> {
        let f = self.lookup(path)?.ok_or(Error::Invalid)?;
        if f.is_dir() {
            let d = self.sub_dir(&f)?;
            if d == self.root() {
                return Err(Error::Corrupt);
            }
            if self.scan(d, |_| true)?.is_some() {
                return Err(Error::NotEmpty);
            }
        }
        self.begin()?;
        self.delete_slots(&f.slots)?;
        self.cache.flush(&mut self.dev)?;
        if self.valid(f.cluster()) {
            self.free_chain(f.cluster())?;
        }
        Ok(())
    }

    pub fn rename(&mut self, from: &str, to: &str) -> Result<()> {
        let r = self.rename_inner(from, to);
        self.finish(r)
    }

    /// The new entry is made before the old one goes: a cut in between
    /// leaves two names for one file (which a check repairs), never none.
    fn rename_inner(&mut self, from: &str, to: &str) -> Result<()> {
        let f = self.lookup(from)?.ok_or(Error::Invalid)?;
        let (dir, name) = self.parent(to)?;
        name::long_units(name)?;
        if let Some(t) = self.find(dir, name)? {
            // Only a change of case of the same entry is allowed.
            if t.pos() != f.pos() {
                return Err(Error::Exists);
            }
        }
        let old_parent = self.parent(from)?.0;
        if f.is_dir() {
            // Not into itself or below it.
            self.sub_dir(&f)?;
            let moving = f.cluster();
            let mut d = dir;
            for _ in 0..1024 {
                match d {
                    Dir::Chain(c) if c == moving => return Err(Error::Invalid),
                    Dir::Chain(c) if c != self.root_cluster || !self.fat32 => {
                        let dotdot = self.slot(Pos { cluster: c, sector: 0, index: 1 })?;
                        if &dotdot[..2] != b".." {
                            return Err(Error::Corrupt);
                        }
                        let up = (u16at(&dotdot, 20) as u32) << 16 | u16at(&dotdot, 26) as u32;
                        d = self.dir_of(up);
                    }
                    _ => break,
                }
            }
        }
        self.begin()?;
        self.add_entry(dir, name, f.raw)?;
        self.delete_slots(&f.slots)?;
        if f.is_dir() && dir != old_parent {
            let at = Pos { cluster: f.cluster(), sector: 0, index: 1 };
            let mut dotdot = self.slot(at)?;
            if &dotdot[..2] == b".." {
                let up = match dir {
                    Dir::Chain(p) if p != self.root_cluster || !self.fat32 => p,
                    _ => 0,
                };
                set_cluster(&mut dotdot, up);
                self.put_slot(at, &dotdot)?;
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::dos_time;

    #[test]
    fn dos_dates() {
        // 8 November 2026, 14:30:10 local.
        let secs = 1_794_148_210;
        let (d, t) = dos_time(secs);
        assert_eq!((d >> 9) + 1980, 2026);
        assert_eq!((d >> 5) & 15, 11);
        assert_eq!(d & 31, 8);
        assert_eq!((t >> 11, (t >> 5) & 63, (t & 31) * 2), (14, 30, 10));
        assert_eq!(dos_time(0), (0x21, 0));
    }
}
