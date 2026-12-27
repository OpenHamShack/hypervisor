//! exFAT, read and write, from the specification Microsoft published in 2019.
//!
//! What differs from FAT and matters here:
//!
//! - A file is an entry *set*: a File entry (0x85), a Stream Extension
//!   (0xC0) with the length and first cluster, then File Name entries
//!   (0xC1) of 15 UTF-16 units each, the whole set covered by a checksum.
//!   A set whose checksum or shape is wrong is skipped, as Windows does:
//!   one damaged entry costs that file, not the directory.
//! - A stream flagged NoFatChain is contiguous and its FAT entries are
//!   not kept up to date (they may be anything); its length says where it
//!   ends. Most files written by Windows and macOS are like this.
//! - Bytes past a file's valid data length read as zeros.
//! - Names compare case-insensitively through the volume's own up-case
//!   table, read at mount; without one (it is mandatory, but a damaged
//!   volume may lack it) ASCII letters are folded and nothing else.
//!
//! Writes use explicit durability barriers, rather than relying on the
//! metadata cache's eviction order. See `exfat/write.rs` and the fsrw report.

mod write;

use alloc::string::String;
use alloc::vec;
use alloc::vec::Vec;

use crate::cache::Cache;
use crate::{BlockDevice, Entry, Error, Result, SECTOR, components};

const CACHE_SECTORS: usize = 32;
/// The most bytes a directory may have (the specification's limit).
const MAX_DIR: u64 = 256 << 20;

fn u16at(b: &[u8], at: usize) -> u16 {
    u16::from_le_bytes([b[at], b[at + 1]])
}
fn u32at(b: &[u8], at: usize) -> u32 {
    u32::from_le_bytes([b[at], b[at + 1], b[at + 2], b[at + 3]])
}
fn u64at(b: &[u8], at: usize) -> u64 {
    u32at(b, at) as u64 | (u32at(b, at + 4) as u64) << 32
}

/// Where a file's or directory's bytes are.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Stream {
    first: u32,
    /// NoFatChain: clusters first, first + 1, ...
    contiguous: bool,
    /// Bytes; None for the root directory, whose chain says.
    len: Option<u64>,
}

#[derive(Clone, Debug)]
struct Found {
    name: String,
    dir: bool,
    stream: Stream,
    size: u64,
    valid: u64,
    parent: Stream,
    offset: u64,
    raw: Vec<[u8; 32]>,
    owner: Option<alloc::boxed::Box<Found>>,
}

/// The entry-set checksum: every byte of the set, except the checksum
/// field itself (bytes 2 and 3 of the File entry), rotated in.
pub fn set_checksum(set: &[[u8; 32]]) -> u16 {
    let mut sum = 0u16;
    for (i, e) in set.iter().enumerate() {
        for (k, &b) in e.iter().enumerate() {
            if i == 0 && (k == 2 || k == 3) {
                continue;
            }
            sum = sum.rotate_right(1).wrapping_add(b as u16);
        }
    }
    sum
}

/// Allocation-free read-only descriptor; valid on this unchanged volume.
#[derive(Clone, Copy)]
pub struct Reader { stream: Stream, size: u64, valid: u64, cursor: Option<(u32, u32, u32)> }

pub struct ExFat<D> {
    dev: D,
    heap_start: u64,
    clusters: u32,
    cluster_shift: u32,
    fat_start: u64,
    root: u32,
    /// The up-case table, expanded: one entry per UTF-16 unit it covers.
    upcase: Vec<u16>,
    bitmap: Option<Stream>,
    active_bitmap: u8,
    label: Option<String>,
    cache: Cache,
    cursor: Option<(u32, u32, u32)>,
    read_only: bool,
    was_dirty: bool,
    marked: bool,
    failed: bool,
    writing: bool,
    stamp: (u16, u16),
    next_free: u32,
}

impl<D: BlockDevice> ExFat<D> {
    pub fn mount(mut dev: D) -> Result<Self> {
        let mut b = [0u8; SECTOR];
        dev.read(0, &mut b)?;
        if &b[3..11] != b"EXFAT   " || b[11..64].iter().any(|&x| x != 0) || u16at(&b, 510) != 0xAA55 {
            return Err(Error::Corrupt);
        }
        if b[105] != 1 || b[108] != 9 {
            return Err(Error::Unsupported); // not 512-byte sectors
        }
        let spc_shift = b[109] as u32;
        let fats = b[110] as u64;
        let fat_offset = u32at(&b, 80) as u64;
        let fat_len = u32at(&b, 84) as u64;
        let heap_start = u32at(&b, 88) as u64;
        let clusters = u32at(&b, 92);
        let root = u32at(&b, 96);
        if spc_shift > 16 || !(1..=2).contains(&fats) || fat_len == 0 || clusters == 0 || clusters > 0xFFFF_FFF5 {
            return Err(Error::Corrupt);
        }
        if fat_len * (SECTOR as u64 / 4) < clusters as u64 + 2 || fat_offset < 24 {
            return Err(Error::Corrupt);
        }
        let end = heap_start + ((clusters as u64) << spc_shift);
        if heap_start < fat_offset + fats * fat_len || end > dev.sectors() {
            return Err(Error::Corrupt);
        }
        if root < 2 || root >= clusters + 2 {
            return Err(Error::Corrupt);
        }
        // The second FAT, when there is one, is the one in use if
        // VolumeFlags says so (TexFAT; nothing makes these, but it costs
        // nothing to read the right one).
        let active = if fats == 2 && u16at(&b, 106) & 1 != 0 { 1 } else { 0 };
        let fat_start = fat_offset + active * fat_len;
        let mut sum = 0u32;
        for sector in 0..11 {
            let mut bytes = [0u8; SECTOR];
            dev.read(sector, &mut bytes)?;
            for (i, &v) in bytes.iter().enumerate() {
                if sector == 0 && [106, 107, 112].contains(&i) {
                    continue;
                }
                sum = sum.rotate_right(1).wrapping_add(v as u32);
            }
        }
        let mut check = [0u8; SECTOR];
        dev.read(11, &mut check)?;
        if check.chunks_exact(4).any(|c| u32at(c, 0) != sum) {
            return Err(Error::Corrupt);
        }
        let mut fs = ExFat {
            dev,
            heap_start,
            clusters,
            cluster_shift: spc_shift + 9,
            fat_start,
            root,
            upcase: Vec::new(),
            bitmap: None,
            active_bitmap: active as u8,
            label: None,
            cache: Cache::new(CACHE_SECTORS, fat_start, fat_len, vec![fat_start]),
            cursor: None,
            // An interrupted rename can leave aliases for one stream.
            // Until fsck resolves them, editing one could free the other's
            // allocation. We cannot safely infer ownership from one name.
            read_only: fats != 1 || u16at(&b, 106) & 6 != 0,
            was_dirty: u16at(&b, 106) & 2 != 0,
            marked: false,
            failed: false,
            writing: false,
            stamp: (0x21, 0),
            next_free: 2,
        };
        fs.read_root_entries()?;
        fs.read_only |= fs.upcase.len() != 65536 || fs.bitmap.is_none();
        if !fs.read_only {
            // A damaged system allocation must never become a candidate
            // for a new file merely because its bitmap bit was cleared.
            let root = fs.root_stream();
            fs.read_only |= fs.chain(root).is_err();
            if let Some(bitmap) = fs.bitmap {
                fs.read_only |= fs.chain(bitmap).is_err();
            }
        }
        Ok(fs)
    }

    pub fn device(&mut self) -> &mut D {
        &mut self.dev
    }

    pub fn into_device(self) -> D {
        self.dev
    }

    pub fn total_bytes(&self) -> u64 {
        (self.clusters as u64) << self.cluster_shift
    }

    pub fn label(&mut self) -> Option<String> {
        self.label.clone()
    }

    /// From the allocation bitmap: one bit per cluster, set when in use.
    pub fn free_bytes(&mut self) -> Result<u64> {
        let Some(bitmap) = self.bitmap else { return Err(Error::Corrupt) };
        let mut used = 0u64;
        let bytes = (self.clusters as u64).div_ceil(8);
        let mut s = vec![0u8; SECTOR];
        let mut off = 0;
        while off < bytes {
            let lba = self.stream_lba(bitmap, off)?.ok_or(Error::Corrupt)?;
            self.dev.read(lba, &mut s)?;
            for (i, &byte) in s.iter().enumerate() {
                let at = off + i as u64;
                if at >= bytes {
                    break;
                }
                // The last byte's bits past the cluster count are not clusters.
                let bits = if at == bytes - 1 && !self.clusters.is_multiple_of(8) { byte & ((1 << (self.clusters % 8)) - 1) } else { byte };
                used += bits.count_ones() as u64;
            }
            off += SECTOR as u64;
        }
        Ok((self.clusters as u64 - used.min(self.clusters as u64)) << self.cluster_shift)
    }

    fn valid(&self, c: u32) -> bool {
        c >= 2 && c < self.clusters + 2
    }

    fn next(&mut self, c: u32) -> Result<Option<u32>> {
        let lba = self.fat_start + (c / 128) as u64;
        let s = self.cache.read(&mut self.dev, lba)?;
        let v = u32at(s, (c % 128) as usize * 4);
        if v == 0xFFFF_FFFF {
            return Ok(None);
        }
        if !self.valid(v) {
            return Err(Error::Corrupt);
        }
        Ok(Some(v))
    }

    /// The `index`th cluster of a stream; None past its end.
    fn cluster_of(&mut self, s: Stream, index: u32) -> Result<Option<u32>> {
        if index >= self.clusters || !self.valid(s.first) {
            return Err(Error::Corrupt);
        }
        if s.contiguous {
            let c = s.first as u64 + index as u64;
            return Ok((c < self.clusters as u64 + 2).then_some(c as u32));
        }
        let (mut c, mut i) = match self.cursor {
            Some((f, ci, cc)) if f == s.first && ci <= index => (cc, ci),
            _ => (s.first, 0),
        };
        while i < index {
            match self.next(c)? {
                Some(n) => c = n,
                None => return Ok(None),
            }
            i += 1;
        }
        self.cursor = Some((s.first, index, c));
        Ok(Some(c))
    }

    fn stream_lba(&mut self, s: Stream, off: u64) -> Result<Option<u64>> {
        if s.len.is_some_and(|l| off >= l) {
            return Ok(None);
        }
        let index = off >> self.cluster_shift;
        if index > u32::MAX as u64 {
            return Ok(None);
        }
        let Some(c) = self.cluster_of(s, index as u32)? else { return Ok(None) };
        let within = off & ((1u64 << self.cluster_shift) - 1);
        Ok(Some(self.heap_start + (((c - 2) as u64) << (self.cluster_shift - 9)) + within / SECTOR as u64))
    }

    /// Each 32-byte entry of a directory in turn, until `f` says stop or
    /// the directory ends.
    fn entries(&mut self, dir: Stream, mut f: impl FnMut(&[u8; 32]) -> bool) -> Result<()> {
        let mut off = 0u64;
        while off < MAX_DIR {
            let Some(lba) = self.stream_lba(dir, off)? else { return Ok(()) };
            let s = *self.cache.read(&mut self.dev, lba)?;
            for k in 0..SECTOR / 32 {
                let mut e = [0u8; 32];
                e.copy_from_slice(&s[k * 32..][..32]);
                if e[0] == 0 || f(&e) {
                    return Ok(());
                }
            }
            off += SECTOR as u64;
        }
        Err(Error::Corrupt)
    }

    fn root_stream(&self) -> Stream {
        Stream { first: self.root, contiguous: false, len: None }
    }

    /// The bitmap, up-case table and label, from the root directory.
    fn read_root_entries(&mut self) -> Result<()> {
        let mut upcase = None;
        let (mut bitmap, mut label) = (None, None);
        let root = self.root_stream();
        let active = self.active_bitmap;
        let mut invalid = false;
        let mut bitmaps = 0;
        let mut tables = 0;
        self.entries(root, |e| {
            match e[0] {
                0x81 if e[1] & 1 == active => {
                    bitmaps += 1;
                    bitmap = Some(Stream { first: u32at(e, 20), contiguous: false, len: Some(u64at(e, 24)) });
                }
                0x82 => {
                    tables += 1;
                    upcase = Some((u32at(e, 20), u64at(e, 24), u32at(e, 4)));
                }
                0x83 => {
                    let n = (e[1] as usize).min(11);
                    let units: Vec<u16> = (0..n).map(|i| u16at(e, 2 + i * 2)).collect();
                    label = Some(crate::name::utf16_text(&units));
                }
                t if t & 0xE0 == 0x80 && ![0x81, 0x85].contains(&t) => invalid = true,
                _ => {}
            }
            false
        })?;
        self.read_only |= invalid || bitmaps != 1 || tables != 1;
        self.bitmap = bitmap.filter(|b| self.valid(b.first) && b.len.is_some_and(|n| n >= (self.clusters as u64).div_ceil(8)));
        self.label = label.filter(|l| !l.is_empty());
        if let Some((first, len, checksum)) = upcase
            && self.valid(first)
            && len <= 256 << 10
        {
            // Missing or unreadable, names fold ASCII only.
            if let Ok(t) = self.read_upcase(Stream { first, contiguous: false, len: Some(len) }, len, checksum) {
                self.upcase = t;
            }
            if self.bitmap.is_some() {
                self.read_only |= self.chain(Stream { first, contiguous: false, len: Some(len) }).is_err();
            }
        }
        Ok(())
    }

    /// Expand the table: a unit maps to the next entry, except that 0xFFFF
    /// followed by a count leaves that many units mapping to themselves.
    fn read_upcase(&mut self, s: Stream, len: u64, checksum: u32) -> Result<Vec<u16>> {
        let mut raw = vec![0u8; len as usize];
        self.read_stream(s, 0, &mut raw)?;
        if raw.iter().fold(0u32, |s, &v| s.rotate_right(1).wrapping_add(v as u32)) != checksum || !len.is_multiple_of(2) {
            return Err(Error::Corrupt);
        }
        let mut table: Vec<u16> = Vec::new();
        let mut i = 0;
        while i + 1 < raw.len() && table.len() < 0x10000 {
            let v = u16at(&raw, i);
            i += 2;
            if v == 0xFFFF && i + 1 < raw.len() {
                let n = u16at(&raw, i) as usize;
                i += 2;
                if n == 0 || table.len() + n > 65536 {
                    return Err(Error::Corrupt);
                }
                for _ in 0..n {
                    if table.len() >= 0x10000 {
                        break;
                    }
                    table.push(table.len() as u16);
                }
            } else {
                table.push(v);
            }
        }
        if table.len() != 65536 || i != raw.len() || (0..128).any(|u| table[u] != if (97..=122).contains(&u) { (u - 32) as u16 } else { u as u16 }) {
            return Err(Error::Corrupt);
        }
        Ok(table)
    }

    /// Every file and directory in `dir`, until `stop` says so.
    fn scan(&mut self, dir: Stream, mut stop: impl FnMut(&Found, &[u16]) -> bool) -> Result<Option<Found>> {
        let mut set: Vec<[u8; 32]> = Vec::new();
        let mut want = 0usize;
        let mut hit = None;
        let clusters = self.clusters;
        let mut off = 0u64;
        let mut start = 0;
        self.entries(dir, |e| {
            let here = off;
            off += 32;
            if want > 0 {
                // Inside a set: secondary entries have the top two bits set.
                if e[0] & 0xC0 != 0xC0 {
                    want = 0;
                    set.clear();
                } else {
                    set.push(*e);
                    want -= 1;
                    if want > 0 {
                        return false;
                    }
                    if let Some((mut found, units)) = parse_set(&set, clusters) {
                        found.parent = dir;
                        found.offset = start;
                        if stop(&found, &units) {
                            hit = Some(found);
                            return true;
                        }
                    }
                    set.clear();
                    return false;
                }
            }
            if e[0] == 0x85 {
                let n = e[1] as usize;
                if (2..=255).contains(&n) {
                    start = here;
                    set.clear();
                    set.push(*e);
                    want = n;
                }
            }
            false
        })?;
        Ok(hit)
    }

    fn find(&mut self, dir: Stream, want: &str) -> Result<Option<Found>> {
        // An empty directory may have no clusters at all (first cluster 0,
        // length 0); there is nothing in it to find, which is not corruption.
        if dir.first == 0 {
            return Ok(None);
        }
        let want: Vec<u16> = want.encode_utf16().collect();
        let table = core::mem::take(&mut self.upcase);
        let me_up = |u: u16, t: &[u16]| match t.get(u as usize) {
            Some(&v) => v,
            None if t.is_empty() && (b'a' as u16..=b'z' as u16).contains(&u) => u - 32,
            None => u,
        };
        let r = self.scan(dir, |_, units| units.len() == want.len() && units.iter().zip(&want).all(|(&x, &y)| me_up(x, &table) == me_up(y, &table)));
        self.upcase = table;
        r
    }

    fn lookup(&mut self, path: &str) -> Result<Option<Found>> {
        let parts = components(path)?;
        let mut dir = self.root_stream();
        let mut found = None;
        for (i, part) in parts.iter().enumerate() {
            let mut f = self.find(dir, part)?.ok_or(Error::NotFound)?;
            f.owner = found.take().map(alloc::boxed::Box::new);
            if i + 1 < parts.len() {
                if !f.dir {
                    return Err(Error::NotDir);
                }
                dir = f.stream;
            }
            found = Some(f);
        }
        Ok(found)
    }

    pub fn read_dir(&mut self, path: &str) -> Result<Vec<Entry>> {
        let dir = match self.lookup(path)? {
            None => self.root_stream(),
            Some(f) if f.dir => f.stream,
            Some(_) => return Err(Error::NotDir),
        };
        // An empty directory has no clusters at all.
        if dir.first == 0 {
            return Ok(Vec::new());
        }
        let mut out = Vec::new();
        self.scan(dir, |f, _| {
            out.push(Entry { name: f.name.clone(), dir: f.dir, size: if f.dir { 0 } else { f.size } });
            false
        })?;
        Ok(out)
    }

    pub fn stat(&mut self, path: &str) -> Result<Entry> {
        Ok(match self.lookup(path)? {
            None => Entry { name: String::new(), dir: true, size: 0 },
            Some(f) => Entry { name: f.name.clone(), dir: f.dir, size: if f.dir { 0 } else { f.size } },
        })
    }

    pub fn reader(&mut self, path: &str) -> Result<Reader> {
        let f = self.lookup(path)?.ok_or(Error::IsDir)?;
        if f.dir { return Err(Error::IsDir); }
        Ok(Reader { stream: f.stream, size: f.size, valid: f.valid, cursor: None })
    }

    pub fn read_file(&mut self, file: &mut Reader, pos: u64, buf: &mut [u8]) -> Result<usize> {
        if pos >= file.size { return Ok(0); }
        let want = (file.size-pos).min(buf.len() as u64) as usize;
        let real = file.valid.min(file.size).saturating_sub(pos).min(want as u64) as usize;
        self.cursor = file.cursor;
        let result = if real > 0 { self.read_stream(file.stream, pos, &mut buf[..real]) } else { Ok(()) };
        file.cursor = self.cursor;
        result?;
        buf[real..want].fill(0);
        Ok(want)
    }

    pub fn read_at(&mut self, path: &str, pos: u64, buf: &mut [u8]) -> Result<usize> {
        let f = self.lookup(path)?.ok_or(Error::IsDir)?;
        if f.dir {
            return Err(Error::IsDir);
        }
        if pos >= f.size || buf.is_empty() {
            return Ok(0);
        }
        let want = (f.size - pos).min(buf.len() as u64) as usize;
        let buf = &mut buf[..want];
        // Past the valid data length the file reads as zeros.
        let real = f.valid.min(f.size).saturating_sub(pos).min(want as u64) as usize;
        if real > 0 {
            self.read_stream(f.stream, pos, &mut buf[..real])?;
        }
        buf[real..].fill(0);
        Ok(want)
    }

    /// Bytes of a stream from `pos`: adjacent clusters in one request,
    /// whole sectors straight into `buf`.
    fn read_stream(&mut self, s: Stream, mut pos: u64, buf: &mut [u8]) -> Result<()> {
        let cb = 1u64 << self.cluster_shift;
        let mut done = 0;
        while done < buf.len() {
            let index = pos >> self.cluster_shift;
            if index > u32::MAX as u64 {
                return Err(Error::Corrupt);
            }
            let c = self.cluster_of(s, index as u32)?.ok_or(Error::Corrupt)?;
            let within = pos & (cb - 1);
            let left = (buf.len() - done) as u64;
            let mut run = 1u64;
            if s.contiguous {
                run = (within + left).div_ceil(cb).min(self.clusters as u64 + 2 - c as u64);
            } else {
                let mut last = c;
                while run * cb - within < left {
                    match self.next(last)? {
                        Some(n) if n == last + 1 => {
                            last = n;
                            run += 1;
                        }
                        _ => break,
                    }
                }
                self.cursor = Some((s.first, index as u32 + run as u32 - 1, last));
            }
            let lba = self.heap_start + (((c - 2) as u64) << (self.cluster_shift - 9)) + within / SECTOR as u64;
            let span = (run * cb - within).min(left) as usize;
            let head = (within % SECTOR as u64) as usize;
            if head != 0 || span < SECTOR {
                let mut sec = [0u8; SECTOR];
                self.dev.read(lba, &mut sec)?;
                let n = (SECTOR - head).min(span);
                buf[done..done + n].copy_from_slice(&sec[head..head + n]);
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
}

/// A File entry set, if it is well formed: its checksum right, a Stream
/// Extension second, and enough File Name entries for the name's length.
fn parse_set(set: &[[u8; 32]], clusters: u32) -> Option<(Found, Vec<u16>)> {
    let file = &set[0];
    if u16at(file, 2) != set_checksum(set) {
        return None;
    }
    let stream = set.get(1).filter(|s| s[0] == 0xC0)?;
    let name_len = stream[3] as usize;
    if name_len == 0 || set.len() < 2 + name_len.div_ceil(15) {
        return None;
    }
    let mut units = Vec::with_capacity(name_len);
    for e in &set[2..] {
        if e[0] != 0xC1 {
            break;
        }
        for k in 0..15 {
            if units.len() < name_len {
                units.push(u16at(e, 2 + k * 2));
            }
        }
    }
    if units.len() != name_len {
        return None;
    }
    let dir = u16at(file, 4) & 0x10 != 0;
    let flags = stream[1];
    let first = u32at(stream, 20);
    let size = u64at(stream, 24);
    let valid = u64at(stream, 8);
    // No clusters (an empty file) is fine; a cluster out of range is not.
    if first != 0 && (first < 2 || first >= clusters + 2) {
        return None;
    }
    let found = Found {
        name: char::decode_utf16(units.iter().copied()).map(|r| r.unwrap_or('\u{FFFD}')).collect(),
        dir,
        stream: Stream { first, contiguous: flags & 2 != 0, len: Some(size) },
        size,
        valid,
        parent: Stream { first: 0, contiguous: false, len: Some(0) },
        offset: 0,
        raw: set.to_vec(),
        owner: None,
    };
    Some((found, units))
}
