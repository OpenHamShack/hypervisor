//! Allocation and publication follow spec §8.1 with device flushes between
//! phases. In particular a cache eviction must never publish a directory
//! entry before its allocation bitmap. Directory sets are written directly,
//! primary sector last; a cut across sectors can leave a checksum mismatch
//! for fsck to repair. exFAT has no journal and cannot make that atomic.

use super::*;

impl<D: BlockDevice> ExFat<D> {
    pub fn read_only(&self) -> bool {
        self.read_only || self.failed
    }

    pub fn set_time(&mut self, local_secs: u64) {
        self.stamp = crate::fat::dos_time(local_secs);
    }

    fn state(&mut self, dirty: bool) -> Result<()> {
        let mut boot = [0; SECTOR];
        self.dev.read(0, &mut boot)?;
        let flags = (u16at(&boot, 106) & !0x0A) | if dirty { 2 } else { 0 };
        boot[106..108].copy_from_slice(&flags.to_le_bytes());
        // Unknown is preferable to leaving a stale allocation percentage.
        // Both fields are excluded from the boot-region checksum.
        boot[112] = 0xFF;
        self.dev.write(0, &boot)?;
        self.dev.flush()
    }

    fn begin(&mut self) -> Result<()> {
        if self.read_only() {
            return Err(Error::ReadOnly);
        }
        self.writing = true;
        if !self.marked {
            self.marked = true;
            self.state(true)?;
        }
        Ok(())
    }

    fn barrier(&mut self) -> Result<()> {
        self.cache.flush(&mut self.dev)?;
        self.dev.flush()
    }

    fn finish<T>(&mut self, r: Result<T>) -> Result<T> {
        if matches!(r, Err(Error::Io | Error::Corrupt)) || (self.writing && r.as_ref().err() == Some(&Error::ReadOnly)) {
            // A retry must not replay partially published metadata or clear
            // the dirty flag after an earlier, uncertain operation.
            self.failed = true;
            self.cache.clear();
        }
        self.cursor = None;
        self.writing = false;
        r
    }

    /// Eject barrier. A volume mounted dirty is left dirty for a real fsck.
    pub fn flush(&mut self) -> Result<()> {
        if self.failed {
            return Err(Error::Io);
        }
        let r = (|| {
            self.barrier()?;
            if self.marked && !self.was_dirty {
                self.state(false)?;
            }
            self.marked = false;
            Ok(())
        })();
        if r.is_err() {
            self.failed = true;
        }
        self.finish(r)
    }

    fn cb(&self) -> u64 {
        1 << self.cluster_shift
    }

    fn cluster_lba(&self, c: u32) -> u64 {
        self.heap_start + (((c - 2) as u64) << (self.cluster_shift - 9))
    }

    fn set_fat(&mut self, c: u32, value: u32) -> Result<()> {
        if !self.valid(c) {
            return Err(Error::Corrupt);
        }
        let sec = self.cache.modify(&mut self.dev, self.fat_start + c as u64 / 128)?;
        let at = (c % 128) as usize * 4;
        sec[at..at + 4].copy_from_slice(&value.to_le_bytes());
        self.cursor = None;
        Ok(())
    }

    fn bitmap_bit(&mut self, c: u32, value: Option<bool>) -> Result<bool> {
        if !self.valid(c) {
            return Err(Error::Corrupt);
        }
        let bitmap = self.bitmap.ok_or(Error::Corrupt)?;
        let off = (c - 2) as u64 / 8;
        let lba = self.stream_lba(bitmap, off)?.ok_or(Error::Corrupt)?;
        let at = (off % SECTOR as u64) as usize;
        let mask = 1 << ((c - 2) % 8);
        let old = self.cache.read(&mut self.dev, lba)?[at] & mask != 0;
        if let Some(v) = value {
            let byte = &mut self.cache.modify(&mut self.dev, lba)?[at];
            if v {
                *byte |= mask;
            } else {
                *byte &= !mask;
            }
        }
        Ok(old)
    }

    /// No disk changes until enough space has been found. Prefer the end
    /// of a contiguous stream, then scan once from the allocation hint.
    fn plan(&mut self, count: u64, prefer: Option<u32>) -> Result<Vec<u32>> {
        if count > self.clusters as u64 {
            return Err(Error::NoSpace);
        }
        let mut out = Vec::new();
        if count == 0 {
            return Ok(out);
        }
        out.try_reserve_exact(count as usize).map_err(|_| Error::TooBig)?;
        if let Some(first) = prefer
            && first as u64 + count <= self.clusters as u64 + 2 {
            for c in first..first + count as u32 {
                if self.bitmap_bit(c, None)? {
                    break;
                }
                out.push(c);
            }
            if out.len() as u64 == count {
                return Ok(out);
            }
            out.clear();
        }
        let start = self.next_free.max(2).min(self.clusters + 1);
        for i in 0..self.clusters {
            let c = 2 + ((start as u64 - 2 + i as u64) % self.clusters as u64) as u32;
            if !self.bitmap_bit(c, None)? {
                out.push(c);
                if out.len() as u64 == count {
                    return Ok(out);
                }
            }
        }
        Err(Error::NoSpace)
    }

    fn contiguous(cs: &[u32]) -> bool {
        !cs.is_empty() && cs.windows(2).all(|w| w[1] == w[0] + 1)
    }

    /// Validate the complete chain before changing or freeing any of it.
    /// Long chains left by interrupted extension need fsck, not guessing
    /// whether the tail is still owned by another directory entry.
    pub(super) fn chain(&mut self, s: Stream) -> Result<Vec<u32>> {
        if s.first == 0 {
            return if s.len == Some(0) { Ok(Vec::new()) } else { Err(Error::Corrupt) };
        }
        let count = s.len.map(|n| n.div_ceil(self.cb()));
        if count.is_some_and(|n| n == 0 || n > self.clusters as u64) {
            return Err(Error::Corrupt);
        }
        let mut out = Vec::new();
        if let Some(n) = count {
            out.try_reserve_exact(n as usize).map_err(|_| Error::TooBig)?;
        }
        let mut c = s.first;
        // Root length comes from its chain, but the directory size limit
        // still applies. A loop on a huge corrupt volume must not grow a
        // volume-sized allocation before it is diagnosed.
        let limit = count.unwrap_or(MAX_DIR / self.cb()).min(self.clusters as u64) as u32;
        for i in 0..limit {
            if !self.valid(c) || !self.bitmap_bit(c, None)? {
                return Err(Error::Corrupt);
            }
            out.try_reserve(1).map_err(|_| Error::TooBig)?;
            out.push(c);
            if s.contiguous {
                if Some(i as u64 + 1) == count {
                    return Ok(out);
                }
                c += 1;
            } else {
                match self.next(c)? {
                    None => return if count.is_none_or(|n| n == out.len() as u64) { Ok(out) } else { Err(Error::Corrupt) },
                    Some(n) => {
                        if count.is_some_and(|n| out.len() as u64 >= n) {
                            return Err(Error::Corrupt);
                        }
                        c = n;
                    }
                }
            }
        }
        Err(Error::Corrupt)
    }

    fn stream_for(&self, cs: &[u32], len: u64) -> Stream {
        Stream { first: cs.first().copied().unwrap_or(0), contiguous: Self::contiguous(cs), len: Some(len) }
    }

    /// New FAT entries first, bitmap second. Only afterwards may an old
    /// chain be linked to the new allocation: before then that chain is
    /// still live, and must not run through bitmap-free clusters.
    fn allocate(&mut self, cs: &[u32], chained: bool) -> Result<()> {
        if cs.is_empty() {
            return Ok(());
        }
        if chained {
            for (i, &c) in cs.iter().enumerate() {
                self.set_fat(c, cs.get(i + 1).copied().unwrap_or(u32::MAX))?;
            }
            self.barrier()?;
        }
        for &c in cs {
            self.bitmap_bit(c, Some(true))?;
        }
        self.barrier()?;
        self.next_free = cs.last().copied().unwrap_or(2).saturating_add(1);
        Ok(())
    }

    fn release(&mut self, cs: &[u32]) -> Result<()> {
        // The caller has durably removed all references, including a
        // chained stream's last FAT link, before reaching here.
        for &c in cs {
            self.set_fat(c, 0)?;
        }
        self.barrier()?;
        for &c in cs {
            self.cache.forget(self.cluster_lba(c), self.cb() / SECTOR as u64);
            self.bitmap_bit(c, Some(false))?;
        }
        self.barrier()
    }

    fn data(&mut self, cs: &[u32], mut off: u64, mut bytes: &[u8]) -> Result<()> {
        while !bytes.is_empty() {
            let c = *cs.get((off / self.cb()) as usize).ok_or(Error::Corrupt)?;
            let within = off % self.cb();
            let lba = self.cluster_lba(c) + within / SECTOR as u64;
            let head = (within % SECTOR as u64) as usize;
            if head == 0 && bytes.len() >= SECTOR {
                let index = (off / self.cb()) as usize;
                let mut span = self.cb() - within;
                let limit = bytes.len().min(64 << 10) as u64;
                let mut i = index + 1;
                while span < limit && i < cs.len() && cs[i] == cs[i - 1] + 1 {
                    span += self.cb();
                    i += 1;
                }
                let n = span.min(limit) as usize / SECTOR * SECTOR;
                self.cache.forget(lba, (n / SECTOR) as u64);
                self.dev.write(lba, &bytes[..n])?;
                off += n as u64;
                bytes = &bytes[n..];
                continue;
            }
            let n = bytes.len().min(SECTOR - head);
            let mut sec = [0; SECTOR];
            if head != 0 || n != SECTOR {
                self.dev.read(lba, &mut sec)?;
            }
            sec[head..head + n].copy_from_slice(&bytes[..n]);
            self.cache.forget(lba, 1);
            self.dev.write(lba, &sec)?;
            off += n as u64;
            bytes = &bytes[n..];
        }
        Ok(())
    }

    fn zero(&mut self, cs: &[u32], mut off: u64, end: u64) -> Result<()> {
        let zeros = [0; 8192];
        while off < end {
            let n = (end - off).min(zeros.len() as u64) as usize;
            self.data(cs, off, &zeros[..n])?;
            off += n as u64;
        }
        Ok(())
    }

    fn mutable(&self, f: &Found) -> Result<()> {
        if u16at(&f.raw[0], 4) & 1 != 0 {
            return Err(Error::ReadOnly);
        }
        // Preserve unknown extensions by refusing to modify their owner.
        // In particular a vendor allocation must not be silently leaked.
        let names = (f.raw[1][3] as usize).div_ceil(15);
        if f.raw.len() != names + 2 || f.raw[2..].iter().any(|e| e[0] != 0xC1) {
            return Err(Error::Unsupported);
        }
        if f.valid > f.size || (f.dir && (f.valid != f.size || f.size > MAX_DIR || !f.size.is_multiple_of(self.cb()))) {
            return Err(Error::Corrupt);
        }
        Ok(())
    }

    fn parent<'a>(&mut self, path: &'a str) -> Result<(Option<Found>, Stream, &'a str)> {
        let parts = components(path)?;
        let name = *parts.last().ok_or(Error::Invalid)?;
        crate::name::long_units(name)?;
        let mut parent = None;
        let mut stream = self.root_stream();
        for part in &parts[..parts.len() - 1] {
            let mut f = self.find(stream, part)?.ok_or(Error::NotFound)?;
            f.owner = parent.take().map(alloc::boxed::Box::new);
            if !f.dir {
                return Err(Error::NotDir);
            }
            self.mutable(&f)?;
            stream = f.stream;
            parent = Some(f);
        }
        Ok((parent, stream, name))
    }

    fn hash(&self, units: &[u16]) -> u16 {
        units.iter().fold(0u16, |mut h, &u| {
            for b in self.upcase[u as usize].to_le_bytes() {
                h = h.rotate_right(1).wrapping_add(b as u16);
            }
            h
        })
    }

    fn new_set(&self, name: &str, dir: bool) -> Result<Vec<[u8; 32]>> {
        let units = crate::name::long_units(name)?;
        let mut set = vec![[0; 32]; 2 + units.len().div_ceil(15)];
        set[0][0] = 0x85;
        set[0][1] = (set.len() - 1) as u8;
        set[0][4] = if dir { 0x10 } else { 0x20 };
        for at in [8, 12, 16] {
            set[0][at..at + 2].copy_from_slice(&self.stamp.1.to_le_bytes());
            set[0][at + 2..at + 4].copy_from_slice(&self.stamp.0.to_le_bytes());
        }
        set[1][0] = 0xC0;
        set[1][1] = 1;
        set[1][3] = units.len() as u8;
        set[1][4..6].copy_from_slice(&self.hash(&units).to_le_bytes());
        for (i, part) in units.chunks(15).enumerate() {
            set[i + 2][0] = 0xC1;
            for (k, u) in part.iter().enumerate() {
                set[i + 2][2 + k * 2..4 + k * 2].copy_from_slice(&u.to_le_bytes());
            }
        }
        Ok(set)
    }

    fn set_stream(&self, raw: &mut [[u8; 32]], s: Stream, valid: u64) {
        raw[1][1] = 1 | if s.contiguous { 2 } else { 0 };
        raw[1][8..16].copy_from_slice(&valid.to_le_bytes());
        raw[1][20..24].copy_from_slice(&s.first.to_le_bytes());
        raw[1][24..32].copy_from_slice(&s.len.unwrap_or(0).to_le_bytes());
        raw[0][12..14].copy_from_slice(&self.stamp.1.to_le_bytes());
        raw[0][14..16].copy_from_slice(&self.stamp.0.to_le_bytes());
        if raw[0][4] & 0x10 == 0 {
            raw[0][4] |= 0x20;
        }
        let sum = set_checksum(raw);
        raw[0][2..4].copy_from_slice(&sum.to_le_bytes());
    }

    /// Coalesce slots sharing a sector, then publish the primary sector
    /// last. Updating a primary and stream in the same sector is atomic
    /// under the block-device contract. No dirty directory cache eviction
    /// can expose an entry earlier than this explicit publication.
    fn put_set(&mut self, dir: Stream, off: u64, raw: &[[u8; 32]]) -> Result<()> {
        let primary = self.stream_lba(dir, off)?.ok_or(Error::Corrupt)?;
        let mut sectors: Vec<(u64, [u8; SECTOR], [u8; SECTOR])> = Vec::new();
        for (i, e) in raw.iter().enumerate() {
            let pos = off + i as u64 * 32;
            let lba = self.stream_lba(dir, pos)?.ok_or(Error::Corrupt)?;
            let j = match sectors.iter().position(|s| s.0 == lba) {
                Some(j) => j,
                None => {
                    let mut sec = [0; SECTOR];
                    self.dev.read(lba, &mut sec)?;
                    sectors.push((lba, sec, sec));
                    sectors.len() - 1
                }
            };
            let at = (pos % SECTOR as u64) as usize;
            sectors[j].1[at..at + 32].copy_from_slice(e);
        }
        sectors.sort_by_key(|s| s.0 == primary);
        for (lba, sec, old) in sectors {
            if sec == old {
                continue;
            }
            if lba == primary {
                self.dev.flush()?;
            }
            self.cache.forget(lba, 1);
            self.dev.write(lba, &sec)?;
        }
        self.dev.flush()
    }

    fn update(&mut self, f: &Found, s: Stream, valid: u64) -> Result<Found> {
        let mut updated = f.clone();
        self.set_stream(&mut updated.raw, s, valid);
        let primary = self.stream_lba(f.parent, f.offset)?.ok_or(Error::Corrupt)?;
        let stream = self.stream_lba(f.parent, f.offset + 32)?.ok_or(Error::Corrupt)?;
        if f.dir && primary != stream {
            // A checksum mismatch must not hide an unchanged subtree.
            // Keep the old set live until a complete replacement exists.
            // New sets avoid splitting their primary and stream sectors.
            let (dest, off, owner) = self.reserve(f.owner.as_deref().cloned(), f.parent, updated.raw.len())?;
            updated.owner = owner.map(alloc::boxed::Box::new);
            self.put_set(dest, off, &updated.raw)?;
            self.delete(f)?;
            updated.parent = dest;
            updated.offset = off;
        } else {
            self.put_set(f.parent, f.offset, &updated.raw)?;
        }
        updated.stream = s;
        updated.size = s.len.unwrap_or(0);
        updated.valid = valid;
        Ok(updated)
    }

    fn delete(&mut self, f: &Found) -> Result<()> {
        // Invalidate the primary before secondary entries disappear, so
        // no intermediate entry set has a valid checksum and stale data.
        let mut primary = f.raw[0];
        primary[0] &= 0x7F;
        self.put_set(f.parent, f.offset, &[primary])?;
        let mut raw = f.raw.clone();
        for e in &mut raw {
            e[0] &= 0x7F;
        }
        self.put_set(f.parent, f.offset, &raw)
    }

    fn extend(&mut self, old: Stream, cs: &mut Vec<u32>, count: u64, directory: bool) -> Result<Stream> {
        let n = count.checked_sub(cs.len() as u64).ok_or(Error::Corrupt)?;
        let extra = self.plan(n, if old.contiguous { cs.last().and_then(|c| c.checked_add(1)) } else { None })?;
        if extra.is_empty() {
            return Ok(old);
        }
        let mut all = Vec::new();
        all.try_reserve_exact(cs.len() + extra.len()).map_err(|_| Error::TooBig)?;
        all.extend_from_slice(cs);
        all.extend_from_slice(&extra);
        self.begin()?;
        if directory {
            self.zero(&extra, 0, extra.len() as u64 * self.cb())?;
        }
        self.dev.flush()?;
        let contiguous = old.len.is_some() && Self::contiguous(&all) && (cs.is_empty() || old.contiguous);
        self.allocate(&extra, !contiguous)?;
        if !contiguous {
            // Conversion writes the old contiguous FAT too. Until the
            // stream flag changes readers still ignore those FAT entries.
            if old.contiguous {
                for (i, &c) in cs.iter().enumerate() {
                    self.set_fat(c, all[i + 1])?;
                }
            } else if let Some(&last) = cs.last() {
                self.set_fat(last, extra[0])?;
            }
            self.barrier()?;
        }
        *cs = all;
        Ok(Stream { first: cs[0], contiguous, len: old.len })
    }

    /// Find a reusable run, growing the directory when necessary. No
    /// unknown in-use entry is overwritten, even if our reader skips it.
    fn reserve(&mut self, mut owner: Option<Found>, mut dir: Stream, slots: usize) -> Result<(Stream, u64, Option<Found>)> {
        let mut cs = self.chain(dir)?;
        let mut off = 0;
        let mut run = 0;
        let mut start = 0;
        let mut end_seen = false;
        let mut skipped_end = None;
        loop {
            let capacity = cs.len() as u64 * self.cb();
            if off >= capacity {
                if capacity + self.cb() > MAX_DIR {
                    return Err(Error::NoSpace);
                }
                let count = cs.len() as u64 + 1;
                dir = self.extend(dir, &mut cs, count, true)?;
                if let Some(f) = &mut owner {
                    dir.len = Some(count * self.cb());
                    *f = self.update(f, dir, count * self.cb())?;
                }
            }
            if let Some(skipped) = skipped_end.take() {
                self.begin()?;
                self.put_set(dir, off, &[[0; 32]])?;
                let mut unused = [0; 32];
                unused[0] = 1;
                self.put_set(dir, skipped, &[unused])?;
            }
            let lba = self.stream_lba(dir, off)?.ok_or(Error::Corrupt)?;
            let at = (off % SECTOR as u64) as usize;
            let e = self.cache.read(&mut self.dev, lba)?[at];
            end_seen |= e == 0;
            if end_seen || e & 0x80 == 0 {
                if run == 0 && off % SECTOR as u64 == SECTOR as u64 - 32 {
                    if end_seen {
                        skipped_end = Some(off);
                    }
                    off += 32;
                    continue;
                }
                if run == 0 {
                    start = off;
                }
                run += 1;
                if run == slots {
                    // Bytes beyond an end marker are undefined, not
                    // necessarily zero. Preserve an end marker after us.
                    let next = off + 32;
                    if end_seen && next < cs.len() as u64 * self.cb() {
                        self.begin()?;
                        self.put_set(dir, next, &[[0; 32]])?;
                    }
                    return Ok((dir, start, owner));
                }
            } else {
                run = 0;
            }
            off += 32;
        }
    }

    pub fn write(&mut self, path: &str, bytes: &[u8]) -> Result<()> {
        let r = self.replace(path, bytes, false);
        self.finish(r)
    }

    fn replace(&mut self, path: &str, bytes: &[u8], directory: bool) -> Result<()> {
        if self.read_only() {
            return Err(Error::ReadOnly);
        }
        let (parent, dir, name) = self.parent(path)?;
        let old = self.find(dir, name)?;
        if let Some(f) = &old {
            if directory {
                return Err(Error::Exists);
            }
            if f.dir {
                return Err(Error::IsDir);
            }
            self.mutable(f)?;
        }
        let old_cs = match &old {
            Some(f) => self.chain(f.stream)?,
            None => Vec::new(),
        };
        let mut raw = match &old {
            Some(f) => f.raw.clone(),
            None => self.new_set(name, directory)?,
        };
        let (dest, off) = match &old {
            Some(f) => (f.parent, f.offset),
            None => {
                let (dest, off, _) = self.reserve(parent, dir, raw.len())?;
                (dest, off)
            }
        };
        let len = if directory { self.cb() } else { bytes.len() as u64 };
        let cs = self.plan(len.div_ceil(self.cb()), None)?;
        let stream = self.stream_for(&cs, len);
        self.begin()?;
        if directory {
            self.zero(&cs, 0, len)?;
        } else {
            self.data(&cs, 0, bytes)?;
        }
        self.dev.flush()?;
        self.allocate(&cs, !stream.contiguous)?;
        self.set_stream(&mut raw, stream, len);
        self.put_set(dest, off, &raw)?;
        self.release(&old_cs)
    }

    pub fn mkdir(&mut self, path: &str) -> Result<()> {
        let r = self.replace(path, &[], true);
        self.finish(r)
    }

    pub fn append(&mut self, path: &str, bytes: &[u8]) -> Result<()> {
        let r = (|| {
            let (_, dir, name) = self.parent(path)?;
            let Some(f) = self.find(dir, name)? else {
                return self.replace(path, bytes, false);
            };
            self.change(&f, f.size, bytes, None)
        })();
        self.finish(r)
    }

    /// Write at an offset, zero-filling a gap. Existing file required.
    pub fn write_at(&mut self, path: &str, off: u64, bytes: &[u8]) -> Result<()> {
        let r = (|| {
            let f = self.lookup(path)?.ok_or(Error::IsDir)?;
            self.change(&f, off, bytes, None)
        })();
        self.finish(r)
    }

    /// Resize an existing file. Extension reads as zero without exposing
    /// stale clusters: VDL stays unchanged until bytes are written.
    pub fn truncate(&mut self, path: &str, len: u64) -> Result<()> {
        let r = (|| {
            let f = self.lookup(path)?.ok_or(Error::IsDir)?;
            self.change(&f, 0, &[], Some(len))
        })();
        self.finish(r)
    }

    fn change(&mut self, f: &Found, off: u64, bytes: &[u8], truncate: Option<u64>) -> Result<()> {
        if self.read_only() {
            return Err(Error::ReadOnly);
        }
        if f.dir {
            return Err(Error::IsDir);
        }
        self.mutable(f)?;
        if truncate.is_none() && bytes.is_empty() {
            return Ok(());
        }
        let end = off.checked_add(bytes.len() as u64).ok_or(Error::TooBig)?;
        let len = truncate.unwrap_or(f.size.max(end));
        let count = len.div_ceil(self.cb());
        if count > self.clusters as u64 {
            return Err(Error::NoSpace);
        }
        let mut cs = self.chain(f.stream)?;
        let mut s = f.stream;
        if count > cs.len() as u64 {
            s = self.extend(s, &mut cs, count, false)?;
        }
        self.begin()?;
        let valid = if truncate.is_some() {
            f.valid.min(len)
        } else {
            if off > f.valid {
                self.zero(&cs, f.valid, off)?;
            }
            self.data(&cs, off, bytes)?;
            f.valid.max(end)
        };
        self.dev.flush()?;
        s.len = Some(len);
        if count == 0 {
            s.first = 0;
            s.contiguous = false;
        }
        self.update(f, s, valid)?;
        if count < cs.len() as u64 {
            if count != 0 && !s.contiguous {
                self.set_fat(cs[count as usize - 1], u32::MAX)?;
                self.barrier()?;
            }
            self.release(&cs[count as usize..])?;
        }
        Ok(())
    }

    pub fn remove(&mut self, path: &str) -> Result<()> {
        let r = (|| {
            if self.read_only() {
                return Err(Error::ReadOnly);
            }
            let f = self.lookup(path)?.ok_or(Error::Invalid)?;
            self.mutable(&f)?;
            if f.dir && f.stream.first != 0 {
                let mut occupied = false;
                self.entries(f.stream, |e| {
                    occupied |= e[0] & 0x80 != 0;
                    occupied
                })?;
                if occupied {
                    return Err(Error::NotEmpty);
                }
            }
            let cs = self.chain(f.stream)?;
            self.begin()?;
            self.delete(&f)?;
            self.release(&cs)
        })();
        self.finish(r)
    }

    pub fn rename(&mut self, from: &str, to: &str) -> Result<()> {
        let r = (|| {
            if self.read_only() {
                return Err(Error::ReadOnly);
            }
            let f = self.lookup(from)?.ok_or(Error::Invalid)?;
            self.mutable(&f)?;
            let (owner, dir, name) = self.parent(to)?;
            if let Some(existing) = self.find(dir, name)? {
                if existing.parent == f.parent && existing.offset == f.offset {
                    if existing.name == name {
                        return Ok(());
                    }
                    // Case-only rename also uses a new set: changing a
                    // multi-sector name in place can lose both spellings.
                } else {
                    return Err(Error::Exists);
                }
            }
            if f.dir {
                let parts = components(to)?;
                let mut ancestor = self.root_stream();
                for part in &parts[..parts.len() - 1] {
                    let a = self.find(ancestor, part)?.ok_or(Error::NotFound)?;
                    if a.stream.first == f.stream.first {
                        return Err(Error::Invalid);
                    }
                    ancestor = a.stream;
                }
            }
            let mut raw = self.new_set(name, f.dir)?;
            // Retain attributes and timestamps; only the name and its hash
            // change. exFAT directories have no dot or dot-dot entries.
            raw[0][4..].copy_from_slice(&f.raw[0][4..]);
            let name_len = raw[1][3];
            let hash = [raw[1][4], raw[1][5]];
            raw[1] = f.raw[1];
            raw[1][3] = name_len;
            raw[1][4..6].copy_from_slice(&hash);
            let sum = set_checksum(&raw);
            raw[0][2..4].copy_from_slice(&sum.to_le_bytes());
            let (dest, off, _) = self.reserve(owner, dir, raw.len())?;
            self.begin()?;
            self.put_set(dest, off, &raw)?;
            // A cut here can leave two names for one allocation. Publishing
            // the new name first keeps an entire moved subtree reachable.
            self.delete(&f)
        })();
        self.finish(r)
    }
}
