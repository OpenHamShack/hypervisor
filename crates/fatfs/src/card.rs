//! Card-wide write confinement, sticky errors and sector undo journal.
//! Keep ONE instance alive until reboot; remounting FAT must not reset it.
use crate::{BlockDevice, Error, Result, SECTOR, crc::crc32, layout::Layout};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct State {
    seq: u64,
    active: bool,
}
impl State {
    fn encode(self) -> [u8; SECTOR] {
        let mut b = [0; SECTOR];
        b[..8].copy_from_slice(b"IHVUNDO2");
        b[8..16].copy_from_slice(&self.seq.to_le_bytes());
        b[16] = self.active as u8;
        let crc = crc32(&b[..508]);
        b[508..].copy_from_slice(&crc.to_le_bytes());
        b
    }
    fn decode(b: &[u8; SECTOR]) -> Option<Self> {
        if &b[..8] != b"IHVUNDO2"
            || b[16] > 1
            || b[17..508].iter().any(|&v| v != 0)
            || crc32(&b[..508]) != u32::from_le_bytes(b[508..].try_into().ok()?)
        {
            return None;
        }
        Some(Self {
            seq: u64::from_le_bytes(b[8..16].try_into().ok()?),
            active: b[16] != 0,
        })
    }
}
/// Initial journal superblocks, written only by the offline image builder.
pub fn empty_journal() -> [u8; SECTOR] {
    State {
        seq: 0,
        active: false,
    }
    .encode()
}

/// Read-only selection of the persisted undo status (also used before repair).
pub fn journal_pending<D: BlockDevice>(dev: &mut D, l: Layout) -> Result<bool> {
    let mut a = [0; SECTOR];
    let mut b = a;
    dev.read(l.journal.first, &mut a)?;
    dev.read(l.journal.first + 1, &mut b)?;
    let s = match (State::decode(&a), State::decode(&b)) {
        (Some(a), Some(b)) => {
            let delta = b.seq.wrapping_sub(a.seq);
            if delta == 1 << 63 || delta == 0 && a != b {
                return Err(Error::Corrupt);
            }
            if delta != 0 && delta < 1 << 63 { b } else { a }
        }
        (Some(s), None) | (None, Some(s)) => s,
        _ => return Err(Error::Corrupt),
    };
    Ok(s.active)
}

pub struct Card<D> {
    dev: D,
    layout: Option<Layout>,
    locked: bool,
    readonly: bool,
    state: State,
    copy: usize,
    used: u64,
    health_record: bool,
    intent_active: bool,
    checked_after_error: bool,
    pinned_mapping: bool,
}
impl<D: BlockDevice> Card<D> {
    pub fn open(dev: D) -> Result<Self> {
        Self::open_mode(dev, false)
    }
    pub fn read_only(dev: D) -> Result<Self> {
        Self::open_mode(dev, true)
    }
    fn open_mode(mut dev: D, readonly: bool) -> Result<Self> {
        let layout = match Layout::read(&mut dev) {
            Ok(l) => Some(l),
            Err(Error::Unsupported) => None,
            Err(e) => return Err(e),
        };
        let mut card = Self {
            dev,
            layout,
            locked: false,
            readonly,
            state: State {
                seq: 0,
                active: false,
            },
            copy: 0,
            used: 0,
            health_record: false,
            intent_active: false,
            checked_after_error: false,
            pinned_mapping: false,
        };
        if let Some(l) = layout {
            let mut header = [0; SECTOR];
            card.dev.read(crate::check::MANIFEST_AT[0], &mut header)?;
            card.health_record = &header[..8] == b"IHVCRC03";
            if !card.health_record {
                card.dev.read(crate::check::MANIFEST_AT[1], &mut header)?;
                card.health_record = &header[..8] == b"IHVCRC03";
            }
            let mut blocks = [[0; SECTOR]; 2];
            for (i, b) in blocks.iter_mut().enumerate() {
                card.dev.read(l.journal.first + i as u64, b)?;
            }
            let (a, b) = (State::decode(&blocks[0]), State::decode(&blocks[1]));
            let (copy, state) = match (a, b) {
                (Some(a), Some(b)) => {
                    let d = b.seq.wrapping_sub(a.seq);
                    if d == 1 << 63 || (d == 0 && a != b) {
                        return Err(Error::Corrupt);
                    }
                    if d != 0 && d < 1 << 63 {
                        (1, b)
                    } else {
                        (0, a)
                    }
                }
                (Some(s), None) => (0, s),
                (None, Some(s)) => (1, s),
                _ => return Err(Error::Corrupt),
            };
            card.state = state;
            card.copy = copy;
            if state.active {
                if readonly {
                    return Err(Error::Dirty);
                }
                card.recover()?;
            }
        }
        Ok(card)
    }
    pub fn layout(&self) -> Option<Layout> {
        self.layout
    }
    pub fn locked(&self) -> bool {
        self.locked
    }
    pub fn checked_after_error(&self) -> bool {
        self.checked_after_error
    }
    pub fn mark_checked_after_error(&mut self) {
        self.checked_after_error = true;
    }
    pub fn into_device(self) -> D {
        self.dev
    }
    fn result<T>(&mut self, r: Result<T>) -> Result<T> {
        if matches!(
            r,
            Err(Error::Io | Error::Verify | Error::Corrupt | Error::JournalFull)
        ) {
            self.locked = true;
        }
        r
    }
    fn arm_intent(&mut self) -> Result<()> {
        if self.health_record && !self.intent_active {
            crate::check::intent(&mut self.dev, true)?;
            self.intent_active = true;
        }
        Ok(())
    }
    fn clear_intent(&mut self) -> Result<()> {
        if self.health_record && self.intent_active {
            crate::check::intent(&mut self.dev, false)?;
            self.intent_active = false;
        }
        Ok(())
    }
    fn save(&mut self, active: bool) -> Result<()> {
        let l = self.layout.ok_or(Error::ReadOnly)?;
        let next = State {
            seq: self.state.seq.checked_add(1).ok_or(Error::Corrupt)?,
            active,
        };
        let b = next.encode();
        let at = l.journal.first + (1 - self.copy) as u64;
        self.dev.write(at, &b)?;
        self.dev.flush()?;
        let mut check = [0; SECTOR];
        self.dev.read(at, &mut check)?;
        if b != check {
            return Err(Error::Verify);
        }
        self.state = next;
        self.copy = 1 - self.copy;
        self.used = 0;
        Ok(())
    }
    fn header(&self, index: u64, lba: u64, old: &[u8; SECTOR]) -> [u8; SECTOR] {
        let mut b = [0; SECTOR];
        b[..8].copy_from_slice(b"IHVREC02");
        b[8..16].copy_from_slice(&self.state.seq.to_le_bytes());
        b[16..24].copy_from_slice(&index.to_le_bytes());
        b[24..32].copy_from_slice(&lba.to_le_bytes());
        b[32..36].copy_from_slice(&crc32(old).to_le_bytes());
        let crc = crc32(&b[..508]);
        b[508..].copy_from_slice(&crc.to_le_bytes());
        b
    }
    fn record(&mut self, lba: u64) -> Result<()> {
        let l = self.layout.ok_or(Error::ReadOnly)?;
        if self.used >= (l.journal.count - 2) / 2 {
            return Err(Error::JournalFull);
        }
        let mut old = [0; SECTOR];
        self.dev.read(lba, &mut old)?;
        let at = l.journal.first + 2 + self.used * 2;
        let header = self.header(self.used, lba, &old);
        self.dev.write(at + 1, &old)?;
        self.dev.flush()?;
        self.dev.write(at, &header)?;
        self.dev.flush()?;
        // Verify the undo record before allowing the target overwrite.
        let mut b = [0; SECTOR];
        self.dev.read(at + 1, &mut b)?;
        if b != old {
            return Err(Error::Verify);
        }
        self.dev.read(at, &mut b)?;
        if b != header {
            return Err(Error::Verify);
        }
        self.used += 1;
        Ok(())
    }
    fn record_lba(&mut self, index: u64) -> Result<Option<u64>> {
        let l = self.layout.unwrap();
        let at = l.journal.first + 2 + index * 2;
        let mut h = [0; SECTOR];
        self.dev.read(at, &mut h)?;
        let word = |i| u64::from_le_bytes(h[i..i + 8].try_into().unwrap());
        if &h[..8] != b"IHVREC02"
            || word(8) != self.state.seq
            || word(16) != index
            || crc32(&h[..508]) != u32::from_le_bytes(h[508..].try_into().unwrap())
        {
            return Ok(None);
        }
        let lba = word(24);
        if !l.data.contains(lba, 1) || h[36..508].iter().any(|&v| v != 0) {
            return Err(Error::Corrupt);
        }
        Ok(Some(lba))
    }
    fn recover(&mut self) -> Result<()> {
        let l = self.layout.unwrap();
        let mut count = 0;
        while count < (l.journal.count - 2) / 2 && self.record_lba(count)?.is_some() {
            count += 1;
        }
        // Inspect the complete undo set before the first recovery write. A
        // damaged late record must not cause a partial, speculative rollback.
        for i in 0..count {
            let at = l.journal.first + 2 + i * 2;
            let mut h = [0; SECTOR];
            let mut old = h;
            self.dev.read(at, &mut h)?;
            self.dev.read(at + 1, &mut old)?;
            if crc32(&old) != u32::from_le_bytes(h[32..36].try_into().unwrap()) {
                return Err(Error::Corrupt);
            }
        }
        for i in (0..count).rev() {
            let lba = self.record_lba(i)?.ok_or(Error::Corrupt)?;
            let at = l.journal.first + 2 + i * 2;
            let mut h = [0; SECTOR];
            let mut old = h;
            self.dev.read(at, &mut h)?;
            self.dev.read(at + 1, &mut old)?;
            if crc32(&old) != u32::from_le_bytes(h[32..36].try_into().unwrap()) {
                return Err(Error::Corrupt);
            }
            self.dev.write(lba, &old)?;
            self.dev.flush()?;
            let mut check = [0; SECTOR];
            self.dev.read(lba, &mut check)?;
            if check != old {
                return Err(Error::Verify);
            }
        }
        self.save(false)
    }
    fn write_inner(&mut self, lba: u64, b: &[u8]) -> Result<()> {
        if self.locked {
            return Err(Error::WriteLocked);
        }
        if self.readonly {
            return Err(Error::ReadOnly);
        }
        let l = self.layout.ok_or(Error::ReadOnly)?;
        if b.is_empty() {
            return Ok(());
        }
        if !b.len().is_multiple_of(SECTOR) || !l.data.contains(lba, (b.len() / SECTOR) as u64) {
            return Err(Error::ReadOnly);
        }
        self.arm_intent()?;
        let auto = !self.state.active;
        if auto {
            self.save(true)?;
        }
        for (i, bytes) in b.chunks_exact(SECTOR).enumerate() {
            let at = lba + i as u64;
            self.record(at)?;
            self.dev.write(at, bytes)?;
            self.dev.flush()?;
            let mut check = [0; SECTOR];
            self.dev.read(at, &mut check)?;
            if check.as_slice() != bytes {
                return Err(Error::Verify);
            }
        }
        if auto {
            self.dev.flush()?;
            self.save(false)?;
            self.clear_intent()?;
        }
        Ok(())
    }
}
impl<D: BlockDevice> BlockDevice for Card<D> {
    fn sectors(&self) -> u64 {
        self.dev.sectors()
    }
    fn read(&mut self, lba: u64, b: &mut [u8]) -> Result<()> {
        let r = self.dev.read(lba, b);
        self.result(r)
    }
    fn write(&mut self, lba: u64, b: &[u8]) -> Result<()> {
        let r = self.write_inner(lba, b);
        self.result(r)
    }
    fn flush(&mut self) -> Result<()> {
        if self.locked {
            return Err(Error::WriteLocked);
        }
        if self.readonly {
            return Ok(());
        }
        let r = self.dev.flush();
        self.result(r)
    }
    fn poison(&mut self) {
        self.locked = true;
        self.dev.poison();
    }
    fn pin_mapping(&mut self) {
        self.pinned_mapping = true;
    }
    fn write_locked(&self) -> bool {
        self.locked
    }
    fn atomic_sector_writes(&self) -> bool {
        self.layout.is_some() && !self.readonly && !self.locked
    }
    fn repair_card(&mut self) -> Result<bool> {
        if self.locked {
            return Err(Error::WriteLocked);
        }
        if self.readonly || self.state.active {
            return Err(Error::ReadOnly);
        }
        let l = self.layout.ok_or(Error::ReadOnly)?;
        let r = (|| {
            let q = crate::check::quick(&mut self.dev, l)?;
            let volumes = [
                crate::check::full(&mut self.dev, l.boot)?,
                crate::check::full(&mut self.dev, l.data)?,
            ];
            if self.pinned_mapping && (!volumes[1].mirrors || !volumes[1].copies[0].lost.is_empty())
            {
                return Err(Error::ReadOnly);
            }
            let changed = crate::check::repair(&mut self.dev, l, &q, &volumes)?;
            let q = crate::check::quick(&mut self.dev, l)?;
            if q.problems
                .iter()
                .any(|s| s != "last card write failed or was interrupted")
            {
                return Err(Error::Corrupt);
            }
            for e in [l.boot, l.data] {
                let r = crate::check::full(&mut self.dev, e)?;
                if !r.mirrors || r.dirty || !r.copies[0].consistent() {
                    return Err(Error::Corrupt);
                }
            }
            if q.last_error {
                crate::check::acknowledge(&mut self.dev)?;
            }
            Ok(changed)
        })();
        self.result(r)
    }
    fn legacy_writes(&self) -> bool {
        false
    }
    fn begin_transaction(&mut self) -> Result<()> {
        if self.locked {
            return Err(Error::WriteLocked);
        }
        if self.readonly {
            return Err(Error::ReadOnly);
        }
        if self.state.active {
            return Ok(());
        }
        let r = self.arm_intent().and_then(|_| self.save(true));
        self.result(r)
    }
    fn end_transaction(&mut self) -> Result<()> {
        if self.locked {
            return Err(Error::WriteLocked);
        }
        if self.readonly {
            return Err(Error::ReadOnly);
        }
        if !self.state.active {
            return Ok(());
        }
        let r = (|| {
            self.dev.flush()?;
            self.save(false)?;
            self.clear_intent()
        })();
        self.result(r)
    }
    fn abort_transaction(&mut self) -> Result<bool> {
        if self.locked {
            return Err(Error::WriteLocked);
        }
        if !self.state.active {
            return Ok(true);
        }
        let r = self.recover();
        self.result(r).map(|_| true)
    }
    fn boot_write(&mut self, lba: u64, b: &[u8]) -> Result<()> {
        if self.locked {
            return Err(Error::WriteLocked);
        }
        if self.readonly {
            return Err(Error::ReadOnly);
        }
        let l = self.layout.ok_or(Error::ReadOnly)?;
        if !b.len().is_multiple_of(SECTOR) || !l.boot_writable(lba, (b.len() / SECTOR) as u64) {
            return Err(Error::ReadOnly);
        }
        let r = self.arm_intent().and_then(|_| self.dev.write(lba, b));
        self.result(r)
    }
}
