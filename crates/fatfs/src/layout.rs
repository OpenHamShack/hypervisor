//! Offline-created card layout. Runtime never changes the MBR or descriptors.
use crate::{BlockDevice, Error, Result, SECTOR, crc::crc32};

pub const MAGIC: &[u8; 8] = b"IHVCARD2";
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Extent {
    pub first: u64,
    pub count: u64,
}
impl Extent {
    pub fn end(self) -> Option<u64> {
        self.first.checked_add(self.count)
    }
    pub fn contains(self, first: u64, count: u64) -> bool {
        count != 0
            && first >= self.first
            && first
                .checked_add(count)
                .zip(self.end())
                .is_some_and(|(a, b)| a <= b)
    }
    fn overlaps(self, other: Self) -> bool {
        self.first < other.end().unwrap_or(0) && other.first < self.end().unwrap_or(0)
    }
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Layout {
    pub id: u64,
    pub boot: Extent,
    pub data: Extent,
    pub journal: Extent,
    pub slots: [Extent; 2],
    pub recovery: Extent,
    pub state: Extent,
    pub recovery_len: u32,
    pub recovery_crc: u32,
}
impl Layout {
    pub fn encode(self) -> [u8; SECTOR] {
        let mut b = [0; SECTOR];
        b[..8].copy_from_slice(MAGIC);
        b[8..16].copy_from_slice(&self.id.to_le_bytes());
        for (i, e) in [
            self.boot,
            self.data,
            self.journal,
            self.slots[0],
            self.slots[1],
            self.recovery,
            self.state,
        ]
        .iter()
        .enumerate()
        {
            b[16 + i * 16..24 + i * 16].copy_from_slice(&e.first.to_le_bytes());
            b[24 + i * 16..32 + i * 16].copy_from_slice(&e.count.to_le_bytes());
        }
        b[128..132].copy_from_slice(&self.recovery_len.to_le_bytes());
        b[132..136].copy_from_slice(&self.recovery_crc.to_le_bytes());
        let crc = crc32(&b[..508]);
        b[508..].copy_from_slice(&crc.to_le_bytes());
        b
    }
    pub fn decode(b: &[u8; SECTOR]) -> Option<Self> {
        if &b[..8] != MAGIC
            || crc32(&b[..508]) != u32::from_le_bytes(b[508..].try_into().ok()?)
            || b[136..508].iter().any(|&v| v != 0)
        {
            return None;
        }
        let e = |i: usize| Extent {
            first: u64::from_le_bytes(b[16 + i * 16..24 + i * 16].try_into().unwrap()),
            count: u64::from_le_bytes(b[24 + i * 16..32 + i * 16].try_into().unwrap()),
        };
        Some(Self {
            id: u64::from_le_bytes(b[8..16].try_into().ok()?),
            boot: e(0),
            data: e(1),
            journal: e(2),
            slots: [e(3), e(4)],
            recovery: e(5),
            state: e(6),
            recovery_len: u32::from_le_bytes(b[128..132].try_into().ok()?),
            recovery_crc: u32::from_le_bytes(b[132..136].try_into().ok()?),
        })
    }
    pub fn read<D: BlockDevice + ?Sized>(dev: &mut D) -> Result<Self> {
        let mut a = [0; SECTOR];
        let mut b = a;
        dev.read(1, &mut a)?;
        dev.read(2, &mut b)?;
        let layout = match (Self::decode(&a), Self::decode(&b)) {
            (Some(a), Some(b)) if a == b => a,
            (Some(a), None) | (None, Some(a)) => a,
            (None, None) if &a[..8] != MAGIC && &b[..8] != MAGIC => return Err(Error::Unsupported),
            _ => return Err(Error::Corrupt),
        };
        layout.validate(dev)?;
        Ok(layout)
    }
    pub fn validate<D: BlockDevice + ?Sized>(self, dev: &mut D) -> Result<()> {
        let mut mbr = [0; SECTOR];
        dev.read(0, &mut mbr)?;
        if mbr[510..] != [0x55, 0xaa] {
            return Err(Error::Corrupt);
        }
        let parts = [self.boot, self.data, self.journal];
        for (i, p) in parts.iter().enumerate() {
            let at = 446 + i * 16;
            if (i < 2 && !matches!(mbr[at + 4], 0x0b | 0x0c))
                || (i == 2 && mbr[at + 4] != 0xda)
                || u32::from_le_bytes(mbr[at + 8..at + 12].try_into().unwrap()) as u64 != p.first
                || u32::from_le_bytes(mbr[at + 12..at + 16].try_into().unwrap()) as u64 != p.count
                || p.first < 2048
                || p.count == 0
                || p.end().is_none_or(|e| e > dev.sectors())
                || parts[..i].iter().any(|other| p.overlaps(*other))
            {
                return Err(Error::Corrupt);
            }
        }
        if mbr[494..510].iter().any(|&v| v != 0)
            || self.journal.count < 4
            || self.state.count != 2
            || self.recovery_len == 0
            || self.recovery.count.checked_mul(512).is_none_or(|n| self.recovery_len as u64 > n)
        {
            return Err(Error::Corrupt);
        }
        let files = [self.slots[0], self.slots[1], self.recovery, self.state];
        for (i, f) in files.iter().enumerate() {
            if !self.boot.contains(f.first, f.count) || files[..i].iter().any(|o| f.overlaps(*o)) {
                return Err(Error::Corrupt);
            }
        }
        Ok(())
    }
    pub fn boot_writable(self, lba: u64, n: u64) -> bool {
        self.slots
            .iter()
            .chain(core::iter::once(&self.state))
            .any(|e| e.contains(lba, n))
    }
}
