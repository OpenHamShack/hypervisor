//! Stage-0 ABI and allocation-free FAT32 reader. State sectors alternate in
//! an immutable FAT file: a reset never needs a FAT metadata transaction.
pub const HANDOFF: usize = 0x70020;
pub const COOKIE: u64 = 0x4e435a424f4f5400;
pub const MAX_IMAGE: usize = 8 << 20;
pub const NAMES: [&str; 2] = ["zboot-a.img", "zboot-b.img"];
pub type Result<T> = core::result::Result<T, &'static str>;

pub trait Disk {
    fn sectors(&self) -> u64;
    fn read(&mut self, sector: u64, data: &mut [u8; 512]) -> Result<()>;
    fn write(&mut self, sector: u64, data: &[u8; 512]) -> Result<()>;
}
// boot0 and zboot include this file by #[path]; both link mathkit, and on
// the board it uses the CRC32 instructions where this was a bitwise loop.
pub use crate::crc::{crc32, update as crc32_update};
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Image {
    pub len: u32,
    pub crc: u32,
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct State {
    pub sequence: u64,
    pub active: u8,
    pub trial: Option<u8>,
    pub attempts: u8,
    pub images: [Image; 2],
}
impl State {
    pub fn initial(image: Image) -> Self {
        Self {
            sequence: 0,
            active: 0,
            trial: None,
            attempts: 0,
            images: [image; 2],
        }
    }
    pub fn encode(self) -> [u8; 512] {
        let mut b = [0; 512];
        b[..8].copy_from_slice(b"NCZBOOT\x01");
        b[8..16].copy_from_slice(&self.sequence.to_le_bytes());
        b[16] = self.active;
        b[17] = self.trial.unwrap_or(255);
        b[18] = self.attempts;
        for (i, h) in self.images.iter().enumerate() {
            b[24 + i * 8..28 + i * 8].copy_from_slice(&h.len.to_le_bytes());
            b[28 + i * 8..32 + i * 8].copy_from_slice(&h.crc.to_le_bytes());
        }
        let crc = crc32(&b[..508]);
        b[508..].copy_from_slice(&crc.to_le_bytes());
        b
    }
    pub fn decode(b: &[u8; 512]) -> Option<Self> {
        if &b[..8] != b"NCZBOOT\x01"
            || crc32(&b[..508]) != n32(b, 508)
            || b[16] > 1
            || ![0, 1, 255].contains(&b[17])
            || b[17] == b[16]
            || b[18] > 3
            || (b[17] == 255 && b[18] != 0)
            || b[19..24].iter().chain(b[40..508].iter()).any(|&v| v != 0)
        {
            return None;
        }
        let images = core::array::from_fn(|i| Image {
            len: n32(b, 24 + i * 8),
            crc: n32(b, 28 + i * 8),
        });
        if images
            .iter()
            .any(|h| h.len == 0 || h.len as usize > MAX_IMAGE)
        {
            return None;
        }
        Some(Self {
            sequence: u64::from_le_bytes(b[8..16].try_into().ok()?),
            active: b[16],
            trial: (b[17] != 255).then_some(b[17]),
            attempts: b[18],
            images,
        })
    }
    pub fn queue(mut self, image: Image) -> Result<Self> {
        if self.trial.is_some() || image.len == 0 || image.len as usize > MAX_IMAGE {
            return Err("zboot: trial pending or bad image");
        }
        let slot = 1 - self.active;
        self.images[slot as usize] = image;
        self.trial = Some(slot);
        self.attempts = 0;
        Ok(self)
    }
    /// The caller must durably publish this state before loading the trial.
    pub fn boot(mut self) -> (u8, Self) {
        if let Some(slot) = self.trial {
            if self.attempts < 3 {
                self.attempts += 1;
                return (slot, self);
            }
            self.trial = None;
            self.attempts = 0;
        }
        (self.active, self)
    }
    pub fn confirm(mut self, slot: u8, sequence: u64) -> Option<Self> {
        if self.sequence != sequence || self.trial != Some(slot) || self.attempts == 0 {
            return None;
        }
        self.active = slot;
        self.trial = None;
        self.attempts = 0;
        Some(self)
    }
}
pub fn select(a: &[u8; 512], b: &[u8; 512]) -> Result<(usize, State)> {
    match (State::decode(a), State::decode(b)) {
        (Some(a), Some(b)) => {
            let d = b.sequence.wrapping_sub(a.sequence);
            if d == 1 << 63 || (d == 0 && a != b) {
                return Err("zboot: ambiguous state");
            }
            Ok(if d != 0 && d < 1 << 63 {
                (1, b)
            } else {
                (0, a)
            })
        }
        (Some(a), None) => Ok((0, a)),
        (None, Some(b)) => Ok((1, b)),
        _ => Err("zboot: invalid state"),
    }
}
fn n16(b: &[u8], i: usize) -> u16 {
    u16::from_le_bytes(b[i..i + 2].try_into().unwrap())
}
fn n32(b: &[u8], i: usize) -> u32 {
    u32::from_le_bytes(b[i..i + 4].try_into().unwrap())
}
#[derive(Clone, Copy)]
pub struct File {
    cluster: u32,
    pub len: usize,
}
pub struct Fat<D> {
    pub disk: D,
    fat: u64,
    data: u64,
    spc: u32,
    clusters: u32,
    root: u32,
}
impl<D: Disk> Fat<D> {
    pub fn open(mut disk: D) -> Result<Self> {
        let mut b = [0; 512];
        disk.read(0, &mut b)?;
        if b[510..] != [0x55, 0xaa] || !matches!(b[450], 0x0b | 0x0c) {
            return Err("zboot: FAT32 partition 1 required");
        }
        let first = n32(&b, 454) as u64;
        let count = n32(&b, 458) as u64;
        if first == 0 || count == 0 || first + count > disk.sectors() {
            return Err("zboot: partition bounds");
        }
        for i in 1..4 {
            let at = 446 + i * 16;
            let p = n32(&b, at + 8) as u64;
            let n = n32(&b, at + 12) as u64;
            if n != 0 && p < first + count && p + n > first {
                return Err("zboot: overlapping partitions");
            }
        }
        disk.read(first, &mut b)?;
        let spc = b[13] as u32;
        let reserved = n16(&b, 14) as u64;
        let fats = b[16] as u64;
        let fs = n32(&b, 36) as u64;
        let total = n32(&b, 32) as u64;
        let overhead = reserved + fats * fs;
        if b[510..] != [0x55, 0xaa]
            || n16(&b, 11) != 512
            || spc == 0
            || !spc.is_power_of_two()
            || spc > 128
            || reserved == 0
            || !(1..=2).contains(&fats)
            || fs == 0
            || total > count
            || total <= overhead
            || n16(&b, 17) != 0
            || n16(&b, 19) != 0
            || n16(&b, 22) != 0
            || n16(&b, 40) != 0
            || n16(&b, 42) != 0
        {
            return Err("zboot: FAT geometry");
        }
        let clusters = (total - overhead) / spc as u64;
        let root = n32(&b, 44);
        if !(65525..=0x0fff_ffee).contains(&clusters)
            || (clusters + 2) * 4 > fs * 512
            || root < 2
            || root as u64 >= clusters + 2
        {
            return Err("zboot: FAT bounds");
        }
        Ok(Self {
            disk,
            fat: first + reserved,
            data: first + overhead,
            spc,
            clusters: clusters as u32,
            root,
        })
    }
    fn valid(&self, c: u32) -> bool {
        (2..self.clusters + 2).contains(&c)
    }
    fn lba(&self, c: u32) -> Result<u64> {
        if !self.valid(c) {
            return Err("zboot: cluster bounds");
        }
        Ok(self.data + (c - 2) as u64 * self.spc as u64)
    }
    fn next(&mut self, c: u32) -> Result<u32> {
        self.lba(c)?;
        let mut b = [0; 512];
        self.disk.read(self.fat + c as u64 / 128, &mut b)?;
        // FAT0 is authoritative. A cut while mirroring an unrelated new
        // chain must not reject the unchanged, already-published active chain.
        let n = n32(&b, c as usize % 128 * 4) & 0x0fff_ffff;
        if n >= 0x0fff_fff8 {
            Ok(0)
        } else if self.valid(n) {
            Ok(n)
        } else {
            Err("zboot: invalid chain")
        }
    }
    pub fn find(&mut self, name: &[u8; 11]) -> Result<File> {
        let mut c = self.root;
        let mut found = None;
        let mut state_lfn = None;
        for _ in 0..256 / self.spc {
            let lba = self.lba(c)?;
            for s in 0..self.spc {
                let mut b = [0; 512];
                self.disk.read(lba + s as u64, &mut b)?;
                for e in b.chunks_exact(32) {
                    if e[0] == 0 {
                        return found.ok_or("zboot: file missing");
                    }
                    if e[11] == 0x0f {
                        // Only bootstate needs an LFN (nine letters). Check
                        // its complete single entry and bind it to the short
                        // entry by checksum, including across sector edges.
                        let positions = [1, 3, 5, 7, 9, 14, 16, 18, 20, 22, 24, 28, 30];
                        let valid = e[0] == 0x41
                            && e[12] == 0
                            && n16(e, 26) == 0
                            && positions.iter().enumerate().all(|(i, &at)| {
                                let ch = n16(e, at);
                                if i < 9 {
                                    ch <= 127 && (ch as u8).to_ascii_lowercase() == b"bootstate"[i]
                                } else if i == 9 {
                                    ch == 0
                                } else {
                                    ch == 0xffff
                                }
                            });
                        state_lfn = valid.then_some(e[13]);
                        continue;
                    }
                    let checksum = e[..11]
                        .iter()
                        .fold(0u8, |sum, &v| sum.rotate_right(1).wrapping_add(v));
                    let named =
                        &e[..11] == name || (name == b"BOOTSTATE  " && state_lfn == Some(checksum));
                    state_lfn = None;
                    if e[0] != 0xe5 && named && e[11] & 0x18 == 0 {
                        if found.is_some() {
                            return Err("zboot: duplicate file");
                        }
                        let cluster = ((n16(e, 20) as u32) << 16) | n16(e, 26) as u32;
                        self.lba(cluster)?;
                        let len = n32(e, 28) as usize;
                        if len == 0 || len > MAX_IMAGE {
                            return Err("zboot: file length");
                        }
                        found = Some(File { cluster, len });
                    }
                }
            }
            c = self.next(c)?;
            if c == 0 {
                return found.ok_or("zboot: file missing");
            }
        }
        Err("zboot: root too large or cyclic")
    }
    pub fn sectors_of(
        &mut self,
        file: File,
        mut visit: impl FnMut(&mut D, u64, usize) -> Result<()>,
    ) -> Result<()> {
        let mut c = file.cluster;
        let sectors = file.len.div_ceil(512);
        let mut index = 0;
        while index < sectors {
            let lba = self.lba(c)?;
            for s in 0..self.spc {
                if index == sectors {
                    break;
                }
                visit(&mut self.disk, lba + s as u64, index)?;
                index += 1;
            }
            if index < sectors {
                c = self.next(c)?;
                if c == 0 {
                    return Err("zboot: short chain");
                }
            }
        }
        Ok(())
    }
    pub fn state(&mut self) -> Result<([u64; 2], usize, State)> {
        let file = self.find(b"BOOTSTATE  ")?;
        if file.len != 1024 {
            return Err("zboot: state size");
        }
        let mut lbas = [0; 2];
        let mut bytes = [[0; 512]; 2];
        self.sectors_of(file, |disk, lba, i| {
            lbas[i] = lba;
            disk.read(lba, &mut bytes[i])
        })?;
        if lbas[0] == lbas[1] {
            return Err("zboot: state sectors alias");
        }
        let (copy, state) = select(&bytes[0], &bytes[1])?;
        Ok((lbas, copy, state))
    }
    pub fn save(&mut self, lbas: [u64; 2], copy: usize, mut state: State) -> Result<State> {
        state.sequence = state.sequence.wrapping_add(1);
        let bytes = state.encode();
        self.disk.write(lbas[1 - copy], &bytes)?;
        let mut b = [0; 512];
        self.disk.read(lbas[1 - copy], &mut b)?;
        if b != bytes {
            return Err("zboot: state readback");
        }
        Ok(state)
    }
    pub fn load(
        &mut self,
        slot: u8,
        image: Image,
        mut write: impl FnMut(usize, &[u8]) -> Result<()>,
    ) -> Result<()> {
        let name = if slot == 0 {
            b"ZBOOT-A IMG"
        } else {
            b"ZBOOT-B IMG"
        };
        let file = self.find(name)?;
        if file.len != image.len as usize {
            return Err("zboot: image length mismatch");
        }
        let mut crc = 0;
        self.sectors_of(file, |disk, lba, i| {
            let mut b = [0; 512];
            disk.read(lba, &mut b)?;
            let bytes = &b[..(file.len - i * 512).min(512)];
            crc = crc32_update(crc, bytes);
            write(i * 512, bytes)
        })?;
        if crc != image.crc {
            return Err("zboot: image CRC mismatch");
        }
        Ok(())
    }
    /// A failed state write or failed trial read boots the confirmed slot in
    /// this same invocation. Only a persisted attempt can produce a trial.
    pub fn boot(
        &mut self,
        mut write: impl FnMut(usize, &[u8]) -> Result<()>,
    ) -> Result<(u8, State)> {
        let (lbas, copy, before) = self.state()?;
        let (mut slot, next) = before.boot();
        let mut state = if next != before {
            match self.save(lbas, copy, next) {
                Ok(s) => s,
                Err(_) => {
                    slot = before.active;
                    before
                }
            }
        } else {
            before
        };
        if let Err(e) = self.load(slot, state.images[slot as usize], &mut write) {
            if slot == state.active {
                return Err(e);
            }
            slot = state.active;
            self.load(slot, state.images[slot as usize], &mut write)?;
            // A verified read failure needs no more trial attempts. Publish
            // rollback after recovering the active image; if storage refuses
            // it, still boot that image and retry recovery on the next reset.
            let (lbas, copy, _) = self.state()?;
            let mut rollback = state;
            rollback.trial = None;
            rollback.attempts = 0;
            state = self.save(lbas, copy, rollback).unwrap_or(state);
        }
        Ok((slot, state))
    }
}
