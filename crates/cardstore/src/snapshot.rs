//! A dedicated MBR partition, never spare sectors borrowed from a filesystem.
//! Two banks: invalidate the older bank, write and verify its body, publish
//! its header last. Loss of power leaves the previous committed bank intact.
use crate::ops::Disk;
use hv_core::crc32;
use hv_core::snapshot::{Digest, Read, Result, Sha256, Write};

pub const PART_TYPE: u8 = 0xda;
pub const MIN_SECTORS: u64 = 65536; // two 16 MiB banks
const BLOCK: usize = 32768;
const MAGIC: &[u8; 8] = b"IHVSNAP1";

#[derive(Clone, Copy, Debug)]
pub struct Area {
    pub start: u64,
    pub sectors: u64,
}
#[derive(Clone, Copy, Debug)]
pub struct Record {
    pub bank: u64,
    pub generation: u64,
    pub len: u64,
    pub image: [u8; 32],
    pub digest: [u8; 32],
}
fn u64_at(b: &[u8], at: usize) -> u64 {
    u64::from_le_bytes(b[at..at + 8].try_into().unwrap())
}

impl Area {
    pub fn locate(d: &mut dyn Disk) -> Result<Option<Self>> {
        let mut m = [0; 512];
        d.read(0, &mut m)?;
        if m[510..] != [0x55, 0xaa] {
            return Err("snapshot needs an MBR card");
        }
        let mut parts = [(0u64, 0u64); 4];
        let mut found = None;
        for (i, p) in parts.iter_mut().enumerate() {
            let e = &m[446 + 16 * i..446 + 16 * (i + 1)];
            if e[4] == 0 {
                continue;
            }
            let start = u32::from_le_bytes(e[8..12].try_into().unwrap()) as u64;
            let n = u32::from_le_bytes(e[12..16].try_into().unwrap()) as u64;
            if start == 0 || n == 0 || start + n > d.sectors() {
                return Err("snapshot: invalid partition bounds");
            }
            *p = (start, start + n);
            if e[4] == PART_TYPE {
                if found.is_some() || n < MIN_SECTORS {
                    return Err("snapshot: ambiguous or small partition");
                }
                found = Some(Self { start, sectors: n });
            }
        }
        if found.is_some() {
            for i in 0..4 {
                for j in 0..i {
                    if parts[i].0 < parts[j].1 && parts[j].0 < parts[i].1 {
                        return Err("snapshot: overlapping partitions");
                    }
                }
            }
        }
        Ok(found)
    }
    fn bank_sectors(self) -> u64 {
        self.sectors / 2
    }
    fn header(self, d: &mut dyn Disk, bank: u64) -> Result<Option<Record>> {
        let mut b = [0; 512];
        d.read(self.start + bank * self.bank_sectors(), &mut b)?;
        if &b[..8] != MAGIC {
            return Ok(None);
        }
        if b[8..12] != 1u32.to_le_bytes()
            || b[12..16] != [0; 4]
            || b[96..508].iter().any(|&v| v != 0)
            || b[508..] != crc32::update(0, &b[..508]).to_le_bytes()
        {
            return Err("damaged snapshot header");
        }
        let r = Record {
            bank,
            generation: u64_at(&b, 16),
            len: u64_at(&b, 24),
            image: b[32..64].try_into().unwrap(),
            digest: b[64..96].try_into().unwrap(),
        };
        if r.len == 0 || r.len > (self.bank_sectors() - 1) * 512 {
            return Err("invalid snapshot extent");
        }
        Ok(Some(r))
    }
    pub fn latest(self, d: &mut dyn Disk) -> Result<Option<Record>> {
        // An incomplete publication has no valid header and cannot replace
        // an intact one. A committed body's corruption is reported by verify.
        let a = self.header(d, 0);
        let b = self.header(d, 1);
        match (a, b) {
            (Ok(Some(a)), Ok(Some(b))) => Ok(Some(if a.generation > b.generation { a } else { b })),
            (Ok(Some(r)), _) | (_, Ok(Some(r))) => Ok(Some(r)),
            (Ok(None), Ok(None)) => Ok(None),
            _ => Err("no intact snapshot header"),
        }
    }
    pub fn save(
        self,
        d: &mut dyn Disk,
        image: [u8; 32],
        body: impl FnOnce(&mut dyn Write) -> Result<()>,
    ) -> Result<Record> {
        let old = self.latest(d)?;
        let bank = old.map_or(0, |r| 1 - r.bank);
        let generation = old
            .map_or(Some(1), |r| r.generation.checked_add(1))
            .ok_or("snapshot generation overflow")?;
        let start = self.start + bank * self.bank_sectors();
        d.write(start, &[0; 512])?;
        d.pet();
        let mut w = Writer {
            d,
            next: start + 1,
            end: start + self.bank_sectors(),
            buf: [0; BLOCK],
            used: 0,
            len: 0,
            hash: Sha256::new(),
        };
        body(&mut w)?;
        w.flush()?;
        let record = Record {
            bank,
            generation,
            len: w.len,
            image,
            digest: w.hash.finalize().into(),
        };
        let mut b = [0; 512];
        b[..8].copy_from_slice(MAGIC);
        b[8..12].copy_from_slice(&1u32.to_le_bytes());
        b[16..24].copy_from_slice(&generation.to_le_bytes());
        b[24..32].copy_from_slice(&record.len.to_le_bytes());
        b[32..64].copy_from_slice(&image);
        b[64..96].copy_from_slice(&record.digest);
        let crc = crc32::update(0, &b[..508]);
        b[508..].copy_from_slice(&crc.to_le_bytes());
        d.write(start, &b)?;
        let mut check = [0; 512];
        d.read(start, &mut check)?;
        if b != check {
            return Err("snapshot header readback differs");
        }
        Ok(record)
    }
    pub fn open<'a>(self, d: &'a mut dyn Disk, r: Record, image: [u8; 32]) -> Result<Reader<'a>> {
        if r.image != image {
            return Err("snapshot image hash differs");
        }
        let mut rd = Reader {
            d,
            start: self.start + r.bank * self.bank_sectors() + 1,
            len: r.len,
            pos: 0,
            buf: [0; BLOCK],
            at: 0,
            used: 0,
        };
        let mut hash = Sha256::new();
        let mut scratch = [0; BLOCK];
        let mut left = r.len;
        while left > 0 {
            let n = left.min(BLOCK as u64) as usize;
            rd.bytes(&mut scratch[..n])?;
            hash.update(&scratch[..n]);
            left -= n as u64;
        }
        if <[u8; 32]>::from(hash.finalize()) != r.digest {
            return Err("snapshot body hash differs");
        }
        rd.pos = 0;
        rd.at = 0;
        rd.used = 0;
        Ok(rd)
    }
}
struct Writer<'a> {
    d: &'a mut dyn Disk,
    next: u64,
    end: u64,
    buf: [u8; BLOCK],
    used: usize,
    len: u64,
    hash: Sha256,
}
impl Writer<'_> {
    fn flush(&mut self) -> Result<()> {
        if self.used == 0 {
            return Ok(());
        }
        let padded = self.used.next_multiple_of(512);
        if self.next + padded as u64 / 512 > self.end {
            return Err("snapshot bank full");
        }
        self.buf[self.used..padded].fill(0);
        self.d.write(self.next, &self.buf[..padded])?;
        let mut check = [0; BLOCK];
        self.d.read(self.next, &mut check[..padded])?;
        if check[..padded] != self.buf[..padded] {
            return Err("snapshot readback differs");
        }
        self.next += padded as u64 / 512;
        self.used = 0;
        self.d.pet();
        Ok(())
    }
}
impl Write for Writer<'_> {
    fn bytes(&mut self, mut b: &[u8]) -> Result<()> {
        self.hash.update(b);
        self.len = self
            .len
            .checked_add(b.len() as u64)
            .ok_or("snapshot too large")?;
        while !b.is_empty() {
            let n = b.len().min(BLOCK - self.used);
            self.buf[self.used..self.used + n].copy_from_slice(&b[..n]);
            self.used += n;
            b = &b[n..];
            if self.used == BLOCK {
                self.flush()?;
            }
        }
        Ok(())
    }
}
pub struct Reader<'a> {
    d: &'a mut dyn Disk,
    start: u64,
    len: u64,
    pos: u64,
    buf: [u8; BLOCK],
    at: usize,
    used: usize,
}
impl Reader<'_> {
    pub fn finish(self) -> Result<()> {
        if self.pos == self.len {
            Ok(())
        } else {
            Err("snapshot has trailing state")
        }
    }
}
impl Read for Reader<'_> {
    fn bytes(&mut self, mut b: &mut [u8]) -> Result<()> {
        if b.len() as u64 > self.len - self.pos {
            return Err("snapshot truncated");
        }
        while !b.is_empty() {
            if self.at == self.used {
                self.used = (self.len - self.pos).min(BLOCK as u64) as usize;
                self.at = 0;
                self.d.read(
                    self.start + self.pos / 512,
                    &mut self.buf[..self.used.next_multiple_of(512)],
                )?;
                self.d.pet();
            }
            let n = b.len().min(self.used - self.at);
            b[..n].copy_from_slice(&self.buf[self.at..self.at + n]);
            self.at += n;
            self.pos += n as u64;
            b = &mut b[n..];
        }
        Ok(())
    }
}
