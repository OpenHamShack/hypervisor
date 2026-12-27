//! Bounded boot history. Two sectors per slot preserve the last checkpoint
//! when its replacement tears. A boot keeps its sequence as milestones arrive.
use crate::{
    bootstate::{PROOF_SECTOR, SECTOR, crc},
    ops::Disk,
    store::{NAME, Text},
};
use core::fmt::Write;
use core::sync::atomic::{AtomicU64, Ordering};

pub const CAPACITY: usize = 16;
pub const SECTORS: usize = CAPACITY * 2;
pub const BYTES: usize = SECTORS * SECTOR;
pub const BASE: u64 = 126976;
pub const MISSING: u64 = u64::MAX;
pub const MILESTONES: [&str; 7] = [
    "hypervisor",
    "guest",
    "uart",
    "lcd",
    "civ",
    "operate",
    "audio",
];
pub const GUEST: usize = 1;
pub const UART: usize = 2;
pub const LCD: usize = 3;
pub const CIV: usize = 4;
pub const OPERATE: usize = 5;
pub const AUDIO: usize = 6;
const _: () = assert!(
    BASE >= crate::store::IMAGE_BASE + crate::store::RADIOS as u64 * crate::store::IMAGE_SECTORS
);
const _: () = assert!(BASE + SECTORS as u64 * crate::store::RADIOS as u64 <= PROOF_SECTOR);

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Record {
    pub sequence: u64,
    pub revision: u64,
    pub radio: Text<NAME>,
    pub build: Text<64>,
    pub profile: Text<64>,
    pub guests: u8,
    /// Zero for a cold EL2 start; subsequent in-place guest resets.
    pub attempt: u32,
    /// Host microseconds since hv_main, independent of the guest clock.
    pub times: [[u64; 7]; 2],
}
impl Record {
    pub const EMPTY: Self = Self {
        sequence: 0,
        revision: 0,
        radio: Text([0; NAME]),
        build: Text([0; 64]),
        profile: Text([0; 64]),
        guests: 1,
        attempt: 0,
        times: [[MISSING; 7]; 2],
    };
    pub fn encode(&self) -> [u8; SECTOR] {
        let mut b = [0; SECTOR];
        b[..8].copy_from_slice(b"IHVBOOT1");
        b[8..16].copy_from_slice(&self.sequence.to_le_bytes());
        b[16..24].copy_from_slice(&self.revision.to_le_bytes());
        b[24..40].copy_from_slice(&self.radio.0);
        b[40..104].copy_from_slice(&self.build.0);
        b[104..168].copy_from_slice(&self.profile.0);
        b[168] = self.guests;
        b[172..176].copy_from_slice(&self.attempt.to_le_bytes());
        for (i, t) in self.times.iter().flatten().enumerate() {
            b[176 + i * 8..184 + i * 8].copy_from_slice(&t.to_le_bytes());
        }
        let c = crc(&b[..508]);
        b[508..].copy_from_slice(&c.to_le_bytes());
        b
    }
    pub fn decode(b: &[u8]) -> Option<Self> {
        if b.len() != SECTOR || &b[..8] != b"IHVBOOT1" || crc(&b[..508]).to_le_bytes() != b[508..] {
            return None;
        }
        let mut r = Self::EMPTY;
        r.sequence = u64::from_le_bytes(b[8..16].try_into().ok()?);
        r.revision = u64::from_le_bytes(b[16..24].try_into().ok()?);
        r.radio.0.copy_from_slice(&b[24..40]);
        r.build.0.copy_from_slice(&b[40..104]);
        r.profile.0.copy_from_slice(&b[104..168]);
        r.guests = b[168];
        r.attempt = u32::from_le_bytes(b[172..176].try_into().ok()?);
        if r.sequence == 0
            || !(1..=2).contains(&r.guests)
            || !crate::store::valid_name(r.radio.as_str())
        {
            return None;
        }
        for text in [&r.build.0[..], &r.profile.0[..]] {
            if !text.iter().all(|b| *b == 0 || (0x20..0x7f).contains(b)) {
                return None;
            }
        }
        for (i, t) in r.times.iter_mut().flatten().enumerate() {
            *t = u64::from_le_bytes(b[176 + i * 8..184 + i * 8].try_into().ok()?);
        }
        Some(r)
    }
    pub fn json(&self, out: &mut impl Write) -> core::fmt::Result {
        write!(
            out,
            "{{\"sequence\":{},\"revision\":{},\"radio\":{:?},\"build\":{:?},\"profile\":{:?},\"unit\":\"us\",\"attempt\":{},\"guests\":[",
            self.sequence, self.revision, self.radio, self.build, self.profile, self.attempt
        )?;
        for g in 0..self.guests as usize {
            if g > 0 {
                out.write_char(',')?;
            }
            out.write_char('{')?;
            for (i, name) in MILESTONES.iter().enumerate() {
                if i > 0 {
                    out.write_char(',')?;
                }
                write!(out, "{name:?}:")?;
                if self.times[g][i] == MISSING {
                    out.write_str("null")?;
                } else {
                    write!(out, "{}", self.times[g][i])?;
                }
            }
            out.write_char('}')?;
        }
        out.write_str("]}\n")
    }
}

#[derive(Clone, Copy)]
pub struct History {
    pub records: [Option<Record>; CAPACITY],
}
impl History {
    pub const EMPTY: Self = Self {
        records: [None; CAPACITY],
    };
    pub fn next_sequence(&self) -> Result<u64, &'static str> {
        self.records
            .iter()
            .flatten()
            .map(|r| r.sequence)
            .max()
            .unwrap_or(0)
            .checked_add(1)
            .ok_or("boot sequence exhausted")
    }
    pub fn insert(&mut self, r: Record) {
        let i = (r.sequence as usize - 1) % CAPACITY;
        if self.records[i].is_none_or(|old| (r.sequence, r.revision) > (old.sequence, old.revision))
        {
            self.records[i] = Some(r);
        }
    }
    pub fn json(&self, out: &mut impl Write) -> core::fmt::Result {
        let mut records = self.records;
        records.sort_unstable_by_key(|r| r.map(|r| r.sequence).unwrap_or(0));
        for r in records.iter().flatten() {
            r.json(out)?;
        }
        Ok(())
    }
}

pub fn read<D: Disk>(d: &mut D, base: u64) -> Result<History, &'static str> {
    let mut h = History::EMPTY;
    let mut b = [0; SECTOR];
    for i in 0..SECTORS {
        d.read(base + i as u64, &mut b)?;
        if let Some(r) = Record::decode(&b)
            && (r.sequence as usize - 1) % CAPACITY == i / 2 {
            h.insert(r);
        }
        d.pet();
    }
    Ok(h)
}
/// Revision alternates copies. Call with monotonically increasing revisions;
/// the opposite copy (including a prior boot on wrap) remains untouched.
pub fn write<D: Disk>(d: &mut D, base: u64, r: &Record) -> Result<(), &'static str> {
    if r.sequence == 0 {
        return Err("invalid boot sequence");
    }
    let at = base + (((r.sequence - 1) % CAPACITY as u64) * 2) + (r.revision % 2);
    let bytes = r.encode();
    d.write(at, &bytes)?;
    let mut check = [0; SECTOR];
    d.read(at, &mut check)?;
    if bytes != check {
        return Err("boot record readback mismatch");
    }
    Ok(())
}

/// First observations are immutable. Atomics allow both 7610 CPUs to publish
/// without lending their VM or RAM to the network core.
pub struct Live {
    pub times: [[AtomicU64; 7]; 2],
    epoch: AtomicU64,
}
impl Default for Live {
    fn default() -> Self {
        Self::new()
    }
}
impl Live {
    pub const fn new() -> Self {
        Self {
            times: [const { [const { AtomicU64::new(MISSING) }; 7] }; 2],
            epoch: AtomicU64::new(0),
        }
    }
    pub fn mark(&self, guest: usize, milestone: usize, us: u64) {
        if let Some(t) = self.times.get(guest).and_then(|r| r.get(milestone)) {
            let _ = t.compare_exchange(MISSING, us, Ordering::Release, Ordering::Relaxed);
        }
    }
    /// One guest CPU, stopped at its reset boundary. Odd epochs make a
    /// concurrent core-3 sample defer rather than mix two boot attempts.
    pub fn reset(&self) {
        self.epoch.fetch_add(1, Ordering::AcqRel);
        for t in self.times.iter().flatten() {
            t.store(MISSING, Ordering::Relaxed);
        }
        self.epoch.fetch_add(1, Ordering::Release);
    }
    pub fn checkpoint(&self) -> Option<(u64, [[u64; 7]; 2])> {
        let a = self.epoch.load(Ordering::Acquire);
        if a & 1 != 0 {
            return None;
        }
        let times = self.snapshot();
        core::sync::atomic::fence(Ordering::Acquire);
        (a == self.epoch.load(Ordering::Acquire)).then_some((a, times))
    }
    pub fn snapshot(&self) -> [[u64; 7]; 2] {
        core::array::from_fn(|g| core::array::from_fn(|m| self.times[g][m].load(Ordering::Acquire)))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    struct Mem {
        data: Vec<u8>,
        tear: bool,
    }
    impl Disk for Mem {
        fn sectors(&self) -> u64 {
            SECTORS as u64
        }
        fn read(&mut self, s: u64, b: &mut [u8]) -> Result<(), &'static str> {
            b.copy_from_slice(&self.data[s as usize * 512..s as usize * 512 + b.len()]);
            Ok(())
        }
        fn write(&mut self, s: u64, b: &[u8]) -> Result<(), &'static str> {
            let n = if self.tear { 99 } else { b.len() };
            self.data[s as usize * 512..s as usize * 512 + n].copy_from_slice(&b[..n]);
            if self.tear { Err("power cut") } else { Ok(()) }
        }
    }
    fn rec(seq: u64) -> Record {
        Record {
            sequence: seq,
            radio: Text::new("ic705").unwrap(),
            build: Text::new("synthetic-build").unwrap(),
            ..Record::EMPTY
        }
    }
    #[test]
    fn wrap_checkpoint_and_torn_update() {
        let mut d = Mem {
            data: vec![0; BYTES],
            tear: false,
        };
        for s in 1..=40 {
            write(&mut d, 0, &rec(s)).unwrap();
        }
        let h = read(&mut d, 0).unwrap();
        assert_eq!(h.next_sequence(), Ok(41));
        assert_eq!(h.records.iter().flatten().count(), 16);
        assert_eq!(
            h.records.iter().flatten().map(|r| r.sequence).min(),
            Some(25)
        );
        let mut r = rec(40);
        r.revision = 1;
        r.times[0][LCD] = 123;
        write(&mut d, 0, &r).unwrap();
        r.revision = 2;
        r.times[0][AUDIO] = 456;
        d.tear = true;
        assert!(write(&mut d, 0, &r).is_err());
        assert_eq!(
            read(&mut d, 0).unwrap().records[7].unwrap().times[0][LCD],
            123
        );
        assert_eq!(
            read(&mut d, 0).unwrap().records[7].unwrap().times[0][AUDIO],
            MISSING
        );
    }
    #[test]
    fn corruption_version_and_missing_are_explicit() {
        let r = rec(1);
        assert_eq!(Record::decode(&r.encode()), Some(r));
        let mut b = r.encode();
        b[7] ^= 1;
        assert!(Record::decode(&b).is_none());
        b = r.encode();
        b[200] ^= 1;
        assert!(Record::decode(&b).is_none());
        assert!(Record::decode(&b[..300]).is_none());
        let mut text = String::new();
        r.json(&mut text).unwrap();
        assert!(text.contains("\"operate\":null"));
    }
    #[test]
    fn first_observation_and_dual_guest_are_independent() {
        let l = Live::new();
        l.mark(0, GUEST, 12);
        l.mark(0, GUEST, 23);
        l.mark(1, GUEST, 18);
        assert_eq!(l.snapshot()[0][GUEST], 12);
        assert_eq!(l.snapshot()[1][GUEST], 18);
        assert_eq!(l.snapshot()[1][UART], MISSING);
        l.reset();
        assert_eq!(l.checkpoint().unwrap().0, 2);
        assert_eq!(l.snapshot(), [[MISSING; 7]; 2]);
    }
}
