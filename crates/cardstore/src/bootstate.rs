//! zboot's view of the card: its system partition, the boot-state record
//! that says which of the two slots to start, and the header at the front
//! of each slot.
//!
//! These formats are zboot's, not ours (the companion bare-metal OS's own
//! bootstate code, same owner): zboot sits on board 1's card and
//! reads them on every power-on, so they are reproduced byte for byte and
//! the tests below pin the layouts. Only what icom-hv needs is here:
//! decoding both, encoding a state to publish, and the two transitions it
//! makes (queue a trial of our slot; confirm it, or go back).

use hv_core::crc32;

pub const SECTOR: usize = 512;
/// A system slot: 64 MiB.
pub const SLOT_SECTORS: u64 = 128 * 1024;
/// The system partition: two state records, then slot A, then slot B.
pub const PART_SECTORS: u64 = 2 + 2 * SLOT_SECTORS;
/// The system partition's MBR entry and type (zboot's boot_card).
pub const PART_INDEX: usize = 2;
pub const PART_TYPE: u8 = 0xdb;
/// Low memory where zboot leaves `HANDOFF_COOKIE | slot` for a kernel it
/// started from the card, and 0 for one it took from serial or the
/// network mailbox.
pub const HANDOFF: usize = 0x7_0000;
pub const HANDOFF_COOKIE: u64 = 0x4e43_424f_4f54_0000;
/// The largest kernel zboot will load (to 0x80000, below itself at 64 MB).
pub const MAX_KERNEL: usize = 0x400_0000 - 0x8_0000;
/// The slot's last sector holds a release's signature record. An
/// unsigned slot keeps it zero: a loader that checks signatures then sees
/// "absent" (booted, unverified, unless it enforces) rather than a record
/// it cannot parse.
pub const PROOF_SECTOR: u64 = SLOT_SECTORS - 1;

pub const fn slot_sector(slot: u8) -> u64 {
    2 + slot as u64 * SLOT_SECTORS
}

pub fn crc(b: &[u8]) -> u32 {
    crc32::update(0, b)
}

/// Which slot zboot starts, and whether one is on trial.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct State {
    pub sequence: u64,
    pub active: u8,
    pub trying: Option<u8>,
    pub attempts: u8,
    pub rolled_back: bool,
    pub floor: u64,
}

const STATE_MAGIC: &[u8; 8] = b"NCBOOT\0\x01";
const SLOT_MAGIC: &[u8; 8] = b"NCSLOT\0\x01";

impl State {
    pub fn encode(self) -> [u8; SECTOR] {
        let mut b = [0; SECTOR];
        b[..8].copy_from_slice(STATE_MAGIC);
        b[8..16].copy_from_slice(&self.sequence.to_le_bytes());
        b[16] = self.active;
        b[17] = self.trying.unwrap_or(255);
        b[18] = self.attempts;
        b[19] = self.rolled_back as u8;
        b[20..28].copy_from_slice(&self.floor.to_le_bytes());
        let c = crc(&b[..508]);
        b[508..].copy_from_slice(&c.to_le_bytes());
        b
    }

    pub fn decode(b: &[u8]) -> Option<Self> {
        if b.len() != SECTOR
            || &b[..8] != STATE_MAGIC
            || crc(&b[..508]) != u32::from_le_bytes(b[508..].try_into().ok()?)
            || b[16] > 1
            || ![0, 1, 255].contains(&b[17])
            || b[18] > 1
            || b[19] > 1
            || b[28..508].iter().any(|&v| v != 0)
            || b[17] == b[16]
            || (b[17] == 255 && b[18] != 0)
        {
            return None;
        }
        Some(Self {
            sequence: u64::from_le_bytes(b[8..16].try_into().ok()?),
            active: b[16],
            trying: (b[17] != 255).then_some(b[17]),
            attempts: b[18],
            rolled_back: b[19] != 0,
            floor: u64::from_le_bytes(b[20..28].try_into().ok()?),
        })
    }

    /// `slot` on trial, `fallback` active: zboot boots `slot` once with
    /// its watchdog armed, and unless the kernel there confirms, the next
    /// start goes back to `fallback` by itself. zboot's own updates queue
    /// a trial the same way (State::queue); this one leaves the version
    /// floor alone, because our slot carries no host-OS release.
    pub fn trial(self, slot: u8, fallback: u8) -> Self {
        Self { active: fallback, trying: Some(slot), attempts: 0, rolled_back: false, ..self }
    }

    /// What zboot's State::confirm does: the trial slot, having started
    /// (attempts 1), becomes the active one.
    pub fn confirm(self, running: u8) -> Option<Self> {
        (self.trying == Some(running) && self.attempts == 1)
            .then_some(Self { active: running, trying: None, attempts: 0, ..self })
    }

    /// `slot` active with nothing on trial: the revert.
    pub fn activate(self, slot: u8) -> Self {
        Self { active: slot, trying: None, attempts: 0, rolled_back: false, ..self }
    }
}

/// The newer of the two state copies, and which copy it is; None if
/// neither is valid or they contradict each other (zboot's `select`).
pub fn select(a: &[u8], b: &[u8]) -> Option<(usize, State)> {
    match (State::decode(a), State::decode(b)) {
        (Some(a), Some(b)) => {
            let d = b.sequence.wrapping_sub(a.sequence);
            if d == 1 << 63 || (d == 0 && a != b) {
                None
            } else if d != 0 && d < 1 << 63 {
                Some((1, b))
            } else {
                Some((0, a))
            }
        }
        (Some(a), None) => Some((0, a)),
        (None, Some(b)) => Some((1, b)),
        _ => None,
    }
}

/// A slot's first sector: where its kernel is inside the archive after it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Header {
    pub version: u64,
    pub archive_len: u32,
    pub kernel_offset: u32,
    pub kernel_len: u32,
    pub kernel_crc: u32,
    pub archive_crc: u32,
}

impl Header {
    pub fn encode(self) -> [u8; SECTOR] {
        let mut b = [0; SECTOR];
        b[..8].copy_from_slice(SLOT_MAGIC);
        b[8..16].copy_from_slice(&self.version.to_le_bytes());
        for (i, v) in [self.archive_len, self.kernel_offset, self.kernel_len, self.kernel_crc, self.archive_crc]
            .iter()
            .enumerate()
        {
            b[16 + i * 4..20 + i * 4].copy_from_slice(&v.to_le_bytes());
        }
        let c = crc(&b[..508]);
        b[508..].copy_from_slice(&c.to_le_bytes());
        b
    }

    pub fn decode(b: &[u8]) -> Option<Self> {
        if b.len() != SECTOR
            || &b[..8] != SLOT_MAGIC
            || crc(&b[..508]) != u32::from_le_bytes(b[508..].try_into().ok()?)
            || b[36..508].iter().any(|&v| v != 0)
        {
            return None;
        }
        let n = |i: usize| u32::from_le_bytes(b[i..i + 4].try_into().unwrap());
        let h = Self {
            version: u64::from_le_bytes(b[8..16].try_into().ok()?),
            archive_len: n(16),
            kernel_offset: n(20),
            kernel_len: n(24),
            kernel_crc: n(28),
            archive_crc: n(32),
        };
        if h.kernel_len == 0
            || h.kernel_len as usize > MAX_KERNEL
            || h.archive_len as u64 > (SLOT_SECTORS - 1) * 512
            || h.kernel_offset.checked_add(h.kernel_len)? > h.archive_len
        {
            return None;
        }
        Some(h)
    }
}

/// The partition `index` of type `kind` in an MBR, as zboot's
/// install::partition checks it: (first sector, sectors).
pub fn partition(mbr: &[u8; SECTOR], card_sectors: u64, index: usize, kind: u8) -> Result<(u64, u64), &'static str> {
    if index > 3 || mbr[510..] != [0x55, 0xaa] {
        return Err("partition table");
    }
    let e = &mbr[446 + index * 16..462 + index * 16];
    let first = u32::from_le_bytes(e[8..12].try_into().unwrap()) as u64;
    let count = u32::from_le_bytes(e[12..16].try_into().unwrap()) as u64;
    if e[4] != kind || count == 0 {
        return Err("partition type");
    }
    if first == 0 || first + count > card_sectors {
        return Err("partition bounds");
    }
    Ok((first, count))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn state_layout_is_zboots() {
        // Byte for byte what zboot's encoder writes for the same state, as
        // set down from kernel/platform/src/bootstate.rs: magic, sequence,
        // active, trying (255 for none), attempts, rolled back, floor, CRC.
        let s = State { sequence: 7, active: 1, trying: Some(0), attempts: 1, rolled_back: false, floor: 128 };
        let b = s.encode();
        assert_eq!(&b[..8], b"NCBOOT\0\x01");
        assert_eq!(&b[8..16], &7u64.to_le_bytes());
        assert_eq!(&b[16..20], &[1, 0, 1, 0]);
        assert_eq!(&b[20..28], &128u64.to_le_bytes());
        assert_eq!(State::decode(&b), Some(s));
        let mut bad = b;
        bad[100] = 1;
        assert_eq!(State::decode(&bad), None);
    }

    #[test]
    fn a_trial_confirms_only_after_zboot_has_counted_the_attempt() {
        let before = State { sequence: 3, active: 1, trying: None, attempts: 0, rolled_back: true, floor: 128 };
        let t = before.trial(0, 1);
        assert_eq!((t.active, t.trying, t.attempts, t.rolled_back, t.floor), (1, Some(0), 0, false, 128));
        // Not yet started: zboot has not counted it, so nothing confirms.
        assert_eq!(t.confirm(0), None);
        let started = State { attempts: 1, ..t };
        assert_eq!(started.confirm(1), None, "only the slot on trial confirms");
        let c = started.confirm(0).unwrap();
        assert_eq!((c.active, c.trying, c.attempts), (0, None, 0));
        assert_eq!(State::decode(&c.encode()), Some(c));
    }

    #[test]
    fn select_takes_the_newer_copy_and_survives_a_torn_one() {
        let a = State { sequence: 4, active: 1, trying: None, attempts: 0, rolled_back: false, floor: 0 };
        let b = State { sequence: 5, ..a.activate(0) };
        assert_eq!(select(&a.encode(), &b.encode()), Some((1, b)));
        assert_eq!(select(&b.encode(), &a.encode()), Some((0, b)));
        let mut torn = b.encode();
        torn[300] ^= 1;
        assert_eq!(select(&a.encode(), &torn), Some((0, a)));
        assert_eq!(select(&[0; 512], &[0xff; 512]), None);
    }

    #[test]
    fn slot_header_round_trips_and_refuses_nonsense() {
        let h = Header { version: 1, archive_len: 4096, kernel_offset: 0, kernel_len: 4000, kernel_crc: 9, archive_crc: 9 };
        assert_eq!(Header::decode(&h.encode()), Some(h));
        let past = Header { kernel_len: 4097, ..h };
        assert_eq!(Header::decode(&past.encode()), None);
        assert_eq!(Header::decode(&[0; 512]), None);
    }

    #[test]
    fn partition_finds_the_system_entry() {
        let mut mbr = [0u8; 512];
        mbr[510] = 0x55;
        mbr[511] = 0xaa;
        let e = 446 + 2 * 16;
        mbr[e + 4] = 0xdb;
        mbr[e + 8..e + 12].copy_from_slice(&133_120u32.to_le_bytes());
        mbr[e + 12..e + 16].copy_from_slice(&(PART_SECTORS as u32).to_le_bytes());
        assert_eq!(partition(&mbr, 1 << 30, 2, 0xdb), Ok((133_120, PART_SECTORS)));
        assert_eq!(partition(&mbr, 1 << 30, 1, 0xdb), Err("partition type"));
        assert_eq!(partition(&mbr, 1000, 2, 0xdb), Err("partition bounds"));
    }
}
