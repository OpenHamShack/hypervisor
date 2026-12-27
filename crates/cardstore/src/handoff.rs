//! What crosses a reset: the network-boot mailbox that has zboot start a
//! radio from RAM, the note a radio leaves the picker when it is asked to
//! go back to it, and the records the picker adds to a radio's image.

use crate::bootstate::crc;
use crate::store::{NAME, Text};

/// zboot's network boot mailbox (the companion bare-metal OS's own netboot
/// code): a record here names an image left in RAM, which zboot checks, copies to
/// 0x80000 and boots exactly as one sent over the serial line. The host
/// OS's `BOOT` service uses it; so does the picker, to start a radio.
pub const MAILBOX: usize = 0x7_1000;
pub const MAILBOX_LEN: usize = 32;
const MAILBOX_MAGIC: &[u8; 8] = b"NCNETBT\x01";
/// Where zboot will take an image from: above itself (64 MB, plus room),
/// below the peripherals.
pub const STAGING_FLOOR: usize = 0x0500_0000;
pub const STAGING_CEILING: usize = 0x3f00_0000;
/// Where the picker stages a radio's image: free RAM above the renderer's
/// GPU memory and the two aux-flash slots (bcm2710::memmap), so nothing a
/// radio uses is near it, though zboot has copied it away before the
/// radio starts anyway.
pub const STAGING: usize = 0x1200_0000;

/// zboot's mailbox record.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Mailbox {
    pub image: u64,
    pub len: u32,
    pub crc: u32,
}

impl Mailbox {
    pub fn check(&self) -> Result<(), &'static str> {
        let start = self.image as usize;
        let len = self.len as usize;
        if len == 0 || len > crate::bootstate::MAX_KERNEL {
            return Err("bad length");
        }
        if !start.is_multiple_of(4096) || start < STAGING_FLOOR || start.checked_add(len).is_none_or(|e| e > STAGING_CEILING) {
            return Err("bad address");
        }
        Ok(())
    }

    pub fn decode(b: &[u8; MAILBOX_LEN]) -> Option<Self> {
        if &b[..8] != MAILBOX_MAGIC || b[24..28] != [0;4]
            || crc(&b[..28]) != u32::from_le_bytes(b[28..32].try_into().ok()?) { return None; }
        let m = Self { image:u64::from_le_bytes(b[8..16].try_into().ok()?),
            len:u32::from_le_bytes(b[16..20].try_into().ok()?), crc:u32::from_le_bytes(b[20..24].try_into().ok()?) };
        m.check().ok()?; Some(m)
    }

    pub fn encode(&self) -> [u8; MAILBOX_LEN] {
        let mut b = [0; MAILBOX_LEN];
        b[..8].copy_from_slice(MAILBOX_MAGIC);
        b[8..16].copy_from_slice(&self.image.to_le_bytes());
        b[16..20].copy_from_slice(&self.len.to_le_bytes());
        b[20..24].copy_from_slice(&self.crc.to_le_bytes());
        let c = crc(&b[..28]);
        b[28..].copy_from_slice(&c.to_le_bytes());
        b
    }
}

/// Beside zboot's records and mailbox in low memory (0x70000..0x71020),
/// which nothing loads over at a reset.
pub const PICK_NOTE: usize = 0x7_1800;
pub const PICK_NOTE_LEN: usize = 16;
const PICK_MAGIC: &[u8; 8] = b"IHVPICK\x01";

/// Why the picker is starting, when it was not a power-on.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Pick {
    /// `radio pick` with no name: someone wants the page, so it waits for
    /// a choice rather than counting down to the default.
    Wait,
    /// `radio pick NAME` from a running radio: start that one at once.
    Start(u8),
    /// Chain the host OS, from the other slot.
    HostOs,
}

impl Pick {
    fn word(self) -> u32 {
        match self {
            Pick::Wait => 0xffff_ffff,
            Pick::HostOs => 0xffff_fffe,
            Pick::Start(i) => i as u32,
        }
    }

    pub fn encode(self) -> [u8; PICK_NOTE_LEN] {
        let w = self.word();
        let mut b = [0; PICK_NOTE_LEN];
        b[..8].copy_from_slice(PICK_MAGIC);
        b[8..12].copy_from_slice(&w.to_le_bytes());
        b[12..16].copy_from_slice(&(!w).to_le_bytes());
        b
    }

    /// None for anything but an intact note: power-on RAM, a cleared note.
    pub fn decode(b: &[u8; PICK_NOTE_LEN]) -> Option<Self> {
        let w = u32::from_le_bytes(b[8..12].try_into().unwrap());
        if &b[..8] != PICK_MAGIC || u32::from_le_bytes(b[12..16].try_into().unwrap()) != !w {
            return None;
        }
        Some(match w {
            0xffff_ffff => Pick::Wait,
            0xffff_fffe => Pick::HostOs,
            i if i < crate::store::RADIOS as u32 => Pick::Start(i as u8),
            _ => return None,
        })
    }
}

/// tools/pack_image.py's extra records: "IHVX", length, CRC-32, tag, then
/// the bytes padded to 16. The picker appends its own to a radio's image
/// before starting it; a later record of a tag wins over an earlier one.
pub const RECORD_HEADER: usize = 16;

pub fn record_len(data: usize) -> usize {
    RECORD_HEADER + data.next_multiple_of(16)
}

/// Write a record for `data` at the start of `out`; its length.
pub fn put_record(out: &mut [u8], tag: &[u8; 4], data: &[u8]) -> usize {
    let n = record_len(data.len());
    out[..4].copy_from_slice(b"IHVX");
    out[4..8].copy_from_slice(&(data.len() as u32).to_le_bytes());
    out[8..12].copy_from_slice(&crc(data).to_le_bytes());
    out[12..16].copy_from_slice(tag);
    out[16..16 + data.len()].copy_from_slice(data);
    out[16 + data.len()..n].fill(0);
    n
}

/// The `SAVE` record: where the radio saves its EEPROM, and the save it
/// was started from, so its next save goes to the other copy.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SaveTo {
    /// Absolute card sectors of the two copies.
    pub copies: [u64; 2],
    /// The copy holding the newest save, and its sequence (0 and the
    /// second copy when there is none, so the first save lands in copy 0).
    pub newest: u8,
    pub sequence: u64,
    pub name: Text<NAME>,
    pub eeprom_len: u32,
}

pub const SAVE_TO_LEN: usize = 48;

impl SaveTo {
    pub fn encode(&self) -> [u8; SAVE_TO_LEN] {
        let mut b = [0; SAVE_TO_LEN];
        b[..8].copy_from_slice(&self.copies[0].to_le_bytes());
        b[8..16].copy_from_slice(&self.copies[1].to_le_bytes());
        b[16..24].copy_from_slice(&self.sequence.to_le_bytes());
        b[24] = self.newest;
        b[28..32].copy_from_slice(&self.eeprom_len.to_le_bytes());
        b[32..48].copy_from_slice(&self.name.0);
        b
    }

    pub fn decode(b: &[u8]) -> Option<Self> {
        if b.len() != SAVE_TO_LEN || b[24] > 1 {
            return None;
        }
        let q = |at: usize| u64::from_le_bytes(b[at..at + 8].try_into().unwrap());
        let mut name = Text([0; NAME]);
        name.0.copy_from_slice(&b[32..48]);
        Some(Self {
            copies: [q(0), q(8)],
            sequence: q(16),
            newest: b[24],
            eeprom_len: u32::from_le_bytes(b[28..32].try_into().unwrap()),
            name,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn mailbox_layout_is_zboots() {
        let m = Mailbox { image: 0x1000_0000, len: 3_484_704, crc: 0xdead_beef };
        let b = m.encode();
        assert_eq!(Mailbox::decode(&b),Some(m));
        for i in 0..b.len(){let mut bad=b;bad[i]^=1;assert_eq!(Mailbox::decode(&bad),None);}
        assert_eq!(&b[..8], b"NCNETBT\x01");
        assert_eq!(&b[8..16], &0x1000_0000u64.to_le_bytes());
        assert_eq!(&b[24..28], &[0; 4], "zboot refuses a record with these set");
        assert_eq!(u32::from_le_bytes(b[28..].try_into().unwrap()), crc(&b[..28]));
        assert_eq!(m.check(), Ok(()));
        assert_eq!(Mailbox { image: STAGING as u64 + 4, ..m }.check(), Err("bad address"));
        assert_eq!(Mailbox { image: 0x0080_0000, ..m }.check(), Err("bad address"));
    }

    #[test]
    fn pick_notes_round_trip_and_noise_is_none() {
        for p in [Pick::Wait, Pick::HostOs, Pick::Start(0), Pick::Start(3)] {
            assert_eq!(Pick::decode(&p.encode()), Some(p));
        }
        assert_eq!(Pick::decode(&[0; 16]), None);
        assert_eq!(Pick::decode(&[0xff; 16]), None);
        let mut b = Pick::Start(1).encode();
        b[8] = 2;
        assert_eq!(Pick::decode(&b), None, "the check word guards the choice");
        let mut far = Pick::Start(0).encode();
        far[8..12].copy_from_slice(&9u32.to_le_bytes());
        far[12..16].copy_from_slice(&(!9u32).to_le_bytes());
        assert_eq!(Pick::decode(&far), None);
    }

    #[test]
    fn records_are_pack_images() {
        // tools/pack_image.py's record(): header, bytes, zeros to 16.
        let mut out = [0xaau8; 64];
        let n = put_record(&mut out, b"TIME", &[1, 2, 3]);
        assert_eq!(n, 32);
        assert_eq!(&out[..4], b"IHVX");
        assert_eq!(&out[4..8], &3u32.to_le_bytes());
        assert_eq!(&out[8..12], &crc(&[1, 2, 3]).to_le_bytes());
        assert_eq!(&out[12..16], b"TIME");
        assert_eq!(&out[16..32], &[1, 2, 3, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]);
        assert_eq!(out[32], 0xaa);
    }

    #[test]
    fn save_to_round_trips() {
        let s = SaveTo { copies: [1000, 1256], newest: 1, sequence: 41, name: Text::new("ic7300").unwrap(), eeprom_len: 16384 };
        assert_eq!(SaveTo::decode(&s.encode()), Some(s));
    }
}
