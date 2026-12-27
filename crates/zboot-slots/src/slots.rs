//! The Pi 400 installing programs to its own card, and taking them back
//! when they do not work: what `zboot` does with the card beyond booting
//! what the firmware staged.
//!
//! Why this exists: the Pi 400 no longer runs Linux, so nothing but zboot
//! can rewrite its card (docs/pi400.md, "Installing to the card"). A
//! console updating itself has to survive a power cut at any instant and
//! a new program that does not work, without a hand on the card.
//!
//! ## Files on the boot partition
//!
//! - **the program**: the file config.txt's `initramfs` line names
//!   (`hostos-pi400a.zos`), a serial frame (magic, length, CRC,
//!   payload) the firmware loads beside zboot.
//! - **the previous program**: the same name with `.old`, the last
//!   program that confirmed itself (or the one that was there before the
//!   first install). Only ever replaced by a program that is confirmed.
//! - **[`STATE_FILE`]**: 1024 bytes, two 512-byte [`State`] records with a
//!   sequence number and a CRC, written in turn straight to their sectors.
//!
//! config.txt is never written. The firmware loads one `initramfs` file
//! by name, so the program is switched by **replacing that file's
//! contents**, not by renaming: `fatfs`'s `write_verified` writes the new
//! frame to fresh clusters, reads it back, and only then points the
//! file's one directory entry at them - a single sector write. A power cut
//! leaves the firmware's file holding the old frame or the new one, never
//! neither and never half. Renaming the new file into place was the other
//! way, and the one first suggested; on FAT it is two directory changes
//! (fatfs makes the new name before removing the old), and there is a
//! moment when the name the firmware looks for belongs to no file. What
//! the firmware does with a missing `initramfs` file is not documented, so
//! the design never lets that moment exist.
//!
//! The state records follow the Zero's boot0 (kernel/platform/src/
//! zbootab.rs): an immutable FAT file whose two sectors are written in
//! place, so a state change is never a FAT transaction, and a write cut
//! short leaves the other record, one sequence older, still valid.
//!
//! ## An install, in the order that makes every cut safe
//!
//! 1. the frame is received whole into RAM and its CRC checked;
//! 2. if no trial is pending, the current program is copied to `.old`
//!    (verified) - it is the confirmed one;
//! 3. the state is written: trial pending, 0 attempts, current = new;
//! 4. the program file is replaced (the one-sector switch above) and read
//!    back whole, CRC checked;
//! 5. reset, so the firmware itself loads the new file.
//!
//! A cut before 3 changes nothing anyone boots. Between 3 and 4 the state
//! names a program the file does not hold: zboot sees the firmware's copy
//! is the previous one and settles the state ([`Plan::Unfinished`]).
//!
//! ## The trial
//!
//! The first boot of an installed program is a trial: zboot records the
//! attempt on the card *before* handing over ([`Plan::Trial`]), and tells
//! the program so through [`crate::HANDOFF`]. The program confirms by
//! writing the state back with the trial cleared ([`Sd::confirm`]) once it
//! knows it is healthy. Any boot that finds an attempt recorded and no
//! confirmation - the watchdog reset it, it faulted, someone pressed reset
//! or pulled the power during the trial - restores `.old` into the
//! program file and boots that ([`Plan::Rollback`]). One attempt, not the
//! Zero's three: this is a bench board, a false rollback costs one
//! re-install, and every extra attempt is another 20 s of a broken program
//! holding a board other work is waiting for.
#![allow(clippy::new_without_default)]

use crate::{HEADER_LEN, MAGIC, MAX_LEN};
use alloc::string::String;
use alloc::vec::Vec;
use fatfs::ab::{Card, abi};
use fatfs::fat::Fat;
use fatfs::{BlockDevice, Part, SECTOR};

pub type Result<T> = core::result::Result<T, &'static str>;

/// The state file, an 8.3 name so the allocation-free reader (zbootab's
/// `find`, which only matches short entries) finds its sectors.
pub const STATE_FILE: &str = "PI400.STA";
const STATE_SHORT: [u8; 11] = *b"PI400   STA";
const RECORD: [u8; 8] = *b"NCP4ZST\x01";
/// Boots of a trial before it is rolled back (see the module comment).
pub const MAX_ATTEMPTS: u8 = 1;
/// Longest file read whole: a frame of the longest program.
const MAX_FILE: u64 = (HEADER_LEN + MAX_LEN) as u64;

/// A program: its payload's length and CRC-32, as its frame header has
/// them. Length 0 is "none".
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Image {
    pub len: u32,
    pub crc: u32,
}

impl Image {
    pub const NONE: Image = Image { len: 0, crc: 0 };
    pub fn is_none(&self) -> bool {
        self.len == 0
    }
}

/// What the card says about its programs.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct State {
    pub sequence: u64,
    /// The current program has not confirmed itself yet.
    pub trial: bool,
    /// Trial boots handed over so far.
    pub attempts: u8,
    /// The newest install was undone (rolled back, or never finished):
    /// for the log, so the next boot can say why it runs the old one.
    pub rolled_back: bool,
    /// What the program file should hold.
    pub current: Image,
    /// What `.old` holds; NONE if there was nothing to keep.
    pub previous: Image,
}

impl State {
    pub fn encode(&self) -> [u8; SECTOR] {
        let mut b = [0; SECTOR];
        b[..8].copy_from_slice(&RECORD);
        b[8..16].copy_from_slice(&self.sequence.to_le_bytes());
        b[16] = self.trial as u8;
        b[17] = self.attempts;
        b[18] = self.rolled_back as u8;
        for (at, i) in [(24, self.current), (32, self.previous)] {
            b[at..at + 4].copy_from_slice(&i.len.to_le_bytes());
            b[at + 4..at + 8].copy_from_slice(&i.crc.to_le_bytes());
        }
        let crc = fatfs::crc::crc32(&b[..508]);
        b[508..].copy_from_slice(&crc.to_le_bytes());
        b
    }

    /// Strict, as zbootab's is: anything but a record this code wrote is
    /// None, so a torn or foreign sector is never taken for a state.
    pub fn decode(b: &[u8; SECTOR]) -> Option<State> {
        let word = |at: usize| u32::from_le_bytes([b[at], b[at + 1], b[at + 2], b[at + 3]]);
        if b[..8] != RECORD
            || fatfs::crc::crc32(&b[..508]) != word(508)
            || b[16] > 1
            || b[18] > 1
            || b[17] > MAX_ATTEMPTS
            || (b[16] == 0 && b[17] != 0)
            || b[19..24].iter().chain(&b[40..508]).any(|&v| v != 0)
        {
            return None;
        }
        let image = |at| Image { len: word(at), crc: word(at + 4) };
        let s = State {
            sequence: u64::from_le_bytes(b[8..16].try_into().ok()?),
            trial: b[16] == 1,
            attempts: b[17],
            rolled_back: b[18] == 1,
            current: image(24),
            previous: image(32),
        };
        let fits = |i: Image| i.len as usize <= MAX_LEN;
        (fits(s.current) && fits(s.previous) && !s.current.is_none()).then_some(s)
    }
}

/// The newer of the two records, by sequence (wrapping), and which copy
/// it was; zbootab's `select` rule.
pub fn select(a: &[u8; SECTOR], b: &[u8; SECTOR]) -> Result<(usize, State)> {
    match (State::decode(a), State::decode(b)) {
        (Some(x), Some(y)) => {
            let d = y.sequence.wrapping_sub(x.sequence);
            if d == 1 << 63 || (d == 0 && x != y) {
                return Err("state: two records disagree");
            }
            Ok(if d != 0 && d < 1 << 63 { (1, y) } else { (0, x) })
        }
        (Some(x), None) => Ok((0, x)),
        (None, Some(y)) => Ok((1, y)),
        (None, None) => Err("state: no valid record"),
    }
}

/// What to boot, from the state and the frame the firmware staged.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Plan {
    /// What the firmware staged, as before there were states.
    Staged,
    /// The staged program as a trial: save this state (one more attempt)
    /// first, and only then hand over.
    Trial(State),
    /// The trial was handed over and never confirmed, or the firmware's
    /// file holds neither program: put the previous one back.
    Rollback,
    /// An install was cut before it replaced the program file, which still
    /// holds the previous program: save this settled state and boot it.
    Unfinished(State),
}

pub fn plan(state: Option<State>, staged: Option<Image>) -> Plan {
    let Some(s) = state else { return Plan::Staged };
    if !s.trial {
        return Plan::Staged;
    }
    match staged {
        Some(i) if i == s.current && s.attempts < MAX_ATTEMPTS => Plan::Trial(State { attempts: s.attempts + 1, ..s }),
        Some(i) if i == s.current => Plan::Rollback,
        Some(i) if i == s.previous && !s.previous.is_none() => {
            Plan::Unfinished(State { trial: false, attempts: 0, rolled_back: true, current: s.previous, ..s })
        }
        _ => Plan::Rollback,
    }
}

/// A whole frame's program, if the frame is sound: magic, a length that
/// matches the bytes, and the CRC.
pub fn frame_image(f: &[u8]) -> Result<Image> {
    if f.len() < HEADER_LEN || f[..4] != MAGIC {
        return Err("not a frame");
    }
    let word = |at: usize| u32::from_le_bytes([f[at], f[at + 1], f[at + 2], f[at + 3]]);
    let (len, crc) = (word(4), word(8));
    if len == 0 || len as usize > MAX_LEN || len as usize != f.len() - HEADER_LEN {
        return Err("frame length wrong");
    }
    if fatfs::crc::crc32(&f[HEADER_LEN..]) != crc {
        return Err("frame CRC wrong");
    }
    Ok(Image { len, crc })
}

/// The files zboot works with, from config.txt.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Names {
    /// `kernel=`: zboot itself.
    pub loader: String,
    /// `initramfs <file> <address>`: the program the firmware stages.
    pub program: String,
    /// The program's name with `.old`.
    pub previous: String,
    /// The loader's name with `.old`.
    pub loader_previous: String,
}

/// `name` with its extension replaced by `.old` (or `.old` added).
fn with_old(name: &str) -> String {
    let stem = name.rsplit_once('.').map_or(name, |(s, _)| s);
    let mut s = String::from(stem);
    s.push_str(".old");
    s
}

/// The `kernel=` and `initramfs` files, as the firmware reads config.txt:
/// lines under `[all]` or before any section; `#` starts a comment. A
/// filter section other than `[all]` naming either is refused rather
/// than guessed at, as fatfs::boot refuses a filtered `kernel=`: which
/// one the firmware takes would depend on the board.
pub fn names(config: &[u8]) -> Result<Names> {
    let text = core::str::from_utf8(config).map_err(|_| "config.txt is not text")?;
    let mut loader = None;
    let mut program = None;
    let mut global = true;
    for line in text.lines() {
        let line = line.split('#').next().unwrap_or("").trim();
        if line.starts_with('[') {
            global = line.eq_ignore_ascii_case("[all]");
            continue;
        }
        let (slot, value) = if let Some(v) = line.strip_prefix("kernel=") {
            (&mut loader, v.trim())
        } else if let Some(v) = line.strip_prefix("initramfs ") {
            (&mut program, v.split_whitespace().next().unwrap_or(""))
        } else {
            continue;
        };
        if !global {
            return Err("config.txt names a file inside a filter section");
        }
        if slot.is_some() {
            return Err("config.txt names a file twice");
        }
        let ok = !value.is_empty() && value.bytes().all(|c| c.is_ascii_graphic() && c != b'/' && c != b'\\');
        if !ok {
            return Err("config.txt names a file badly");
        }
        *slot = Some(value);
    }
    let loader = String::from(loader.ok_or("config.txt has no kernel=")?);
    let program = String::from(program.ok_or("config.txt has no initramfs line")?);
    let (previous, loader_previous) = (with_old(&program), with_old(&loader));
    let reserved = ["config.txt", STATE_FILE, CONFIG_BACKUP, "bootstate", abi::NAMES[0], abi::NAMES[1]];
    let all = [&loader, &program, &previous, &loader_previous];
    for (i, a) in all.iter().enumerate() {
        if reserved.iter().any(|r| r.eq_ignore_ascii_case(a)) || all[i + 1..].iter().any(|b| b.eq_ignore_ascii_case(a)) {
            return Err("config.txt's files collide with each other or with zboot's");
        }
    }
    Ok(Names { loader, program, previous, loader_previous })
}

/// The state as read, and where its two records live on the card.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Stored {
    pub state: State,
    /// Whole-card sector numbers of the two records.
    lbas: [u64; 2],
    /// Which record `state` came from; the next save writes the other.
    copy: usize,
}

/// What an install did, for zboot to report.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Installed {
    pub changed: bool,
    pub image: Image,
    pub previous: Image,
    pub sequence: u64,
}

/// The card's boot partition, mounted.
pub struct Sd<D: BlockDevice> {
    fat: Fat<Part<D>>,
}

fn io<T>(r: fatfs::Result<T>) -> Result<T> {
    r.map_err(fatfs::Error::describe)
}

impl<D: BlockDevice> Sd<D> {
    /// The first FAT volume on the whole card `dev`.
    pub fn open(dev: D) -> Result<Self> {
        match io(fatfs::Volume::open(dev))? {
            fatfs::Volume::Fat(fat) => Ok(Sd { fat }),
            _ => Err("boot partition is not FAT"),
        }
    }

    /// A whole file, refused past `MAX_FILE`.
    pub fn read(&mut self, name: &str) -> Result<Vec<u8>> {
        let e = io(self.fat.stat(name))?;
        if e.dir || e.size > MAX_FILE {
            return Err("file too large");
        }
        let mut b = Vec::new();
        b.try_reserve_exact(e.size as usize).map_err(|_| "no memory")?;
        b.resize(e.size as usize, 0);
        if io(self.fat.read_at(name, 0, &mut b))? != b.len() {
            return Err("short read");
        }
        Ok(b)
    }

    /// A file that must be a sound frame.
    pub fn read_frame(&mut self, name: &str) -> Result<(Vec<u8>, Image)> {
        let f = self.read(name)?;
        let image = frame_image(&f)?;
        Ok((f, image))
    }

    pub fn names(&mut self) -> Result<Names> {
        names(&self.read("config.txt")?)
    }

    /// The state file's two sectors, or None if the card has none yet.
    fn state_sectors(&mut self) -> Result<Option<[u64; 2]>> {
        let mut raw = abi::Fat::open(Card(&mut self.fat.device().dev))?;
        let file = match raw.find(&STATE_SHORT) {
            Ok(f) => f,
            Err("zboot: file missing") => return Ok(None),
            Err(e) => return Err(e),
        };
        if file.len != 2 * SECTOR {
            return Err("state: file is not 1024 bytes");
        }
        let mut lbas = [0; 2];
        raw.sectors_of(file, |_, lba, i| {
            lbas[i] = lba;
            Ok(())
        })?;
        if lbas[0] == lbas[1] {
            return Err("state: both records in one sector");
        }
        Ok(Some(lbas))
    }

    fn sector(&mut self, lba: u64) -> Result<[u8; SECTOR]> {
        let mut b = [0; SECTOR];
        io(self.fat.device().dev.read(lba, &mut b))?;
        Ok(b)
    }

    /// The card's state, or None if it has never had one (a card from
    /// before installs: boot it as before).
    pub fn state(&mut self) -> Result<Option<Stored>> {
        let Some(lbas) = self.state_sectors()? else { return Ok(None) };
        let (a, b) = (self.sector(lbas[0])?, self.sector(lbas[1])?);
        let (copy, state) = select(&a, &b)?;
        Ok(Some(Stored { state, lbas, copy }))
    }

    /// Write `next` as the newer record, over the older one, and read it
    /// back. The sequence is the stored one plus one, whatever `next` says.
    pub fn save(&mut self, stored: &Stored, mut next: State) -> Result<Stored> {
        next.sequence = stored.state.sequence.wrapping_add(1);
        let bytes = next.encode();
        let lba = stored.lbas[1 - stored.copy];
        let dev = &mut self.fat.device().dev;
        io(dev.write(lba, &bytes))?;
        io(dev.flush())?;
        if self.sector(lba)? != bytes {
            return Err("state: read back differs");
        }
        Ok(Stored { state: next, lbas: stored.lbas, copy: 1 - stored.copy })
    }

    /// Make the state file, both records `first`. Done before anything
    /// depends on it, so a cut while it is made leaves a card that boots
    /// exactly as before.
    fn create_state(&mut self, first: State) -> Result<Stored> {
        let r = first.encode();
        let mut both = Vec::with_capacity(2 * SECTOR);
        both.extend_from_slice(&r);
        both.extend_from_slice(&r);
        io(self.fat.write_verified(STATE_FILE, &both))?;
        self.state()?.ok_or("state: file vanished after writing it")
    }

    /// Install `frame` (a whole serial frame, already checked) as the
    /// program, in the order the module comment gives. On success the
    /// card holds it, read back and checked, with a trial pending.
    pub fn install(&mut self, frame: &[u8]) -> Result<Installed> {
        if !self.fat.device().legacy_writes() { return Err("legacy card is read-only: offline reflash required"); }
        let image = frame_image(frame)?;
        let names = self.names()?;
        let stored = self.state()?;
        if let Some(s) = stored
            && !s.state.trial && s.state.current == image
            && self.read(&names.program).is_ok_and(|b| b == frame) {
            return Ok(Installed { changed:false, image, previous:s.state.previous, sequence:s.state.sequence });
        }
        let previous = match stored {
            // An unconfirmed program is never kept as the fallback: `.old`
            // stays the last one that confirmed.
            Some(s) if s.state.trial => s.state.previous,
            _ => match self.read_frame(&names.program) {
                Ok((current, i)) => {
                    self.put(&names.previous, &current)?;
                    i
                }
                // No sound current program: whatever `.old` holds, if
                // sound, is still the best fallback there is.
                Err(_) => self.read_frame(&names.previous).map_or(Image::NONE, |(_, i)| i),
            },
        };
        let stored = match stored {
            Some(s) => s,
            None => {
                let first = State { sequence: 0, trial: false, attempts: 0, rolled_back: false, current: previous, previous };
                // A card with no program at all still gets a valid record.
                let first = if first.current.is_none() { State { current: image, ..first } } else { first };
                self.create_state(first)?
            }
        };
        let trial = State { trial: true, attempts: 0, rolled_back: false, current: image, previous, ..stored.state };
        let saved = self.save(&stored, trial)?;
        self.put(&names.program, frame)?;
        let (back, got) = self.read_frame(&names.program)?;
        if got != image || back != frame {
            return Err("program read back differs");
        }
        Ok(Installed { changed:true, image, previous, sequence: saved.state.sequence })
    }

    /// icom-hv's change to zboot's install: `write_verified` `name` with
    /// `bytes` unless it already holds exactly them. write_verified puts
    /// the new copy in fresh clusters before it frees the old ones, so it
    /// needs the file's length free even to write the same bytes again,
    /// and the Pi 400's card on 23 Nov 2026 had 9 MB free beside a 17 MB
    /// program whose `.old` was already the same 17 MB: every install,
    /// zboot's and the sibling kernel's included, failed with "no space left" at
    /// the `.old` copy. Skipping a write that would change nothing leaves
    /// the card exactly as the write would have, so the order and every
    /// cut-safety argument above still hold. (Reported to the sibling kernel
    /// side; until it takes the same change, this is the one place the
    /// copy differs in behaviour.)
    fn put(&mut self, name: &str, bytes: &[u8]) -> Result<()> {
        if self.read(name).is_ok_and(|b| b == bytes) {
            return Ok(());
        }
        io(self.fat.write_verified(name, bytes))
    }

    /// Put the previous program back into the program file and record
    /// that. Returns the settled state and the frame now in the file, to
    /// boot. Repeatable: a cut part way leaves the trial state, and the
    /// next boot does this again (or, if the file already holds the
    /// previous program, settles it as an unfinished install).
    pub fn roll_back(&mut self, stored: &Stored) -> Result<(Stored, Vec<u8>)> {
        if stored.state.previous.is_none() {
            return Err("no previous program to go back to");
        }
        let names = self.names()?;
        let (old, image) = self.read_frame(&names.previous)?;
        if image != stored.state.previous {
            return Err("the previous program on the card is not the one recorded");
        }
        io(self.fat.write_verified(&names.program, &old))?;
        let settled = State { trial: false, attempts: 0, rolled_back: true, current: image, ..stored.state };
        Ok((self.save(stored, settled)?, old))
    }

    /// The previous program's frame, checked against the state if there is
    /// one: the fallback when the firmware's copy is unusable.
    pub fn previous(&mut self, stored: Option<&Stored>) -> Result<Vec<u8>> {
        let names = self.names()?;
        let (old, image) = self.read_frame(&names.previous)?;
        if stored.is_some_and(|s| s.state.previous != image) {
            return Err("the previous program on the card is not the one recorded");
        }
        Ok(old)
    }

    /// Called by the program being tried, once it is healthy: clear the
    /// trial zboot recorded as `sequence` (from the handoff). Ok(false) if
    /// there is no such trial - the program was sent over serial, a newer
    /// install happened, or it has already confirmed.
    pub fn confirm(&mut self, sequence: u64) -> Result<bool> {
        let Some(stored) = self.state()? else { return Ok(false) };
        let s = stored.state;
        if !s.trial || s.attempts == 0 || s.sequence != sequence {
            return Ok(false);
        }
        self.save(&stored, State { trial: false, attempts: 0, rolled_back: false, ..s })?;
        Ok(true)
    }

    pub fn into_device(self) -> D {
        self.fat.into_device().dev
    }

    /// A directory of the boot partition (icom-hv's addition: the control
    /// port's `card ls`, so a card can be recorded before it is first
    /// written to, and checked after).
    pub fn dir(&mut self, path: &str) -> Result<Vec<fatfs::Entry>> {
        io(self.fat.read_dir(path))
    }

    /// The partition's size and its free space, in bytes (icom-hv's
    /// addition: an install needs room for the new program and for `.old`
    /// beside the old one, since each is written before the old clusters
    /// are freed).
    pub fn space(&mut self) -> Result<(u64, u64)> {
        Ok((self.fat.total_bytes(), io(self.fat.free_bytes())?))
    }
}

/// boot0's file on the card (bsp/pi400/boot0). Once config.txt names it,
/// nothing in zboot writes it again.
pub const BOOT0_FILE: &str = "boot0-pi400.img";
/// config.txt as it was before boot0, for a card reader.
pub const CONFIG_BACKUP: &str = "config.bak";

/// A program as the card keeps it: the frame (magic, length, CRC, then
/// the program) that zboot's `ZIN!` assembles as the bytes arrive over
/// serial. The kernel's network install (kernel/src/pi400.rs) frames
/// what it was sent with this and hands the result to [`Sd::install`],
/// so an install over the network writes the same file, in the same
/// order, with the same trial, as one over serial: there is one install,
/// not two that could drift apart.
pub fn frame(program: &[u8]) -> Result<Vec<u8>> {
    let len = crate::check_len(u32::try_from(program.len()).map_err(|_| "program too large")?)?;
    let mut f = Vec::new();
    f.try_reserve_exact(HEADER_LEN + len).map_err(|_| "no memory for the program")?;
    f.extend_from_slice(&MAGIC);
    f.extend_from_slice(&(len as u32).to_le_bytes());
    f.extend_from_slice(&fatfs::crc::crc32(program).to_le_bytes());
    f.extend_from_slice(program);
    Ok(f)
}
