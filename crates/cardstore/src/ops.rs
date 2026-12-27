//! The operations on the card: what the installer, the picker and a
//! running radio each do to it. Every write is read back and compared
//! before anything that depends on it is written, and the record that
//! makes a change take effect (zboot's state, the directory, a save's
//! header) is always the last write, so a reset at any point leaves the
//! card as it was or as intended, never between.

use crate::bootstate::{self, Header, State, PART_INDEX, PART_SECTORS, PART_TYPE, PROOF_SECTOR, SECTOR, crc, slot_sector};
use crate::handoff::SaveTo;
use crate::store::{self, Directory, Entry, Save, Text, select_directory};

/// Sector I/O. `buf` is a whole number of sectors.
pub trait Disk {
    fn sectors(&self) -> u64;
    fn read(&mut self, sector: u64, buf: &mut [u8]) -> Result<(), &'static str>;
    fn write(&mut self, sector: u64, buf: &[u8]) -> Result<(), &'static str>;
    /// Order all earlier writes durably before the publication record. The
    /// no-op default is for write-through devices (SD drivers wait for READY).
    fn flush(&mut self) -> Result<(), &'static str> { Ok(()) }
    /// Called between chunks of a long transfer: the board renews its
    /// watchdog here.
    fn pet(&mut self) {}
}

/// Sectors moved per call: zboot's CMD18 run size.
const CHUNK: usize = 128;

fn write_verified<D: Disk>(d: &mut D, sector: u64, data: &[u8]) -> Result<(), &'static str> {
    let mut check = [0u8; SECTOR * CHUNK];
    for (i, part) in data.chunks(SECTOR * CHUNK).enumerate() {
        let at = sector + (i * CHUNK) as u64;
        d.write(at, part)?;
        d.flush()?;
        d.read(at, &mut check[..part.len()])?;
        if check[..part.len()] != *part {
            return Err("card readback mismatch");
        }
        d.pet();
    }
    Ok(())
}

fn matches_bytes<D: Disk>(d: &mut D, at: u64, bytes: &[u8]) -> Result<bool, &'static str> {
    let mut block = [0; SECTOR];
    for (i, expected) in bytes.chunks(SECTOR).enumerate() {
        d.read(at + i as u64, &mut block)?;
        if block[..expected.len()] != *expected { return Ok(false); }
    }
    Ok(true)
}

/// `data` from `sector`, its last sector padded with zeros.
fn write_padded<D: Disk>(d: &mut D, sector: u64, data: &[u8]) -> Result<(), &'static str> {
    let whole = data.len() / SECTOR * SECTOR;
    if whole > 0 {
        write_verified(d, sector, &data[..whole])?;
    }
    if whole < data.len() {
        let mut edge = [0u8; SECTOR];
        edge[..data.len() - whole].copy_from_slice(&data[whole..]);
        write_verified(d, sector + (whole / SECTOR) as u64, &edge)?;
    }
    Ok(())
}

/// Read `len` bytes from `sector` into `dest[..len]`; `dest` must have
/// room for whole sectors (`len` rounded up to 512).
pub fn read_bytes<D: Disk>(d: &mut D, sector: u64, dest: &mut [u8], len: usize) -> Result<(), &'static str> {
    let whole = len.next_multiple_of(SECTOR);
    if dest.len() < whole {
        return Err("read buffer too small");
    }
    for (i, part) in dest[..whole].chunks_mut(SECTOR * CHUNK).enumerate() {
        d.read(sector + (i * CHUNK) as u64, part)?;
        d.pet();
    }
    Ok(())
}

fn sector<D: Disk>(d: &mut D, at: u64) -> Result<[u8; SECTOR], &'static str> {
    let mut b = [0u8; SECTOR];
    d.read(at, &mut b)?;
    Ok(b)
}

/// The card as found: zboot's partition and state, which slot is ours
/// (holds the store), and the store's directory if there is one.
#[derive(Clone, Copy, Debug)]
pub struct Card {
    pub part: u64,
    pub state_copy: usize,
    pub state: State,
    pub ours: u8,
    pub directory: Option<(usize, Directory)>,
}

impl Card {
    pub fn other(&self) -> u8 {
        1 - self.ours
    }

    pub fn slot(&self, slot: u8) -> u64 {
        self.part + slot_sector(slot)
    }

    /// Absolute sector of `rel` in our slot.
    pub fn at(&self, rel: u64) -> u64 {
        self.slot(self.ours) + rel
    }
}

pub fn locate<D: Disk>(d: &mut D) -> Result<Card, &'static str> {
    let mbr = sector(d, 0)?;
    let (part, count) = bootstate::partition(&mbr, d.sectors(), PART_INDEX, PART_TYPE)?;
    if count < PART_SECTORS {
        return Err("system partition too small");
    }
    let (a, b) = (sector(d, part)?, sector(d, part + 1)?);
    let (state_copy, state) = bootstate::select(&a, &b).ok_or("both boot-state records invalid")?;
    let mut found = None;
    for slot in 0..2u8 {
        let base = part + slot_sector(slot);
        let (x, y) = (sector(d, base + store::DIRECTORY[0])?, sector(d, base + store::DIRECTORY[1])?);
        if let Some(dir) = select_directory(&x, &y) {
            found = Some((slot, dir));
            break;
        }
    }
    let (ours, directory) = match found {
        Some((slot, dir)) => (slot, Some(dir)),
        // First install: the slot zboot is not starting.
        None => (1 - state.active, None),
    };
    Ok(Card { part, state_copy, state, ours, directory })
}

/// Make `next` zboot's state: the next sequence, into the other copy.
fn publish<D: Disk>(d: &mut D, card: &mut Card, next: State) -> Result<(), &'static str> {
    let next = State { sequence: card.state.sequence.wrapping_add(1), ..next };
    let copy = 1 - card.state_copy;
    write_verified(d, card.part + copy as u64, &next.encode())?;
    card.state = next;
    card.state_copy = copy;
    Ok(())
}

fn write_directory<D: Disk>(d: &mut D, card: &mut Card, dir: Directory) -> Result<(), &'static str> {
    let (copy, sequence) = card.directory.map_or((1, 0), |(c, old)| (c, old.sequence));
    let next = Directory { sequence: sequence + 1, ..dir };
    let at = card.at(store::DIRECTORY[1 - copy]);
    write_verified(d, at, &next.encode())?;
    card.directory = Some((1 - copy, next));
    Ok(())
}

/// The other slot must hold a system zboot can start (the host OS): it is
/// where zboot goes back to if the picker fails its trial, and what a
/// revert makes active again.
fn fallback<D: Disk>(d: &mut D, card: &Card) -> Result<Header, &'static str> {
    Header::decode(&sector(d, card.slot(card.other()))?).ok_or("no system in the other slot to fall back to")
}

/// The other slot's system, if it holds one zboot can start: whether the
/// picker can offer the host OS.
pub fn other_system<D: Disk>(d: &mut D, card: &Card) -> Option<Header> {
    fallback(d, card).ok()
}

/// Put the picker into our slot and queue it as zboot's trial, with the
/// other slot as the fallback. The store's radios are kept; an empty
/// directory is made if there is none. Returns the slot.
pub fn install_launcher<D: Disk>(d: &mut D, card: &mut Card, code: &[u8]) -> Result<u8, &'static str> {
    if code.is_empty() || code.len() > (store::KERNEL_MAX_SECTORS as usize) * SECTOR {
        return Err("the picker is larger than its 1 MiB");
    }
    crate::image::validate_code(code)?;
    if card.state.trying.is_some() {
        return Err("a zboot trial is already pending");
    }
    fallback(d, card)?;
    let base = card.slot(card.ours);
    if card.directory.is_some()
        && let Some(old) = Header::decode(&sector(d, base)?) {
        let same = old.kernel_offset == 0 && old.kernel_len as usize == code.len()
            && matches_bytes(d, base + store::KERNEL, code)?;
        if !same {
            // The legacy layout has one picker extent. Do not destroy a
            // published kernel to emulate an atomic update it cannot hold.
            return Err("raw picker replacement needs a second extent; use the FAT card installer");
        }
        if card.state.active != card.ours {
            publish(d, card, card.state.trial(card.ours, card.other()))?;
        }
        return Ok(card.ours);
    }
    // The header first goes invalid, so that a reset part-way leaves a
    // slot zboot refuses (and falls back from) rather than one whose
    // header describes a kernel half overwritten.
    write_verified(d, base, &[0u8; SECTOR])?;
    write_padded(d, base + store::KERNEL, code)?;
    write_verified(d, base + PROOF_SECTOR, &[0u8; SECTOR])?;
    if card.directory.is_none() {
        write_directory(d, card, Directory::EMPTY)?;
    }
    let c = crc(code);
    let header = Header {
        version: 0,
        archive_len: code.len() as u32,
        kernel_offset: 0,
        kernel_len: code.len() as u32,
        kernel_crc: c,
        archive_crc: c,
    };
    write_verified(d, base, &header.encode())?;
    let next = card.state.trial(card.ours, card.other());
    publish(d, card, next)?;
    Ok(card.ours)
}

/// Install (or replace) a radio's image. Its saved EEPROM is kept unless
/// `forget_eeprom`. Returns the radio's index.
pub fn add_radio<D: Disk>(
    d: &mut D,
    card: &mut Card,
    name: &str,
    label: &str,
    eeprom_len: u32,
    image: &[u8],
    forget_eeprom: bool,
) -> Result<usize, &'static str> {
    let (_, dir) = card.directory.ok_or("no store on the card: install the picker first")?;
    if !store::valid_name(name) {
        return Err("a radio's name is lower case letters and digits, at most 16");
    }
    if image.is_empty() || image.len() > store::IMAGE_MAX {
        return Err("the radio's image is larger than its 15 MiB region");
    }
    crate::image::validate(image, crate::image::FLASH)?;
    if eeprom_len as usize > store::SAVE_MAX {
        return Err("the EEPROM is larger than a save holds");
    }
    let entry_name = Text::new(name).ok_or("name")?;
    let entry_label = Text::new(label).ok_or("a label is at most 32 printable characters")?;
    let previous = dir.find(name);
    if let Some(index) = previous {
        let old = dir.entries[index];
        if !forget_eeprom && old.label == entry_label && old.eeprom_len == eeprom_len
            && old.image_len as usize == image.len() && old.image_crc == crc(image)
            && matches_bytes(d, card.at(store::image_sector(index)), image)? { return Ok(index); }
    }
    // Stage into an unreferenced region, then switch the directory once.
    // A full legacy store cannot safely update an image in place.
    let index = dir.entries.iter().position(|e| !e.present())
        .ok_or("no spare radio region for a crash-safe install")?;
    let keep = previous.filter(|&i| !forget_eeprom && dir.entries[i].eeprom_len == eeprom_len);
    for copy in 0..2 {
        let dst = card.at(store::save_sector(index, copy));
        if let Some(old) = keep {
            let src = card.at(store::save_sector(old, copy));
            let mut block = [0; SECTOR];
            // Preserve both generations, even if one was already invalid.
            for sector_index in 0..=(eeprom_len as usize).div_ceil(SECTOR) {
                d.read(src + sector_index as u64, &mut block)?;
                write_verified(d, dst + sector_index as u64, &block)?;
            }
        } else {
            write_verified(d, dst, &[0; SECTOR])?;
        }
    }
    write_padded(d, card.at(store::image_sector(index)), image)?;
    let mut next = dir;
    if let Some(old) = previous {
        next.entries[old] = Entry::default();
        if next.default == old as u8 { next.default = index as u8; }
    }
    next.entries[index] = Entry {
        name: entry_name,
        label: entry_label,
        image_len: image.len() as u32,
        image_crc: crc(image),
        eeprom_len,
    };
    write_directory(d, card, next)?;
    Ok(index)
}

pub fn remove_radio<D: Disk>(d: &mut D, card: &mut Card, name: &str) -> Result<usize, &'static str> {
    let (_, dir) = card.directory.ok_or("no store on the card")?;
    let index = dir.find(name).ok_or("no such radio")?;
    let mut next = dir;
    next.entries[index] = Entry::default();
    if next.default == index as u8 {
        next.default = store::NONE;
    }
    write_directory(d, card, next)?;
    Ok(index)
}

/// Remember `index` as the radio to start by itself. Writes nothing if it
/// already is.
pub fn set_default<D: Disk>(d: &mut D, card: &mut Card, index: usize) -> Result<(), &'static str> {
    let (_, dir) = card.directory.ok_or("no store on the card")?;
    if dir.default == index as u8 || !dir.entries.get(index).is_some_and(Entry::present) {
        return Ok(());
    }
    write_directory(d, card, Directory { default: index as u8, ..dir })
}

/// The picker confirms its trial: our slot becomes zboot's active one.
/// False if there was nothing to confirm (it was already active, or it
/// was not started from the card as the trial).
pub fn confirm<D: Disk>(d: &mut D, card: &mut Card, running: u8) -> Result<bool, &'static str> {
    match card.state.confirm(running) {
        Some(next) => publish(d, card, next).map(|()| true),
        None => Ok(false),
    }
}

/// Back to how the card was before the picker: the other slot (the host OS)
/// active, nothing on trial. Our slot is left as it is, so the store is
/// still there for a later `install_launcher` to pick up.
pub fn revert<D: Disk>(d: &mut D, card: &mut Card) -> Result<u8, &'static str> {
    fallback(d, card)?;
    let next = card.state.activate(card.other());
    publish(d, card, next)?;
    Ok(card.other())
}

/// A radio's image into `dest`, checked against the directory. Its length.
pub fn read_image<D: Disk>(d: &mut D, card: &Card, index: usize, dest: &mut [u8]) -> Result<usize, &'static str> {
    let (_, dir) = card.directory.ok_or("no store on the card")?;
    let e = dir.entries.get(index).filter(|e| e.present()).ok_or("no such radio")?;
    let len = e.image_len as usize;
    read_bytes(d, card.at(store::image_sector(index)), dest, len)?;
    if crc(&dest[..len]) != e.image_crc {
        return Err("the radio's image on the card fails its CRC");
    }
    crate::image::validate(&dest[..len], crate::image::FLASH)?;
    Ok(len)
}

/// Where radio `index` saves, and its newest valid save if any (loaded
/// into `buf`, which must hold the EEPROM rounded up to a sector).
pub fn saved_eeprom<D: Disk>(d: &mut D, card: &Card, index: usize, buf: &mut [u8]) -> Result<(SaveTo, Option<usize>), &'static str> {
    let (_, dir) = card.directory.ok_or("no store on the card")?;
    let e = dir.entries.get(index).filter(|e| e.present()).ok_or("no such radio")?;
    let copies = [card.at(store::save_sector(index, 0)), card.at(store::save_sector(index, 1))];
    let mut to = SaveTo { copies, newest: 1, sequence: 0, name: e.name, eeprom_len: e.eeprom_len };
    let mut best: Option<(usize, Save)> = None;
    for (c, &at) in copies.iter().enumerate() {
        if let Some(s) = Save::decode(&sector(d, at)?)
            && s.name == e.name && s.len == e.eeprom_len && best.is_none_or(|(_, b)| s.sequence > b.sequence) {
            best = Some((c, s));
        }
    }
    // The newest copy whose data checks out; a torn data write leaves the
    // older copy, which is why there are two.
    let mut order = [best, None];
    if let Some((c, _)) = best {
        let other = 1 - c;
        if let Some(s) = Save::decode(&sector(d, copies[other])?)
            && s.name == e.name && s.len == e.eeprom_len {
            order[1] = Some((other, s));
        }
    }
    for (c, s) in order.into_iter().flatten() {
        let len = s.len as usize;
        read_bytes(d, copies[c] + 1, buf, len)?;
        if crc(&buf[..len]) == s.crc {
            to.newest = c as u8;
            to.sequence = s.sequence;
            return Ok((to, Some(len)));
        }
    }
    Ok((to, None))
}

/// A running radio saves its EEPROM: into the copy that is not the newest,
/// data first, header last. Updates `to` to say this one is now newest.
pub fn save_eeprom<D: Disk>(d: &mut D, to: &mut SaveTo, data: &[u8]) -> Result<(), &'static str> {
    if data.len() != to.eeprom_len as usize || data.is_empty() {
        return Err("the EEPROM is not the size its store entry says");
    }
    let current = to.copies[to.newest as usize];
    if let Some(header) = Save::decode(&sector(d, current)?)
        && header.name == to.name && header.len == to.eeprom_len && header.crc == crc(data)
        && matches_bytes(d, current + 1, data)? { return Ok(()); }
    let copy = 1 - to.newest as usize;
    let at = to.copies[copy];
    // The header goes invalid first: a reset during the data then leaves
    // this copy refused and the other (the previous save) in force.
    write_verified(d, at, &[0u8; SECTOR])?;
    write_padded(d, at + 1, data)?;
    let s = Save { sequence: to.sequence + 1, len: data.len() as u32, crc: crc(data), name: to.name };
    write_verified(d, at, &s.encode())?;
    to.newest = copy as u8;
    to.sequence = s.sequence;
    Ok(())
}

/// The other slot's kernel (the host OS) into `dest`, for the picker to
/// chain through the mailbox. Its length.
pub fn read_other_kernel<D: Disk>(d: &mut D, card: &Card, dest: &mut [u8]) -> Result<usize, &'static str> {
    let h = fallback(d, card)?;
    let (off, len) = (h.kernel_offset as usize, h.kernel_len as usize);
    let skip = off % SECTOR;
    let first = card.slot(card.other()) + 1 + (off / SECTOR) as u64;
    read_bytes(d, first, dest, skip + len)?;
    dest.copy_within(skip..skip + len, 0);
    if crc(&dest[..len]) != h.kernel_crc {
        return Err("the other slot's kernel fails its CRC");
    }
    Ok(len)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::bootstate::SLOT_SECTORS;

    /// A card in memory, sparse, with a write log and a power cut.
    struct Mem {
        sectors: u64,
        data: std::collections::BTreeMap<u64, [u8; SECTOR]>,
        writes: Vec<u64>,
        /// Fail every write after this many, as a reset would.
        cut_after: Option<usize>,
    }

    impl Disk for Mem {
        fn sectors(&self) -> u64 {
            self.sectors
        }
        fn read(&mut self, s: u64, buf: &mut [u8]) -> Result<(), &'static str> {
            for (i, b) in buf.chunks_mut(SECTOR).enumerate() {
                b.copy_from_slice(self.data.get(&(s + i as u64)).unwrap_or(&[0; SECTOR]));
            }
            Ok(())
        }
        fn write(&mut self, s: u64, buf: &[u8]) -> Result<(), &'static str> {
            for (i, b) in buf.chunks(SECTOR).enumerate() {
                if self.cut_after.is_some_and(|n| self.writes.len() >= n) {
                    return Err("power cut");
                }
                self.writes.push(s + i as u64);
                self.data.insert(s + i as u64, b.try_into().unwrap());
            }
            Ok(())
        }
    }

    const PART: u64 = 133_120;

    /// Board 1's card today: the host OS active in slot B, an older release
    /// in slot A.
    fn board1() -> Mem {
        let mut m = Mem { sectors: 1 << 30, data: Default::default(), writes: vec![], cut_after: None };
        let mut mbr = [0u8; SECTOR];
        mbr[510] = 0x55;
        mbr[511] = 0xaa;
        let e = 446 + 32;
        mbr[e + 4] = 0xdb;
        mbr[e + 8..e + 12].copy_from_slice(&(PART as u32).to_le_bytes());
        mbr[e + 12..e + 16].copy_from_slice(&(PART_SECTORS as u32).to_le_bytes());
        m.data.insert(0, mbr);
        let s = State { sequence: 40, active: 1, trying: None, attempts: 0, rolled_back: false, floor: 128 };
        m.data.insert(PART, s.encode());
        for slot in 0..2u8 {
            let kernel: Vec<u8> = (0..5000u32).map(|i| (i * 7 + slot as u32) as u8).collect();
            let h = Header {
                version: 127 + slot as u64,
                archive_len: 8192,
                kernel_offset: 100,
                kernel_len: kernel.len() as u32,
                kernel_crc: crc(&kernel),
                archive_crc: 0,
            };
            let base = PART + slot_sector(slot);
            m.data.insert(base, h.encode());
            let mut archive = vec![0u8; 8192];
            archive[100..100 + kernel.len()].copy_from_slice(&kernel);
            for (i, c) in archive.chunks(SECTOR).enumerate() {
                m.data.insert(base + 1 + i as u64, c.try_into().unwrap());
            }
        }
        m
    }

    fn state(m: &mut Mem) -> State {
        let (a, b) = (sector(m, PART).unwrap(), sector(m, PART + 1).unwrap());
        bootstate::select(&a, &b).unwrap().1
    }

    /// What zboot does with the state on a power-on (State::boot).
    fn zboot_boots(m: &mut Mem) -> u8 {
        let mut c = locate(m).unwrap();
        let s = c.state;
        let (slot, next) = match s.trying {
            Some(t) if s.attempts == 0 => (t, State { attempts: 1, ..s }),
            Some(_) => (s.active, State { trying: None, attempts: 0, rolled_back: true, ..s }),
            None => (s.active, s),
        };
        if next != s {
            publish(m, &mut c, next).unwrap();
        }
        slot
    }

    fn picker() -> Vec<u8> {
        crate::image::code_fixture(300_000)
    }

    #[test]
    fn first_install_takes_the_inactive_slot_on_trial_and_confirms() {
        let mut m = board1();
        let mut c = locate(&mut m).unwrap();
        assert_eq!((c.ours, c.directory.is_none()), (0, true));
        assert_eq!(install_launcher(&mut m, &mut c, &picker()), Ok(0));
        let s = state(&mut m);
        assert_eq!((s.active, s.trying, s.attempts, s.floor), (1, Some(0), 0, 128));
        let h = Header::decode(&sector(&mut m, PART + slot_sector(0)).unwrap()).unwrap();
        assert_eq!((h.kernel_offset, h.kernel_len as usize), (0, picker().len()));
        let mut back = vec![0u8; picker().len().next_multiple_of(SECTOR)];
        read_bytes(&mut m, PART + slot_sector(0) + 1, &mut back, picker().len()).unwrap();
        assert_eq!(crc(&back[..picker().len()]), h.kernel_crc);
        // zboot starts the trial; the picker confirms it.
        assert_eq!(zboot_boots(&mut m), 0);
        let mut c = locate(&mut m).unwrap();
        assert_eq!(c.ours, 0, "the store marks our slot from now on");
        assert_eq!(confirm(&mut m, &mut c, 0), Ok(true));
        assert_eq!(confirm(&mut m, &mut c, 0), Ok(false), "once");
        assert_eq!(zboot_boots(&mut m), 0);
        assert_eq!(zboot_boots(&mut m), 0);
    }

    #[test]
    fn a_picker_that_never_confirms_is_rolled_back_to_the_host_os() {
        let mut m = board1();
        let mut c = locate(&mut m).unwrap();
        install_launcher(&mut m, &mut c, &picker()).unwrap();
        assert_eq!(zboot_boots(&mut m), 0, "the trial");
        assert_eq!(zboot_boots(&mut m), 1, "the watchdog reset after it: back to B");
        assert_eq!(zboot_boots(&mut m), 1);
    }

    #[test]
    fn revert_makes_the_host_os_active_and_keeps_the_store() {
        let mut m = board1();
        let mut c = locate(&mut m).unwrap();
        install_launcher(&mut m, &mut c, &picker()).unwrap();
        zboot_boots(&mut m);
        let mut c = locate(&mut m).unwrap();
        confirm(&mut m, &mut c, 0).unwrap();
        add_radio(&mut m, &mut c, "ic7300", "IC-7300", 16384, &crate::image::fixture(9000, 5), false).unwrap();
        assert_eq!(revert(&mut m, &mut c), Ok(1));
        let s = state(&mut m);
        assert_eq!((s.active, s.trying, s.attempts), (1, None, 0));
        assert_eq!(zboot_boots(&mut m), 1);
        let c = locate(&mut m).unwrap();
        assert_eq!(c.ours, 0);
        assert_eq!(c.directory.unwrap().1.find("ic7300"), Some(0));
        // And reinstalling the picker over it keeps the radio.
        let mut c = c;
        install_launcher(&mut m, &mut c, &picker()).unwrap();
        assert_eq!(locate(&mut m).unwrap().directory.unwrap().1.find("ic7300"), Some(0));
    }

    #[test]
    fn changing_a_published_raw_picker_is_refused_without_writes() {
        let mut m = board1();
        let mut c = locate(&mut m).unwrap();
        install_launcher(&mut m, &mut c, &picker()).unwrap();
        zboot_boots(&mut m);
        let mut c = locate(&mut m).unwrap();
        confirm(&mut m, &mut c, 0).unwrap();
        // The raw layout has no second picker extent. Refuse an update
        // before changing either the active image or its boot state.
        let mut c = locate(&mut m).unwrap();
        assert_eq!(c.ours, 0);
        m.writes.clear();
        assert!(install_launcher(&mut m, &mut c, &crate::image::code_fixture(1000)).is_err());
        assert!(m.writes.is_empty());
        let s = state(&mut m);
        assert_eq!((s.active, s.trying), (0, None));
    }

    #[test]
    fn install_refuses_without_a_fallback_or_with_a_trial_pending() {
        let mut m = board1();
        m.data.insert(PART + slot_sector(1), [0; SECTOR]);
        let mut c = locate(&mut m).unwrap();
        assert_eq!(install_launcher(&mut m, &mut c, &picker()), Err("no system in the other slot to fall back to"));
        let mut m = board1();
        let mut c = locate(&mut m).unwrap();
        install_launcher(&mut m, &mut c, &picker()).unwrap();
        assert_eq!(install_launcher(&mut m, &mut c, &picker()), Err("a zboot trial is already pending"));
    }

    #[test]
    fn install_never_writes_the_other_slot_or_the_proof_sector_with_data() {
        let mut m = board1();
        let mut c = locate(&mut m).unwrap();
        install_launcher(&mut m, &mut c, &picker()).unwrap();
        add_radio(&mut m, &mut c, "ic7300", "IC-7300", 16384, &crate::image::fixture(100_000, 9), false).unwrap();
        let ours = PART + slot_sector(0)..PART + slot_sector(0) + SLOT_SECTORS;
        for &w in &m.writes {
            assert!(ours.contains(&w) || w == PART || w == PART + 1, "wrote sector {w}");
        }
        assert_eq!(sector(&mut m, PART + slot_sector(0) + PROOF_SECTOR).unwrap(), [0; SECTOR]);
    }

    #[test]
    fn a_cut_install_leaves_zboot_starting_the_host_os() {
        // Cut the power after every possible number of writes: whatever
        // is on the card, zboot boots slot B (or the complete trial).
        let total = {
            let mut m = board1();
            let mut c = locate(&mut m).unwrap();
            install_launcher(&mut m, &mut c, &picker()).unwrap();
            m.writes.len()
        };
        for cut in 0..total {
            let mut m = board1();
            m.cut_after = Some(cut);
            let mut c = locate(&mut m).unwrap();
            assert!(install_launcher(&mut m, &mut c, &picker()).is_err());
            m.cut_after = None;
            assert_eq!(state(&mut m).active, 1, "cut at {cut}");
            assert_eq!(state(&mut m).trying, None, "cut at {cut}");
        }
    }

    #[test]
    fn radios_relocate_and_keep_their_saves() {
        let mut m = board1();
        let mut c = locate(&mut m).unwrap();
        install_launcher(&mut m, &mut c, &picker()).unwrap();
        assert_eq!(add_radio(&mut m, &mut c, "ic7300", "IC-7300", 16, &crate::image::fixture(3000, 1), false), Ok(0));
        assert_eq!(add_radio(&mut m, &mut c, "ic9700", "IC-9700", 32, &crate::image::fixture(5000, 2), false), Ok(1));
        // The 7300 saves its EEPROM twice.
        let mut buf = [0u8; 4096];
        let (mut to, none) = saved_eeprom(&mut m, &c, 0, &mut buf).unwrap();
        assert_eq!(none, None);
        save_eeprom(&mut m, &mut to, &[7u8; 16]).unwrap();
        save_eeprom(&mut m, &mut to, &[8u8; 16]).unwrap();
        assert_eq!(save_eeprom(&mut m, &mut to, &[8u8; 15]), Err("the EEPROM is not the size its store entry says"));
        // Rebuilding the 7300 stages in a spare region. The 9700 stays
        // untouched and both generations of the 7300's save are copied.
        m.writes.clear();
        assert_eq!(add_radio(&mut m, &mut c, "ic7300", "IC-7300", 16, &crate::image::fixture(4000, 3), false), Ok(2));
        let theirs = PART + slot_sector(0) + store::image_sector(1)..PART + slot_sector(0) + store::image_sector(2);
        assert!(m.writes.iter().all(|w| !theirs.contains(w)));
        let (to, got) = saved_eeprom(&mut m, &c, 2, &mut buf).unwrap();
        assert_eq!((got, &buf[..16], to.sequence), (Some(16), &[8u8; 16][..], 2));
        let mut img = vec![0u8; 8192];
        assert_eq!(read_image(&mut m, &c, 1, &mut img), Ok(crate::image::fixture(5000, 2).len()));
        assert_eq!(read_image(&mut m, &c, 2, &mut img), Ok(crate::image::fixture(4000, 3).len()));
        assert_eq!(&img[..crate::image::fixture(4000, 3).len()], &crate::image::fixture(4000, 3));
        // Asked to, the EEPROM is forgotten.
        add_radio(&mut m, &mut c, "ic7300", "IC-7300", 16, &crate::image::fixture(4000, 3), true).unwrap();
        assert_eq!(saved_eeprom(&mut m, &c, 0, &mut buf).unwrap().1, None);
        // Removing the 9700 frees its index for the next radio.
        assert_eq!(remove_radio(&mut m, &mut c, "ic9700"), Ok(1));
        assert_eq!(add_radio(&mut m, &mut c, "ic705", "IC-705", 16, &crate::image::fixture(100, 4), false), Ok(1));
    }

    #[test]
    fn a_save_cut_part_way_leaves_the_previous_one() {
        let mut m = board1();
        let mut c = locate(&mut m).unwrap();
        install_launcher(&mut m, &mut c, &picker()).unwrap();
        add_radio(&mut m, &mut c, "ic7300", "IC-7300", 2048, &crate::image::fixture(3000, 1), false).unwrap();
        let mut buf = [0u8; 4096];
        let (mut to, _) = saved_eeprom(&mut m, &c, 0, &mut buf).unwrap();
        save_eeprom(&mut m, &mut to, &[0x11u8; 2048]).unwrap();
        let start = m.writes.len();
        for cut in 1..6 {
            let mut t = to;
            m.cut_after = Some(start + cut);
            let _ = save_eeprom(&mut m, &mut t, &[0x22u8; 2048]);
            m.cut_after = None;
            let (_, got) = saved_eeprom(&mut m, &c, 0, &mut buf).unwrap();
            assert_eq!(got, Some(2048));
            assert!(buf[..2048].iter().all(|&b| b == 0x11) || buf[..2048].iter().all(|&b| b == 0x22), "cut {cut}");
            m.writes.truncate(start);
        }
    }

    #[test]
    fn a_corrupt_image_is_refused() {
        let mut m = board1();
        let mut c = locate(&mut m).unwrap();
        install_launcher(&mut m, &mut c, &picker()).unwrap();
        add_radio(&mut m, &mut c, "ic7300", "IC-7300", 16, &crate::image::fixture(3000, 1), false).unwrap();
        let at = PART + slot_sector(0) + store::image_sector(0) + 2;
        m.data.get_mut(&at).unwrap()[5] ^= 1;
        let mut img = vec![0u8; 8192];
        assert_eq!(read_image(&mut m, &c, 0, &mut img), Err("the radio's image on the card fails its CRC"));
    }

    #[test]
    fn the_other_kernel_reads_back_from_its_offset() {
        let mut m = board1();
        let c = locate(&mut m).unwrap();
        let mut dest = vec![0u8; 8192];
        let n = read_other_kernel(&mut m, &c, &mut dest).unwrap();
        let want: Vec<u8> = (0..5000u32).map(|i| (i * 7 + 1) as u8).collect();
        assert_eq!(&dest[..n], &want[..]);
    }

    #[test]
    fn the_default_is_the_last_choice() {
        let mut m = board1();
        let mut c = locate(&mut m).unwrap();
        install_launcher(&mut m, &mut c, &picker()).unwrap();
        add_radio(&mut m, &mut c, "ic7300", "IC-7300", 16, &crate::image::fixture(3000, 1), false).unwrap();
        add_radio(&mut m, &mut c, "ic705", "IC-705", 16, &crate::image::fixture(3000, 1), false).unwrap();
        assert_eq!(c.directory.unwrap().1.start_by_default(), Some(0));
        set_default(&mut m, &mut c, 1).unwrap();
        let n = m.writes.len();
        set_default(&mut m, &mut c, 1).unwrap();
        assert_eq!(m.writes.len(), n, "no write when nothing changes");
        assert_eq!(locate(&mut m).unwrap().directory.unwrap().1.start_by_default(), Some(1));
    }
}
