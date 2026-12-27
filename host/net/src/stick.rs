//! A USB stick of firmware files, and the radio's SD card made from
//! it (a convention agreed 24 Nov 2026). The logic only, over any
//! `fatfs::BlockDevice`, as radios.rs is: usb3.rs gives it the stick (SCSI
//! over the VL805's bulk endpoints) and the radio's RAM card, and the
//! tests give it disks in memory.
//!
//! **What is looked for.** Two kinds of file, anywhere on the stick (six
//! folders deep at most, so Icom's own "Icom firmware/IC-705/..." layout
//! is found however it was unpacked):
//!
//! - `.dat`: Icom's update files, as downloaded. hv never decodes them:
//!   they go onto the radio's SD card, and the radio's own updater is run
//!   from SET > SD Card > Firmware Update, as on the real radio.
//! - `.bin`: raw flash images (a modified firmware, a dump), exactly the
//!   size of a radio's flash part; the picker loads one into that radio.
//!
//! A file belongs to the radio whose number its path names - the last
//! one named, so `IC-9700/backup of 705.bin` is the IC-705's - with the
//! number standing alone (`7300` in `IC-7300_142.dat`, not in `173001`).
//! A `.bin` that names no radio is offered to every radio its size fits.
//! macOS's `._` shadow files and the system folders Windows and macOS
//! leave on a stick are skipped.
//!
//! **The stick is never written.** Nothing here calls a write on it, and
//! usb3.rs's device refuses writes as well.
//!
//! **The radio's card.** Presenting the stick itself would fail as it
//! does on a real radio: Icom's firmware reads FAT32 cards, and a 64 GB
//! stick is exFAT. So the card is made fresh in RAM, as fw_try makes it on
//! the build host (tools/fw_try `build_sd`, which the IC-7300 and IC-9700 updaters
//! were proven against on board 1): 64 MiB, an MBR with one FAT32
//! partition from sector 2048, 512-byte clusters (64 MiB holds the 65,525
//! clusters FAT32 needs only with clusters that small), and the radio's
//! `.dat` files in its update folder (`IC-7300\`, `IC-9700\`, `IC-705\`).
//! The firmware lists 8.3 names; Icom's are 8.3 already.

use alloc::string::String;
use alloc::vec::Vec;
use fatfs::{BlockDevice, Part, Volume};

pub type Result<T> = core::result::Result<T, &'static str>;

/// A radio as the stick and the card see it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Model {
    /// The picker's name for it (radios.rs): `ic7300`.
    pub card: &'static str,
    /// What a file's path calls it.
    pub number: &'static str,
    /// Its update folder on the SD card (each firmware's own).
    pub folder: &'static str,
    /// Its flash part's size: a raw image must be exactly this.
    pub flash: u64,
}

pub const MODELS: [Model; 3] = [
    Model { card: "ic7300", number: "7300", folder: "IC-7300", flash: 8 << 20 },
    Model { card: "ic9700", number: "9700", folder: "IC-9700", flash: 16 << 20 },
    Model { card: "ic705", number: "705", folder: "IC-705", flash: 16 << 20 },
];

/// The model by the picker's name, or by the radio's own (`IC-7300`).
pub fn model(name: &str) -> Option<&'static Model> {
    MODELS.iter().find(|m| m.card.eq_ignore_ascii_case(name) || m.folder.eq_ignore_ascii_case(name))
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    /// An Icom update file (`.dat`), for the radio's own updater.
    Update,
    /// A raw flash image (`.bin`).
    Image,
}

pub const PATH_MAX: usize = 160;
pub const ITEMS: usize = 64;
const MAX_DEPTH: usize = 6;
/// Directory entries looked at in all, so a stick full of photos is not
/// read to its end.
const MAX_ENTRIES: usize = 20_000;

/// One file found, in fixed storage: the catalogue outlives the scan,
/// and core 3's large allocations must all be freed between operations
/// (arena.rs), so it holds no heap.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Item {
    path: [u8; PATH_MAX],
    len: u8,
    pub size: u64,
    pub kind: Kind,
}

impl Item {
    pub const EMPTY: Item = Item { path: [0; PATH_MAX], len: 0, size: 0, kind: Kind::Update };

    pub fn path(&self) -> &str {
        core::str::from_utf8(&self.path[..self.len as usize]).unwrap_or("?")
    }

    pub fn name(&self) -> &str {
        let p = self.path();
        p.rsplit('/').next().unwrap_or(p)
    }

    /// The radio this file is for, if its path names one.
    pub fn model(&self) -> Option<&'static Model> {
        model_named(self.path())
    }
}

/// What the stick holds for the radios.
#[derive(Clone, Copy, Debug)]
pub struct Catalogue {
    pub items: [Item; ITEMS],
    pub n: usize,
    /// Files of the right kinds left out because the catalogue was full.
    pub dropped: usize,
    /// Directory entries read.
    pub entries: usize,
}

impl Catalogue {
    pub const fn new() -> Catalogue {
        Catalogue { items: [Item::EMPTY; ITEMS], n: 0, dropped: 0, entries: 0 }
    }

    pub fn items(&self) -> &[Item] {
        &self.items[..self.n]
    }

    /// The radio's update files, in name order.
    pub fn updates<'a>(&'a self, m: &'a Model) -> impl Iterator<Item = &'a Item> + 'a {
        self.items().iter().filter(move |i| i.kind == Kind::Update && i.model() == Some(m))
    }

    /// The raw images that fit the radio: its size, and its name or none.
    pub fn images<'a>(&'a self, m: &'a Model) -> impl Iterator<Item = &'a Item> + 'a {
        self.items().iter().filter(move |i| i.kind == Kind::Image && i.size == m.flash && i.model().is_none_or(|x| x == m))
    }

    fn add(&mut self, path: &str, size: u64, kind: Kind) {
        if self.n == ITEMS || path.len() > PATH_MAX {
            self.dropped += 1;
            return;
        }
        let mut it = Item { path: [0; PATH_MAX], len: path.len() as u8, size, kind };
        it.path[..path.len()].copy_from_slice(path.as_bytes());
        self.items[self.n] = it;
        self.n += 1;
    }
}

impl Default for Catalogue {
    fn default() -> Self {
        Self::new()
    }
}

/// Which radio a path names: the number that stands alone, the last one
/// in the path winning (the file's own name over its folders').
pub fn model_named(path: &str) -> Option<&'static Model> {
    let b = path.as_bytes();
    let mut best: Option<(usize, &'static Model)> = None;
    for m in &MODELS {
        let n = m.number.as_bytes();
        let mut at = 0;
        while let Some(k) = b[at..].windows(n.len()).position(|w| w == n) {
            let start = at + k;
            let end = start + n.len();
            let alone = (start == 0 || !b[start - 1].is_ascii_digit()) && (end == b.len() || !b[end].is_ascii_digit());
            if alone && best.is_none_or(|(p, _)| start > p) {
                best = Some((start, m));
            }
            at = start + 1;
        }
    }
    best.map(|(_, m)| m)
}

fn kind_of(name: &str) -> Option<Kind> {
    let (_, ext) = name.rsplit_once('.')?;
    if ext.eq_ignore_ascii_case("dat") {
        Some(Kind::Update)
    } else if ext.eq_ignore_ascii_case("bin") {
        Some(Kind::Image)
    } else {
        None
    }
}

/// Folders and files a scan never enters or lists.
fn skipped(name: &str) -> bool {
    name.starts_with('.')
        || name.eq_ignore_ascii_case("System Volume Information")
        || name.eq_ignore_ascii_case("$RECYCLE.BIN")
        || name.eq_ignore_ascii_case("RECYCLER")
}

/// Every `.dat` and `.bin` on the stick, in path order.
pub fn scan<D: BlockDevice>(v: &mut Volume<D>) -> Result<Catalogue> {
    let mut cat = Catalogue::new();
    let mut dirs: Vec<(String, usize)> = alloc::vec![(String::new(), 0)];
    while let Some((dir, depth)) = dirs.pop() {
        let entries = match v.read_dir(if dir.is_empty() { "/" } else { &dir }) {
            Ok(e) => e,
            // One unreadable folder costs that folder.
            Err(_) if !dir.is_empty() => continue,
            Err(e) => return Err(e.describe()),
        };
        for e in entries {
            cat.entries += 1;
            if cat.entries > MAX_ENTRIES {
                break;
            }
            if skipped(&e.name) {
                continue;
            }
            let path = if dir.is_empty() { e.name.clone() } else { alloc::format!("{dir}/{}", e.name) };
            if e.dir {
                if depth + 1 < MAX_DEPTH {
                    dirs.push((path, depth + 1));
                }
            } else if let Some(k) = kind_of(&e.name) {
                cat.add(&path, e.size, k);
            }
        }
    }
    cat.items[..cat.n].sort_by(|a, b| a.path().cmp(b.path()));
    Ok(cat)
}

/// A whole file from the stick into `out`: its length.
pub fn read_file<D: BlockDevice>(v: &mut Volume<D>, path: &str, out: &mut [u8]) -> Result<usize> {
    let e = v.stat(path).map_err(fatfs::Error::describe)?;
    if e.dir {
        return Err("a folder, not a file");
    }
    let size = e.size as usize;
    if size > out.len() {
        return Err("the file is larger than the room to read it into");
    }
    let n = v.read_at(path, 0, &mut out[..size]).map_err(fatfs::Error::describe)?;
    if n != size {
        return Err("the file read short");
    }
    Ok(n)
}

/// The card's partition starts here, as a camera or a PC formats one.
pub const CARD_FIRST: u64 = 2048;

/// What [`build_card`] put on the card.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Card {
    pub files: usize,
    pub bytes: u64,
    /// Update files that did not fit.
    pub skipped: usize,
}

/// The release a file name carries: the digits that end its stem
/// (`7300_142.dat` 142, `705E140.dat` 140, `9700E150.dat` 150).
pub fn version(name: &str) -> u32 {
    let stem = name.rsplit_once('.').map_or(name, |(s, _)| s);
    let digits = stem.bytes().rev().take_while(u8::is_ascii_digit).count();
    stem[stem.len() - digits..].parse().unwrap_or(0)
}

/// Newest release first, and within one release by name: so when the
/// card cannot hold them all, the IC-705's European (E) and Japanese (J)
/// files of the same release go in side by side, rather than every J
/// before any E as plain name order would have it (a real stick has 24
/// IC-705 files of 12 MB; the card holds five).
pub fn newest_first(files: &mut [&Item]) {
    files.sort_by(|a, b| version(b.name()).cmp(&version(a.name())).then_with(|| a.name().cmp(b.name())));
}

/// Make the radio's SD card on `card` (module notes) and copy the stick's
/// update files for `m` into its update folder, each read whole into
/// `buf` first, newest first ([`newest_first`]); files that would not
/// fit are skipped and counted.
pub fn build_card<S: BlockDevice, C: BlockDevice>(stick: &mut Volume<S>, cat: &Catalogue, m: &Model, mut card: C, buf: &mut [u8]) -> Result<Card> {
    let total = card.sectors();
    if total < CARD_FIRST + 65_525 + 2048 {
        return Err("the card is too small for FAT32");
    }
    let count = total - CARD_FIRST;
    // The MBR: one partition, type 0x0c (FAT32, LBA), CHS fields
    // saturated as on any large card.
    let mut mbr = [0u8; 512];
    mbr[446..454].copy_from_slice(&[0x00, 0xfe, 0xff, 0xff, 0x0c, 0xfe, 0xff, 0xff]);
    mbr[454..458].copy_from_slice(&(CARD_FIRST as u32).to_le_bytes());
    mbr[458..462].copy_from_slice(&(count as u32).to_le_bytes());
    mbr[510] = 0x55;
    mbr[511] = 0xaa;
    card.write(0, &mbr).map_err(fatfs::Error::describe)?;
    let mut part = Part { dev: card, first: CARD_FIRST, count };
    // Not labelled with the folder's name: the label is an entry in the
    // root too, with the same 11 bytes as the folder's short name, which
    // then got the alias IC-730~1. The radio looks its folder up by the
    // 8.3 name, found none, made an empty one of its own and listed "No
    // File" (the first run on the Pi 4, 24 Nov).
    let o = fatfs::format::Options { spc: 1, fat16: false, label: *b"NO NAME    ", serial: 0x1c0d_2026, hidden: CARD_FIRST as u32 };
    fatfs::format::format(&mut part, &o).map_err(fatfs::Error::describe)?;
    let mut fat = fatfs::fat::Fat::mount(part).map_err(fatfs::Error::describe)?;
    fat.mkdir(m.folder).map_err(fatfs::Error::describe)?;
    let mut report = Card::default();
    let mut files: Vec<&Item> = cat.updates(m).collect();
    newest_first(&mut files);
    for it in files {
        let free = fat.free_bytes().map_err(fatfs::Error::describe)?;
        // Its clusters and a directory entry's worth to spare.
        if it.size + 64 * 1024 > free || it.size as usize > buf.len() {
            report.skipped += 1;
            continue;
        }
        let n = read_file(stick, it.path(), buf)?;
        let dest = alloc::format!("{}/{}", m.folder, it.name());
        fat.write(&dest, &buf[..n]).map_err(fatfs::Error::describe)?;
        report.files += 1;
        report.bytes += n as u64;
    }
    fat.flush().map_err(fatfs::Error::describe)?;
    Ok(report)
}

// ---- Between core 3, which reads the stick, and core 0's picker ----

use core::sync::atomic::{AtomicU32, Ordering};

/// No stick; one being read; its catalogue ready; or one that could not
/// be read (its reason in the log).
pub const NONE: u32 = 0;
pub const READING: u32 = 1;
pub const READY: u32 = 2;
pub const FAILED: u32 = 3;
pub static STATE: AtomicU32 = AtomicU32::new(NONE);
/// Odd while core 3 rewrites [`CATALOGUE`]; a reader that sees it change
/// copies again.
static SEQ: AtomicU32 = AtomicU32::new(0);
static mut CATALOGUE: Catalogue = Catalogue::new();

/// Core 3: the stick's catalogue, or none (`STATE` says which).
// `&raw` on a `static mut` is deliberate: the plain reference clippy
// suggests is what edition 2024's `static_mut_refs` rejects.
#[allow(clippy::deref_addrof)]
pub fn publish(c: Option<&Catalogue>, state: u32) {
    SEQ.fetch_add(1, Ordering::AcqRel);
    unsafe { *(&raw mut CATALOGUE) = c.copied().unwrap_or(Catalogue::new()) };
    SEQ.fetch_add(1, Ordering::AcqRel);
    STATE.store(state, Ordering::Release);
}

/// Any core: a copy of the catalogue as last published.
pub fn catalogue() -> Catalogue {
    loop {
        let a = SEQ.load(Ordering::Acquire);
        if a & 1 == 0 {
            let c = unsafe { core::ptr::read_volatile(&raw const CATALOGUE) };
            if SEQ.load(Ordering::Acquire) == a {
                return c;
            }
        }
        core::hint::spin_loop();
    }
}

#[cfg(test)]
mod tests;
