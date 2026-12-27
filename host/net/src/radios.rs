//! The radios on the Pi's own SD card, for the picker (hv's picker.rs and
//! picked.rs, the Pi 4 with the 7-inch touchscreen): their images, put
//! there over the network, and each one's saved settings (its EEPROM).
//! The logic only, over any `fatfs::BlockDevice`, as cardinstall.rs; the
//! tests run it against a card in memory and genet3.rs gives it EMMC2.
//!
//! **On the card**, in a `radios` folder of the data partition:
//!
//! - `NAME.img`: the radio's whole board image as tools/pack_image.py
//!   builds it (tools/net_radios.py), put there by the control port's
//!   `put` ([`put`]);
//! - `NAME.eep`: its settings as last saved ([`save`]), a short header
//!   and the EEPROM's bytes;
//! - `NAME.flash`: its flash as it last changed ([`save_flash`]): after
//!   the radio's own SD-card updater ran, or a raw image was loaded from
//!   the USB stick (stick.rs). The radio starts on it from then on;
//! - `NAME.flash.prev`: the flash before that one, which the picker's
//!   Undo puts back ([`undo_flash`]). With no `.flash`, the radio runs
//!   the flash in its image.
//!
//! The physical card guard confines these files to the separate data
//! partition. Legacy single-volume cards are readable but refuse writes;
//! migrate with tools/card_flash.py offline. Streaming puts reserve clusters
//! only in RAM until validation, suppress dirty/clean marks, and publish
//! metadata within the data partition undo transaction.
//!
//! **Starting a radio** ([`stage`]): its image into RAM, its trailing
//! `STOP` record taken off, then the picker's records: `EEPR` with its
//! saved settings when there is a sound save (a later record wins, so it
//! overrides the image's own EEPROM), `FLSA` when it has a saved flash
//! (decoded into [`FLASH_STAGING`], which the reset keeps, and copied
//! over the image's flash by hv at start), `PICK` with its name (so the
//! radio knows where its saves go, and that it may save at all), and
//! `STOP`.
//! zboot then boots it from RAM through its mailbox, exactly as a network
//! `boot` does.
// `&raw` on a `static mut` is deliberate: the plain reference clippy
// suggests is what edition 2024's `static_mut_refs` rejects.
#![allow(clippy::deref_addrof)]

use alloc::string::String;
use alloc::vec::Vec;
use cardstore::handoff::{put_record, record_len};
use fatfs::fat::Fat;
use fatfs::{BlockDevice, Part};

pub type Result<T> = core::result::Result<T, &'static str>;

// ---- Between the picker on core 0 and the card on core 3 ----
//
// Every card operation is core 3's (genet3.rs owns EMMC2), so core 0's
// picker and a running radio ask for what they need through these, and
// core 3 does it in its loop.

use core::sync::atomic::{AtomicBool, AtomicU32, AtomicUsize, Ordering};

/// Which of input::tiles::RADIOS have images on the card, one bit each,
/// with [`LISTED`] once core 3 has looked (and [`UNREADABLE`] if it
/// could not).
pub static ON_CARD: AtomicU32 = AtomicU32::new(0);
pub const LISTED: u32 = 1 << 31;
pub const UNREADABLE: u32 = 1 << 30;
/// The picker asks for ON_CARD to be filled in.
pub static LIST_WANTED: AtomicBool = AtomicBool::new(false);
/// Start input::tiles::RADIOS[n - 1]; 0 for nothing. Core 3 takes it,
/// and either resets into the radio or says why not ([`failure`]).
pub static LAUNCH: AtomicU32 = AtomicU32::new(0);
/// Reset into the card's program (the picker), as soon as core 3 next
/// comes round: a radio going back, its settings already saved.
pub static RESET: AtomicBool = AtomicBool::new(false);
static FAILED: AtomicUsize = AtomicUsize::new(0);
static FAILED_LEN: AtomicUsize = AtomicUsize::new(0);
static FAILURES: AtomicU32 = AtomicU32::new(0);

/// Core 3: why the last launch did not happen.
pub fn set_failure(why: &'static str) {
    FAILED.store(why.as_ptr() as usize, Ordering::Relaxed);
    FAILED_LEN.store(why.len(), Ordering::Relaxed);
    FAILURES.fetch_add(1, Ordering::Release);
}

/// Core 0: how many launches have failed, and why the last one did.
pub fn failure() -> (u32, &'static str) {
    let n = FAILURES.load(Ordering::Acquire);
    if n == 0 {
        return (0, "");
    }
    let (p, l) = (FAILED.load(Ordering::Relaxed), FAILED_LEN.load(Ordering::Relaxed));
    // Only ever a &'static str's parts, stored by set_failure.
    (n, unsafe { core::str::from_utf8_unchecked(core::slice::from_raw_parts(p as *const u8, l)) })
}

/// The picker's firmware page (hv's picker.rs, input::fwpage), per radio
/// of input::tiles::RADIOS: the headers of its saved flash and the one
/// Undo would put back. Core 3 fills it when asked ([`FLASH_INFO_WANTED`])
/// and after every load or undo.
#[derive(Clone, Copy, Debug)]
pub struct FlashSlots {
    pub listed: bool,
    pub cur: [Option<FlashInfo>; 4],
    pub prev: [Option<FlashInfo>; 4],
}

pub static FLASH_INFO_WANTED: AtomicBool = AtomicBool::new(false);
static FLASH_SEQ: AtomicU32 = AtomicU32::new(0);
static mut FLASH_SLOTS: FlashSlots = FlashSlots { listed: false, cur: [None; 4], prev: [None; 4] };

/// Core 3: the flash files as they are now.
pub fn publish_flash(f: &FlashSlots) {
    FLASH_SEQ.fetch_add(1, Ordering::AcqRel);
    unsafe { *(&raw mut FLASH_SLOTS) = *f };
    FLASH_SEQ.fetch_add(1, Ordering::AcqRel);
}

/// Any core: a copy of what core 3 last published.
pub fn flash_slots() -> FlashSlots {
    loop {
        let a = FLASH_SEQ.load(Ordering::Acquire);
        if a & 1 == 0 {
            let f = unsafe { core::ptr::read_volatile(&raw const FLASH_SLOTS) };
            if FLASH_SEQ.load(Ordering::Acquire) == a {
                return f;
            }
        }
        core::hint::spin_loop();
    }
}

/// A firmware job from the picker: `JOB_UNDO << 24 | radio`, or
/// `JOB_LOAD << 24 | radio << 16 | item` (the stick catalogue's index,
/// stick.rs). Undo is the card's (genet3.rs), a load the stick's
/// (usb3.rs); each takes only its own.
pub static FLASH_JOB: AtomicU32 = AtomicU32::new(0);
pub const JOB_UNDO: u32 = 1;
pub const JOB_LOAD: u32 = 2;
static JOBS_DONE: AtomicU32 = AtomicU32::new(0);
static mut JOB_TEXT: [u8; 96] = [0; 96];
static mut JOB_LEN: usize = 0;

pub fn undo_job(radio: usize) -> u32 {
    JOB_UNDO << 24 | radio as u32
}

pub fn load_job(radio: usize, item: usize) -> u32 {
    JOB_LOAD << 24 | (radio as u32) << 16 | item as u32
}

/// Take the job if it is of `kind`: (radio, item).
pub fn take_job(kind: u32) -> Option<(usize, usize)> {
    let j = FLASH_JOB.load(Ordering::Acquire);
    if j >> 24 != kind || FLASH_JOB.compare_exchange(j, 0, Ordering::AcqRel, Ordering::Relaxed).is_err() {
        return None;
    }
    Some((((j >> 16) & 0xff) as usize, (j & 0xffff) as usize))
}

/// Core 3: how the job went, in a line for the page's footer.
pub fn job_done(args: core::fmt::Arguments) {
    struct W(usize);
    impl core::fmt::Write for W {
        fn write_str(&mut self, s: &str) -> core::fmt::Result {
            let t = unsafe { &mut *(&raw mut JOB_TEXT) };
            let k = s.len().min(t.len() - self.0);
            t[self.0..self.0 + k].copy_from_slice(&s.as_bytes()[..k]);
            self.0 += k;
            Ok(())
        }
    }
    let mut w = W(0);
    let _ = core::fmt::write(&mut w, args);
    unsafe { JOB_LEN = w.0 };
    JOBS_DONE.fetch_add(1, Ordering::Release);
}

/// Core 0: jobs finished, and the last one's line.
pub fn job_result(out: &mut [u8; 96]) -> (u32, usize) {
    let n = JOBS_DONE.load(Ordering::Acquire);
    let len = unsafe { JOB_LEN };
    out.copy_from_slice(unsafe { &*(&raw const JOB_TEXT) });
    (n, len)
}

pub const DIR: &str = "radios";
/// The largest image `put` takes: zboot copies a RAM boot to 0x80000 and
/// hv's .bss starts at 48 MiB; the picker's records need room after it.
pub const IMAGE_MAX: usize = cardstore::image::IMAGE_MAX - (1 << 20);
/// The largest EEPROM save (the IC-9700's and IC-705's run-length form,
/// cardstore's SAVE_MAX).
pub const SAVE_MAX: usize = cardstore::store::SAVE_MAX;
const SAVE_MAGIC: &[u8; 8] = b"IHVEEP01";
const SAVE_HEADER: usize = 16;

/// A radio's card name: 1 to 16 of a-z and 0-9 (`ic7300`).
pub fn valid_name(n: &str) -> bool {
    (1..=16).contains(&n.len()) && n.bytes().all(|b| b.is_ascii_lowercase() || b.is_ascii_digit())
}

/// What the saves of a radio are called on the card: its name, or, in an
/// image built with ICOM_HV_SAVE_PREFIX (a test build), that and its name
/// (`testic7300`), so a test never touches a radio's real settings or
/// firmware. The image (`NAME.img`) is always the radio's own.
pub fn save_name(name: &str) -> String {
    alloc::format!("{}{name}", option_env!("ICOM_HV_SAVE_PREFIX").unwrap_or(""))
}

pub fn flash_path(name: &str) -> String {
    alloc::format!("{DIR}/{name}.flash")
}

pub fn prev_path(name: &str) -> String {
    alloc::format!("{DIR}/{name}.flash.prev")
}

fn new_path(name: &str) -> String {
    alloc::format!("{DIR}/{name}.flash.new")
}

pub fn image_path(name: &str) -> String {
    let release=crate::update_identity::release();
    #[cfg(feature="self-update")] if release != 0 { return crate::update::image_path(release,name); }
    let _=release;
    alloc::format!("{DIR}/{name}.img")
}

pub fn save_path(name: &str) -> String {
    alloc::format!("{DIR}/{name}.eep")
}

/// What a `put` or `card rm` path names: `radios/NAME.img`, or for
/// removing, `radios/NAME.eep`, `.flash` and `.flash.prev` too. Anything
/// else is refused, so these verbs can never reach config.txt, zboot or
/// the program.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum File<'a> {
    Image(&'a str),
    Save(&'a str),
    Flash(&'a str),
    FlashPrev(&'a str),
    /// The folder itself, for `card rm` once it is empty: so a card the
    /// picker was tried on can be put back exactly as it was.
    Folder,
}

pub fn parse_path(path: &str) -> Result<File<'_>> {
    if path == DIR {
        return Ok(File::Folder);
    }
    let rest = path.strip_prefix(DIR).and_then(|r| r.strip_prefix('/')).ok_or("only radios/NAME.img or radios/NAME.eep")?;
    if let Some(name) = rest.strip_suffix(".flash.prev") {
        return if valid_name(name) { Ok(File::FlashPrev(name)) } else { Err("a radio's name is 1 to 16 of a-z and 0-9") };
    }
    let (name, ext) = rest.rsplit_once('.').ok_or("only radios/NAME.img or radios/NAME.eep")?;
    if !valid_name(name) {
        return Err("a radio's name is 1 to 16 of a-z and 0-9");
    }
    match ext {
        "img" => Ok(File::Image(name)),
        "eep" => Ok(File::Save(name)),
        "flash" => Ok(File::Flash(name)),
        _ => Err("only radios/NAME.img or radios/NAME.eep"),
    }
}

fn io<T>(r: fatfs::Result<T>) -> Result<T> {
    r.map_err(fatfs::Error::describe)
}

fn mount<D: BlockDevice>(dev: D) -> Result<Fat<Part<D>>> {
    match io(fatfs::Volume::open_data(dev))? {
        fatfs::Volume::Fat(mut f) => { f.preserve_boot_state(); recover_reset(&mut f)?; Ok(f) },
        _ => Err("boot partition is not FAT"),
    }
}

fn ensure_dir<D: BlockDevice>(fat: &mut Fat<Part<D>>) -> Result<()> {
    match fat.stat(DIR) {
        Ok(e) if e.dir => Ok(()),
        Ok(_) => Err("radios on the card is a file, not a folder"),
        Err(fatfs::Error::NotFound) => io(fat.mkdir(DIR)),
        Err(e) => Err(e.describe()),
    }
}

/// Shared by picker and every picked radio; whole-file replacement with
/// FAT's verified copy-on-write publication, just as the EEPROM saves.
#[cfg(any(test, feature = "wifi"))]
pub fn wifi_load<D: BlockDevice>(dev: D) -> Result<Option<crate::wifi_config::Config>> {
    use crate::wifi_config::{Config, PATH, MAX_BYTES};
    let mut fat = mount(dev)?;
    let e = match fat.stat(PATH) {
        Err(fatfs::Error::NotFound) => return Ok(None),
        r => io(r)?,
    };
    if e.dir || e.size as usize > MAX_BYTES { return Err("wifi: invalid network list size"); }
    let mut b = alloc::vec![0; e.size as usize];
    if io(fat.read_at(PATH, 0, &mut b))? != b.len() { return Err("wifi: short network list read"); }
    Config::decode(&b).map(Some)
}

#[cfg(any(test, feature = "wifi"))]
pub fn wifi_save<D: BlockDevice>(dev: D, config: &crate::wifi_config::Config) -> Result<()> {
    let b = config.encode();
    crate::wifi_config::Config::decode(&b)?;
    let mut fat = mount(dev)?;
    ensure_dir(&mut fat)?;
    io(fat.write_verified_if_changed(crate::wifi_config::PATH, &b))
}

/// Write `radios/NAME.img` (the control port's `put`), refusing up front
/// what would not fit rather than letting the allocator find out.
pub fn put<D: BlockDevice>(dev: D, name: &str, image: &[u8]) -> Result<()> {
    #[cfg(feature="self-update")] if crate::update_identity::release()!=0 { return Err("signed radio banks are immutable; install a release"); }
    if !valid_name(name) {
        return Err("a radio's name is 1 to 16 of a-z and 0-9");
    }
    if image.is_empty() || image.len() > IMAGE_MAX {
        return Err("image is empty or leaves no room below .bss for picker records");
    }
    cardstore::image::validate(image, cardstore::image::FLASH)?;
    let mut fat = mount(dev)?;
    // write_verified needs the new copy's room before it frees the old.
    if io(fat.free_bytes())? < image.len() as u64 {
        return Err("no space left on the card for the image");
    }
    ensure_dir(&mut fat)?;
    io(fat.write_verified(&image_path(name), image))?;
    io(fatfs::check::seal_image(&mut fat,&image_path(name)))?;
    crate::cardcheck::clear_radio(name);Ok(())
}

/// Stream an image to unpublished clusters. The source must validate the
/// complete image on its final (empty) call; no directory is switched before it.
pub fn put_stream<D: BlockDevice>(dev: D, name: &str, len: usize,
    source: impl FnMut(usize, &mut [u8]) -> fatfs::Result<()>) -> Result<()> {
    #[cfg(feature="self-update")] if crate::update_identity::release()!=0 { return Err("signed radio banks are immutable; install a release"); }
    if !valid_name(name) || len == 0 || len > IMAGE_MAX { return Err("invalid radio image size or name"); }
    let mut fat = mount(dev)?;
    if io(fat.free_bytes())? < len as u64 { return Err("no space left on the card for the image"); }
    ensure_dir(&mut fat)?;
    io(fat.write_stream_verified(&image_path(name), len, source))?;
    io(fatfs::check::seal_image(&mut fat,&image_path(name)))?;
    crate::cardcheck::clear_radio(name);Ok(())
}

/// Remove a radio's image or its saved settings (`card rm`).
pub fn remove<D: BlockDevice>(dev: D, f: File) -> Result<()> {
    #[cfg(feature="self-update")] if matches!(f,File::Image(_)) && crate::update_identity::release()!=0 { return Err("signed radio banks are immutable"); }
    let mut fat = mount(dev)?;
    let path = match f {
        File::Image(n) => image_path(n),
        File::Save(n) => save_path(n),
        File::Flash(n) => flash_path(n),
        File::FlashPrev(n) => prev_path(n),
        File::Folder => String::from(DIR),
    };
    io(fat.remove(&path))?;
    if let File::Image(name)=f {match fat.remove(&alloc::format!("{path}.crc")){Ok(())|Err(fatfs::Error::NotFound)=>{},Err(e)=>return Err(e.describe()),}crate::cardcheck::clear_radio(name);}
    Ok(())
}

/// The radios whose images are on the card, with their sizes.
// `mut` is for the self-update bank check; without that feature nothing writes.
#[cfg_attr(not(feature = "self-update"), allow(unused_mut))]
pub fn list<D: BlockDevice>(mut dev: D) -> Result<Vec<(String, u64)>> {
    #[cfg(feature="self-update")] if crate::update_identity::release()!=0 {
        let m=crate::update::validate_bank(&mut dev,crate::update_identity::RELEASE,crate::update_identity::GENERATION,&crate::update_identity::KEY);
        crate::update::client::BANK_OK.store(m.is_ok(),Ordering::Release);
        return m.map(|m|m.entries[1..].iter().map(|e|(String::from(crate::update::NAMES[e.id]),e.len as u64)).collect());
    }
    let mut fat = mount(dev)?;
    let entries = match fat.read_dir(DIR) {
        Ok(e) => e,
        Err(fatfs::Error::NotFound) => return Ok(Vec::new()),
        Err(e) => return Err(e.describe()),
    };
    Ok(entries
        .into_iter()
        .filter(|e| !e.dir)
        .filter_map(|e| {
            let n = e.name.to_ascii_lowercase();
            let name = n.strip_suffix(".img")?;
            valid_name(name).then(|| (String::from(name), e.size))
        })
        .collect())
}

/// A save file's bytes: magic, length, CRC-32, the EEPROM.
pub fn encode_save(eeprom: &[u8]) -> Vec<u8> {
    let mut b = Vec::with_capacity(SAVE_HEADER + eeprom.len());
    b.extend_from_slice(SAVE_MAGIC);
    b.extend_from_slice(&(eeprom.len() as u32).to_le_bytes());
    b.extend_from_slice(&hv_core::crc32::update(0, eeprom).to_le_bytes());
    b.extend_from_slice(eeprom);
    b
}

/// The EEPROM in a save file, if it is whole and sound.
pub fn decode_save(b: &[u8]) -> Option<&[u8]> {
    if b.len() < SAVE_HEADER || &b[..8] != SAVE_MAGIC {
        return None;
    }
    let len = u32::from_le_bytes(b[8..12].try_into().ok()?) as usize;
    let crc = u32::from_le_bytes(b[12..16].try_into().ok()?);
    let data = b.get(SAVE_HEADER..SAVE_HEADER + len)?;
    (b.len() == SAVE_HEADER + len && len <= SAVE_MAX && hv_core::crc32::update(0, data) == crc).then_some(data)
}

/// Save a radio's EEPROM: the whole file replaced, copy-on-write.
pub fn save<D: BlockDevice>(dev: D, name: &str, eeprom: &[u8]) -> Result<()> {
    if !valid_name(name) || eeprom.is_empty() || eeprom.len() > SAVE_MAX {
        return Err("not a radio's EEPROM");
    }
    let mut fat = mount(dev)?;
    ensure_dir(&mut fat)?;
    io(fat.write_verified_if_changed(&save_path(name), &encode_save(eeprom)))
}

/// Host settings live beside the guest EEPROM, one file per radio. Failed
/// writes leave the running policy untouched; write_verified is copy-on-write.
pub fn load_layout<D: BlockDevice>(dev: D, name: &str) -> Result<crate::roles::Layout> {
    if !valid_name(name) { return Err("invalid radio name"); }
    let mut fat = mount(dev)?;
    let path = alloc::format!("radios/{name}.net");
    match fat.stat(&path) {
        Ok(e) => {
            if e.size > 8 { return Err("invalid saved network layout"); }
            let mut b = [0; 8];
            let n = io(fat.read_at(&path, 0, &mut b))?;
            crate::roles::Layout::decode(&b[..n])
        },
        Err(fatfs::Error::NotFound) => Ok(crate::roles::Layout::Split),
        Err(e) => Err(e.describe()),
    }
}
pub fn save_layout<D: BlockDevice>(dev: D, name: &str, layout: crate::roles::Layout) -> Result<()> {
    if !valid_name(name) { return Err("invalid radio name"); }
    let mut fat = mount(dev)?;
    ensure_dir(&mut fat)?;
    io(fat.write_verified_if_changed(&alloc::format!("radios/{name}.net"), layout.encode()))
}

/// The host's login, independent of a radio image/EEPROM. The same
/// verified copy-on-write replacement as radio saves, with no read-back
/// command on the control port and no password in diagnostics.
pub fn save_rsba1<D: BlockDevice>(dev: D, user: &str, password: &str) -> Result<rsba1::Config> {
    let config = rsba1::Config::new(user, password, 0x4948_c351).ok_or("login must be 1 to 16 printable ASCII bytes")?;
    let mut fat = mount(dev)?;
    ensure_dir(&mut fat)?;
    io(fat.write_verified_if_changed("radios/rsba1.login", &encode_save(&config.record())))?;
    Ok(config)
}
pub fn load_rsba1<D: BlockDevice>(dev: D) -> Result<Option<rsba1::Config>> {
    let mut fat = mount(dev)?;
    let e = match fat.stat("radios/rsba1.login") {
        Ok(e) => e,
        Err(fatfs::Error::NotFound) => return Ok(None),
        Err(e) => return Err(e.describe()),
    };
    if e.size != 56 { return Err("invalid saved login"); }
    let mut b = [0;56];
    if io(fat.read_at("radios/rsba1.login",0,&mut b))? != b.len() { return Err("short saved login"); }
    let config = decode_save(&b).and_then(|b| rsba1::Config::from_record(b,0x4948_c351)).ok_or("invalid saved login")?;
    Ok(Some(config))
}

// ---- The radio's flash ----

/// A saved flash: a header, then each 64 KiB block of the flash that is
/// not all erased (0xFF), in order. Most of a part is erased - the
/// IC-7300's 8 MiB holds 2.4 MB, and the IC-9700's marker sector sits at
/// its very end, so trimming the tail would save nothing - and the card
/// writes at about 0.6 MB/s with its read-back, so leaving them out is
/// most of a save's time. No compression: hv has an inflater but no
/// deflater, and the bitmap is all the gain worth its code.
///
/// | at | bytes | what |
/// |---|---|---|
/// | 0 | 8 | `IHVFLS01` |
/// | 8 | 4 | the flash's size |
/// | 12 | 4 | CRC-32 of the whole flash, erased blocks included |
/// | 16 | 8 | Unix time of the save (0 if unknown) |
/// | 24 | 32 | one bit a 64 KiB block: set when it follows |
/// | 56 | 1 + 71 | where it came from: length, then text |
/// | 128 | | the blocks |
const FLASH_MAGIC: &[u8; 8] = b"IHVFLS01";
const FLASH_HEADER: usize = 128;
const FLASH_BLOCK: usize = 64 << 10;
/// The largest part (the IC-9700's and IC-705's 16 MiB).
pub const FLASH_MAX: usize = 16 << 20;
const SOURCE_MAX: usize = 71;

/// What a saved flash says about itself.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FlashInfo {
    pub size: usize,
    pub crc: u32,
    pub unix: i64,
    source: [u8; SOURCE_MAX],
    source_len: u8,
}

impl FlashInfo {
    pub fn source(&self) -> &str {
        core::str::from_utf8(&self.source[..self.source_len as usize]).unwrap_or("?")
    }
}

/// A flash's file bytes (the format above).
pub fn encode_flash(flash: &[u8], source: &str, unix: i64) -> Vec<u8> {
    let blocks = flash.len().div_ceil(FLASH_BLOCK);
    let mut map = [0u8; 32];
    let mut b = Vec::with_capacity(FLASH_HEADER + flash.len());
    b.extend_from_slice(FLASH_MAGIC);
    b.extend_from_slice(&(flash.len() as u32).to_le_bytes());
    b.extend_from_slice(&hv_core::crc32::update(0, flash).to_le_bytes());
    b.extend_from_slice(&unix.to_le_bytes());
    for k in 0..blocks.min(256) {
        let blk = &flash[k * FLASH_BLOCK..((k + 1) * FLASH_BLOCK).min(flash.len())];
        if blk.iter().any(|&x| x != 0xff) {
            map[k / 8] |= 1 << (k % 8);
        }
    }
    b.extend_from_slice(&map);
    let src = &source.as_bytes()[..source.len().min(SOURCE_MAX)];
    b.push(src.len() as u8);
    b.extend_from_slice(src);
    b.resize(FLASH_HEADER, 0);
    for k in 0..blocks.min(256) {
        if map[k / 8] & (1 << (k % 8)) != 0 {
            b.extend_from_slice(&flash[k * FLASH_BLOCK..((k + 1) * FLASH_BLOCK).min(flash.len())]);
        }
    }
    b
}

/// A saved flash's header, if it is one.
pub fn flash_info(b: &[u8]) -> Option<FlashInfo> {
    if b.len() < FLASH_HEADER || &b[..8] != FLASH_MAGIC {
        return None;
    }
    let size = u32::from_le_bytes(b[8..12].try_into().ok()?) as usize;
    if size == 0 || size > FLASH_MAX || !size.is_multiple_of(FLASH_BLOCK) {
        return None;
    }
    let n = (b[56] as usize).min(SOURCE_MAX);
    let mut source = [0u8; SOURCE_MAX];
    source[..n].copy_from_slice(&b[57..57 + n]);
    Some(FlashInfo {
        size,
        crc: u32::from_le_bytes(b[12..16].try_into().ok()?),
        unix: i64::from_le_bytes(b[16..24].try_into().ok()?),
        source,
        source_len: n as u8,
    })
}

/// The flash a file holds, into `out` (its size or more): erased blocks
/// filled with 0xFF, and the whole checked against the CRC it was saved
/// with. None if it is not whole and sound.
pub fn decode_flash(b: &[u8], out: &mut [u8]) -> Option<FlashInfo> {
    let info = flash_info(b)?;
    if out.len() < info.size {
        return None;
    }
    let map = &b[24..56];
    let mut at = FLASH_HEADER;
    for k in 0..info.size / FLASH_BLOCK {
        let dst = &mut out[k * FLASH_BLOCK..(k + 1) * FLASH_BLOCK];
        if map[k / 8] & (1 << (k % 8)) != 0 {
            dst.copy_from_slice(b.get(at..at + FLASH_BLOCK)?);
            at += FLASH_BLOCK;
        } else {
            dst.fill(0xff);
        }
    }
    (at == b.len() && hv_core::crc32::update(0, &out[..info.size]) == info.crc).then_some(info)
}

/// Save the previous flash by verified copy, then replace the current flash
/// with one directory-entry switch. Never rename a live chain: FAT renames
/// can leave aliases after a cut, making a later deletion free live clusters.
/// Legacy `.new` files remain readable for cards interrupted by older builds.
pub fn save_flash<D: BlockDevice>(dev: D, name: &str, flash: &[u8], source: &str, unix: i64) -> Result<()> {
    if !valid_name(name) || flash.is_empty() || flash.len() > FLASH_MAX || !flash.len().is_multiple_of(FLASH_BLOCK) {
        return Err("not a radio's flash");
    }
    let mut fat = mount(dev)?;
    ensure_dir(&mut fat)?;
    let (cur, prev) = (flash_path(name), prev_path(name));
    let bytes = encode_flash(flash, source, unix);
    // Also recover the old writer's interrupted rename, before changing it.
    let legacy = new_path(name);
    let old_path = match fat.stat(&cur) {
        Ok(_) => cur.as_str(),
        Err(fatfs::Error::NotFound) => legacy.as_str(),
        Err(e) => return Err(e.describe()),
    };
    match fat.stat(old_path) {
        Ok(e) => {
            if e.dir || e.size > (FLASH_MAX + FLASH_HEADER) as u64 { return Err("invalid saved flash size"); }
            let mut old = alloc::vec![0; e.size as usize];
            if io(fat.read_at(old_path, 0, &mut old))? != old.len() { return Err("short saved flash"); }
            // A retry after publication must not replace Undo with the new flash.
            if old == bytes { return Ok(()); }
            io(fat.write_verified_if_changed(&prev, &old))?;
        }
        Err(fatfs::Error::NotFound) => {}
        Err(e) => return Err(e.describe()),
    }
    io(fat.write_verified(&cur, &bytes))
}

/// What Undo did.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Undone {
    /// `.flash.prev` is the flash again.
    Previous,
    /// There was no earlier save: the image's own flash again.
    ImageFlash,
}

/// The picker's Undo: the flash before the last change put back.
pub fn undo_flash<D: BlockDevice>(dev: D, name: &str) -> Result<Undone> {
    if !valid_name(name) {
        return Err("not a radio's name");
    }
    let mut fat = mount(dev)?;
    let (cur, prev) = (flash_path(name), prev_path(name));
    let has_cur = match fat.stat(&cur) {
        Ok(_) => true,
        Err(fatfs::Error::NotFound) => false,
        Err(e) => return Err(e.describe()),
    };
    match fat.stat(&prev) {
        Ok(e) => {
            if e.dir || e.size > (FLASH_MAX + FLASH_HEADER) as u64 { return Err("invalid saved flash size"); }
            let mut old = alloc::vec![0; e.size as usize];
            if io(fat.read_at(&prev, 0, &mut old))? != old.len() { return Err("short previous flash"); }
            io(fat.write_verified_if_changed(&cur, &old))?;
            io(fat.remove(&prev))?;
            Ok(Undone::Previous)
        }
        Err(fatfs::Error::NotFound) if has_cur => {
            // Retire an independent legacy staging file before removing the
            // current flash, so a cut cannot resurrect it as the fallback.
            match fat.remove(&new_path(name)) {
                Ok(()) | Err(fatfs::Error::NotFound) => {},
                Err(e) => return Err(e.describe()),
            }
            io(fat.remove(&cur))?;
            Ok(Undone::ImageFlash)
        }
        Err(fatfs::Error::NotFound) => Err("nothing to undo: the radio runs its image's own flash"),
        Err(e) => Err(e.describe()),
    }
}

/// A radio's saved flashes, for the picker: the current one's header and
/// the previous one's, if there are files.
pub fn flash_state<D: BlockDevice>(dev: D, name: &str) -> Result<(Option<FlashInfo>, Option<FlashInfo>)> {
    let mut fat = mount(dev)?;
    let mut head = |p: &str| -> Option<FlashInfo> {
        let mut b = [0u8; FLASH_HEADER];
        match fat.read_at(p, 0, &mut b) {
            Ok(FLASH_HEADER) => flash_info(&b),
            _ => None,
        }
    };
    let cur = head(&flash_path(name)).or_else(|| head(&new_path(name)));
    let prev = head(&prev_path(name));
    Ok((cur, prev))
}

/// What [`stage`] put in RAM.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Staged {
    pub len: usize,
    pub image_len: usize,
    /// The saved EEPROM's length, if one was sound and went in.
    pub eeprom: Option<usize>,
    /// A save file was there but was not sound (and was left out).
    pub bad_save: bool,
    /// The saved flash that went in (into `flash_out`), if one did.
    pub flash: Option<FlashInfo>,
    /// A flash file was there but was not sound: the image's flash runs.
    pub bad_flash: bool,
}

/// The radio's image and the picker's records into `out`, ready for
/// zboot's mailbox (module notes); its saved flash, if it has one, into
/// `flash_out`, which hv finds at `flash_pa` (the `FLSA` record).
#[cfg_attr(not(feature = "self-update"), allow(unused_mut))]
pub fn stage<D: BlockDevice>(mut dev: D, name: &str, out: &mut [u8], flash_out: &mut [u8], flash_pa: usize) -> Result<Staged> {
    if !valid_name(name) {
        return Err("not a radio's name");
    }
    #[cfg(feature="self-update")] let signed = if crate::update_identity::RELEASE!=0 { Some(crate::update::load(&mut dev,crate::update_identity::RELEASE,&crate::update_identity::KEY)?) } else {None};
    let mut fat = mount(dev)?;
    // A test build's own image of the radio, if it put one there (under
    // its save name, `testic7300.img`); otherwise the radio's.
    let own = image_path(&save_name(name));
    let path = if own != image_path(name) && fat.stat(&own).is_ok() { own } else { image_path(name) };
    let e = match fat.stat(&path) {
        Ok(e) => e,
        Err(fatfs::Error::NotFound) => return Err("the radio's image is not on the card"),
        Err(e) => return Err(e.describe()),
    };
    match fat.stat(&alloc::format!("{path}.crc")){
        Ok(_)=>{if !io(fatfs::check::verify_image(&mut fat,&path))?{return Err("radio image CRC bad; re-upload this radio");}},
        Err(fatfs::Error::NotFound)=>{},Err(e)=>return Err(e.describe()),
    }
    let size = e.size as usize;
    let room = record_len(SAVE_MAX) + record_len(12) + record_len(16) + record_len(0) + 16;
    if size == 0 || size + room > out.len() || size > IMAGE_MAX {
        return Err("the radio's image is too large to start");
    }
    if io(fat.read_at(&path, 0, &mut out[..size]))? != size {
        return Err("the radio's image read short");
    }
    cardstore::image::validate(&out[..size], cardstore::image::FLASH)?;
    #[cfg(feature="self-update")] if let Some(m)=signed {
        let e=m.entries.iter().find(|e|crate::update::NAMES[e.id]==name).ok_or("radio absent from signed release")?;
        crate::update::verify_image(&m,e,&out[..size])?;
    }
    let mut n = size;
    // An image that ends its records with STOP has it taken off, so the
    // picker's records are read too (as board 1's picker does).
    let stop = |b: &[u8]| b.len() >= 16 && b[b.len() - 16..b.len() - 12] == *b"IHVX" && b[b.len() - 4..] == *b"STOP";
    if stop(&out[..n]) {
        n -= 16;
    }
    while !n.is_multiple_of(16) {
        out[n] = 0;
        n += 1;
    }
    let mut staged = Staged { len: 0, image_len: size, eeprom: None, bad_save: false, flash: None, bad_flash: false };
    // The saves are under the save name (the radio's, or a test build's).
    let saves = save_name(name);
    let name = saves.as_str();
    let save = match fat.stat(&save_path(name)) {
        Ok(e) if !e.dir && e.size as usize <= SAVE_HEADER + SAVE_MAX => {
            let mut b = alloc::vec![0u8; e.size as usize];
            match fat.read_at(&save_path(name), 0, &mut b) {
                Ok(k) if k == b.len() => Some(b),
                _ => {
                    staged.bad_save = true;
                    None
                }
            }
        }
        Ok(_) => {
            staged.bad_save = true;
            None
        }
        // No save yet: the image's own EEPROM.
        Err(_) => None,
    };
    if let Some(b) = save.as_deref() {
        match decode_save(b) {
            Some(data) => {
                n += put_record(&mut out[n..], b"EEPR", data);
                staged.eeprom = Some(data.len());
            }
            None => staged.bad_save = true,
        }
    }
    // The saved flash: `.flash`, or a whole `.new` left by a cut between
    // save_flash's renames.
    for p in [flash_path(name), new_path(name)] {
        let Ok(e) = fat.stat(&p) else { continue };
        let len = e.size as usize;
        if e.dir || len > FLASH_HEADER + FLASH_MAX {
            staged.bad_flash = true;
            break;
        }
        let mut b = alloc::vec![0u8; len];
        let info = match fat.read_at(&p, 0, &mut b) {
            Ok(k) if k == len => decode_flash(&b, flash_out),
            _ => None,
        };
        match info {
            Some(i) => {
                let mut r = [0u8; 12];
                r[..4].copy_from_slice(&(flash_pa as u32).to_le_bytes());
                r[4..8].copy_from_slice(&(i.size as u32).to_le_bytes());
                r[8..12].copy_from_slice(&i.crc.to_le_bytes());
                n += put_record(&mut out[n..], b"FLSA", &r);
                staged.flash = Some(i);
            }
            None => staged.bad_flash = true,
        }
        break;
    }
    n += put_record(&mut out[n..], b"PICK", name.as_bytes());
    n += put_record(&mut out[n..], b"STOP", &[]);
    cardstore::image::set_len(&mut out[..n]);
    staged.len = n;
    Ok(staged)
}

#[cfg(test)]
mod tests;

/// Host settings use the same verified replacement as radio saves.
pub fn host_load<D:BlockDevice>(dev:D)->Result<Option<cardstore::settings::Settings>> {
    use cardstore::settings::{Settings,PATH,BYTES};
    let mut fat=mount(dev)?;let e=match fat.stat(PATH){Err(fatfs::Error::NotFound)=>return Ok(None),r=>io(r)?};
    if e.dir||e.size as usize!=BYTES{return Err("invalid host settings size");}
    let mut b=[0;BYTES];if io(fat.read_at(PATH,0,&mut b))?!=BYTES{return Err("short host settings read");}
    let r=Settings::decode(&b);b.fill(0);r.map(Some)
}
pub(crate) fn host_save<D:BlockDevice>(dev:D,s:&cardstore::settings::Settings)->Result<()> {
    let mut b=s.encode()?;let mut fat=mount(dev)?;ensure_dir(&mut fat)?;let r=io(fat.write_verified_if_changed(cardstore::settings::PATH,&b));b.fill(0);r
}
const RESET_PENDING: &str = "radios/reset.pending";
const RESET_RECORD: &[u8] = b"IHV host reset v1\n";

/// Complete an interrupted reset before any settings/credentials can be read.
/// Every radios mount participates, so an I/O failure keeps all readers closed.
fn recover_reset<D: BlockDevice>(fat: &mut Fat<Part<D>>) -> Result<()> {
    let e = match fat.stat(RESET_PENDING) {
        Ok(e) => e,
        Err(fatfs::Error::NotFound) => return Ok(()),
        Err(e) => return Err(e.describe()),
    };
    let mut record = [0; RESET_RECORD.len()];
    if e.dir || e.size != record.len() as u64 || io(fat.read_at(RESET_PENDING, 0, &mut record))? != record.len() || record != RESET_RECORD {
        return Err("invalid pending host reset");
    }
    for path in cardstore::settings::RESET_FILES {
        match fat.remove(path) {
            Ok(()) | Err(fatfs::Error::NotFound) => {},
            Err(e) => return Err(e.describe()),
        }
    }
    io(fat.remove(RESET_PENDING))
}
pub fn reset_host<D: BlockDevice>(dev: D) -> Result<()> {
    let mut fat = mount(dev)?;
    ensure_dir(&mut fat)?;
    io(fat.write_verified(RESET_PENDING, RESET_RECORD))?;
    recover_reset(&mut fat)
}

// A small fixed file, independent of firmware/settings. Whole-file COW on FAT
// complements the two-copy sector format used on board 1.
struct BootBytes(alloc::vec::Vec<u8>);
impl cardstore::ops::Disk for BootBytes {
    fn sectors(&self)->u64 {cardstore::boots::SECTORS as u64}
    fn read(&mut self,s:u64,b:&mut[u8])->Result<()> {
        let at=s as usize*512; let src=self.0.get(at..at+b.len()).ok_or("boot ring bounds")?;b.copy_from_slice(src);Ok(())
    }
    fn write(&mut self,s:u64,b:&[u8])->Result<()> {
        let at=s as usize*512;let dst=self.0.get_mut(at..at+b.len()).ok_or("boot ring bounds")?;dst.copy_from_slice(b);Ok(())
    }
}
pub fn boot_history<D:BlockDevice>(dev:D,name:&str,next:Option<&cardstore::boots::Record>)->Result<cardstore::boots::History> {
    use cardstore::boots::{self,BYTES};
    if !valid_name(name) {return Err("invalid boot radio name");}
    let mut fat=mount(dev)?;
    let path=alloc::format!("radios/{name}.boots");
    let mut data=BootBytes(alloc::vec![0;BYTES]);
    match fat.stat(&path) {
        Ok(e)=>{
            if e.dir || e.size as usize!=BYTES {return Err("invalid boot history size");}
            if io(fat.read_at(&path,0,&mut data.0))?!=BYTES {return Err("short boot history read");}
        },
        Err(fatfs::Error::NotFound)=>{},
        Err(e)=>return Err(e.describe()),
    }
    if let Some(r)=next {
        if r.radio.as_str()!=name {return Err("boot radio mismatch");}
        boots::write(&mut data,0,r)?;
        ensure_dir(&mut fat)?;
        io(fat.write_verified(&path,&data.0))?;
    }
    let h=boots::read(&mut data,0)?;
    if h.records.iter().flatten().any(|r|r.radio.as_str()!=name) {return Err("boot history radio mismatch");}
    Ok(h)
}
