//! The stick's catalogue and the radio's card, on disks in memory: a
//! FAT32 stick laid out as Icom's downloads unpack (and as a person
//! leaves a stick: macOS shadow files, a recycle bin, photos), a stick
//! that refuses every write, and the card read back as the radio would -
//! through its MBR, then FAT32.

use super::*;
use std::format;
use std::vec;

struct Mem {
    d: Vec<u8>,
    writes: usize,
    /// A stick: any write is a failure of the test.
    read_only: bool,
    /// File-data sectors the installer must never write, even with the
    /// same bytes (saved EEPROMs in the offline-install tests).
    protected: Vec<u64>,
}

impl Mem {
    fn new(sectors: usize) -> Mem {
        Mem { d: vec![0; sectors * 512], writes: 0, read_only: false, protected: Vec::new() }
    }
}

impl BlockDevice for Mem {
    fn sectors(&self) -> u64 {
        (self.d.len() / 512) as u64
    }
    fn read(&mut self, lba: u64, buf: &mut [u8]) -> fatfs::Result<()> {
        let at = lba as usize * 512;
        buf.copy_from_slice(self.d.get(at..at + buf.len()).ok_or(fatfs::Error::Io)?);
        Ok(())
    }
    fn write(&mut self, lba: u64, buf: &[u8]) -> fatfs::Result<()> {
        assert!(!self.read_only, "a write to the stick");
        assert!(!self.protected.iter().any(|&p| (lba..lba + (buf.len() / 512) as u64).contains(&p)), "EEPROM data entered the write set");
        let at = lba as usize * 512;
        self.d.get_mut(at..at + buf.len()).ok_or(fatfs::Error::Io)?.copy_from_slice(buf);
        self.writes += 1;
        Ok(())
    }
}

/// The 8.3 entries (name, attributes) of the card's root, or of the
/// folder `dir` in it, read from the sectors as the radio's FAT code
/// reads them (FAT32: the root is cluster 2; one sector a cluster).
fn short_names(card: &Mem, dir: Option<[u8; 11]>) -> Vec<([u8; 11], u8)> {
    let p = 2048 * 512;
    let b = &card.d[p..p + 512];
    let reserved = u16::from_le_bytes([b[14], b[15]]) as usize;
    let fats = b[16] as usize;
    let fat_len = u32::from_le_bytes(b[36..40].try_into().unwrap()) as usize;
    let data = p + (reserved + fats * fat_len) * 512;
    let entries = |cluster: usize| -> Vec<([u8; 11], u8, usize)> {
        let s = &card.d[data + (cluster - 2) * 512..data + (cluster - 1) * 512];
        s.chunks(32)
            .take_while(|e| e[0] != 0)
            .filter(|e| e[0] != 0xE5 && e[11] & 0x3F != 0x0F && e[11] & 0x08 == 0)
            .map(|e| {
                let c = (u16::from_le_bytes([e[20], e[21]]) as usize) << 16 | u16::from_le_bytes([e[26], e[27]]) as usize;
                (e[..11].try_into().unwrap(), e[11], c)
            })
            .collect()
    };
    let root = entries(2);
    let list = match dir {
        None => root,
        Some(d) => entries(root.iter().find(|e| e.0 == d).expect("the folder").2),
    };
    list.into_iter().map(|(n, a, _)| (n, a)).collect()
}

fn pattern(n: usize, seed: u8) -> Vec<u8> {
    (0..n).map(|k| (k as u8).wrapping_mul(31).wrapping_add(seed)).collect()
}

/// A FAT32 stick (bare volume, as some are) with a real-world sort of tree.
fn stick() -> Mem {
    let mut m = Mem::new(200 * 2048);
    let o = fatfs::format::Options { spc: 1, fat16: false, label: *b"FIRMWARE   ", serial: 1, hidden: 0 };
    fatfs::format::format(&mut m, &o).unwrap();
    let mut f = fatfs::fat::Fat::mount(&mut m).unwrap();
    for d in ["Icom firmware", "Icom firmware/IC-7300", "Icom firmware/IC-9700", "Icom firmware/IC-705", "mods", "System Volume Information", "Photos"] {
        f.mkdir(d).unwrap();
    }
    f.write("Icom firmware/IC-7300/7300_142.dat", &pattern(300_000, 1)).unwrap();
    f.write("Icom firmware/IC-7300/7300_141.dat", &pattern(290_000, 2)).unwrap();
    f.write("Icom firmware/IC-7300/._7300_142.dat", &pattern(4096, 3)).unwrap();
    f.write("Icom firmware/IC-9700/9700_150.dat", &pattern(500_000, 4)).unwrap();
    f.write("Icom firmware/IC-705/705_141.dat", &pattern(400_000, 5)).unwrap();
    f.write("Icom firmware/IC-705/readme.txt", b"hello").unwrap();
    f.write("mods/ic7300-patched.bin", &pattern(8 << 20, 6)).unwrap();
    f.write("mods/dump16.bin", &pattern(16 << 20, 7)).unwrap();
    f.write("mods/short.bin", &pattern(1000, 8)).unwrap();
    f.write("System Volume Information/x.dat", b"no").unwrap();
    f.write("Photos/IMG_7300.jpg", b"jpg").unwrap();
    f.flush().unwrap();
    drop(f);
    m.read_only = true;
    m
}

#[test]
fn a_path_belongs_to_the_radio_it_names_last() {
    assert_eq!(model_named("Icom firmware/IC-7300/7300_142.dat").unwrap().card, "ic7300");
    assert_eq!(model_named("IC-9700/backup of 705.bin").unwrap().card, "ic705");
    // Icom's own 705 names: a letter after the number is no digit.
    assert_eq!(model_named("705E140.dat").unwrap().card, "ic705");
}

#[test]
fn numbers_stand_alone() {
    assert_eq!(model_named("IC705_v14.dat").unwrap().card, "ic705");
    assert!(model_named("1730012.bin").is_none());
    assert!(model_named("photos/97000.dat").is_none());
    assert_eq!(model("IC-9700").unwrap().card, "ic9700");
    assert_eq!(model("ic705").unwrap().folder, "IC-705");
}

#[test]
fn the_scan_finds_updates_and_images_and_skips_the_rest() {
    let mut s = stick();
    let mut v = Volume::open(&mut s).unwrap();
    let cat = scan(&mut v).unwrap();
    let paths: Vec<&str> = cat.items().iter().map(|i| i.path()).collect();
    assert_eq!(
        paths,
        vec![
            "Icom firmware/IC-705/705_141.dat",
            "Icom firmware/IC-7300/7300_141.dat",
            "Icom firmware/IC-7300/7300_142.dat",
            "Icom firmware/IC-9700/9700_150.dat",
            "mods/dump16.bin",
            "mods/ic7300-patched.bin",
            "mods/short.bin",
        ]
    );
    let m7300 = model("ic7300").unwrap();
    let m9700 = model("ic9700").unwrap();
    let m705 = model("ic705").unwrap();
    let up: Vec<&str> = cat.updates(m7300).map(|i| i.name()).collect();
    assert_eq!(up, vec!["7300_141.dat", "7300_142.dat"]);
    assert_eq!(cat.updates(m9700).count(), 1);
    // Images: by size, and by name where one is named.
    let im = |m| cat.images(m).map(|i| i.name()).collect::<Vec<_>>();
    assert_eq!(im(m7300), vec!["ic7300-patched.bin"]);
    assert_eq!(im(m9700), vec!["dump16.bin"]);
    assert_eq!(im(m705), vec!["dump16.bin"]);
}

#[test]
fn the_radios_card_is_fat32_behind_an_mbr_with_its_update_files() {
    let mut s = stick();
    let mut v = Volume::open(&mut s).unwrap();
    let cat = scan(&mut v).unwrap();
    let mut card = Mem::new(64 * 2048);
    let mut buf = vec![0u8; 4 << 20];
    let r = build_card(&mut v, &cat, model("ic7300").unwrap(), &mut card, &mut buf).unwrap();
    assert_eq!(r, Card { files: 2, bytes: 590_000, skipped: 0 });
    // The MBR the radio's SD library reads first.
    assert_eq!(&card.d[510..512], &[0x55, 0xaa]);
    assert_eq!(card.d[446 + 4], 0x0c);
    assert_eq!(u32::from_le_bytes(card.d[454..458].try_into().unwrap()), 2048);
    // The partition is FAT32 (the type the firmware requires), labelled.
    let mut c = Volume::open(&mut card).unwrap();
    assert_eq!(c.kind(), "FAT32");
    assert_eq!(c.label(), None, "NO NAME, as a card fresh from a PC");
    let names: Vec<String> = c.read_dir("IC-7300").unwrap().into_iter().map(|e| e.name).collect();
    assert_eq!(names.len(), 2);
    assert!(names.contains(&"7300_142.dat".to_string()) && names.contains(&"7300_141.dat".to_string()));
    assert_eq!(c.read("IC-7300/7300_142.dat", 1 << 20).unwrap(), pattern(300_000, 1));
    assert_eq!(c.read("IC-7300/7300_141.dat", 1 << 20).unwrap(), pattern(290_000, 2));
    drop(c);
    // The folder and its files by their 8.3 names, which is how the
    // firmware finds them: no ~1 alias anywhere.
    let shorts = short_names(&card, None);
    assert!(shorts.contains(&(*b"IC-7300    ", 0x10)), "{shorts:?}");
    let in_folder = short_names(&card, Some(*b"IC-7300    "));
    assert!(in_folder.contains(&(*b"7300_142DAT", 0x20)), "{in_folder:?}");
    assert!(in_folder.iter().all(|(n, _)| !n.contains(&b'~')));
    let mut c = Volume::open(&mut card).unwrap();
    // Only the update folder: no other radio's files, no images.
    assert_eq!(c.read_dir("/").unwrap().into_iter().map(|e| e.name).collect::<Vec<_>>(), vec!["IC-7300"]);
}

#[test]
fn update_files_that_do_not_fit_are_skipped_oldest_first() {
    let mut m = Mem::new(200 * 2048);
    let o = fatfs::format::Options { spc: 1, fat16: false, label: *b"BIG        ", serial: 2, hidden: 0 };
    fatfs::format::format(&mut m, &o).unwrap();
    let mut f = fatfs::fat::Fat::mount(&mut m).unwrap();
    f.write("IC7300_141.dat", &pattern(20 << 20, 1)).unwrap();
    f.write("IC7300_142.dat", &pattern(20 << 20, 2)).unwrap();
    f.flush().unwrap();
    drop(f);
    m.read_only = true;
    let mut v = Volume::open(&mut m).unwrap();
    let cat = scan(&mut v).unwrap();
    // The smallest FAT32 card (65,525 clusters, about 32 MiB): room for one.
    let mut card = Mem::new(2048 + 66_500 + 1100);
    let mut buf = vec![0u8; 24 << 20];
    let r = build_card(&mut v, &cat, model("ic7300").unwrap(), &mut card, &mut buf).unwrap();
    assert_eq!((r.files, r.skipped), (1, 1));
    let mut c = Volume::open(&mut card).unwrap();
    assert!(c.stat("IC-7300/IC7300_142.dat").is_ok(), "the newest is kept");
    assert!(c.stat("IC-7300/IC7300_141.dat").is_err());
}

#[test]
fn the_newest_releases_go_first_each_region_beside_the_other() {
    assert_eq!(version("7300_142.dat"), 142);
    assert_eq!(version("705E140.dat"), 140);
    assert_eq!(version("9700E150.DAT"), 150);
    assert_eq!(version("notes.dat"), 0);
    let mut cat = Catalogue::new();
    for n in ["705E110", "705E140", "705J140", "705E132", "705J108", "705J132"] {
        cat.add(&format!("Icom firmware/IC-705/{n}.dat"), 12 << 20, Kind::Update);
    }
    let mut files: Vec<&Item> = cat.updates(model("ic705").unwrap()).collect();
    newest_first(&mut files);
    let names: Vec<&str> = files.iter().map(|i| i.name()).collect();
    assert_eq!(names, vec!["705E140.dat", "705J140.dat", "705E132.dat", "705J132.dat", "705E110.dat", "705J108.dat"]);
}

// Offline board-image installs use the very same read-only FAT fixture.
use crate::stickinstall as si;
use si::{Applied, Checksum, Decision, Target, TARGETS};

fn install_disk() -> Mem {
    let mut m = Mem::new(40 * 2048);
    fatfs::format::format(&mut m, &fatfs::format::Options { spc: 1, fat16: false, label: *b"INSTALL    ", serial: 3, hidden: 0 }).unwrap();
    m
}
fn package(t: Target, b: &[u8]) -> Checksum {
    Checksum { len: b.len(), crc: fatfs::crc::crc32(b), code: if t == Target::Picker { 32 } else { 0 } }
}
fn install_source(files: &[(Target, Vec<u8>)]) -> Mem {
    let mut m = install_disk();
    let mut f = fatfs::fat::Fat::mount(&mut m).unwrap();
    f.mkdir("ICOMHV").unwrap();
    for (t, b) in files {
        let c = package(*t, b);
        f.write(&t.path(), b).unwrap();
        f.write(&format!("{}.crc", t.path()), format!("IHV1 {} {:08x} {}\n", c.len, c.crc, c.code).as_bytes()).unwrap();
    }
    f.flush().unwrap();
    drop(f);
    m.read_only = true;
    m
}
fn picker() -> Vec<u8> {
    let mut b = cardstore::image::fixture(8192, 0);
    b[16..20].copy_from_slice(&32u32.to_le_bytes());
    b[32..4096].fill(0);
    b
}
fn boot_card() -> Mem {
    let part = install_disk();
    let mut card = Mem::new(2048 + part.d.len() / 512);
    card.d[2048 * 512..].copy_from_slice(&part.d);
    card.d[446 + 4] = 0x0c;
    card.d[454..458].copy_from_slice(&2048u32.to_le_bytes());
    card.d[458..462].copy_from_slice(&((part.d.len() / 512) as u32).to_le_bytes());
    card.d[510..512].copy_from_slice(&[0x55, 0xaa]);
    let mut v = Volume::open(&mut card).unwrap();
    v.write("config.txt", b"kernel=boot0.img\ninitramfs program.zos 0x08000000\n").unwrap();
    v.write("boot0.img", b"unchanged loader").unwrap();
    v.write("program.zos", &zboot_slots::slots::frame(b"previous picker").unwrap()).unwrap();
    v.flush().unwrap();
    drop(v);
    card
}

#[test]
fn install_checksums_are_strict_and_reject_truncation_and_bad_fields() {
    let c = Checksum { len: 123, crc: 0x1234abcd, code: 99 };
    let good = b"IHV1 123 1234abcd 99\n";
    assert_eq!(Checksum::parse(good), Ok(c));
    for n in 0..good.len() { assert!(Checksum::parse(&good[..n]).is_err(), "truncated at {n}"); }
    for b in [b"IHV2 123 1234abcd 99\n".as_slice(), b"IHV1 0 1234abcd 99\n", b"IHV1 1 gggggggg 0\n", b"IHV1 1 1 0\n", b"IHV1 1 1234abcd 0 extra\n", b"IHV1 184467440737095516160 1234abcd 0\n"] { assert!(Checksum::parse(b).is_err()); }
}

#[test]
fn install_decisions_compare_the_card_and_reserve_fresh_clusters() {
    let t = TARGETS[1];
    let c = Checksum { len: 100_000, crc: 0x12345678, code: 0 };
    assert_eq!(si::decide(t, c, Some(c.image()), 0), Decision::Same);
    assert_eq!(si::decide(t, c, Some(zboot_slots::slots::Image { crc: 7, ..c.image() }), 1 << 20), Decision::Different);
    assert_eq!(si::decide(t, c, None, 1 << 20), Decision::New);
    assert_eq!(si::decide(t, c, None, c.len as u64 + (64 << 10) - 1), Decision::Refused("no card space"));
    assert_eq!(si::decide(t, Checksum { len: crate::radios::IMAGE_MAX + 1, ..c }, None, u64::MAX), Decision::Refused("image too big"));
    assert_eq!(si::decide(Target::Picker, Checksum { code: si::CODE_MAX + 1, ..c }, None, u64::MAX), Decision::Refused("picker code too big"));
}

#[test]
fn install_reads_refuse_a_half_copy_wrong_crc_missing_file_and_missing_sidecar() {
    let t = TARGETS[1];
    let b = cardstore::image::fixture(120_000, 7);
    let c = package(t, &b);
    let mut out = vec![0u8; 200_000];
    for failure in 0..5 {
        let mut m = install_source(&[(t, b.clone())]);
        m.read_only = false;
        let mut v = Volume::open(&mut m).unwrap();
        match failure {
            0 => v.write(&t.path(), &b[..b.len() - 1]).unwrap(),
            1 => { let mut damaged = b.clone(); damaged[70_000] ^= 1; v.write(&t.path(), &damaged).unwrap(); }
            2 => v.remove(&t.path()).unwrap(),
            3 => v.remove(&format!("{}.crc", t.path())).unwrap(),
            _ => v.write(&format!("{}.crc", t.path()), b"IHV1 120000").unwrap(),
        }
        v.flush().unwrap(); drop(v); m.read_only = true;
        let before = m.writes;
        let mut v = Volume::open(&mut m).unwrap();
        assert!(si::read(&mut v, t, c, &mut out, |_, _| {}).is_err(), "case {failure}");
        let mut card = boot_card();
        let offers = si::scan(&mut v, &mut card, &mut out);
        assert!(offers[1].present && matches!(offers[1].decision, Decision::Refused(_)));
        drop(v); assert_eq!(m.writes, before);
    }
}

#[test]
fn install_offers_compare_real_files_and_settings_never_enter_the_write_set() {
    let files: Vec<_> = TARGETS[1..].iter().enumerate().map(|(i, &t)| (t, cardstore::image::fixture(70_000, i as u8))).collect();
    let mut source = install_source(&files);
    let mut card = boot_card();
    crate::radios::put(&mut card, "ic7300", &files[0].1).unwrap();
    crate::radios::put(&mut card, "ic9700", &cardstore::image::fixture(7000, 5)).unwrap();
    let mut v = Volume::open(&mut card).unwrap();
    for t in TARGETS[1..].iter() { v.write(&crate::radios::save_path(t.name()), b"Radio owner's settings").unwrap(); }
    v.write("radios/ic705.flash", b"saved flash").unwrap();
    v.flush().unwrap(); drop(v);
    card.protected = card.d.chunks_exact(512).enumerate().filter(|(_, b)| b.windows(22).any(|w| w == b"Radio owner's settings")).map(|(i, _)| i as u64).collect();
    assert_eq!(card.protected.len(), 3, "all three EEPROM data sectors are guarded");
    let before = card.writes;
    let mut usb = Volume::open(&mut source).unwrap();
    let mut buf = vec![0u8; 200_000];
    let offers = si::scan(&mut usb, &mut card, &mut buf);
    assert_eq!(offers[1].decision, Decision::Same);
    assert_eq!(offers[2].decision, Decision::Different);
    assert_eq!(card.writes, before, "listing is read only");
    for (t, b) in files {
        assert!(t.card_path().unwrap().ends_with(".img"));
        let n = si::read(&mut usb, t, package(t, &b), &mut buf, |_, _| {}).unwrap();
        assert_eq!(si::apply(&mut card, t, package(t, &b), &buf[..n]).unwrap(), if t == TARGETS[1] { Applied::Same } else { Applied::Radio });
    }
    let mut v = Volume::open(&mut card).unwrap();
    for t in TARGETS[1..].iter() { assert_eq!(v.read(&crate::radios::save_path(t.name()), 100).unwrap(), b"Radio owner's settings"); }
    assert_eq!(v.read("radios/ic705.flash", 100).unwrap(), b"saved flash");
    assert_eq!(v.read("boot0.img", 100).unwrap(), b"unchanged loader");
    assert!(TARGETS.iter().all(|t| !t.path().ends_with(".eep")));
}

#[test]
fn install_picker_is_zboots_trial_and_a_failed_trial_rolls_back() {
    use zboot_slots::slots::{Sd, Plan};
    let b = picker(); let c = package(Target::Picker, &b);
    let mut source = install_source(&[(Target::Picker, b.clone())]);
    let mut card = boot_card();
    crate::radios::save(&mut card, "ic7300", b"settings").unwrap();
    let mut usb = Volume::open(&mut source).unwrap();
    let mut out = vec![0u8; b.len()];
    let mut progress = vec![];
    let n = si::read(&mut usb, Target::Picker, c, &mut out, |done, total| progress.push((done, total))).unwrap();
    assert_eq!(progress.first(), Some(&(0, b.len())));
    assert_eq!(progress.last(), Some(&(b.len(), b.len())));
    assert_eq!(si::apply(&mut card, Target::Picker, c, &out[..n]), Ok(Applied::Picker));
    let mut sd = Sd::open(&mut card).unwrap();
    let stored = sd.state().unwrap().unwrap();
    assert!(stored.state.trial);
    assert_eq!(stored.state.current, c.image());
    let Plan::Trial(next) = zboot_slots::slots::plan(Some(stored.state), Some(c.image())) else { panic!("not a trial") };
    let booted = sd.save(&stored, next).unwrap();
    assert_eq!(zboot_slots::slots::plan(Some(booted.state), Some(c.image())), Plan::Rollback);
    let (_, back) = sd.roll_back(&booted).unwrap();
    assert_eq!(back, zboot_slots::slots::frame(b"previous picker").unwrap());
    assert_eq!(sd.read("radios/ic7300.eep").unwrap(), crate::radios::encode_save(b"settings"));
}

#[test]
fn install_rechecks_data_and_refuses_overgrown_picker_before_writing() {
    let b = picker(); let c = package(Target::Picker, &b);
    let mut card = boot_card(); let before = card.writes;
    assert!(si::apply(&mut card, Target::Picker, Checksum { code: si::CODE_MAX + 1, ..c }, &b).is_err());
    let mut broken = b.clone(); broken[123] = 1;
    assert!(si::apply(&mut card, Target::Picker, c, &broken).is_err());
    assert!(si::apply(&mut card, Target::Picker, package(Target::Picker, &broken), &broken).is_err(), "code intrudes beyond its declared length");
    assert_eq!(card.writes, before);
}

#[test]
fn an_offline_picker_trial_needs_a_drawn_page_twenty_seconds_and_a_live_loop() {
    use crate::cardinstall::{Health, Step, judge, TICK_STALE_US};
    si::LOCAL_READY.store(false, core::sync::atomic::Ordering::Release);
    let mut h = Health { now_us: 21_000_000, main_since_us: Some(1_000_000), last_tick_us: Some(21_000_000), address: si::trial_address(false) };
    assert!(matches!(judge(&h, 0), Step::Wait(_)), "no usable page and no network");
    si::LOCAL_READY.store(true, core::sync::atomic::Ordering::Release);
    h.address = si::trial_address(false);
    assert_eq!(judge(&h, 0), Step::Confirm, "a working local picker needs no Ethernet");
    h.main_since_us = Some(1_000_001);
    assert!(matches!(judge(&h, 0), Step::Wait(_)), "still wait twenty seconds");
    h.main_since_us = Some(1_000_000);
    h.last_tick_us = Some(h.now_us - TICK_STALE_US - 1);
    assert!(matches!(judge(&h, 0), Step::Wait(_)), "a stalled picker cannot confirm");
    h.now_us = 180_000_000;
    assert!(matches!(judge(&h, 0), Step::GiveUp(_)), "a bad picker still rolls back");
    si::LOCAL_READY.store(false, core::sync::atomic::Ordering::Release);
}

#[test]
fn a_radio_that_no_longer_fits_is_refused_before_any_card_write() {
    let mut card = boot_card();
    let free = zboot_slots::slots::Sd::open(&mut card).unwrap().space().unwrap().1;
    let mut v = Volume::open(&mut card).unwrap();
    v.write("filler", &vec![0x55; (free - 128 * 1024) as usize]).unwrap();
    v.flush().unwrap(); drop(v);
    let b = cardstore::image::fixture(120 * 1024, 8);
    let before = card.writes;
    assert_eq!(si::apply(&mut card, TARGETS[1], package(TARGETS[1], &b), &b), Err("no card space"));
    assert_eq!(card.writes, before);
}

#[test]
fn replacing_the_sidecar_after_listing_invalidates_the_confirmed_offer() {
    let t = TARGETS[1]; let b = pattern(2000, 1); let c = package(t, &b);
    let mut source = install_source(&[(t, b)]);
    source.read_only = false;
    let mut v = Volume::open(&mut source).unwrap();
    v.write(&format!("{}.crc", t.path()), b"IHV1 2000 00000000 0\n").unwrap();
    v.flush().unwrap(); drop(v); source.read_only = true;
    let mut v = Volume::open(&mut source).unwrap();
    assert_eq!(si::read(&mut v, t, c, &mut vec![0; 3000], |_, _| {}), Err("stick image changed; reopen Install"));
}
