//! The radios folder on a card in memory laid out as the Pi 4's
//! (config.txt, zboot, the firmware's files, the program): what `put`,
//! `save` and `stage` write, that nothing else on the card ever moves,
//! and that a power cut at any write leaves a whole old file or a whole
//! new one.

use super::*;
use std::cell::RefCell;
use std::rc::Rc;
use std::string::ToString;
use std::vec;

const SECTOR: usize = 512;
const BOOT_FIRST: usize = 2048;
/// FAT32 at one sector a cluster, as the Pi 4's card is.
const BOOT_SECTORS: usize = 40 * 2048;
const CONFIG: &str = "[all]\nkernel=zboot-pi400.img\ninitramfs icom-hv.zos 0x08000000\n";

#[derive(Clone)]
struct Disk(Rc<RefCell<(Vec<u8>, Option<usize>)>>);

const POWER_CUT: &str = "power cut";

impl Disk {
    fn copy(&self) -> Disk {
        Disk(Rc::new(RefCell::new((self.0.borrow().0.clone(), None))))
    }
    fn cut_after(&self, writes: usize) {
        self.0.borrow_mut().1 = Some(writes);
    }
    /// Every file in the root, by name: what a radios write must never change.
    fn root(&self) -> Vec<(String, Vec<u8>)> {
        let mut fat = mount(self.copy()).unwrap();
        let mut out = Vec::new();
        for e in fat.read_dir("/").unwrap() {
            if e.dir {
                out.push((e.name.clone() + "/", Vec::new()));
                continue;
            }
            let mut b = vec![0u8; e.size as usize];
            fat.read_at(&e.name, 0, &mut b).unwrap();
            out.push((e.name, b));
        }
        out
    }
    fn file(&self, path: &str) -> Option<Vec<u8>> {
        let mut fat = mount(self.copy()).unwrap();
        let e = fat.stat(path).ok()?;
        let mut b = vec![0u8; e.size as usize];
        fat.read_at(path, 0, &mut b).ok()?;
        Some(b)
    }
}

impl BlockDevice for Disk {
    fn sectors(&self) -> u64 {
        (self.0.borrow().0.len() / SECTOR) as u64
    }
    fn read(&mut self, lba: u64, buf: &mut [u8]) -> fatfs::Result<()> {
        let d = self.0.borrow();
        let at = lba as usize * SECTOR;
        buf.copy_from_slice(d.0.get(at..at + buf.len()).ok_or(fatfs::Error::Io)?);
        Ok(())
    }
    fn write(&mut self, lba: u64, buf: &[u8]) -> fatfs::Result<()> {
        let mut d = self.0.borrow_mut();
        if let Some(b) = d.1 {
            if b == 0 {
                drop(d);
                std::panic::panic_any(POWER_CUT);
            }
            d.1 = Some(b - 1);
        }
        let at = lba as usize * SECTOR;
        d.0.get_mut(at..at + buf.len()).ok_or(fatfs::Error::Io)?.copy_from_slice(buf);
        Ok(())
    }
}

fn card() -> Disk {
    let mut img = vec![0u8; (BOOT_FIRST + BOOT_SECTORS) * SECTOR];
    let e = &mut img[446..462];
    e[4] = 0x0C;
    e[8..12].copy_from_slice(&(BOOT_FIRST as u32).to_le_bytes());
    e[12..16].copy_from_slice(&(BOOT_SECTORS as u32).to_le_bytes());
    img[510] = 0x55;
    img[511] = 0xAA;
    let part = Disk(Rc::new(RefCell::new((vec![0u8; BOOT_SECTORS * SECTOR], None))));
    let mut o = fatfs::format::Options::for_size(BOOT_SECTORS as u64);
    o.spc = 1;
    o.hidden = BOOT_FIRST as u32;
    let mut p = part.clone();
    fatfs::format::format(&mut p, &o).unwrap();
    let mut fat = fatfs::Volume::open(part.clone()).unwrap();
    fat.write("/start4.elf", &[0xEEu8; 5000]).unwrap();
    fat.write("/config.txt", CONFIG.as_bytes()).unwrap();
    fat.write("/zboot-pi400.img", b"zboot").unwrap();
    fat.write("/icom-hv.zos", &[0x42u8; 3000]).unwrap();
    fat.flush().unwrap();
    drop(fat);
    img[BOOT_FIRST * SECTOR..].copy_from_slice(&part.0.borrow().0);
    Disk(Rc::new(RefCell::new((img, None))))
}

/// A board image as pack_image.py ends one: some bytes, then STOP.
fn image(tag: u8, len: usize) -> Vec<u8> {
    cardstore::image::fixture(len.next_multiple_of(16) + 16, tag)
}

/// The records after `at`, as hv's extras() walks them.
fn records(b: &[u8], mut at: usize) -> Vec<(String, Vec<u8>)> {
    let mut out = Vec::new();
    while at + 16 <= b.len() && &b[at..at + 4] == b"IHVX" {
        let len = u32::from_le_bytes(b[at + 4..at + 8].try_into().unwrap()) as usize;
        let crc = u32::from_le_bytes(b[at + 8..at + 12].try_into().unwrap());
        let tag = std::str::from_utf8(&b[at + 12..at + 16]).unwrap().to_string();
        let data = b[at + 16..at + 16 + len].to_vec();
        assert_eq!(hv_core::crc32::update(0, &data), crc, "{tag}'s CRC");
        let stop = tag == "STOP";
        out.push((tag, data));
        if stop {
            break;
        }
        at += 16 + len.next_multiple_of(16);
    }
    out
}

#[test]
fn a_put_image_is_listed_and_stages_with_the_pickers_records() {
    let disk = card();
    let before = disk.root();
    let img = image(1, 70_001);
    put(disk.clone(), "ic7300", &img).unwrap();
    assert_eq!(disk.file("radios/ic7300.img").unwrap(), img);
    assert_eq!(list(disk.clone()).unwrap(), [("ic7300".to_string(), img.len() as u64)]);
    let after = disk.root();
    assert_eq!(after.len(), before.len() + 1, "one new entry: the folder");
    assert!(before.iter().all(|f| after.contains(f)), "nothing else in the root moved");

    let mut out = vec![0u8; 1 << 20];
    let s = stage(disk.clone(), "ic7300", &mut out, &mut [], 0).unwrap();
    assert_eq!((s.image_len, s.eeprom, s.bad_save), (img.len(), None, false));
    let body = img.len() - 16;
    assert_eq!(out[..24], img[..24]);
    assert_eq!(out[28..body], img[28..body], "the image as it was, less its STOP");
    let r = records(&out[..s.len], body);
    let tags: Vec<&str> = r.iter().map(|(t, _)| t.as_str()).collect();
    assert_eq!(tags, ["PICK", "STOP"], "no save yet: the image's own EEPROM");
    assert_eq!(r[0].1, b"ic7300");
}

#[test]
fn a_saved_eeprom_goes_in_after_the_images_own_and_a_bad_one_is_left_out() {
    let disk = card();
    put(disk.clone(), "ic9700", &image(2, 5000)).unwrap();
    let eeprom: Vec<u8> = (0..65536u32).map(|i| (i * 7) as u8).collect();
    save(disk.clone(), "ic9700", &eeprom).unwrap();
    let mut out = vec![0u8; 1 << 20];
    let s = stage(disk.clone(), "ic9700", &mut out, &mut [], 0).unwrap();
    assert_eq!(s.eeprom, Some(65536));
    let r = records(&out[..s.len], 5000usize.next_multiple_of(16));
    assert_eq!(r[0], ("EEPR".to_string(), eeprom.clone()));
    assert_eq!(r[1].0, "PICK");
    // A second save replaces the first.
    let newer = vec![0x5a; 16384];
    save(disk.clone(), "ic9700", &newer).unwrap();
    let s = stage(disk.clone(), "ic9700", &mut out, &mut [], 0).unwrap();
    assert_eq!(s.eeprom, Some(16384));
    // A damaged save: the image's own EEPROM, and the picker says so.
    let mut bad = encode_save(&newer);
    bad[100] ^= 1;
    let mut fat = mount(disk.clone()).unwrap();
    fat.write_verified("radios/ic9700.eep", &bad).unwrap();
    drop(fat);
    let s = stage(disk.clone(), "ic9700", &mut out, &mut [], 0).unwrap();
    assert_eq!((s.eeprom, s.bad_save), (None, true));
}

#[test]
fn only_radios_files_can_be_named() {
    assert_eq!(parse_path("radios/ic7300.img"), Ok(File::Image("ic7300")));
    assert_eq!(parse_path("radios/ic705.eep"), Ok(File::Save("ic705")));
    for bad in [
        "config.txt",
        "icom-hv.zos",
        "radios/../config.txt",
        "radios/IC7300.img",
        "radios/ic7300.zos",
        "radios/ic7300",
        "radios/a/b.img",
        "/radios/ic7300.img",
        "radiosx/ic7300.img",
        "radios/.img",
    ] {
        assert!(parse_path(bad).is_err(), "{bad}");
    }
}

#[test]
fn a_power_cut_anywhere_in_a_put_leaves_the_old_image_or_the_new_and_nothing_else_moved() {
    let base = card();
    let old = image(3, 9000);
    put(base.clone(), "ic705", &old).unwrap();
    let root = base.root();
    let new = image(4, 12_345);
    // How many writes a whole put makes.
    let mut cuts = 0;
    loop {
        let disk = base.copy();
        disk.cut_after(cuts);
        let r = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| put(disk.clone(), "ic705", &new)));
        disk.0.borrow_mut().1 = None;
        let got = disk.file("radios/ic705.img").expect("the image is always there");
        assert!(got == old || got == new, "cut after {cuts} writes: a mix");
        assert_eq!(disk.root(), root, "cut after {cuts} writes: the root moved");
        match r {
            Ok(Ok(())) => {
                assert_eq!(got, new);
                break;
            }
            Ok(Err(e)) => panic!("{e}"),
            Err(_) => cuts += 1,
        }
        assert!(cuts < 10_000);
    }
    // Boot dirty/clean flag writes are deliberately absent. The loop still
    // cuts every actual write, regardless of how many metadata writes it needs.
    assert!(cuts > 0, "must exercise interrupted writes");
}

#[test]
fn a_put_that_would_not_fit_is_refused_before_anything_is_written() {
    let disk = card();
    // Most of the 40 MB card taken, as the Pi 400's nearly full one is.
    let mut fat = mount(disk.clone()).unwrap();
    fat.write("/filler.bin", &vec![7u8; 30 << 20]).unwrap();
    fat.flush().unwrap();
    drop(fat);
    let before = disk.0.borrow().0.clone();
    assert_eq!(put(disk.clone(), "ic7300", &image(1, 12 << 20)), Err("no space left on the card for the image"));
    assert!(disk.0.borrow().0 == before, "the card is byte for byte as it was");
    assert!(put(disk.clone(), "ic7300", &vec![1u8; IMAGE_MAX + 1]).is_err(), "too large to start");
    assert!(put(disk.clone(), "IC7300", b"x").is_err());
    assert!(disk.0.borrow().0 == before);
}

#[test]
fn remove_takes_a_radio_or_its_settings_and_nothing_else() {
    let disk = card();
    put(disk.clone(), "ic7300", &image(5, 100)).unwrap();
    save(disk.clone(), "ic7300", &[1, 2, 3]).unwrap();
    remove(disk.clone(), File::Save("ic7300")).unwrap();
    assert!(disk.file("radios/ic7300.eep").is_none());
    assert!(disk.file("radios/ic7300.img").is_some());
    remove(disk.clone(), File::Image("ic7300")).unwrap();
    assert!(list(disk.clone()).unwrap().is_empty());
    assert!(remove(disk.clone(), File::Image("ic7300")).is_err());
    assert!(stage(disk.clone(), "ic7300", &mut [0u8; 4096], &mut [], 0).is_err());
}

#[test]
fn the_folder_goes_only_when_empty_and_then_the_root_is_as_it_was() {
    let disk = card();
    let before = disk.root();
    put(disk.clone(), "ic705", &image(6, 100)).unwrap();
    assert_eq!(parse_path("radios"), Ok(File::Folder));
    assert!(remove(disk.clone(), File::Folder).is_err(), "not while a radio is in it");
    remove(disk.clone(), File::Image("ic705")).unwrap();
    remove(disk.clone(), File::Folder).unwrap();
    assert_eq!(disk.root(), before);
    let mut fat = mount(disk.copy()).unwrap();
    assert!(fat.stat("radios").is_err());
}

#[test]
fn save_files_round_trip_and_reject_damage() {
    let e = [9u8; 300];
    let b = encode_save(&e);
    assert_eq!(decode_save(&b), Some(&e[..]));
    assert_eq!(decode_save(&b[..b.len() - 1]), None);
    let mut x = b.clone();
    x.push(0);
    assert_eq!(decode_save(&x), None, "trailing bytes: not what was written");
    assert_eq!(decode_save(b"IHVEEP01"), None);
}

/// A flash of `blocks` 64 KiB blocks, some erased, marked by `tag`.
fn flash(tag: u8, blocks: usize) -> Vec<u8> {
    let mut f = vec![0xffu8; blocks * 65536];
    for k in (0..blocks).filter(|k| k % 3 != 1) {
        for (i, b) in f[k * 65536..(k + 1) * 65536].iter_mut().enumerate() {
            *b = (i as u8).wrapping_mul(7) ^ tag ^ k as u8;
        }
    }
    f
}

#[test]
fn a_flash_file_leaves_out_erased_blocks_and_rejects_damage() {
    let f = flash(1, 16);
    let b = encode_flash(&f, "7300_141.dat by the radio's SD-card update", 1_790_000_000);
    assert!(b.len() < f.len(), "the erased third of it is not in the file");
    let mut out = vec![0u8; 16 << 20];
    let info = decode_flash(&b, &mut out).unwrap();
    assert_eq!(&out[..f.len()], &f[..]);
    assert_eq!((info.size, info.unix, info.source()), (f.len(), 1_790_000_000, "7300_141.dat by the radio's SD-card update"));
    let mut bad = b.clone();
    bad[200_000] ^= 1;
    assert!(decode_flash(&bad, &mut out).is_none(), "a flipped bit");
    assert!(decode_flash(&b[..b.len() - 1], &mut out).is_none(), "short");
    assert!(decode_flash(&b, &mut vec![0u8; f.len() - 1]).is_none(), "no room");
}

#[test]
fn a_saved_flash_starts_the_radio_and_undo_walks_back() {
    let disk = card();
    put(disk.clone(), "ic7300", &image(3, 4000)).unwrap();
    let (a, b) = (flash(0xa, 16), flash(0xb, 16));
    let mut out = vec![0u8; 1 << 20];
    let mut fl = vec![0u8; 16 << 20];
    // No save yet: no FLSA, the image's flash.
    let s = stage(disk.clone(), "ic7300", &mut out, &mut fl, 0x1f00_0000).unwrap();
    assert_eq!(s.flash, None);
    assert_eq!(flash_state(disk.clone(), "ic7300").unwrap(), (None, None));
    assert_eq!(undo_flash(disk.clone(), "ic7300"), Err("nothing to undo: the radio runs its image's own flash"));

    save_flash(disk.clone(), "ic7300", &a, "update A", 1).unwrap();
    let s = stage(disk.clone(), "ic7300", &mut out, &mut fl, 0x1f00_0000).unwrap();
    assert_eq!(&fl[..a.len()], &a[..]);
    let r = records(&out[..s.len], image(3, 4000).len() - 16);
    let tags: Vec<&str> = r.iter().map(|(t, _)| t.as_str()).collect();
    assert_eq!(tags, ["FLSA", "PICK", "STOP"]);
    let w = |k: usize| u32::from_le_bytes(r[0].1[k..k + 4].try_into().unwrap());
    assert_eq!((w(0), w(4) as usize, w(8)), (0x1f00_0000, a.len(), hv_core::crc32::update(0, &a)));

    save_flash(disk.clone(), "ic7300", &b, "image B", 2).unwrap();
    let (cur, prev) = flash_state(disk.clone(), "ic7300").unwrap();
    assert_eq!((cur.unwrap().source(), prev.unwrap().source()), ("image B", "update A"));
    stage(disk.clone(), "ic7300", &mut out, &mut fl, 0x1f00_0000).unwrap();
    assert_eq!(&fl[..b.len()], &b[..]);

    // Undo: A again, with nothing before it kept; undo again: the image's.
    assert_eq!(undo_flash(disk.clone(), "ic7300"), Ok(Undone::Previous));
    let (cur, prev) = flash_state(disk.clone(), "ic7300").unwrap();
    assert_eq!((cur.unwrap().source(), prev), ("update A", None));
    stage(disk.clone(), "ic7300", &mut out, &mut fl, 0x1f00_0000).unwrap();
    assert_eq!(&fl[..a.len()], &a[..]);
    assert_eq!(undo_flash(disk.clone(), "ic7300"), Ok(Undone::ImageFlash));
    assert_eq!(stage(disk.clone(), "ic7300", &mut out, &mut fl, 0x1f00_0000).unwrap().flash, None);
    assert!(disk.file("radios/ic7300.img").is_some(), "the image itself is never touched");
}

#[test]
fn a_damaged_flash_file_starts_the_images_flash_and_says_so() {
    let disk = card();
    put(disk.clone(), "ic9700", &image(4, 3000)).unwrap();
    let mut bad = encode_flash(&flash(3, 16), "x", 0);
    let n = bad.len();
    bad[n - 5] ^= 0x40;
    let mut fat = mount(disk.clone()).unwrap();
    fat.write_verified("radios/ic9700.flash", &bad).unwrap();
    drop(fat);
    let mut out = vec![0u8; 1 << 20];
    let s = stage(disk.clone(), "ic9700", &mut out, &mut vec![0u8; 16 << 20], 0x1f00_0000).unwrap();
    assert_eq!((s.flash, s.bad_flash), (None, true));
    let r = records(&out[..s.len], image(4, 3000).len() - 16);
    assert_eq!(r[0].0, "PICK", "no FLSA for a flash that does not check");
}

/// A power cut at every write of a flash save: the radio then starts on
/// the old flash or the new one, whole, never a mix and never neither.
#[test]
fn a_flash_save_cut_anywhere_leaves_the_old_flash_or_the_new() {
    let base = card();
    put(base.clone(), "ic705", &image(7, 2000)).unwrap();
    let (old, new) = (flash(1, 8), flash(2, 8));
    save_flash(base.clone(), "ic705", &old, "old", 1).unwrap();
    let mut cuts = 0;
    loop {
        let disk = base.copy();
        disk.cut_after(cuts);
        let r = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| save_flash(disk.clone(), "ic705", &new, "new", 2)));
        disk.0.borrow_mut().1 = None;
        let mut fl = vec![0u8; 16 << 20];
        let s = stage(disk.clone(), "ic705", &mut vec![0u8; 1 << 20], &mut fl, 0x1f00_0000).unwrap();
        let got = &fl[..old.len()];
        assert!(s.flash.is_some(), "cut after {cuts} writes: no flash");
        assert!(got == &old[..] || got == &new[..], "cut after {cuts} writes: a mix");
        match r {
            Ok(Ok(())) => {
                assert_eq!(got, &new[..]);
                break;
            }
            Ok(Err(e)) => panic!("{e}"),
            Err(_) => cuts += 1,
        }
        assert!(cuts < 20_000);
    }
    assert!(cuts > 10, "cut at every one of its {cuts} writes");
}

#[test]
fn a_test_builds_saves_are_its_own() {
    // Built without ICOM_HV_SAVE_PREFIX, as every image but a test's.
    assert_eq!(save_name("ic7300"), "ic7300");
    assert_eq!(parse_path("radios/ic7300.flash"), Ok(File::Flash("ic7300")));
    assert_eq!(parse_path("radios/testic7300.flash.prev"), Ok(File::FlashPrev("testic7300")));
    assert!(parse_path("radios/a-b.flash").is_err());
}

#[test]
fn old_images_are_refused_on_put_and_on_a_preexisting_card() {
    let disk = card();
    let old = vec![0u8; 8192];
    let before = disk.0.borrow().0.clone();
    assert_eq!(put(disk.clone(), "ic705", &old), Err(cardstore::image::OLD_LAYOUT));
    assert_eq!(disk.0.borrow().0, before);
    let mut fat = mount(disk.clone()).unwrap();
    fat.mkdir(DIR).unwrap();
    fat.write_verified("radios/ic705.img", &old).unwrap();
    drop(fat);
    assert_eq!(stage(disk, "ic705", &mut vec![0; 1 << 20], &mut [], 0), Err(cardstore::image::OLD_LAYOUT));
}

#[test]
fn network_layout_is_separate_per_radio_and_survives_reopening_the_card() {
    use crate::roles::Layout;
    let disk = card();
    assert_eq!(load_layout(disk.clone(), "ic705"), Ok(Layout::Split));
    save_layout(disk.clone(), "ic705", Layout::Single).unwrap();
    save_layout(disk.clone(), "ic9700", Layout::Split).unwrap();
    assert_eq!(load_layout(disk.copy(), "ic705"), Ok(Layout::Single));
    assert_eq!(load_layout(disk.copy(), "ic9700"), Ok(Layout::Split));
    assert_eq!(load_layout(disk.copy(), "ic7610"), Ok(Layout::Split));
    assert!(save_layout(disk.clone(), "../config", Layout::Split).is_err());
    let mut fat = mount(disk.clone()).unwrap();
    fat.write_verified("radios/ic705.net", b"wifi-radio\n").unwrap();
    assert!(load_layout(disk.clone(), "ic705").is_err());
    assert_eq!(disk.file("config.txt").unwrap(), CONFIG.as_bytes());
}

#[cfg(feature = "rsba1")]
#[path = "../../../../crates/rsba1/tests/common/mod.rs"]
#[allow(dead_code)]
mod rsba1_wire;

#[cfg(feature = "rsba1")]
#[test]
fn saved_login_body_round_trip_changes_authentication_and_revokes_old_tokens() {
    use crate::{ctl,rsba1::LoginRequest};
    use rsba1_wire as wire;
    let d = card();
    let root = d.root();
    assert!(load_rsba1(d.clone()).unwrap().is_none());
    let cmd = ctl::parse(b"rsba1 user user 4").unwrap();
    let ctl::Cmd::Rsba1User{user,len} = cmd else { panic!("wrong command") };
    let mut request = LoginRequest::new(user,len).unwrap();
    assert_eq!(request.feed(b"pa"),2);
    assert!(request.finish(|u,p| save_rsba1(d.clone(),u,p)).is_err());
    assert_eq!(request.feed(b"ssinfo\n"),2, "following command stays outside the body");
    let old = request.finish(|u,p| save_rsba1(d.clone(),u,p)).unwrap();
    let loaded = load_rsba1(d.clone()).unwrap().unwrap();
    assert_eq!(old.record(),loaded.record());
    let mut server = rsba1::Server::new(loaded);
    let mut client = wire::Client::new(42,0);
    client.start(&mut server,0);
    let mut request = LoginRequest::new(b"pass",4).unwrap();
    request.feed(b"user");
    request.finish(|u,p| save_rsba1(d.clone(),u,p)).unwrap();
    server.configure(load_rsba1(d.clone()).unwrap().unwrap());
    assert!(!server.serial_open());
    let p = client.serial(None,wire::READ);
    client.send(&mut server,1,&p,1);
    assert!(wire::civ(&mut server).is_empty());
    let mut client = wire::Client::new(42,0);
    client.handshake(&mut server,0,2);
    let p = client.login();
    client.send(&mut server,0,&p,2);
    assert_eq!(&wire::take(&mut server)[0].data()[48..52], &[0xff,0xff,0xff,0xfe]);
    let mut p = client.login();
    p[64..80].copy_from_slice(&wire::PASS);
    p[80..96].copy_from_slice(&wire::USER);
    client.send(&mut server,0,&p,3);
    let r = wire::take(&mut server);
    assert_eq!(&r[0].data()[48..52], &[0;4]);
    assert_ne!(&r[0].data()[26..32], &[0;6]);
    assert!(d.root().into_iter().filter(|(name,_)| !name.eq_ignore_ascii_case("radios/")).collect::<Vec<_>>()==root, "existing root files changed");
    let mut invalid = LoginRequest::new(b"guest",1).unwrap();
    invalid.feed(b"\n");
    assert!(invalid.finish(|_,_| -> Result<()> { panic!("invalid body was saved") }).is_err());
    assert!(ctl::parse(b"rsba1 user guest 17").is_err());
}

#[cfg(feature = "rsba1")]
#[test]
fn every_login_power_cut_leaves_whole_old_or_new_credentials_and_root_unchanged() {
    let d = card();
    let old = save_rsba1(d.clone(),"user","pass").unwrap().record();
    let new = rsba1::Config::new("pass","user",crate::rsba1::SID).unwrap().record();
    let root = d.root();
    let mut completed = false;
    for writes in 0..80 {
        let cut = d.copy();
        cut.cut_after(writes);
        let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| save_rsba1(cut.clone(),"pass","user")));
        cut.0.borrow_mut().1=None;
        let record = load_rsba1(cut.clone()).unwrap().unwrap().record();
        assert!(record==old || record==new);
        assert_eq!(cut.root(),root);
        if result.is_ok() { completed=true; assert_eq!(record,new); break; }
    }
    assert!(completed);
    let mut fat = mount(d.clone()).unwrap();
    let mut b = d.file("radios/rsba1.login").unwrap();
    b[25]^=1;
    fat.write_verified("radios/rsba1.login",&b).unwrap();
    assert!(load_rsba1(d).is_err());
}

#[test]
fn wifi_card_save_roundtrip_is_private_and_each_power_cut_keeps_a_whole_list() {
    use crate::wifi_config::{Config, Profile, PATH};
    let base = card();
    assert!(wifi_load(base.clone()).unwrap().is_none());
    let mut old=Config::new(b"fake-ap-key-74").unwrap();
    old.builtin(Profile::new(*b"GB",b"Home",b"fake-network-key-52").unwrap());
    wifi_save(base.clone(),&old).unwrap();
    let mut new=old.clone(); new.add(Profile::new(*b"GB",b"Club",b"fake-club-key-81").unwrap()).unwrap();
    let before=base.root();
    let mut cuts=0;
    loop {
        let disk=base.copy(); disk.cut_after(cuts);
        let r=std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| wifi_save(disk.clone(),&new)));
        disk.0.borrow_mut().1=None;
        let got=wifi_load(disk.clone()).unwrap().unwrap().encode();
        assert!(got==old.encode() || got==new.encode(),"a published list must be whole");
        assert_eq!(disk.root(),before);
        for path in [PATH,"/RADIOS/WIFI.LST","radios/./wifi.lst","radios//wifi.lst","radios/../radios/wifi.lst"] {
            assert!(crate::cardinstall::file(disk.clone(),path).is_err());
        }
        assert!(!crate::cardinstall::listing(disk.clone(),"radios").unwrap().windows(8).any(|b| b.eq_ignore_ascii_case(b"wifi.lst")));
        match r { Ok(Ok(())) => { assert_eq!(got,new.encode()); break; }, Ok(Err(e)) => panic!("{e}"), Err(_) => cuts+=1 }
        assert!(cuts<1000);
    }
    assert!(cuts>5);
}

#[test]
fn host_settings_round_trip_corruption_privacy_and_reset_preserve_radio_files() {
    use cardstore::settings::{Settings,Text,PATH};
    let disk=card();let mut cfg=Settings::default();cfg.hostname=Text::new("test-picker").unwrap();cfg.pin=Text::new("invented-pin-2931").unwrap();cfg.access=1;
    assert!(host_load(disk.clone()).unwrap().is_none());
    host_save(disk.clone(),&cfg).unwrap();assert!(host_load(disk.clone()).unwrap().unwrap()==cfg);
    let root=disk.root();let image=b"synthetic image, no firmware";let eep=b"synthetic EEPROM, no credentials";
    {let mut fat=mount(disk.clone()).unwrap();fat.write_verified("radios/ic705.img",image).unwrap();fat.write_verified("radios/ic705.eep",eep).unwrap();fat.write_verified("radios/ic705.flash",b"synthetic flash").unwrap();}
    for path in ["radios/host.settings","RADIOS/HOST.SETTINGS","radios/HOST~1.SET"] {assert!(crate::cardinstall::file(disk.clone(),path).is_err(),"secret read {path}");}
    let listing=crate::cardinstall::listing(disk.clone(),"radios").unwrap();assert!(!String::from_utf8(listing).unwrap().contains("host.settings"));
    let mut bad=cfg.encode().unwrap();bad[100]^=1;mount(disk.clone()).unwrap().write_verified(PATH,&bad).unwrap();assert!(host_load(disk.clone()).is_err());
    reset_host(disk.clone()).unwrap();assert!(host_load(disk.clone()).unwrap().is_none());
    assert_eq!(disk.file("radios/ic705.img").unwrap(),image);assert_eq!(disk.file("radios/ic705.eep").unwrap(),eep);assert_eq!(disk.file("radios/ic705.flash").unwrap(),b"synthetic flash");assert_eq!(disk.root(),root);
}
#[test]
fn host_settings_power_loss_keeps_old_or_new_record() {
    use cardstore::settings::{Settings,Text};
    let base=card();let old=Settings::default();host_save(base.clone(),&old).unwrap();let root=base.root();let mut new=old;new.hostname=Text::new("changed-picker").unwrap();new.volume=43;
    for writes in 0..48 {let d=base.copy();d.cut_after(writes);let r=std::panic::catch_unwind(std::panic::AssertUnwindSafe(||host_save(d.clone(),&new)));if let Err(p)=r {assert_eq!(p.downcast_ref::<&str>(),Some(&POWER_CUT));}d.0.borrow_mut().1=None;let got=host_load(d.clone()).unwrap().unwrap();assert!(got==old||got==new);assert_eq!(d.root(),root);}
}

#[test]
fn boot_ring_wraps_per_radio_and_keeps_other_files_unchanged() {
    use cardstore::boots::{Record,CAPACITY,LCD,MISSING};
    let disk=card();let root=disk.root();
    assert_eq!(boot_history(disk.clone(),"ic705",None).unwrap().next_sequence(),Ok(1));
    for radio in ["ic7300","ic705","ic9700","ic7610"] {
        for sequence in 1..=CAPACITY as u64+2 {
            let r=Record {sequence,radio:cardstore::store::Text::new(radio).unwrap(),..Record::EMPTY};
            boot_history(disk.clone(),radio,Some(&r)).unwrap();
        }
        let h=boot_history(disk.clone(),radio,None).unwrap();
        assert_eq!(h.records.iter().flatten().count(),CAPACITY);
        assert!(h.records.iter().flatten().all(|r|r.radio.as_str()==radio && r.times[0][LCD]==MISSING));
        assert_eq!(disk.file(&alloc::format!("radios/{radio}.boots")).unwrap().len(),cardstore::boots::BYTES);
    }
    let after=disk.root();
    for entry in root {assert!(after.contains(&entry));}
    assert!(boot_history(disk.clone(),"../x",None).is_err());
}
#[test]
fn boot_checkpoint_power_cuts_preserve_old_or_new_history() {
    use cardstore::boots::{Record,LCD};
    let base=card();
    let old=Record {sequence:1,radio:cardstore::store::Text::new("ic705").unwrap(),..Record::EMPTY};
    boot_history(base.clone(),"ic705",Some(&old)).unwrap();
    let root=base.root();let mut new=old;new.revision=1;new.times[0][LCD]=800;
    let mut succeeded=false;
    // 32 sectors of data plus FAT/directory publication and old-chain freeing.
    // Sweep every boundary through the first completely successful save.
    for cuts in 0..160 {
        let disk=base.copy();disk.cut_after(cuts);
        let result=std::panic::catch_unwind(std::panic::AssertUnwindSafe(||boot_history(disk.clone(),"ic705",Some(&new))));
        if let Err(p)=&result {assert_eq!(p.downcast_ref::<&str>(),Some(&POWER_CUT));}
        disk.0.borrow_mut().1=None;
        let h=boot_history(disk.clone(),"ic705",None).unwrap();let r=h.records[0].unwrap();assert!(r==old || r==new);assert_eq!(disk.root(),root);
        if matches!(result,Ok(Ok(_))) {succeeded=true;break;}
    }
    assert!(succeeded,"sweep reached verified publication and cleanup");
}
