//! hv's install and confirmation, played against zboot's side of the
//! trial on a card in memory: a FAT32 boot partition laid out as the Pi
//! 400's (config.txt, the loader, the firmware's files, the program), and
//! [`zboot_boots`], which does what zboot's `card_boot` does with the card
//! at each reset (the sibling kernel's zboot) using the same slot
//! code. What these prove is the order of hv's side: that what hv writes
//! is what zboot expects, that a confirmed install stays and an
//! unconfirmed one goes, and that nothing else on the card moves.

use super::*;
use std::cell::RefCell;
use std::rc::Rc;
use std::vec;
use std::vec::Vec;
use zboot_slots::slots::{Image, Plan};
use zboot_slots::{HEADER_LEN, MAGIC};

const SECTOR: usize = 512;
const BOOT_FIRST: usize = 2048;
/// 40 MB: the smallest round size still FAT32 at one sector a cluster,
/// which zbootab's reader insists on, as the real card is (zboot's tests'
/// figure).
const BOOT_SECTORS: usize = 40 * 2048;
const CONFIG: &str = "[all]\narm_64bit=1\nkernel=boot0-pi400.img\ninitramfs hostos-pi400a.zos 0x08000000\nkernel_address=0x80000\n";
const PROGRAM: &str = "hostos-pi400a.zos";
const PREVIOUS: &str = "hostos-pi400a.old";

/// The card, shared, with a write budget for power cuts.
#[derive(Clone)]
struct Disk(Rc<RefCell<(Vec<u8>, Option<usize>, usize)>>);

const POWER_CUT: &str = "power cut";

impl Disk {
    fn copy(&self) -> Disk {
        Disk(Rc::new(RefCell::new((self.0.borrow().0.clone(), None, 0))))
    }
    fn cut_after(&self, writes: usize) {
        self.0.borrow_mut().1 = Some(writes);
    }
    fn writes(&self) -> usize {
        self.0.borrow().2
    }
    fn file(&self, name: &str) -> Option<Vec<u8>> {
        file(self.copy(), name).ok()
    }
    fn state(&self) -> Option<State> {
        state(self.copy()).unwrap()
    }
    /// Every file but the program, `.old` and the state: what an install
    /// must never change.
    fn others(&self) -> Vec<(String, Vec<u8>)> {
        let mut sd = Sd::open(self.copy()).unwrap();
        let names: Vec<String> = sd.dir("/").unwrap().into_iter().map(|e| e.name).collect();
        names
            .into_iter()
            .filter(|n| ![PROGRAM, PREVIOUS, "PI400.STA"].iter().any(|x| x.eq_ignore_ascii_case(n)))
            .map(|n| {
                let b = sd.read(&n).unwrap();
                (n, b)
            })
            .collect()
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
        d.2 += 1;
        let at = lba as usize * SECTOR;
        d.0.get_mut(at..at + buf.len()).ok_or(fatfs::Error::Io)?.copy_from_slice(buf);
        Ok(())
    }
}

fn frame(payload: &[u8]) -> Vec<u8> {
    slots::frame(payload).unwrap()
}

fn program(tag: u8, len: usize) -> Vec<u8> {
    (0..len).map(|i| (i as u8).wrapping_mul(31) ^ tag).collect()
}

/// A card as the Pi 400's is today: boot0, both zboot slots, the
/// firmware's files, config.txt and the host OS's kernel as the program
/// (`first`, a payload), with no install state yet.
fn card(first: &[u8]) -> Disk {
    let mut img = vec![0u8; (BOOT_FIRST + BOOT_SECTORS) * SECTOR];
    let e = &mut img[446..462];
    e[4] = 0x0C;
    e[8..12].copy_from_slice(&(BOOT_FIRST as u32).to_le_bytes());
    e[12..16].copy_from_slice(&(BOOT_SECTORS as u32).to_le_bytes());
    img[510] = 0x55;
    img[511] = 0xAA;
    let part = Disk(Rc::new(RefCell::new((vec![0u8; BOOT_SECTORS * SECTOR], None, 0))));
    let mut o = fatfs::format::Options::for_size(BOOT_SECTORS as u64);
    o.spc = 1;
    o.hidden = BOOT_FIRST as u32;
    let mut p = part.clone();
    fatfs::format::format(&mut p, &o).unwrap();
    let mut fat = fatfs::Volume::open(part.clone()).unwrap();
    fat.write("/start4.elf", &[0xEEu8; 5000]).unwrap();
    fat.write("/fixup4.dat", &[0x5Au8; 700]).unwrap();
    fat.write("/config.txt", CONFIG.as_bytes()).unwrap();
    fat.write("/boot0-pi400.img", b"boot0").unwrap();
    fat.write("/zboot-a.img", b"zboot a").unwrap();
    fat.write("/zboot-b.img", b"zboot b").unwrap();
    fat.write(&std::format!("/{PROGRAM}"), &frame(first)).unwrap();
    fat.flush().unwrap();
    drop(fat);
    img[BOOT_FIRST * SECTOR..].copy_from_slice(&part.0.borrow().0);
    Disk(Rc::new(RefCell::new((img, None, 0))))
}

/// What zboot hands over to at a reset of this card: its source, the
/// program, and the sequence it gives a trial. zboot's `card_boot`, with
/// the same slot code, minus the serial wait and the watchdog.
fn zboot_boots(disk: &Disk) -> (Source, Vec<u8>, u64) {
    let staged = disk.file(PROGRAM).unwrap_or_default();
    let image = slots::frame_image(&staged).ok();
    let payload = |f: &[u8]| f[HEADER_LEN..].to_vec();
    let mut sd = Sd::open(disk.clone()).unwrap();
    let stored = sd.state().unwrap();
    match slots::plan(stored.map(|s| s.state), image) {
        Plan::Trial(next) => {
            let saved = sd.save(&stored.unwrap(), next).unwrap();
            (Source::Trial, payload(&staged), saved.state.sequence)
        }
        Plan::Rollback => {
            let (_, f) = sd.roll_back(&stored.unwrap()).unwrap();
            (Source::Card, payload(&f), 0)
        }
        Plan::Unfinished(next) => {
            sd.save(&stored.unwrap(), next).unwrap();
            (Source::Card, payload(&staged), 0)
        }
        Plan::Staged if image.is_some() => (Source::Card, payload(&staged), 0),
        Plan::Staged => (Source::Card, payload(&sd.previous(stored.as_ref()).unwrap()), 0),
    }
}

#[test]
fn an_install_boots_on_trial_and_once_confirmed_stays() {
    let host_img = program(1, 40_000);
    let hv = program(2, 90_000);
    let disk = card(&host_img);
    let others = disk.others();
    let done = install(disk.clone(), &hv).unwrap();
    assert_eq!(done.image, Image { len: hv.len() as u32, crc: fatfs::crc::crc32(&hv) });
    assert_eq!(done.previous.len, host_img.len() as u32, "the program it replaced is the fallback");
    assert_eq!(disk.file(PREVIOUS).unwrap(), frame(&host_img), "kept as .old, byte for byte");
    assert_eq!(disk.file(PROGRAM).unwrap()[..4], MAGIC);

    let (source, ran, sequence) = zboot_boots(&disk);
    assert_eq!((source, &ran), (Source::Trial, &hv), "the next boot is the new image, on trial");
    assert!(confirm(disk.clone(), sequence).unwrap());
    assert!(!confirm(disk.clone(), sequence).unwrap(), "a second confirmation finds nothing to do");
    let s = disk.state().unwrap();
    assert!(!s.trial && !s.rolled_back);
    for _ in 0..3 {
        assert_eq!(zboot_boots(&disk), (Source::Card, hv.clone(), 0), "a power cycle boots it again, not on trial");
    }
    assert_eq!(disk.others(), others, "config.txt, the loaders and the firmware's files are untouched");
}

#[test]
fn a_trial_that_never_confirms_is_rolled_back_by_zboot() {
    let host_img = program(1, 40_000);
    let disk = card(&host_img);
    install(disk.clone(), &program(3, 7)).unwrap();
    let (source, _, _) = zboot_boots(&disk);
    assert_eq!(source, Source::Trial);
    // It hung, faulted, or gave up (GIVE_UP_S): the next boot is zboot's.
    assert_eq!(zboot_boots(&disk), (Source::Card, host_img.clone(), 0));
    assert!(disk.state().unwrap().rolled_back);
    assert_eq!(disk.file(PROGRAM).unwrap(), frame(&host_img), "the program file holds the previous program again");
    assert_eq!(zboot_boots(&disk), (Source::Card, host_img, 0));
}

#[test]
fn only_the_trial_zboot_booted_can_be_confirmed() {
    let disk = card(&program(1, 1000));
    assert!(!confirm(disk.clone(), 0).unwrap(), "a card with no install state has nothing to confirm");
    install(disk.clone(), &program(2, 1000)).unwrap();
    let s = disk.state().unwrap();
    assert!(!confirm(disk.clone(), s.sequence).unwrap(), "installed but not yet booted: not this run's trial");
    let (_, _, sequence) = zboot_boots(&disk);
    assert!(!confirm(disk.clone(), sequence + 1).unwrap(), "another sequence is another trial");
    assert!(disk.state().unwrap().trial);
    assert!(confirm(disk.clone(), sequence).unwrap());
}

#[test]
fn installing_again_during_a_trial_keeps_the_confirmed_program_as_the_fallback() {
    let host_img = program(1, 5000);
    let disk = card(&host_img);
    install(disk.clone(), &program(2, 6000)).unwrap();
    zboot_boots(&disk);
    // The trial image, before it has confirmed, installs another.
    let done = install(disk.clone(), &program(3, 7000)).unwrap();
    assert_eq!(done.previous.len, 5000, "an unconfirmed program is never the fallback");
    assert_eq!(disk.file(PREVIOUS).unwrap(), frame(&host_img));
    assert_eq!(zboot_boots(&disk).0, Source::Trial);
    assert_eq!(zboot_boots(&disk), (Source::Card, host_img, 0));
}

#[test]
fn putting_the_host_os_back_with_hvs_install_leaves_the_card_as_it_was() {
    let host_img = program(1, 40_000);
    let hv = program(2, 90_000);
    let disk = card(&host_img);
    let original = disk.file(PROGRAM).unwrap();
    let others = disk.others();
    install(disk.clone(), &hv).unwrap();
    let (_, _, sequence) = zboot_boots(&disk);
    confirm(disk.clone(), sequence).unwrap();
    // hv, confirmed, installs the host OS's kernel; the host OS confirms.
    install(disk.clone(), &host_img).unwrap();
    let (source, ran, sequence) = zboot_boots(&disk);
    assert_eq!((source, &ran), (Source::Trial, &host_img));
    assert!(confirm(disk.clone(), sequence).unwrap());
    assert_eq!(zboot_boots(&disk), (Source::Card, host_img, 0));
    assert_eq!(disk.file(PROGRAM).unwrap(), original, "the program file is byte for byte what it was");
    assert_eq!(disk.file(PREVIOUS).unwrap(), frame(&hv), ".old is hv, the last confirmed program before it");
    assert_eq!(disk.others(), others);
}

#[test]
fn a_power_cut_at_any_write_of_an_install_leaves_a_card_that_boots() {
    let host_img = program(1, 20_000);
    let hv = program(2, 30_000);
    let disk = card(&host_img);
    let probe = disk.copy();
    install(probe.clone(), &hv).unwrap();
    let writes = probe.writes();
    assert!(writes > 10);
    for k in 0..writes {
        let d = disk.copy();
        d.cut_after(k);
        let r = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| install(d.clone(), &hv)));
        let e = r.expect_err("the power went");
        assert_eq!(e.downcast_ref::<&str>(), Some(&POWER_CUT));
        d.0.borrow_mut().1 = None;
        let (source, ran, sequence) = zboot_boots(&d);
        match source {
            Source::Card => assert_eq!(ran, host_img, "cut at write {k}: the old program, whole"),
            Source::Trial => {
                assert_eq!(ran, hv, "cut at write {k}: the new program, whole, on trial");
                // Unconfirmed, the boot after is the old one again.
                let _ = sequence;
                assert_eq!(zboot_boots(&d), (Source::Card, host_img.clone(), 0), "cut at write {k}");
            }
            s => panic!("cut at write {k}: booted {s:?}"),
        }
    }
}

#[test]
fn the_listing_and_files_read_the_card_without_writing_it() {
    let host_img = program(1, 3000);
    let disk = card(&host_img);
    let before = disk.writes();
    let text = String::from_utf8(listing(disk.clone(), "/").unwrap()).unwrap();
    assert!(text.starts_with("# /: free "), "{text}");
    assert!(text.lines().any(|l| l == std::format!("config.txt {} {:08x}", CONFIG.len(), fatfs::crc::crc32(CONFIG.as_bytes()))), "{text}");
    let f = frame(&host_img);
    assert!(text.contains(&std::format!("{PROGRAM} {} {:08x}", f.len(), fatfs::crc::crc32(&f))), "{text}");
    assert_eq!(file(disk.clone(), PROGRAM).unwrap(), f);
    assert!(file(disk.clone(), "nonesuch").is_err());
    assert_eq!(disk.writes(), before);
    assert_eq!(state(disk.clone()).unwrap(), None);
}

#[test]
fn state_words_say_what_zboot_will_do() {
    let disk = card(&program(1, 100));
    let mut s = String::new();
    state_words(disk.state(), &mut s).unwrap();
    assert_eq!(s, "state=none");
    install(disk.clone(), &program(2, 200)).unwrap();
    let mut s = String::new();
    state_words(disk.state(), &mut s).unwrap();
    assert!(s.starts_with("state=trial-pending "), "{s}");
    assert!(s.contains("current=200:") && s.contains("previous=100:"), "{s}");
    zboot_boots(&disk);
    let mut s = String::new();
    state_words(disk.state(), &mut s).unwrap();
    assert!(s.starts_with("state=trial-booted "), "{s}");
}

const S: u64 = 1_000_000;

fn healthy(now: u64) -> Health {
    Health { now_us: now, main_since_us: Some(now - CONFIRM_AFTER_S * S), last_tick_us: Some(now - 100_000), address: true }
}

#[test]
fn a_trial_confirms_only_when_the_radio_has_run_core_0_ticks_and_the_network_is_up() {
    let now = 60 * S;
    assert_eq!(judge(&healthy(now), 0), Step::Confirm);
    let early = Health { main_since_us: Some(now - CONFIRM_AFTER_S * S + 1), ..healthy(now) };
    assert_eq!(judge(&early, 0), Step::Wait("the radio's main image has not run 20 s"));
    let never = Health { main_since_us: None, ..healthy(now) };
    assert!(matches!(judge(&never, 0), Step::Wait(_)));
    let stalled = Health { last_tick_us: Some(now - TICK_STALE_US - 1), ..healthy(now) };
    assert_eq!(judge(&stalled, 0), Step::Wait("core 0's housekeeping tick has stopped"));
    let offline = Health { address: false, ..healthy(now) };
    assert_eq!(judge(&offline, 0), Step::Wait("the network has no address"));
}

#[test]
fn a_trial_never_healthy_in_time_gives_the_board_back_to_zboot() {
    let now = GIVE_UP_S * S;
    let offline = Health { address: false, ..healthy(now) };
    assert_eq!(judge(&offline, 1), Step::Wait("the network has no address"));
    assert_eq!(judge(&offline, 0), Step::GiveUp("the network has no address"));
    assert_eq!(judge(&healthy(now), 0), Step::Confirm, "healthy at the last moment still confirms");
}

/// Fill the partition with a file until `left` bytes are free.
fn fill(disk: &Disk, left: u64) {
    let mut sd = Sd::open(disk.clone()).unwrap();
    let (_, free) = sd.space().unwrap();
    drop(sd);
    let mut v = fatfs::Volume::open(disk.clone()).unwrap();
    v.write("/linux.img", &vec![0x4Cu8; (free - left) as usize]).unwrap();
    v.flush().unwrap();
}

/// The Pi 400's card on 23 Nov 2026: a large program, `.old` already the
/// same program, and less free than either (9 MB beside 17 MB).
fn full_card(host_img: &[u8]) -> Disk {
    let disk = card(host_img);
    let mut v = fatfs::Volume::open(disk.clone()).unwrap();
    v.write(&std::format!("/{PREVIOUS}"), &frame(host_img)).unwrap();
    v.flush().unwrap();
    drop(v);
    fill(&disk, host_img.len() as u64 / 2);
    disk
}

#[test]
fn an_install_fits_a_card_whose_old_copy_is_already_the_program() {
    let host_img = program(1, 4_000_000);
    let hv = program(2, 1_000_000);
    let disk = full_card(&host_img);
    let done = install(disk.clone(), &hv).unwrap();
    assert_eq!(done.previous.len, host_img.len() as u32);
    assert_eq!(disk.file(PREVIOUS).unwrap(), frame(&host_img));
    let (_, ran, sequence) = zboot_boots(&disk);
    assert_eq!(ran, hv);
    assert!(confirm(disk.clone(), sequence).unwrap());
    assert_eq!(zboot_boots(&disk).1, hv);
}

#[test]
fn a_duplicate_on_a_full_card_keeps_the_distinct_confirmed_rollback() {
    let host_img = program(1, 4_000_000);
    let hv = program(2, 1_000_000);
    let disk = full_card(&host_img);
    let others = disk.others();
    let program_before = disk.file(PROGRAM).unwrap();
    install(disk.clone(), &hv).unwrap();
    let (_, _, sequence) = zboot_boots(&disk);
    confirm(disk.clone(), sequence).unwrap();
    // hv (confirmed, from the card) installs the host OS, which confirms...
    install(disk.clone(), &host_img).unwrap();
    let (_, ran, sequence) = zboot_boots(&disk);
    assert_eq!(ran, host_img);
    confirm(disk.clone(), sequence).unwrap();
    assert_eq!(disk.file(PREVIOUS).unwrap(), frame(&hv));
    // Reinstalling identical current bytes must preserve the distinct hv
    // rollback and avoid a redundant trial or any sector write.
    let writes=disk.writes();
    assert!(!install(disk.clone(), &host_img).unwrap().changed);
    assert_eq!(disk.writes(),writes);
    assert_eq!(zboot_boots(&disk), (Source::Card, host_img, 0));
    assert_eq!(disk.file(PROGRAM).unwrap(), program_before);
    assert_eq!(disk.file(PREVIOUS).unwrap(), frame(&hv));
    assert_eq!(disk.others(), others);
}

#[test]
fn an_install_that_does_not_fit_leaves_the_old_program_booting() {
    let host_img = program(1, 1_000_000);
    let disk = full_card(&host_img);
    let before = disk.copy();
    assert_eq!(install(disk.clone(), &program(2, 3_000_000)).unwrap_err(), "no space left");
    // The state already names the new program (the order's step 3) but the
    // file still holds the old one: zboot's "did not finish", settled.
    assert_eq!(disk.file(PROGRAM), before.file(PROGRAM));
    assert_eq!(zboot_boots(&disk), (Source::Card, host_img.clone(), 0));
    let s = disk.state().unwrap();
    assert!(!s.trial && s.rolled_back && s.current.len == 1_000_000);
    assert_eq!(zboot_boots(&disk), (Source::Card, host_img, 0));
}

#[test]
fn old_hv_is_refused_before_any_card_write_and_v2_can_install() {
    let disk = card(&program(1, 1000));
    let before = disk.0.borrow().0.clone();
    let mut old = vec![0u8; (1 << 20) + 32];
    old[..4].copy_from_slice(&[0xa0, 0x00, 0x38, 0xd5]);
    old[1 << 20..(1 << 20) + 4].copy_from_slice(b"IHVF");
    assert_eq!(install(disk.clone(), &old).unwrap_err(), cardstore::image::OLD_LAYOUT);
    assert_eq!(disk.0.borrow().0, before);
    let new = cardstore::image::fixture(8192, 7);
    install(disk.clone(), &new).unwrap();
    assert_eq!(zboot_boots(&disk).1, new);
}

#[cfg(feature="pidebug")]
#[test]
fn diagnostic_dumps_survive_remount_and_rotate_without_changing_boot_files() {
    let disk=card(&program(4,4096));
    let config=disk.file("config.txt").unwrap();
    for i in 0..18u8 {crate::debug::persist(disk.clone(),0,&[i;64]).unwrap();}
    crate::debug::persist(disk.clone(),1,b"independent D2 capture").unwrap();
    let mut fs=fatfs::Volume::open(disk.clone()).unwrap();
    let entries=fs.read_dir("debug/dumps").unwrap();
    assert_eq!(entries.len(),17);
    assert!(fs.read("debug/dumps/g0-00000000.bin",1024).is_err());
    assert_eq!(fs.read("debug/dumps/g0-00000017.bin",1024).unwrap(),[17;64]);
    assert_eq!(fs.read("debug/dumps/g1-00000000.bin",1024).unwrap(),b"independent D2 capture");
    assert_eq!(disk.file("config.txt").unwrap(),config);
}

#[cfg(feature="pidebug")]
#[test]
fn crash_journal_replays_an_interrupted_card_write_idempotently() {
    use hv_core::crashreport::{Retained,Writer};
    let disk=card(&program(4,4096));
    let mut storage=[0;128];
    let mut out=Writer::new(&mut storage,1000,77,1,2);
    out.words(7,&[0;8]);
    let mut ram=Retained::new();ram.store(42,out.bytes(),|_,_| {});
    // No card write completed; the RAM journal remains retrievable.
    let cut=disk.copy();cut.cut_after(0);
    assert!(std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| crate::debug::persist_sequence(cut,1,42,out.bytes()))).is_err());
    let (sequence,bytes)=ram.load().unwrap();
    for _ in 0..2 {crate::debug::persist_sequence(disk.clone(),1,sequence,bytes).unwrap();}
    assert_eq!(crate::debug::crashes::disk_list(disk.clone()).unwrap(),[(1,42,bytes.len() as u64)]);
    let mut fs=fatfs::Volume::open(disk.clone()).unwrap();
    assert_eq!(fs.read("debug/dumps/g1-00000042.bin",16384).unwrap(),bytes);
    assert_eq!(disk.file("config.txt"),card(&program(4,4096)).file("config.txt"));
}

#[cfg(feature = "usb-audio")]
mod settings_upgrade {
    use super::*;
    fn integration9_encode(s: &crate::settings::Settings) -> [u8; 2048] {
        use cardstore::settings::BYTES;
        s.validate().unwrap();
        let mut b = [0u8; BYTES];
        b[..8].copy_from_slice(b"IHVSET01");
        let mut w = LegacyWriter { b: &mut b, at: 8 };
        for ip in s.ip {
            w.put(&[ip.is_some() as u8]);
            let i = ip.unwrap_or_default();
            w.put(&i.address);
            w.put(&[i.prefix]);
            w.put(&i.gateway);
            w.put(&i.dns);
        }
        w.text(s.hostname);
        w.put(&[s.split as u8]);
        for a in s.audio {
            w.put(&[a as u8]);
        }
        w.put(&[s.volume, s.brightness, s.deck_light]);
        w.put(&s.sleep_s.to_le_bytes());
        w.put(&s.deck_turn.to_le_bytes());
        w.put(&[s.access, s.host_count, s.startup, s.last]);
        w.text(s.pin);
        for a in s.hosts {
            w.put(&a);
        }
        w.put(&s.ntp);
        w.put(&s.utc_offset.to_le_bytes());
        w.text(s.zone);
        for rf in s.rf {
            w.put(&[rf.kind]);
            w.text(rf.source);
        }
        let crc = hv_core::crc32::update(0, &b[..BYTES - 4]);
        b[BYTES - 4..].copy_from_slice(&crc.to_le_bytes());
        b
    }

    // Integration-9's fixed-capacity text encoding; deliberately independent of
    // Settings::encode and its integration-10 extensions.
    struct LegacyWriter<'a> {
        b: &'a mut [u8; 2048],
        at: usize,
    }
    impl LegacyWriter<'_> {
        fn put(&mut self, value: &[u8]) {
            self.b[self.at..self.at + value.len()].copy_from_slice(value);
            self.at += value.len();
        }
        fn text<const N: usize>(&mut self, t: crate::settings::Text<N>) {
            self.put(&[t.as_str().len() as u8]);
            let mut bytes = [0; N];
            bytes[..t.as_str().len()].copy_from_slice(t.as_str().as_bytes());
            self.put(&bytes);
        }
    }

    #[test]
    fn integration9_open_trial_confirm_speaker_touch_and_reboot_stay_open() {
        use crate::{access, settings as s, usb_speakers as speaker};
        use core::sync::atomic::Ordering;
        let mut cfg = s::Settings::default();
        cfg.hostname = s::Text::new("synthetic-v9-pi").unwrap();
        cfg.volume = 61;
        let legacy = integration9_encode(&cfg);
        assert!(s::Settings::decode(&legacy).unwrap() == cfg);
        let disk = card(&program(9, 100));
        let mut fat = match fatfs::Volume::open(disk.clone()).unwrap() {
            fatfs::Volume::Fat(f) => f,
            _ => panic!("not FAT"),
        };
        fat.mkdir("radios").unwrap();
        fat.write_verified_if_changed(cardstore::settings::PATH, &legacy)
            .unwrap();
        drop(fat);
        let get_file = || {
            let mut fat = match fatfs::Volume::open(disk.clone()).unwrap() {
                fatfs::Volume::Fat(f) => f,
                _ => panic!("not FAT"),
            };
            let mut bytes = [0; 2048];
            fat.read_at(cardstore::settings::PATH, 0, &mut bytes)
                .unwrap();
            bytes
        };
        install(disk.clone(), &program(10, 200)).unwrap();
        let (source, _, seq) = zboot_boots(&disk);
        assert_eq!(source, Source::Trial);
        assert_eq!(
            get_file(),
            legacy,
            "trial boot preserves host.settings byte for byte"
        );
        // Exercise the actual wrapper before boot load: no grant and no write.
        speaker::attach(
            3,
            "Synthetic USB speaker",
            &[],
            0x08bb,
            0x2902,
            Some((1, 3)),
            false,
        );
        let token = speaker::view().unwrap().token;
        speaker::presented(token, (800, 480));
        assert!(speaker::touch_with(None, |_| panic!("pre-READY save")).is_err());
        s::initialize(s::load(disk.clone())).unwrap();
        assert!(s::READY.load(Ordering::Acquire));
        assert!(!s::LOAD_DAMAGED.load(Ordering::Relaxed));
        assert!(
            s::initialize(Ok(None)).is_err(),
            "no reinitialization from defaults"
        );
        let rev = s::ACCESS_REVISION.load(Ordering::Acquire);
        let mut remote = access::Session::new();
        let check_open = |remote: &mut access::Session| {
            for cmd in [
                b"info".as_slice(),
                b"settings get",
                b"display brightness 61",
            ] {
                assert_eq!(remote.control(cmd, [10, 0, 0, 2], 0), Ok(false));
            }
        };
        check_open(&mut remote);
        let (allow, _) = speaker::buttons((800, 480));
        speaker::touch_with(None, |_| panic!("neutral saved")).unwrap();
        speaker::touch_with(Some((allow.x as u16 + 10, allow.y as u16 + 10)), |_| {
            panic!("press saved")
        })
        .unwrap();
        assert!(speaker::touch_with(None, |_| Err("card unavailable")).is_err());
        assert_eq!(speaker::view().unwrap().status, speaker::Status::Pending);
        assert_eq!(get_file(), legacy);
        speaker::touch_with(None, |candidate| {
            crate::radios::host_save(disk.clone(), candidate)
        })
        .unwrap();
        assert_eq!(speaker::view().unwrap().status, speaker::Status::Confirmed);
        let saved = s::load(disk.clone()).unwrap().unwrap();
        assert_eq!(saved.access, 0);
        assert!(saved.pin.as_str().is_empty());
        assert_eq!(saved.host_count, 0);
        assert_eq!(saved.hostname.as_str(), "synthetic-v9-pi");
        assert_eq!(saved.volume, 61);
        assert_eq!(saved.usb_speakers[0].vendor, 0x08bb);
        assert_eq!(s::ACCESS_REVISION.load(Ordering::Acquire), rev);
        check_open(&mut remote);
        let bytes = get_file();
        assert!(confirm(disk.clone(), seq).unwrap());
        assert_eq!(
            get_file(),
            bytes,
            "trial confirmation preserves host.settings"
        );
        assert_eq!(zboot_boots(&disk).0, Source::Card);
        assert!(access::Session::new().allowed_with(
            &s::load(disk).unwrap().unwrap(),
            [10, 0, 0, 2],
            rev
        ));
        speaker::gone(3);
    }
}

#[test]
fn card_inventory_reports_linked_settings_reader_without_writes() {
    let disk = card(&program(1, 3000));
    let mut img = cardstore::image::fixture(8192, 0x5a);
    let cap = cardstore::settings::CAPABILITY.as_bytes();
    img[64..64 + cap.len()].copy_from_slice(cap);
    crate::radios::put(disk.clone(), "ic7300", &img).unwrap();
    // A payload marker must never describe the host settings reader.
    let mut old = cardstore::image::fixture(8192, 0x5a);
    old[4200..4200 + cap.len()].copy_from_slice(cap);
    // Replacing carried bytes requires updating the TEST record CRC.
    let crc = fatfs::crc::crc32(&old[4128..old.len() - 16]);
    old[4120..4124].copy_from_slice(&crc.to_le_bytes());
    crate::radios::put(disk.clone(), "ic705", &old).unwrap();
    let before = disk.writes();
    let text = String::from_utf8(listing(disk.clone(), "radios").unwrap()).unwrap();
    assert!(text.lines().any(|l| l.starts_with("ic7300.img ") && l.ends_with("settings_cap=IHVSETCAP:0003:0003")), "{text}");
    assert!(text.lines().any(|l| l.starts_with("ic705.img ") && l.ends_with("settings_cap=unknown")), "{text}");
    assert_eq!(disk.writes(), before);
}

#[cfg(feature="self-update")]
#[path = "update_tests.rs"]
mod update_tests;
