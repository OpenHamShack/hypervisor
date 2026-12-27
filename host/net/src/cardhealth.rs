//! Host-only card model and exhaustive crash-point regressions. All payloads
//! are synthetic. Each sector write and durability barrier is a cut point.
use fatfs::{BlockDevice, Error, Result, SECTOR};
use std::{cell::RefCell, collections::BTreeMap, rc::Rc, vec::Vec};

#[derive(Clone, Default)]
struct Media {
    durable: BTreeMap<u64, [u8; SECTOR]>,
    pending: BTreeMap<u64, [u8; SECTOR]>,
    events: usize,
    writes: usize,
    cut: Option<usize>,
    persist_pending: u8,
}
#[derive(Clone, Default)]
pub(crate) struct Disk(Rc<RefCell<Media>>);
impl Disk {
    pub(crate) fn formatted() -> Self {
        let mut disk = Self::default();
        // A bare FAT32 volume, one sector per cluster, same writer as the card.
        let first = 2048u64;
        let count = 80 * 1024;
        let mut mbr = [0; SECTOR];
        mbr[450] = 0x0c;
        mbr[454..458].copy_from_slice(&(first as u32).to_le_bytes());
        mbr[458..462].copy_from_slice(&(count as u32).to_le_bytes());
        mbr[510..].copy_from_slice(&[0x55, 0xaa]);
        disk.write(0, &mbr).unwrap();
        let mut options = fatfs::format::Options::for_size(count);
        options.spc = 1;
        options.hidden = first as u32;
        fatfs::format::format(
            &mut fatfs::Part {
                dev: disk.clone(),
                first,
                count,
            },
            &options,
        )
        .unwrap();
        disk.flush().unwrap();
        disk
    }
    fn fork(&self) -> Self {
        let mut media = self.0.borrow().clone();
        media.events = 0;
        media.writes = 0;
        media.cut = None;
        Self(Rc::new(RefCell::new(media)))
    }
    fn point(m: &mut Media) {
        if m.cut == Some(m.events) {
            let pending = core::mem::take(&mut m.pending);
            for (lba, bytes) in pending {
                if m.persist_pending == 1 || (m.persist_pending == 2 && lba % 2 == 0) {
                    m.durable.insert(lba, bytes);
                }
            }
            // No unwinding cleanup/flush can turn a power cut into a success.
            std::panic::panic_any("card power cut");
        }
        m.events += 1;
    }
    fn reboot(&self) {
        let mut m = self.0.borrow_mut();
        m.cut = None;
        m.pending.clear();
    }
    pub(crate) fn bytes(&self, path: &str) -> Option<Vec<u8>> {
        fatfs::Volume::open(self.clone())
            .unwrap()
            .read(path, 32 << 20)
            .ok()
    }
    /// Exercise empty, full and reordered partial unflushed caches at every physical
    /// sector and flush boundary; each check remounts, with no live FAT cache.
    fn cuts(&self, operation: impl Fn(Self), check: impl Fn(Self)) {
        let complete = self.fork();
        operation(complete.clone());
        let events = complete.0.borrow().events;
        assert!(events > 0);
        for persist in [0, 1, 2] {
            for cut in 0..=events {
                let disk = self.fork();
                {
                    let mut m = disk.0.borrow_mut();
                    m.cut = Some(cut);
                    m.persist_pending = persist;
                }
                let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                    operation(disk.clone())
                }));
                if let Err(e) = result {
                    assert_eq!(e.downcast_ref::<&str>(), Some(&"card power cut"));
                }
                disk.reboot();
                check(disk);
            }
        }
    }
}
impl BlockDevice for Disk {
    fn sectors(&self) -> u64 {
        1 << 30
    }
    fn read(&mut self, lba: u64, bytes: &mut [u8]) -> Result<()> {
        if !bytes.len().is_multiple_of(SECTOR)
            || lba + (bytes.len() / SECTOR) as u64 > BlockDevice::sectors(self)
        {
            return Err(Error::Io);
        }
        let m = self.0.borrow();
        for (i, chunk) in bytes.chunks_exact_mut(SECTOR).enumerate() {
            let at = lba + i as u64;
            chunk.copy_from_slice(
                m.pending
                    .get(&at)
                    .or_else(|| m.durable.get(&at))
                    .unwrap_or(&[0; SECTOR]),
            );
        }
        Ok(())
    }
    fn write(&mut self, lba: u64, bytes: &[u8]) -> Result<()> {
        if !bytes.len().is_multiple_of(SECTOR)
            || lba + (bytes.len() / SECTOR) as u64 > BlockDevice::sectors(self)
        {
            return Err(Error::Io);
        }
        let mut m = self.0.borrow_mut();
        for (i, chunk) in bytes.chunks_exact(SECTOR).enumerate() {
            Self::point(&mut m);
            m.pending.insert(lba + i as u64, chunk.try_into().unwrap());
            m.writes += 1;
        }
        Ok(())
    }
    fn flush(&mut self) -> Result<()> {
        let mut m = self.0.borrow_mut();
        Self::point(&mut m);
        let pending = core::mem::take(&mut m.pending);
        m.durable.extend(pending);
        Ok(())
    }
}

fn fat(d: Disk) -> fatfs::fat::Fat<fatfs::Part<Disk>> {
    match fatfs::Volume::open(d).unwrap() {
        fatfs::Volume::Fat(f) => f,
        _ => unreachable!(),
    }
}
fn flash(tag: u8) -> Vec<u8> {
    let mut bytes = std::vec![0xff; 128 << 10];
    bytes[0] = tag;
    bytes
}
#[test]
fn flash_save_and_undo_survive_each_sector_and_barrier_then_another_update() {
    let disk = Disk::formatted();
    let old = flash(1);
    let new = flash(2);
    let old_record = crate::radios::encode_flash(&old, "synthetic", 1);
    let new_record = crate::radios::encode_flash(&new, "synthetic", 2);
    crate::radios::save_flash(disk.clone(), "ic705", &old, "synthetic", 1).unwrap();
    disk.cuts(
        |d| crate::radios::save_flash(d, "ic705", &new, "synthetic", 2).unwrap(),
        |d| {
            let got = d.bytes("radios/ic705.flash").unwrap();
            assert!(got == old_record || got == new_record);
            // A subsequent save must not free a chain still referenced by current.
            crate::radios::save_flash(d.clone(), "ic705", &flash(3), "synthetic", 3).unwrap();
            assert_eq!(d.bytes("radios/ic705.flash.prev").unwrap(), got);
        },
    );
    crate::radios::save_flash(disk.clone(), "ic705", &new, "synthetic", 2).unwrap();
    disk.cuts(
        |d| {
            crate::radios::undo_flash(d, "ic705").unwrap();
        },
        |d| {
            let got = d.bytes("radios/ic705.flash").unwrap();
            assert!(got == old_record || got == new_record);
            crate::radios::save_flash(d.clone(), "ic705", &flash(3), "synthetic", 3).unwrap();
            assert_eq!(d.bytes("radios/ic705.flash.prev").unwrap(), got);
        },
    );
}
#[test]
fn unchanged_settings_issue_no_sector_writes() {
    let disk = Disk::formatted();
    let cfg = cardstore::settings::Settings::default();
    crate::radios::host_save(disk.clone(), &cfg).unwrap();
    let before = disk.0.borrow().writes;
    crate::radios::host_save(disk.clone(), &cfg).unwrap();
    assert_eq!(disk.0.borrow().writes, before);
}
#[test]
fn verified_settings_are_old_or_new_with_volatile_write_cache() {
    let disk = Disk::formatted();
    let old = cardstore::settings::Settings::default();
    let mut new = old;
    new.volume = 17;
    crate::radios::host_save(disk.clone(), &old).unwrap();
    disk.cuts(
        |d| crate::radios::host_save(d, &new).unwrap(),
        |d| {
            let got = crate::radios::host_load(d).unwrap().unwrap();
            assert!(got == old || got == new);
        },
    );
}

#[cfg(feature = "pidebug")]
#[test]
fn debug_config_and_rotation_are_bounded_at_every_cut_including_retry() {
    let disk = Disk::formatted();
    let old = b"debug sample 0 off\n";
    let new = b"debug sample 0 on\n";
    crate::debug::config_store(disk.clone(), old).unwrap();
    disk.cuts(
        |d| crate::debug::config_store(d, new).unwrap(),
        |d| {
            let got = d.bytes("debug/config.txt").unwrap();
            assert!(got == old || got == new);
        },
    );
    // Fill both guests' independent retention sets, then cross the cap.
    for id in 0..2 {
        for n in 0..crate::debug::DUMP_FILES {
            crate::debug::persist(disk.clone(), id, &[n as u8; 513]).unwrap();
        }
    }
    let check = |d: Disk| {
        let entries = fat(d.clone()).read_dir("debug/dumps").unwrap();
        for id in 0..2 {
            let names: Vec<_> = entries
                .iter()
                .filter(|e| e.name.starts_with(&std::format!("g{id}-")))
                .collect();
            assert!(names.len() <= crate::debug::DUMP_FILES);
            for e in names {
                assert!(e.size <= crate::debug::DUMP_SIZE as u64);
                let got = d.bytes(&std::format!("debug/dumps/{}", e.name)).unwrap();
                assert!(
                    got == std::vec![99; 513]
                        || (got.len() == 513 && got.iter().all(|v| *v == got[0]))
                );
            }
        }
    };
    disk.cuts(
        |d| {
            crate::debug::persist(d, 0, &[99; 513]).unwrap();
        },
        |d| {
            check(d.clone());
            // Restart and fill again: rotation cannot grow after repeated cuts.
            crate::debug::persist(d.clone(), 0, &[99; 513]).unwrap();
            check(d);
        },
    );
}

#[test]
fn reset_is_completed_before_credentials_or_settings_can_be_loaded() {
    let disk = Disk::formatted();
    let cfg = cardstore::settings::Settings::default();
    crate::radios::host_save(disk.clone(), &cfg).unwrap();
    crate::radios::save_rsba1(disk.clone(), "synthetic", "credentials").unwrap();
    let login = crate::radios::load_rsba1(disk.clone())
        .unwrap()
        .unwrap()
        .record();
    disk.cuts(
        |d| crate::radios::reset_host(d).unwrap(),
        |d| {
            // Loading host state recovers a committed reset, before either load
            // can expose a mixture of reset and pre-reset settings.
            match crate::radios::host_load(d.clone()).unwrap() {
                Some(got) => {
                    assert!(got == cfg);
                    assert_eq!(
                        crate::radios::load_rsba1(d).unwrap().unwrap().record(),
                        login
                    );
                }
                None => assert!(crate::radios::load_rsba1(d).unwrap().is_none()),
            }
        },
    );
}

impl cardstore::ops::Disk for Disk {
    fn sectors(&self) -> u64 {
        BlockDevice::sectors(self)
    }
    fn read(&mut self, lba: u64, b: &mut [u8]) -> core::result::Result<(), &'static str> {
        BlockDevice::read(self, lba, b).map_err(Error::describe)
    }
    fn write(&mut self, lba: u64, b: &[u8]) -> core::result::Result<(), &'static str> {
        BlockDevice::write(self, lba, b).map_err(Error::describe)
    }
    fn flush(&mut self) -> core::result::Result<(), &'static str> {
        BlockDevice::flush(self).map_err(Error::describe)
    }
}
fn raw_card() -> Disk {
    use cardstore::{bootstate as b, store};
    let mut disk = Disk::default();
    let mut mbr = [0; SECTOR];
    mbr[482] = b::PART_TYPE;
    mbr[486..490].copy_from_slice(&2048u32.to_le_bytes());
    mbr[490..494].copy_from_slice(&(b::PART_SECTORS as u32).to_le_bytes());
    mbr[510..].copy_from_slice(&[0x55, 0xaa]);
    BlockDevice::write(&mut disk, 0, &mbr).unwrap();
    let state = b::State {
        sequence: 0,
        active: 0,
        trying: None,
        attempts: 0,
        rolled_back: false,
        floor: 0,
    };
    BlockDevice::write(&mut disk, 2048, &state.encode()).unwrap();
    BlockDevice::write(
        &mut disk,
        2048 + b::slot_sector(0) + store::DIRECTORY[0],
        &store::Directory::EMPTY.encode(),
    )
    .unwrap();
    BlockDevice::flush(&mut disk).unwrap();
    disk
}
#[test]
fn raw_radio_replacement_and_eeprom_are_old_or_new_at_every_write() {
    use cardstore::ops;
    let base = raw_card();
    let old = cardstore::image::fixture(3072, 1);
    let new = cardstore::image::fixture(4096, 2);
    let mut card = ops::locate(&mut base.clone()).unwrap();
    ops::add_radio(
        &mut base.clone(),
        &mut card,
        "ic705",
        "synthetic",
        1024,
        &old,
        false,
    )
    .unwrap();
    let (mut to, _) = ops::saved_eeprom(&mut base.clone(), &card, 0, &mut [0; 1024]).unwrap();
    ops::save_eeprom(&mut base.clone(), &mut to, &[1; 1024]).unwrap();
    base.cuts(
        |mut d| {
            let mut c = ops::locate(&mut d).unwrap();
            ops::add_radio(&mut d, &mut c, "ic705", "synthetic", 1024, &new, false).unwrap();
        },
        |mut d| {
            let c = ops::locate(&mut d).unwrap();
            let index = c.directory.unwrap().1.find("ic705").unwrap();
            let mut bytes = std::vec![0; 8192];
            let len = ops::read_image(&mut d, &c, index, &mut bytes).unwrap();
            assert!(bytes[..len] == old || bytes[..len] == new);
            let mut eep = [0; 1024];
            assert_eq!(
                ops::saved_eeprom(&mut d, &c, index, &mut eep).unwrap().1,
                Some(1024)
            );
            assert_eq!(eep, [1; 1024]);
        },
    );
    base.cuts(
        |mut d| {
            let mut target = to;
            ops::save_eeprom(&mut d, &mut target, &[2; 1024]).unwrap();
        },
        |mut d| {
            let c = ops::locate(&mut d).unwrap();
            let mut eep = [0; 1024];
            assert_eq!(
                ops::saved_eeprom(&mut d, &c, 0, &mut eep).unwrap().1,
                Some(1024)
            );
            assert!(eep == [1; 1024] || eep == [2; 1024]);
        },
    );
}

fn program_card() -> Disk {
    let disk = Disk::formatted();
    let mut f = fat(disk.clone());
    f.write_verified(
        "config.txt",
        b"kernel=boot0.img\ninitramfs program.zos 0x08000000\n",
    )
    .unwrap();
    f.write_verified("boot0.img", b"unchanged synthetic bootloader")
        .unwrap();
    f.write_verified(
        "program.zos",
        &zboot_slots::slots::frame(&[1; 1024]).unwrap(),
    )
    .unwrap();
    disk
}
/// The same state machine zboot uses, without hardware or firmware. Returns a
/// verified bootable payload and publishes a trial attempt before returning.
fn boot(disk: Disk) -> Vec<u8> {
    use zboot_slots::{
        HEADER_LEN,
        slots::{self, Plan, Sd},
    };
    let mut sd = Sd::open(disk).unwrap();
    let frame = sd.read("program.zos").unwrap();
    let image = slots::frame_image(&frame).unwrap();
    let stored = sd.state().unwrap();
    let frame = match slots::plan(stored.map(|s| s.state), Some(image)) {
        Plan::Staged => frame,
        Plan::Trial(next) | Plan::Unfinished(next) => {
            sd.save(&stored.unwrap(), next).unwrap();
            frame
        }
        Plan::Rollback => sd.roll_back(&stored.unwrap()).unwrap().1,
    };
    slots::frame_image(&frame).unwrap();
    frame[HEADER_LEN..].to_vec()
}
#[test]
fn install_attempt_confirmation_and_rollback_survive_every_sector_and_flush() {
    use zboot_slots::slots::{self, Sd};
    let disk = program_card();
    let frame = slots::frame(&[2; 1536]).unwrap();
    let loader = disk.bytes("boot0.img").unwrap();
    let config = disk.bytes("config.txt").unwrap();
    disk.cuts(
        |d| {
            Sd::open(d).unwrap().install(&frame).unwrap();
        },
        |d| {
            assert_eq!(d.bytes("boot0.img").unwrap(), loader);
            assert_eq!(d.bytes("config.txt").unwrap(), config);
            let ran = boot(d.clone());
            assert!(ran == [1; 1024] || ran == [2; 1536]);
            // Without confirmation the next reset must always recover the old one.
            assert_eq!(boot(d), [1; 1024]);
        },
    );
    Sd::open(disk.clone()).unwrap().install(&frame).unwrap();
    disk.cuts(
        |d| {
            assert_eq!(boot(d), [2; 1536]);
        },
        |d| {
            let ran = boot(d);
            assert!(ran == [1; 1024] || ran == [2; 1536]);
        },
    );
    assert_eq!(boot(disk.clone()), [2; 1536]);
    let sequence = Sd::open(disk.clone())
        .unwrap()
        .state()
        .unwrap()
        .unwrap()
        .state
        .sequence;
    disk.cuts(
        |d| {
            assert!(Sd::open(d).unwrap().confirm(sequence).unwrap());
        },
        |d| {
            let ran = boot(d.clone());
            assert!(ran == [1; 1024] || ran == [2; 1536]);
            assert_eq!(boot(d), ran); // a confirmed install stays; otherwise old stays
        },
    );
    disk.cuts(
        |d| {
            let mut sd = Sd::open(d).unwrap();
            let s = sd.state().unwrap().unwrap();
            sd.roll_back(&s).unwrap();
        },
        |d| {
            assert_eq!(boot(d), [1; 1024]);
        },
    );
    // Alternating state sectors also tolerate a torn write at every byte,
    // unlike FAT directory publication, which requires atomic sectors.
    let complete = disk.fork();
    Sd::open(complete.clone())
        .unwrap()
        .confirm(sequence)
        .unwrap();
    let before = disk.0.borrow().durable.clone();
    let after = complete.0.borrow().durable.clone();
    let changed: Vec<_> = after
        .iter()
        .filter(|(lba, bytes)| before.get(lba) != Some(*bytes))
        .collect();
    assert_eq!(changed.len(), 1);
    let (&lba, new) = changed[0];
    for prefix in 0..=SECTOR {
        let torn = disk.fork();
        let mut sector = before[&lba];
        sector[..prefix].copy_from_slice(&new[..prefix]);
        torn.0.borrow_mut().durable.insert(lba, sector);
        let mut sd = Sd::open(torn.clone()).unwrap();
        assert!(sd.state().unwrap().is_some());
        let ran = boot(torn);
        assert!(ran == [1; 1024] || ran == [2; 1536]);
    }
}

#[test]
fn torn_raw_directory_and_eeprom_commit_records_preserve_a_complete_generation() {
    use cardstore::ops;
    let disk = raw_card();
    let old = cardstore::image::fixture(3072, 4);
    let new = cardstore::image::fixture(4096, 5);
    let mut c = ops::locate(&mut disk.clone()).unwrap();
    ops::add_radio(
        &mut disk.clone(),
        &mut c,
        "ic705",
        "synthetic",
        1024,
        &old,
        false,
    )
    .unwrap();
    let (mut to, _) = ops::saved_eeprom(&mut disk.clone(), &c, 0, &mut [0; 1024]).unwrap();
    ops::save_eeprom(&mut disk.clone(), &mut to, &[1; 1024]).unwrap();
    for directory in [false, true] {
        let complete = disk.fork();
        if directory {
            ops::add_radio(
                &mut complete.clone(),
                &mut c,
                "ic705",
                "synthetic",
                1024,
                &new,
                false,
            )
            .unwrap();
        } else {
            ops::save_eeprom(&mut complete.clone(), &mut to, &[2; 1024]).unwrap();
        }
        let before = disk.0.borrow().durable.clone();
        let after = complete.0.borrow().durable.clone();
        let magic: &[u8] = if directory {
            b"IHVSTOR\x01"
        } else {
            b"IHVSAVE\x01"
        };
        let commits: Vec<_> = after
            .iter()
            .filter(|(lba, bytes)| bytes.starts_with(magic) && before.get(lba) != Some(*bytes))
            .collect();
        assert_eq!(commits.len(), 1);
        let (&lba, committed) = commits[0];
        for prefix in 0..=SECTOR {
            // All staged data may be durable, with only the final record torn.
            let torn = complete.fork();
            let mut bytes = before.get(&lba).copied().unwrap_or([0; SECTOR]);
            bytes[..prefix].copy_from_slice(&committed[..prefix]);
            torn.0.borrow_mut().durable.insert(lba, bytes);
            let mut d = torn;
            let c = ops::locate(&mut d).unwrap();
            let i = c.directory.unwrap().1.find("ic705").unwrap();
            let mut image = std::vec![0; 8192];
            let len = ops::read_image(&mut d, &c, i, &mut image).unwrap();
            assert!(image[..len] == old || image[..len] == new);
            let mut eep = [0; 1024];
            assert_eq!(
                ops::saved_eeprom(&mut d, &c, i, &mut eep).unwrap().1,
                Some(1024)
            );
            assert!(eep == [1; 1024] || eep == [2; 1024]);
        }
    }
}

#[test]
fn undo_to_image_cannot_resurrect_an_independent_legacy_staging_file() {
    let disk = Disk::formatted();
    let current = crate::radios::encode_flash(&flash(1), "synthetic", 1);
    let stale = crate::radios::encode_flash(&flash(2), "synthetic", 2);
    let mut fs = fat(disk.clone());
    fs.mkdir("radios").unwrap();
    fs.write_verified("radios/ic705.flash", &current).unwrap();
    fs.write_verified("radios/ic705.flash.new", &stale).unwrap();
    disk.cuts(|d| { crate::radios::undo_flash(d, "ic705").unwrap(); }, |d| {
        if let Some(got) = d.bytes("radios/ic705.flash") {
            assert_eq!(got, current);
        } else {
            assert!(d.bytes("radios/ic705.flash.new").is_none());
        }
    });
}

#[test]
fn streamed_radio_replacement_survives_every_sector_and_durability_barrier() {
    let disk=Disk::formatted();
    let old=cardstore::image::fixture(5000,1);
    let new=cardstore::image::fixture(7000,2);
    crate::radios::put(disk.clone(),"ic705",&old).unwrap();
    disk.cuts(|d| {
        crate::radios::put_stream(d,"ic705",new.len(),|off,b| {
            b.copy_from_slice(&new[off..off+b.len()]);Ok(())
        }).unwrap();
    },|d| {
        let got=d.bytes("radios/ic705.img").unwrap();
        assert!(got==old||got==new);
        crate::radios::put(d.clone(),"ic705",&new).unwrap();
        assert_eq!(d.bytes("radios/ic705.img").unwrap(),new);
    });
}
