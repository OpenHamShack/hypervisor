//! Production writer/selector regressions on a sparse card, with physical
//! sector tears, I/O errors, volatile cache loss and process death. No firmware.
use fatfs::{
    BlockDevice, Error, SECTOR, Volume,
    card::Card,
    layout::{Extent, Layout},
};
use std::{cell::RefCell, collections::BTreeMap, rc::Rc, vec::Vec};
use zboot_slots::{
    Source,
    fixed::{Bank, State},
    slots::{Image, frame},
};
#[derive(Clone, Copy, Debug)]
enum Fault {
    IoBefore,
    IoAfter,
    PowerNone,
    PowerAll,
    Torn,
}
#[derive(Clone, Default)]
struct Media {
    durable: BTreeMap<u64, [u8; SECTOR]>,
    pending: BTreeMap<u64, [u8; SECTOR]>,
    events: usize,
    cut: Option<(usize, Fault)>,
    failed: bool,
    late_writes: usize,
}
#[derive(Clone, Default)]
struct Disk(Rc<RefCell<Media>>);
fn insert(map: &mut BTreeMap<u64, [u8; SECTOR]>, at: u64, b: [u8; SECTOR]) {
    if b == [0; SECTOR] {
        map.remove(&at);
    } else {
        map.insert(at, b);
    }
}
impl Disk {
    fn fork(&self) -> Self {
        let mut m = self.0.borrow().clone();
        m.pending.clear();
        m.events = 0;
        m.cut = None;
        m.failed = false;
        m.late_writes = 0;
        Self(Rc::new(RefCell::new(m)))
    }
    fn reboot(&self) {
        let mut m = self.0.borrow_mut();
        m.pending.clear();
        m.cut = None;
        m.failed = false;
    }
    fn region(&self, e: Extent) -> BTreeMap<u64, [u8; SECTOR]> {
        self.0
            .borrow()
            .durable
            .range(e.first..e.first + e.count)
            .map(|(&k, &v)| (k, v))
            .collect()
    }
    fn point(m: &mut Media, write: Option<(u64, &[u8])>) -> fatfs::Result<()> {
        if m.failed {
            m.late_writes += 1;
        }
        let event = m.events;
        m.events += 1;
        let Some((cut, fault)) = m.cut else {
            return Ok(());
        };
        if cut != event {
            return Ok(());
        }
        m.failed = true;
        match fault {
            Fault::IoBefore => return Err(Error::Io),
            Fault::IoAfter | Fault::PowerAll | Fault::Torn => {
                let pending = core::mem::take(&mut m.pending);
                for (lba, b) in pending {
                    insert(&mut m.durable, lba, b);
                }
                if let Some((at, b)) = write {
                    let mut sector = m.durable.get(&at).copied().unwrap_or([0; SECTOR]);
                    let n = if matches!(fault, Fault::Torn) {
                        173
                    } else {
                        SECTOR
                    };
                    sector[..n].copy_from_slice(&b[..n]);
                    insert(&mut m.durable, at, sector);
                }
                if matches!(fault, Fault::IoAfter) {
                    return Err(Error::Io);
                }
            }
            Fault::PowerNone => m.pending.clear(),
        }
        std::panic::panic_any("power lost")
    }
    fn image() -> (Self, Layout, Vec<u8>, Vec<u8>) {
        let mut d = Self::default();
        let boot = Extent {
            first: 2048,
            count: 80 * 1024,
        };
        let data = Extent {
            first: boot.first + boot.count,
            count: 80 * 1024,
        };
        let journal = Extent {
            first: data.first + data.count,
            count: 4096,
        };
        let current = cardstore::image::fixture(4128, 1);
        let recovery = cardstore::image::fixture(4128, 9);
        let l = Layout {
            id: 0x123456789,
            boot,
            data,
            journal,
            slots: [
                Extent {
                    first: boot.first + 8192,
                    count: 256,
                },
                Extent {
                    first: boot.first + 8448,
                    count: 256,
                },
            ],
            recovery: Extent {
                first: boot.first + 9000,
                count: 16,
            },
            state: Extent {
                first: boot.first + 9216,
                count: 2,
            },
            recovery_len: recovery.len() as u32,
            recovery_crc: fatfs::crc::crc32(&recovery),
        };
        let mut m = [0; SECTOR];
        for (i, (e, ty)) in [(boot, 0x0c), (data, 0x0c), (journal, 0xda)]
            .iter()
            .enumerate()
        {
            let at = 446 + i * 16;
            m[at + 4] = *ty;
            m[at + 8..at + 12].copy_from_slice(&(e.first as u32).to_le_bytes());
            m[at + 12..at + 16].copy_from_slice(&(e.count as u32).to_le_bytes());
        }
        m[510..].copy_from_slice(&[0x55, 0xaa]);
        d.write(0, &m).unwrap();
        for e in [boot, data] {
            let mut o = fatfs::format::Options::for_size(e.count);
            o.spc = 1;
            o.hidden = e.first as u32;
            fatfs::format::format(
                &mut fatfs::Part {
                    dev: d.clone(),
                    first: e.first,
                    count: e.count,
                },
                &o,
            )
            .unwrap();
        }
        for at in [1, 2] {
            d.write(at, &l.encode()).unwrap();
        }
        for at in [journal.first, journal.first + 1] {
            d.write(at, &fatfs::card::empty_journal()).unwrap();
        }
        let state = State::initial(Image {
            len: current.len() as u32,
            crc: fatfs::crc::crc32(&current),
        })
        .encode();
        for at in [l.state.first, l.state.first + 1] {
            d.write(at, &state).unwrap();
        }
        for (e, b) in [
            (l.slots[0], frame(&current).unwrap()),
            (l.recovery, frame(&recovery).unwrap()),
        ] {
            for (i, part) in b.chunks(SECTOR).enumerate() {
                let mut b = [0; SECTOR];
                b[..part.len()].copy_from_slice(part);
                d.write(e.first + i as u64, &b).unwrap();
            }
        }
        d.flush().unwrap();
        (d, l, current, recovery)
    }
}
impl BlockDevice for Disk {
    fn sectors(&self) -> u64 {
        1 << 20
    }
    fn read(&mut self, lba: u64, b: &mut [u8]) -> fatfs::Result<()> {
        if !b.len().is_multiple_of(SECTOR)
            || lba
                .checked_add((b.len() / SECTOR) as u64)
                .is_none_or(|n| n > self.sectors())
        {
            return Err(Error::Io);
        }
        let m = self.0.borrow();
        for (i, part) in b.chunks_exact_mut(SECTOR).enumerate() {
            part.copy_from_slice(
                m.pending
                    .get(&(lba + i as u64))
                    .or_else(|| m.durable.get(&(lba + i as u64)))
                    .unwrap_or(&[0; SECTOR]),
            );
        }
        Ok(())
    }
    fn write(&mut self, lba: u64, b: &[u8]) -> fatfs::Result<()> {
        let mut m = self.0.borrow_mut();
        for (i, part) in b.chunks_exact(SECTOR).enumerate() {
            let at = lba + i as u64;
            Self::point(&mut m, Some((at, part)))?;
            m.pending.insert(at, part.try_into().unwrap());
        }
        Ok(())
    }
    fn flush(&mut self) -> fatfs::Result<()> {
        let mut m = self.0.borrow_mut();
        Self::point(&mut m, None)?;
        let pending = core::mem::take(&mut m.pending);
        for (k, v) in pending {
            insert(&mut m.durable, k, v);
        }
        Ok(())
    }
}
fn boot(d: &Disk) -> (Source, Vec<u8>, u64) {
    let mut out = Vec::new();
    let h = Bank::open(d.clone())
        .unwrap()
        .boot(|off, b| {
            out.resize((off + b.len()).max(out.len()), 0);
            out[off..off + b.len()].copy_from_slice(b);
            Ok(())
        })
        .unwrap();
    {
        if let Ok(l) = cardstore::image::Layout::decode(&out) {
            out.truncate(l.len);
        }
        (h.source, out, h.sequence)
    }
}
fn read<D: BlockDevice>(d: &mut D, path: &str) -> Vec<u8> {
    Volume::open_data(d).unwrap().read(path, 1 << 20).unwrap()
}
fn upload(
    d: &mut Card<Disk>,
    target: crate::upload::Target<'_>,
    bytes: &[u8],
) -> Result<(), &'static str> {
    let mut at = 0;
    let mut staging = std::vec![0;bytes.len()];
    let (_, r) = unsafe {
        crate::card_io::with(
            |b| {
                let n = b.len().min(bytes.len() - at);
                b[..n].copy_from_slice(&bytes[at..at + n]);
                at += n;
                Ok(n)
            },
            || {
                crate::upload::put_target(
                    d,
                    target,
                    bytes.len(),
                    fatfs::crc::crc32(bytes),
                    &mut staging,
                    || 0,
                )
            },
        )
    };
    assert!(staging.iter().all(|&b| b == 0));
    r
}
/// Every physical write AND barrier, with both failure return and abrupt
/// termination (including a partial sector). No failure is injected during the
/// subsequent reboot unless the test explicitly covers replay itself.
fn every_step(
    d: &Disk,
    op: impl Fn(&mut Card<Disk>) -> Result<(), &'static str>,
    check: impl Fn(&Disk),
) {
    let complete = d.fork();
    op(&mut Card::open(complete.clone()).unwrap()).unwrap();
    let events = complete.0.borrow().events;
    assert!(events > 0);
    for fault in [
        Fault::IoBefore,
        Fault::IoAfter,
        Fault::PowerNone,
        Fault::PowerAll,
        Fault::Torn,
    ] {
        for cut in 0..=events {
            let disk = d.fork();
            let mut card = Card::open(disk.clone()).unwrap();
            disk.0.borrow_mut().cut = Some((cut, fault));
            let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| op(&mut card)));
            if let Err(p) = result {
                assert_eq!(p.downcast_ref::<&str>(), Some(&"power lost"));
            } else if cut < events {
                assert!(result.unwrap().is_err(), "{fault:?} at {cut}/{events}");
                assert!(card.locked());
                let writes = disk.0.borrow().events;
                let _ = crate::radios::host_save(
                    &mut card,
                    &cardstore::settings::Settings {
                        volume: 33,
                        ..Default::default()
                    },
                );
                assert_eq!(writes, disk.0.borrow().events, "write after error");
                assert_eq!(disk.0.borrow().late_writes, 0);
            }
            disk.reboot();
            check(&disk);
        }
    }
}
#[test]
fn data_operations_never_change_any_boot_byte_and_replay_keeps_unrelated_files() {
    let (d, l, current, _) = Disk::image();
    let old = cardstore::image::fixture(4128, 2);
    let new = cardstore::image::fixture((64 << 10) + 512, 3);
    let mut card = Card::open(d.clone()).unwrap();
    crate::radios::put(&mut card, "ic7300", &old).unwrap();
    crate::radios::host_save(&mut card, &Default::default()).unwrap();
    upload(
        &mut card,
        crate::upload::Target::Config,
        b"debug sample 0 off\n",
    )
    .unwrap();
    let protected = d.region(Extent {
        first: 0,
        count: l.boot.end().unwrap(),
    });
    let settings = read(&mut card, cardstore::settings::PATH);
    every_step(
        &d,
        |c| upload(c, crate::upload::Target::Image("ic7300"), &new),
        |disk| {
            assert_eq!(
                protected,
                disk.region(Extent {
                    first: 0,
                    count: l.boot.end().unwrap()
                })
            );
            assert_eq!(boot(disk).1, current);
            let mut c = Card::open(disk.clone()).unwrap();
            let got = read(&mut c, "radios/ic7300.img");
            assert!(got == old || got == new);
            assert_eq!(read(&mut c, cardstore::settings::PATH), settings);
            assert_eq!(read(&mut c, "debug/config.txt"), b"debug sample 0 off\n");
        },
    );
    let changed = cardstore::settings::Settings {
        volume: 17,
        ..Default::default()
    };
    every_step(
        &d,
        |c| crate::radios::host_save(c, &changed),
        |disk| {
            assert_eq!(
                protected,
                disk.region(Extent {
                    first: 0,
                    count: l.boot.end().unwrap()
                })
            );
            assert_eq!(boot(disk).1, current);
            let mut c = Card::open(disk.clone()).unwrap();
            let s = crate::radios::host_load(&mut c).unwrap().unwrap();
            assert!(s == changed || s == Default::default());
            assert_eq!(read(&mut c, "radios/ic7300.img"), old);
        },
    );
    every_step(
        &d,
        |c| upload(c, crate::upload::Target::Config, b"debug sample 0 on\n"),
        |disk| {
            assert_eq!(
                protected,
                disk.region(Extent {
                    first: 0,
                    count: l.boot.end().unwrap()
                })
            );
            assert_eq!(boot(disk).1, current);
            let mut c = Card::open(disk.clone()).unwrap();
            let b = read(&mut c, "debug/config.txt");
            assert!(b == b"debug sample 0 off\n" || b == b"debug sample 0 on\n");
            assert_eq!(read(&mut c, "radios/ic7300.img"), old);
            assert_eq!(read(&mut c, cardstore::settings::PATH), settings);
        },
    );
}
#[test]
fn install_tears_never_touch_firmware_confirmed_or_recovery_and_boot_a_picker() {
    let (d, l, old, recovery) = Disk::image();
    let new = cardstore::image::fixture(5168, 3);
    let confirmed = d.region(l.slots[0]);
    let rescue = d.region(l.recovery);
    let metadata = d.region(Extent {
        first: l.boot.first,
        count: 8192,
    });
    every_step(
        &d,
        |c| crate::cardinstall::install(c, &new).map(|_| ()),
        |disk| {
            assert_eq!(disk.region(l.slots[0]), confirmed);
            assert_eq!(disk.region(l.recovery), rescue);
            assert_eq!(
                disk.region(Extent {
                    first: l.boot.first,
                    count: 8192
                }),
                metadata
            );
            let (source, bytes, _) = boot(disk);
            assert!(bytes == old || bytes == new || bytes == recovery);
            if source == Source::Trial {
                assert_eq!(boot(disk).1, old);
            }
        },
    );
}
#[test]
fn confirmed_history_duplicates_failures_and_both_bad_reach_recovery() {
    let (d, l, old, recovery) = Disk::image();
    let new = cardstore::image::fixture(5168, 3);
    let mut c = Card::open(d.clone()).unwrap();
    crate::cardinstall::install(&mut c, &new).unwrap();
    assert!(crate::cardinstall::install(&mut c, &old).is_err());
    let (_, ran, seq) = boot(&d);
    assert_eq!(ran, new);
    assert!(crate::cardinstall::confirm(&mut c, seq).unwrap());
    let before = d.region(l.boot);
    let events = d.0.borrow().events;
    crate::cardinstall::install(&mut c, &new).unwrap();
    assert_eq!(events, d.0.borrow().events);
    assert_eq!(before, d.region(l.boot));
    assert_eq!(
        Bank::open(d.clone()).unwrap().state().unwrap().state.images[0],
        Image {
            len: old.len() as u32,
            crc: fatfs::crc::crc32(&old)
        }
    );
    // Corrupt only current, then both: preceding confirmed, then immutable rescue.
    let mut raw = d.clone();
    raw.write(l.slots[1].first, &[0x5a; 512]).unwrap();
    raw.flush().unwrap();
    assert_eq!(boot(&d).1, old);
    raw.write(l.slots[0].first, &[0x5a; 512]).unwrap();
    raw.flush().unwrap();
    let (source, ran, _) = boot(&d);
    assert_eq!(source, Source::Recovery);
    assert_eq!(ran, recovery);
}
#[test]
fn protected_sectors_and_legacy_cards_are_read_only_and_read_errors_latch() {
    let (d, l, _, _) = Disk::image();
    let mut c = Card::open(d.clone()).unwrap();
    let before = d.0.borrow().events;
    for at in [
        0,
        1,
        2,
        l.boot.first,
        l.state.first,
        l.slots[0].first,
        l.recovery.first,
        l.journal.first,
    ] {
        assert_eq!(c.write(at, &[0; 512]), Err(Error::ReadOnly));
    }
    for at in [0, 1, l.boot.first, l.data.first, l.recovery.first] {
        assert_eq!(c.boot_write(at, &[0; 512]), Err(Error::ReadOnly));
    }
    assert_eq!(before, d.0.borrow().events);
    let mut legacy = d.clone();
    legacy.write(1, &[0; 512]).unwrap();
    legacy.write(2, &[0; 512]).unwrap();
    legacy.flush().unwrap();
    let mut card = Card::open(legacy).unwrap();
    assert_eq!(card.write(l.boot.first, &[0; 512]), Err(Error::ReadOnly));
    let mut c = Card::open(d.clone()).unwrap();
    assert_eq!(c.read(u64::MAX, &mut [0; 512]), Err(Error::Io));
    assert!(c.locked());
    assert_eq!(c.write(l.data.first, &[0; 512]), Err(Error::WriteLocked));
}
#[test]
fn replay_is_idempotent_after_another_cut_at_every_recovery_write() {
    let (d, l, old, _) = Disk::image();
    let mut c = Card::open(d.clone()).unwrap();
    c.begin_transaction().unwrap();
    c.write(l.data.first + 30, &[0x77; 512]).unwrap();
    drop(c);
    d.reboot();
    let snapshot = d.fork();
    let complete = snapshot.fork();
    Card::open(complete.clone()).unwrap();
    let events = complete.0.borrow().events;
    for fault in [
        Fault::IoBefore,
        Fault::IoAfter,
        Fault::PowerNone,
        Fault::PowerAll,
        Fault::Torn,
    ] {
        for cut in 0..events {
            let disk = snapshot.fork();
            disk.0.borrow_mut().cut = Some((cut, fault));
            let r =
                std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| Card::open(disk.clone())));
            if let Err(p) = r {
                assert_eq!(p.downcast_ref::<&str>(), Some(&"power lost"));
            }
            disk.reboot();
            Card::open(disk.clone()).unwrap();
            let mut b = [0; 512];
            disk.clone().read(l.data.first + 30, &mut b).unwrap();
            assert_eq!(b, [0; 512]);
            assert_eq!(boot(&disk).1, old);
        }
    }
}
#[test]
fn network_mode_does_not_even_replay_or_mark_a_pristine_card() {
    let (d, l, old, _) = Disk::image();
    let before = d.region(Extent {
        first: 0,
        count: 1 << 20,
    });
    let mut c = Card::read_only(d.clone()).unwrap();
    assert!(crate::cardinstall::install(&mut c, &cardstore::image::fixture(5168, 2)).is_err());
    assert!(crate::radios::host_save(&mut c, &Default::default()).is_err());
    assert_eq!(
        before,
        d.region(Extent {
            first: 0,
            count: 1 << 20
        })
    );
    assert_eq!(boot(&d).1, old);
    assert!(l.id != 0);
}

#[test]
fn usb_trial_is_one_ram_handover_and_power_loss_returns_confirmed() {
    let (d, _, old, _) = Disk::image();
    let new = cardstore::image::fixture(5168, 4);
    every_step(
        &d,
        |c| Bank::open(c)?.install_external(&new).map(|_| ()),
        |disk| {
            // With no matching RAM mailbox, even a complete USB install boots the
            // confirmed image. A power loss before handover is a safe false rollback.
            assert_eq!(boot(disk).1, old);
        },
    );
    let mut c = Card::open(d.clone()).unwrap();
    let mut bank = Bank::open(&mut c).unwrap();
    bank.install_external(&new).unwrap();
    assert!(
        bank.external_handoff(Image {
            len: old.len() as u32,
            crc: fatfs::crc::crc32(&old)
        })
        .unwrap()
        .is_none()
    );
    let h = bank
        .external_handoff(Image {
            len: new.len() as u32,
            crc: fatfs::crc::crc32(&new),
        })
        .unwrap()
        .unwrap();
    assert_eq!(h.source, Source::Trial);
    assert!(bank.confirm(h.sequence).unwrap());
    assert_eq!(boot(&d).1, new);
}

#[test]
fn full_journal_refuses_before_overwrite_and_reboot_undoes_every_sector() {
    let (d, mut l, old, _) = Disk::image();
    l.journal.count = 8;
    let mut mbr = [0; 512];
    d.clone().read(0, &mut mbr).unwrap();
    mbr[490..494].copy_from_slice(&8u32.to_le_bytes());
    d.clone().write(0, &mbr).unwrap();
    for at in [1, 2] {
        d.clone().write(at, &l.encode()).unwrap();
    }
    d.clone().flush().unwrap();
    let mut c = Card::open(d.clone()).unwrap();
    c.begin_transaction().unwrap();
    assert_eq!(
        c.write(l.data.first + 50, &[0x77; 2048]),
        Err(Error::JournalFull)
    );
    assert!(c.locked());
    drop(c);
    d.reboot();
    Card::open(d.clone()).unwrap();
    let mut b = [0; 2048];
    d.clone().read(l.data.first + 50, &mut b).unwrap();
    assert_eq!(b, [0; 2048]);
    assert_eq!(boot(&d).1, old);
}

#[test]
fn confirmation_marker_and_boot_attempt_cuts_leave_confirmed_or_trial_picker() {
    let (d, l, old, _) = Disk::image();
    let new = cardstore::image::fixture(5168, 5);
    crate::cardinstall::install(&mut Card::open(d.clone()).unwrap(), &new).unwrap();
    let pending = d.fork();
    let (_, _, sequence) = boot(&d);
    let attempted = d.fork();
    let firmware = attempted.region(Extent {
        first: 0,
        count: l.slots[0].first,
    });
    every_step(
        &attempted,
        |c| crate::cardinstall::confirm(c, sequence).map(|_| ()),
        |disk| {
            assert_eq!(
                firmware,
                disk.region(Extent {
                    first: 0,
                    count: l.slots[0].first
                })
            );
            let (_, ran, _) = boot(disk);
            assert!(ran == old || ran == new);
        },
    );
    // The loader's first attempt is itself a marker write. On I/O refusal it
    // must run the confirmed picker in this invocation, without another reset.
    let complete = pending.fork();
    let mut card = Card::open(complete.clone()).unwrap();
    Bank::open(&mut card).unwrap().boot(|_, _| Ok(())).unwrap();
    let events = complete.0.borrow().events;
    for fault in [
        Fault::IoBefore,
        Fault::IoAfter,
        Fault::PowerNone,
        Fault::PowerAll,
        Fault::Torn,
    ] {
        for cut in 0..events {
            let disk = pending.fork();
            let mut c = Card::open(disk.clone()).unwrap();
            disk.0.borrow_mut().cut = Some((cut, fault));
            let mut out = Vec::new();
            let r = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                Bank::open(&mut c).unwrap().boot(|off, b| {
                    out.resize((off + b.len()).max(out.len()), 0);
                    out[off..off + b.len()].copy_from_slice(b);
                    Ok(())
                })
            }));
            match r {
                Ok(h) => {
                    let h = h.unwrap();
                    if h.source == Source::Card {
                        out.truncate(old.len());
                        assert_eq!(out, old);
                    } else {
                        assert_eq!(h.source, Source::Trial);
                        out.truncate(new.len());
                        assert_eq!(out, new);
                    }
                }
                Err(p) => assert_eq!(p.downcast_ref::<&str>(), Some(&"power lost")),
            }
            disk.reboot();
            let (_, ran, _) = boot(&disk);
            assert!(ran == old || ran == new);
        }
    }
}

#[test]
fn a_bad_trial_load_falls_back_immediately_and_invalid_markers_reach_recovery() {
    let (d, l, old, recovery) = Disk::image();
    let new = cardstore::image::fixture(5168, 8);
    crate::cardinstall::install(&mut Card::open(d.clone()).unwrap(), &new).unwrap();
    d.clone().write(l.slots[1].first, &[0x77; 512]).unwrap();
    d.clone().flush().unwrap();
    assert_eq!(boot(&d).1, old);
    d.clone().write(l.state.first, &[0x33; 1024]).unwrap();
    d.clone().flush().unwrap();
    let (source, ran, _) = boot(&d);
    assert_eq!(source, Source::Recovery);
    assert_eq!(ran, recovery);
}

#[test]
fn acknowledged_lost_writes_are_distinct_from_driver_errors_and_latch_all_writers() {
    struct Lost {
        disk: Disk,
        lba: u64,
    }
    impl BlockDevice for Lost {
        fn sectors(&self) -> u64 {
            self.disk.sectors()
        }
        fn read(&mut self, lba: u64, b: &mut [u8]) -> fatfs::Result<()> {
            self.disk.read(lba, b)
        }
        fn write(&mut self, lba: u64, b: &[u8]) -> fatfs::Result<()> {
            if lba == self.lba {
                Ok(())
            } else {
                self.disk.write(lba, b)
            }
        }
        fn flush(&mut self) -> fatfs::Result<()> {
            self.disk.flush()
        }
    }
    let (d, l, old, _) = Disk::image();
    let protected = d.region(l.boot);
    let mut c = Card::open(Lost {
        disk: d.clone(),
        lba: l.data.first + 50,
    })
    .unwrap();
    c.begin_transaction().unwrap();
    let error = c.write(l.data.first + 50, &[0x66; 512]).unwrap_err();
    assert_eq!(error, Error::Verify);
    assert!(error.describe().contains("read-back mismatch"));
    assert!(c.locked());
    assert!(
        crate::radios::host_save(&mut c, &Default::default())
            .unwrap_err()
            .contains("disabled until reboot")
    );
    assert_eq!(protected, d.region(l.boot));
    drop(c);
    d.reboot();
    Card::open(d.clone()).unwrap();
    assert_eq!(boot(&d).1, old);
    let mut c = Card::open(Lost {
        disk: d.clone(),
        lba: l.slots[1].first,
    })
    .unwrap();
    assert!(crate::cardinstall::install(&mut c, &cardstore::image::fixture(5168, 6)).is_err());
    assert!(c.locked());
    assert_eq!(boot(&d).1, old);
}

#[test]
fn enospc_after_metadata_eviction_aborts_without_lost_clusters() {
    let (d, mut l, old, _) = Disk::image();
    l.journal.count = 32768;
    let mut mbr = [0; 512];
    d.clone().read(0, &mut mbr).unwrap();
    mbr[490..494].copy_from_slice(&(l.journal.count as u32).to_le_bytes());
    d.clone().write(0, &mbr).unwrap();
    for at in [1, 2] {
        d.clone().write(at, &l.encode()).unwrap();
    }
    d.clone().flush().unwrap();
    let before = d.region(l.data);
    let mut c = Card::open(d.clone()).unwrap();
    let mut v = Volume::open_data(&mut c).unwrap();
    // Allocation alone exceeds the 64-sector metadata cache, then runs out of
    // clusters before any payload is published. The journal must undo the
    // evicted FAT sectors, not commit them as unreachable allocations.
    assert_eq!(
        v.write("too-big.bin", &std::vec![0;41<<20]),
        Err(Error::NoSpace)
    );
    drop(v);
    assert!(!c.locked());
    assert_eq!(before, d.region(l.data));
    assert_eq!(boot(&d).1, old);
}


#[test]
fn streamed_metadata_stays_deferred_through_journal_and_guard_adapters() {
    let (disk, layout, _, _) = Disk::image();
    let mut card = fatfs::write_guard::WriteGuard::new(Card::open(disk.clone()).unwrap());
    let old = cardstore::image::fixture(4128, 1);
    crate::radios::put(&mut card, "ic7300", &old).unwrap();
    let boot = disk.region(layout.boot);
    let allocated = disk.region(layout.data);
    let mut volume = Volume::open_data(&mut card).unwrap();
    let Volume::Fat(ref mut fat) = volume else { panic!() };
    let free = fat.free_bytes().unwrap();
    // >64 FAT32 sectors of allocation: cancellation at EOF must still leave
    // every previously allocated sector (including both FATs) untouched.
    let length = 5 << 20;
    assert_eq!(fat.write_stream_verified("radios/ic7300.img", length, |off, b| {
        if off == length {
            let media = disk.0.borrow();
            for (at, old) in &allocated {
                assert_eq!(media.durable.get(at), Some(old), "early metadata at {at}");
            }
            return Err(Error::Invalid);
        }
        b.fill(0x39);
        Ok(())
    }), Err(Error::Invalid));
    assert_eq!(fat.free_bytes().unwrap(), free);
    drop(volume);
    assert!(!card.locked());
    assert_eq!(read(&mut card, "radios/ic7300.img"), old);
    assert_eq!(disk.region(layout.boot), boot);
    // Explicit abort must reach the inner journal even through WriteGuard.
    let before = disk.region(layout.data);
    card.begin_transaction().unwrap();
    card.write(layout.data.first + 900, &[0x71; SECTOR]).unwrap();
    assert!(card.abort_transaction().unwrap());
    assert_eq!(disk.region(layout.data), before);
    card.verification_failed();
    assert!(card.locked());
    assert_eq!(card.boot_write(layout.state.first, &[0; SECTOR]), Err(Error::WriteLocked));
    assert_eq!(card.begin_transaction(), Err(Error::WriteLocked));
}
#[path="cardfsck_tests.rs"]
mod cardfsck;
// Exercise the real card clients through SCSI/BOT, not a direct disk shortcut.
mod usb_store {
    use super::*;
    use std::collections::VecDeque;
    use vl805::{msc::{self, Bot, Transport}, xhci::Error as UsbError};

    struct Wire {
        disk: Disk,
        replies: VecDeque<Vec<u8>>,
        output: Option<(u64, usize, u32)>,
    }
    impl Wire {
        fn status(&mut self, tag: u32) {
            let mut b = b"USBS".to_vec();
            b.extend_from_slice(&tag.to_le_bytes());
            b.extend_from_slice(&[0; 5]);
            self.replies.push_back(b);
        }
    }
    impl Transport for Wire {
        fn bulk_out(&mut self, b: &[u8]) -> Result<usize, UsbError> {
            if let Some((lba, len, tag)) = self.output.take() {
                assert_eq!(len, b.len());
                self.disk.write(lba, b).map_err(|_| UsbError::Transaction)?;
                self.status(tag);
                return Ok(len);
            }
            assert_eq!(b.len(), 31);
            assert_eq!(&b[..4], b"USBC");
            let tag = u32::from_le_bytes(b[4..8].try_into().unwrap());
            let len = u32::from_le_bytes(b[8..12].try_into().unwrap()) as usize;
            let cb = &b[15..];
            match cb[0] {
                0x12 => self.replies.push_back(std::vec![0; 36]),
                0 => {},
                0x25 => {
                    let mut c = ((self.disk.sectors() - 1) as u32).to_be_bytes().to_vec();
                    c.extend_from_slice(&512u32.to_be_bytes());
                    self.replies.push_back(c);
                }
                0x28 | 0x2a => {
                    let lba = u32::from_be_bytes(cb[2..6].try_into().unwrap()) as u64;
                    assert_eq!(len, u16::from_be_bytes(cb[7..9].try_into().unwrap()) as usize * 512);
                    if cb[0] == 0x2a {
                        self.output = Some((lba, len, tag));
                        return Ok(31);
                    }
                    let mut bytes = std::vec![0; len];
                    self.disk.read(lba, &mut bytes).map_err(|_| UsbError::Transaction)?;
                    self.replies.push_back(bytes);
                }
                0x35 => self.disk.flush().map_err(|_| UsbError::Transaction)?,
                op => panic!("unexpected SCSI opcode {op:x}"),
            }
            self.status(tag);
            Ok(31)
        }
        fn bulk_in(&mut self, b: &mut [u8]) -> Result<usize, UsbError> {
            let bytes = self.replies.pop_front().expect("BOT phase");
            assert!(bytes.len() <= b.len());
            b[..bytes.len()].copy_from_slice(&bytes);
            Ok(bytes.len())
        }
        fn clear_halt(&mut self, _: bool) -> Result<(), UsbError> { Ok(()) }
        fn mass_storage_reset(&mut self) -> Result<(), UsbError> {
            self.output = None; self.replies.clear(); Ok(())
        }
        fn max_lun(&mut self) -> u8 { 0 }
        fn delay_us(&mut self, _: u64) {}
    }
    struct Usb {
        wire: Wire,
        bot: Bot,
        io: msc::Io,
    }
    impl Usb {
        fn new(disk: Disk) -> Self {
            let mut wire = Wire { disk, replies: VecDeque::new(), output: None };
            let bot = Bot::start(&mut wire).unwrap();
            Self { wire, bot, io: msc::Io::new() }
        }
    }
    fn fault(e: msc::Fault) -> Error {
        if e == msc::Fault::WriteLocked { Error::WriteLocked } else { Error::Io }
    }
    impl BlockDevice for Usb {
        fn sectors(&self) -> u64 { self.bot.blocks }
        fn read(&mut self, lba: u64, b: &mut [u8]) -> fatfs::Result<()> {
            self.io.read(&mut self.bot, &mut self.wire, lba, b).map_err(fault)
        }
        fn write(&mut self, lba: u64, b: &[u8]) -> fatfs::Result<()> {
            self.io.write(&mut self.bot, &mut self.wire, lba, b).map_err(fault)
        }
        fn flush(&mut self) -> fatfs::Result<()> {
            self.io.flush(&mut self.bot, &mut self.wire).map_err(fault)
        }
    }

    #[test]
    fn usb_boot_put_save_settings_install_and_confirm_touch_only_the_stick() {
        let (stick, l, old, _) = Disk::image();
        let (sd, _, _, _) = Disk::image();
        let sd_before = sd.0.borrow().durable.clone();
        let sd_events = sd.0.borrow().events;
        let boot_before = stick.region(l.boot);
        let mut raw = Usb::new(stick.clone());
        let mut loaded = Vec::new();
        Bank::open(&mut raw).unwrap().boot(|_, b| { loaded.extend_from_slice(b); Ok(()) }).unwrap();
        assert_eq!(loaded, old);
        let mut card = Card::open(raw).unwrap();
        let radio = cardstore::image::fixture(140_000, 3);
        crate::radios::put(&mut card, "testic7300", &radio).unwrap();
        crate::radios::save(&mut card, "testic7300", &[0x79; 16384]).unwrap();
        let settings = cardstore::settings::Settings::default();
        crate::radios::host_save(&mut card, &settings).unwrap();
        assert!(crate::radios::host_load(&mut card).unwrap() == Some(settings));
        assert_eq!(Volume::open_data(&mut card).unwrap().read("radios/testic7300.img", 200_000).unwrap(), radio);
        assert_eq!(stick.region(l.boot), boot_before);
        let next = cardstore::image::fixture(4128, 4);
        let mut bank = Bank::open(&mut card).unwrap();
        let installed = bank.install_external(&next).unwrap();
        let trial = bank.external_handoff(installed.image).unwrap().unwrap();
        assert_eq!(trial.source, Source::Trial);
        assert!(bank.confirm(trial.sequence).unwrap());
        assert_eq!(boot(&stick).1, next);
        assert_eq!(sd.0.borrow().durable, sd_before);
        assert_eq!(sd.0.borrow().events, sd_events, "unused SD is never initialized or written");
    }

    #[test]
    fn absent_usb_can_boot_explicit_sd_fallback_but_never_write_it() {
        let (sd, l, current, _) = Disk::image();
        let before = sd.0.borrow().durable.clone();
        let mut fallback = Card::read_only(sd.clone()).unwrap();
        let mut program = Vec::new();
        Bank::open(&mut fallback).unwrap().boot(|_, b| { program.extend_from_slice(b); Ok(()) }).unwrap();
        assert_eq!(program, current);
        assert!(crate::radios::save(&mut fallback, "testic7300", &[1; 16384]).is_err());
        assert!(Bank::open(&mut fallback).unwrap().install(&cardstore::image::fixture(4128, 2)).is_err());
        assert_eq!(fallback.write(l.data.first, &[1; 512]), Err(Error::ReadOnly));
        assert_eq!(sd.0.borrow().durable, before);
    }

    #[test]
    fn usb_io_error_locks_remounts_and_all_later_writes() {
        let (d, l, _, _) = Disk::image();
        let mut raw = Usb::new(d.clone());
        // A failed flush has an ambiguous durability result and cannot be retried.
        let event = d.0.borrow().events;
        d.0.borrow_mut().cut = Some((event, Fault::IoBefore));
        assert_eq!(raw.flush(), Err(Error::Io));
        assert!(raw.io.locked());
        assert_eq!(raw.write(l.data.first, &[1; 512]), Err(Error::WriteLocked));
        raw.read(0, &mut [0; 512]).unwrap();
        let mut card = Card::open(raw).unwrap();
        assert!(crate::radios::save(&mut card, "testic7300", &[0; 16384]).is_err());
        assert_eq!(d.0.borrow().late_writes, 0);
    }
}
