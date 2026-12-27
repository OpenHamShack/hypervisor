//! Corrupt one structure at a time; inspect before writing, then run the real
//! admission/repair/selector. Everything is synthetic and sparse.
use super::*;
use fatfs::check::{self, BootFile, Geometry};
use std::time::Instant;
fn fixture() -> (Disk, Layout, Vec<BootFile>, Vec<u8>) {
    let (mut d, l, picker, _) = Disk::image();
    d.write(l.state.first - 1, &l.encode()).unwrap();
    let mut f = fatfs::fat::Fat::mount(fatfs::Part {
        dev: d.clone(),
        first: l.boot.first,
        count: l.boot.count,
    })
    .unwrap();
    f.mkdir("overlays").unwrap();
    let mut files = Vec::new();
    let mut spare = Vec::new();
    for (name, bytes) in [
        ("config.txt", b"[all]\ndisable_splash=1\n".to_vec()),
        ("start4.elf", vec![0x73; 1300]),
        ("fixup4.dat", vec![0x91; 700]),
        ("zboot-safe.img", vec![0x65; 2049]),
        ("overlays/test-overlay.dtbo", vec![0x25; 773]),
    ] {
        f.write(name, &bytes).unwrap();
        let mut primary = f.contiguous_file_extent(name).unwrap();
        primary.first += l.boot.first;
        let off = spare.len() / 512;
        spare.extend_from_slice(&bytes);
        spare.resize(spare.len().next_multiple_of(512), 0);
        files.push(BootFile {
            name: name.into(),
            primary,
            spare: Extent {
                first: off as u64,
                count: primary.count,
            },
            len: bytes.len() as u32,
            crc: fatfs::crc::crc32(&bytes),
        });
    }
    f.write("RESCUE.BIN", &spare).unwrap();
    let base = f.contiguous_file_extent("RESCUE.BIN").unwrap().first + l.boot.first;
    for f in &mut files {
        f.spare.first += base;
    }
    drop(f);
    check::write_manifest(&mut d, l, &files).unwrap();
    d.flush().unwrap();
    (d, l, files, picker)
}
fn change(d: &Disk, lba: u64, mut f: impl FnMut(&mut [u8; 512])) {
    let mut dev = d.clone();
    let mut b = [0; 512];
    dev.read(lba, &mut b).unwrap();
    f(&mut b);
    dev.write(lba, &b).unwrap();
    dev.flush().unwrap();
}
fn fat_entry(d: &Disk, g: Geometry, copy: usize, c: u32, v: u32) {
    let width = if g.fat32 { 4 } else { 2 };
    let at = g.fats + copy as u64 * g.fat_len + c as u64 * width / 512;
    let off = (c as u64 * width % 512) as usize;
    change(d, at, |b| {
        b[off..off + width as usize].copy_from_slice(&v.to_le_bytes()[..width as usize])
    });
}
fn root(g: Geometry) -> u64 {
    if g.fat32 {
        g.data + (g.root - 2) as u64 * g.spc as u64
    } else {
        g.root16
    }
}
fn read_only(d: &Disk) -> crate::cardcheck::Report {
    let events = d.0.borrow().events;
    let r = crate::cardcheck::inspect(&mut d.clone(), true).unwrap();
    assert_eq!(d.0.borrow().events, events, "inspection wrote the card");
    r
}
fn reaches_picker(d: &Disk, picker: &[u8]) {
    let (_, bytes, _) = boot(d);
    assert_eq!(bytes, picker);
}
#[test]
fn cardfsck_clean_quick_and_full_are_read_only_and_timed() {
    let (d, l, _, p) = fixture();
    let start = Instant::now();
    let q = check::quick(&mut d.clone(), l).unwrap();
    assert!(q.clean(), "{:?}", q.problems);
    assert_eq!(check::quick_fixed(&mut d.clone(), l).unwrap(), 0);
    let elapsed = start.elapsed();
    let r = read_only(&d);
    assert!(r.clean(), "{}", r.text());
    assert!(r.volumes.iter().all(|v| v.copies[0].consistent()));
    let mut card = crate::cardcheck::open(d.clone(), true).unwrap();
    assert!(!card.locked());
    Volume::open_data(&mut card)
        .unwrap()
        .write("probe", b"ok")
        .unwrap();
    reaches_picker(&d, &p);
    eprintln!("synthetic sparse 40 MiB boot/data quick check (including fixed pass): {elapsed:?}");
}
#[test]
fn cardfsck_each_fat_copy_on_each_partition_is_restored_from_proven_peer() {
    for part in 0..2 {
        for copy in 0..2 {
            let (d, l, _, p) = fixture();
            let g =
                Geometry::read(&mut d.clone(), if part == 0 { l.boot } else { l.data }).unwrap();
            fat_entry(&d, g, copy, g.root, 0);
            let before = d.region(l.boot);
            let r = read_only(&d);
            assert!(!r.clean());
            assert_eq!(r.volumes[part].source(), Some(1 - copy), "{}", r.text());
            let c = crate::cardcheck::open(d.clone(), true).unwrap();
            assert!(
                !c.locked(),
                "{}",
                crate::cardcheck::inspect(&mut d.clone(), true)
                    .unwrap()
                    .text()
            );
            assert!(read_only(&d).clean());
            if part == 1 {
                assert_eq!(before, d.region(l.boot));
            }
            reaches_picker(&d, &p);
        }
    }
}
#[test]
fn cardfsck_boot_cluster_restored_from_manifest_spare() {
    let (d, l, files, p) = fixture();
    let at = files[1].primary.first;
    change(&d, at, |b| b[123] ^= 0x80);
    let before = d.region(l.data);
    assert!(!read_only(&d).clean());
    let c = crate::cardcheck::open(d.clone(), true).unwrap();
    assert!(!c.locked());
    assert!(read_only(&d).clean());
    assert_eq!(before, d.region(l.data));
    reaches_picker(&d, &p);
}
#[test]
fn cardfsck_bad_spare_or_directory_or_ambiguous_fats_refuses_every_write() {
    for case in 0..5 {
        let (d, l, files, p) = fixture();
        let g = Geometry::read(&mut d.clone(), l.boot).unwrap();
        match case {
            0 => {
                change(&d, files[0].primary.first, |b| b[0] ^= 1);
                change(&d, files[0].spare.first, |b| b[0] ^= 2);
            }
            1 => change(&d, root(g), |b| {
                for e in b.chunks_exact_mut(32) {
                    if &e[..11] == b"CONFIG  TXT" {
                        e[28..32].copy_from_slice(&9000u32.to_le_bytes());
                    }
                }
            }),
            2 => {
                let c = 1000;
                fat_entry(&d, g, 0, c, 0x0fffffff);
                fat_entry(&d, g, 1, c + 1, 0x0fffffff);
            }
            3 => change(&d, check::MANIFEST_AT[0] + 1, |b| b[7] ^= 1),
            _ => {
                change(&d, l.boot.first, |b| b[65] |= 1);
            }
        }
        let report = read_only(&d);
        assert!(!report.clean(), "case {case}");
        let before = d.0.borrow().durable.clone();
        let c = crate::cardcheck::open(d.clone(), true).unwrap();
        assert!(c.locked(), "case {case}");
        assert_eq!(before, d.0.borrow().durable, "refusal wrote case {case}");
        reaches_picker(&d, &p);
    }
}
#[test]
fn cardfsck_lost_data_clusters_freed_but_boot_lost_clusters_refused() {
    for is_boot in [false, true] {
        let (d, l, _, p) = fixture();
        let g = Geometry::read(&mut d.clone(), if is_boot { l.boot } else { l.data }).unwrap();
        for copy in 0..2 {
            fat_entry(&d, g, copy, 1000, 0x0fffffff);
        }
        let before = d.region(l.boot);
        let r = read_only(&d);
        assert_eq!(
            r.volumes[if is_boot { 0 } else { 1 }].copies[0].lost,
            vec![1000]
        );
        let mut c = Card::open(d.clone()).unwrap();
        let _ = crate::cardcheck::command(&mut c);
        assert_eq!(c.locked(), is_boot);
        if !is_boot {
            assert!(read_only(&d).clean());
        }
        assert_eq!(before, d.region(l.boot));
        reaches_picker(&d, &p);
    }
}
#[test]
fn cardfsck_crosslinks_and_torn_directory_sectors_refuse_safely() {
    for torn in [false, true] {
        let (d, l, _, p) = fixture();
        let mut v = Volume::open_data(d.clone()).unwrap();
        v.write("one", &vec![1; 600]).unwrap();
        v.write("two", &vec![2; 600]).unwrap();
        drop(v);
        let g = Geometry::read(&mut d.clone(), l.data).unwrap();
        change(&d, root(g), |b| {
            if torn {
                b[17..173].fill(0xa5);
            } else {
                let first = b[26..28].to_vec();
                b[58..60].copy_from_slice(&first);
            }
        });
        let r = read_only(&d);
        assert!(!r.clean());
        let before = d.0.borrow().durable.clone();
        let mut c = Card::open(d.clone()).unwrap();
        let _ = crate::cardcheck::command(&mut c);
        assert!(c.locked());
        assert_eq!(before, d.0.borrow().durable);
        reaches_picker(&d, &p);
    }
}
#[test]
fn cardfsck_bad_radio_crc_is_quarantined_and_reupload_reseals() {
    let (d, l, _, p) = fixture();
    let image = cardstore::image::fixture(8224, 3);
    crate::radios::put(Card::open(d.clone()).unwrap(), "ic7300", &image).unwrap();
    let mut f = fatfs::fat::Fat::mount(fatfs::Part {
        dev: d.clone(),
        first: l.data.first,
        count: l.data.count,
    })
    .unwrap();
    let e = f.contiguous_file_extent("radios/ic7300.img").unwrap();
    drop(f);
    change(&d, l.data.first + e.first, |b| b[45] ^= 1);
    let r = read_only(&d);
    assert!(r.clean(), "{}", r.text());
    assert!(!r.radios.is_empty());
    let c = crate::cardcheck::open(d.clone(), true).unwrap();
    assert!(!c.locked());
    crate::radios::put(c, "ic7300", &image).unwrap();
    assert!(read_only(&d).radios.is_empty());
    reaches_picker(&d, &p);
}
#[test]
fn cardfsck_persisted_write_error_forces_full_and_live_latch_never_clears() {
    let (d, l, _, p) = fixture();
    let mut c = crate::cardcheck::open(d.clone(), true).unwrap();
    let events = d.0.borrow().events;
    d.0.borrow_mut().cut = Some((events, Fault::IoAfter));
    assert!(
        Volume::open_data(&mut c)
            .unwrap()
            .write("x", b"fail")
            .is_err()
    );
    assert!(c.locked());
    let before = d.0.borrow().events;
    let _ = crate::cardcheck::command(&mut c);
    assert!(c.locked());
    assert_eq!(before, d.0.borrow().events);
    d.reboot();
    assert!(check::last_error(&mut d.clone()).unwrap());
    let c = crate::cardcheck::open(d.clone(), true).unwrap();
    assert!(!c.locked(), "{}", read_only(&d).text());
    assert!(!check::last_error(&mut d.clone()).unwrap());
    assert!(read_only(&d).clean());
    reaches_picker(&d, &p);
    assert!(l.data.count > 0);
}
#[test]
fn cardfsck_picker_cluster_and_state_tears_reach_verified_fallback() {
    for which in 0..3 {
        let (d, l, _, _) = fixture();
        let at = match which {
            0 => l.slots[0].first,
            1 => l.state.first,
            _ => l.state.first + 1,
        };
        change(&d, at, |b| b[20..173].fill(0x42));
        let r = read_only(&d);
        assert!(!r.clean());
        let (source, bytes, _) = boot(&d);
        assert!(matches!(source, Source::Card | Source::Recovery));
        assert!(cardstore::image::validate(&bytes, cardstore::image::FLASH).is_ok());
    }
}
#[test]
fn cardfsck_repair_torn_at_each_write_preserves_other_files_and_reaches_picker() {
    let (d, l, files, p) = fixture();
    change(&d, files[1].primary.first, |b| b[20] ^= 1);
    let complete = d.fork();
    crate::cardcheck::open(complete.clone(), true).unwrap();
    let events = complete.0.borrow().events;
    for cut in 0..events {
        let disk = d.fork();
        let data = disk.region(l.data);
        disk.0.borrow_mut().cut = Some((cut, Fault::Torn));
        let _ = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            crate::cardcheck::open(disk.clone(), true)
        }));
        disk.reboot();
        let _ = crate::cardcheck::open(disk.clone(), true);
        assert_eq!(data, disk.region(l.data), "cut {cut}");
        reaches_picker(&disk, &p);
    }
}

#[test]
fn cardfsck_bad_late_undo_record_refuses_before_any_replay_write() {
    let (d, l, _, p) = fixture();
    let mut c = Card::open(d.clone()).unwrap();
    c.begin_transaction().unwrap();
    c.write(l.data.first + 100, &[1; 512]).unwrap();
    c.write(l.data.first + 101, &[2; 512]).unwrap();
    drop(c);
    change(&d, l.journal.first + 5, |b| b[200] ^= 1);
    let before = d.0.borrow().durable.clone();
    assert!(matches!(Card::open(d.clone()), Err(Error::Corrupt)));
    assert_eq!(before, d.0.borrow().durable);
    reaches_picker(&d, &p);
}
#[test]
fn cardfsck_fat_restore_io_failure_stops_writes_and_keeps_picker() {
    let (d, l, _, p) = fixture();
    let g = Geometry::read(&mut d.clone(), l.boot).unwrap();
    fat_entry(&d, g, 0, g.root, 0);
    for cut in [0, 1, 5, 20, 200] {
        let disk = d.fork();
        disk.0.borrow_mut().cut = Some((cut, Fault::IoAfter));
        let c = crate::cardcheck::open(disk.clone(), true).unwrap();
        assert!(c.locked());
        assert_eq!(disk.0.borrow().late_writes, 0);
        disk.reboot();
        reaches_picker(&disk, &p);
    }
}

#[test]
fn cardfsck_corruption_during_write_latches_before_cleanup_and_replays_on_boot() {
    let (d, l, _, p) = fixture();
    let before = d.region(l.data);
    let mut c = crate::cardcheck::open(d.clone(), true).unwrap();
    let mut f = match Volume::open_data(&mut c).unwrap() {
        Volume::Fat(f) => f,
        _ => panic!("FAT"),
    };
    let result = f.write_stream_verified("bad", 1024, |offset, buf| {
        if buf.is_empty() {
            Err(Error::Corrupt)
        } else {
            buf.fill(offset as u8);
            Ok(())
        }
    });
    assert_eq!(result, Err(Error::Corrupt));
    drop(f);
    assert!(c.locked());
    d.reboot();
    let c = crate::cardcheck::open(d.clone(), true).unwrap();
    assert!(!c.locked());
    assert_eq!(before, d.region(l.data));
    reaches_picker(&d, &p);
}

#[test]
fn cardfsck_picker_crc_check_batches_reads_and_checks_the_final_partial_sector() {
    let (d, l, _, _) = fixture();
    let new = cardstore::image::fixture(65568, 4);
    Bank::open(d.clone()).unwrap().install(&new).unwrap();
    struct Probe {
        dev: Disk,
        reads: Vec<usize>,
    }
    impl BlockDevice for Probe {
        fn sectors(&self) -> u64 {
            self.dev.sectors()
        }
        fn read(&mut self, lba: u64, b: &mut [u8]) -> fatfs::Result<()> {
            self.reads.push(b.len());
            self.dev.read(lba, b)
        }
        fn write(&mut self, _: u64, _: &[u8]) -> fatfs::Result<()> {
            panic!("CRC inspection wrote")
        }
    }
    let mut probe = Probe {
        dev: d.clone(),
        reads: Vec::new(),
    };
    assert_eq!(Bank::open(&mut probe).unwrap().quick_images(), 0);
    assert!(probe.reads.contains(&(16 * 1024)));
    change(&d, l.slots[1].first + 128, |b| b[30] ^= 1);
    assert_ne!(Bank::open(&mut probe).unwrap().quick_images() & 4, 0);
}

#[test]
fn cardfsck_live_guest_mapping_blocks_data_allocation_repairs() {
    let (d, l, _, p) = fixture();
    let mut c = crate::cardcheck::open(d.clone(), true).unwrap();
    {
        let mut v = Volume::open_data(&mut c).unwrap();
        v.mkdir("radios").unwrap();
        v.write(crate::sdimage::PATH, &[0; 4096]).unwrap();
    }
    let _guest = crate::sdimage::Image::open(&mut c).unwrap();
    let g = Geometry::read(&mut d.clone(), l.data).unwrap();
    for copy in 0..2 {
        fat_entry(&d, g, copy, 1000, 0x0fffffff);
    }
    let before = d.0.borrow().durable.clone();
    let _ = crate::cardcheck::command(&mut c);
    assert!(c.locked());
    assert_eq!(before, d.0.borrow().durable);
    reaches_picker(&d, &p);
}
