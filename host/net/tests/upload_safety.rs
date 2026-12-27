//! Production upload and install over the reported layout; synthetic bytes only.
#![cfg(feature = "pi400")]
#[path = "../../../crates/fatfs/tests/common/boot_volume.rs"]
mod boot;
use bcm2710_net::{card_io, cardinstall, upload};
use boot::{Disk, FREE, IMAGE};
use std::{alloc::{GlobalAlloc, Layout, System}, cell::Cell};

// Track actual live allocations of the production call on this test thread.
// Disk/staging and the test runner live outside this measurement. All request
// allocations must be released on return, even with live transport buffers.
struct Measured;
thread_local! {
    static TRACK: Cell<bool> = const { Cell::new(false) };
    static LIVE: Cell<isize> = const { Cell::new(0) };
}
#[global_allocator]
static ALLOC: Measured = Measured;
fn count(n: isize) {
    if TRACK.try_with(Cell::get).unwrap_or(false) {
        let _ = LIVE.try_with(|v| v.set(v.get() + n));
    }
}
unsafe impl GlobalAlloc for Measured {
    unsafe fn alloc(&self, l: Layout) -> *mut u8 {
        let p = unsafe { System.alloc(l) };
        if !p.is_null() { count(l.size() as isize); }
        p
    }
    unsafe fn dealloc(&self, p: *mut u8, l: Layout) {
        count(-(l.size() as isize));
        unsafe { System.dealloc(p, l) }
    }
}
fn no_leak<R>(f: impl FnOnce() -> R) -> R {
    LIVE.set(0);
    TRACK.set(true);
    let r = f();
    TRACK.set(false);
    assert_eq!(LIVE.get(), 0, "request retained heap allocations");
    r
}
fn send(d: impl fatfs::BlockDevice, data: &[u8], staging: &mut [u8], abort: bool) -> (usize, Result<(), &'static str>) {
    unsafe { card_io::with(|bytes| {
        // The coordinator sends 16 KiB at a time. Empty calls only pump TCP.
        if bytes.is_empty() { return Ok(0); }
        let off = SENT.with(Cell::get);
        if abort && off >= 70_000 { return Err("upload disconnected"); }
        let n = bytes.len().min(16 << 10).min(data.len() - off);
        bytes[..n].copy_from_slice(&data[off..off + n]);
        SENT.set(off + n);
        Ok(n)
    }, || upload::put(d, "ic7300", data.len(), hv_core::crc32::update(0, data), staging, || 1)) }
}
thread_local! { static SENT: Cell<usize> = const { Cell::new(0) }; }

#[test]
fn reported_layout_and_free_space_boundaries_accept_five_mb_or_report_no_space() {
    let data = cardstore::image::fixture(IMAGE, 0x39);
    let mut staging = vec![0; data.len()];
    for fat16 in [true, false] {
        for free in [FREE, (IMAGE as u64).next_multiple_of(1024) + 1024,
            (IMAGE as u64 / 1024) * 1024 - 1024] {
            let mut d = Disk::layout(fat16, free);
            SENT.set(0);
            let (n, r) = send(&mut d, &data, &mut staging, false);
            if free < IMAGE as u64 {
                assert!(r.unwrap_err().contains("no space"));
                assert_eq!(n, 0);
            } else {
                assert_eq!(r, Ok(()));
                assert_eq!(n, data.len());
                assert_eq!(d.bytes("radios/ic7300.img"), data);
            }
        }
    }
}

#[test]
fn twenty_failed_puts_release_every_allocation_then_a_real_install_succeeds() {
    let mut d = Disk::layout(false, FREE);
    // The generic FAT fixture treats boot files as opaque. Give install its
    // actual framing and valid redundant state records, at the same sizes.
    let old = zboot_slots::slots::frame(&vec![0x47; (1 << 20) - zboot_slots::HEADER_LEN]).unwrap();
    let identity = zboot_slots::slots::frame_image(&old).unwrap();
    let record = zboot_slots::slots::State { sequence: 1, trial: false, attempts: 0,
        rolled_back: false, current: identity, previous: identity }.encode();
    {
        let mut f = d.mount();
        f.preserve_boot_state();
        f.write_verified("picker.bin", &old).unwrap();
        f.write_verified("picker.old", &old).unwrap();
        let mut both = record.to_vec();
        both.extend_from_slice(&record);
        f.overwrite_sectors("PI400.STA", 0, &both).unwrap();
    }
    assert_eq!(d.free(), FREE);
    let data = cardstore::image::fixture(IMAGE, 0x39);
    let mut staging = vec![0; data.len()];
    let before = d.0.clone();
    // Keep representative Wi-Fi frame/reply allocations alive throughout.
    let pinned = vec![vec![0x19; 1500]; 32];
    struct Fail<'a>(&'a mut Disk);
    impl fatfs::BlockDevice for Fail<'_> {
        fn sectors(&self) -> u64 { self.0.sectors() }
        fn read(&mut self, at: u64, b: &mut [u8]) -> fatfs::Result<()> { self.0.read(at, b) }
        fn write(&mut self, _: u64, _: &[u8]) -> fatfs::Result<()> { Err(fatfs::Error::Io) }
    }
    // Bypass the boot-lifetime write guard only to measure request allocation
    // lifetimes on repeated device failures. The guard has its own lock tests.
    for pass in 0..20 {
        SENT.set(0);
        let (n, r) = if pass % 2 == 0 {
            no_leak(|| send(&mut d, &data, &mut staging, true))
        } else {
            no_leak(|| send(Fail(&mut d), &data, &mut staging, false))
        };
        assert_eq!(r, Err(if pass % 2 == 0 { "upload disconnected" } else { "I/O error" }));
        assert!(n >= 65536);
        assert!(staging[..n].iter().all(|&b| b == 0));
        assert_eq!(d.free(), FREE);
    }
    d.assert_unpublished(&before);
    // Opaque, firmware-free zboot program. This exercises config reads,
    // framing, state records, verified program publication and readback.
    let program = vec![0x41; 2 << 20];
    let installed = no_leak(|| cardinstall::install(&mut d, &program)).unwrap();
    assert_eq!(installed.image.len as usize, program.len());
    assert_eq!(pinned[0], vec![0x19; 1500]);
}
