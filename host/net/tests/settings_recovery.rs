//! Production recovery screen, command queue, access gate and FAT replacement.
//! Synthetic card and pixels only; no hardware or network traffic.
#![cfg(feature = "usb-eth")]
mod host {
    pub use bcm2711::fb;
}
#[path = "../../../hv/src/settings_canvas.rs"]
mod settings_canvas;
#[path = "../../../hv/src/settings_recovery.rs"]
mod settings_recovery;
#[path = "../../../hv/src/terminus.rs"]
mod terminus;

use bcm2710_net::{access, settings};
use cardstore::settings::{BYTES, PATH, Settings};
use core::sync::atomic::Ordering;
use std::{cell::RefCell, rc::Rc};
#[derive(Clone)]
struct Disk(Rc<RefCell<Vec<u8>>>);
impl fatfs::BlockDevice for Disk {
    fn sectors(&self) -> u64 {
        (self.0.borrow().len() / 512) as u64
    }
    fn read(&mut self, lba: u64, buf: &mut [u8]) -> fatfs::Result<()> {
        let at = lba as usize * 512;
        buf.copy_from_slice(
            self.0
                .borrow()
                .get(at..at + buf.len())
                .ok_or(fatfs::Error::Io)?,
        );
        Ok(())
    }
    fn write(&mut self, lba: u64, buf: &[u8]) -> fatfs::Result<()> {
        let at = lba as usize * 512;
        self.0
            .borrow_mut()
            .get_mut(at..at + buf.len())
            .ok_or(fatfs::Error::Io)?
            .copy_from_slice(buf);
        Ok(())
    }
}
fn save(disk: Disk, s: &Settings) -> settings::Result<()> {
    let fatfs::Volume::Fat(mut fat) = fatfs::Volume::open(disk).map_err(fatfs::Error::describe)?
    else {
        panic!("FAT fixture")
    };
    fat.write_verified_if_changed(PATH, &s.encode()?)
        .map_err(fatfs::Error::describe)
}
#[test]
fn damaged_boot_one_tap_retries_failed_save_then_reboots_open() {
    let mut disk = Disk(Rc::new(RefCell::new(vec![0; 40 << 20])));
    let mut opts = fatfs::format::Options::for_size((40 << 20) / 512);
    opts.spc = 1;
    fatfs::format::format(&mut disk, &opts).unwrap();
    let mut volume = fatfs::Volume::open(disk.clone()).unwrap();
    volume.mkdir("radios").unwrap();
    let mut original = Settings::default().encode().unwrap();
    original[100] ^= 1;
    volume.write(PATH, &original).unwrap();
    volume.flush().unwrap();
    drop(volume);
    let loaded = settings::load(disk.clone());
    assert_eq!(loaded.err(), Some("damaged or unknown host settings"));
    settings::initialize(loaded).unwrap();
    assert!(settings::READY.load(Ordering::Acquire));
    assert!(settings::recovery_needed());
    assert_eq!(
        access::Session::new().control(b"display brightness 61", [10, 0, 0, 2], 0),
        Err("authentication required")
    );

    let mut overlay = settings_recovery::Overlay::new();
    let mut pointer = input::share::PointerWord::default();
    let mut pixels = vec![0; 800 * 480];
    let f = host::fb::Frame {
        base: pixels.as_mut_ptr() as usize,
        size: pixels.len() * 4,
        width: 800,
        height: 480,
        stride: 800,
        red_low: false,
    };
    let mut surface = settings_canvas::Surface::new(f, 1);
    let step = |o: &mut settings_recovery::Overlay, p: &input::share::PointerWord, live| {
        assert!(o.step(&mut surface, p, live, |_| false) == settings_recovery::State::Open);
    };
    let mut step = step;
    step(&mut overlay, &pointer, true);
    assert!(pixels.iter().any(|p| *p != 0));
    assert!(
        settings::take().is_none(),
        "showing the error must not open access"
    );
    pointer.present = true;
    pointer.x = 80;
    pointer.y = 340;
    // Wake-only and pre-existing touches never request recovery.
    pointer.down = true;
    pointer.presses += 1;
    step(&mut overlay, &pointer, false);
    pointer.down = false;
    step(&mut overlay, &pointer, true);
    assert!(settings::take().is_none());
    for attempt in 0..2 {
        pointer.down = true;
        pointer.presses += 1;
        step(&mut overlay, &pointer, true);
        assert!(settings::take().is_none(), "press alone is not a tap");
        pointer.down = false;
        step(&mut overlay, &pointer, true);
        let (line, n, _, _) = settings::take().expect("one tap queues the fix");
        assert_eq!(&line[..n], b"access open");
        if attempt == 0 {
            assert!(settings::update("access open", |_| Err("card write failed")).is_err());
            settings::complete("err card write failed");
            step(&mut overlay, &pointer, true);
            assert!(settings::recovery_needed());
            assert_eq!(settings::snapshot().access, 2);
            let mut volume = fatfs::Volume::open(disk.clone()).unwrap();
            let mut unchanged = [0; BYTES];
            volume.read_at(PATH, 0, &mut unchanged).unwrap();
            assert_eq!(unchanged, original);
        } else {
            settings::update("access open", |s| save(disk.clone(), s)).unwrap();
            settings::complete("ok saved");
        }
    }
    drop(step);
    assert!(
        overlay.step(&mut surface, &pointer, true, |_| false) == settings_recovery::State::Closed
    );
    assert!(!settings::recovery_needed());
    assert_eq!(
        settings::load_error(),
        Some("damaged or unknown host settings")
    );
    let reboot = settings::load(disk).unwrap().unwrap();
    assert_eq!(reboot.access, 0);
    assert!(reboot.pin.as_str().is_empty());
    assert_eq!(reboot.host_count, 0);
    assert!(access::Session::new().allowed_with(&reboot, [10, 0, 0, 2], 0));
}
