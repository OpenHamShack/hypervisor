use icom_hv_desktop::{
    capture::{self, Clock, Frame, LcdStats, Poll, Schedule, Sequence},
    image::Geometry,
};
use std::{
    cell::Cell,
    fs,
    io::{self, Write},
    path::PathBuf,
    sync::atomic::{AtomicU64, Ordering},
    time::{Duration, Instant},
};

#[derive(Default)]
struct FakeClock(Cell<Duration>);
impl Clock for FakeClock {
    fn now(&self) -> Duration {
        self.0.get()
    }
}
impl FakeClock {
    fn set_ms(&self, ms: u64) {
        self.0.set(Duration::from_millis(ms));
    }
}

struct Temp(PathBuf);
impl Temp {
    fn new() -> Self {
        static NEXT: AtomicU64 = AtomicU64::new(0);
        let path = std::env::temp_dir().join(format!(
            "ihv-capture-{}-{}",
            std::process::id(),
            NEXT.fetch_add(1, Ordering::Relaxed)
        ));
        fs::create_dir(&path).unwrap();
        Self(path)
    }
}
impl Drop for Temp {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.0);
    }
}
fn frame() -> Frame {
    let g = Geometry {
        width: 3,
        height: 2,
        stride: 8,
    };
    let raw = [
        0, 0xf8, 0xe0, 7, 0x1f, 0, 99, 99, 0xff, 0xff, 0, 0, 0x10, 0x84, 88, 88,
    ];
    Frame::new(g, g.decode(&raw).unwrap()).unwrap()
}

#[test]
fn pure_rust_png_decodes_to_identical_native_size_rgb565_and_bgrx_pixels() {
    let bgrx = Geometry {
        width: 2,
        height: 1,
        stride: 12,
    };
    for frame in [
        frame(),
        Frame::new(
            bgrx,
            bgrx.decode(&[3, 2, 1, 0, 6, 5, 4, 0, 99, 99, 99, 99])
                .unwrap(),
        )
        .unwrap(),
    ] {
        let mut encoded = Vec::new();
        capture::write_png(&mut encoded, &frame).unwrap();
        assert_eq!(&encoded[..8], b"\x89PNG\r\n\x1a\n");
        let decoded = image::load_from_memory_with_format(&encoded, image::ImageFormat::Png)
            .unwrap()
            .to_rgb8();
        assert_eq!(
            decoded.dimensions(),
            (frame.geometry.width as u32, frame.geometry.height as u32)
        );
        assert_eq!(decoded.as_raw(), &frame.rgb);
    }
}

#[test]
fn png_saves_are_exclusive_validate_lengths_and_surface_writer_failure() {
    let temp = Temp::new();
    let path = temp.0.join("lcd.png");
    let frame = frame();
    capture::save_png(&path, &frame).unwrap();
    let before = fs::read(&path).unwrap();
    assert_eq!(
        capture::save_png(&path, &frame).unwrap_err().kind(),
        io::ErrorKind::AlreadyExists
    );
    assert_eq!(fs::read(&path).unwrap(), before);
    assert!(Frame::new(frame.geometry, vec![0; 2]).is_err());
    struct FullDisk;
    impl Write for FullDisk {
        fn write(&mut self, _: &[u8]) -> io::Result<usize> {
            Err(io::Error::other("fake full disk"))
        }
        fn flush(&mut self) -> io::Result<()> {
            Ok(())
        }
    }
    assert!(
        capture::write_png(FullDisk, &frame)
            .unwrap_err()
            .to_string()
            .contains("fake full disk")
    );
    let bad = Frame {
        geometry: frame.geometry,
        rgb: vec![0],
    };
    let path = temp.0.join("partial.png");
    assert!(capture::save_png(&path, &bad).is_err());
    assert!(!path.exists());
}

#[test]
fn fake_clock_has_exact_deadlines_no_drift_no_catchup_or_duplicate_slots() {
    let clock = FakeClock::default();
    clock.set_ms(10000);
    let mut schedule =
        Schedule::new(&clock, Duration::from_millis(250), Duration::from_secs(1)).unwrap();
    let stamp = schedule.sample(&clock).unwrap();
    assert_eq!(stamp.slot, 0);
    assert_eq!(stamp.elapsed, Duration::ZERO);
    assert!(schedule.sample(&clock).is_none());
    clock.set_ms(10249);
    assert!(schedule.sample(&clock).is_none());
    clock.set_ms(10250);
    assert_eq!(schedule.sample(&clock).unwrap().slot, 1);
    clock.set_ms(10999);
    let late = schedule.sample(&clock).unwrap();
    assert_eq!(late.slot, 3);
    assert_eq!(late.elapsed, Duration::from_millis(999));
    assert!(schedule.sample(&clock).is_none());
    assert!(!schedule.finished(&clock));
    clock.set_ms(11000);
    assert!(schedule.finished(&clock));
    assert!(schedule.sample(&clock).is_none());
    clock.set_ms(12000);
    assert!(schedule.sample(&clock).is_none());
    assert!(Schedule::new(&clock, Duration::ZERO, Duration::from_secs(1)).is_err());
    assert!(Schedule::new(&clock, Duration::from_secs(1), Duration::ZERO).is_err());
}

#[test]
fn fake_clock_capture_writes_numbered_frames_and_actual_timing_manifest() {
    let temp = Temp::new();
    let folder = temp.0.join("take");
    let clock = FakeClock::default();
    let mut sequence = Sequence::create(&folder).unwrap();
    let mut schedule = Schedule::new(
        &clock,
        Duration::from_millis(100),
        Duration::from_millis(500),
    )
    .unwrap();
    let frame = frame();
    let mut stamps = Vec::new();
    for ms in [0, 20, 99, 100, 350, 499, 500, 700] {
        clock.set_ms(ms);
        if let Some(stamp) = schedule.sample(&clock) {
            let path = sequence.append(stamp, &frame).unwrap();
            assert_eq!(image::open(path).unwrap().to_rgb8().as_raw(), &frame.rgb);
            stamps.push(stamp);
        }
    }
    assert_eq!(sequence.count, 4);
    assert!(sequence.append(stamps[0], &frame).is_err());
    drop(sequence);
    assert!(!folder.join("frame-000003.png").exists());
    let csv = fs::read_to_string(folder.join("frames.csv")).unwrap();
    assert_eq!(
        csv,
        "slot,elapsed_ns,file,width,height\n0,0,frame-000001.png,3,2\n1,100000000,frame-000002.png,3,2\n3,350000000,frame-000004.png,3,2\n4,499000000,frame-000005.png,3,2\n"
    );
    assert!(Sequence::create(&folder).is_err());
    assert_eq!(fs::read_to_string(folder.join("frames.csv")).unwrap(), csv);
}

#[test]
fn lcd_statistics_use_request_measurements_and_decay_when_polling_stops() {
    let start = Instant::now();
    let mut stats = LcdStats::default();
    for n in 0..16 {
        stats.record(Poll {
            finished: start + Duration::from_millis(n * 250),
            elapsed: Duration::from_millis(23),
            bytes: 261120,
            refused: false,
        });
    }
    assert_eq!(stats.per_second(start + Duration::from_secs(4)), 3.75);
    assert_eq!(stats.bytes, 261120);
    assert_eq!(stats.rtt, Duration::from_millis(23));
    stats.record(Poll {
        finished: start + Duration::from_secs(4),
        elapsed: Duration::from_secs(10),
        bytes: 0,
        refused: true,
    });
    assert_eq!(stats.total, 17);
    assert_eq!(stats.successful, 16);
    assert_eq!(stats.refused, 1);
    assert_eq!(stats.bytes, 261120);
    assert_eq!(stats.rtt, Duration::from_secs(10));
    assert_eq!(stats.per_second(start + Duration::from_secs(8)), 0.0);
}
