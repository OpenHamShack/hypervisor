//! Native-size RGB screenshots, numbered PNG sequences and monotonic timing.
use crate::image::{Geometry, invalid};
use image::{ExtendedColorType, ImageEncoder, codecs::png::PngEncoder};
use std::{
    collections::VecDeque,
    fs::{self, File, OpenOptions},
    io::{self, BufWriter, Write},
    path::{Path, PathBuf},
    time::{Duration, Instant},
};

pub struct Frame {
    pub geometry: Geometry,
    pub rgb: Vec<u8>,
}
impl Frame {
    pub fn new(geometry: Geometry, rgb: Vec<u8>) -> io::Result<Self> {
        geometry.byte_len()?;
        if rgb.len() != geometry.width * geometry.height * 3 {
            return Err(invalid("RGB frame length mismatch"));
        }
        Ok(Self { geometry, rgb })
    }
}

pub fn write_png(writer: impl Write, frame: &Frame) -> io::Result<()> {
    let g = frame.geometry;
    g.byte_len()?;
    if frame.rgb.len() != g.width * g.height * 3 {
        return Err(invalid("RGB frame length mismatch"));
    }
    PngEncoder::new(writer)
        .write_image(
            &frame.rgb,
            g.width as u32,
            g.height as u32,
            ExtendedColorType::Rgb8,
        )
        .map_err(|e| io::Error::other(e.to_string()))
}

/// Explicit paths work on all hosts. Never overwrite another capture.
pub fn save_png(path: &Path, frame: &Frame) -> io::Result<()> {
    let file = OpenOptions::new().write(true).create_new(true).open(path)?;
    let result = (|| {
        let mut writer = BufWriter::new(file);
        write_png(&mut writer, frame)?;
        writer.flush()
    })();
    if result.is_err() {
        let _ = fs::remove_file(path);
    }
    result
}

pub trait Clock {
    fn now(&self) -> Duration;
}
pub struct MonotonicClock(Instant);
impl Default for MonotonicClock {
    fn default() -> Self {
        Self(Instant::now())
    }
}
impl Clock for MonotonicClock {
    fn now(&self) -> Duration {
        self.0.elapsed()
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Stamp {
    pub slot: u64,
    pub elapsed: Duration,
}
pub struct Schedule {
    start: Duration,
    interval: Duration,
    duration: Duration,
    next: u64,
}
impl Schedule {
    pub fn new(clock: &impl Clock, interval: Duration, duration: Duration) -> io::Result<Self> {
        if interval < Duration::from_millis(1)
            || duration.is_zero()
            || duration > Duration::from_secs(86400)
        {
            return Err(invalid(
                "capture needs an interval ≥ 1 ms and a duration of at most one day",
            ));
        }
        Ok(Self {
            start: clock.now(),
            interval,
            duration,
            next: 0,
        })
    }
    pub fn finished(&self, clock: &impl Clock) -> bool {
        clock.now().saturating_sub(self.start) >= self.duration
    }
    /// Called only for fresh LCD frames (and the initial snapshot). Missed
    /// slots are skipped, never replayed in a burst or filled with stale LCDs.
    /// The deadline is exclusive; timing stays anchored to the start.
    pub fn sample(&mut self, clock: &impl Clock) -> Option<Stamp> {
        let elapsed = clock.now().saturating_sub(self.start);
        if elapsed >= self.duration {
            return None;
        }
        let slot = (elapsed.as_nanos() / self.interval.as_nanos()) as u64;
        if slot < self.next {
            return None;
        }
        self.next = slot + 1;
        Some(Stamp { slot, elapsed })
    }
}

pub struct Sequence {
    folder: PathBuf,
    manifest: BufWriter<File>,
    last: Option<u64>,
    pub count: u64,
}
impl Sequence {
    pub fn create(folder: &Path) -> io::Result<Self> {
        fs::create_dir(folder)?;
        let manifest = OpenOptions::new()
            .create_new(true)
            .write(true)
            .open(folder.join("frames.csv"))?;
        let mut manifest = BufWriter::new(manifest);
        writeln!(manifest, "slot,elapsed_ns,file,width,height")?;
        manifest.flush()?;
        Ok(Self {
            folder: folder.into(),
            manifest,
            last: None,
            count: 0,
        })
    }
    pub fn append(&mut self, stamp: Stamp, frame: &Frame) -> io::Result<PathBuf> {
        if self.last.is_some_and(|last| stamp.slot <= last) {
            return Err(invalid("capture slots must increase"));
        }
        let name = format!("frame-{:06}.png", stamp.slot + 1);
        let path = self.folder.join(&name);
        save_png(&path, frame)?;
        writeln!(
            self.manifest,
            "{},{},{},{},{}",
            stamp.slot,
            stamp.elapsed.as_nanos(),
            name,
            frame.geometry.width,
            frame.geometry.height
        )?;
        self.manifest.flush()?;
        self.last = Some(stamp.slot);
        self.count += 1;
        Ok(path)
    }
}

/// Measured around the actual worker request, before handing pixels to egui.
pub struct Poll {
    pub finished: Instant,
    pub elapsed: Duration,
    pub bytes: usize,
    pub refused: bool,
}
#[derive(Default)]
pub struct LcdStats {
    polls: VecDeque<Instant>,
    first: Option<Instant>,
    pub total: u64,
    pub successful: u64,
    pub refused: u64,
    pub bytes: usize,
    pub rtt: Duration,
}
impl LcdStats {
    pub fn record(&mut self, poll: Poll) {
        self.first.get_or_insert(poll.finished);
        self.total += 1;
        self.refused += u64::from(poll.refused);
        if poll.bytes > 0 {
            self.bytes = poll.bytes;
            self.successful += 1;
        }
        self.rtt = poll.elapsed;
        self.polls.push_back(poll.finished);
        self.trim(poll.finished);
    }
    fn trim(&mut self, now: Instant) {
        while self
            .polls
            .front()
            .is_some_and(|t| now.saturating_duration_since(*t) >= Duration::from_secs(4))
        {
            self.polls.pop_front();
        }
    }
    pub fn per_second(&mut self, now: Instant) -> f64 {
        self.trim(now);
        let elapsed = self
            .first
            .map(|t| now.saturating_duration_since(t))
            .unwrap_or_default()
            .clamp(Duration::from_secs(1), Duration::from_secs(4));
        self.polls.len() as f64 / elapsed.as_secs_f64()
    }
}
