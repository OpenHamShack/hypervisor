use eframe::egui;
use icom_hv_desktop::{
    capture::{self, Frame, LcdStats, MonotonicClock, Poll, Schedule, Sequence, Stamp},
    image::Geometry,
};
use std::{
    path::PathBuf,
    sync::{
        Arc,
        mpsc::{self, Receiver, SyncSender, TrySendError},
    },
    thread,
    time::{Duration, Instant},
};

enum Job {
    Screenshot(PathBuf, Arc<Frame>),
    Begin(PathBuf),
    Frame(Stamp, Arc<Frame>),
    Stop,
}
enum Reply {
    Saved(String),
    Stopped(u64),
    Failed { message: String, recording: bool },
}
struct Writer {
    jobs: SyncSender<Job>,
    replies: Receiver<Reply>,
}
impl Default for Writer {
    fn default() -> Self {
        // Encoding and disk I/O never hold up LCD polling or the UI. A slow
        // filesystem stops recording when the two-frame queue fills.
        let (jobs, input) = mpsc::sync_channel(2);
        let (output, replies) = mpsc::channel();
        thread::spawn(move || {
            let mut sequence: Option<Sequence> = None;
            while let Ok(job) = input.recv() {
                let recording = matches!(&job, Job::Begin(_) | Job::Frame(..));
                let result = match job {
                    Job::Screenshot(path, frame) => capture::save_png(&path, &frame).map(|()| {
                        Some(Reply::Saved(format!(
                            "Saved {} ({} × {})",
                            path.display(),
                            frame.geometry.width,
                            frame.geometry.height
                        )))
                    }),
                    Job::Begin(folder) => Sequence::create(&folder).map(|new| {
                        sequence = Some(new);
                        None
                    }),
                    Job::Frame(stamp, frame) => {
                        if let Some(s) = &mut sequence {
                            s.append(stamp, &frame).map(|_| None)
                        } else {
                            continue;
                        }
                    }
                    Job::Stop => {
                        let count = sequence.take().map(|s| s.count).unwrap_or(0);
                        Ok(Some(Reply::Stopped(count)))
                    }
                };
                let reply = match result {
                    Ok(reply) => reply,
                    Err(e) => {
                        if recording {
                            sequence = None;
                        }
                        Some(Reply::Failed {
                            message: e.to_string(),
                            recording,
                        })
                    }
                };
                if let Some(reply) = reply {
                    if output.send(reply).is_err() {
                        return;
                    }
                }
            }
        });
        Self { jobs, replies }
    }
}

pub struct CaptureUi {
    latest: Option<Arc<Frame>>,
    writer: Writer,
    clock: MonotonicClock,
    recording: Option<Schedule>,
    pending_stop: bool,
    queued: u64,
    screenshot: String,
    folder: String,
    interval_ms: u64,
    duration_s: u64,
    status: String,
    error: Option<String>,
    pub stats: LcdStats,
}
impl Default for CaptureUi {
    fn default() -> Self {
        Self {
            latest: None,
            writer: Writer::default(),
            clock: MonotonicClock::default(),
            recording: None,
            pending_stop: false,
            queued: 0,
            screenshot: "lcd.png".into(),
            folder: "lcd-capture".into(),
            interval_ms: 500,
            duration_s: 10,
            status: String::new(),
            error: None,
            stats: LcdStats::default(),
        }
    }
}
impl CaptureUi {
    pub fn reset(&mut self) {
        self.stop();
        self.latest = None;
        self.stats = LcdStats::default();
    }
    pub fn frame(&mut self, geometry: Geometry, rgb: Vec<u8>) {
        match Frame::new(geometry, rgb) {
            Ok(frame) => {
                self.latest = Some(Arc::new(frame));
                self.sample();
            }
            Err(e) => self.status = format!("Capture frame: {e}"),
        }
    }
    pub fn poll(&mut self, poll: Poll) {
        self.stats.record(poll);
    }
    fn submit(&mut self, job: Job) -> bool {
        match self.writer.jobs.try_send(job) {
            Ok(()) => true,
            Err(e) => {
                self.error = Some(format!("Capture writer queue: {e}"));
                false
            }
        }
    }
    fn sample(&mut self) {
        let stamp = self.recording.as_mut().and_then(|s| s.sample(&self.clock));
        if let (Some(stamp), Some(frame)) = (stamp, self.latest.clone()) {
            if self.submit(Job::Frame(stamp, frame)) {
                self.queued += 1;
            } else {
                self.stop();
            }
        }
    }
    fn stop(&mut self) {
        if self.recording.take().is_some() {
            self.pending_stop = true;
        }
    }
    pub fn tick(&mut self) {
        if self
            .recording
            .as_ref()
            .is_some_and(|s| s.finished(&self.clock))
        {
            self.stop();
        }
        if self.pending_stop {
            match self.writer.jobs.try_send(Job::Stop) {
                Ok(()) => self.pending_stop = false,
                Err(TrySendError::Full(_)) => {}
                Err(TrySendError::Disconnected(_)) => {
                    self.pending_stop = false;
                    self.status = "Capture writer stopped".into();
                }
            }
        }
        while let Ok(reply) = self.writer.replies.try_recv() {
            match reply {
                Reply::Saved(message) => self.status = message,
                Reply::Stopped(count) => {
                    self.status = format!("Recording finished: {count} PNG frames saved")
                }
                Reply::Failed { message, recording } => {
                    if recording {
                        self.stop();
                    }
                    self.error = Some(format!("Capture failed: {message}"));
                }
            }
        }
    }
    pub fn show(&mut self, ctx: &egui::Context, open: &mut bool, refused: u64, ng: u64) {
        egui::Window::new("Screenshots, recording and stats").open(open).default_width(650.0).show(ctx, |ui| {
            let rate = self.stats.per_second(Instant::now());
            ui.label(format!("LCD: {rate:.2} polls/s • {} bytes/frame (wire, with stride) • {:.1} ms round trip", self.stats.bytes, self.stats.rtt.as_secs_f64()*1000.0));
            ui.label(format!("Polls: {} ({} successful) • Refused LCD polls: {} • Refused CI-V sends: {refused} • Radio NG: {ng}", self.stats.total, self.stats.successful, self.stats.refused));
            ui.label("Poll rate uses the last four seconds. Round trip includes connection/retry and LCD decode.");
            ui.separator();
            if let Some(frame) = &self.latest { ui.label(format!("Current LCD: {} × {} pixels", frame.geometry.width, frame.geometry.height)); }
            else { ui.label("Waiting for an LCD frame…"); }
            ui.horizontal(|ui| {
                ui.label("PNG path:"); ui.text_edit_singleline(&mut self.screenshot);
                if ui.add_enabled(self.latest.is_some(), egui::Button::new("Save PNG")).clicked() {
                    if let Some(frame) = self.latest.clone() { self.error = None; self.submit(Job::Screenshot(PathBuf::from(&self.screenshot), frame)); }
                }
            });
            ui.label("Saves the current LCD at its real size. Use a new filename; existing files are refused.");
            ui.separator();
            ui.add_enabled_ui(self.recording.is_none() && !self.pending_stop, |ui| {
                ui.horizontal(|ui| { ui.label("New PNG folder:"); ui.text_edit_singleline(&mut self.folder); });
                ui.horizontal(|ui| {
                    ui.label("Interval:"); ui.add(egui::DragValue::new(&mut self.interval_ms).range(100..=60000).suffix(" ms"));
                    ui.label("Duration:"); ui.add(egui::DragValue::new(&mut self.duration_s).range(1..=86400).suffix(" s"));
                    if ui.add_enabled(self.latest.is_some(), egui::Button::new("Start recording")).clicked() {
                        match Schedule::new(&self.clock, Duration::from_millis(self.interval_ms), Duration::from_secs(self.duration_s)) {
                            Ok(schedule) => if self.submit(Job::Begin(PathBuf::from(&self.folder))) {
                                self.error = None; self.recording = Some(schedule); self.queued = 0; self.status = "Recording…".into(); self.sample();
                            },
                            Err(e) => self.status = e.to_string(),
                        }
                    }
                });
            });
            if self.recording.is_some() {
                ui.horizontal(|ui| { ui.label(format!("Recording • {} frames queued", self.queued)); if ui.button("Stop recording").clicked() { self.stop(); } });
            }
            ui.label("Numbered PNGs plus frames.csv with actual monotonic times. After the initial snapshot, records fresh LCD polls only; missed intervals are skipped. Parent folder must exist.");
            ui.label("Recording stops on disconnect, radio/run/geometry change, or a full disk queue.");
            ui.label(&self.status);
            if let Some(error) = &self.error { ui.colored_label(ui.visuals().warn_fg_color, error); }
        });
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::{
        fs,
        sync::atomic::{AtomicU64, Ordering},
    };

    struct Temp(PathBuf);
    impl Temp {
        fn new() -> Self {
            static NEXT: AtomicU64 = AtomicU64::new(0);
            let path = std::env::temp_dir().join(format!(
                "ihv-writer-{}-{}",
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
    fn frame() -> Arc<Frame> {
        Arc::new(
            Frame::new(
                Geometry {
                    width: 1,
                    height: 1,
                    stride: 2,
                },
                vec![12, 34, 56],
            )
            .unwrap(),
        )
    }

    #[test]
    fn screenshot_error_does_not_abort_recording_and_stop_flushes_queued_frames() {
        let temp = Temp::new();
        let writer = Writer::default();
        let folder = temp.0.join("take");
        let existing = temp.0.join("existing.png");
        fs::write(&existing, b"keep me").unwrap();
        writer.jobs.send(Job::Begin(folder.clone())).unwrap();
        writer
            .jobs
            .send(Job::Frame(
                Stamp {
                    slot: 0,
                    elapsed: Duration::ZERO,
                },
                frame(),
            ))
            .unwrap();
        writer
            .jobs
            .send(Job::Screenshot(existing.clone(), frame()))
            .unwrap();
        writer
            .jobs
            .send(Job::Frame(
                Stamp {
                    slot: 1,
                    elapsed: Duration::from_millis(500),
                },
                frame(),
            ))
            .unwrap();
        writer.jobs.send(Job::Stop).unwrap();
        assert!(matches!(
            writer.replies.recv_timeout(Duration::from_secs(3)).unwrap(),
            Reply::Failed {
                recording: false,
                ..
            }
        ));
        assert!(matches!(
            writer.replies.recv_timeout(Duration::from_secs(3)).unwrap(),
            Reply::Stopped(2)
        ));
        assert_eq!(fs::read(existing).unwrap(), b"keep me");
        assert_eq!(
            image::open(folder.join("frame-000002.png"))
                .unwrap()
                .to_rgb8()
                .as_raw(),
            &[12, 34, 56]
        );
        assert_eq!(
            fs::read_to_string(folder.join("frames.csv"))
                .unwrap()
                .lines()
                .count(),
            3
        );
    }

    #[test]
    fn existing_recording_folder_refuses_all_queued_frames() {
        let temp = Temp::new();
        let writer = Writer::default();
        let sentinel = temp.0.join("frame-000001.png");
        fs::write(&sentinel, b"untouched").unwrap();
        writer.jobs.send(Job::Begin(temp.0.clone())).unwrap();
        writer
            .jobs
            .send(Job::Frame(
                Stamp {
                    slot: 0,
                    elapsed: Duration::ZERO,
                },
                frame(),
            ))
            .unwrap();
        writer.jobs.send(Job::Stop).unwrap();
        assert!(matches!(
            writer.replies.recv_timeout(Duration::from_secs(3)).unwrap(),
            Reply::Failed {
                recording: true,
                ..
            }
        ));
        assert!(matches!(
            writer.replies.recv_timeout(Duration::from_secs(3)).unwrap(),
            Reply::Stopped(0)
        ));
        assert_eq!(fs::read(sentinel).unwrap(), b"untouched");
        assert!(!temp.0.join("frames.csv").exists());
    }
}
