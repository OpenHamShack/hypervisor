use eframe::egui;
use icom_hv_desktop::{
    audio::Session,
    client::Info,
    audio_capture::{Capture, Command, Event},
};
use std::{
    net::{IpAddr, SocketAddr},
    path::PathBuf,
    sync::atomic::Ordering,
    time::{SystemTime, UNIX_EPOCH},
};
pub struct AudioUi {
    live_ft8: bool,
    playing: bool,
    volume: f32,
    devices: Vec<speaker_output::Device>,
    device: String,
    source: Option<(IpAddr, String, String, Option<u8>)>,
    session: Option<Session>,
    error: String,
    pub capture: Capture,
    recording: bool,
    path: String,
    pub last_recording: Option<PathBuf>,
}
impl Default for AudioUi {
    fn default() -> Self {
        Self {
            live_ft8: false,
            playing: false,
            volume: 0.7,
            devices: vec![],
            device: "default".into(),
            source: None,
            session: None,
            error: String::new(),
            capture: Capture::default(),
            recording: false,
            path: String::new(),
            last_recording: None,
        }
    }
}
impl AudioUi {
    pub fn source(&mut self, ip: Option<IpAddr>, info: Option<&Info>) {
        let source = ip.zip(info).map(|(ip, i)| (ip, i.radio.clone(), i.tag.clone(), i.audio_channels()));
        if self.source != source {
            self.session = None;
            if self.recording {
                let _ = self.capture.commands.try_send(Command::Stop);
                self.recording = false;
            }
            self.source = source;
            self.sync_session();
        }
    }
    pub fn ft8(&mut self, sender: Option<std::sync::mpsc::SyncSender<icom_hv_desktop::ft8::Job>>) {
        let live = sender.is_some();
        match self.capture.commands.try_send(Command::Ft8(sender)) {
            Ok(()) => self.live_ft8 = live,
            Err(e) => self.error = e.to_string(),
        }
        self.sync_session();
    }
    fn sync_session(&mut self) {
        let supported = self.source.as_ref().is_some_and(|(_, _, _, channels)| matches!(channels, Some(1 | 2)));
        if supported && (self.playing || self.recording || self.live_ft8) {
            if self.session.is_none() {
                let ip = self.source.as_ref().unwrap().0;
                self.session = Some(Session::with_tap(
                    SocketAddr::new(ip, 7308),
                    self.device.clone(),
                    self.volume,
                    self.playing,
                    Some(self.capture.input.clone()),
                ));
            }
            if let Some(s) = &self.session {
                s.monitor.store(self.playing, Ordering::Relaxed);
                s.volume.store(self.volume.to_bits(), Ordering::Relaxed);
            }
        } else {
            self.session = None;
        }
    }
    pub fn poll(&mut self) {
        while let Ok(event) = self.capture.events.try_recv() {
            match event {
                Event::Recording(path) => {
                    self.recording = true;
                    self.error = format!("Recording {}", path.display());
                }
                Event::Saved(path) => {
                    self.recording = false;
                    self.error = format!("Saved {}", path.display());
                    self.last_recording = Some(path);
                    self.path.clear();
                }
                Event::Warning(e) => self.error = e,
                Event::Error(e) => {
                    self.recording = false;
                    self.error = e;
                }
            }
        }
        if self.playing
            && self.session.as_ref().is_some_and(|s| {
                !s.monitor.load(Ordering::Relaxed)
                    && !s.shared.lock().unwrap().output_error.is_empty()
            })
        {
            self.playing = false;
        }
        self.sync_session();
    }
    pub fn status(&self) -> (icom_hv_desktop::theme::Status, &'static str) {
        use icom_hv_desktop::theme::Status;
        if !self.error.is_empty() && !self.recording && !self.error.starts_with("Saved ") { return (Status::Error, "Audio · check output"); }
        if let Some(session) = &self.session {
            let stream = session.shared.lock().unwrap();
            if !stream.output_error.is_empty() { return (Status::Error, "Audio · check output"); }
            if self.playing && !stream.last_frame.is_some_and(|at| at.elapsed().as_millis() < 500) {
                return (Status::Warn, "Audio · waiting for samples");
            }
        }
        let supported = self.source.as_ref().is_some_and(|s| matches!(s.3, Some(1 | 2)));
        if !supported { (Status::Warn, "Audio · unavailable") }
        else if self.recording { (Status::Ok, "Audio · recording") }
        else if self.playing { (Status::Ok, "Audio · playing") }
        else { (Status::Warn, "Audio · muted") }
    }
    pub fn show(&mut self, ui: &mut egui::Ui, expert: bool) {
        let supported = self.source.as_ref().is_some_and(|(_, _, _, channels)| matches!(channels, Some(1 | 2)));
        ui.horizontal_wrapped(|ui| {
            ui.strong("Speaker audio").on_hover_text("TCP 7308");
            if ui
                .add_enabled(
                    supported,
                    egui::Button::new(if self.playing { "Mute" } else { "Play" }),
                )
                .clicked()
            {
                self.playing = !self.playing;
            }
            ui.add(egui::Slider::new(&mut self.volume, 0.0..=1.0).text("Volume"));
            let before = self.device.clone();
            ui.add_enabled_ui(!self.recording && !self.live_ft8, |ui| {
                egui::ComboBox::from_id_salt("audio-output")
                    .selected_text(
                        self.devices
                            .iter()
                            .find(|d| d.id == self.device)
                            .map_or("System default", |d| d.name.as_str()),
                    )
                    .show_ui(ui, |ui| {
                        for device in &self.devices {
                            ui.selectable_value(&mut self.device, device.id.clone(), &device.name);
                        }
                    });
            });
            if ui.button("Refresh outputs").clicked() || self.devices.is_empty() {
                match speaker_output::devices() {
                    Ok(d) => self.devices = d,
                    Err(e) => {
                        self.error = e.to_string();
                        self.devices = vec![speaker_output::Device {
                            id: "default".into(),
                            name: "System default".into(),
                        }];
                    }
                }
            }
            if before != self.device {
                self.session = None;
            }
        });
        if expert || self.recording {
        ui.horizontal_wrapped(|ui| {
            ui.add_enabled(
                !self.recording,
                egui::TextEdit::singleline(&mut self.path)
                    .desired_width(360.0)
                    .hint_text("WAV destination (blank = timestamped file)"),
            );
            if ui
                .add_enabled(
                    supported,
                    egui::Button::new(if self.recording {
                        "Stop recording"
                    } else {
                        "Record WAV"
                    }),
                )
                .clicked()
            {
                let command = if self.recording {
                    Command::Stop
                } else {
                    if self.path.trim().is_empty() {
                        let now = SystemTime::now()
                            .duration_since(UNIX_EPOCH)
                            .unwrap_or_default()
                            .as_millis();
                        self.path = std::env::current_dir()
                            .unwrap_or_default()
                            .join(format!("speaker-{now}.wav"))
                            .display()
                            .to_string();
                    }
                    Command::Record(PathBuf::from(&self.path))
                };
                match self.capture.commands.try_send(command) {
                    Ok(()) => self.recording = !self.recording,
                    Err(e) => self.error = e.to_string(),
                }
            }
            ui.small("48 kHz stereo PCM16, before volume; existing files are preserved.");
        });
        }
        self.sync_session();
        if let Some(session) = &self.session {
            let s = session.shared.lock().unwrap();
            let stats = s.jitter.stats();
            let fresh = s.last_frame.is_some_and(|t| t.elapsed().as_millis() < 500);
            let peak = if fresh { s.peak } else { 0.0 };
            let rms = if fresh { s.rms } else { 0.0 };
            let db = if peak > 0.0 {
                20.0 * peak.log10()
            } else {
                -96.0
            };
            ui.add(
                egui::ProgressBar::new(((db + 60.0) / 60.0).clamp(0.0, 1.0))
                    .text(format!(
                        "Peak {db:.1} dBFS · RMS {:.1} dBFS",
                        if rms > 0.0 { 20.0 * rms.log10() } else { -96.0 }
                    ))
                    .desired_width(350.0),
            );
            let details = |ui: &mut egui::Ui| {
            ui.small(format!(
                "{} · buffer {} ms · target {} ms · underruns {} · lost {} · capture drops {}",
                s.status,
                stats.queued_ms,
                stats.target_ms,
                stats.underruns + s.device_underruns,
                stats.lost,
                s.capture_drops
            ));
            };
            if expert { details(ui); } else { ui.collapsing("Audio details", details); }
            if !s.output_error.is_empty() {
                ui.label(&s.output_error);
            }
        } else if !supported && self.source.is_some() {
            ui.label(if self.source.as_ref().is_some_and(|s| s.3 == Some(0)) {
                "This radio image has no speaker audio."
            } else {
                "Speaker audio is unavailable. Check that your Pi image supports it."
            });
        }
        if !self.error.is_empty() {
            ui.small(&self.error);
        }
    }
}
