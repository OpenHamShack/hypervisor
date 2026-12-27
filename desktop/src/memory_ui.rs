use eframe::egui;
use icom_hv_desktop::{
    client::Info,
    firmware_files,
    memory::{self, Control, Region, Watch},
};
use std::{
    fs::OpenOptions,
    io::{self, Write},
    net::IpAddr,
    path::PathBuf,
    sync::{
        Arc,
        atomic::{AtomicUsize, Ordering},
        mpsc::{self, Receiver, SyncSender},
    },
    thread::{self, JoinHandle},
    time::{Duration, Instant},
};

enum Command {
    Read(Region, usize, usize),
    Save(Region, usize, usize, PathBuf),
    Watches(u64, Vec<Watch>),
}
enum Event {
    Loaded(Region, usize, Vec<u8>),
    Saved(PathBuf),
    Error(String),
    Watches(u64, Vec<Watch>),
}
struct Worker {
    control: Control,
    commands: SyncSender<Command>,
    events: Receiver<Event>,
    progress: Arc<AtomicUsize>,
    join: Option<JoinHandle<()>>,
}
impl Worker {
    fn start(ip: IpAddr) -> Self {
        let control = Control::new(ip);
        let c = control.clone();
        let progress = Arc::new(AtomicUsize::new(0));
        let p = progress.clone();
        let (commands, rx) = mpsc::sync_channel(4);
        let (out, events) = mpsc::channel();
        let join = thread::spawn(move || {
            let mut watches = Vec::<Watch>::new();
            let mut version = 0;
            let mut next = Instant::now();
            while c.cancelled().is_ok() {
                match rx.recv_timeout(Duration::from_millis(40)) {
                    Ok(Command::Watches(v, w)) => {
                        version = v;
                        watches = w;
                        next = Instant::now();
                    }
                    Ok(command) => {
                        p.store(0, Ordering::Relaxed);
                        let result = match command {
                            Command::Read(region, offset, length) => {
                                let mut bytes = Vec::with_capacity(length);
                                memory::chunks(
                                    offset,
                                    length,
                                    |at, n| c.read(region, at, n),
                                    |part, done| {
                                        bytes.extend_from_slice(part);
                                        p.store(done, Ordering::Relaxed);
                                        Ok(())
                                    },
                                )
                                .map(|()| Event::Loaded(region, offset, bytes))
                            }
                            Command::Save(region, offset, length, path) => {
                                save(&c, region, offset, length, path, &p).map(Event::Saved)
                            }
                            Command::Watches(..) => unreachable!(),
                        };
                        if out
                            .send(result.unwrap_or_else(|e| Event::Error(e.to_string())))
                            .is_err()
                        {
                            return;
                        }
                    }
                    Err(mpsc::RecvTimeoutError::Disconnected) => return,
                    Err(mpsc::RecvTimeoutError::Timeout) => {}
                }
                if Instant::now() >= next && !watches.is_empty() {
                    for w in &mut watches {
                        if c.cancelled().is_err() {
                            return;
                        }
                        w.update(c.read(w.region, w.address, w.length));
                    }
                    if out.send(Event::Watches(version, watches.clone())).is_err() {
                        return;
                    }
                    next = Instant::now() + Duration::from_secs(1);
                }
            }
        });
        Self {
            control,
            commands,
            events,
            progress,
            join: Some(join),
        }
    }
}
impl Drop for Worker {
    fn drop(&mut self) {
        self.control.stop.store(true, Ordering::Relaxed);
        if let Some(join) = self.join.take() {
            let _ = join.join();
        }
    }
}
fn save(
    c: &Control,
    region: Region,
    offset: usize,
    length: usize,
    path: PathBuf,
    progress: &AtomicUsize,
) -> io::Result<PathBuf> {
    memory::check_range(offset, length)?;
    let path = firmware_files::guard(&path).map_err(|e| io::Error::other(e.to_string()))?;
    let mut file = OpenOptions::new()
        .write(true)
        .create_new(true)
        .open(&path)?;
    let result = memory::chunks(
        offset,
        length,
        |at, n| c.read(region, at, n),
        |bytes, done| {
            file.write_all(bytes)?;
            progress.store(done, Ordering::Relaxed);
            Ok(())
        },
    )
    .and_then(|()| file.sync_all());
    drop(file);
    if let Err(e) = result {
        let _ = std::fs::remove_file(&path);
        return Err(e);
    }
    Ok(path)
}

pub struct MemoryUi {
    pub open: bool,
    worker: Option<Worker>,
    region: Region,
    offset: String,
    length: String,
    goto: String,
    query: String,
    hex: bool,
    found: Option<(usize, usize)>,
    jump: Option<usize>,
    bytes: Vec<u8>,
    base: usize,
    loaded_region: Region,
    status: String,
    watches: Vec<Watch>,
    watch_version: u64,
    watch_address: String,
    watch_length: String,
    save_path: String,
    pending: Option<usize>,
}
impl Default for MemoryUi {
    fn default() -> Self {
        Self {
            open: false, worker: None, region: Region::Flash, offset: "0x0".into(), length: "4096".into(),
            goto: "0x0".into(), query: String::new(), hex: true, found: None, jump: None,
            bytes: Vec::new(), base: 0, loaded_region: Region::Flash,
            status: "Read-only. Addresses are region offsets; RAM starts at the guest RAM base (RZ/A1H: 0x20000000).".into(),
            watches: Vec::new(), watch_version: 0, watch_address: "0x0".into(), watch_length: "16".into(),
            save_path: String::new(), pending: None,
        }
    }
}
impl MemoryUi {
    pub fn reset(&mut self) {
        *self = Self::default();
    }
    fn stop(&mut self) {
        self.worker = None;
        self.pending = None;
    }
    fn send(&mut self, command: Command) {
        if self
            .worker
            .as_ref()
            .is_none_or(|w| w.commands.try_send(command).is_err())
        {
            self.status = "Memory worker unavailable; close and reopen the viewer".into();
            self.pending = None;
        }
    }
    fn watch_config(&mut self) {
        self.watch_version = self.watch_version.wrapping_add(1);
        self.send(Command::Watches(self.watch_version, self.watches.clone()));
    }
    fn range(&self) -> io::Result<(usize, usize)> {
        let (at, n) = (memory::number(&self.offset)?, memory::number(&self.length)?);
        memory::check_range(at, n)?;
        Ok((at, n))
    }
    fn read(&mut self) {
        match self.range() {
            Ok((at, n)) if n <= memory::MAX_VIEW => {
                self.pending = Some(n);
                self.found = None;
                self.status = format!("Reading {} at 0x{at:x}…", self.region.name());
                self.send(Command::Read(self.region, at, n));
            }
            Ok(_) => self.status = "Load at most 32 MiB; Save range streams up to 512 MiB".into(),
            Err(e) => self.status = e.to_string(),
        }
    }
    pub fn show(&mut self, ctx: &egui::Context, address: &str, info: Option<&Info>, allowed: bool) {
        if !self.open || !allowed {
            self.stop();
        }
        if self.open && allowed && self.worker.is_none() {
            match address.trim().parse::<IpAddr>() {
                Ok(ip) => {
                    self.worker = Some(Worker::start(ip));
                    self.watch_config();
                }
                Err(_) => self.status = "Enter the board's IPv4 or IPv6 address".into(),
            }
        }
        while let Some(event) = self.worker.as_ref().and_then(|w| w.events.try_recv().ok()) {
            match event {
                Event::Loaded(region, base, bytes) => {
                    self.status = format!(
                        "Loaded {} bytes from {} at 0x{base:x}. Live regions are not atomic snapshots.",
                        bytes.len(),
                        region.name()
                    );
                    self.bytes = bytes;
                    self.base = base;
                    self.loaded_region = region;
                    self.pending = None;
                    self.jump = Some(0);
                }
                Event::Saved(path) => {
                    self.status = format!("Saved {}", path.display());
                    self.pending = None;
                }
                Event::Error(e) => {
                    self.status = e;
                    self.pending = None;
                }
                Event::Watches(version, watches) if version == self.watch_version => {
                    self.watches = watches
                }
                Event::Watches(..) => {}
            }
        }
        let mut open = self.open;
        egui::Window::new("Memory, flash and EEPROM — read only").open(&mut open)
            .default_size([850.0, 640.0]).show(ctx, |ui| {
                if let Some(w) = &self.worker { ui.label(format!("Board {}:7305", w.control.ip)); }
                ui.label("Offsets: decimal or 0x hex. RAM offsets are relative to its base; no writes are available.");
                if let Some(info) = info {
                    let sizes = info.raw.split_ascii_whitespace().filter(|s| s.starts_with("flash=") || s.starts_with("eeprom=")).collect::<Vec<_>>().join("  ");
                    ui.monospace(sizes);
                }
                ui.add_enabled_ui(allowed && self.worker.is_some() && self.pending.is_none(), |ui| {
                    ui.horizontal(|ui| {
                        egui::ComboBox::from_id_salt("memory_region").selected_text(self.region.name()).show_ui(ui, |ui| {
                            for region in Region::ALL { ui.selectable_value(&mut self.region, region, region.name()); }
                        });
                        ui.label("Offset"); ui.add(egui::TextEdit::singleline(&mut self.offset).desired_width(105.0));
                        ui.label("Length"); ui.add(egui::TextEdit::singleline(&mut self.length).desired_width(100.0));
                        if ui.button("Read range").clicked() { self.read(); }
                    });
                    ui.horizontal(|ui| {
                        ui.label("Go to offset"); ui.add(egui::TextEdit::singleline(&mut self.goto).desired_width(120.0));
                        if ui.button("Go").clicked() {
                            match memory::number(&self.goto) {
                                Ok(at) if self.loaded_region == self.region && at >= self.base && at - self.base < self.bytes.len() => self.jump = Some((at - self.base) / 16),
                                Ok(at) => { self.offset = format!("0x{at:x}"); self.read(); }
                                Err(e) => self.status = e.to_string(),
                            }
                        }
                    });
                    ui.horizontal(|ui| {
                        ui.label("Save path"); ui.text_edit_singleline(&mut self.save_path);
                        if ui.button("Save range…").clicked() {
                            match self.range() {
                                Ok((at, n)) => { self.pending = Some(n); self.send(Command::Save(self.region, at, n, self.save_path.trim().into())); }
                                Err(e) => self.status = e.to_string(),
                            }
                        }
                    });
                    ui.small("Save re-reads the selected region/range. New files only; inside a checkout use ignored private/ or scratch/.");
                });
                if let Some(total) = self.pending {
                    let done = self.worker.as_ref().map_or(0, |w| w.progress.load(Ordering::Relaxed));
                    ui.horizontal(|ui| {
                        ui.add(egui::ProgressBar::new(done as f32 / total as f32).text(format!("{done} / {total} bytes")));
                        if ui.button("Cancel read").clicked() { self.stop(); self.status = "Read cancelled; incomplete export removed".into(); }
                    });
                }
                ui.label(&self.status);
                ui.separator();
                ui.horizontal(|ui| {
                    ui.label("Search loaded bytes");
                    if ui.text_edit_singleline(&mut self.query).changed() { self.found = None; }
                    if ui.checkbox(&mut self.hex, "Hex").changed() { self.found = None; }
                    if ui.button("Find next").clicked() {
                        match memory::pattern(&self.query, self.hex) {
                            Ok(needle) => {
                                self.found = memory::search(&self.bytes, &needle, self.found.map_or(0, |(i, _)| i + 1)).map(|i| (i, needle.len()));
                                if let Some((i, _)) = self.found { self.jump = Some(i / 16); self.status = format!("Match at {} offset 0x{:x}", self.loaded_region.name(), self.base + i); }
                                else { self.status = "No match in loaded range".into(); }
                            }
                            Err(e) => self.status = e.to_string(),
                        }
                    }
                });
                ui.monospace(format!("{} snapshot, offset 0x{:08x}", self.loaded_region.name(), self.base));
                hex_view(ui, "control_hex", self.base, &self.bytes, self.found, self.jump.take());
                ui.separator();
                ui.strong("Watches — read about once a second; yellow bytes changed since the previous successful read");
                ui.add_enabled_ui(allowed && self.worker.is_some() && self.pending.is_none(), |ui| {
                    ui.horizontal(|ui| {
                        ui.label(self.region.name()); ui.label("Offset"); ui.add(egui::TextEdit::singleline(&mut self.watch_address).desired_width(110.0));
                        ui.label("Bytes (1–64)"); ui.add(egui::TextEdit::singleline(&mut self.watch_length).desired_width(45.0));
                        if ui.add_enabled(self.watches.len() < 32, egui::Button::new("Add watch")).clicked() {
                            match memory::number(&self.watch_address).and_then(|at| Watch::new(self.region, at, memory::number(&self.watch_length)?)) {
                                Ok(w) => { self.watches.push(w); self.watch_config(); }
                                Err(e) => self.status = e.to_string(),
                            }
                        }
                    });
                });
                let mut remove = None;
                egui::ScrollArea::vertical().id_salt("watches").max_height(150.0).show(ui, |ui| {
                    for (i, w) in self.watches.iter().enumerate() {
                        ui.horizontal_wrapped(|ui| {
                            if ui.small_button("×").clicked() { remove = Some(i); }
                            ui.monospace(format!("{} 0x{:08x}:", w.region.name(), w.address));
                            for (j, b) in w.bytes.iter().enumerate() {
                                ui.label(egui::RichText::new(format!("{b:02x}")).monospace().color(if w.changed[j] { ui.visuals().warn_fg_color } else { ui.visuals().text_color() }));
                            }
                            ui.monospace(w.bytes.iter().map(|b| memory::ascii(*b)).collect::<String>());
                            if !w.error.is_empty() { ui.colored_label(ui.visuals().warn_fg_color, &w.error); }
                        });
                    }
                });
                if let Some(i) = remove { self.watches.remove(i); self.watch_config(); }
                if !allowed { ui.label("Reads paused while an image operation is in progress."); }
            });
        self.open = open;
        if !open {
            self.stop();
        }
    }
}

pub fn hex_view(
    ui: &mut egui::Ui,
    id: &str,
    base: usize,
    bytes: &[u8],
    found: Option<(usize, usize)>,
    jump: Option<usize>,
) {
    let height = ui.text_style_height(&egui::TextStyle::Monospace);
    let mut scroll = egui::ScrollArea::both()
        .id_salt(id)
        .max_height(260.0)
        .auto_shrink([false, false]);
    if let Some(row) = jump {
        scroll = scroll.vertical_scroll_offset(row as f32 * (height + ui.spacing().item_spacing.y));
    }
    scroll.show_rows(ui, height, bytes.len().div_ceil(16), |ui, rows| {
        for row in rows {
            let start = row * 16;
            let part = &bytes[start..bytes.len().min(start + 16)];
            let mut job = egui::text::LayoutJob::default();
            let plain = egui::TextFormat {
                font_id: egui::FontId::monospace(height),
                color: ui.visuals().text_color(),
                ..Default::default()
            };
            job.append(&format!("{:08x}  ", base + start), 0.0, plain.clone());
            for i in 0..16 {
                let mut format = plain.clone();
                if found.is_some_and(|(at, n)| (at..at + n).contains(&(start + i))) {
                    format.background = egui::Color32::DARK_BLUE;
                    format.color = egui::Color32::WHITE;
                }
                job.append(
                    &part.get(i).map_or("   ".into(), |b| format!("{b:02x} ")),
                    0.0,
                    format,
                );
            }
            job.append(" |", 0.0, plain.clone());
            for (i, b) in part.iter().enumerate() {
                let mut format = plain.clone();
                if found.is_some_and(|(at, n)| (at..at + n).contains(&(start + i))) {
                    format.background = egui::Color32::DARK_BLUE;
                    format.color = egui::Color32::WHITE;
                }
                job.append(&memory::ascii(*b).to_string(), 0.0, format);
            }
            job.append("|", 0.0, plain);
            ui.label(job);
        }
    });
}
