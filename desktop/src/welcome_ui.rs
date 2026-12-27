use super::*;
use icom_hv_desktop::{
    first_mod::{self, Evidence, Input, Run},
    onboarding::{self, Check, CheckKind, Link, LocalProbe, Welcome},
    python::Python,
    rf::Source,
    theme::{self, Appearance, Status},
};
use std::{
    collections::VecDeque,
    path::Path,
    sync::mpsc::{self, Receiver},
    sync::{
        Arc,
        atomic::{AtomicBool, Ordering},
    },
    time::{SystemTime, UNIX_EPOCH},
};

#[derive(Clone, Copy, PartialEq, Eq)]
pub enum View {
    Welcome,
    Setup,
    Console,
}
#[derive(Default)]
pub struct Guided {
    pub state: Welcome,
    pub find: VecDeque<IpAddr>,
    pub checks: Vec<Check>,
    checks_pending: Option<Receiver<Vec<Check>>>,
    pub python: Python,
    pub inputs: [String; 3],
    output: String,
    own_path: String,
    own_patch: bool,
    picker: Option<(super::Picker, usize)>,
    pending: Option<Receiver<Result<Evidence, String>>>,
    cancel: Arc<AtomicBool>,
    bench_thread: Option<std::thread::JoinHandle<()>>,
    pub evidence: Option<Evidence>,
    pub pictures: [Option<TextureHandle>; 2],
    message: String,
    result_folder: String,
}
impl Drop for Guided {
    fn drop(&mut self) {
        self.cancel.store(true, Ordering::Relaxed);
        if let Some(thread) = self.bench_thread.take() {
            let _ = thread.join();
        }
    }
}
impl App {
    pub fn save_preferences(&mut self) {
        if !self.preview && self.preferences.save(&Preferences::path()).is_err() {
            self.status =
                "Could not save desktop settings. Check your configuration folder permissions."
                    .into();
        }
    }
    pub fn connect(&mut self) {
        let Ok(ip) = self.address.trim().parse::<IpAddr>() else {
            self.guided.state.failed(
                "Enter the Pi's IPv4 or IPv6 address, such as the one on its display.".into(),
            );
            return;
        };
        if self.pin_address != self.address {
            self.pin_address = self.address.clone();
            self.connection_pin =
                icom_hv_desktop::settings::load_pin(&icom_hv_desktop::settings::pin_path(), ip);
            if self.connection_pin.is_empty() {
                self.connection_pin = icom_hv_desktop::settings::environment_token();
            }
        }
        self.log = LogTail::default();
        self.lcd_error.clear();
        self.log_error.clear();
        self.connected_ip = Some(ip);
        if !self.preview
            && icom_hv_desktop::settings::save_pin(
                &icom_hv_desktop::settings::pin_path(),
                ip,
                &self.connection_pin,
            )
            .is_err()
        {
            self.status = "Could not save this Pi's connection token.".into();
        }
        self.guided.state.connecting(self.address.clone());
        self.worker = Some(Worker::start(
            Client::new(ip).with_pin(self.connection_pin.clone()),
        ));
        if self.show_wifi {
            self.send(Command::WifiWatch(true));
        }
        self.status = "Connecting to the Pi…".into();
    }
    pub(super) fn choose_radio(&mut self, name: String) {
        self.guided.state.pick_started(name.clone());
        self.busy = true;
        self.texture = None;
        self.status = format!("Starting {}…", onboarding::display_radio(&name));
        self.send(Command::Pick(name));
    }
    fn setup_refresh(&mut self) {
        if self.preview || self.guided.checks_pending.is_some() {
            return;
        }
        let probe = LocalProbe {
            python: self.guided.python.clone(),
        };
        let dir = PathBuf::from(&self.preferences.private_dir);
        let (tx, rx) = mpsc::channel();
        self.guided.checks_pending = Some(rx);
        std::thread::spawn(move || {
            let _ = tx.send(onboarding::setup_checks(&probe, &dir, false, None));
        });
    }
    fn open_setup(&mut self) {
        self.view = View::Setup;
        self.setup_refresh();
    }
    pub fn guided_poll(&mut self, ctx: &egui::Context) {
        if let Some(rx) = &self.guided.checks_pending {
            match rx.try_recv() {
                Ok(checks) => {
                    self.guided.checks = checks;
                    self.guided.checks_pending = None;
                }
                Err(mpsc::TryRecvError::Disconnected) => {
                    self.guided.checks_pending = None;
                    self.guided.message =
                        "Setup checks stopped. Choose Check again to retry.".into();
                }
                Err(mpsc::TryRecvError::Empty) => {}
            }
        }
        if let Some(rx) = &self.guided.pending {
            match rx.try_recv() {
                Ok(result) => {
                    self.guided.pending = None;
                    match result {
                        Ok(evidence) => self.show_evidence(ctx, evidence),
                        Err(e) => {
                            self.guided.state.bench_finished(false);
                            self.guided.message = e;
                        }
                    }
                }
                Err(mpsc::TryRecvError::Disconnected) => {
                    self.guided.pending = None;
                    self.guided.state.bench_finished(false);
                    self.guided.message = "The local helper stopped. Open the result folder to inspect its report, then use a new folder for another try.".into();
                }
                Err(mpsc::TryRecvError::Empty) => {}
            }
        }
    }
    fn show_evidence(&mut self, ctx: &egui::Context, evidence: Evidence) {
        self.guided.pictures = [None, None];
        self.guided.message.clear();
        for (i, path) in [&evidence.before, &evidence.after].into_iter().enumerate() {
            if let Some(path) = path {
                match first_mod::capture_frame(path) {
                    Ok(frame) => self.guided.pictures[i] = Some(ctx.load_texture(format!("result-{i}"), ColorImage::from_rgb([frame.geometry.width, frame.geometry.height], &frame.rgb), TextureOptions::NEAREST)),
                    Err(_) => self.guided.message = "A result picture could not be opened. Inspect the capture log in the result folder.".into(),
                }
            }
        }
        self.guided.result_folder = evidence.folder.display().to_string();
        self.guided.evidence = Some(evidence);
        self.guided.state.bench_finished(true);
    }
    pub fn app_header(&mut self, ctx: &egui::Context) {
        egui::TopBottomPanel::top("app-navigation")
            .frame(
                egui::Frame::new()
                    .fill(ctx.style().visuals.panel_fill)
                    .inner_margin(egui::Margin::symmetric(24, 12)),
            )
            .show(ctx, |ui| {
                ui.horizontal_wrapped(|ui| {
                    ui.label(egui::RichText::new("icom-hv").font(theme::display(20.0)));
                    let (state, label) = match &self.guided.state.link {
                        Link::Online { radio, .. } => (Status::Ok, format!("{radio} · live")),
                        Link::Connecting(_) => (Status::Warn, "Connecting…".into()),
                        Link::Failed(_) => (Status::Error, "Connection needs attention".into()),
                        Link::Offline => (Status::Warn, "Radio · offline".into()),
                    };
                    theme::pill(ui, state, label);
                    ui.add_space(16.0);
                    if ui
                        .selectable_label(self.view == View::Welcome, "Welcome")
                        .clicked()
                    {
                        self.view = View::Welcome;
                    }
                    if ui
                        .selectable_label(self.view == View::Setup, "Setup check")
                        .clicked()
                    {
                        self.open_setup();
                    }
                    if ui
                        .selectable_label(self.view == View::Console, "Full console")
                        .clicked()
                    {
                        self.view = View::Console;
                    }
                    if ui.button("Settings").clicked() {
                        self.show_preferences = true;
                    }
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        if self.preview {
                            ui.small("REVIEW PREVIEW · synthetic data");
                        } else {
                            ui.small("Receive only");
                        }
                    });
                });
            });
    }
    pub fn preferences_window(&mut self, ctx: &egui::Context) {
        let mut open = self.show_preferences;
        let mut changed = false;
        egui::Window::new("Desktop settings")
            .open(&mut open)
            .default_width(440.0)
            .show(ctx, |ui| {
                ui.heading("Make yourself at home");
                ui.label("Appearance");
                ui.horizontal(|ui| {
                    for (value, label) in [
                        (Appearance::System, "Follow system"),
                        (Appearance::Light, "Light"),
                        (Appearance::Dark, "Dark"),
                    ] {
                        changed |= ui
                            .selectable_value(&mut self.preferences.appearance, value, label)
                            .changed();
                    }
                });
                changed |= ui
                    .checkbox(&mut self.preferences.show_welcome, "Show welcome on start")
                    .changed();
                ui.label("Console controls");
                ui.horizontal(|ui| {
                    changed |= ui
                        .selectable_value(&mut self.preferences.expert, false, "Simple")
                        .changed();
                    changed |= ui
                        .selectable_value(&mut self.preferences.expert, true, "Expert")
                        .changed();
                });
                ui.separator();
                if ui.button("First-run setup…").clicked() {
                    self.open_setup();
                }
                if self.preferences.expert && ui.button("Pi settings…").clicked() {
                    self.show_settings = true;
                    self.send(Command::HostGet);
                }
                ui.small("Your connection token stays in its separate local access file.");
            });
        self.show_preferences = open;
        if changed {
            self.preferences.appearance.apply(ctx);
            self.save_preferences();
        }
    }
    pub fn guided_screen(&mut self, ctx: &egui::Context) {
        egui::CentralPanel::default()
            .frame(
                egui::Frame::new()
                    .fill(egui::Color32::TRANSPARENT)
                    .inner_margin(theme::PAGE),
            )
            .show(ctx, |ui| {
                egui::ScrollArea::vertical().show(ui, |ui| {
                    ui.set_max_width(1120.0);
                    if self.view == View::Setup {
                        self.setup_ui(ui);
                    } else {
                        self.welcome_ui(ui);
                    }
                });
            });
        if let Some((picker, field)) = &mut self.guided.picker {
            let mut chosen = None;
            let response = egui::Modal::new(egui::Id::new("welcome-file-picker"))
                .show(ctx, |ui| chosen = picker.ui(ui));
            if let Some(path) = chosen {
                let value = path.display().to_string();
                if *field < 3 {
                    self.guided.inputs[*field] = value;
                } else {
                    self.guided.own_patch = path.extension().is_some_and(|e| {
                        e.eq_ignore_ascii_case("patch") || e.eq_ignore_ascii_case("ips")
                    });
                    self.guided.own_path = value;
                }
                self.guided.picker = None;
            } else if response.should_close() {
                self.guided.picker = None;
            }
        }
    }
    fn welcome_ui(&mut self, ui: &mut egui::Ui) {
        ui.small("WELCOME / MAKE IT YOURS");
        ui.heading("Your radio, a step at a time");
        ui.label("Connect your Pi, choose a radio and try a small display change.");
        ui.add_space(theme::SPACE);
        self.frequency_hero(ui);
        ui.add_space(theme::SPACE);
        ui.horizontal_wrapped(|ui| {
            for (i, step) in Step::ALL.into_iter().enumerate() {
                let current = self.guided.state.step == step;
                let done = match step {
                    Step::Connect => matches!(self.guided.state.link, Link::Online { .. }),
                    Step::Pick => self.guided.state.can_open(Step::Try),
                    Step::Try | Step::Result => self.guided.state.has_result,
                };
                let state = if current {
                    "Current"
                } else if done {
                    "Done"
                } else {
                    "Next"
                };
                let ink = if current {
                    egui::Color32::from_rgb(11, 16, 48)
                } else {
                    ui.visuals().text_color()
                };
                let button = egui::Button::new(
                    egui::RichText::new(format!(
                        "{}  {} · {state}",
                        (i + 1).to_string(),
                        step.title()
                    ))
                    .size(13.0)
                    .color(ink),
                )
                .fill(if current {
                    egui::Color32::from_rgb(238, 240, 255)
                } else {
                    ui.visuals().faint_bg_color
                })
                .corner_radius(255)
                .min_size(egui::vec2(0.0, 36.0));
                if ui
                    .add_enabled(self.guided.state.can_open(step), button)
                    .clicked()
                {
                    self.guided.state.navigate(step);
                }
            }
        });
        ui.add_space(theme::SPACE);
        self.radio_tiles(ui);
        ui.add_space(theme::SPACE);
        if !self.preferences.setup_seen {
            theme::card(ui).show(ui, |ui| {
                ui.horizontal_wrapped(|ui| {
                    ui.label("First time here? Check your tools and files before trying a mod.");
                    if ui.button("Check my setup").clicked() {
                        self.open_setup();
                    }
                });
            });
            ui.add_space(theme::SPACE);
        }
        theme::card(ui).show(ui, |ui| {
            ui.set_min_width(ui.available_width());
            match self.guided.state.step {
                Step::Connect => self.connect_ui(ui),
                Step::Pick => self.radio_ui(ui),
                Step::Try => self.mod_ui(ui),
                Step::Result => self.result_ui(ui),
            }
        });
        if self.guided.state.bench_running && self.guided.state.step != Step::Try {
            ui.horizontal(|ui| {
                ui.spinner();
                ui.label(
                    "Your local comparison is still running. See Try a mod for its output folder.",
                );
            });
        }
        ui.add_space(theme::SPACE * 2.0);
        ui.horizontal_wrapped(|ui| {
            if self.guided.state.step != Step::Result && ui.button("Open full console").clicked() {
                self.view = View::Console;
            }
            ui.small("All radio controls, firmware tools and diagnostics");
        });
    }
    pub(super) fn frequency_hero(&self, ui: &mut egui::Ui) {
        theme::gradient_card(ui, false, |ui| {
            ui.set_min_width(ui.available_width());
            let readout = &self.civ.readout;
            ui.small(if readout.frequency.is_some() {
                "LAST RADIO READ · RECEIVE ONLY"
            } else {
                "YOUR LIVE DISPLAY · RECEIVE ONLY"
            });
            let frequency = readout
                .frequency
                .map(|hz| format!("{:.6} MHz", hz as f64 / 1_000_000.0))
                .unwrap_or_else(|| "—.——— MHz".into());
            ui.label(egui::RichText::new(frequency).font(theme::display(if ui.available_width() < 600.0 { 30.0 } else { 42.0 })))
                .on_hover_text("Uses received frequency/mode replies from the explicitly connected CI-V console. No automatic CI-V connection or polling. Last observation clears on disconnect or a changed run.");
            ui.label(format!(
                "{} · {}",
                readout.band(),
                readout.mode.unwrap_or("Mode not reported")
            ));
            if let Link::Online { radio, build } = &self.guided.state.link {
                ui.small(format!("{radio} · Firmware build: {build}"));
            } else {
                ui.small("Connect your Pi to bring the radio's display here.");
            }
        });
    }
    pub(super) fn radio_tiles(&mut self, ui: &mut egui::Ui) {
        let tiles = radio::Tile::all(self.radios.names.as_deref(), self.info.as_ref());
        let width = ((ui.available_width() - 3.0 * theme::SPACE) / 4.0).max(148.0);
        let mut chosen = None;
        ui.horizontal_wrapped(|ui| {
            for tile in tiles {
                let status = if tile.running && tile.on_card {
                    "Running · Installed"
                } else if tile.running {
                    "Running"
                } else if tile.on_card {
                    "Installed"
                } else if self.radios.names.is_none() {
                    "Card not checked"
                } else {
                    "Not installed"
                };
                let content = |ui: &mut egui::Ui| {
                    ui.vertical(|ui| {
                        ui.set_width((width - 32.0).max(116.0));
                        ui.set_min_height(112.0);
                        let ink = if tile.running {
                            egui::Color32::WHITE
                        } else {
                            ui.visuals().text_color()
                        };
                        ui.label(
                            egui::RichText::new(&tile.label)
                                .font(theme::strong(18.0))
                                .color(ink),
                        );
                        ui.label(egui::RichText::new(status).size(13.0).color(ink));
                        if ui
                            .add_enabled(
                                (tile.launchable || tile.running)
                                    && !self.busy
                                    && self.prepared.is_none(),
                                egui::Button::new(
                                    egui::RichText::new(if tile.running {
                                        "Live"
                                    } else {
                                        "Open radio"
                                    })
                                    .color(ink),
                                ),
                            )
                            .clicked()
                            && !tile.running
                        {
                            chosen = Some(tile.name.clone());
                        }
                    });
                };
                if tile.running {
                    theme::gradient_card(ui, true, content);
                } else {
                    theme::card(ui).show(ui, content);
                }
            }
        });
        if let Some(name) = chosen {
            self.choose_radio(name);
        }
    }
    fn connect_ui(&mut self, ui: &mut egui::Ui) {
        ui.heading("1. Connect to your Pi");
        ui.label("Power on the Pi and connect this computer to the same network.");
        match &self.guided.state.link {
            Link::Offline => theme::status(ui, Status::Warn, "Not connected"),
            Link::Connecting(_) => {
                ui.horizontal(|ui| {
                    ui.spinner();
                    ui.label("Connecting…");
                });
            }
            Link::Online { radio, build } => {
                theme::status(ui, Status::Ok, format!("Connected to {radio}"));
                ui.label(format!("Firmware build: {build}"));
            }
            Link::Failed(s) => theme::status(ui, Status::Error, s),
        }
        ui.add_space(theme::SPACE);
        ui.label("Pi address");
        ui.add_enabled(
            self.worker.is_none(),
            egui::TextEdit::singleline(&mut self.address)
                .font(egui::TextStyle::Monospace)
                .desired_width(300.0),
        )
        .on_hover_text("IPv4 or IPv6 only · control port 7305");
        ui.horizontal(|ui| {
            if self.worker.is_none() {
                if theme::primary(ui, true, "Connect").clicked() { self.guided.find.clear(); self.connect(); }
                if ui.button("Find my Pi").on_hover_text("Tries only the last Pi, 192.168.1.144 and recovery Wi-Fi 192.168.4.1. No subnet scan.").clicked() {
                    self.guided.find = onboarding::candidates(&self.preferences.last_pi).into();
                    if let Some(ip) = self.guided.find.pop_front() { self.address = ip.to_string(); self.pin_address.clear(); self.connect(); }
                }
            } else if ui.button(if self.info.is_some() { "Disconnect" } else { "Cancel connection" }).clicked() { self.disconnect(); }
        });
        ui.collapsing("Connection details", |ui| {
            ui.label("Shared token (only if your Pi requires one)");
            ui.add_enabled(self.worker.is_none(), egui::TextEdit::singleline(&mut self.connection_pin).password(true).desired_width(300.0));
            ui.small("Find my Pi tries your saved address and the two documented defaults. If neither works, enter the address shown on your Pi.");
        });
        if self.info.is_some() && ui.button("Continue to radio picker").clicked() {
            self.guided.state.navigate(Step::Pick);
        }
    }
    fn radio_ui(&mut self, ui: &mut egui::Ui) {
        ui.heading("2. Pick a radio");
        self.connection_summary(ui);
        ui.label(
            "Choose an installed image to start it. Your radio settings are saved when switching.",
        );
        if self.guided.state.picking.is_some() {
            ui.horizontal(|ui| {
                ui.spinner();
                ui.label("Starting your radio…");
            });
            ui.label(&self.status);
        }
        if let Some(e) = &self.guided.state.pick_error {
            theme::status(ui, Status::Error, e);
        }
        if !self.radios.error.is_empty() {
            theme::status(
                ui,
                Status::Warn,
                "Could not check the card. Close other connected apps, then refresh.",
            );
        }
        ui.horizontal(|ui| {
            if theme::primary(
                ui,
                self.guided.state.can_open(Step::Try) && !self.busy,
                "Continue with this radio",
            )
            .clicked()
            {
                self.guided.state.navigate(Step::Try);
            }
            if ui
                .add_enabled(!self.busy, egui::Button::new("Refresh radios"))
                .clicked()
            {
                self.send(Command::Radios);
            }
        });
    }
    fn connection_summary(&self, ui: &mut egui::Ui) {
        if let Link::Online { radio, build } = &self.guided.state.link {
            theme::status(ui, Status::Ok, format!("Connected to {radio}"));
            ui.small(format!("Firmware build: {build}"));
        }
    }
    fn mod_ui(&mut self, ui: &mut egui::Ui) {
        ui.heading("3. Try a small display change");
        self.connection_summary(ui);
        ui.strong("AGC-M to AGC");
        ui.label("Change the IC-7300 1.42 medium AGC indicator's text. Its receive setting stays the same.");
        ui.label("Verify your stock file, apply the caption recipe, compare stock and mod in QEMU, then boot stock again. It checks the LCD, read-only CI-V replies and sampled traces. No Pi connection is needed.");
        self.ensure_inputs();
        ui.add_enabled_ui(!self.guided.state.bench_running, |ui| {
        ui.collapsing("Example inputs and tools", |ui| {
            ui.label("Use matching stock files and settings that show AGC-M. Enter full paths.");
            for (i, label) in ["Original IC-7300 1.42 update (.dat)", "Matching decoded stock flash (FLASH.bin)", "Working radio settings (eeprom.img)"].into_iter().enumerate() {
                ui.label(label);
                ui.horizontal(|ui| {
                    ui.add(egui::TextEdit::singleline(&mut self.guided.inputs[i]).desired_width(620.0));
                    if ui.button("Browse…").clicked() { let mut p = Picker::new(); p.title = label.into(); self.guided.picker = Some((p, i)); }
                });
            }
            ui.label("New result folder under this checkout's private/out/");
            ui.text_edit_singleline(&mut self.guided.output);
            ui.label("Python executable"); ui.text_edit_singleline(&mut self.guided.python.executable);
            let mut root = self.guided.python.root.display().to_string();
            ui.label("icom-hv checkout"); if ui.text_edit_singleline(&mut root).changed() { self.guided.python.root = root.into(); }
            ui.small("Requires offline Rust, make, llvm-objcopy and qemu-system-aarch64 with raspi4b. See notes/first-mod.md. Allow several minutes per run.");
        });
        });
        let inputs_ok = self.guided.inputs.iter().all(|s| Path::new(s).is_file());
        if !inputs_ok {
            theme::status(
                ui,
                Status::Warn,
                "Choose the three stock files in Example inputs and tools first.",
            );
        }
        if self.guided.state.bench_running {
            ui.horizontal(|ui| {
                ui.spinner();
                ui.label("Building and comparing locally… This can take several minutes.");
            });
            ui.label(format!("Reports and stage logs: {}", self.guided.output));
            if ui.button("Stop local comparison").clicked() {
                self.guided.cancel.store(true, Ordering::Relaxed);
            }
        } else if theme::primary(ui, inputs_ok, "Try caption recipe and revert").clicked() {
            self.run_mod(Input::Example);
        }
        if !self.guided.message.is_empty() {
            theme::status(ui, Status::Warn, &self.guided.message);
        }
        ui.separator();
        if ui
            .add_enabled(
                !self.guided.state.bench_running,
                egui::Button::new("Open my own patch/firmware…"),
            )
            .clicked()
        {
            let mut p = Picker::new();
            p.title = "Choose your patch or firmware".into();
            self.guided.picker = Some((p, 3));
        }
        if !self.guided.own_path.is_empty() {
            ui.label(&self.guided.own_path);
            ui.checkbox(
                &mut self.guided.own_patch,
                "This is a patch (otherwise a complete firmware image)",
            );
            ui.small("Uses the same IC-7300 comparison bench and stock flash/settings inputs. Inspect its structural check limits in the report.");
            if ui
                .add_enabled(
                    !self.guided.state.bench_running,
                    egui::Button::new("Compare my file locally"),
                )
                .clicked()
            {
                self.run_mod(if self.guided.own_patch {
                    Input::Patch(self.guided.own_path.clone().into())
                } else {
                    Input::Firmware(self.guided.own_path.clone().into())
                });
            }
        }
        if ui.button("Open firmware wizard…").clicked() {
            self.show_firmware = true;
        }
        ui.collapsing("Open a previous result", |ui| {
            ui.label("Folder containing report.json and report.md"); ui.text_edit_singleline(&mut self.guided.result_folder);
            if ui.button("Open result").clicked() {
                match Evidence::load(Path::new(&self.guided.result_folder)) {
                    Ok(e) => self.show_evidence(ui.ctx(), e),
                    Err(_) => self.guided.message = "No readable bench report in that folder. Choose the run folder containing report.json and report.md.".into(),
                }
            }
        });
    }
    fn ensure_inputs(&mut self) {
        if self.guided.inputs.iter().all(String::is_empty)
            && !self.preferences.private_dir.is_empty()
        {
            self.guided.inputs =
                onboarding::first_mod_inputs(Path::new(&self.preferences.private_dir))
                    .map(|p| p.display().to_string());
        }
        if self.guided.output.is_empty() {
            let stamp = SystemTime::now()
                .duration_since(UNIX_EPOCH)
                .unwrap_or_default()
                .as_secs();
            self.guided.output = self
                .guided
                .python
                .root
                .join(format!("private/out/desktop-caption-{stamp}"))
                .display()
                .to_string();
        }
    }
    fn run_mod(&mut self, input: Input) {
        let run = Run {
            stock: self.guided.inputs[0].clone().into(),
            baseline: self.guided.inputs[1].clone().into(),
            eeprom: self.guided.inputs[2].clone().into(),
            output: self.guided.output.clone().into(),
            input,
        };
        let python = self.guided.python.clone();
        let (tx, rx) = mpsc::channel();
        self.guided.pending = Some(rx);
        let cancel = Arc::new(AtomicBool::new(false));
        self.guided.cancel = cancel.clone();
        self.guided.evidence = None;
        self.guided.pictures = [None, None];
        self.guided.message.clear();
        self.guided.state.bench_started();
        self.guided.bench_thread = Some(std::thread::spawn(move || {
            let result = run.execute(&python, &cancel).map_err(|e| {
                if e.kind() == std::io::ErrorKind::Interrupted { "Local comparison stopped. Open its partial report from the result folder; use a new folder name for another try.".into() }
                else { "The example could not finish. Check Example inputs and tools, including QEMU with raspi4b. If a result folder was created, open its report for the failed stage; use a new folder name to retry.".into() }
            });
            let _ = tx.send(result);
        }));
    }
    fn result_ui(&mut self, ui: &mut egui::Ui) {
        ui.heading("4. See the result");
        let Some(evidence) = &self.guided.evidence else {
            ui.label("Run an example or open a previous result to compare its pictures.");
            return;
        };
        theme::status(
            ui,
            if evidence.status == "pass" {
                Status::Ok
            } else {
                Status::Warn
            },
            format!("Local comparison: {}", evidence.status),
        );
        ui.label("The caption example removes the -M suffix while retaining the AGC setting. Its report includes automatic LCD, CI-V, trace and stock recovery checks. Review the pictures too.");
        ui.columns(2, |cols| {
            for (i, col) in cols.iter_mut().enumerate() {
                col.strong(if i == 0 {
                    "Before · original firmware"
                } else {
                    "After · your mod"
                });
                if let Some(texture) = &self.guided.pictures[i] {
                    col.add(
                        egui::Image::new(texture)
                            .max_width(col.available_width())
                            .maintain_aspect_ratio(true),
                    );
                } else {
                    theme::status(
                        col,
                        Status::Warn,
                        "No checked capture available. Read the report below.",
                    );
                }
            }
        });
        if !self.guided.message.is_empty() {
            theme::status(ui, Status::Warn, &self.guided.message);
        }
        ui.label(if self.preview { "Abstract placeholders for review; no firmware or bench run was used." } else { "These are the bench's existing checked LCD captures. Pi and radio execution are separate, unrun steps." });
        ui.separator();
        ui.strong("Mod report");
        egui::ScrollArea::vertical()
            .id_salt("mod-report")
            .max_height(240.0)
            .show(ui, |ui| {
                ui.label(&evidence.report);
            });
        ui.collapsing("Details", |ui| {
            ui.label(format!(
                "Private result folder: {}",
                evidence.folder.display()
            ));
        });
        if theme::primary(ui, true, "Open full console").clicked() {
            self.view = View::Console;
        }
    }
    fn setup_ui(&mut self, ui: &mut egui::Ui) {
        ui.heading("Let's check your setup");
        ui.label("A quick check of this computer and your Pi. Audio and a receive source are optional for the text example.");
        ui.add_enabled_ui(self.guided.checks_pending.is_none(), |ui| {
            theme::card(ui).show(ui, |ui| {
                ui.set_min_width(ui.available_width());
                ui.label("Your private firmware folder");
                ui.horizontal(|ui| {
                    if ui.add(egui::TextEdit::singleline(&mut self.preferences.private_dir).desired_width((ui.available_width()-140.0).max(120.0)).hint_text("Full path to your permitted firmware files")).changed() {
                        self.guided.checks.clear();
                    }
                    if ui.button("Check again").clicked() { self.save_preferences(); self.setup_refresh(); }
                });
                ui.small("Files are checked locally. Firmware is validated by the existing tools when opened.");
                ui.collapsing("Python environment", |ui| {
                    ui.label("Prepared virtual environment's Python executable");
                    if ui.text_edit_singleline(&mut self.guided.python.executable).changed() { self.guided.checks.clear(); }
                    ui.small("To reuse it on later launches, set ICOM_HV_PYTHON. The app also finds .venv and emu/.venv in the checkout.");
                });
            });
        });
        if self.guided.checks_pending.is_some() {
            ui.horizontal(|ui| {
                ui.spinner();
                ui.label("Checking local tools and audio output…");
            });
        }
        let source = self.info.as_ref().and_then(|info| {
            self.rf.model.as_ref().and_then(|m| {
                icom_hv_desktop::rf::RADIOS
                    .iter()
                    .position(|n| *n == radio::name(info))
                    .map(|i| match m.radios[i].source {
                        Source::Off => "None · fine for display changes",
                        Source::Kiwi(_) => "KiwiSDR configured",
                        Source::Iq(_) => "Recording configured",
                    })
            })
        });
        let mut fix_connect = false;
        let mut fix_console = false;
        for check in &self.guided.checks {
            let (passed, summary) = match check.kind {
                CheckKind::Pi if !self.preview => (
                    self.info.is_some(),
                    if self.info.is_some() {
                        "Pi answered"
                    } else {
                        "Not connected"
                    },
                ),
                CheckKind::Rf if !self.preview => (
                    source.is_some(),
                    source.unwrap_or("Connect and choose a radio to check"),
                ),
                _ => (check.passed, check.summary.as_str()),
            };
            ui.add_space(theme::SPACE);
            theme::card(ui).show(ui, |ui| {
                ui.set_min_width(ui.available_width());
                theme::status(
                    ui,
                    if passed { Status::Ok } else { Status::Warn },
                    format!("{} · {summary}", check.title),
                );
                if !passed {
                    egui::CollapsingHeader::new("How to fix")
                        .id_salt(format!("fix-{:?}", check.kind))
                        .show(ui, |ui| {
                            ui.label(&check.fix);
                        });
                    if check.kind == CheckKind::Pi && ui.button("Fix · connect to Pi").clicked() {
                        fix_connect = true;
                    }
                    if matches!(check.kind, CheckKind::Rf | CheckKind::Audio)
                        && ui.button("Fix · open console").clicked()
                    {
                        fix_console = true;
                    }
                }
            });
        }
        if fix_connect {
            self.view = View::Welcome;
            self.guided.state.step = Step::Connect;
        }
        if fix_console {
            self.view = View::Console;
        }
        if self.guided.checks.is_empty() && self.guided.checks_pending.is_none() {
            ui.label("Choose a private folder and Check again to see the checks.");
        }
        ui.add_space(theme::SPACE * 2.0);
        if theme::primary(ui, true, "Back to Welcome").clicked() {
            self.preferences.setup_seen = true;
            self.save_preferences();
            self.view = View::Welcome;
        }
        if !self.guided.message.is_empty() {
            ui.label(&self.guided.message);
        }
    }
}
