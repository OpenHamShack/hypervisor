// A windowed program on Windows: without this, Windows opens a console
// window beside the app and closing it quits the app.
#![cfg_attr(windows, windows_subsystem = "windows")]

mod welcome_ui;
mod console_ui;
mod screenshots;
mod capture_ui;
mod civ_ui;
mod firmware_ui;
mod memory_ui;
mod cpu_ui;
mod debug_ui;
mod inspection_ui;
mod audio_ui;
mod rf_ui;
mod gps_ui;
mod ft8_ui;
mod settings_ui;
mod wifi_ui;
use eframe::egui::{self, ColorImage, TextureHandle, TextureOptions};
use icom_hv_desktop::{
    client::{Client, Info},
    image::Geometry,
    log::LogTail,
    panel, radio,
    worker::{Command, Event, Prepared, Worker},
    theme, preferences::Preferences, onboarding::Step,
};
use std::{net::IpAddr, path::PathBuf, sync::mpsc::TrySendError, time::Duration};

fn main() -> eframe::Result {
    if screenshots::requested() {
        if let Err(e) = screenshots::run() { eprintln!("Screenshot: {e}"); std::process::exit(1); }
        return Ok(());
    }
    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default().with_inner_size([1100.0, 850.0]),
        ..Default::default()
    };
    eframe::run_native(
        "icom-hv desktop",
        options,
        Box::new(|cc| {
            theme::install(&cc.egui_ctx);
            let app = App::default();
            app.preferences.appearance.apply(&cc.egui_ctx);
            Ok(Box::new(app))
        }),
    )
}

struct App {
    preferences: Preferences,
    guided: welcome_ui::Guided,
    view: welcome_ui::View,
    show_preferences: bool,
    area: console_ui::Area,
    listen_tool: Option<console_ui::ListenTool>,
    show_log: bool,
    preview: bool,
    host_settings:settings_ui::SettingsUi,
    show_settings:bool,
    connection_pin:String,
    pin_address:String,
    wifi: wifi_ui::WifiUi,
    show_wifi: bool,
    address: String,
    worker: Option<Worker>,
    info: Option<Info>,
    indicators: panel::Indicators,
    texture: Option<(Geometry, TextureHandle)>,
    log: LogTail,
    search: String,
    follow: bool,
    scale: f32,
    status: String,
    lcd_error: String,
    log_error: String,
    picker: Option<Picker>,
    prepared: Option<Prepared>,
    busy: bool,
    radios: radio::CardRadios,
    firmware: firmware_ui::FirmwareUi,
    show_firmware: bool,
    inspection: inspection_ui::InspectionUi,
    show_inspection: bool,
    show_network: bool,
    about: bool,
    // Independent debugging windows; keep sibling panel hooks separate.
    civ: civ_ui::Console,
    show_civ: bool,
    capture: capture_ui::CaptureUi,
    show_capture: bool,
    // Debug tools live in independent modules to keep console hooks separate.
    memory: memory_ui::MemoryUi,
    cpu: cpu_ui::CpuUi,
    debug: debug_ui::DebugUi,
    rsba1_user: String,
    rsba1_password: String,
    audio: audio_ui::AudioUi,
    connected_ip: Option<IpAddr>,
    iq: Vec<icom_hv_desktop::iq::Recording>,
    iq_status: String,
    rf: rf_ui::RfUi,
    gps: gps_ui::GpsUi,
    ft8: ft8_ui::Ft8Ui,
}
impl Default for App {
    fn default() -> Self {
        Self::with_preferences(Preferences::load(&Preferences::path()))
    }
}
impl App {
    fn with_preferences(preferences: Preferences) -> Self {
        let view = if preferences.show_welcome { welcome_ui::View::Welcome } else { welcome_ui::View::Console };
        let address = if preferences.last_pi.is_empty() { "192.168.1.144".into() } else { preferences.last_pi.clone() };
        Self {
            preferences, guided: welcome_ui::Guided::default(), view, show_preferences: false, preview: false,
            area: console_ui::Area::Radio, listen_tool: None, show_log: false,
            host_settings:settings_ui::SettingsUi::default(),show_settings:false,connection_pin:String::new(),pin_address:String::new(),
            wifi: wifi_ui::WifiUi::default(),
            show_wifi: false,
            address,
            worker: None,
            info: None,
            indicators: panel::Indicators::default(),
            texture: None,
            log: LogTail::default(),
            search: String::new(),
            follow: true,
            scale: 1.0,
            status: "Enter your Pi address and connect".into(),
            lcd_error: String::new(),
            log_error: String::new(),
            picker: None,
            prepared: None,
            busy: false,
            radios: radio::CardRadios::default(),
            firmware: firmware_ui::FirmwareUi::default(),
            show_firmware: false,
            inspection: inspection_ui::InspectionUi::default(),
            show_inspection: false,
            show_network: false,
            about: false,
            civ: civ_ui::Console::default(),
            show_civ: false,
            capture: capture_ui::CaptureUi::default(),
            show_capture: false,
            memory: memory_ui::MemoryUi::default(),
            cpu: cpu_ui::CpuUi::default(),
            debug: debug_ui::DebugUi::default(),
            rsba1_user: String::new(),
            rsba1_password: String::new(),
            audio: audio_ui::AudioUi::default(),
            connected_ip: None,
            iq: Vec::new(),
            iq_status: String::new(),
            rf: rf_ui::RfUi::default(),
            gps: gps_ui::GpsUi::default(),
            ft8: ft8_ui::Ft8Ui::default(),
        }
    }
}
impl App {
    fn send(&mut self, command: Command) {
        if let Some(worker) = &self.worker {
            if let Err(e) = worker.commands.try_send(command) {
                self.status = match e {
                    TrySendError::Full(_) => "Panel queue full; try again".into(),
                    TrySendError::Disconnected(_) => {
                        "Worker stopped; disconnect and reconnect".into()
                    }
                };
                self.busy = false;
                if self.guided.state.picking.is_some() {
                    self.guided.state.pick_finished(Err("The request could not be queued. Reconnect and try again.".into()));
                }
            }
        }
    }
    fn disconnect(&mut self) {
        self.civ.disconnect();
        self.capture.reset();
        self.memory.reset();
        self.cpu.reset();
        self.debug.reset();
        self.rsba1_password.clear();
        self.wifi.clear_secrets();
        self.wifi.snapshot = None;
        self.worker = None;
        self.connected_ip = None;
        self.ft8.source(None,None);
        self.audio.ft8(None);
        self.audio.source(None, None);
        self.info = None;
        self.indicators = panel::Indicators::default();
        self.iq.clear();
        self.iq_status.clear();
        self.rf = rf_ui::RfUi::default();
        self.gps = gps_ui::GpsUi::default();
        self.texture = None;
        self.prepared = None;
        self.picker = None;
        self.busy = false;
        self.radios = radio::CardRadios::default();
        self.guided.state.disconnect();
        self.guided.find.clear();
        self.status = "Not connected".into();
    }
    fn set_info(&mut self, info: Info) {
        if self.info.is_none() {self.send(Command::FeatureWatch(true));self.send(Command::IqList);}
        if info.raw.split_ascii_whitespace().any(|w|w=="settings=1"){self.send(Command::HostGet);}
        if self
            .info
            .as_ref()
            .is_some_and(|old| old.tag != info.tag || old.radio != info.radio)
        {
            self.indicators = panel::Indicators::default();
            self.log.restart();
            self.civ.disconnect();
            self.capture.reset();
            self.memory.reset();
            self.cpu.reset();
            self.debug.reset();
            self.texture = None;
            self.prepared = None;
        }
        if self.texture.as_ref().is_some_and(|(g, _)| *g != info.lcd) {
            self.capture.reset();
            self.texture = None;
        }
        if let Some(ip) = info.network.as_ref().and_then(|n| n.debug_addr) {
            self.address = ip.to_string();
            self.connected_ip = Some(ip);
        }
        if self.ft8.source(self.connected_ip,Some(&info)) {self.audio.ft8(None);}
        self.audio.source(self.connected_ip, Some(&info));
        self.gps.info(&info);
        self.guided.state.connected(&info);
        if self.preferences.last_pi != self.address {
            self.preferences.last_pi = self.address.clone();
            self.save_preferences();
        }
        self.info = Some(info);
    }
    fn events(&mut self, ctx: &egui::Context) {
        while let Some(event) = self.worker.as_ref().and_then(|w| w.events.try_recv().ok()) {
            match event {
                Event::ConnectionFailed(message) => {
                    let remaining = std::mem::take(&mut self.guided.find);
                    self.disconnect();
                    self.guided.find = remaining;
                    self.guided.state.failed(message.clone());
                    self.status = message;
                    if let Some(ip) = self.guided.find.pop_front() {
                        self.address = ip.to_string();
                        self.pin_address.clear();
                        self.connect();
                    }
                },
                Event::Panel(state, at) => self.indicators.accept(state, at),
                Event::Gps(Ok(model)) => {self.gps.model=Some(model);self.gps.message.clear();},
                Event::Gps(Err(e)) => self.gps.message=e,
                Event::Rf(Ok(model)) => self.rf.accept(model),
                Event::Rf(Err(e)) => {self.rf.model=None; self.rf.message=e;},
                Event::HostSettings(s)=>self.host_settings.accept(s),
                Event::PinChanged(pin)=>{self.connection_pin=pin;if let Some(ip)=self.connected_ip{if let Err(_)=icom_hv_desktop::settings::save_pin(&icom_hv_desktop::settings::pin_path(),ip,&self.connection_pin){self.status="Access changed; could not save the local connection PIN".into();}}},
                Event::IqList(rows) => self.iq=rows,
                Event::IqStatus(status) => self.iq_status=status,
                Event::Wifi(Ok(snapshot)) => self.wifi.snapshot = Some(snapshot),
                Event::Wifi(Err(message)) | Event::WifiMessage(message) => self.wifi.message = message,
                Event::Info(info) => {
                    if self.info.is_none() {
                        self.status = "Connected".into();
                        self.guided.find.clear();
                    }
                    self.set_info(info);
                }
                Event::Frame(g, rgb) => {
                    let image = ColorImage::from_rgb([g.width, g.height], &rgb);
                    self.capture.frame(g, rgb);
                    if let Some((old, texture)) = &mut self.texture {
                        *old = g;
                        texture.set(image, TextureOptions::NEAREST);
                    } else {
                        self.texture =
                            Some((g, ctx.load_texture("LCD", image, TextureOptions::NEAREST)));
                    }
                    self.lcd_error.clear();
                }
                Event::Log(bytes) => {
                    self.log.update(&bytes);
                    self.log_error.clear();
                }
                Event::LcdPoll(poll) => self.capture.poll(poll),
                Event::Status(s) => self.status = s,
                Event::LcdError(s) => self.lcd_error = s,
                Event::LogError(s) => self.log_error = s,
                Event::Prepared(result) => {
                    self.busy = false;
                    match result {
                        Ok(image) => self.prepared = Some(image),
                        Err(s) => self.status = s,
                    }
                }
                Event::Radios(result) => self.radios.accept(result),
                Event::PickFinished(result) => {
                    self.guided.state.pick_finished(result.as_ref().map_err(|_| "The radio did not start. Check that its image is installed on the Pi card, then retry. Open the full console for the run details.".into()));
                    self.busy = false;
                    match result {
                        Ok(info) => {
                            self.set_info(info);
                            self.lcd_error.clear();
                            self.log_error.clear();
                            self.status = "Radio is answering; reconnecting LCD and log…".into();
                        }
                        Err(s) => self.status = format!("Could not switch radio: {s}"),
                    }
                }
                Event::BootFinished(result) => {
                    self.busy = false;
                    match result {
                        Ok(info) => {
                            self.set_info(info);
                            self.status = "New image is answering".into();
                        }
                        Err(s) => self.status = format!("RAM boot: {s}"),
                    }
                }
            }
        }
    }
}
impl App {
    fn ui(&mut self, ctx: &egui::Context) {
        self.events(ctx);
        self.audio.poll();
        self.ft8.poll();
        theme::background(ctx);
        self.civ.poll();
        self.capture.tick();
        ctx.request_repaint_after(Duration::from_millis(50));
        if !self.preview && self.worker.is_none()&&self.pin_address!=self.address {self.pin_address=self.address.clone();self.connection_pin=self.address.trim().parse().ok().map(|ip|icom_hv_desktop::settings::load_pin(&icom_hv_desktop::settings::pin_path(),ip)).filter(|p|!p.is_empty()).unwrap_or_else(icom_hv_desktop::settings::environment_token);}
        self.guided_poll(ctx);
        self.app_header(ctx);
        if !self.preferences.expert { self.hide_expert_tools(); }
        if self.view == welcome_ui::View::Console { self.console_navigation(ctx); }
        self.listen_window(ctx);
        let mut layout_change = None;
        let mut network_commands=vec![];
        egui::Window::new("Network").open(&mut self.show_network).show(ctx, |ui| {
            if let Some(info) = &self.info {
                if let Some(net) = &info.network {
                    egui::Grid::new("network_interfaces").show(ui, |ui| {
                        ui.strong("Interface"); ui.strong("Address"); ui.strong("Role"); ui.end_row();
                        ui.label("Built-in"); ui.monospace(&net.builtin_addr); ui.label(&net.builtin_role); ui.end_row();
                        ui.label(format!("USB ({}, {} Mb/s)", net.usb_state, net.usb_speed));
                        ui.monospace(&net.usb_addr); ui.label(&net.usb_role); ui.end_row();
                    });
                    ui.label(format!("Radio address: {}", net.radio_addr));
                    let mut split = net.layout == "split";
                    if ui.add_enabled(!self.busy && self.prepared.is_none() && (info.radio == "picker" || radio::known(&info.radio)),
                        egui::Checkbox::new(&mut split, "Split: built-in debug, USB radio")).changed() {
                        layout_change = Some(split);
                    }
                    ui.label("Saved on the Pi. Without an adapter, the built-in port carries both roles.");
                } else { ui.label("This image does not report network roles."); }
            } else { ui.label("Connect to the debug address to see the interfaces."); }
            network_commands=self.host_settings.network(ui);
        });
        for command in network_commands{self.send(command);}
        if self.show_settings{let commands=self.host_settings.show(ctx,&mut self.show_settings);for command in commands{self.send(command);}}
        if let Some(split) = layout_change { self.send(Command::Layout(split)); }
        if self.show_firmware {
            self.firmware.show(ctx, &mut self.show_firmware);
        }
        let service_pin=if self.info.as_ref().is_some_and(|i|i.raw.split_ascii_whitespace().any(|w|w=="access=pin")){self.connection_pin.as_str()}else{""};
        self.civ.show(
            ctx, &mut self.show_civ, self.address.trim().parse().ok(),
            self.info.as_ref(), self.busy || self.prepared.is_some(),service_pin,
        );
        self.capture.show(
            ctx, &mut self.show_capture, self.civ.log.refused, self.civ.log.ng,
        );
        self.memory.show(ctx, &self.address, self.info.as_ref(), !self.busy && self.prepared.is_none());
        self.cpu.show(ctx, &self.address, !self.busy && self.prepared.is_none(),service_pin);
        self.debug.show(ctx, &self.address, self.info.as_ref(), !self.busy && self.prepared.is_none(), &self.connection_pin);
        if self.show_inspection {
            self.inspection.show(ctx, &mut self.show_inspection);
        }
        if self.show_wifi {
            let commands = self.wifi.show(ctx, &mut self.show_wifi, self.worker.is_some() && self.info.is_some());
            for command in commands { self.send(command); }
            if !self.show_wifi { self.wifi.clear_secrets(); self.send(Command::WifiWatch(false)); }
        }
        egui::Window::new("About icom-hv desktop").open(&mut self.about).vscroll(true).show(ctx, |ui| {
            ui.label("Firmware customisation engine, profiles, recipes and loader data adapted from icom-emu.");
            ui.label(include_str!("../../LICENSES/icom-emu-MIT.txt"));
            ui.collapsing("Embedded fonts · SIL OFL 1.1", |ui| {
                ui.label(include_str!("../assets/fonts/ATTRIBUTION.txt"));
                ui.label(include_str!("../assets/fonts/Manrope-OFL.txt"));
                ui.label(include_str!("../assets/fonts/Unbounded-OFL.txt"));
            });
            #[cfg(target_os = "macos")]
            ui.collapsing("CPAL audio output · Apache-2.0", |ui| {
                ui.label(include_str!("../../LICENSES/cpal-Apache-2.0.txt"));
            });
        });
        self.preferences_window(ctx);
        if self.view == welcome_ui::View::Console { self.console_screen(ctx); }
        else { self.guided_screen(ctx); }
        if let Some(picker) = &mut self.picker {
            let mut selected = None;
            let response = egui::Modal::new(egui::Id::new("image_picker")).show(ctx, |ui| {
                selected = picker.ui(ui);
            });
            if let Some(path) = selected {
                let replacing = self
                    .info
                    .as_ref()
                    .map(|i| i.tag.clone())
                    .unwrap_or_default();
                self.picker = None;
                self.busy = true;
                self.status = "Preparing image…".into();
                self.send(Command::Prepare(path, replacing));
            } else if response.should_close() {
                self.picker = None;
            }
        }
        if let Some(image) = &self.prepared {
            let mut confirm = false;
            let mut cancel = false;
            let response = egui::Modal::new(egui::Id::new("confirm_boot")).show(ctx, |ui| {
                ui.heading("RAM-boot this image?");
                ui.label(image.path.display().to_string());
                ui.label(format!(
                    "Board: {}\nReplace run: {}\nNew run: {}\n{} bytes, CRC {:08x}",
                    self.address,
                    image.replacing,
                    image.tag,
                    image.bytes.len(),
                    image.checksum
                ));
                ui.label("The board will restart. Its SD card is not written.");
                ui.horizontal(|ui| {
                    confirm = ui.button("RAM boot").clicked();
                    cancel = ui.button("Cancel").clicked();
                });
            });
            if confirm {
                if let Some(image) = self.prepared.take() {
                    self.civ.disconnect();
                    self.capture.reset();
                    self.busy = true;
                    self.texture = None;
                    self.status =
                        "Uploading, then waiting for the new run (90 s polling window)…".into();
                    self.send(Command::Boot(image));
                }
            } else if cancel || response.should_close() {
                self.prepared = None;
            }
        }
    }
}

impl eframe::App for App {
    fn update(&mut self, ctx: &egui::Context, _: &mut eframe::Frame) { self.ui(ctx); }
}

/// Local file browser shared by all panels; supports full native paths.
struct Picker {
    title: String,
    path: String,
    entries: Vec<(PathBuf, bool)>,
    error: String,
}
impl Picker {
    fn new() -> Self {
        let mut picker = Self {
            title: "Choose a board image".into(),
            path: std::env::current_dir()
                .unwrap_or_else(|_| PathBuf::from("."))
                .display()
                .to_string(),
            entries: Vec::new(),
            error: String::new(),
        };
        picker.refresh();
        picker
    }
    fn refresh(&mut self) {
        self.entries.clear();
        self.error.clear();
        match std::fs::read_dir(&self.path) {
            Ok(entries) => {
                for entry in entries {
                    match entry {
                        Ok(entry) => {
                            let p = entry.path();
                            let is_dir = p.is_dir();
                            self.entries.push((p, is_dir));
                            if self.entries.len() >= 4096 {
                                self.error =
                                    "Showing first 4096 entries; use the path field for others"
                                        .into();
                                break;
                            }
                        }
                        Err(e) => self.error = e.to_string(),
                    }
                }
                self.entries
                    .sort_by(|a, b| b.1.cmp(&a.1).then(a.0.cmp(&b.0)));
            }
            Err(e) => self.error = e.to_string(),
        }
    }
    fn ui(&mut self, ui: &mut egui::Ui) -> Option<PathBuf> {
        ui.heading(&self.title);
        ui.label("Enter a directory or full file path, or select a file below.");
        ui.add(egui::TextEdit::singleline(&mut self.path).desired_width(600.0));
        let mut selected = None;
        ui.horizontal(|ui| {
            if ui.button("Open path").clicked() {
                let p = PathBuf::from(&self.path);
                if p.is_dir() {
                    self.refresh();
                } else if p.is_file() {
                    selected = Some(p);
                } else {
                    self.error = "Path does not exist or cannot be read".into();
                }
            }
            if ui.button("Up").clicked() {
                if let Some(parent) = PathBuf::from(&self.path).parent() {
                    self.path = parent.display().to_string();
                    self.refresh();
                }
            }
        });
        if !self.error.is_empty() {
            ui.label(&self.error);
        }
        let mut directory = None;
        egui::ScrollArea::vertical()
            .max_height(320.0)
            .show(ui, |ui| {
                for (path, is_dir) in &self.entries {
                    let label = format!(
                        "{}{}",
                        path.file_name().unwrap_or_default().to_string_lossy(),
                        if *is_dir { "/" } else { "" }
                    );
                    if ui.button(label).clicked() {
                        if *is_dir {
                            directory = Some(path.clone());
                        } else {
                            selected = Some(path.clone());
                        }
                    }
                }
            });
        if let Some(path) = directory {
            self.path = path.display().to_string();
            self.refresh();
        }
        ui.label("Escape or click outside to cancel.");
        selected
    }
}
