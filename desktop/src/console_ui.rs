//! Workspace navigation only; original panels and command handlers stay shared.
use super::*;
use icom_hv_desktop::{
    onboarding,
    rf::{self, Source},
    theme::Status,
};

#[derive(Clone, Copy, Default, Debug, PartialEq, Eq)]
pub enum Area {
    #[default]
    Radio,
    Listen,
    Mods,
    Debug,
}
impl Area {
    pub const ALL: [Self; 4] = [Self::Radio, Self::Listen, Self::Mods, Self::Debug];
    fn title(self) -> &'static str {
        match self {
            Self::Radio => "Radio",
            Self::Listen => "Listen",
            Self::Mods => "Mods",
            Self::Debug => "Debug",
        }
    }
    fn detail(self) -> &'static str {
        match self {
            Self::Radio => "Display & front panel",
            Self::Listen => "Sources & speaker audio",
            Self::Mods => "Make a change",
            Self::Debug => "Inspect & diagnose",
        }
    }
}
#[derive(Clone, Copy)]
pub enum ListenTool {
    Source,
    Audio,
    Ft8,
    Iq,
}
impl App {
    pub(super) fn hide_expert_tools(&mut self) {
        if self.area == Area::Debug {
            self.area = Area::Radio;
        }
        if matches!(self.listen_tool, Some(ListenTool::Ft8 | ListenTool::Iq)) {
            self.listen_tool = None;
        }
        if self.show_civ {
            self.civ.disconnect();
            self.show_civ = false;
        }
        self.cpu.open = false;
        self.memory.open = false;
        self.debug.open = false;
        self.show_capture = false;
        self.show_log = false;
        self.show_network = false;
        self.show_settings = false;
        if self.show_wifi {
            self.show_wifi = false;
            self.wifi.clear_secrets();
            self.send(Command::WifiWatch(false));
        }
    }
    pub(super) fn console_navigation(&mut self, ctx: &egui::Context) {
        egui::TopBottomPanel::top("workspace-status")
            .frame(egui::Frame::new().inner_margin(egui::Margin::symmetric(24, 12)))
            .show(ctx, |ui| {
                ui.horizontal_wrapped(|ui| {
                    let connected = self.info.is_some();
                    let connecting = self.worker.is_some() && !connected;
                    theme::pill(
                        ui,
                        if connected { Status::Ok } else { Status::Warn },
                        if connected {
                            "Pi · connected"
                        } else if connecting {
                            "Pi · connecting"
                        } else {
                            "Pi · offline"
                        },
                    );
                    let radio = self
                        .info
                        .as_ref()
                        .map(|i| onboarding::display_radio(&radio::name(i)));
                    theme::pill(
                        ui,
                        if connected
                            && !self.busy
                            && self.info.as_ref().is_some_and(|i| i.radio != "picker")
                        {
                            Status::Ok
                        } else {
                            Status::Warn
                        },
                        format!(
                            "Radio · {}",
                            if self.busy {
                                "starting…"
                            } else {
                                radio.as_deref().unwrap_or("not running")
                            }
                        ),
                    );
                    let (state, label) = self.receive_status();
                    theme::pill(ui, state, label);
                    let (state, label) = self.audio.status();
                    theme::pill(
                        ui,
                        state,
                        if self.preview {
                            "Audio · muted (preview)"
                        } else {
                            label
                        },
                    );
                    if self.preferences.expert {
                        ui.add(
                            egui::TextEdit::singleline(&mut self.address)
                                .font(egui::TextStyle::Monospace)
                                .desired_width(145.0),
                        )
                        .on_hover_text("Pi address · TCP control 7305");
                    }
                    if self.worker.is_some() {
                        if ui
                            .button(if connected {
                                "Disconnect"
                            } else {
                                "Cancel connection"
                            })
                            .clicked()
                        {
                            self.disconnect();
                        }
                    } else if !connected && ui.button("Connect to Pi").clicked() {
                        if self.preferences.expert {
                            self.connect();
                        } else {
                            self.view = welcome_ui::View::Welcome;
                            self.guided.state.navigate(Step::Connect);
                        }
                    }
                });
            });
        egui::SidePanel::left("workspace-navigation")
            .exact_width(210.0)
            .resizable(false)
            .frame(
                egui::Frame::new()
                    .fill(ctx.style().visuals.faint_bg_color)
                    .inner_margin(16),
            )
            .show(ctx, |ui| {
                ui.small("YOUR WORKSPACE");
                ui.add_space(8.0);
                let was_expert = self.preferences.expert;
                ui.horizontal(|ui| {
                    ui.selectable_value(&mut self.preferences.expert, false, "Simple");
                    ui.selectable_value(&mut self.preferences.expert, true, "Expert");
                });
                if was_expert != self.preferences.expert {
                    self.save_preferences();
                }
                if !self.preferences.expert {
                    self.hide_expert_tools();
                }
                ui.add_space(20.0);
                for area in Area::ALL {
                    if area == Area::Debug && !self.preferences.expert {
                        continue;
                    }
                    let selected = self.area == area;
                    let title = format!("{}\n{}", area.title(), area.detail());
                    let response = if selected {
                        let card = theme::gradient_card(ui, true, |ui| {
                            ui.set_width(ui.available_width());
                            ui.label(
                                egui::RichText::new(area.title())
                                    .font(theme::strong(18.0))
                                    .color(egui::Color32::WHITE),
                            );
                            ui.label(
                                egui::RichText::new(area.detail())
                                    .size(12.0)
                                    .color(egui::Color32::WHITE),
                            );
                        });
                        ui.interact(
                            card.response.rect,
                            ui.id().with(area.title()),
                            egui::Sense::click(),
                        )
                    } else {
                        ui.add(
                            egui::Button::new(title)
                                .min_size(egui::vec2(ui.available_width(), 72.0)),
                        )
                    };
                    if response.clicked() {
                        self.area = area;
                    }
                    ui.add_space(8.0);
                }
                ui.add_space(16.0);
                ui.small(if self.preferences.expert {
                    "All tools are available."
                } else {
                    "Start here. Expert adds diagnostics and advanced listening."
                });
                ui.add_space(16.0);
                if ui.button("Desktop settings").clicked() {
                    self.show_preferences = true;
                }
                if ui.button("About & licences").clicked() {
                    self.about = true;
                }
                ui.add_space(16.0);
                theme::pill(ui, Status::Ok, "Receive only");
            });
        egui::SidePanel::right("workspace-tools")
            .default_width(290.0)
            .width_range(260.0..=400.0)
            .frame(egui::Frame::new().inner_margin(16))
            .show(ctx, |ui| {
                egui::ScrollArea::vertical()
                    .id_salt("workspace-tools-scroll")
                    .show(ui, |ui| {
                        ui.label(egui::RichText::new(self.area.title()).font(theme::display(19.0)));
                        ui.label(self.area.detail());
                        ui.add_space(16.0);
                        match self.area {
                            Area::Radio => self.radio_tools(ui),
                            Area::Listen => self.listen_tools(ui),
                            Area::Mods => self.mod_tools(ui),
                            Area::Debug => self.debug_tools(ui),
                        }
                    });
            });
    }
    fn receive_status(&self) -> (Status, String) {
        let Some(model) = self.rf.model.as_ref().filter(|m| {
            self.info
                .as_ref()
                .is_some_and(|i| m.active == radio::name(i))
        }) else {
            return (Status::Warn, "RF source · not reported".into());
        };
        let source = rf::RADIOS
            .iter()
            .position(|r| *r == model.active)
            .map(|i| &model.radios[i].source);
        let kind = match source {
            Some(Source::Off) => "None",
            Some(Source::Kiwi(_)) => "KiwiSDR",
            Some(Source::Iq(_)) => "I/Q recording",
            None => "not reported",
        };
        // A configured source is not proof that samples are arriving. Match the
        // model's actual state, and keep unrecognised peer text in Details.
        let state = match model.state.as_str() {
            "playing" | "network" => Status::Ok,
            "error" => Status::Error,
            _ => Status::Warn,
        };
        let note = match model.state.as_str() {
            "playing" => "playing",
            "network" => "network selected",
            "stopped" | "off" => "stopped",
            "error" => "check source",
            "waiting" => "waiting",
            _ => "not confirmed",
        };
        (state, format!("RF source · {kind} · {note}"))
    }
    fn radio_tools(&mut self, ui: &mut egui::Ui) {
        ui.strong("Radios on your Pi");
        let mut chosen = None;
        for tile in radio::Tile::all(self.radios.names.as_deref(), self.info.as_ref()) {
            let content = |ui: &mut egui::Ui| {
                ui.set_min_width(ui.available_width());
                if tile.running {
                    ui.visuals_mut().override_text_color = Some(egui::Color32::WHITE);
                }
                let ink = if tile.running {
                    egui::Color32::WHITE
                } else {
                    ui.visuals().text_color()
                };
                ui.label(
                    egui::RichText::new(&tile.label)
                        .font(theme::strong(16.0))
                        .color(ink),
                );
                let status = if self.preferences.expert {
                    tile.status.as_str()
                } else if tile.running {
                    "Running"
                } else if tile.on_card {
                    "Installed"
                } else if self.radios.names.is_none() {
                    "Card not checked"
                } else {
                    "Not installed"
                };
                ui.label(egui::RichText::new(status).size(13.0).color(ink));
                if !tile.running
                    && ui
                        .add_enabled(
                            tile.launchable && !self.busy && self.prepared.is_none(),
                            egui::Button::new("Open radio"),
                        )
                        .clicked()
                {
                    chosen = Some(tile.name.clone());
                }
            };
            if tile.running {
                theme::gradient_card(ui, true, content);
            } else {
                theme::card(ui).show(ui, content);
            }
            ui.add_space(8.0);
        }
        if let Some(name) = chosen {
            self.choose_radio(name);
        }
        if ui
            .add_enabled(self.worker.is_some(), egui::Button::new("Refresh radios"))
            .clicked()
        {
            self.send(Command::Radios);
        }
        if !self.radios.error.is_empty() {
            theme::status(
                ui,
                Status::Warn,
                "Could not refresh the card listing. Try again.",
            );
            ui.collapsing("Card listing details", |ui| {
                ui.label(&self.radios.error);
            });
        }
        if self.preferences.expert {
            ui.separator();
            if ui.button("CI-V console…").clicked() {
                self.show_civ = true;
            }
            self.gps.show(ui);
            if ui.button("Network…").clicked() {
                self.show_network = true;
                self.send(Command::HostGet);
            }
            if ui.button("Wi-Fi…").clicked() {
                self.show_wifi = true;
                self.send(Command::WifiWatch(true));
            }
            if ui.button("Pi settings…").clicked() {
                self.show_settings = true;
                self.send(Command::HostGet);
            }
        }
        ui.collapsing("Connection details", |ui| {
            ui.label("Pi address");
            ui.add_enabled(
                self.worker.is_none(),
                egui::TextEdit::singleline(&mut self.address).desired_width(180.0),
            );
            ui.label("Shared token (if required)");
            ui.add_enabled(
                self.worker.is_none(),
                egui::TextEdit::singleline(&mut self.connection_pin)
                    .password(true)
                    .desired_width(180.0),
            );
            if let Some(info) = &self.info {
                ui.label(&info.raw);
            }
            ui.label(&self.status);
            if self.worker.is_some() {
                ui.collapsing("RS-BA1 login", |ui| {
                    ui.label("Save the radio-client login on the Pi. Clients must reconnect.");
                    ui.label("User");
                    ui.add(
                        egui::TextEdit::singleline(&mut self.rsba1_user)
                            .desired_width(180.0)
                            .char_limit(16),
                    );
                    ui.label("Password");
                    ui.add(
                        egui::TextEdit::singleline(&mut self.rsba1_password)
                            .password(true)
                            .desired_width(180.0)
                            .char_limit(16),
                    );
                    if ui
                        .add_enabled(
                            !self.busy
                                && !self.rsba1_user.is_empty()
                                && !self.rsba1_password.is_empty(),
                            egui::Button::new("Save login"),
                        )
                        .clicked()
                    {
                        let password = std::mem::take(&mut self.rsba1_password);
                        self.send(Command::Rsba1Login(self.rsba1_user.clone(), password));
                    }
                });
            }
        });
    }
    fn tool(ui: &mut egui::Ui, title: &str, detail: &str) -> bool {
        let clicked = ui
            .add(egui::Button::new(title).min_size(egui::vec2(ui.available_width(), 38.0)))
            .clicked();
        ui.label(
            egui::RichText::new(detail)
                .size(13.0)
                .color(theme::muted(ui.visuals().dark_mode)),
        );
        ui.add_space(12.0);
        clicked
    }
    fn listen_tools(&mut self, ui: &mut egui::Ui) {
        if Self::tool(
            ui,
            "Receive source…",
            "Choose None, KiwiSDR or a recording.",
        ) {
            self.listen_tool = Some(ListenTool::Source);
        }
        if Self::tool(ui, "Speaker audio…", "Listen, mute and change the volume.") {
            self.listen_tool = Some(ListenTool::Audio);
        }
        if self.preferences.expert {
            if Self::tool(
                ui,
                "FT8 decodes…",
                "Decode live receive audio or a saved WAV.",
            ) {
                self.listen_tool = Some(ListenTool::Ft8);
            }
            if Self::tool(
                ui,
                "I/Q recordings…",
                "Play receive samples from the Pi's storage.",
            ) {
                self.listen_tool = Some(ListenTool::Iq);
            }
        }
        ui.small(
            "A source feeds the virtual receiver. Speaker audio plays its output on this computer.",
        );
    }
    fn mod_tools(&mut self, ui: &mut egui::Ui) {
        if Self::tool(
            ui,
            "Try your first mod",
            "A local AGC caption recipe with automatic checks and stock recovery.",
        ) {
            self.view = welcome_ui::View::Welcome;
            self.guided
                .state
                .navigate(if self.guided.state.can_open(Step::Try) {
                    Step::Try
                } else {
                    Step::Connect
                });
        }
        if Self::tool(
            ui,
            "Firmware wizard…",
            "Customise your own supported firmware file.",
        ) {
            self.show_firmware = true;
        }
        if Self::tool(
            ui,
            "Diff / pre-flash…",
            "Compare a candidate with your trusted original.",
        ) {
            self.show_inspection = true;
        }
        ui.add_enabled_ui(
            self.info.as_ref().is_some_and(|i| !i.tag.is_empty())
                && !self.busy
                && self.prepared.is_none(),
            |ui| {
                if Self::tool(
                    ui,
                    "Push image…",
                    "Review a local hypervisor image for a Pi RAM boot.",
                ) {
                    self.picker = Some(Picker::new());
                }
            },
        );
        ui.small("Original firmware stays private. Review the output before using it.");
    }
    fn debug_tools(&mut self, ui: &mut egui::Ui) {
        if Self::tool(ui, "CPU / GDB…", "Registers, breakpoints and disassembly.") {
            self.cpu.open = true;
        }
        if Self::tool(ui, "Memory…", "Read-only hex and ASCII inspection.") {
            self.memory.open = true;
        }
        if Self::tool(
            ui,
            "Capture / stats…",
            "Save the display, record frames and inspect timing.",
        ) {
            self.show_capture = true;
        }
        if Self::tool(ui, "Pi debug…", "Inspect the running Pi's debug state.") {
            self.debug.open = true;
        }
        if Self::tool(
            ui,
            if self.show_log {
                "Hide log"
            } else {
                "Show log"
            },
            "Search and follow the Pi's log.",
        ) {
            self.show_log = !self.show_log;
        }
    }
    pub(super) fn listen_window(&mut self, ctx: &egui::Context) {
        let Some(tool) = self.listen_tool else { return };
        let mut open = true;
        let title = match tool {
            ListenTool::Source => "Receive source",
            ListenTool::Audio => "Speaker audio",
            ListenTool::Ft8 => "FT8 decodes",
            ListenTool::Iq => "I/Q recordings",
        };
        egui::Window::new(title).open(&mut open).default_width(820.0).vscroll(true).show(ctx, |ui| {
            match tool {
                ListenTool::Audio => {
                    if self.preview { ui.label("Synthetic preview · audio is muted. No audio device was opened."); }
                    else { self.audio.show(ui, self.preferences.expert); }
                    if self.preferences.expert { for command in self.host_settings.audio(ui) { self.send(command); } }
                }
                ListenTool::Source => {
                    if !self.preferences.expert {
                        let (state, label) = self.receive_status();
                        theme::status(ui, state, label);
                        ui.label("None is fine when trying a display mod. Choose a source to hear a signal.");
                        if ui.add_enabled(self.info.is_some() && !self.busy && self.prepared.is_none(), egui::Button::new("Use no receive source")).clicked() {
                            if let Some(info) = &self.info { self.send(Command::RfSelect(radio::name(info), Source::Off)); }
                        }
                    }
                    let expert = self.preferences.expert;
                    let mut show_source = |ui: &mut egui::Ui| {
                        for command in self.rf.show(ui, self.info.is_some() && !self.busy && self.prepared.is_none(), &self.iq) { self.send(command); }
                    };
                    if expert { show_source(ui); } else { ui.collapsing("Source details and choices", show_source); }
                }
                ListenTool::Ft8 => {
                    if let Some(sender) = self.ft8.show(ui, self.audio.last_recording.as_deref()) { self.audio.ft8(sender); }
                }
                ListenTool::Iq => self.iq_controls(ui),
            }
        });
        if !open {
            self.listen_tool = None;
        }
    }
    pub(super) fn console_screen(&mut self, ctx: &egui::Context) {
        if self.show_log && self.preferences.expert {
            self.log_panel(ctx);
        }
        egui::CentralPanel::default().frame(egui::Frame::new().inner_margin(24)).show(ctx, |ui| {
            egui::ScrollArea::vertical().id_salt("radio-workspace").show(ui, |ui| {
                ui.small("RADIO WORKSPACE");
                self.frequency_hero(ui);
                ui.add_space(16.0);
                theme::card(ui).show(ui, |ui| {
                    ui.set_min_width(ui.available_width());
                    self.live_display(ui);
                    ui.add_space(12.0);
                    ui.separator();
                    self.front_panel(ui);
                });
                if let Some(info) = &self.info {
                    ui.small(format!("{} · Firmware build: {}", onboarding::display_radio(&radio::name(info)), onboarding::firmware_build(info)));
                }
                if !self.preferences.expert {
                    ui.small("Use the display and tuning controls just like the radio. More tools are in Expert.");
                }
            });
        });
    }
    fn live_display(&mut self, ui: &mut egui::Ui) {
        ui.horizontal_wrapped(|ui| {
            ui.strong("Live display");
            if self.preferences.expert {
                ui.add(egui::Slider::new(&mut self.scale, 0.5..=3.0).text("Scale"));
                if ui.button("1:1").clicked() {
                    self.scale = 1.0;
                }
            }
        });
        if !self.lcd_error.is_empty() {
            theme::status(
                ui,
                Status::Warn,
                "The display has not refreshed. Keeping the last frame.",
            );
            ui.collapsing("Display error details", |ui| {
                ui.label(&self.lcd_error);
            });
        }
        if self.preview {
            self.synthetic_display(ui);
            return;
        }
        let mut tap = None;
        if let Some((g, texture)) = &self.texture {
            let details = format!(
                "{} × {} pixels · stride {} bytes",
                g.width, g.height, g.stride
            );
            if self.preferences.expert {
                ui.small(&details);
            }
            let can_tap = !self.busy
                && self.prepared.is_none()
                && self
                    .info
                    .as_ref()
                    .is_some_and(|i| i.radio == "picker" || panel::for_radio(&i.radio).is_some());
            let scale = if self.preferences.expert {
                self.scale
            } else {
                (ui.available_width() / g.width as f32).min(1.5)
            };
            egui::ScrollArea::horizontal()
                .id_salt("live-display-scroll")
                .show(ui, |ui| {
                    let size = egui::vec2(g.width as f32, g.height as f32) * scale;
                    let response = ui
                        .add(
                            egui::Image::new((texture.id(), size))
                                .fit_to_exact_size(size)
                                .sense(if can_tap {
                                    egui::Sense::click()
                                } else {
                                    egui::Sense::hover()
                                }),
                        )
                        .on_hover_text(details);
                    if response.clicked() {
                        if let Some(pos) = response.interact_pointer_pos() {
                            let rel = (pos - response.rect.min) / response.rect.size();
                            tap = Some(Command::Tap(
                                *g,
                                ((rel.x * g.width as f32) as usize).min(g.width - 1),
                                ((rel.y * g.height as f32) as usize).min(g.height - 1),
                            ));
                        }
                    }
                });
        } else {
            let (rect, _) = ui.allocate_exact_size(
                egui::vec2(ui.available_width(), 230.0),
                egui::Sense::hover(),
            );
            ui.painter()
                .rect_filled(rect, 14, ui.visuals().extreme_bg_color);
            ui.painter().text(
                rect.center(),
                egui::Align2::CENTER_CENTER,
                if self.info.is_some() {
                    "Waiting for a display frame…"
                } else {
                    "Connect your Pi to see the live display"
                },
                egui::FontId::proportional(15.0),
                theme::muted(ui.visuals().dark_mode),
            );
        }
        if let Some(command) = tap {
            self.send(command);
        }
    }
    fn synthetic_display(&self, ui: &mut egui::Ui) {
        let size = egui::vec2(
            ui.available_width(),
            (ui.available_width() * 0.50).min(260.0),
        );
        let (rect, _) = ui.allocate_exact_size(size, egui::Sense::hover());
        let painter = ui.painter_at(rect);
        painter.rect_filled(rect, 14, egui::Color32::from_rgb(9, 15, 36));
        painter.text(
            rect.min + egui::vec2(18.0, 16.0),
            egui::Align2::LEFT_TOP,
            "SYNTHETIC DISPLAY / NO FIRMWARE",
            egui::FontId::proportional(12.0),
            theme::MINT,
        );
        let scope = rect.shrink2(egui::vec2(18.0, 50.0));
        for i in 0..9 {
            let x = egui::lerp(scope.left()..=scope.right(), i as f32 / 8.0);
            painter.line_segment(
                [egui::pos2(x, scope.top()), egui::pos2(x, scope.bottom())],
                egui::Stroke::new(1.0_f32, egui::Color32::from_white_alpha(14)),
            );
        }
        for i in 0..5 {
            let y = egui::lerp(scope.top()..=scope.bottom(), i as f32 / 4.0);
            painter.line_segment(
                [egui::pos2(scope.left(), y), egui::pos2(scope.right(), y)],
                egui::Stroke::new(1.0_f32, egui::Color32::from_white_alpha(14)),
            );
        }
        let points = (0..160)
            .map(|i| {
                let x = i as f32 / 159.0;
                let peak = (-((x - 0.37) / 0.04).powi(2)).exp() * 0.67
                    + (-((x - 0.72) / 0.06).powi(2)).exp() * 0.40;
                egui::pos2(
                    scope.left() + scope.width() * x,
                    scope.bottom()
                        - scope.height() * (0.12 + peak + (x * 130.0).sin().abs() * 0.07),
                )
            })
            .collect();
        painter.add(egui::Shape::line(
            points,
            egui::Stroke::new(2.0_f32, theme::MINT),
        ));
        painter.text(
            rect.left_bottom() + egui::vec2(18.0, -14.0),
            egui::Align2::LEFT_BOTTOM,
            "Review fixture · no Pi, radio or receive source",
            egui::FontId::proportional(12.0),
            egui::Color32::from_rgb(183, 188, 225),
        );
    }
    fn front_panel(&mut self, ui: &mut egui::Ui) {
        ui.strong("Front panel");
        ui.add_enabled_ui(!self.busy && self.prepared.is_none(), |ui| {
            let Some(info) = &self.info else {
                ui.label("Radio controls appear after connecting.");
                return;
            };
            let Some(p) = panel::for_radio(&info.radio) else {
                ui.label("No panel controls for this radio. Display and log are available.");
                return;
            };
            if p.provisional {
                ui.small("Experimental IC-7610 · available controls depend on the running image.");
            }
            if radio::name(info) == "ic7300" {
                let state = if self.busy {
                    radio3d::leds::Leds::UNKNOWN
                } else {
                    self.indicators.current(std::time::Instant::now())
                };
                ui.horizontal_wrapped(|ui| {
                    for (label, bits) in [
                        ("Power", radio3d::leds::POWER),
                        ("TX/RX", radio3d::leds::RX | radio3d::leds::TX),
                    ] {
                        let c = state.colour(bits);
                        let known = state.known & bits == bits;
                        let text = if !known {
                            "unavailable"
                        } else if state.on & bits == 0 {
                            "off"
                        } else if bits & state.on & radio3d::leds::TX != 0 {
                            "TX indicated"
                        } else {
                            "on"
                        };
                        let (rect, _) =
                            ui.allocate_exact_size(egui::vec2(12.0, 16.0), egui::Sense::hover());
                        ui.painter().circle_filled(
                            rect.center(),
                            3.5,
                            egui::Color32::from_rgb((c >> 16) as u8, (c >> 8) as u8, c as u8),
                        );
                        ui.small(format!("{label} · {text}"));
                    }
                });
            }
            let mut command = None;
            ui.horizontal_wrapped(|ui| {
                for &key in p.keys {
                    let label = match key {
                        "MENU" => "Menu",
                        "FUNCTION" => "Functions",
                        "QUICK" => "Quick menu",
                        "EXIT" => "Exit",
                        "M_SCOPE" => "Scope",
                        "A_B" => "Swap VFOs",
                        "V_M" | "VFO_MEMORY" => "Memory / VFO",
                        _ if !self.preferences.expert => continue,
                        _ => key,
                    };
                    let refused = panel::refused(key);
                    if ui
                        .add_enabled(!refused, egui::Button::new(label))
                        .on_hover_text(key)
                        .on_disabled_hover_text("Refused: nothing may transmit")
                        .clicked()
                    {
                        command = Some(Command::Press(key.into()));
                    }
                }
            });
            ui.horizontal_wrapped(|ui| {
                for &encoder in p.encoders {
                    let label = if self.preferences.expert {
                        encoder
                    } else {
                        match encoder {
                            "MAIN_DIAL" => "Tune",
                            "MULTI" => "Multi control",
                            "PBT_IN" => "Inner filter",
                            "PBT_OUT" => "Outer filter",
                            _ => "Radio dial",
                        }
                    };
                    ui.group(|ui| {
                        ui.horizontal(|ui| {
                            ui.label(label).on_hover_text(encoder);
                            if ui.small_button("−").clicked() {
                                command = Some(Command::Turn(encoder.into(), -1));
                            }
                            if ui.small_button("+").clicked() {
                                command = Some(Command::Turn(encoder.into(), 1));
                            }
                        });
                    });
                }
            });
            if let Some(command) = command {
                self.send(command);
            }
        });
    }
    fn iq_controls(&mut self, ui: &mut egui::Ui) {
        ui.collapsing("USB I/Q recordings", |ui| {
            let mut command = None;
            ui.horizontal(|ui| {
                if ui
                    .add_enabled(
                        self.worker.is_some(),
                        egui::Button::new("Refresh recordings"),
                    )
                    .clicked()
                {
                    command = Some(Command::IqList);
                }
                if ui
                    .add_enabled(self.worker.is_some(), egui::Button::new("Stop playback"))
                    .clicked()
                {
                    command = Some(Command::IqStop);
                }
            });
            ui.label(&self.iq_status);
            let radio = self.info.as_ref().map_or("", |i| i.radio.as_str());
            ui.label("Recordings overlapping this radio's coverage. Tune with the radio's dial.");
            if radio == "ic705" {
                ui.label("IC-705 RF/audio sink is not modelled yet; use IC-7300 or IC-9700.");
            }
            egui::ScrollArea::vertical()
                .max_height(220.0)
                .show(ui, |ui| {
                    for r in self.iq.iter().filter(|r| r.covers(radio)) {
                        ui.horizontal(|ui| {
                            if ui
                                .add_enabled(
                                    r.ready && radio != "ic705" && self.worker.is_some(),
                                    egui::Button::new("Play"),
                                )
                                .clicked()
                            {
                                command = Some(Command::IqPlay(r.path.clone()));
                            }
                            ui.label(format!(
                                "{} · {} Hz · {} samples/s",
                                r.path, r.centre, r.rate
                            ));
                        });
                        if !r.reason.is_empty() {
                            ui.label(&r.reason);
                        }
                    }
                });
            if let Some(c) = command {
                self.send(c);
            }
        });
    }
    fn log_panel(&mut self, ctx: &egui::Context) {
        egui::TopBottomPanel::bottom("log")
            .resizable(true)
            .default_height(245.0)
            .show(ctx, |ui| {
                ui.horizontal(|ui| {
                    ui.strong("Log");
                    ui.label("Search:");
                    ui.text_edit_singleline(&mut self.search);
                    ui.checkbox(&mut self.follow, "Follow");
                    if ui.button("Clear").clicked() {
                        self.log.text.clear();
                    }
                });
                if !self.log_error.is_empty() {
                    theme::status(ui, theme::Status::Warn, &self.log_error);
                }
                let query = self.search.to_lowercase();
                let lines: Vec<_> = self
                    .log
                    .text
                    .lines()
                    .filter(|line| query.is_empty() || line.to_lowercase().contains(&query))
                    .collect();
                let row_height = ui.text_style_height(&egui::TextStyle::Monospace);
                egui::ScrollArea::both()
                    .stick_to_bottom(self.follow)
                    .show_rows(ui, row_height, lines.len(), |ui, range| {
                        for line in &lines[range] {
                            ui.monospace(*line);
                        }
                    });
            });
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn draw(
        app: &mut App,
        ctx: &egui::Context,
        events: Vec<egui::Event>,
    ) -> Vec<(String, egui::Pos2)> {
        let output = ctx.run(
            egui::RawInput {
                screen_rect: Some(egui::Rect::from_min_size(
                    egui::Pos2::ZERO,
                    egui::vec2(1280.0, 1000.0),
                )),
                events,
                ..Default::default()
            },
            |ctx| app.ui(ctx),
        );
        fn collect(shape: egui::Shape, texts: &mut Vec<(String, egui::Pos2)>) {
            match shape {
                egui::Shape::Text(t) => texts.push((
                    t.galley.job.text.clone(),
                    t.pos + t.galley.rect.center().to_vec2(),
                )),
                egui::Shape::Vec(shapes) => {
                    for shape in shapes {
                        collect(shape, texts);
                    }
                }
                _ => {}
            }
        }
        let mut texts = vec![];
        for shape in output.shapes {
            collect(shape.shape, &mut texts);
        }
        texts
    }
    fn click(app: &mut App, ctx: &egui::Context, label: &str) {
        let texts = draw(app, ctx, vec![]);
        let pos = texts
            .iter()
            .find(|(text, _)| text == label)
            .unwrap_or_else(|| panic!("Missing control: {label}"))
            .1;
        for pressed in [true, false] {
            draw(
                app,
                ctx,
                vec![
                    egui::Event::PointerMoved(pos),
                    egui::Event::PointerButton {
                        pos,
                        button: egui::PointerButton::Primary,
                        pressed,
                        modifiers: egui::Modifiers::NONE,
                    },
                ],
            );
        }
    }
    #[test]
    fn workspace_navigation_preserves_the_radio_and_gates_specialist_tools() {
        let ctx = egui::Context::default();
        theme::install(&ctx);
        theme::Appearance::Dark.apply(&ctx);
        let mut app = screenshots::scene("console-simple", theme::Appearance::Dark, &ctx);
        draw(&mut app, &ctx, vec![]); // settle the initial panel widths
        let texts = draw(&mut app, &ctx, vec![]);
        assert!(
            !texts
                .iter()
                .any(|(text, _)| text.contains("Inspect & diagnose")
                    || text.contains("MAIN_DIAL")
                    || text.contains("192.0.2.10"))
        );
        click(&mut app, &ctx, "Listen\nSources & speaker audio");
        assert_eq!(app.area, Area::Listen);
        assert!(
            draw(&mut app, &ctx, vec![])
                .iter()
                .any(|(s, _)| s == "Speaker audio…")
        );
        click(&mut app, &ctx, "Mods\nMake a change");
        assert_eq!(app.area, Area::Mods);
        for label in [
            "Try your first mod",
            "Firmware wizard…",
            "Diff / pre-flash…",
            "Push image…",
        ] {
            assert!(draw(&mut app, &ctx, vec![]).iter().any(|(s, _)| s == label));
        }
        click(&mut app, &ctx, "Expert");
        assert!(app.preferences.expert);
        click(&mut app, &ctx, "Debug\nInspect & diagnose");
        assert_eq!(app.area, Area::Debug);
        let texts = draw(&mut app, &ctx, vec![]);
        for label in [
            "CPU / GDB…",
            "Memory…",
            "Capture / stats…",
            "Pi debug…",
            "Show log",
            "Live display",
            "Front panel",
        ] {
            assert!(texts.iter().any(|(s, _)| s == label), "Missing {label}");
        }
        // Switching to Simple closes specialist UI through the original close paths.
        click(&mut app, &ctx, "Simple");
        app.memory.open = true;
        app.cpu.open = true;
        app.debug.open = true;
        app.hide_expert_tools();
        assert!(!app.preferences.expert);
        assert_eq!(app.area, Area::Radio);
        assert!(!app.memory.open && !app.cpu.open && !app.debug.open);
        assert!(app.worker.is_none());
        assert_eq!(app.info.as_ref().unwrap().radio, "ic7300");
    }
    #[test]
    fn disconnect_and_changed_run_clear_the_observed_frequency() {
        let ctx = egui::Context::default();
        let mut app = screenshots::scene("console-simple", theme::Appearance::Dark, &ctx);
        assert!(app.civ.readout.frequency.is_some());
        app.set_info(
            Info::parse("ok tag=next-review radio=ic7300 lcd=480,272,960".into()).unwrap(),
        );
        assert!(app.civ.readout.frequency.is_none());
        app.civ.readout.frequency = Some(14_074_000);
        app.disconnect();
        assert!(app.civ.readout.frequency.is_none());
    }
}
