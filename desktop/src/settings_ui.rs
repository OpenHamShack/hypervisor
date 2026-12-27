use eframe::egui;
use icom_hv_desktop::{settings::Snapshot, worker::Command};
#[derive(Default)]
pub struct SettingsUi {
    pub state: Snapshot,
    hostname: String,
    iface: usize,
    address: String,
    gateway: String,
    dns: String,
    pin: String,
    hosts: String,
    ntp: String,
    offset: i32,
    zone: String,
    rf_radio: usize,
    rf_source: String,
    rf_kind: usize,
    audio_volume: u8,
    audio_dragging: bool,
    reset_until: Option<std::time::Instant>,
}
impl SettingsUi {
    pub fn accept(&mut self, state: Snapshot) {
        if !self.audio_dragging {
            self.audio_volume = state.get("volume").parse().unwrap_or(100);
        }
        self.state = state;
    }

    pub fn network(&mut self, ui: &mut egui::Ui) -> Vec<Command> {
        let mut out = vec![];
        ui.separator();
        ui.label(format!("Hostname: {}", self.state.get("hostname")));
        ui.horizontal(|ui| {
            ui.text_edit_singleline(&mut self.hostname);
            if ui.button("Save hostname").clicked() {
                out.push(Command::Host(format!("net hostname {}", self.hostname)));
            }
        });
        ui.label("Hostname is advertised by DHCP after restart.");
        egui::ComboBox::from_id_salt("settings-interface")
            .selected_text(["Built-in", "Wi-Fi", "USB"][self.iface])
            .show_ui(ui, |ui| {
                for (i, n) in ["Built-in", "Wi-Fi", "USB"].iter().enumerate() {
                    ui.selectable_value(&mut self.iface, i, *n);
                }
            });
        let name = ["builtin", "wifi", "usb"][self.iface];
        ui.label(format!(
            "Saved IP: {}",
            self.state.get(&format!("{name}_ip"))
        ));
        ui.horizontal(|ui| {
            ui.label("Address/prefix or mask");
            ui.text_edit_singleline(&mut self.address);
        });
        ui.horizontal(|ui| {
            ui.label("Gateway");
            ui.text_edit_singleline(&mut self.gateway);
        });
        ui.horizontal(|ui| {
            ui.label("DNS");
            ui.text_edit_singleline(&mut self.dns);
        });
        ui.horizontal(|ui| {
            if ui.button("Use DHCP").clicked() {
                out.push(Command::Host(format!("net ip {name} dhcp")));
            }
            if ui.button("Save fixed IP").clicked() {
                out.push(Command::Host(format!(
                    "net ip {name} {} {} {}",
                    self.address, self.gateway, self.dns
                )));
            }
        });
        ui.label("Address changes can disconnect this app; reconnect to the new address. Invalid static values select DHCP.");
        out
    }
    pub fn audio(&mut self, ui: &mut egui::Ui) -> Vec<Command> {
        let mut out = vec![];
        ui.collapsing("Pi audio outputs",|ui|{
            for name in ["hdmi","usb","network"] {let mut on=self.state.get(name)=="1";if ui.checkbox(&mut on,name).changed(){out.push(Command::Host(format!("audio out {name} {}",if on{"on"}else{"off"})));}}
            let response=ui.add(egui::Slider::new(&mut self.audio_volume,0..=100).text("Pi volume"));
            self.audio_dragging=response.dragged();
            if response.drag_stopped()||(response.changed()&&!response.dragged()){out.push(Command::Host(format!("audio volume {}",self.audio_volume)));}
            ui.label("Pi 4 HDMI playback is unavailable in this build; USB and network use the modelled speaker.");
        });
        out
    }
    pub fn show(&mut self, ctx: &egui::Context, open: &mut bool) -> Vec<Command> {
        let mut out = vec![];
        egui::Window::new("Pi settings")
            .open(open)
            .vscroll(true)
            .show(ctx, |ui| {
                ui.strong("Transmit disabled");
                ui.label("Network, Wi-Fi, audio and radio login use their existing panels.");
                if ui.button("Refresh settings").clicked() {
                    out.push(Command::HostGet);
                }
                ui.collapsing("Control-port access", |ui| {
                    ui.label(format!("Current: {}", self.state.get("access")));
                    ui.add(
                        egui::TextEdit::singleline(&mut self.pin)
                            .password(true)
                            .hint_text("New shared token, 4–64 characters"),
                    );
                    if ui.button("Set shared token").clicked() {
                        out.push(Command::Host(format!(
                            "access token {}",
                            std::mem::take(&mut self.pin)
                        )));
                    }
                    ui.text_edit_singleline(&mut self.hosts);
                    if ui
                        .button("Allow these IPv4 hosts (space separated)")
                        .clicked()
                    {
                        out.push(Command::Host(format!("access hosts {}", self.hosts)));
                    }
                    if ui.button("Use open access").clicked() {
                        out.push(Command::Host("access open".into()));
                    }
                });
                ui.collapsing("Display", |ui| {
                    for (key, verb, max) in [
                        ("brightness", "brightness", 100),
                        ("sleep", "sleep", 86400),
                        ("deck_light", "deck-light", 100),
                    ] {
                        let mut n = self.state.get(key).parse::<u32>().unwrap_or(0);
                        if ui
                            .add(
                                egui::DragValue::new(&mut n)
                                    .range(0..=max)
                                    .prefix(format!("{key}: ")),
                            )
                            .changed()
                        {
                            out.push(Command::Host(format!("display {verb} {n}")));
                        }
                    }
                    ui.label("Sleep is in seconds; zero keeps the screen on.");
                    for t in [0, 90, 180, 270] {
                        if ui.button(format!("Deck {t}°")).clicked() {
                            out.push(Command::Host(format!("display deck-turn {t}")));
                        }
                    }
                });
                ui.collapsing("Start-up radio", |ui| {
                    ui.label(format!("Current: {}", self.state.get("startup")));
                    for n in ["picker", "last"].into_iter().chain(icom_hv_desktop::rf::RADIOS) {
                        if ui.button(n).clicked() {
                            out.push(Command::Host(format!("startup {n}")));
                        }
                    }
                    ui.label("Automatic starts wait five seconds; a tap cancels.");
                });
                ui.collapsing("Clock", |ui| {
                    ui.label("Radio clocks stay UTC, including IC-705 GNSS.");
                    ui.label(format!(
                        "Saved: NTP {}, UTC offset {} min {}",
                        self.state.get("ntp"),
                        self.state.get("offset"),
                        self.state.get("zone")
                    ));
                    ui.text_edit_singleline(&mut self.ntp);
                    if ui.button("Save NTP IPv4 (or default)").clicked() {
                        out.push(Command::Host(format!("clock ntp {}", self.ntp)));
                    }
                    ui.add(
                        egui::DragValue::new(&mut self.offset)
                            .range(-720..=840)
                            .prefix("UTC offset minutes: "),
                    );
                    ui.text_edit_singleline(&mut self.zone);
                    if ui.button("Save display time zone").clicked() {
                        out.push(Command::Host(format!(
                            "clock offset {} {}",
                            self.offset, self.zone
                        )));
                    }
                });
                ui.collapsing("RF source", |ui| {
                    egui::ComboBox::from_id_salt("rf-radio")
                        .selected_text(icom_hv_desktop::rf::RADIOS[self.rf_radio])
                        .show_ui(ui, |ui| {
                            for (i, n) in icom_hv_desktop::rf::RADIOS.iter().enumerate()
                            {
                                ui.selectable_value(&mut self.rf_radio, i, *n);
                            }
                        });
                    for (i, n) in ["off", "kiwi", "iq"].iter().enumerate() {
                        ui.radio_value(&mut self.rf_kind, i, *n);
                    }
                    ui.text_edit_singleline(&mut self.rf_source);
                    if ui.button("Save radio default").clicked() {
                        out.push(Command::Host(format!(
                            "rf {} {}{}{}",
                            icom_hv_desktop::rf::RADIOS[self.rf_radio],
                            ["off", "kiwi", "iq"][self.rf_kind],
                            if self.rf_kind == 0 { "" } else { " " },
                            if self.rf_kind == 0 {
                                ""
                            } else {
                                &self.rf_source
                            }
                        )));
                    }
                });
                ui.collapsing("Diagnostics / system", |ui| {
                    if ui
                        .button("Temperature, throttling, card / free space, version")
                        .clicked()
                    {
                        out.push(Command::Host("diagnostics".into()));
                    }
                    if ui.button("Test network (8 gateway pings)").clicked() {
                        out.push(Command::Host("diagnostics test 8".into()));
                    }
                    ui.label("Recent log is in the existing log panel.");
                    if ui.button("Restart Pi").clicked() {
                        out.push(Command::Host("system restart".into()));
                    }
                    if ui.button("Reset saved host settings").clicked() {
                        self.reset_until =
                            Some(std::time::Instant::now() + std::time::Duration::from_secs(4));
                        out.push(Command::Host("system reset".into()));
                    }
                    if self
                        .reset_until
                        .is_some_and(|t| std::time::Instant::now() <= t)
                    {
                        if ui
                            .button("Confirm reset (radio EEPROMs and images are kept)")
                            .clicked()
                        {
                            self.reset_until = None;
                            out.push(Command::Host("system reset confirm".into()));
                        }
                    }
                });
            });
        out
    }
}
