use icom_hv_desktop::worker::Command;
use eframe::egui;
use icom_hv_desktop::wifi::{self, Snapshot};

pub struct WifiUi {
    pub snapshot: Option<Snapshot>,
    pub message: String,
    country: String,
    ssid: String,
    selected: Option<Vec<u8>>,
    key: String,
    ap_key: String,
}
impl Default for WifiUi {
    fn default() -> Self {
        Self {
            snapshot: None,
            message: String::new(),
            country: "GB".into(),
            ssid: String::new(),
            selected: None,
            key: String::new(),
            ap_key: String::new(),
        }
    }
}
impl WifiUi {
    pub fn clear_secrets(&mut self) {
        self.key.clear();
        self.ap_key.clear();
    }
    pub fn show(&mut self, ctx: &egui::Context, open: &mut bool, connected: bool) -> Vec<Command> {
        let mut commands = Vec::new();
        egui::Window::new("Wi-Fi").open(open).resizable(true).vscroll(true).show(ctx, |ui| {
            ui.label("Recovery: join IcomHV-xxxx in your computer’s Wi-Fi settings, then connect this app to 192.168.4.1.");
            if let Some(s) = &self.snapshot {
                let st = &s.status;
                ui.label(format!("{} · {} · {} · {}", st.mode, wifi::display(&st.ssid), st.rssi.map_or("RSSI unknown".into(), |r| format!("{r} dBm")), st.address));
            }
            if !self.message.is_empty() { ui.label(&self.message); }
            ui.add_enabled_ui(connected, |ui| {
                if ui.button("Scan networks").clicked() { commands.push(Command::WifiScan); }
                if let Some(s) = &self.snapshot {
                    if s.scanning { ui.spinner(); ui.label("Scanning…"); }
                    for n in &s.networks {
                        let label = format!("{}  {} dBm  ch {}  {}", wifi::display(&n.ssid), n.rssi, n.channel, n.security);
                        if ui.add_enabled(n.security != "unsupported", egui::Button::new(label)).clicked() {
                            self.ssid = wifi::display(&n.ssid);
                            self.selected = Some(n.ssid.clone());
                            self.key.clear();
                        }
                    }
                }
                ui.separator();
                ui.strong("Add or update a network (eight maximum)");
                ui.horizontal(|ui| { ui.label("Country:"); ui.add(egui::TextEdit::singleline(&mut self.country).desired_width(45.0).char_limit(2)); });
                ui.horizontal(|ui| { ui.label("SSID:"); if ui.text_edit_singleline(&mut self.ssid).changed() { self.selected = None; } });
                ui.horizontal(|ui| { ui.label("Passphrase:"); ui.add(egui::TextEdit::singleline(&mut self.key).password(true)); });
                ui.label("Leave the passphrase empty only for an open network.");
                if ui.button("Save network").clicked() {
                    let ssid = self.selected.clone().unwrap_or_else(|| self.ssid.as_bytes().to_vec());
                    let country: Result<[u8;2],_> = self.country.to_uppercase().as_bytes().try_into();
                    match country.map_err(|_| ()).and_then(|c| wifi::body(c,&ssid,self.key.as_bytes()).map(|mut b| { b.fill(0); c }).map_err(|_| ())) {
                        Ok(c) => commands.push(Command::WifiAdd(c,ssid,std::mem::take(&mut self.key))),
                        Err(_) => self.message = "Use two country letters, a 1–32 byte SSID, and an 8–63 character ASCII passphrase (or empty for open).".into(),
                    }
                }
                ui.separator();
                ui.strong("Saved networks");
                if let Some(s) = &self.snapshot {
                    for (i,ssid) in s.saved.iter().enumerate() {
                        ui.horizontal(|ui| { ui.label(wifi::display(ssid)); if i>0&&ui.small_button("Move up").clicked(){commands.push(Command::Host(format!("wifi priority {i} {}",i-1)));} if ui.small_button("Forget").clicked() { commands.push(Command::WifiForget(ssid.clone())); } });
                    }
                }
                ui.collapsing("Change recovery AP key", |ui| {
                    ui.add(egui::TextEdit::singleline(&mut self.ap_key).password(true).hint_text("8–63 ASCII characters"));
                    if ui.button("Save recovery key").clicked() { commands.push(Command::WifiApKey(std::mem::take(&mut self.ap_key))); }
                });
            });
        });
        commands
    }
}
