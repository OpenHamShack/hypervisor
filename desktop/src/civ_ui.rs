use eframe::egui;
use icom_hv_desktop::{
    civ::{self, Framer, Log},
    civ_link::{Event, Link},
    client::Info,
};
use std::{net::IpAddr, path::Path, sync::mpsc::TryRecvError};

pub struct Console {
    link: Option<Link>,
    pub readout: civ::Readout,
    readout_address: Option<u8>,
    framer: Framer,
    pub log: Log,
    connected: bool,
    editor: String,
    search: String,
    follow: bool,
    path: String,
    status: String,
}
impl Default for Console {
    fn default() -> Self {
        Self {
            link: None,
            readout: civ::Readout::default(),
            readout_address: None,
            framer: Framer::default(),
            log: Log::default(),
            connected: false,
            editor: String::new(),
            search: String::new(),
            follow: true,
            path: "civ-log.txt".into(),
            status: "Disconnected; connect on demand".into(),
        }
    }
}
impl Console {
    pub fn disconnect(&mut self) {
        if self.link.take().is_some() {
            self.log.push("NOTE", &[], "CI-V disconnected");
        }
        self.connected = false;
        self.readout = civ::Readout::default();
        self.readout_address = None;
        self.framer.reset();
        self.status = "Disconnected".into();
    }
    pub fn poll(&mut self) {
        loop {
            let Some(link) = &self.link else { break };
            match link.events.try_recv() {
                Ok(Event::Connected) => {
                    self.connected = true;
                    self.status = "Connected to tcp 7300".into();
                }
                Ok(Event::Received(bytes)) => {
                    for packet in self.framer.feed(&bytes) {
                        if let Some(address) = self.readout_address { self.readout.receive(packet.bytes(), address); }
                        self.log.receive(packet);
                    }
                }
                Ok(Event::Sent(bytes)) => self.log.push("TX", &bytes, &civ::decode(&bytes)),
                Ok(Event::Refused(bytes, message)) => {
                    self.log.push("REFUSED", &bytes, &message);
                    self.status = message;
                }
                Ok(Event::Gap(n)) => {
                    self.framer.reset();
                    self.log
                        .push("GAP", &[], &format!("{n} events dropped: UI queue full"));
                }
                Ok(Event::Closed(message)) => {
                    self.disconnect();
                    self.status = message.clone();
                    self.log.push("NOTE", &[], &message);
                    break;
                }
                Err(TryRecvError::Disconnected) => {
                    self.disconnect();
                    self.status = "CI-V worker stopped; tcp 7300 takes one client at a time".into();
                    break;
                }
                Err(TryRecvError::Empty) => break,
            }
        }
    }
    pub fn show(
        &mut self,
        ctx: &egui::Context,
        open: &mut bool,
        ip: Option<IpAddr>,
        info: Option<&Info>,
        busy: bool,
        pin:&str,
    ) {
        let was_open = *open;
        egui::Window::new("CI-V console").open(open).default_size([920.0, 510.0]).show(ctx, |ui| {
            let address = info.and_then(|i| civ::radio_address(&i.radio));
            ui.label("tcp 7300 • One client at a time. Connect only while debugging; release other CI-V clients first.");
            ui.horizontal(|ui| {
                if self.link.is_none() {
                    if ui.add_enabled(ip.is_some() && info.is_some() && !busy, egui::Button::new("Connect CI-V")).clicked() {
                        self.framer.reset(); self.readout_address = address; self.link = Some(Link::start_with_pin(ip.unwrap(), address,pin.to_owned())); self.status = "Connecting…".into();
                    }
                } else if ui.button("Disconnect CI-V").clicked() { self.disconnect(); }
                ui.label(address.map(|a| format!("Radio {a:02X}, controller E0")).unwrap_or_else(|| "Unknown radio: receive-only".into()));
            });
            ui.label(&self.status);
            ui.label("Safe reads and receive controls only. TX/tuner, CW/voice, VOX/break-in and unaudited commands are refused.");
            ui.horizontal(|ui| {
                if ui.add_enabled(address.is_some(), egui::Button::new("Read frequency")).clicked() { self.editor = civ::hex(&civ::frame(address.unwrap(), &[3])); }
                if ui.add_enabled(address.is_some(), egui::Button::new("Read mode")).clicked() { self.editor = civ::hex(&civ::frame(address.unwrap(), &[4])); }
            });
            ui.horizontal(|ui| {
                ui.label("Frame hex:"); ui.add(egui::TextEdit::singleline(&mut self.editor).font(egui::TextStyle::Monospace).desired_width(610.0));
                if ui.add_enabled(self.connected && address.is_some() && !busy, egui::Button::new("Send")).clicked() {
                    match civ::parse_hex(&self.editor) {
                        Err(e) => self.status = e.to_string(),
                        Ok(bytes) => match civ::validate_send(&bytes, address.unwrap()) {
                            Err(e) => { self.status = e.to_string(); self.log.push("REFUSED", &bytes, &self.status); },
                            Ok(()) => if let Some(link) = &self.link {
                                if let Err(e) = link.commands.try_send(bytes) { self.status = format!("CI-V send queue: {e}"); }
                            },
                        },
                    }
                }
            });
            ui.horizontal(|ui| {
                ui.label("Filter:"); ui.text_edit_singleline(&mut self.search); ui.checkbox(&mut self.follow, "Follow");
                if ui.button("Clear displayed history").clicked() { self.log.clear(); }
            });
            ui.horizontal(|ui| {
                ui.label("Log path:"); ui.text_edit_singleline(&mut self.path);
                if ui.button("Save text log").clicked() {
                    self.status = match self.log.save(Path::new(&self.path)) { Ok(()) => format!("Saved {}", self.path), Err(e) => format!("Save log: {e}") };
                }
            });
            ui.label(format!("Refused sends: {} • Radio NG: {} • Evicted entries: {}", self.log.refused, self.log.ng, self.log.evicted));
            let query = self.search.to_lowercase();
            let rows: Vec<_> = self.log.lines.iter().filter(|s| query.is_empty() || s.to_lowercase().contains(&query)).collect();
            egui::ScrollArea::both().stick_to_bottom(self.follow).auto_shrink([false, false])
                .show_rows(ui, ui.text_style_height(&egui::TextStyle::Monospace), rows.len(), |ui, range| {
                    for row in &rows[range] { ui.monospace(*row); }
                });
        });
        if was_open && !*open {
            self.disconnect();
        }
    }
}
