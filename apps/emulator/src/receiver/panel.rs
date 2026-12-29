//! The Receiver panel: choose what the radio hears, connect, and see in
//! plain words how it is going. A collapsed section under the controls, as
//! Interfaces is; everything it decides is in `super::Settings`, so the
//! logic is tested without a window (`choices`, `entry_label`).

use super::{Kind, Receiver, Settings};
use eframe::egui;
use sdrsrc::geo::{self, Region};
use sdrsrc::kiwi::directory::{self, Directory, Entry, Fetch};
use sdrsrc::State;
use std::path::PathBuf;

#[derive(Default)]
pub struct Panel {
    fetch: Option<Fetch>,
    list: Directory,
    /// "Enter address…" was picked: a text field instead of the list.
    typing: bool,
    /// Why the last Connect did not start, in plain words.
    error: Option<String>,
    data: PathBuf,
}

/// The receivers the pulldown offers, in order: `list` narrowed by the
/// continent and "hide full", nearest first when a locator is given (the
/// list arrives sorted; `sort` again only when the locator changes).
pub fn choices<'a>(list: &'a [Entry], s: &Settings) -> Vec<&'a Entry> {
    let region = Region::ALL.into_iter().find(|r| r.name() == s.region);
    directory::filter(list, region, "", None, s.hide_full)
}

/// One line of the pulldown: name, place, distance when known, and how
/// many of its channels are free.
/// What the S-meter's dBm rests on, for the panel: a meter read off an
/// estimate should not pass for a measurement (sdrsrc::level).
pub fn level_line(l: sdrsrc::level::Level) -> String {
    let trust = if l.from.calibrated() { "S-meter calibrated" } else { "S-meter approximate" };
    format!("{trust}: signal levels {} (full scale {:.0} dBm)", l.from.words(), l.full_scale_dbm)
}

pub fn entry_label(e: &Entry) -> String {
    let mut label = e.name.clone();
    if !e.location.is_empty() && !e.name.contains(&e.location) {
        label.push_str(" - ");
        label.push_str(&e.location);
    }
    if let Some(km) = e.distance_km {
        label.push_str(&format!(" ({km:.0} km)"));
    }
    if e.full() {
        label.push_str(" - full");
    } else {
        label.push_str(&format!(" - {} of {} free", e.free(), e.users_max));
    }
    label
}

impl Panel {
    pub fn new(data: PathBuf) -> Panel {
        Panel { data, ..Panel::default() }
    }

    fn home(s: &Settings) -> Option<geo::LatLon> {
        geo::locator(s.locator.trim())
    }

    fn refresh(&mut self, s: &Settings) {
        let fetch = directory::kiwi_directory(Some(self.data.clone()), Self::home(s));
        self.list = fetch.now();
        self.fetch = Some(fetch);
    }

    /// Connect what `s` describes; remembered for the next start.
    pub fn connect(&mut self, s: &mut Settings, rx: &Receiver) {
        match rx.connect(s) {
            Ok(()) => {
                self.error = None;
                s.connected = true;
            }
            Err(e) => self.error = Some(e),
        }
    }

    /// Draw the section's contents. True when the settings changed (the
    /// caller saves them).
    pub fn ui(&mut self, ui: &mut egui::Ui, s: &mut Settings, rx: &Receiver) -> bool {
        let before = s.clone();
        let connected = rx.connected();
        ui.horizontal(|ui| {
            ui.label("Source:");
            for kind in Kind::ALL {
                ui.add_enabled_ui(!connected, |ui| ui.radio_value(&mut s.kind, kind, kind.label()));
            }
        });
        ui.add_enabled_ui(!connected, |ui| match s.kind {
            Kind::Kiwi => self.kiwi(ui, s),
            Kind::RtlTcp => {
                ui.horizontal(|ui| {
                    ui.label("Address:");
                    ui.add(egui::TextEdit::singleline(&mut s.rtl).hint_text("host:port").desired_width(180.0));
                    let mut auto = s.rtl_gain.is_none();
                    if ui.checkbox(&mut auto, "Automatic gain").changed() {
                        s.rtl_gain = if auto { None } else { Some(30.0) };
                    }
                    if let Some(g) = &mut s.rtl_gain {
                        ui.add(egui::Slider::new(g, 0.0..=50.0).suffix(" dB").text("Gain"));
                    }
                });
                ui.label("A network SDR: rtl_tcp, or any server that speaks its protocol. Reaches 2 m and 70 cm.");
            }
            Kind::Recording => {
                ui.horizontal(|ui| {
                    ui.label("File:");
                    ui.add(
                        egui::TextEdit::singleline(&mut s.recording)
                            .hint_text("an I/Q .wav or SigMF recording, or drop it on the window")
                            .desired_width(340.0),
                    );
                    ui.checkbox(&mut s.looped, "Loop");
                });
                ui.label("Plays at the emulator's speed. Its frequency comes from the file; tune the radio there.");
            }
        });
        ui.horizontal(|ui| {
            if connected {
                if ui.button("Disconnect").clicked() {
                    rx.disconnect();
                    s.connected = false;
                }
            } else if ui.button("Connect").clicked() {
                self.connect(s, rx);
            }
            let seen = rx.seen();
            let line = match (&self.error, &seen.status) {
                (Some(e), _) if !connected => e.clone(),
                (_, Some(st)) => {
                    let mut line = st.message.clone();
                    if st.state == State::Waiting && let Some(d) = st.retry_in {
                        line.push_str(&format!(" - trying again in {} s", d.as_secs().max(1)));
                    }
                    if let Some(note) = &seen.note {
                        line = format!("{line}. {note}");
                    }
                    line
                }
                (_, None) => "Not connected: the radio hears nothing".into(),
            };
            ui.label(line);
            if connected && let Some(level) = seen.status.as_ref().and_then(|st| st.level) {
                ui.label(level_line(level));
            }
        });
        *s != before
    }

    fn kiwi(&mut self, ui: &mut egui::Ui, s: &mut Settings) {
        if self.fetch.is_none() {
            self.refresh(s);
        }
        if let Some(d) = self.fetch.as_mut().and_then(Fetch::poll) {
            self.list = d;
            // Sorted for the locator the fetch started with.
            directory::sort(&mut self.list.entries, Self::home(s));
        }
        ui.horizontal(|ui| {
            ui.label("Locator:");
            let edit = ui.add(egui::TextEdit::singleline(&mut s.locator).hint_text("optional, e.g. IO85").desired_width(80.0));
            if edit.changed() {
                directory::sort(&mut self.list.entries, Self::home(s));
            }
            ui.label("Continent:");
            egui::ComboBox::from_id_salt("kiwi-region")
                .selected_text(if s.region.is_empty() { "Whole world" } else { s.region.as_str() })
                .show_ui(ui, |ui| {
                    ui.selectable_value(&mut s.region, String::new(), "Whole world");
                    for r in Region::ALL {
                        ui.selectable_value(&mut s.region, r.name().to_string(), r.name());
                    }
                });
            ui.checkbox(&mut s.hide_full, "Hide full");
            if ui.button("Refresh").clicked() {
                self.refresh(s);
            }
        });
        ui.horizontal(|ui| {
            ui.label("Receiver:");
            let shown = if !s.kiwi_name.is_empty() {
                s.kiwi_name.clone()
            } else if !s.kiwi.is_empty() {
                s.kiwi.clone()
            } else {
                "Choose one".into()
            };
            let choices = choices(&self.list.entries, s);
            egui::ComboBox::from_id_salt("kiwi-list")
                .selected_text(shown)
                .width(380.0)
                .height(420.0)
                .show_ui(ui, |ui| {
                    for e in &choices {
                        let address = format!("{}:{}", e.host, e.port);
                        let picked = ui.add_enabled(!e.full(), egui::Button::selectable(s.kiwi == address, entry_label(e)));
                        if picked.clicked() {
                            s.kiwi = address;
                            s.kiwi_name = e.name.clone();
                            self.typing = false;
                        }
                    }
                    if ui.selectable_label(self.typing, "Enter address…").clicked() {
                        self.typing = true;
                        s.kiwi_name.clear();
                    }
                });
            if self.typing {
                ui.add(egui::TextEdit::singleline(&mut s.kiwi).hint_text("host:port").desired_width(200.0));
            }
        });
        let count = choices(&self.list.entries, s).len();
        let mut about = format!("{count} public receivers, 0-30 MHz");
        if !self.list.note.is_empty() {
            about = format!("{}. {about}", self.list.note);
        }
        ui.label(about);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn entry(name: &str, location: &str, region: Region, users: u32, distance: Option<f64>) -> Entry {
        Entry {
            name: name.into(),
            location: location.into(),
            position: None,
            grid: String::new(),
            region: Some(region),
            distance_km: distance,
            range_hz: (0, 30_000_000),
            antenna: String::new(),
            users,
            users_max: 4,
            snr: None,
            host: format!("{}.example", name.to_lowercase()),
            port: 8073,
            url: String::new(),
            hardware: String::new(),
        }
    }

    #[test]
    fn the_pulldown_narrows_by_continent_and_fullness() {
        let list = vec![
            entry("Edinburgh", "Scotland", Region::Europe, 1, Some(42.0)),
            entry("Busy", "Wales", Region::Europe, 4, Some(300.0)),
            entry("Perth", "Australia", Region::Oceania, 0, Some(15_000.0)),
        ];
        let mut s = Settings::default();
        assert_eq!(choices(&list, &s).len(), 3, "the whole world by default");
        s.region = "Europe".into();
        assert_eq!(choices(&list, &s).iter().map(|e| e.name.as_str()).collect::<Vec<_>>(), ["Edinburgh", "Busy"]);
        s.hide_full = true;
        assert_eq!(choices(&list, &s).iter().map(|e| e.name.as_str()).collect::<Vec<_>>(), ["Edinburgh"]);
    }

    #[test]
    fn a_line_says_where_how_far_and_how_busy() {
        assert_eq!(entry_label(&entry("Edinburgh", "Scotland", Region::Europe, 1, Some(41.6))), "Edinburgh - Scotland (42 km) - 3 of 4 free");
        assert_eq!(entry_label(&entry("Busy", "Wales", Region::Europe, 4, None)), "Busy - Wales - full");
    }

    #[test]
    fn the_level_line_says_whether_the_meter_is_measured() {
        use sdrsrc::level::{From, Level};
        assert_eq!(
            level_line(Level { full_scale_dbm: -27.4, from: From::Receiver }),
            "S-meter calibrated: signal levels measured by the receiver (full scale -27 dBm)"
        );
        assert_eq!(
            level_line(Level { full_scale_dbm: -61.0, from: From::NoiseFloor }),
            "S-meter approximate: signal levels estimated from the band noise (full scale -61 dBm)"
        );
    }

    /// Connect with nothing chosen says what is missing and remembers
    /// nothing; a good choice is remembered as connected.
    #[test]
    fn connecting_remembers_only_what_worked() {
        let rx = Receiver::default();
        let mut panel = Panel::default();
        let mut s = Settings { kind: Kind::Recording, ..Settings::default() };
        panel.connect(&mut s, &rx);
        assert!(!s.connected && !rx.connected());
        assert!(panel.error.as_deref().unwrap().contains("Choose a recording"));
        s.kind = Kind::RtlTcp;
        s.rtl = "127.0.0.1:1".into();
        panel.connect(&mut s, &rx);
        assert!(s.connected && rx.connected() && panel.error.is_none());
        rx.disconnect();
        assert!(!rx.connected());
    }
}
