use eframe::egui;
use icom_hv_desktop::{
    iq::Recording,
    python::Python,
    rf::{Model, RADIOS, Receiver, Source},
    worker::Command,
};
use std::sync::mpsc::{self, Receiver as Rx};
#[derive(Default)]
pub struct RfUi {
    pub model: Option<Model>,
    pub message: String,
    radio: usize,
    calibration: f64,
    kiwi: String,
    query: String,
    favourites: bool,
    receivers: Vec<Receiver>,
    pending: Option<Rx<Result<(Vec<Receiver>, String), String>>>,
    python: Python,
    root: String,
}
impl RfUi {
    pub fn accept(&mut self, model: Model) {
        if self.model.is_none() {
            self.calibration = model.radios[self.radio].calibration.unwrap_or(-300) as f64 / 10.0;
        }
        self.model = Some(model);
    }
    fn directory(&mut self, refresh: bool, favourite: Option<(String, bool, String)>) {
        if self.pending.is_some() {
            return;
        }
        if !self.root.is_empty() {
            self.python.root = self.root.clone().into();
        }
        let python = self.python.clone();
        let (tx, rx) = mpsc::channel();
        self.pending = Some(rx);
        std::thread::spawn(move || {
            let result = (|| {
                if let Some((source, on, label)) = favourite {
                    python.json("import json,sys; from tools import kiwi_dir as k; print(json.dumps(k.set_favourite(sys.argv[1],sys.argv[2]=='1',sys.argv[3])))", &[&source, if on {"1"} else {"0"}, &label])?;
                }
                let json = python.json("import json,sys; from tools import kiwi_dir as k; print(json.dumps(k.directory(refresh_ok=sys.argv[1]=='1')))", &[if refresh {"1"} else {"0"}])?;
                Ok((Receiver::parse_list(&json)?, json["refresh"].as_str().unwrap_or("").to_owned()))
            })().map_err(|e: std::io::Error| e.to_string());
            let _ = tx.send(result);
        });
    }
    pub fn show(&mut self, ui: &mut egui::Ui, connected: bool, iq: &[Recording]) -> Vec<Command> {
        if let Some(result) = self.pending.as_ref().and_then(|r| r.try_recv().ok()) {
            self.pending = None;
            match result {
                Ok((rows, note)) => {
                    self.receivers = rows;
                    self.message = note;
                }
                Err(e) => self.message = e,
            }
        }
        let mut commands = vec![];
        ui.collapsing("Receive source (RF)", |ui| {
            let before = self.radio;
            ui.horizontal_wrapped(|ui| { for (i, r) in RADIOS.iter().enumerate() {ui.selectable_value(&mut self.radio, i, r.to_uppercase());} });
            if before != self.radio {self.calibration = self.model.as_ref().and_then(|m|m.radios[self.radio].calibration).unwrap_or(-300) as f64 / 10.0;}
            let radio = RADIOS[self.radio];
            if let Some(m) = &self.model {
                ui.label(format!("Saved source: {:?}", m.radios[self.radio].source));
                if m.active == radio {
                    let level = m.level.map_or("unavailable".into(), |v|format!("{:.1} dBm (model)",v as f64/10.0));
                    ui.label(format!("State: {} · Level: {level}",m.state));
                } else {ui.label("State: inactive radio");}
                let offset = m.radios[self.radio].calibration.map_or("unavailable (update Pi software)".into(), |v|format!("{:.1} dB",v as f64/10.0));
                ui.label(format!("Calibration offset: {offset}"));
            }
            ui.add_enabled_ui(connected, |ui| {
                ui.horizontal(|ui| {
                    if ui.button("None").clicked() {commands.push(Command::RfSelect(radio.into(),Source::Off));}
                    ui.add(egui::DragValue::new(&mut self.calibration).speed(0.1).range(-200.0..=100.0).suffix(" dB"));
                    if ui.add_enabled(self.model.as_ref().is_some_and(|m|m.radios[self.radio].calibration.is_some()),egui::Button::new("Set calibration")).clicked() {commands.push(Command::RfCalibrate(radio.into(),(self.calibration*10.0).round() as i32));}
                });
            });
            ui.small("I/Q calibration is a relative model scale, applied at runtime. Kiwi levels come from the external RF bridge.");
            ui.label("KiwiSDR");
            ui.horizontal(|ui| {
                ui.text_edit_singleline(&mut self.kiwi);
                if ui.add_enabled(connected && self.kiwi.starts_with("kiwi:"),egui::Button::new("Use Kiwi")).clicked() {commands.push(Command::RfSelect(radio.into(),Source::Kiwi(self.kiwi.clone())));}
            });
            ui.label("Kiwi reception requires tools/rf_feed.py running for this radio and source.");
            ui.horizontal(|ui| {
                ui.add(egui::TextEdit::singleline(&mut self.query).hint_text("Search name, callsign, place or grid"));
                ui.checkbox(&mut self.favourites, "Favourites");
                if ui.add_enabled(self.pending.is_none(),egui::Button::new("Load cached list")).clicked() {self.directory(false,None);}
                if ui.add_enabled(self.pending.is_none(),egui::Button::new("Refresh directory")).clicked() {self.directory(true,None);}
            });
            let mut fav = None;
            egui::ScrollArea::vertical().id_salt("kiwi-list").max_height(180.0).show(ui, |ui| {
                for r in self.receivers.iter().filter(|r|(!self.favourites || r.favourite) && r.search.contains(&self.query.trim().to_lowercase())) {
                    ui.horizontal(|ui| {
                        if ui.add_enabled(self.pending.is_none(),egui::Button::new(if r.favourite {"★"} else {"☆"})).clicked() {fav = Some((r.source.clone(),!r.favourite,r.label.clone()));}
                        if ui.add_enabled(connected && r.usable && r.covers(radio),egui::Button::new(&r.label)).clicked() {self.kiwi = r.source.clone(); commands.push(Command::RfSelect(radio.into(),Source::Kiwi(r.source.clone())));}
                        ui.label(&r.source);
                    });
                    if !r.usable {ui.small(&r.why);} else if !r.covers(radio) {ui.small("Not on this radio's bands");}
                }
            });
            if let Some(fav) = fav {self.directory(false,Some(fav));}
            if self.pending.is_some() {ui.spinner();}
            ui.label(&self.message);
            ui.collapsing("Python tools", |ui| {
                ui.label("Python executable"); ui.text_edit_singleline(&mut self.python.executable);
                if self.root.is_empty() {self.root = self.python.root.display().to_string();}
                ui.label("Checkout containing tools/kiwi_dir.py"); ui.text_edit_singleline(&mut self.root);
            });
            ui.separator(); ui.label("Receive recordings on the card or USB stick");
            if ui.add_enabled(connected,egui::Button::new("Refresh files")).clicked() {commands.push(Command::IqList);}
            for r in iq.iter().filter(|r|r.covers(radio)) {
                ui.horizontal(|ui| {
                    if ui.add_enabled(connected && r.ready && matches!(radio,"ic7300"|"ic9700"),egui::Button::new("Use I/Q file")).clicked() {commands.push(Command::RfSelect(radio.into(),Source::Iq(r.path.clone())));}
                    ui.label(format!("{} · {} Hz · {} samples/s",r.path,r.centre,r.rate));
                });
                if !r.reason.is_empty() {ui.small(&r.reason);}
            }
            if matches!(radio,"ic705"|"ic7610") {ui.label("This radio's I/Q audio sink is not available yet.");}
        });
        commands
    }
}
