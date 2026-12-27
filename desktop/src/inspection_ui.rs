use eframe::egui;
use icom_hv_desktop::inspection::{Inspection, Tools};
use std::{
    path::PathBuf,
    sync::mpsc::{self, Receiver},
};

pub struct InspectionUi {
    baseline: String,
    candidate: String,
    radio: String,
    eeprom: bool,
    picker: Option<(super::Picker, bool)>,
    pending: Option<Receiver<Inspection>>,
    result: Option<Inspection>,
}

impl Default for InspectionUi {
    fn default() -> Self {
        Self {
            baseline: String::new(),
            candidate: String::new(),
            radio: "ic7300".into(),
            eeprom: false,
            picker: None,
            pending: None,
            result: None,
        }
    }
}

impl InspectionUi {
    pub fn show(&mut self, ctx: &egui::Context, open: &mut bool) {
        if let Some(rx) = &self.pending {
            match rx.try_recv() {
                Ok(result) => {
                    self.result = Some(result);
                    self.pending = None;
                }
                Err(mpsc::TryRecvError::Disconnected) => {
                    self.result = Some(Inspection {
                        diff: String::new(),
                        checks: "Inspection worker stopped; results unavailable".into(),
                        passed: false,
                    });
                    self.pending = None;
                }
                Err(mpsc::TryRecvError::Empty) => {}
            }
        }
        egui::Window::new("Firmware diff and pre-flash checks")
            .open(open).default_width(900.0).default_height(650.0).vscroll(true)
            .show(ctx, |ui| {
                ui.label("Choose a trusted stock baseline A and candidate B. Files stay on this computer.");
                let mut changed = false;
                let mut pick = None;
                ui.add_enabled_ui(self.pending.is_none(), |ui| {
                    ui.horizontal(|ui| {
                        ui.label("Radio:");
                        egui::ComboBox::from_id_salt("inspection_radio").selected_text(&self.radio)
                            .show_ui(ui, |ui| {
                                for name in icom_hv_desktop::rf::RADIOS {
                                    changed |= ui.selectable_value(&mut self.radio, name.into(), name).changed();
                                }
                            });
                        changed |= ui.checkbox(&mut self.eeprom, "EEPROM comparison").changed();
                    });
                    for (is_baseline, label, path) in [(true, "A · trusted baseline", &mut self.baseline), (false, "B · candidate", &mut self.candidate)] {
                        ui.horizontal(|ui| {
                            ui.label(label);
                            changed |= ui.add(egui::TextEdit::singleline(path).desired_width(520.0)).changed();
                            if ui.button("Browse…").clicked() { pick = Some(is_baseline); }
                        });
                    }
                    if changed { self.result = None; }
                    if let Some(is_baseline) = pick {
                        let mut picker = super::Picker::new();
                        picker.title = if is_baseline { "Choose trusted baseline" } else { "Choose candidate image" }.into();
                        self.picker = Some((picker, is_baseline));
                    }
                    if ui.add_enabled(!self.baseline.is_empty() && !self.candidate.is_empty(), egui::Button::new("Compare and check")).clicked() {
                        let (a, b, radio, eeprom) = (PathBuf::from(&self.baseline), PathBuf::from(&self.candidate), self.radio.clone(), self.eeprom);
                        let (tx, rx) = mpsc::channel();
                        self.pending = Some(rx);
                        self.result = None;
                        std::thread::spawn(move || { let _ = tx.send(Tools::default().inspect(&a, &b, &radio, eeprom)); });
                    }
                });
                if self.pending.is_some() { ui.spinner(); ui.label("Checking local files…"); }
                if let Some(result) = &self.result {
                    ui.separator();
                    ui.colored_label(icom_hv_desktop::theme::color(ui.visuals().dark_mode, if result.passed { icom_hv_desktop::theme::Status::Ok } else { icom_hv_desktop::theme::Status::Warn }),
                        if result.passed { "Static checks passed. Hardware execution remains unverified." } else { "UNSAFE / UNVERIFIED — no flash safety approval" });
                    ui.strong("Changed ranges (end offsets exclusive)");
                    ui.monospace(&result.diff);
                    ui.separator();
                    ui.strong("Pre-flash checks for B against A");
                    ui.monospace(&result.checks);
                }
            });
        if let Some((picker, is_baseline)) = &mut self.picker {
            let mut selected = None;
            let response = egui::Modal::new(egui::Id::new("inspection_picker")).show(ctx, |ui| {
                selected = picker.ui(ui);
            });
            if let Some(path) = selected {
                let value = path.display().to_string();
                if *is_baseline {
                    self.baseline = value;
                } else {
                    self.candidate = value;
                }
                self.result = None;
                self.picker = None;
            } else if response.should_close() {
                self.picker = None;
            }
        }
    }
}
