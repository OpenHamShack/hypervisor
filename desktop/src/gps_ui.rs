use eframe::egui;
use icom_hv_desktop::{client::Info, gps::Model};
#[derive(Default)]
pub struct GpsUi {
    pub model: Option<Model>,
    pub message: String,
}
impl GpsUi {
    pub fn info(&mut self, info: &Info) {
        if let Some(model) = Model::from_info(info) {
            self.model = Some(model);
        }
    }
    pub fn show(&self, ui: &mut egui::Ui) {
        ui.collapsing("GPS", |ui| {
            if let Some(m) = &self.model {
                egui::Grid::new("gps-status").show(ui, |ui| {
                    for (label, value) in [
                        ("Fix", m.fix.clone()),
                        (
                            "Satellites",
                            m.satellites.map_or("—".into(), |n| n.to_string()),
                        ),
                        ("Grid", m.grid.clone()),
                        ("UTC source", m.utc_source.to_uppercase()),
                        ("IC-9700 DATA feed", m.data_feed.clone()),
                    ] {
                        ui.label(label);
                        ui.monospace(value);
                        ui.end_row();
                    }
                });
                ui.small("DATA feed requires GPS/Weather in the IC-9700 DATA Function menu.");
            } else {
                ui.label("GPS status unavailable");
            }
            if !self.message.is_empty() {
                ui.small(&self.message);
            }
        });
    }
}
