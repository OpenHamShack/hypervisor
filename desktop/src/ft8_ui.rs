use eframe::egui;
use icom_hv_desktop::{
    audio,
    client::Info,
    ft8::{Decoder, Event, Job, Model},
    python::Python,
};
use std::{
    net::IpAddr,
    path::{Path, PathBuf},
    sync::mpsc::SyncSender,
};
#[derive(Default)]
pub struct Ft8Ui {
    model: Model,
    decoder: Option<Decoder>,
    live: bool,
    busy: bool,
    path: String,
    python: Python,
    root: String,
    message: String,
    picker: Option<crate::Picker>,
    source: Option<(IpAddr, String, String, Option<u8>)>,
}
impl Ft8Ui {
    pub fn source(&mut self, ip: Option<IpAddr>, info: Option<&Info>) -> bool {
        let source = ip
            .zip(info)
            .map(|(ip, i)| (ip, i.radio.clone(), i.tag.clone(), i.audio_channels()));
        let stopped = source != self.source && self.live;
        if stopped {
            self.live = false;
            self.decoder = None;
            self.busy = false;
            self.message = "Live FT8 stopped because the radio changed".into();
        }
        self.source = source;
        self.model.live_available = ip.is_some() && info.is_some_and(audio::available);
        stopped
    }
    fn start(&mut self) {
        if !self.root.is_empty() {
            self.python.root = PathBuf::from(&self.root);
        }
        self.decoder = Some(Decoder::new(self.python.clone()));
    }
    pub fn poll(&mut self) {
        if let Some(decoder) = &self.decoder {
            while let Ok(event) = decoder.events.try_recv() {
                match event {
                    Event::Busy => self.busy = true,
                    Event::Rows(rows) => {
                        self.message = format!("{} decodes in the last slot", rows.len());
                        self.model.accept(rows);
                    }
                    Event::Done(result) => {
                        self.busy = false;
                        if let Err(e) = result {
                            self.message = e;
                        }
                    }
                }
            }
        }
    }
    pub fn show(
        &mut self,
        ui: &mut egui::Ui,
        last_recording: Option<&Path>,
    ) -> Option<Option<SyncSender<Job>>> {
        let mut action = None;
        ui.collapsing("FT8 decodes",|ui| {
            ui.horizontal_wrapped(|ui| {
                if ui.add_enabled(self.model.live_available,egui::Button::new(if self.live {"Stop live FT8"} else {"Decode live every 15 s"})).clicked() {
                    self.live=!self.live;
                    if self.live {self.start();action=Some(Some(self.decoder.as_ref().unwrap().jobs.clone()));self.message="Waiting for a complete 15 s UTC slot".into();}
                    else {self.decoder=None;self.busy=false;action=Some(None);}
                }
                if self.busy {ui.spinner();ui.label("Decoding…");}
                if ui.button("Clear decodes").clicked() {self.model.rows.clear();}
            });
            ui.small("Live slots follow this computer's UTC. IHA1 has no sample timestamps; gaps discard partial slots. Slow decodes skip slots.");
            ui.horizontal_wrapped(|ui| {
                ui.add(egui::TextEdit::singleline(&mut self.path).desired_width(340.0).hint_text("Recorded speaker WAV"));
                if ui.button("Browse…").clicked() {let mut picker=crate::Picker::new();picker.title="Choose speaker WAV".into();self.picker=Some(picker);}
                if ui.add_enabled(last_recording.is_some(),egui::Button::new("Last recording")).clicked() {self.path=last_recording.unwrap().display().to_string();}
                if ui.add_enabled(!self.busy && !self.live && !self.path.is_empty(),egui::Button::new("Decode WAV")).clicked() {
                    self.start();match self.decoder.as_ref().unwrap().jobs.try_send(Job::File(PathBuf::from(&self.path))) {Ok(())=>{self.busy=true;self.message="Decoding recording in 15 s slots".into();},Err(e)=>self.message=e.to_string()}
                }
                if ui.add_enabled(self.busy && !self.live,egui::Button::new("Cancel")).clicked() {self.decoder=None;self.busy=false;self.message="Decode cancelled".into();}
            });
            ui.label(&self.message);
            ui.collapsing("FT8 Python tools",|ui| {
                ui.label("Python executable (NumPy optional, faster when installed)");ui.add_enabled(!self.live && !self.busy,egui::TextEdit::singleline(&mut self.python.executable));
                if self.root.is_empty() {self.root=self.python.root.display().to_string();}
                ui.label("Checkout containing tools/ft8");ui.add_enabled(!self.live && !self.busy,egui::TextEdit::singleline(&mut self.root));
            });
            egui::ScrollArea::vertical().id_salt("ft8-decodes").max_height(240.0).show(ui,|ui| {
                egui::Grid::new("ft8-table").striped(true).show(ui,|ui| {
                    for label in ["UTC / file offset","SNR dB","DT s","Hz","Message"] {ui.strong(label);}ui.end_row();
                    for row in self.model.rows.iter().rev() {ui.monospace(&row.time);ui.label(format!("{:.1}",row.snr));ui.label(format!("{:.2}",row.dt));ui.label(format!("{:.1}",row.freq));ui.monospace(&row.message);ui.end_row();}
                });
            });
        });
        if let Some(picker) = &mut self.picker {
            let mut selected = None;
            let response =
                egui::Modal::new(egui::Id::new("ft8-file-picker")).show(ui.ctx(), |ui| {
                    selected = picker.ui(ui);
                });
            if let Some(path) = selected {
                self.path = path.display().to_string();
                self.picker = None;
            } else if response.should_close() {
                self.picker = None;
            }
        }
        action
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn capability_change_stops_live_ft8_even_when_radio_and_tag_stay_the_same() {
        let ip = Some("127.0.0.1".parse().unwrap());
        let mut ui = Ft8Ui::default();
        let info = |channels| Info::parse(format!("ok tag=test radio=ic7610 lcd=1,1,3 audio_channels={channels}")).unwrap();
        assert!(!ui.source(ip, Some(&info(1))));
        assert!(ui.model.live_available);
        ui.live = true;
        assert!(ui.source(ip, Some(&info(0))));
        assert!(!ui.model.live_available);
        assert!(!ui.live);
        assert!(!ui.source(None, None));
    }
}
