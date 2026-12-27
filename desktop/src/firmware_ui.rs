use eframe::egui;
use fwmod::codec::BuildMode;
use fwmod::{Code, Result, err, json};
use icom_hv_desktop::wizard::{Engine, Phase, Wizard};
use std::{
    path::PathBuf,
    sync::mpsc::{self, Receiver},
};
pub struct FirmwareUi {
    wizard: Option<Wizard>,
    pending: Option<Receiver<(Wizard, String)>>,
    stock: String,
    output: String,
    logo: String,
    media: String,
    template: String,
    custom: String,
    tables: String,
    status: String,
    picker: Option<(super::Picker, Pick)>,
}
#[derive(Clone, Copy)]
enum Pick {
    Stock,
    Logo,
    Template,
    Recipe,
}
impl Default for FirmwareUi {
    fn default() -> Self {
        Self {
            wizard: Some(Wizard::new(Box::new(Engine::starter()))),
            pending: None,
            stock: String::new(),
            output: String::new(),
            logo: String::new(),
            media: String::new(),
            template: String::new(),
            custom: String::new(),
            tables: String::new(),
            status: String::new(),
            picker: None,
        }
    }
}
impl FirmwareUi {
    fn run(&mut self, f: impl FnOnce(&mut Wizard) -> Result<String> + Send + 'static) {
        if let Some(mut w) = self.wizard.take() {
            let (tx, rx) = mpsc::channel();
            self.pending = Some(rx);
            self.status = "Working locally…".into();
            std::thread::spawn(move || {
                let result = f(&mut w).unwrap_or_else(|e| e.to_string());
                let _ = tx.send((w, result));
            });
        }
    }
    fn browse(&mut self, pick: Pick, title: &str) {
        let mut picker = super::Picker::new();
        picker.title = title.into();
        self.picker = Some((picker, pick));
    }
    pub fn show(&mut self, ctx: &egui::Context, open: &mut bool) {
        if let Some(rx) = &self.pending {
            match rx.try_recv() {
                Ok((w, status)) => {
                    self.wizard = Some(w);
                    self.status = status;
                    self.pending = None;
                }
                Err(mpsc::TryRecvError::Disconnected) => {
                    self.status =
                        "Firmware worker stopped; reopen the application to start again".into();
                    self.pending = None;
                }
                Err(mpsc::TryRecvError::Empty) => {}
            }
        }
        egui::Window::new("Firmware customisation").open(open).default_width(800.0).default_height(710.0).vscroll(true).show(ctx,|ui|{
            ui.heading("1. Open your stock update file");
            ui.label("All firmware and outputs stay on this computer.");
            let busy=self.pending.is_some();
            ui.add_enabled_ui(!busy,|ui|{
                ui.horizontal(|ui|{ui.add(egui::TextEdit::singleline(&mut self.stock).desired_width(540.0).hint_text("Full path to stock .dat"));if ui.button("Browse…").clicked(){self.browse(Pick::Stock,"Choose a stock .dat")}});
                if ui.button("Open stock .dat").clicked(){let path=PathBuf::from(&self.stock);self.custom.clear();self.logo.clear();if let(Some(stem),Some(parent))=(path.file_stem(),path.parent()){self.output=parent.join(format!("{}-custom.dat",stem.to_string_lossy())).display().to_string()}self.run(move|w|{w.open(&path)?;Ok("Stock identity, seal and free regions checked".into())})}
                ui.separator();
                ui.label("No radio tables are bundled with this build. Load a folder of your own tables (and recipes) for the radios you have firmware for — or try the built-in demo radio, which needs no firmware.");
                ui.horizontal(|ui|{ui.add(egui::TextEdit::singleline(&mut self.tables).desired_width(500.0).hint_text("Folder containing radios/*.json (and optionally recipes/)"));});
                if ui.button("Load tables folder").clicked(){let dir=PathBuf::from(&self.tables);let mut engine=Engine::starter();match engine.load_tables(&dir){Ok(())=>{self.wizard=Some(Wizard::new(Box::new(engine)));self.status="Tables loaded. Open your stock .dat above.".into();}Err(e)=>self.status=e.to_string()}}
                if ui.button("Try the demo radio (no firmware needed)").clicked(){let stock=std::env::temp_dir().join("fwmod-demo-stock.bin");let recipe=std::env::temp_dir().join("fwmod-demo-rename.json");let bytes=Engine::demo_stock();let rjson=Engine::demo_recipe();self.stock=stock.display().to_string();self.custom=recipe.display().to_string();if let(Some(stem),Some(parent))=(stock.file_stem(),stock.parent()){self.output=parent.join(format!("{}-custom.bin",stem.to_string_lossy())).display().to_string()}self.run(move|w|{std::fs::write(&stock,&bytes).map_err(|e|err(Code::E_OUTPUT_PATH,e.to_string()))?;std::fs::write(&recipe,rjson.as_bytes()).map_err(|e|err(Code::E_OUTPUT_PATH,e.to_string()))?;w.open(&stock)?;Ok("Opened the synthetic DEMO-RX. The demo recipe is filled in under 'Additional recipe JSON'; click Review to apply it.".into())})}
            });
            if let Some(s)=self.wizard.as_ref().and_then(|w|w.summary.as_ref()){ui.strong(format!("Detected {} · firmware {}",s.model,s.version));}
            if let Some(s)=self.wizard.as_ref().and_then(|w|w.summary.as_ref()){
                egui::CollapsingHeader::new("Features for this stock file").default_open(true).show(ui,|ui|{
                    if let Some(features)=s.capabilities.as_object(){for(name,status)in features{
                        if status["status"].as_str()==Some("available"){ui.label(format!("{name}: available"));}
                        else{ui.add_enabled(false,egui::Label::new(format!("{name}: unavailable — {} [{}]",status["reason"].as_str().unwrap_or("unavailable"),status["code"].as_str().unwrap_or("E_NO_TABLE"))));}
                    }}
                });
            }
            if busy{ui.spinner();ui.label(&self.status);return}
            let mut review=false;let mut save=false;let mut stock=false;let mut sd=false;let mut usb=false;let mut try_pi=false;
            let mut browse=None;
            if let Some(w)=&mut self.wizard{if let Some(summary)=w.summary.clone(){
                ui.separator();ui.heading("2. Choose build");
                let mut c=w.choices().clone();let mut changed=false;
                ui.add_enabled_ui(w.phase==Phase::Choices,|ui|{
                    match summary.build_mode {
                        BuildMode::StockRepack => {
                            changed|=ui.checkbox(&mut c.stock_repack,"Stock repack — available").changed();
                            ui.label("Recompress and reseal the unchanged main CPU image, then verify it against stock. This checks the codec; it does not customise the firmware.");
                        }
                        BuildMode::Disabled(reason) => { ui.label(reason); }
                        BuildMode::Recipes => {
                    ui.label("Region and coverage (off unless chosen)");
                    egui::ComboBox::from_id_salt("region_recipe").selected_text(c.region.as_deref().unwrap_or("Keep stock region")).show_ui(ui,|ui|{
                        changed|=ui.selectable_value(&mut c.region,None,"Keep stock region").changed();
                        for r in summary.options.iter().filter(|r|r.group=="region"){ui.add_enabled_ui(r.available,|ui|{changed|=ui.selectable_value(&mut c.region,Some(r.id.clone()),&r.title).on_disabled_hover_text(&r.reason).changed();});}
                    });
                    if let Some(r)=summary.options.iter().find(|r|r.id=="gc-tx"){changed|=ui.add_enabled(r.available,egui::Checkbox::new(&mut c.gc_tx,&r.title)).on_disabled_hover_text(&r.reason).changed();}
                    for r in summary.options.iter().filter(|r|c.region.as_deref()==Some(&r.id)||(c.gc_tx&&r.id=="gc-tx")){ui.label(&r.summary);for warning in &r.warnings{ui.label(warning);}}
                    ui.separator();
                    let mut logo_on=c.logo.is_some();ui.add_enabled_ui(summary.logo.is_ok(),|ui|{changed|=ui.checkbox(&mut logo_on,"Replace boot logo (PNG or JPEG)").changed();});
                    if let Err(reason)=&summary.logo{ui.add_enabled(false,egui::Label::new(reason));}
                    if logo_on{ui.horizontal(|ui|{changed|=ui.add(egui::TextEdit::singleline(&mut self.logo).desired_width(500.0)).changed();if ui.button("Browse logo…").clicked(){browse=Some(Pick::Logo)}});changed|=ui.checkbox(&mut c.invert,"Invert dark artwork").changed();changed|=ui.checkbox(&mut c.keep_ring,"Keep red ring").changed();c.logo=Some(PathBuf::from(&self.logo));}else{c.logo=None}
                    ui.separator();ui.label("Menu labels");
                    if let Err(reason)=&summary.labels{ui.add_enabled(false,egui::Label::new(reason));}
                    ui.add_enabled_ui(summary.labels.is_ok(),|ui|{
                        let mut remove=None;for(i,(from,to))in c.labels.iter_mut().enumerate(){ui.horizontal(|ui|{changed|=ui.add(egui::TextEdit::singleline(from).hint_text("Stock English label").desired_width(230.0)).changed();ui.label("→");changed|=ui.add(egui::TextEdit::singleline(to).hint_text("New label").desired_width(230.0)).changed();if ui.small_button("Remove").clicked(){remove=Some(i)}});}
                        if let Some(i)=remove{c.labels.remove(i);changed=true}if ui.button("Add label").clicked(){c.labels.push((String::new(),String::new()));changed=true}
                        if !c.labels.is_empty(){ui.label("Labels must not misdescribe an item's function. Changing a label does not change the radio's behaviour.");changed|=ui.checkbox(&mut c.allow_tx_labels,"Allow transmit/safety label edits; I will keep their meaning accurate").changed();}
                    });
                    ui.separator();ui.label("Apps in the menus");
                    egui::ComboBox::from_id_salt("loader_recipe").selected_text(c.loader.as_ref().and_then(|key|summary.options.iter().find(|r|&r.key==key)).map(|r|r.title.as_str()).unwrap_or("Keep stock menus")).show_ui(ui,|ui|{
                        changed|=ui.selectable_value(&mut c.loader,None,"Keep stock menus").changed();for r in summary.options.iter().filter(|r|r.group=="loader"){ui.add_enabled_ui(r.available,|ui|{changed|=ui.selectable_value(&mut c.loader,Some(r.key.clone()),&r.title).on_disabled_hover_text(&r.reason).changed();});}
                    });
                    for r in summary.options.iter().filter(|r|c.loader.as_deref()==Some(&r.key)){for warning in &r.warnings{ui.label(warning);}}

                    ui.collapsing("Additional recipe JSON",|ui|{ui.horizontal(|ui|{changed|=ui.add(egui::TextEdit::singleline(&mut self.custom).desired_width(500.0).hint_text("Optional recipe path")).changed();if ui.button("Browse recipe…").clicked(){browse=Some(Pick::Recipe)}});ui.label("Its warnings and changes appear in the review. Restricted and region recipes also require the coverage confirmation.");});
                    let new_custom=if self.custom.trim().is_empty(){Vec::new()}else{vec![PathBuf::from(&self.custom)]};if c.custom_recipes!=new_custom{c.custom_recipes=new_custom;changed=true}
                        }
                    }
                });
                if changed{w.edit(c)}
                if w.phase==Phase::Choices{
                    if summary.build_mode==BuildMode::Recipes{let mut confirm=w.confirmed();if ui.checkbox(&mut confirm,"I confirm the selected region/TX changes. They change where the radio may transmit; transmitting outside my licence is illegal and is my responsibility.").changed(){w.confirm(confirm)}}
                    if !matches!(summary.build_mode,BuildMode::Disabled(_)) {
                        let enabled = summary.build_mode!=BuildMode::StockRepack || w.choices().stock_repack;
                        review=ui.add_enabled(enabled,egui::Button::new("Review budget, manifest and diff →")).clicked();
                    }
                }else if ui.button("← Change choices (discard review)").clicked(){let c=w.choices().clone();w.edit(c)}
                if let Some(a)=&w.artifact{
                    ui.separator();ui.heading("3. Review and build");
                    let budget=&a.manifest["budget"];
                    if let Some(items)=budget.as_object(){for(name,item)in items{if let(Some(used),Some(capacity),Some(free))=(item["used"].as_u64(),item["capacity"].as_u64(),item["free"].as_u64()){
                        ui.label(format!("{}: {used} / {capacity} bytes; {free} free",name.replace('_'," ")));
                    }else if let(Some(end),Some(limit))=(item["end"].as_str(),item["limit"].as_str()){ui.label(format!("{} ends at {end} (limit {limit})",name.replace('_'," ")));}}}
                    if let Some(regions)=budget["regions"].as_object(){for(id,r)in regions{ui.label(format!("{id}: {} / {} bytes",r["used"].as_u64().unwrap_or(0),r["size"].as_u64().unwrap_or(0)));}}
                    for r in a.manifest["recipes"].as_array().into_iter().flatten(){ui.strong(r["title"].as_str().unwrap_or("Recipe"));for warning in r["warnings"].as_array().into_iter().flatten().filter_map(json::Value::as_str){ui.label(warning);}}
                    ui.collapsing("Manifest (deterministic JSON)",|ui|{let mut s=json::pretty(&a.manifest);ui.add(egui::TextEdit::multiline(&mut s).font(egui::TextStyle::Monospace).desired_width(f32::INFINITY).desired_rows(14).interactive(false));});
                    ui.collapsing("Diff against your stock file",|ui|{let mut s=a.diff.clone();ui.add(egui::TextEdit::multiline(&mut s).font(egui::TextStyle::Monospace).desired_width(f32::INFINITY).desired_rows(14).interactive(false));});
                    ui.label("Output .dat path (a new file; manifest .json and .diff are saved beside it)");ui.text_edit_singleline(&mut self.output);
                    save=ui.add_enabled(w.phase==Phase::Review,egui::Button::new("Build and save .dat + manifest")).clicked();
                }
                ui.collapsing("Revert to stock",|ui|{ui.label("Returns your verified stock file byte for byte, without recompressing or resealing. Enter a new .dat destination:");ui.text_edit_singleline(&mut self.output);stock=ui.button("Save stock .dat").clicked();});
                if w.phase==Phase::Complete && summary.media_available{
                    ui.separator();ui.heading("4. Try or put on media");ui.label(w.saved.as_ref().unwrap().display().to_string());
                    try_pi=ui.button("Try it on the Pi — show fw_try command").clicked();
                    ui.label("Mounted SD card or USB stick root directory:");ui.text_edit_singleline(&mut self.media);
                    sd=ui.button("Save for the radio's SD card").clicked();
                    ui.label("For USB, supply a Pi radio .img template built for this model. Its hypervisor and EEPROM are retained; its firmware payload is replaced with this build.");
                    ui.horizontal(|ui|{ui.add(egui::TextEdit::singleline(&mut self.template).desired_width(520.0).hint_text("Local Pi image .img"));if ui.button("Browse template…").clicked(){browse=Some(Pick::Template)}});
                    usb=ui.button("Save for the Pi's USB stick (ICOMHV/)").clicked();
                }
            }}
            if let Some(pick)=browse{self.browse(pick,match pick{Pick::Logo=>"Choose a logo image",Pick::Template=>"Choose a Pi radio image",Pick::Recipe=>"Choose a recipe JSON",Pick::Stock=>"Choose stock firmware"})}
            if review{self.run(|w|{w.review()?;Ok("Review ready. All seals and decompressed bytes were read back in memory. Check warnings, budget and diff before saving.".into())})}
            if save{let p=PathBuf::from(&self.output);self.run(move|w|{w.save(&p)?;Ok(format!("Saved {} with manifest and diff",p.display()))})}
            if stock{let p=PathBuf::from(&self.output);self.run(move|w|{w.save_stock(&p)?;Ok(format!("Saved untouched stock to {}",p.display()))})}
            if sd{let p=PathBuf::from(&self.media);self.run(move|w|Ok(format!("Saved {}; safely eject the card",w.save_sd(&p)?.display())))}
            if usb{let p=PathBuf::from(&self.media);let t=PathBuf::from(&self.template);self.run(move|w|Ok(format!("Saved {} and .img.crc; safely eject the stick, then Firmware > Install images on the Pi",w.save_usb(&p,&t)?.display())))}
            if try_pi{if let Some(w)=&self.wizard{self.status=w.try_command().unwrap_or_else(|e|e.to_string());}}
            ui.separator();ui.label(&self.status);if self.status.starts_with("tools/fw_try "){ui.label("Run in a local icom-hv checkout with the Pi setup configured. It decodes and RAM-boots through the control port. This button only shows the command.");if ui.button("Copy command").clicked(){ui.ctx().copy_text(self.status.clone());}}
        });
        if let Some((picker, pick)) = &mut self.picker {
            let mut selected = None;
            let response = egui::Modal::new(egui::Id::new("firmware_picker"))
                .show(ctx, |ui| selected = picker.ui(ui));
            if let Some(p) = selected {
                let pick = *pick;
                let path = p.display().to_string();
                match pick {
                    Pick::Stock => self.stock = path,
                    Pick::Logo => {
                        self.logo = path.clone();
                        if let Some(w) = &mut self.wizard {
                            let mut c = w.choices().clone();
                            c.logo = Some(p);
                            w.edit(c)
                        }
                    }
                    Pick::Template => self.template = path,
                    Pick::Recipe => {
                        self.custom = path;
                        if let Some(w) = &mut self.wizard {
                            let mut c = w.choices().clone();
                            c.custom_recipes = vec![p];
                            w.edit(c)
                        }
                    }
                }
                self.picker = None;
            } else if response.should_close() {
                self.picker = None;
            }
        }
    }
}
