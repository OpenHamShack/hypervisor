use eframe::egui;
use icom_hv_desktop::{
    client::{Client, Info},
    debug::{self, Access, Action, Change, Request, Session, TraceMode, View, Watch},
    firmware_files, memory,
};
use std::{
    fs::OpenOptions,
    io::{self, Write},
    net::IpAddr,
    path::PathBuf,
    sync::mpsc::{self, Receiver},
};

const TABS: [&str; 8] = [
    "Guests",
    "Crash reports",
    "Tasks (RTOS)",
    "Events / dialogs",
    "Trace",
    "Perf",
    "Memdiff",
    "Watchpoints",
];
#[derive(Clone, Debug, PartialEq, Eq)]
struct Binding {
    address: IpAddr,
    tag: String,
    radio: String,
    pin: String,
}
#[derive(Clone)]
struct Snapshot {
    guest: u8,
    offset: u32,
    bytes: Vec<u8>,
}
struct Capture {
    bytes: Vec<u8>,
    text: String,
    source: String,
}
enum Task {
    Remote(Request),
    Baseline(u8, u32, u32),
    Compare(Snapshot),
    Decode(PathBuf),
    Save(PathBuf, Vec<u8>),
}
enum Output {
    Bytes(Vec<u8>),
    Capture(Capture),
    Baseline(Snapshot),
    Diff(Vec<Change>),
    Saved,
}
struct Pending {
    task: Task,
    tab: usize,
    rx: Receiver<Result<Output, String>>,
}
pub struct DebugUi {
    pub open: bool,
    binding: Option<Binding>,
    session: Option<Session>,
    pending: Option<Pending>,
    tab: usize,
    text: [String; 8],
    status: String,
    dumps: Vec<String>,
    selected_dump: Option<String>,
    dump: Option<Capture>,
    trace: Option<Capture>,
    guest: u8,
    trace_mode: TraceMode,
    trace_address: String,
    trace_length: String,
    seconds: u32,
    offset: String,
    length: String,
    baseline: Option<Snapshot>,
    changes: Vec<Change>,
    watch_address: String,
    watch_length: String,
    access: Access,
    action: Action,
    watches: Vec<Watch>,
    path: String,
}
impl Default for DebugUi {
    fn default() -> Self {
        Self {
            open: false,
            binding: None,
            session: None,
            pending: None,
            tab: 0,
            text: std::array::from_fn(|_| String::new()),
            status: String::new(),
            dumps: vec![],
            selected_dump: None,
            dump: None,
            trace: None,
            guest: 0,
            trace_mode: TraceMode::Events,
            trace_address: "0x0".into(),
            trace_length: "256".into(),
            seconds: 10,
            offset: "0x0".into(),
            length: "256".into(),
            baseline: None,
            changes: vec![],
            watch_address: "0x0".into(),
            watch_length: "1".into(),
            access: Access::Write,
            action: Action::Dump,
            watches: vec![],
            path: String::new(),
        }
    }
}
fn number(text: &str) -> io::Result<u32> {
    memory::number(text)?
        .try_into()
        .map_err(|_| io::Error::other("value exceeds 32 bits"))
}
fn save(path: PathBuf, bytes: &[u8]) -> io::Result<()> {
    let path = firmware_files::guard(&path).map_err(|e| io::Error::other(e.to_string()))?;
    let mut file = OpenOptions::new()
        .write(true)
        .create_new(true)
        .open(&path)?;
    let result = file.write_all(bytes).and_then(|()| file.sync_all());
    drop(file);
    if result.is_err() {
        let _ = std::fs::remove_file(path);
    }
    result
}
fn execute(task: &Task, session: Option<&Session>) -> io::Result<Output> {
    let request = |r: Request| {
        session
            .ok_or_else(|| io::Error::other("Connect to the selected board first"))?
            .run(&r)
    };
    Ok(match task {
        Task::Remote(r) => {
            let bytes = request(r.clone())?;
            if matches!(r, Request::Dump(_) | Request::TraceRead) {
                let text = debug::decode(&bytes)?;
                Output::Capture(Capture {
                    bytes,
                    text,
                    source: r.command()?,
                })
            } else {
                Output::Bytes(bytes)
            }
        }
        Task::Baseline(guest, offset, length) => Output::Baseline(Snapshot {
            guest: *guest,
            offset: *offset,
            bytes: request(Request::Ram {
                guest: *guest,
                offset: *offset,
                length: *length,
            })?,
        }),
        Task::Compare(before) => {
            let after = request(Request::Ram {
                guest: before.guest,
                offset: before.offset,
                length: before.bytes.len() as u32,
            })?;
            Output::Diff(debug::memdiff(before.offset, &before.bytes, &after)?)
        }
        Task::Decode(path) => {
            let bytes = firmware_files::read_limited(path, debug::MAX_REPLY)
                .map_err(|e| io::Error::other(e.to_string()))?;
            let text = debug::decode(&bytes)?;
            Output::Capture(Capture {
                bytes,
                text,
                source: path.display().to_string(),
            })
        }
        Task::Save(path, bytes) => {
            save(path.clone(), bytes)?;
            Output::Saved
        }
    })
}
impl DebugUi {
    pub fn reset(&mut self) {
        if let Some(s) = self.session.take() {
            s.client.cancel();
        }
        let open = self.open;
        *self = Self::default();
        self.open = open;
    }
    fn bind(&mut self, binding: Option<Binding>, info: Option<&Info>) {
        if binding != self.binding {
            self.reset();
            if let (Some(b), Some(info)) = (&binding, info) {
                self.session = Some(Session::new(
                    Client::new(b.address).with_pin(b.pin.clone()),
                    info,
                ));
            }
            self.binding = binding;
        }
    }
    fn start(&mut self, task: Task, ctx: &egui::Context) {
        if self.pending.is_some() {
            return;
        }
        if let Task::Remote(r) = &task {
            if let Err(e) = r.command() {
                self.status = e.to_string();
                return;
            }
        }
        let (tx, rx) = mpsc::channel();
        // Only one job per window; sockets and disk I/O never run on the UI thread.
        let session = self.session.clone();
        let ctx = ctx.clone();
        let tab = self.tab;
        // The task stays in the UI for acknowledgement; the worker gets its own copy.
        let work = match &task {
            Task::Remote(r) => Task::Remote(r.clone()),
            Task::Baseline(g, o, n) => Task::Baseline(*g, *o, *n),
            Task::Compare(s) => Task::Compare(s.clone()),
            Task::Decode(p) => Task::Decode(p.clone()),
            Task::Save(p, b) => Task::Save(p.clone(), b.clone()),
        };
        self.pending = Some(Pending { task, tab, rx });
        self.status = "Working…".into();
        std::thread::spawn(move || {
            let _ = tx.send(execute(&work, session.as_ref()).map_err(|e| e.to_string()));
            ctx.request_repaint();
        });
    }
    fn poll(&mut self) {
        let result = self.pending.as_ref().and_then(|p| match p.rx.try_recv() {
            Ok(result) => Some(result),
            Err(mpsc::TryRecvError::Disconnected) => Some(Err("Debug worker stopped".into())),
            Err(mpsc::TryRecvError::Empty) => None,
        });
        if let Some(result) = result {
            let p = self.pending.take().unwrap();
            self.accept(p.task, p.tab, result);
        }
    }
    fn accept(&mut self, task: Task, tab: usize, result: Result<Output, String>) {
        match result {
            Err(e) => {
                self.status =
                    format!("Request failed: {e}. Previous results, if shown, are unchanged.");
                if matches!(task, Task::Remote(Request::View(_))) {
                    self.text[tab] = format!("Unavailable / request failed: {e}");
                }
            }
            Ok(output) => {
                self.status = "Completed".into();
                match output {
                    Output::Bytes(bytes) => {
                        match &task {
                            Task::Remote(Request::DumpList) => match debug::dump_list(&bytes) {
                                Ok(names) => {
                                    self.dumps = names;
                                    self.selected_dump = None;
                                    self.dump = None;
                                }
                                Err(e) => self.status = e.to_string(),
                            },
                            Task::Remote(Request::Watch(w)) => {
                                self.watches.push(w.clone());
                            }
                            Task::Remote(Request::WatchClear(g)) => {
                                self.watches.retain(|w| w.guest != *g);
                            }
                            _ => {}
                        }
                        let text = String::from_utf8_lossy(&bytes).into_owned();
                        if matches!(task, Task::Remote(Request::View(_))) {
                            self.text[tab] = text;
                        } else if !matches!(task, Task::Remote(Request::DumpList)) {
                            self.status = text;
                        }
                    }
                    Output::Capture(capture) => {
                        if tab == 1 {
                            self.dump = Some(capture);
                        } else {
                            self.trace = Some(capture);
                        }
                    }
                    Output::Baseline(snapshot) => {
                        self.baseline = Some(snapshot);
                        self.changes.clear();
                    }
                    Output::Diff(changes) => {
                        self.changes = changes;
                        self.status =
                            format!("{} changed bytes; baseline retained", self.changes.len());
                    }
                    Output::Saved => self.status = "Saved capture to a new local file".into(),
                }
            }
        }
    }
    fn remote(&mut self, r: Request, ctx: &egui::Context) {
        self.start(Task::Remote(r), ctx);
    }
    fn snapshot(&mut self, ctx: &egui::Context) {
        let numbers = number(&self.offset).and_then(|o| Ok((o, number(&self.length)?)));
        match numbers {
            Ok((offset, length)) => {
                let r = Request::Ram {
                    guest: self.guest,
                    offset,
                    length,
                };
                match r.command() {
                    Ok(_) => self.start(Task::Baseline(self.guest, offset, length), ctx),
                    Err(e) => self.status = e.to_string(),
                }
            }
            Err(e) => self.status = e.to_string(),
        }
    }
    fn capture_files(&mut self, ui: &mut egui::Ui, ctx: &egui::Context) {
        ui.separator();
        ui.horizontal(|ui| {
            ui.label("Local file:");
            ui.add(egui::TextEdit::singleline(&mut self.path).desired_width(360.0));
            if ui.button("Decode file").clicked() {
                self.start(Task::Decode(self.path.clone().into()), ctx);
            }
            let capture = if self.tab == 1 {
                &self.dump
            } else {
                &self.trace
            };
            if ui
                .add_enabled(capture.is_some(), egui::Button::new("Save raw capture"))
                .clicked()
            {
                let bytes = capture.as_ref().unwrap().bytes.clone();
                self.start(Task::Save(self.path.clone().into(), bytes), ctx);
            }
        });
        ui.small("New files only. Inside a checkout use private/ or scratch/. Captures can contain firmware and RAM.");
    }
    pub fn show(
        &mut self,
        ctx: &egui::Context,
        address: &str,
        info: Option<&Info>,
        enabled: bool,
        pin: &str,
    ) {
        let binding = info.and_then(|i| {
            address.trim().parse().ok().map(|address| Binding {
                address,
                tag: i.tag.clone(),
                radio: i.radio.clone(),
                pin: pin.into(),
            })
        });
        // Invalidate pending results even when the window is closed.
        self.bind(binding, info);
        if !enabled {
            self.reset();
            return;
        }
        if !self.open {
            return;
        }
        self.poll();
        let ready = self.session.is_some() && self.pending.is_none();
        let idle = self.pending.is_none();
        let mut open = self.open;
        egui::Window::new("Pi debug").open(&mut open).default_size([940.0,680.0]).show(ctx, |ui| {
            if let Some(b) = &self.binding { ui.label(format!("Board {}:7305 · {} · run {}",b.address,b.radio,b.tag)); }
            else { ui.label("Choose the Debug IP and Connect in the main window to use Pi diagnostics."); }
            ui.horizontal_wrapped(|ui| { for (i,name) in TABS.iter().enumerate() { ui.selectable_value(&mut self.tab,i,*name); } });
            ui.separator();
            ui.small("Guest selection applies to manual capture, memdiff and watchpoints. Trace and status views include all reported guests.");
            ui.add_enabled_ui(idle, |ui| {
                ui.horizontal(|ui| {
                    ui.label("Guest:");
                    ui.selectable_value(&mut self.guest,0,"Main (0)");
                    ui.selectable_value(&mut self.guest,1,"D2 (1)");
                });
                match self.tab {
                    0 | 2 | 3 | 5 => {
                        let view = match self.tab { 0=>View::Guests,2=>View::Tasks,3=>View::Events,_=>View::Perf };
                        if ui.add_enabled(ready,egui::Button::new("Refresh")).clicked() { self.remote(Request::View(view),ctx); }
                        if self.tab == 2 { ui.small("RTOS tasks when supported by the selected Pi image. No firmware layout is guessed."); }
                        if self.tab == 3 { ui.small("Guest error dialogs when supported by the selected Pi image. Trace events are separate."); }
                        if self.tab == 5 { ui.small("Optional perf counters. Guests also reports observed exits/injections, sample age and state."); }
                    }
                    1 => {
                        ui.horizontal(|ui| {
                            if ui.add_enabled(ready,egui::Button::new("Refresh reports")).clicked() { self.remote(Request::DumpList,ctx); }
                            if ui.add_enabled(ready,egui::Button::new("Dump status")).clicked() { self.remote(Request::View(View::Dumps),ctx); }
                            if ui.add_enabled(ready,egui::Button::new("Capture guest now")).clicked() { self.remote(Request::Capture(self.guest),ctx); }
                        });
                        ui.small("Captures are asynchronous. Refresh reports after the Pi saves the dump; card failures appear in Dump status.");
                        egui::ComboBox::from_label("Report").selected_text(self.selected_dump.as_deref().unwrap_or("Select a report")).show_ui(ui,|ui| {
                            for name in &self.dumps { ui.selectable_value(&mut self.selected_dump,Some(name.clone()),name); }
                        });
                        if ui.add_enabled(ready && self.selected_dump.is_some(),egui::Button::new("View report")).clicked() {
                            self.remote(Request::Dump(self.selected_dump.clone().unwrap()),ctx);
                        }
                        ui.monospace(&self.text[1]);
                        self.capture_files(ui,ctx);
                    }
                    4 => {
                        ui.horizontal(|ui| {
                            ui.selectable_value(&mut self.trace_mode,TraceMode::Events,"Events");
                            ui.selectable_value(&mut self.trace_mode,TraceMode::Mmio,"MMIO");
                            ui.selectable_value(&mut self.trace_mode,TraceMode::All,"All");
                            ui.add(egui::DragValue::new(&mut self.seconds).range(1..=3600).suffix(" s"));
                        });
                        if self.trace_mode == TraceMode::Mmio {
                            ui.horizontal(|ui| { ui.label("Start address:"); ui.text_edit_singleline(&mut self.trace_address); ui.label("Length:"); ui.text_edit_singleline(&mut self.trace_length); });
                        }
                        ui.horizontal(|ui| {
                            if ui.add_enabled(ready,egui::Button::new("Start trace")).clicked() {
                                let range = if self.trace_mode == TraceMode::Mmio {
                                    number(&self.trace_address).and_then(|a| Ok((a,number(&self.trace_length)?)))
                                } else { Ok((0,0)) };
                                match range {
                                    Ok((address,length)) => self.remote(Request::TraceStart {mode:self.trace_mode,address,length,seconds:self.seconds},ctx),
                                    Err(e) => self.status = e.to_string(),
                                }
                            }
                            if ui.add_enabled(ready,egui::Button::new("Stop trace")).clicked() { self.remote(Request::TraceStop,ctx); }
                            if ui.add_enabled(ready,egui::Button::new("Read / decode trace")).clicked() { self.remote(Request::TraceRead,ctx); }
                        });
                        ui.small("Finite capture on both guests; existing ring history is retained. Stop freezes history; reads include loss counts. All retains the Pi's previous MMIO filter.");
                        self.capture_files(ui,ctx);
                    }
                    6 => {
                        ui.horizontal(|ui| { ui.label("RAM offset:"); ui.text_edit_singleline(&mut self.offset); ui.label("Length:"); ui.text_edit_singleline(&mut self.length); });
                        ui.horizontal(|ui| {
                            if ui.add_enabled(ready,egui::Button::new("Take baseline")).clicked() { self.snapshot(ctx); }
                            if ui.add_enabled(ready && self.baseline.is_some(),egui::Button::new("Compare with baseline")).clicked() { self.start(Task::Compare(self.baseline.clone().unwrap()),ctx); }
                        });
                        if let Some(b) = &self.baseline { ui.label(format!("Baseline: guest {} RAM offset {:#x}, {} bytes. Compare re-reads this exact range.",b.guest,b.offset,b.bytes.len())); }
                        ui.small("Read-only, at most 1 MiB. RAM offsets start at the guest RAM base. Each read is stable in transit; the two reads are different moments.");
                    }
                    7 => {
                        ui.horizontal(|ui| { ui.label("Guest virtual address:"); ui.text_edit_singleline(&mut self.watch_address); ui.label("Bytes (1–8):"); ui.text_edit_singleline(&mut self.watch_length); });
                        ui.horizontal(|ui| {
                            for (v,label) in [(Access::Write,"Write"),(Access::Read,"Read"),(Access::Access,"Access")] { ui.selectable_value(&mut self.access,v,label); }
                            ui.label("On hit:");
                            for (v,label) in [(Action::Dump,"Dump"),(Action::Start,"Start trace"),(Action::Stop,"Stop trace")] { ui.selectable_value(&mut self.action,v,label); }
                        });
                        ui.horizontal(|ui| {
                            if ui.add_enabled(ready,egui::Button::new("Add watchpoint")).clicked() {
                                match number(&self.watch_address).and_then(|a| Ok((a,number(&self.watch_length)?))) {
                                    Ok((address,length)) => self.remote(Request::Watch(Watch {guest:self.guest,address,length,access:self.access,action:self.action}),ctx),
                                    Err(e) => self.status = e.to_string(),
                                }
                            }
                            if ui.add_enabled(ready,egui::Button::new("Clear all for guest")).clicked() { self.remote(Request::WatchClear(self.guest),ctx); }
                        });
                        ui.small("Detach GDB first. Four slots per guest; each watch must fit one aligned 8-byte block. Edits apply to the running image. Clear removes all watches for this guest, including ones set elsewhere.");
                        ui.small("Acknowledged additions from this window only; this Pi protocol has no live watch listing. Closing the window leaves armed watches active.");
                        for w in &self.watches { ui.monospace(format!("guest={} {:?} {:#010x} +{} → {:?}",w.guest,w.access,w.address,w.length,w.action)); }
                    }
                    _ => {},
                }
            });
            if self.pending.is_some() { ui.spinner(); }
            ui.label(&self.status);
            ui.separator();
            if self.tab == 6 {
                ui.label(format!("{} changed bytes (offset : before → after)",self.changes.len()));
                egui::ScrollArea::vertical().id_salt("memdiff-rows").show_rows(ui,ui.text_style_height(&egui::TextStyle::Monospace),self.changes.len(),|ui,rows| {
                    for c in &self.changes[rows] { ui.monospace(format!("{:#010x} : {:02x} → {:02x}",c.offset,c.before,c.after)); }
                });
            } else {
                let capture = match self.tab { 1 => self.dump.as_ref(), 4 => self.trace.as_ref(), _ => None };
                if let Some(c) = capture { ui.label(format!("Loaded: {}",c.source)); }
                let text = match self.tab {
                    1 => self.dump.as_ref().map(|c| c.text.as_str()).unwrap_or(""),
                    4 => self.trace.as_ref().map(|c| c.text.as_str()).unwrap_or(""),
                    _ => self.text[self.tab].as_str(),
                };
                let rows: Vec<_> = text.lines().collect();
                egui::ScrollArea::both().id_salt(("debug-text",self.tab)).show_rows(ui,ui.text_style_height(&egui::TextStyle::Monospace),rows.len(),|ui,range| {
                    for row in &rows[range] { ui.monospace(*row); }
                });
            }
        });
        if !open {
            self.reset();
        }
        self.open = open;
    }
}
impl Drop for DebugUi {
    fn drop(&mut self) {
        if let Some(s) = &self.session {
            s.client.cancel();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn info(tag: &str) -> Info {
        Info::parse(format!("ok tag={tag} radio=ic7610 lcd=2,1,4")).unwrap()
    }
    fn binding(address: &str, tag: &str) -> Binding {
        Binding {
            address: address.parse().unwrap(),
            tag: tag.into(),
            radio: "ic7610".into(),
            pin: String::new(),
        }
    }
    fn watch(guest: u8) -> Watch {
        Watch {
            guest,
            address: 0x20001000,
            length: 1,
            access: Access::Write,
            action: Action::Dump,
        }
    }
    #[test]
    fn changing_board_run_or_credentials_cancels_and_discards_pending_results() {
        let mut ui = DebugUi::default();
        ui.open = true;
        ui.bind(Some(binding("127.0.0.1", "one")), Some(&info("one")));
        for next in [
            binding("127.0.0.2", "one"),
            binding("127.0.0.2", "two"),
            Binding {
                pin: "synthetic".into(),
                ..binding("127.0.0.2", "two")
            },
        ] {
            let old = ui.session.as_ref().unwrap().clone();
            let (tx, rx) = mpsc::channel();
            ui.pending = Some(Pending {
                task: Task::Remote(Request::Watch(watch(0))),
                tab: 7,
                rx,
            });
            ui.baseline = Some(Snapshot {
                guest: 0,
                offset: 0,
                bytes: vec![1],
            });
            ui.watches.push(watch(0));
            ui.bind(Some(next.clone()), Some(&info(&next.tag)));
            assert!(old.client.cancelled());
            assert!(ui.pending.is_none() && ui.baseline.is_none() && ui.watches.is_empty());
            assert!(tx.send(Ok(Output::Bytes(b"applied".to_vec()))).is_err());
            assert!(ui.open);
        }
        let old = ui.session.as_ref().unwrap().clone();
        ui.bind(None, None);
        assert!(old.client.cancelled());
        assert!(ui.session.is_none());
    }
    #[test]
    fn watch_list_changes_only_after_acknowledgement_and_clear_is_per_guest() {
        let mut ui = DebugUi::default();
        ui.accept(
            Task::Remote(Request::Watch(watch(0))),
            7,
            Err("detach GDB first".into()),
        );
        assert!(ui.watches.is_empty());
        for g in [0, 1] {
            ui.accept(
                Task::Remote(Request::Watch(watch(g))),
                7,
                Ok(Output::Bytes(b"applied".to_vec())),
            );
        }
        ui.accept(
            Task::Remote(Request::WatchClear(0)),
            7,
            Err("denied".into()),
        );
        assert_eq!(ui.watches.len(), 2);
        ui.accept(
            Task::Remote(Request::WatchClear(0)),
            7,
            Ok(Output::Bytes(b"applied".to_vec())),
        );
        assert_eq!(ui.watches, vec![watch(1)]);
    }
    #[test]
    fn asynchronous_views_keep_their_destination_when_the_user_changes_tabs() {
        let mut ui = DebugUi::default();
        ui.tab = 5;
        ui.accept(
            Task::Remote(Request::View(View::Tasks)),
            2,
            Ok(Output::Bytes(b"task=synthetic".to_vec())),
        );
        assert_eq!(ui.text[2], "task=synthetic");
        assert!(ui.text[5].is_empty());
        ui.accept(
            Task::Remote(Request::View(View::Perf)),
            5,
            Err("unknown command".into()),
        );
        assert!(ui.text[5].contains("Unavailable"));
        let old = Snapshot {
            guest: 1,
            offset: 16,
            bytes: vec![1, 2],
        };
        ui.accept(
            Task::Baseline(1, 16, 2),
            6,
            Ok(Output::Baseline(old.clone())),
        );
        ui.accept(Task::Compare(old), 6, Err("CRC mismatch".into()));
        assert_eq!(ui.baseline.as_ref().unwrap().bytes, vec![1, 2]);
    }
    #[test]
    fn all_tabs_render_without_a_board_and_image_operations_invalidate_state() {
        let ctx = egui::Context::default();
        let mut ui = DebugUi::default();
        ui.open = true;
        for tab in 0..TABS.len() {
            ui.tab = tab;
            let _ = ctx.run(egui::RawInput::default(), |ctx| {
                ui.show(ctx, "127.0.0.1", None, true, "")
            });
        }
        ui.bind(Some(binding("127.0.0.1", "one")), Some(&info("one")));
        let old = ui.session.as_ref().unwrap().clone();
        ui.show(&ctx, "127.0.0.1", Some(&info("one")), false, "");
        assert!(old.client.cancelled());
        assert!(ui.session.is_none());
    }
    #[test]
    fn capture_export_uses_the_firmware_guard_and_refuses_replacement() {
        let root = std::env::temp_dir().join(format!("ihv-debug-export-{}", std::process::id()));
        std::fs::create_dir_all(root.join(".git")).unwrap();
        std::fs::write(root.join(".git/HEAD"), "ref: refs/heads/main\n").unwrap();
        std::fs::create_dir_all(root.join("private")).unwrap();
        assert!(save(root.join("leak.trace"), b"synthetic").is_err());
        let path = root.join("private/test.trace");
        save(path.clone(), b"synthetic").unwrap();
        assert!(save(path.clone(), b"replacement").is_err());
        assert_eq!(std::fs::read(path).unwrap(), b"synthetic");
        std::fs::remove_dir_all(root).unwrap();
    }
}
