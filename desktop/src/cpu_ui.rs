use crate::memory_ui::hex_view;
use eframe::egui;
use icom_hv_desktop::{
    image::invalid,
    memory,
    rsp::{self, Breakpoint, Instruction, Registers, Rsp},
};
use std::{
    io,
    net::{IpAddr, SocketAddr, TcpStream},
    sync::{
        Arc,
        atomic::{AtomicBool, AtomicUsize, Ordering},
        mpsc::{self, Receiver, SyncSender},
    },
    thread::{self, JoinHandle},
    time::Duration,
};

enum Command {
    Halt,
    Continue,
    Step,
    Refresh,
    Breakpoint(Breakpoint, bool),
    Memory(u32, usize),
}
enum Event {
    Snapshot(Registers, Vec<Instruction>, String),
    Running,
    Breakpoints(Vec<Breakpoint>),
    Memory(u32, Vec<u8>),
    Ready,
    Error(String),
    Closed(String),
}
struct Worker {
    ip: IpAddr,
    commands: SyncSender<Command>,
    events: Receiver<Event>,
    stop: Arc<AtomicBool>,
    progress: Arc<AtomicUsize>,
    join: Option<JoinHandle<()>>,
}
impl Worker {
    fn start(ip: IpAddr,pin:String) -> Self {
        let (commands, rx) = mpsc::sync_channel(4);
        let (out, events) = mpsc::channel();
        let stop = Arc::new(AtomicBool::new(false));
        let s = stop.clone();
        let progress = Arc::new(AtomicUsize::new(0));
        let p = progress.clone();
        let join = thread::spawn(move || {
            let mut stream = match TcpStream::connect_timeout(
                &SocketAddr::new(ip, 7304),
                Duration::from_secs(2),
            ) {
                Ok(s) => s,
                Err(e) => {
                    let message = if e.kind() == io::ErrorKind::ConnectionRefused {
                        "Connection refused on tcp 7304: this image may have no GDB stub. Build it with the gdb feature.".into()
                    } else {
                        format!("GDB connect: {e}")
                    };
                    let _ = out.send(Event::Closed(message));
                    return;
                }
            };
            if let Err(e)=stream.set_read_timeout(Some(Duration::from_secs(2))).and_then(|_|icom_hv_desktop::client::authenticate_io(&mut stream,&pin)){let _=out.send(Event::Closed(e.to_string()));return;}
            if let Err(e) = stream
                .set_read_timeout(Some(Duration::from_millis(100)))
                .and_then(|()| stream.set_write_timeout(Some(Duration::from_secs(1))))
            {
                let _ = out.send(Event::Closed(e.to_string()));
                return;
            }
            let mut rsp = Rsp::new(stream, s.clone());
            let result = run(&mut rsp, &rx, &out, &p);
            // Always attempt D, including after a partial attach or a protocol
            // failure. Dropping TcpStream also resumes the guest in hv.
            let detached = rsp.detach();
            let message = match (result, detached) {
                (Err(e), _) => {
                    format!("GDB disconnected: {e}. Socket closed; hv resumes on disconnect.")
                }
                (Ok(()), Err(e)) => e.to_string(),
                (Ok(()), Ok(())) => {
                    "Detached; radio continues and all debugger breakpoints are cleared".into()
                }
            };
            let _ = out.send(Event::Closed(message));
        });
        Self {
            ip,
            commands,
            events,
            stop,
            progress,
            join: Some(join),
        }
    }
}
impl Drop for Worker {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        if let Some(join) = self.join.take() {
            let _ = join.join();
        }
    }
}
fn snapshot(rsp: &mut Rsp<TcpStream>, reason: String, out: &mpsc::Sender<Event>) -> io::Result<()> {
    let regs = rsp.read_registers()?;
    let thumb = regs.cpsr & 0x20 != 0;
    let pc = regs.r[15] & if thumb { !1 } else { !3 };
    let base = pc.saturating_sub(16);
    let length = ((1u64 << 32) - base as u64).min(96) as usize;
    let (rows, reason) = match rsp.memory(base, length, |_| {}) {
        Ok(bytes) => (rsp::disassemble(&bytes, base, pc, thumb), reason),
        Err(e) if e.kind() == io::ErrorKind::InvalidData => {
            // The preceding page can be unmapped even though PC is readable.
            let n = ((1u64 << 32) - pc as u64).min(80) as usize;
            match rsp.memory(pc, n, |_| {}) {
                Ok(bytes) => (rsp::disassemble(&bytes, pc, pc, thumb), reason),
                Err(e) if e.kind() == io::ErrorKind::InvalidData => {
                    (Vec::new(), format!("{reason}; disassembly: {e}"))
                }
                Err(e) => return Err(e),
            }
        }
        Err(e) => return Err(e),
    };
    out.send(Event::Snapshot(regs, rows, reason))
        .map_err(|_| io::Error::other("CPU view closed"))
}
fn run(
    rsp: &mut Rsp<TcpStream>,
    commands: &Receiver<Command>,
    out: &mpsc::Sender<Event>,
    progress: &AtomicUsize,
) -> io::Result<()> {
    let stop = rsp.attach()?;
    snapshot(rsp, String::from_utf8_lossy(&stop).into_owned(), out)?;
    let mut breakpoints = Vec::new();
    while !rsp.stop.load(Ordering::Relaxed) {
        match commands.recv_timeout(Duration::from_millis(20)) {
            Ok(command) => {
                let result = match command {
                    Command::Halt => rsp.interrupt(),
                    Command::Continue => rsp.resume(false).map(|()| {
                        let _ = out.send(Event::Running);
                    }),
                    Command::Step => rsp.resume(true).map(|()| {
                        let _ = out.send(Event::Running);
                    }),
                    Command::Refresh => snapshot(rsp, "Registers refreshed".into(), out),
                    Command::Breakpoint(bp, set) => {
                        if set && breakpoints.contains(&bp) {
                            Err(invalid("breakpoint already set"))
                        } else {
                            rsp.breakpoint(bp, set).map(|()| {
                                if set {
                                    breakpoints.push(bp);
                                } else {
                                    breakpoints.retain(|b| *b != bp);
                                }
                                let _ = out.send(Event::Breakpoints(breakpoints.clone()));
                            })
                        }
                    }
                    Command::Memory(at, n) => {
                        progress.store(0, Ordering::Relaxed);
                        rsp.memory(at, n, |done| progress.store(done, Ordering::Relaxed))
                            .map(|bytes| {
                                let _ = out.send(Event::Memory(at, bytes));
                            })
                    }
                };
                match result {
                    Ok(()) => {
                        let _ = out.send(Event::Ready);
                    }
                    Err(e) if e.kind() == io::ErrorKind::InvalidData => {
                        let _ = out.send(Event::Error(e.to_string()));
                    }
                    Err(e) => return Err(e),
                }
            }
            Err(mpsc::RecvTimeoutError::Disconnected) => return Ok(()),
            Err(mpsc::RecvTimeoutError::Timeout) => {}
        }
        if rsp.running {
            if let Some(packet) = rsp.poll()? {
                rsp.stopped(&packet)?;
                snapshot(rsp, String::from_utf8_lossy(&packet).into_owned(), out)?;
            }
        }
    }
    Ok(())
}

pub struct CpuUi {
    pub open: bool,
    worker: Option<Worker>,
    status: String,
    pending: bool,
    halted: bool,
    regs: Option<Registers>,
    old_regs: Option<Registers>,
    instructions: Vec<Instruction>,
    breakpoints: Vec<Breakpoint>,
    bp_address: String,
    bp_kind: u8,
    memory_address: String,
    memory_length: String,
    memory: Vec<u8>,
    memory_base: u32,
    reading: Option<usize>,
}
impl Default for CpuUi {
    fn default() -> Self {
        Self {
            open: false,
            worker: None,
            status: "Attach halts the guest. Halting freezes its clock and audio runs dry.".into(),
            pending: false,
            halted: false,
            regs: None,
            old_regs: None,
            instructions: Vec::new(),
            breakpoints: Vec::new(),
            bp_address: "0x20000000".into(),
            bp_kind: 4,
            memory_address: "0x20000000".into(),
            memory_length: "256".into(),
            memory: Vec::new(),
            memory_base: 0,
            reading: None,
        }
    }
}
impl CpuUi {
    pub fn reset(&mut self) {
        *self = Self::default();
    }
    fn detach(&mut self) {
        self.worker = None;
        self.pending = false;
        self.halted = false;
        self.reading = None;
        self.breakpoints.clear();
        self.status = "Detached; GDB socket closed so the radio continues".into();
    }
    fn send(&mut self, command: Command) {
        match self.worker.as_ref().map(|w| w.commands.try_send(command)) {
            Some(Ok(())) => self.pending = true,
            _ => {
                self.status = "GDB worker unavailable; detach and attach again".into();
                self.pending = false;
                self.reading = None;
            }
        }
    }
    fn address(s: &str) -> io::Result<u32> {
        u32::try_from(memory::number(s)?).map_err(|_| invalid("address exceeds 32 bits"))
    }
    pub fn show(&mut self, ctx: &egui::Context, address: &str, allowed: bool,pin:&str) {
        if !self.open || !allowed {
            if self.worker.is_some() {
                self.detach();
            }
        }
        let mut closed = false;
        while let Some(event) = self.worker.as_ref().and_then(|w| w.events.try_recv().ok()) {
            match event {
                Event::Snapshot(regs, rows, reason) => {
                    self.old_regs = self.regs.replace(regs);
                    self.instructions = rows;
                    self.halted = true;
                    self.pending = false;
                    self.status = format!("Halted: {reason}");
                }
                Event::Running => {
                    self.halted = false;
                    self.pending = false;
                    self.status = "Running; registers and disassembly show the last stop".into();
                }
                Event::Breakpoints(bps) => self.breakpoints = bps,
                Event::Memory(base, bytes) => {
                    self.memory_base = base;
                    self.memory = bytes;
                    self.reading = None;
                }
                Event::Ready => self.pending = false,
                Event::Error(e) => {
                    self.status = e;
                    self.pending = false;
                    self.reading = None;
                }
                Event::Closed(s) => {
                    self.status = s;
                    closed = true;
                }
            }
        }
        if closed {
            self.worker = None;
            self.pending = false;
            self.halted = false;
            self.reading = None;
            self.breakpoints.clear();
        }
        let mut open = self.open;
        egui::Window::new("GDB CPU — tcp 7304").open(&mut open).default_size([800.0, 720.0]).vscroll(true).show(ctx, |ui| {
            ui.label("Requires an image built with gdb. One guest CPU, all-stop. No memory or register writes.");
            ui.label("Attach halts; Continue resumes. Close or Detach clears debugger breakpoints and lets the radio run on.");
            ui.horizontal(|ui| {
                if let Some(w) = &self.worker { ui.label(format!("Board {}:7304", w.ip)); }
                if self.worker.is_none() {
                    if ui.add_enabled(allowed, egui::Button::new("Attach")).clicked() {
                        match address.trim().parse::<IpAddr>() {
                            Ok(ip) => {
                                self.regs = None; self.old_regs = None; self.instructions.clear(); self.memory.clear(); self.breakpoints.clear();
                                self.worker = Some(Worker::start(ip,pin.to_owned())); self.pending = true; self.status = format!("Attaching to {ip}:7304…");
                            }
                            Err(_) => self.status = "Enter the board's IPv4 or IPv6 address".into(),
                        }
                    }
                } else {
                    if ui.button("Detach").clicked() { self.detach(); }
                    if ui.add_enabled(!self.pending && !self.halted, egui::Button::new("Halt")).clicked() { self.send(Command::Halt); }
                    if ui.add_enabled(!self.pending && self.halted, egui::Button::new("Continue")).clicked() { self.send(Command::Continue); }
                    if ui.add_enabled(!self.pending && self.halted, egui::Button::new("Step")).clicked() { self.send(Command::Step); }
                    if ui.add_enabled(!self.pending && self.halted, egui::Button::new("Read registers")).clicked() { self.send(Command::Refresh); }
                }
            });
            ui.label(&self.status);
            if self.pending { ui.spinner(); }
            if let Some(regs) = &self.regs {
                ui.separator(); ui.strong(if self.halted { "Registers (halted)" } else { "Registers at last stop" });
                egui::Grid::new("cpu_registers").num_columns(4).show(ui, |ui| {
                    for i in 0..16 {
                        let name = match i { 13 => "sp".into(), 14 => "lr".into(), 15 => "pc".into(), _ => format!("r{i}") };
                        let changed = self.old_regs.as_ref().is_some_and(|r| r.r[i] != regs.r[i]);
                        ui.label(register_text(format!("{name:>3} {:08x}", regs.r[i]), changed));
                        if i % 4 == 3 { ui.end_row(); }
                    }
                });
                ui.label(register_text(format!("CPSR {:08x}  {}   FPSCR {:08x}", regs.cpsr, if regs.cpsr & 0x20 != 0 { "Thumb" } else { "ARM" }, regs.fpscr), self.old_regs.as_ref().is_some_and(|r| r.cpsr != regs.cpsr || r.fpscr != regs.fpscr)));
                egui::CollapsingHeader::new("VFP / NEON d0–d31 (raw bits)").show(ui, |ui| {
                    egui::Grid::new("cpu_vfp").num_columns(2).show(ui, |ui| {
                        for i in 0..32 {
                            ui.label(register_text(format!("d{i:<2} {:016x}", regs.d[i]), self.old_regs.as_ref().is_some_and(|r| r.d[i] != regs.d[i])));
                            if i % 2 == 1 { ui.end_row(); }
                        }
                    });
                });
            }
            ui.separator(); ui.strong("Disassembly around PC — guest virtual addresses");
            ui.small("Thumb: preceding halfwords are raw context. IT conditions may be incomplete until the next IT instruction.");
            egui::ScrollArea::both().id_salt("disassembly").max_height(220.0).show(ui, |ui| {
                for insn in &self.instructions {
                    ui.label(register_text(format!("{} {:08x}  {}", if insn.current { "→" } else { " " }, insn.address, insn.text), insn.current));
                }
            });
            ui.separator(); ui.strong("Software breakpoints (Z0)");
            ui.small("hv uses six hardware slots for Z0; it never patches code. A seventh breakpoint is refused by the stub.");
            ui.add_enabled_ui(self.worker.is_some() && self.halted && !self.pending, |ui| {
                ui.horizontal(|ui| {
                    ui.label("Address"); ui.add(egui::TextEdit::singleline(&mut self.bp_address).desired_width(120.0));
                    egui::ComboBox::from_id_salt("bp_kind").selected_text(match self.bp_kind { 2 => "Thumb16", 3 => "Thumb32", _ => "ARM" }).show_ui(ui, |ui| {
                        ui.selectable_value(&mut self.bp_kind, 2, "Thumb16 (2)"); ui.selectable_value(&mut self.bp_kind, 3, "Thumb32 (3)"); ui.selectable_value(&mut self.bp_kind, 4, "ARM (4)");
                    });
                    if ui.button("Set breakpoint").clicked() {
                        match Self::address(&self.bp_address).and_then(|a| Breakpoint::new(a, self.bp_kind)) {
                            Ok(bp) => self.send(Command::Breakpoint(bp, true)), Err(e) => self.status = e.to_string(),
                        }
                    }
                });
            });
            let mut remove = None;
            for bp in &self.breakpoints {
                ui.horizontal(|ui| {
                    ui.monospace(format!("0x{:08x}, kind {}", bp.address, bp.kind));
                    if ui.add_enabled(self.halted && !self.pending, egui::Button::new("Clear")).clicked() { remove = Some(*bp); }
                });
            }
            if let Some(bp) = remove { self.send(Command::Breakpoint(bp, false)); }
            ui.separator(); ui.strong("Read memory (halted; MMIO disabled)");
            ui.add_enabled_ui(self.worker.is_some() && self.halted && !self.pending, |ui| {
                ui.horizontal(|ui| {
                    ui.label("Address"); ui.add(egui::TextEdit::singleline(&mut self.memory_address).desired_width(120.0));
                    ui.label("Length"); ui.add(egui::TextEdit::singleline(&mut self.memory_length).desired_width(80.0));
                    if ui.button("Read memory").clicked() {
                        match Self::address(&self.memory_address).and_then(|at| {
                            let n = memory::number(&self.memory_length)?;
                            if n == 0 || n > memory::MAX_VIEW { return Err(invalid("read 1 byte to 32 MiB")); }
                            Ok((at, n))
                        }) {
                            Ok((at, n)) => { self.reading = Some(n); self.send(Command::Memory(at, n)); }
                            Err(e) => self.status = e.to_string(),
                        }
                    }
                });
            });
            if let Some(total) = self.reading {
                let done = self.worker.as_ref().map_or(0, |w| w.progress.load(Ordering::Relaxed));
                ui.add(egui::ProgressBar::new(done as f32 / total as f32).text(format!("{done} / {total} bytes")));
            }
            hex_view(ui, "gdb_memory", self.memory_base as usize, &self.memory, None, None);
            if !allowed { ui.label("Detached while an image operation is in progress."); }
        });
        self.open = open;
        if !open && self.worker.is_some() {
            self.detach();
        }
    }
}
fn register_text(text: String, changed: bool) -> egui::RichText {
    let text = egui::RichText::new(text).monospace();
    if changed {
        text.color(egui::Color32::YELLOW)
    } else {
        text
    }
}
