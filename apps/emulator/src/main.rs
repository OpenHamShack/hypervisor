//! OHS Emulator: a standalone window that runs one radio's firmware
//! (IC-705, IC-7300 or IC-9700, picked in the window) in-process on a
//! plain PC - bring your own flash dump, nothing of Icom's ships here.
//! Distinct from desktop/, which is a network client to a Pi and stays
//! that way; this never talks to a Pi at all.
// A GUI-subsystem exe, so launching it from Explorer opens no console
// window behind the app (seen on a Win11 VM). Redirected stderr
// still reaches a script, and --lcd-snapshot's exit status is the signal.
#![cfg_attr(windows, windows_subsystem = "windows")]
mod audio;
use emulator::{audio_buffer, cli, keyboard, pace, panel, radio::Model, settings, touch, worker};

use eframe::egui::{self, ColorImage, TextureHandle, TextureOptions};
use pace::Speed;
use settings::{Settings, View};
use std::path::PathBuf;
use std::sync::Arc;
use std::sync::atomic::Ordering;
use std::sync::mpsc::Sender;
use worker::{Input, Shared};

fn main() -> eframe::Result {
    let options = match cli::Options::parse(std::env::args_os().skip(1)) {
        Ok(o) => o,
        Err(e) => {
            eprintln!("{e}");
            std::process::exit(2);
        }
    };
    #[cfg(windows)]
    if options.direct3d {
        window(options, eframe::Renderer::Wgpu)?;
        std::process::exit(EXIT_CODE.load(Ordering::Relaxed));
    }
    match window(options.clone(), eframe::Renderer::Glow) {
        // OpenGL first: proven on every platform, and quicker to start.
        // See Cargo.toml for the machines that have no OpenGL 2 and why
        // Direct3D 12 always works there. Only a renderer that failed to
        // start falls back; the app has not run yet, so nothing is lost.
        #[cfg(windows)]
        Err(eframe::Error::OpenGL(e)) => {
            eprintln!("OpenGL unavailable ({e}); using Direct3D 12");
            window(options, eframe::Renderer::Wgpu)?;
        }
        other => other?,
    }
    std::process::exit(EXIT_CODE.load(Ordering::Relaxed));
}

fn window(cli: cli::Options, renderer: eframe::Renderer) -> eframe::Result {
    let app = App::new(cli);
    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_inner_size(app.settings.window_size)
            .with_min_inner_size([480.0, 400.0]),
        renderer,
        ..Default::default()
    };
    eframe::run_native(
        "OHS Emulator",
        options,
        Box::new(move |_cc| Ok(Box::new(app))),
    )
}

/// Non-zero when --lcd-snapshot could not write its picture, so a script
/// can tell a failed boot from a good one. The App is gone by the time
/// run_native returns, hence a static rather than a field.
static EXIT_CODE: std::sync::atomic::AtomicI32 = std::sync::atomic::AtomicI32::new(0);

struct Session {
    /// The radio this session runs; the selector is locked while it does,
    /// so the key map and LCD size can never belong to another radio.
    model: Model,
    shared: Arc<Shared>,
    input: Sender<Input>,
    thread: Option<std::thread::JoinHandle<()>>,
}

impl Drop for Session {
    fn drop(&mut self) {
        let _ = self.input.send(Input::Stop);
        // Stop and Reset finish releasing one run before another starts.
        if let Some(thread) = self.thread.take() {
            let _ = thread.join();
        }
    }
}

struct App {
    settings: Settings,
    settings_path: PathBuf,
    session: Option<Session>,
    texture: Option<TextureHandle>,
    panel_state: keyboard::PanelState,
    dial_remainder: f32,
    wheel: keyboard::Wheel,
    touching: bool,
    last_error: Option<String>,
    cli: cli::Options,
    /// The radio's body (src/panel), when the view is the radio and a
    /// model for it is found.
    radio_view: panel::view::View,
    /// Counts Starts, so each one looks for a model file again.
    starts: u32,
    /// --window-snapshot has asked egui for the picture.
    snapshot_asked: bool,
    /// CI-V over TCP, LAN and the serial port, for the radio shown. They
    /// outlive each run, so a program stays connected through a Reset.
    interfaces: emulator::interfaces::Interfaces,
    /// What the radio hears, and the panel that chooses it. Outlives each
    /// run, as the interfaces do.
    receiver: Arc<emulator::receiver::Receiver>,
    receiver_panel: emulator::receiver::panel::Panel,
    /// Whether live sound keeps up on this PC (audio_buffer::Starved).
    starved: audio_buffer::Starved,
    started: std::time::Instant,
    /// M.SCOPE has been pressed from the window this run, so the new
    /// radio's scope tip (`scope_tip`) has done its job. A Cell because
    /// `send` takes &self.
    scope_pressed: std::cell::Cell<bool>,
}

impl App {
    fn new(cli: cli::Options) -> Self {
        let settings_path = Settings::path();
        let settings = Settings::load(&settings_path);
        let mut interfaces = emulator::interfaces::Interfaces::new(settings.radio, emulator::firmware::data_dir());
        interfaces.apply(settings.radio, &settings.interfaces);
        let receiver = Arc::new(emulator::receiver::Receiver::default());
        let mut receiver_panel = emulator::receiver::panel::Panel::new(emulator::firmware::data_dir());
        let mut settings = settings;
        // Connected when the app last closed: connected again, as a radio
        // left on its antenna is.
        if settings.receiver.connected {
            receiver_panel.connect(&mut settings.receiver, &receiver);
        }
        Self {
            receiver,
            receiver_panel,
            starved: audio_buffer::Starved::default(),
            started: std::time::Instant::now(),
            scope_pressed: std::cell::Cell::new(false),
            interfaces,
            settings,
            settings_path,
            session: None,
            texture: None,
            panel_state: keyboard::PanelState::default(),
            dial_remainder: 0.0,
            wheel: keyboard::Wheel::default(),
            touching: false,
            last_error: None,
            cli,
            radio_view: panel::view::View::new(emulator::firmware::data_dir()),
            starts: 0,
            snapshot_asked: false,
        }
    }

    /// The view this run shows: --view over the saved one.
    fn view(&self) -> View {
        self.cli.view.unwrap_or(self.settings.view)
    }

    /// The model file the user chose for `model`: --model over the saved one.
    fn chosen_model(&self, model: Model) -> String {
        match &self.cli.model {
            Some(p) => p.display().to_string(),
            None => self.settings.model_path(model).to_string(),
        }
    }

    /// What the radio's body sends: keys through the same edge merging as
    /// the keyboard's (a key held by both is let go only when both have),
    /// everything else as it is.
    fn send_panel(&mut self, inputs: Vec<Input>) {
        for input in inputs {
            match input {
                Input::Key(id, down) => {
                    if let Some((id, down)) = self.panel_state.mouse(id, down) {
                        self.send(Input::Key(id, down));
                    }
                }
                other => self.send(other),
            }
        }
    }

    fn start(&mut self, ctx: &egui::Context) {
        self.last_error = None;
        self.starts += 1;
        let shared = Arc::new(Shared::default());
        shared.audio.lock().unwrap().configure(
            self.settings.muted,
            self.settings.volume,
            self.settings.speed,
        );
        // Set before the thread is even spawned: `running` has to mean
        // "a session exists and hasn't stopped", not "the worker has
        // gotten as far as its first loop iteration" - otherwise the very
        // next frame's reap check (nothing in Shared says "still setting
        // up") tears the session back down before it starts.
        shared.running.store(true, Ordering::Relaxed);
        // A script that holds POWER itself (--press POWER@..., as the sweep
        // and interface checks once all did) gets the run it asked for:
        // switching on as well would add a second hold, and two switch a
        // radio on and off again.
        let scripted_power = self.cli.presses.iter().any(|p| p.key.eq_ignore_ascii_case("POWER"));
        if self.settings.switch_on && !scripted_power {
            shared.switch_on.store(worker::switch_on::WATCH, Ordering::Relaxed);
        }
        let (tx, rx) = std::sync::mpsc::channel();
        let flash = PathBuf::from(self.settings.flash_path.trim());
        let speed = self.settings.speed;
        let model = self.settings.radio;
        self.interfaces.apply(model, &self.settings.interfaces);
        *shared.hub.lock().unwrap() = Some(self.interfaces.hub());
        *shared.receiver.lock().unwrap() = Some(self.receiver.clone());
        let ctx2 = ctx.clone();
        let shared2 = shared.clone();
        // The production Board is built on the stack before it moves into
        // Host; a spawned thread's default 2 MiB is not enough for it (the
        // main thread's own, much larger, stack hides this everywhere
        // else). 64 MiB matches other host tools in this tree that build
        // a Board off the main thread.
        let thread = std::thread::Builder::new()
            .stack_size(64 << 20)
            .spawn(move || {
                worker::run(
                    model,
                    flash,
                    speed,
                    rx,
                    shared2,
                    move || ctx2.request_repaint(),
                    audio::Output::open,
                );
            })
            .expect("spawn the emulation thread");
        self.texture = None;
        self.panel_state = keyboard::PanelState::default();
        self.wheel = keyboard::Wheel::default();
        self.touching = false;
        self.scope_pressed.set(false);
        self.dial_remainder = 0.0;
        self.session = Some(Session {
            model,
            shared,
            input: tx,
            thread: Some(thread),
        });
    }

    fn stop(&mut self) {
        self.session = None;
    }

    /// The radio whose controls the window shows: the running one, else
    /// the one selected for the next Start.
    fn model(&self) -> Model {
        self.session.as_ref().map_or(self.settings.radio, |s| s.model)
    }

    fn keyboard(&mut self, ctx: &egui::Context) {
        if self.session.is_none() || ctx.wants_keyboard_input() || !ctx.input(|i| i.focused) {
            for (id, down) in self.panel_state.release_keyboard() {
                self.send(Input::Key(id, down));
            }
            return;
        }
        for event in ctx.input(|i| i.events.clone()) {
            if let egui::Event::Key {
                key,
                pressed,
                modifiers,
                ..
            } = event
            {
                // Leave OS shortcuts alone; Shift is allowed for held keys.
                if pressed && (modifiers.ctrl || modifiers.alt || modifiers.command) {
                    continue;
                }
                let Some(key) = keyboard_key(key) else {
                    continue;
                };
                let model = self.model();
                if let Some(n) = keyboard::dial(key) {
                    if pressed {
                        self.send(Input::Turn(model.main_dial(), n));
                    }
                } else if let Some(id) = keyboard::panel(model.tables(), key) {
                    if let Some((id, down)) = self.panel_state.keyboard(id, pressed) {
                        self.send(Input::Key(id, down));
                    }
                }
            }
        }
    }

    fn wheel(&mut self, ctx: &egui::Context) {
        if !ctx.wants_keyboard_input() {
            let n = self.wheel.turn(ctx.input(|i| i.raw_scroll_delta.y));
            if n != 0 {
                self.send(Input::Turn(self.model().main_dial(), n));
            }
        }
    }

    /// --start and --lcd-snapshot (src/cli.rs).
    fn command_line(&mut self, ctx: &egui::Context) {
        if std::mem::take(&mut self.cli.start) {
            self.start(ctx);
        }
        self.scripted_presses();
        if self.cli.window_snapshot.is_some() {
            self.window_snapshot(ctx);
            return;
        }
        let Some(path) = &self.cli.lcd_snapshot else { return };
        let outcome = match &self.session {
            Some(session) => {
                let guest_s = session.shared.guest_ns.load(Ordering::Relaxed) as f64 / 1e9;
                let pixels = session.shared.pixels.lock().unwrap().clone();
                match pixels {
                    Some(pixels) if guest_s >= self.cli.after_s => {
                        let (w, h) = session.model.lcd_size();
                        Some(cli::write_png(path, w, h, &pixels).map_err(|e| e.to_string()))
                    }
                    // A radio that never lights its screen would otherwise
                    // keep a scripted run waiting for ever (a boot sweep
                    // found three doing it), so give up once the guest has
                    // had as long again as it was asked for.
                    None if guest_s >= 2.0 * self.cli.after_s => Some(Err(format!(
                        "the screen was never switched on in {guest_s:.0} guest seconds"
                    ))),
                    _ => None,
                }
            }
            // Started and then stopped by itself: a bad file or an engine
            // error, which the reap above has put in last_error.
            None => Some(Err(self.last_error.clone().unwrap_or_else(|| "the radio did not start".into()))),
        };
        if let Some(outcome) = outcome {
            match outcome {
                Ok(()) => eprintln!("wrote {}", path.display()),
                Err(e) => {
                    eprintln!("no snapshot: {e}");
                    EXIT_CODE.store(1, Ordering::Relaxed);
                }
            }
            self.cli.lcd_snapshot = None;
            ctx.send_viewport_cmd(egui::ViewportCommand::Close);
        }
    }

    /// --window-snapshot: once the guest has run long enough and the radio
    /// has drawn its screen, egui is asked for the window's picture; the
    /// reply comes back as an event a frame or two later. Waiting for the
    /// screen as --lcd-snapshot does, and giving up the same way.
    fn window_snapshot(&mut self, ctx: &egui::Context) {
        let Some(path) = self.cli.window_snapshot.clone() else { return };
        let image = ctx.input(|i| i.events.iter().find_map(|e| match e {
            egui::Event::Screenshot { image, .. } => Some(image.clone()),
            _ => None,
        }));
        let outcome = if let Some(image) = image {
            Some(cli::write_png(&path, image.size[0], image.size[1], image.as_raw()).map_err(|e| e.to_string()))
        } else if self.snapshot_asked {
            ctx.request_repaint();
            None
        } else {
            match &self.session {
                Some(session) => {
                    let guest_s = session.shared.guest_ns.load(Ordering::Relaxed) as f64 / 1e9;
                    let lit = session.shared.pixels.lock().unwrap().is_some();
                    if (lit && guest_s >= self.cli.after_s) || guest_s >= 2.0 * self.cli.after_s {
                        // A frame drawn with the latest screen, then the picture.
                        ctx.send_viewport_cmd(egui::ViewportCommand::Screenshot(Default::default()));
                        self.snapshot_asked = true;
                        ctx.request_repaint();
                    }
                    None
                }
                None => Some(Err(self.last_error.clone().unwrap_or_else(|| "the radio did not start".into()))),
            }
        };
        if let Some(outcome) = outcome {
            match outcome {
                Ok(()) => eprintln!("wrote {}", path.display()),
                Err(e) => {
                    eprintln!("no snapshot: {e}");
                    EXIT_CODE.store(1, Ordering::Relaxed);
                }
            }
            self.cli.window_snapshot = None;
            ctx.send_viewport_cmd(egui::ViewportCommand::Close);
        }
    }

    /// --press: the whole script goes to the worker as soon as a radio
    /// runs, each key down at its guest time and up its hold later. The
    /// worker applies them on the guest clock: timed from this thread, a
    /// fast radio covered several guest seconds between two frames, so a
    /// "1.5 s" hold came out anywhere from 1.5 to 15 s and a blank IC-9700
    /// that needs a proper POWER press was switched on only sometimes. A
    /// name the radio does not have, or one that transmits, is a usage
    /// error.
    fn scripted_presses(&mut self) {
        let Some(session) = &self.session else { return };
        let tables = session.model.tables();
        for press in std::mem::take(&mut self.cli.presses) {
            let id = cli::press_key(tables, &press.key).unwrap_or_else(|e| {
                eprintln!("{e}");
                std::process::exit(2);
            });
            // A script's M.SCOPE counts as the user's, so a window snapshot
            // shows what the window looks like once the tip has been acted on.
            if tables.keys[id] == "M_SCOPE" {
                self.scope_pressed.set(true);
            }
            let ns = |s: f64| (s * 1e9) as u64;
            let _ = session.input.send(Input::KeyAt { id, down: true, at_ns: ns(press.at_s) });
            let _ = session.input.send(Input::KeyAt { id, down: false, at_ns: ns(press.at_s + press.hold_s) });
        }
        for tap in std::mem::take(&mut self.cli.taps) {
            let ms = (tap.hold_s * 1e3).round().clamp(1.0, 60_000.0) as u32;
            let _ = session.input.send(Input::TapAt { at: tap.at, at_ns: (tap.at_s * 1e9) as u64, ms });
        }
    }

    /// The radio's body filling the window, under a line when there is
    /// something to say.
    fn radio(&mut self, ui: &mut egui::Ui, frame: &mut eframe::Frame, pixels: Option<&[u8]>) {
        let note = match &self.session {
            None if self.settings.flash_path.trim().is_empty() => Some(no_firmware(self.settings.radio)),
            None => Some("Press Start.".to_string()),
            Some(s) if pixels.is_none() && s.shared.guest_ns.load(Ordering::Relaxed) > 3_000_000_000 => {
                dark_screen(&s.shared, "the radio's POWER key")
            }
            Some(s) if pixels.is_some() => self.scope_tip(&s.shared),
            _ => None,
        };
        if let Some(note) = note {
            ui.label(note);
        }
        let (pots, leds) = match &self.session {
            Some(s) => {
                let p = s.shared.panel.lock().unwrap();
                (p.pots.clone(), p.leds)
            }
            None => (Vec::new(), Default::default()),
        };
        let state = &self.panel_state;
        let key_down = |id| state.is_down(id);
        let inputs = self.radio_view.show(ui, frame, panel::view::Frame {
            lcd: pixels,
            lcd_texture: self.texture.as_ref(),
            pots: &pots,
            leds,
            key_down: &key_down,
            force_software: self.cli.software_panel,
        });
        if let (Some(quad), true) = (self.radio_view.lcd_quad, pixels.is_some()) {
            self.receiver_overlay(ui, quad);
        }
        self.send_panel(inputs);
    }

    /// "No receiver" over the radio's screen, while it has nothing to hear.
    fn receiver_overlay(&self, ui: &egui::Ui, lcd: [egui::Pos2; 4]) {
        use emulator::receiver::overlay;
        if let Some(words) = overlay::words(&self.receiver.seen()) {
            overlay::paint(ui.painter(), overlay::place(lcd, overlay::area(self.model())), &words);
        }
    }

    /// The new radio's scope tip (Model::new_radio_scope_tip), while it is
    /// wanted: only on the run that switched a new radio on (a radio kept
    /// from an earlier run comes up on, and its user has been told), with
    /// its screen lit, and until M.SCOPE is pressed from the window. Shown
    /// while the scope is still off rather than only during the switch-on
    /// wait, which at Fastest can be gone in a few seconds.
    fn scope_tip(&self, shared: &Shared) -> Option<String> {
        let new_radio = shared.switch_on.load(Ordering::Relaxed) == worker::switch_on::PRESSED;
        (new_radio && !self.scope_pressed.get()).then(|| self.model().new_radio_scope_tip()).flatten().map(str::to_string)
    }

    fn send(&self, input: Input) {
        let scope = self.model().tables().lookup(parts::fpctl::Kind::Key, "M_SCOPE");
        if let Input::Key(id, true) | Input::Press { id, .. } = input {
            if Some(id) == scope {
                self.scope_pressed.set(true);
            }
        }
        if let Some(session) = &self.session {
            let _ = session.input.send(input);
        }
    }
}

impl Drop for App {
    fn drop(&mut self) {
        // Also save edits never followed by Start, and the last normal size.
        let _ = self.settings.save(&self.settings_path);
    }
}

impl eframe::App for App {
    fn on_exit(&mut self, gl: Option<&eframe::glow::Context>) {
        self.radio_view.release(gl);
    }

    fn update(&mut self, ctx: &egui::Context, frame: &mut eframe::Frame) {
        // A session that stopped itself (a bad flash file, an engine
        // error) still has to be reaped so Start works again.
        if let Some(session) = &self.session {
            if !session.shared.running.load(Ordering::Relaxed) {
                if let Some(e) = session.shared.error.lock().unwrap().take() {
                    self.last_error = Some(e);
                }
                self.session = None;
            }
        }

        if let Some(rect) = ctx.input(|i| i.viewport().inner_rect) {
            let size = [rect.width(), rect.height()];
            // Minimized/transient/invalid rectangles must not replace the
            // last usable logical size (which is independent of DPI).
            if Settings::valid_size(size) {
                self.settings.window_size = size;
            }
        }
        self.keyboard(ctx);
        self.command_line(ctx);
        self.interfaces.apply(self.model(), &self.settings.interfaces);

        egui::TopBottomPanel::top("controls").show(ctx, |ui| {
            ui.add_space(4.0);
            ui.horizontal(|ui| {
                // Picked, never guessed: see radio.rs for why the flash
                // image is not inspected to tell the radios apart.
                ui.label("Radio:");
                let running = self.session.is_some();
                for model in Model::ALL {
                    let picked = ui.add_enabled(
                        !running,
                        egui::RadioButton::new(self.settings.radio == model, model.label()),
                    );
                    if picked.clicked() && self.settings.radio != model {
                        self.settings.radio = model;
                        let _ = self.settings.save(&self.settings_path);
                    }
                }
            });
            ui.horizontal(|ui| {
                ui.label("Firmware:");
                let running = self.session.is_some();
                // A file dropped on the window fills the field, so nobody
                // has to type the path of what they just downloaded.
                // A recording dropped goes to the Receiver panel instead,
                // running or not.
                let dropped = ctx.input(|i| i.raw.dropped_files.iter().find_map(|f| f.path.clone()));
                if let Some(path) = dropped {
                    if emulator::receiver::is_recording(&path) {
                        self.settings.receiver.kind = emulator::receiver::Kind::Recording;
                        self.settings.receiver.recording = path.display().to_string();
                        let _ = self.settings.save(&self.settings_path);
                    } else if !running {
                        self.settings.flash_path = path.display().to_string();
                        let _ = self.settings.save(&self.settings_path);
                    }
                }
                ui.add_enabled(
                    !running,
                    egui::TextEdit::singleline(&mut self.settings.flash_path)
                        .hint_text(self.settings.radio.flash_hint()),
                );
                if running {
                    if ui.button("Stop").clicked() {
                        self.stop();
                    }
                } else if ui.button("Start").clicked() {
                    let _ = self.settings.save(&self.settings_path);
                    self.start(ctx);
                }
                if ui
                    .add_enabled(running, egui::Button::new("Reset"))
                    .clicked()
                {
                    self.stop();
                    let _ = self.settings.save(&self.settings_path);
                    self.start(ctx);
                }
            });
            ui.horizontal(|ui| {
                ui.label("Clock:");
                for (label, speed) in [
                    ("Fastest", Speed::Fastest),
                    ("Real time (1x)", Speed::RealTime),
                    ("Faithful, flat out", Speed::Faithful),
                ] {
                    if ui.radio(self.settings.speed == speed, label).clicked() {
                        self.settings.speed = speed;
                        let _ = self.settings.save(&self.settings_path);
                        self.send(Input::SetSpeed(speed));
                    }
                }
            });
            // Read at Start, so a change applies from the next one.
            let switch_on = ui
                .checkbox(&mut self.settings.switch_on, "Switch the radio on at start")
                .on_hover_text(
                    "Holds POWER once for a radio that starts in standby, as a new IC-7300, IC-9700 or \
                     IC-7610 does. Turn off to test the radio's own power-on, or its POWER key.",
                );
            if switch_on.changed() {
                let _ = self.settings.save(&self.settings_path);
            }
            ui.horizontal(|ui| {
                ui.label("View:");
                let mut view = self.view();
                ui.radio_value(&mut view, View::Radio, "Radio");
                ui.radio_value(&mut view, View::Screen, "Screen only");
                if view != self.view() {
                    self.cli.view = None;
                    self.settings.view = view;
                    let _ = self.settings.save(&self.settings_path);
                }
                if view == View::Radio {
                    ui.label("Model file:");
                    let model = self.model();
                    let mut path = self.chosen_model(model);
                    let edit = ui.add(
                        egui::TextEdit::singleline(&mut path)
                            .hint_text(format!("optional: a {} .ihvm", model.label()))
                            .desired_width(220.0),
                    );
                    if edit.changed() {
                        self.cli.model = None;
                        *self.settings.model_path_mut(model) = path;
                    }
                    if edit.lost_focus() {
                        let _ = self.settings.save(&self.settings_path);
                    }
                }
            });
            if self.view() == View::Radio {
                let status = &self.radio_view.status;
                ui.label(panel::view::describe(status, self.model(), &self.radio_view.data));
                for why in &status.refused {
                    ui.colored_label(egui::Color32::from_rgb(200, 60, 60), format!("Not used: {why}"));
                }
                if let Some(e) = &self.radio_view.gpu_error {
                    ui.label(format!("Drawn without OpenGL ({e})"));
                }
            }
            ui.horizontal(|ui| {
                let changed = ui.checkbox(&mut self.settings.muted, "Mute").changed()
                    | ui.add(
                        egui::Slider::new(&mut self.settings.volume, 0.0..=1.0).text("Volume"),
                    )
                    .changed();
                if changed {
                    let _ = self.settings.save(&self.settings_path);
                    if let Some(session) = &self.session {
                        session.shared.audio.lock().unwrap().configure(
                            self.settings.muted,
                            self.settings.volume,
                            self.settings.speed,
                        );
                    }
                }
                if !self.settings.speed.paced() {
                    ui.label("Audio skipped: only the paced Real time clock plays it");
                }
            });
            if let Some(session) = &self.session {
                let underruns = {
                    let audio = session.shared.audio.lock().unwrap();
                    if let Some(error) = &audio.error {
                        ui.colored_label(egui::Color32::RED, error);
                    }
                    audio.underruns
                };
                let playing = self.settings.speed.paced() && !self.settings.muted;
                let now = self.started.elapsed().as_secs_f64();
                if self.starved.observe(now, underruns, worker::rtf(&session.shared), playing) {
                    ui.colored_label(egui::Color32::from_rgb(220, 150, 40), audio_buffer::Starved::NOTE);
                }
            }
            let model = self.model();
            ui.collapsing("Interfaces", |ui| {
                if self.interfaces.ui(ui, model, &mut self.settings.interfaces) {
                    let _ = self.settings.save(&self.settings_path);
                }
            });
            ui.collapsing("Receiver", |ui| {
                if self.receiver_panel.ui(ui, &mut self.settings.receiver, &self.receiver) {
                    let _ = self.settings.save(&self.settings_path);
                }
            });
            ui.add_space(4.0);
            ui.separator();
            ui.horizontal(|ui| {
                if let Some(session) = &self.session {
                    let guest_ns = session.shared.guest_ns.load(Ordering::Relaxed);
                    let status = match worker::rtf(&session.shared) {
                        Some(rtf) => pace::status_text(self.settings.speed, rtf),
                        None => "measuring...".into(),
                    };
                    let release = match &*session.shared.release.lock().unwrap() {
                        Some(r) => format!(" {} ({})", r.label(), emulator::tested::describe(&r.md5)),
                        None => String::new(),
                    };
                    ui.label(format!(
                        "Running {}{release} - guest {:.1} s - {status}",
                        session.model.label(),
                        guest_ns as f64 / 1e9
                    ));
                } else if let Some(e) = &self.last_error {
                    ui.colored_label(
                        egui::Color32::from_rgb(200, 60, 60),
                        format!("Stopped: {e}"),
                    );
                } else {
                    ui.label("Stopped.");
                }
            });
        });

        let model = self.model();
        let (lcd_w, lcd_h) = model.lcd_size();
        let pixels = self.session.as_ref().and_then(|s| s.shared.pixels.lock().unwrap().clone());
        if let Some(pixels) = &pixels {
            let image = ColorImage::from_rgba_unmultiplied([lcd_w, lcd_h], pixels);
            match &mut self.texture {
                Some(t) => t.set(image, TextureOptions::NEAREST),
                None => self.texture = Some(ctx.load_texture("lcd", image, TextureOptions::NEAREST)),
            }
        }
        let chosen = self.chosen_model(model);
        let body = self.view() == View::Radio
            && self.radio_view.find(model, &chosen, &self.settings.flash_path, self.starts, frame.gl().map(|g| &**g));
        egui::CentralPanel::default().show(ctx, |ui| {
            if body {
                self.radio(ui, frame, pixels.as_deref());
                return;
            }
            if self.settings.flash_path.trim().is_empty() && self.session.is_none() {
                ui.add_space(12.0);
                ui.label(no_firmware(self.settings.radio));
                return;
            }
            let Some(session) = &self.session else {
                ui.add_space(12.0);
                ui.label("Press Start.");
                return;
            };
            let tip = self.scope_tip(&session.shared);
            if let Some(texture) = &self.texture {
                let avail = ui.available_size();
                let aspect = lcd_w as f32 / lcd_h as f32;
                let size = if avail.x / avail.y > aspect {
                    egui::vec2(avail.y * aspect, avail.y)
                } else {
                    egui::vec2(avail.x, avail.x / aspect)
                };
                let response = ui.add(egui::Image::new(texture).fit_to_exact_size(size).sense(egui::Sense::click_and_drag()));
                if response.hovered() { self.wheel(ctx); }
                let rect = response.rect;
                self.receiver_overlay(ui, emulator::receiver::overlay::rect_corners(rect));
                let hovered_at = ctx.input(|i| i.pointer.interact_pos()).and_then(|p| {
                    touch::map((p.x - rect.left(), p.y - rect.top()), (rect.width(), rect.height()), (lcd_w as u32, lcd_h as u32))
                });
                if let Some(tip) = tip {
                    ui.label(tip);
                }
                if response.is_pointer_button_down_on() {
                    self.touching = true;
                    self.send(Input::Touch(hovered_at));
                } else if self.touching {
                    self.touching = false;
                    self.send(Input::Touch(None));
                }
            } else if session.shared.guest_ns.load(Ordering::Relaxed) > 3_000_000_000 {
                if let Some(note) = dark_screen(&session.shared, "the POWER button below") {
                    ui.add_space(12.0);
                    ui.label(note);
                }
            }

            ui.add_space(8.0);
            ui.separator();
            ui.label("Main dial — arrows, wheel over LCD/dial, or drag");
            ui.collapsing("Keyboard map", |ui| {
                ui.label("Shortcuts pause while typing a firmware path. Hold a key for a long press.");
                for (key, id) in keyboard::bindings(model.tables()) {
                    ui.label(format!("{key}: {}", model.tables().keys[id]));
                }
            });
            let dial = ui.add(egui::Label::new("drag left/right").sense(egui::Sense::drag()).selectable(false));
            if dial.hovered() { self.wheel(ctx); }
            if dial.dragged() {
                self.dial_remainder += dial.drag_delta().x / 6.0;
                let whole = self.dial_remainder.trunc() as i32;
                if whole != 0 {
                    self.dial_remainder -= whole as f32;
                    self.send(Input::Turn(model.main_dial(), whole));
                }
            }

            ui.add_space(8.0);
            ui.separator();
            egui::ScrollArea::vertical().show(ui, |ui| {
                ui.horizontal_wrapped(|ui| {
                    for (id, name) in model.tables().keys.iter().enumerate() {
                        let r = ui.add(egui::Button::new(*name).sense(egui::Sense::click_and_drag()));
                        if let Some((id, down)) = self.panel_state.mouse(id, r.is_pointer_button_down_on()) {
                            self.send(Input::Key(id, down));
                        }
                    }
                });
            });
        });

        // The worker wakes us on every frame it produces; a steady
        // repaint here too keeps the status line's elapsed time moving
        // even on a guest second with nothing new to draw.
        ctx.request_repaint_after(std::time::Duration::from_millis(100));
    }
}

/// What the window says before there is any firmware to run.
fn no_firmware(model: Model) -> String {
    format!(
        "Download the {} firmware update from Icom's website and drop the .zip here \
         (or type its path above), then press Start. Nothing of Icom's ships in this app.",
        model.label()
    )
}

/// What to say about a screen still dark three guest seconds in. A radio
/// started from a new (blank) EEPROM comes up switched off, as a new radio
/// does when it is first connected to power: the IC-7300, IC-9700 and
/// IC-7610 wait for POWER, then fill the EEPROM with their own defaults.
/// The app holds POWER for them (worker::SwitchOn) unless told not to, so
/// the note says which: saying so beats a black window that looks like a
/// hang. Nothing while it is still watching for standby, which is boot.
fn dark_screen(shared: &Shared, power: &str) -> Option<String> {
    match shared.switch_on.load(Ordering::Relaxed) {
        worker::switch_on::WATCH => None,
        worker::switch_on::PRESSED => Some(
            "Switching the radio on: it was in standby, so the app held its POWER key, as you would. \
             The screen comes on within half a minute."
                .into(),
        ),
        _ => Some(format!(
            "The screen is dark: the radio is probably switched off, as a new radio is. \
             Hold {power} for a second to switch it on."
        )),
    }
}

fn keyboard_key(key: egui::Key) -> Option<keyboard::Key> {
    use keyboard::Key as K;
    Some(match key {
        egui::Key::ArrowUp => K::Up,
        egui::Key::ArrowDown => K::Down,
        egui::Key::ArrowLeft => K::Left,
        egui::Key::ArrowRight => K::Right,
        egui::Key::M => K::M,
        egui::Key::F => K::F,
        egui::Key::S => K::S,
        egui::Key::Q => K::Q,
        egui::Key::Escape => K::Escape,
        egui::Key::Enter => K::Enter,
        egui::Key::R => K::R,
        egui::Key::C => K::C,
        egui::Key::L => K::L,
        egui::Key::T => K::T,
        egui::Key::N => K::N,
        egui::Key::B => K::B,
        egui::Key::X => K::X,
        _ => return None,
    })
}
