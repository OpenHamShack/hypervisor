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
use emulator::{audio_buffer, cli, keyboard, pace, radio::Model, settings, touch, worker};

use eframe::egui::{self, ColorImage, TextureHandle, TextureOptions};
use pace::Speed;
use settings::Settings;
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
}

impl App {
    fn new(cli: cli::Options) -> Self {
        let settings_path = Settings::path();
        Self {
            settings: Settings::load(&settings_path),
            settings_path,
            session: None,
            texture: None,
            panel_state: keyboard::PanelState::default(),
            dial_remainder: 0.0,
            wheel: keyboard::Wheel::default(),
            touching: false,
            last_error: None,
            cli,
        }
    }

    fn start(&mut self, ctx: &egui::Context) {
        self.last_error = None;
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
        let (tx, rx) = std::sync::mpsc::channel();
        let flash = PathBuf::from(self.settings.flash_path.trim());
        let speed = self.settings.speed;
        let model = self.settings.radio;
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

    fn send(&self, input: Input) {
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
    fn update(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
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
                if let Some(error) = &session.shared.audio.lock().unwrap().error {
                    ui.colored_label(egui::Color32::RED, error);
                }
            }
            // The 7300 and 9700 speakers are wired but have no receive
            // signal to play without an RF source (notes/speaker-pchost.md);
            // the 7610's paired boards have no sink in this app yet.
            if matches!(self.model(), Model::Ic7610) && !self.settings.muted {
                ui.label("The IC-7610 has no speaker output in this app yet");
            }
            ui.add_space(4.0);
            ui.separator();
            ui.horizontal(|ui| {
                if let Some(session) = &self.session {
                    let guest_ns = session.shared.guest_ns.load(Ordering::Relaxed);
                    let status = match worker::rtf(&session.shared) {
                        Some(rtf) => pace::status_text(self.settings.speed, rtf),
                        None => "measuring...".into(),
                    };
                    ui.label(format!(
                        "Running {} - guest {:.1} s - {status}",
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
        egui::CentralPanel::default().show(ctx, |ui| {
            if self.settings.flash_path.trim().is_empty() && self.session.is_none() {
                ui.add_space(12.0);
                ui.label("Bring your own firmware: pick a flash dump above, nothing of Icom's ships in this app.");
                return;
            }
            let Some(session) = &self.session else {
                ui.add_space(12.0);
                ui.label("Press Start.");
                return;
            };
            if let Some(pixels) = session.shared.pixels.lock().unwrap().clone() {
                let image = ColorImage::from_rgba_unmultiplied([lcd_w, lcd_h], &pixels);
                match &mut self.texture {
                    Some(t) => t.set(image, TextureOptions::NEAREST),
                    None => self.texture = Some(ctx.load_texture("lcd", image, TextureOptions::NEAREST)),
                }
            }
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
                let hovered_at = ctx.input(|i| i.pointer.interact_pos()).and_then(|p| {
                    touch::map((p.x - rect.left(), p.y - rect.top()), (rect.width(), rect.height()), (lcd_w as u32, lcd_h as u32))
                });
                if response.is_pointer_button_down_on() {
                    self.touching = true;
                    self.send(Input::Touch(hovered_at));
                } else if self.touching {
                    self.touching = false;
                    self.send(Input::Touch(None));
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
