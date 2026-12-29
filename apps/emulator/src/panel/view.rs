//! The radio's body in the window: finding the model, drawing it with the
//! GPU or the CPU, and turning egui's pointer into the panel's samples.
//!
//! Everything here is the window's; what the pointer means and how the
//! radio is drawn are in mod.rs, gl.rs and soft.rs, which know nothing of
//! egui beyond the GL context.
use super::{Outline, Panel, Pose, gl, label, scene, soft, source, table};
use crate::keyboard::Wheel;
use crate::radio::Model;
use crate::worker::Input;
use eframe::egui::{self, Color32, Pos2, Rect, Sense, Stroke, TextureHandle, TextureOptions};
use input::gesture::Sample;
use radio3d::leds::Leds;
use radio3d::panel::Kind;
use std::path::Path;

/// Where the model came from, or why there is none: the window's status.
#[derive(Clone, Debug, Default)]
pub struct Status {
    pub origin: Option<source::Origin>,
    pub refused: Vec<String>,
}

/// What a search is for; a change in any of it searches again.
#[derive(Clone, PartialEq)]
struct Wanted {
    model: Model,
    chosen: String,
    firmware: String,
    generation: u32,
}

/// The CPU's last picture, kept until something on it changes.
struct Soft {
    texture: TextureHandle,
    drawn: (u32, u32, Vec<Pose>, Leds),
}

/// The GPU's resources, made on the first frame with a model.
struct Gpu {
    gl: gl::Gl,
    texture: egui::TextureId,
}

/// One frame's inputs from the rest of the window.
pub struct Frame<'a> {
    /// The radio's LCD, RGBA at its own size, once it has drawn one.
    pub lcd: Option<&'a [u8]>,
    /// The same, as egui's texture, for the CPU path (drawn over the body).
    pub lcd_texture: Option<&'a TextureHandle>,
    /// The radio's own pot values (worker::PanelState).
    pub pots: &'a [Option<u8>],
    pub leds: Leds,
    /// Whether a key is held by the keyboard or the panel, to draw it in.
    pub key_down: &'a dyn Fn(usize) -> bool,
    /// Draw on the CPU even where there is OpenGL (--software-panel).
    pub force_software: bool,
}

#[derive(Default)]
pub struct View {
    panel: Option<Panel>,
    wanted: Option<Wanted>,
    pub status: Status,
    gpu: Option<Gpu>,
    /// The GPU path failed once: the CPU draws from then on, and this says why.
    pub gpu_error: Option<String>,
    soft: Option<Soft>,
    wheel: Wheel,
    /// The data folder the search looks in (firmware::data_dir).
    pub data: std::path::PathBuf,
    /// Where the last `show` put the LCD, in window points: top left, top
    /// right, bottom right, bottom left. For drawing over the screen
    /// (receiver::overlay) whichever of the GPU and CPU drew the body.
    pub lcd_quad: Option<[Pos2; 4]>,
}

impl View {
    pub fn new(data: std::path::PathBuf) -> View {
        View { data, ..View::default() }
    }

    /// Look for `model`'s body again if what is wanted changed: a different
    /// radio, chosen file or firmware path, or a new `generation` (each
    /// Start, so a file put in the data folder is found without a restart).
    /// Returns whether there is one to show. The GL resources of a model
    /// given up are freed with `gl`.
    pub fn find(&mut self, model: Model, chosen: &str, firmware: &str, generation: u32, gl: Option<&eframe::glow::Context>) -> bool {
        let wanted = Wanted { model, chosen: chosen.into(), firmware: firmware.into(), generation };
        if self.wanted.as_ref() == Some(&wanted) {
            return self.panel.is_some();
        }
        self.wanted = Some(wanted);
        self.release(gl);
        let t = table(model);
        let found = source::find(model, &source::candidates(model, chosen, firmware, &self.data), |b| scene::check(b, &t));
        self.status = Status { origin: None, refused: found.refused };
        if let Some((origin, bytes)) = found.model {
            match Panel::new(model, &bytes, origin.clone()) {
                Ok(p) => {
                    self.panel = Some(p);
                    self.status.origin = Some(origin);
                }
                Err(e) => self.status.refused.push(format!("{origin}: {e}")),
            }
        }
        self.panel.is_some()
    }

    /// Free what the GPU holds (on a model change, and when the window closes).
    pub fn release(&mut self, gl: Option<&eframe::glow::Context>) {
        if let (Some(g), Some(gl)) = (self.gpu.take(), gl) {
            g.gl.destroy(gl);
        }
        self.panel = None;
        self.soft = None;
    }

    /// Draw the radio filling `ui`'s space and work its controls with the
    /// pointer; returns what the radio should be sent. Call only after
    /// `find` said there is a body to show.
    pub fn show(&mut self, ui: &mut egui::Ui, eframe: &mut eframe::Frame, f: Frame) -> Vec<Input> {
        self.lcd_quad = None;
        let Some(panel) = self.panel.as_mut() else { return Vec::new() };
        let (rect, response) = ui.allocate_exact_size(ui.available_size(), Sense::click_and_drag());
        let size = (rect.width().max(1.0), rect.height().max(1.0));
        let ppp = ui.ctx().pixels_per_point();
        let px = ((size.0 * ppp).round() as u32, (size.1 * ppp).round() as u32);
        let tables = panel.model.tables();

        // The pointer, in the view's points. Down only for a press that
        // began on the radio, so a drag in from the controls above turns
        // nothing; but a knob held keeps turning when the pointer leaves.
        let (pos, presses) = ui.input(|i| {
            let presses = i.events.iter().filter(|e| matches!(e,
                egui::Event::PointerButton { pos, button: egui::PointerButton::Primary, pressed: true, .. } if rect.contains(*pos))).count();
            (i.pointer.latest_pos(), presses as u32)
        });
        let down = response.is_pointer_button_down_on();
        let at = pos.map_or((-1.0, -1.0), |p| (p.x - rect.left(), p.y - rect.top()));
        let mut wheel = if response.hovered() { self.wheel.turn(ui.input(|i| i.raw_scroll_delta.y)) } else { 0 };
        let hovered = panel.hover(at, size);
        let mut out = Vec::new();
        // The wheel over the LCD tunes, as it did over the bare screen:
        // the dial is the knob a user means when pointing at the frequency.
        if wheel != 0 && hovered.is_some_and(|h| panel.table.controls[h.control].kind == Kind::Touch) {
            out.push(Input::Turn(panel.model.main_dial(), wheel));
            wheel = 0;
        }
        let sample = Sample { x: at.0, y: at.1, down, wheel, presses, present: response.hovered() || down, touch: false };
        out.extend(panel.pointer(panel.now_ms(), &sample, size, tables));
        panel.seed(f.pots);
        let poses = panel.poses(f.key_down);
        let clip = panel.camera((px.0 as f32, px.1 as f32));
        let corner = |p: [f32; 3]| input::pick::project(&clip, p, px).map(|(x, y)| rect.min + egui::vec2(x / ppp, y / ppp));
        let c = panel.table.screen.corners;
        self.lcd_quad = match (corner(c[0]), corner(c[1]), corner(c[2]), corner(c[3])) {
            (Some(a), Some(b), Some(cc), Some(d)) => Some([a, b, cc, d]),
            _ => None,
        };

        // The GPU first; the CPU where there is none (Direct3D) or it failed.
        let gl = eframe.gl().cloned().filter(|_| !f.force_software && self.gpu_error.is_none());
        let mut drawn_by_gpu = false;
        if let Some(gl) = gl {
            if self.gpu.is_none() {
                let s = panel.table.screen.pixels;
                match gl::Gl::new(&gl, &panel.scene, (s.0 as u32, s.1 as u32)) {
                    Ok(g) => {
                        let texture = eframe.register_native_glow_texture(g.target());
                        self.gpu = Some(Gpu { gl: g, texture });
                    }
                    Err(e) => self.gpu_error = Some(e),
                }
            }
            if let Some(g) = self.gpu.as_mut() {
                let relit = panel.take_relit();
                g.gl.relit(&gl, &panel.scene, &relit);
                if let Some(lcd) = f.lcd {
                    g.gl.set_lcd(&gl, lcd);
                }
                match g.gl.render(&gl, &panel.scene, &clip, &poses, f.leds, px) {
                    Ok(()) => {
                        // GL's rows run bottom up: show it flipped.
                        let uv = Rect::from_min_max(egui::pos2(0.0, 1.0), egui::pos2(1.0, 0.0));
                        ui.painter().image(g.texture, rect, uv, Color32::WHITE);
                        drawn_by_gpu = true;
                    }
                    Err(e) => self.gpu_error = Some(e),
                }
            }
        }
        if !drawn_by_gpu {
            panel.take_relit();
            let key = (px.0, px.1, poses.clone(), f.leds);
            if self.soft.as_ref().is_none_or(|s| s.drawn != key) {
                let rgba = soft::render(&panel.scene, &clip, &poses, f.leds, px.0 as usize, px.1 as usize);
                let image = egui::ColorImage::from_rgba_unmultiplied([px.0 as usize, px.1 as usize], &rgba);
                match self.soft.as_mut() {
                    Some(s) => {
                        s.texture.set(image, TextureOptions::LINEAR);
                        s.drawn = key;
                    }
                    None => self.soft = Some(Soft { texture: ui.ctx().load_texture("radio", image, TextureOptions::LINEAR), drawn: key }),
                }
            }
            let s = self.soft.as_ref().unwrap();
            let uv = Rect::from_min_max(egui::pos2(0.0, 0.0), egui::pos2(1.0, 1.0));
            ui.painter().image(s.texture.id(), rect, uv, Color32::WHITE);
            // The live LCD over the body's black screen. The screen faces
            // the camera square on, so its four corners and a flat quad
            // between them are exact.
            if let Some(lcd) = f.lcd_texture {
                let at = |p: [f32; 3]| input::pick::project(&clip, p, px).map(|(x, y)| rect.min + egui::vec2(x / ppp, y / ppp));
                let c = panel.table.screen.corners;
                if let (Some(a), Some(b), Some(cc), Some(d)) = (at(c[0]), at(c[1]), at(c[2]), at(c[3])) {
                    let mut mesh = egui::Mesh::with_texture(lcd.id());
                    for (p, uv) in [(a, (0.0, 0.0)), (b, (1.0, 0.0)), (cc, (1.0, 1.0)), (d, (0.0, 1.0))] {
                        mesh.vertices.push(egui::epaint::Vertex { pos: p, uv: egui::pos2(uv.0, uv.1), color: Color32::WHITE });
                    }
                    mesh.indices.extend([0, 1, 2, 0, 2, 3]);
                    ui.painter().add(egui::Shape::mesh(mesh));
                }
            }
        }

        // The control under the pointer, outlined and named.
        if let Some(h) = hovered {
            let c = &panel.table.controls[h.control];
            let stroke = Stroke::new(1.5_f32, Color32::from_rgba_unmultiplied(255, 210, 90, 200));
            let p = |xy: (f32, f32)| Pos2::new(rect.left() + xy.0, rect.top() + xy.1);
            match panel.outline(h.control, size) {
                Some(Outline::Ring { centre, outer, inner }) => {
                    ui.painter().circle_stroke(p(centre), outer, stroke);
                    if inner > 0.5 {
                        ui.painter().circle_stroke(p(centre), inner, stroke);
                    }
                }
                // The screen is not outlined: it is plain where it is, and
                // a frame round it would sit over the picture.
                Some(Outline::Quad(q)) if c.kind != Kind::Touch => {
                    ui.painter().add(egui::Shape::closed_line(q.iter().map(|&xy| p(xy)).collect(), stroke));
                }
                _ => {}
            }
            if !down {
                response.on_hover_text_at_pointer(label(c));
            }
        }
        out
    }
}

/// What the window says about the model: where it came from, or where to
/// put one.
pub fn describe(status: &Status, model: Model, data: &Path) -> String {
    match &status.origin {
        Some(o) => format!("{} body: {o}", model.label()),
        None => format!(
            "No {} body: choose a model file, or put {} beside the firmware or in {}",
            model.label(),
            source::file_name(model),
            data.display()
        ),
    }
}
