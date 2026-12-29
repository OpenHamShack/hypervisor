//! The radio's body round its live screen, worked with the mouse: the
//! Pi's 3D radio (milestone 3) brought to the PC window.
//!
//! What is shared with the Pi, unchanged: the model file and its reader
//! (radio3d), the draws, textures and light made from it and the fixed
//! face-on camera (gfx3d::model, gfx3d::motion), each radio's generated
//! control table (radios/<radio>/src/model.rs), and the picking and pointer
//! gestures that turn a press, a drag or a wheel notch on a control into
//! fpctl lines (input::pick, input::gesture). The radio therefore cannot
//! tell this window from a mouse on the Pi: both send it the same lines.
//!
//! What is the PC's own: the GPU work (gl.rs, an OpenGL pass into a
//! texture egui draws; soft.rs, the same scene on the CPU for a renderer
//! with no OpenGL, which is Windows' Direct3D fallback), and turning those
//! fpctl lines into the worker's inputs (`input_for`) instead of a queue to
//! the Pi's core 0. gfx3d's frame loop itself (renderer::run) is not used:
//! it is the Pi's bare-metal display loop - tile binning, double-buffered
//! scan-out, a dedicated core - and every part of it worth sharing is in
//! the functions above, which it calls too.
//!
//! The camera never moves, as on the Pi (motion::face_on): straight at
//! the front panel, framed to fill the view, so the legends read, the LCD
//! is square to the viewer and a click lands where it looks as if it does.
pub mod gl;
pub mod scene;
pub mod soft;
pub mod source;
pub mod view;

use crate::radio::Model;
use crate::worker::Input;
use gfx3d::math::{self, Mat4};
use input::gesture::{Gestures, Sample};
use input::pick;
use parts::fpctl::{Kind as FpKind, Tables};
use radio3d::panel::{Control, Kind, LedSurface, Screen};
use scene::Scene;

/// A radio's generated control table: which node is which fpctl control,
/// how it moves and where it is picked, and where the LCD is.
#[derive(Clone, Copy)]
pub struct Table {
    pub controls: &'static [Control],
    pub screen: &'static Screen,
    pub leds: &'static [LedSurface],
}

pub fn table(model: Model) -> Table {
    match model {
        Model::Ic705 => Table { controls: &ic705::model::CONTROLS, screen: &ic705::model::SCREEN, leds: &[] },
        Model::Ic7300 => Table { controls: &ic7300::model::CONTROLS, screen: &ic7300::model::SCREEN, leds: &ic7300::LED_SURFACES },
        Model::Ic9700 => Table { controls: &ic9700::model::CONTROLS, screen: &ic9700::model::SCREEN, leds: &[] },
        Model::Ic7610 => Table { controls: &ic7610::model::CONTROLS, screen: &ic7610::model::SCREEN, leds: &[] },
    }
}

/// The background behind the radio: the Pi's.
pub const CLEAR: [u8; 3] = [0x1a, 0x1d, 0x22];

/// The face-on camera for a `w` x `h` view of a model with `bounds`: GL
/// clip space from model space, as the Pi computes it.
pub fn camera(bounds: ([f32; 3], [f32; 3]), size: (f32, f32)) -> Mat4 {
    let (p, v) = gfx3d::motion::face_on(bounds, size.0.max(1.0) / size.1.max(1.0));
    math::mul(&p, &v)
}

/// One fpctl line from the gestures, as the worker's input. The gestures
/// write only these verbs (crates/input/src/gesture.rs): key, press, enc,
/// pot, touch, release and tap. Anything else, or a name the radio does
/// not have, is None.
pub fn input_for(tables: &Tables, line: &str) -> Option<Input> {
    let words: Vec<&str> = line.split_ascii_whitespace().collect();
    let name = words.get(1).copied().unwrap_or("");
    let arg = |i: usize| words.get(i).and_then(|s| s.parse::<i64>().ok());
    Some(match *words.first()? {
        "key" => Input::Key(tables.lookup(FpKind::Key, name)?, arg(2)? != 0),
        // `press K` alone is fpctl's default, 300 ms.
        "press" => Input::Press { id: tables.lookup(FpKind::Key, name)?, ms: arg(2).unwrap_or(300).clamp(1, 60_000) as u32 },
        "enc" => Input::Turn(tables.lookup(FpKind::Encoder, name)?, arg(2)? as i32),
        "pot" => Input::Pot(tables.lookup(FpKind::Pot, name)?, arg(2)?.clamp(0, 255) as u8),
        "touch" => Input::Touch(Some((arg(1)? as i32, arg(2)? as i32))),
        "release" => Input::Touch(None),
        "tap" => Input::Tap { at: (arg(1)? as i32, arg(2)? as i32), ms: arg(3).unwrap_or(150).clamp(1, 60_000) as u32 },
        _ => return None,
    })
}

/// A control's name as the window shows it: fpctl's, spaced.
pub fn label(c: &Control) -> String {
    let name = c.name.replace("DELTA_", "Δ").replace('_', " ");
    match c.kind {
        Kind::Encoder | Kind::Pot => format!("{name}: scroll, or drag round it, to turn"),
        Kind::Touch => "Touch screen".into(),
        Kind::Key => name,
    }
}

/// A node a control moves, and the controls that move it (the Pi
/// renderer's `Moving`, which is private to its frame loop).
#[derive(Clone, Copy, Debug)]
struct Moving {
    node: usize,
    turn: Option<usize>,
    push: [Option<usize>; 2],
    /// The angle the node's vertices were last lit for.
    lit: f32,
}

/// A moving node as it is to be drawn this frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Pose {
    pub node: usize,
    pub angle: f32,
    pub pushed: bool,
}

impl Pose {
    /// The node's own matrix (model space to model space).
    pub fn matrix(&self, scene: &Scene) -> Mat4 {
        let n = &scene.nodes[self.node];
        gfx3d::motion::node_matrix(n.pivot, n.axis, self.angle, if self.pushed { n.travel } else { 0.0 })
    }
}

/// One radio's panel in the window: its model, and the pointer on it.
pub struct Panel {
    pub model: Model,
    pub table: Table,
    pub scene: Scene,
    pub origin: source::Origin,
    gestures: Gestures<'static>,
    moving: Vec<Moving>,
    epoch: std::time::Instant,
    /// The scene's light changed since a renderer last took it: which
    /// vertex ranges.
    relit: Vec<std::ops::Range<usize>>,
}

impl Panel {
    pub fn new(model: Model, bytes: &[u8], origin: source::Origin) -> Result<Panel, String> {
        Panel::with_table(model, table(model), bytes, origin)
    }

    /// With a control table other than the radio's own (the tests' model).
    pub fn with_table(model: Model, table: Table, bytes: &[u8], origin: source::Origin) -> Result<Panel, String> {
        let scene = Scene::build(bytes, &table)?;
        let mut moving: Vec<Moving> = Vec::new();
        for (i, c) in table.controls.iter().enumerate() {
            let n = c.node as usize;
            if n == 0 || n >= scene.nodes.len() || c.kind == Kind::Touch {
                continue;
            }
            let mv = match moving.iter().position(|m| m.node == n) {
                Some(k) => &mut moving[k],
                None => {
                    moving.push(Moving { node: n, turn: None, push: [None; 2], lit: 0.0 });
                    moving.last_mut().unwrap()
                }
            };
            match c.kind {
                Kind::Encoder | Kind::Pot => mv.turn = Some(i),
                _ => {
                    if let Some(s) = mv.push.iter_mut().find(|s| s.is_none()) {
                        *s = Some(i);
                    }
                }
            }
        }
        Ok(Panel {
            model,
            table,
            scene,
            origin,
            gestures: Gestures::new(table.controls, table.screen),
            moving,
            epoch: std::time::Instant::now(),
            relit: Vec::new(),
        })
    }

    pub fn camera(&self, size: (f32, f32)) -> Mat4 {
        camera(self.scene.bounds, size)
    }

    /// The radio's own pot values, which a knob is drawn at and a drag
    /// starts from.
    pub fn seed(&mut self, pots: &[Option<u8>]) {
        for (i, c) in self.table.controls.iter().enumerate() {
            if c.kind == Kind::Pot
                && let Some(Some(v)) = pots.get(c.id as usize) {
                self.gestures.seed_pot(i, *v);
            }
        }
    }

    /// One frame of the pointer at `s` (in the view's pixels, the view
    /// `size`), at wall time `now_ms`: the worker's inputs it makes.
    pub fn pointer(&mut self, now_ms: u64, s: &Sample, size: (f32, f32), tables: &Tables) -> Vec<Input> {
        let clip = self.camera(size);
        let ray = pick::ray(&clip, (s.x, s.y), (size.0 as u32, size.1 as u32));
        self.gestures.frame(now_ms, s, ray.as_ref());
        let mut out = Vec::new();
        self.gestures.flush(|line| {
            if let Some(i) = std::str::from_utf8(line).ok().and_then(|l| input_for(tables, l)) {
                out.push(i);
            }
            true
        });
        out
    }

    /// Milliseconds since the panel was made: the gestures' clock.
    pub fn now_ms(&self) -> u64 {
        self.epoch.elapsed().as_millis() as u64
    }

    /// The control under view point `at`, if any.
    pub fn hover(&self, at: (f32, f32), size: (f32, f32)) -> Option<pick::Hit> {
        let ray = pick::ray(&self.camera(size), at, (size.0 as u32, size.1 as u32));
        self.gestures.hover(ray.as_ref())
    }

    /// Every moving node's pose: turned to the counts sent or the pot's
    /// value, pushed while a gesture holds it or `key_down` says the
    /// radio's key is down (the keyboard). Relights a knob whose angle
    /// changed.
    pub fn poses(&mut self, key_down: impl Fn(usize) -> bool) -> Vec<Pose> {
        let mut out = Vec::with_capacity(self.moving.len());
        for k in 0..self.moving.len() {
            let mv = self.moving[k];
            let angle = mv.turn.map_or(0.0, |i| self.gestures.angle(i));
            let pushed = mv.push.iter().flatten().any(|&i| {
                self.gestures.held(i) || key_down(self.table.controls[i].id as usize)
            });
            if angle != mv.lit {
                let ranges = self.scene.relight(mv.node, angle).to_vec();
                self.relit.extend(ranges);
                self.moving[k].lit = angle;
            }
            out.push(Pose { node: mv.node, angle, pushed });
        }
        out
    }

    /// The vertex ranges relit since the last call, for a renderer that
    /// keeps the light in GPU memory.
    pub fn take_relit(&mut self) -> Vec<std::ops::Range<usize>> {
        std::mem::take(&mut self.relit)
    }

    /// Where control `i` is in the view, for its highlight: a knob's
    /// centre and radius, or a key's outline, in view pixels.
    pub fn outline(&self, i: usize, size: (f32, f32)) -> Option<Outline> {
        let c = &self.table.controls[i];
        let clip = self.camera(size);
        let px = (size.0 as u32, size.1 as u32);
        let at = |p: [f32; 3]| pick::project(&clip, p, px);
        match c.kind {
            Kind::Encoder | Kind::Pot if c.r_out > 0.0 => {
                // Every knob's axis is the panel's normal (+Z), as the face-on
                // camera looks along it.
                let top = [c.pivot[0], c.pivot[1], c.max[2]];
                let centre = at(top)?;
                let edge = at([top[0] + c.r_out, top[1], top[2]])?;
                let inner = at([top[0] + c.r_in, top[1], top[2]])?;
                Some(Outline::Ring { centre, outer: edge.0 - centre.0, inner: inner.0 - centre.0 })
            }
            Kind::Touch => {
                let s = self.table.screen;
                Some(Outline::Quad([at(s.corners[0])?, at(s.corners[1])?, at(s.corners[2])?, at(s.corners[3])?]))
            }
            _ => {
                let z = c.max[2];
                Some(Outline::Quad([
                    at([c.min[0], c.max[1], z])?,
                    at([c.max[0], c.max[1], z])?,
                    at([c.max[0], c.min[1], z])?,
                    at([c.min[0], c.min[1], z])?,
                ]))
            }
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Outline {
    Ring { centre: (f32, f32), outer: f32, inner: f32 },
    Quad([(f32, f32); 4]),
}

#[cfg(test)]
pub(crate) mod testmodel;
#[cfg(test)]
mod tests;
#[cfg(test)]
mod e2e;
