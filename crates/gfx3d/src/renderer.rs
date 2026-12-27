//! The renderer: the program the renderer's core runs, whichever GPU it
//! drives.
//!
//! Set up once - power the GPU, put the shaders, meshes, textures, shader
//! state records and control lists in GPU memory - then, every frame:
//! convert the guest's LCD into its texture, write the camera's matrix,
//! bin if anything moved, render the tiles that changed (damage.rs) into
//! a frame buffer the display is not using, and put it on the display.
//! Paced by the display: a frame is not started until the last one has
//! been taken, so it runs at the refresh rate at most and leaves the GPU,
//! the memory bus and the guest's core alone the rest of the time.
//!
//! Everything here is the same on both Pis. What differs - the register
//! sequences, the control lists and shader records, texture layouts,
//! the display - is behind `Gpu`, implemented by host/bcm2710-gfx for the
//! Zero 2 W's V3D 2.1 and host/bcm2711-gfx for the Pi 400's V3D 4.2. The
//! loop is the Zero's (render.rs at 4d991fa) moved here unchanged in what
//! it asks of the GPU and in what order, which golden.rs in bcm2710-gfx
//! holds the Zero to.

use crate::damage::{self, Damage, Rect, Tiles};
use crate::model::{self, Draw, Textures, Upload};
use crate::share::{self, STATS};
use crate::texel::Utiles;
use crate::{compose, math, motion, scene, time};
use core::sync::atomic::Ordering::Relaxed;
use input::gesture::Gestures;
use input::pointer::{Script, Shared, Source, Step};
use radio3d::panel::{Control, Kind, Screen};

/// Where the renderer's lines go: the host's whole-line UART print, set
/// by the backend before `run`.
static SAY: core::sync::atomic::AtomicUsize = core::sync::atomic::AtomicUsize::new(0);

pub fn set_say(f: fn(core::fmt::Arguments)) {
    SAY.store(f as usize, Relaxed);
}

pub fn say(args: core::fmt::Arguments) {
    let f = SAY.load(Relaxed);
    if f != 0 {
        let f: fn(core::fmt::Arguments) = unsafe { core::mem::transmute(f) };
        f(args);
    }
}

macro_rules! say {
    ($($arg:tt)*) => {{ $crate::renderer::say(format_args!($($arg)*)); }};
}

/// The LCD's size when the radio's panel does not give one (the test
/// scene): the IC-7300's.
pub const LCD_DEFAULT: (u32, u32) = (480, 272);

/// Frames drawn before the statistics start: each frame buffer's first,
/// which is the whole frame (nothing in it yet), and which the display
/// may take a refresh late. Their times are reported on their own.
const WARM_UP: u64 = 3;

const EMPTY: compose::Layer = compose::Layer { pa: 0, stride: 0, w: 0, h: 0, format: compose::Format::Rgb565, blend: false, x: 0, y: 0, #[cfg(not(feature = "ic7610-display"))] swap: 6, #[cfg(not(feature = "ic7610-display"))] alpha: None, palette: 0, #[cfg(feature = "ic7610-display")] chroma_key: None };

/// Slow frames described on the console, at most.
const SLOW_REPORTS: u32 = 5;

/// A GPU pass that takes longer than this has hung.
const GPU_TIMEOUT_MS: u64 = 500;
/// Give up after this many GPU failures in a row.
const MAX_FAILURES: u32 = 3;

/// The background behind the radio.
pub const CLEAR_COLOUR: u32 = 0xff1a_1d22;

/// Vertex uniform blocks a renderer has at most: one per asset node.
pub const MAX_NODES: usize = 64;

/// The radio's model (IHVMDL01) as the payload carried it, if it did.
static MODEL: core::sync::atomic::AtomicUsize = core::sync::atomic::AtomicUsize::new(0);
static MODEL_LEN: core::sync::atomic::AtomicUsize = core::sync::atomic::AtomicUsize::new(0);

/// The radio's controls, which the pointer works and the renderer moves:
/// its generated table (radios/<radio>/src/model.rs), and a scripted
/// pointer to play instead of the shared one (hv's `demo-input`).
#[derive(Clone, Copy)]
pub struct Panel {
    pub controls: &'static [Control],
    pub screen: &'static Screen,
    pub leds: &'static [radio3d::panel::LedSurface],
    pub script: Option<&'static [Step]>,
}

/// Written by core 0 before the renderer's core starts, read by it only
/// after.
static mut PANEL: Option<Panel> = None;

/// What the renderer will draw: `model` (the radio's asset) or, without
/// one, the test scene, with `panel`'s controls moving and answering the
/// pointer. Core 0 calls it (through the backend's `start`) before the
/// renderer's core is released.
#[allow(static_mut_refs)]
pub fn configure(model: Option<&'static [u8]>, panel: Option<Panel>) {
    STATS.state.store(1, Relaxed);
    if let Some(m) = model {
        MODEL_LEN.store(m.len(), Relaxed);
        MODEL.store(m.as_ptr() as usize, Relaxed);
    }
    unsafe { PANEL = panel };
}

/// What `Gpu::open` found: the size rendered at and the display's.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Opened {
    pub size: (u16, u16),
    pub output: (u32, u32),
}

/// One GPU and display, as the renderer drives them. Every call is from
/// the renderer's core, in the order `run` makes them; the GPU memory is
/// the backend's own and stays put for the program's life.
pub trait Gpu {
    type Error: Copy;
    /// The LCD texture's layout.
    type Lcd: Utiles;
    type Tex: Textures;

    /// The display's size, and the size to render at; None with no
    /// display running.
    fn output(&mut self) -> Option<Opened>;
    /// Power the GPU, clear its memory, put the shaders in, and make the
    /// LCD's two textures for a `lcd`-sized screen. Prints what it found.
    fn open(&mut self, size: (u16, u16), lcd: (u32, u32)) -> Result<(), &'static str>;
    /// The LCD texture's layout, its texture `k` (0 or 1), and the two
    /// uniform words a draw samples texture `k` with.
    fn lcd_layout(&self) -> Self::Lcd;
    fn lcd_texture(&mut self, k: usize) -> &'static mut [u32];
    fn lcd_words(&self, k: usize) -> [u32; 2];
    /// Where the model's geometry and textures go.
    fn upload(&mut self) -> Upload<'static, Self::Tex>;
    /// The draws' shader state, uniforms and the binning list, each draw
    /// reading node `node_of[i]`'s vertex uniforms. Returns the frame's
    /// tiles across and down.
    fn prepare(&mut self, draws: &[Draw], node_of: &[u8], nodes: usize) -> Result<(u8, u8), &'static str>;
    /// The GPU's own last step from GL clip space to what its vertex
    /// shader takes, multiplied into every node's matrix.
    fn screen_matrix(&self) -> math::Mat4;
    /// Node `node`'s vertex uniforms: its matrix `m` (screen times clip
    /// times the node's own).
    fn node_uniforms(&mut self, node: usize, m: &math::Mat4);
    /// The texture draw `draw` samples, as `lcd_words` gave it.
    fn draw_texture(&mut self, draw: usize, words: [u32; 2]);
    /// Vertex `i`'s light, as f32 bits (between frames only).
    fn light(&mut self, i: usize, bits: u32);
    /// A frame buffer the display is neither showing nor about to.
    fn free_buffer(&mut self) -> Option<usize>;
    /// Buffer `slot`'s render list, for the tiles in `tiles`.
    fn render_list(&mut self, slot: usize, tiles: &Tiles);
    /// Run the binning list, and wait.
    fn bin(&mut self, timeout: u64) -> Result<(), Self::Error>;
    /// The GPU's caches cleared, for a frame that does not bin.
    fn clear_caches(&mut self);
    /// Start buffer `slot`'s render list; the token is for `wait_render`.
    fn start_render(&mut self, slot: usize) -> u32;
    fn wait_render(&mut self, token: u32, timeout: u64) -> Result<(), Self::Error>;
    /// Say what went wrong, with the GPU's registers.
    fn failed(&mut self, e: Self::Error);
    /// Power-cycle the GPU after a failure.
    fn recover(&mut self) -> Result<(), &'static str>;
    /// Buffer `slot`'s pixels, and its pitch in pixels.
    fn pixels(&mut self, slot: usize) -> (&'static mut [u32], usize);
    /// The CPU drew `r` of buffer `slot` (the cursor): for a backend
    /// whose buffers are cacheable, to push it out.
    fn pixels_written(&mut self, _slot: usize, _r: Rect) {}
    /// Put buffer `slot` on the display from the next refresh.
    fn show(&mut self, slot: usize);
    /// Whether the display is now showing `slot`.
    fn showing(&mut self, slot: usize) -> bool;
}

/// Where the camera looks from, a scene each.
#[derive(Clone, Copy)]
enum View {
    /// The test box: a sway either side of straight on.
    Box,
    /// The radio, face-on and still, framed to fill the display's width:
    /// how it is used, with a mouse or a finger on its controls. With the
    /// `sway` feature, the asset preview's three-quarter view instead,
    /// swaying slowly.
    Radio,
}

/// A node that moves: which controls move it, and how.
#[derive(Clone, Copy)]
struct Moving {
    node: usize,
    pivot: [f32; 3],
    axis: [f32; 3],
    travel: f32,
    /// The knob that turns it.
    turn: Option<usize>,
    /// The keys that push it (a key; a knob's push).
    push: [Option<usize>; 2],
    /// The angle its vertices were last lit for.
    lit: f32,
    batches: (usize, usize),
    /// The angle and push it was last drawn with, and where on screen it
    /// can be at any of them (damage.rs).
    drawn: (f32, bool),
    rect: Rect,
}

/// Pointer input on the renderer's core: the source, the gestures on the
/// panel's controls, and the moving nodes they drive.
struct Pointer {
    panel: Panel,
    source: Sources,
    gestures: Gestures<'static>,
    moving: [Option<Moving>; MAX_NODES],
    lights: motion::LightTable,
    sample: input::gesture::Sample,
}

enum Sources {
    Script(Script),
    Shared(Shared),
}

/// The renderer, until something stops it; returns why.
pub fn run<G: Gpu>(gpu: &mut G) -> &'static str {
    let freq = time::freq();
    let Some(Opened { size: (w, h), output: (out_w, out_h) }) = gpu.output() else {
        return "the display reports no mode";
    };
    STATS.size.store((w as u32) << 16 | h as u32, Relaxed);

    // The LCD's texture (the test card until the guest has a picture),
    // then the scene: the radio's model if the payload brought one. The
    // LCD's size is the radio's (its generated panel table), not assumed.
    #[allow(static_mut_refs)]
    let (lcd_w, lcd_h) = unsafe { PANEL }.map_or(LCD_DEFAULT, |p| (p.screen.pixels.0 as u32, p.screen.pixels.1 as u32));
    if let Err(e) = gpu.open((w, h), (lcd_w, lcd_h)) {
        return e;
    }
    let lcd_tex = gpu.lcd_layout();
    for k in 0..2 {
        lcd_tex.fill(gpu.lcd_texture(k), scene::test_card);
    }
    let lcd = gpu.lcd_words(0);
    let mut up = gpu.upload();
    let t_load = time::now();
    let mut radio: Option<radio3d::Model> = None;
    let (view, vertices, triangles) = match MODEL.load(Relaxed) {
        0 => match scene::load(&mut up, lcd) {
            Ok((v, t)) => (View::Box, v, t),
            Err(e) => return e,
        },
        p => {
            let bytes = unsafe { core::slice::from_raw_parts(p as *const u8, MODEL_LEN.load(Relaxed)) };
            let m = match radio3d::Model::parse(bytes) {
                Ok(m) => m,
                Err(e) => {
                    say!("render: the model will not parse: {e:?}");
                    return "the radio's model is not a valid IHVMDL01 file";
                }
            };
            let r = match model::load(&m, &mut up, lcd, true, true) {
                Ok((v, t)) => (View::Radio, v, t),
                Err(e) => return e,
            };
            radio = Some(m);
            r
        }
    };
    #[allow(static_mut_refs)]
    let led_surfaces = unsafe { PANEL }.map_or(&[][..], |p| p.leds);
    let mut led_palette = [[0; 2]; 5];
    if !led_surfaces.is_empty() {
        for (words, colour) in led_palette.iter_mut().zip(LED_COLOURS) {
            *words = match up.textures.solid(colour) { Ok(w) => w, Err(e) => return e };
        }
    }
    // Each draw's node, whose vertex uniforms it reads: a draw is a batch,
    // and nodes partition the batches in order.
    let mut node_of = [0u8; model::MAX_DRAWS];
    if let Some(m) = &radio {
        if m.nodes() > MAX_NODES {
            return "the model has more nodes than vertex uniform blocks";
        }
        for n in 0..m.nodes() {
            let nd = m.node(n);
            for b in nd.first_batch as usize..(nd.first_batch + nd.batches) as usize {
                if let Some(d) = node_of.get_mut(b) {
                    *d = n as u8;
                }
            }
        }
    }
    #[allow(static_mut_refs)]
    let mut pointer = match (unsafe { PANEL }, &radio) {
        (Some(panel), Some(m)) => Some(pointer(panel, m)),
        _ => None,
    };
    say!("render: scene: {vertices} vertices, {triangles} triangles, {} draws, {} KB of textures, loaded in {} ms",
         up.n, up.texture_bytes() / 1024, time::us(time::now() - t_load, freq) / 1000);
    let nodes = radio.as_ref().map_or(1, |m| m.nodes());
    let (cols, rows) = match gpu.prepare(&up.draws[..up.n], &node_of[..up.n], nodes) {
        Ok(t) => t,
        Err(e) => return e,
    };
    if cols as usize > damage::MAX_COLS || rows as usize > damage::MAX_ROWS {
        return "the frame has more tiles than the damage map";
    }
    // The screen's draw, whose texture alternates between the two LCDs.
    let screen_draw = up.draws[..up.n].iter().position(|d| d.screen);

    let screen = gpu.screen_matrix();
    // The display's shape, not the render's: the display stretches the
    // render over the whole of it (both 16:9 here).
    let aspect = out_w as f32 / out_h as f32;
    let face_on = radio.as_ref().map(|m| motion::face_on(m.bounds, aspect));
    let proj = match (view, face_on) {
        (View::Radio, Some((p, _))) if !cfg!(feature = "sway") => p,
        (View::Radio, _) => math::perspective(30.0 * math::PI / 180.0, aspect, 0.02, 3.0),
        (View::Box, _) => math::perspective(35.0 * math::PI / 180.0, aspect, 0.1, 50.0),
    };
    let timeout = GPU_TIMEOUT_MS * freq / 1000;

    // What can change on screen, with the camera still: where the LCD is,
    // and where each moving part can reach (damage.rs). A camera that
    // moves changes everything, every frame.
    let still = match (view, face_on) {
        (View::Radio, Some((p, v))) if !cfg!(feature = "sway") => Some(math::mul(&p, &v)),
        _ => None,
    };
    let mut lcd_rect = Rect::default();
    if let (Some(clip), Some(m)) = (still, radio.as_ref()) {
        #[allow(static_mut_refs)]
        let node = unsafe { PANEL }.map(|p| p.screen.node as usize).or_else(|| m.find_node("lcd_screen"));
        if let Some((min, max)) = node.and_then(|n| node_bounds(m, n)) {
            lcd_rect = damage::part_rect(&clip, (w as u32, h as u32), min, max, None, None);
        }
        if let Some(p) = pointer.as_mut() {
            p.place(m, &clip, (w as u32, h as u32));
        }
        say!("render: damage: the LCD is {} tiles", {
            let mut t = Tiles::EMPTY;
            t.add_rect(lcd_rect);
            t.count()
        });
    }
    let mut damage = Damage::<3>::new(cols, rows);
    let mut last_leds = None;
    // Whether the tile lists in tile allocation memory are out of date:
    // anything moved since they were binned. Rendering reads them and
    // leaves them as they are, so a frame where nothing moved renders
    // from the last frame's.
    let mut rebin = true;
    // The cursor as last drawn, render pixels.
    let mut cursor_at: Option<(i32, i32)> = None;
    let cursor_rect = |(x, y): (i32, i32)| Rect { x0: x - 1, y0: y - 1, x1: x + 13, y1: y + 19 };
    // Whether the LCD's newest texture differs from the one drawn last.
    let mut lcd_new = true;

    STATS.state.store(2, Relaxed);
    let t_start = time::now();
    let mut last_start = t_start;
    let mut failures = 0;
    let mut lcd_seen = false;
    let mut drawn: u64 = 0;
    // Frames reported as slow so far (`SLOW_REPORTS`).
    let mut slow = 0;
    // Which LCD texture holds the newest picture; the other is written
    // while the GPU draws from this one.
    let mut lcd_ready = 0;
    let lcd_dst: [&'static mut [u32]; 2] = [gpu.lcd_texture(0), gpu.lcd_texture(1)];
    let mut lcd_dst = lcd_dst;
    // The guest's LCD, as its panel would show it, into texture `k`.
    let mut convert = |k: usize| -> bool {
        let layers = share::LCD.get();
        let mut shown = [layers[0].unwrap_or(EMPTY); compose::MAX_LAYERS];
        let mut n = 0;
        for l in layers.iter().flatten() {
            shown[n] = *l;
            n += 1;
        }
        if n == 0 {
            return false;
        }
        if !lcd_seen {
            lcd_seen = true;
            say!("render: the guest's LCD: {:?}", &shown[..n]);
        }
        // Its lines may be in core 0's cache (the guest's mapping is its
        // own business), or stale in ours from the last frame: clean and
        // invalidate - never just invalidate, which could drop the
        // guest's own dirty lines.
        for l in &shown[..n] {
            civac(l.pa, l.span());
        }
        compose::compose_paletted(&shown[..n], &lcd_tex, lcd_dst[k], |l| unsafe { core::slice::from_raw_parts(l.pa as *const u8, l.span()) }, |l| if l.palette == 0 { &[] } else { unsafe { core::slice::from_raw_parts(l.palette as *const u32, 256) } });
        share::add(&STATS.lcd_frames, 1);
        true
    };
    loop {
        let t0 = time::now();
        let counted = drawn >= WARM_UP;
        let Some(slot) = gpu.free_buffer() else { return "no free frame buffer" };

        // Draw from the LCD converted during the last frame's render.
        // Converting before binning, as first done, put its 1.5 ms in
        // series with the 4 + 11.4 of binning and rendering the face-on
        // radio, just over a 60 Hz frame (run 20261122-152953: 30 fps);
        // during the render it costs the frame nothing, and the picture
        // is one frame, 17 ms, older.
        if let Some(i) = screen_draw {
            gpu.draw_texture(i, gpu.lcd_words(lcd_ready));
        }
        if lcd_new {
            damage.mark_rect(lcd_rect);
            lcd_new = false;
        }

        // The camera: a slow sway either side of straight on, a little
        // above, looking at the front panel.
        let secs = (t0 - t_start) as f32 / freq as f32;
        let view = match view {
            View::Box => {
                let a = 0.55 * math::sin(secs * 2.0 * math::PI / 20.0);
                let eye = [3.4 * math::sin(a), 1.1, 3.4 * math::cos(a) - 0.3];
                math::look_at(eye, [0.0, -0.05, -0.3], [0.0, 1.0, 0.0])
            }
            View::Radio => match face_on {
                Some((_, v)) if !cfg!(feature = "sway") => v,
                _ => {
                    // Metres, +Z out of the panel. Aimed a little left of
                    // the panel's centre, at the screen, from 42 cm, 24
                    // degrees to the left and 14 above, swaying 9 degrees
                    // each way over 24 s.
                    let az = (-24.0 + 9.0 * math::sin(secs * 2.0 * math::PI / 24.0)) * math::PI / 180.0;
                    let el = 14.0 * math::PI / 180.0;
                    let target = [-0.008, 0.05, -0.03];
                    let r = 0.42;
                    let eye = [target[0] + r * math::sin(az) * math::cos(el), target[1] + r * math::sin(el), target[2] + r * math::cos(az) * math::cos(el)];
                    math::look_at(eye, target, [0.0, 1.0, 0.0])
                }
            },
        };
        if still.is_none() {
            damage.mark_all();
            rebin = true;
        }
        let clip = math::mul(&proj, &view);
        let m = math::mul(&screen, &clip);
        for n in 0..nodes {
            gpu.node_uniforms(n, &m);
        }
        let leds = input::share::PANEL.leds();
        if last_leds != Some(leds) {
            if let Some(r) = radio.as_ref() {
                update_leds(r, led_surfaces, &led_palette, leds, &clip,
                    (w as u32, h as u32), gpu, &mut damage);
            }
            last_leds = Some(leds);
        }
        let t_in = time::now();
        if let (Some(p), Some(r)) = (pointer.as_mut(), radio.as_ref()) {
            let now_ms = time::us(t0 - t_start, freq) / 1000;
            p.frame(now_ms, &clip, (out_w, out_h));
            if p.move_nodes(r, &m, gpu, &mut damage) {
                rebin = true;
            }
            // The cursor: its old place and its new one, when it moves.
            let s = p.sample;
            let now = (s.present && !s.touch).then(|| (s.x as i32 * w as i32 / out_w as i32, s.y as i32 * h as i32 / out_h as i32));
            if now != cursor_at {
                for c in [cursor_at, now].into_iter().flatten() {
                    damage.mark_rect(cursor_rect(c));
                }
                cursor_at = now;
            }
        }
        let t_in = time::now() - t_in;

        // This buffer's tiles, into its render list.
        let tiles = damage.take(slot);
        gpu.render_list(slot, &tiles);
        let mut converted = false;
        let t1 = time::now();
        let binned = rebin;
        let r = if rebin { gpu.bin(timeout) } else { gpu.clear_caches(); Ok(()) };
        let r = r.and_then(|_| {
            let t = time::now();
            let rfc = (!tiles.is_empty()).then(|| gpu.start_render(slot));
            // The next picture into the texture this frame does not use.
            converted = convert(1 - lcd_ready);
            let tc = time::now();
            match rfc {
                Some(rfc) => gpu.wait_render(rfc, timeout).map(|_| (t, tc)),
                None => Ok((t, tc)),
            }
        });
        if converted {
            lcd_ready = 1 - lcd_ready;
            lcd_new = true;
        }
        let t2 = time::now();
        match r {
            Ok((t, tc)) => {
                failures = 0;
                rebin &= !binned;
                if counted {
                    if binned {
                        share::add(&STATS.bin, t - t1);
                        share::add(&STATS.bins, 1);
                    }
                    share::add(&STATS.convert, tc - t);
                    share::add(&STATS.render, t2 - t);
                    share::add(&STATS.tiles, tiles.count() as u64);
                } else {
                    say!("render: warm-up frame {drawn} into buffer {slot}: {} tiles, bin {} us, render {} us",
                         tiles.count(), if binned { time::us(t - t1, freq) } else { 0 }, time::us(t2 - t, freq));
                    if drawn == 0 {
                        STATS.full_bin.store(time::us(t - t1, freq), Relaxed);
                        STATS.full_render.store(time::us(t2 - t, freq), Relaxed);
                    }
                }
            }
            Err(e) => {
                gpu.failed(e);
                STATS.gpu_errors.fetch_add(1, Relaxed);
                failures += 1;
                if failures >= MAX_FAILURES {
                    return "the GPU failed three frames running";
                }
                if let Err(e) = gpu.recover() {
                    return e;
                }
                // Nothing the GPU was writing can be trusted: bin again
                // and redraw this buffer whole.
                damage.lose(slot);
                rebin = true;
                continue;
            }
        }

        // The cursor, into the finished frame, at the render's scale.
        let t_c = time::now();
        if let Some((x, y)) = cursor_at {
            let (fb, pitch) = gpu.pixels(slot);
            motion::draw_cursor(fb, w as usize, h as usize, pitch, x, y);
            gpu.pixels_written(slot, cursor_rect((x, y)));
        }
        if counted {
            share::add(&STATS.input, t_in + (time::now() - t_c));
        }

        // On screen from the next refresh; then wait until the display has
        // taken it before starting another, which paces us to its rate.
        let t_show = time::now();
        gpu.show(slot);
        let shown = time::now();
        while !gpu.showing(slot) && time::now() - shown < freq / 10 {
            core::hint::spin_loop();
        }
        let t3 = time::now();
        // A frame much over a refresh, said where its time went, the first
        // few times: the statistics are averages, and a backend's stall
        // (a display call, a lock) shows only here.
        if counted && t3 - t0 > freq / 20 && slow < SLOW_REPORTS {
            slow += 1;
            say!("render: slow frame {drawn}: {} us: before the GPU {} us, GPU {} us, cursor {} us, show {} us, display wait {} us",
                 time::us(t3 - t0, freq), time::us(t1 - t0, freq), time::us(t2 - t1, freq), time::us(t_show - t2, freq),
                 time::us(shown - t_show, freq), time::us(t3 - shown, freq));
        }
        drawn += 1;
        if drawn == 1 {
            say!("render: first frame on screen after {} us (bin + render {} us)",
                 time::us(t3 - t_start, freq), time::us(t2 - t1, freq));
        }
        if !counted {
            last_start = t0;
            continue;
        }
        share::add(&STATS.vsync_wait, t3 - shown);
        let frames = STATS.frames.load(Relaxed) + 1;
        STATS.frames.store(frames, Relaxed);
        if frames == 1 {
            STATS.first.store(t3, Relaxed);
        }
        STATS.last.store(t3, Relaxed);
        if frames > 1 && t0 - last_start > STATS.worst.load(Relaxed) {
            STATS.worst.store(t0 - last_start, Relaxed);
        }
        last_start = t0;
    }
}

/// The bounds of every vertex of node `n`, model space.
fn node_bounds(m: &radio3d::Model, n: usize) -> Option<([f32; 3], [f32; 3])> {
    let nd = m.node(n);
    let (mut min, mut max) = ([f32::MAX; 3], [f32::MIN; 3]);
    for bi in nd.first_batch as usize..(nd.first_batch + nd.batches) as usize {
        let b = m.batch(bi);
        for k in 0..b.vertex_count as usize {
            let p = m.vertex(b.first_vertex as usize + k).position;
            for i in 0..3 {
                min[i] = min[i].min(p[i]);
                max[i] = max[i].max(p[i]);
            }
        }
    }
    (min[0] <= max[0]).then_some((min, max))
}

/// The pointer's state for the panel's controls: the source (the script,
/// if hv was built with one, else the shared word a pointer driver
/// publishes), and every node a control moves.
fn pointer(panel: Panel, m: &radio3d::Model) -> Pointer {
    let source = match panel.script {
        Some(steps) => {
            say!("render: pointer: a script of {} steps (demo-input)", steps.len());
            Sources::Script(Script::new(steps, panel.controls, panel.screen))
        }
        None => Sources::Shared(Shared::default()),
    };
    let mut moving = [None; MAX_NODES];
    for (i, c) in panel.controls.iter().enumerate() {
        let n = c.node as usize;
        if n == 0 || n >= m.nodes() || c.kind == Kind::Touch {
            continue;
        }
        let nd = m.node(n);
        let mv = moving[n].get_or_insert(Moving {
            node: n,
            pivot: nd.pivot,
            axis: nd.axis,
            travel: nd.travel,
            turn: None,
            push: [None; 2],
            lit: 0.0,
            batches: (nd.first_batch as usize, (nd.first_batch + nd.batches) as usize),
            drawn: (0.0, false),
            rect: Rect::default(),
        });
        match c.kind {
            Kind::Encoder | Kind::Pot => mv.turn = Some(i),
            _ => {
                if let Some(s) = mv.push.iter_mut().find(|s| s.is_none()) {
                    *s = Some(i);
                }
            }
        }
    }
    Pointer {
        panel,
        source,
        gestures: Gestures::new(panel.controls, panel.screen),
        moving,
        lights: motion::LightTable::new(),
        sample: input::gesture::Sample::default(),
    }
}

impl Pointer {
    /// Where each moving node can reach on screen through the still
    /// camera `clip`: a knob anywhere round its axis, pushed in or not;
    /// a key at rest or pressed.
    fn place(&mut self, m: &radio3d::Model, clip: &math::Mat4, size: (u32, u32)) {
        for mv in self.moving.iter_mut().flatten() {
            let Some((min, max)) = node_bounds(m, mv.node) else { continue };
            let spin = mv.turn.map(|_| (mv.pivot, mv.axis));
            let push = mv.push.iter().any(Option::is_some).then_some((mv.axis, mv.travel));
            mv.rect = damage::part_rect(clip, size, min, max, spin, push);
        }
    }

    /// The pointer for this frame, through its camera: gestures, and their
    /// lines to core 0.
    fn frame(&mut self, now_ms: u64, clip: &math::Mat4, size: (u32, u32)) {
        let s = match &mut self.source {
            Sources::Script(sc) => {
                let s = sc.sample(now_ms, clip, size);
                if let Some(mark) = sc.mark.take() {
                    // With the counts commanded so far, to check the
                    // script against what reached core 0.
                    let mut c = [0i32; 4];
                    let mut k = 0;
                    for (i, ctl) in self.panel.controls.iter().enumerate() {
                        if ctl.kind == Kind::Encoder && k < c.len() {
                            c[k] = self.gestures.counts(i);
                            k += 1;
                        }
                    }
                    say!("render: input: {mark} ({now_ms} ms; encoders {:?}, {} lines dropped)", &c[..k], self.gestures.dropped);
                }
                // Round again when it ends, so a long run (the 4-minute
                // check that 1080p holds 60 fps) is worked throughout,
                // not just its first half minute. Its first step is a
                // wait, which spaces the rounds.
                if sc.done()
                    && let Some(steps) = self.panel.script {
                    *sc = Script::new(steps, self.panel.controls, self.panel.screen);
                }
                s
            }
            Sources::Shared(sh) => sh.sample(now_ms, clip, size),
        };
        self.sample = s;
        // The radio's own pot values, which a drag starts from.
        for (i, c) in self.panel.controls.iter().enumerate() {
            if c.kind == Kind::Pot
                && let Some(v) = input::share::PANEL.pot(c.id) {
                self.gestures.seed_pot(i, v);
            }
        }
        if !s.present {
            return;
        }
        let ray = input::pick::ray(clip, (s.x, s.y), size);
        self.gestures.frame(now_ms, &s, ray.as_ref());
        let before = self.gestures.sent;
        self.gestures.flush(|l| input::QUEUE.push(l));
        share::add(&STATS.lines, (self.gestures.sent - before) as u64);
    }

    /// Each moving node's matrix into its uniform block, and new light for
    /// a knob that turned. A node drawn differently from last frame marks
    /// its place on screen out of date; returns whether any did, which
    /// means binning again.
    fn move_nodes<G: Gpu>(&mut self, m: &radio3d::Model, frame: &math::Mat4, gpu: &mut G, damage: &mut Damage<3>) -> bool {
        let mut moved = false;
        for mv in self.moving.iter_mut().flatten() {
            let angle = mv.turn.map_or(0.0, |i| self.gestures.angle(i));
            let pushed = mv.push.iter().flatten().any(|&i| {
                self.gestures.held(i) || input::share::PANEL.key_down(self.panel.controls[i].id)
            });
            if (angle, pushed) != mv.drawn {
                damage.mark_rect(mv.rect);
                mv.drawn = (angle, pushed);
                moved = true;
            }
            if angle == 0.0 && !pushed && mv.lit == 0.0 {
                continue; // at rest: the frame's matrix, already there
            }
            let own = motion::node_matrix(mv.pivot, mv.axis, angle, if pushed { mv.travel } else { 0.0 });
            gpu.node_uniforms(mv.node, &math::mul(frame, &own));
            if angle != mv.lit {
                share::add(&STATS.relit, relight(m, mv, angle, &self.lights, gpu) as u64);
                mv.lit = angle;
            }
        }
        moved
    }
}

// Allocated once. Each LED draw selects a texture without changing geometry,
// rebaking an asset, or forcing a new bin. Damage reaches all three buffers.
const LED_COLOURS: [u32; 5] = [0xff18_201c, 0xff30_e060, 0xffff_3020, 0xffff_c020, 0xff60_6468];

fn update_leds<G: Gpu>(model: &radio3d::Model, surfaces: &[radio3d::panel::LedSurface],
    palette: &[[u32; 2]; 5], leds: radio3d::leds::Leds, clip: &math::Mat4,
    size: (u32, u32), gpu: &mut G, damage: &mut Damage<3>) {
    for surface in surfaces {
        let bi = surface.batch as usize;
        if bi >= model.batches() { continue; }
        let batch = model.batch(bi);
        // Bindings must continue to name an unlit LED lens after an asset update.
        if model.material(batch.material as usize).name != "led_off" { continue; }
        let colour = leds.colour(surface.channels);
        let index = LED_COLOURS.iter().position(|&c| c == colour).unwrap_or(4);
        gpu.draw_texture(bi, palette[index]);
        let mut min = [f32::MAX; 3];
        let mut max = [f32::MIN; 3];
        for k in 0..batch.vertex_count as usize {
            let p = model.vertex(batch.first_vertex as usize + k).position;
            for i in 0..3 { min[i] = min[i].min(p[i]); max[i] = max[i].max(p[i]); }
        }
        damage.mark_rect(damage::part_rect(clip, size, min, max, None, None));
    }
}

/// Light a knob's vertices for `angle` (motion::Relight), in the vertex
/// memory the GPU reads; unlit materials keep their 1.0. Returns how
/// many were lit. Safe between frames: the last frame's render is done.
fn relight<G: Gpu>(m: &radio3d::Model, mv: &Moving, angle: f32, lights: &motion::LightTable, gpu: &mut G) -> usize {
    let r = motion::Relight::new(mv.axis, angle);
    let mut n = 0;
    for bi in mv.batches.0..mv.batches.1 {
        let b = m.batch(bi);
        let f = m.material(b.material as usize).flags;
        if f & (radio3d::mat::SCREEN | radio3d::mat::EMISSIVE) != 0 {
            continue;
        }
        for k in 0..b.vertex_count as usize {
            let i = b.first_vertex as usize + k;
            gpu.light(i, lights.bits(r.level(m.vertex(i).normal)));
            n += 1;
        }
    }
    n
}

/// Clean and invalidate `len` bytes from `pa` to the point of coherency.
#[cfg(target_arch = "aarch64")]
fn civac(pa: usize, len: usize) {
    let mut a = pa & !63;
    while a < pa + len {
        unsafe { core::arch::asm!("dc civac, {}", in(reg) a) };
        a += 64;
    }
    unsafe { core::arch::asm!("dsb sy") };
}

/// The build host has one coherent view of memory.
#[cfg(not(target_arch = "aarch64"))]
fn civac(_: usize, _: usize) {}

/// The renderer's numbers, for core 0's end-of-run report.
pub struct Report {
    pub state: u32,
    pub frames: u64,
    pub fps_x10: u64,
    pub convert_us: u64,
    pub bin_us: u64,
    pub render_us: u64,
    pub vsync_us: u64,
    pub worst_us: u64,
    pub lcd_frames: u64,
    pub gpu_errors: u32,
    pub size: (u32, u32),
    /// Pointer input and moving parts, per frame; vertices relit; fpctl
    /// lines sent.
    pub input_us: u64,
    pub relit: u64,
    pub lines: u64,
    /// Frames that binned, the bin's time when they did, and tiles
    /// rendered a frame (of `tiles_whole`).
    pub bins: u64,
    pub bin_each_us: u64,
    pub tiles_x10: u64,
    pub tiles_whole: u32,
    /// The first frame, every tile: bin and render.
    pub full_bin_us: u64,
    pub full_render_us: u64,
}

pub fn report() -> Report {
    let freq = time::freq();
    let n = STATS.frames.load(Relaxed);
    let per = |c: &core::sync::atomic::AtomicU64| time::us(c.load(Relaxed), freq) / n.max(1);
    let span = STATS.last.load(Relaxed).saturating_sub(STATS.first.load(Relaxed));
    let size = STATS.size.load(Relaxed);
    Report {
        state: STATS.state.load(Relaxed),
        frames: n,
        fps_x10: if span == 0 { 0 } else { (n.saturating_sub(1)) * 10 * freq / span },
        convert_us: per(&STATS.convert),
        bin_us: per(&STATS.bin),
        render_us: per(&STATS.render),
        vsync_us: per(&STATS.vsync_wait),
        worst_us: time::us(STATS.worst.load(Relaxed), freq),
        lcd_frames: STATS.lcd_frames.load(Relaxed),
        gpu_errors: STATS.gpu_errors.load(Relaxed),
        size: (size >> 16, size & 0xffff),
        input_us: per(&STATS.input),
        relit: STATS.relit.load(Relaxed),
        lines: STATS.lines.load(Relaxed),
        bins: STATS.bins.load(Relaxed),
        bin_each_us: time::us(STATS.bin.load(Relaxed), freq) / STATS.bins.load(Relaxed).max(1),
        tiles_x10: STATS.tiles.load(Relaxed) * 10 / n.max(1),
        tiles_whole: (size >> 16).div_ceil(64) * (size & 0xffff).div_ceil(64),
        full_bin_us: STATS.full_bin.load(Relaxed),
        full_render_us: STATS.full_render.load(Relaxed),
    }
}

// Both tests here load the IC-7300's embedded 3D asset through radio3d, so
// the module is gated on `model3d` (which pulls ic7300's own asset); the
// default public build has no asset and compiles these out.
#[cfg(all(test, feature = "model3d"))]
mod tests {
    use super::*;
    use crate::texel::Lt;

    /// A GPU that keeps its memory in vectors and records what it was
    /// asked: the loop's own logic, on the build host.
    struct Fake {
        frames: usize,
        stop_after: usize,
        tiles: Vec<u32>,
        bins: Vec<bool>,
        nodes_written: usize,
        shown: Option<usize>,
        lcd: (u32, u32),
        textures: Vec<(usize, [u32; 2])>,
    }

    fn leak<T: Clone + Default>(n: usize) -> &'static mut [T] {
        vec![T::default(); n].leak()
    }

    struct Tex;
    impl Textures for Tex {
        fn chain(&mut self, _: u32, _: u32, _: u32, _: bool, _: &mut dyn FnMut(u32, u32, u32) -> u32) -> Result<[u32; 2], &'static str> {
            Ok([1, 2])
        }
        fn solid(&mut self, _: u32) -> Result<[u32; 2], &'static str> {
            Ok([3, 4])
        }
        fn bytes(&self) -> usize {
            0
        }
    }

    impl Gpu for Fake {
        type Error = ();
        type Lcd = Lt;
        type Tex = Tex;
        fn output(&mut self) -> Option<Opened> {
            Some(Opened { size: (1920, 1080), output: (1920, 1080) })
        }
        fn open(&mut self, _: (u16, u16), lcd: (u32, u32)) -> Result<(), &'static str> {
            self.lcd = lcd;
            Ok(())
        }
        fn lcd_layout(&self) -> Lt {
            Lt { w: self.lcd.0, h: self.lcd.1 }
        }
        fn lcd_texture(&mut self, _: usize) -> &'static mut [u32] {
            leak(self.lcd_layout().bytes() / 4)
        }
        fn lcd_words(&self, k: usize) -> [u32; 2] {
            [k as u32, 0]
        }
        fn upload(&mut self) -> Upload<'static, Tex> {
            Upload::new(leak(4 << 20), leak(2 << 20), Tex)
        }
        fn prepare(&mut self, _: &[Draw], _: &[u8], _: usize) -> Result<(u8, u8), &'static str> {
            Ok((30, 17))
        }
        fn screen_matrix(&self) -> math::Mat4 {
            [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]]
        }
        fn node_uniforms(&mut self, _: usize, _: &math::Mat4) {
            self.nodes_written += 1;
        }
        fn draw_texture(&mut self, batch: usize, words: [u32; 2]) { self.textures.push((batch, words)); }
        fn light(&mut self, _: usize, _: u32) {}
        fn free_buffer(&mut self) -> Option<usize> {
            (self.frames < self.stop_after).then(|| self.shown.map_or(0, |s| (s + 1) % 3))
        }
        fn render_list(&mut self, _: usize, tiles: &Tiles) {
            self.tiles.push(tiles.count());
        }
        fn bin(&mut self, _: u64) -> Result<(), ()> {
            self.bins.push(true);
            Ok(())
        }
        fn clear_caches(&mut self) {
            self.bins.push(false);
        }
        fn start_render(&mut self, _: usize) -> u32 {
            0
        }
        fn wait_render(&mut self, _: u32, _: u64) -> Result<(), ()> {
            Ok(())
        }
        fn failed(&mut self, _: ()) {}
        fn recover(&mut self) -> Result<(), &'static str> {
            Ok(())
        }
        fn pixels(&mut self, _: usize) -> (&'static mut [u32], usize) {
            (leak(1920 * 1080), 1920)
        }
        fn show(&mut self, slot: usize) {
            self.shown = Some(slot);
            self.frames += 1;
        }
        fn showing(&mut self, slot: usize) -> bool {
            self.shown == Some(slot)
        }
    }

    #[test]
    fn led_changes_use_existing_surfaces_and_damage_all_buffers() {
        use radio3d::leds::Leds;
        let model = radio3d::Model::parse(ic7300::model::ASSET).unwrap();
        let mut g = Fake { frames: 0, stop_after: 0, tiles: vec![], bins: vec![],
            nodes_written: 0, shown: None, lcd: (0, 0), textures: vec![] };
        let clip = [[6.0,0.0,0.0,0.0], [0.0,12.0,0.0,-0.6],
            [0.0,0.0,1.0,0.0], [0.0,0.0,0.0,1.0]];
        let palette = [[0,0], [1,0], [2,0], [3,0], [4,0]];
        let mut damage = Damage::<3>::new(30,17);
        for k in 0..3 { damage.take(k); }
        for (state, indices) in [(Leds::ic7300(3), [1,1]), (Leds::ic7300(5), [1,2]),
            (Leds::ic7300(1), [1,0]), (Leds::ic7300(0), [0,0]), (Leds::UNKNOWN, [4,4])] {
            g.textures.clear();
            update_leds(&model, &ic7300::LED_SURFACES, &palette, state, &clip,
                (1920,1080), &mut g, &mut damage);
            assert_eq!(g.textures, [(123, palette[indices[0]]), (69, palette[indices[1]])]);
            for k in 0..3 { let n=damage.take(k).count(); assert!(n > 0 && n < 510); }
        }
        // The POWER lens is left of the LCD; TX/RX is right of it.
        for (surface, left) in ic7300::LED_SURFACES.iter().zip([true, false]) {
            let b=model.batch(surface.batch as usize);
            assert_eq!(model.material(b.material as usize).name, "led_off");
            assert_eq!(model.vertex(b.first_vertex as usize).position[0] < 0.0, left);
        }
    }

    /// Face-on with nothing moving and no LCD yet: each buffer drawn
    /// whole once, binned once, and then nothing at all - the Zero's
    /// steady state, now the Pi 400's too.
    #[test]
    fn a_still_radio_draws_each_buffer_once_and_then_nothing() {
        configure(Some(ic7300::model::ASSET), Some(Panel { controls: &ic7300::model::CONTROLS, screen: &ic7300::model::SCREEN, leds: &ic7300::LED_SURFACES, script: None }));
        let mut g = Fake { frames: 0, stop_after: 8, tiles: vec![], bins: vec![], nodes_written: 0, shown: None, lcd: (0, 0), textures: vec![] };
        assert_eq!(run(&mut g), "no free frame buffer");
        assert_eq!(g.lcd, (480, 272));
        assert_eq!(g.tiles, [510, 510, 510, 0, 0, 0, 0, 0]);
        assert_eq!(g.bins, [true, false, false, false, false, false, false, false]);
        assert!(g.nodes_written >= 8);
    }
}
