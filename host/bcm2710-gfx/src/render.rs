//! The renderer on the Zero 2 W: core 1 runs the front end's frame loop
//! (gfx3d::renderer) with this crate's V3D 2.1 and HVS as its `Gpu`.
//!
//! Everything here was render.rs's `run` at 4d991fa, cut along the line
//! between what is the GPU's and what is not: the memory map, the shader
//! and state records, the control lists, the job's two passes and the
//! display list are here, in the order the loop always made them; the
//! loop, the camera, damage, input and statistics went to gfx3d, shared
//! with the Pi 400. golden.rs holds what this puts in GPU memory to what
//! it put there before the split.

use crate::{cl, hvs, tiling, v3d};
use bcm2710::memmap;
use gfx3d::damage::Tiles;
use gfx3d::math;
use gfx3d::model::Draw;
use gfx3d::renderer::{self, Gpu, Opened};
use gfx3d::share::STATS;
use core::sync::atomic::Ordering::Relaxed;

pub use gfx3d::renderer::{Panel, Report, report};

macro_rules! say {
    ($($arg:tt)*) => {{ bcm2710::uart::print_line(format_args!($($arg)*)); }};
}

/// Offsets in the renderer's GPU memory (bcm2710::memmap::GPU, 64 MB).
mod at {
    /// Shader code: 8-byte aligned words.
    pub const CODE: usize = 0x1000;
    pub const CODE_SIZE: usize = 0x4000;
    /// Fragment uniforms, 16 bytes a draw, then the vertex ones: a block
    /// of `VERTEX_BLOCK` bytes per asset node, the frame's matrix times
    /// the node's own (motion.rs).
    pub const UNIFORMS: usize = 0x5000;
    pub const VERTEX_UNIFORMS: usize = 0x7000;
    pub const VERTEX_BLOCK: usize = 80;
    pub const MAX_NODES: usize = (STATE - VERTEX_UNIFORMS) / VERTEX_BLOCK;
    const _: () = assert!(MAX_NODES <= gfx3d::renderer::MAX_NODES);
    /// GL shader state records, 64 bytes a draw.
    pub const STATE: usize = 0x8000;
    const _: () = assert!(UNIFORMS + 16 * crate::model::MAX_DRAWS <= VERTEX_UNIFORMS);
    const _: () = assert!(STATE + 64 * crate::model::MAX_DRAWS <= BIN_CL);
    pub const BIN_CL: usize = 0x1_0000;
    pub const BIN_CL_SIZE: usize = 0x1_0000;
    /// One render list a frame buffer.
    pub const RENDER_CL: usize = 0x2_0000;
    pub const RENDER_CL_SIZE: usize = 0x4000;
    pub const TILE_STATE: usize = 0x3_0000;
    pub const VERTICES: usize = 0x10_0000;
    pub const VERTICES_SIZE: usize = 0x40_0000;
    pub const INDICES: usize = 0x50_0000;
    pub const INDICES_SIZE: usize = 0x20_0000;
    /// Tile allocation, then the binner's overflow block right after it:
    /// one range, so one 256 MB check covers both.
    pub const TILE_ALLOC: usize = 0x70_0000;
    pub const TILE_ALLOC_SIZE: usize = 0x30_0000;
    pub const OVERFLOW: usize = 0xa0_0000;
    pub const OVERFLOW_SIZE: usize = 0x20_0000;
    /// The model's textures, with their mip chains.
    pub const TEXTURES: usize = 0xc0_0000;
    pub const TEXTURES_SIZE: usize = 0xc0_0000;
    /// Three frame buffers, 1920 x 1080 x 4 bytes each at most.
    pub const FRAMES: usize = 0x180_0000;
    pub const FRAME_SIZE: usize = 0x80_0000;
    /// The LCD's textures, two: one is drawn from while the guest's next
    /// picture goes into the other. 2 MB each, so any radio's LCD up to
    /// 1024 x 512 fits in T format (the IC-7300's 480 x 272 is 540 KB).
    pub const LCD_TEXTURE: usize = FRAMES + 3 * FRAME_SIZE;
    pub const LCD_TEXTURE_SIZE: usize = 0x20_0000;
    pub const LCD_TEXTURE_2: usize = LCD_TEXTURE + LCD_TEXTURE_SIZE;
    pub const END: usize = LCD_TEXTURE_2 + LCD_TEXTURE_SIZE;
    const _: () = assert!(END <= 0x400_0000);
    const _: () = assert!(TILE_ALLOC + TILE_ALLOC_SIZE == OVERFLOW);
    const _: () = assert!(OVERFLOW + OVERFLOW_SIZE <= TEXTURES);
    const _: () = assert!(TEXTURES + TEXTURES_SIZE <= FRAMES);
}

fn ptr<T>(off: usize) -> *mut T {
    (memmap::GPU.start + off) as *mut T
}

fn bus(off: usize) -> u32 {
    memmap::bus(memmap::GPU.start + off)
}

fn slice<T>(off: usize, n: usize) -> &'static mut [T] {
    unsafe { core::slice::from_raw_parts_mut(ptr::<T>(off), n) }
}

/// The size rendered at, if not the display's own; the HVS scales it up
/// to the display (free, as far as the sibling kernel could measure).
///
/// Face-on, the display's own (1080p): only the tiles that changed are
/// rendered (damage.rs), so a frame costs the LCD's tiles and whatever is
/// being worked, not the whole radio. A whole 1080p frame of the IC-7300
/// was 14.4 ms of render and 4.5 of bin in the three-quarter view (run
/// 20261122-144440, 30 fps), and about 18 ms face-on was the estimate:
/// over a 60 Hz frame however the binning is overlapped. Until damage
/// tracking it rendered at 720p for that reason, scaled up by the HVS,
/// with the smallest legends soft.
///
/// The swaying view moves the camera every frame, so every tile changes
/// and nothing is saved: it stays at 720p, where a whole frame fits.
const RENDER_SIZE: Option<(u16, u16)> = if cfg!(feature = "sway") { Some((1280, 720)) } else { None };

#[repr(C, align(16))]
// 128 KB: run() keeps the upload's draw table, the GL lists and the
// pointer's state (gestures, a slot per node) in its frame, about 40 KB,
// and soft-float calls nest below that.
struct Stack([u8; 128 << 10]);
static mut STACK: Stack = Stack([0; 128 << 10]);


/// Start the renderer on core 1, drawing `model` (the radio's asset) or,
/// without one, the test scene, with `panel`'s controls moving and
/// answering the pointer. Call once, from core 0, with the EL2 MMU on;
/// core 0 goes on at once and never waits for it.
pub fn start(model: Option<&'static [u8]>, panel: Option<Panel>) -> Result<(), bcm2710::smp::Error> {
    renderer::configure(model, panel);
    let top = (&raw const STACK) as usize + core::mem::size_of::<Stack>();
    unsafe { bcm2710::smp::start(1, top, core_main, 0) }
}

fn print(args: core::fmt::Arguments) {
    bcm2710::uart::print_line(args);
}

extern "C" fn core_main(_: u64) -> ! {
    renderer::set_say(print);
    let e = renderer::run(&mut Vc4::default());
    STATS.state.store(3, Relaxed);
    say!("render: stopped: {e}; the guest runs on");
    loop {
        unsafe { core::arch::asm!("wfe") };
    }
}

/// The Zero's V3D 2.1 and HVS, with their memory (`at`).
#[derive(Default)]
pub struct Vc4 {
    size: (u16, u16),
    output: (u32, u32),
    lcd: (u32, u32),
    frame: Option<cl::Frame>,
    bin_len: usize,
    render_len: usize,
    guard: (f32, f32),
}

impl Vc4 {
    fn job(&self, i: usize) -> v3d::Job {
        v3d::Job {
            bin: (bus(at::BIN_CL), bus(at::BIN_CL + self.bin_len)),
            render: (bus(at::RENDER_CL + i * at::RENDER_CL_SIZE), bus(at::RENDER_CL + i * at::RENDER_CL_SIZE + self.render_len)),
            overflow: (bus(at::OVERFLOW), bus(at::OVERFLOW + at::OVERFLOW_SIZE)),
        }
    }

    fn plane(&self, i: usize) -> hvs::Plane {
        let (w, h) = self.size;
        hvs::Plane {
            bus: bus(at::FRAMES + i * at::FRAME_SIZE),
            pitch: w as u32 * 4,
            src_w: w as u32,
            src_h: h as u32,
            x: 0,
            y: 0,
            w: self.output.0,
            h: self.output.1,
        }
    }
}

/// Where the shaders were put: fragment, vertex, coordinate, and whether
/// the fragment shader is single-threaded. Fixed by the order `open`
/// places them in.
fn code() -> (u32, u32, u32, bool) {
    let frag = bus(at::CODE);
    let vert = frag + crate::shaders::LIT_TEXTURE.len() as u32 * 8;
    let coord = vert + crate::shaders::VERTEX.len() as u32 * 8;
    (frag, vert, coord, !cl::is_threaded(&crate::shaders::LIT_TEXTURE))
}

impl Gpu for Vc4 {
    type Error = v3d::Error;
    type Lcd = tiling::T32;
    type Tex = crate::model::Vc4Textures<'static>;

    fn output(&mut self) -> Option<Opened> {
        let (out_w, out_h) = hvs::hw::output()?;
        let (w, h) = RENDER_SIZE.unwrap_or((out_w as u16, out_h as u16));
        self.size = (w, h);
        self.output = (out_w, out_h);
        Some(Opened { size: (w, h), output: (out_w, out_h) })
    }

    fn open(&mut self, (w, h): (u16, u16), lcd: (u32, u32)) -> Result<(), &'static str> {
        let (out_w, out_h) = self.output;
        if w as usize * h as usize * 4 > at::FRAME_SIZE || w as u32 > out_w || h as u32 > out_h {
            return Err("the display is bigger than the frame buffers");
        }
        let info = v3d::power_up()?;
        let arm = bcm2710::mbox::call(0x0001_0005, [0, 0, 0]).unwrap_or([0, 0]);
        let vc = bcm2710::mbox::call(0x0001_0006, [0, 0, 0]).unwrap_or([0, 0]);
        say!("render: core 1 at EL2; display {out_w}x{out_h}, rendering {w}x{h}; V3D {} QPUs at {} MHz (max {})",
             info.qpus(), info.clock_hz / 1_000_000, info.max_hz / 1_000_000);
        say!("render: memory: ARM {:#x}..{:#x}, VideoCore {:#x}..{:#x}; GPU memory {:#x}..{:#x} (bus {:#x})",
             arm[0], arm[0] + arm[1], vc[0], vc[0] + vc[1], memmap::GPU.start, memmap::GPU.end, bus(0));
        if (arm[1] as usize) < memmap::GPU.end {
            return Err("the ARM's part of RAM ends below the renderer's GPU memory (gpu_mem too big)");
        }

        // Everything but the frame buffers starts zeroed.
        slice::<u64>(0, at::FRAMES / 8).fill(0);

        // Shaders, in the order code() expects.
        let code = slice::<u64>(at::CODE, at::CODE_SIZE / 8);
        let mut n = 0;
        for words in [&crate::shaders::LIT_TEXTURE[..], &crate::shaders::VERTEX[..], &crate::shaders::COORDINATE[..]] {
            code[n..n + words.len()].copy_from_slice(words);
            n += words.len();
        }

        let t = tiling::T32::new(lcd.0, lcd.1);
        if t.bytes() > at::LCD_TEXTURE_SIZE || lcd.0 > 2048 || lcd.1 > 2048 {
            return Err("the radio's LCD is too big for its texture memory");
        }
        self.lcd = lcd;
        Ok(())
    }

    fn lcd_layout(&self) -> tiling::T32 {
        tiling::T32::new(self.lcd.0, self.lcd.1)
    }

    fn lcd_texture(&mut self, k: usize) -> &'static mut [u32] {
        slice::<u32>([at::LCD_TEXTURE, at::LCD_TEXTURE_2][k], self.lcd_layout().bytes() / 4)
    }

    fn lcd_words(&self, k: usize) -> [u32; 2] {
        cl::texture_config(bus([at::LCD_TEXTURE, at::LCD_TEXTURE_2][k]), cl::texture::RGBA8888, self.lcd.0, self.lcd.1, true)
    }

    fn upload(&mut self) -> crate::model::Upload<'static> {
        crate::model::upload(
            slice::<u8>(at::VERTICES, at::VERTICES_SIZE),
            slice::<u8>(at::INDICES, at::INDICES_SIZE),
            slice::<u32>(at::TEXTURES, at::TEXTURES_SIZE / 4),
            bus(at::TEXTURES),
        )
    }

    fn prepare(&mut self, draws: &[Draw], node_of: &[u8], nodes: usize) -> Result<(u8, u8), &'static str> {
        if nodes > at::MAX_NODES {
            return Err("the model has more nodes than vertex uniform blocks");
        }
        let (frag, vert, coord, single) = code();
        let mut list = [cl::Draw { state: 0, attributes: 2, indices: 0, count: 0, max_index: 0 }; crate::model::MAX_DRAWS];
        for (i, d) in draws.iter().enumerate() {
            let unif = slice::<u32>(at::UNIFORMS + i * 16, 2);
            unif.copy_from_slice(&d.texture);
            let state = at::STATE + i * cl::GL_STATE_BYTES;
            cl::gl_state(
                slice::<u8>(state, cl::GL_STATE_BYTES),
                single,
                (frag, bus(at::UNIFORMS + i * 16)),
                (vert, bus(at::VERTEX_UNIFORMS + node_of[i] as usize * at::VERTEX_BLOCK)),
                (coord, bus(at::VERTEX_UNIFORMS + node_of[i] as usize * at::VERTEX_BLOCK)),
                &cl::attributes(bus(at::VERTICES + d.vertex_offset)),
            );
            list[i] = cl::Draw { state: bus(state), attributes: 2, indices: bus(at::INDICES + d.index_offset), count: d.count, max_index: d.max_index };
        }
        let list = &list[..draws.len()];

        // The lists: one binning list, built once; a render list per frame
        // buffer, rewritten each frame with the tiles that buffer needs.
        let (w, h) = self.size;
        let frame = cl::Frame {
            width: w,
            height: h,
            tile_alloc: bus(at::TILE_ALLOC),
            tile_alloc_size: at::TILE_ALLOC_SIZE as u32,
            tile_state: bus(at::TILE_STATE),
            clear_colour: renderer::CLEAR_COLOUR,
        };
        let mut bin = cl::Cl::new(slice::<u8>(at::BIN_CL, at::BIN_CL_SIZE));
        frame.binning_list(&mut bin, list);
        let Some(bin_len) = bin.finish() else { return Err("the binning list does not fit") };
        self.bin_len = bin_len;
        let (cols, rows) = frame.tiles();
        // A whole frame's list must fit, whatever the damage.
        {
            let mut r = cl::Cl::new(slice::<u8>(at::RENDER_CL, at::RENDER_CL_SIZE));
            frame.render_list(&mut r, bus(at::FRAMES));
            if r.finish().is_none() {
                return Err("a render list does not fit");
            }
        }
        if (w as u32, h as u32) != self.output {
            hvs::hw::install_filter();
        }
        self.guard = frame.guard_band();
        self.frame = Some(frame);
        say!("render: lists: bin {bin_len} bytes; {cols}x{rows} tiles");
        Ok((cols, rows))
    }

    fn screen_matrix(&self) -> math::Mat4 {
        math::to_guard_band(self.size.0, self.size.1, self.guard)
    }

    fn node_uniforms(&mut self, node: usize, m: &math::Mat4) {
        let block = slice::<u32>(at::VERTEX_UNIFORMS + node * at::VERTEX_BLOCK, 20);
        block.copy_from_slice(&cl::vertex_uniforms(m, self.guard));
    }

    fn draw_texture(&mut self, draw: usize, words: [u32; 2]) {
        slice::<u32>(at::UNIFORMS + draw * 16, 2).copy_from_slice(&words);
    }

    fn light(&mut self, i: usize, bits: u32) {
        unsafe { ptr::<u32>(at::VERTICES + i * crate::model::VERTEX_BYTES + 24).write_volatile(bits) };
    }

    fn free_buffer(&mut self) -> Option<usize> {
        let busy = [hvs::hw::head(), hvs::hw::current()];
        (0..3).find(|s| !busy.contains(&Some(*s)))
    }

    fn render_list(&mut self, slot: usize, tiles: &Tiles) {
        let frame = self.frame.expect("prepared");
        let mut rl = cl::Cl::new(slice::<u8>(at::RENDER_CL + slot * at::RENDER_CL_SIZE, at::RENDER_CL_SIZE));
        frame.render_list_of(&mut rl, bus(at::FRAMES + slot * at::FRAME_SIZE), tiles);
        self.render_len = rl.len();
    }

    fn bin(&mut self, timeout: u64) -> Result<(), v3d::Error> {
        v3d::bin(&self.job(0), timeout)
    }

    fn clear_caches(&mut self) {
        v3d::clear_caches()
    }

    fn start_render(&mut self, slot: usize) -> u32 {
        v3d::start_render(&self.job(slot))
    }

    fn wait_render(&mut self, rfc: u32, timeout: u64) -> Result<(), v3d::Error> {
        v3d::wait_render(rfc, timeout)
    }

    fn failed(&mut self, e: v3d::Error) {
        let s = v3d::state();
        say!("render: {} (CT0CS {:#x} CT0CA {:#x} CT1CS {:#x} CT1CA {:#x} PCS {:#x} BFC {} RFC {} ERRSTAT {:#x}); power-cycling V3D",
             e.text(), s[0], s[1], s[2], s[3], s[4], s[5] & 0xff, s[6] & 0xff, s[7]);
    }

    fn recover(&mut self) -> Result<(), &'static str> {
        v3d::recover().map(|_| ())
    }

    fn pixels(&mut self, slot: usize) -> (&'static mut [u32], usize) {
        (slice::<u32>(at::FRAMES + slot * at::FRAME_SIZE, self.size.0 as usize * self.size.1 as usize), self.size.0 as usize)
    }

    fn show(&mut self, slot: usize) {
        hvs::hw::write(slot, &self.plane(slot));
        hvs::hw::show(slot);
    }

    fn showing(&mut self, slot: usize) -> bool {
        hvs::hw::current() == Some(slot)
    }
}
