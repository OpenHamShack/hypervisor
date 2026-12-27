//! The renderer on the Pi 400: core 1 runs the front end's frame loop
//! (gfx3d::renderer, the Zero's) with V3D 4.2 and the firmware's frame
//! buffer as its `Gpu`.
//!
//! **What is drawn** is exactly what the Zero draws: the same vertices,
//! indices, texels, LCD, matrices, damage and cursor, from gfx3d. What
//! differs is how the GPU is told:
//! - Programs: the sibling kernel's V3D 4.2 transform pair and texturing fragment
//!   shader (qpu42, built by build.rs). The radio's 28-byte vertex is read
//!   unchanged; its attribute records pick out the position for both
//!   vertex-side shaders, and for the fragment shader's six varyings u,
//!   v, the light three times (as B, G, R) and w (1.0, as A).
//! - Textures: the 4.2 TMU's layouts and records (tex.rs), the LCD's
//!   converted every frame through the same micro-tile loop as the Zero's.
//! - Lists: Mesa's shape for a 4.2 frame (frame.rs), one-tile supertiles
//!   so a frame's render list names only the damaged tiles.
//! - The display: the firmware's frame buffer, three screens high, flipped
//!   with SET_VIRTUAL_OFFSET (display.rs). The sibling kernel presents on the Pi
//!   400 this way; it has no planes there yet (docs/pi400.md 5p), and the
//!   HVS on the BCM2711 has no permitted source for its display lists.
//!
//! V3D 4.2 runs with its MMU off and reads ARM physical addresses
//! (bcm2711::memmap::bus is the identity): all of our GPU memory is one
//! contiguous region below 1 GB, and so is the firmware's frame buffer.

use crate::display::Display;
use crate::upload::{Lcd, Tex42, attributes};
use crate::{cle, driver, frame, regs, tex};
use bcm2711::memmap;
use core::sync::atomic::Ordering::Relaxed;
use gfx3d::damage::{Rect, Tiles};
use gfx3d::math;
use gfx3d::model::Draw;
use gfx3d::renderer::{self, Gpu, Opened};
use gfx3d::share::STATS;
use gfx3d::texel::Utiles;
use gfx3d::time;

pub use gfx3d::renderer::{Panel, Report, report};

macro_rules! say {
    ($($arg:tt)*) => {{ bcm2711::uart::print_line(format_args!($($arg)*)); }};
}

/// Offsets in the renderer's GPU memory (bcm2711::memmap::GPU, 128 MB).
pub mod at {
    /// Shader code: fragment, vertex, coordinate.
    pub const CODE: usize = 0x1000;
    pub const CODE_SIZE: usize = 0x4000;
    /// Fragment uniforms, 16 bytes a draw: the lookup's two words.
    pub const FRAG_UNIFORMS: usize = 0x5000;
    /// Vertex uniforms, a block per asset node: 16 matrix words, the x and
    /// y scales, z's scale and offset (qpu42 `transform_uniforms`). The
    /// coordinate shader reads the first 18 of the same block.
    pub const VERTEX_UNIFORMS: usize = 0x6000;
    pub const VERTEX_BLOCK: usize = 80;
    pub const MAX_NODES: usize = (DEFAULTS - VERTEX_UNIFORMS) / VERTEX_BLOCK;
    const _: () = assert!(MAX_NODES >= gfx3d::renderer::MAX_NODES);
    const _: () = assert!(FRAG_UNIFORMS + 16 * gfx3d::model::MAX_DRAWS <= VERTEX_UNIFORMS);
    /// Default attribute values (16 vec4s of 0, 0, 0, 1): none of ours is
    /// missing, but the record must name some.
    pub const DEFAULTS: usize = 0x8000;
    /// A shader record a draw, its attribute records after it.
    pub const RECORDS: usize = 0x1_0000;
    pub const RECORD_BYTES: usize = 256;
    const _: () = assert!(RECORDS + RECORD_BYTES * gfx3d::model::MAX_DRAWS <= TEX_RECORDS);
    /// Texture and sampler records, 64 bytes a texture (state at +0,
    /// sampler at +32).
    pub const TEX_RECORDS: usize = 0x2_0000;
    pub const TEX_RECORDS_SIZE: usize = 0x1_0000;
    pub const BIN_CL: usize = 0x3_0000;
    pub const BIN_CL_SIZE: usize = 0x1_0000;
    /// A render list and a generic tile list per frame buffer.
    pub const RENDER_CL: usize = 0x4_0000;
    pub const RENDER_CL_SIZE: usize = 0x4000;
    pub const GENERIC: usize = 0x5_0000;
    pub const GENERIC_SIZE: usize = 0x100;
    pub const TILE_STATE: usize = 0x8_0000;
    pub const TILE_STATE_SIZE: usize = 0x8_0000;
    /// Tile allocation then the binner's overflow pool.
    pub const TILE_ALLOC: usize = 0x10_0000;
    pub const TILE_ALLOC_SIZE: usize = 0x50_0000;
    pub const OVERFLOW: usize = 0x60_0000;
    pub const OVERFLOW_SIZE: usize = 0x40_0000;
    pub const VERTICES: usize = 0x100_0000;
    pub const VERTICES_SIZE: usize = 0x40_0000;
    pub const INDICES: usize = 0x140_0000;
    pub const INDICES_SIZE: usize = 0x20_0000;
    /// The model's textures with their mip chains; UIF pads more than
    /// the Zero's T format, and level 0 is 32 KB aligned.
    pub const TEXTURES: usize = 0x200_0000;
    pub const TEXTURES_SIZE: usize = 0x180_0000;
    /// The LCD's two textures: any radio's LCD up to 1024 x 512.
    pub const LCD_TEXTURE: usize = 0x380_0000;
    pub const LCD_TEXTURE_SIZE: usize = 0x20_0000;
    /// `bench`'s lists: binning, generic, render.
    pub const SCRATCH: usize = LCD_TEXTURE + 2 * LCD_TEXTURE_SIZE;
    pub const SCRATCH_BIN: usize = 0x1_0000;
    pub const SCRATCH_RENDER: usize = 0x2_0000;
    const _: () = assert!(SCRATCH + SCRATCH_BIN + GENERIC_SIZE + SCRATCH_RENDER <= BENCH);
    /// An off-screen target for `bench`: up to 3840 x 2160.
    pub const BENCH: usize = 0x400_0000;
    pub const BENCH_SIZE: usize = 3840 * 2160 * 4;
    pub const END: usize = BENCH + BENCH_SIZE;
    const _: () = assert!(END <= 0x800_0000);
    const _: () = assert!(OVERFLOW + OVERFLOW_SIZE <= VERTICES);
    const _: () = assert!(TEXTURES + TEXTURES_SIZE <= LCD_TEXTURE);
    const _: () = assert!(LCD_TEXTURE + 2 * LCD_TEXTURE_SIZE <= BENCH);
}

/// The V3D block's hub and core 0, as the ARM sees them (legacy
/// 0x7EC0_0000; regs.rs).
const HUB: usize = bcm2711::PERIPH + 0xc0_0000;
const CORE: usize = HUB + regs::CORE0;
const BRIDGE: usize = bcm2711::PERIPH + (regs::BRIDGE - 0x7e00_0000);

fn ptr<T>(off: usize) -> *mut T {
    (memmap::GPU.start + off) as *mut T
}

fn gpu_addr(off: usize) -> u32 {
    memmap::bus(memmap::GPU.start + off)
}

fn slice<T>(off: usize, n: usize) -> &'static mut [T] {
    unsafe { core::slice::from_raw_parts_mut(ptr::<T>(off), n) }
}

/// The registers, through volatile accesses.
struct Bus;
impl driver::Mmio for Bus {
    fn read(&self, addr: usize) -> u32 {
        unsafe { (addr as *const u32).read_volatile() }
    }
    fn write(&self, addr: usize, value: u32) {
        unsafe { (addr as *mut u32).write_volatile(value) }
    }
}

struct Micros;
impl driver::Clock for Micros {
    fn micros(&self) -> u64 {
        time::us(time::now(), time::freq())
    }
}

#[repr(C, align(16))]
// As the Zero's: the loop's frame holds the upload's draw table and the
// pointer's state, and soft-float calls nest below that.
struct Stack([u8; 128 << 10]);
static mut STACK: Stack = Stack([0; 128 << 10]);

/// The firmware's frame buffer and how many whole screens it holds, from
/// `frame_buffer`, for core 1.
static mut FRAME: Option<(bcm2711::fb::Frame, u32)> = None;

/// The firmware's frame buffer for the renderer, asked for from core 0 at
/// boot (where the flat copy would ask for its own): the display's size
/// with no overscan, as many screens high as the firmware allows.
///
/// On the bench the firmware gave 1824x984 - 1920x1080 less its default
/// 48 pixels of overscan each side - and capped the virtual height at
/// 2560 lines. The card's config.txt is not ours to change, so the
/// overscan is turned off through the mailbox (SET_OVERSCAN, all zero)
/// and the full mode asked for; bcm2711::fb's own allocation is the
/// fallback. Every answer is printed.
#[cfg(target_arch = "aarch64")]
pub fn frame_buffer() -> Option<(bcm2711::fb::Frame, u32)> {
    use bcm2711::{fb, mbox};
    let mut o = [40, 0, 0x0004_800a, 16, 0, 0, 0, 0, 0, 0];
    let overscan = mbox::message(&mut o);
    let mut q = [32, 0, 0x0004_0003, 8, 0, 0, 0, 0];
    let size = mbox::message(&mut q).map(|_| (q[5], q[6]));
    say!("render: frame buffer: SET_OVERSCAN 0 answered {:?} {:?}; the display is {:?}", overscan.map(|_| ()), &o[5..9], size);
    let (w, h) = match size {
        Some((w, h)) if (w, h) != (1824, 984) && w > 0 && h > 0 && w <= 4096 && h <= 4096 => (w, h),
        _ => (1920, 1080),
    };
    let mut m = fb::request(w, h);
    if mbox::message(&mut m).is_some() {
        if let Some(f) = fb::parse(&m) {
            let n = fb::whole_screens(&m);
            say!("render: frame buffer: {}x{} (stride {}) at {:#x}, {n} screens", f.width, f.height, f.stride, f.base);
            return Some((f, n));
        }
    }
    say!("render: frame buffer: {w}x{h} refused ({:x?}); the firmware's own choice instead", &m[..]);
    let f = fb::allocate()?;
    let n = fb::screens();
    say!("render: frame buffer: {}x{} (stride {}) at {:#x}, {n} screens", f.width, f.height, f.stride, f.base);
    Some((f, n))
}

/// Start the renderer on core 1, drawing `model` (the radio's asset) or,
/// without one, the test scene, with `panel`'s controls moving and
/// answering the pointer, into `fb` (`frame_buffer`'s, with its screens). Call once, from core 0, with the EL2 MMU
/// on; core 0 goes on at once and never waits for it.
pub fn start(model: Option<&'static [u8]>, panel: Option<Panel>, fb: Option<(bcm2711::fb::Frame, u32)>) -> Result<(), bcm2711::smp::Error> {
    renderer::configure(model, panel);
    unsafe { FRAME = fb };
    let top = (&raw const STACK) as usize + core::mem::size_of::<Stack>();
    unsafe { bcm2711::smp::start(1, top, core_main, 0) }
}

fn print(args: core::fmt::Arguments) {
    bcm2711::uart::print_line(args);
}

extern "C" fn core_main(_: u64) -> ! {
    renderer::set_say(print);
    #[allow(static_mut_refs)]
    let e = match unsafe { FRAME } {
        Some((_, n)) if n < 2 => "the frame buffer holds fewer than two screens",
        Some((fb, n)) => renderer::run(&mut V3d42::new(Display::new(fb, n as usize))),
        None => "no frame buffer",
    };
    STATS.state.store(3, Relaxed);
    say!("render: stopped: {e}; the guest runs on");
    loop {
        unsafe { core::arch::asm!("wfe") };
    }
}

/// The Pi 400's V3D 4.2 and display, with their memory (`at`).
pub struct V3d42 {
    display: Display,
    size: (u16, u16),
    lcd: (u32, u32),
    setup: Option<frame::Setup>,
    tiling: Option<frame::Tiling>,
    bin_len: usize,
    render_len: [usize; 3],
    /// The LCD's two textures' lookup words.
    lcd_words: [[u32; 2]; 2],
    draws: usize,
    benched: bool,
}

impl V3d42 {
    pub fn new(display: Display) -> Self {
        V3d42 { display, size: (0, 0), lcd: (0, 0), setup: None, tiling: None, bin_len: 0, render_len: [0; 3], lcd_words: [[0; 2]; 2], draws: 0, benched: false }
    }

    fn write_render_list(&mut self, slot: usize, tiles: Option<&Tiles>) {
        let (setup, tiling) = (self.setup.expect("prepared"), self.tiling.expect("prepared"));
        let mut rl = cle::ControlList::over(slice::<u8>(at::RENDER_CL + slot * at::RENDER_CL_SIZE, at::RENDER_CL_SIZE));
        let g = gpu_addr(at::GENERIC + slot * at::GENERIC_SIZE);
        frame::render_list(&mut rl, &setup, &tiling, gpu_addr(at::TILE_ALLOC), (g, g + generic_len()), tiles);
        self.render_len[slot] = rl.finish().unwrap_or(usize::MAX);
    }

    fn timeout_us(timeout: u64) -> u64 {
        time::us(timeout, time::freq())
    }

    fn bin_memory() -> driver::BinMemory {
        driver::BinMemory {
            tile_alloc: gpu_addr(at::TILE_ALLOC),
            tile_alloc_bytes: at::TILE_ALLOC_SIZE as u32,
            tile_state: gpu_addr(at::TILE_STATE),
            overflow: Some((gpu_addr(at::OVERFLOW), at::OVERFLOW_SIZE as u32)),
        }
    }
}

/// Power V3D through the firmware, as the sibling kernel's gpu42.rs found it
/// must be on the Pi 400: SET_ENABLE_QPU, then power domain 11 and the
/// V3D clock's own on/off state (the enable leaves the clock off), the
/// clock at its maximum, and the block's bus bridge opened - the
/// firmware leaves it shut, and the block reads 0xdeadbeef behind it.
fn power_up() -> Result<driver::Identity, &'static str> {
    use bcm2711::mbox::call;
    const ENABLE_QPU: u32 = 0x0003_0012;
    const SET_DOMAIN_STATE: u32 = 0x0003_8030;
    const DOMAIN_V3D: u32 = 11;
    const GET_CLOCK_STATE: u32 = 0x0003_0001;
    const SET_CLOCK_STATE: u32 = 0x0003_8001;
    const GET_MAX_CLOCK_RATE: u32 = 0x0003_0004;
    const SET_CLOCK_RATE: u32 = 0x0003_8002;
    const CLOCK_V3D: u32 = 5;
    call(ENABLE_QPU, [1, 0, 0]).ok_or("the firmware would not enable the QPUs")?;
    let _ = call(SET_DOMAIN_STATE, [DOMAIN_V3D, 1, 0]);
    if call(GET_CLOCK_STATE, [CLOCK_V3D, 0, 0]).is_some_and(|v| v[1] & 1 == 0) {
        let _ = call(SET_CLOCK_STATE, [CLOCK_V3D, 1, 0]);
    }
    if let Some([_, max]) = call(GET_MAX_CLOCK_RATE, [CLOCK_V3D, 0, 0]).filter(|v| v[1] != 0) {
        let _ = call(SET_CLOCK_RATE, [CLOCK_V3D, max, 0]);
    }
    time::delay_us(50_000);
    for off in regs::BRIDGE_CTRL {
        let a = BRIDGE + off;
        let v = unsafe { (a as *const u32).read_volatile() };
        if v & 1 != 0 {
            unsafe { (a as *mut u32).write_volatile(regs::BRIDGE_PASSWORD | (v & !1)) };
            let t0 = time::now();
            while unsafe { (a as *const u32).read_volatile() } & 2 != 0 && time::us(time::now() - t0, time::freq()) < 10_000 {}
        }
    }
    driver::identify(&Bus, HUB + regs::hub::IDENT0, CORE).ok_or("no V3D 4.2 answering after power-up")
}

/// The V3D clock now and at most, Hz.
fn clocks() -> (u32, u32) {
    let now = bcm2711::mbox::call(0x0003_0002, [5, 0, 0]).map_or(0, |v| v[1]);
    let max = bcm2711::mbox::call(0x0003_0004, [5, 0, 0]).map_or(0, |v| v[1]);
    (now, max)
}

impl Gpu for V3d42 {
    type Error = driver::Hung;
    type Lcd = Lcd;
    type Tex = Tex42<'static>;

    fn output(&mut self) -> Option<Opened> {
        let (w, h) = self.display.size();
        // Rendered at the display's own size: damaged tiles only, as on
        // the Zero, and V3D 4.2 renders a whole frame in a fraction of
        // the Zero's time besides (the `bench` lines say how much).
        self.size = (w as u16, h as u16);
        Some(Opened { size: self.size, output: (w, h) })
    }

    fn open(&mut self, (w, h): (u16, u16), lcd: (u32, u32)) -> Result<(), &'static str> {
        if w as u32 > 4096 || h as u32 > 4096 {
            return Err("the display is bigger than the render lists allow");
        }
        let id = power_up()?;
        let (now, max) = clocks();
        say!("render: core 1 at EL2; display {w}x{h}; V3D {}.{} {} QPUs, VPM {} KB, hub revision {}, at {} MHz (max {})",
             id.core.version / 10, id.core.version % 10, id.core.qpus(), id.core.vpm_bytes / 1024, id.hub.revision, now / 1_000_000, max / 1_000_000);
        say!("render: GPU memory {:#x}..{:#x} (V3D reads it at its physical address); frame buffer {:#x}, {} screens of {}x{} (stride {})",
             memmap::GPU.start, memmap::GPU.end, self.display.base(), self.display.screens(), w, h, self.display.stride());

        // Everything but the off-screen target starts zeroed.
        slice::<u64>(0, at::BENCH / 8).fill(0);
        let code = slice::<u64>(at::CODE, at::CODE_SIZE / 8);
        let mut n = 0;
        for words in [&crate::shaders::FRAGMENT[..], &crate::shaders::VERTEX[..], &crate::shaders::COORDINATE[..]] {
            code[n..n + words.len()].copy_from_slice(words);
            n += words.len();
        }
        for d in slice::<u32>(at::DEFAULTS, 64).chunks_exact_mut(4) {
            d[3] = 1.0f32.to_bits();
        }

        // The LCD's two textures and their records, after the model's
        // records' room (the model's go first: `upload` starts them at 2).
        let layout = Lcd::new(lcd.0, lcd.1);
        if layout.bytes() > at::LCD_TEXTURE_SIZE || lcd.0 > 1024 || lcd.1 > 1024 {
            return Err("the radio's LCD is too big for its texture memory");
        }
        self.lcd = lcd;
        let mut none: [u8; 0] = [];
        let mut t = Tex42::new(&mut none, 0, slice::<u8>(at::TEX_RECORDS, 128), gpu_addr(at::TEX_RECORDS));
        let (tw, th) = layout.texture_size();
        let chain = tex::Chain::of(tw, th, 1);
        for k in 0..2 {
            self.lcd_words[k] = t.record(gpu_addr(at::LCD_TEXTURE + k * at::LCD_TEXTURE_SIZE), &chain, tw, th, true)?;
        }
        self.display.open();
        Ok(())
    }

    fn lcd_layout(&self) -> Lcd {
        Lcd::new(self.lcd.0, self.lcd.1)
    }

    fn lcd_texture(&mut self, k: usize) -> &'static mut [u32] {
        slice::<u32>(at::LCD_TEXTURE + k * at::LCD_TEXTURE_SIZE, self.lcd_layout().bytes() / 4)
    }

    fn lcd_words(&self, k: usize) -> [u32; 2] {
        self.lcd_words[k]
    }

    fn upload(&mut self) -> gfx3d::model::Upload<'static, Tex42<'static>> {
        let mut t = Tex42::new(
            slice::<u8>(at::TEXTURES, at::TEXTURES_SIZE),
            gpu_addr(at::TEXTURES),
            slice::<u8>(at::TEX_RECORDS, at::TEX_RECORDS_SIZE),
            gpu_addr(at::TEX_RECORDS),
        );
        t.skip(2); // the LCD's, made by `open`
        gfx3d::model::Upload::new(slice::<u8>(at::VERTICES, at::VERTICES_SIZE), slice::<u8>(at::INDICES, at::INDICES_SIZE), t)
    }

    fn prepare(&mut self, draws: &[Draw], node_of: &[u8], nodes: usize) -> Result<(u8, u8), &'static str> {
        if nodes > at::MAX_NODES {
            return Err("the model has more nodes than vertex uniform blocks");
        }
        let (w, h) = self.size;
        let setup = frame::Setup { width: w, height: h, clear: renderer::CLEAR_COLOUR, bgra: !self.display.red_low(), half: (w as f32 / 2.0, h as f32 / 2.0), y_down: true };
        let tiling = frame::Tiling::of(w, h, u32::MAX);
        if tiling.tile_state_bytes() as usize > at::TILE_STATE_SIZE || (tiling.tiles() * 128) as usize > at::TILE_ALLOC_SIZE / 2 {
            return Err("the frame has more tiles than the binner's memory");
        }
        let fs = gpu_addr(at::CODE);
        let vs = fs + crate::shaders::FRAGMENT.len() as u32 * 8;
        let cs = vs + crate::shaders::VERTEX.len() as u32 * 8;
        let mut bcl = cle::ControlList::over(slice::<u8>(at::BIN_CL, at::BIN_CL_SIZE));
        frame::binning_head(&mut bcl, &setup);
        bcl.cfg_bits_full(&frame::OPAQUE);
        bcl.blend_enables(0);
        // The screen samples the LCD's picture in the corner of its
        // power-of-two texture (upload.rs, `Lcd`).
        let layout = Lcd::new(self.lcd.0, self.lcd.1);
        let (tw, th) = layout.texture_size();
        let (su, sv) = (self.lcd.0 as f32 / tw as f32, self.lcd.1 as f32 / th as f32);
        for d in draws.iter().filter(|d| d.screen) {
            // The vertices its indices use (the test box's screen shares
            // its vertex range with the box).
            let idx = slice::<u16>(at::INDICES + d.index_offset, d.count as usize);
            let (lo, hi) = (idx.iter().min().copied().unwrap_or(0), idx.iter().max().copied().unwrap_or(0));
            for k in lo as usize..=hi as usize {
                let v = slice::<f32>(at::VERTICES + d.vertex_offset + k * gfx3d::model::VERTEX_BYTES + 16, 2);
                v[0] *= su;
                v[1] *= sv;
            }
        }
        for (i, d) in draws.iter().enumerate() {
            slice::<u32>(at::FRAG_UNIFORMS + i * 16, 2).copy_from_slice(&d.texture);
            let vu = gpu_addr(at::VERTEX_UNIFORMS + node_of[i] as usize * at::VERTEX_BLOCK);
            let rec = cle::ShaderRecord {
                fs_code: fs,
                fs_uniforms: gpu_addr(at::FRAG_UNIFORMS + i * 16),
                vs_code: vs,
                vs_uniforms: vu,
                cs_code: cs,
                cs_uniforms: vu,
                default_attributes: gpu_addr(at::DEFAULTS),
                fs_varyings: crate::shaders::VARYINGS,
                cs_output_segments: 1,
                vs_output_segments: (4 + crate::shaders::VARYINGS).div_ceil(8),
                fs_4way: true,
                vs_4way: true,
                vs_final: true,
                fs_uses_w: true,
            };
            let attrs = attributes(gpu_addr(at::VERTICES + d.vertex_offset));
            let r = slice::<u8>(at::RECORDS + i * at::RECORD_BYTES, at::RECORD_BYTES);
            r[..cle::ShaderRecord::BYTES].copy_from_slice(&rec.pack());
            for (k, a) in attrs.iter().enumerate() {
                let o = cle::ShaderRecord::BYTES + k * cle::AttributeRecord::BYTES;
                r[o..o + cle::AttributeRecord::BYTES].copy_from_slice(&a.pack());
            }
            frame::draw(&mut bcl, gpu_addr(at::RECORDS + i * at::RECORD_BYTES), attrs.len() as u8, gpu_addr(at::INDICES + d.index_offset), d.count * 2, d.count);
        }
        bcl.flush();
        self.bin_len = bcl.finish().ok_or("the binning list does not fit")?;
        // A generic tile list per frame buffer (its store names the
        // buffer).
        for slot in 0..self.display.screens() {
            let target = self.display.target(slot);
            let mut g = cle::ControlList::over(slice::<u8>(at::GENERIC + slot * at::GENERIC_SIZE, at::GENERIC_SIZE));
            frame::generic_list(&mut g, &setup, &target);
            g.finish().ok_or("a generic tile list does not fit")?;
        }
        self.setup = Some(setup);
        self.tiling = Some(tiling);
        // A whole frame's render list must fit, whatever the damage.
        self.write_render_list(0, None);
        if self.render_len[0] == usize::MAX {
            return Err("a render list does not fit");
        }
        say!("render: lists: bin {} bytes; {}x{} tiles, supertiles {}x{} of {}x{}",
             self.bin_len, tiling.tiles_x, tiling.tiles_y, tiling.supertiles_x, tiling.supertiles_y, tiling.supertile_w, tiling.supertile_h);
        self.draws = draws.len();
        Ok((tiling.tiles_x.min(255) as u8, tiling.tiles_y.min(255) as u8))
    }

    fn screen_matrix(&self) -> math::Mat4 {
        // The shaders take GL clip coordinates; the viewport scales are
        // uniforms (frame::Setup::scales).
        [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]]
    }

    fn node_uniforms(&mut self, node: usize, m: &math::Mat4) {
        let (xs, ys) = self.setup.expect("prepared").scales();
        let block = slice::<u32>(at::VERTEX_UNIFORMS + node * at::VERTEX_BLOCK, 20);
        for (o, v) in block.iter_mut().zip(m.iter().flatten().chain(&[xs, ys, 0.5, 0.5])) {
            *o = v.to_bits();
        }
    }

    fn draw_texture(&mut self, draw: usize, words: [u32; 2]) {
        slice::<u32>(at::FRAG_UNIFORMS + draw * 16, 2).copy_from_slice(&words);
    }

    fn light(&mut self, i: usize, bits: u32) {
        unsafe { ptr::<u32>(at::VERTICES + i * gfx3d::model::VERTEX_BYTES + 24).write_volatile(bits) };
    }

    fn free_buffer(&mut self) -> Option<usize> {
        self.display.free()
    }

    fn render_list(&mut self, slot: usize, tiles: &Tiles) {
        self.write_render_list(slot, Some(tiles));
    }

    fn bin(&mut self, timeout: u64) -> Result<(), driver::Hung> {
        // The first bin, with the camera's uniforms written: measure the
        // whole radio off screen first (`bench`).
        if !self.benched {
            self.benched = true;
            bench(self);
        }
        barrier();
        driver::bin(&Bus, &Micros, CORE, &Self::bin_memory(), gpu_addr(at::BIN_CL), gpu_addr(at::BIN_CL + self.bin_len), Self::timeout_us(timeout), || {}).map(|_| ())
    }

    fn clear_caches(&mut self) {
        // The render's start invalidates V3D's caches itself
        // (driver::render_start); the ARM's writes need only be out.
        barrier();
    }

    fn start_render(&mut self, slot: usize) -> u32 {
        barrier();
        let a = gpu_addr(at::RENDER_CL + slot * at::RENDER_CL_SIZE);
        driver::render_start(&Bus, CORE, a, a + self.render_len[slot] as u32)
    }

    fn wait_render(&mut self, rfc: u32, timeout: u64) -> Result<(), driver::Hung> {
        let t0 = time::now();
        while !driver::render_finished(&Bus, CORE, rfc) {
            if time::now() - t0 > timeout {
                let after = driver::snapshot(&Bus, CORE);
                use driver::Mmio;
                Bus.write(CORE + regs::core::CT1CS, regs::core::CS_RESET);
                return Err(driver::Hung { micros: Self::timeout_us(timeout), before: after, after });
            }
            core::hint::spin_loop();
        }
        barrier();
        Ok(())
    }

    fn failed(&mut self, e: driver::Hung) {
        use driver::Mmio;
        let r = |o| Bus.read(CORE + o);
        say!("render: V3D hung after {} us (CT0CS {:#x} CT0CA {:#x} CT1CS {:#x} CT1CA {:#x} PCS {:#x} BFC {} RFC {} BPCS {:#x} ERR_STAT {:#x}); power-cycling V3D",
             e.micros, r(regs::core::CT0CS), r(regs::core::CT0CA), e.after.ct1cs, e.after.ct1ca, e.after.pcs, e.after.bfc & 0xff, e.after.rfc & 0xff, r(regs::core::BPCS), r(regs::core::ERR_STAT));
    }

    fn recover(&mut self) -> Result<(), &'static str> {
        let _ = bcm2711::mbox::call(0x0003_0012, [0, 0, 0]);
        time::delay_us(1000);
        power_up().map(|_| ())
    }

    fn pixels(&mut self, slot: usize) -> (&'static mut [u32], usize) {
        self.display.pixels(slot)
    }

    fn pixels_written(&mut self, slot: usize, r: Rect) {
        self.display.written(slot, r);
    }

    fn show(&mut self, slot: usize) {
        self.display.show(slot);
    }

    fn showing(&mut self, slot: usize) -> bool {
        self.display.showing(slot)
    }
}

/// The ARM's writes to GPU memory (normal non-cacheable) and the frame
/// buffer out before V3D is started, and V3D's done before the ARM reads.
fn barrier() {
    unsafe { core::arch::asm!("dsb sy") };
}

/// The generic tile list's length (the same for every buffer).
fn generic_len() -> u32 {
    let mut buf = [0u8; at::GENERIC_SIZE];
    let mut g = cle::ControlList::over(&mut buf);
    let s = frame::Setup { width: 64, height: 64, clear: 0, bgra: false, half: (1.0, 1.0), y_down: false };
    frame::generic_list(&mut g, &s, &frame::Target { width: 64, height: 64, stride_bytes: 256, address: 0 });
    g.len() as u32
}

/// The off-screen target `bench` renders into.
fn bench_target(w: u16, h: u16) -> frame::Target {
    frame::Target { width: w, height: h, stride_bytes: w as u32 * 4, address: gpu_addr(at::BENCH) }
}

/// Once, at the first frame's bin: the whole radio binned and rendered
/// off screen, timed - what a frame with every tile out of date costs, at
/// the display's size and at 4K, which the Pi 400 can drive but the
/// capture stick cannot take. It uses its own target, generic list and
/// lists (`at::SCRATCH`), the frame's draws and their uniforms with the
/// viewport's scales changed for each size and put back after; the tile
/// lists it leaves are binned over by the frame that called it.
fn bench(g: &mut V3d42) {
    let (w, h) = g.size;
    let frame_setup = g.setup.expect("prepared");
    let scales = |s: &frame::Setup| {
        let (xs, ys) = s.scales();
        for b in slice::<u32>(at::VERTEX_UNIFORMS, at::MAX_NODES * at::VERTEX_BLOCK / 4).chunks_exact_mut(at::VERTEX_BLOCK / 4) {
            b[16] = xs.to_bits();
            b[17] = ys.to_bits();
        }
    };
    let mut head_buf = [0u8; 256];
    let mut head = cle::ControlList::over(&mut head_buf);
    frame::binning_head(&mut head, &frame_setup);
    let head_len = head.len();
    for (bw, bh) in [(w, h), (3840, 2160)] {
        if bw as usize * bh as usize * 4 > at::BENCH_SIZE {
            continue;
        }
        let setup = frame::Setup { width: bw, height: bh, half: (bw as f32 / 2.0, bh as f32 / 2.0), ..frame_setup };
        let tiling = frame::Tiling::of(bw, bh, u32::MAX);
        if tiling.tile_state_bytes() as usize > at::TILE_STATE_SIZE || (tiling.tiles() * 128) as usize > at::TILE_ALLOC_SIZE / 2 {
            continue;
        }
        // The binning list: this size's head, then the frame's draws
        // (everything after its own head).
        let mut bcl = cle::ControlList::over(slice::<u8>(at::SCRATCH, at::SCRATCH_BIN));
        frame::binning_head(&mut bcl, &setup);
        let n = bcl.len();
        let draws = slice::<u8>(at::BIN_CL + head_len, g.bin_len - head_len);
        slice::<u8>(at::SCRATCH + n, draws.len()).copy_from_slice(draws);
        let bin_len = n + draws.len();
        let generic = at::SCRATCH + at::SCRATCH_BIN;
        let mut gl = cle::ControlList::over(slice::<u8>(generic, at::GENERIC_SIZE));
        frame::generic_list(&mut gl, &setup, &bench_target(bw, bh));
        let rcl = generic + at::GENERIC_SIZE;
        let mut rl = cle::ControlList::over(slice::<u8>(rcl, at::SCRATCH_RENDER));
        frame::render_list(&mut rl, &setup, &tiling, gpu_addr(at::TILE_ALLOC), (gpu_addr(generic), gpu_addr(generic) + gl.len() as u32), None);
        let Some(rl_len) = rl.finish() else { continue };
        scales(&setup);
        barrier();
        let t0 = time::now();
        let b = driver::bin(&Bus, &Micros, CORE, &V3d42::bin_memory(), gpu_addr(at::SCRATCH), gpu_addr(at::SCRATCH + bin_len), 500_000, || {});
        let t1 = time::now();
        let r = b.and_then(|_| driver::render_queued(&Bus, &Micros, CORE, gpu_addr(rcl), gpu_addr(rcl + rl_len), 500_000, || {}));
        let t2 = time::now();
        let f = time::freq();
        match r {
            Ok(_) => say!("render: bench: the whole radio off screen at {bw}x{bh} ({} tiles, {} draws): bin {} us, render {} us",
                          tiling.tiles(), g.draws, time::us(t1 - t0, f), time::us(t2 - t1, f)),
            Err(e) => {
                g.failed(e);
                let _ = g.recover();
            }
        }
    }
    scales(&frame_setup);
}
