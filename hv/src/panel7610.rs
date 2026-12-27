//! The flat panel on core 1 (the `panel2d` feature): the radio's LCD large
//! and a strip of keys, in place of the 3D radio, for the Pi 4 with the
//! official 7-inch touchscreen (input::flat says why and lays it out).
//!
//! Core 1 because it is the renderer's core and free when there is no 3D
//! radio: core 0 runs the guest and pays for every microsecond at EL2, so
//! the scaling never happens there (the milestone-2 flat copy did it from
//! core 0's tick, at whole scales only). Each frame, about 30 a second:
//! the planes core 0 publishes (gfx3d share::LCD, as for the renderer) are
//! composited into a linear buffer, scaled 1.5x by nearest pixel into the
//! firmware's frame buffer and cleaned out to RAM for the GPU's scan-out;
//! then the pointer word goes through input::flat's gestures, whose
//! fpctl lines reach core 0 by input::QUEUE, as the 3D gestures' do. The
//! strip is redrawn only when a key's pressed look changes.
//!
//! No page flip: one screen, written in place. A row may show half of two
//! frames for one refresh; for a radio's display that is invisible.

use crate::gfx::{compose, share};
use crate::host::fb::Frame;
use crate::terminus;
use input::flat::{Cell, Corner, Corners, Flat, Layout, Light, Rect, Sleep, Verdict};
#[cfg(feature = "picked")]
use input::flat::{Back, BackStep};

#[cfg(all(feature = "ic7610-hdmi", feature = "picked"))]
compile_error!("ic7610-hdmi is an external monitor; use picked separately for the touchscreen");

/// IC-7610 CI-V reference guide, Display / External Display Resolution:
/// 800x480 or 800x600. Select the standard 60-Hz 800x600 monitor mode.
#[cfg(feature = "ic7610-hdmi")]
pub const EXTERNAL_MODE: (u32, u32) = (800, 600);

/// The radio's own strip of keys (input::flat says why these).
#[cfg(feature = "ic7300")]
const STRIP: &[Cell] = &input::flat::IC7300_STRIP;
#[cfg(feature = "ic9700")]
const STRIP: &[Cell] = &input::flat::IC9700_STRIP;
#[cfg(feature = "ic705")]
const STRIP: &[Cell] = &input::flat::IC705_STRIP;
#[cfg(feature = "ic7610")]
const STRIP: &[Cell] = &[]; // main CPU only; the LCD belongs to the display CPU

/// The back key's second tap, from core 1 to core 0's tick (picked.rs),
/// which saves the radio's settings and resets into the picker.
#[cfg(feature = "picked")]
pub static BACK: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);

/// Whether this build has the USB I/Q key (and its page).
const IQ_KEY: bool = cfg!(feature = "deck")                                  ;

const LCD_W: u32 = crate::radio::LCD_WIDTH;
const LCD_H: u32 = crate::radio::LCD_HEIGHT;
const FRAME_US: u64 = 33_000;
/// The screen goes dark after this long with no touch (input::flat Sleep):
/// ten minutes, or ICOM_HV_SCREEN_OFF_S at build time (0 never).
fn screen_off_ms() -> u64 {
    option_env!("ICOM_HV_SCREEN_OFF_S").and_then(|s| s.parse::<u64>().ok()).unwrap_or(600) * 1000
}
/// The firmware's property tags for the light: blank the frame buffer
/// (documented: 1 blank, 0 shown), and the panel's backlight level
/// (0..255). Both are sent and both answers logged, since which one the
/// official panel obeys under the firmware's own driver was not known
/// when this was written.
const BLANK_SCREEN: u32 = 0x0004_0002;
const SET_BACKLIGHT: u32 = 0x0004_800f;

const BG: u32 = 0x0000_0000;
/// The start-up logo's least time on screen.
const LOGO_MS: u64 = 1500;
const LOGO_LINE: u32 = 0x00d0_d8e0;
const LOGO_SCREEN: u32 = 0x0030_70b0;
const LOGO_KNOB: u32 = 0x0080_8890;
pub(crate) const KEY: u32 = 0x0030_3438;
pub(crate) const KEY_DOWN: u32 = 0x0070_7880;
pub(crate) const EDGE: u32 = 0x0060_6870;
pub(crate) const INK: u32 = 0x00f0_f0f0;
/// The back key's prompt, and the key while it waits for the second tap.
#[cfg(feature = "picked")]
const WARN: u32 = 0x00e0_a040;

#[allow(dead_code)] // only its size and address are used
struct Stack([u8; 64 << 10]);
static mut STACK: Stack = Stack([0; 64 << 10]);
static mut FRAME: Option<Frame> = None;
static mut LCD: [u32; (LCD_W * LCD_H) as usize] = [0; (LCD_W * LCD_H) as usize];
#[cfg(all(feature = "ic7610-dual", feature = "net"))]
static mut LCD_READBACK: [u16; (LCD_W * LCD_H) as usize] = [0; (LCD_W * LCD_H) as usize];

/// Start core 1 on the panel, drawing into `f`.
pub fn start(f: Frame) -> Result<(), crate::host::smp::Error> {
    unsafe { FRAME = Some(f) };
    let top = (&raw const STACK) as usize + core::mem::size_of::<Stack>();
    let entry = if cfg!(feature = "ic7610-hdmi") { mirror_main } else { core_main };
    unsafe { crate::host::smp::start(if cfg!(feature = "ic7610-dual") { 2 } else { 1 }, top, entry, 0) }
}

/// The external monitor centres the unscaled SUB image, as the radio's DVI
/// output does (800x480 at y=60 on the 800x600 monitor).
/// This worker has no pointer, host keys, logo or host sleep policy.
/// Main and SUB keep cores 0/1; composition and scaling stay on core 2.
extern "C" fn mirror_main(_: u64) -> ! {
    use gfx3d::texel::Utiles;
    let f = unsafe { FRAME.unwrap() };
    let tex = gfx3d::texel::Lt { w: LCD_W, h: LCD_H };
    let period = FRAME_US * hv_core::arch::cntfrq_el0() / 1_000_000;
    unsafe { crate::host::fb::mirror(&f, 1, 1, |_, _| 0) };
    let mut first = true;
    loop {
        let start = crate::now();
        if composite_lcd(&tex) {
            #[allow(static_mut_refs)]
            let src = unsafe { &LCD[..] };
            unsafe { crate::host::fb::mirror_centered(&f, LCD_W as usize, LCD_H as usize,
                |x, y| src[tex.offset(x as u32, y as u32)]) };
            if first {
                crate::host::uart::print_line(format_args!(
                    "icom-hv: external display first frame: {}x{} -> {}x{}", LCD_W, LCD_H, f.width, f.height));
                first = false;
            }
        }
        while crate::now() - start < period { core::hint::spin_loop(); }
    }
}

extern "C" fn core_main(_: u64) -> ! {
    #[allow(static_mut_refs)]
    let f = unsafe { FRAME.unwrap() };
    // The official 7-inch panel is the 800x480 display we know; its pixels
    // are not square. Anything else is taken to have square pixels.
    // On it the radio's screen is drawn at its real size (a design choice):
    // the IC-7300's 95 x 54 mm. Anything else is taken to have square
    // pixels, and the LCD fills what room there is.
    let display = (f.width as u32, f.height as u32);
    let layout = if display == (LCD_W, LCD_H) {
        // A radio whose own LCD is the panel's size (the IC-7610's 7-inch
        // 800x480) is at its real size filling the screen, pixel for pixel.
        // Drawn at the IC-7300's 95 x 54 mm like the others, it was squashed
        // and hard to read (25 Nov). The strip has no room, so its
        // keys go, as they do when a stream controller is plugged in.
        let mut l = Layout::new(display, (LCD_W, LCD_H), STRIP.len(), (1, 1)).without_strip();
        l.lcd = Rect { x: 0, y: 0, w: LCD_W, h: LCD_H };
        l
    } else if display == (800, 480) {
        // All three radios' LCDs are the same 4.3-inch 480x272 panel.
        Layout::sized(display, (LCD_W, LCD_H), STRIP.len(), Layout::IC7300_ON_SEVEN_INCH)
    } else {
        Layout::new(display, (LCD_W, LCD_H), STRIP.len(), (1, 1))
    };
    let mut flat = Flat::new(layout, STRIP);
    // A stream controller plugged in carries the strip's keys (input::deck),
    // so the strip goes and the LCD is centred in the whole height; pulled
    // out, the strip comes back. Checked every frame.
    let bare = layout.without_strip();
    let mut deck = false;
    let mut sleep = Sleep::new(screen_off_ms());
    #[cfg(feature="net")] let mut brightness=100;
    let px = |c: u32| pixel(&f, c);
    #[cfg(feature = "picked")]
    let mut back = layout.back().map(Back::new);
    #[cfg(feature = "picked")]
    let mut back_drawn: Option<bool> = None;
    // Over a full-screen LCD the back and I/Q keys hide until a long press
    // in their corner (input::flat Corners: the IC-7610 draws there in some
    // views); in every other layout they are simply there, as before.
    let mut corners = Corners::new(&layout, cfg!(feature = "picked"), IQ_KEY);
    fill(&f, 0, 0, f.width as u32, f.height as u32, px(BG));
    draw_logo(&f, &px);
    let mut logo = true;
    #[cfg(feature = "deck")]
    let mut iq_page: Option<crate::iqpage::Page> = None;
    #[cfg(feature = "deck")]
    let mut iq_presses = input::share::POINTER.get().presses;
    let freq = hv_core::arch::cntfrq_el0();
    let t0 = crate::now();
    #[cfg(feature="pidebug")] let mut crash = crate::crash_overlay::Overlay::new(&input::share::POINTER.get());
    let mut drawn: Option<Option<usize>> = None;
    #[cfg(feature="net")] let mut recovery = crate::settings_recovery::Overlay::new();
    #[cfg(feature="net")] let mut recovery_surface = crate::settings_canvas::Surface::new(f, 1);
    #[cfg(feature="usb-audio")] let mut usb_prompt = crate::usb_speaker_prompt::Overlay::new();
    let tex = gfx3d::texel::Lt { w: LCD_W, h: LCD_H };
    loop {
        let start = crate::now();
        let panel_perf = hv_core::perf::Scope::new(hv_core::perf::PANEL);
        let now_ms = (start - t0) * 1000 / freq;
        #[cfg(feature = "ic7610-dual")]
        let composed = composite_lcd(&tex);

        // Touch first: a dark screen is woken by it, and the waking touch
        // goes no further.
        let s = input::share::POINTER.get();
        #[cfg(feature="net")] {sleep.after_ms=bcm2710_net::settings::SLEEP_S.load(core::sync::atomic::Ordering::Relaxed) as u64*1000;}
        #[cfg(feature="net")] {let level=bcm2710_net::settings::BRIGHTNESS.load(core::sync::atomic::Ordering::Relaxed);if level!=brightness{brightness=level;if !sleep.dark(){set_light(true);}}}
        let (light, live) = sleep.step(&s, now_ms);
        #[cfg(feature="pidebug")] let live = live && !crash.step(&f,&s);
        match light {
            Light::TurnOff => set_light(false),
            Light::TurnOn => {
                set_light(true);
                drawn = None;
            }
            Light::Stay => {}
        }
        #[cfg(feature="net")]
        {
            if bcm2710_net::settings::recovery_needed() { set_light(true); }
            match recovery.step(&mut recovery_surface, &s, live, |_| false) {
                crate::settings_recovery::State::Open => {
                    let mut wake = s; wake.down = true; let _ = sleep.step(&wake, now_ms);
                    flat.skip(&s); corners.skip(&s);
                    #[cfg(feature="picked")] if let Some(b) = back.as_mut() { b.skip(&s); }
                    drop(panel_perf);
                    while crate::now()-start < FRAME_US*freq/1_000_000 { core::hint::spin_loop(); }
                    continue;
                }
                crate::settings_recovery::State::Closed => {
                    logo = false; drawn = None;
                    fill(&f, 0, 0, f.width as u32, f.height as u32, px(BG));
                    #[cfg(feature="picked")] { back_drawn = None; }
                }
                crate::settings_recovery::State::Absent => {}
            }
        }
        #[cfg(feature="usb-audio")]
        match usb_prompt.step(&f) {
            crate::usb_speaker_prompt::State::Open => {
                let mut wake = s; wake.down = true;
                let _ = sleep.step(&wake,now_ms);
                flat.skip(&s); corners.skip(&s);
                #[cfg(feature="picked")] if let Some(b) = back.as_mut() { b.skip(&s); }
                drop(panel_perf);
                while crate::now()-start < FRAME_US*freq/1_000_000 { core::hint::spin_loop(); }
                continue;
            }
            crate::usb_speaker_prompt::State::Closed => {
                drawn = None;
                flat.skip(&s); corners.skip(&s);
                #[cfg(feature="picked")] { back_drawn = None; }
                #[cfg(feature="deck")]                                { iq_page = None; iq_presses = s.presses; }
            }
            crate::usb_speaker_prompt::State::Absent => {}
        }
        if sleep.dark() {
            drop(panel_perf);
            while crate::now() - start < FRAME_US * freq / 1_000_000 {
                core::hint::spin_loop();
            }
            continue;
        }

        // The logo stays until it has been up LOGO_MS and the radio has a
        // picture; then the screen is cleared for the panel.
        if logo {
            let ready = share::LCD.get().iter().any(|l| l.is_some());
            if (now_ms < LOGO_MS || !ready) && {
                #[cfg(feature="pidebug")] { !crash.visible() }
                #[cfg(not(feature="pidebug"))] { true }
            } {
                drop(panel_perf);
                while crate::now() - start < FRAME_US * freq / 1_000_000 {
                    core::hint::spin_loop();
                }
                continue;
            }
            logo = false;
            fill(&f, 0, 0, f.width as u32, f.height as u32, px(BG));
            drawn = None;
        }

        #[cfg(feature = "deck")]
        {
            if let Some(page)=iq_page.as_mut() {
                page.step(&f,&s,now_ms,live);
                if page.done {
                    iq_page=None;drawn=None;flat.skip(&s);corners.skip(&s);iq_presses=s.presses;
                    #[cfg(feature = "picked")] {back_drawn=None;}
                    fill(&f,0,0,f.width as u32,f.height as u32,px(BG));
                }
                drop(panel_perf);
                while crate::now()-start<FRAME_US*freq/1_000_000 {core::hint::spin_loop();}
                continue;
            }
        }

        // The corner keys see the touch before anything else: a press in a
        // hidden key's corner is held back until it is known to be a tap, a
        // drag or the long press that shows the key (input::flat Corners).
        #[cfg(feature = "picked")]
        let back_was = corners.shown(Corner::Back);
        let verdict = if live {
            corners.step(&s, now_ms)
        } else {
            corners.skip(&s);
            Verdict::Pass
        };
        let pass = matches!(verdict, Verdict::Pass | Verdict::Press(..));
        #[cfg(feature = "picked")]
        if back_was != corners.shown(Corner::Back) {
            // Shown: drawn below. Hidden: nothing is drawn, scale() paints
            // the LCD there again from the next frame, and a hidden key is
            // not left waiting for a second tap.
            back_drawn = None;
            if let Some(b) = back.as_mut() {
                *b = Back::new(b.rect);
                b.skip(&s);
            }
        }

        #[cfg(feature = "deck")]
        {
            let rect=flat.layout.iq_key();
            let new=s.presses.wrapping_sub(iq_presses)>0;iq_presses=s.presses;
            if live && pass && new && corners.shown(Corner::Iq) && rect.contains(s.x as u32,s.y as u32) {
                iq_page=Some(crate::iqpage::Page::new((f.width as u32,f.height as u32),&s));
                flat.skip(&s);continue;
            }
        }

        // The strip goes while a stream controller is plugged in.
        let d = input::deck::CONNECTED.load(core::sync::atomic::Ordering::Acquire);
        if d != deck {
            deck = d;
            flat = Flat::new(if d { bare } else { layout }, STRIP);
            fill(&f, 0, 0, f.width as u32, f.height as u32, px(BG));
            drawn = None;
            // The back key stays, strip or none: drawn again on the
            // cleared screen.
            #[cfg(feature = "picked")]
            {
                back_drawn = None;
            }
        }

        // The LCD. The 7610 also composes while the panel sleeps or
        // shows a host page, so network readback follows SUB independently.
        #[cfg(not(feature = "ic7610-dual"))]
        let composed = composite_lcd(&tex);
        if composed {
            #[allow(static_mut_refs)]
            #[cfg(feature = "picked")]
            let prompt = back.as_ref().is_some_and(|b| b.armed()) || BACK.load(core::sync::atomic::Ordering::Relaxed);
            #[cfg(not(feature = "picked"))]
            let prompt = false;
            scale(&f, &flat.layout, unsafe { &LCD[..] }, &tex, &px, &overlays(&flat.layout, &corners, prompt));
        }

        // The gestures, then the strip if its look changed.
        // The back key first: a touch that is its own never reaches the
        // radio's gestures (input::flat Back).
        #[cfg_attr(not(feature = "picked"), allow(unused_mut))]
        let mut mine = false;
        #[cfg(feature = "picked")]
        if let (Some(b), true) = (back.as_mut(), live) {
            if !(pass && corners.shown(Corner::Back)) {
                b.skip(&s);
            } else {
                let (step, own) = b.step(&s, now_ms);
                mine = own;
                match step {
                    BackStep::Go => {
                        BACK.store(true, core::sync::atomic::Ordering::Release);
                        draw_back(&f, &layout, b, Some(b"Saving settings; back to the radios"), &px);
                        back_drawn = Some(true);
                    }
                    BackStep::Armed | BackStep::Lapsed => back_drawn = None,
                    BackStep::Idle => {}
                }
            }
            if corners.shown(Corner::Back) && back_drawn != Some(b.armed()) && !BACK.load(core::sync::atomic::Ordering::Relaxed) {
                back_drawn = Some(b.armed());
                draw_back(&f, &layout, b, b.armed().then_some(b"Back to the radios? Tap the arrow again".as_slice()), &px);
            }
        }
        if live && !mine && pass {
            if let Verdict::Press(x, y) = verdict {
                flat.press_at(x, y, now_ms, &mut |line| input::QUEUE.push(line));
            }
            flat.step(&s, now_ms, &mut |line| input::QUEUE.push(line));
        } else {
            if let (true, Verdict::Tap(x, y)) = (live, verdict) {
                flat.tap_at(x, y, &mut |line| input::QUEUE.push(line));
            }
            flat.skip(&s);
        }
        if !deck && drawn != Some(flat.pressed()) {
            drawn = Some(flat.pressed());
            for i in 0..(if cfg!(feature = "ic7610-dual") { layout.cells.min(STRIP.len()) } else { layout.cells }) {
                draw_cell(&f, &layout, i, STRIP[i], flat.pressed() == Some(i), &px);
            }
            #[cfg(feature = "picked")]
            {
                back_drawn = None;
            }
        }

        #[cfg(feature = "deck")]
        if corners.shown(Corner::Iq) {
            // Drawn straight into the scanned-out buffer, so it is drawn only
            // when missing: filling and lettering it every frame let the
            // display catch the blank box now and then (a flicker seen
            // on the Pi 4, 25 Nov). Any full-screen clear removes the fill, and
            // the corner pixel's colour notices that without a flag per clear.
            // Hidden over a full-screen LCD, it is simply not drawn, and
            // scale() paints the LCD over where it was.
            let rect=flat.layout.iq_key();
            let corner=f.base+((rect.y as usize+1)*f.stride+rect.x as usize+1)*4;
            if unsafe{core::ptr::read_volatile(corner as *const u32)}!=px(KEY) {
                fill(&f,rect.x,rect.y,rect.w,rect.h,px(KEY));
                text(&f,b"USB I/Q",rect.x+rect.w/2,rect.y+8,1,px(INK));
            }
        }
        #[cfg(feature="pidebug")] crash.draw(&f);
        drop(panel_perf);
        while crate::now() - start < FRAME_US * freq / 1_000_000 {
            core::hint::spin_loop();
        }
    }
}

fn composite_lcd(tex: &gfx3d::texel::Lt) -> bool {
    let layers = share::LCD.get();
    {
        for l in layers.iter().flatten() {
            hv_core::arch::dc_civac_range(l.pa as u64, l.span() as u64);
        }
        #[allow(static_mut_refs)]
        let dst = unsafe { &mut LCD[..] };
        if !compose::panel_frame(&layers, tex, dst,
            |l| unsafe { core::slice::from_raw_parts(l.pa as *const u8, l.span()) },
            |l| if l.palette == 0 { &[] } else { unsafe { core::slice::from_raw_parts(l.palette as *const u32, 256) } }) {
            return false;
        }
        #[cfg(all(feature = "ic7610-dual", feature = "net"))]
        {
            use core::sync::atomic::Ordering;
            use bcm2710_net::ctl;
            #[allow(static_mut_refs)]
            let readback = unsafe { &mut LCD_READBACK[..] };
            compose::rgb565_linear(tex, dst, readback);
            ctl::LCD_GEOM[0].store(LCD_W, Ordering::Relaxed);
            ctl::LCD_GEOM[1].store(LCD_H, Ordering::Relaxed);
            ctl::LCD_GEOM[2].store(LCD_W * 2, Ordering::Relaxed);
            ctl::LCD.set(readback.as_ptr() as usize, readback.len() * 2);
        }

    }
    true
}

/// Keep the 7610's network screen available without an HDMI framebuffer.
#[cfg(all(feature = "ic7610-dual", feature = "net"))]
pub fn start_headless() -> Result<(), crate::host::smp::Error> {
    extern "C" fn run(_: u64) -> ! {
        let tex = gfx3d::texel::Lt { w: LCD_W, h: LCD_H };
        let period = FRAME_US * hv_core::arch::cntfrq_el0() / 1_000_000;
        loop {
            let start = crate::now();
            let panel_perf = hv_core::perf::Scope::new(hv_core::perf::PANEL);
            composite_lcd(&tex);
            drop(panel_perf);
            while crate::now() - start < period { core::hint::spin_loop(); }
        }
    }
    let top = (&raw const STACK) as usize + core::mem::size_of::<Stack>();
    unsafe { crate::host::smp::start(2, top, run, 0) }
}

/// What scale() leaves alone: over a full-screen LCD, the keys while they
/// are shown and the back key's prompt while it is up. Redrawing the
/// picture under a key every frame and then the key made both flicker
/// (25 Nov, the first full-screen IC-7610); a hidden key is skipped no
/// longer, so the LCD covers it on the next frame. Nothing in any other
/// layout, where the keys are in the margins.
fn overlays(l: &Layout, c: &Corners, prompt: bool) -> [Option<Rect>; 3] {
    if !l.full_screen() {
        return [None; 3];
    }
    [c.showing(Corner::Back), c.showing(Corner::Iq), l.back_prompt().filter(|_| prompt)]
}

/// The composited LCD (in micro-tiles, `tex`'s layout) into its place,
/// nearest pixel, each row cleaned out for the scan-out.
fn scale(f: &Frame, l: &Layout, src: &[u32], tex: &gfx3d::texel::Lt, px: &impl Fn(u32) -> u32, skip: &[Option<Rect>; 3]) {
    use gfx3d::texel::Utiles;
    let r = l.lcd;
    for oy in 0..r.h {
        let sy = oy * LCD_H / r.h;
        let row = f.base + ((r.y + oy) as usize * f.stride + r.x as usize) * 4;
        let out = unsafe { core::slice::from_raw_parts_mut(row as *mut u32, r.w as usize) };
        let y = r.y + oy;
        let holes = skip.iter().flatten().filter(|k| y >= k.y && y < k.y + k.h);
        if holes.clone().next().is_none() {
            for (ox, o) in out.iter_mut().enumerate() {
                let sx = ox as u32 * LCD_W / r.w;
                *o = px(src[tex.offset(sx, sy)]);
            }
        } else {
            for (ox, o) in out.iter_mut().enumerate() {
                let x = r.x + ox as u32;
                if holes.clone().any(|k| x >= k.x && x < k.x + k.w) {
                    continue;
                }
                let sx = ox as u32 * LCD_W / r.w;
                *o = px(src[tex.offset(sx, sy)]);
            }
        }
        hv_core::arch::dc_civac_range(row as u64, r.w as u64 * 4);
    }
}

/// A 0xRRGGBB colour as the frame buffer stores it.
pub(crate) fn pixel(f: &Frame, c: u32) -> u32 {
    if f.red_low { c & 0xff00 | (c >> 16 & 0xff) | (c & 0xff) << 16 } else { c & 0x00ff_ffff }
}

pub(crate) fn fill(f: &Frame, x: u32, y: u32, w: u32, h: u32, c: u32) {
    for yy in y..y + h {
        let row = f.base + (yy as usize * f.stride + x as usize) * 4;
        let out = unsafe { core::slice::from_raw_parts_mut(row as *mut u32, w as usize) };
        out.fill(c);
        hv_core::arch::dc_civac_range(row as u64, w as u64 * 4);
    }
}

fn draw_cell(f: &Frame, l: &Layout, i: usize, cell: Cell, down: bool, px: &impl Fn(u32) -> u32) {
    let r = l.cell_rect(i);
    let (m, e) = (4, 2);
    fill(f, r.x, r.y, r.w, r.h, px(BG));
    fill(f, r.x + m, r.y + m, r.w - 2 * m, r.h - 2 * m, px(EDGE));
    fill(f, r.x + m + e, r.y + m + e, r.w - 2 * (m + e), r.h - 2 * (m + e), px(if down { KEY_DOWN } else { KEY }));
    let label: &[u8] = match cell {
        Cell::Key(_, label) => label.as_bytes(),
        Cell::Dial(n) if n < 0 => b"< DIAL",
        Cell::Dial(_) => b"DIAL >",
    };
    let tw = (label.len() * terminus::WIDTH) as u32;
    let (x0, y0) = (r.x + r.w.saturating_sub(tw) / 2, r.y + r.h.saturating_sub(terminus::HEIGHT as u32) / 2);
    for gy in 0..terminus::HEIGHT {
        let row = f.base + ((y0 as usize + gy) * f.stride + x0 as usize) * 4;
        let out = unsafe { core::slice::from_raw_parts_mut(row as *mut u32, tw as usize) };
        for (k, &c) in label.iter().enumerate() {
            let bits = terminus::row(c, gy);
            for gx in 0..terminus::WIDTH {
                if bits & (0x8000 >> gx) != 0 {
                    out[k * terminus::WIDTH + gx] = px(INK);
                }
            }
        }
        hv_core::arch::dc_civac_range(row as u64, tw as u64 * 4);
    }
}

pub(crate) fn set_light(on: bool) {
    let blank = crate::host::mbox::call(BLANK_SCREEN, [!on as u32, 0, 0]);
    let level = crate::host::mbox::call(SET_BACKLIGHT, [if on {
        #[cfg(feature="net")] {bcm2710_net::settings::BRIGHTNESS.load(core::sync::atomic::Ordering::Relaxed)*255/100}
        #[cfg(not(feature="net"))] {255}
    } else { 0 }, 0, 0]);
    crate::host::uart::print_line(format_args!(
        "panel: screen {}: blank tag answered {:?}, backlight tag answered {:?}",
        if on { "on" } else { "off" }, blank, level
    ));
}

/// `s` in Terminus at `k` times, word-wrapped into `r` from its top left;
/// what does not fit is left off.
#[cfg_attr(not(any(feature = "picker", feature = "picked")), allow(dead_code))]
pub(crate) fn text_in(f: &Frame, s: &[u8], r: Rect, k: u32, c: u32) {
    let (gw, gh) = (terminus::WIDTH as u32 * k, terminus::HEIGHT as u32 * k);
    let per_line = (r.w / gw).max(1) as usize;
    let mut y = r.y;
    let mut words = s.split(|&b| b == b' ').peekable();
    while words.peek().is_some() && y + gh <= r.y + r.h {
        let mut line = [0u8; 128];
        let mut n = 0;
        while let Some(w) = words.peek() {
            let need = if n == 0 { w.len() } else { n + 1 + w.len() };
            if need > per_line.min(line.len()) && n > 0 {
                break;
            }
            if n > 0 {
                line[n] = b' ';
                n += 1;
            }
            let k = w.len().min(line.len() - n);
            line[n..n + k].copy_from_slice(&w[..k]);
            n += k;
            words.next();
        }
        let w = (n as u32 * gw).min(r.w);
        text(f, &line[..n], r.x + w / 2, y, k, c);
        y += gh + gh / 4;
    }
}

/// The back key (`picked`): a left arrow on a key, amber while it waits
/// for the second tap, and the prompt beside it, or nothing there.
#[cfg(feature = "picked")]
fn draw_back(f: &Frame, l: &Layout, b: &Back, prompt: Option<&[u8]>, px: &impl Fn(u32) -> u32) {
    let r = b.rect;
    let e = (r.w / 32).max(2);
    fill(f, r.x, r.y, r.w, r.h, px(if b.armed() || prompt.is_some() { WARN } else { EDGE }));
    fill(f, r.x + e, r.y + e, r.w - 2 * e, r.h - 2 * e, px(KEY));
    // The arrow: a head pointing left and a stem behind it.
    let (cx, cy) = (r.x + r.w / 2, r.y + r.h / 2);
    let head = r.w * 3 / 10;
    let tip = cx - r.w * 3 / 10;
    for d in 0..head {
        fill(f, tip + d, cy - d, 1, 2 * d + 1, px(INK));
    }
    let stem = (r.h / 9).max(2);
    fill(f, tip + head, cy - stem / 2, r.w * 3 / 10, stem, px(INK));
    if let Some(p) = l.back_prompt() {
        // Over a full-screen LCD the prompt band is the radio's picture
        // when there is no prompt: scale() paints it again on its own, and
        // a black fill first would flash.
        if prompt.is_none() && l.full_screen() {
            return;
        }
        fill(f, p.x, p.y, p.w, p.h, px(BG));
        if let Some(s) = prompt {
            let k = 1;
            let gh = terminus::HEIGHT as u32 * k;
            // Centred on the band's height when it holds one line.
            let band = if p.h < 2 * gh { Rect { y: p.y + p.h.saturating_sub(gh) / 2, ..p } } else { p };
            text_in(f, s, band, k, px(WARN));
        }
    }
}

/// The start-up logo (23 Nov: "change the boot logo from the
/// square"): drawn, not an image, so there is no asset to carry. A radio's
/// outline with its screen, a row of keys and the tuning knob, and the
/// name under it, centred, sized from the display's height (1x at 480
/// lines, 2x at 1080).
pub(crate) fn draw_logo(f: &Frame, px: &impl Fn(u32) -> u32) {
    let k = (f.height as u32 / 480).max(1);
    let (w, h) = (f.width as u32, f.height as u32);
    let (bw, bh) = (220 * k, 110 * k);
    let (x0, y0) = ((w - bw) / 2, h * 2 / 5 - bh / 2);
    let t = 4 * k;
    // The case: an outline.
    fill(f, x0, y0, bw, t, px(LOGO_LINE));
    fill(f, x0, y0 + bh - t, bw, t, px(LOGO_LINE));
    fill(f, x0, y0, t, bh, px(LOGO_LINE));
    fill(f, x0 + bw - t, y0, t, bh, px(LOGO_LINE));
    // The screen, left of centre, and a row of keys under it.
    let (sx, sy, sw, sh) = (x0 + 16 * k, y0 + 16 * k, 110 * k, 56 * k);
    fill(f, sx, sy, sw, sh, px(LOGO_SCREEN));
    fill(f, sx + 8 * k, sy + 24 * k, sw - 16 * k, 3 * k, px(LOGO_LINE));
    for i in 0..5 {
        fill(f, sx + i * 23 * k, sy + sh + 9 * k, 18 * k, 8 * k, px(LOGO_LINE));
    }
    // The tuning knob: a filled disc with a dimple.
    let (cx, cy, r) = (x0 + bw - 50 * k, y0 + bh / 2, 32 * k);
    for dy in 0..2 * r {
        let yy = dy as i64 - r as i64;
        let half = ((r * r) as i64 - yy * yy).max(0).isqrt() as u32;
        fill(f, cx - half, cy - r + dy, 2 * half, 1, px(LOGO_KNOB));
    }
    fill(f, cx + 10 * k, cy - 18 * k, 7 * k, 7 * k, px(BG));
    // The name.
    text(f, b"Radio Emulator", w / 2, y0 + bh + 28 * k, 2 * k, px(LOGO_LINE));
}

/// `s` centred on `cx`, its top at `y`, in Terminus scaled `k` times.
pub(crate) fn text(f: &Frame, s: &[u8], cx: u32, y: u32, k: u32, c: u32) {
    let gw = terminus::WIDTH as u32 * k;
    let x0 = cx.saturating_sub(gw * s.len() as u32 / 2);
    for (i, &ch) in s.iter().enumerate() {
        for gy in 0..terminus::HEIGHT {
            let bits = terminus::row(ch, gy);
            for gx in 0..terminus::WIDTH {
                if bits & (0x8000 >> gx) != 0 {
                    fill(f, x0 + i as u32 * gw + gx as u32 * k, y + gy as u32 * k, k, k, c);
                }
            }
        }
    }
}
