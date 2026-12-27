//! The Pi 4's radio picker (the `picker` feature): what its card boots
//! into. After the logo, a page of big tiles - IC-7300, IC-9700, IC-705,
//! and the experimental IC-7610 - on the 7-inch
//! touchscreen; it waits for a choice for as long as it takes (23
//! Nov: no countdown, no auto-start). A tap starts that radio full
//! screen, and the radio's back key resets into this page again.
//!
//! **How a radio starts**, as board 1's picker starts one (launcher.rs):
//! its image read from the card (`radios/NAME.img`) into RAM, with its
//! last saved settings and its name appended as records, zboot's network
//! boot mailbox written, and a reset; zboot then boots it from RAM
//! exactly as it boots an image sent with tools/net_boot.py. Here the
//! card is core 3's (genet3.rs drives EMMC2 for installs and trials
//! already), so this core only asks (bcm2710_net::radios's statics) and
//! draws; core 3 reads, stages and resets. Going back is a reset with no
//! mailbox, after which zboot starts the card's program: this.
//!
//! **Why hv and not a separate program.** The picker needs the network
//! (installs, `put`, the trial's confirmation), the touchscreen (read by
//! the network core), the frame buffer and the card, all of which hv
//! already drives on this board; built with a radio feature whose guest it
//! never starts, as board 1's launcher is. Its image carries the Wi-Fi
//! records and the run tag in the ordinary way (tools/pack_image.py, with
//! a token flash), so `install`, `put` and `boot` work against it as
//! against any run.
//!
//! **Its trial.** Installed over the network, the picker is
//! zboot's trial: the network core's trial watch confirms it once it has
//! been up 20 s with its loop ticking and an address (this core sets the
//! "main image" and tick marks the watch reads), and choosing a radio
//! confirms it at once, since a radio's run is a RAM boot after which
//! zboot would roll back an unconfirmed trial.

use crate::gfx;
use crate::host::fb::Frame;
use crate::host::{uart, watchdog};
use crate::panel2d::{self, EDGE, INK, KEY, KEY_DOWN, fill, pixel, text, text_in};
use bcm2710_net::links::{ADDRESS, MAIN_AT, TICK_AT};
use bcm2710_net::{ctl, pick, radios};
use bcm2710_net::update::client as update;
use core::sync::atomic::Ordering;
use input::flat::{Light, Rect, Sleep};
use input::tiles::{Choice, Chooser, Page, RADIOS};

const BG: u32 = 0x0000_0000;
const TITLE: u32 = 0x00d0_d8e0;
const DIM: u32 = 0x0080_8890;
const GREY_KEY: u32 = 0x0018_1a1c;
const GREY_EDGE: u32 = 0x0030_3438;
const GREY_INK: u32 = 0x0058_5c60;
const WARN: u32 = 0x00e0_a040;
const FRAME_MS: u64 = 20;
const LOGO_MS: u64 = 1500;
/// A start that has not reset the board by now did not happen; the
/// watchdog, not armed meanwhile, resets at 15 s anyway.
const START_TIMEOUT_MS: u64 = if cfg!(feature="netboot") { 125_000 } else { 12_000 };

#[derive(Clone, Copy, PartialEq, Eq)]
enum Mode {
    Waiting,
    Starting(usize, u64),
}

pub fn main(freq: u64, tag: &[u8]) -> ! {
    println!("picker: the Pi's radio picker; no radio runs here");
    ctl::TAG.set(tag);
    ctl::RADIO.set(b"picker");
    radios::LIST_WANTED.store(true, Ordering::Release);
    let ms = |t: u64| t * 1000 / freq;
    let t0 = crate::now();
    // The trial watch's health marks: "the main image" is this page.
    MAIN_AT.store(t0, Ordering::Relaxed);

    let Some((mut f, screens)) = gfx::render::frame_buffer() else {
        crate::netlink::start();
        println!("picker: no frame buffer; the page cannot be shown (network only)");
        let mut sequence = 0;
        let mut starting=false;
        let mut failures=radios::failure().0;
        loop {
            let mut b = [0; 64];
            if let Some((seq, n)) = pick::CONTROL.take(&mut sequence, &mut b) {
                let name = core::str::from_utf8(&b[..n]).unwrap_or("");
                let card = radios::ON_CARD.load(Ordering::Acquire);
                let result = pick::choose(name, !starting && !update::BUSY.load(Ordering::Acquire), card, card & radios::UNREADABLE != 0, &RADIOS);
                match result {
                    Ok(i) if pick::CONTROL.accept(seq) => {
                        starting = true;
                        radios::LAUNCH.store(i as u32 + 1, Ordering::Release);
                    }
                    Err(e) => pick::CONTROL.complete(seq, Err(e)),
                    _ => {}
                }
            }
            let failed=radios::failure().0;if failed!=failures{failures=failed;starting=false;}
            if !starting&&!bcm2710_net::settings::RESTART.load(Ordering::Acquire)&&update::status().phase!=update::RESTARTING{feed_watchdog();}
            TICK_AT.store(crate::now(), Ordering::Relaxed);
            zrst();
        }
    };
    let format = f;
    let px = |c: u32| pixel(&format, c);
    let mut settings_surface = crate::settings_canvas::Surface::new(f, screens as usize);
    let (w, h) = (f.width as u32, f.height as u32);
    println!("picker: page on {w}x{h} at {:#x}", f.base);
    // The page on the control port's `read lcd`, as a radio's LCD is, so a
    // board with no serial and no camera can still be looked at
    // (tools/net_script.py `shot`): 32-bit pixels, the stride in bytes
    // saying so.
    ctl::LCD_GEOM[0].store(w, Ordering::Relaxed);
    ctl::LCD_GEOM[1].store(h, Ordering::Relaxed);
    ctl::LCD_GEOM[2].store(f.stride as u32 * 4, Ordering::Relaxed);
    ctl::LCD.set(f.base, f.stride * 4 * f.height);
    fill(&f, 0, 0, w, h, px(BG));
    panel2d::draw_logo(&f, &px);
    text_in(&f,b"booting",Rect{x:8,y:8,w:w.saturating_sub(16),h:32},1,px(TITLE));
    crate::netlink::start();

    let page = Page::new((w, h));
    let mut chooser = Chooser::new(page, [false; 4]);
    let mut sleep = Sleep::new(panel2d_screen_off_ms());
    let mut mode = Mode::Waiting;
    let mut logo = true;
    let mut shown: Option<(u32, Option<usize>, Mode, u32, u32)> = None;
    let mut failures = 0u32;
    let mut pick_seq = 0;
    let mut message: Option<&'static str> = None;
    // The firmware page, while it is up (firmware.rs), and the title's
    // button that opens it: its press count and whether it is held.
    let mut fw: Option<crate::firmware::Page> = None;
    let mut settings_page:Option<crate::settings_page::Page>=None;
    let mut settings_button=(input::share::POINTER.get().presses,false);
    let mut countdown=input::settings::Countdown::new();
    let mut last_settings_revision=0;
    let mut recovery = crate::settings_recovery::Overlay::new();
    let mut usb_prompt = crate::usb_speaker_prompt::Overlay::new();
    let mut card_phase=u32::MAX;
    let mut fw_button = (input::share::POINTER.get().presses, false);
    loop {
        let start = crate::now();
        let now = ms(start - t0);
        // Not while a start is under way: core 3 starts the radio with the
        // watchdog set to fire in a few ticks, and an arm for 15 s landing
        // in between would put that off (picked.rs's leave found it). If
        // core 3 never resets, the last arm's 15 s does, into this page.
        if (!matches!(mode, Mode::Starting(..)) || cfg!(feature="netboot")) && !bcm2710_net::settings::RESTART.load(Ordering::Acquire) && bcm2710_net::stickinstall::PHASE.load(Ordering::Acquire) != bcm2710_net::stickinstall::RESTARTING && update::status().phase != update::RESTARTING {
            feed_watchdog();
        }
        TICK_AT.store(start, Ordering::Relaxed);
        zrst();

        let s = input::share::POINTER.get();
        sleep.after_ms=bcm2710_net::settings::SLEEP_S.load(Ordering::Relaxed) as u64*1000;
        let revision=bcm2710_net::settings::REVISION.load(Ordering::Acquire);
        if revision!=last_settings_revision{last_settings_revision=revision;shown=None;if !sleep.dark(){panel2d::set_light(true);}}
        let (light, live) = sleep.step(&s, now);
        match light {
            Light::TurnOff => panel2d::set_light(false),
            Light::TurnOn => {
                panel2d::set_light(true);
                shown = None;
            }
            Light::Stay => {}
        }
        let phase=bcm2710_net::cardcheck::PHASE.load(Ordering::Acquire);
        if phase!=card_phase{card_phase=phase;shown=None;}
        if logo{fill(&f,0,0,w,40,px(BG));text_in(&f,bcm2710_net::cardcheck::status().as_bytes(),Rect{x:8,y:4,w:w.saturating_sub(16),h:32},1,px(TITLE));}
        let on_card = radios::ON_CARD.load(Ordering::Acquire);
        if logo && now >= LOGO_MS && (on_card & radios::LISTED != 0 || now >= 5 * LOGO_MS) {
            logo = false;
            fill(&f, 0, 0, w, h, px(BG));
            shown = None;
            println!("picker: page up {now} ms after start");
        }
        for (i, r) in RADIOS.iter().enumerate() {
            chooser.enabled[i] = bcm2710_net::cardcheck::BAD_RADIOS.load(Ordering::Acquire)&(1<<i)==0 && r.ported && on_card & (1 << i) != 0 && on_card & radios::UNREADABLE == 0;
        }
        let (n, why) = radios::failure();
        if n != failures {
            failures = n;
            message = Some(why);
            mode = Mode::Waiting;
            shown = None;
        }
        if let Mode::Starting(_, since) = mode
            && now - since > START_TIMEOUT_MS
        {
            message = Some("the network core did not start it");
            mode = Mode::Waiting;
        }

        // `pick NAME` on the control port: as a tap on that tile, but
        // also with the screen dark. Each request is taken once; one that
        // arrives mid-start or on the logo is refused with a reason.
        let mut b = [0u8; 64];
        if let Some((seq, n)) = pick::CONTROL.take(&mut pick_seq, &mut b) {
            let name = core::str::from_utf8(&b[..n]).unwrap_or("");
            let result = pick::choose(name, !logo && mode == Mode::Waiting && !update::BUSY.load(Ordering::Acquire), on_card,
                on_card & radios::UNREADABLE != 0, &RADIOS);
            match result {
                Ok(i) if pick::CONTROL.accept(seq) => {
                    println!("picker: {} chosen over the network", RADIOS[i].label);
                    settings_page=None;fw=None;countdown.cancel();
                    message = None;
                    mode = Mode::Starting(i, now);
                    radios::LAUNCH.store(i as u32 + 1, Ordering::Release);
                }
                Err(why) => {
                    pick::CONTROL.complete(seq, Err(why));
                    println!("picker: pick {name}: {why}");
                }
                _ => {}
            }
        }

        // Recovery takes priority over all prompts, launch countdowns and
        // radio tiles, and is visible even when no network is available.
        if bcm2710_net::settings::recovery_needed() { panel2d::set_light(true); }
        match recovery.step(&mut settings_surface, &s, live, |y| {
            crate::host::mbox::call(0x0004_8009, [0, y, 0]).is_some()
        }) {
            crate::settings_recovery::State::Open => {
                logo = false;
                f = settings_surface.frame();
                ctl::LCD.set(f.base, f.stride * 4 * f.height);
                countdown.cancel();
                let mut wake = s; wake.down = true; let _ = sleep.step(&wake, now);
                settings_button = (s.presses, false); fw_button = (s.presses, false);
                chooser = Chooser::new(page, chooser.enabled);
                while crate::now()-start < FRAME_MS*freq/1000 { core::hint::spin_loop(); }
                continue;
            }
            crate::settings_recovery::State::Closed => {
                settings_page = None; fw = None; logo = false; shown = None;
                fill(&f, 0, 0, w, h, px(BG));
            }
            crate::settings_recovery::State::Absent => {}
        }

        match usb_prompt.step(&f) {
            crate::usb_speaker_prompt::State::Open => {
                countdown.cancel();
                let mut wake = s; wake.down = true;
                let _ = sleep.step(&wake,now);
                settings_button = (s.presses,false); fw_button = (s.presses,false);
                chooser = Chooser::new(page,chooser.enabled);
                while crate::now()-start < FRAME_MS*freq/1000 { core::hint::spin_loop(); }
                continue;
            }
            crate::usb_speaker_prompt::State::Closed => {
                settings_page = None; fw = None; shown = None;
                settings_button = (s.presses,false); fw_button = (s.presses,false);
                chooser = Chooser::new(page,chooser.enabled);
            }
            crate::usb_speaker_prompt::State::Absent => {}
        }

        let cfg=bcm2710_net::settings::snapshot();
        if update::BUSY.load(Ordering::Acquire) {countdown.cancel();}
        let automatic=countdown.step(now,&s,!bcm2710_net::cardinstall::recovery_boot()&&!logo&&bcm2710_net::settings::READY.load(Ordering::Acquire)&&on_card&radios::LISTED!=0,cfg.startup_radio(),chooser.enabled);
        if let Some(i)=automatic.filter(|_|mode==Mode::Waiting&&!update::BUSY.load(Ordering::Acquire)&&settings_page.is_none()&&fw.is_none()) {mode=Mode::Starting(i,now);radios::LAUNCH.store(i as u32+1,Ordering::Release);shown=None;}
        if let Some(p) = settings_page.as_mut() {
            if !sleep.dark() {
                p.step(&mut settings_surface, &s, now, live, |y| {
                    crate::host::mbox::call(0x0004_8009, [0, y, 0]).is_some()
                });
                f = settings_surface.frame();
                ctl::LCD.set(f.base, f.stride * 4 * f.height);
            }
            if p.done {
                settings_page = None;
                fill(&f, 0, 0, w, h, px(BG));
                shown = None;
                settings_button = (s.presses, false);
                fw_button = (s.presses, false);
                chooser = Chooser::new(page, chooser.enabled);
            }
            while crate::now() - start < FRAME_MS * freq / 1000 {
                core::hint::spin_loop();
            }
            continue;
        }
        if !logo&&live&&mode==Mode::Waiting&&button_tapped(&mut settings_button,&s,page.settings){countdown.cancel();settings_page=Some(crate::settings_page::Page::new((w,h),&s));continue;}
        if let Some(p) = fw.as_mut() {
            if !sleep.dark() {
                p.step(&f, &s, now, live);
            }
            if p.done {
                fw = None;
                fill(&f, 0, 0, w, h, px(BG));
                shown = None;
                fw_button = (s.presses, false);
                radios::LIST_WANTED.store(true, Ordering::Release);
            }
            while crate::now() - start < FRAME_MS * freq / 1000 {
                core::hint::spin_loop();
            }
            continue;
        }
        if !logo && live && mode == Mode::Waiting && !update::BUSY.load(Ordering::Acquire) && button_tapped(&mut fw_button, &s, page.firmware) {
            println!("picker: the firmware page");
            fw = Some(crate::firmware::Page::new((w, h), &s));
            continue;
        }


        if !logo && live && mode == Mode::Waiting && !update::BUSY.load(Ordering::Acquire) {
            match chooser.step(&s) {
                Choice::Chosen(i) => {
                    println!("picker: {} chosen", RADIOS[i].label);
                    message = None;
                    mode = Mode::Starting(i, now);
                    radios::LAUNCH.store(i as u32 + 1, Ordering::Release);
                }
                Choice::Pressed(_) | Choice::Nothing => {}
            }
        } else {
            chooser.step(&input::share::PointerWord { down: false, ..s });
        }

        if !logo && !sleep.dark() {
            let address = ADDRESS.load(Ordering::Relaxed);
            let update=update::status();
            let state = (on_card, chooser.held(), mode, address, failures ^ bcm2710_net::cardcheck::BAD_RADIOS.load(Ordering::Acquire)<<24 ^ update.phase<<16 ^ update.percent<<20 ^ (fw_button.1 as u32) << 31 ^ (settings_button.1 as u32)<<30 ^ countdown.remaining(now).unwrap_or(0) as u32);
            if shown != Some(state) {
                // Tiles only when they changed look; the footer each time.
                if shown.is_none_or(|o| (o.0, o.1, o.2) != (state.0, state.1, state.2)) {
                    draw_title(&f, &page, fw_button.1, &px);
                    for i in 0..RADIOS.len() {
                        draw_tile(&f, &page, i, chooser.enabled[i], chooser.held() == Some(i), on_card, &px);
                    }
                }
                draw_footer(&f, &page, mode, message, address, on_card, &px);
                bcm2710_net::stickinstall::LOCAL_READY.store(true, Ordering::Release);
                if let Some(left)=countdown.remaining(now){let mut line=Line{b:[0;128],n:0};line.put(format_args!("Starts in {left}s - tap to cancel"));text_in(&f,line.as_bytes(),Rect{x:0,y:page.footer.y,w,h:32},scale(&f),px(WARN));}
                shown = Some(state);
            }
        }

        while crate::now() - start < FRAME_MS * freq / 1000 {
            core::hint::spin_loop();
        }
    }
}

fn panel2d_screen_off_ms() -> u64 {
    option_env!("ICOM_HV_SCREEN_OFF_S").and_then(|s| s.parse::<u64>().ok()).unwrap_or(600) * 1000
}

/// ZRST on the serial line (tools/send.sh before a new image): reset now.
fn zrst() {
    static mut LAST: u32 = 0;
    while let Some(c) = uart::try_getc() {
        let z = unsafe { &mut *(&raw mut LAST) };
        *z = (*z << 8) | c as u32;
        if *z == u32::from_be_bytes(*b"ZRST") {
            println!("picker: ZRST");
            uart::flush();
            watchdog::reset();
        }
    }
}

/// Text scale: Terminus 16x32 at 480 lines, twice that at 1080.
fn scale(f: &Frame) -> u32 {
    (f.height as u32 / 480).max(1)
}

fn draw_title(f: &Frame, p: &Page, fw_down: bool, px: &impl Fn(u32) -> u32) {
    let k = scale(f);
    let t = p.title;
    fill(f, t.x, t.y, t.w, t.h, px(BG));
    let gh = 32 * k;
    let y = t.y + t.h.saturating_sub(gh) / 2;
    let name = b"Radio Emulator";
    text_in(f,name,Rect{x:16*k,y,w:p.settings.x.saturating_sub(24*k),h:gh},k,px(TITLE));
    let r=p.settings;
    fill(f,r.x,r.y,r.w,r.h,px(EDGE));fill(f,r.x+3*k,r.y+3*k,r.w-6*k,r.h-6*k,px(KEY));text(f,b"Settings",r.x+r.w/2,r.y+(r.h-gh)/2,k,px(INK));
    // The firmware page's button (firmware.rs): USB stick loads, Undo.
    let r = p.firmware;
    let e = 3 * k;
    fill(f, r.x, r.y, r.w, r.h, px(if fw_down { INK } else { EDGE }));
    fill(f, r.x + e, r.y + e, r.w - 2 * e, r.h - 2 * e, px(if fw_down { KEY_DOWN } else { KEY }));
    text(f, b"Firmware", r.x + r.w / 2, r.y + r.h.saturating_sub(gh) / 2, k, px(INK));
}

/// A button lifted on itself (as input::tiles's tiles are): `st` is the
/// press count last seen and whether it is held.
fn button_tapped(st: &mut (u8, bool), s: &input::share::PointerWord, r: Rect) -> bool {
    let new = s.presses.wrapping_sub(st.0);
    st.0 = s.presses;
    if !s.present {
        return false;
    }
    let on = r.contains(s.x as u32, s.y as u32);
    match (st.1, s.down, new > 0) {
        (false, false, true) => on,
        (false, true, true) => {
            st.1 = on;
            false
        }
        (true, false, _) => {
            st.1 = false;
            on && new == 0
        }
        (true, true, false) if !on => {
            st.1 = false;
            false
        }
        _ => false,
    }
}

fn draw_tile(f: &Frame, p: &Page, i: usize, enabled: bool, down: bool, on_card: u32, px: &impl Fn(u32) -> u32) {
    let r = p.tiles[i];
    let k = scale(f);
    let e = 3 * k;
    let (edge, key, ink) = match (enabled, down) {
        (false, _) => (GREY_EDGE, GREY_KEY, GREY_INK),
        (true, true) => (INK, KEY_DOWN, INK),
        (true, false) => (EDGE, KEY, INK),
    };
    fill(f, r.x, r.y, r.w, r.h, px(edge));
    fill(f, r.x + e, r.y + e, r.w - 2 * e, r.h - 2 * e, px(key));
    let radio = RADIOS[i];
    // The label at twice the text size, the note under it.
    let big = 2 * k;
    let (lh, nh) = (32 * big, 32 * k);
    let top = r.y + r.h.saturating_sub(lh + 2 * nh + 8 * k) / 2;
    text(f, radio.label.as_bytes(), r.x + r.w / 2, top, big, px(ink));
    let note = if !radio.ported {
        radio.note
    } else if bcm2710_net::cardcheck::BAD_RADIOS.load(Ordering::Acquire)&(1<<i)!=0 {
        "CRC bad - re-upload this radio"
    } else if on_card & radios::UNREADABLE != 0 {
        "The card could not be read"
    } else if !enabled {
        "Not on the card yet"
    } else {
        radio.note
    };
    let nr = Rect { x: r.x + 2 * e, y: top + lh + 4 * k, w: r.w - 4 * e, h: nh };
    let nw = (note.len() as u32 * 16 * k).min(nr.w);
    text_in(f, note.as_bytes(), Rect { x: nr.x + (nr.w - nw) / 2, w: nw, ..nr }, k, px(if enabled { DIM } else { GREY_INK }));
    let rf=bcm2710_net::settings::snapshot().rf[i].kind;
    let source=[b"RF: off".as_slice(),b"RF: Kiwi favourite",b"RF: I/Q recording"][rf as usize];
    text_in(f,source,Rect{x:r.x+2*e,y:top+lh+nh+8*k,w:r.w-4*e,h:nh},k,px(if enabled{DIM}else{GREY_INK}));
}

fn draw_footer(f: &Frame, p: &Page, mode: Mode, message: Option<&str>, address: u32, on_card: u32, px: &impl Fn(u32) -> u32) {
    let k = scale(f);
    let r = p.footer;
    fill(f, r.x, r.y, r.w, r.h, px(BG));
    let mut line = Line { b: [0; 128], n: 0 };
    let colour = match (mode, message) {
        (Mode::Starting(i, _), _) => {
            line.put(format_args!("Starting the {}...", RADIOS[i].label));
            INK
        }
        (Mode::Waiting, Some(why)) => {
            line.put(format_args!("Not started: {why}"));
            WARN
        }
        (Mode::Waiting, None) => {
            let a = address.to_be_bytes();
            if address != 0 {
                line.put(format_args!("Network {}.{}.{}.{}", a[0], a[1], a[2], a[3]));
            } else {
                line.put(format_args!("Waiting for the network"));
            }
            if on_card & (radios::LISTED | 0xf) == radios::LISTED {
                line.put(format_args!("; no radios on the card yet"));
            }
            DIM
        }
    };
    text_in(f,b"Transmit disabled",Rect{x:0,y:f.height as u32-32*k,w:f.width as u32,h:32*k},k,px(WARN));
    let u=update::status();
    if u.phase!=update::IDLE {
        line.n=0;
        if matches!(u.phase,update::DOWNLOADING|update::INSTALLING) {line.put(format_args!("Update {}: {}%",bcm2710_net::update::NAMES[u.target],u.percent));}
        else {line.put(format_args!("{}",u.message.as_str()));}
    }
    if bcm2710_net::cardcheck::PHASE.load(Ordering::Acquire)==3 {line.n=0;line.put(format_args!("{}",bcm2710_net::cardcheck::status()));}
    let s = line.as_bytes();
    let w = (s.len() as u32 * 16 * k).min(r.w);
    text_in(f, s, Rect { x: (r.w - w) / 2, y:r.y,w,h:32*k }, k, px(colour));
}

/// One line of text, built with format_args.
struct Line {
    b: [u8; 128],
    n: usize,
}

impl Line {
    fn put(&mut self, args: core::fmt::Arguments) {
        let _ = core::fmt::write(self, args);
    }
    fn as_bytes(&self) -> &[u8] {
        &self.b[..self.n]
    }
}

impl core::fmt::Write for Line {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        let k = s.len().min(self.b.len() - self.n);
        self.b[self.n..self.n + k].copy_from_slice(&s.as_bytes()[..k]);
        self.n += k;
        Ok(())
    }
}

fn feed_watchdog() {
    let t=crate::now();let f=hv_core::arch::cntfrq_el0();
    if bcm2710_net::progress::may_feed(t/f*1_000_000+t%f*1_000_000/f) {watchdog::arm(15);}
}
