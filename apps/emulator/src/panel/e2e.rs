//! Each radio's real firmware worked through its body: the pointer goes
//! through the same picking and gestures as the window's (Panel::pointer),
//! the inputs through the same worker, and the radio's screen says whether
//! it reacted. Nothing is sent to the radio but what a mouse on its body
//! made.
//!
//! The body is the one a user gets: the unbranded model built into the
//! app, or with OHS_E2E_BRANDED set (or in a build without it) the private
//! one in radios/<radio>/asset, whose keys sit in the same places.
//!
//! Ignored: they need Icom's update for each radio. Run one radio at a
//! time, from a
//! settings folder of its own (the update is imported there and the radio
//! is started from a blank EEPROM, as a new one is):
//!
//!   XDG_CONFIG_HOME=~/build/x/ic7300 ICOM7300_UPDATE=.../7300_142.zip \
//!     cargo test -p emulator --release --lib panel::e2e::ic7300 -- --ignored
//!
//! (ICOM705_UPDATE, ICOM9700_UPDATE and ICOM7610_UPDATE for the others.)
//! That runs the radio switched on by its POWER key on the body, with the
//! app's "Switch the radio on at start" off; `panel::e2e::comes_up_on_ic7300`
//! is the same radio with the setting as a new user has it, switched on
//! by the app. Both erase the radio's kept EEPROM, so give each its own
//! settings folder or run them one after the other.
use super::{Panel, source};
use crate::pace::Speed;
use crate::radio::Model;
use crate::worker::{self, Input, Shared};
use input::gesture::Sample;
use radio3d::panel::Kind;
use std::path::PathBuf;
use std::sync::Arc;
use std::sync::atomic::Ordering;
use std::time::{Duration, Instant};

/// The window's radio area in the tests: a wide window.
const SIZE: (f32, f32) = (1400.0, 600.0);

struct Rig {
    panel: Panel,
    shared: Arc<Shared>,
    input: std::sync::mpsc::Sender<Input>,
    worker: Option<std::thread::JoinHandle<()>>,
    /// The gestures' clock, ms: the test's own, moved on by each step.
    now_ms: u64,
}

impl Drop for Rig {
    fn drop(&mut self) {
        let _ = self.input.send(Input::Stop);
        if let Some(w) = self.worker.take() {
            let _ = w.join();
        }
    }
}

impl Rig {
    /// `switch_on`: the app's "Switch the radio on at start"
    /// (Settings::switch_on), as the window passes it to the worker.
    fn start(model: Model, update_var: &str, switch_on: bool) -> Rig {
        let update = PathBuf::from(std::env::var_os(update_var).unwrap_or_else(|| panic!("{update_var} names the radio's update")));
        // The kept EEPROM is erased below: never in the user's own settings.
        let config = std::env::var_os("XDG_CONFIG_HOME").map(PathBuf::from).expect("XDG_CONFIG_HOME: a settings folder for this test alone");
        assert!(std::env::var_os("HOME").is_none_or(|h| PathBuf::from(h).join(".config") != config), "not the user's own settings");
        let eeprom = crate::firmware::data_dir().join("eeprom").join(format!("{}.img", model.key()));
        let _ = std::fs::remove_file(&eeprom);

        let panel = match source::bundled(model) {
            Some(bytes) if std::env::var_os("OHS_E2E_BRANDED").is_none() => Panel::new(model, &bytes, source::Origin::Bundled),
            _ => {
                let asset = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../radios").join(model.key()).join("asset").join(source::file_name(model));
                let bytes = std::fs::read(&asset).unwrap_or_else(|e| panic!("{}: {e}", asset.display()));
                Panel::new(model, &bytes, source::Origin::Chosen(asset))
            }
        }
        .unwrap();
        eprintln!("{} body: {:?}", model.label(), panel.origin);

        let shared = Arc::new(Shared::default());
        shared.running.store(true, Ordering::Relaxed);
        if switch_on {
            shared.switch_on.store(worker::switch_on::WATCH, Ordering::Relaxed);
        }
        let (input, rx) = std::sync::mpsc::channel();
        let seen = shared.clone();
        let worker = std::thread::Builder::new()
            .stack_size(64 << 20)
            .spawn(move || {
                worker::run(model, update, Speed::Fastest, rx, seen, || {}, |_| -> Result<(), String> {
                    panic!("a muted test never opens an audio device")
                })
            })
            .unwrap();
        Rig { panel, shared, input, worker: Some(worker), now_ms: 0 }
    }

    fn guest_s(&self) -> f64 {
        self.shared.guest_ns.load(Ordering::Relaxed) as f64 / 1e9
    }

    /// Let the radio run until guest second `s`.
    fn run_to(&self, s: f64) {
        let wall = Instant::now();
        while self.guest_s() < s {
            if let Some(e) = self.shared.error.lock().unwrap().as_ref() {
                panic!("the radio stopped: {e}");
            }
            assert!(wall.elapsed() < Duration::from_secs(1200), "guest {:.1} s, waiting for {s}", self.guest_s());
            std::thread::sleep(Duration::from_millis(5));
        }
    }

    fn settle(&self, guest_s: f64) {
        self.run_to(self.guest_s() + guest_s);
    }

    fn screen(&self) -> Option<Vec<u8>> {
        self.shared.pixels.lock().unwrap().clone()
    }

    /// Keep the screen as `name`.png in $OHS_E2E_PNG, when set: what each
    /// step left on it, to look at when a step fails.
    fn keep(&self, name: &str) {
        if let (Some(dir), Some(px)) = (std::env::var_os("OHS_E2E_PNG"), self.screen()) {
            let (w, h) = self.panel.model.lcd_size();
            let path = PathBuf::from(dir).join(format!("{}-{name}.png", self.panel.model.key()));
            crate::cli::write_png(&path, w, h, &px).unwrap();
        }
    }

    /// Do `act`, then wait (up to 10 guest s) for the screen to change by
    /// more than `enough` pixels, then for it to finish drawing: the
    /// screen it settles on. A radio takes its time - the IC-705 opens its
    /// menu about two guest seconds after MENU - and a frame taken while
    /// it draws is half of each. The caller judges the change.
    fn react(&mut self, enough: usize, act: impl FnOnce(&mut Rig)) -> Vec<u8> {
        let before = self.screen().unwrap();
        let acted = self.guest_s();
        act(self);
        while differ(&before, &self.screen().unwrap()) <= enough && self.guest_s() < acted + 10.0 {
            self.settle(0.25);
        }
        self.still(enough)
    }

    /// One click on `name`, which must change the screen: the screen it
    /// settles on. One, not "until it reacts": the IC-705 once took up to
    /// five after a first boot, because its GPS set-up retried for minutes
    /// and starved its key handling (ic705 board.rs, the GPS's pacing), and
    /// a retry loop here hid that as test noise.
    fn click_once(&mut self, name: &str, enough: usize) -> Vec<u8> {
        let before = self.screen().unwrap();
        let now = self.react(enough, |r| r.click(name));
        assert!(differ(&before, &now) > enough, "{name}: one click and no change");
        now
    }

    /// The screen once it is still: the same for half a guest second,
    /// give or take what it does by itself.
    fn still(&self, enough: usize) -> Vec<u8> {
        let mut last = self.screen().unwrap();
        for _ in 0..40 {
            self.settle(0.5);
            let now = self.screen().unwrap();
            if differ(&last, &now) * 3 <= enough {
                return now;
            }
            last = now;
        }
        panic!("the screen never settled");
    }

    /// Where control `name` is drawn in the window, as a user would aim:
    /// a key's middle, a knob part way out across its face on the side
    /// towards the view's centre (see tests.rs on what hides the rest).
    fn aim(&self, name: &str) -> (f32, f32) {
        let p = &self.panel;
        let c = p.table.controls.iter().find(|c| c.name == name).unwrap_or_else(|| panic!("no {name}"));
        let point = match c.kind {
            Kind::Encoder | Kind::Pot => {
                let (lo, hi) = p.scene.bounds;
                let (dx, dy) = ((lo[0] + hi[0]) / 2.0 - c.pivot[0], (lo[1] + hi[1]) / 2.0 - c.pivot[1]);
                let len = (dx * dx + dy * dy).sqrt().max(1e-6);
                let r = c.r_in + 0.7 * (c.r_out - c.r_in);
                [c.pivot[0] + r * dx / len, c.pivot[1] + r * dy / len, c.max[2]]
            }
            _ => [(c.min[0] + c.max[0]) / 2.0, (c.min[1] + c.max[1]) / 2.0, c.max[2]],
        };
        let at = input::pick::project(&p.camera(SIZE), point, (SIZE.0 as u32, SIZE.1 as u32)).unwrap();
        let hit = p.hover(at, SIZE).map(|h| p.table.controls[h.control].name);
        assert_eq!(hit, Some(name), "aiming at {name}");
        at
    }

    /// One pointer frame; what it makes goes to the radio.
    fn frame(&mut self, at: (f32, f32), down: bool, wheel: i32) {
        let s = Sample { x: at.0, y: at.1, down, wheel, presses: 0, present: true, touch: false };
        let tables = self.panel.model.tables();
        for i in self.panel.pointer(self.now_ms, &s, SIZE, tables) {
            eprintln!("  {:.2} s: {i:?}", self.guest_s());
            self.input.send(i).unwrap();
        }
        self.now_ms += 16;
    }

    /// A click on `name`, as quick as a hand makes one.
    fn click(&mut self, name: &str) {
        let at = self.aim(name);
        self.frame(at, true, 0);
        self.frame(at, true, 0);
        self.frame(at, false, 0);
    }

    /// The button held on `name` for `guest_s` of the radio's time.
    fn hold(&mut self, name: &str, guest_s: f64) {
        let at = self.aim(name);
        self.frame(at, true, 0);
        // Past the gestures' click time, so it is a hold, not a click.
        self.now_ms += 400;
        self.frame(at, true, 0);
        self.settle(guest_s);
        self.frame(at, false, 0);
    }

    /// Wheel notches over `name`.
    fn wheel(&mut self, name: &str, notches: i32) {
        let at = self.aim(name);
        self.frame(at, false, notches);
        self.frame(at, false, 0);
    }
}

/// How many pixels differ between two frames.
fn differ(a: &[u8], b: &[u8]) -> usize {
    a.chunks_exact(4).zip(b.chunks_exact(4)).filter(|(p, q)| p[..3] != q[..3]).count()
}

fn lit(frame: &[u8]) -> usize {
    frame.chunks_exact(4).filter(|p| p[..3].iter().any(|&c| c > 40)).count()
}

/// The checks every radio shares, from its operate screen: MENU opens
/// something that is not the operate screen and EXIT closes it; the main
/// dial turned by the wheel changes the screen and turned back restores
/// it. Each change is judged against what the screen does by itself
/// over the same guest time (a clock, a meter), measured first.
fn operate(rig: &mut Rig) {
    let still = rig.screen().expect("the operate screen");
    rig.settle(2.0);
    let drift = differ(&still, &rig.screen().unwrap());
    let px = still.len() / 4;
    // A few digits of a frequency are a small part of a big screen: the
    // floor is a few hundred pixels, not a share of the screen.
    let enough = (drift * 3).max(300);
    eprintln!("{}: {drift} pixels change by themselves; a reaction is over {enough}", rig.panel.model.label());

    let before = rig.still(enough);
    rig.keep("1-operate");
    let menu = rig.click_once("MENU", enough);
    rig.keep("2-menu");
    let opened = differ(&before, &menu);
    assert!(opened > px / 20, "MENU changed {opened} pixels");
    let exited = rig.click_once("EXIT", enough);
    rig.keep("3-exit");
    let back = differ(&before, &exited);
    assert!(back < opened / 3, "EXIT left {back} pixels changed, MENU {opened}");

    let tuned_to = rig.react(enough, |r| r.wheel("MAIN_DIAL", 5));
    rig.keep("4-tuned");
    let tuned = differ(&exited, &tuned_to);
    let back_to = rig.react(enough, |r| r.wheel("MAIN_DIAL", -5));
    rig.keep("5-back");
    let untuned = differ(&exited, &back_to);
    assert!(untuned < tuned / 2, "turned back, {untuned} pixels still differ (turned: {tuned})");
    eprintln!("MENU {opened}, EXIT leaves {back}, dial {tuned}, dial back {untuned}");
}

/// A radio from a blank EEPROM comes up switched off and waits for
/// POWER held: held on its body, it switches on. The app's own switching
/// on is turned off, so this is the radio's key and nothing else.
fn switched_on_by_its_power_key(model: Model, var: &str) {
    let mut rig = Rig::start(model, var, false);
    rig.run_to(5.0);
    assert!(rig.screen().is_none_or(|f| lit(&f) < 100), "dark until POWER");
    rig.hold("POWER", 1.5);
    // Timed from letting go, not from guest 0: the guest runs flat out
    // while this thread picks and draws, so on a loaded machine POWER
    // lands anywhere from 6 to 31 guest s, and a fixed 60 s caught an
    // IC-9700 pressed late still drawing its boot.
    rig.settle(55.0);
    let on = rig.screen().expect("the screen came on");
    assert!(lit(&on) > on.len() / 4 / 20, "lit: {} pixels", lit(&on));
    operate(&mut rig);
}

/// The same radio from a blank EEPROM with nothing pressed at all and the
/// settings a new user has: the app finds it in standby and holds POWER
/// for it, once, and it comes up on its operate screen.
fn switched_on_by_the_app(model: Model, var: &str) {
    let mut rig = Rig::start(model, var, crate::settings::Settings::default().switch_on);
    // Pressed within a few guest seconds (worker::SwitchOn); the 9700 is
    // the slowest from there, about 30 s to its operate screen.
    rig.run_to(60.0);
    assert_eq!(rig.shared.switch_on.load(Ordering::Relaxed), worker::switch_on::PRESSED, "POWER held by the app");
    let on = rig.screen().expect("the screen came on");
    assert!(lit(&on) > on.len() / 4 / 20, "lit: {} pixels", lit(&on));
    operate(&mut rig);
}

#[test]
#[ignore = "needs ICOM705_UPDATE, the private model and XDG_CONFIG_HOME; see the module"]
fn ic705() {
    // As a new user has the app: switching on is on, and must leave alone
    // a radio that switches itself on, as the 705 does.
    let mut rig = Rig::start(Model::Ic705, "ICOM705_UPDATE", crate::settings::Settings::default().switch_on);
    // Its operate screen comes by 120 s.
    rig.run_to(120.0);
    assert_eq!(rig.shared.switch_on.load(Ordering::Relaxed), worker::switch_on::OFF, "the 705 was never in standby");
    let on = rig.screen().expect("the screen came on");
    assert!(lit(&on) > on.len() / 4 / 20);
    operate(&mut rig);
    // TWIN PBT is one knob on the 705 (fpctl's PBT encoder, pushed for
    // PBT_PUSH), and once had no knob on the body at all: its part is
    // named after the legend, and the pack judged it a key. One turn off
    // centre, and the firmware marks the FIL box's top right corner with
    // a dot (pixels 138..140, 28..30 of the 480x272 screen). One, as
    // click_once clicks: retries here hid the GPS starving the keys.
    let w = rig.panel.model.lcd_size().0 as usize;
    let dot = |f: &[u8]| {
        (26..33).flat_map(|y| (136..143).map(move |x| (y * w + x) * 4)).filter(|&i| f[i..i + 3].iter().all(|&c| c > 200)).count()
    };
    assert_eq!(dot(&rig.still(300)), 0, "a PBT dot before PBT was turned");
    rig.wheel("PBT", 5);
    let turned = rig.guest_s();
    while dot(&rig.screen().unwrap()) == 0 && rig.guest_s() < turned + 5.0 {
        rig.settle(0.25);
    }
    rig.keep("6-pbt");
    assert!(dot(&rig.screen().unwrap()) > 0, "TWIN PBT turned once, and no PBT dot by FIL in 5 guest s");
}

#[test]
#[ignore = "needs ICOM7300_UPDATE, the private model and XDG_CONFIG_HOME; see the module"]
fn ic7300() {
    switched_on_by_its_power_key(Model::Ic7300, "ICOM7300_UPDATE");
}

#[test]
#[ignore = "needs ICOM9700_UPDATE, the private model and XDG_CONFIG_HOME; see the module"]
fn ic9700() {
    switched_on_by_its_power_key(Model::Ic9700, "ICOM9700_UPDATE");
}

#[test]
#[ignore = "needs ICOM7610_UPDATE, the private model and XDG_CONFIG_HOME; see the module"]
fn ic7610() {
    switched_on_by_its_power_key(Model::Ic7610, "ICOM7610_UPDATE");
}

#[test]
#[ignore = "needs ICOM7300_UPDATE, the private model and XDG_CONFIG_HOME; see the module"]
fn comes_up_on_ic7300() {
    switched_on_by_the_app(Model::Ic7300, "ICOM7300_UPDATE");
}

#[test]
#[ignore = "needs ICOM9700_UPDATE, the private model and XDG_CONFIG_HOME; see the module"]
fn comes_up_on_ic9700() {
    switched_on_by_the_app(Model::Ic9700, "ICOM9700_UPDATE");
}

#[test]
#[ignore = "needs ICOM7610_UPDATE, the private model and XDG_CONFIG_HOME; see the module"]
fn comes_up_on_ic7610() {
    switched_on_by_the_app(Model::Ic7610, "ICOM7610_UPDATE");
}
