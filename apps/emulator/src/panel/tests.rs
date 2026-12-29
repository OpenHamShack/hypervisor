//! The panel against the small model in testmodel.rs: what is picked
//! where, what each gesture sends the radio, and that what the CPU draws
//! is where picking says it is.
use super::testmodel::{self, AF, DIAL, LCD, MENU, MULTI};
use super::*;
use crate::worker::Input;
use input::gesture::Sample;

const SIZE: (f32, f32) = (1200.0, 400.0);

fn panel() -> Panel {
    Panel::with_table(Model::Ic7300, testmodel::table(), &testmodel::bytes(), source::Origin::Bundled).unwrap()
}

fn tables() -> &'static Tables {
    &ic7300::fpctl::TABLES
}

fn id(kind: FpKind, name: &str) -> usize {
    tables().lookup(kind, name).unwrap()
}

/// Model point `p` in the view's pixels.
fn at(p: &Panel, x: f32, y: f32, z: f32) -> (f32, f32) {
    pick::project(&p.camera(SIZE), [x, y, z], (SIZE.0 as u32, SIZE.1 as u32)).unwrap()
}

fn sample(xy: (f32, f32), down: bool) -> Sample {
    Sample { x: xy.0, y: xy.1, down, wheel: 0, presses: 0, present: true, touch: false }
}

/// Run a pointer through `steps` (time ms, point, button down), collecting
/// what reaches the worker.
fn gesture(p: &mut Panel, steps: &[(u64, (f32, f32), bool)]) -> Vec<Input> {
    steps.iter().flat_map(|&(t, xy, down)| p.pointer(t, &sample(xy, down), SIZE, tables())).collect()
}

fn named(p: &Panel, hit: Option<input::pick::Hit>) -> Option<&'static str> {
    hit.map(|h| p.table.controls[h.control].name)
}

#[test]
fn each_control_is_picked_where_it_is_drawn() {
    let p = panel();
    let mid = |r: [f32; 2]| (r[0] + r[1]) / 2.0;
    let hover = |x, y, z| named(&p, p.hover(at(&p, x, y, z), SIZE));
    assert_eq!(hover(mid(MENU.0), mid(MENU.1), 0.003), Some("MENU"));
    assert_eq!(hover(DIAL[0] + 0.01, DIAL[1], 0.02), Some("MAIN_DIAL"));
    // MULTI's push shares its place and is never picked itself.
    assert_eq!(hover(MULTI[0], MULTI[1] + 0.002, 0.008), Some("MULTI"));
    // The concentric pair: the inner knob wins its own disc, the outer
    // ring the annulus round it.
    assert_eq!(hover(AF[0] + 0.002, AF[1], 0.012), Some("AF"));
    assert_eq!(hover(AF[0] + 0.008, AF[1], 0.009), Some("RF_SQL"));
    assert_eq!(hover(0.0, 0.055, -0.002), None, "the bare panel is nothing");
    // The screen's centre is the LCD's centre pixel.
    let h = p.hover(at(&p, mid(LCD.0), mid(LCD.1), -0.0009), SIZE).unwrap();
    assert_eq!(p.table.controls[h.control].kind, Kind::Touch);
    let (x, y) = h.lcd.unwrap();
    assert!((x as i32 - 240).abs() <= 1 && (y as i32 - 136).abs() <= 1, "{x},{y}");
}

#[test]
fn the_panel_fills_the_view_whatever_its_shape() {
    let p = panel();
    for size in [(1200.0, 400.0), (600.0, 600.0), (400.0, 900.0)] {
        let clip = p.camera(size);
        let px = (size.0 as u32, size.1 as u32);
        let l = pick::project(&clip, [-0.1, 0.03, -0.002], px).unwrap();
        let r = pick::project(&clip, [0.1, 0.03, -0.002], px).unwrap();
        let t = pick::project(&clip, [0.0, 0.06, -0.002], px).unwrap();
        let b = pick::project(&clip, [0.0, 0.0, -0.002], px).unwrap();
        // Inside, and touching the view's edges on the radio's long side
        // (motion::MARGIN to spare), centred both ways.
        assert!(l.0 > 0.0 && r.0 < size.0 && t.1 > 0.0 && b.1 < size.1, "{size:?}");
        let fill = ((r.0 - l.0) / size.0).max((b.1 - t.1) / size.1);
        assert!(fill > 0.95, "{size:?}: {fill}");
        assert!(((l.0 + r.0) / 2.0 - size.0 / 2.0).abs() < 1.0);
    }
}

#[test]
fn a_click_is_a_press_long_enough_to_scan_and_a_hold_is_held() {
    let mut p = panel();
    let menu = at(&p, -0.06, 0.04, 0.003);
    let got = gesture(&mut p, &[(0, menu, true), (40, menu, false)]);
    assert!(matches!(got[..], [Input::Key(k, true), Input::Press { id, ms: 110 }] if k == id && id == self::id(FpKind::Key, "MENU")), "{got:?}");
    // Held: down until the button comes up, however long (POWER's long
    // press is the radio's own timing).
    let got = gesture(&mut p, &[(1000, menu, true), (1500, menu, true), (3000, menu, false)]);
    let menu_id = id(FpKind::Key, "MENU");
    assert!(matches!(got[..], [Input::Key(a, true), Input::Key(b, false)] if a == menu_id && b == menu_id), "{got:?}");
    // A press that starts off every control does nothing, wherever it ends.
    let bare = at(&p, 0.0, 0.055, -0.002);
    assert!(gesture(&mut p, &[(4000, bare, true), (4100, menu, false)]).is_empty());
}

/// The point `angle` radians anticlockwise round knob centre `c`, `r` out.
fn round(p: &Panel, c: [f32; 2], r: f32, z: f32, angle: f32) -> (f32, f32) {
    at(p, c[0] + r * angle.cos(), c[1] + r * angle.sin(), z)
}

fn turned(got: &[Input], want: usize) -> i32 {
    got.iter().map(|i| match i {
        Input::Turn(e, n) if *e == want => *n,
        Input::Turn(e, _) => panic!("turned encoder {e}"),
        other => panic!("{other:?}"),
    }).sum()
}

#[test]
fn dragging_round_an_encoder_turns_it_a_count_a_detent_either_way() {
    let mut p = panel();
    let dial = id(FpKind::Encoder, "MAIN_DIAL");
    // A quarter turn clockwise (seen from the front) in steps, 50 detents
    // a turn: 12 counts and the half detent kept for later.
    let steps: Vec<_> = (0..=10).map(|k| (k * 30, round(&p, DIAL, 0.01, 0.02, -(k as f32) * std::f32::consts::FRAC_PI_2 / 10.0), true))
        .chain([(400, round(&p, DIAL, 0.01, 0.02, -std::f32::consts::FRAC_PI_2), false)]).collect();
    assert_eq!(turned(&gesture(&mut p, &steps), dial), 12);
    // And back anticlockwise: the same counts the other way.
    let back: Vec<_> = (0..=10).map(|k| (1000 + k * 30, round(&p, DIAL, 0.01, 0.02, -std::f32::consts::FRAC_PI_2 + (k as f32) * std::f32::consts::FRAC_PI_2 / 10.0), true))
        .chain([(1400, round(&p, DIAL, 0.01, 0.02, 0.0), false)]).collect();
    assert_eq!(turned(&gesture(&mut p, &back), dial), -12);
    // The pointer may leave the knob as it circles: the angle is what counts.
    let wide: Vec<_> = (0..=10).map(|k| (2000 + k * 30, round(&p, DIAL, 0.03, 0.02, -(k as f32) * std::f32::consts::PI / 10.0), true))
        .chain([(2400, round(&p, DIAL, 0.03, 0.02, -std::f32::consts::PI), false)]).collect();
    // Started on the knob: the first point must be on it.
    let mut wide = wide;
    wide[0].1 = round(&p, DIAL, 0.01, 0.02, 0.0);
    assert_eq!(turned(&gesture(&mut p, &wide), dial), 25);
}

#[test]
fn the_wheel_turns_the_knob_under_the_pointer() {
    let mut p = panel();
    let multi = at(&p, MULTI[0], MULTI[1] + 0.003, 0.008);
    let wheel = |p: &mut Panel, xy, n| p.pointer(0, &Sample { wheel: n, ..sample(xy, false) }, SIZE, tables());
    assert!(matches!(wheel(&mut p, multi, 2)[..], [Input::Turn(e, 2)] if e == id(FpKind::Encoder, "MULTI")));
    assert!(matches!(wheel(&mut p, multi, -3)[..], [Input::Turn(e, -3)] if e == id(FpKind::Encoder, "MULTI")));
    // A pot steps from where the radio has it.
    p.seed(&[Some(100), Some(40)]);
    let rf = at(&p, AF[0] + 0.008, AF[1], 0.009);
    assert!(matches!(wheel(&mut p, rf, 1)[..], [Input::Pot(i, 48)] if i == id(FpKind::Pot, "RF_SQL")));
    let af = at(&p, AF[0], AF[1] + 0.003, 0.012);
    assert!(matches!(wheel(&mut p, af, -1)[..], [Input::Pot(i, 92)] if i == id(FpKind::Pot, "AF")));
    let menu = at(&p, -0.06, 0.04, 0.003);
    assert!(wheel(&mut p, menu, 1).is_empty(), "a key does not turn");
}

#[test]
fn dragging_a_pot_follows_its_travel_from_the_radios_value() {
    let mut p = panel();
    p.seed(&[Some(128), None]);
    let af = id(FpKind::Pot, "AF");
    // 90 degrees clockwise of 270: a third of the range, 85 steps.
    let steps: Vec<_> = (0..=9).map(|k| (k * 50, round(&p, AF, 0.004, 0.012, std::f32::consts::FRAC_PI_2 - (k as f32) * std::f32::consts::FRAC_PI_2 / 9.0), true))
        .chain([(600, round(&p, AF, 0.004, 0.012, 0.0), false)]).collect();
    let got = gesture(&mut p, &steps);
    let last = got.iter().rev().find_map(|i| match i { Input::Pot(i, v) if *i == af => Some(*v), _ => None });
    assert_eq!(last, Some(213), "{got:?}");
    // And the knob is drawn there: a third of 270 degrees clockwise.
    let pose = p.poses(|_| false).into_iter().find(|q| q.node == 1).unwrap();
    assert!((pose.angle + 90f32.to_radians()).abs() < 0.02, "{}", pose.angle);
}

#[test]
fn a_still_press_on_a_knob_is_its_push_and_a_still_hold_holds_it() {
    let mut p = panel();
    let push = id(FpKind::Key, "MULTI_PUSH");
    let m = at(&p, MULTI[0], MULTI[1] + 0.003, 0.008);
    assert!(matches!(gesture(&mut p, &[(0, m, true), (100, m, false)])[..], [Input::Press { id, .. }] if id == push));
    let got = gesture(&mut p, &[(1000, m, true), (1600, m, true), (2500, m, false)]);
    assert!(matches!(got[..], [Input::Key(a, true), Input::Key(b, false)] if a == push && b == push), "{got:?}");
    // Drawn pushed in while it is held.
    gesture(&mut p, &[(3000, m, true), (3600, m, true)]);
    assert!(p.poses(|_| false).iter().any(|q| q.node == 4 && q.pushed));
}

#[test]
fn the_lcd_is_the_touch_screen() {
    let mut p = panel();
    let c = at(&p, 0.0, 0.03, -0.0009);
    let got = gesture(&mut p, &[(0, c, true), (60, c, false)]);
    assert!(matches!(got[..], [Input::Touch(Some((x, y))), Input::Tap { at, ms: 150 }] if (x, y) == at && (x - 240).abs() <= 1), "{got:?}");
    // A finger dragged across it follows, then lifts.
    let d = at(&p, 0.015, 0.03, -0.0009);
    let got = gesture(&mut p, &[(1000, c, true), (1100, c, true), (1300, d, true), (1500, d, false)]);
    assert!(matches!(got.last(), Some(Input::Touch(None))), "{got:?}");
    assert!(got.iter().any(|i| matches!(i, Input::Touch(Some((x, _))) if *x > 300)), "{got:?}");
}

#[test]
fn every_gesture_line_is_a_worker_input_and_nothing_else_is() {
    let t = tables();
    let menu = id(FpKind::Key, "MENU");
    assert!(matches!(input_for(t, "key MENU 1"), Some(Input::Key(i, true)) if i == menu));
    assert!(matches!(input_for(t, "key menu 0"), Some(Input::Key(i, false)) if i == menu));
    assert!(matches!(input_for(t, "press MENU"), Some(Input::Press { ms: 300, .. })));
    assert!(matches!(input_for(t, "enc MAIN_DIAL -4"), Some(Input::Turn(_, -4))));
    assert!(matches!(input_for(t, "pot AF 300"), Some(Input::Pot(_, 255))));
    assert!(matches!(input_for(t, "touch 5 6"), Some(Input::Touch(Some((5, 6))))));
    assert!(matches!(input_for(t, "release"), Some(Input::Touch(None))));
    assert!(matches!(input_for(t, "tap 1 2 90"), Some(Input::Tap { at: (1, 2), ms: 90 })));
    // TRANSMIT is a key like any other: the click does what the radio's
    // own key does, as the emulator's rule has it.
    assert!(matches!(input_for(t, "key TRANSMIT 1"), Some(Input::Key(i, true)) if Some(i as u8) == t.transmit));
    for bad in ["", "key", "key NOPE 1", "enc MENU 1", "pot MAIN_DIAL 3", "hold MENU", "power 1", "ptt 1"] {
        assert!(input_for(t, bad).is_none(), "{bad:?}");
    }
}

#[test]
fn a_model_must_fit_the_radios_table() {
    let bytes = testmodel::bytes();
    assert!(scene::check(&bytes, &testmodel::table()).is_ok());
    let e = scene::check(&bytes, &table(Model::Ic7610)).unwrap_err();
    assert!(e.contains("another radio"), "{e}");
    assert!(scene::check(b"IHVMDL01 but nothing else", &testmodel::table()).is_err());
    let s = Scene::build(&bytes, &testmodel::table()).unwrap();
    assert_eq!(s.draws.iter().filter(|d| d.tex == scene::Tex::Lcd).count(), 1);
}

/// What the CPU draws at model point `p`.
fn pixel(img: &[u8], panel: &Panel, x: f32, y: f32, z: f32) -> [u8; 3] {
    let (px, py) = at(panel, x, y, z);
    let o = (py as usize * SIZE.0 as usize + px as usize) * 4;
    [img[o], img[o + 1], img[o + 2]]
}

#[test]
fn the_cpu_draws_each_part_where_it_is_picked() {
    let mut p = panel();
    let poses = p.poses(|_| false);
    let img = soft::render(&p.scene, &p.camera(SIZE), &poses, radio3d::leds::Leds::UNKNOWN, SIZE.0 as usize, SIZE.1 as usize);
    let lit = |c: [f32; 3]| {
        let l = gfx3d::model::light([0, 0, 127]);
        c.map(|k| (k * l * 255.0 + 0.5) as u8)
    };
    let close = |a: [u8; 3], b: [u8; 3]| a.iter().zip(b).all(|(x, y)| (*x as i32 - y as i32).abs() <= 3);
    let red = pixel(&img, &p, -0.06, 0.04, 0.003);
    assert!(close(red, lit(testmodel::RED)), "{red:?}");
    assert!(close(pixel(&img, &p, AF[0], AF[1], 0.012), lit(testmodel::BLUE)));
    assert!(close(pixel(&img, &p, AF[0] + 0.008, AF[1], 0.009), lit(testmodel::CYAN)));
    assert!(close(pixel(&img, &p, DIAL[0], DIAL[1], 0.02), lit(testmodel::GREEN)));
    assert_eq!(pixel(&img, &p, 0.0, 0.03, -0.0009), [0, 0, 0], "the LCD is left for egui to draw");
    // The plate: its grey texture times its base factor, lit.
    let plate = pixel(&img, &p, -0.095, 0.055, -0.002);
    assert!(plate[0] > 20 && plate[0] == plate[2] && plate[0].abs_diff(plate[1]) <= 2, "{plate:?}");
    // Outside the radio: the Pi's background.
    assert_eq!(&img[..3], &CLEAR);
    // A pushed key moves into the panel by its travel and is still drawn.
    let pushed: Vec<_> = poses.iter().map(|q| Pose { pushed: q.node == 3, ..*q }).collect();
    let mut with_menu = pushed.clone();
    if !with_menu.iter().any(|q| q.node == 3) {
        with_menu.push(Pose { node: 3, angle: 0.0, pushed: true });
    }
    let img = soft::render(&p.scene, &p.camera(SIZE), &with_menu, radio3d::leds::Leds::UNKNOWN, SIZE.0 as usize, SIZE.1 as usize);
    assert!(close(pixel(&img, &p, -0.06, 0.04, 0.002), lit(testmodel::RED)));
}

/// Every control of `model`'s body `bytes` is picked at its own place
/// through the window's camera, in two window shapes: the view's shape
/// does not decide which knob a click turns.
fn picks_every_control_at_its_place(model: Model, bytes: &[u8], origin: source::Origin) {
    let p = Panel::new(model, bytes, origin).unwrap();
    for size in [(1400.0, 560.0), (900.0, 700.0)] {
        let clip = p.camera(size);
        let px = (size.0 as u32, size.1 as u32);
        for (i, c) in p.table.controls.iter().enumerate() {
            if pick::is_push(c) {
                // A knob's push is the knob.
                continue;
            }
            // Every encoder and pot has a knob to drag. The IC-705's
            // TWIN PBT once packed as a key, its part named after the
            // panel legend rather than fpctl's PBT, and left PBT with
            // nothing on the body to turn it.
            assert!(c.r_out > 0.0 || matches!(c.kind, Kind::Key | Kind::Touch),
                    "{} {}: no knob to turn", model.label(), c.name);
            // A knob part way out across its ring (an inner knob's
            // disc or an outer ring's annulus), on the side towards
            // the view's centre: a tall inner knob hides the far half
            // of its outer ring from an off-centre eye, as it does on
            // the radio. A key or the screen in its middle.
            let (lo, hi) = p.scene.bounds;
            let (dx, dy) = ((lo[0] + hi[0]) / 2.0 - c.pivot[0], (lo[1] + hi[1]) / 2.0 - c.pivot[1]);
            let len = (dx * dx + dy * dy).sqrt().max(1e-6);
            let r = c.r_in + 0.7 * (c.r_out - c.r_in);
            let point = match c.kind {
                Kind::Encoder | Kind::Pot => [c.pivot[0] + r * dx / len, c.pivot[1] + r * dy / len, c.max[2]],
                _ => [(c.min[0] + c.max[0]) / 2.0, (c.min[1] + c.max[1]) / 2.0, c.max[2]],
            };
            let xy = pick::project(&clip, point, px).unwrap();
            let hit = p.hover(xy, size).map(|h| h.control);
            assert_eq!(hit, Some(i), "{} {}: {:?} picked {:?}", model.label(), c.name, size,
                       hit.map(|h| p.table.controls[h].name));
        }
    }
}

/// The unbranded bodies the app ships fit their radios' tables, and
/// every control on them works where it is drawn.
#[test]
fn every_control_of_every_bundled_body_is_picked_at_its_own_place() {
    for model in Model::ALL {
        let Some(bytes) = source::bundled(model) else { continue };
        scene::check(&bytes, &table(model)).unwrap_or_else(|e| panic!("{}: {e}", model.label()));
        picks_every_control_at_its_place(model, &bytes, source::Origin::Bundled);
    }
}

/// The same for the private branded models (radios/<radio>/asset, read
/// at run time, never compiled into the app).
#[test]
#[ignore = "reads the private radios/<radio>/asset models; run in the private tree"]
fn every_control_of_every_radio_is_picked_at_its_own_place() {
    for model in Model::ALL {
        let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../radios").join(model.key()).join("asset").join(source::file_name(model));
        let bytes = std::fs::read(&path).unwrap_or_else(|e| panic!("{}: {e}", path.display()));
        picks_every_control_at_its_place(model, &bytes, source::Origin::DataFolder(path));
    }
}
