//! A scripted pointer for the IC-7300 (hv's `demo-input` feature): it
//! works the 3D radio's controls during a board run with nothing plugged
//! in, through the same picking, gestures and fpctl path a mouse takes,
//! so the whole path can be checked from the HDMI capture and the run's
//! log. Steps aim at controls by name and are projected through each
//! frame's camera, so the script does not depend on the framing.
//!
//! Timed from the renderer's start. The main image starts within a
//! second of that and reaches its main screen about 5.2 s later
//! (notes/render.md), and a run stops 30 s into the main image, so the
//! script starts at 7.5 s and is over by about 27; then it starts again, for
//! longer runs (ICOM_HV_MAIN_S). Each `Mark` is printed
//! by the renderer with its time, to line captures up with the steps.

use input::pointer::{Aim, Step};
use Step::*;

/// Press and release, held long enough to be a click on any route.
macro_rules! click {
    ($aim:expr) => {
        [Move($aim, 300), Down, Wait(200), Up]
    };
}

const fn cat<const A: usize, const B: usize, const N: usize>(a: [Step; A], b: [Step; B]) -> [Step; N] {
    assert!(A + B == N);
    let mut out = [Wait(0); N];
    let mut i = 0;
    while i < A {
        out[i] = a[i];
        i += 1;
    }
    while i < N {
        out[i] = b[i - A];
        i += 1;
    }
    out
}

const DIAL: [Step; 16] = [
    Wait(7500),
    Mark("dial: one turn clockwise by dragging (50 counts)"),
    Move(Aim::Rim("MAIN_DIAL", 90.0, 0.75), 300),
    Down,
    Circle("MAIN_DIAL", 90.0, 360.0, 0.75, 1500),
    Up,
    Wait(500),
    Mark("dial: ten wheel notches anticlockwise"),
    Move(Aim::Rim("MAIN_DIAL", 200.0, 0.5), 300),
    Wheel(-5),
    Wait(300),
    Wheel(-5),
    Wait(500),
    Mark("menu: click MENU"),
    Move(Aim::Control("MENU"), 300),
    Down,
];

const MENU: [Step; 16] = [
    Wait(200),
    Up,
    Wait(1600),
    Mark("menu: click EXIT"),
    Move(Aim::Control("EXIT"), 300),
    Down,
    Wait(200),
    Up,
    Wait(1000),
    Mark("touch: tap the mode (USB) on the LCD"),
    Move(Aim::Lcd(100, 15), 300),
    Down,
    Wait(80),
    Up,
    Wait(1600),
    Mark("touch: EXIT"),
];

const KNOBS: [Step; 33] = cat(
    cat::<4, 1, 5>(click!(Aim::Control("EXIT")), [Wait(1000)]),
    [
        Mark("multi: push MULTI without turning"),
        Move(Aim::Rim("MULTI", 45.0, 0.5), 300),
        Down,
        Wait(200),
        Up,
        Wait(1100),
        Mark("multi: turn MULTI a quarter clockwise"),
        Move(Aim::Rim("MULTI", 90.0, 0.7), 300),
        Down,
        Circle("MULTI", 90.0, 90.0, 0.7, 700),
        Up,
        Wait(1000),
        Mark("af: turn AF up 60 degrees"),
        Move(Aim::Rim("AF", 90.0, 0.7), 300),
        Down,
        Circle("AF", 90.0, 60.0, 0.7, 600),
        Up,
        Wait(600),
        Mark("pbt: turn the inner PBT a quarter clockwise"),
        Move(Aim::Rim("PBT_IN", 90.0, 0.7), 300),
        Down,
        Circle("PBT_IN", 90.0, 90.0, 0.7, 700),
        Up,
        Wait(1100),
        Mark("pbt: push PBT_IN (PBT_CLR)"),
        Move(Aim::Rim("PBT_IN", 0.0, 0.3), 300),
        Down,
        Wait(200),
    ],
);

const END: [Step; 6] = [Up, Wait(1100), Mark("done: pointer parked on the dial"), Move(Aim::Rim("MAIN_DIAL", 45.0, 0.5), 300), Wait(300), Mark("done")];

pub static SCRIPT: [Step; 71] = cat(cat::<16, 16, 32>(DIAL, MENU), cat::<33, 6, 39>(KNOBS, END));

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::{CONTROLS, SCREEN};

    /// Every control the script aims at is in the table, and it is over
    /// before the run's 30 s main-image budget is.
    #[test]
    fn the_script_names_real_controls_and_fits_the_run() {
        let mut ms = 0u32;
        for s in SCRIPT.iter() {
            let name = match *s {
                Move(Aim::Control(n), t) | Move(Aim::Rim(n, _, _), t) => {
                    ms += t;
                    Some(n)
                }
                Circle(n, _, _, _, t) => {
                    ms += t;
                    Some(n)
                }
                Wait(t) | Move(_, t) | Swipe(_, _, t) => {
                    ms += t;
                    None
                }
                _ => None,
            };
            if let Some(n) = name {
                assert!(CONTROLS.iter().any(|c| c.name == n), "{n}");
            }
        }
        assert!((20_000..27_500).contains(&ms), "{ms} ms");
        let _ = SCREEN;
    }
}

/// The renderer's face-on camera for the IC-7300 (bounds from the
/// asset), built the same way motion::face_on does. Shared with
/// fpctl's tests, which play pointer steps through to the report.
#[cfg(test)]
pub(crate) fn face_on() -> [[f32; 4]; 4] {
    let (hw, hh) = (0.12f32 * 1.03, 0.051f32 * 1.03);
    let t = (7.5f32).to_radians().tan();
    let aspect = 16.0 / 9.0;
    let d = (hh / t).max(hw / (t * aspect));
    let (n, f) = (d * 0.5, d + 0.35);
    let c = 0.043f32;
    let p = [
        [1.0 / t / aspect, 0.0, 0.0, 0.0],
        [0.0, 1.0 / t, 0.0, 0.0],
        [0.0, 0.0, (f + n) / (n - f), 2.0 * f * n / (n - f)],
        [0.0, 0.0, -1.0, 0.0],
    ];
    // view: translate by (0, -c, -d)
    let v = [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, -c], [0.0, 0.0, 1.0, -d], [0.0, 0.0, 0.0, 1.0]];
    let mut m = [[0.0; 4]; 4];
    for i in 0..4 {
        for j in 0..4 {
            m[i][j] = (0..4).map(|k| p[i][k] * v[k][j]).sum();
        }
    }
    m
}

#[cfg(test)]
mod played {
    use super::{face_on, SCRIPT};
    use crate::model::{CONTROLS, SCREEN};
    use input::gesture::Gestures;
    use input::pick;
    use input::pointer::{Script, Source};

    /// Played at the board's frame rates, the script sends what its marks
    /// say: a whole turn of the dial is 50 counts, the wheel ten back.
    #[test]
    fn played_through_the_gestures_the_script_sends_what_it_says() {
        for frame_ms in [16u64, 33] {
            let m = face_on();
            let mut s = Script::new(&SCRIPT, &CONTROLS, &SCREEN);
            let mut g = Gestures::new(&CONTROLS, &SCREEN);
            let mut out: Vec<String> = Vec::new();
            let mut now = 0;
            while !s.done() {
                let smp = s.sample(now, &m, (1920, 1080));
                let r = pick::ray(&m, (smp.x, smp.y), (1920, 1080));
                g.frame(now, &smp, r.as_ref());
                g.flush(|l| {
                    out.push(String::from_utf8(l.to_vec()).unwrap());
                    true
                });
                now += frame_ms;
            }
            let sum = |p: &str, pos: bool| -> i32 {
                out.iter().filter_map(|l| l.strip_prefix(p)).map(|n| n.parse::<i32>().unwrap()).filter(|&n| (n > 0) == pos).sum()
            };
            assert_eq!(sum("enc MAIN_DIAL ", true), 50, "{frame_ms} ms frames: {out:?}");
            assert_eq!(sum("enc MAIN_DIAL ", false), -10);
            assert_eq!(sum("enc MULTI ", true), 6);
            assert_eq!(sum("enc PBT_IN ", true), 6);
            for l in ["key MENU 1", "key EXIT 0", "press MULTI_PUSH", "press PBT_CLR", "touch 100 15"] {
                assert!(out.iter().any(|o| o == l), "{l}: {out:?}");
            }
        }
    }
}
