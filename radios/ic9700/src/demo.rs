//! A scripted pointer for the IC-9700 (hv's `demo-input` feature): it works
//! the 3D radio's controls during a board run with nothing plugged in,
//! through the same picking, gestures and fpctl path a mouse takes. The
//! IC-7300's script (radios/ic7300/src/demo.rs) with this radio's controls.
//!
//! Timed from the renderer's start. The IC-9700 reaches its main screen
//! later than the IC-7300 on the board (its settings EEPROMs are read by
//! bit-banging, millions of traps), so the script waits 12 s and is over by
//! about 27 s, inside a run's 30 s; then it starts again for longer runs.

use input::pointer::{Aim, Step};
use Step::*;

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

const DIAL: [Step; 28] = [
    Wait(12_000),
    // While the board's OpenVG slices outlast the sub CPU's 200 us
    // handshake, the radio comes up with "SUB CPU firmware is wrong
    // version" over the main screen (notes/ic9700.md); its CLOSE is here.
    Mark("touch: tap CLOSE on the dialog the board's boot leaves up"),
    Move(Aim::Lcd(350, 222), 300),
    Down,
    Wait(80),
    Up,
    Wait(700),
    Mark("dial: one turn clockwise by dragging (50 detents)"),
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
    Wait(800),
    Mark("menu: click MENU"),
    Move(Aim::Control("MENU"), 300),
    Down,
    Wait(200),
    Up,
    Wait(1600),
    Mark("menu: click EXIT"),
    Move(Aim::Control("EXIT"), 300),
    Down,
];

const REST: [Step; 26] = [
    Wait(200),
    Up,
    Wait(1200),
    Mark("touch: tap FM on the LCD (the MODE menu)"),
    Move(Aim::Lcd(30, 38), 300),
    Down,
    Wait(80),
    Up,
    Wait(1600),
    Mark("touch: EXIT"),
    Move(Aim::Control("EXIT"), 300),
    Down,
    Wait(200),
    Up,
    Wait(1200),
    Mark("af: turn the MAIN band's AF up 60 degrees"),
    Move(Aim::Rim("AF_MAIN", 90.0, 0.7), 300),
    Down,
    Circle("AF_MAIN", 90.0, 60.0, 0.7, 600),
    Up,
    Wait(800),
    Mark("done: pointer parked on the dial"),
    Move(Aim::Rim("MAIN_DIAL", 45.0, 0.5), 300),
    Wait(300),
    Mark("done"),
    Wait(0),
];

pub static SCRIPT: [Step; 54] = cat::<28, 26, 54>(DIAL, REST);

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
