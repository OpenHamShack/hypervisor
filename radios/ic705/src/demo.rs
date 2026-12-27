//! A scripted pointer for the IC-705 (hv's `demo-input`): it works the 3D
//! radio's controls through the same picking, gestures and fpctl path a
//! mouse takes, so the whole input path can be checked on the board from
//! the HDMI capture and the run's log. Steps aim at controls by name and
//! are projected through each frame's camera.
//!
//! Timed from the renderer's start. On the board 705E140 shows its main
//! screen about 25 s in (its first-power-up start-up screens come first:
//! the bit-banged EEPROM read is most of the wait), and input during the
//! start-up screens left it on "RF Power (HF)" (run 20261122-224451), so
//! the script starts at 32 s and is over by about 47; build the run with
//! ICOM_HV_MAIN_S=75.

use input::pointer::{Aim, Step};
use Step::*;

pub static SCRIPT: [Step; 37] = [
    Wait(32_000),
    Mark("dial: a quarter turn clockwise by dragging"),
    Move(Aim::Rim("MAIN_DIAL", 90.0, 0.75), 300),
    Down,
    Circle("MAIN_DIAL", 90.0, 90.0, 0.75, 800),
    Up,
    Wait(1000),
    Mark("dial: five wheel notches anticlockwise"),
    Move(Aim::Rim("MAIN_DIAL", 200.0, 0.5), 300),
    Wheel(-5),
    Wait(1500),
    Mark("menu: click MENU"),
    Move(Aim::Control("MENU"), 300),
    Down,
    Wait(200),
    Up,
    Wait(2500),
    Mark("menu: click EXIT"),
    Move(Aim::Control("EXIT"), 300),
    Down,
    Wait(200),
    Up,
    Wait(2000),
    Mark("touch: tap the mode (USB) on the LCD"),
    Move(Aim::Lcd(43, 39), 300),
    Down,
    Wait(150),
    Up,
    Wait(2500),
    Mark("af: turn AF/RF-SQL a quarter clockwise"),
    Move(Aim::Rim("AF_RF_SQL", 90.0, 0.7), 300),
    Down,
    Circle("AF_RF_SQL", 90.0, 90.0, 0.7, 800),
    Up,
    Wait(1500),
    Mark("done"),
    Wait(300),
];

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::CONTROLS;

    #[test]
    fn the_script_names_real_controls() {
        for s in SCRIPT.iter() {
            let name = match *s {
                Move(Aim::Control(n), _) | Move(Aim::Rim(n, _, _), _) | Circle(n, _, _, _, _) => Some(n),
                _ => None,
            };
            if let Some(n) = name {
                assert!(CONTROLS.iter().any(|c| c.name == n), "{n}");
            }
        }
    }
}
