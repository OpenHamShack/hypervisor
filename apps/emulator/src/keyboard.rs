//! Framework-independent key map. The UI maps physical key events here;
//! panel names are resolved through the running radio's own control table
//! (`parts::fpctl::Tables`, aliases included), so one PC key means the same
//! job on every radio and simply does nothing on a radio without that key.
use parts::fpctl::{Kind, Tables};
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Key {
    Up,
    Down,
    Left,
    Right,
    M,
    F,
    S,
    Q,
    Escape,
    Enter,
    R,
    C,
    L,
    T,
    N,
    B,
    X,
}

pub fn dial(key: Key) -> Option<i32> {
    match key {
        Key::Up | Key::Right => Some(1),
        Key::Down | Key::Left => Some(-1),
        _ => None,
    }
}

/// PC key, the panel control names it stands for (the first one the
/// radio's table knows wins), and the key's label for the help list. The
/// names were the IC-705's; the second spellings are the same job on the
/// IC-7300 (RIT) and IC-9700 (RIT, AFC_AUTO_TUNE). MPAD reaches the 9700's
/// MEMO_PAD through that radio's own alias.
pub const PANEL: &[(Key, &[&str], &str)] = &[
    (Key::M, &["MENU"], "M"),
    (Key::F, &["FUNCTION"], "F"),
    (Key::S, &["M_SCOPE"], "S"),
    (Key::Q, &["QUICK"], "Q"),
    (Key::Escape, &["EXIT"], "Esc"),
    (Key::Enter, &["MULTI_PUSH"], "Enter"),
    (Key::R, &["RIT_DTX", "RIT"], "R"),
    (Key::C, &["CALL_DR"], "C"),
    (Key::L, &["SPEECH_LOCK"], "L"),
    (Key::T, &["AUTO_TUNE", "AFC_AUTO_TUNE"], "T"),
    (Key::N, &["SCAN"], "N"),
    (Key::B, &["MPAD"], "B"),
    (Key::X, &["XFC"], "X"),
];

/// The panel key id `key` presses on the radio with these tables, if any.
pub fn panel(tables: &Tables, key: Key) -> Option<usize> {
    let (_, names, _) = PANEL.iter().find(|(k, _, _)| *k == key)?;
    names.iter().find_map(|n| tables.lookup(Kind::Key, n))
}

/// Every PC key this radio answers to, as (label, panel key id), for the
/// window's keyboard help. Keys the radio has no control for are left out
/// rather than listed as doing nothing.
pub fn bindings(tables: &Tables) -> Vec<(&'static str, usize)> {
    PANEL
        .iter()
        .filter_map(|&(key, _, label)| Some((label, panel(tables, key)?)))
        .collect()
}

#[derive(Default)]
pub struct Wheel(f32);
impl Wheel {
    /// Egui reports wheel motion in logical points (40 per ordinary notch).
    /// Retain trackpad fractions so slow motions still produce dial counts.
    pub fn turn(&mut self, points: f32) -> i32 {
        if !points.is_finite() {
            return 0;
        }
        self.0 += points / 40.0;
        let counts = self.0.trunc() as i32;
        self.0 -= counts as f32;
        counts
    }
}

/// Combine independent mouse/keyboard holds and emit only actual edges.
/// Process each event, so a short press and release in one UI frame survives.
#[derive(Default)]
pub struct PanelState {
    keyboard: std::collections::HashSet<usize>,
    mouse: std::collections::HashSet<usize>,
}
impl PanelState {
    pub fn keyboard(&mut self, id: usize, down: bool) -> Option<(usize, bool)> {
        let old = self.keyboard.contains(&id) || self.mouse.contains(&id);
        if down {
            self.keyboard.insert(id);
        } else {
            self.keyboard.remove(&id);
        }
        let new = self.keyboard.contains(&id) || self.mouse.contains(&id);
        (old != new).then_some((id, new))
    }
    pub fn mouse(&mut self, id: usize, down: bool) -> Option<(usize, bool)> {
        let old = self.keyboard.contains(&id) || self.mouse.contains(&id);
        if down {
            self.mouse.insert(id);
        } else {
            self.mouse.remove(&id);
        }
        let new = self.keyboard.contains(&id) || self.mouse.contains(&id);
        (old != new).then_some((id, new))
    }
    /// Whether key `id` is down by either hand: the radio's body draws it
    /// pushed in.
    pub fn is_down(&self, id: usize) -> bool {
        self.keyboard.contains(&id) || self.mouse.contains(&id)
    }
    pub fn release_keyboard(&mut self) -> Vec<(usize, bool)> {
        self.keyboard
            .drain()
            .filter(|id| !self.mouse.contains(id))
            .map(|id| (id, false))
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn arrows_turn_in_both_directions_and_panel_keys_do_not() {
        assert_eq!(dial(Key::Up), Some(1));
        assert_eq!(dial(Key::Right), Some(1));
        assert_eq!(dial(Key::Down), Some(-1));
        assert_eq!(dial(Key::Left), Some(-1));
        assert_eq!(dial(Key::M), None);
        let t = &ic705::fpctl::TABLES;
        assert_eq!(panel(t, Key::Escape), t.lookup(Kind::Key, "EXIT"));
        assert_eq!(panel(t, Key::Enter), t.lookup(Kind::Key, "MULTI_PUSH"));
        assert_eq!(panel(t, Key::Up), None);
    }
    #[test]
    fn wheel_keeps_fractional_trackpad_motion_and_direction() {
        let mut wheel = Wheel::default();
        for _ in 0..3 {
            assert_eq!(wheel.turn(10.0), 0);
        }
        assert_eq!(wheel.turn(10.0), 1);
        assert_eq!(wheel.turn(-80.0), -2);
        assert_eq!(wheel.turn(f32::NAN), 0);
        assert_eq!(wheel.turn(40.0), 1);
    }
    #[test]
    fn short_taps_repeats_and_combined_holds_keep_their_edges() {
        let mut panel = PanelState::default();
        assert_eq!(panel.keyboard(3, true), Some((3, true)));
        assert_eq!(panel.keyboard(3, true), None); // OS repeat is not another panel press
        assert_eq!(panel.keyboard(3, false), Some((3, false))); // same UI frame
        assert_eq!(panel.mouse(3, true), Some((3, true)));
        assert_eq!(panel.keyboard(3, true), None);
        assert!(panel.release_keyboard().is_empty()); // mouse is still holding
        assert_eq!(panel.mouse(3, false), Some((3, false)));
        assert_eq!(panel.keyboard(9, true), Some((9, true)));
        assert_eq!(panel.release_keyboard(), [(9, false)]);
        assert_eq!(panel.keyboard(9, false), None); // late release after focus loss
    }
    /// For every radio: each bound PC key reaches a real key id of that
    /// radio, the one its name says, and no two PC keys press the same one.
    #[test]
    fn every_panel_binding_is_a_real_unique_control_on_every_radio() {
        for t in [
            &ic705::fpctl::TABLES,
            &ic7300::fpctl::TABLES,
            &ic9700::fpctl::TABLES,
            &ic7610::fpctl::TABLES,
        ] {
            let mut ids = std::collections::HashSet::new();
            for (label, id) in bindings(t) {
                assert!(id < t.keys.len(), "{} {label} -> {id}", t.radio);
                assert!(ids.insert(id), "{}: {label} collides on {}", t.radio, t.keys[id]);
                let (_, names, _) = PANEL.iter().find(|p| p.2 == label).unwrap();
                assert!(
                    names.iter().any(|n| t.lookup(Kind::Key, n) == Some(id)),
                    "{} {label} pressed {}",
                    t.radio,
                    t.keys[id]
                );
            }
            // MENU, EXIT and the MULTI push are how anyone gets around any
            // of these radios' screens; losing one is a regression.
            for must in [Key::M, Key::Escape, Key::Enter] {
                assert!(panel(t, must).is_some(), "{} lost {must:?}", t.radio);
            }
        }
    }

    /// The IC-705 keeps every shortcut it had before other radios existed,
    /// with the same targets; the others resolve their own spellings.
    #[test]
    fn each_radio_resolves_its_own_spelling_of_a_shared_job() {
        let name = |t: &Tables, k| panel(t, k).map(|id| t.keys[id]);
        let (a, b, c) = (&ic705::fpctl::TABLES, &ic7300::fpctl::TABLES, &ic9700::fpctl::TABLES);
        assert_eq!(bindings(a).len(), PANEL.len());
        assert_eq!(name(a, Key::R), Some("RIT_DTX"));
        assert_eq!(name(b, Key::R), Some("RIT"));
        assert_eq!(name(c, Key::R), Some("RIT"));
        assert_eq!(name(c, Key::T), Some("AFC_AUTO_TUNE"));
        assert_eq!(name(c, Key::B), Some("MEMO_PAD"));
        // The 7300 has no CALL or SCAN key: unbound, not misdirected.
        assert_eq!(name(b, Key::C), None);
        assert_eq!(name(b, Key::N), None);
    }
}
