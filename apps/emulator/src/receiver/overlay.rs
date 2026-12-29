//! "No receiver": what the radio's screen says, in the app's own words and
//! look, while it has nothing to hear. Drawn by the window over the LCD
//! picture, never into the radio's framebuffer, so the firmware's screen
//! is untouched and the words go the moment a source streams.
//!
//! **Where.** Over the scope's trace and waterfall, the same on every
//! radio and whether or not the scope is shown: that is where a real
//! IC-705, 7300, 9700 and 7610 draw their scope when it is up, so the words
//! never hide the frequency readout or the meter. It stops above the
//! scope's soft keys (SPAN, HOLD, CENT/FIX, EXPD/SET and the rest): the
//! first version reached the screen's bottom edge and lay over that row,
//! which looked as if the keys were switched off. On the IC-9700, with the
//! scope down, that part is the SUB band's readout: it is covered while
//! there is no receiver, as the scope covers it on the real radio.
//!
//! **Never in the way of a touch.** The words are painted shapes, not a
//! widget, so they take no pointer input at all: a click on them reaches
//! the screen (or the 3D panel's picking) underneath exactly as it would
//! without them. Keep it that way; a `Window` or an `Area` here would
//! start swallowing touches meant for the radio.

use super::Seen;
use crate::radio::Model;
use eframe::egui::{self, Color32, Pos2, Stroke};
use sdrsrc::State;

/// The picture's place on `model`'s screen: left, top, right, bottom, as
/// fractions of the LCD, measured from the screens at boot.
pub fn area(model: Model) -> [f32; 4] {
    match model {
        // The scope's grid, from under its title row (y 166 of 272) to
        // just above the soft keys (which start at y 241).
        Model::Ic705 | Model::Ic7300 | Model::Ic9700 => [0.03, 0.61, 0.97, 0.86],
        // Right of the function keys (x 96 of 800), from under the scope's
        // title row (y 289 of 480) to above the soft keys (y 446).
        Model::Ic7610 => [0.12, 0.6, 0.98, 0.9],
    }
}

/// `area` on the screen as drawn: `lcd` is the LCD's corners in window
/// points, top left, top right, bottom right, bottom left (the radio view's
/// projected screen, or the screen-only view's rectangle). Bilinear, so a
/// screen seen at an angle gets a picture lying on it.
pub fn place(lcd: [Pos2; 4], area: [f32; 4]) -> [Pos2; 4] {
    let at = |u: f32, v: f32| {
        let top = lcd[0] + (lcd[1] - lcd[0]) * u;
        let bottom = lcd[3] + (lcd[2] - lcd[3]) * u;
        top + (bottom - top) * v
    };
    let [l, t, r, b] = area;
    [at(l, t), at(r, t), at(r, b), at(l, b)]
}

pub fn rect_corners(r: egui::Rect) -> [Pos2; 4] {
    [r.left_top(), r.right_top(), r.right_bottom(), r.left_bottom()]
}

/// The two lines to show, if any.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Words {
    pub title: String,
    pub hint: String,
}

fn words_of(title: &str, hint: impl Into<String>) -> Option<Words> {
    Some(Words { title: title.into(), hint: hint.into() })
}

/// What to say for the receiver as `seen`: nothing once a source streams
/// and the radio is tuned inside it.
pub fn words(seen: &Seen) -> Option<Words> {
    let Some(status) = &seen.status else {
        return words_of("No receiver", "Choose a receiver in the Receiver panel");
    };
    match status.state {
        State::Idle => words_of("No receiver", "Choose a receiver in the Receiver panel"),
        State::Connecting => words_of("Connecting", status.message.clone()),
        State::Waiting => {
            let again = status.retry_in.map_or(String::new(), |d| format!(" Trying again in {} s.", d.as_secs().max(1)));
            words_of("Receiver lost", format!("{}{again}", status.message))
        }
        State::Failed => words_of("No receiver", status.message.clone()),
        State::Ended => words_of("Recording ended", "Tick Loop in the Receiver panel, or connect again"),
        State::Streaming => match (&seen.note, seen.tuned) {
            (Some(note), _) => words_of("Out of this receiver's reach", note.clone()),
            (None, None) => words_of("Listening", "Reading the radio's frequency"),
            (None, Some(_)) => None,
        },
    }
}

/// Draw `words` on the quad `at`: the window's own panel colours, not the
/// radio's, so nobody takes it for something the firmware drew.
pub fn paint(painter: &egui::Painter, at: [Pos2; 4], words: &Words) {
    let visuals = &painter.ctx().style().visuals;
    let fill = visuals.window_fill.gamma_multiply(0.92);
    let stroke = Stroke::new(1.0_f32, visuals.widgets.noninteractive.bg_stroke.color);
    painter.add(egui::Shape::convex_polygon(at.to_vec(), fill, stroke));
    let height = ((at[3] - at[0]).length() + (at[2] - at[1]).length()) / 2.0;
    let width = ((at[1] - at[0]).length() + (at[2] - at[3]).length()) / 2.0;
    let centre = Pos2::new(at.iter().map(|p| p.x).sum::<f32>() / 4.0, at.iter().map(|p| p.y).sum::<f32>() / 4.0);
    let big = (height * 0.22).clamp(9.0, 28.0);
    let small = (big * 0.6).max(8.0);
    let text = visuals.strong_text_color();
    painter.text(centre - egui::vec2(0.0, big * 0.45), egui::Align2::CENTER_CENTER, &words.title, egui::FontId::proportional(big), text);
    if !words.hint.is_empty() {
        let galley = painter.layout(
            words.hint.clone(),
            egui::FontId::proportional(small),
            visuals.text_color(),
            (width * 0.9).max(40.0),
        );
        let at = centre + egui::vec2(-galley.size().x / 2.0, big * 0.35);
        painter.galley(at, galley, Color32::PLACEHOLDER);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(a: Pos2, b: Pos2) -> bool {
        (a - b).length() < 1e-3
    }

    #[test]
    fn the_area_lands_on_a_square_screen_and_on_one_seen_at_an_angle() {
        let screen = rect_corners(egui::Rect::from_min_max(Pos2::new(100.0, 50.0), Pos2::new(580.0, 322.0)));
        let q = place(screen, [0.0, 0.5, 1.0, 1.0]);
        assert!(close(q[0], Pos2::new(100.0, 186.0)) && close(q[2], Pos2::new(580.0, 322.0)), "{q:?}");
        // A screen narrower at the top, as a radio tipped back draws it.
        let tipped = [Pos2::new(20.0, 0.0), Pos2::new(80.0, 0.0), Pos2::new(100.0, 40.0), Pos2::new(0.0, 40.0)];
        let q = place(tipped, [0.0, 0.5, 1.0, 1.0]);
        assert!(close(q[0], Pos2::new(10.0, 20.0)) && close(q[1], Pos2::new(90.0, 20.0)), "{q:?}");
        assert!(close(q[2], tipped[2]) && close(q[3], tipped[3]));
    }

    /// Where `model`'s soft-key row starts, as a fraction of the LCD's height,
    /// measured from the screens at boot: the overlay stays above it.
    fn soft_keys_top(model: Model) -> f32 {
        match model {
            Model::Ic705 | Model::Ic7300 | Model::Ic9700 => 241.0 / 272.0,
            Model::Ic7610 => 446.0 / 480.0,
        }
    }

    /// Every radio's area is inside its screen, below its readout (which
    /// all four draw in the top half) and above its soft keys.
    #[test]
    fn every_area_is_on_screen_and_clear_of_the_readout_and_the_keys() {
        for model in Model::ALL {
            let [l, t, r, b] = area(model);
            assert!(0.0 <= l && l < r && r <= 1.0 && 0.5 < t && t < b && b <= 1.0, "{model:?}");
            assert!(b < soft_keys_top(model), "{model:?}: over the soft keys");
            let (w, h) = model.lcd_size();
            assert!((r - l) * w as f32 > 300.0 && (b - t) * h as f32 > 60.0, "{model:?}: room for two lines");
        }
    }

    fn status(state: State, message: &str) -> sdrsrc::Status {
        let mut s = sdrsrc::Source::start(sdrsrc::Config::Wav(sdrsrc::wav::Config {
            path: "/nonexistent".into(),
            centre_hz: None,
            looped: false,
            pace: sdrsrc::wav::Pace::Emulator,
        }), 12_000)
        .status();
        s.state = state;
        s.message = message.into();
        s
    }

    #[test]
    fn the_words_follow_the_source_and_go_when_it_streams() {
        let none = words(&Seen::default()).unwrap();
        assert_eq!((none.title.as_str(), none.hint.as_str()), ("No receiver", "Choose a receiver in the Receiver panel"));
        let seen = |state, message: &str, tuned, note: Option<&str>| Seen {
            status: Some(status(state, message)),
            tuned,
            note: note.map(str::to_string),
        };
        let w = words(&seen(State::Connecting, "Connecting to Edinburgh", None, None)).unwrap();
        assert_eq!(w.hint, "Connecting to Edinburgh");
        let w = words(&seen(State::Failed, "Can't reach 10.0.0.2:1234", None, None)).unwrap();
        assert_eq!((w.title.as_str(), w.hint.as_str()), ("No receiver", "Can't reach 10.0.0.2:1234"));
        assert_eq!(words(&seen(State::Streaming, "", Some((7_074_000, 1)), None)), None);
        let w = words(&seen(State::Streaming, "", Some((145_500_000, 5)), Some("KiwiSDRs stop at 30 MHz"))).unwrap();
        assert!(w.hint.contains("30 MHz"));
        assert!(words(&seen(State::Ended, "", Some((1, 1)), None)).unwrap().hint.contains("Loop"));
    }
}
