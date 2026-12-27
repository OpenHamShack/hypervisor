//! A failed settings load must be visible before the picker or radio controls.
//! The single tap uses core 3's ordinary verified access save; never grant an
//! in-memory-only exception that would lock the owner out again on reboot.
use crate::settings_canvas::{Scene, Surface};
use bcm2710_net::settings as host;
use cardstore::settings::Text;
use input::{
    flat::Rect,
    settings::{self, Canvas, Taps, Target},
    share::PointerWord,
};

#[derive(PartialEq, Eq)]
pub enum State {
    Absent,
    Open,
    Closed,
}
pub struct Overlay {
    taps: Option<Taps>,
    sequence: u32,
    busy: bool,
    painted: bool,
    held: bool,
    message: Text<192>,
}
impl Overlay {
    pub fn new() -> Self {
        Self {
            taps: None,
            sequence: 0,
            busy: false,
            painted: false,
            held: false,
            message: Text::empty(),
        }
    }
    pub fn step(
        &mut self,
        surface: &mut Surface,
        p: &PointerWord,
        live: bool,
        flip: impl FnOnce(u32) -> bool,
    ) -> State {
        if !host::recovery_needed() {
            return if self.taps.take().is_some() {
                State::Closed
            } else {
                State::Absent
            };
        }
        if self.taps.is_none() {
            // Ignore a touch already held when the warning appears.
            self.taps = Some(Taps::new(p));
            self.painted = false;
        }
        let (sequence, reply) = host::result();
        if self.busy && sequence != self.sequence {
            self.busy = false;
            self.message = Text::new(reply.as_str()).unwrap_or_else(|_| {
                Text::new("Recovery failed; check the card and try again").unwrap()
            });
            self.painted = false;
        }
        let f = surface.frame();
        let display = (f.width as u32, f.height as u32);
        let button = open_button(display);
        let at = button
            .contains(p.x as u32, p.y as u32)
            .then_some(Target::Row(0));
        let taps = self.taps.as_mut().unwrap();
        let tapped = taps.step(p, at, live && !self.busy).is_some();
        let held = taps.held().is_some();
        if held != self.held {
            self.held = held;
            self.painted = false;
        }
        if tapped {
            self.sequence = host::result().0;
            self.busy = host::request(b"access open", &[]);
            self.message = Text::new(if self.busy {
                "Saving open access..."
            } else {
                "Busy; tap Open access again"
            })
            .unwrap();
            self.painted = false;
        }
        if !self.painted {
            let scene = self.draw(
                display,
                host::load_error().unwrap_or("settings could not be read"),
            );
            surface.present(&scene, flip);
            self.painted = true;
        }
        State::Open
    }
    fn draw(&self, display: (u32, u32), reason: &str) -> Scene {
        let (w, h) = display;
        let rect = |y, height| Rect {
            x: 16,
            y: y * h / 480,
            w: w - 32,
            h: height * h / 480,
        };
        let mut d = Scene::new();
        d.fill(Rect { x: 0, y: 0, w, h }, 0x000a1018);
        d.fill(
            Rect {
                x: 0,
                y: 0,
                w,
                h: 76 * h / 480,
            },
            0x00802020,
        );
        d.text(rect(8, 60), b"Host settings could not be loaded");
        d.paragraph(rect(92, 80), reason.as_bytes());
        d.text(rect(176, 42), b"Remote access is locked for this boot.");
        d.text(
            rect(220, 42),
            b"Your previous access policy could not be read.",
        );
        d.text(
            rect(264, 42),
            b"Open access saves open defaults to the card.",
        );
        settings::button(&mut d, open_button(display), b"Open access", self.held);
        d.paragraph(rect(390, 60), self.message.as_str().as_bytes());
        d.text(rect(448, 32), b"Transmit disabled");
        d
    }
}
fn open_button((w, h): (u32, u32)) -> Rect {
    Rect {
        x: 16,
        y: 316 * h / 480,
        w: w - 32,
        h: 60 * h / 480,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn recovery_reason_and_action_fit_both_panels() {
        let mut overlay = Overlay::new();
        overlay.message = Text::new("err card write failed; check the card and try again").unwrap();
        for display in [(800, 480), (480, 272)] {
            overlay
                .draw(display, "damaged or unknown host settings")
                .assert_fits(display);
        }
    }
}
