//! Small host-owned notification. Dismissal consumes the entire touch so it
//! cannot become a radio key/touch, even over the full-screen 7610 LCD.
use crate::{host::fb::Frame, panel2d::{fill, pixel, text}};
use bcm2710_net::debug::crashes;
use core::{fmt::Write, sync::atomic::Ordering::*};
use input::{flat::Rect, share::PointerWord};
pub struct Overlay { held: bool, presses: u8 }
impl Overlay {
    pub fn new(s: &PointerWord) -> Self { Self { held: false, presses: s.presses } }
    fn rect(f: &Frame) -> Rect {
        let w = (f.width as u32).saturating_sub(16).min(384);
        Rect { x: (f.width as u32-w)/2, y: 8, w, h: 72.min((f.height as u32).saturating_sub(8)) }
    }
    pub fn visible(&self) -> bool { crashes::NOTICE.load(Acquire) != crashes::DISMISSED.load(Acquire) }
    pub fn step(&mut self, f: &Frame, s: &PointerWord) -> bool {
        let fresh = s.presses != self.presses; self.presses = s.presses;
        if self.visible() && fresh && Self::rect(f).contains(s.x as u32,s.y as u32) { self.held = true; }
        let consumed = self.held;
        if self.held && !s.down { crashes::dismiss(); self.held = false; }
        consumed
    }
    pub fn draw(&self, f: &Frame) {
        if !self.visible() || f.width < 320 || f.height < 80 { return; }
        let r = Self::rect(f);
        fill(f,r.x,r.y,r.w,r.h,pixel(f,0x403020));
        text(f,b"Crash report saved",r.x+r.w/2,r.y+4,1,pixel(f,0xffcc80));
        let mut line = crate::heapless_line();
        let _ = write!(line,"crash get {} / close",crashes::LATEST.load(Acquire));
        text(f,line.as_str().as_bytes(),r.x+r.w/2,r.y+36,1,pixel(f,0xffffff));
    }
}
