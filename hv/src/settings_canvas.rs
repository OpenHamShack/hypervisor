//! Exact paint-command comparison, bounded settings text and completed-frame
//! presentation. No writes reach scanout while a settings frame is composed.
use crate::{host::fb::Frame, terminus};
use input::{
    flat::Rect,
    settings::{Canvas, TextFit},
};

const CAPACITY: usize = 8192;
#[derive(Clone, PartialEq, Eq)]
pub struct Scene {
    bytes: [u8; CAPACITY],
    len: usize,
}
impl Scene {
    pub const fn new() -> Self {
        Self {
            bytes: [0; CAPACITY],
            len: 0,
        }
    }
    fn put(&mut self, b: &[u8]) {
        let end = self.len + b.len();
        assert!(end <= CAPACITY, "settings scene capacity");
        self.bytes[self.len..end].copy_from_slice(b);
        self.len = end;
    }
    fn rect(&mut self, tag: u8, r: Rect) {
        self.put(&[tag]);
        for n in [r.x, r.y, r.w, r.h] {
            self.put(&n.to_le_bytes());
        }
    }
    pub fn paragraph(&mut self, r: Rect, s: &[u8]) {
        // A log is intentionally multiline; every line still uses the same
        // bounded glyph layout as buttons, rows, messages and keyboard labels.
        let gh = 16;
        let columns = (r.w.saturating_sub(16) / 8).max(1) as usize;
        for (i, line) in s.chunks(columns).take((r.h / gh) as usize).enumerate() {
            self.text(
                Rect {
                    y: r.y + i as u32 * gh,
                    h: gh,
                    ..r
                },
                line,
            );
        }
    }
    fn raster(&self, frame: &Frame, display: (u32, u32), row_offset: u32) {
        let mut at = 0;
        let read = |at: &mut usize| {
            let b = self.bytes[*at..*at + 4].try_into().unwrap();
            *at += 4;
            u32::from_le_bytes(b)
        };
        while at < self.len {
            let tag = self.bytes[at];
            at += 1;
            let r = Rect {
                x: read(&mut at),
                y: read(&mut at),
                w: read(&mut at),
                h: read(&mut at),
            };
            if tag == 0 {
                let c = pixel(frame, read(&mut at));
                fill(frame, r, c, row_offset);
            } else {
                let len = read(&mut at) as usize;
                let text = &self.bytes[at..at + len];
                at += len;
                let fit = TextFit::new(display, r, text);
                let ink = pixel(frame, 0x00e0e8f0);
                for i in 0..fit.len {
                    for y in 0..fit.glyph_h {
                        let bits = terminus::row(
                            fit.byte(text, i),
                            (y * terminus::HEIGHT as u32 / fit.glyph_h) as usize,
                        );
                        for x in 0..fit.glyph_w {
                            if bits & (0x8000 >> (x * terminus::WIDTH as u32 / fit.glyph_w)) != 0 {
                                fill(
                                    frame,
                                    Rect {
                                        x: fit.x + i as u32 * fit.glyph_w + x,
                                        y: fit.y + y,
                                        w: 1,
                                        h: 1,
                                    },
                                    ink,
                                    row_offset,
                                );
                            }
                        }
                    }
                }
            }
        }
    }
}
impl Canvas for Scene {
    fn fill(&mut self, r: Rect, colour: u32) {
        self.rect(0, r);
        self.put(&colour.to_le_bytes());
    }
    fn text(&mut self, r: Rect, text: &[u8]) {
        self.rect(1, r);
        self.put(&(text.len() as u32).to_le_bytes());
        self.put(text);
    }
}
fn pixel(f: &Frame, c: u32) -> u32 {
    if f.red_low {
        c & 0xff00 | (c >> 16 & 0xff) | (c & 0xff) << 16
    } else {
        c
    }
}
fn fill(f: &Frame, r: Rect, c: u32, row_offset: u32) {
    let x_end = r.x.saturating_add(r.w).min(f.width as u32);
    let y_end = r.y.saturating_add(r.h).min(row_offset + f.height as u32);
    for y in r.y.max(row_offset)..y_end {
        for x in r.x..x_end {
            unsafe {
                ((f.base as *mut u32).add((y - row_offset) as usize * f.stride + x as usize))
                    .write(c);
            }
        }
    }
}
fn clean(f: &Frame) {
    #[cfg(target_arch = "aarch64")]
    {
        let end = f.base + f.stride * f.height * 4;
        for at in (f.base & !63..end).step_by(64) {
            unsafe {
                core::arch::asm!("dc cvac, {}", in(reg) at);
            }
        }
        unsafe {
            core::arch::asm!("dsb sy");
        }
    }
    #[cfg(not(target_arch = "aarch64"))]
    let _ = f;
}
/// Owns all screens in the firmware allocation. The picker keeps drawing into
/// frame() between settings visits, so overlays always target the shown page.
pub struct Surface {
    allocation: Frame,
    screens: usize,
    front: usize,
}
impl Surface {
    pub fn new(f: Frame, screens: usize) -> Self {
        let available = f.size / (f.stride * f.height * 4);
        Self {
            allocation: f,
            screens: screens.min(available).max(1),
            front: 0,
        }
    }
    fn screen(&self, slot: usize) -> Frame {
        let bytes = self.allocation.stride * self.allocation.height * 4;
        Frame {
            base: self.allocation.base + slot * bytes,
            size: bytes,
            ..self.allocation
        }
    }
    pub fn frame(&self) -> Frame {
        self.screen(self.front)
    }
    pub fn present(&mut self, scene: &Scene, flip: impl FnOnce(u32) -> bool) {
        let display = (self.allocation.width as u32, self.allocation.height as u32);
        if self.screens > 1 {
            let next = (self.front + 1) % self.screens;
            let back = self.screen(next);
            scene.raster(&back, display, 0);
            clean(&back);
            if flip((next * back.height) as u32) {
                self.front = next;
            } else {
                // A refused offset still copies a finished picture: scanout
                // never sees the clear or intermediate button/text passes.
                let front = self.frame();
                unsafe {
                    core::ptr::copy_nonoverlapping(
                        back.base as *const u32,
                        front.base as *mut u32,
                        front.stride * front.height,
                    );
                }
                clean(&front);
            }
        } else {
            // Firmware can return only one screen. Compose a completed row in
            // bounded scratch space, then copy it, without a visible clear.
            let mut row = [0u32; 8192];
            let front = self.frame();
            assert!(front.width <= row.len());
            let scratch = Frame {
                base: row.as_mut_ptr() as usize,
                size: row.len() * 4,
                height: 1,
                stride: row.len(),
                ..front
            };
            for y in 0..front.height {
                scene.raster(&scratch, display, y as u32);
                unsafe {
                    core::ptr::copy_nonoverlapping(
                        row.as_ptr(),
                        (front.base as *mut u32).add(y * front.stride),
                        front.width,
                    );
                }
            }
            clean(&front);
        }
    }
}

#[cfg(test)]
impl Scene {
    pub fn assert_fits(&self, display: (u32, u32)) {
        let mut at = 0;
        let read = |at: &mut usize| {
            let b = self.bytes[*at..*at + 4].try_into().unwrap();
            *at += 4;
            u32::from_le_bytes(b)
        };
        while at < self.len {
            let tag = self.bytes[at];
            at += 1;
            let r = Rect {
                x: read(&mut at),
                y: read(&mut at),
                w: read(&mut at),
                h: read(&mut at),
            };
            assert!(
                r.x + r.w <= display.0 && r.y + r.h <= display.1,
                "box {:?} outside {:?}",
                r,
                display
            );
            if tag == 0 {
                read(&mut at);
            } else {
                let len = read(&mut at) as usize;
                assert_text_fits(display, r, &self.bytes[at..at + len]);
                at += len;
            }
        }
    }
}
#[cfg(test)]
pub fn assert_text_fits(display: (u32, u32), r: Rect, text: &[u8]) {
    let fit = TextFit::new(display, r, text);
    assert!(
        text.is_empty() || fit.len > 0,
        "no room for {:?} in {:?}",
        text,
        r
    );
    assert!(fit.x >= r.x && fit.y >= r.y);
    assert!(fit.x + fit.len as u32 * fit.glyph_w <= r.x + r.w);
    if fit.len > 0 {
        assert!(fit.y + fit.glyph_h <= r.y + r.h);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn compose_offscreen_then_flip_all_three_pages_or_copy_completed_pixels() {
        for screens in [1, 2, 3] {
            let (width, height, stride) = (480, 272, 488);
            let size = stride * height;
            let sentinel = 0x1234abcd;
            let mut pixels = vec![sentinel; size * screens + 16];
            let f = Frame {
                base: pixels.as_mut_ptr() as usize,
                size: size * screens * 4,
                width,
                height,
                stride,
                red_low: false,
            };
            let mut surface = Surface::new(f, screens);
            for pass in 0..5 {
                let colour = 0x000a1018 + pass;
                let mut scene = Scene::new();
                scene.fill(
                    Rect {
                        x: 0,
                        y: 0,
                        w: width as u32,
                        h: height as u32,
                    },
                    colour,
                );
                scene.text(
                    Rect {
                        x: 8,
                        y: 40,
                        w: 464,
                        h: 30,
                    },
                    b"Synthetic bounded settings row with a long value",
                );
                let previous = pixels[..size * screens].to_vec();
                let front = surface.front;
                surface.present(&scene, |y| {
                    assert_eq!(
                        &pixels[front * size..(front + 1) * size],
                        &previous[front * size..(front + 1) * size],
                        "scanout is untouched until flip"
                    );
                    assert_eq!(y as usize, ((front + 1) % screens) * height);
                    true
                });
                assert_eq!(pixels[surface.front * size], colour);
                for slot in 0..screens {
                    for y in 0..height {
                        assert!(
                            pixels
                                [slot * size + y * stride + width..slot * size + (y + 1) * stride]
                                .iter()
                                .all(|p| *p == sentinel)
                        );
                    }
                }
            }
            assert!(pixels[size * screens..].iter().all(|p| *p == sentinel));
            let mut changed = Scene::new();
            changed.fill(
                Rect {
                    x: 0,
                    y: 0,
                    w: width as u32,
                    h: height as u32,
                },
                0x00010203,
            );
            surface.present(&changed, |_| false);
            assert_eq!(pixels[surface.front * size], 0x00010203);
        }
    }
}
