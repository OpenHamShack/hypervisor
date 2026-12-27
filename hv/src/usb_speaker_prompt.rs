//! Display only. Grants come from genet3's physical touch-buffer poll,
//! never from the pointer used by the picker, desktop, fpctl or gestures.
use crate::{host::fb::Frame, panel2d, terminus};
use bcm2710_net::usb_speakers as speakers;
use core::fmt::Write;

pub struct Overlay {
    token: Option<u32>,
}
#[derive(PartialEq, Eq)]
pub enum State {
    Absent,
    Open,
    Closed,
}
impl Overlay {
    pub const fn new() -> Self {
        Self { token: None }
    }
    pub fn step(&mut self, f: &Frame) -> State {
        let Some(v) = speakers::view().filter(|v| v.prompt) else {
            return if self.token.take().is_some() {
                panel2d::fill(
                    f,
                    0,
                    0,
                    f.width as u32,
                    f.height as u32,
                    panel2d::pixel(f, 0),
                );
                State::Closed
            } else {
                State::Absent
            };
        };
        panel2d::set_light(true);
        if self.token != Some(v.token) {
            self.token = Some(v.token);
            draw(f, &v);
        }
        // An unlit display must never authorize a blind tap.
        if bcm2710_net::settings::BRIGHTNESS.load(core::sync::atomic::Ordering::Relaxed) > 0 {
            speakers::presented(v.token, (f.width as u32, f.height as u32));
        }
        State::Open
    }
}
fn draw(f: &Frame, v: &speakers::View) {
    let (w, h) = (f.width as u32, f.height as u32);
    panel2d::fill(f, 0, 0, w, h, panel2d::pixel(f, 0x000a1018));
    let line = |y, s: &[u8]| small(f, s, 20, y * h / 480, w.saturating_sub(40));
    line(12, b"USB audio output: confirm on this Pi's screen");
    line(48, b"Device:");
    line(70, v.name.as_str().as_bytes());
    let mut id = Line::new();
    let _ = write!(id, "VID:PID {:04x}:{:04x}", v.vendor, v.product);
    line(118, id.bytes());
    line(150, b"Serial:");
    line(
        172,
        if v.serial.as_str().is_empty() {
            b"(none)"
        } else {
            v.serial.as_str().as_bytes()
        },
    );
    let mut port = Line::new();
    let _ = write!(
        port,
        "Port path: root {} / route {:05x} (hub ports, right to left)",
        v.root, v.route
    );
    line(220, port.bytes());
    line(268, b"Is this a speaker or headphones, not a radio?");
    line(292, b"Audio will be played into it.");
    line(
        326,
        b"Only a physical tap here can allow playback. Not now keeps output refused.",
    );
    let (allow, later) = speakers::buttons((w, h));
    for (r, label) in [
        (allow, b"Speaker: allow".as_slice()),
        (later, b"Not now".as_slice()),
    ] {
        panel2d::fill(f, r.x, r.y, r.w, r.h, panel2d::pixel(f, 0x00232f40));
        panel2d::text_in(
            f,
            label,
            input::flat::Rect {
                x: r.x + 8,
                y: r.y + (r.h - 32) / 2,
                w: r.w - 16,
                h: 32,
            },
            1,
            panel2d::pixel(f, 0x00e0e8f0),
        );
    }
    line(448,b"Radio continues running. Forget confirmations in Settings > Audio > USB speakers: forget.");
}
// Half-size rendering of the existing OFL Terminus face keeps full USB
// names and serials visible, including unbroken 126-character strings.
fn small(f: &Frame, bytes: &[u8], x: u32, y: u32, width: u32) {
    let columns = (width / 8).max(1) as usize;
    let colour = panel2d::pixel(f, 0x00e0e8f0);
    for (line, chunk) in bytes.chunks(columns).enumerate() {
        for row in 0..16 {
            let yy = y as usize + line * 18 + row;
            if yy >= f.height {
                break;
            }
            for (i, c) in chunk.iter().enumerate() {
                let bits = terminus::row(*c, row * 2);
                for col in 0..8 {
                    let xx = x as usize + i * 8 + col;
                    if xx < f.width && bits & (0x8000 >> (col * 2)) != 0 {
                        unsafe {
                            core::ptr::write_volatile(
                                (f.base + (yy * f.stride + xx) * 4) as *mut u32,
                                colour,
                            );
                        }
                    }
                }
            }
            hv_core::arch::dc_civac_range((f.base + yy * f.stride * 4) as u64, f.stride as u64 * 4);
        }
    }
}
struct Line {
    b: [u8; 128],
    n: usize,
}
impl Line {
    fn new() -> Self {
        Self { b: [0; 128], n: 0 }
    }
    fn bytes(&self) -> &[u8] {
        &self.b[..self.n]
    }
}
impl Write for Line {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        if self.n + s.len() > self.b.len() {
            return Err(core::fmt::Error);
        }
        self.b[self.n..self.n + s.len()].copy_from_slice(s.as_bytes());
        self.n += s.len();
        Ok(())
    }
}
