//! The running radio's USB recording picker, on the flat-panel core.
use crate::{
    host::fb::Frame,
    panel2d::{EDGE, INK, KEY, fill, text, text_in},
    radio,
};
use bcm2710_net::iq;
use core::fmt::Write;
use input::{
    flat::Rect,
    fwpage::{Layout, ROWS, Tap, Taps, Target, scroll},
    share::PointerWord,
};

pub struct Page {
    layout: Layout,
    taps: Taps,
    first: usize,
    shown: u64,
    pub done: bool,
}
impl Page {
    pub fn new(display: (u32, u32), s: &PointerWord) -> Self {
        Self {
            layout: Layout::new(display),
            taps: Taps::new(s),
            first: 0,
            shown: u64::MAX,
            done: false,
        }
    }
    pub fn step(&mut self, f: &Frame, s: &PointerWord, now: u64, live: bool) {
        let mut indices = [0usize; iq::ITEMS];
        let mut n = 0;
        for i in 0..iq::count() {
            if iq::item(i).is_some_and(|it| it.covers(radio::NAME)) {
                indices[n] = i;
                n += 1;
            }
        }
        if self.first >= n {
            self.first = 0;
        }
        if live {
            let first = self.first;
            let result = self.taps.step(&self.layout, s, |target| match target {
                Target::Back | Target::Undo => true,
                Target::Up => first > 0,
                Target::Down => first + ROWS < n,
                Target::Row(r) => indices
                    .get(first + r)
                    .filter(|_| first + r < n)
                    .and_then(|&i| iq::item(i))
                    .is_some_and(|it| it.playable() && (radio::NAME != "ic705" || cfg!(feature = "ic705"))),
                _ => false,
            });
            if let Tap::Tapped(t) = result {
                match t {
                    Target::Back => {
                        self.done = true;
                        return;
                    }
                    Target::Undo => iq::request_stop(),
                    Target::Up => self.first = scroll(self.first, n, false),
                    Target::Down => self.first = scroll(self.first, n, true),
                    Target::Row(r) => {
                        if self.first + r < n {
                            let _ = iq::request_index(indices[self.first + r]);
                        }
                    }
                    _ => {}
                }
                self.shown = u64::MAX;
            }
        }
        let signature = (iq::revision() as u64) << 32 ^ (self.first as u64) << 16 ^ now / 500;
        if signature == self.shown {
            return;
        }
        self.shown = signature;
        let px = |c| crate::panel2d::pixel(f, c);
        let k = (f.height as u32 / 480).max(1);
        fill(f, 0, 0, f.width as u32, f.height as u32, px(0));
        text(f, b"USB I/Q", f.width as u32 / 3, 16 * k, k, px(INK));
        let button = |r: Rect, label: &[u8]| {
            fill(f, r.x, r.y, r.w, r.h, px(EDGE));
            fill(f, r.x + 2, r.y + 2, r.w - 4, r.h - 4, px(KEY));
            text(
                f,
                label,
                r.x + r.w / 2,
                r.y + r.h.saturating_sub(32 * k) / 2,
                k,
                px(INK),
            );
        };
        button(self.layout.back, b"Back");
        button(self.layout.up, b"Prev");
        button(self.layout.down, b"Next");
        button(self.layout.undo, b"Stop");
        let mut status = Line::new();
        let _ = iq::status(&mut status);
        compact(f, status.as_bytes(), self.layout.status[0], k, px(INK));
        let mut count = Line::new();
        let _ = write!(
            count,
            "{}: {n} recordings; {} omitted",
            radio::NAME,
            iq::DROPPED.load(core::sync::atomic::Ordering::Relaxed)
        );
        compact(f, count.as_bytes(), self.layout.status[1], k, px(0x90a0b0));
        for r in 0..ROWS {
            let rect = self.layout.rows[r];
            if self.first + r >= n {
                continue;
            }
            if let Some(it) = iq::item(indices[self.first + r]) {
                fill(f, rect.x, rect.y, rect.w, rect.h, px(KEY));
                let colour = px(if it.playable() { INK } else { 0xa08060 });
                // Two compact lines per row, legible on the 800x480 panel.
                let small = (k.max(1), 16 * k);
                compact(
                    f,
                    it.path().as_bytes(),
                    Rect { h: small.1, ..rect },
                    k,
                    colour,
                );
                let mut detail = Line::new();
                if !it.reason().is_empty() {
                    let _ = write!(detail, "{}", it.reason());
                } else if radio::NAME == "ic705" && !cfg!(feature = "ic705") {
                    let _ = write!(detail, "IC-705 RF/audio sink is not modelled yet");
                } else if let Some(m) = it.metadata {
                    let _ = write!(
                        detail,
                        "{} Hz, {} samples/s - tap to play",
                        m.centre, m.rate
                    );
                }
                compact(
                    f,
                    detail.as_bytes(),
                    Rect {
                        y: rect.y + 16 * k,
                        h: rect.h.saturating_sub(16 * k),
                        ..rect
                    },
                    k,
                    colour,
                );
            }
        }
        text_in(
            f,
            b"Tune the radio within the recording; playback loops. USB is read only.",
            self.layout.footer,
            k,
            px(0x90a0b0),
        );
    }
}
struct Line {
    b: [u8; 768],
    n: usize,
}
impl Line {
    fn new() -> Self {
        Self { b: [0; 768], n: 0 }
    }
    fn as_bytes(&self) -> &[u8] {
        &self.b[..self.n]
    }
}
impl Write for Line {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        let n = s.len().min(self.b.len() - self.n);
        self.b[self.n..self.n + n].copy_from_slice(&s.as_bytes()[..n]);
        self.n += n;
        Ok(())
    }
}

// 8x16 from the existing 16x32 Terminus glyphs; bounds are clipped, and
// directory paths/reasons wrap without requiring allocations on core 1.
fn compact(f: &Frame, b: &[u8], r: Rect, k: u32, c: u32) {
    let per = (r.w / (8 * k)).max(1) as usize;
    for (i, &ch) in b.iter().enumerate() {
        let x = r.x + (i % per) as u32 * 8 * k;
        let y = r.y + (i / per) as u32 * 16 * k;
        if y + 16 * k > r.y + r.h {
            break;
        }
        for gy in 0..16 * k {
            let bits = crate::terminus::row(ch, (gy / k * 2) as usize);
            for gx in 0..8 * k {
                if x + gx < r.x + r.w && bits & (0x8000 >> (gx / k * 2)) != 0 {
                    unsafe {
                        core::ptr::write_volatile(
                            (f.base + ((y + gy) as usize * f.stride + (x + gx) as usize) * 4)
                                as *mut u32,
                            c,
                        );
                    }
                }
            }
            hv_core::arch::dc_civac_range(
                (f.base + ((y + gy) as usize * f.stride + x as usize) * 4) as u64,
                (8 * k * 4) as u64,
            );
        }
    }
}
