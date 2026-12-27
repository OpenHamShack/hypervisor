//! A linear 32-bit framebuffer and the radio's LCD copied flat into it:
//! the milestone-2 display, before (or without) the 3D renderer.
//!
//! Host-agnostic: the Zero 2 W gets its framebuffer from zboot's record
//! (bcm2710::fb), the Pi 400 asks the firmware for one itself
//! (bcm2711::fb), and from there the copy is the same. It moved here from
//! bcm2710::fb when the Pi 400 became the second host, unchanged, rather
//! than being copied into a second host crate to drift.
//!
//! The copy runs from the hypervisor's housekeeping tick, ten times a
//! second, never from a trap. Only rows that changed since the last copy
//! are converted (a shadow of the plane is kept for the comparison), so a
//! still screen costs one 255 KB compare, and every row written is
//! cleaned from the data cache: the GPU reads the framebuffer through its
//! uncached alias, and EL2's map makes this RAM write-back.
#![cfg_attr(not(test), no_std)]

#[derive(Clone, Copy, Debug)]
#[repr(C)]
pub struct Frame {
    pub base: usize,
    pub size: usize,
    pub width: usize,
    pub height: usize,
    /// In pixels (32 bits each).
    pub stride: usize,
    /// The firmware's pixel order is RGB with red in the low byte.
    pub red_low: bool,
}

/// One RGB565 pixel (little-endian in memory) as the framebuffer's 32-bit
/// word, opaque.
pub fn pixel(lo: u8, hi: u8, red_low: bool) -> u32 {
    let v = lo as u32 | (hi as u32) << 8;
    let r = (v >> 11 & 31) * 255 / 31;
    let g = (v >> 5 & 63) * 255 / 63;
    let b = (v & 31) * 255 / 31;
    let rgb = if red_low { r | g << 8 | b << 16 } else { b | g << 8 | r << 16 };
    0xff00_0000 | rgb
}

/// One source row, each pixel repeated `k` times across `dst`.
pub fn scale_row(src: &[u8], dst: &mut [u32], k: usize, red_low: bool) {
    for (i, p) in src.chunks_exact(2).enumerate() {
        let w = pixel(p[0], p[1], red_low);
        for d in &mut dst[i * k..(i + 1) * k] {
            *d = w;
        }
    }
}

/// Mirror a complete RGB888 screen, scaled by nearest pixel to the whole
/// framebuffer. The source callback also accepts tiled/composited images;
/// pitch padding is left alone. Unlike `Lcd`, this supports fractional
/// scales when the caller requests a stretched image.
///
/// # Safety
/// `frame` must describe an exclusively writable, valid 32-bit scanout
/// buffer of at least `stride * height * 4` bytes, with stride >= width.
pub unsafe fn mirror(frame: &Frame, w: usize, h: usize, source: impl Fn(usize, usize) -> u32) {
    if w == 0 || h == 0 || frame.width == 0 || frame.height == 0 { return; }
    for y in 0..frame.height {
        let sy = y * h / frame.height;
        let at = frame.base + y * frame.stride * 4;
        let row = unsafe { core::slice::from_raw_parts_mut(at as *mut u32, frame.width) };
        for (x, out) in row.iter_mut().enumerate() {
            let c = source(x * w / frame.width, sy) & 0x00ff_ffff;
            *out = 0xff00_0000 | if frame.red_low {
                (c & 0xff00) | (c >> 16) | (c & 0xff) << 16
            } else { c };
        }
        #[cfg(target_arch = "aarch64")]
        clean(at, frame.width * 4);
    }
}

/// Centre an unscaled LCD on an external monitor, with black borders.
/// The IC-7610's 800x600 DVI view contains 800x480 pixels at (0, 60).
/// A smaller framebuffer clips the source symmetrically.
///
/// # Safety
/// The same buffer requirements as [`mirror`] apply.
pub unsafe fn mirror_centered(frame: &Frame, w: usize, h: usize, source: impl Fn(usize, usize) -> u32) {
    let ox = (frame.width as isize - w as isize) / 2;
    let oy = (frame.height as isize - h as isize) / 2;
    unsafe { mirror(frame, frame.width, frame.height, |x, y| {
        let sx = x as isize - ox;
        let sy = y as isize - oy;
        if sx >= 0 && sy >= 0 && sx < w as isize && sy < h as isize {
            source(sx as usize, sy as usize)
        } else { 0 }
    }) };
}

/// The largest whole scale, up to `max`, at which `w` x `h` fits in the
/// frame (at least 1, cropped if even that does not fit).
pub fn fit(frame_w: usize, frame_h: usize, w: usize, h: usize, max: usize) -> usize {
    (frame_w / w.max(1)).min(frame_h / h.max(1)).clamp(1, max.max(1))
}

#[cfg_attr(not(target_arch = "aarch64"), allow(dead_code))] // read only by the aarch64 `present` path
pub struct Lcd {
    frame: Frame,
    w: usize,
    h: usize,
    k: usize,
    ox: usize,
    oy: usize,
    shadow: &'static mut [u8],
    /// Nothing drawn yet: the first `present` writes every row.
    fresh: bool,
    pub rows_drawn: u64,
    pub presents: u64,
}

impl Lcd {
    /// A `w` x `h` RGB565 image, centred and scaled by up to 2. `shadow`
    /// holds the last image drawn: at least `w * h * 2` bytes.
    pub fn new(frame: Frame, w: usize, h: usize, shadow: &'static mut [u8]) -> Lcd {
        let k = fit(frame.width, frame.height, w, h, 2);
        let ox = frame.width.saturating_sub(w * k) / 2;
        let oy = frame.height.saturating_sub(h * k) / 2;
        Lcd { frame, w, h, k, ox, oy, shadow, fresh: true, rows_drawn: 0, presents: 0 }
    }

    pub fn scale(&self) -> usize {
        self.k
    }

    pub fn frame(&self) -> &Frame {
        &self.frame
    }

    /// The whole framebuffer to black: zboot's splash is still in it.
    #[cfg(target_arch = "aarch64")]
    pub fn clear(&mut self) {
        let f = &self.frame;
        let px = unsafe { core::slice::from_raw_parts_mut(f.base as *mut u32, f.stride * f.height) };
        px.fill(0xff00_0000);
        clean(f.base, f.stride * f.height * 4);
    }

    /// Draw the plane at `plane` (`stride` bytes a line, RGB565) where it
    /// differs from what was drawn last.
    #[cfg(target_arch = "aarch64")]
    pub fn present(&mut self, plane: &[u8], stride: usize) {
        self.present_part(plane, stride, 0, 1);
    }

    /// The same for part `part` of `parts` horizontal bands only: a
    /// caller that must keep each stretch short (the Pi 400's housekeeping
    /// tick, so the guest's 250 us UI tick is not held off past its
    /// compare) presents one band a tick. The first call draws every row
    /// whatever band it names, as `present` does.
    #[cfg(target_arch = "aarch64")]
    pub fn present_part(&mut self, plane: &[u8], stride: usize, part: usize, parts: usize) {
        self.presents += 1;
        let f = self.frame;
        let row_bytes = self.w * 2;
        // Whole source pixels only, should the frame crop the image.
        let out_w = (self.w * self.k).min(f.width - self.ox) / self.k * self.k;
        let parts = parts.max(1);
        let rows = if self.fresh { 0..self.h } else { part * self.h / parts..(part + 1) * self.h / parts };
        for y in rows {
            let Some(src) = plane.get(y * stride..y * stride + row_bytes) else { break };
            let old = &mut self.shadow[y * row_bytes..(y + 1) * row_bytes];
            if !self.fresh && same(old, src) {
                continue;
            }
            old.copy_from_slice(src);
            self.rows_drawn += 1;
            for r in 0..self.k {
                let line = self.oy + y * self.k + r;
                if line >= f.height {
                    break;
                }
                let at = f.base + (line * f.stride + self.ox) * 4;
                let dst = unsafe { core::slice::from_raw_parts_mut(at as *mut u32, out_w) };
                if r == 0 {
                    scale_row(&src[..out_w / self.k * 2], dst, self.k, f.red_low);
                } else {
                    let first = f.base + (self.oy + y * self.k) * f.stride * 4 + self.ox * 4;
                    unsafe { core::ptr::copy_nonoverlapping(first as *const u32, dst.as_mut_ptr(), out_w) };
                }
                clean(at, out_w * 4);
            }
        }
        self.fresh = false;
    }
}

/// Whether two rows hold the same bytes, compared eight at a time. `==` on
/// slices is a memcmp, and in this no_std build that is compiler_builtins'
/// loop a byte at a time: the whole 255 KB plane, compared ten times a
/// second, took 1.6 ms a time at EL2 (the IC-9700's report, 250 copies,
/// every one over a millisecond, the longest 8 ms). A stretch that long
/// holds the guest off its 250 us UI tick and its shorter timeouts.
pub fn same(a: &[u8], b: &[u8]) -> bool {
    if a.len() != b.len() {
        return false;
    }
    let (wa, wb) = (a.chunks_exact(8), b.chunks_exact(8));
    let (ra, rb) = (wa.remainder(), wb.remainder());
    let word = |c: &[u8]| u64::from_ne_bytes(c.try_into().unwrap_or([0; 8]));
    wa.zip(wb).all(|(x, y)| word(x) == word(y)) && ra == rb
}

/// Clean (and invalidate) a range to the point of coherency, for the GPU.
#[cfg(target_arch = "aarch64")]
fn clean(start: usize, len: usize) {
    let mut a = start & !63;
    while a < start + len {
        unsafe { core::arch::asm!("dc civac, {}", in(reg) a) };
        a += 64;
    }
    unsafe { core::arch::asm!("dsb sy") };
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rgb565_white_red_and_blue_land_in_the_right_bytes() {
        assert_eq!(pixel(0xff, 0xff, false), 0xffff_ffff);
        // Pure red, 0xf800.
        assert_eq!(pixel(0x00, 0xf8, false), 0xffff_0000);
        assert_eq!(pixel(0x00, 0xf8, true), 0xff00_00ff);
        // Pure blue, 0x001f.
        assert_eq!(pixel(0x1f, 0x00, false), 0xff00_00ff);
    }

    #[test]
    fn rows_compare_equal_only_when_every_byte_is() {
        let a: Vec<u8> = (0..963u32).map(|i| (i * 7 % 256) as u8).collect();
        assert!(same(&a, &a.clone()));
        // A difference in any byte, the tail past the last whole word
        // included, is seen.
        for at in [0, 7, 8, 500, 959, 960, 962] {
            let mut b = a.clone();
            b[at] ^= 0x40;
            assert!(!same(&a, &b), "byte {at}");
        }
        assert!(!same(&a, &a[..962]));
        assert!(same(&[], &[]));
    }

    #[test]
    fn rows_scale_by_repeating_pixels() {
        let src = [0x00, 0xf8, 0x1f, 0x00];
        let mut dst = [0u32; 4];
        scale_row(&src, &mut dst, 2, false);
        assert_eq!(dst, [0xffff_0000, 0xffff_0000, 0xff00_00ff, 0xff00_00ff]);
    }

    #[test]
    fn stretched_mirror_scales_all_rows_without_touching_padding() {
        let sentinel = 0x1234_5678;
        let mut pixels = vec![sentinel; 816 * 600 + 16];
        let f = Frame { base: pixels.as_mut_ptr() as usize, size: 816 * 600 * 4,
            width: 800, height: 600, stride: 816, red_low: false };
        // Original synthetic pixels encode both coordinates, including
        // every edge, so a crop, wrong stride or old integer scale fails.
        let source = |x: usize, y: usize| ((y as u32) << 12) | x as u32;
        unsafe { mirror(&f, 800, 480, source) };
        for y in 0..600 {
            for x in 0..800 {
                assert_eq!(pixels[y * 816 + x], 0xff00_0000 | source(x, y * 480 / 600));
            }
            assert!(pixels[y * 816 + 800..(y + 1) * 816].iter().all(|&p| p == sentinel));
        }
        assert!(pixels[816 * 600..].iter().all(|&p| p == sentinel));
        // A subsequent UI update must replace pixels throughout the image.
        unsafe { mirror(&f, 800, 480, |_, _| 0x00ff_0000) };
        assert_eq!(pixels[0], 0xffff_0000);
        assert_eq!(pixels[599 * 816 + 799], 0xffff_0000);
    }

    #[test]
    fn centered_7610_dvi_preserves_every_pixel_borders_pitch_and_channel_order() {
        let sentinel = 0x1234_5678;
        for red_low in [false, true] {
            let mut pixels = vec![sentinel; 816 * 600 + 16];
            let f = Frame { base: pixels.as_mut_ptr() as usize, size: 816 * 600 * 4,
                width: 800, height: 600, stride: 816, red_low };
            let source = |x: usize, y: usize| {
                assert!(x < 800 && y < 480);
                ((y as u32) << 12) | x as u32
            };
            unsafe { mirror_centered(&f, 800, 480, source) };
            for y in 0..600 {
                for x in 0..800 {
                    let c = if (60..540).contains(&y) { source(x, y - 60) } else { 0 };
                    let c = if red_low { (c & 0xff00) | (c >> 16) | (c & 0xff) << 16 } else { c };
                    assert_eq!(pixels[y * 816 + x], 0xff00_0000 | c);
                }
                assert!(pixels[y * 816 + 800..(y + 1) * 816].iter().all(|&p| p == sentinel));
            }
            assert!(pixels[816 * 600..].iter().all(|&p| p == sentinel));
            unsafe { mirror_centered(&f, 800, 480, |_, _| 0x00ff_0000) };
            assert_eq!(pixels[60 * 816], if red_low { 0xff00_00ff } else { 0xffff_0000 });
            assert_eq!(pixels[539 * 816 + 799], pixels[60 * 816]);
            assert_eq!(pixels[540 * 816], 0xff00_0000);
        }
    }

    #[test]
    fn external_monitor_converts_both_pixel_orders_and_fractional_horizontal_scale() {
        for red_low in [false, true] {
            let mut pixels = [0u32; 8];
            let f = Frame { base: pixels.as_mut_ptr() as usize, size: 32,
                width: 4, height: 2, stride: 4, red_low };
            let colors = [0x00ff_0000, 0x0000_ff00, 0x0000_00ff];
            unsafe { mirror(&f, 3, 1, |x, _| colors[x]) };
            let (r, b) = if red_low { (0xff00_00ff, 0xffff_0000) } else { (0xffff_0000, 0xff00_00ff) };
            assert_eq!(pixels, [r, r, 0xff00_ff00, b, r, r, 0xff00_ff00, b]);
        }
    }

    #[test]
    fn the_lcd_doubles_on_720p_and_1080p_but_not_on_vga() {
        assert_eq!(fit(1280, 720, 480, 272, 2), 2);
        assert_eq!(fit(1920, 1080, 480, 272, 2), 2);
        assert_eq!(fit(640, 480, 480, 272, 2), 1);
        assert_eq!(fit(320, 240, 480, 272, 2), 1, "cropped, not shrunk");
    }
}
