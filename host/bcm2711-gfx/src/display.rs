//! The Pi 400's display, as the renderer uses it: the firmware's frame
//! buffer (asked for at boot, render.rs `frame_buffer`), up to three
//! screens high,
//! each a frame buffer V3D renders into, the one shown chosen with the
//! firmware's SET_VIRTUAL_OFFSET.
//!
//! **Why the firmware's buffer, not our own planes.** On the Zero the
//! renderer writes the HVS's display list itself (bcm2710-gfx hvs.rs),
//! from what the sibling kernel learnt of it by experiment. The BCM2711's HVS is
//! a later design whose list format nobody here has learnt, and the only
//! description of it is Linux's GPL driver. the sibling kernel presents on the Pi
//! 400 with the firmware's buffer and its virtual offset (kernel/src/
//! gfx/fb.rs), so we do the same: one mailbox call a frame.
//!
//! **Pacing.** The offset takes effect at the next frame, and a buffer
//! is free again once the display has moved off it. The Zero reads that
//! from the HVS's own registers. Here the renderer looks, once at start,
//! for a frame counter among the HVS's first registers - a 6-bit field
//! that steps once a refresh, as the Zero's does (bits 12-17 of its
//! DISPSTAT) - by reading them three times, 50 ms apart; read only, and
//! printed, so the board says which it found. Without one it falls back
//! to the firmware's WAIT_FOR_VSYNC, which holds the mailbox for up to a
//! frame: core 0 rarely needs the mailbox, but it would wait for it then.
//!
//! **Caches.** The buffer is in ordinary cacheable RAM at EL2, and V3D
//! writes it behind the ARM's caches. The ARM touches it only to draw the
//! cursor, and cleans and invalidates what it drew straight after
//! (`written`), so no dirty line of ours can land on V3D's pixels later.

use crate::frame::Target;
use gfx3d::damage::Rect;
use gfx3d::time;

const SET_VIRTUAL_OFFSET: u32 = 0x0004_8009;
const WAIT_FOR_VSYNC: u32 = 0x0004_800e;
/// Where the HVS's registers are (legacy 0x7E40_0000), and how many of
/// its first words the frame counter is looked for in.
const HVS: usize = bcm2711::PERIPH + 0x40_0000;
const HVS_WORDS: usize = 64;
/// Where display lists live in the HVS's block (the Zero's at +0x2000;
/// this one's own place not known, so a range both could be in), and how
/// many words found holding the screen's address are kept.
const LIST_MEMORY: core::ops::Range<usize> = 0x2000..0x8000;
const MAX_POINTERS: usize = 8;

/// A frame counter: a 6-bit field of an HVS register.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Counter {
    pub word: usize,
    pub shift: u32,
}

impl Counter {
    fn read(&self) -> u32 {
        (unsafe { ((HVS + self.word * 4) as *const u32).read_volatile() } >> self.shift) & 63
    }
}

/// The frame counter in `samples` (the same words read three times,
/// `frames` refreshes apart, roughly): a 6-bit field that stepped by
/// about that many both times. The Zero's place for it (bits 12-17 of
/// the words at 0x58, 0x48 and 0x68) is tried first; then any field,
/// except one that is the top of a longer count - the bits just below it
/// moving too - since a free-running count of lines or pixels steps
/// steadily as well. Host-testable.
pub fn find_counter(samples: &[[u32; HVS_WORDS]; 3], frames: u32) -> Option<Counter> {
    let step = |word: usize, shift: u32, k: usize| {
        let f = |s: &[u32; HVS_WORDS]| (s[word] >> shift) & 63;
        f(&samples[k + 1]).wrapping_sub(f(&samples[k])) & 63
    };
    let near = |d: u32, want: u32| d + 1 >= want && d <= want + 1;
    let counts = |word: usize, shift: u32| (0..2).all(|k| near(step(word, shift, k), frames));
    // The bits just below the field moving too: it is the top of a
    // longer count.
    let longer = |word: usize, shift: u32| {
        let below = |s: &[u32; HVS_WORDS]| s[word] & ((1u32 << shift) - 1) & !((1u32 << shift.saturating_sub(4)) - 1);
        shift > 0 && (below(&samples[0]) != below(&samples[1]) || below(&samples[1]) != below(&samples[2]))
    };
    for word in [0x58 / 4, 0x48 / 4, 0x68 / 4] {
        if counts(word, 12) {
            return Some(Counter { word, shift: 12 });
        }
    }
    for word in 0..HVS_WORDS {
        for shift in 0..=26 {
            if counts(word, shift) && !longer(word, shift) {
                return Some(Counter { word, shift });
            }
        }
    }
    None
}

pub struct Display {
    fb: bcm2711::fb::Frame,
    /// The screen the display shows, and the one asked for and not yet
    /// shown, with the counter's value when it was asked for.
    on_screen: usize,
    pending: Option<(usize, u32)>,
    counter: Option<Counter>,
    /// The display list words that hold the shown screen's address, and
    /// the bits above the address they carry (the bus alias): flips write
    /// these directly (`find_pointer`). None: flips go through the
    /// mailbox.
    pointer: Option<([usize; MAX_POINTERS], usize, u32)>,
    /// Screens in the buffer: three asked for, two when the firmware
    /// caps the virtual height (it did at 2560 lines on the bench). Two
    /// is double buffering: each frame waits for the flip before the
    /// next starts, which the loop does anyway.
    screens: usize,
}

impl Display {
    pub fn new(fb: bcm2711::fb::Frame, screens: usize) -> Self {
        Display { fb, on_screen: 0, pending: None, counter: None, pointer: None, screens: screens.min(3) }
    }

    pub fn screens(&self) -> usize {
        self.screens
    }

    /// Find the frame counter (module doc), and show screen 0.
    pub fn open(&mut self) {
        let read = || {
            let mut w = [0u32; HVS_WORDS];
            for (i, v) in w.iter_mut().enumerate() {
                *v = unsafe { ((HVS + i * 4) as *const u32).read_volatile() };
            }
            w
        };
        let mut s = [[0u32; HVS_WORDS]; 3];
        for (i, x) in s.iter_mut().enumerate() {
            if i > 0 {
                time::delay_us(50_000);
            }
            *x = read();
        }
        self.counter = find_counter(&s, 3);
        let changed = (0..HVS_WORDS).filter(|&i| s[0][i] != s[1][i] || s[1][i] != s[2][i]).count();
        match self.counter {
            Some(c) => gfx3d::renderer::say(format_args!("render: display: HVS frame counter in word {:#x} bits {}..{} ({} of {} words moving)", c.word * 4, c.shift, c.shift + 5, changed, HVS_WORDS)),
            None => gfx3d::renderer::say(format_args!("render: display: no HVS frame counter found ({changed} words moving); pacing by WAIT_FOR_VSYNC")),
        }
        let t0 = time::now();
        let r = bcm2711::mbox::call(SET_VIRTUAL_OFFSET, [0, 0, 0]);
        gfx3d::renderer::say(format_args!("render: display: SET_VIRTUAL_OFFSET 0 took {} us of mailbox ({:?})", time::us(time::now() - t0, time::freq()), r));
        self.on_screen = 0;
        time::delay_us(50_000);
        self.pointer = self.find_pointer();
    }

    pub fn size(&self) -> (u32, u32) {
        (self.fb.width as u32, self.fb.height as u32)
    }
    pub fn base(&self) -> usize {
        self.fb.base
    }
    pub fn stride(&self) -> usize {
        self.fb.stride
    }
    pub fn red_low(&self) -> bool {
        self.fb.red_low
    }

    fn screen(&self, slot: usize) -> usize {
        self.fb.base + slot * self.fb.height * self.fb.stride * 4
    }

    /// Screen `slot` as V3D's store target.
    pub fn target(&self, slot: usize) -> Target {
        Target { width: self.fb.width as u16, height: self.fb.height as u16, stride_bytes: self.fb.stride as u32 * 4, address: bcm2711::memmap::bus(self.screen(slot)) }
    }

    /// Screen `slot`'s pixels, and its pitch in pixels.
    pub fn pixels(&self, slot: usize) -> (&'static mut [u32], usize) {
        (unsafe { core::slice::from_raw_parts_mut(self.screen(slot) as *mut u32, self.fb.stride * self.fb.height) }, self.fb.stride)
    }

    /// The ARM drew `r` of screen `slot`: out to memory, and out of our
    /// caches (module doc).
    pub fn written(&self, slot: usize, r: Rect) {
        let (w, h) = (self.fb.width as i32, self.fb.height as i32);
        let (x0, x1) = (r.x0.max(0), r.x1.min(w - 1));
        if x0 > x1 {
            return;
        }
        for y in r.y0.max(0)..=r.y1.min(h - 1) {
            let row = self.screen(slot) + y as usize * self.fb.stride * 4;
            let (a, b) = (row + x0 as usize * 4, row + x1 as usize * 4 + 4);
            let mut p = a & !63;
            while p < b {
                unsafe { core::arch::asm!("dc civac, {}", in(reg) p) };
                p += 64;
            }
        }
        unsafe { core::arch::asm!("dsb sy") };
    }

    /// A screen neither shown nor asked for.
    pub fn free(&self) -> Option<usize> {
        (0..self.screens).find(|&s| s != self.on_screen && self.pending.map(|p| p.0) != Some(s))
    }

    /// The words of the HVS's display list memory holding screen 0's
    /// address, with the bits above it, once the firmware shows screen 0.
    ///
    /// Why: on the board a SET_VIRTUAL_OFFSET to any screen but the one
    /// shown held the mailbox for half a second (run 20261122-205031:
    /// every flip 503 ms, 1.9 fps) though the picture did move. The
    /// HVS reads a plane's address from its list entry at each frame's
    /// start (the Zero's display list works so, bcm2710-gfx hvs.rs), so
    /// writing the new screen's address there is the same flip, at the
    /// next frame, without the firmware. The firmware's list is found by
    /// its contents rather than its format, which nobody here has learnt
    /// for this HVS: every word equal to the screen's address, with or
    /// without the 0xC000_0000 alias, read only; all are rewritten, a
    /// stale list's harmlessly.
    fn find_pointer(&self) -> Option<([usize; MAX_POINTERS], usize, u32)> {
        let base = self.screen(0) as u32 & 0x3fff_ffff;
        let mut hits = [0usize; MAX_POINTERS];
        let mut n = 0;
        let mut alias = 0;
        for at in (LIST_MEMORY.start..LIST_MEMORY.end).step_by(4) {
            let w = unsafe { ((HVS + at) as *const u32).read_volatile() };
            if w & 0x3fff_ffff == base && w != 0 && n < MAX_POINTERS {
                hits[n] = at;
                alias = w & 0xc000_0000;
                n += 1;
            }
        }
        let say = |n: usize| gfx3d::renderer::say(format_args!("render: display: {n} display list word(s) hold the screen's address {base:#x} (alias {alias:#x}): {:x?}", &hits[..n]));
        say(n);
        (n > 0).then_some((hits, n, alias))
    }

    /// Show screen `slot` from the next refresh.
    pub fn show(&mut self, slot: usize) {
        unsafe { core::arch::asm!("dsb sy") };
        match self.pointer {
            Some((hits, n, alias)) => {
                let a = (self.screen(slot) as u32 & 0x3fff_ffff) | alias;
                for &at in &hits[..n] {
                    unsafe { ((HVS + at) as *mut u32).write_volatile(a) };
                }
            }
            None => {
                let _ = bcm2711::mbox::call(SET_VIRTUAL_OFFSET, [0, (slot * self.fb.height) as u32, 0]);
            }
        }
        let mark = self.counter.map_or(0, |c| c.read());
        self.pending = Some((slot, mark));
    }

    /// Whether the display has taken screen `slot`.
    pub fn showing(&mut self, slot: usize) -> bool {
        let Some((p, mark)) = self.pending else { return self.on_screen == slot };
        let taken = match self.counter {
            Some(c) => c.read() != mark,
            None => {
                let _ = bcm2711::mbox::call(WAIT_FOR_VSYNC, [0, 0, 0]);
                true
            }
        };
        if taken {
            self.on_screen = p;
            self.pending = None;
        }
        taken && p == slot
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_counter_is_the_field_that_steps_once_a_refresh() {
        let mut s = [[0u32; HVS_WORDS]; 3];
        // A free-running word (a line count) in word 2, the counter in
        // word 0x58 / 4 at bit 12, as the Zero's DISPSTAT has it.
        for (k, x) in s.iter_mut().enumerate() {
            x[2] = 0x1234 + 977 * k as u32;
            x[0x16] = 0x8000_0000 | ((61 + 3 * k as u32) & 63) << 12 | 0x5;
        }
        assert_eq!(find_counter(&s, 3), Some(Counter { word: 0x16, shift: 12 }));
        // Elsewhere, still found; the line count is not taken for it.
        for (k, x) in s.iter_mut().enumerate() {
            x[0x16] = 0;
            x[0x30] = ((5 + 3 * k as u32) & 63) << 20;
        }
        assert_eq!(find_counter(&s, 3), Some(Counter { word: 0x30, shift: 20 }));
        // Nothing moving: none.
        assert_eq!(find_counter(&[[7; HVS_WORDS]; 3], 3), None);
    }
}
