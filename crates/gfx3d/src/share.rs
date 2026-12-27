//! What the hypervisor (core 0) and the renderer (core 1) share: where
//! the guest's LCD is, one way, and how the renderer is doing, the other.
//! Plain atomics in cacheable memory, which the two cores see coherently;
//! nothing here is ever waited on by core 0.

use crate::compose::{Format, Layer, Layers, MAX_LAYERS};
use core::sync::atomic::{AtomicU32, AtomicU64, Ordering::{Acquire, Relaxed, Release}, fence};

/// The guest's LCD: the VDC5 planes it is showing (compose::Layers),
/// in host memory. Core 0 republishes them after every write to VDC5 and
/// from its housekeeping tick; core 1 reads them each frame. A seqlock of
/// plain atomics: the writer makes the count odd while it writes, and a
/// reader that sees it odd, or changed by the time it has read, reads
/// again. Each layer packs into four words.
pub struct Lcd {
    seq: AtomicU32,
    words: [[AtomicU64; 4]; MAX_LAYERS],
}

#[allow(clippy::declare_interior_mutable_const)]
const NONE: [AtomicU64; 4] = [AtomicU64::new(0), AtomicU64::new(0), AtomicU64::new(0), AtomicU64::new(0)];
pub static LCD: Lcd = Lcd { seq: AtomicU32::new(0), words: [NONE; MAX_LAYERS] };

fn pack(l: &Option<Layer>) -> [u64; 4] {
    let Some(l) = l else { return [0, 0, 0, 0] };
    let f = match l.format {
        Format::Rgb565 => 1,
        Format::Argb8888 => 2,
        Format::Xrgb8888 => 3,
        Format::Clut8 => 4,
        Format::Argb4444 => 5,
        // A solid layer: its colour goes in the address's word.
        Format::Solid => 8,
    } | (l.blend as u64) << 4;
    let first = if l.format == Format::Solid { l.stride } else { l.pa as u32 };
    [
        (first as u64) | (if l.format == Format::Solid { 0 } else { l.stride as u64 & 0xffff }) << 32 | (l.w as u64 & 0xffff) << 48,
        (l.h as u64 & 0xffff) | (l.x as i16 as u16 as u64) << 16 | (l.y as i16 as u16 as u64) << 32 | f << 48,
        l.palette as u64 | (l.swap as u64) << 32 | l.alpha.map_or(0, |a| (a.value as u64) << 40 | 1 << 48 | (a.multiply as u64) << 49),
        l.alpha.map_or(0, |a| a.x as i16 as u16 as u64 | (a.y as i16 as u16 as u64) << 16 | (a.w as u64) << 32 | (a.h as u64) << 48),
    ]
}

fn unpack(w: [u64; 4]) -> Option<Layer> {
    let f = w[1] >> 48;
    let format = match f & 15 {
        8 => Format::Solid,
        1 => Format::Rgb565,
        2 => Format::Argb8888,
        3 => Format::Xrgb8888,
        4 => Format::Clut8,
        5 => Format::Argb4444,
        _ => return None,
    };
    let solid = format == Format::Solid;
    Some(Layer {
        pa: if solid { 0 } else { w[0] as u32 as usize },
        stride: if solid { w[0] as u32 } else { (w[0] >> 32) as u16 as u32 },
        w: (w[0] >> 48) as u16 as u32,
        h: w[1] as u16 as u32,
        format,
        blend: f & 16 != 0,
        x: (w[1] >> 16) as u16 as i16 as i32,
        y: (w[1] >> 32) as u16 as i16 as i32,
        palette: w[2] as u32 as usize, swap: (w[2] >> 32) as u8,
        alpha: (w[2] & (1 << 48) != 0).then(|| rza1::vdc5::Alpha {
            value: (w[2] >> 40) as u8, multiply: w[2] & (1 << 49) != 0,
            x: w[3] as u16 as i16 as i32, y: (w[3] >> 16) as u16 as i16 as i32,
            w: (w[3] >> 32) as u16 as u32, h: (w[3] >> 48) as u16 as u32,
        }),
    })
}

impl Lcd {
    /// Core 0 only.
    pub fn publish(&self, layers: &Layers) {
        let s = self.seq.load(Relaxed);
        self.seq.store(s.wrapping_add(1), Relaxed);
        fence(Release);
        for (w, l) in self.words.iter().zip(layers) {
            let [a, b, c, d] = pack(l);
            w[0].store(a, Relaxed);
            w[1].store(b, Relaxed);
            w[2].store(c, Relaxed);
            w[3].store(d, Relaxed);
        }
        self.seq.store(s.wrapping_add(2), Release);
    }

    pub fn get(&self) -> Layers {
        loop {
            let s = self.seq.load(Acquire);
            if s & 1 == 0 {
                let mut out: Layers = [None; MAX_LAYERS];
                for (o, w) in out.iter_mut().zip(&self.words) {
                    *o = unpack([w[0].load(Relaxed), w[1].load(Relaxed), w[2].load(Relaxed), w[3].load(Relaxed)]);
                }
                fence(Acquire);
                if self.seq.load(Relaxed) == s {
                    return out;
                }
            }
            core::hint::spin_loop();
        }
    }
}

/// The renderer's running totals, in system counter ticks.
pub struct Stats {
    /// 0 not started, 1 initialising, 2 running, 3 stopped on an error.
    pub state: AtomicU32,
    pub frames: AtomicU64,
    /// When the first frame was shown, and the last.
    pub first: AtomicU64,
    pub last: AtomicU64,
    /// Summed over all frames: LCD conversion, binning, rendering (start
    /// to finish), and waiting for the display to take a frame.
    pub convert: AtomicU64,
    pub bin: AtomicU64,
    pub render: AtomicU64,
    pub vsync_wait: AtomicU64,
    /// The longest frame, start to start.
    pub worst: AtomicU64,
    /// Frames with the guest's LCD on them (the rest had the test card).
    pub lcd_frames: AtomicU64,
    pub gpu_errors: AtomicU32,
    /// The render size, w << 16 | h.
    pub size: AtomicU32,
    /// Pointer input and moving parts, summed over all frames: sampling,
    /// picking and gestures, the nodes' matrices, relighting turned
    /// knobs, the cursor.
    pub input: AtomicU64,
    /// Vertices relit because a knob turned, and fpctl lines sent.
    pub relit: AtomicU64,
    /// Frames that binned (the rest reused the last frame's tile lists:
    /// nothing had moved), and tiles rendered, summed (damage.rs).
    pub bins: AtomicU64,
    pub tiles: AtomicU64,
    /// The first frame, which draws every tile: its bin and render.
    pub full_bin: AtomicU64,
    pub full_render: AtomicU64,
    pub lines: AtomicU64,
}

pub static STATS: Stats = Stats {
    state: AtomicU32::new(0),
    frames: AtomicU64::new(0),
    first: AtomicU64::new(0),
    last: AtomicU64::new(0),
    convert: AtomicU64::new(0),
    bin: AtomicU64::new(0),
    render: AtomicU64::new(0),
    vsync_wait: AtomicU64::new(0),
    worst: AtomicU64::new(0),
    lcd_frames: AtomicU64::new(0),
    gpu_errors: AtomicU32::new(0),
    size: AtomicU32::new(0),
    input: AtomicU64::new(0),
    relit: AtomicU64::new(0),
    lines: AtomicU64::new(0),
    bins: AtomicU64::new(0),
    tiles: AtomicU64::new(0),
    full_bin: AtomicU64::new(0),
    full_render: AtomicU64::new(0),
};

pub fn add(c: &AtomicU64, v: u64) {
    c.store(c.load(Relaxed) + v, Relaxed);
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn clut_alpha_and_swap_survive_cross_core_publication() {
        let l = Layer { pa: 0x800_0000, stride: 480, w: 480, h: 272,
            format: Format::Clut8, blend: true, x: -35, y: 12, swap: 7,
            palette: 0x904_0000, alpha: Some(rza1::vdc5::Alpha {
                value: 128, multiply: true, x: -1, y: 2, w: 400, h: 200,
            }) };
        let lcd = Lcd { seq: AtomicU32::new(0), words: [NONE; MAX_LAYERS] };
        let layers = [Some(l),None,None,None,None];
        lcd.publish(&layers);
        assert_eq!(lcd.get(), layers);
    }

    #[test]
    fn layers_survive_the_round_trip() {
        let a = Layer { pa: 0x0897_4fe0, stride: 960, w: 480, h: 272, format: Format::Rgb565, blend: true, x: 0, y: 0, swap: 6, alpha: None, palette: 0 };
        let b = Layer { pa: 0x0871_0000, stride: 1920, w: 200, h: 100, format: Format::Argb8888, blend: false, x: -3, y: 20, swap: 4, alpha: None, palette: 0 };
        // A plane's base colour under four pictures fills all five slots.
        let base = Layer { pa: 0, stride: 0x12_3456, w: 480, h: 272, format: Format::Solid, blend: false, x: 0, y: 0, swap: 6, alpha: None, palette: 0 };
        let l: Layers = [Some(base), None, None, Some(a), Some(b)];
        let lcd = Lcd { seq: AtomicU32::new(0), words: [NONE; MAX_LAYERS] };
        assert_eq!(lcd.get(), [None; MAX_LAYERS]);
        lcd.publish(&l);
        assert_eq!(lcd.get(), l);
        assert_eq!(lcd.seq.load(Relaxed), 2);
    }
}
