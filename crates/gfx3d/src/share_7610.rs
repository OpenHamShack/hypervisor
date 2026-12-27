//! What the hypervisor (core 0) and the renderer (core 1) share: where
//! the guest's LCD is, one way, and how the renderer is doing, the other.
//! Plain atomics in cacheable memory, which the two cores see coherently;
//! nothing here is ever waited on by core 0.

use crate::compose::{ChromaKey, Format, Layer, Layers, MAX_LAYERS};
use core::sync::atomic::{AtomicU32, AtomicU64, Ordering::{Acquire, Relaxed, Release}, fence};

/// The guest's LCD: the VDC5 planes it is showing (compose::Layers),
/// in host memory. Core 0 republishes them after every write to VDC5 and
/// from its housekeeping tick; core 1 reads them each frame. A seqlock of
/// plain atomics: the writer makes the count odd while it writes, and a
/// reader that sees it odd, or changed by the time it has read, reads
/// again. Each layer packs into four words, including key and palette.
pub struct Lcd {
    seq: AtomicU32,
    words: [[AtomicU64; 4]; MAX_LAYERS],
}

#[allow(clippy::declare_interior_mutable_const)]
const NONE: [AtomicU64; 4] = [const { AtomicU64::new(0) }; 4];
pub static LCD: Lcd = Lcd { seq: AtomicU32::new(0), words: [NONE; MAX_LAYERS] };

fn pack(l: &Option<Layer>) -> [u64; 4] {
    let Some(l) = l else { return [0, 0, 0, 0] };
    let f = match l.format {
        Format::Rgb565 => 1,
        Format::Argb8888 => 2,
        Format::Xrgb8888 => 3,
        Format::Clut8 => 4,
    } | (l.blend as u64) << 3 | (l.chroma_key.is_some() as u64) << 4;
    [
        (l.pa as u32 as u64) | (l.stride as u64 & 0xffff) << 32 | (l.w as u64 & 0xffff) << 48,
        (l.h as u64 & 0xffff) | (l.x as i16 as u16 as u64) << 16 | (l.y as i16 as u16 as u64) << 32 | f << 48,
        l.chroma_key.map_or(0, |k| k.rgb as u64 | (k.replacement as u64) << 32),
        l.palette as u64,
    ]
}

fn unpack(w: [u64; 4]) -> Option<Layer> {
    let f = w[1] >> 48;
    let format = match f & 7 {
        1 => Format::Rgb565,
        2 => Format::Argb8888,
        3 => Format::Xrgb8888,
        4 => Format::Clut8,
        _ => return None,
    };
    Some(Layer {
        pa: w[0] as u32 as usize,
        stride: (w[0] >> 32) as u16 as u32,
        w: (w[0] >> 48) as u16 as u32,
        h: w[1] as u16 as u32,
        format,
        blend: f & 8 != 0,
        x: (w[1] >> 16) as u16 as i16 as i32,
        y: (w[1] >> 32) as u16 as i16 as i32,
        chroma_key: (f & 16 != 0).then_some(ChromaKey { rgb: w[2] as u32, replacement: (w[2] >> 32) as u32 }),
        palette: w[3] as usize,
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
    fn layers_survive_the_round_trip() {
        let a = Layer { pa: 0x0897_4fe0, stride: 960, w: 480, h: 272, format: Format::Rgb565, blend: true, x: 0, y: 0, chroma_key: None, palette: 0 };
        let b = Layer { pa: 0x0871_0000, stride: 1920, w: 200, h: 100, format: Format::Argb8888, blend: false, x: -3, y: 20,
            chroma_key: Some(ChromaKey { rgb: 0xff00ff, replacement: 0x12345678 }), palette: 0x12345000 };
        let l: Layers = [None, None, Some(a), Some(b)];
        let lcd = Lcd { seq: AtomicU32::new(0), words: [NONE; MAX_LAYERS] };
        assert_eq!(lcd.get(), [None; MAX_LAYERS]);
        lcd.publish(&l);
        assert_eq!(lcd.get(), l);
        assert_eq!(lcd.seq.load(Relaxed), 2);
    }

    #[test]
    fn captured_7610_stack_shows_trace_and_scrolling_waterfall_in_panel_readback() {
        use crate::{compose, texel::{Lt, Utiles}};
        use hv_core::mmio::{Ctx, Device};
        use rza1::vdc5::{Clut, PLANES, Vdc5};

        // Layout captured at 7 s of the paired 20 m replay. Pixels and
        // palettes below are entirely synthetic: no OEM art or firmware.
        // GR0/1: indexed meters at y=25. GR2: UI AND scope/waterfall.
        // GR3: indexed overlay, transparent over the scope. Timing origin
        // is the full UI (46,23), not the first/lowest plane (46,48).
        const W: usize = 800;
        const H: usize = 480;
        const RAM: u32 = 0x2000_0000;
        const PA: usize = 0x0c00_0000;
        let mut addresses = [0x204f_9ae0, 0x204b_48a0, 0x2072_f000, 0x2041_cfa0];
        let mut v = Vdc5::new(75, 60);
        let mut clut = Clut::default();
        for n in 0..4 {
            let indexed = n != 2;
            let height = if n < 2 { 118 } else { H as u32 };
            for (reg, val) in [
                (0x04, 1), (0x0c, addresses[n]),
                (0x10, (if indexed { 800 } else { 1600 }) << 16),
                (0x18, (height - 1) << 16),
                (0x1c, (if indexed { 5 << 28 | 7 << 10 } else { 6 << 10 }) | 799 << 16),
                (0x20, if n == 0 { 2 } else if n == 1 { 0x1000_0003 } else { 3 }),
                (0x24, (if n < 2 { 48 } else { 23 }) << 16 | height),
                (0x28, 46 << 16 | 800),
                (0x38, if n == 2 { 0x00ff_0001 } else { 0x00ff_0000 }),
                (0x3c, if n == 2 { 0x0000_ffff } else { 0 }),
                (0x40, 0),
                (0x50, if indexed { 1 << 16 } else { 0 }),
            ] {
                v.write(&Ctx::default(), PLANES[n] + reg, 4, val);
            }
            // CPU initially writes bank 1. Bank 0 stays empty, so selecting
            // the wrong bank loses the visible indexed meter sample.
            clut.write(&Ctx::default(), n as u32 * 0x400 + 4, 4, 0xff00_00ff);
        }
        let mut memory = [vec![1u8; W * 118], vec![0; W * 118],
            vec![0; W * H * 2], vec![0; W * H]];
        let t = Lt { w: W as u32, h: H as u32 };
        let mut texture = vec![0; t.bytes() / 4];
        let mut readback = vec![0; W * H];
        let lcd = Lcd { seq: AtomicU32::new(0), words: [NONE; MAX_LAYERS] };
        let mut previous = Vec::new();
        for (frame, rows) in [5, 10, 15].into_iter().enumerate() {
            if frame == 2 {
                // Follow a firmware triple-buffer flip through publish/get.
                addresses[2] = 0x205b_8000;
                v.write(&Ctx::default(), PLANES[2] + 0x0c, 4, addresses[2]);
            }
            memory[2].fill(0);
            let mut pixel = |x: usize, y: usize, c: u16| {
                memory[2][(y * W + x) * 2..(y * W + x) * 2 + 2].copy_from_slice(&c.to_le_bytes());
            };
            pixel(10, 30, 0xf81f); // magenta UI hole exposes indexed meter
            pixel(441, 310, 0xffff); // scope cursor/grid remains visible
            for x in 96..785 {
                pixel(x, 360 - (x % 17), 0x07e0); // green noise floor/peaks
                for y in 365..365 + rows {
                    pixel(x, y, 1 + ((x + y + frame) % 15) as u16); // blue speckled history
                }
            }
            let layers = compose::from_vdc5_mapped(&v.scanout(), (W as u32, H as u32),
                |a, n| {
                    let off = a.checked_sub(RAM)? as usize;
                    (off + n <= 10 << 20).then_some(PA + off)
                },
                // Deliberately a >32-bit palette token, as in a host process.
                |plane| (1usize << 40) | plane as usize);
            assert!(layers.iter().all(Option::is_some));
            assert_eq!((layers[0].unwrap().x, layers[0].unwrap().y), (0, 25));
            lcd.publish(&layers);
            let received = lcd.get();
            assert_eq!(received, layers);
            let bytes = |l: &Layer| {
                let n = addresses.iter().position(|a| PA + (*a - RAM) as usize == l.pa).unwrap();
                &memory[n][..l.span()]
            };
            let banks = v.clut_banks();
            let palette = |l: &Layer| {
                let n = l.palette & 3;
                &clut.colors(n as u8, banks[n])[..]
            };
            assert!(compose::panel_frame(&received, &t, &mut texture, bytes, palette));
            compose::rgb565_linear(&t, &texture, &mut readback);
            assert_eq!(readback[30 * W + 10], 0x001f, "selected CLUT bank through UI key");
            assert_eq!(readback[310 * W + 441], 0xffff);
            for x in 96..785 {
                assert_eq!(readback[(360 - x % 17) * W + x], 0x07e0, "trace x={x}");
                for y in 365..365 + rows {
                    assert_eq!(readback[y * W + x], 1 + ((x + y + frame) % 15) as u16,
                        "waterfall x={x} y={y}");
                }
                assert_eq!(readback[(365 + rows) * W + x], 0);
            }
            let crop: Vec<_> = (365..428).flat_map(|y| readback[y * W + 96..y * W + 785].iter().copied()).collect();
            assert_eq!(crop.iter().filter(|&&p| p != 0).count(), 689 * rows);
            if !previous.is_empty() {
                assert!(crop.iter().zip(&previous).filter(|(a, b)| a != b).count() >= 689 * 5);
            }
            previous = crop;
            // Negative control: removing GR2 really must erase the scope.
            let mut missing = received;
            missing[2] = None;
            assert!(compose::panel_frame(&missing, &t, &mut texture, bytes, palette));
            compose::rgb565_linear(&t, &texture, &mut readback);
            assert_eq!(readback[365 * W + 100], 0);
            assert_eq!(readback[(360 - 100 % 17) * W + 100], 0);
        }
        let before = texture.clone();
        assert!(!compose::panel_frame(&[None; 4], &t, &mut texture, |_| &[], |_| &[]));
        assert_eq!(texture, before, "no scanout leaves the last panel frame intact");
    }
}
