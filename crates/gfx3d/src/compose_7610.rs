//! The LCD as the panel would show it: VDC5's graphics planes composited
//! bottom-up into the screen's texture.
//!
//! The IC-7300's firmware draws its whole UI into GR2 (RGB565, 480x272),
//! and that alone is the common case, converted straight into the
//! texture. But the homebrew loader (icom-emu sdk/loader, "The screen")
//! puts an app's own picture on GR3 over it - GR2's geometry copied onto
//! GR3, GR3 pointed at one of two RGB565 framebuffers and shown CURRENT or
//! BLEND - and the 3D radio should show what a real panel would. So every
//! plane VDC5 is reading and showing is drawn, in its stacking order, at
//! its place relative to the lowest one: as icom-emu's QEMU display
//! (hw/rza1/vdc5.c, rza1h_vdc5_gfx_update) composites them, with one
//! addition. There, BLEND is drawn opaque: the firmware's GR2 is RGB565
//! blended over nothing, and RGB565 has no alpha of its own. Here a
//! 32-bit ARGB plane under BLEND is blended by its pixels' alpha, which is
//! what VDC5's per-pixel alpha does. Indexed CLUT8 planes and RGB-index
//! chroma keys are supported for the 7610's meter/scope/UI stack; rectangular
//! alpha and CLUT4/1 remain outside this compositor.

use crate::texel::{Utiles, rgb565, rgb565_into};
pub use rza1::vdc5::ChromaKey;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Format {
    Rgb565,
    /// 32 bits a pixel, alpha in the top byte.
    Argb8888,
    /// 32 bits a pixel, the top byte unused (VDC5's RGB888).
    Xrgb8888,
    Clut8,
}

impl Format {
    pub fn bytes(self) -> u32 {
        match self { Format::Clut8 => 1, Format::Rgb565 => 2, _ => 4 }
    }
}

/// One plane being shown: its host physical address, bytes a line, size,
/// pixel format, whether it blends (else it covers what is below), and
/// its place relative to the lowest plane shown.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Layer {
    pub pa: usize,
    pub stride: u32,
    pub w: u32,
    pub h: u32,
    pub format: Format,
    pub blend: bool,
    pub x: i32,
    pub y: i32,
    pub chroma_key: Option<ChromaKey>,
    pub palette: usize,
}

impl Layer {
    /// Bytes read from `pa`.
    pub fn span(&self) -> usize {
        self.stride as usize * (self.h as usize).saturating_sub(1) + (self.w * self.format.bytes()) as usize
    }

    /// Plane pixel (x, y), which must be inside, as 0xAARRGGBB (alpha 255
    /// unless the format has its own).
    #[inline]
    fn pixel(&self, bytes: &[u8], palette: &[u32], x: u32, y: u32) -> u32 {
        let o = y as usize * self.stride as usize + (x * self.format.bytes()) as usize;
        match self.format {
            Format::Rgb565 => rgb565(u16::from_le_bytes([bytes[o], bytes[o + 1]])),
            Format::Argb8888 => u32::from_le_bytes([bytes[o], bytes[o + 1], bytes[o + 2], bytes[o + 3]]),
            Format::Xrgb8888 => 0xff00_0000 | u32::from_le_bytes([bytes[o], bytes[o + 1], bytes[o + 2], bytes[o + 3]]),
            Format::Clut8 => palette.get(bytes[o] as usize).copied().unwrap_or(0),
        }
    }
}

pub const MAX_LAYERS: usize = 4;
pub type Layers = [Option<Layer>; MAX_LAYERS];

/// `src` over `dst` by `src`'s alpha, per channel, opaque result.
#[inline]
pub fn over(src: u32, dst: u32) -> u32 {
    let a = src >> 24;
    if a == 255 {
        return src;
    }
    let mut out = 0xff00_0000;
    for sh in [0, 8, 16] {
        let (s, d) = ((src >> sh) & 255, (dst >> sh) & 255);
        out |= ((s * a + d * (255 - a) + 127) / 255) << sh;
    }
    out
}

/// Composite `layers` (bottom first) into the texture `t`, black where no
/// plane covers. `bytes(layer)` gives the plane's `span()` bytes.
/// The texture's layout is the GPU's (`Utiles`).
pub fn compose<'a, L: Utiles>(layers: &[Layer], t: &L, dst: &mut [u32], bytes: impl Fn(&Layer) -> &'a [u8]) {
    compose_paletted(layers, t, dst, bytes, |_| &[]);
}

/// As `compose`, with each indexed plane's 256 ARGB palette entries.
pub fn compose_paletted<'a, L: Utiles>(layers: &[Layer], t: &L, dst: &mut [u32], bytes: impl Fn(&Layer) -> &'a [u8], palette: impl Fn(&Layer) -> &'a [u32]) {
    let (tw, th) = t.size();
    // The common case: one opaque RGB565 plane covering the texture.
    if let [l] = layers {
        if l.chroma_key.is_none() && l.format == Format::Rgb565 && (l.x, l.y, l.w, l.h) == (0, 0, tw, th) && tw % 4 == 0 && th % 4 == 0 {
            rgb565_into(bytes(l), l.stride as usize, t, dst);
            return;
        }
    }
    let mut src: [&[u8]; MAX_LAYERS] = [&[]; MAX_LAYERS];
    let mut colors: [&[u32]; MAX_LAYERS] = [&[]; MAX_LAYERS];
    for (s, l) in src.iter_mut().zip(layers) {
        *s = bytes(l);
    }
    for (p, l) in colors.iter_mut().zip(layers) { *p = palette(l); }
    t.fill(dst, |x, y| {
        let mut c = 0xff00_0000;
        for ((l, b), pal) in layers.iter().zip(src).zip(colors) {
            let (lx, ly) = (x as i32 - l.x, y as i32 - l.y);
            if lx < 0 || ly < 0 || lx as u32 >= l.w || ly as u32 >= l.h {
                continue;
            }
            let mut p = l.pixel(b, pal, lx as u32, ly as u32);
            if let Some(key) = l.chroma_key {
                if p & 0x00ff_ffff == key.rgb {
                    p = key.replacement;
                }
            }
            c = if l.blend { over(p, c) } else { p | 0xff00_0000 };
        }
        c
    });
}

/// The shown planes of a VDC5 scanout as layers in host memory: guest
/// RAM from `guest_base` (its guest physical address) is at host `pa`,
/// `size` bytes. A plane outside guest RAM, or in a format the radio
/// does not use, is left out.
pub fn from_vdc5(s: &rza1::vdc5::Scanout, guest_base: u32, pa: usize, size: u32) -> Layers {
    use rza1::vdc5::{DisplaySel, PixelFormat};
    let mut out: Layers = [None; MAX_LAYERS];
    let mut origin = None;
    for (o, l) in out.iter_mut().zip(s.layers.iter()) {
        let Some(l) = l else { continue };
        let format = match l.format {
            PixelFormat::Rgb565 => Format::Rgb565,
            PixelFormat::Argb8888 => Format::Argb8888,
            PixelFormat::Rgb888 => Format::Xrgb8888,
            _ => continue,
        };
        let Some(off) = l.addr.checked_sub(guest_base) else { continue };
        if off as u64 + l.span() as u64 > size as u64 {
            continue;
        }
        let (ox, oy) = *origin.get_or_insert((l.h_start as i32, l.v_start as i32));
        *o = Some(Layer {
            pa: pa + off as usize,
            stride: l.stride,
            w: l.width,
            h: l.height,
            format,
            blend: l.sel == DisplaySel::Blend,
            x: l.h_start as i32 - ox,
            y: l.v_start as i32 - oy,
            chroma_key: l.chroma_key,
            palette: 0,
        });
    }
    out
}

/// Multi-window scanout (the 7610's SUB RAM and CS3). Anchor smaller
/// scope/meter planes to the full UI's panel timing, independently of order.
pub fn from_vdc5_mapped(s: &rza1::vdc5::Scanout, size: (u32, u32), pa: impl Fn(u32, usize) -> Option<usize>, palette: impl Fn(u8) -> usize) -> Layers {
    use rza1::vdc5::{DisplaySel, PixelFormat};
    let origin = s.layers.iter().flatten()
        .find(|l| (l.width, l.height) == size)
        .map_or((0, 0), |l| (l.h_start as i32, l.v_start as i32));
    s.layers.map(|l| {
        let l = l?;
        let format = match l.format {
            PixelFormat::Rgb565 => Format::Rgb565,
            PixelFormat::Argb8888 => Format::Argb8888,
            PixelFormat::Rgb888 => Format::Xrgb8888,
            PixelFormat::Clut8 => Format::Clut8,
            _ => return None,
        };
        Some(Layer {
            pa: pa(l.addr, l.span() as usize)?, stride: l.stride,
            w: l.width, h: l.height, format,
            blend: l.sel == DisplaySel::Blend,
            x: l.h_start as i32 - origin.0, y: l.v_start as i32 - origin.1,
            chroma_key: l.chroma_key,
            palette: if format == Format::Clut8 { palette(l.plane) } else { 0 },
        })
    })
}

/// Core-2 panel composition, also exercised by the host layer replay. Keep
/// the stack compaction here so tests execute the panel's complete draw path.
pub fn panel_frame<'a>(layers: &Layers, t: &impl Utiles, dst: &mut [u32],
    bytes: impl Fn(&Layer) -> &'a [u8], palette: impl Fn(&Layer) -> &'a [u32]) -> bool {
    let mut shown = [Layer::default(); MAX_LAYERS];
    let mut n = 0;
    for l in layers.iter().flatten() {
        shown[n] = *l;
        n += 1;
    }
    if n == 0 { return false; }
    compose_paletted(&shown[..n], t, dst, bytes, palette);
    true
}

/// Export the composed texture in the control port's linear RGB565 format.
pub fn rgb565_linear(t: &impl Utiles, src: &[u32], dst: &mut [u16]) {
    let (w, h) = t.size();
    assert!(dst.len() >= (w * h) as usize);
    for y in 0..h {
        for x in 0..w {
            let p = src[t.offset(x, y)];
            dst[(y * w + x) as usize] = (((p >> 19) & 31) << 11 | ((p >> 10) & 63) << 5 | ((p >> 3) & 31)) as u16;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hv_core::mmio::{Ctx, Device};
    use rza1::vdc5::{PLANES, Vdc5};
    use crate::texel::Lt;

    const W: u32 = 480;
    const H: u32 = 272;
    const RAM: u32 = 0x2000_0000;
    const GR2_FB: u32 = 0x2097_4fe0;
    const HB_FB0: u32 = 0x2071_0000;

    fn wr(v: &mut Vdc5, plane: usize, reg: u32, val: u32) {
        v.write(&Ctx::default(), PLANES[plane] + reg, 4, val);
    }

    /// A plane set up as the IC-7300's firmware sets GR2 (RGB565, 480x272,
    /// 960 bytes a line, byte swap 6), shown with `sel`, at `fb`.
    fn plane(v: &mut Vdc5, n: usize, fb: u32, sel: u32) {
        wr(v, n, 0x04, 1); // FLM_RD: read on
        wr(v, n, 0x0c, fb); // FLM2
        wr(v, n, 0x10, 960 << 16); // FLM3: stride
        wr(v, n, 0x18, (H - 1) << 16); // FLM5: lines
        wr(v, n, 0x1c, (W - 1) << 16 | 6 << 10); // FLM6: RGB565, width, swap
        wr(v, n, 0x20, sel); // AB1: DISP_SEL
        wr(v, n, 0x24, 7 << 16); // AB2: vertical start
        wr(v, n, 0x28, 40 << 16); // AB3: horizontal start
    }

    /// Guest RAM with GR2's picture (a ramp) and the app's (a check).
    fn ram() -> Vec<u8> {
        let mut m = vec![0u8; 10 << 20];
        for y in 0..H {
            for x in 0..W {
                let gr2 = ((x * 31 / W) << 11 | (y * 63 / H) << 5) as u16;
                let app = if (x / 8 + y / 8) % 2 == 0 { 0xffffu16 } else { 0x001f };
                let o = (GR2_FB - RAM) as usize + (y * 960 + x * 2) as usize;
                m[o..o + 2].copy_from_slice(&gr2.to_le_bytes());
                let o = (HB_FB0 - RAM) as usize + (y * 960 + x * 2) as usize;
                m[o..o + 2].copy_from_slice(&app.to_le_bytes());
            }
        }
        m
    }

    fn render(v: &Vdc5, m: &[u8]) -> (Lt, Vec<u32>) {
        let layers = from_vdc5(&v.scanout(), RAM, 0, m.len() as u32);
        let shown: Vec<Layer> = layers.iter().flatten().copied().collect();
        let t = Lt { w: W, h: H };
        let mut dst = vec![0u32; t.bytes() / 4];
        compose(&shown, &t, &mut dst, |l| &m[l.pa..l.pa + l.span()]);
        (t, dst)
    }

    fn at(m: &[u8], fb: u32, x: u32, y: u32) -> u32 {
        let o = (fb - RAM) as usize + (y * 960 + x * 2) as usize;
        rgb565(u16::from_le_bytes([m[o], m[o + 1]]))
    }

    #[test]
    fn the_firmwares_plane_alone_is_the_screen() {
        let m = ram();
        let mut v = Vdc5::new(75, 60);
        plane(&mut v, 2, GR2_FB, 3); // GR2, BLEND over nothing, as the firmware has it
        plane(&mut v, 3, HB_FB0, 1); // GR3 configured but LOWER: the stock state
        let (t, dst) = render(&v, &m);
        for (x, y) in [(0, 0), (479, 0), (123, 45), (479, 271)] {
            assert_eq!(dst[t.offset(x, y)], at(&m, GR2_FB, x, y), "({x}, {y})");
        }
    }

    #[test]
    fn a_homebrew_app_on_gr3_covers_the_firmware() {
        let m = ram();
        let mut v = Vdc5::new(75, 60);
        plane(&mut v, 2, GR2_FB, 3);
        // hb_gfx_open: GR2's geometry onto GR3, pointed at HB_FB0, CURRENT.
        plane(&mut v, 3, HB_FB0, 2);
        let (t, dst) = render(&v, &m);
        for (x, y) in [(0, 0), (8, 0), (479, 0), (200, 100), (479, 271)] {
            assert_eq!(dst[t.offset(x, y)], at(&m, HB_FB0, x, y), "({x}, {y})");
        }
        // Under BLEND, RGB565 has no alpha: it covers just the same.
        plane(&mut v, 3, HB_FB0, 3);
        let (t, dst) = render(&v, &m);
        assert_eq!(dst[t.offset(9, 1)], at(&m, HB_FB0, 9, 1));
    }

    #[test]
    fn a_smaller_overlay_lands_at_its_place_over_the_plane_below() {
        let m = ram();
        let mut v = Vdc5::new(75, 60);
        plane(&mut v, 2, GR2_FB, 3);
        plane(&mut v, 3, HB_FB0, 2);
        // GR3 100 lines, 200 pixels, 10 right and 20 down of GR2.
        wr(&mut v, 3, 0x18, 99 << 16);
        wr(&mut v, 3, 0x1c, 199 << 16 | 6 << 10);
        wr(&mut v, 3, 0x24, 27 << 16);
        wr(&mut v, 3, 0x28, 50 << 16);
        let (t, dst) = render(&v, &m);
        assert_eq!(dst[t.offset(10, 20)], at(&m, HB_FB0, 0, 0));
        assert_eq!(dst[t.offset(209, 119)], at(&m, HB_FB0, 199, 99));
        assert_eq!(dst[t.offset(9, 20)], at(&m, GR2_FB, 9, 20));
        assert_eq!(dst[t.offset(210, 119)], at(&m, GR2_FB, 210, 119));
        assert_eq!(dst[t.offset(10, 120)], at(&m, GR2_FB, 10, 120));
    }

    #[test]
    fn argb_planes_blend_by_their_own_alpha() {
        assert_eq!(over(0x80ff_ffff, 0xff00_0000), 0xff80_8080);
        assert_eq!(over(0xff12_3456, 0xffab_cdef), 0xff12_3456);
        assert_eq!(over(0x0012_3456, 0xffab_cdef), 0xffab_cdef);
        let below = [0x00u8, 0xf8].repeat(16 * 16); // red RGB565
        let above: Vec<u8> = (0..16 * 16).flat_map(|i| if i % 2 == 0 { 0x8000_00ffu32 } else { 0x0000_ff00 }.to_le_bytes()).collect();
        let layers = [
            Layer { pa: 0, stride: 32, w: 16, h: 16, format: Format::Rgb565, blend: true, x: 0, y: 0, chroma_key: None, palette: 0 },
            Layer { pa: 1, stride: 64, w: 16, h: 16, format: Format::Argb8888, blend: true, x: 0, y: 0, chroma_key: None, palette: 0 },
        ];
        let t = Lt { w: 16, h: 16 };
        let mut dst = vec![0u32; t.bytes() / 4];
        compose(&layers, &t, &mut dst, |l| if l.pa == 0 { &below[..] } else { &above[..] });
        assert_eq!(dst[t.offset(0, 0)], 0xff7f_0080, "half blue over red");
        assert_eq!(dst[t.offset(1, 0)], 0xffff_0000, "transparent: red shows");
        // Not blending, the same plane covers, alpha or no.
        let covering = [layers[0], Layer { blend: false, ..layers[1] }];
        compose(&covering, &t, &mut dst, |l| if l.pa == 0 { &below[..] } else { &above[..] });
        assert_eq!(dst[t.offset(1, 0)], 0xff00_ff00);
    }

    #[test]
    fn vdc5_chroma_key_exposes_meter_and_scope_in_linear_readback() {
        let mut v = Vdc5::new(75, 60);
        for i in [0, 2] {
            plane(&mut v, i, RAM + i as u32 * 0x1000, 3);
            wr(&mut v, i, 0x10, 8 << 16);
            wr(&mut v, i, 0x18, 3 << 16);
            wr(&mut v, i, 0x1c, 3 << 16 | 6 << 10);
        }
        // Transparent magenta in the UI, as used for the OEM art holes.
        wr(&mut v, 2, 0x38, 1);
        wr(&mut v, 2, 0x3c, 0x0000_ffff); // G:B:R = 00:ff:ff
        wr(&mut v, 2, 0x40, 0); // replacement alpha = 0
        wr(&mut v, 0, 0x1c, 5 << 28 | 3 << 16 | 6 << 10); // indexed meter plane
        wr(&mut v, 0, 0x10, 4 << 16);
        wr(&mut v, 0, 0x50, 1 << 16); // display bank 1
        let mut clut = rza1::vdc5::Clut::default();
        clut.write(&Ctx::default(), 7 * 4, 4, 0xff00_ff00); // CPU fills bank 1 green
        assert_eq!(clut.colors(0, 0)[7], 0);
        let layers = from_vdc5_mapped(&v.scanout(), (4, 4), |addr, _| Some((addr - RAM) as usize), |_| 1);
        let shown: Vec<_> = layers.into_iter().flatten().collect();
        let below = [7u8; 16]; // indexed OEM meter/scope art
        let mut above = [0x1f, 0xf8].repeat(16); // magenta UI holes
        above[0..2].copy_from_slice(&0xffffu16.to_le_bytes());
        let t = Lt { w: 4, h: 4 };
        let mut dst = [0; 16];
        compose_paletted(&shown, &t, &mut dst,
            |l| if l.pa == 0 { &below } else { &above },
            |l| if l.palette != 0 { clut.colors(0, 1) } else { &[] });
        let mut snapshot = [0; 16];
        rgb565_linear(&t, &dst, &mut snapshot);
        assert_eq!(snapshot[0], 0xffff);
        assert!(snapshot[1..].iter().all(|&p| p == 0x07e0));
        // The key's replacement colour/alpha is decoded, not hardcoded.
        wr(&mut v, 2, 0x40, 0xff00_ff00); // opaque blue, A:G:B:R
        assert_eq!(v.scanout().layers[2].unwrap().chroma_key.unwrap().replacement, 0xff00_00ff);
    }
}

impl Default for Layer {
    fn default() -> Self {
        Self { pa: 0, stride: 0, w: 0, h: 0, format: Format::Rgb565,
               blend: false, x: 0, y: 0, chroma_key: None, palette: 0 }
    }
}
