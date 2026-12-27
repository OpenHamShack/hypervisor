//! The LCD as the panel would show it: VDC5's graphics planes composited
//! bottom-up into the screen's texture.
//!
//! CLUT8, RGB565, ARGB4444 and 32-bit planes share VDC5's pixel decoder
//! with screenshot readback, including RDSWA and constant alpha.

use crate::texel::{Utiles, rgb565_into};
#[cfg(test)] use crate::texel::lcd_rgb565;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Format {
    Rgb565,
    Argb4444,
    Clut8,
    /// 32 bits a pixel, alpha in the top byte.
    Argb8888,
    /// 32 bits a pixel, the top byte unused (VDC5's RGB888).
    Xrgb8888,
    /// No pixels in memory: the layer's area is one colour, 0x00RRGGBB in
    /// `stride` (a VDC5 plane's GRn_BASE; from `from_vdc5`, always the
    /// whole panel). `pa` is 0 and nothing is read.
    Solid,
}

impl Format {
    pub fn bytes(self) -> u32 {
        match self { Format::Clut8 => 1, Format::Rgb565 | Format::Argb4444 => 2, Format::Solid => 0, _ => 4 }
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
    pub swap: u8,
    pub alpha: Option<rza1::vdc5::Alpha>,
    /// Host address of the active palette, or zero for direct colour.
    pub palette: usize,
}

impl Layer {
    /// Bytes read from `pa`.
    pub fn span(&self) -> usize {
        if self.format == Format::Solid { return 0; }
        let n = self.stride as usize * (self.h as usize).saturating_sub(1) + (self.w * self.format.bytes()) as usize;
        if (self.format.bytes() == 2 && self.swap == 6) || (self.format.bytes() == 4 && self.swap == 4)
            || (self.format == Format::Clut8 && self.swap == 7) { n } else { n.div_ceil(8) * 8 }
    }

    /// Plane pixel (x, y), which must be inside, as 0xAARRGGBB (alpha 255
    /// unless the format has its own).
    #[inline]
    fn pixel(&self, bytes: &[u8], palette: &[u32], x: u32, y: u32) -> u32 {
        use rza1::vdc5::PixelFormat as P;
        let format = match self.format {
            Format::Rgb565 => P::Rgb565,
            Format::Argb4444 => P::Argb4444,
            Format::Clut8 => P::Clut8,
            Format::Argb8888 => P::Argb8888,
            Format::Xrgb8888 => P::Rgb888,
            Format::Solid => return 0xff00_0000 | self.stride,
        };
        let o = y as usize * self.stride as usize + (x * self.format.bytes()) as usize;
        let c = rza1::vdc5_pixel::pixel(format, self.swap, bytes, o, palette);
        self.alpha.map_or(c, |a| a.apply(c, x, y))
    }
}

/// VDC5's four planes and one background colour under them: a plane
/// shown alone (DISP_SEL 2) is its picture over its GRn_BASE, two layers,
/// and with GR0 so and the three above it blended all five are seen.
pub const MAX_LAYERS: usize = 5;
pub type Layers = [Option<Layer>; MAX_LAYERS];

/// `src` over `dst` by `src`'s alpha, per channel, opaque result.
pub use rza1::vdc5_pixel::over;

/// Composite `layers` (bottom first) into the texture `t`, black where no
/// plane covers. `bytes(layer)` gives the plane's `span()` bytes.
/// The texture's layout is the GPU's (`Utiles`).
pub fn compose<'a, L: Utiles>(layers: &[Layer], t: &L, dst: &mut [u32], bytes: impl Fn(&Layer) -> &'a [u8]) {
    compose_paletted(layers, t, dst, bytes, |_| &[]);
}

/// Composite with explicit palette slices, keeping memory ownership at the caller.
pub fn compose_paletted<'a, L: Utiles>(layers: &[Layer], t: &L, dst: &mut [u32], bytes: impl Fn(&Layer) -> &'a [u8], palette: impl Fn(&Layer) -> &'a [u32]) {
    let (tw, th) = t.size();
    // The common case: one opaque RGB565 plane covering the texture.
    if let [l] = layers
        && l.format == Format::Rgb565 && l.swap == 6 && (!l.blend || l.alpha.is_none()) && (l.x, l.y, l.w, l.h) == (0, 0, tw, th) && tw % 4 == 0 && th % 4 == 0 {
        rgb565_into(bytes(l), l.stride as usize, t, dst);
        return;
    }
    let mut src: [&[u8]; MAX_LAYERS] = [&[]; MAX_LAYERS];
    for (s, l) in src.iter_mut().zip(layers) {
        // A solid layer has no memory: never ask for it.
        if l.format != Format::Solid {
            *s = bytes(l);
        }
    }
    let colors = core::array::from_fn::<_, MAX_LAYERS, _>(|i| layers.get(i).map_or(&[][..], &palette));
    t.fill(dst, |x, y| {
        let mut c = 0xff00_0000;
        for ((l, b), pal) in layers.iter().zip(src).zip(colors) {
            let (lx, ly) = (x as i32 - l.x, y as i32 - l.y);
            if lx < 0 || ly < 0 || lx as u32 >= l.w || ly as u32 >= l.h {
                continue;
            }
            let p = if l.format == Format::Solid { 0xff00_0000 | l.stride } else { l.pixel(b, pal, lx as u32, ly as u32) };
            c = if l.blend { over(p, c) } else { p | 0xff00_0000 };
        }
        c
    });
}

/// The shown planes of a VDC5 scanout as layers in host memory, placed
/// on the panel: `size` pixels from the panel's active `origin` (timing
/// coordinates, a radio fact; the texture is the panel). Guest RAM from
/// `guest_base` (its guest physical address) is at host `pa`, `ram` bytes.
/// A plane outside guest RAM, or in a format the radio does not use, is
/// left out.
///
/// Per Table 35.18 (R01UH0403EJ0700 §35.1.6) a plane in background mode
/// (DISP_SEL 0), or shown alone (DISP_SEL 2) outside its area, paints its
/// GRn_BASE over the whole panel, so nothing below it is seen. Layers are
/// emitted only from the topmost plane that hides everything below - that
/// fill, or an opaque layer covering the panel - upwards, the fill as a
/// full-panel solid layer under the plane's own picture. Besides being
/// what the panel shows, that keeps a stock radio's screen one layer -
/// GR2, blended over the full panel, with GR0 in background mode below it
/// on the IC-9700 - which `compose` converts without per-pixel work.
///
/// Layers were once placed relative to the lowest one shown rather than
/// the panel; that was the same thing while the lowest started at the
/// panel's corner, but shifted every window up when the companion firmware
/// project's layered screen put its waterfall ring on GR0 at row 164.
pub fn from_vdc5(s: &rza1::vdc5::Scanout, origin: (u32, u32), size: (u32, u32), guest_base: u32, pa: usize, ram: u32) -> Layers {
    from_vdc5_clut(s, origin, size, guest_base, pa, ram, |_| 0)
}

/// As `from_vdc5`, publishing the address of each active CLUT bank.
pub fn from_vdc5_clut(s: &rza1::vdc5::Scanout, origin: (u32, u32), size: (u32, u32), guest_base: u32, pa: usize, ram: u32, palette: impl Fn(u8) -> usize) -> Layers {
    use rza1::vdc5::{DisplaySel, PixelFormat};
    let (ox, oy) = (origin.0 as i32, origin.1 as i32);
    let pictures = s.layers.map(|l| {
        let l = l?;
        // Frame loops, decreasing lines, skipped pixels, keys, premultiplied
        // alpha and OIR are rza1's alone: hv shows its composed readback
        // whenever the scanout has one (`Scanout::plain`), so a layer of
        // this kind is never drawn here, rather than drawn wrong.
        if !l.plain() {
            return None;
        }
        let format = match l.format {
            PixelFormat::Rgb565 => Format::Rgb565,
            PixelFormat::Clut8 => Format::Clut8,
            PixelFormat::Argb4444 => Format::Argb4444,
            PixelFormat::Argb8888 => Format::Argb8888,
            PixelFormat::Rgb888 => Format::Xrgb8888,
            _ => return None,
        };
        let off = l.addr.checked_sub(guest_base)?;
        if off as u64 + l.span() as u64 > ram as u64 {
            return None;
        }
        Some(Layer {
            pa: pa + off as usize,
            stride: l.stride,
            w: l.width,
            h: l.height,
            format,
            blend: l.sel == DisplaySel::Blend,
            x: l.h_start as i32 - ox,
            y: l.v_start as i32 - oy,
            swap: l.swap, alpha: l.alpha, palette: if format == Format::Clut8 { palette(l.plane) } else { 0 },
        })
    });
    // Opaque and over the whole panel: nothing below it shows. Only a
    // blended indexed/ARGB plane or an ARC rectangle can let lower layers
    // through; plain RGB565 and RGB888 carry no alpha.
    let covers = |l: &Layer| {
        (!l.blend || (l.alpha.is_none() && matches!(l.format, Format::Rgb565 | Format::Xrgb8888))) && l.x <= 0 && l.y <= 0
            && l.x + l.w as i32 >= size.0 as i32 && l.y + l.h as i32 >= size.1 as i32
    };
    let mut first = 0;
    let mut base = None;
    for i in (0..pictures.len()).rev() {
        if pictures[i].as_ref().is_some_and(covers) {
            first = i;
            break;
        }
        if let Some(f) = s.fills[i] {
            (first, base) = (i, Some(f.colour));
            break;
        }
    }
    let mut out: Layers = [None; MAX_LAYERS];
    let solid = base.map(|c| Layer { pa: 0, stride: c, w: size.0, h: size.1, format: Format::Solid, blend: false, x: 0, y: 0, swap: 6, alpha: None, palette: 0 });
    for (o, l) in out.iter_mut().zip(solid.into_iter().chain(pictures[first..].iter().flatten().copied())) {
        *o = Some(l);
    }
    out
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
    /// Where `plane` puts the panel's corner, in timing coordinates.
    const ORIGIN: (u32, u32) = (40, 7);

    fn wr(v: &mut Vdc5, plane: usize, reg: u32, val: u32) {
        v.write(&Ctx::default(), PLANES[plane] + reg, 4, val);
    }

    /// A plane set up as the IC-7300's firmware sets GR2 (RGB565, 480x272,
    /// 960 bytes a line, byte swap 6), shown with `sel`, at `fb`.
    fn plane(v: &mut Vdc5, n: usize, fb: u32, sel: u32) {
        wr(v, n, 0x04, 1); // FLM_RD: read on
        wr(v, n, 0x0c, fb); // FLM2
        wr(v, n, 0x10, 960 << 16); // FLM3: stride
        wr(v, n, 0x18, (H - 1) << 16 | 0x7ff); // FLM5: lines, no loop
        wr(v, n, 0x1c, (W - 1) << 16 | 6 << 10); // FLM6: RGB565, width, swap
        wr(v, n, 0x20, sel); // AB1: DISP_SEL
        wr(v, n, 0x24, 7 << 16 | H); // AB2: vertical start and lines
        wr(v, n, 0x28, 40 << 16 | W); // AB3: horizontal start and width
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

    /// What the driver does after setting planes up: ask every plane to
    /// update, then a vsync latches them (VDC5 shows nothing before).
    fn vsync(v: &mut Vdc5) {
        use hv_core::mmio::{Io, testkit::{Irqs, Ram}};
        for p in PLANES {
            v.write(&Ctx::default(), p, 4, 0x111);
        }
        let now = v.next_event_ns().unwrap();
        v.update(&Ctx { now_ns: now }, &mut Io { irq: &mut Irqs::default(), mem: &mut Ram::new(0, 0) });
    }

    fn render(v: &mut Vdc5, m: &[u8]) -> (Lt, Vec<u32>) {
        vsync(v);
        let layers = from_vdc5(&v.scanout(), ORIGIN, (W, H), RAM, 0, m.len() as u32);
        let shown: Vec<Layer> = layers.iter().flatten().copied().collect();
        let t = Lt { w: W, h: H };
        let mut dst = vec![0u32; t.bytes() / 4];
        compose(&shown, &t, &mut dst, |l| &m[l.pa..l.pa + l.span()]);
        (t, dst)
    }

    fn at(m: &[u8], fb: u32, x: u32, y: u32) -> u32 {
        let o = (fb - RAM) as usize + (y * 960 + x * 2) as usize;
        lcd_rgb565(u16::from_le_bytes([m[o], m[o + 1]]))
    }

    #[test]
    fn clut8_active_banks_blend_and_screenshot_agree() {
        use rza1::vdc5::Clut;
        let mut v = Vdc5::new(75, 60);
        let mut clut = Clut::default();
        let mut m = [0u8; 64];
        m[..32].fill(1);
        for (i, b) in m[32..].iter_mut().enumerate() { *b = (i % 4) as u8; }
        let bottom = 0xff13_294b;
        let colors = [0x00ff0000, 0xffff0000, 0x8000ff00, 0xff0000ff];
        clut.port(v.clut_banks()).write(&Ctx::default(), 0x804, 4, bottom);
        for (i, c) in colors.into_iter().enumerate() {
            clut.port(v.clut_banks()).write(&Ctx::default(), 0xc00+i as u32*4, 4, c);
        }
        for (n, offset, sel) in [(2, 0, 2), (3, 32, 3)] {
            plane(&mut v, n, RAM+offset, sel);
            wr(&mut v, n, 0x10, 8 << 16);
            wr(&mut v, n, 0x18, 3 << 16 | 0x7ff);
            wr(&mut v, n, 0x1c, 5 << 28 | 7 << 16 | 7 << 10);
            wr(&mut v, n, 0x50, 1 << 16);
        }
        for constant in [None, Some(64)] {
            if let Some(a) = constant {
                wr(&mut v, 3, 0x20, 3 | 1 << 12);
                wr(&mut v, 3, 0x38, a << 16);
                wr(&mut v, 3, 0x2c, ORIGIN.1 << 16 | 4);
                wr(&mut v, 3, 0x30, ORIGIN.0 << 16 | 8);
            }
            vsync(&mut v);
            let s = v.scanout();
            let layers = from_vdc5_clut(&s, ORIGIN, (8,4), RAM, 0, 64, |n| n as usize+1);
            let shown: Vec<_> = layers.into_iter().flatten().collect();
            assert_eq!(shown.len(), 2);
            assert_eq!(shown[1].format, Format::Clut8);
            let t = Lt { w: 8, h: 4 };
            let mut dst = vec![0; t.bytes()/4];
            let pal = |n: u8| &clut.colors(n, v.clut_banks()[n as usize])[..];
            compose_paletted(&shown, &t, &mut dst, |l| &m[l.pa..l.pa+l.span()], |l| pal((l.palette-1) as u8));
            let mut shot = [0;64];
            s.compose_rgb565_clut(ORIGIN, (8,4), &mut shot, |a,n| Some(&m[(a-RAM) as usize..(a-RAM) as usize+n]), pal);
            for y in 0..4 {
                for x in 0..8 {
                    let src = colors[x%4];
                    let src = constant.map_or(src, |a| (src & 0xffffff) | a << 24);
                    let expected = over(src, bottom);
                    assert_eq!(dst[t.offset(x as u32,y)], expected, "ARC={constant:?} at {x},{y}");
                    let o = (y as usize*8+x)*2;
                    assert_eq!(u16::from_le_bytes([shot[o],shot[o+1]]), rza1::vdc5_pixel::rgb565(expected));
                }
            }
        }
    }

    #[test]
    fn argb4444_overlay_preserves_lower_rgb565_and_current_ignores_alpha() {
        let mut v = Vdc5::new(75, 60);
        let mut m = [0u8; 128];
        for p in m[..64].chunks_exact_mut(2) { p.copy_from_slice(&0x001fu16.to_le_bytes()); }
        for (i,p) in m[64..].chunks_exact_mut(2).enumerate() {
            p.copy_from_slice(&[0x0000u16,0x8f00,0xf00f,0xffff][i%4].to_le_bytes());
        }
        for (n, off) in [(2,0),(3,64)] {
            plane(&mut v,n,RAM+off,3);
            wr(&mut v,n,0x10,16 << 16);
            wr(&mut v,n,0x18,3 << 16 | 0x7ff);
            wr(&mut v,n,0x1c,7 << 16 | 6 << 10 | if n==3 {3 << 28} else {0});
        }
        for sel in [3,2] {
            wr(&mut v,3,0x20,sel);
            vsync(&mut v);
            let s=v.scanout();
            let shown: Vec<_> = from_vdc5(&s,ORIGIN,(8,4),RAM,0,128).into_iter().flatten().collect();
            let t=Lt{w:8,h:4};
            let mut dst=vec![0;t.bytes()/4];
            compose(&shown,&t,&mut dst,|l| &m[l.pa..l.pa+l.span()]);
            let mut shot=[0;64];
            s.compose_rgb565(ORIGIN,(8,4),&mut shot,|a,n| Some(&m[(a-RAM) as usize..(a-RAM) as usize+n]));
            for x in 0..8 {
                let src=[0,0x88ff0000,0xff0000ff,0xffffffff][x%4];
                let expected=if sel==3 {over(src,0xff0000ff)} else {src|0xff000000};
                assert_eq!(dst[t.offset(x as u32,0)],expected);
                assert_eq!(u16::from_le_bytes([shot[x*2],shot[x*2+1]]),rza1::vdc5_pixel::rgb565(expected));
            }
        }
    }

    #[test]
    fn the_firmwares_plane_alone_is_the_screen() {
        let m = ram();
        let mut v = Vdc5::new(75, 60);
        plane(&mut v, 2, GR2_FB, 3); // GR2, BLEND over nothing, as the firmware has it
        plane(&mut v, 3, HB_FB0, 1); // GR3 configured but LOWER: the stock state
        let (t, dst) = render(&mut v, &m);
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
        let (t, dst) = render(&mut v, &m);
        for (x, y) in [(0, 0), (8, 0), (479, 0), (200, 100), (479, 271)] {
            assert_eq!(dst[t.offset(x, y)], at(&m, HB_FB0, x, y), "({x}, {y})");
        }
        // Under BLEND, RGB565 has no alpha: it covers just the same.
        plane(&mut v, 3, HB_FB0, 3);
        let (t, dst) = render(&mut v, &m);
        assert_eq!(dst[t.offset(9, 1)], at(&m, HB_FB0, 9, 1));
    }

    #[test]
    fn a_smaller_overlay_lands_at_its_place_over_the_plane_below() {
        let m = ram();
        let mut v = Vdc5::new(75, 60);
        plane(&mut v, 2, GR2_FB, 3);
        // Blended: the plane below shows outside it (shown alone, its base
        // colour would; see the next test).
        plane(&mut v, 3, HB_FB0, 3);
        // GR3 100 lines, 200 pixels, 10 right and 20 down of GR2.
        wr(&mut v, 3, 0x18, 99 << 16 | 0x7ff);
        wr(&mut v, 3, 0x1c, 199 << 16 | 6 << 10);
        wr(&mut v, 3, 0x24, 27 << 16 | 100);
        wr(&mut v, 3, 0x28, 50 << 16 | 200);
        let (t, dst) = render(&mut v, &m);
        assert_eq!(dst[t.offset(10, 20)], at(&m, HB_FB0, 0, 0));
        assert_eq!(dst[t.offset(209, 119)], at(&m, HB_FB0, 199, 99));
        assert_eq!(dst[t.offset(9, 20)], at(&m, GR2_FB, 9, 20));
        assert_eq!(dst[t.offset(210, 119)], at(&m, GR2_FB, 210, 119));
        assert_eq!(dst[t.offset(10, 120)], at(&m, GR2_FB, 10, 120));
    }

    #[test]
    fn a_background_mode_plane_paints_its_colour_over_the_whole_panel() {
        let m = ram();
        let mut v = Vdc5::new(75, 60);
        plane(&mut v, 2, GR2_FB, 3);
        // GR3 in background mode (DISP_SEL 0) with a 100x50 area 10 right
        // and 20 down, GRn_BASE green 0x40, blue 0x20, red 0x80. Table
        // 35.18: background colour inside the area and outside it alike,
        // so GR2 is nowhere to be seen. (This test once expected GR2
        // outside the area, as hv drew it, which no VDC5 does.)
        wr(&mut v, 3, 0x20, 0);
        wr(&mut v, 3, 0x24, 27 << 16 | 50);
        wr(&mut v, 3, 0x28, 50 << 16 | 100);
        wr(&mut v, 3, 0x4c, 0x40 << 16 | 0x20 << 8 | 0x80);
        let (t, dst) = render(&mut v, &m);
        for (x, y) in [(10, 20), (109, 69), (110, 69), (0, 0), (479, 271)] {
            assert_eq!(dst[t.offset(x, y)], 0xff80_4020, "({x}, {y}): the base colour");
        }
    }

    #[test]
    fn a_plane_shown_alone_paints_its_base_colour_outside_its_window() {
        let m = ram();
        let mut v = Vdc5::new(75, 60);
        plane(&mut v, 2, GR2_FB, 3);
        // GR3 CURRENT, 200x100 at (10, 20), GR3_BASE pure blue.
        plane(&mut v, 3, HB_FB0, 2);
        wr(&mut v, 3, 0x18, 99 << 16 | 0x7ff);
        wr(&mut v, 3, 0x1c, 199 << 16 | 6 << 10);
        wr(&mut v, 3, 0x24, 27 << 16 | 100);
        wr(&mut v, 3, 0x28, 50 << 16 | 200);
        wr(&mut v, 3, 0x4c, 0xff << 8);
        let (t, dst) = render(&mut v, &m);
        assert_eq!(dst[t.offset(10, 20)], at(&m, HB_FB0, 0, 0));
        assert_eq!(dst[t.offset(209, 119)], at(&m, HB_FB0, 199, 99));
        for (x, y) in [(9, 20), (210, 119), (10, 120), (0, 0), (479, 271)] {
            assert_eq!(dst[t.offset(x, y)], 0xff00_00ff, "({x}, {y}): GR3_BASE, not GR2");
        }
    }

    /// The companion firmware project's 735 layered main page (build
    /// 0334b02, firmware-ic9700 scanout::layered), on `plane`'s panel: GR0 and GR1
    /// the waterfall ring from HB_FB0 (rows 164..234 from its row 100, and
    /// 234..272 from its row 0), GR2 the upper UI (0..164) and GR3 the
    /// sheet (232..272) from GR2_FB, with these DISP_SELs (GR1 with its
    /// cascade bit) and each GRn_BASE a different colour.
    fn ohs_layered(v: &mut Vdc5, sel: [u32; 4]) {
        let windows = [(HB_FB0, 100, 164, 70), (HB_FB0, 0, 234, 38), (GR2_FB, 0, 0, 164), (GR2_FB, 232, 232, 40)];
        let cascade = [0, 0x1000_0000, 0, 0];
        let base = [0xff << 8, 0xff << 16, 0xff_ffff, 0xff];
        for (n, (fb, row, top, rows)) in windows.into_iter().enumerate() {
            plane(v, n, fb + row * 960, cascade[n] | sel[n]);
            wr(v, n, 0x18, (rows - 1) << 16 | 0x7ff);
            wr(v, n, 0x24, (7 + top) << 16 | rows);
            wr(v, n, 0x4c, base[n]);
        }
    }

    #[test]
    fn the_735_layered_planes_shown_alone_leave_only_gr3() {
        // All four DISP_SEL 2, as the companion firmware project's 735 build set them: GR3's
        // base colour (red) over everything but its own window, and only
        // GR3 left to draw.
        let m = ram();
        let mut v = Vdc5::new(75, 60);
        ohs_layered(&mut v, [2; 4]);
        vsync(&mut v);
        let layers = from_vdc5(&v.scanout(), ORIGIN, (W, H), RAM, 0, m.len() as u32);
        assert_eq!(layers.iter().flatten().count(), 2, "GR3's base colour and GR3: {layers:?}");
        let (t, dst) = render(&mut v, &m);
        for y in 0..H {
            for x in [0, 240, 479] {
                let want = if y >= 232 { at(&m, GR2_FB, x, y) } else { 0xffff_0000 };
                assert_eq!(dst[t.offset(x, y)], want, "({x}, {y})");
            }
        }
    }

    #[test]
    fn the_735_layered_planes_blended_are_the_whole_picture() {
        // GR0 shown alone, the three above blended: all five layers (GR0's
        // base colour under four pictures) and the panel is the ring, the
        // upper UI and the sheet, each in place.
        let m = ram();
        let mut v = Vdc5::new(75, 60);
        ohs_layered(&mut v, [2, 3, 3, 3]);
        vsync(&mut v);
        let layers = from_vdc5(&v.scanout(), ORIGIN, (W, H), RAM, 0, m.len() as u32);
        assert_eq!(layers.iter().flatten().count(), 5);
        let (t, dst) = render(&mut v, &m);
        for y in 0..H {
            for x in [0, 240, 479] {
                let want = match y {
                    0..164 => at(&m, GR2_FB, x, y),
                    164..232 => at(&m, HB_FB0, x, y - 164 + 100),
                    _ => at(&m, GR2_FB, x, y),
                };
                assert_eq!(dst[t.offset(x, y)], want, "({x}, {y})");
            }
        }
    }

    #[test]
    fn the_stock_ic9700_hand_over_state_is_one_full_screen_layer() {
        // notes/ic9700-silicon.md: GR2 blended over the full panel, GR0 in
        // background mode, GR1 0x1000_0001, GR3 1. GR0's base colour is
        // under GR2 everywhere, so GR2 is the only layer - the fast path.
        let m = ram();
        let mut v = Vdc5::new(75, 60);
        plane(&mut v, 2, GR2_FB, 3);
        wr(&mut v, 0, 0x20, 0);
        wr(&mut v, 0, 0x4c, 0xff);
        wr(&mut v, 1, 0x20, 0x1000_0001);
        wr(&mut v, 3, 0x20, 1);
        vsync(&mut v);
        let layers = from_vdc5(&v.scanout(), ORIGIN, (W, H), RAM, 0, m.len() as u32);
        assert_eq!(layers.iter().flatten().map(|l| (l.pa, l.x, l.y)).collect::<Vec<_>>(),
                   [((GR2_FB - RAM) as usize, 0, 0)]);
        let (t, dst) = render(&mut v, &m);
        for (x, y) in [(0, 0), (479, 0), (123, 45), (479, 271)] {
            assert_eq!(dst[t.offset(x, y)], at(&m, GR2_FB, x, y), "({x}, {y})");
        }
    }

    #[test]
    fn openhamshacks_full_frame_plane_is_one_layer() {
        // scanout::full: GR2 DISP_SEL 2 over the whole panel, the rest
        // transparent. Its base colour is outside an area that is the panel.
        let m = ram();
        let mut v = Vdc5::new(75, 60);
        plane(&mut v, 2, GR2_FB, 2);
        wr(&mut v, 2, 0x4c, 0xff);
        wr(&mut v, 0, 0x20, 1);
        wr(&mut v, 1, 0x20, 0x1000_0001);
        wr(&mut v, 3, 0x20, 1);
        vsync(&mut v);
        let layers = from_vdc5(&v.scanout(), ORIGIN, (W, H), RAM, 0, m.len() as u32);
        assert_eq!(layers.iter().flatten().count(), 1);
        let (t, dst) = render(&mut v, &m);
        for (x, y) in [(0, 0), (479, 0), (123, 45), (479, 271)] {
            assert_eq!(dst[t.offset(x, y)], at(&m, GR2_FB, x, y), "({x}, {y})");
        }
    }

    #[test]
    fn writes_reach_the_screen_only_after_update_and_a_vsync() {
        let m = ram();
        let mut v = Vdc5::new(75, 60);
        plane(&mut v, 2, GR2_FB, 3);
        // GR3 transparent, as the firmware leaves it: `vsync` latches every
        // plane, and left at AB1 0 GR3 would paint its base colour over all.
        wr(&mut v, 3, 0x20, 1);
        assert_eq!(from_vdc5(&v.scanout(), ORIGIN, (W, H), RAM, 0, m.len() as u32), [None; MAX_LAYERS], "nothing latched yet");
        let (t, dst) = render(&mut v, &m);
        assert_eq!(dst[t.offset(5, 5)], at(&m, GR2_FB, 5, 5));
        // A flip written but not yet requested shows the old buffer.
        wr(&mut v, 2, 0x0c, HB_FB0);
        assert_eq!(v.scanout().layers[2].unwrap().addr, GR2_FB);
        let (t, dst) = render(&mut v, &m);
        assert_eq!(dst[t.offset(5, 5)], at(&m, HB_FB0, 5, 5));
    }

    #[test]
    fn a_stopped_module_shows_nothing() {
        let m = ram();
        let mut v = Vdc5::new(75, 60);
        plane(&mut v, 2, GR2_FB, 3);
        vsync(&mut v);
        v.set_module_stopped(true);
        assert_eq!(v.scanout(), Default::default());
        v.set_module_stopped(false);
        assert!(v.scanout().layers[2].is_some());
        let _ = m;
    }

    #[test]
    fn argb_planes_blend_by_their_own_alpha() {
        assert_eq!(over(0x80ff_ffff, 0xff00_0000), 0xff80_8080);
        assert_eq!(over(0xff12_3456, 0xffab_cdef), 0xff12_3456);
        assert_eq!(over(0x0012_3456, 0xffab_cdef), 0xffab_cdef);
        let below = [0x00u8, 0xf8].repeat(16 * 16); // red RGB565
        let above: Vec<u8> = (0..16 * 16).flat_map(|i| if i % 2 == 0 { 0x8000_00ffu32 } else { 0x0000_ff00 }.to_le_bytes()).collect();
        let layers = [
            Layer { pa: 0, stride: 32, w: 16, h: 16, format: Format::Rgb565, blend: true, x: 0, y: 0, swap: 6, alpha: None, palette: 0 },
            Layer { pa: 1, stride: 64, w: 16, h: 16, format: Format::Argb8888, blend: true, x: 0, y: 0, swap: 4, alpha: None, palette: 0 },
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
}

impl Default for Layer {
    fn default() -> Self {
        Self { pa: 0, stride: 0, w: 0, h: 0, format: Format::Rgb565,
               blend: false, x: 0, y: 0, swap: 6, alpha: None, palette: 0 }
    }
}
