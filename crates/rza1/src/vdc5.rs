//! VDC5 channel 0, the LCD controller: register storage, the frame-timing
//! interrupts the firmware waits on, and a description of what it is
//! scanning out (`scanout`) so the host renderer can read the LCD image
//! straight from guest RAM, with RGB565 readback for screenshots.
//!
//! Ported from icom-emu hw/rza1/vdc5.c. Why the interrupts matter: after
//! every buffer swap the firmware's ui_graphics_present_frame waits for
//! the GR3 VLINE interrupt (GIC 78) - Renesas' VDC_Ch0_vline_ISR, enable
//! in SYSCNT_INT4, status in SYSCNT_INT1, bit 12 - and without it the
//! render task blocks after its first frame (the boot splash) for ever.
//!
//! Interrupt layout (Renesas r_vdc_interrupt.c / r_intc.h, channel 0):
//! type i (0..22) is GIC `irq_base + i`; types 0..7, 8..15 and 16..22 have
//! their status in SYSCNT_INT1..3 (+0x680..) and their enable in
//! SYSCNT_INT4..6 (+0x68c..), one bit per type at bit 4*(i%8). Status bits
//! are write-0-to-clear: the ISR clears with `INT1 = enable & ~bit` and
//! then writes `INT1 = enable` back, which a plain store would turn into
//! an interrupt storm.
//!
//! Each frame latches the output-timing events only: S0/S1/OIR LO_VSYNC,
//! GR3 VLINE and OIR VLINE. There is no video input, so input vsyncs and
//! field events never happen; nothing is ever late, so no error bits. The
//! VLINE line number is ignored: the driver waits for one per frame,
//! wherever in the frame it lands. Frames run from power-on at the
//! radio's panel rate, whatever the driver has configured, as a panel's
//! timing does; the status bits only matter once enabled.
//!
//! The graphics planes - GR0..GR3 and OIR, their frame addressing, pixel
//! formats, palettes, chroma key, alpha and the order they are stacked
//! in - follow the RZ/A1H hardware manual (R01UH0403EJ0700 rev 7,
//! chapters 33, 35 and 36). docs/VDC5-MODEL.md says what is modelled,
//! from which section, and what only a radio can settle.

use hv_core::mmio::{Ctx, Device, Io, RegFile};

pub use crate::vdc5_pixel::Alpha;
use crate::vdc5_pixel::{agbr_to_argb, decode, over, over_premultiplied, Px};
pub use crate::vdc5_clut::{Clut, CLUT_BASE, CLUT_SIZE};

pub const SIZE: u32 = 0x1000;
pub const NUM_IRQS: usize = 23;

const SYSCNT_INT1: u32 = 0x680;
/// SC0_SCL0_FRC4: the vertical total in bits 26:16.
const FRC4: u32 = 0x110;
/// The output controller's line counter, bits 26:16 (read by the OHS M1 display module).
/// It is GR3_MON (§35.2.44): GR3_LIN_STAT 26:16, GR3_ARC_ST bit 0.
const OUT_LINE: u32 = 0x3d4;
const SYSCNT_INT4: u32 = 0x68c;

/// Per-frame events, by status register: S0_LO_VSYNC (type 1) and
/// GR3_VLINE (type 3); S1_LO_VSYNC (type 11); OIR_LO_VSYNC (type 18) and
/// OIR_VLINE (type 19).
const FRAME_EVENTS: [u32; 3] = [0x0000_0010 | 0x0000_1000, 0x0000_1000, 0x0000_0100 | 0x0000_1000];

/// Graphics planes GR0..GR3 in the fixed hardware stacking order, bottom
/// first, with their register blocks.
pub const PLANES: [u32; 4] = [0x200, 0x900, 0x300, 0x380];
/// The output image generator's graphics plane, GR_OIR (§36.2.29-; at
/// 0xFCFF7F80). It sits above GR3 and only reaches the panel with the
/// generator on (OIR_SCL0_FRC3 OIR_RES_EN, §36.1.3).
pub const OIR: u32 = 0xb80;
/// All five graphics blocks, bottom first: GR0..GR3, then OIR as plane 4.
pub const BLOCKS: [u32; 5] = [0x200, 0x900, 0x300, 0x380, OIR];
pub const NUM_PLANES: usize = 5;
const OIR_PLANE: usize = 4;
const GR_UPDATE: u32 = 0x00;
const GR_FLM_RD: u32 = 0x04;
const GR_FLM2: u32 = 0x0c;
const GR_FLM3: u32 = 0x10;
const GR_FLM5: u32 = 0x18;
const GR_FLM6: u32 = 0x1c;
const GR_AB1: u32 = 0x20;
const GR_AB2: u32 = 0x24;
const GR_AB3: u32 = 0x28;
/// GRn_BASE: the plane's background colour, G 23:16, B 15:8, R 7:0
/// (R01UH0403EJ0700 §33.2.63; reset 0x0000_8080 on GR0, GR1 and OIR -
/// YCbCr black - and 0 on GR2 and GR3).
const GR_BASE: u32 = 0x4c;
/// Each plane's registers from GRn_UPDATE to GRn_CLUT, in words.
const LATCH_WORDS: usize = 0x54 / 4;
/// Word indices into a plane's block.
mod w {
    pub const FLM_RD: usize = (super::GR_FLM_RD / 4) as usize;
    pub const FLM1: usize = 2;
    pub const FLM2: usize = (super::GR_FLM2 / 4) as usize;
    pub const FLM3: usize = (super::GR_FLM3 / 4) as usize;
    pub const FLM4: usize = 5;
    pub const FLM5: usize = (super::GR_FLM5 / 4) as usize;
    pub const FLM6: usize = (super::GR_FLM6 / 4) as usize;
    pub const AB1: usize = (super::GR_AB1 / 4) as usize;
    pub const AB2: usize = (super::GR_AB2 / 4) as usize;
    pub const AB3: usize = (super::GR_AB3 / 4) as usize;
    pub const AB4: usize = 11;
    pub const AB5: usize = 12;
    pub const AB6: usize = 13;
    pub const AB7: usize = 14;
    pub const AB8: usize = 15;
    pub const AB9: usize = 16;
    pub const AB10: usize = 17;
    pub const AB11: usize = 18;
    pub const BASE: usize = (super::GR_BASE / 4) as usize;
    pub const CLUT: usize = 20;
}
/// GRn_UPDATE's request bits (§35.2.1). IBUS_VEN (b0) takes the frame
/// buffer read registers at the next vsync, P_VEN (b4) the display
/// registers, UPDATE (b8) RDSWA - "registers are updated", with no vsync,
/// so at once. All three read 1 until the next vsync clears them.
pub const IBUS_VEN: u32 = 0x001;
pub const P_VEN: u32 = 0x010;
pub const UPDATE: u32 = 0x100;
const REQUESTS: u32 = IBUS_VEN | P_VEN | UPDATE;
/// GRn_FLM6's fields by the request that latches them (§35.2.8's note):
/// FORMAT 31:28 and HW 26:16 need IBUS_VEN and P_VEN together, STA_POS
/// 5:0 P_VEN, RDSWA 12:10 UPDATE.
const FLM6_BOTH: u32 = 0xf7ff_0000;
const FLM6_RDSWA: u32 = 0x1c00;
const FLM6_STA_POS: u32 = 0x3f;
/// GRn_MON (ARC_ST in bit 0) for the planes that have one: GR1, GR2, GR3.
const MON: [(usize, u32); 3] = [(1, 0x954), (2, 0x354), (3, OUT_LINE)];
/// SC0_SCL0_UPDATE and SC1_SCL0_UPDATE, the two scalers' vsync-latch
/// requests (R01UH0403EJ0700 §33.2.26 / §33.2.90's update register; the
/// scalers sit in front of GR0 and GR1). Like GRn_UPDATE, each value-enable
/// bit is written 1 to take the scaler's new settings at the next vsync and
/// reads 1 until the frame takes them: SCL0_VEN_A (b0), VEN_B (b4), UPDATE
/// (b8), VEN_C (b12), VEN_D (b13).
pub const SCALER_UPDATES: [u32; 2] = [0x100, 0x800];
/// GR_VIN_UPDATE, the video-input blend plane's update request (P_VEN b4, UPDATE b8).
const GR_VIN_UPDATE: u32 = 0xa00;
const SCALER_LATCH_BITS: u32 = 0x3111;
/// OIR_SCL0_UPDATE (§36.2.1) and OIR_SCL0_FRC3 (§36.2.4): OIR_RES_EN,
/// bit 16, switches the panel from the image synthesizer's output to the
/// output image generator's, and takes effect when OIR_SCL0_UPDATE's
/// UPDATE bit (b8) is written - "registers are updated", no vsync.
const OIR_SCL0_UPDATE: u32 = 0xa80;
const OIR_SCL0_FRC3: u32 = 0xa8c;
const OIR_RES_EN: u32 = 1 << 16;
/// SYSCNT_INT1..6: written every frame by the ISR, so kept out of the trace.
const SYSCNT_INTS: core::ops::Range<u32> = 0x680..0x698;
/// STBCR9 MSTP91: VDC5 channel 0's module stop (CPG +0x438 bit 1).
pub const STBCR9: u32 = 0x438;
pub const STBCR9_VDC50: u8 = 1 << 1;

/// Register reset values that differ from zero (the register tables of
/// §33.1.3, §35.1.3 (Table 35.4) and §36.1.2), as (word, value) per plane.
/// FLM5's FLM_LOOP reset of 1023 is the one that can change a picture: a
/// driver that writes only FLM_LNUM and leaves the loop alone reads a
/// frame taller than 1024 lines in loops.
fn reset_value(plane: usize, word: usize) -> u32 {
    let gr01_oir = matches!(plane, 0 | 1 | OIR_PLANE);
    match word {
        w::FLM3 if gr01_oir => 0x0800_0001,
        w::FLM4 if gr01_oir => 0x0008_0000,
        w::FLM5 => 0x0000_03ff,
        w::FLM6 if gr01_oir => 0x8000_0000,
        w::AB7 => 0x00ff_0000,
        w::BASE if gr01_oir => 0x0000_8080,
        _ => 0,
    }
}

/// GRn_FLM6[31:28], the Renesas driver's VDC5_GR_FORMAT_* order.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PixelFormat {
    Rgb565,
    /// 32 bits per pixel, the top byte unused.
    Rgb888,
    Argb1555,
    Argb4444,
    Argb8888,
    Clut8,
    Clut4,
    Clut1,
    YCbCr422,
    YCbCr444,
    Rgba5551,
    Rgba8888,
    Reserved(u8),
}

impl PixelFormat {
    pub fn from_bits(v: u32) -> PixelFormat {
        use PixelFormat::*;
        match v & 0xf {
            0 => Rgb565,
            1 => Rgb888,
            2 => Argb1555,
            3 => Argb4444,
            4 => Argb8888,
            5 => Clut8,
            6 => Clut4,
            7 => Clut1,
            8 => YCbCr422,
            9 => YCbCr444,
            10 => Rgba5551,
            11 => Rgba8888,
            n => Reserved(n as u8),
        }
    }

    /// Bits per pixel, or 0 for a reserved code.
    pub fn bits_per_pixel(self) -> u32 {
        use PixelFormat::*;
        match self {
            Rgb565 | Argb1555 | Argb4444 | Rgba5551 | YCbCr422 => 16,
            Rgb888 | Argb8888 | Rgba8888 | YCbCr444 => 32,
            Clut8 => 8,
            Clut4 => 4,
            Clut1 => 1,
            Reserved(_) => 0,
        }
    }

    /// Whether pixels carry an alpha of their own (Table 35.17; RGB565 and
    /// RGB888 are alpha 255, CLUT formats take it from the table).
    pub fn has_alpha(self) -> bool {
        use PixelFormat::*;
        !matches!(self, Rgb565 | Rgb888 | YCbCr422 | YCbCr444 | Reserved(_))
    }

    /// Indexed formats, which take CLUT-index chroma key; the rest take
    /// RGB-index key (Table 35.17).
    pub fn indexed(self) -> bool {
        matches!(self, PixelFormat::Clut8 | PixelFormat::Clut4 | PixelFormat::Clut1)
    }
}

/// GRn_AB1[1:0] DISP_SEL: what the plane contributes, inside its area
/// (GRn_AB2/AB3) and outside it - R01UH0403EJ0700 §35.1.6, Table 35.18
/// (p. 35-15). Outside matters as much as inside: a plane's output is the
/// whole panel's at its level, not only its window's.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DisplaySel {
    /// GRn_BASE inside and outside: the whole panel.
    Background,
    /// The layers below inside and outside (the plane is transparent).
    Lower,
    /// This plane inside, GRn_BASE outside: the whole panel is covered.
    Current,
    /// This plane alpha-blended over the layers below inside, the layers
    /// below outside.
    Blend,
}

/// Chroma key (GRn_AB7 CK_ON, §35.1.11/§35.1.12): pixels equal to the key
/// are replaced by `replace` before blending. Indexed formats compare the
/// CLUT index (GRn_CK_KCLUT), the rest the 8-bit-extended R, G and B
/// (GRn_CK_KR/KG/KB); which one is the format's, not a setting.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ChromaKey {
    /// 0x00RRGGBB, for direct-colour formats.
    pub rgb: u32,
    /// The CLUT index, for CLUT8/4/1.
    pub index: u8,
    /// GRn_AB9 as A:R:G:B.
    pub replace: u32,
}

/// One graphics plane that is on the screen: where its pixels are in
/// guest RAM and where they go on the panel.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Layer {
    /// 0..3: GR0..GR3, the stacking order; 4: OIR.
    pub plane: u8,
    /// Guest physical address of the first line read: GRn_FLM2 (GR_BASE)
    /// plus, with FLM1's FLM_SEL = 1, FLM_NUM (FLM3 9:0) frames of FLM_OFF
    /// (FLM4 22:0) bytes (§35.1.2 (1)). Scrolling a ring by moving the
    /// frame number at a vsync moves this.
    pub addr: u32,
    /// Bytes from one line to the next (GRn_FLM3[30:16]).
    pub stride: u32,
    /// Pixels shown a line and lines shown: the read size (FLM6 HW + 1,
    /// FLM5 FLM_LNUM + 1) clipped to the plane's area (AB3 GRC_HW, AB2
    /// GRC_VW).
    pub width: u32,
    pub height: u32,
    pub format: PixelFormat,
    /// GRn_FLM6 RDSWA[12:10], the read byte-swap. The IC-7300 uses 6, under
    /// which RGB565 pixels sit in RAM in plain little-endian order.
    pub swap: u8,
    pub sel: DisplaySel,
    /// Constant alpha in the ARC rectangle, if enabled.
    pub alpha: Option<Alpha>,
    /// The plane's area in panel timing coordinates: horizontal and
    /// vertical start (GRn_AB3/AB2 [26:16]). Subtract the panel's active
    /// origin (a radio fact) to get the pixel position.
    pub h_start: u32,
    pub v_start: u32,
    /// GRn_FLM1 LN_OFF_DIR: each line `stride` bytes *below* the last.
    pub lines_down: bool,
    /// Lines read before the address returns to `addr`: FLM_LOOP + 1 when
    /// GRn_FLM5's FLM_LOOP is less than FLM_LNUM, else `height` (no wrap).
    pub loop_lines: u32,
    /// GRn_FLM6 STA_POS: pixels skipped at the start of each line (the
    /// part of a horizontal offset below one 8-byte read, §35.1.2 (12)).
    pub skip: u32,
    pub key: Option<ChromaKey>,
    /// GRn_AB10/AB11 as A:R:G:B: CLUT1's two colours, and the two alphas
    /// αRGB1555 and RGBα5551 choose between.
    pub clut1: [u32; 2],
    /// GRn_ACALC_MD: the plane's colours are premultiplied by its alpha.
    pub premultiplied: bool,
    /// GR0 and OIR have no per-pixel or rectangle alpha (Table 35.18 notes
    /// 1-2): their pixels are opaque whatever the format says.
    pub opaque: bool,
}

impl Layer {
    /// Distinct lines read: the loop's, or the plane's height.
    pub fn lines(&self) -> u32 {
        self.loop_lines.min(self.height).max(1)
    }

    /// Bytes of one line that are read: the skipped pixels and the shown.
    pub fn line_bytes(&self) -> u32 {
        ((self.skip + self.width) * self.format.bits_per_pixel()).div_ceil(8)
    }

    /// The lowest address read: `addr`, or with decreasing lines the last
    /// line's.
    pub fn base(&self) -> u32 {
        if self.lines_down { self.addr.wrapping_sub(self.stride * (self.lines() - 1)) } else { self.addr }
    }

    /// Bytes the renderer must be able to read from `base()`.
    pub fn span(&self) -> u32 {
        let n = self.stride * (self.lines() - 1) + self.line_bytes();
        // Non-native read swaps can reach the tail of the final bus beat.
        if (self.format.bits_per_pixel() == 16 && self.swap == 6)
            || (self.format.bits_per_pixel() == 32 && self.swap == 4)
            || (self.format == PixelFormat::Clut8 && self.swap == 7) { n } else { n.div_ceil(8) * 8 }
    }

    /// Offset from `base()` of the line shown `ly` lines into the plane.
    pub fn line_offset(&self, ly: u32) -> usize {
        let r = ly % self.lines();
        let r = if self.lines_down { self.lines() - 1 - r } else { r };
        r as usize * self.stride as usize
    }

    /// The plane's pixel `(lx, ly)`, from `line` (its line's bytes, at
    /// `line_offset(ly)`), as A:R:G:B with the alpha it blends with:
    /// Table 35.17's priority - rectangle alpha over chroma key over the
    /// pixel's own.
    pub fn colour(&self, line: &[u8], lx: u32, ly: u32, palette: &[u32]) -> u32 {
        let Px { argb, index } = decode(self.format, self.swap, line, lx + self.skip, palette, self.clut1);
        let mut c = if self.opaque { argb | 0xff00_0000 } else { argb };
        if let Some(a) = self.alpha.filter(|a| a.contains(lx, ly)) {
            return a.apply(c, lx, ly);
        }
        if let Some(k) = self.key {
            let hit = match index {
                Some(i) => i == k.index,
                None => argb & 0xff_ffff == k.rgb,
            };
            if hit {
                c = k.replace;
                // §35.1.11 note: GR0 and OIR need CK_A 255 to use the key.
                if self.opaque { c |= 0xff00_0000; }
            }
        }
        c
    }

    /// `c`, this plane's `colour`, over what the planes below left: as is
    /// when shown alone, blended (§35.1.14) when DISP_SEL 3.
    pub fn over(&self, c: u32, below: u32) -> u32 {
        match self.sel {
            DisplaySel::Blend if self.premultiplied => over_premultiplied(c, below),
            DisplaySel::Blend => over(c, below),
            _ => c | 0xff00_0000,
        }
    }

    /// Whether the GPU compositor's simpler layer (gfx3d compose) shows
    /// this plane exactly: one of the formats it decodes, lines read in
    /// order from `addr` without a loop or a skip, no key, no
    /// premultiplied alpha, and no alpha a GR0/OIR plane would ignore.
    pub fn plain(&self) -> bool {
        use PixelFormat::*;
        matches!(self.format, Rgb565 | Clut8 | Argb4444 | Argb8888 | Rgb888)
            && !self.lines_down && self.loop_lines >= self.height && self.skip == 0
            && self.key.is_none() && !self.premultiplied
            && !(self.opaque && self.format.has_alpha() && self.sel == DisplaySel::Blend)
    }
}

/// A plane whose GRn_BASE reaches the panel: in background mode
/// (DISP_SEL 0) everywhere, and shown alone (DISP_SEL 2) everywhere outside
/// its area (Table 35.18). Either way the colour covers the whole panel at
/// the plane's level, hiding every plane below it; a DISP_SEL 2 plane's
/// picture then goes over its own fill, inside its area. So a fill has no
/// window of its own. (It once had one, clipped to the plane's area, as if
/// the planes below showed elsewhere: hv then showed the companion firmware
/// project's 735 layered screen - four DISP_SEL 2 windows - as a whole picture, where
/// the radio showed GR3_BASE everywhere but GR3's own window.)
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Fill {
    /// 0x00RRGGBB.
    pub colour: u32,
}

/// What the panel shows, bottom first: the planes that are read and
/// either shown or blended (`layers`, each in its window), and the planes
/// whose background colour covers the panel (`fills`). A DISP_SEL 2 plane
/// is in both, its fill under its picture; DISP_SEL 0 only in `fills`,
/// DISP_SEL 3 only in `layers`. Planes that are transparent, or off, are
/// in neither. Index 4 is OIR, there only while the output image
/// generator is on.
///
/// Not modelled: the VIN synthesizer between GR1 and GR2, which GR1's
/// cascade bit (GR1_AB1 GR1_CUS_CON_ON, bit 28) bypasses - the IC-9700's
/// stock firmware and the companion firmware project both set it, and what GR_VIN's registers
/// hold on a radio is unknown, so there is nothing to model it from; the
/// scalers' video below GR0 and GR1 (black here: there is no video input);
/// and the output image generator's own capture path, so OIR, when on, is
/// blended over the synthesizer's output directly.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub struct Scanout {
    pub layers: [Option<Layer>; NUM_PLANES],
    pub fills: [Option<Fill>; NUM_PLANES],
}

impl Scanout {
    /// The topmost layer, the usual answer to "where is the screen".
    pub fn top(&self) -> Option<&Layer> {
        self.layers.iter().rev().flatten().next()
    }

    /// Whether every layer is one the GPU compositor shows exactly
    /// (`Layer::plain`) and the output image generator is off. When not,
    /// hv shows the CPU-composed readback instead.
    pub fn plain(&self) -> bool {
        self.layers.iter().flatten().all(Layer::plain) && self.layers[OIR_PLANE].is_none()
            && self.fills[OIR_PLANE].is_none()
    }

    /// The scanout without what changes from frame to frame in normal use
    /// - frame addresses (a flip or a scroll) and the fading alpha - for
    ///   "did the planes' layout change", which hv logs.
    pub fn shape(&self) -> Scanout {
        let mut s = *self;
        for l in s.layers.iter_mut().flatten() {
            l.addr = 0;
            if let Some(a) = l.alpha.as_mut() { a.value = 0; }
        }
        s
    }
}

impl Scanout {
    /// Whether one plane alone is the whole picture: the topmost layer is
    /// RGB565, read in order from its first line, starts at the panel's
    /// `origin` and covers `size`, and no plane's background colour covers
    /// it from above. Then that plane's memory *is* the screen and can be
    /// read in place; otherwise `compose_rgb565`. A DISP_SEL 2 plane shorter than the panel is never
    /// the screen alone (its GRn_BASE is the rest of it); a full-panel one
    /// is, whatever is below it.
    pub fn single_plane(&self, origin: (u32, u32), size: (u32, u32)) -> Option<&Layer> {
        let l = self.top()?;
        let covers = l.format == PixelFormat::Rgb565 && l.swap == 6 && l.plain()
            && (l.sel != DisplaySel::Blend || l.alpha.is_none()) && (l.h_start, l.v_start) == origin
            && l.width >= size.0 && l.height >= size.1;
        let painted_over = self.fills[l.plane as usize + 1..].iter().any(Option::is_some);
        (covers && !painted_over).then_some(l)
    }

    /// Composite the panel into little-endian RGB565, without palettes.
    pub fn compose_rgb565<'a>(&self, origin: (u32, u32), size: (u32, u32), out: &mut [u8],
                              mem: impl Fn(u32, usize) -> Option<&'a [u8]>) {
        self.compose_rgb565_clut(origin, size, out, mem, |_| &[]);
    }

    /// Composite the panel using each plane's active ARGB8888 palette.
    pub fn compose_rgb565_clut<'a>(&self, origin: (u32, u32), size: (u32, u32), out: &mut [u8],
        mem: impl Fn(u32, usize) -> Option<&'a [u8]>, palette: impl Fn(u8) -> &'a [u32]) {
        self.compose_rgb565_rows(origin, size, 0..size.1 as usize, out, mem, palette);
    }

    /// `compose_rgb565_clut` for panel rows `rows` only, leaving the rest
    /// of `out` (the whole panel) as it was. hv composes the panel a few
    /// rows at a time from its 10 Hz tick: the whole 480x272 panel of
    /// the companion firmware project's four layered windows took about 5 ms at EL2 on the
    /// Pi 4, and EL2 time is time the guest does not run.
    ///
    /// Layer by layer within a row rather than layer by layer within a
    /// pixel, which is the same picture (each plane still paints its
    /// GRn_BASE, then its window, over whatever the planes below left in
    /// the row) with the window and format tests made once a row instead
    /// of once a pixel and plane.
    pub fn compose_rgb565_rows<'a>(&self, origin: (u32, u32), size: (u32, u32), rows: core::ops::Range<usize>,
        out: &mut [u8], mem: impl Fn(u32, usize) -> Option<&'a [u8]>, palette: impl Fn(u8) -> &'a [u32]) {
        let w = size.0 as usize;
        let mut row = [0u32; 2048];
        for y in rows.start..rows.end.min(size.1 as usize) {
            self.compose_row(origin, size, y, &mut row[..w.min(2048)], &mem, &palette);
            let d = y * w * 2;
            for (o, &c) in out[d..d + w * 2].chunks_exact_mut(2).zip(row.iter()) {
                o.copy_from_slice(&crate::vdc5_pixel::rgb565(c).to_le_bytes());
            }
        }
    }

    /// Panel row `y` as A:R:G:B (alpha always 255), bottom plane first.
    pub fn compose_row<'a>(&self, origin: (u32, u32), size: (u32, u32), y: usize, acc: &mut [u32],
        mem: &impl Fn(u32, usize) -> Option<&'a [u8]>, palette: &impl Fn(u8) -> &'a [u32]) {
        let w = acc.len().min(size.0 as usize);
        let acc = &mut acc[..w];
        acc.fill(0xff00_0000);
        for i in 0..NUM_PLANES {
            if let Some(f) = self.fills[i] { acc.fill(0xff00_0000 | f.colour); }
            let Some(l) = self.layers[i] else { continue };
            let ly = y as i64 + origin.1 as i64 - l.v_start as i64;
            if ly < 0 || ly >= l.height as i64 { continue; }
            let ly = ly as u32;
            let Some(src) = mem(l.base(), l.span() as usize) else { continue };
            let Some(line) = src.get(l.line_offset(ly)..) else { continue };
            let pal = palette(i as u8);
            // The row's columns inside the window: lx = x + origin.0 - h_start.
            let dx = origin.0 as i64 - l.h_start as i64;
            let from = (-dx).max(0);
            let to = (l.width as i64 - dx).min(w as i64);
            for x in from..to.max(from) {
                let lx = (x + dx) as u32;
                let c = &mut acc[x as usize];
                *c = l.over(l.colour(line, lx, ly, pal), *c);
            }
        }
    }
}

/// One entry of the VDC5 programming trace: a register write, or a
/// plane's registers reaching the screen at a vsync.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Trace {
    /// `frame`: frames completed before the write.
    Write { frame: u64, offset: u32, size: u8, value: u32 },
    /// The requests (GRn_UPDATE bits) a plane's registers were taken with
    /// at the vsync that ended frame `frame`.
    Latch { frame: u64, plane: u8, bits: u32 },
}

/// Entries the trace keeps: about 170 frames of a stock radio flipping
/// GR2 every frame (FLM2, UPDATE and the latch), enough for a test to see
/// a few seconds of programming.
pub const TRACE_LEN: usize = 512;
const TRACE_LATCH: u32 = 0x8000_0000;

#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 2))]
pub struct Vdc5 {
    irq_base: u32,
    frame_ns: u64,
    regs: RegFile<{ SIZE as usize }>,
    status: [u32; 3],
    enable: [u32; 3],
    /// Frames completed since power-on.
    pub frames: u64,
    driven: [Option<bool>; NUM_IRQS],
    /// Each plane's registers as the panel uses them: copied from the
    /// written ones at the first vsync after an UPDATE request, each by
    /// the request the manual names for it. Until then a write changes
    /// nothing on the screen.
    latched: [[u32; LATCH_WORDS]; NUM_PLANES],
    /// The plane's display registers (P_VEN) have been latched at least
    /// once: until then it is not on the screen. From reset every AB1 reads
    /// 0, background mode, so taken literally the panel would be GRn_BASE
    /// from power-on, before the firmware has set anything up (and the
    /// renderer would never show its test card).
    shown: [bool; NUM_PLANES],
    /// The rectangle alpha each plane's fade (GRn_AB6/AB7) has reached,
    /// and the vsyncs since its last step.
    arc: [u32; NUM_PLANES],
    arc_frames: [u32; NUM_PLANES],
    /// OIR_RES_EN as last taken by OIR_SCL0_UPDATE: the output image
    /// generator, and so GR_OIR, is on the panel.
    oir_on: bool,
    /// The programming trace, a ring: (frame, offset | size << 12, or
    /// TRACE_LATCH | plane << 16, value or bits).
    trace: [(u64, u32, u32); TRACE_LEN],
    traced: u64,
    /// The channel's module is stopped (STBCR9): no picture at all.
    module_stopped: bool,
}

impl Vdc5 {
    /// `irq_base`: the GIC ID of interrupt type 0 (`map::VDC50_IRQ_BASE`).
    /// `frame_hz`: the panel's refresh rate, a radio fact.
    pub fn new(irq_base: u32, frame_hz: u32) -> Vdc5 {
        let mut v = Vdc5 {
            irq_base,
            frame_ns: 1_000_000_000 / frame_hz.max(1) as u64,
            regs: RegFile::new(),
            status: [0; 3],
            enable: [0; 3],
            frames: 0,
            driven: [None; NUM_IRQS],
            latched: [[0; LATCH_WORDS]; NUM_PLANES],
            shown: [false; NUM_PLANES],
            arc: [255; NUM_PLANES],
            arc_frames: [0; NUM_PLANES],
            oir_on: false,
            trace: [(0, 0, 0); TRACE_LEN],
            traced: 0,
            module_stopped: false,
        };
        for (i, p) in BLOCKS.into_iter().enumerate() {
            for k in 0..LATCH_WORDS {
                let r = reset_value(i, k);
                v.regs.set(p + 4 * k as u32, 4, r);
                v.latched[i][k] = r;
            }
        }
        v.regs.set(OIR_SCL0_FRC3, 4, 1);
        v
    }

    /// Banks currently scanned out, latched by P_VEN at vsync.
    pub fn clut_banks(&self) -> [usize; 4] {
        core::array::from_fn(|i| ((self.latched[i][w::CLUT] >> 16) & 1) as usize)
    }

    /// `clut_banks` with OIR's as the fifth.
    pub fn clut_banks5(&self) -> [usize; NUM_PLANES] {
        self.latched.map(|r| ((r[w::CLUT] >> 16) & 1) as usize)
    }

    /// The programming trace, oldest first: the last `TRACE_LEN` register
    /// writes (but the interrupt status and enable registers, which the
    /// ISR writes every frame) and plane latches.
    pub fn trace(&self) -> impl Iterator<Item = Trace> + '_ {
        let n = self.traced.min(TRACE_LEN as u64);
        (self.traced - n..self.traced).map(|i| self.trace_entry(i))
    }

    /// Entries ever traced; entry `i` (0-based) is `trace_entry(i)` while
    /// `i >= traced() - TRACE_LEN`. hv reads the new ones from its tick.
    pub fn traced(&self) -> u64 { self.traced }

    pub fn trace_entry(&self, i: u64) -> Trace {
        let (frame, what, value) = self.trace[(i % TRACE_LEN as u64) as usize];
        if what & TRACE_LATCH != 0 {
            Trace::Latch { frame, plane: (what >> 16 & 0xff) as u8, bits: value }
        } else {
            Trace::Write { frame, offset: what & 0xfff, size: (what >> 12 & 0xf) as u8, value }
        }
    }

    fn record(&mut self, what: u32, value: u32) {
        self.trace[(self.traced % TRACE_LEN as u64) as usize] = (self.frames, what, value);
        self.traced += 1;
    }

    fn bit(i: usize) -> u32 {
        1 << (4 * (i % 8))
    }

    /// The CPG's STBCR9 changed (the SoC calls this on every write).
    pub fn set_module_stopped(&mut self, stopped: bool) {
        self.module_stopped = stopped;
    }

    /// Take plane `i`'s written registers that `bits` (GRn_UPDATE's
    /// requests) cover, as the vsync does. §35.2's notes: FLM_RD, FLM1,
    /// FLM3, FLM4 and FLM5 by IBUS_VEN; FLM2 and FLM6's FORMAT and HW by
    /// IBUS_VEN and P_VEN *together*; AB1..AB11, BASE, CLUT and FLM6's
    /// STA_POS by P_VEN. (RDSWA, UPDATE's, is taken when written.)
    fn latch(&mut self, i: usize, bits: u32) {
        let p = BLOCKS[i];
        let (ibus, pven) = (bits & IBUS_VEN != 0, bits & P_VEN != 0);
        for k in 1..LATCH_WORDS {
            let mask = match k {
                w::FLM2 => if ibus && pven { !0 } else { 0 },
                w::FLM6 => (if ibus && pven { FLM6_BOTH } else { 0 }) | if pven { FLM6_STA_POS } else { 0 },
                w::FLM_RD | w::FLM1 | w::FLM3..=w::FLM5 => if ibus { !0 } else { 0 },
                _ => if pven { !0 } else { 0 },
            };
            let v = self.regs.get(p + 4 * k as u32, 4);
            self.latched[i][k] = (self.latched[i][k] & !mask) | (v & mask);
        }
        if pven {
            self.shown[i] = true;
            // §35.1.10: "First, the value of GR_ARC_DEF is assigned to the
            // α value" - taken here as each time the display registers are.
            self.arc[i] = self.latched[i][w::AB7] >> 16 & 0xff;
            self.arc_frames[i] = 0;
        }
        self.record(TRACE_LATCH | (i as u32) << 16, bits & REQUESTS);
    }

    fn frame_tick(&mut self) {
        // GRn_UPDATE: IBUS_VEN (b0), P_VEN (b4) and UPDATE (b8) ask for the
        // new register values at the next vsync and read 1 until then.
        // Clearing them here is what lets software wait for "applied", and
        // only now do the plane's written registers reach the screen.
        if self.module_stopped { return; }
        for i in 0..NUM_PLANES {
            // The fade steps before this vsync's latch: a newly latched
            // ARC_DEF is the alpha of the frame that starts now.
            self.fade(i);
            // OIR's requests are taken by the output image generator's
            // vsync; with the generator bypassed they stay set, as
            // the companion firmware project found on the IC-9700 (docs/ic9700/DISPLAY.md:
            // "OIR's UPDATE bits do not clear on silicon").
            if i == OIR_PLANE && !self.oir_on { continue; }
            let p = BLOCKS[i];
            let v = self.regs.get(p + GR_UPDATE, 4);
            if v & REQUESTS != 0 {
                self.latch(i, v);
            }
            self.regs.set(p + GR_UPDATE, 4, v & !REQUESTS);
        }
        // The scalers' requests clear at the same vsync. Nothing here models
        // a scaler, so only the "applied" read-back matters - but that is
        // what software waits on: the companion firmware project's LayeredScreen writes 0x2010
        // (VEN_B | VEN_D) to both once, to make GR0/GR1 time their reads from
        // their own windows, and from then on every frame's settle waits for
        // both to read 0 (hal-rza1 vdc5::graphics_sync_latched). Left set,
        // that wait never ends and the panel keeps its first layered frame
        // for ever, which no radio does (icom-emu's QEMU model found the
        // same, in an earlier investigation: the LCD froze on the first frame).
        for r in SCALER_UPDATES {
            let v = self.regs.get(r, 4);
            self.regs.set(r, 4, v & !SCALER_LATCH_BITS);
        }
        // GR_VIN_UPDATE (+0xa00): the video-input blend plane's P_VEN (b4) and UPDATE
        // (b8) latch at the same vsync. Nothing here models video input, so only the
        // read-back matters; left set, a driver that waits on every plane (the OHS
        // M1-589 display module, 11 Dec 2026) times out with "VDC5 latch timeout".
        let v = self.regs.get(GR_VIN_UPDATE, 4);
        self.regs.set(GR_VIN_UPDATE, 4, v & !0x110);
        for r in 0..3 {
            self.status[r] |= FRAME_EVENTS[r];
        }
    }

    /// One vsync of plane `i`'s rectangle fade (§35.1.10, Figure 35.11):
    /// every GR_ARC_RATE + 1 vsyncs, GR_ARC_COEF added (ARC_MODE 0) or
    /// subtracted, held at 0 and 255.
    fn fade(&mut self, i: usize) {
        let r = &self.latched[i];
        if !self.shown[i] || r[w::AB1] & (1 << 12) == 0 { return; }
        let ab6 = r[w::AB6];
        let (sub, coef, rate) = (ab6 & (1 << 24) != 0, ab6 >> 16 & 0xff, ab6 & 0xff);
        self.arc_frames[i] += 1;
        if self.arc_frames[i] > rate {
            self.arc_frames[i] = 0;
            self.arc[i] = if sub { self.arc[i].saturating_sub(coef) } else { (self.arc[i] + coef).min(255) };
        }
    }

    /// GRn_MON ARC_ST: the fade is still moving (its alpha is neither 0
    /// nor 255).
    fn arc_running(&self, i: usize) -> bool {
        self.shown[i] && self.latched[i][w::AB1] & (1 << 12) != 0 && !matches!(self.arc[i], 0 | 255)
    }

    /// Where the panel's image comes from, decoded from the latched
    /// registers. Nothing while the module is stopped.
    pub fn scanout(&self) -> Scanout {
        let mut s = Scanout::default();
        if self.module_stopped {
            return s;
        }
        for i in 0..NUM_PLANES {
            if !self.shown[i] || (i == OIR_PLANE && !self.oir_on) {
                continue;
            }
            let r = &self.latched[i];
            let ab1 = r[w::AB1];
            let sel = match ab1 & 3 {
                0 => DisplaySel::Background,
                1 => DisplaySel::Lower,
                2 => DisplaySel::Current,
                _ => DisplaySel::Blend,
            };
            let (flm1, flm3, flm5, flm6) = (r[w::FLM1], r[w::FLM3], r[w::FLM5], r[w::FLM6]);
            // §35.2.3: FLM_SEL 1 reads frame FLM_NUM. On GR2 and GR3, 0 and
            // 2 are both frame 0; GR0/GR1's other values hand the choice to
            // the scaler's video, which is not modelled - frame 0 too.
            let frame = if flm1 >> 8 & 3 == 1 { flm3 & 0x3ff } else { 0 };
            let read_h = (flm5 >> 16 & 0x7ff) + 1;
            let flm_loop = (flm5 & 0x7ff) + 1;
            let (ab2, ab3) = (r[w::AB2], r[w::AB3]);
            let (h_start, v_start) = (ab3 >> 16 & 0x7ff, ab2 >> 16 & 0x7ff);
            let height = read_h.min(ab2 & 0x7ff);
            // GR0 and OIR: no rectangle alpha and no per-pixel alpha (Table
            // 35.18 notes 1 and 2), and the key's alpha must be 255.
            let opaque = matches!(i, 0 | OIR_PLANE);
            let arc_on = !opaque && ab1 & (1 << 12) != 0;
            let l = Layer {
                plane: i as u8,
                addr: r[w::FLM2].wrapping_add(frame.wrapping_mul(r[w::FLM4] & 0x7f_ffff)),
                stride: (flm3 >> 16) & 0x7fff,
                width: ((flm6 >> 16) & 0x7ff).wrapping_add(1).min(ab3 & 0x7ff),
                height,
                format: PixelFormat::from_bits(flm6 >> 28),
                swap: ((flm6 >> 10) & 7) as u8,
                sel,
                alpha: arc_on.then(|| Alpha {
                    value: self.arc[i] as u8,
                    multiply: ab1 & (1 << 15) != 0,
                    x: (r[w::AB5] >> 16 & 0x7ff) as i32 - h_start as i32,
                    y: (r[w::AB4] >> 16 & 0x7ff) as i32 - v_start as i32,
                    w: r[w::AB5] & 0x7ff,
                    h: r[w::AB4] & 0x7ff,
                }),
                h_start,
                v_start,
                lines_down: flm1 & (1 << 16) != 0,
                loop_lines: if flm_loop < read_h { flm_loop } else { height },
                skip: flm6 & FLM6_STA_POS,
                // Table 35.18: with ARC on the key is "don't care".
                key: (r[w::AB7] & 1 != 0 && !arc_on).then(|| {
                    let k = r[w::AB8];
                    ChromaKey {
                        rgb: (k & 0xff) << 16 | (k >> 16 & 0xff) << 8 | (k >> 8 & 0xff),
                        index: (k >> 24) as u8,
                        replace: agbr_to_argb(r[w::AB9]),
                    }
                }),
                clut1: [agbr_to_argb(r[w::AB10]), agbr_to_argb(r[w::AB11])],
                // ACALC_MD with ARC on is "setting prohibited" without ARC_MUL.
                premultiplied: !opaque && ab1 & (1 << 14) != 0 && (!arc_on || ab1 & (1 << 15) != 0),
                opaque,
            };
            let read_on = r[w::FLM_RD] & 1 != 0;
            if read_on && matches!(sel, DisplaySel::Current | DisplaySel::Blend) && l.addr != 0 && l.stride != 0
                && l.width > 0 && l.height > 0 && l.format.bits_per_pixel() != 0 {
                s.layers[i] = Some(l);
            }
            // Background mode, and shown-alone mode outside the plane's
            // area, paint GRn_BASE over every plane below, read or not and
            // whatever the area (Table 35.18). A DISP_SEL 2 plane that is
            // not being read still covers the panel: its own area is left
            // to the fill too, as nothing better is known of it.
            if matches!(sel, DisplaySel::Background | DisplaySel::Current) {
                let base = r[w::BASE];
                let (g, b, r) = ((base >> 16) & 0xff, (base >> 8) & 0xff, base & 0xff);
                s.fills[i] = Some(Fill { colour: r << 16 | g << 8 | b });
            }
        }
        s
    }
}

impl Device for Vdc5 {
    fn name(&self) -> &'static str {
        "vdc5"
    }

    fn read(&mut self, ctx: &Ctx, offset: u32, size: u8) -> u32 {
        // The output controller's current line (+0x3d4, bits 26:16) runs from 0 to the vertical
        // total in SC0_SCL0_FRC4 (+0x110, bits 26:16) once a frame. It read back stored
        // (zero) until 10 Dec 2026, so the OHS M1 display module, which waits for that counter
        // to wrap three times at 25..100 Hz before it takes the screen over, refused on hv
        // with "VDC5 scan stopped" although silicon scans throughout.
        if size == 4 && offset == OUT_LINE {
            let total = ((self.regs.get(FRC4, 4) >> 16) & 0x7ff) as u64;
            let phase = ctx.now_ns % self.frame_ns;
            let line = (phase * (total + 1) / self.frame_ns).min(total) as u32;
            return (self.regs.get(OUT_LINE, 4) & !(0x7ff << 16) & !1) | (line << 16) | self.arc_running(3) as u32;
        }
        if size == 4
            && let Some(&(i, _)) = MON.iter().find(|m| m.1 == offset) {
            return self.arc_running(i) as u32;
        }
        if size == 4 && (SYSCNT_INT1..SYSCNT_INT1 + 12).contains(&offset) {
            return self.status[((offset - SYSCNT_INT1) / 4) as usize];
        }
        if size == 4 && (SYSCNT_INT4..SYSCNT_INT4 + 12).contains(&offset) {
            return self.enable[((offset - SYSCNT_INT4) / 4) as usize];
        }
        // SYSCNT_CLUT is a read-only halfword at +0x69a (§38.2.8: GRn's bank
        // in bit 4n, OIR's in bit 14). Support byte, halfword and
        // containing-word accesses without leaking pending banks.
        if offset < 0x69c && offset + size as u32 > 0x69a {
            let banks = self.clut_banks5();
            let active = banks.iter().enumerate().fold(0u32, |v, (i, b)| v | (*b as u32) << (16 + if i == OIR_PLANE { 14 } else { i * 4 }));
            let word = (self.regs.get(0x698, 4) & 0x0000_ffff) | active;
            return (word >> ((offset - 0x698) * 8)) & (u32::MAX >> (32 - size as u32 * 8));
        }
        self.regs.get(offset, size)
    }

    fn write(&mut self, _ctx: &Ctx, offset: u32, size: u8, value: u32) {
        if size == 4 && (SYSCNT_INT1..SYSCNT_INT1 + 12).contains(&offset) {
            self.status[((offset - SYSCNT_INT1) / 4) as usize] &= value;
            return;
        }
        if size == 4 && (SYSCNT_INT4..SYSCNT_INT4 + 12).contains(&offset) {
            self.enable[((offset - SYSCNT_INT4) / 4) as usize] = value;
            return;
        }
        if !SYSCNT_INTS.contains(&offset) {
            self.record((offset & 0xfff) | (size as u32 & 0xf) << 12, value);
        }
        // GRn_UPDATE's bits are R/WC1 (§35.2.1): a 1 requests, a 0 leaves
        // a request made earlier pending, so a driver may ask for IBUS_VEN
        // and P_VEN in separate writes. (A plain store here dropped the
        // first request, which a driver writing them apart would never see
        // taken.)
        if size == 4 && BLOCKS.iter().any(|&p| p + GR_UPDATE == offset) {
            let pending = self.regs.get(offset, 4) & REQUESTS;
            self.regs.set(offset, 4, pending | (value & REQUESTS));
        } else {
            self.regs.set(offset, size, value);
        }
        if size == 4 {
            // GRn_UPDATE's UPDATE bit takes RDSWA at once (§35.2.8's note,
            // §35.2.1: "registers are updated", where the other two bits
            // say "at the rising edge of the Vsync"). The bit still reads 1
            // until the vsync, with the others.
            if let Some(i) = BLOCKS.iter().position(|&p| p + GR_UPDATE == offset)
                && value & UPDATE != 0 && (i != OIR_PLANE || self.oir_on) {
                let v = self.regs.get(BLOCKS[i] + GR_FLM6, 4);
                let l = &mut self.latched[i][w::FLM6];
                *l = (*l & !FLM6_RDSWA) | (v & FLM6_RDSWA);
            }
            if offset == OIR_SCL0_UPDATE && value & UPDATE != 0 {
                self.oir_on = self.regs.get(OIR_SCL0_FRC3, 4) & OIR_RES_EN != 0;
            }
        }
    }

    fn update(&mut self, ctx: &Ctx, io: &mut Io) {
        // Frames are counted from guest time, not ticked, so a late update
        // catches up in one step (the events are latches: two missed frames
        // look the same as one, as they would to the ISR on silicon).
        let due = ctx.now_ns / self.frame_ns;
        if due > self.frames {
            self.frames = due;
            self.frame_tick();
        }
        for i in 0..NUM_IRQS {
            let r = if i < 8 { 0 } else if i < 16 { 1 } else { 2 };
            let level = self.status[r] & self.enable[r] & Self::bit(i) != 0;
            if self.driven[i] != Some(level) {
                self.driven[i] = Some(level);
                io.irq.set_level(self.irq_base + i as u32, level);
            }
        }
    }

    fn next_event_ns(&self) -> Option<u64> {
        Some((self.frames + 1) * self.frame_ns)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hv_core::mmio::testkit::{Irqs, Ram};

    const GR3_VLINE: u32 = 75 + 3;

    fn upd(v: &mut Vdc5, now: u64, irq: &mut Irqs) {
        let mut ram = Ram::new(0, 0);
        v.update(&Ctx { now_ns: now }, &mut Io { irq, mem: &mut ram });
    }

    #[test]
    fn gr2_gr3_clut_banks_latch_at_vsync_and_cpu_sees_only_inactive_bank() {
        let mut v = Vdc5::new(75, 60);
        let mut clut = Clut::default();
        let t = Ctx::default();
        for plane in [2, 3] {
            let off = plane as u32 * 0x400;
            clut.port(v.clut_banks()).write(&t, off, 4, 0x8012_3456 + plane as u32);
            clut.port(v.clut_banks()).write(&t, off + 0x3fc, 4, 0xffab_cdef);
            assert_eq!(clut.colors(plane, 0)[0], 0);
            assert_eq!(clut.colors(plane, 1)[255], 0xffab_cdef);
            v.write(&t, PLANES[plane as usize] + 0x50, 4, 1 << 16);
        }
        frame(&mut v);
        assert_eq!(v.clut_banks(), [0; 4], "bank write alone must not latch");
        // UPDATE (b8) alone takes RDSWA only, not the table select.
        for plane in [2, 3] { v.write(&t, PLANES[plane] + GR_UPDATE, 4, UPDATE); }
        frame(&mut v);
        assert_eq!(v.clut_banks(), [0; 4], "GRn_CLUT is P_VEN's (§35.2.21's note)");
        for plane in [2, 3] { v.write(&t, PLANES[plane] + GR_UPDATE, 4, P_VEN); }
        let n = v.next_event_ns().unwrap();
        upd(&mut v, n-1, &mut Irqs::default());
        assert_eq!(v.read(&t, 0x69a, 2), 0);
        upd(&mut v, n, &mut Irqs::default());
        assert_eq!(v.clut_banks(), [0, 0, 1, 1]);
        assert_eq!(v.read(&t, 0x69a, 2), 0x1100);
        assert_eq!(v.read(&t, 0x69b, 1), 0x11);
        assert_eq!(v.read(&t, 0x698, 4), 0x1100_0000);
        v.write(&t, 0x69a, 2, 0xffff);
        assert_eq!(v.read(&t, 0x69a, 2), 0x1100, "status is read-only");
        for plane in [2, 3] {
            let off = plane as u32 * 0x400;
            assert_eq!(clut.port(v.clut_banks()).read(&t, off, 4), 0);
            clut.port(v.clut_banks()).write(&t, off, 2, 0xcafe);
            clut.port(v.clut_banks()).write(&t, off+2, 1, 0xaa);
            assert_eq!(clut.colors(plane, 0)[0], 0x00aa_cafe);
            assert_eq!(clut.colors(plane, 1)[0], 0x8012_3456 + plane as u32);
            v.write(&t, PLANES[plane as usize] + 0x50, 4, 0);
            v.write(&t, PLANES[plane as usize], 4, 0x10);
        }
        frame(&mut v);
        assert_eq!(v.clut_banks(), [0; 4]);
        assert_eq!(v.read(&t, 0x69a, 2), 0);
        assert_eq!(clut.port(v.clut_banks()).read(&t, 0x800, 4), 0x8012_3458);
    }

    #[test]
    fn vline_interrupt_once_per_frame_and_the_isr_ack_sequence() {
        let mut v = Vdc5::new(75, 60);
        let mut irq = Irqs::default();
        let t = Ctx::default();
        upd(&mut v, 0, &mut irq);
        // The driver enables GR3 VLINE (type 3, bit 12 of SYSCNT_INT4).
        v.write(&t, SYSCNT_INT4, 4, 0x1000);
        upd(&mut v, 1, &mut irq);
        assert!(!irq.high(GR3_VLINE), "nothing before the first frame");
        let next = v.next_event_ns().unwrap();
        assert_eq!(next, 16_666_666);
        upd(&mut v, next, &mut irq);
        assert!(irq.high(GR3_VLINE));
        assert!(!irq.high(75 + 1), "S0_LO_VSYNC latched but not enabled");
        assert_ne!(v.read(&t, SYSCNT_INT1, 4) & 0x10, 0);
        // Renesas' ISR: INT1 = enable & ~bit, then INT1 = enable. The
        // second store must not set anything back.
        let en = v.read(&t, SYSCNT_INT4, 4);
        v.write(&t, SYSCNT_INT1, 4, en & !0x1000);
        v.write(&t, SYSCNT_INT1, 4, en);
        upd(&mut v, next + 1, &mut irq);
        assert!(!irq.high(GR3_VLINE));
        assert_eq!(v.read(&t, SYSCNT_INT1, 4) & 0x1000, 0);
        // And the next frame brings it back.
        let n2 = v.next_event_ns().unwrap();
        assert_eq!(n2, 2 * 16_666_666);
        upd(&mut v, n2, &mut irq);
        assert!(irq.high(GR3_VLINE));
        // OIR VLINE is type 19: SYSCNT_INT3 / INT6 bit 12, GIC 94.
        v.write(&t, SYSCNT_INT4 + 8, 4, 0x1000);
        upd(&mut v, n2, &mut irq);
        assert!(irq.high(75 + 19));
    }

    #[test]
    fn update_bits_clear_at_the_next_vsync() {
        let mut v = Vdc5::new(75, 60);
        let mut irq = Irqs::default();
        let t = Ctx::default();
        // gfx.c's flip: rewrite FLM2, then IBUS_VEN; poll until it clears.
        v.write(&t, 0x380 + GR_UPDATE, 4, 0x11);
        assert_eq!(v.read(&t, 0x380, 4), 0x11);
        let n = v.next_event_ns().unwrap();
        upd(&mut v, n, &mut irq);
        assert_eq!(v.read(&t, 0x380, 4), 0);
    }

    #[test]
    fn the_scalers_update_requests_clear_at_the_next_vsync_too() {
        // The companion firmware project's graphics_sync: SCn_SCL0_UPDATE = VEN_B | VEN_D on
        // both scalers, then a wait for both to read 0 before each frame.
        let mut v = Vdc5::new(75, 60);
        let mut irq = Irqs::default();
        let t = Ctx::default();
        for r in SCALER_UPDATES {
            v.write(&t, r, 4, 0x2010);
            assert_eq!(v.read(&t, r, 4), 0x2010, "pending until a vsync");
        }
        let n = v.next_event_ns().unwrap();
        upd(&mut v, n - 1, &mut irq);
        assert_eq!(v.read(&t, SCALER_UPDATES[0], 4), 0x2010, "not before it");
        upd(&mut v, n, &mut irq);
        for r in SCALER_UPDATES {
            assert_eq!(v.read(&t, r, 4), 0, "taken at the vsync");
        }
        // Every request bit clears; anything else in the word is left alone.
        v.write(&t, SCALER_UPDATES[1], 4, 0x0001_3111);
        let n = v.next_event_ns().unwrap();
        upd(&mut v, n, &mut irq);
        assert_eq!(v.read(&t, SCALER_UPDATES[1], 4), 0x0001_0000);
    }
    /// One RGB565 window on `plane`: `rows` lines of the panel from panel
    /// row `top`, read from `addr`, shown CURRENT, latched.
    fn window(v: &mut Vdc5, plane: usize, addr: u32, top: u32, rows: u32) {
        let (t, p) = (Ctx::default(), PLANES[plane]);
        v.write(&t, p + GR_FLM_RD, 4, 1);
        v.write(&t, p + GR_FLM2, 4, addr);
        v.write(&t, p + GR_FLM3, 4, 960 << 16);
        v.write(&t, p + GR_FLM5, 4, (rows - 1) << 16 | 0x7ff);
        v.write(&t, p + GR_FLM6, 4, 479 << 16 | 0x1800);
        v.write(&t, p + GR_AB1, 4, 2);
        v.write(&t, p + GR_AB2, 4, (12 + top) << 16 | rows);
        v.write(&t, p + GR_AB3, 4, 35 << 16 | 480);
        v.write(&t, p + GR_UPDATE, 4, 0x111);
    }
    fn frame(v: &mut Vdc5) {
        let mut irq = Irqs::default();
        let n = v.next_event_ns().unwrap();
        upd(v, n, &mut irq);
    }
    /// Guest RAM at 0x2000_0000 where every pixel of the buffer at
    /// `base + k * 0x10_0000` is `0x1000 * k + row` (a buffer and row tag).
    fn tagged_ram() -> Vec<u8> {
        let mut m = vec![0u8; 0x40_0000];
        for k in 0..4usize {
            for row in 0..272usize {
                let px = (0x1000 * k as u16 + row as u16).to_le_bytes();
                for x in 0..480 {
                    let o = k * 0x10_0000 + row * 960 + x * 2;
                    m[o..o + 2].copy_from_slice(&px);
                }
            }
        }
        m
    }
    fn compose(v: &Vdc5, m: &[u8]) -> Vec<u16> {
        let mut out = vec![0xaau8; 480 * 272 * 2];
        v.scanout().compose_rgb565((35, 12), (480, 272), &mut out, |a, n| {
            let o = a.checked_sub(0x2000_0000)? as usize;
            m.get(o..o + n)
        });
        out.chunks_exact(2).map(|b| u16::from_le_bytes([b[0], b[1]])).collect()
    }
    /// A plane's GRn_AB1 (DISP_SEL and, on GR1, the cascade bit) and its
    /// GRn_BASE (G 23:16, B 15:8, R 7:0), latched at the next vsync.
    fn mode(v: &mut Vdc5, plane: usize, ab1: u32, base: u32) {
        let (t, p) = (Ctx::default(), PLANES[plane]);
        v.write(&t, p + GR_AB1, 4, ab1);
        v.write(&t, p + GR_BASE, 4, base);
        v.write(&t, p + GR_UPDATE, 4, 0x111);
    }
    /// GRn_BASE values and the RGB565 pixels they come out as.
    const RED: (u32, u16) = (0x0000_00ff, 0xf800);
    const BLUE: (u32, u16) = (0x0000_ff00, 0x001f);
    const GREEN: (u32, u16) = (0x00ff_0000, 0x07e0);
    const WHITE: (u32, u16) = (0x00ff_ffff, 0xffff);
    /// GR1_AB1 GR1_CUS_CON_ON: GR0 directly beneath GR1, as the IC-9700's
    /// stock firmware and the companion firmware project set it.
    const CASCADE: u32 = 0x1000_0000;
    /// The companion firmware project's 735 layered main page (build
    /// 0334b02, firmware-ic9700 scanout::layered, hal-rza1 vdc5::window_writes): the
    /// panel at (35, 12), the UI split at row 164 (ui::screen::SPLIT), the
    /// waterfall ring's 108 rows in two parts - GR0 from ring row 100 for 70
    /// rows, GR1 its wrap from ring row 0 for 38 - from the ring at buffer 2,
    /// the upper UI (GR2) and the lower sheet from row 232 (GR3) from frame
    /// buffer 1. Each plane's DISP_SEL as `sel`, GR1 with its cascade bit,
    /// each GRn_BASE a different colour (GR3's red).
    fn ohs_layered(v: &mut Vdc5, sel: [u32; 4]) {
        window(v, 0, 0x2020_0000 + 100 * 960, 164, 70);
        window(v, 1, 0x2020_0000, 234, 38);
        window(v, 2, 0x2010_0000, 0, 164);
        window(v, 3, 0x2010_0000 + 232 * 960, 232, 40);
        mode(v, 0, sel[0], BLUE.0);
        mode(v, 1, CASCADE | sel[1], GREEN.0);
        mode(v, 2, sel[2], WHITE.0);
        mode(v, 3, sel[3], RED.0);
        frame(v);
    }
    #[test]
    fn the_735_layered_planes_shown_alone_leave_gr3s_base_colour_everywhere_but_its_window() {
        // As the companion firmware project's 735 build sets them: all four DISP_SEL 2. Table
        // 35.18: GR3, on top, shows its sheet inside its window and GR3_BASE
        // outside, so nothing of GR0..GR2 reaches the panel - the radio's
        // screen was red-on-nothing (or whatever GR3_BASE held) apart from
        // the sheet, where hv had drawn the whole picture.
        let mut v = Vdc5::new(75, 60);
        let m = tagged_ram();
        ohs_layered(&mut v, [2, 2, 2, 2]);
        let s = v.scanout();
        assert!(s.single_plane((35, 12), (480, 272)).is_none(), "GR3 is shorter than the panel");
        let px = compose(&v, &m);
        for y in 0..272 {
            for x in 0..480 {
                let want = if y >= 232 { 0x1000 + y as u16 } else { RED.1 };
                assert_eq!(px[y * 480 + x], want, "({x}, {y})");
            }
        }
    }
    #[test]
    fn composing_the_panel_a_few_rows_at_a_time_draws_the_same_picture() {
        // hv composes the companion firmware project's layered screen in slices from its tick
        // (compose_rgb565_rows); pieces of any size must add up to the
        // whole, and a slice must leave every row outside it alone.
        let mut v = Vdc5::new(75, 60);
        let m = tagged_ram();
        ohs_layered(&mut v, [2, 3, 3, 3]);
        let whole = compose(&v, &m);
        let mem = |a: u32, n: usize| { let o = a.checked_sub(0x2000_0000)? as usize; m.get(o..o + n) };
        for step in [1, 7, 50, 272] {
            let mut out = vec![0xaau8; 480 * 272 * 2];
            for r0 in (0..272).step_by(step) {
                v.scanout().compose_rgb565_rows((35, 12), (480, 272), r0..r0 + step, &mut out, mem, |_| &[]);
                if r0 + step < 272 {
                    assert_eq!(out[(r0 + step) * 960], 0xaa, "step {step}: row {} drawn early", r0 + step);
                }
            }
            let px: Vec<u16> = out.chunks_exact(2).map(|b| u16::from_le_bytes([b[0], b[1]])).collect();
            assert!(px == whole, "step {step}");
        }
    }
    #[test]
    fn the_735_layered_planes_blended_read_back_as_one_picture() {
        // The fix on the firmware side: GR0 shown alone at the bottom, the
        // three above it blended (DISP_SEL 3: RGB565 has alpha 255, so
        // opaque inside, the layers below outside). The four windows tile
        // the panel and GR0's base colour is never seen.
        let mut v = Vdc5::new(75, 60);
        let m = tagged_ram();
        ohs_layered(&mut v, [2, 3, 3, 3]);
        assert!(v.scanout().single_plane((35, 12), (480, 272)).is_none(), "no plane alone is the screen");
        let px = compose(&v, &m);
        for y in 0..272usize {
            let want = match y {
                0..164 => 0x1000 + y as u16,           // GR2: buffer 1, the upper UI
                164..232 => 0x2000 + 100 + (y as u16 - 164), // GR0: the ring from row 100
                _ => 0x1000 + y as u16,                // GR3: buffer 1's lower sheet, over GR1
            };
            for x in 0..480 {
                assert_eq!(px[y * 480 + x], want, "({x}, {y})");
            }
        }
        // GR1, the ring's wrap, shows where GR3 leaves it: a shorter sheet.
        let t = Ctx::default();
        v.write(&t, PLANES[3] + GR_AB2, 4, (12 + 250) << 16 | 22);
        v.write(&t, PLANES[3] + GR_FLM5, 4, 21 << 16 | 0x7ff);
        v.write(&t, PLANES[3] + GR_UPDATE, 4, 0x111);
        frame(&mut v);
        let px = compose(&v, &m);
        assert_eq!(px[240 * 480], 0x2000 + 6, "GR1: ring row 6 at panel row 240");
        // The swap: GR2 and GR3 move to buffer 3, which takes effect only
        // once latched - and then the read-back follows it, as the panel would.
        let (gr2, gr3) = (PLANES[2], PLANES[3]);
        v.write(&t, gr2 + GR_FLM2, 4, 0x2030_0000);
        v.write(&t, gr3 + GR_FLM2, 4, 0x2030_0000 + 232 * 960);
        v.write(&t, gr2 + GR_UPDATE, 4, 0x111);
        v.write(&t, gr3 + GR_UPDATE, 4, 0x111);
        assert_eq!(compose(&v, &m)[0], 0x1000, "not before the vsync");
        frame(&mut v);
        let px = compose(&v, &m);
        assert_eq!((px[0], px[271 * 480]), (0x3000, 0x3000 + 253));
        assert_eq!(px[164 * 480], 0x2000 + 100, "the ring stays");
    }
    #[test]
    fn the_stock_ic9700_hand_over_state_is_gr2s_picture_alone() {
        // notes/ic9700-silicon.md, VDC5 at the hand-over: GR2 reading and
        // blended over the full panel, GR0 in background mode, GR1 0x1000_0001
        // (cascade, transparent), GR3 transparent. GR0's base colour is
        // under GR2 everywhere.
        let mut v = Vdc5::new(75, 60);
        let m = tagged_ram();
        window(&mut v, 2, 0x2010_0000, 0, 272);
        mode(&mut v, 0, 0, BLUE.0);
        mode(&mut v, 1, CASCADE | 1, GREEN.0);
        mode(&mut v, 2, 3, WHITE.0);
        mode(&mut v, 3, 1, RED.0);
        frame(&mut v);
        let s = v.scanout();
        assert_eq!(s.single_plane((35, 12), (480, 272)).map(|l| l.addr), Some(0x2010_0000));
        let px = compose(&v, &m);
        for y in 0..272 {
            assert!(px[y * 480..(y + 1) * 480].iter().all(|&p| p == 0x1000 + y as u16), "row {y}");
        }
    }
    #[test]
    fn openhamshacks_full_frame_plane_is_the_screen_alone() {
        // scanout::full: GR2 shown alone (DISP_SEL 2) over the whole
        // panel, the other three transparent (GR1 with its cascade bit).
        // Its base colour is outside an area that is the panel: never seen.
        let mut v = Vdc5::new(75, 60);
        let m = tagged_ram();
        window(&mut v, 2, 0x2010_0000, 0, 272);
        mode(&mut v, 0, 1, BLUE.0);
        mode(&mut v, 1, CASCADE | 1, GREEN.0);
        mode(&mut v, 2, 2, WHITE.0);
        mode(&mut v, 3, 1, RED.0);
        frame(&mut v);
        assert_eq!(v.scanout().single_plane((35, 12), (480, 272)).map(|l| l.addr), Some(0x2010_0000));
        let px = compose(&v, &m);
        for y in 0..272 {
            assert!(px[y * 480..(y + 1) * 480].iter().all(|&p| p == 0x1000 + y as u16), "row {y}");
        }
    }
    #[test]
    fn a_plane_shown_alone_paints_its_base_colour_outside_its_window() {
        // GR2 blended over the whole panel; GR3 a 200x100 window at (10,
        // 20), shown alone: its picture inside, GR3_BASE - not GR2 - outside.
        let mut v = Vdc5::new(75, 60);
        let m = tagged_ram();
        let t = Ctx::default();
        window(&mut v, 2, 0x2010_0000, 0, 272);
        mode(&mut v, 2, 3, WHITE.0);
        window(&mut v, 3, 0x2020_0000, 20, 100);
        v.write(&t, PLANES[3] + GR_FLM6, 4, 199 << 16 | 0x1800);
        v.write(&t, PLANES[3] + GR_AB3, 4, (35 + 10) << 16 | 200);
        mode(&mut v, 3, 2, RED.0);
        frame(&mut v);
        assert!(v.scanout().single_plane((35, 12), (480, 272)).is_none());
        let px = compose(&v, &m);
        let at = |x: usize, y: usize| px[y * 480 + x];
        assert_eq!(at(10, 20), 0x2000, "GR3 inside its window");
        assert_eq!(at(209, 119), 0x2000 + 99);
        for (x, y) in [(0, 0), (9, 20), (210, 20), (10, 19), (10, 120), (479, 271)] {
            assert_eq!(at(x, y), RED.1, "({x}, {y}): GR3_BASE outside, GR2 hidden");
        }
        // Blended instead, the same window shows GR2 outside it.
        mode(&mut v, 3, 3, RED.0);
        frame(&mut v);
        let px = compose(&v, &m);
        assert_eq!(px[20 * 480 + 10], 0x2000);
        assert_eq!(px[20 * 480 + 9], 0x1000 + 20, "GR2 outside");
        assert_eq!(px[271 * 480 + 479], 0x1000 + 271);
        // Background mode covers the whole panel, inside the area and out,
        // even an empty one.
        v.write(&t, PLANES[3] + GR_AB2, 4, 0);
        mode(&mut v, 3, 0, BLUE.0);
        frame(&mut v);
        assert!(compose(&v, &m).iter().all(|&p| p == BLUE.1));
        assert!(v.scanout().single_plane((35, 12), (480, 272)).is_none());
    }
    #[test]
    fn compose_leaves_gaps_black_and_clips_to_the_panel() {
        let mut v = Vdc5::new(75, 60);
        let m = tagged_ram();
        let t = Ctx::default();
        // GR2 blended: the upper 100 rows only; the rest has no plane.
        window(&mut v, 2, 0x2000_0000, 0, 100);
        mode(&mut v, 2, 3, WHITE.0);
        // GR0 blended (nothing below it but black): 120 lines starting 10
        // rows above the panel and 10 pixels left of it, so it is clipped
        // on the top and left, and its right edge stops 10 pixels short of
        // the panel's.
        window(&mut v, 0, 0x2010_0000, 0, 120);
        v.write(&t, PLANES[0] + GR_AB2, 4, 2 << 16 | 120);
        v.write(&t, PLANES[0] + GR_AB3, 4, 25 << 16 | 480);
        mode(&mut v, 0, 3, WHITE.0);
        frame(&mut v);
        assert!(v.scanout().single_plane((35, 12), (480, 272)).is_none());
        let px = compose(&v, &m);
        let at = |x: usize, y: usize| px[y * 480 + x];
        assert_eq!(at(0, 0), 0x0000, "GR2 covers GR0 above row 100");
        assert_eq!(at(5, 60), 60);
        assert_eq!(at(0, 105), 0x1000 + 115, "GR0 below GR2: its row 115, shifted up 10");
        assert_eq!(at(469, 105), 0x1000 + 115);
        assert_eq!(at(470, 105), 0, "past GR0's right edge");
        assert_eq!(at(5, 110), 0, "past GR0's last line");
        assert_eq!(at(5, 150), 0, "no plane: black");
        assert_eq!(at(479, 271), 0);
    }
    #[test]
    fn a_full_screen_plane_is_read_in_place() {
        let mut v = Vdc5::new(75, 60);
        window(&mut v, 2, 0x2000_0000, 0, 272);
        frame(&mut v);
        let s = v.scanout();
        assert_eq!(s.single_plane((35, 12), (480, 272)).map(|l| l.addr), Some(0x2000_0000));
        // A background-mode plane above it means it is no longer the whole
        // picture, however small its area.
        let t = Ctx::default();
        v.write(&t, PLANES[3] + GR_AB1, 4, 0);
        v.write(&t, PLANES[3] + GR_AB2, 4, 12 << 16 | 10);
        v.write(&t, PLANES[3] + GR_AB3, 4, 35 << 16 | 10);
        v.write(&t, PLANES[3] + GR_UPDATE, 4, 0x111);
        frame(&mut v);
        assert!(v.scanout().single_plane((35, 12), (480, 272)).is_none());
        // Nor does a plane shown alone above it in a shorter window.
        window(&mut v, 3, 0x2010_0000, 0, 271);
        frame(&mut v);
        assert!(v.scanout().single_plane((35, 12), (480, 272)).is_none());
    }
    #[test]
    fn scanout_describes_the_ic7300_ui_plane() {
        // The registers as icom-emu read them after boot
        // (notes/display-vdc5.md): GR2 is the UI, GR3 configured but
        // transparent, GR0/GR1 off.
        let mut v = Vdc5::new(75, 60);
        let t = Ctx::default();
        let gr2 = 0x300;
        v.write(&t, gr2 + GR_FLM_RD, 4, 1);
        v.write(&t, gr2 + GR_FLM2, 4, 0x2097_4fe0);
        v.write(&t, gr2 + GR_FLM3, 4, 960 << 16);
        v.write(&t, gr2 + GR_FLM5, 4, 0x010f_07ff);
        v.write(&t, gr2 + GR_FLM6, 4, 0x01df_1800);
        v.write(&t, gr2 + GR_AB1, 4, 3);
        v.write(&t, gr2 + GR_AB2, 4, 0x000c_0110);
        v.write(&t, gr2 + GR_AB3, 4, 0x0023_01e0);
        v.write(&t, 0x380 + GR_AB1, 4, 1);
        v.write(&t, 0x380 + GR_FLM2, 4, 0x2071_0000);
        v.write(&t, 0x380 + GR_FLM3, 4, 960 << 16);
        assert_eq!(v.scanout(), Scanout::default(), "nothing until UPDATE and a vsync");
        for p in PLANES { v.write(&t, p + GR_UPDATE, 4, 0x111); }
        let mut irq = Irqs::default();
        let n = v.next_event_ns().unwrap();
        upd(&mut v, n, &mut irq);
        let s = v.scanout();
        assert_eq!(s.layers[0], None);
        assert_eq!(s.layers[3], None, "GR3 shows the layers below");
        let l = s.top().unwrap();
        assert_eq!(
            *l,
            Layer {
                plane: 2,
                addr: 0x2097_4fe0,
                stride: 960,
                width: 480,
                height: 272,
                format: PixelFormat::Rgb565,
                swap: 6,
                sel: DisplaySel::Blend,
                alpha: None,
                h_start: 35,
                v_start: 12,
                lines_down: false,
                loop_lines: 272,
                skip: 0,
                key: None,
                clut1: [0, 0],
                premultiplied: false,
                opaque: false,
            }
        );
        assert_eq!(l.span(), 960 * 272);
    }

    #[test]
    fn out_line_runs_through_the_raster_once_a_frame() {
        let mut v = Vdc5::new(75, 60);
        let at = |ns| Ctx { now_ns: ns };
        v.write(&at(0), FRC4, 4, 287 << 16);
        let frame = 1_000_000_000 / 60;
        let line = |v: &mut Vdc5, ns| (v.read(&at(ns), OUT_LINE, 4) >> 16) & 0x7ff;
        assert_eq!(line(&mut v, 0), 0);
        let mid = line(&mut v, frame / 2);
        assert!((140..=148).contains(&mid), "mid-frame line {mid}");
        assert!(line(&mut v, frame - 1) <= 287);
        assert_eq!(line(&mut v, frame), 0, "wraps once a frame");
    }

    #[test]
    fn gr_vin_update_reads_back_clear_after_a_frame() {
        let mut v = Vdc5::new(75, 60);
        let mut irq = Irqs::default();
        v.write(&Ctx { now_ns: 0 }, GR_VIN_UPDATE, 4, 0x110);
        assert_eq!(v.read(&Ctx { now_ns: 0 }, GR_VIN_UPDATE, 4) & 0x110, 0x110);
        upd(&mut v, 20_000_000, &mut irq);
        assert_eq!(v.read(&Ctx { now_ns: 20_000_000 }, GR_VIN_UPDATE, 4) & 0x110, 0, "latched at vsync");
    }

    // ---- Multi-plane composition, from the manual (24 Dec 2026). Each
    // test builds a register setup and a buffer whose pixels it knows, and
    // checks exact composed pixels (8-bit A:R:G:B from `compose_row`, so
    // blending is checked to the unit, not through RGB565).

    fn wr(v: &mut Vdc5, plane: usize, off: u32, value: u32) {
        v.write(&Ctx::default(), BLOCKS[plane] + off, 4, value);
    }
    /// Panel row `y` exactly, guest RAM `m` at 0x2000_0000, palettes from `clut`.
    fn row<'a>(v: &Vdc5, m: &'a [u8], clut: Option<&'a Clut>, y: usize) -> Vec<u32> {
        let mut acc = vec![0; 480];
        let mem = |a: u32, n: usize| { let o = a.checked_sub(0x2000_0000)? as usize; m.get(o..o + n) };
        let banks = v.clut_banks5();
        let pal = |p: u8| -> &'a [u32] { clut.map_or(&[][..], |c| &c.colors(p, banks[p as usize])[..]) };
        v.scanout().compose_row((35, 12), (480, 272), y, &mut acc, &mem, &pal);
        acc
    }
    /// Plane `i` reading `format` (FLM6 code) at `addr`, `w` x `h` at panel
    /// (x, y), `stride` bytes a line, with AB1 `ab1`, all requests made.
    #[allow(clippy::too_many_arguments)]
    fn plane(v: &mut Vdc5, i: usize, format: u32, addr: u32, stride: u32, (x, y, w, h): (u32, u32, u32, u32), ab1: u32) {
        let swap = match PixelFormat::from_bits(format).bits_per_pixel() { 16 => 6, 32 => 4, _ => 7 };
        wr(v, i, GR_FLM_RD, 1);
        wr(v, i, GR_FLM2, addr);
        wr(v, i, GR_FLM3, stride << 16);
        wr(v, i, GR_FLM5, (h - 1) << 16 | 0x7ff);
        wr(v, i, GR_FLM6, format << 28 | (w - 1) << 16 | swap << 10);
        wr(v, i, GR_AB1, ab1);
        wr(v, i, GR_AB2, (12 + y) << 16 | h);
        wr(v, i, GR_AB3, (35 + x) << 16 | w);
        wr(v, i, GR_UPDATE, IBUS_VEN | P_VEN | UPDATE);
    }
    fn put16(m: &mut [u8], addr: u32, v: u16) {
        let o = (addr - 0x2000_0000) as usize;
        m[o..o + 2].copy_from_slice(&v.to_le_bytes());
    }
    const AB6: u32 = 0x34;
    const AB7: u32 = 0x38;
    const AB8: u32 = 0x3c;
    const AB9: u32 = 0x40;
    const AB10: u32 = 0x44;
    const AB11: u32 = 0x48;
    const CLUT_SEL: u32 = 0x50;
    const FLM1: u32 = 0x08;
    const FLM4: u32 = 0x14;
    /// GRn_AB1 bits.
    const BLEND: u32 = 3;
    const CURRENT: u32 = 2;
    const ARC_ON: u32 = 1 << 12;

    #[test]
    fn each_register_waits_for_the_request_the_manual_names_for_it() {
        // §35.2's notes: FLM3 (line offset) is IBUS_VEN's; FLM2 (the base)
        // needs IBUS_VEN and P_VEN together; AB1 and BASE are P_VEN's.
        let mut v = Vdc5::new(75, 60);
        let m = tagged_ram();
        window(&mut v, 2, 0x2010_0000, 0, 272);
        frame(&mut v);
        let line = |v: &Vdc5, y: usize| compose(v, &m)[y * 480];
        assert_eq!((line(&v, 0), line(&v, 1)), (0x1000, 0x1001));
        wr(&mut v, 2, GR_FLM2, 0x2020_0000);
        wr(&mut v, 2, GR_FLM3, 1920 << 16);
        wr(&mut v, 2, GR_UPDATE, IBUS_VEN);
        frame(&mut v);
        assert_eq!((line(&v, 0), line(&v, 1)), (0x1000, 0x1002), "the stride moved, the base did not");
        wr(&mut v, 2, GR_UPDATE, P_VEN);
        frame(&mut v);
        assert_eq!(line(&v, 0), 0x1000, "P_VEN alone does not take FLM2 either");
        wr(&mut v, 2, GR_UPDATE, IBUS_VEN | P_VEN);
        frame(&mut v);
        assert_eq!((line(&v, 0), line(&v, 1)), (0x2000, 0x2002), "both together do");
        // AB1 to background mode: IBUS_VEN leaves it, P_VEN takes it.
        wr(&mut v, 2, GR_AB1, 0);
        wr(&mut v, 2, GR_BASE, RED.0);
        wr(&mut v, 2, GR_UPDATE, IBUS_VEN);
        frame(&mut v);
        assert_eq!(line(&v, 0), 0x2000);
        wr(&mut v, 2, GR_UPDATE, P_VEN);
        frame(&mut v);
        assert!(compose(&v, &m).iter().all(|&p| p == RED.1));
    }

    #[test]
    fn rdswa_follows_update_at_once_and_every_request_reads_back_until_the_vsync() {
        let mut v = Vdc5::new(75, 60);
        let m = tagged_ram();
        window(&mut v, 2, 0x2010_0000, 0, 272);
        frame(&mut v);
        // RDSWA 7 reads memory bytes in ascending order: pixel 0x1000,
        // stored 00 10, becomes 0x0010.
        wr(&mut v, 2, GR_FLM6, 479 << 16 | 7 << 10);
        wr(&mut v, 2, GR_UPDATE, UPDATE);
        assert_eq!(compose(&v, &m)[0], 0x0010, "before any vsync");
        assert_eq!(v.read(&Ctx::default(), PLANES[2] + GR_UPDATE, 4), UPDATE);
        frame(&mut v);
        assert_eq!(v.read(&Ctx::default(), PLANES[2] + GR_UPDATE, 4), 0);
    }

    /// RAM with a 64-line ring at 0x2030_0000, stored twice over (lines
    /// 0..127), line n's pixels all 0x4000 + n % 64, and the tagged
    /// buffers elsewhere.
    fn ring_ram() -> Vec<u8> {
        let mut m = tagged_ram();
        for n in 0..128u32 {
            for x in 0..480 { put16(&mut m, 0x2030_0000 + n * 960 + x * 2, 0x4000 + (n % 64) as u16); }
        }
        m
    }

    #[test]
    fn a_ring_scrolls_by_frame_number_at_each_vsync_and_wraps_back_to_frame_zero() {
        // A waterfall ring shown in one plane: GR_BASE the ring, FLM_SEL 1,
        // FLM_OFF one line, and FLM_NUM moved a line per vsync (IBUS_VEN
        // alone - FLM3 is its). The ring is stored twice so 64 lines from
        // any start are contiguous; at FLM_NUM 63 -> 0 the picture wraps.
        let mut v = Vdc5::new(75, 60);
        let m = ring_ram();
        window(&mut v, 2, 0x2030_0000, 0, 64);
        wr(&mut v, 2, FLM1, 1 << 8);
        wr(&mut v, 2, FLM4, 960);
        frame(&mut v);
        for k in 1..=70u32 {
            wr(&mut v, 2, GR_FLM3, (960 << 16) | (k % 64));
            wr(&mut v, 2, GR_UPDATE, IBUS_VEN);
            let before = compose(&v, &m)[0];
            assert_eq!(before, 0x4000 + ((k - 1) % 64) as u16, "k {k}: still last frame's until the vsync");
            frame(&mut v);
            let l = *v.scanout().top().unwrap();
            assert_eq!(l.addr, 0x2030_0000 + (k % 64) * 960);
            let px = compose(&v, &m);
            for y in [0u32, 1, 31, 63] {
                assert_eq!(px[y as usize * 480 + 7], 0x4000 + ((k + y) % 64) as u16, "k {k} row {y}");
            }
        }
    }

    #[test]
    fn a_frame_shorter_than_the_window_repeats_from_its_start() {
        // §35.1.2 (8): FLM_LOOP 9 under FLM_LNUM 39 reads 10 lines, then
        // the same 10 again. Read here as from the frame's start (with
        // FLM_SEL 1, frame 1's, not GR_BASE): docs/VDC5-MODEL.md.
        let mut v = Vdc5::new(75, 60);
        let m = tagged_ram();
        window(&mut v, 2, 0x2010_0000, 0, 40);
        wr(&mut v, 2, GR_FLM5, 39 << 16 | 9);
        wr(&mut v, 2, GR_UPDATE, IBUS_VEN);
        frame(&mut v);
        let l = *v.scanout().top().unwrap();
        assert_eq!((l.lines(), l.span()), (10, 10 * 960));
        let px = compose(&v, &m);
        for y in 0..40 { assert_eq!(px[y * 480], 0x1000 + (y % 10) as u16, "row {y}"); }
        wr(&mut v, 2, FLM1, 1 << 8);
        wr(&mut v, 2, GR_FLM3, 960 << 16 | 1);
        wr(&mut v, 2, FLM4, 5 * 960);
        wr(&mut v, 2, GR_UPDATE, IBUS_VEN);
        frame(&mut v);
        let px = compose(&v, &m);
        for y in 0..40 { assert_eq!(px[y * 480], 0x1000 + 5 + (y % 10) as u16, "row {y}"); }
        // FLM_LOOP's reset, 1023, is no loop for a 272-line panel.
        assert_eq!(Vdc5::new(75, 60).read(&Ctx::default(), PLANES[2] + GR_FLM5, 4), 0x3ff);
    }

    #[test]
    fn lines_can_be_read_downwards_and_pixels_skipped_at_their_start() {
        let mut v = Vdc5::new(75, 60);
        let mut m = tagged_ram();
        // LN_OFF_DIR: from line 99 of buffer 1 upwards in memory.
        window(&mut v, 2, 0x2010_0000 + 99 * 960, 0, 100);
        wr(&mut v, 2, FLM1, 1 << 16);
        wr(&mut v, 2, GR_UPDATE, IBUS_VEN);
        frame(&mut v);
        let l = *v.scanout().top().unwrap();
        assert_eq!((l.base(), l.span()), (0x2010_0000, 100 * 960));
        assert!(!l.plain() && v.scanout().single_plane((35, 12), (480, 100)).is_none());
        let px = compose(&v, &m);
        for y in [0usize, 1, 50, 99] { assert_eq!(px[y * 480], 0x1000 + 99 - y as u16); }
        // STA_POS 3: pixel x of the window is pixel x + 3 of the line.
        for x in 0..480u32 { put16(&mut m, 0x2030_0000 + x * 2, x as u16); }
        window(&mut v, 3, 0x2030_0000, 0, 1);
        wr(&mut v, 3, GR_FLM6, 475 << 16 | 6 << 10 | 3);
        wr(&mut v, 3, GR_AB3, 35 << 16 | 476);
        wr(&mut v, 3, GR_UPDATE, IBUS_VEN | P_VEN);
        frame(&mut v);
        let px = compose(&v, &m);
        assert_eq!((px[0], px[1], px[475]), (3, 4, 478));
        assert_eq!(v.scanout().layers[3].unwrap().width, 476);
    }

    /// A waterfall for GR0: CLUT8, 480 x 272 at 0x2030_0000, line n's
    /// indices all n % 256; and a palette whose entry i is 0xff, i, 0, 255 - i
    /// in bank `bank` of GR0 (written through the CPU's port, so to the
    /// bank not displayed).
    fn waterfall(v: &mut Vdc5, m: &mut [u8], clut: &mut Clut, shift: u32) {
        for n in 0..272u32 {
            let o = (0x30_0000 + n * 480) as usize;
            m[o..o + 480].fill(n as u8);
        }
        for i in 0..256u32 {
            let c = 0xff00_0000 | ((i + shift) & 255) << 16 | (255 - i);
            clut.port(v.clut_banks5()).write(&Ctx::default(), i * 4, 4, c);
        }
    }

    #[test]
    fn a_clut8_waterfall_shows_through_gr2_where_its_chroma_key_matches() {
        // Job 576's screen: the waterfall on GR0 (CLUT8), GR2 blended over
        // it with RGB-index chroma key on black, replaced by alpha 0.
        let mut v = Vdc5::new(75, 60);
        let mut m = tagged_ram();
        let mut clut = Clut::default();
        waterfall(&mut v, &mut m, &mut clut, 0);
        wr(&mut v, 0, CLUT_SEL, 1 << 16);
        plane(&mut v, 0, 5, 0x2030_0000, 480, (0, 0, 480, 272), CURRENT);
        // GR2: black (keyed) above row 100, red below, and near-black 0x0001
        // in column 7, which must not match.
        for y in 0..272u32 {
            for x in 0..480u32 {
                let p = if x == 7 { 0x0001 } else if y < 100 { 0 } else { 0xf800 };
                put16(&mut m, 0x2010_0000 + y * 960 + x * 2, p);
            }
        }
        plane(&mut v, 2, 0, 0x2010_0000, 960, (0, 0, 480, 272), BLEND);
        wr(&mut v, 2, AB7, 0xff_0000 | 1);
        wr(&mut v, 2, AB8, 0);
        wr(&mut v, 2, AB9, 0x0012_3456);
        frame(&mut v);
        let pal = |i: u32| 0xff00_0000 | i << 16 | (255 - i);
        let r = row(&v, &m, Some(&clut), 10);
        assert_eq!(r[0], pal(10), "keyed: the waterfall");
        assert_eq!(r[7], 0xff00_0008, "0x0001 is B 1 -> 8, not the key");
        assert_eq!(row(&v, &m, Some(&clut), 150)[0], 0xffff_0000, "red over it");
        assert!(!v.scanout().plain(), "a key is beyond the GPU compositor's layer");
        // A new palette, written to the bank not shown, appears only once
        // GR0_CLUT's select is taken (P_VEN) at a vsync.
        waterfall(&mut v, &mut m, &mut clut, 100);
        wr(&mut v, 0, CLUT_SEL, 0);
        wr(&mut v, 0, GR_UPDATE, P_VEN);
        assert_eq!(row(&v, &m, Some(&clut), 10)[0], pal(10), "not before the vsync");
        frame(&mut v);
        assert_eq!(row(&v, &m, Some(&clut), 10)[0], 0xff00_0000 | 110 << 16 | 245);
        assert_eq!(v.read(&Ctx::default(), 0x69a, 2), 0, "GR0 shows bank 0 now");
    }

    #[test]
    fn per_pixel_alpha_blends_with_the_manuals_arithmetic() {
        // GR2 αRGB4444 0x8f00 (α 0x88, red) over the waterfall: each channel
        // (current × 136 + lower × 119) ÷ 256, rounded up (§35.1.14).
        let mut v = Vdc5::new(75, 60);
        let mut m = tagged_ram();
        let mut clut = Clut::default();
        waterfall(&mut v, &mut m, &mut clut, 0);
        wr(&mut v, 0, CLUT_SEL, 1 << 16);
        plane(&mut v, 0, 5, 0x2030_0000, 480, (0, 0, 480, 272), CURRENT);
        for y in 0..272u32 { for x in 0..480u32 { put16(&mut m, 0x2010_0000 + y * 960 + x * 2, 0x8f00); } }
        plane(&mut v, 2, 3, 0x2010_0000, 960, (0, 0, 480, 272), BLEND);
        frame(&mut v);
        let mix = |c: u32, l: u32| (c * 136 + l * 119).div_ceil(256);
        for y in [0u32, 40, 200] {
            let want = 0xff00_0000 | mix(255, y) << 16 | mix(0, 0) << 8 | mix(0, 255 - y);
            assert_eq!(row(&v, &m, Some(&clut), y as usize)[100], want, "row {y}");
        }
        // Premultiplied (ACALC_MD): current + lower × 119 ÷ 256.
        wr(&mut v, 2, GR_AB1, BLEND | 1 << 14);
        wr(&mut v, 2, GR_UPDATE, P_VEN);
        frame(&mut v);
        let y = 40;
        let want = 0xff00_0000 | (255 + (y * 119u32).div_ceil(256)).min(255) << 16 | ((255 - y) * 119).div_ceil(256);
        assert_eq!(row(&v, &m, Some(&clut), y as usize)[100], want);
    }

    #[test]
    fn gr0_has_no_alpha_of_its_own_but_gr1_does() {
        // Table 35.18 notes 1-2: per-pixel and rectangle alpha are GR1..GR3
        // only. A transparent αRGB4444 pixel is opaque on GR0.
        let mut v = Vdc5::new(75, 60);
        let mut m = tagged_ram();
        for x in 0..480u32 { put16(&mut m, 0x2030_0000 + x * 2, 0x0f0f); }
        plane(&mut v, 0, 3, 0x2030_0000, 960, (0, 0, 480, 1), BLEND | ARC_ON);
        frame(&mut v);
        assert_eq!(row(&v, &m, None, 0)[0], 0xffff_00ff);
        assert!(v.scanout().layers[0].unwrap().alpha.is_none());
        let mut v = Vdc5::new(75, 60);
        plane(&mut v, 1, 3, 0x2030_0000, 960, (0, 0, 480, 1), CASCADE | BLEND);
        frame(&mut v);
        assert_eq!(row(&v, &m, None, 0)[0], 0xff00_0000, "alpha 0: black below");
    }

    #[test]
    fn clut4_and_clut1_planes_and_a_clut_index_key() {
        // GR3 CLUT4 over GR2's tagged picture: index 0 keyed to alpha 0
        // (CLUT-index key, GRn_CK_KCLUT), index 1 its palette colour.
        let mut v = Vdc5::new(75, 60);
        let mut m = tagged_ram();
        let mut clut = Clut::default();
        clut.port(v.clut_banks5()).write(&Ctx::default(), 3 * 0x400 + 4, 4, 0xff12_3456);
        wr(&mut v, 3, CLUT_SEL, 1 << 16);
        let o = 0x30_0000usize;
        m[o..o + 240].fill(0x01); // pixel pairs 0, 1
        window(&mut v, 2, 0x2010_0000, 0, 272);
        plane(&mut v, 3, 6, 0x2030_0000, 240, (0, 0, 480, 1), BLEND);
        wr(&mut v, 3, AB7, 0xff_0000 | 1);
        wr(&mut v, 3, AB8, 0); // KCLUT 0
        wr(&mut v, 3, AB9, 0);
        frame(&mut v);
        let r = row(&v, &m, Some(&clut), 0);
        assert_eq!((r[0], r[1]), (0xff10_0000, 0xff12_3456), "GR2's 0x1000 (R 2 -> 16) through index 0; index 1");
        // CLUT1: bit 0 -> AB10, bit 1 -> AB11 (A:G:B:R), no table.
        m[o] = 0b1000_0000;
        wr(&mut v, 3, GR_FLM6, 7 << 28 | 479 << 16 | 7 << 10);
        wr(&mut v, 3, AB7, 0xff_0000);
        wr(&mut v, 3, AB10, 0xff_00_00_ff);
        wr(&mut v, 3, AB11, 0xff_ff_00_00);
        wr(&mut v, 3, GR_UPDATE, IBUS_VEN | P_VEN);
        frame(&mut v);
        let r = row(&v, &m, Some(&clut), 0);
        assert_eq!((r[0], r[1]), (0xff00_ff00, 0xffff_0000));
    }

    #[test]
    fn the_rectangle_fades_by_its_coefficient_every_rate_plus_one_vsyncs() {
        // §35.1.10: α starts at ARC_DEF and moves by ARC_COEF each
        // ARC_RATE + 1 vsyncs, held at 255; GRn_MON ARC_ST reads 1 between.
        let mut v = Vdc5::new(75, 60);
        let mut m = tagged_ram();
        for x in 0..480u32 { put16(&mut m, 0x2030_0000 + x * 2, 0xffff); }
        mode(&mut v, 0, 0, BLUE.0);
        plane(&mut v, 2, 0, 0x2030_0000, 960, (0, 0, 480, 1), BLEND | ARC_ON);
        wr(&mut v, 2, 0x2c, 12 << 16 | 1);   // AB4: the rectangle is the window
        wr(&mut v, 2, 0x30, 35 << 16 | 480); // AB5
        wr(&mut v, 2, AB6, 64 << 16 | 1);
        wr(&mut v, 2, AB7, 0);
        frame(&mut v);
        let mon = |v: &mut Vdc5| v.read(&Ctx::default(), 0x354, 4) & 1;
        let mut seen = vec![];
        for _ in 0..10 {
            let c = row(&v, &m, None, 0)[0];
            seen.push((c >> 16 & 255, c & 255, mon(&mut v)));
            frame(&mut v);
        }
        // R: ⌈255α/256⌉; B: ⌈(255α + 255(255 − α))/256⌉ = 255.
        assert_eq!(seen, [(0, 255, 0), (0, 255, 0), (64, 255, 1), (64, 255, 1), (128, 255, 1), (128, 255, 1),
            (192, 255, 1), (192, 255, 1), (255, 255, 0), (255, 255, 0)]);
        // Outside the rectangle the pixel keeps its own alpha (opaque here).
        wr(&mut v, 2, 0x30, 36 << 16 | 1);
        wr(&mut v, 2, AB7, 0);
        wr(&mut v, 2, GR_UPDATE, P_VEN);
        frame(&mut v);
        let r = row(&v, &m, None, 0);
        assert_eq!((r[0], r[1], r[2]), (0xffff_ffff, 0xff00_00ff, 0xffff_ffff), "only pixel 1 restarts the fade");
    }

    #[test]
    fn oir_is_bypassed_until_res_en_and_its_requests_stay_set_meanwhile() {
        let t = Ctx::default();
        let mut v = Vdc5::new(75, 60);
        let m = tagged_ram();
        window(&mut v, 2, 0x2010_0000, 0, 272);
        plane(&mut v, 4, 0, 0x2030_0000, 960, (0, 0, 480, 272), CURRENT);
        frame(&mut v);
        assert!(v.scanout().layers[4].is_none());
        assert_eq!(v.read(&t, OIR + GR_UPDATE, 4), 0x111, "OHS: OIR's UPDATE bits never clear on the IC-9700");
        assert_eq!(compose(&v, &m)[0], 0x1000);
        v.write(&t, OIR_SCL0_FRC3, 4, OIR_RES_EN);
        frame(&mut v);
        assert!(v.scanout().layers[4].is_none(), "FRC3 waits for OIR_SCL0_UPDATE's UPDATE");
        v.write(&t, OIR_SCL0_UPDATE, 4, UPDATE);
        frame(&mut v);
        assert_eq!(v.read(&t, OIR + GR_UPDATE, 4), 0);
        assert_eq!(compose(&v, &m)[0], 0x3000, "OIR over everything");
        assert!(!v.scanout().plain());
        // Its CLUT bank shows in SYSCNT_CLUT bit 14.
        wr(&mut v, 4, CLUT_SEL, 1 << 16);
        wr(&mut v, 4, GR_UPDATE, P_VEN);
        frame(&mut v);
        assert_eq!(v.read(&t, 0x69a, 2), 0x4000);
        v.write(&t, OIR_SCL0_FRC3, 4, 1);
        v.write(&t, OIR_SCL0_UPDATE, 4, UPDATE);
        assert_eq!(compose(&v, &m)[0], 0x1000);
    }

    #[test]
    fn the_trace_records_programming_and_latches_but_not_interrupt_acks() {
        let t = Ctx::default();
        let mut v = Vdc5::new(75, 60);
        v.write(&t, PLANES[2] + GR_FLM2, 4, 0x2086_f000);
        v.write(&t, PLANES[2] + GR_UPDATE, 4, 0x11);
        v.write(&t, SYSCNT_INT1, 4, 0);
        v.write(&t, 0x684, 4, 0);
        frame(&mut v);
        let tr: Vec<_> = v.trace().collect();
        assert_eq!(tr, [
            Trace::Write { frame: 0, offset: 0x30c, size: 4, value: 0x2086_f000 },
            Trace::Write { frame: 0, offset: 0x300, size: 4, value: 0x11 },
            Trace::Latch { frame: 1, plane: 2, bits: 0x11 },
        ]);
        for n in 0..TRACE_LEN as u32 { v.write(&t, PLANES[3] + AB8, 4, n); }
        assert_eq!(v.traced(), 3 + TRACE_LEN as u64);
        assert_eq!(v.trace().count(), TRACE_LEN);
        assert_eq!(v.trace().next(), Some(Trace::Write { frame: 1, offset: 0x3bc, size: 4, value: 0 }));
    }

    #[test]
    fn stock_ic9700_registers_from_the_radio_compose_to_gr2_read_in_place() {
        // GR2's frame registers as ~/ohs-radio-20261215/census.txt read them
        // on the IC-9700 under stock E1.50 (all else at reset there), and
        // the planes' AB1 as notes/ic9700-silicon.md has them at the
        // hand-over: GR0 0 (background), GR1 0x1000_0001, GR2 3, GR3 1.
        // (The census itself has GR2's reads off and AB1 0: it was taken
        // after the hook's teardown.) Its frame select, FLM1 0x100, is
        // FLM_SEL 1 with FLM_NUM 0: frame 0.
        let mut v = Vdc5::new(75, 60);
        let m = tagged_ram();
        let gr2 = [(FLM1, 0x100), (GR_FLM2, 0x2010_0000), (GR_FLM3, 0x03c0_0000), (GR_FLM5, 0x010f_07ff),
            (GR_FLM6, 0x01df_1800), (GR_AB2, 0x000c_0110), (0x2c, 0x000c_0110), (GR_AB3, 0x0023_01e0),
            (0x30, 0x0023_01e0), (GR_AB1, 3), (GR_FLM_RD, 1)];
        for (off, val) in gr2 { wr(&mut v, 2, off, val); }
        wr(&mut v, 1, GR_AB1, CASCADE | 1);
        wr(&mut v, 3, GR_AB1, 1);
        for p in 0..4 { wr(&mut v, p, GR_UPDATE, 0x111); }
        frame(&mut v);
        let s = v.scanout();
        assert_eq!(s.single_plane((35, 12), (480, 272)).map(|l| (l.addr, l.span())), Some((0x2010_0000, 960 * 272)));
        assert!(s.plain());
        let px = compose(&v, &m);
        for y in 0..272 { assert!(px[y * 480..(y + 1) * 480].iter().all(|&p| p == 0x1000 + y as u16), "row {y}"); }
    }

    #[test]
    fn registers_read_their_manual_reset_values() {
        let t = Ctx::default();
        let mut v = Vdc5::new(75, 60);
        let read = |v: &mut Vdc5, a| v.read(&t, a, 4);
        assert_eq!(read(&mut v, PLANES[0] + GR_FLM3), 0x0800_0001);
        assert_eq!(read(&mut v, PLANES[0] + GR_FLM6), 0x8000_0000);
        assert_eq!(read(&mut v, PLANES[1] + GR_BASE), 0x8080);
        assert_eq!(read(&mut v, PLANES[2] + GR_BASE), 0);
        assert_eq!(read(&mut v, PLANES[3] + AB7), 0x00ff_0000);
        assert_eq!(read(&mut v, OIR + GR_FLM5), 0x3ff);
        assert_eq!(read(&mut v, OIR_SCL0_FRC3), 1);
        assert_eq!(v.scanout(), Scanout::default(), "nothing shown before a P_VEN");
    }
}
