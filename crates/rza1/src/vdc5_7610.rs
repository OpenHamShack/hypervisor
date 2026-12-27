//! VDC5 channel 0, the LCD controller: register storage, the frame-timing
//! interrupts the firmware waits on, and a description of what it is
//! scanning out (`scanout`) so the host renderer can read the LCD image
//! straight from guest RAM. Nothing is composited or copied here.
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

use hv_core::mmio::{Ctx, Device, Io, RegFile};

pub const SIZE: u32 = 0x1000;
pub const NUM_IRQS: usize = 23;
pub use crate::vdc5_clut::{Clut, CLUT_BASE, CLUT_SIZE};

const SYSCNT_INT1: u32 = 0x680;
const SYSCNT_INT4: u32 = 0x68c;

/// Per-frame events, by status register: S0_LO_VSYNC (type 1) and
/// GR3_VLINE (type 3); S1_LO_VSYNC (type 11); OIR_LO_VSYNC (type 18) and
/// OIR_VLINE (type 19).
const FRAME_EVENTS: [u32; 3] = [0x0000_0010 | 0x0000_1000, 0x0000_1000, 0x0000_0100 | 0x0000_1000];

/// Graphics planes GR0..GR3 in the fixed hardware stacking order, bottom
/// first, with their register blocks.
pub const PLANES: [u32; 4] = [0x200, 0x900, 0x300, 0x380];
const GR_UPDATE: u32 = 0x00;
const GR_FLM_RD: u32 = 0x04;
const GR_FLM2: u32 = 0x0c;
const GR_FLM3: u32 = 0x10;
const GR_FLM5: u32 = 0x18;
const GR_FLM6: u32 = 0x1c;
const GR_AB1: u32 = 0x20;
const GR_AB2: u32 = 0x24;
const GR_AB3: u32 = 0x28;
const GR_AB7: u32 = 0x38;
const GR_AB8: u32 = 0x3c;
const GR_AB9: u32 = 0x40;

/// RGB-index chroma key (RZ/A1H manual rev.7, 35.1.2, 35.2.15–17).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ChromaKey {
    pub rgb: u32,
    pub replacement: u32,
}

// VDC5 packs colour registers as A:G:B:R, while the compositor uses A:R:G:B.
fn argb(gbr: u32) -> u32 {
    (gbr & 0xff00_0000) | ((gbr & 0xff) << 16) | ((gbr >> 8) & 0xff) | ((gbr >> 8) & 0xff00)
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
}

/// GRn_AB1[1:0] DISP_SEL: what the plane contributes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DisplaySel {
    /// The background colour.
    Background,
    /// The layers below (the plane is transparent).
    Lower,
    /// This plane only.
    Current,
    /// This plane alpha-blended over the layers below.
    Blend,
}

/// One graphics plane that is on the screen: where its pixels are in
/// guest RAM and where they go on the panel.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Layer {
    /// 0..3: GR0..GR3, the stacking order.
    pub plane: u8,
    /// Guest physical address of the first line (GRn_FLM2).
    pub addr: u32,
    /// Bytes from one line to the next (GRn_FLM3[30:16]).
    pub stride: u32,
    pub width: u32,
    pub height: u32,
    pub format: PixelFormat,
    /// GRn_FLM6 RDSWA[12:10], the read byte-swap. The IC-7300 uses 6, under
    /// which RGB565 pixels sit in RAM in plain little-endian order.
    pub swap: u8,
    pub sel: DisplaySel,
    /// The plane's area in panel timing coordinates: horizontal and
    /// vertical start (GRn_AB3/AB2 [26:16]). Subtract the panel's active
    /// origin (a radio fact) to get the pixel position.
    pub h_start: u32,
    pub v_start: u32,
    pub chroma_key: Option<ChromaKey>,
}

impl Layer {
    /// Bytes the renderer must be able to read from `addr`.
    pub fn span(&self) -> u32 {
        self.stride * self.height.saturating_sub(1) + (self.width * self.format.bits_per_pixel()).div_ceil(8)
    }
}

/// What the panel shows, bottom first: the planes that are read and
/// either shown or blended. Planes that are off or transparent are None.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub struct Scanout {
    pub layers: [Option<Layer>; 4],
}

impl Scanout {
    /// The topmost layer, the usual answer to "where is the screen".
    pub fn top(&self) -> Option<&Layer> {
        self.layers.iter().rev().flatten().next()
    }
}

#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Vdc5 {
    irq_base: u32,
    frame_ns: u64,
    regs: RegFile<{ SIZE as usize }>,
    status: [u32; 3],
    enable: [u32; 3],
    /// Frames completed since power-on.
    pub frames: u64,
    driven: [Option<bool>; NUM_IRQS],
}

impl Vdc5 {
    /// `irq_base`: the GIC ID of interrupt type 0 (`map::VDC50_IRQ_BASE`).
    /// `frame_hz`: the panel's refresh rate, a radio fact.
    pub fn new(irq_base: u32, frame_hz: u32) -> Vdc5 {
        Vdc5 {
            irq_base,
            frame_ns: 1_000_000_000 / frame_hz.max(1) as u64,
            regs: RegFile::new(),
            status: [0; 3],
            enable: [0; 3],
            frames: 0,
            driven: [None; NUM_IRQS],
        }
    }

    fn reg32(&self, off: u32) -> u32 {
        self.regs.get(off, 4)
    }

    pub fn clut_banks(&self) -> [usize; 4] {
        PLANES.map(|p| ((self.reg32(p + 0x50) >> 16) & 1) as usize)
    }

    fn bit(i: usize) -> u32 {
        1 << (4 * (i % 8))
    }

    fn frame_tick(&mut self) {
        // GRn_UPDATE: IBUS_VEN (b0), P_VEN (b4) and UPDATE (b8) ask for the
        // new register values at the next vsync and read 1 until then.
        // Clearing them here is what lets software wait for "applied".
        for p in PLANES {
            let v = self.regs.get(p + GR_UPDATE, 4);
            self.regs.set(p + GR_UPDATE, 4, v & !0x111);
        }
        for r in 0..3 {
            self.status[r] |= FRAME_EVENTS[r];
        }
    }

    /// Where the panel's image comes from, decoded from the live
    /// registers (the hardware latches them at vsync; the difference is
    /// at most one frame's tearing, which nobody sees).
    pub fn scanout(&self) -> Scanout {
        let mut s = Scanout::default();
        for (i, &p) in PLANES.iter().enumerate() {
            let sel = match self.reg32(p + GR_AB1) & 3 {
                0 => DisplaySel::Background,
                1 => DisplaySel::Lower,
                2 => DisplaySel::Current,
                _ => DisplaySel::Blend,
            };
            let flm6 = self.reg32(p + GR_FLM6);
            let l = Layer {
                plane: i as u8,
                addr: self.reg32(p + GR_FLM2),
                stride: (self.reg32(p + GR_FLM3) >> 16) & 0x7fff,
                width: ((flm6 >> 16) & 0x7ff) + 1,
                height: ((self.reg32(p + GR_FLM5) >> 16) & 0x7ff) + 1,
                format: PixelFormat::from_bits(flm6 >> 28),
                swap: ((flm6 >> 10) & 7) as u8,
                sel,
                h_start: (self.reg32(p + GR_AB3) >> 16) & 0x7ff,
                v_start: (self.reg32(p + GR_AB2) >> 16) & 0x7ff,
                chroma_key: (self.reg32(p + GR_AB7) & 1 != 0).then(|| ChromaKey {
                    rgb: argb(self.reg32(p + GR_AB8)) & 0x00ff_ffff,
                    replacement: argb(self.reg32(p + GR_AB9)),
                }),
            };
            let read_on = self.reg32(p + GR_FLM_RD) & 1 != 0;
            if read_on && matches!(sel, DisplaySel::Current | DisplaySel::Blend) && l.addr != 0 && l.stride != 0 {
                s.layers[i] = Some(l);
            }
        }
        s
    }
}

impl Device for Vdc5 {
    fn name(&self) -> &'static str {
        "vdc5"
    }

    fn read(&mut self, _ctx: &Ctx, offset: u32, size: u8) -> u32 {
        if size == 4 && (SYSCNT_INT1..SYSCNT_INT1 + 12).contains(&offset) {
            return self.status[((offset - SYSCNT_INT1) / 4) as usize];
        }
        if size == 4 && (SYSCNT_INT4..SYSCNT_INT4 + 12).contains(&offset) {
            return self.enable[((offset - SYSCNT_INT4) / 4) as usize];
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
        self.regs.set(offset, size, value);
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

    #[test]
    fn palette_cpu_accesses_the_bank_not_being_displayed() {
        let t = Ctx::default();
        let mut v = Vdc5::new(75, 60);
        let mut clut = Clut::default();
        clut.port(v.clut_banks()).write(&t, 0x400 + 4 * 17, 4, 0xff12_3456);
        assert_eq!(clut.colors(1, 0)[17], 0);
        assert_eq!(clut.colors(1, 1)[17], 0xff12_3456);
        v.write(&t, PLANES[1] + 0x50, 4, 1 << 16);
        assert_eq!(clut.port(v.clut_banks()).read(&t, 0x400 + 4 * 17, 4), 0);
        clut.port(v.clut_banks()).write(&t, 0x400 + 4 * 17, 2, 0x3456);
        assert_eq!(clut.colors(1, 0)[17], 0x0000_3456);
        assert_eq!(clut.colors(1, 1)[17], 0xff12_3456);
    }

    fn upd(v: &mut Vdc5, now: u64, irq: &mut Irqs) {
        let mut ram = Ram::new(0, 0);
        v.update(&Ctx { now_ns: now }, &mut Io { irq, mem: &mut ram });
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
                h_start: 35,
                v_start: 12,
                chroma_key: None,
            }
        );
        assert_eq!(l.span(), 960 * 272);
    }
}
