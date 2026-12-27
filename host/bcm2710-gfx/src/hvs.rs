//! The display: our own frames on HDMI through the HVS, the VideoCore's
//! display scaler, by writing its display list ourselves.
//!
//! Everything here was learnt on the test host's board by the sibling kernel, without
//! any driver's source (docs/hvs.md there, with the experiment behind each
//! word; libs/displaylist and kernel/src/planes.rs are its code). In
//! short: the register page at 0x3f40_0000 has the list head at +0x24 (a
//! word index into list memory at +0x2000, latched once a frame, so a
//! list swap is a flip that cannot tear), the list in use at +0x34, the
//! output size at +0x50 and the line and frame counters at +0x58. A list
//! is entries - 7 words for a 1:1 plane, 14 for a scaled one - ended by
//! 0x8000_0000.
//!
//! We put one plane up, our frame buffer, from three list slots of our
//! own, one per frame buffer, between the firmware's two lists (0x664,
//! 0x994) and its filter (0xff4), where the sibling kernel puts its own. The
//! firmware's list, and zboot's framebuffer in it, are left as they are;
//! the board's reset brings them back.

/// The first plane's position in pixels and its size, the source's
/// (src_w x src_h, `pitch` bytes a row) shown at (x, y) as w x h: 1:1 when
/// the sizes agree, through the scaler otherwise (upscaling only: smaller
/// was never tried on the board).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Plane {
    pub bus: u32,
    pub pitch: u32,
    pub src_w: u32,
    pub src_h: u32,
    pub x: u32,
    pub y: u32,
    pub w: u32,
    pub h: u32,
}

pub const END: u32 = 0x8000_0000;

/// Control word: draw (bit 30), length in words (24-29), component order
/// 0xAARRGGBB (13-14), bits 11-12 as the firmware sets them, 1:1 (bit 4),
/// 32-bit pixels (format 7).
const CTL_DRAW: u32 = 1 << 30;
const CTL_ORDER_ARGB: u32 = 3 << 13;
const CTL_FIRMWARE_11_12: u32 = 3 << 11;
const CTL_UNITY: u32 = 1 << 4;
const CTL_FORMAT_32: u32 = 7;
/// Opaque: the position word's alpha byte (255) for the whole plane.
const ALPHA_FIXED: u32 = 1 << 30;

/// The firmware's scaling-filter kernel (docs/hvs.md 20:33), which a
/// scaled entry names by word index; copied into list memory beside our
/// lists so nothing depends on where the firmware keeps its own.
pub const FILTER: [u32; 11] = [
    0x07eb_fc00, 0x07e3_edf8, 0x0048_05fd, 0x01dc_a432, 0x0355_769b, 0x0001_c6e3,
    0x0355_769b, 0x01dc_a432, 0x0048_05fd, 0x07e3_edf8, 0x07eb_fc00,
];
pub const FILTER_AT: u32 = 0xf40;
/// Our list slots (word indices), one per frame buffer.
pub const SLOTS: [u32; 3] = [0xdc0, 0xe20, 0xe80];

/// The list for `p` alone: its words and how many.
pub fn encode(p: &Plane) -> ([u32; 15], usize) {
    let mut out = [0u32; 15];
    let position = 0xff << 24 | p.y << 12 | p.x;
    let src = ALPHA_FIXED | p.src_h << 16 | p.src_w;
    if p.src_w == p.w && p.src_h == p.h {
        out[..8].copy_from_slice(&[
            CTL_DRAW | 7 << 24 | CTL_ORDER_ARGB | CTL_FIRMWARE_11_12 | CTL_UNITY | CTL_FORMAT_32,
            position,
            src,
            0, // progress, written back by the hardware
            p.bus,
            0, // progress: the row being read
            p.pitch,
            END,
        ]);
        (out, 8)
    } else {
        // Scaled: line memory for the plane from 0 (eight units a source
        // pixel and 1024 more, the firmware's own allowance), and the
        // source step per output pixel in 2^-24ths, bit 30 as the
        // firmware sets it.
        let step = |s: u32, d: u32| 1 << 30 | (((s as u64) << 24) / d as u64) as u32;
        out.copy_from_slice(&[
            CTL_DRAW | 14 << 24 | CTL_ORDER_ARGB | CTL_FIRMWARE_11_12 | CTL_FORMAT_32,
            position,
            p.h << 16 | p.w,
            src,
            0,
            p.bus,
            0,
            p.pitch,
            0, // line memory offset
            step(p.src_w, p.w),
            step(p.src_h, p.h),
            0,
            FILTER_AT,
            FILTER_AT,
            END,
        ]);
        (out, 15)
    }
}

/// The output size from the control register (`80780438` at 1080p:
/// width in bits 12-23, height in 0-11, bit 31 while enabled); None if it
/// is not plausibly a running display.
pub fn output_size(reg: u32) -> Option<(u32, u32)> {
    let (w, h) = ((reg >> 12) & 0xfff, reg & 0xfff);
    (reg >> 31 == 1 && (320..=4096).contains(&w) && (200..=2160).contains(&h)).then_some((w, h))
}

#[cfg(target_arch = "aarch64")]
pub mod hw {
    use super::*;
    const REGS: usize = bcm2710::PERIPH + 0x40_0000;
    const HEAD: usize = REGS + 0x24;
    const CURRENT: usize = REGS + 0x34;
    const CONTROL: usize = REGS + 0x50;
    const STATUS: usize = REGS + 0x58;
    const LIST_MEMORY: usize = REGS + 0x2000;

    fn rd(a: usize) -> u32 {
        unsafe { (a as *const u32).read_volatile() }
    }
    fn wr(a: usize, v: u32) {
        unsafe { (a as *mut u32).write_volatile(v) }
    }

    pub fn output() -> Option<(u32, u32)> {
        output_size(rd(CONTROL))
    }

    /// The frame counter (bits 12-17 of +0x58; one step per refresh).
    pub fn frame() -> u32 {
        (rd(STATUS) >> 12) & 0x3f
    }

    /// The slot (index into SLOTS) the head names, and the one the
    /// hardware is showing.
    pub fn head() -> Option<usize> {
        let h = rd(HEAD);
        SLOTS.iter().position(|&s| s == h)
    }
    pub fn current() -> Option<usize> {
        let c = rd(CURRENT);
        SLOTS.iter().position(|&s| s == c)
    }

    /// The scaler's filter where our scaled entries look for it.
    pub fn install_filter() {
        for (i, &w) in FILTER.iter().enumerate() {
            wr(LIST_MEMORY + (FILTER_AT as usize + i) * 4, w);
        }
    }

    /// Write `p`'s list into `slot`, which must be neither the head nor
    /// the list on screen (the hardware writes progress into those).
    pub fn write(slot: usize, p: &Plane) {
        let (words, n) = encode(p);
        for (i, &w) in words[..n].iter().enumerate() {
            wr(LIST_MEMORY + (SLOTS[slot] as usize + i) * 4, w);
        }
    }

    /// Show `slot` from the next frame.
    pub fn show(slot: usize) {
        unsafe { core::arch::asm!("dsb sy") };
        wr(HEAD, SLOTS[slot]);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_1080p_frame_encodes_as_the_firmware_wrote_its_own() {
        // docs/hvs.md 20:23: `47007817 ff000000 44380780 0 ddc28000 0 1e00 80000000`.
        let p = Plane { bus: 0xddc2_8000, pitch: 7680, src_w: 1920, src_h: 1080, x: 0, y: 0, w: 1920, h: 1080 };
        let (w, n) = encode(&p);
        assert_eq!(&w[..n], [0x4700_7817, 0xff00_0000, 0x4438_0780, 0, 0xddc2_8000, 0, 0x1e00, END]);
    }

    #[test]
    fn a_720p_frame_scaled_to_1080p_encodes_as_the_firmwares_scaled_entry() {
        // docs/hvs.md 20:33, the firmware's own (progress words zeroed),
        // but for our line memory offset (0, not its 0x9400) and filter.
        let p = Plane { bus: 0xde4f_2000, pitch: 5120, src_w: 1280, src_h: 720, x: 0, y: 0, w: 1920, h: 1080 };
        let (w, n) = encode(&p);
        assert_eq!(n, 15);
        assert_eq!(w[0], 0x4e00_7807);
        assert_eq!(w[2], 0x0438_0780);
        assert_eq!(w[3], 0x42d0_0500);
        assert_eq!(w[7], 5120);
        // 2/3: the firmware wrote 40aaaa60; the low byte made no difference.
        assert_eq!(w[9] & !0xff, 0x40aa_aa00);
        assert_eq!(w[10] & !0xff, 0x40aa_aa00);
        assert_eq!((w[12], w[13], w[14]), (FILTER_AT, FILTER_AT, END));
    }

    #[test]
    fn the_slots_and_the_filter_stay_clear_of_each_other_and_the_firmware() {
        for pair in SLOTS.windows(2) {
            assert!(pair[1] - pair[0] >= 16);
        }
        assert!(SLOTS[2] + 16 <= FILTER_AT);
        assert!(FILTER_AT + FILTER.len() as u32 <= 0xff4);
        assert!(SLOTS[0] > 0x994 + 16);
    }

    #[test]
    fn output_sizes() {
        assert_eq!(output_size(0x8078_0438), Some((1920, 1080)));
        assert_eq!(output_size(0x0078_0438), None, "not enabled");
        assert_eq!(output_size(0x8000_0000), None);
    }
}
