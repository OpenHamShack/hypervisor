//! A framebuffer from the firmware, and the guest's LCD copied flat into
//! it (milestone 2's display, on the Pi 400).
//!
//! The Zero inherits zboot's framebuffer through a record at 0x70100. The
//! Pi 400's zboot leaves none - it allocates no framebuffer at all - so we
//! ask the firmware ourselves, as the sibling kernel's bring-up program does
//! (bsp/pi400/src/mbox.rs `framebuffer`): the display's own size
//! (GET_PHYSICAL_SIZE), 32 bits a pixel, in one property message. The
//! firmware then scans it out on the micro-HDMI port further from the
//! USB-C socket (the other port keeps its rainbow square: docs/pi400.md).
//!
//! The virtual height asked for is three screens: the V3D 4.2 renderer
//! (gfx42) page-flips with SET_VIRTUAL_OFFSET across them, and allocating
//! once, here, keeps a second allocation from racing the first. The
//! firmware may give fewer: on the bench (22 Nov) it chose 1824x984 for
//! the capture stick and capped the virtual height at 2560 lines, two
//! screens and a part. So a buffer of at least one whole screen is taken,
//! and [`screens`] says how many whole ones it holds. The flat LCD copy
//! draws into the first screen only.
//!
//! The copy itself is `hostfb`'s, shared with the Zero.

pub use hostfb::*;

/// Screens the buffer holds, one above the other.
pub const SCREENS: u32 = 3;

/// The words of the allocation message for a `w` x `h` display, and the
/// index of each answer: the Zero zboot's message (board/src/bootfb.rs),
/// with SCREENS screens of virtual height.
pub fn request(w: u32, h: u32) -> [u32; 35] {
    [
        35 * 4, 0,
        0x48003, 8, 0, w, h, // set physical size
        0x48004, 8, 0, w, h * SCREENS, // set virtual size
        0x48009, 8, 0, 0, 0, // set virtual offset
        0x48005, 4, 0, 32, // set depth
        0x48006, 4, 0, 0, // set pixel order (asked BGR; the answer says)
        0x40001, 8, 0, 4096, 0, // allocate, page aligned
        0x40008, 4, 0, 0, // get pitch
        0,
    ]
}

/// The firmware's answer to [`request`], checked as the sibling kernel's
/// `framebuffer` checks it: None for anything that is not a whole,
/// page-aligned 32-bit buffer inside the first gigabyte.
pub fn parse(m: &[u32; 35]) -> Option<Frame> {
    let (width, height) = (m[5] as usize, m[6] as usize);
    let (depth, order, bus, size, pitch) = (m[20], m[24], m[28], m[29] as usize, m[33] as usize);
    if m[1] != 0x8000_0000 || depth != 32 || order > 1 || m[11] < m[6] || pitch % 4 != 0 {
        return None;
    }
    if width == 0 || height == 0 || width > 8192 || height > 8192 || pitch < width * 4 {
        return None;
    }
    let base = (bus & 0x3fff_ffff) as usize;
    let f = Frame { base, size, width, height, stride: pitch / 4, red_low: order == 1 };
    let fits = base.checked_add(size).is_some_and(|end| end <= crate::memmap::BUS_WINDOW);
    let whole = (m[11] / m[6].max(1)).min(SCREENS) as usize;
    (bus != 0 && base.is_multiple_of(4096) && size >= pitch * height * whole && fits).then_some(f)
}

/// Whole screens in the buffer the firmware gave (`m` its answer): at
/// most [`SCREENS`].
pub fn whole_screens(m: &[u32; 35]) -> u32 {
    (m[11] / m[6].max(1)).min(SCREENS)
}

/// Whole screens in the framebuffer [`allocate`] got, 0 before it has:
/// what the renderer may page-flip across.
#[cfg(target_arch = "aarch64")]
pub fn screens() -> u32 {
    whole_screens(&last_answer())
}

/// Allocate the framebuffer at the display's own size (1920x1080 on the
/// bench's capture stick, with overscan off), or None if the firmware
/// will not.
#[cfg(target_arch = "aarch64")]
pub fn allocate() -> Option<Frame> {
    // The display's whole mode, without the overscan border. The Pi 400's
    // card has no disable_overscan, so the firmware takes 48 pixels off
    // every edge, and on the bench (22 Nov) GET_PHYSICAL_SIZE answered
    // 1824x984 for a 1080p display - even after SET_OVERSCAN to zero,
    // which changes the next allocation but not that answer. So the border
    // is read first (GET_OVERSCAN), switched off for this boot (the card is
    // not ours to edit), and added back onto the size the firmware reports.
    // Not fatal if any of it is refused: the bordered size still works.
    let mut g = [40, 0, 0x4000a, 16, 0, 0, 0, 0, 0, 0];
    let border = match crate::mbox::message(&mut g) {
        Some(()) if g[5..9].iter().all(|&v| v < 512) => [g[5], g[6], g[7], g[8]],
        _ => [0; 4],
    };
    let mut o = [40, 0, 0x4800a, 16, 0, 0, 0, 0, 0, 0];
    let cleared = crate::mbox::message(&mut o).is_some();
    let mut q = [32, 0, 0x40003, 8, 0, 0, 0, 0];
    let (w, h) = match crate::mbox::message(&mut q) {
        Some(()) if q[5] > 0 && q[6] > 0 && q[5] <= 8192 && q[6] <= 8192 => (q[5], q[6]),
        _ => (1920, 1080),
    };
    let (w, h) = whole_mode(w, h, border, cleared);
    unsafe { BORDER = border };
    allocate_request(w, h)
}

/// Allocate a specific framebuffer size through the same firmware path.
/// The wire timing is selected in the boot card's config.txt, separately
/// from this buffer's dimensions. No fallback to a different size.
#[cfg(target_arch = "aarch64")]
pub fn allocate_size(w: u32, h: u32) -> Option<Frame> {
    if w == 0 || h == 0 || w > 8192 || h > 8192 { return None; }
    let f = allocate_request(w, h)?;
    (f.width == w as usize && f.height == h as usize).then_some(f)
}

#[cfg(target_arch = "aarch64")]
fn allocate_request(w: u32, h: u32) -> Option<Frame> {
    let mut m = request(w, h);
    let answered = crate::mbox::message(&mut m);
    unsafe { LAST = m };
    answered?;
    parse(&m)
}

/// The firmware's last answer to the allocation, for the log when it was
/// refused: which tag it did not like is in there.
#[cfg(target_arch = "aarch64")]
static mut LAST: [u32; 35] = [0; 35];
#[cfg(target_arch = "aarch64")]
static mut BORDER: [u32; 4] = [0; 4];

/// The overscan border (top, bottom, left, right) the firmware had, which
/// [`allocate`] took off: for the boot log.
#[cfg(target_arch = "aarch64")]
pub fn border() -> [u32; 4] {
    unsafe { BORDER }
}

/// The display's size from the firmware's bordered framebuffer size and
/// the border (top, bottom, left, right), once the border is cleared.
pub fn whole_mode(w: u32, h: u32, border: [u32; 4], cleared: bool) -> (u32, u32) {
    if cleared { (w + border[2] + border[3], h + border[0] + border[1]) } else { (w, h) }
}

#[cfg(target_arch = "aarch64")]
pub fn last_answer() -> [u32; 35] {
    unsafe { LAST }
}

/// The screen to draw the LCD on, by the name hv calls on both hosts.
#[cfg(target_arch = "aarch64")]
pub fn screen() -> Option<Frame> {
    allocate()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn external_800x600_uses_the_shared_32_bit_allocation() {
        let mut m = request(800, 600);
        assert_eq!(&m[5..7], &[800, 600]);
        assert_eq!(&m[10..12], &[800, 600 * SCREENS]);
        m[1] = 0x8000_0000;
        m[28] = 0xc400_0000;
        m[29] = 832 * 4 * 600 * SCREENS;
        m[33] = 832 * 4; // firmware may pad each row
        let f = parse(&m).unwrap();
        assert_eq!((f.width, f.height, f.stride), (800, 600, 832));
        m[29] -= 4;
        assert!(parse(&m).is_none(), "never write past a short firmware allocation");
    }

    #[test]
    fn a_1080p_answer_is_three_screens_in_the_first_gigabyte() {
        let mut m = request(1920, 1080);
        assert_eq!(m[0] as usize, m.len() * 4);
        // A firmware answer of the kind the sibling kernel's board run saw.
        m[1] = 0x8000_0000;
        m[28] = 0xfe80_0000 | 0xc000_0000;
        m[29] = 1920 * 4 * 1080 * 3;
        m[33] = 1920 * 4;
        m[24] = 0;
        let f = parse(&m).unwrap();
        assert_eq!((f.width, f.height, f.stride, f.red_low), (1920, 1080, 1920, false));
        assert_eq!(f.base, 0x3e80_0000);
        // Refused: a 16-bit buffer, and one too small for three screens.
        let mut bad = m;
        bad[20] = 16;
        assert!(parse(&bad).is_none());
        let mut small = m;
        small[29] = 1920 * 4 * 1080 - 4096;
        assert!(parse(&small).is_none());
        assert_eq!(whole_screens(&m), 3);
    }

    #[test]
    fn the_border_goes_back_on_to_make_the_whole_mode() {
        assert_eq!(whole_mode(1824, 984, [48; 4], true), (1920, 1080));
        assert_eq!(whole_mode(1824, 984, [48; 4], false), (1824, 984), "border kept: the bordered size");
        assert_eq!(whole_mode(1920, 1080, [0; 4], true), (1920, 1080));
    }

    #[test]
    fn the_bench_answer_of_22_nov_is_taken_with_two_screens() {
        // Word for word what the Pi 400's firmware said on the bench.
        let m = [
            0x8c, 0x80000000, 0x48003, 8, 0x80000008, 0x720, 0x3d8, 0x48004, 8, 0x80000008, 0x720, 0xa00, 0x48009, 8,
            0x80000008, 0, 0, 0x48005, 4, 0x80000004, 0x20, 0x48006, 4, 0x80000004, 0, 0x40001, 8, 0x80000008,
            0xfda2a000, 0x11d0000, 0x40008, 4, 0x80000004, 0x1c80, 0,
        ];
        let f = parse(&m).unwrap();
        assert_eq!((f.width, f.height, f.stride, f.base), (1824, 984, 1824, 0x3da2_a000));
        assert_eq!(whole_screens(&m), 2);
    }
}
