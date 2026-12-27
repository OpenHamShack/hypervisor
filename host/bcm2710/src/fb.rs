//! The guest's LCD on the Pi's HDMI: a plain 2D copy of the radio's
//! RGB565 plane into the framebuffer zboot left scanning out.
//!
//! zboot (the sibling kernel's bench loader) asks the
//! VideoCore for a 32-bit framebuffer at the display's own resolution
//! before it loads anything, draws its splash in it, and records it at
//! 0x70100 for whoever runs next (board/src/bootfb.rs: a magic word, then
//! `Frame`). The firmware keeps scanning it out after zboot jumps to us,
//! so there is nothing to allocate: we take the record, check it as
//! the sibling kernel does, and draw into it. Asking the mailbox for a
//! second framebuffer would only race the first.
//!
//! The copy itself is host-agnostic and lives in `hostfb` (the Pi 400
//! uses it too); it is re-exported here so the Zero's callers did not
//! change when it moved.

pub use hostfb::*;

/// zboot's record (board/src/bootfb.rs): `RECORD` holds `MAGIC`, then a
/// `Frame` at `RECORD + 8`. Same layout as the sibling kernel's, field for field.
#[cfg(target_arch = "aarch64")]
const RECORD: usize = 0x70100;
#[cfg(target_arch = "aarch64")]
const MAGIC: u64 = 0x4e43_5350_4c41_5348;

/// The same checks as the sibling kernel's `Frame::valid`: a record that fails
/// them is not drawn into.
pub fn valid(f: &Frame) -> bool {
    f.width > 0
        && f.width <= 8192
        && f.height > 0
        && f.height <= 8192
        && f.stride >= f.width
        && f.stride <= 4096
        && f.base >= 0x0408_0000
        && f.base.is_multiple_of(4096)
        && f.size >= f.stride * f.height * 4
        && f.base.checked_add(f.size).is_some_and(|end| end <= 0x3f00_0000)
}

/// The framebuffer zboot handed over, if it did.
#[cfg(target_arch = "aarch64")]
pub fn inherited() -> Option<Frame> {
    if unsafe { (RECORD as *const u64).read_volatile() } != MAGIC {
        return None;
    }
    let f = unsafe { ((RECORD + 8) as *const Frame).read_volatile() };
    valid(&f).then_some(f)
}

/// The screen to draw the LCD on, by the name hv calls on both hosts.
#[cfg(target_arch = "aarch64")]
pub fn screen() -> Option<Frame> {
    inherited()
}
