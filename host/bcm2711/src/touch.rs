//! The official 7-inch DSI touchscreen's touches, as the VideoCore
//! firmware reports them: the Pi 4 on the bench (23 Nov 2026) has the
//! display on its DSI ribbon, and the 3D radio is worked with a finger.
//!
//! **Why the firmware, not the controller.** The panel's touch controller
//! sits on an I2C bus the firmware already polls while it drives the panel
//! (we load no device tree, so nothing else claims it). Asked by property
//! tag, the firmware copies what it reads into a small buffer of ours
//! about once a frame. So there is no I2C, no interrupt and no panel
//! driver here: one mailbox call at start, then a read of 63 bytes each
//! time the network core comes round (genet3.rs). This was written from
//! the property interface's tags and the buffer's layout, not from any
//! driver's source.
//!
//! **The buffer.** Byte 2 is the number of points the firmware wrote,
//! 0 to 10, or [`NOTHING_NEW`] once we have taken them. Then ten points of
//! six bytes from byte 3: x's high nibble in the low bits of byte 0 (the
//! event in its top two), x's low byte, y's high nibble in byte 2 (the
//! finger's id in its top nibble), y's low byte, and two we do not use.
//! Coordinates are the panel's pixels, 0..799 x 0..479.
//!
//! **Caches.** The buffer is ordinary cacheable RAM to us and the firmware
//! writes it from the VideoCore, which does not snoop the A72s' caches.
//! Each read cleans and invalidates its line first, and our NOTHING_NEW is
//! cleaned out at once so the firmware sees it.
//!
//! On a Pi with no panel the tag may still be accepted; the count then
//! simply never changes, and nothing is ever published.

#[cfg(target_arch = "aarch64")]
/// Give the firmware a buffer to write touches into (bus address in,
/// 0 back on success).
const SET_TOUCHBUF: u32 = 0x0004_801f;
#[cfg(target_arch = "aarch64")]
/// Older firmware: ask where its own buffer is (bus address back, 0 for
/// none).
const GET_TOUCHBUF: u32 = 0x0004_000f;

/// Byte 2 once we have read the points: "nothing new since".
pub const NOTHING_NEW: u8 = 99;
pub const MAX_POINTS: usize = 10;
#[allow(dead_code)]
const LEN: usize = 3 + 6 * MAX_POINTS;

#[cfg(target_arch = "aarch64")]
#[repr(C, align(64))]
struct Buf([u8; 64]);

#[cfg(target_arch = "aarch64")]
static mut BUF: Buf = Buf([0; 64]);

/// Where the firmware writes, once [`start`] has found out.
#[cfg(target_arch = "aarch64")]
static mut AT: usize = 0;

/// One finger.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Point {
    pub id: u8,
    pub x: u16,
    pub y: u16,
}

/// The points in a buffer the firmware wrote, or None when it has written
/// nothing since we last took them (or wrote something we cannot read).
pub fn decode(b: &[u8]) -> Option<([Point; MAX_POINTS], usize)> {
    let n = *b.get(2)? as usize;
    if n > MAX_POINTS || b.len() < 3 + 6 * n {
        return None;
    }
    let mut out = [Point { id: 0, x: 0, y: 0 }; MAX_POINTS];
    for (i, p) in out.iter_mut().enumerate().take(n) {
        let r = &b[3 + 6 * i..3 + 6 * i + 6];
        *p = Point {
            id: r[2] >> 4,
            x: ((r[0] & 0x0f) as u16) << 8 | r[1] as u16,
            y: ((r[2] & 0x0f) as u16) << 8 | r[3] as u16,
        };
    }
    Some((out, n))
}

#[cfg(target_arch = "aarch64")]
/// Hand the firmware our buffer, or find its own. Where it is, or None
/// when the firmware will do neither (no touchscreen support at all).
pub fn start() -> Option<usize> {
    let p = &raw mut BUF;
    let a = p as usize;
    unsafe { (*p).0[2] = NOTHING_NEW };
    hv_core::arch::dc_civac_range(a as u64, 64);
    let ours = crate::memmap::vc_bus(a)?;
    let at = match crate::mbox::get_u32(SET_TOUCHBUF, ours) {
        Some(0) => a,
        _ => {
            // The firmware's own buffer: its bus address back to ours
            // (the 0xC000_0000 alias, as vc_bus makes it).
            let bus = crate::mbox::get_u32(GET_TOUCHBUF, 0).filter(|&b| b != 0)?;
            (bus & 0x3fff_ffff) as usize
        }
    };
    unsafe { AT = at };
    Some(at)
}

#[cfg(target_arch = "aarch64")]
/// What the firmware has written since the last call, if anything.
pub fn poll() -> Option<([Point; MAX_POINTS], usize)> {
    let at = unsafe { AT };
    if at == 0 {
        return None;
    }
    hv_core::arch::dc_civac_range(at as u64, LEN as u64);
    let mut b = [0u8; LEN];
    for (i, v) in b.iter_mut().enumerate() {
        *v = unsafe { core::ptr::read_volatile((at + i) as *const u8) };
    }
    let got = decode(&b)?;
    unsafe { core::ptr::write_volatile((at + 2) as *mut u8, NOTHING_NEW) };
    hv_core::arch::dc_civac_range(at as u64 + 2, 1);
    Some(got)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn buf(points: &[(u8, u16, u16)]) -> [u8; LEN] {
        let mut b = [0u8; LEN];
        b[2] = points.len() as u8;
        for (i, &(id, x, y)) in points.iter().enumerate() {
            let r = &mut b[3 + 6 * i..];
            r[0] = 0x80 | (x >> 8) as u8; // event "contact" in the top bits
            r[1] = x as u8;
            r[2] = id << 4 | (y >> 8) as u8;
            r[3] = y as u8;
        }
        b
    }

    #[test]
    fn points_come_back_with_their_ids_and_both_nibbles() {
        let (p, n) = decode(&buf(&[(0, 799, 479), (3, 0x123, 0x0ab)])).unwrap();
        assert_eq!(n, 2);
        assert_eq!(p[0], Point { id: 0, x: 799, y: 479 });
        assert_eq!(p[1], Point { id: 3, x: 0x123, y: 0x0ab });
    }

    #[test]
    fn no_fingers_is_a_count_of_zero_not_nothing_new() {
        assert_eq!(decode(&buf(&[])).map(|(_, n)| n), Some(0));
    }

    #[test]
    fn nothing_new_and_nonsense_counts_are_none() {
        let mut b = buf(&[]);
        b[2] = NOTHING_NEW;
        assert_eq!(decode(&b), None);
        b[2] = 11;
        assert_eq!(decode(&b), None);
        assert_eq!(decode(&b[..2]), None);
    }
}
