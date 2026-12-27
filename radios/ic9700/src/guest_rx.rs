//! Deprecated emulation-only ABI v1. These registers do NOT exist on an IC-9700.
//! The real mailbox roles and partial producer encodings are documented in
//! notes/ic9700-receiver-words.md; RF dial tuning is not yet qualified.
//! Undecoded fields still use this fallback for guest-ohs; real RF-unit
//! and mailbox controls take precedence (receiver_words.rs).
//! Do not treat scope centres as receiver tuning.
//! Only the explicitly selected guest-ohs image exposes this bank.
use parts::iq::Mode;

pub const IDENT: u32 = 0x7a0;
// fmtx3-tx's tx::boot ("PERMITTED": the coordinator's own read of that source,
// 8 Dec 2026) compares this register against the literal u32 0x4F48_5331 -
// "OHS1" read as four bytes in that order, high byte first, not this ARM's
// own little-endian load order. from_le_bytes here produced 0x3153484F
// instead (the same four bytes, reversed) - IDENT never matched, PERMITTED
// never passed, and fm::emergency's CS2/CS1 +0x400 writes that are supposed
// to follow a pass never appeared in any of this session's traces right
// after hand-over. from_be_bytes gives the exact number fmtx3-tx compares
// against; nothing else here reads MAGIC as bytes, so this only changes
// the one value.
pub const MAGIC: u32 = u32::from_be_bytes(*b"OHS1");
pub const MAIN_HZ: u32 = 0x7a4;
pub const MAIN_MODE: u32 = 0x7a8;
pub const SUB_HZ: u32 = 0x7ac;
pub const SUB_MODE: u32 = 0x7b0;
/// MAIN in bits 7:0, SUB in bits 15:8; 0 mute, 255 full squared taper.
pub const AF: u32 = 0x7b4;
/// Model-only IF width in Hz (0: generic mode default), not measured radio registers.
pub const MAIN_IF_WIDTH: u32 = 0x7b8;
pub const SUB_IF_WIDTH: u32 = 0x7bc;

#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 2))]
pub struct Registers {
    pending: [u32; 7],
    active: [u32; 7],
}
impl Registers {
    pub const fn new() -> Self {
        Self {
            pending: [0, 255, 0, 255, 0, 0, 0],
            active: [0, 255, 0, 255, 0, 0, 0],
        }
    }
    pub fn read(&self, off: u32) -> Option<u32> {
        match off {
            IDENT => Some(MAGIC),
            MAIN_HZ..=SUB_IF_WIDTH if off & 3 == 0 => Some(self.active[((off - MAIN_HZ) / 4) as usize]),
            _ => None,
        }
    }
    pub fn write(&mut self, off: u32, value: u32) -> bool {
        match off {
            IDENT => true, // read-only discovery
            MAIN_HZ..=SUB_IF_WIDTH if off & 3 == 0 => {
                self.pending[((off - MAIN_HZ) / 4) as usize] = value;
                true
            }
            _ => false,
        }
    }
    pub fn commit(&mut self) {
        self.active = self.pending;
    }
    pub fn if_width(&self, rx: usize) -> u32 { self.active[5 + (rx & 1)].min(21_000) }
    pub fn af(&self, rx: usize) -> u8 {
        (self.active[4] >> (8 * (rx & 1))) as u8
    }
    /// Hz and CI-V-numbered mode; unknown modes explicitly mute the chain.
    /// Zero Hz disables this receiver. No CI-V or RAM fallback for this ABI.
    pub fn tuning(&self, rx: usize) -> Option<(u64, u8)> {
        let hz = *self.active.get(rx.checked_mul(2)?)?;
        let mode = self.active[rx * 2 + 1];
        (hz != 0).then_some((
            u64::from(hz),
            if mode <= 255 && Mode::civ(mode as u8) != Mode::Unsupported {
                mode as u8
            } else {
                255
            },
        ))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::fpga::Fpga;
    #[test]
    fn magic_is_the_exact_number_fmtx3_tx_compares_against() {
        // Not f.read(IDENT, 4) == MAGIC (self-referential, true for any
        // encoding): fmtx3-tx's tx::boot ("PERMITTED") compares the real
        // register against this literal, 8 Dec 2026, so this is the one
        // place a future re-encoding of "OHS1" would actually be caught.
        assert_eq!(MAGIC, 0x4F48_5331);
    }

    #[test]
    fn independent_receivers_commit_and_reset() {
        let mut f = Fpga::new("327");
        assert_eq!(f.read(IDENT, 4), MAGIC);
        for (a, v) in [
            (MAIN_HZ, 145_500_000),
            (MAIN_MODE, 5),
            (SUB_HZ, 433_500_000),
            (SUB_MODE, 1),
            (MAIN_IF_WIDTH, 10_000),
            (SUB_IF_WIDTH, 2400),
        ] {
            f.write(a, v);
        }
        assert_eq!(f.guest_rx.tuning(0), None);
        f.write(0x73c, 0x17);
        assert_eq!(f.read(0x7e8, 4), 7);
        assert_eq!(f.guest_rx.tuning(0), Some((145_500_000, 5)));
        assert_eq!(f.guest_rx.tuning(1), Some((433_500_000, 1)));
        assert_eq!((f.guest_rx.if_width(0), f.guest_rx.if_width(1)), (10_000, 2400));
        f.write(MAIN_MODE, 0x105); // cannot truncate into FM
        f.write(SUB_HZ, 0);
        f.write(0x73c, 8);
        assert_eq!(f.guest_rx.tuning(0), Some((145_500_000, 255)));
        assert_eq!(f.guest_rx.tuning(1), None);
        f.configuration_reset();
        assert_eq!(f.guest_rx.tuning(0), None);
    }

    #[test]
    fn audited_stock_controls_never_masquerade_as_tuning() {
        let mut f = Fpga::new("327");
        // Register destinations from E1.50's 200fce6c / 2010328c flushes.
        // Synthetic values: no firmware bytes or unproved NCO mapping.
        for (a, v) in [
            (0x400, 1 << 22),
            (0x444, 5),
            (0x450, 145_500_000),
            (0x804, 145_500_000),
            (0x808, 500),
            (0x73c, 1),
        ] {
            f.write(a, v);
        }
        assert_eq!(f.guest_rx.tuning(0), None);
    }
}
