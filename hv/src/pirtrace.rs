//! TEST ONLY (fw_try --test-pirtrace, QEMU): every access to ETHER's PIR
//! register (RZ/A1H 26.3.5/26.5.2, MDIO bit-bang), writes and reads alike,
//! as `pir:` lines, for as long as a short capped run needs.
//!
//! Why (15 Dec 2026): regcat's register catalogue folds consecutive
//! identical PIR stores into runs (fine for the write half of an MDIO
//! frame) but logs only the *first ever* read of an address for the whole
//! run (hv/src/regcat.rs's `r.read` flag never resets) - so a read frame's
//! sixteen MDI samples, all but the first, never reach the UART there.
//! This is a narrower, unfolded observer: every PIR access up to CAP,
//! in order, with its PC, so a whole MDIO read frame (not just its first
//! bit) can be read back off one capture. Observes only: no model, guard
//! or timing change - PIR's value and the PHY's answer are computed
//! exactly as without this feature; only the UART line differs.
use super::*;

/// Enough for a handful of complete 64-bit frames (preamble + ST/OP/PHYAD/
/// REGAD/TA/DATA) without flooding the UART once stock's 20 ms poll starts.
const CAP: u32 = 8000;
const PIR: u32 = rza1::map::ETHER_BASE + 0x520;
static mut N: u32 = 0;

pub fn access(ns: u64, pc: u32, ipa: u32, v: u32, is_write: bool) {
    if ipa != PIR { return; }
    unsafe {
        if N >= CAP { return; }
        N += 1;
        println!("pir: {} {ns} {pc:08x} {v:08x}", if is_write { "W" } else { "R" });
    }
}
