//! TEST ONLY (fw_try --test-scif4-latched-err): SCIF4, the front-panel UART
//! (base 0xE8009000, crates/rza1/src/map.rs SCIF0_BASE + 4*SCIF_STRIDE),
//! starts the handed-over OHS image with FSR.BRK and LSR.ORER already
//! latched - as a real line break or FIFO overrun on silicon could leave
//! them while the replacement firmware's loader still polled the link (SCR 0x30:
//! TE|RE, neither RIE nor REIE). hv's SCIF model never latches those flags
//! on its own (its wire is perfect: crates/rza1/src/scif.rs's module
//! comment), so an OHS image that has only ever run under hv cannot meet
//! this state without help.
//!
//! Why: j1dsnap's SCIF4 driver switches the front link from polling to
//! interrupts in its first scheduler turn after hand-over (SCR 0x78 =
//! RIE|TE|RE|REIE, GIC 237/238/239 = BRI4/ERI4/RXI4 enabled) and took a
//! data abort on silicon in that same turn: a jump through a NULL function
//! pointer (PC 0x4). The hypothesis is that a flag latched while polling
//! raised BRI or ERI the instant RIE was set, into a NULL handler slot.
//! `lines()` in scif.rs already derives BRI = (RIE|REIE) & (BRK|ORER) and
//! ERI = (RIE|REIE) & ER correctly (RZ/A1H manual 14.3.6/14.3.7/14.3.12;
//! checked against it while adding this, no divergence found - see
//! `overrun_loses_the_byte_and_raises_bri` and
//! `sync_overrun_stops_reception_until_orer_is_cleared`, already in the
//! suite). What hv's model could not do before `Scif::test_latch_brk_and_orer`
//! is get into the latched-but-unraised state at all, because nothing
//! models a break or framing error on this wire.
//!
//! When: the same trigger as test-f9aleave (hv/src/f9aleave.rs) - the card
//! loader's trampoline copies the new image, arms the WDT and only then
//! moves registers and jumps, so the trampoline's own WTCSR store (TME
//! set) from inside its page is the last trapped access before the image
//! runs, whatever that image is. Latching there means the new image's
//! first SCR write meets the flags exactly as it would on real silicon
//! that carried them from before the loader ran, not from an arbitrary
//! fw_try clock offset. Fires once per run (OHS does not re-arm the WDT
//! from the trampoline a second time in one boot).
use super::*;
use rza1::map;

/// f9aleave.rs's TRAMPOLINE, duplicated rather than imported: this feature
/// must work without test-f9aleave enabled, and the range is tied to f9a's
/// loader (board_ic9700::memory::LOAD_TRAMPOLINE), not to that other test.
const TRAMPOLINE: core::ops::Range<u32> = 0x0c7f_e000..0x0c7f_f000;
static mut FIRED: bool = false;
/// The SD hook's hand-over (15 Dec 2026, ohs9700 72f7de3): no trampoline and
/// no WDT store, so the trampoline trigger never fires on a card boot. Armed
/// once the hook has the CPU (main.rs ohs_check, `hand_over`), or from the
/// start with `test-scif4-latched-err-at-start` (tools/ohs_qemu.sh's flash
/// stub path, where stock never runs), the latch then lands on the image's
/// first SCIF4 SCSCR store from its own code: scif_open's SCSCR = 0, the
/// first thing any image does to the port, before its own flag clear. So the
/// image meets the flags exactly where a hand-over would have left them.
static mut ARMED: bool = cfg!(feature = "test-scif4-latched-err-at-start");
const SCIF4_SCSCR: u32 = map::SCIF0_BASE + 4 * map::SCIF_STRIDE + 8;
/// Where an OHS image's own code runs (ohs9700 links at 0x20005000); the
/// hook runs from 0x204xxxxx and so never matches.
const IMAGE: core::ops::Range<u32> = 0x2000_5000..0x2010_0000;

/// The hook has the CPU: from now on an image's first SCIF4 SCSCR store latches.
pub fn hand_over() {
    unsafe {
        if !ARMED && !FIRED {
            ARMED = true;
            println!("scl: armed at the SD hook's hand-over");
        }
    }
}

pub fn install() {
    println!("scl: armed, trampoline={:08x}..{:08x}", TRAMPOLINE.start, TRAMPOLINE.end);
}

/// After every trapped store (mmio_access): the trigger test is a few
/// compares, as in f9aleave::after_write.
pub fn after_write(vm: &mut Vm, f: &Frame, ipa: u32, size: u8, v: u32) {
    let at_image_open = unsafe { ARMED } && ipa == SCIF4_SCSCR && size == 2 && IMAGE.contains(&f.pc());
    if !at_image_open && (ipa != map::WDT_BASE || size != 2 || v & 0xff00 != 0xa500 || v & 0x20 == 0
        || !TRAMPOLINE.contains(&f.pc())) {
        return;
    }
    unsafe {
        if FIRED { return; }
        FIRED = true;
    }
    vm.board.soc.dev.scif[4].test_latch_brk_and_orer();
    let why = if at_image_open { "image's first SCIF4 SCSCR store" } else { "trampoline WDT arm" };
    println!("scl: SCIF4 BRK+ORER latched at hand-over pc={:08x} ({why})", f.pc());
    // Under QEMU hv's UART is not what tools/ohs_qemu.sh's user reads; the RF
    // return carries the line instead, as with the reset-cause lines.
    #[cfg(all(feature = "qemu", feature = "guest-ohs"))]
    crate::netlink::rf_line(format_args!("scl: SCIF4 BRK+ORER latched at hand-over pc={:08x} ({why})", f.pc()));
}
