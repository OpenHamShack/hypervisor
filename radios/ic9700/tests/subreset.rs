//! Original receive-only vectors. No private bytes in this fixture.
use hv_core::mmio::{Ctx, testkit::Ram};
use ic9700::{board::Board, subcpu::SubCpu};

/// `notes/ic9700-sm-nets.md`: NRST/IC311 pin 7 is SCRES, main P5_10 (ball
/// B7), not P5_6. 4 December's wiring to P5_6 was wrong; see
/// `notes/ic9700-subreset.md`'s dated correction. Stub only: the real
/// backend's `ready()` depends on actual boot/settle time (see
/// `real_reset_clears_sram_peripherals_and_keeps_external_inputs_and_evidence`
/// below for that model's own, differently timed, reset coverage).
#[cfg(not(feature = "subcpu-real"))]
#[test]
fn p5_10_scres_board_wiring_resets_and_releases_the_sub() {
    let mut b = Board::new(&[], 0, &[]);
    let mut ram = Ram::new(0, 0);
    let w = |b: &mut Board, now, addr, size, value, ram: &mut Ram| {
        b.write(&Ctx { now_ns: now }, addr, size, value, ram).unwrap();
    };
    // Power-on default: every main pin is an input, so P5_10/SCRES reads
    // released (R173's pull-up) and an ordinary request gets an ACK.
    b.parts.sub.request(1_000_000, false);
    assert!(!b.parts.sub.ready(), "SCRES released at reset: an ordinary ACK");
    b.parts.sub.request(2_000_000, true);

    // PMSR5/PSR5, bit 10 only (E = 0x0400 in the high half): P5_3/5/6's
    // handshake lines never move. Output, latch low: asserted.
    const BIT_LOW: u32 = 0x0400_0000; // E = bit 10, D = 0
    const BIT_HIGH: u32 = 0x0400_0400; // E = bit 10, D = 1
    w(&mut b, 10_000_000, 0xfcfe3814, 4, BIT_LOW, &mut ram); // PMSR5: bit 10 output
    w(&mut b, 10_000_000, 0xfcfe3114, 4, BIT_LOW, &mut ram); // PSR5: bit 10 low
    b.parts.sub.request(11_000_000, false);
    assert!(b.parts.sub.ready(), "no ACK while P5_10/SCRES is driven low");
    b.parts.sub.request(12_000_000, true); // release the request line itself

    // Still an output, latch high: released.
    w(&mut b, 20_000_000, 0xfcfe3114, 4, BIT_HIGH, &mut ram); // PSR5
    b.parts.sub.request(21_000_000, false);
    assert!(!b.parts.sub.ready(), "output-high also releases SCRES");
    b.parts.sub.request(22_000_000, true);

    // Output, latch low again: asserted.
    w(&mut b, 30_000_000, 0xfcfe3114, 4, BIT_LOW, &mut ram); // PSR5
    b.parts.sub.request(31_000_000, false);
    assert!(b.parts.sub.ready(), "held again");
    b.parts.sub.request(32_000_000, true);

    // Back to input (PMSR5 bit 10 = 1): released by the pull-up, whatever
    // the latch (still low from the step above).
    w(&mut b, 40_000_000, 0xfcfe3814, 4, BIT_HIGH, &mut ram); // PMSR5
    b.parts.sub.request(41_000_000, false);
    assert!(!b.parts.sub.ready(), "released by returning to input");
}

/// The same real E1.50 direction-latch trace the previous version of this
/// test used, now correctly attributed: it moves P5_6/FRES, not the sub's
/// P5_10/SCRES, which this sequence never touches. Stub only, for the same
/// boot/settle-timing reason as the test above.
#[cfg(not(feature = "subcpu-real"))]
#[test]
fn p5_6_fres_resets_the_front_unit_and_leaves_the_sub_alone() {
    let mut b = Board::new(&[], 0, &[]);
    let mut ram = Ram::new(0, 0);
    for byte in [0xfe, 0xf0, 0xfd] { b.parts.fp.cpu_write(0, byte); }
    #[cfg(feature = "frontcpu-real")]
    for ms in 1..=400 { b.parts.fp.step(ms * 1_000_000); while b.parts.fp.take_byte(ms * 1_000_000).is_some() {} }
    assert!(b.parts.fp.booted());
    let w = |b: &mut Board, now, addr, size, value, ram: &mut Ram| {
        b.write(&Ctx { now_ns: now }, addr, size, value, ram).unwrap();
    };
    // notes/ic9700-subreset.md's `0x20100608`: P5=0020, PM5=041f. This
    // releases P5_10/SCRES (bit 10 input) and makes P5_6/FRES an output
    // whose latch is already low from reset: FRES is asserted; SCRES is
    // untouched throughout.
    w(&mut b, 0, 0xfcfe3014, 2, 0x20, &mut ram);
    w(&mut b, 1_000_000, 0xfcfe3314, 2, 0x41f, &mut ram);
    b.parts.sub.request(2_000_000, false);
    assert!(!b.parts.sub.ready(), "SCRES was never asserted here: an ordinary ACK");
    b.parts.sub.request(3_000_000, true);

    // `0x2006b034`: 10 ms low, then the store at `0x20100d84`
    // (PSR5 = 00400040) raises P5_6/FRES alone -- the front's release edge.
    w(&mut b, 11_000_000, 0xfcfe3114, 4, 0x00400040, &mut ram);
    assert!(!b.parts.fp.booted(), "FRES release restarts the front unit");
    assert_eq!(b.parts.fp.report(), fp_idle_report(), "back to idle, unidentified");

    // The sub never moved: still an ordinary ACK, unaffected by FRES.
    b.parts.sub.request(20_000_000, false);
    assert!(!b.parts.sub.ready());
}

/// What `FrontPanel::new` reports before any identify: the comparison
/// `p5_6_fres_resets_the_front_unit_and_leaves_the_sub_alone` needs, built
/// the same way rather than duplicating `IDLE`'s private layout.
#[cfg(not(feature = "subcpu-real"))]
fn fp_idle_report() -> [u8; 32] {
    ic9700::frontpanel::FrontPanel::new(ic9700::frontpanel::Config::default()).report()
}

#[cfg(not(feature = "subcpu-real"))]
#[test]
fn model_reset_discards_partial_requests_offers_and_applied_tuning() {
    let mut s = SubCpu::new("test", "test");
    s.request(0, false);
    for b in [0xfc, 0, 1, 0x45, 0, 0, 0, 0, 0x20, 0xfe] { s.cpu_byte(b); }
    s.request(0, true);
    s.step(100_000);
    assert!(!s.reply_line());
    assert_ne!(*s.applied_control(), [0; 19]);
    let frames = s.frames;
    s.reset_line(100_000, false);
    assert_eq!(*s.applied_control(), [0; 19]);
    assert_eq!(s.control, [0; 19]);
    assert!(s.ready() && s.reply_line());
    assert_eq!(s.next_event_ns(), None);
    s.request(200_000, false);
    for b in [0xfb, 1, 0xfe] { s.cpu_byte(b); }
    s.request(200_000, true);
    s.receive_clocks(100);
    s.step(1_000_000);
    assert_eq!(s.frames, frames);
    s.reset_line(10_100_000, true);
    s.request(40_100_000, false);
    for b in [0xfb, 1, 0xfe] { s.cpu_byte(b); }
    s.request(40_100_000, true);
    assert_eq!(s.frames, frames + 1, "held clocks cannot poison the new link");
    s.request(40_200_000, false);
    s.cpu_byte(0xfc);
    s.reset_line(40_201_000, false);
    s.request(40_202_000, true);
    s.reset_line(50_201_000, true);
    s.request(80_201_000, false);
    for b in [0xfb, 1, 0xfe] { s.cpu_byte(b); }
    s.request(80_201_000, true);
    assert_eq!(s.frames, frames + 2);
    assert_eq!(s.dropped, 0);
}

#[cfg(feature = "subcpu-real")]
#[test]
fn real_reset_clears_sram_peripherals_and_keeps_external_inputs_and_evidence() {
    use ic9700::armv6m::Bus;
    use tx_guard::GuestTxKind as K;
    let mut s = SubCpu::new("unused", "unused");
    s.inputs(1_000_000, ic9700::subcpu::Inputs {
        key_down: [true, false], auxiliary_down: [false, true, false],
    });
    s.tx.observe(K::SubCpu, 3); // host evidence, no TX control frame
    s.machine.hw.ram[0x800] = 0xa5;
    s.reset_line(1_000_000, false);
    let pc = s.machine.cpu.r[15];
    let instructions = s.machine.cpu.instructions;
    for n in 1..=10 {
        let now = 1_000_000 + n * 1_000_000;
        s.request(now, false);
        assert_eq!(s.clock(now, Some(0xfc)), 0xff);
        s.request(now, true);
        s.step(now);
    }
    assert_eq!(s.machine.cpu.r[15], pc);
    assert_eq!(s.machine.cpu.instructions, instructions);
    assert!(s.machine.hw.ram.iter().all(|&b| b == 0));
    assert_eq!(s.machine.hw.link_diagnostics().0, [0, 0, 0, 0, 2]);
    s.reset_line(11_000_000, true);
    assert_eq!(s.machine.cpu.instructions, 0);
    assert_eq!(s.machine.hw.ticks, 528_000);
    assert_eq!(s.machine.hw.read(0x48000410, 2) & 7, 2);
    assert_eq!(s.machine.hw.read(0x48000810, 2) >> 13 & 7, 5);
    assert_eq!(s.tx.count(K::SubCpu), 3);
    s.step(41_000_000);
    assert!(s.ready());
    assert_eq!(s.machine.cpu.fault, None);
    assert_eq!(s.machine.hw.pf_requested_high & 0xc3, 0);
}
