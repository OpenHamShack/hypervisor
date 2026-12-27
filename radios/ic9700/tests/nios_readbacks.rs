//! Contracts cross-checked with bounded private Nios execution. No firmware.
use ic9700::{fpga::Fpga, receiver_words};

fn modes(f: &mut Fpga, main: u32, sub: u32, tag: u32) {
    f.write(0x444, main << 8);
    f.write(0x544, sub << 8);
    f.write(0x73c, tag);
}

#[test]
fn receive_enable_gates_only_its_signal_counts_at_commit() {
    let mut f = Fpga::new("327");
    f.set_level(0, 0);
    f.set_level(1, -600);
    let sub = f.read(0x784, 4);
    assert!(sub > 0);
    f.write(0x400, 1 << 22);
    f.write(0x73c, 1);
    assert_eq!(f.read(0x744, 4), 0x8000_03ff);
    assert_eq!(f.read(0x784, 4), 0, "SUB signal counting is disabled");
    f.write(0x400, 0);
    f.write(0x500, 1 << 22);
    assert_eq!(f.read(0x784, 4), 0, "enable is staged until commit");
    f.write(0x73c, 2);
    assert_eq!(f.read(0x744, 4), 0x8000_0000, "overload is a separate producer");
    assert_eq!(f.read(0x784, 4), sub);
    f.configuration_reset();
    assert_eq!(f.read(0x744, 4), 0);
    assert_eq!(f.read(0x784, 4), 0);
}

#[test]
fn paired_detectors_use_independent_raw_results_and_committed_rtty_cases() {
    let mut f = Fpga::new("327");
    assert!(!f.set_receive_detector_result(2, Some(0)));
    assert!(f.set_receive_detector_result(0, Some(339 | 340 << 10)));
    assert!(f.set_receive_detector_result(1, Some(341 | 1023 << 10)));
    f.write(0x444, 4 << 8);
    assert_eq!(f.read(0x748, 4), 0xffff, "staged mode cannot enable results");
    modes(&mut f, 4, 5, 1);
    assert_eq!(f.read(0x748, 4), 0xfffe, "339 truncates to 254, 340 reaches 255");
    assert_eq!(f.read(0x788, 4), 0xffff, "both results saturate independently");
    f.set_receive_detector_result(1, Some(0xfff0_0000 | 1 << 10));
    assert_eq!(f.read(0x788, 4), 0, "high signed component is not a display result");
    assert_eq!(f.read(0x748, 1), 254);
    assert_eq!(f.read(0x749, 1), 255);
    assert_eq!(f.read(0x74a, 2), 0);
    f.set_level(0, 0);
    f.set_level(1, -1400);
    f.step(1_000_000_000);
    assert_eq!(f.read(0x748, 4), 0xfffe, "RF level cannot replace detector data");
    modes(&mut f, 12, 5, 2);
    assert_eq!(f.read(0x748, 4), 0xffff, "FM does not run this RTTY detector");
    assert_eq!(f.read(0x788, 4), 0);
    f.set_receive_detector_result(1, None);
    assert_eq!(f.read(0x788, 4), 0xffff, "missing source remains unavailable");
    f.configuration_reset();
    modes(&mut f, 4, 5, 1);
    assert_eq!(f.read(0x748, 4), 0xffff, "reset discards the raw sources");
    assert_eq!(f.read(0x788, 4), 0xffff);
}

#[test]
fn frequency_error_is_event_qualified_and_never_retunes_rf() {
    let mut f = Fpga::new("327");
    modes(&mut f, 0, 3, 1);
    f.set_rf_tuned([Some(145_000_000), Some(435_000_000)]);
    assert!(!f.publish_receive_frequency_result(2, 0));
    // Nios golden vectors: 500000 phase counts become 57 processing Hz;
    // CW-R and USB publish opposite signs.
    for rx in 0..2 { f.publish_receive_frequency_result(rx, 0xc000_0000 | 500_000); }
    assert_eq!(f.read(0x754, 4), 0x83c7);
    assert_eq!(f.read(0x794, 4), 0x8039);
    f.publish_receive_frequency_result(0, 0xc000_0000);
    assert_eq!(f.read(0x754, 4), 0x83c7, "unchanged event retains the prior result");
    f.write(0x420, 10);
    f.write(0x520, 10);
    f.write(0x73c, 2);
    for rx in 0..2 { f.publish_receive_frequency_result(rx, 0x4000_0000); }
    assert_eq!(f.read(0x754, 4), 0x83f6);
    assert_eq!(f.read(0x794, 4), 0x800a);
    for rx in 0..2 { f.publish_receive_frequency_result(rx, 0xc000_0000 | 20_000_000); }
    assert_eq!(f.read(0x754, 4), 0x0200, "out of range is clamped and invalid");
    assert_eq!(f.read(0x794, 4), 0x01ff);
    modes(&mut f, 12, 3, 3);
    f.publish_receive_frequency_result(0, 0x4000_0000);
    assert_eq!(f.read(0x754, 4), 0x200, "FM leaves the low result invalid");
    assert_eq!(f.read(0x720, 4), 145_000_000);
    assert_eq!(f.read(0x724, 4), 435_000_000);
    assert!(!f.gate_open(0) && !f.gate_open(1));
    f.configuration_reset();
    assert_eq!(f.read(0x754, 4), 0x200);
    assert_eq!(f.read(0x794, 4), 0);
}

#[test]
fn signed_phase_and_halfword_overflow_follow_nios_publication() {
    let mut f = Fpga::new("327");
    modes(&mut f, 0, 3, 1);
    for rx in 0..2 {
        f.publish_receive_frequency_result(rx, 0xc000_0000 | (-500_000i32 as u32 & 0x1fff_ffff));
    }
    assert_eq!(f.read(0x754, 4), 0x8039);
    assert_eq!(f.read(0x794, 4), 0x83c7);
    // An invalid source event still updates the payload, without valid bit.
    f.publish_receive_frequency_result(0, 500_000);
    assert_eq!(f.read(0x754, 4), 0x3c7);
    for offset in [0x420, 0x520] { f.write(offset, 4095); }
    f.write(0x73c, 2);
    // The actual handler narrows to i16 before its clamp. Preserve that
    // behavior for extreme synthetic inputs, including the resulting sign.
    f.publish_receive_frequency_result(0, 0xcfff_ffff);
    f.publish_receive_frequency_result(1, 0x4fff_ffff);
    assert_eq!(f.read(0x754, 4), 0x1ff);
    assert_eq!(f.read(0x794, 4), 0x200);
}

#[test]
fn commit_request_echo_is_independent_of_commit_and_acknowledgement() {
    let mut f = Fpga::new("327");
    f.write(0x73c, 0xaabb_ccd0);
    assert_eq!(f.read(0x73c, 4), 0xaabb_ccd0);
    assert_eq!(f.read(0x7e8, 4), 0);
    assert_eq!(f.parameters.commits, 0);
    f.write_sized(0x73d, 1, 0x12);
    f.write_sized(0x73e, 2, 0x3456);
    assert_eq!(f.read(0x73c, 4), 0x3456_12d0);
    assert_eq!(f.read(0x73d, 1), 0x12);
    f.write_sized(0x73c, 1, 0xef);
    assert_eq!(f.read(0x73c, 4), 0x3456_12ef);
    assert_eq!(f.read(0x7e8, 4), 15);
    assert_eq!(f.parameters.commits, 1);
    f.write_sized(0x73c, 1, 0xf0);
    assert_eq!(f.read(0x73c, 4), 0x3456_12f0);
    assert_eq!(f.read(0x7e8, 4), 0);
    assert_eq!(f.parameters.commits, 2);
    f.configuration_reset();
    assert_eq!(f.read(0x73c, 4), 0);
    assert_eq!(f.read(0x7e8, 4), 0);
}

#[test]
fn r2_byte_lanes_preserve_receiver_and_command_tags_for_both_units() {
    let mut f = Fpga::new("327");
    for base in [0x800, 0xc00] {
        for reg in 0..4 {
            let at = base + reg * 4;
            f.write(at, 0x4000_0403);
            f.write_sized(at + 1, 1, 0x12);
            f.write_sized(at + 2, 2, 0x5678);
            assert_eq!(f.read(at, 4), 0x5678_1203);
            assert_eq!(f.read(at + 1, 1), 0x12);
            assert_eq!(f.read(at + 2, 2), 0x5678);
        }
        // Misaligned stores spanning two words obey the same RAM rule.
        f.write_sized(base + 6, 4, 0x1122_3344);
        assert_eq!(f.read(base + 4, 4), 0x3344_1203);
        assert_eq!(f.read(base + 8, 4), 0x5678_1122);
        assert_eq!(f.scopes[((base - 0x800) / 0x400) as usize].receiver(), Some(1));
        // Disabled acquisition can immediately echo both requested tags.
        assert_eq!(f.read(base + 16, 4), 0x5678_1203);
    }
}

#[test]
fn narrow_ssb_cw_widths_reach_each_receiver_after_commit() {
    let mut f = Fpga::new("327");
    let mut tag = 0;
    for rx in 0..2 {
        for case in 0..=3 {
            for (q, width) in [(1, 50), (2, 100), (5, 250), (10, 500)] {
                let bank = rx as u32 * 0x100;
                f.write(0x444 + bank, case << 8);
                f.write(0x440 + bank, 0x8000_0000 | (case & 1) << 29 | q << 16 | 120);
                let before = receiver_words::if_width(&f, rx);
                f.write(0x73c, tag); // Repeating the tag cannot publish.
                assert_eq!(receiver_words::if_width(&f, rx), before);
                tag = (tag + 1) & 15;
                f.write(0x73c, tag);
                assert_eq!(receiver_words::if_width(&f, rx), Some(width));
            }
        }
    }
    // niosrun-p2's width-only sweep qualifies the whole six-bit selector
    // (tests/passband_width.rs); a seventh bit stays unavailable.
    f.write(0x440, 0x8040_0000);
    tag = (tag + 1) & 15;
    f.write(0x73c, tag);
    assert_eq!(receiver_words::if_width(&f, 0), None, "unqualified branch stays unavailable");
}
