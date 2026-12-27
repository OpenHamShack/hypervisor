//! Synthetic receive inputs; stock firmware SQL is exercised by status.rs.
use ic9700::fpga::{Fpga, noise::{selector, transform}};

fn fm() -> Fpga {
    let mut f = Fpga::new("3.27");
    f.write(0x444, 12 << 8);
    f.write(0x544, 11 << 8);
    f.write(0x440, 0x8027_0000); // 15 kHz, selector 0.
    f.write(0x540, 0x8017_0000); // 7 kHz, selector 2.
    f.write(0x73c, 1);
    f
}

#[test]
fn nios_scales_clip_before_averaging_and_reject_reserved_selector() {
    // Original synthetic boundary inputs, not a firmware data array.
    for (s, offset) in [(0, 100), (1, 95), (2, 60)] {
        assert_eq!(transform(offset - 1, s), Some(0));
        assert_eq!(transform(offset, s), Some(0));
        assert_eq!(transform(0xff_ffff, s), Some(127));
        assert_eq!(transform(0xaa00_0000 | offset, s), Some(0));
    }
    assert_eq!(transform(110, 0), Some(2));
    assert_eq!(transform(105, 1), Some(5));
    assert_eq!(transform(70, 2), Some(7));
    assert_eq!(transform(1, 3), None);
    for (q, s) in [(23, 2), (24, 1), (29, 1), (30, 0), (63, 0), (64, 2)] {
        assert_eq!(selector(0x8000_0000 | q << 16), s);
    }
    let mut f = fm();
    for (now, word) in [(10, 63), (20, 127), (30, 127), (40, 0x17f)] {
        f.step(now * 1_000_000);
        assert_eq!(f.read(0x74c, 4), word);
    }
    f.set_level(0, -300);
    f.step(50_000_000);
    assert_eq!(f.read(0x74c, 4), 0x23f);
    f.step(60_000_000);
    assert_eq!(f.read(0x74c, 4), 0x300);
}

#[test]
fn noise_tracks_margin_above_floor_independently_of_meter_and_gates() {
    for q in [23, 24, 29, 30, 39] {
        let mut f = fm();
        f.write(0x440, 0x8000_0000 | q << 16);
        f.write(0x540, 0x8000_0000 | q << 16);
        f.write(0x73c, 2);
        assert!(!f.set_noise_floor(2, -1170));
        f.set_noise_floor(0, -1170);
        f.set_noise_floor(1, -1000);
        let mut previous = 128;
        for (n, margin) in [0, 30, 60, 100, 120, 180, 240, 360, 600, 960].into_iter().enumerate() {
            f.set_level(0, -1170 + margin);
            f.set_level(1, -1000 + margin);
            f.step((n as u64 + 1) * 100_000_000);
            let main = f.read(0x74c, 4) & 255;
            assert_eq!(main, f.read(0x78c, 4) & 255, "equal margins quiet equally");
            assert!(main <= previous && main <= 127);
            // Independent analytic residual-amplitude oracle; normalization
            // and raw-count truncation allow one encoded count of error.
            let expected = (127.0 * 10f64.powf(-(margin as f64) / 200.0)) as i32;
            assert!((main as i32 - expected).abs() <= 1, "q={q}, margin={margin}");
            assert_eq!(f.audio_gate, 0, "only guest firmware may open SQL");
            previous = main;
        }
        assert_eq!(previous, 0);
        f.rf_off();
        f.step(2_000_000_000);
        assert_eq!(f.read(0x74c, 4) & 255, 127);
        assert_eq!(f.read(0x78c, 4) & 255, 127);
    }
}

#[test]
fn coalesced_time_matches_steady_events_and_extreme_inputs_are_bounded() {
    let mut a = fm();
    let mut b = fm();
    for level in [i32::MIN, -1170, -1050, i32::MAX] {
        a.set_level(0, level);
        b.set_level(0, level);
        for n in 1..=260 { a.step(n * 10_000_000); }
        b.step(2_600_000_000);
        assert_eq!(a.read(0x74c, 4), b.read(0x74c, 4));
        a.configuration_reset();
        b.configuration_reset();
        for f in [&mut a, &mut b] {
            f.write(0x444, 12 << 8);
            f.write(0x73c, 1);
        }
    }
}
