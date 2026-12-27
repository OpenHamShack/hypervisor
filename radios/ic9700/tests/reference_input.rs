//! Golden vectors also exercised against the private SYS publication slice
//! 01002250..010022b8. Counts and tags are synthetic, never firmware data.
use ic9700::fpga::Fpga;

#[test]
fn reference_counts_preserve_tags_sign_and_unavailability() {
    let mut f = Fpga::new("327");
    assert_eq!(f.read(0x7e0, 4), 0x8000);
    for tag in 0..4 {
        for (count, negated) in [(0, 0), (1, 0xffff), (0x7fff, 0x8001),
                                  (0x8000, 0x8000), (0x8001, 0x7fff), (0xffff, 1)] {
            // Unrelated raw bits, including bit30, must not reach CS1.
            for other in [0, 0xdffc_0000] {
                f.set_reference_input(other | tag << 16 | count);
                assert_eq!(f.read(0x7e0, 4), tag << 16 | 0x8000);
                f.set_reference_input(other | 1 << 29 | tag << 16 | count);
                let expected = tag << 16 | negated;
                for _ in 0..3 {
                    assert_eq!(f.read(0x7e0, 4), expected, "polling consumes no event");
                }
                assert_eq!(f.read(0x7e0, 2), negated);
                assert_eq!(f.read(0x7e2, 2), tag);
                assert_eq!(f.read(0x7e1, 1), negated >> 8);
            }
        }
    }
}

#[test]
fn source_is_independent_of_rf_mailbox_time_and_audio() {
    let mut f = Fpga::new("327");
    f.set_reference_input(0x2001_0001);
    f.set_rf_tuned([Some(145_000_000), Some(435_000_000)]);
    f.set_level(0, 0);
    f.set_level(1, -1300);
    f.write(0x400, 1 << 22);
    f.write(0x73c, 1);
    f.write(0x7e0, 0);
    f.step(10_000_000_000);
    assert_eq!(f.read(0x7e0, 4), 0x0001_ffff);
    assert_eq!(f.rf_tuned(0), Some(145_000_000));
    assert_eq!(f.rf_tuned(1), Some(435_000_000));
    assert_eq!(f.audio_gate, 0);
    f.configuration_reset();
    assert_eq!(f.read(0x7e0, 4), 0x8000, "reset withdraws old reference source");
    f.set_reference_input(0x0001_0000);
    assert_eq!(f.read(0x7e0, 4), 0x18000, "same sentinel, independent tag");
}
