#![cfg(feature = "detector-latch")]
use ic9700::fpga::Fpga;

#[test]
fn detector_latches_events_independently_and_reads_do_not_advance_them() {
    let mut f = Fpga::new("3.27");
    assert_eq!(f.read(0x74c, 4), 0);
    f.publish_detector(0, 0x6b);
    for _ in 0..20 {
        assert_eq!(f.read(0x74c, 4), 0x016b);
        assert_eq!(f.read(0x74c, 1), 0x6b);
        assert_eq!(f.read(0x74d, 1), 1);
        assert_eq!(f.read(0x74e, 2), 0);
        assert_eq!(f.read(0x78c, 4), 0);
    }
    f.publish_detector(1, 0xc2);
    for _ in 0..255 { f.publish_detector(0, 0x19); }
    assert_eq!(f.read(0x74c, 4), 0x0019, "sequence wraps independently of payload");
    assert_eq!(f.read(0x78c, 4), 0x01c2);
    f.configuration_reset();
    assert_eq!(f.read(0x74c, 4), 0);
    assert_eq!(f.read(0x78c, 4), 0);
}
