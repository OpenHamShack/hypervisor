use c55x::{
    exec::{Bus, BusError},
    peripherals::C5517,
};

#[test]
fn slave_configuration_has_no_events_without_clocks_and_resets_by_group() {
    let mut bus = C5517::<8>::default();
    for (base, reset, gate) in [(0x2800, 0x20, 0x100), (0x2a00, 0x80, 0x4000)] {
        assert_eq!(bus.read(base), Ok(0));
        bus.write(base + 4, 0xffff).unwrap();
        assert_eq!(bus.read(base + 4), Ok(0x3f));
        bus.write(base + 0x14, 0x28).unwrap();
        bus.write(base, 0xe020).unwrap(); // Reserved bits read as zero.
        assert_eq!(bus.read(base), Ok(0x8020));
        bus.tick(100_000);
        assert_eq!(bus.read(base + 0x10), Ok(0));
        assert_eq!(bus.interrupts(), 0);
        bus.write(0x1c02, gate).unwrap();
        assert_eq!(bus.read(base), Err(BusError::NotReady));
        bus.write(0x1c02, 0).unwrap();
        bus.write(0x1c05, reset).unwrap();
        assert_eq!(bus.read(base), Err(BusError::NotReady));
        bus.tick(1);
        assert_eq!(bus.read(base), Ok(0));
        assert_eq!(bus.read(base + 4), Ok(0));
        assert_eq!(bus.read(base + 0x14), Ok(0));
    }
}

#[test]
fn i2s_state_mirrors_control_rate_and_mask_for_both_ports() {
    // c5517-usage-survey task (14 Dec 2026): dsplink_trace polls this
    // read-only accessor every RSPI0 wire byte to tell whether anything
    // reconfigures I2S0 (n=0) or I2S2 (n=1) outside DV/DD. It must mirror
    // exactly what register reads already report, and answer None for any
    // other index rather than panic.
    let mut bus = C5517::<8>::default();
    assert_eq!(bus.i2s_state(0), Some((0, 0, 0)));
    assert_eq!(bus.i2s_state(1), Some((0, 0, 0)));
    bus.write(0x2800, 0x8020).unwrap();
    bus.write(0x2804, 0x1c).unwrap();
    bus.write(0x2814, 0x28).unwrap();
    assert_eq!(bus.i2s_state(0), Some((0x8020, 0x1c & 0x3f, 0x28 & 0x3f)));
    assert_eq!(bus.i2s_state(1), Some((0, 0, 0)));
    bus.write(0x2a00, 0x8020).unwrap();
    assert_eq!(bus.i2s_state(1), Some((0x8020, 0, 0)));
    assert_eq!(bus.i2s_state(2), None);
}

#[test]
fn unsupported_i2s_modes_and_payload_registers_stay_explicit() {
    let mut bus = C5517::<8>::default();
    assert_eq!(bus.write(0x2800, 0x8002), Err(BusError::Unsupported));
    assert_eq!(bus.write(0x2800, 0x8800), Err(BusError::Unsupported));
    assert_eq!(bus.write(0x2814, 0x30), Err(BusError::Unsupported));
    assert_eq!(bus.write(0x2810, 0), Err(BusError::ReadOnly));
    assert_eq!(bus.read(0x2828), Err(BusError::Unmapped));
}
