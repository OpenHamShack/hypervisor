//! Synthetic inputs and public C5517 register definitions, SPRUH16B ch. 12.
use c55x::exec::{Bus, BusError};
use c55x::peripherals::C5517;

fn powered() -> C5517<16> {
    let mut b = C5517::default();
    b.write(0x7016, 3).unwrap(); // Divide SYSCLK by four.
    b.write(0x7018, 0x3100).unwrap(); // Bias, analog power, VDDA reference.
    b
}

#[test]
fn reset_masks_and_unmapped_holes_are_explicit() {
    let mut b = C5517::<16>::default();
    for (port, reset) in [
        (0x7012, 0),
        (0x7014, 0x7000),
        (0x7016, 0x7fff),
        (0x7018, 0),
        (0x701a, 0),
    ] {
        assert_eq!(b.read(port).unwrap(), reset);
    }
    b.write(0x7016, 0xffff).unwrap();
    assert_eq!(b.read(0x7016).unwrap(), 0x7fff);
    b.write(0x7018, 0xffff).unwrap();
    assert_eq!(b.read(0x7018).unwrap(), 0x771b);
    b.write(0x701a, 0xfc5a).unwrap();
    assert_eq!(b.read(0x701a).unwrap(), 0x5a);
    assert_eq!(b.write(0x701a, 0x100), Err(BusError::Unsupported));
    assert_eq!(b.write(0x7014, 1), Err(BusError::ReadOnly));
    for port in [0x7011, 0x7013, 0x7015, 0x7017, 0x7019, 0x701b] {
        assert_eq!(b.read(port), Err(BusError::Unmapped));
    }
    assert_eq!(b.unknown_accesses().count(), 8);
}

#[test]
fn single_shot_needs_a_supplied_sample_and_real_divided_clock_ticks() {
    let mut b = powered();
    assert_eq!(b.sar.complete(0), Err(BusError::NotReady));
    b.write(0x7012, 0xb400).unwrap(); // Synthetic channel 3, single shot.
    let request = b.sar.take_conversion().unwrap();
    assert_eq!(request.channel, 3);
    assert_eq!(request.pin_control, 0x3100);
    assert_eq!(request.gpo_control, 0);
    assert!(b.sar.take_conversion().is_none());
    assert_eq!(b.sar.complete(0x400), Err(BusError::Unsupported));
    b.sar.complete(0x2a5).unwrap();
    assert_eq!(b.sar.complete(1), Err(BusError::NotReady));
    b.tick(11);
    assert_eq!(b.read(0x7014).unwrap(), 0x7000);
    b.tick(1); // Three divided clocks before ADCBUSY rises.
    assert_eq!(b.read(0x7014).unwrap(), 0xf000);
    b.tick(115);
    assert_eq!(b.read(0x7014).unwrap(), 0xf000);
    assert_eq!(b.interrupts() & (1 << 13), 0);
    b.tick(1); // Exactly 32 divided clocks from ADCSTRT.
    assert_eq!(b.read(0x7014).unwrap(), 0x32a5);
    assert_eq!(b.read(0x7012).unwrap(), 0x3400);
    assert_eq!(b.interrupts() & (1 << 13), 1 << 13);
    assert!(b.sar.take_conversion().is_none());
    b.tick(1); // Conversion-complete event is a pulse for CPU IFR latching.
    assert_eq!(b.interrupts() & (1 << 13), 0);
}

#[test]
fn missing_input_cannot_turn_into_a_zero_result() {
    let mut b = powered();
    b.write(0x7012, 0x9400).unwrap();
    b.sar.take_conversion().unwrap();
    b.tick(128);
    assert_eq!(b.read(0x7014), Err(BusError::NotReady));
    assert_eq!(b.interrupts() & (1 << 13), 0);
    // A test-controlled zero is different from an absent sample.
    b.sar.complete(0).unwrap();
    assert_eq!(b.read(0x7014).unwrap(), 0x1000);
}

#[test]
fn power_modes_and_in_flight_reconfiguration_fail_loudly() {
    let mut b = C5517::<16>::default();
    assert_eq!(b.write(0x7012, 0x8400), Err(BusError::NotReady));
    assert_eq!(b.read(0x7012).unwrap(), 0);
    assert!(b.sar.take_conversion().is_none());
    b.write(0x7018, 0x3000).unwrap();
    for value in [0x8000, 0x8c00, 0xe400, 0xf400] {
        assert_eq!(b.write(0x7012, value), Err(BusError::Unsupported));
        assert_eq!(b.read(0x7012).unwrap(), 0);
    }
    b.write(0x7012, 0x8400).unwrap();
    for port in [0x7012, 0x7016, 0x7018, 0x701a] {
        assert_eq!(b.write(port, 0), Err(BusError::NotReady));
    }
}

#[test]
fn statusmask_gates_and_reset_preserve_conversion_contract() {
    let mut b = powered();
    b.write(0x7018, 0x7100).unwrap();
    b.write(0x7012, 0xc400).unwrap();
    b.sar.take_conversion().unwrap();
    b.sar.complete(0x123).unwrap();
    b.tick(12);
    assert_eq!(b.read(0x7014).unwrap(), 0);
    b.write(0x1c03, 2).unwrap(); // Stop SAR clock, leave analog register clock on.
    b.tick(1_000);
    assert_eq!(b.read(0x7012).unwrap() & 0x8000, 0x8000);
    b.write(0x1c03, 0x42).unwrap();
    assert_eq!(b.read(0x7012), Err(BusError::NotReady));
    b.write(0x1c03, 0).unwrap();
    b.tick(116);
    assert_eq!(b.read(0x7014).unwrap(), 0x123);
    b.write(0x1c04, 8).unwrap();
    b.write(0x1c05, 4).unwrap();
    assert_eq!(b.read(0x7014), Err(BusError::NotReady));
    b.tick(8);
    assert_eq!(b.read(0x7014).unwrap(), 0x7000);
    assert_eq!(b.read(0x7016).unwrap(), 0x7fff);
    assert!(b.sar.take_conversion().is_none());
}
