mod support;
use c55x::{
    exec::{Bus, BusError, Reg, Step},
    peripherals::C5517,
};

#[test]
fn a_real_int0_edge_wakes_idle_and_returns_through_the_vector() {
    support::machine(&[0x7a, 0, 0, 0x0c], |c, m, b, t| {
        c.registers.write(Reg::Xsp, 0x2000);
        c.registers.write(Reg::Xssp, 0x3000);
        c.registers.write(Reg::Ivpd, 1);
        c.registers.write(Reg::Ier0, 1 << 2);
        c.registers.write(Reg::St1, 0x2100);
        m.load(0x110, &[0, 0, 3, 0]).unwrap();
        m.load(0x300, &[0x48, 5]).unwrap(); // Architectural RETI.
        b.write(1, 1).unwrap();
        assert_eq!(c.step(m, b, t).unwrap(), Step::Idle);
        let resume = c.pc;
        b.int0_input(true);
        assert_eq!(c.step(m, b, t).unwrap(), Step::Idle);
        b.int0_input(false);
        assert_eq!(c.step(m, b, t).unwrap(), Step::Interrupt(2));
        assert!(!c.is_idle());
        assert_eq!(c.pc, 0x300);
        c.step(m, b, t).unwrap();
        assert_eq!(c.pc, resume);
        assert_eq!(c.registers.read(Reg::Ifr0) & 4, 0);
        assert_eq!(b.interrupts() & 4, 0);
    });
}

#[test]
fn int0_falling_edges_are_distinct_from_gpio_interrupt_enables() {
    let mut b = C5517::<4>::default();
    assert_eq!(b.interrupts(), 0);
    b.int0_input(true);
    assert_eq!(b.interrupts(), 0);
    b.int0_input(false);
    assert_eq!(b.interrupts(), 1 << 2);
    // Reads do not consume the event; the CPU latches it before bus.tick.
    b.read(0x1c09).unwrap();
    assert_eq!(b.interrupts(), 1 << 2);
    b.tick(0);
    assert_eq!(b.interrupts(), 1 << 2);
    b.tick(1);
    b.int0_input(false);
    assert_eq!(b.interrupts(), 0);
    b.int0_input(true);
    assert_eq!(b.interrupts(), 0);
    b.int0_input(false);
    assert_eq!(b.interrupts(), 1 << 2);
}

#[test]
fn stop_acknowledgements_require_requests_and_quiescent_devices() {
    let mut b = C5517::<4>::default();
    b.write(0x1c3a, 0x8aa).unwrap();
    b.write(0x1c3b, 0x16).unwrap();
    b.tick(1);
    assert_eq!(b.read(0x1c3a), Ok(0));
    assert_eq!(b.read(0x1c3b), Ok(0));
    b.write(0x1c3a, 0x10).unwrap();
    b.write(0x1c3b, 9).unwrap();
    assert_eq!(b.read(0x1c3a), Ok(0x10));
    assert_eq!(b.read(0x1c3b), Ok(9));
    b.tick(0);
    assert_eq!(b.read(0x1c3b), Ok(9));
    b.tick(1);
    assert_eq!(b.read(0x1c3a), Ok(0x30));
    assert_eq!(b.read(0x1c3b), Ok(0x1f));
    b.write(0x1c3a, 0).unwrap();
    b.write(0x1c3b, 0).unwrap();
    assert_eq!(b.read(0x1c3a), Ok(0));
    assert_eq!(b.read(0x1c3b), Ok(0));
    assert_eq!(b.write(0x1c3a, 0x440), Err(BusError::Unsupported));
}

#[test]
fn mcspi_retains_receive_data_while_stopping_and_resumes_only_after_ungating() {
    let mut b = C5517::<4>::default();
    b.write(0x352c, 7 << 7).unwrap();
    b.write(0x3534, 1).unwrap();
    b.write(0x3538, 0x5a).unwrap();
    assert_eq!(b.mcspi.clock(0xa5), Ok(0x5a));
    b.write(0x1c3b, 9).unwrap();
    assert_eq!(b.mcspi.clock(0), Err(BusError::NotReady));
    b.tick(1);
    assert_eq!(b.read(0x1c3b), Ok(0x19)); // Bridge idle, RX still full.
    assert_eq!(b.read(0x353c), Ok(0xa5));
    b.tick(1);
    assert_eq!(b.read(0x1c3b), Ok(0x1f));
    b.write(0x1c02, 0x200).unwrap();
    b.write(0x1c3b, 0).unwrap();
    assert!(!b.mcspi.ready());
    b.write(0x1c02, 0).unwrap();
    assert!(b.mcspi.ready());
    b.write(0x1c03, 0x80).unwrap();
    assert!(!b.mcspi.ready());
    b.write(0x1c03, 0).unwrap();
    assert!(b.mcspi.ready());
}

#[test]
fn cpld_pd_preserves_other_pins_and_only_its_falling_edge_wakes() {
    use c55x::board::{DSP_NRESET, DSP_PD, Ic9700};
    let mut b = C5517::<4>::default();
    b.gpio_input(1, 0xa5a4).unwrap();
    Ic9700::dsp_control(&mut b, DSP_NRESET | DSP_PD);
    assert_eq!(b.read(0x1c09), Ok(0xa5a5));
    b.tick(1);
    assert_eq!(b.interrupts(), 0);
    Ic9700::dsp_control(&mut b, DSP_NRESET);
    assert_eq!(b.read(0x1c09), Ok(0xa5a4));
    assert_eq!(b.interrupts(), 1 << 2);
    b.tick(1);
    // Keeping PD low, including independent reset changes, adds no edge.
    Ic9700::dsp_control(&mut b, 0);
    assert_eq!(b.interrupts(), 0);
    Ic9700::dsp_control(&mut b, DSP_PD);
    assert_eq!(b.interrupts(), 0);
    assert_eq!(b.gpio_pin_input(32, true), Err(BusError::Unmapped));
}
