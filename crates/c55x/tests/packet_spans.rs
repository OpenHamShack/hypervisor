//! Committed execution coverage, using synthetic packets only.
mod support;
use c55x::exec::{Bus, Reg, Step};
use support::machine;

#[test]
fn spans_include_parallel_members_and_conditional_trailers_but_not_faults() {
    machine(
        &[
            0x22, 0x01, 0x23, 0x12, 0xa4, 0x23, 0x9e, 0x84, 0x16, 0xa3, 0x5c,
        ],
        |c, m, b, t| {
            c.registers.write(Reg::T0, 1); // Annulled XCCPART memory load.
            c.registers.write(Reg::Xar1, 0x1000);
            assert_eq!(c.last_packet_span(), None);
            c.step(m, b, t).unwrap();
            assert_eq!(c.last_packet_span(), Some((0x200, 4)));
            c.step(m, b, t).unwrap();
            assert_eq!(c.last_packet_span(), Some((0x204, 4)));
            assert!(c.step(m, b, t).is_err());
            assert_eq!(c.last_packet_span(), None);
        },
    );
}

#[test]
fn idle_ticks_interrupt_entry_and_opaque_packets_have_no_span() {
    machine(&[0x7a, 0, 0, 0x0c], |c, m, b, t| {
        b.write(1, 0xf).unwrap();
        c.step(m, b, t).unwrap();
        assert!(c.last_packet_span().is_some());
        assert_eq!(c.step(m, b, t).unwrap(), Step::Idle);
        assert_eq!(c.last_packet_span(), None);
        c.registers.write(Reg::Xsp, 0x1800);
        c.registers.write(Reg::Xssp, 0x1900);
        c.registers.write(Reg::Ivpd, 0x10);
        c.registers.write(Reg::Ier0, 1 << 2);
        c.registers.write(Reg::Ifr0, 1 << 2);
        c.registers.write(Reg::St1, 0x2100);
        m.load(0x1010, &[0, 0, 2, 0]).unwrap();
        assert_eq!(c.step(m, b, t).unwrap(), Step::Interrupt(2));
        assert_eq!(c.last_packet_span(), None);
    });
    machine(&[], |c, m, b, t| {
        m.load(0x2fffe, &[0x22, 0x45, 0x9e, 0xe4]).unwrap();
        c.pc = 0x2fffe;
        c.step(m, b, t).unwrap();
        assert_eq!(c.last_packet_span(), None);
    });
}
