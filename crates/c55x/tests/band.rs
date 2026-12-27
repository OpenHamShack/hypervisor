//! Synthetic instructions from SPRU374G 5-89; no private instruction bytes.
mod support;
use c55x::exec::{Bus, Event, FaultKind, Reg};
use support::machine;

#[test]
fn band_sets_only_the_selected_tc_when_any_masked_bit_is_set() {
    for (opcode, bit) in [(0xf2, 13), (0xf3, 12)] {
        for (value, mask, expected) in [
            (0x40, 0x60, true),
            (0x80, 0x60, false),
            (0xffff, 0, false),
            (0x8000, 0x8000, true),
        ] {
            let [hi, lo] = u16::to_be_bytes(mask);
            machine(&[opcode, 0x01, hi, lo], |c, m, b, t| {
                c.registers.write(Reg::Xar0, 0x400);
                m.load(0x800, &u16::to_be_bytes(value)).unwrap();
                let flags = 0xffffu64 ^ (u64::from(expected) << bit);
                c.registers.write(Reg::St0, flags);
                c.step(m, b, t).unwrap();
                assert_eq!(
                    c.registers.read(Reg::St0),
                    (flags & !(1 << bit)) | (u64::from(expected) << bit)
                );
                assert_eq!(m.word(0x400).unwrap(), value);
                assert_eq!(c.registers.read(Reg::Xar0), 0x400);
            });
        }
    }
}

#[test]
fn band_reads_io_once_without_writing_and_faults_preserve_cpu_state() {
    // Absolute port address extension, same architectural addressing as MOV.
    machine(&[0xf2, 0x51, 0x01, 0x00, 0x1c, 0x0a], |c, m, b, t| {
        b.write(0x1c0a, 0x100).unwrap();
        c.step(m, b, t).unwrap();
        assert_ne!(c.registers.read(Reg::St0) & (1 << 13), 0);
        assert_eq!(b.read(0x1c0a), Ok(0x100));
        assert_eq!(
            t.events()
                .filter(|e| matches!(
                    e,
                    Event::Io {
                        port: 0x1c0a,
                        write: false,
                        failed: false,
                        ..
                    }
                ))
                .count(),
            1
        );
        assert!(
            !t.events()
                .any(|e| matches!(e, Event::Io { write: true, .. }))
        );
    });
    machine(&[0xf3, 0x51, 0x08, 0x00, 0xde, 0xad], |c, m, b, t| {
        let before = c.registers.clone();
        assert!(matches!(
            c.step(m, b, t).unwrap_err().kind,
            FaultKind::Io { port: 0xdead, .. }
        ));
        assert!(c.registers == before);
        assert_eq!(c.pc, 0x200);
    });
}
