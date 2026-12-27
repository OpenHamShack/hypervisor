//! Public CFCT encodings and dual-stack rules, SPRU371F 2.7.1 and 4.4.
mod support;
use c55x::exec::{Reg, StackMode};
use support::machine;

#[test]
fn nested_calls_suspend_and_restore_external_and_local_repeats() {
    for mode in [StackMode::DualFast, StackMode::DualSlow] {
        for (prefix, context) in [(vec![0x0e, 0, 6], 2), (vec![0x4a, 0x86], 3)] {
            let mut code = prefix.clone();
            code.extend_from_slice(&[0x6c, 0, 3, 0, 0x40, 0x14, 0x40, 0x15, 0x20]);
            machine(&code, |c, m, b, t| {
                c.stack_mode = mode;
                c.registers.write(Reg::Brc0, 2);
                c.registers.write(Reg::Xsp, 0x2000);
                c.registers.write(Reg::Xssp, 0x3000);
                // Nested call then ADD #1,T2; RET. Leaf increments T3.
                m.load(0x300, &[0x6c, 0, 3, 0x20, 0x40, 0x16, 0x48, 4])
                    .unwrap();
                m.load(0x320, &[0x40, 0x17, 0x48, 4]).unwrap();
                c.step(m, b, t).unwrap(); // Establish repeat.
                c.step(m, b, t).unwrap(); // First call suspends it.
                if mode == StackMode::DualFast {
                    assert_eq!(c.registers.read(Reg::Cfct), context);
                } else {
                    assert_eq!(m.word(0x2fff).unwrap() >> 8, context as u16);
                }
                let end = 0x200 + prefix.len() as u32 + 8;
                for _ in 0..64 {
                    if c.pc == end {
                        break;
                    }
                    c.step(m, b, t).unwrap();
                }
                assert_eq!(c.pc, end);
                for reg in [Reg::T0, Reg::T1, Reg::T2, Reg::T3] {
                    assert_eq!(c.registers.read(reg), 3);
                }
                assert_eq!(c.registers.read(Reg::Brc0), 0);
                assert_eq!(c.registers.read(Reg::Xsp), 0x2000);
                assert_eq!(c.registers.read(Reg::Xssp), 0x3000);
            });
        }
    }
}
