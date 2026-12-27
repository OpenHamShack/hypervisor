//! Synthetic programs assembled from R01US0015EJ0240 table5-8. No firmware.
use rl78::{Bus, Cpu};
struct Memory {
    bytes: Vec<u8>,
}
impl Bus for Memory {
    fn read(&mut self, a: u32) -> u8 {
        self.bytes[a as usize]
    }
    fn write(&mut self, a: u32, v: u8) {
        self.bytes[a as usize] = v;
    }
}
fn run(code: &[u8]) -> (Cpu, Memory) {
    let mut bus = Memory {
        bytes: vec![0; 1 << 20],
    };
    bus.bytes[0x100..0x100 + code.len()].copy_from_slice(code);
    let mut cpu = Cpu::new();
    cpu.pc = 0x100;
    cpu.sp = 0xfe00;
    for _ in 0..100 {
        if cpu.sleeping || cpu.fault.is_some() {
            break;
        }
        cpu.step(&mut bus);
    }
    assert_eq!(cpu.fault, None);
    assert!(cpu.sleeping);
    (cpu, bus)
}
#[test]
fn bank_aliases_and_es() {
    let (mut c, mut b) = run(&[
        0x51, 0x42, 0x61, 0xdf, 0x51, 0x99, 0x61, 0xcf, 0x41, 2, 0x11, 0x9f, 0x34, 0x12, 0x61, 0xed,
    ]);
    assert_eq!(c.reg(1), 0x42);
    assert_eq!(b.bytes[0x21234], 0x42);
    assert_eq!(c.read(&mut b, 0xffef9), 0x42);
    assert_eq!(c.read(&mut b, 0xffef1), 0x99);
}
#[test]
fn carry_borrow_and_skip_lengths() {
    let (c, _) = run(&[
        0x51, 255, 0x0c, 1, 0x61, 0xc8, 0x30, 0x34, 0x12, 0x2c, 1, 0x61, 0xd8, 0x52, 7, 0x61, 0xe8,
        0x52, 9, 0x61, 0xed,
    ]);
    assert_eq!(c.reg(1), 255);
    assert_eq!(c.reg(2), 9);
    assert_eq!(c.psw & 1, 1);
}
#[test]
fn stack_far_call_and_interrupt_frame() {
    let (mut c, mut b) = run(&[0x30, 0x34, 0x12, 0xc1, 0xf6, 0xc0, 0x61, 0xed]);
    assert_eq!(c.pair(0), 0x1234);
    assert_eq!(c.sp, 0xfe00);
    c.psw = 0xc7;
    c.sleeping = false;
    c.pc = 0x34567;
    b.bytes[0x20] = 0;
    b.bytes[0x21] = 2;
    assert!(c.interrupt(&mut b, 0x20, 3));
    assert_eq!(&b.bytes[0xffdfc..0xffe00], &[0x67, 0x45, 3, 0xc7]);
    b.bytes[0x200..0x202].copy_from_slice(&[0x61, 0xfc]);
    c.step(&mut b);
    assert_eq!((c.pc, c.psw, c.sp), (0x34567, 0xc7, 0xfe00));
}
#[test]
fn bit_branches_and_shift_preserve_zero() {
    let (c, b) = run(&[
        0x51, 0, 0x4c, 0, 0x71, 0x8a, 0x31, 0x03, 2, 0x52, 3, 0x31, 0x1d, 0x61, 0xed,
    ]);
    assert_eq!(c.reg(2), 0);
    assert_ne!(c.psw & 0x40, 0);
    assert_eq!(b.bytes[0x300], 0);
}
#[test]
fn s3_multiply_and_unsigned_divide() {
    let (c, _) = run(&[
        0x30, 0xff, 0xff, 0x32, 2, 0, 0xce, 0xfb, 1, 0x34, 3, 0, 0x36, 0, 0, 0xce, 0xfb, 11, 0x61,
        0xed,
    ]);
    assert_eq!(c.pair(0), 43690);
    assert_eq!(c.pair(1), 0);
    assert_eq!(c.pair(2), 0);
}
#[test]
fn unknown_opcode_stops_at_source_pc() {
    let mut b = Memory {
        bytes: vec![255; 1 << 20],
    };
    let mut c = Cpu::new();
    c.pc = 0x200;
    c.step(&mut b);
    assert_eq!(c.fault.unwrap().pc, 0x200);
    assert_eq!(c.instructions, 0);
}

#[test]
fn interrupt_priority_limits_and_saved_psw_follow_g14_table_21_11() {
    for isp in 0..=3 {
        for priority in 0..=3 {
            let mut b = Memory {
                bytes: vec![0; 1 << 20],
            };
            let mut c = Cpu::new();
            c.pc = 0x34567;
            c.sp = 0xfe00;
            c.psw = 0xf9 | (isp << 1);
            let saved = c.psw;
            b.bytes[0x20..0x22].copy_from_slice(&0x200u16.to_le_bytes());
            b.bytes[0x200..0x202].copy_from_slice(&[0x61, 0xfc]); // RETI
            assert_eq!(c.interrupt(&mut b, 0x20, priority), priority <= isp);
            if priority <= isp {
                assert_eq!(c.psw, (saved & !0x86) | (priority.saturating_sub(1) << 1));
                assert_eq!(&b.bytes[0xffdfc..0xffe00], &[0x67, 0x45, 3, saved]);
                c.step(&mut b);
                assert_eq!((c.pc, c.psw, c.sp), (0x34567, saved, 0xfe00));
                assert!(!c.interrupt(&mut b, 0x20, priority)); // RETI hold
                c.step(&mut b); // exactly one foreground NOP
                assert!(c.interrupt(&mut b, 0x20, priority));
            } else {
                assert_eq!((c.pc, c.psw, c.sp), (0x34567, saved, 0xfe00));
                assert_eq!(&b.bytes[0xffdfc..0xffe00], &[0; 4]);
            }
        }
    }
}

#[test]
fn interrupt_hold_lasts_one_following_instruction() {
    // G14 §21.4.5, software manual §6. Each program is one hold instruction,
    // then two NOPs. Include an unchanged IE and both outcomes of a skip.
    let programs: &[&[u8]] = &[
        &[0x71, 0x7a, 0xfa],    // EI, already enabled
        &[0xce, 0xfa, 0x86],    // MOV PSW,#86
        &[0x71, 0x0b, 0xfa],    // CLR1 PSW.0
        &[0x71, 0x09, 0xfa],    // MOV1 PSW.0,CY
        &[0x31, 0x80, 0xfa, 0], // BTCLR PSW.0 (not taken)
        &[0x61, 0xcd],          // POP PSW
        &[0x61, 0xc8, 0],       // SKC (not taken), NOP
        &[0x61, 0xd8, 0],       // SKNC (taken), skipped NOP
        &[0xce, 0xfb, 1],       // MULHU
        &[0xce, 0xe4, 0],       // MOV MK0L,#0
        &[0xce, 0xe8, 0xff],    // MOV PR00L,#ff
        &[0x71, 0x0b, 0xe0],    // CLR1 IF0L.0
    ];
    for &code in programs {
        let mut b = Memory {
            bytes: vec![0; 1 << 20],
        };
        b.bytes[0x100..0x100 + code.len()].copy_from_slice(code);
        b.bytes[0x20..0x22].copy_from_slice(&0x200u16.to_le_bytes());
        let mut c = Cpu::new();
        c.pc = 0x100;
        c.sp = 0xfe00;
        c.psw = 0x86;
        if code == [0x61, 0xcd] {
            c.push(&mut b, 0x8600, 2);
        }
        c.step(&mut b);
        assert_eq!(c.fault, None, "{code:02x?}");
        assert!(!c.interrupt(&mut b, 0x20, 3), "{code:02x?}");
        c.step(&mut b);
        assert!(c.interrupt(&mut b, 0x20, 3), "{code:02x?}");
    }
    // Dedicated carry instructions, unlike PSW.bit writes, do not hold.
    for sub in [0x80, 0x88, 0xc0] {
        let mut b = Memory {
            bytes: vec![0; 1 << 20],
        };
        b.bytes[0x100..0x102].copy_from_slice(&[0x71, sub]);
        let mut c = Cpu::new();
        c.pc = 0x100;
        c.sp = 0xfe00;
        c.psw = 0x86;
        c.step(&mut b);
        assert!(c.interrupt(&mut b, 0x20, 3));
    }
}

#[test]
fn ei_from_disabled_state_and_chained_holds() {
    let mut b = Memory {
        bytes: vec![0; 1 << 20],
    };
    // EI; MOV PSW,#86; NOP. The second hold renews the one-instruction delay.
    b.bytes[0x100..0x107].copy_from_slice(&[0x71, 0x7a, 0xfa, 0xce, 0xfa, 0x86, 0]);
    let mut c = Cpu::new();
    c.pc = 0x100;
    c.sp = 0xfe00;
    for _ in 0..2 {
        c.step(&mut b);
        assert!(!c.interrupt(&mut b, 0x20, 3));
    }
    c.step(&mut b);
    assert!(c.interrupt(&mut b, 0x20, 3));
}
