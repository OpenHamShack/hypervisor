//! RX210 core differences from the RX610 the crate was first written for:
//! little-endian data (option-setting MDE), four IPL bits with NMI and the
//! fast interrupt at level 15, MVTIPL implemented, and no FPU (R01UH0037EJ0150
//! chapter 2). Programs are invented; nothing here comes from a firmware.
use rx::{Bus, CodeRange, Core, Cpu, Event, Exception, Interrupt, psw};

/// A little-endian bus: instructions and data at their plain byte addresses.
struct Little {
    bytes: Vec<u8>,
}
impl Little {
    fn program(&mut self, pc: u32, code: &[u8]) {
        for (i, b) in code.iter().enumerate() {
            self.bytes[(pc as usize + i) & 0xffff] = *b;
        }
    }
}
impl Bus for Little {
    const LITTLE_ENDIAN: bool = true;
    fn read8(&mut self, addr: u32) -> u8 {
        self.bytes[addr as usize & 0xffff]
    }
    fn write8(&mut self, addr: u32, value: u8) {
        self.bytes[addr as usize & 0xffff] = value;
    }
    fn peek8(&self, addr: u32) -> Option<u8> {
        Some(self.bytes[addr as usize & 0xffff])
    }
}

fn rx210(code: &[u8]) -> (Cpu<64>, Little) {
    let mut bus = Little {
        bytes: vec![0; 0x10000],
    };
    bus.program(0x100, code);
    // Reset vector, stored least significant byte first.
    bus.program(0xfffc, &[0x00, 0x01, 0x00, 0x00]);
    let mut cpu = Cpu::with_core(Core::RX210);
    cpu.reset(&mut bus);
    cpu.set_isp(0xf000);
    cpu.code_ranges([
        CodeRange {
            start: 0x100,
            end: 0x7ff,
        },
        CodeRange::EMPTY,
        CodeRange::EMPTY,
        CodeRange::EMPTY,
    ]);
    (cpu, bus)
}

#[test]
fn little_endian_reset_fetch_and_data() {
    // mov.l #0x12345678,r1; mov.l r1,[r2]; mov.l [r2],r3 (r2 = 0x800)
    let (mut cpu, mut bus) = rx210(&[
        0xfb, 0x12, 0x78, 0x56, 0x34, 0x12, 0xe3, 0x21, 0xec, 0x23,
    ]);
    assert_eq!(cpu.pc, 0x100);
    cpu.r[2] = 0x800;
    for _ in 0..3 {
        assert_eq!(cpu.step(&mut bus).unwrap().event, Event::Instruction);
    }
    assert_eq!(cpu.r[1], 0x1234_5678);
    assert_eq!(&bus.bytes[0x800..0x804], &[0x78, 0x56, 0x34, 0x12]);
    assert_eq!(cpu.r[3], 0x1234_5678);
    assert_eq!(bus.read16(0x801), 0x3456);
}

#[test]
fn interrupt_frame_is_little_endian_and_levels_reach_fifteen() {
    let (mut cpu, mut bus) = rx210(&[0x03]);
    bus.program(0x200, &[0x7f, 0x95]); // rte
    cpu.intb = 0x1000;
    bus.write32(0x1000 + 64 * 4, 0x200);
    cpu.set_psw(psw::I | 11 << 24);
    // Level 11 does not beat IPL 11; 12 does, and RX610 could not express it.
    let low = Interrupt {
        vector: 64,
        level: 11,
        fast: false,
    };
    cpu.interrupt(Some(low));
    assert_eq!(cpu.step(&mut bus).unwrap().event, Event::Instruction);
    cpu.pc = 0x100;
    let irq = Interrupt { level: 12, ..low };
    cpu.interrupt(Some(irq));
    assert_eq!(cpu.step(&mut bus).unwrap().event, Event::Interrupt(irq));
    assert_eq!(cpu.psw() & psw::IPL, 12 << 24);
    assert_eq!(&bus.bytes[0xeff8..0xeffc], &[0x00, 0x01, 0x00, 0x00]);
    assert_eq!(bus.read32(0xeffc), psw::I | 11 << 24);
    cpu.step(&mut bus).unwrap();
    assert_eq!(cpu.pc, 0x100);
    assert_eq!(cpu.psw(), psw::I | 11 << 24);
}

#[test]
fn fast_interrupt_needs_level_fifteen_and_nmi_sets_fifteen() {
    let (mut cpu, mut bus) = rx210(&[0x03, 0x03]);
    cpu.fintv = 0x300;
    cpu.set_psw(psw::I);
    let seven = Interrupt {
        vector: 70,
        level: 7,
        fast: true,
    };
    cpu.interrupt(Some(seven));
    assert_eq!(cpu.step(&mut bus).unwrap().event, Event::Instruction);
    let fast = Interrupt { level: 15, ..seven };
    cpu.interrupt(Some(fast));
    assert_eq!(cpu.step(&mut bus).unwrap().event, Event::Interrupt(fast));
    assert_eq!((cpu.pc, cpu.bpc), (0x300, 0x101));

    let (mut cpu, mut bus) = rx210(&[0x03]);
    bus.write32(0xfff8, 0x400);
    cpu.nmi();
    assert_eq!(
        cpu.step(&mut bus).unwrap().event,
        Event::Exception(Exception::Nmi)
    );
    assert_eq!((cpu.pc, cpu.psw() & psw::IPL), (0x400, 15 << 24));
}

#[test]
fn mvtipl_sets_four_bits_and_is_privileged() {
    let (mut cpu, mut bus) = rx210(&[0x75, 0x70, 13]);
    assert_eq!(cpu.step(&mut bus).unwrap().event, Event::Instruction);
    assert_eq!(cpu.psw() & psw::IPL, 13 << 24);

    let (mut cpu, mut bus) = rx210(&[0x75, 0x70, 13]);
    bus.write32(0xffd0, 0x500);
    cpu.set_psw(psw::PM);
    assert_eq!(
        cpu.step(&mut bus).unwrap().event,
        Event::Exception(Exception::Privileged)
    );
    assert_eq!(cpu.pc, 0x500);
}

#[test]
fn no_fpu_makes_float_instructions_undefined_and_fpsw_zero() {
    // fadd r1,r2; then mvfc fpsw,r3
    let (mut cpu, mut bus) = rx210(&[0xfc, 0x8b, 0x12]);
    bus.write32(0xffdc, 0x600);
    assert_eq!(
        cpu.step(&mut bus).unwrap().event,
        Event::Exception(Exception::Undefined)
    );
    assert_eq!(cpu.pc, 0x600);
    let (mut cpu, mut bus) = rx210(&[0xfd, 0x6a, 0x33]);
    cpu.r[3] = 0xdead;
    cpu.step(&mut bus).unwrap();
    assert_eq!(cpu.r[3], 0);
}
