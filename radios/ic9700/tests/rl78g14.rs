#![cfg(feature = "frontcpu-real")]
//! Original synthetic interrupt handlers, no Icom bytes. G14 §21.4.
use ic9700::rl78g14::Machine;

fn machine() -> Machine {
    let mut rom = Box::new([0; 32768]);
    for (vector, pc) in [(0x0a, 0x200u16), (0x20, 0x240u16), (0x34, 0x280u16)] {
        rom[vector..vector + 2].copy_from_slice(&pc.to_le_bytes());
        // EI; NOP; RETI. The first instruction executes on vector dispatch.
        rom[pc as usize..pc as usize + 6].copy_from_slice(&[0x71, 0x7a, 0xfa, 0, 0x61, 0xfc]);
    }
    let mut m = Machine::new(Box::leak(rom), [255; 4096]);
    m.cpu.pc = 0x100;
    m.cpu.sp = 0xfe00;
    m.cpu.psw = 0x86;
    m
}

fn request(m: &mut Machine, p: usize, bit: u8, priority: u8) {
    m.hw.sfr[p] |= 1 << bit;
    m.hw.sfr[p + 4] &= !(1 << bit);
    for (reg, value) in [(p + 8, priority & 1), (p + 12, priority >> 1)] {
        m.hw.sfr[reg] = (m.hw.sfr[reg] & !(1 << bit)) | (value << bit);
    }
}

#[test]
fn reset_priorities_programmable_priority_and_vector_ties() {
    let mut m = machine();
    assert_eq!(m.hw.sfr[0xe4..0xf0], [255; 12]);
    request(&mut m, 0xe0, 3, 3); // INTP1, earlier vector
    request(&mut m, 0xe1, 6, 1); // UART RX, higher programmable priority
    m.step_instruction();
    assert_eq!(m.cpu.pc, 0x243);
    assert_eq!(m.hw.sfr[0xe1] & 0x40, 0);
    assert_ne!(m.hw.sfr[0xe0] & 8, 0);

    let mut m = machine();
    request(&mut m, 0xe0, 3, 2);
    request(&mut m, 0xe1, 6, 2);
    m.step_instruction();
    assert_eq!(m.cpu.pc, 0x203); // equal PR: earlier vector wins
    assert_ne!(m.hw.sfr[0xe1] & 0x40, 0);
}

#[test]
fn nesting_preserves_lower_requests_and_reti_restores_priority() {
    let mut m = machine();
    request(&mut m, 0xe1, 6, 2); // outer RX ISR
    m.step_instruction(); // vector + EI
    assert_eq!((m.cpu.pc, m.cpu.psw & 6), (0x243, 2));
    request(&mut m, 0xe0, 3, 3); // lower priority: must remain pending
    request(&mut m, 0xe3, 0, 1); // ADC: allowed to nest after EI hold
    m.step_instruction(); // one post-EI NOP in outer ISR
    assert_eq!(m.cpu.pc, 0x244);
    m.step_instruction(); // ADC vector + EI
    assert_eq!((m.cpu.pc, m.cpu.sp), (0x283, 0xfdf8));
    assert_ne!(m.hw.sfr[0xe0] & 8, 0);
    m.step_instruction(); // ADC NOP
    m.step_instruction(); // ADC RETI: restores RX ISR priority
    assert_eq!((m.cpu.pc, m.cpu.psw & 6, m.cpu.sp), (0x244, 2, 0xfdfc));
    m.step_instruction(); // outer RETI satisfies inner RETI hold
    assert_eq!((m.cpu.pc, m.cpu.psw, m.cpu.sp), (0x100, 0x86, 0xfe00));
    m.step_instruction(); // foreground NOP satisfies outer RETI hold
    assert_eq!(m.cpu.pc, 0x101);
    m.step_instruction(); // previously blocked INTP1 is finally accepted
    assert_eq!(m.cpu.pc, 0x203);
    assert_eq!(m.hw.sfr[0xe0] & 8, 0);
    assert_eq!((m.cpu.fault, m.hw.bad_access), (None, None));
}

#[test]
fn masked_request_survives_until_unmasked() {
    let mut m = machine();
    m.hw.sfr[0xe1] = 0x40;
    m.step_instruction();
    assert_eq!((m.cpu.pc, m.hw.sfr[0xe1]), (0x101, 0x40));
    m.hw.sfr[0xe5] &= !0x40;
    m.step_instruction();
    assert_eq!((m.cpu.pc, m.hw.sfr[0xe1]), (0x243, 0));
}
