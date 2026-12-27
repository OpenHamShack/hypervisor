use c55x::exec::{Cpu, Ram, Reg, StackMode, Trace};
use c55x::peripherals::C5517;

pub fn machine(
    program: &[u8],
    test: impl FnOnce(&mut Cpu, &mut Ram<'_>, &mut C5517<16>, &mut Trace<32>),
) {
    let mut storage = vec![0; Ram::BYTES];
    let mut ram = Ram::new(&mut storage).unwrap();
    ram.load(0x200, program).unwrap();
    let mut cpu = Cpu::new(0x200, StackMode::DualFast);
    cpu.registers.write(Reg::St1, 0x2900); // Native, SXMD, interrupts masked.
    let mut bus = C5517::default();
    let mut trace = Trace::default();
    test(&mut cpu, &mut ram, &mut bus, &mut trace);
}
