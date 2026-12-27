//! Synthetic instruction differential harness. Contains no private inputs.
use armv6m::{Bus, Cpu};
struct Memory<'a>(&'a mut [u8]);
impl Bus for Memory<'_> {
    fn read(&mut self, a: u32, n: u8) -> u32 {
        let mut v = 0;
        for i in 0..n { v |= u32::from(self.0[(a - 0x1000 + u32::from(i)) as usize]) << (i * 8); }
        v
    }
    fn write(&mut self, a: u32, n: u8, v: u32) {
        for i in 0..n { self.0[(a - 0x1000 + u32::from(i)) as usize] = (v >> (i * 8)) as u8; }
    }
}
/// # Safety
/// Caller supplies 16 registers, one xPSR, and 0x3000 writable bytes.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn armv6m_one(regs: *mut u32, flags: *mut u32, memory: *mut u8) -> u32 {
    let mut cpu = Cpu::new();
    let regs = unsafe { core::slice::from_raw_parts_mut(regs, 16) };
    cpu.r.copy_from_slice(regs);
    cpu.xpsr = unsafe { *flags };
    let mut bus = Memory(unsafe { core::slice::from_raw_parts_mut(memory, 0x3000) });
    cpu.step(&mut bus);
    regs.copy_from_slice(&cpu.r);
    unsafe { *flags = cpu.xpsr; }
    cpu.fault.is_some() as u32
}
