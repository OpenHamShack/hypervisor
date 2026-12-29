#![allow(dead_code)]
use rx::{Bus, CodeRange, Cpu};
pub struct Memory {
    pub bytes: Vec<u8>,
    pub reads: u64,
    pub writes: u64,
}
impl Memory {
    pub fn new() -> Self {
        Self {
            bytes: vec![0; 65536],
            reads: 0,
            writes: 0,
        }
    }
    pub fn program(&mut self, pc: u32, code: &[u8]) {
        for (i, b) in code.iter().enumerate() {
            self.bytes[(pc.wrapping_add(i as u32) ^ 3) as usize & 65535] = *b;
        }
    }
    pub fn vector(&mut self, addr: u32, pc: u32) {
        self.write32(addr, pc);
    }
}
impl Bus for Memory {
    fn read8(&mut self, addr: u32) -> u8 {
        self.reads += 1;
        self.bytes[addr as usize & 65535]
    }
    fn write8(&mut self, addr: u32, value: u8) {
        self.writes += 1;
        self.bytes[addr as usize & 65535] = value;
    }
    fn peek8(&self, addr: u32) -> Option<u8> {
        Some(self.bytes[addr as usize & 65535])
    }
}
pub fn machine(code: &[u8]) -> (Cpu<64>, Memory) {
    let mut bus = Memory::new();
    bus.program(0x100, code);
    bus.vector(0xffff_fffc, 0x100);
    let mut cpu = Cpu::new();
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
