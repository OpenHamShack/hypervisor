//! Small, independent ARMv6-M interpreter. No host pointers in guest state.
//! Instruction encodings and exception frames: Arm DDI0419C / PM0215.
//! Cycles are scheduling units (one per instruction, not pipeline timings).
#![no_std]

pub trait Bus {
    fn read(&mut self, address: u32, size: u8) -> u32;
    fn write(&mut self, address: u32, size: u8, value: u32);
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub enum Fault { Instruction(u32, u16), Branch(u32) }

#[derive(Clone)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Cpu {
    pub r: [u32; 16],
    pub xpsr: u32,
    pub primask: bool,
    pub control: u32,
    pub psp: u32,
    msp: u32,
    pub sleeping: bool,
    pub instructions: u64,
    pub fault: Option<Fault>,
}

impl Default for Cpu { fn default() -> Self { Self::new() } }
impl Cpu {
    pub const fn new() -> Self {
        Self { r: [0; 16], xpsr: 1 << 24, primask: false, control: 0, psp: 0,
            msp: 0, sleeping: false, instructions: 0, fault: None }
    }
    pub fn reset(&mut self, bus: &mut impl Bus) {
        *self = Self::new();
        self.r[13] = bus.read(0, 4);
        self.r[15] = bus.read(4, 4) & !1;
    }
    pub fn exception(&self) -> u32 { self.xpsr & 63 }
    pub fn same_state(&self, other: &Self) -> bool {
        self.r == other.r && self.xpsr == other.xpsr && self.primask == other.primask
            && self.control == other.control && self.msp == other.msp && self.psp == other.psp
            && self.sleeping == other.sleeping && self.fault == other.fault
    }
    fn process_stack(&self) -> bool { self.exception() == 0 && self.control & 2 != 0 }
    /// The NVIC chooses a strictly higher priority before calling this.
    pub fn enter(&mut self, bus: &mut impl Bus, number: u32) {
        let process = self.process_stack();
        let sp = self.r[13];
        let aligned = sp & 4 != 0;
        let base = (sp - 32) & !7;
        for (i, value) in [self.r[0], self.r[1], self.r[2], self.r[3], self.r[12],
            self.r[14], self.r[15], self.xpsr | ((aligned as u32) << 9)].into_iter().enumerate() {
            bus.write(base + i as u32 * 4, 4, value);
        }
        self.r[14] = if self.exception() != 0 { 0xfffffff1 }
            else if process { 0xfffffffd } else { 0xfffffff9 };
        if process { self.psp = base; self.r[13] = self.msp; } else { self.r[13] = base; }
        self.xpsr = (self.xpsr & 0xf0000000) | (1 << 24) | number;
        self.r[15] = bus.read(number * 4, 4) & !1;
        self.sleeping = false;
    }
    fn branch(&mut self, bus: &mut impl Bus, value: u32) {
        if value >= 0xfffffff1 && self.exception() != 0 {
            let process = value & 4 != 0;
            if process { self.msp = self.r[13]; self.r[13] = self.psp; }
            let sp = self.r[13];
            for (i, reg) in [0, 1, 2, 3, 12, 14, 15].into_iter().enumerate() {
                self.r[reg] = bus.read(sp + i as u32 * 4, 4);
            }
            self.xpsr = bus.read(sp + 28, 4);
            self.r[13] = sp + 32 + if self.xpsr & 512 != 0 { 4 } else { 0 };
            self.xpsr &= !512;
            if process { self.psp = self.r[13]; }
        } else if value & 1 == 0 {
            self.fault = Some(Fault::Branch(value));
        } else { self.r[15] = value & !1; }
    }
    fn nz(&mut self, value: u32) -> u32 {
        self.xpsr = (self.xpsr & 0x3fffffff) | (value & 0x80000000) | ((value == 0) as u32) << 30;
        value
    }
    fn carry(&mut self, on: bool) { self.xpsr = (self.xpsr & !(1 << 29)) | (on as u32) << 29; }
    fn add(&mut self, a: u32, b: u32, carry: bool) -> u32 {
        let sum = a as u64 + b as u64 + carry as u64;
        let result = sum as u32;
        self.nz(result);
        self.carry(sum >> 32 != 0);
        let signed = a as i32 as i64 + b as i32 as i64 + carry as i64;
        self.xpsr = (self.xpsr & !(1 << 28)) | ((signed != result as i32 as i64) as u32) << 28;
        result
    }
    fn shift(&mut self, value: u32, kind: u32, n: u32) -> u32 {
        if n == 0 { return self.nz(value); }
        let (result, carry) = match kind {
            0 if n < 32 => (value << n, value >> (32 - n) & 1 != 0),
            0 => (0, n == 32 && value & 1 != 0),
            1 if n < 32 => (value >> n, value >> (n - 1) & 1 != 0),
            1 => (0, n == 32 && value >> 31 != 0),
            2 => (((value as i32) >> n.min(31)) as u32, value >> ((n - 1).min(31)) & 1 != 0),
            _ => { let v = value.rotate_right(n & 31); (v, v >> 31 != 0) },
        };
        self.carry(carry);
        self.nz(result)
    }
    fn condition(&self, c: u32) -> bool {
        let n = self.xpsr >> 31 != 0;
        let z = self.xpsr & (1 << 30) != 0;
        let carry = self.xpsr & (1 << 29) != 0;
        let v = self.xpsr & (1 << 28) != 0;
        let result = match c >> 1 { 0 => z, 1 => carry, 2 => n, 3 => v,
            4 => carry && !z, 5 => n == v, 6 => !z && n == v, _ => true };
        result ^ (c & 1 != 0)
    }
    fn reg(&self, r: usize, pc: u32) -> u32 { if r == 15 { pc + 4 } else { self.r[r] } }
    pub fn step(&mut self, bus: &mut impl Bus) {
        if self.fault.is_some() || self.sleeping { return; }
        let pc = self.r[15];
        let h = bus.read(pc, 2) as u16;
        let op = u32::from(h);
        self.r[15] = pc.wrapping_add(2);
        self.instructions += 1;
        let d = (op & 7) as usize;
        let m = ((op >> 3) & 7) as usize;
        let n = ((op >> 6) & 7) as usize;
        match op {
            0x0000..=0x17ff => {
                let kind = op >> 11;
                let imm = (op >> 6) & 31;
                self.r[d] = self.shift(self.r[m], kind, if imm == 0 && kind != 0 { 32 } else { imm });
            }
            0x1800..=0x1fff => {
                let b = if op & 0x400 != 0 { n as u32 } else { self.r[n] };
                self.r[d] = if op & 0x200 != 0 { self.add(self.r[m], !b, true) } else { self.add(self.r[m], b, false) };
            }
            0x2000..=0x3fff => {
                let rd = ((op >> 8) & 7) as usize;
                let imm = op & 255;
                match op >> 11 & 3 {
                    0 => self.r[rd] = self.nz(imm),
                    1 => { self.add(self.r[rd], !imm, true); }
                    2 => self.r[rd] = self.add(self.r[rd], imm, false),
                    _ => self.r[rd] = self.add(self.r[rd], !imm, true),
                }
            }
            0x4000..=0x43ff => {
                let a = self.r[d]; let b = self.r[m]; let carry = self.xpsr & (1 << 29) != 0;
                let value = match op >> 6 & 15 {
                    0 => self.nz(a & b), 1 => self.nz(a ^ b),
                    2 => self.shift(a, 0, b & 255), 3 => self.shift(a, 1, b & 255),
                    4 => self.shift(a, 2, b & 255), 5 => self.add(a, b, carry),
                    6 => self.add(a, !b, carry), 7 => self.shift(a, 3, b & 255),
                    8 => { self.nz(a & b); return; }, 9 => self.add(0, !b, true),
                    10 => { self.add(a, !b, true); return; },
                    11 => { self.add(a, b, false); return; },
                    12 => self.nz(a | b), 13 => self.nz(a.wrapping_mul(b)),
                    14 => self.nz(a & !b), _ => self.nz(!b),
                };
                self.r[d] = value;
            }
            0x4400..=0x47ff => {
                let rd = d | ((op as usize >> 4) & 8);
                let rm = ((op >> 3) & 15) as usize;
                let a = self.reg(rd, pc); let b = self.reg(rm, pc);
                match op >> 8 & 3 {
                    0 => { let v = a.wrapping_add(b); self.r[rd] = if rd == 15 { v & !1 } else if rd == 13 { v & !3 } else { v }; }
                    1 => { self.add(a, !b, true); }
                    2 => self.r[rd] = if rd == 15 { b & !1 } else if rd == 13 { b & !3 } else { b },
                    _ => { if op & 0x80 != 0 { self.r[14] = (pc + 2) | 1; } self.branch(bus, b); }
                }
            }
            0x4800..=0x4fff => self.r[((op >> 8) & 7) as usize] = bus.read(((pc + 4) & !3) + (op & 255) * 4, 4),
            0x5000..=0x5fff => {
                let address = self.r[m].wrapping_add(self.r[n]);
                match op >> 9 & 7 {
                    0 => bus.write(address, 4, self.r[d]), 1 => bus.write(address, 2, self.r[d]),
                    2 => bus.write(address, 1, self.r[d]),
                    3 => self.r[d] = bus.read(address, 1) as i8 as i32 as u32,
                    4 => self.r[d] = bus.read(address, 4), 5 => self.r[d] = bus.read(address, 2),
                    6 => self.r[d] = bus.read(address, 1),
                    _ => self.r[d] = bus.read(address, 2) as i16 as i32 as u32,
                }
            }
            0x6000..=0x8fff => {
                let size = if op >= 0x8000 { 2 } else if op & 0x1000 != 0 { 1 } else { 4 };
                let address = self.r[m].wrapping_add(((op >> 6) & 31) * size as u32);
                if op & 0x800 != 0 { self.r[d] = bus.read(address, size); }
                else { bus.write(address, size, self.r[d]); }
            }
            0x9000..=0x9fff => {
                let rd = ((op >> 8) & 7) as usize; let address = self.r[13] + (op & 255) * 4;
                if op & 0x800 != 0 { self.r[rd] = bus.read(address, 4); } else { bus.write(address, 4, self.r[rd]); }
            }
            0xa000..=0xafff => self.r[((op >> 8) & 7) as usize] =
                (if op & 0x800 != 0 { self.r[13] } else { (pc + 4) & !3 }).wrapping_add((op & 255) * 4),
            0xb000..=0xb0ff => { let offset = (op & 127) * 4;
                self.r[13] = if op & 128 != 0 { self.r[13].wrapping_sub(offset) } else { self.r[13].wrapping_add(offset) }; }
            0xb200..=0xb2ff => self.r[d] = match op >> 6 & 3 {
                0 => self.r[m] as i16 as i32 as u32, 1 => self.r[m] as i8 as i32 as u32,
                2 => self.r[m] & 65535, _ => self.r[m] & 255 },
            0xb400..=0xb5ff => {
                let list = (op & 255) | ((op & 256) << 6);
                let mut address = self.r[13] - list.count_ones() * 4;
                self.r[13] = address;
                for r in 0..15 { if list & (1 << r) != 0 { bus.write(address, 4, self.r[r]); address += 4; } }
            }
            0xb662 => self.primask = false,
            0xb672 => self.primask = true,
            0xba00..=0xba3f => self.r[d] = self.r[m].swap_bytes(),
            0xba40..=0xba7f => self.r[d] = (self.r[m] & 0x00ff00ff) << 8 | (self.r[m] & 0xff00ff00) >> 8,
            0xbac0..=0xbaff => self.r[d] = (self.r[m] as u16).swap_bytes() as i16 as i32 as u32,
            0xbc00..=0xbdff => {
                let list = (op & 255) | ((op & 256) << 7);
                let mut address = self.r[13]; let mut branch = None;
                for r in 0..16 { if list & (1 << r) != 0 {
                    let v = bus.read(address, 4); address += 4;
                    if r == 15 { branch = Some(v); } else { self.r[r] = v; }
                } }
                self.r[13] = address;
                if let Some(v) = branch { self.branch(bus, v); }
            }
            0xbf00 | 0xbf10 | 0xbf40 => {},
            0xbf20 | 0xbf30 => self.sleeping = true,
            0xc000..=0xcfff => {
                let rn = ((op >> 8) & 7) as usize; let mut address = self.r[rn];
                for r in 0..8 { if op & (1 << r) != 0 {
                    if op & 0x800 != 0 { self.r[r] = bus.read(address, 4); } else { bus.write(address, 4, self.r[r]); }
                    address += 4;
                } }
                if op & 0x800 == 0 || op & (1 << rn) == 0 { self.r[rn] = address; }
            }
            0xd000..=0xddff => { if self.condition(op >> 8 & 15) { self.r[15] = (pc + 4).wrapping_add(((op as u8 as i8 as i32) * 2) as u32); } }
            0xdf00..=0xdfff => self.enter(bus, 11),
            0xe000..=0xe7ff => self.r[15] = (pc + 4).wrapping_add((((op << 21) as i32) >> 20) as u32),
            0xf000..=0xf7ff => {
                let second = bus.read(pc + 2, 2);
                self.r[15] = pc + 4;
                if second & 0xd000 == 0xd000 {
                    let s = (op >> 10) & 1; let j1 = (second >> 13) & 1; let j2 = (second >> 11) & 1;
                    let offset = s << 24 | (!(j1 ^ s) & 1) << 23 | (!(j2 ^ s) & 1) << 22
                        | (op & 1023) << 12 | (second & 2047) << 1;
                    self.r[14] = (pc + 4) | 1;
                    self.r[15] = (pc + 4).wrapping_add((((offset << 7) as i32) >> 7) as u32);
                } else if op == 0xf3ef && second & 0xf000 == 0x8000 {
                    let value = match second & 255 {
                        0 => self.xpsr & 0xf8000000,
                        1 => self.xpsr & 0xf800003f,
                        2 => self.xpsr & 0xff00fc00,
                        3 => self.xpsr,
                        5 => self.xpsr & 63,
                        6 => self.xpsr & 0x0700fc00,
                        7 => self.xpsr & 0x0700fc3f,
                        8 => if self.process_stack() { self.msp } else { self.r[13] },
                        9 => if self.process_stack() { self.r[13] } else { self.psp },
                        16 => self.primask as u32, 20 => self.control, _ => 0,
                    };
                    self.r[((second >> 8) & 15) as usize] = value;
                } else if op & 0xfff0 == 0xf380 && second & 0xff00 == 0x8800 {
                    let value = self.r[(op & 15) as usize];
                    match second & 255 {
                        0..=3 => self.xpsr = (self.xpsr & 0x07ffffff) | (value & 0xf8000000),
                        8 => { if self.process_stack() { self.msp = value & !3; } else { self.r[13] = value & !3; } }
                        9 => { if self.process_stack() { self.r[13] = value & !3; } else { self.psp = value & !3; } }
                        16 => self.primask = value & 1 != 0,
                        20 => { let before = self.process_stack(); self.control = value & 3;
                            if before != self.process_stack() { if before { self.psp = self.r[13]; self.r[13] = self.msp; }
                                else { self.msp = self.r[13]; self.r[13] = self.psp; } } }
                        _ => {},
                    }
                } else if op == 0xf3bf && matches!(second, 0x8f4f | 0x8f5f | 0x8f6f) { }
                else { self.fault = Some(Fault::Instruction(pc, h)); }
            }
            _ => self.fault = Some(Fault::Instruction(pc, h)),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    struct Ram([u8; 4096]);
    impl Bus for Ram {
        fn read(&mut self, a: u32, n: u8) -> u32 { let mut v = 0;
            for i in 0..n { v |= (self.0[(a + i as u32) as usize] as u32) << (8 * i); } v }
        fn write(&mut self, a: u32, n: u8, v: u32) {
            for i in 0..n { self.0[(a + i as u32) as usize] = (v >> (8 * i)) as u8; } }
    }
    #[test]
    fn nested_exception_frames_align_and_restore_both_stacks() {
        let mut bus = Ram([0; 4096]);
        bus.write(0, 4, 0xf04); bus.write(4, 4, 0x101);
        bus.write(16*4, 4, 0x201); bus.write(17*4, 4, 0x301);
        // Original handlers: BX LR. They return through EXC_RETURN.
        bus.write(0x200, 2, 0x4770); bus.write(0x300, 2, 0x4770);
        let mut cpu = Cpu::new(); cpu.reset(&mut bus);
        cpu.r[0] = 0x12345678; cpu.xpsr |= 1 << 29;
        let original = cpu.clone();
        cpu.enter(&mut bus, 16);
        assert_eq!(cpu.r[13], 0xee0); assert_eq!(cpu.r[14], 0xfffffff9);
        assert_ne!(bus.read(0xefc, 4) & 512, 0);
        cpu.enter(&mut bus, 17);
        assert_eq!(cpu.r[14], 0xfffffff1);
        cpu.step(&mut bus); assert_eq!(cpu.exception(), 16);
        cpu.step(&mut bus); assert!(cpu.same_state(&original));
        cpu.control = 2; cpu.msp = 0xf00; cpu.r[13] = 0xd04;
        cpu.psp = cpu.r[13];
        let original = cpu.clone();
        cpu.enter(&mut bus, 16);
        assert_eq!(cpu.r[14], 0xfffffffd); assert_eq!(cpu.r[13], 0xf00);
        cpu.step(&mut bus); assert!(cpu.same_state(&original));
    }
    #[test]
    fn unsupported_instructions_stop_without_executing_the_next_store() {
        let mut bus = Ram([0; 4096]);
        bus.write(0, 4, 0xf00); bus.write(4, 4, 0x101);
        bus.write(0x100, 2, 0xde00); bus.write(0x102, 2, 0x6008);
        let mut cpu = Cpu::new(); cpu.reset(&mut bus); cpu.r[1] = 0x400; cpu.r[0] = 0xffffffff;
        cpu.step(&mut bus); cpu.step(&mut bus);
        assert_eq!(cpu.fault, Some(Fault::Instruction(0x100, 0xde00)));
        assert_eq!(bus.read(0x400, 4), 0);
    }
}
