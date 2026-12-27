//! Nios II classic (R1 encoding), little endian, without an MMU or caches.
//! Original implementation from Altera's Processor Reference Guide, chapter 8:
//! https://docs.altera.com/r/docs/683620/current/nios-ii-classic-processor-reference-guide/instruction-opcodes
//! R2 is a different ISA encoding, not the IC-9700's R2 mailbox.
//! Bus errors, unsupported instructions, break/trap and divide errors stop at
//! the offending PC. Cache maintenance is inert on this coherent bus.
#![no_std]

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub enum Fault { Bus(u32), Alignment(u32), Instruction(u32), Break, Trap, Divide }

pub trait Bus {
    fn read(&mut self, address: u32, size: u8) -> Result<u32, Fault>;
    fn write(&mut self, address: u32, size: u8, value: u32) -> Result<(), Fault>;
    fn pending(&self) -> u32 { 0 }
}

#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Cpu {
    pub r: [u32; 32],
    pub ctl: [u32; 32],
    pub pc: u32,
    pub exception: u32,
    pub instructions: u64,
    pub fault: Option<Fault>,
}
impl Cpu {
    pub const fn new(reset: u32, exception: u32) -> Self {
        Self { r: [0; 32], ctl: [0; 32], pc: reset, exception, instructions: 0, fault: None }
    }
    pub fn step(&mut self, bus: &mut impl Bus) -> Result<(), Fault> {
        if let Some(f) = self.fault { return Err(f); }
        self.r[0] = 0;
        self.ctl[4] = bus.pending() & self.ctl[3];
        if self.ctl[0] & 1 != 0 && self.ctl[4] != 0 {
            self.ctl[1] = self.ctl[0];
            self.ctl[0] &= !1;
            self.r[29] = self.pc.wrapping_add(4);
            self.pc = self.exception;
        }
        let result = self.execute(bus);
        if let Err(f) = result { self.fault = Some(f); }
        result
    }
    fn execute(&mut self, bus: &mut impl Bus) -> Result<(), Fault> {
        aligned(self.pc, 4)?;
        let w = bus.read(self.pc, 4)?;
        let (a, b, c) = ((w >> 27) as usize, ((w >> 22) & 31) as usize, ((w >> 17) & 31) as usize);
        let (x, y) = (self.r[a], self.r[b]);
        let u = (w >> 6) & 65535;
        let s = u as i16 as i32 as u32;
        let address = x.wrapping_add(s);
        let mut next = self.pc.wrapping_add(4);
        let op = w & 63;
        let mut target = b;
        let value = match op {
            0 | 1 => {
                if op == 0 { self.r[31] = next; }
                next = (next & 0xf0000000) | ((w >> 6) << 2);
                None
            }
            0x04 => Some(address),
            0x08 => Some(((x as i32) >= (s as i32)) as u32),
            0x10 => Some(((x as i32) < (s as i32)) as u32),
            0x18 => Some((x != s) as u32),
            0x20 => Some((x == s) as u32),
            0x28 => Some((x >= s) as u32),
            0x30 => Some((x < s) as u32),
            0x0c => Some(x & u), 0x14 => Some(x | u), 0x1c => Some(x ^ u),
            0x2c => Some(x & (u << 16)), 0x34 => Some(x | (u << 16)), 0x3c => Some(x ^ (u << 16)),
            0x24 => Some(x.wrapping_mul(s)),
            0x06 | 0x0e | 0x16 | 0x1e | 0x26 | 0x2e | 0x36 => {
                let take = match op {
                    0x06 => true, 0x0e => (x as i32) >= (y as i32), 0x16 => (x as i32) < (y as i32),
                    0x1e => x != y, 0x26 => x == y, 0x2e => x >= y, _ => x < y,
                };
                if take { next = next.wrapping_add(s); }
                aligned(next, 4)?;
                None
            }
            0x03 | 0x07 | 0x0b | 0x0f | 0x17 | 0x23 | 0x27 | 0x2b | 0x2f | 0x37 => {
                let n = match op & 31 { 3 | 7 => 1, 11 | 15 => 2, _ => 4 };
                aligned(address, n)?;
                let v = bus.read(address, n)?;
                Some(match op & 31 { 7 => v as u8 as i8 as i32 as u32, 15 => v as u16 as i16 as i32 as u32, _ => v })
            }
            0x05 | 0x0d | 0x15 | 0x25 | 0x2d | 0x35 => {
                let n = match op & 31 { 5 => 1, 13 => 2, _ => 4 };
                aligned(address, n)?;
                bus.write(address, n, y)?;
                None
            }
            0x13 | 0x1b | 0x33 | 0x3b => None, // coherent cache maintenance
            0x3a => {
                target = c;
                let k = (w >> 6) & 31;
                let ext = (w >> 11) & 63;
                match ext {
                    0x01 => { self.ctl[0] = self.ctl[1]; next = self.r[29]; None }
                    0x09 => { self.ctl[0] = self.ctl[2]; next = self.r[30]; None }
                    0x02 => Some(x.rotate_left(k)), 0x03 => Some(x.rotate_left(y & 31)),
                    0x0b => Some(x.rotate_right(y & 31)),
                    0x04 | 0x0c | 0x29 | 0x36 => None,
                    0x05 | 0x0d | 0x1d => {
                        if ext == 0x1d { self.r[c] = next; }
                        aligned(x, 4)?; next = x; None
                    }
                    0x06 => Some(!(x | y)), 0x0e => Some(x & y), 0x16 => Some(x | y), 0x1e => Some(x ^ y),
                    0x07 => Some(((x as u64 * y as u64) >> 32) as u32),
                    0x17 => Some((((x as i32 as i64) * y as i64) >> 32) as u32),
                    0x1f => Some((((x as i32 as i64) * (y as i32 as i64)) >> 32) as u32),
                    0x27 => Some(x.wrapping_mul(y)),
                    0x08 => Some(((x as i32) >= (y as i32)) as u32),
                    0x10 => Some(((x as i32) < (y as i32)) as u32),
                    0x18 => Some((x != y) as u32), 0x20 => Some((x == y) as u32),
                    0x28 => Some((x >= y) as u32), 0x30 => Some((x < y) as u32),
                    0x12 => Some(x << k), 0x13 => Some(x << (y & 31)),
                    0x1a => Some(x >> k), 0x1b => Some(x >> (y & 31)),
                    0x3a => Some(((x as i32) >> k) as u32), 0x3b => Some(((x as i32) >> (y & 31)) as u32),
                    0x1c => Some(next),
                    0x24 | 0x25 => {
                        if y == 0 { return Err(Fault::Divide); }
                        if ext == 0x24 { Some(x / y) }
                        else { Some((x as i32).wrapping_div(y as i32) as u32) }
                    }
                    0x26 => Some(self.ctl[k as usize]),
                    0x2e => { if k != 4 { self.ctl[k as usize] = x; } None }
                    0x31 => Some(x.wrapping_add(y)), 0x39 => Some(x.wrapping_sub(y)),
                    0x2d => return Err(Fault::Trap), 0x34 => return Err(Fault::Break),
                    _ => return Err(Fault::Instruction(w)),
                }
            }
            _ => return Err(Fault::Instruction(w)),
        };
        if let Some(v) = value && target != 0 { self.r[target] = v; }
        self.r[0] = 0;
        self.pc = next;
        self.instructions += 1;
        Ok(())
    }
}
fn aligned(address: u32, size: u8) -> Result<(), Fault> {
    if address & (u32::from(size) - 1) != 0 { Err(Fault::Alignment(address)) } else { Ok(()) }
}
