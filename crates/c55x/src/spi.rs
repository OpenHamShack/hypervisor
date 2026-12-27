//! C5517 SPI master, SPRUH16B chapter 13. An external target must complete
//! each character; register access alone never manufactures receive data.
use crate::exec::BusError;

pub mod flash;

/// Output is the complete left-aligned shift register; only the `bits` most
/// significant bits are clocked. Input to `complete` is right-aligned.
pub struct Transfer {
    pub select: u8,
    pub bits: u8,
    pub output: u32,
    /// First character following a CS assertion, including after reset.
    pub first: bool,
    pub last: bool,
}
#[derive(Default)]
pub struct Spi {
    regs: [u16; 10],
    count: u16,
    pending: Option<Transfer>,
    busy: bool,
}
impl Spi {
    pub fn take_transfer(&mut self) -> Option<Transfer> {
        self.pending.take()
    }
    pub fn complete(&mut self, input: u32) -> Result<(), BusError> {
        if !self.busy || self.pending.is_some() {
            return Err(BusError::NotReady);
        }
        let bits = ((self.regs[5] >> 3) & 31) + 1;
        let input = input & (u32::MAX >> (32 - bits));
        self.regs[8] = input as u16;
        self.regs[9] = (input >> 16) as u16;
        self.busy = false;
        self.regs[6] = 2;
        self.regs[7] = self.count;
        self.count += 1;
        if self.count > self.regs[4] & 0xfff {
            self.regs[6] |= 4;
            self.count = 0;
        }
        Ok(())
    }
    pub(crate) fn read(&mut self, p: u16) -> Result<u16, BusError> {
        let n = usize::from(p - 0x3000);
        let value = self.regs[n];
        if n == 6 {
            self.regs[6] &= 1;
        }
        Ok(value)
    }
    pub(crate) fn write(&mut self, p: u16, value: u16) -> Result<(), BusError> {
        let n = usize::from(p - 0x3000);
        if n == 6 || n == 7 {
            return Err(BusError::ReadOnly);
        }
        if n == 1 {
            if self.busy && value & 0x4000 == 0 {
                return Err(BusError::NotReady);
            }
            if value & 0x4000 != 0 {
                *self = Self::default();
            }
            self.regs[1] = value & 0x8000;
            return Ok(());
        }
        if self.busy {
            return Err(BusError::NotReady);
        }
        // Interrupt-generating transfers need peripheral aggregation support.
        if n == 4 && value & 0xc000 != 0 {
            return Err(BusError::Unsupported);
        }
        if n == 5 {
            if self.regs[1] & 0x8000 == 0 {
                return Err(BusError::NotReady);
            }
            if !matches!(value & 3, 1 | 2) {
                return Err(BusError::Unsupported);
            }
            if self.count != 0 && value & 0x3000 != self.regs[5] & 0x3000 {
                return Err(BusError::Unsupported);
            }
            let bits = ((value >> 3) & 31) as u8 + 1;
            self.pending = Some(Transfer {
                select: ((value >> 12) & 3) as u8,
                bits,
                output: (u32::from(self.regs[9]) << 16) | u32::from(self.regs[8]),
                first: self.count == 0,
                last: self.count == self.regs[4] & 0xfff,
            });
            self.busy = true;
            self.regs[6] = 1;
        }
        self.regs[n] = value
            & match n {
                0 => 0xffff,
                2 | 3 => 0x1f1f,
                4 => 0xcfff,
                5 => 0x30fb,
                _ => 0xffff,
            };
        Ok(())
    }
}
