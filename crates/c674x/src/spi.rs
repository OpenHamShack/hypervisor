//! Polling SPI master subset, from TI SPRUH91D chapter 27. Byte exchanges are
//! logical transfers; PLL/module clock ratios and pin edge timing are not modeled.
use crate::execute::BusError;

pub const FLASH_BYTES: usize = 4 * 1024 * 1024;

/// EN25QH32A read subset. Caller owns the complete erased/populated array.
/// Commands/address order and wrap: ESMT EN25QH32A Rev. C, READ/FAST_READ.
/// Unsupported commands (including program/erase) stop, never report success.
pub(crate) struct Flash<'a> {
    bytes: &'a [u8],
    command: u8,
    count: u8,
    address: usize,
}
impl<'a> Flash<'a> {
    pub fn new(bytes: &'a [u8]) -> Result<Self, BusError> {
        if bytes.len() != FLASH_BYTES {
            return Err(BusError::Device(0x01c41000));
        }
        Ok(Self {
            bytes,
            command: 0,
            count: 0,
            address: 0,
        })
    }
    fn deselect(&mut self) {
        self.command = 0;
        self.count = 0;
        self.address = 0;
    }
    fn exchange(&mut self, value: u8) -> Result<u8, BusError> {
        if self.count == 0 {
            if !matches!(value, 0x03 | 0x0b) {
                return Err(BusError::Device(0x01c4103c));
            }
            self.command = value;
            self.count = 1;
            return Ok(0xff); // DO is high impedance during command/address.
        }
        if self.count <= 3 {
            self.address = ((self.address << 8) | value as usize) & (FLASH_BYTES - 1);
            self.count += 1;
            return Ok(0xff);
        }
        if self.count == 4 && self.command == 0x0b {
            self.count += 1;
            return Ok(0xff);
        }
        let out = self.bytes[self.address];
        self.address = (self.address + 1) & (FLASH_BYTES - 1);
        Ok(out)
    }
}

#[derive(Default)]
pub(crate) struct Spi<'a> {
    regs: [u32; 26],
    flash: Option<(u8, Flash<'a>)>,
    selected: bool,
    received: Option<u16>,
    last: u16,
    pub read_byte: Option<u8>,
}
impl<'a> Spi<'a> {
    pub fn attach_flash(&mut self, cs: u8, bytes: &'a [u8]) -> Result<(), BusError> {
        if cs != 0 || self.flash.is_some() {
            return Err(BusError::Device(0x01c41000));
        }
        self.flash = Some((cs, Flash::new(bytes)?));
        Ok(())
    }
    fn valid(off: u32) -> bool {
        off & 3 == 0 && matches!(off, 0..=0x28 | 0x38..=0x5c | 0x64)
    }
    pub fn read(&mut self, off: u32) -> Result<u32, BusError> {
        if !Self::valid(off) {
            return Err(BusError::Unmapped(0x01c41000 + off));
        }
        Ok(match off {
            0x40 => {
                let out = self
                    .received
                    .take()
                    .map(u32::from)
                    .unwrap_or((1 << 31) | self.last as u32);
                self.regs[4] &= !(1 << 8);
                out
            }
            0x44 => self.last as u32,
            _ => self.regs[(off / 4) as usize],
        })
    }
    fn deselect(&mut self) {
        if let Some((_, flash)) = &mut self.flash {
            flash.deselect();
        }
        self.selected = false;
    }
    pub fn write(&mut self, off: u32, v: u32) -> Result<(), BusError> {
        if !Self::valid(off) {
            return Err(BusError::Unmapped(0x01c41000 + off));
        }
        match off {
            0 => {
                if v & 1 == 0 {
                    self.regs = [0; 26];
                    self.received = None;
                    self.last = 0;
                    self.deselect();
                }
                self.regs[0] = v & 1;
            }
            4 => {
                if v & (1 << 24) == 0 {
                    self.regs[0x3c / 4] &= !0xffff;
                    self.regs[4] &= !0x3ff;
                    self.received = None;
                    self.deselect();
                }
                self.regs[1] = v;
            }
            0x10 => {
                self.regs[4] &= !(v & 0x15f);
                if v & (1 << 8) != 0 {
                    self.received = None;
                }
            }
            0x24 => self.regs[8] |= v,
            0x28 => self.regs[8] &= !v,
            0x1c | 0x40 | 0x44 | 0x64 => {}
            0x38 | 0x3c => {
                let data = if off == 0x38 {
                    (self.regs[15] & !0xffff) | (v & 0xffff)
                } else {
                    v
                };
                self.regs[(off / 4) as usize] = v;
                if self.regs[1] & (1 << 24) != 0 {
                    self.exchange(data)?;
                }
            }
            _ => self.regs[(off / 4) as usize] = v,
        }
        Ok(())
    }
    fn exchange(&mut self, data: u32) -> Result<(), BusError> {
        self.read_byte = None;
        let fmt = self.regs[20 + ((data >> 24) & 3) as usize];
        // Only ordinary master, 8-bit MSB-first transfers are supported here.
        if self.regs[0] != 1
            || self.regs[1] & 0x10103 != 3
            || fmt & 0x70001f != 8
            || fmt >> 8 & 0xff < 2
            || self.regs[5] & 0xe01 != 0xe01
        {
            return Err(BusError::Device(0x01c4103c));
        }
        let Some((cs, flash)) = &mut self.flash else {
            return Err(BusError::Device(0x01c4103c));
        };
        if data & (1 << (16 + *cs)) != 0 {
            return Err(BusError::Device(0x01c4103c));
        }
        if !self.selected {
            flash.deselect();
        }
        self.selected = true;
        let is_data = flash.count >= if flash.command == 0x0b { 5 } else { 4 };
        // Preserve the unread SPIBUF; stop on the unmodeled overrun queue.
        if self.received.is_some() {
            return Err(BusError::Device(0x01c41040));
        }
        let rx = flash.exchange(data as u8)?;
        if is_data {
            self.read_byte = Some(rx);
        }
        self.received = Some(rx as u16);
        self.last = rx as u16;
        self.regs[4] |= (1 << 9) | (1 << 8);
        if data & (1 << 28) == 0 {
            self.deselect();
        }
        Ok(())
    }
}
