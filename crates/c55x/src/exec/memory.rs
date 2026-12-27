//! C5517 datasheet 6.2.1: 64 KiB DARAM and 256 KiB SARAM.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BusError {
    Unmapped,
    ReadOnly,
    NotReady,
    QueueFull,
    Unsupported,
}

/// Word-addressed I/O. Unknown accesses must be reported by the implementation;
/// returning zero for an unimplemented port is not a successful read.
pub trait Bus {
    fn read(&mut self, port: u16) -> Result<u16, BusError>;
    fn write(&mut self, port: u16, value: u16) -> Result<(), BusError>;
    fn tick(&mut self, _cycles: u32) {}
    /// Apply the device's idle configuration; return whether CPU clocks stop.
    fn idle(&mut self) -> bool {
        true
    }
    /// Pending maskable interrupt bits in IFR0/IFR1 layout.
    fn interrupts(&self) -> u32 {
        0
    }
}

/// Byte-addressed unified program/data storage. CPU MMR aliases are handled
/// before data accesses reach this trait. Implementations must validate before
/// changing storage. Debug formatting must not disclose private payloads.
pub trait Memory {
    fn read_byte(&self, address: u32) -> Result<u8, BusError>;
    fn write_byte(&mut self, address: u32, value: u8) -> Result<(), BusError>;
    fn validate(&self, address: u32, length: usize) -> Result<(), BusError>;
}
pub struct Ram<'a> {
    bytes: &'a mut [u8],
}
impl<'a> Ram<'a> {
    pub const BYTES: usize = 0x50000;
    pub fn new(bytes: &'a mut [u8]) -> Result<Self, BusError> {
        if bytes.len() != Self::BYTES {
            return Err(BusError::Unmapped);
        }
        Ok(Self { bytes })
    }
    pub fn load(&mut self, address: u32, data: &[u8]) -> Result<(), BusError> {
        self.validate(address, data.len())?;
        self.bytes[address as usize..address as usize + data.len()].copy_from_slice(data);
        Ok(())
    }
    pub fn word(&self, address: u32) -> Result<u16, BusError> {
        let a = address.checked_mul(2).ok_or(BusError::Unmapped)?;
        self.validate(a, 2)?;
        Ok(u16::from_be_bytes([
            self.bytes[a as usize],
            self.bytes[a as usize + 1],
        ]))
    }
}
impl Memory for Ram<'_> {
    fn validate(&self, address: u32, length: usize) -> Result<(), BusError> {
        if (address as usize)
            .checked_add(length)
            .is_some_and(|e| e <= self.bytes.len())
        {
            Ok(())
        } else {
            Err(BusError::Unmapped)
        }
    }
    fn read_byte(&self, address: u32) -> Result<u8, BusError> {
        self.bytes
            .get(address as usize)
            .copied()
            .ok_or(BusError::Unmapped)
    }
    fn write_byte(&mut self, address: u32, value: u8) -> Result<(), BusError> {
        *self
            .bytes
            .get_mut(address as usize)
            .ok_or(BusError::Unmapped)? = value;
        Ok(())
    }
}
