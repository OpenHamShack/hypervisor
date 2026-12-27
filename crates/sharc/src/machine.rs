//! ADSP-21478 internal SRAM and a deterministic, externally clocked IOP model.
//! ADI 21478 data sheet table 4; HRM rev 0.3 chapters 2, 10, 15, 16.
//! No board wiring, sample rate, codec response or radio command is invented.
use crate::execute::{Bus, Fault};
use crate::{ByteOrder, Instruction, Mode, Space, boot, decode, decode_word};

pub const RAM_SHORTS: usize = 0x30000;
pub const IOP_WORDS: usize = 0x5000;

/// Storage is caller-owned; nothing allocates inside the emulator. Zeroed
/// backing represents power-on SRAM only, not an initialized firmware fixture.
pub struct Machine<'a> {
    ram: &'a mut [u16],
    io: &'a mut [u32],
    pub dma_completions: u64,
    pending: u64,
    sysctl: u32,
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LoadError {
    Records(boot::Error),
    Memory(Fault),
    MissingFinal,
    ExternalBlock,
}
impl<'a> Machine<'a> {
    pub fn new(ram: &'a mut [u16], io: &'a mut [u32]) -> Option<Self> {
        if ram.len() != RAM_SHORTS || io.len() != IOP_WORDS {
            return None;
        }
        Some(Self {
            ram,
            io,
            dma_completions: 0,
            pending: 0,
            sysctl: 0,
        })
    }
    // The physical block selected by an alias is independent of DM/PM bus.
    fn location(address: u32, width: u32) -> Option<(usize, usize)> {
        let (bank, offset) = match width {
            16 if (0x100000..0x200000).contains(&address) => {
                let b = ((address - 0x100000) / 0x40000) as usize;
                (b, address - (0x100000 + b as u32 * 0x40000))
            }
            32 if (0x80000..0x100000).contains(&address) => {
                let b = ((address - 0x80000) / 0x20000) as usize;
                (b, (address - (0x80000 + b as u32 * 0x20000)) * 2)
            }
            48 if (0x80000..0x100000).contains(&address) => {
                let b = ((address - 0x80000) / 0x20000) as usize;
                (b, (address - (0x80000 + b as u32 * 0x20000)) * 3)
            }
            64 if (0x40000..0x80000).contains(&address) => {
                let b = ((address - 0x40000) / 0x10000) as usize;
                (b, (address - (0x40000 + b as u32 * 0x10000)) * 4)
            }
            _ => return None,
        };
        let skip = if bank < 2 { 0x24000 } else { 0 };
        let len = if bank < 2 { 0x10000 } else { 0x8000 };
        let offset = offset.checked_sub(skip)? as usize;
        let words = (width / 16) as usize;
        if offset.checked_add(words)? > len {
            return None;
        }
        let base = [0, 0x10000, 0x20000, 0x28000][bank];
        Some((base + offset, words))
    }
    pub fn read_width(&self, address: u32, width: u32) -> Result<u64, Fault> {
        let (off, len) = Self::location(address, width).ok_or(Fault::Bus {
            space: Space::Dm,
            address,
        })?;
        Ok(self.ram[off..off + len]
            .iter()
            .enumerate()
            .fold(0, |v, (i, s)| v | (u64::from(*s) << (i * 16))))
    }
    pub fn write_width(&mut self, address: u32, width: u32, value: u64) -> Result<(), Fault> {
        let (off, len) = Self::location(address, width).ok_or(Fault::Bus {
            space: Space::Dm,
            address,
        })?;
        for i in 0..len {
            self.ram[off + i] = (value >> (i * 16)) as u16;
        }
        Ok(())
    }
    /// Load normalized ADI records after the initial SPI-DMA-loaded kernel.
    /// The external kernel is represented by this parser, not executed.
    /// FINAL restores SPI; this does not supply RECIPS/RSQRTS arithmetic ROM.
    pub fn load(&mut self, records: &[u8], vector_base: u32) -> Result<(), LoadError> {
        let mut final_seen = false;
        for block in boot::Blocks::new(records) {
            let b = block.map_err(LoadError::Records)?;
            let width = match b.kind {
                boot::Kind::Init16 => 16,
                boot::Kind::Init32 => 32,
                boot::Kind::Init48 | boot::Kind::Zero48 | boot::Kind::Final => 48,
                boot::Kind::Init64 => 64,
                boot::Kind::ZeroData => {
                    if b.address.unwrap() >= 0x100000 {
                        16
                    } else {
                        32
                    }
                }
                _ => return Err(LoadError::ExternalBlock),
            };
            let base = b.address.unwrap_or(vector_base);
            let bytes = (width / 8) as usize;
            for i in 0..b.count {
                let mut v = 0;
                if !b.data.is_empty() {
                    for j in 0..bytes {
                        v |= u64::from(b.data[i as usize * bytes + j]) << (8 * j);
                    }
                }
                self.write_width(
                    base.checked_add(i)
                        .ok_or(LoadError::Memory(Fault::UnsupportedMode))?,
                    width,
                    v,
                )
                .map_err(LoadError::Memory)?;
            }
            if b.kind == boot::Kind::Final {
                self.write_width(vector_base + 0x30, 48, b.saved_instruction.unwrap())
                    .map_err(LoadError::Memory)?;
                final_seen = true;
            }
        }
        if final_seen {
            Ok(())
        } else {
            Err(LoadError::MissingFinal)
        }
    }
    pub fn register(&self, address: u32) -> Option<u32> {
        self.io.get(address as usize).copied()
    }
    pub fn latch_interrupt(&mut self, bit: u8) {
        if bit < 42 {
            self.pending |= 1u64 << bit;
        }
    }
    fn sport_base(port: usize) -> u32 {
        [0xc00, 0xc01, 0x400, 0x401, 0x800, 0x801, 0x4800, 0x4801][port]
    }
    fn sport_dma(port: usize, channel: usize) -> u32 {
        (Self::sport_base(port) & !1) + 0x40 + (port as u32 & 1) * 8 + channel as u32 * 4
    }
    fn chain(&mut self, dma: u32, cp: u32) -> Result<(), Fault> {
        // CP is the TCB's internal index (last word), HRM 2-34.
        let address = 0x80000 + (cp & 0x7ffff);
        for offset in 0..4 {
            let value = self.read_width(address.wrapping_sub(offset), 32)? as u32;
            self.io[(dma + offset) as usize] = value;
        }
        Ok(())
    }
    /// One serial word request from an external board clock/frame source.
    /// Receive consumes `input`; output is returned to the caller, with no
    /// path to physical hardware. Completion, not host time, latches PnI.
    pub fn sport_word(
        &mut self,
        port: usize,
        channel: usize,
        input: u32,
    ) -> Result<Option<u32>, Fault> {
        if port >= 8 || channel >= 2 {
            return Err(Fault::UnsupportedMode);
        }
        let ctl = self.io[Self::sport_base(port) as usize];
        let enable = 1 << if channel == 0 { 0 } else { 24 };
        let den = 1 << if channel == 0 { 18 } else { 20 };
        if ctl & enable == 0 || ctl & den == 0 {
            return Ok(None);
        }
        // Packing and companding need a serial bit/FIFO model. Do not silently
        // transfer a different word format.
        if ctl & 0x206 != 0 {
            return Err(Fault::UnsupportedMode);
        }
        let dma = Self::sport_dma(port, channel) as usize;
        let address = 0x80000 + (self.io[dma] & 0x7ffff);
        let transmit = ctl & (1 << 25) != 0;
        let output = if transmit {
            Some(self.read_width(address, 32)? as u32)
        } else {
            self.write_width(address, 32, u64::from(input))?;
            None
        };
        self.io[dma] = self.io[dma].wrapping_add(self.io[dma + 1]) & 0x7ffff;
        self.io[dma + 2] = self.io[dma + 2].wrapping_sub(1) & 0xffff;
        if self.io[dma + 2] == 0 {
            self.dma_completions += 1;
            let cp = self.io[dma + 3];
            let chained = ctl & (1 << if channel == 0 { 19 } else { 21 }) != 0;
            if !chained || cp & (1 << 19) != 0 {
                self.pending |= 1u64 << [17, 14, 18, 15, 19, 16, 27, 22][port];
            }
            if chained && cp & 0x7ffff != 0 {
                self.chain(dma as u32, cp)?;
            } else {
                self.io[Self::sport_base(port) as usize] &= !den;
            }
        }
        Ok(output)
    }
}
impl Bus for Machine<'_> {
    fn fetch(&mut self, pc: u32) -> Result<Instruction, Fault> {
        if (0x100000..0x200000).contains(&pc) {
            let mut bytes = [0; 6];
            let mut len = 0;
            for i in 0..3 {
                if let Ok(v) = self.read_width(pc + i, 16) {
                    bytes[len..len + 2].copy_from_slice(&(v as u16).to_le_bytes());
                    len += 2;
                } else {
                    break;
                }
            }
            decode(&bytes[..len], Mode::Visa, ByteOrder::Little).map_err(Fault::Decode)
        } else {
            decode_word(self.read_width(pc, 48)?, Mode::Isa).map_err(Fault::Decode)
        }
    }
    fn data_width(&self, address: u32) -> u8 {
        if (0x40000..0x80000).contains(&address) {
            64
        } else if (0x100000..0x200000).contains(&address) {
            16
        } else if (0x80000..0x100000).contains(&address)
            && self.sysctl & (1 << (9 + (address - 0x80000) / 0x20000)) != 0
        {
            48
        } else {
            32
        }
    }
    fn read_long(&mut self, address: u32) -> Result<u64, Fault> {
        self.read_width(address, 64)
    }
    fn write_long(&mut self, address: u32, value: u64) -> Result<(), Fault> {
        self.write_width(address, 64, value)
    }
    fn read(&mut self, space: Space, address: u32) -> Result<u64, Fault> {
        if address < 0x40000 {
            if address == 0x30024 {
                return Ok(u64::from(self.sysctl));
            }
            let value = *self
                .io
                .get(address as usize)
                .ok_or(Fault::Bus { space, address })?;
            // DPI edge latch is read-to-clear.
            if address == 0x1c32 {
                self.io[address as usize] = 0;
            }
            return Ok(u64::from(value));
        }
        self.read_width(address, if address >= 0x100000 { 16 } else { 32 })
    }
    fn write(&mut self, space: Space, address: u32, value: u64) -> Result<(), Fault> {
        if address < 0x40000 {
            if address == 0x30024 {
                self.sysctl = value as u32;
                return Ok(());
            }
            let reg = self
                .io
                .get_mut(address as usize)
                .ok_or(Fault::Bus { space, address })?;
            *reg = value as u32;
            // Writing an enabled SPORT chain pointer loads its descriptor.
            for p in 0..8 {
                for c in 0..2 {
                    let dma = Self::sport_dma(p, c);
                    let ctl = self.io[Self::sport_base(p) as usize];
                    if address == dma + 3
                        && ctl & (1 << if c == 0 { 19 } else { 21 }) != 0
                        && value & 0x7ffff != 0
                    {
                        self.chain(dma, value as u32)?;
                    }
                }
            }
            return Ok(());
        }
        self.write_width(address, if address >= 0x100000 { 16 } else { 32 }, value)
    }
    fn read_program(&mut self, address: u32) -> Result<u64, Fault> {
        self.read_width(address, 48)
    }
    fn write_program(&mut self, address: u32, value: u64) -> Result<(), Fault> {
        self.write_width(address, 48, value)
    }
    fn tick(&mut self) -> Result<u64, Fault> {
        let p = self.pending;
        self.pending = 0;
        Ok(p)
    }
}
