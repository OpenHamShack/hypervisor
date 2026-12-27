//! Allocation-free TI boot table reader. Payload is never formatted or retained
//! separately; the caller owns private input. Sizes/destinations are words.
use super::{Bus, BusError, Memory};
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BootError {
    Truncated,
    Signature,
    Address,
    Overlap,
    Trailing,
    Bus(BusError),
}
impl From<BusError> for BootError {
    fn from(e: BusError) -> Self {
        Self::Bus(e)
    }
}
pub struct BootTable<'a> {
    bytes: &'a [u8],
    pub entry: u32,
    registers: u16,
    section_start: usize,
}
struct Reader<'a> {
    bytes: &'a [u8],
    pos: usize,
}
impl Reader<'_> {
    fn word(&mut self) -> Result<u16, BootError> {
        let b = self
            .bytes
            .get(self.pos..self.pos + 2)
            .ok_or(BootError::Truncated)?;
        self.pos += 2;
        Ok(u16::from_be_bytes([b[0], b[1]]))
    }
    fn long(&mut self) -> Result<u32, BootError> {
        Ok((u32::from(self.word()?) << 16) | u32::from(self.word()?))
    }
    fn section(&mut self) -> Result<Option<(u32, &'_ [u8])>, BootError> {
        while self.bytes.get(self.pos..self.pos + 2) == Some(b"  ") {
            self.pos += 2;
        }
        let length = usize::from(self.word()?) * 2;
        if length == 0 {
            return Ok(None);
        }
        let start = self.long()?.checked_mul(2).ok_or(BootError::Address)?;
        if start
            .checked_add(length as u32)
            .is_none_or(|e| e > 0x1000000)
        {
            return Err(BootError::Address);
        }
        let data = self
            .bytes
            .get(self.pos..self.pos + length)
            .ok_or(BootError::Truncated)?;
        self.pos += length;
        Ok(Some((start, data)))
    }
}
impl<'a> BootTable<'a> {
    pub fn parse(bytes: &'a [u8]) -> Result<Self, BootError> {
        let (table, used) = Self::prefix(bytes)?;
        if used != bytes.len() {
            return Err(BootError::Trailing);
        }
        Ok(table)
    }
    /// Read one table at the beginning of a NOR image. The returned extent
    /// excludes following flash contents; all the usual validation still runs.
    pub fn prefix(bytes: &'a [u8]) -> Result<(Self, usize), BootError> {
        let mut r = Reader { bytes, pos: 0 };
        if r.word()? != 0x09aa {
            return Err(BootError::Signature);
        }
        let entry = r.long()?;
        if entry > 0xffffff {
            return Err(BootError::Address);
        }
        let registers = r.word()?;
        for _ in 0..registers {
            r.word()?;
            r.word()?;
        }
        let section_start = r.pos;
        // A bounded-size format permits rescanning to reject overlaps without
        // heap allocation. No writes occur until all structure is validated.
        loop {
            let at = r.pos;
            let Some((start, data)) = r.section()? else {
                break;
            };
            let end = start + data.len() as u32;
            let mut prev = Reader {
                bytes,
                pos: section_start,
            };
            while prev.pos < at {
                let Some((p, d)) = prev.section()? else { break };
                if p < end && start < p + d.len() as u32 {
                    return Err(BootError::Overlap);
                }
            }
        }
        Ok((
            Self {
                bytes: &bytes[..r.pos],
                entry,
                registers,
                section_start,
            },
            r.pos,
        ))
    }
    /// Model the ROM loading this second stage. Never use this to substitute
    /// for the second stage's own main-image transport and copy loop.
    pub fn load(&self, memory: &mut impl Memory, bus: &mut impl Bus) -> Result<(), BootError> {
        let mut r = Reader {
            bytes: self.bytes,
            pos: self.section_start,
        };
        while let Some((a, d)) = r.section()? {
            memory.validate(a, d.len())?;
        }
        let mut regs = Reader {
            bytes: self.bytes,
            pos: 8,
        };
        for _ in 0..self.registers {
            let a = regs.word()?;
            let v = regs.word()?;
            // SPRABP1A table 3: FFFF denotes a delay in CPU clock cycles.
            if a == 0xffff {
                bus.tick(u32::from(v));
            } else {
                bus.write(a, v)?;
            }
        }
        let mut r = Reader {
            bytes: self.bytes,
            pos: self.section_start,
        };
        while let Some((a, d)) = r.section()? {
            for (n, &b) in d.iter().enumerate() {
                memory.write_byte(a + n as u32, b)?;
            }
        }
        Ok(())
    }
}
