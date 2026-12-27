//! Functional 24-bit serial NOR, with caller-owned copy-on-write storage.
//! Shared 03/0B/02/01/05/06/04/20/52/D8/C7/60 command semantics; this is not
//! identification of a board part. ID/SFDP bytes require explicit configuration.
use super::Transfer;
use crate::exec::BusError;

const SECTOR: usize = 4096;
const PAGE: usize = 256;

/// One lazily copied erase sector. No Debug: contents can be private.
#[derive(Clone)]
pub struct Sector {
    address: Option<u32>,
    bytes: [u8; SECTOR],
}
impl Sector {
    pub const EMPTY: Self = Self {
        address: None,
        bytes: [0xff; SECTOR],
    };
}

#[derive(Clone, Copy)]
enum Phase {
    Command,
    Address(u8),
    Dummy,
    Read,
    Status,
    Id,
    Sfdp,
    Program,
    WriteStatus,
    End,
}

/// Address/count observation only; never contains payload bytes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ReadSpan {
    pub address: u32,
    pub bytes: u32,
}

/// Command metadata only, including for a rejected command.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CommandSpan {
    pub opcode: u8,
    pub address: Option<u32>,
    /// Data bytes clocked, excluding command, address and dummy clocks.
    pub bytes: u32,
}

#[derive(Clone, Copy)]
enum Operation {
    Program(u32),
    Status,
    Erase { start: u32, end: u32 },
}

/// No Debug implementation: backing bytes and wire data may be private.
/// No file handles, allocation, or mutable access to the backing. Exhausting
/// the caller's sector arena fails before starting an operation.
pub struct Flash<'a> {
    bytes: &'a [u8],
    overlay: &'a mut [Sector],
    select: u8,
    active: bool,
    phase: Phase,
    input: u8,
    bits: u8,
    address: u32,
    output_bit: u8,
    output_byte: u8,
    span: Option<ReadSpan>,
    command: Option<CommandSpan>,
    wel: bool,
    busy: u32,
    pending: Option<Operation>,
    page: [u8; PAGE],
    touched: [bool; PAGE],
    status_write: Option<u8>,
    jedec: &'a [u8],
    sfdp: &'a [u8],
    pub transactions: u64,
    pub reads: u64,
    pub programs: u64,
    pub erases: u64,
}

impl<'a> Flash<'a> {
    /// Partial dumps are allowed. Accesses outside supplied bytes fail; neither
    /// capacity mirroring nor an erased tail is inferred. Without an arena,
    /// modifying commands fail with QueueFull (WREN/status still work).
    pub fn new(bytes: &'a [u8], select: u8) -> Result<Self, BusError> {
        Self::with_overlay(bytes, select, &mut [])
    }

    pub fn with_overlay(
        bytes: &'a [u8],
        select: u8,
        overlay: &'a mut [Sector],
    ) -> Result<Self, BusError> {
        if bytes.is_empty() || bytes.len() > 1 << 24 || select > 3 {
            return Err(BusError::Unsupported);
        }
        for sector in overlay.iter_mut() {
            sector.address = None;
        }
        Ok(Self {
            bytes,
            overlay,
            select,
            active: false,
            phase: Phase::Command,
            input: 0,
            bits: 0,
            address: 0,
            output_bit: 0,
            output_byte: 0xff,
            span: None,
            command: None,
            wel: false,
            busy: 0,
            pending: None,
            page: [0xff; PAGE],
            touched: [false; PAGE],
            status_write: None,
            jedec: &[],
            sfdp: &[],
            transactions: 0,
            reads: 0,
            programs: 0,
            erases: 0,
        })
    }

    /// Supply independently established part data. There is no default vendor
    /// ID or fabricated SFDP table; absent data makes those opcodes fail.
    pub fn identity(&mut self, jedec: &'a [u8], sfdp: &'a [u8]) {
        self.jedec = jedec;
        self.sfdp = sfdp;
    }

    pub fn status(&self) -> u8 {
        u8::from(self.busy != 0) | (u8::from(self.wel) << 1)
    }

    /// Bounded functional time, independent of host speed and polling rate.
    /// The harness advances one tick per committed CPU packet. Status write
    /// takes 16 ticks, program 32, erase 256, chip erase 1024. These are not
    /// silicon timings.
    pub fn tick(&mut self, ticks: u32) {
        self.busy = self.busy.saturating_sub(ticks);
        if self.busy == 0
            && let Some(operation) = self.pending.take() {
            // W25Q32JV: WEL resets on completion, including WRSR.
            self.wel = false;
            match operation {
                Operation::Status => (),
                Operation::Program(base) => {
                    let sector = self.sector_index(base).unwrap();
                    for n in 0..PAGE {
                        if self.touched[n] {
                            self.overlay[sector].bytes[(base as usize % SECTOR) + n] &=
                                self.page[n];
                        }
                    }
                }
                Operation::Erase { start, end } => {
                    for sector in self.overlay.iter_mut() {
                        if sector.address.is_some_and(|a| a >= start && a < end) {
                            sector.bytes.fill(0xff);
                        }
                    }
                }
            }
        }
    }

    /// Abort an incomplete frame, without accepting a staged mutation or WREN.
    /// A fresh Transfer::first also aborts the previous frame (controller reset).
    pub fn deselect(&mut self) {
        self.active = false;
    }

    pub fn read_span(&self) -> Option<ReadSpan> {
        self.span
    }
    pub fn command_span(&self) -> Option<CommandSpan> {
        self.command
    }
    pub fn overlay_sectors(&self) -> usize {
        self.overlay.iter().filter(|s| s.address.is_some()).count()
    }

    fn sector_index(&self, address: u32) -> Option<usize> {
        let base = address & !(SECTOR as u32 - 1);
        self.overlay.iter().position(|s| s.address == Some(base))
    }
    fn read(&self, address: u32) -> Result<u8, BusError> {
        let original = *self.bytes.get(address as usize).ok_or(BusError::Unmapped)?;
        Ok(self.sector_index(address).map_or(original, |n| {
            self.overlay[n].bytes[address as usize % SECTOR]
        }))
    }
    fn reserve(&mut self, start: u32, end: u32) -> Result<(), BusError> {
        if end as usize > self.bytes.len() || start >= end {
            return Err(BusError::Unmapped);
        }
        let needed = (start..end)
            .step_by(SECTOR)
            .filter(|a| self.sector_index(*a).is_none())
            .count();
        if needed > self.overlay.iter().filter(|s| s.address.is_none()).count() {
            return Err(BusError::QueueFull);
        }
        for address in (start..end).step_by(SECTOR) {
            if self.sector_index(address).is_none() {
                let sector = self
                    .overlay
                    .iter_mut()
                    .find(|s| s.address.is_none())
                    .unwrap();
                let end = (address as usize + SECTOR).min(self.bytes.len());
                sector.bytes.fill(0xff);
                sector.bytes[..end - address as usize]
                    .copy_from_slice(&self.bytes[address as usize..end]);
                sector.address = Some(address);
            }
        }
        Ok(())
    }

    fn accept(&mut self) -> Result<(), BusError> {
        // Only whole, complete commands can change state at CS rising.
        if self.bits != 0 || self.output_bit != 0 {
            return Err(BusError::Unsupported);
        }
        let command = self.command.ok_or(BusError::Unsupported)?;
        let op = command.opcode;
        match self.phase {
            Phase::End => match op {
                0x06 => self.wel = true,
                0x04 => self.wel = false,
                0x20 | 0x52 | 0xd8 | 0x60 | 0xc7 => {
                    let size = match op {
                        0x20 => 4096,
                        0x52 => 32768,
                        0xd8 => 65536,
                        _ => self.bytes.len() as u32,
                    };
                    let start = if matches!(op, 0x60 | 0xc7) {
                        0
                    } else {
                        self.address & !(size - 1)
                    };
                    self.reserve(start, start + size)?;
                    self.pending = Some(Operation::Erase {
                        start,
                        end: start + size,
                    });
                    self.busy = if matches!(op, 0x60 | 0xc7) { 1024 } else { 256 };
                    self.erases += 1;
                }
                _ => return Err(BusError::Unsupported),
            },
            Phase::WriteStatus if command.bytes == 1 => {
                // The pre-correction path clears protection. Nonzero part-
                // specific protection/QE/SRP needs an identified part model.
                if self.status_write.is_none_or(|v| v & !3 != 0) {
                    return Err(BusError::Unsupported);
                }
                self.pending = Some(Operation::Status);
                self.busy = 16;
            }
            Phase::Program if command.bytes > 0 => {
                let base = self.address & !(PAGE as u32 - 1);
                let sector = base & !(SECTOR as u32 - 1);
                self.reserve(sector, sector + SECTOR as u32)?;
                self.pending = Some(Operation::Program(base));
                self.busy = 32;
                self.programs += 1;
            }
            Phase::Read | Phase::Status | Phase::Id | Phase::Sfdp => (),
            _ => return Err(BusError::Unsupported),
        }
        Ok(())
    }

    fn receive(&mut self, byte: u8) -> Result<(), BusError> {
        self.phase = match self.phase {
            Phase::Command => {
                self.command = Some(CommandSpan {
                    opcode: byte,
                    address: None,
                    bytes: 0,
                });
                // Real parts ignore most commands while busy. Fail closed so
                // unsupported sequencing is visible, rather than losing writes.
                if self.busy != 0 && byte != 0x05 {
                    return Err(BusError::NotReady);
                }
                if matches!(byte, 0x01 | 0x02 | 0x20 | 0x52 | 0xd8 | 0x60 | 0xc7) && !self.wel {
                    return Err(BusError::ReadOnly);
                }
                match byte {
                    0x03 | 0x0b | 0x02 | 0x20 | 0x52 | 0xd8 => Phase::Address(3),
                    0x5a if !self.sfdp.is_empty() => Phase::Address(3),
                    0x9f if !self.jedec.is_empty() => Phase::Id,
                    0x05 => Phase::Status,
                    0x01 => Phase::WriteStatus,
                    0x06 | 0x04 | 0x60 | 0xc7 => Phase::End,
                    _ => return Err(BusError::Unsupported),
                }
            }
            Phase::Address(remaining) => {
                self.address = (self.address << 8) | u32::from(byte);
                if remaining > 1 {
                    Phase::Address(remaining - 1)
                } else {
                    let command = self.command.as_mut().unwrap();
                    command.address = Some(self.address);
                    match command.opcode {
                        0x03 | 0x0b => {
                            self.span = Some(ReadSpan {
                                address: self.address,
                                bytes: 0,
                            });
                            if command.opcode == 0x0b {
                                Phase::Dummy
                            } else {
                                Phase::Read
                            }
                        }
                        0x5a => Phase::Dummy,
                        0x02 => Phase::Program,
                        _ => Phase::End,
                    }
                }
            }
            Phase::Dummy => {
                if self.command.unwrap().opcode == 0x5a {
                    Phase::Sfdp
                } else {
                    Phase::Read
                }
            }
            Phase::WriteStatus => {
                self.status_write = Some(byte);
                self.command.as_mut().unwrap().bytes += 1;
                Phase::WriteStatus
            }
            Phase::Program => {
                let command = self.command.as_mut().unwrap();
                let offset = (self.address as usize + command.bytes as usize) % PAGE;
                // The page latch wraps; later clocks replace earlier latch
                // bytes, then completion applies the NOR 1->0 rule once.
                self.page[offset] = byte;
                self.touched[offset] = true;
                command.bytes += 1;
                Phase::Program
            }
            _ => return Err(BusError::Unsupported),
        };
        Ok(())
    }

    pub fn transfer(&mut self, transfer: &Transfer) -> Result<u32, BusError> {
        if transfer.select != self.select || !(1..=32).contains(&transfer.bits) {
            return Err(BusError::Unsupported);
        }
        if transfer.first {
            self.phase = Phase::Command;
            self.input = 0;
            self.bits = 0;
            self.address = 0;
            self.output_bit = 0;
            self.span = None;
            self.command = None;
            self.status_write = None;
            // Do not overwrite the pending operation's page latch while busy.
            if self.busy == 0 {
                self.page.fill(0xff);
                self.touched.fill(false);
            }
            self.active = true;
            self.transactions += 1;
        } else if !self.active {
            return Err(BusError::NotReady);
        }
        let result = self.shift(transfer);
        if result.is_err() || transfer.last {
            self.active = false;
        }
        result
    }

    fn shift(&mut self, transfer: &Transfer) -> Result<u32, BusError> {
        let mut result = 0;
        for bit in 0..transfer.bits {
            let input = (transfer.output >> (31 - bit)) as u8 & 1;
            let output = match self.phase {
                Phase::Read | Phase::Status | Phase::Id | Phase::Sfdp => {
                    if self.output_bit == 0 {
                        self.output_byte = match self.phase {
                            Phase::Read => self.read(self.address)?,
                            Phase::Status => self.status(),
                            Phase::Id => *self
                                .jedec
                                .get(self.address as usize)
                                .ok_or(BusError::Unmapped)?,
                            Phase::Sfdp => *self
                                .sfdp
                                .get(self.address as usize)
                                .ok_or(BusError::Unmapped)?,
                            _ => unreachable!(),
                        };
                    }
                    let out = (self.output_byte >> (7 - self.output_bit)) & 1;
                    self.output_bit += 1;
                    if self.output_bit == 8 {
                        self.output_bit = 0;
                        self.command.as_mut().unwrap().bytes += 1;
                        if !matches!(self.phase, Phase::Status) {
                            self.address = self.address.wrapping_add(1) & 0xff_ffff;
                        }
                        if matches!(self.phase, Phase::Read) {
                            self.reads += 1;
                            self.span.as_mut().unwrap().bytes += 1;
                        }
                    }
                    out
                }
                _ => {
                    self.input = (self.input << 1) | input;
                    self.bits += 1;
                    if self.bits == 8 {
                        let byte = self.input;
                        self.bits = 0;
                        self.input = 0;
                        self.receive(byte)?;
                    }
                    1 // MISO undriven before data.
                }
            };
            result = (result << 1) | u32::from(output);
        }
        if transfer.last {
            self.accept()?;
        }
        Ok(result)
    }
}
