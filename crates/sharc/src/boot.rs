//! Borrowed ADSP-214xx loader records. Facts: VisualDSP++ 5.0 Loader and
//! Utilities Manual, rev. 2.5, section 6, tables 6-14..6-17. The caller removes
//! product wrappers, normalizes wire bit order and supplies the bytes AFTER
//! the initial 256 x 48-bit boot kernel. No product-specific offsets live here.

pub const KERNEL_BYTES: usize = 256 * 6;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    Final,
    ZeroData,
    Zero48,
    Init16,
    Init32,
    Init48,
    Init64,
    ZeroExternal8,
    ZeroExternal16,
    InitExternal8,
    InitExternal16,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Block<'a> {
    pub kind: Kind,
    pub count: u32,
    /// Logical word address except external blocks (physical address).
    /// FINAL uses its header for a saved instruction, not a destination.
    pub address: Option<u32>,
    /// Unpadded payload. Zero records have an empty payload.
    pub data: &'a [u8],
    /// Original SPI vector instruction saved in the FINAL header.
    pub saved_instruction: Option<u64>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    Truncated { offset: usize, needed: usize },
    UnsupportedTag { offset: usize, tag: u32 },
    Overflow,
}

pub struct Blocks<'a> {
    bytes: &'a [u8],
    offset: usize,
    finished: bool,
}

impl<'a> Blocks<'a> {
    pub const fn new(bytes: &'a [u8]) -> Self {
        Self {
            bytes,
            offset: 0,
            finished: false,
        }
    }
    pub const fn consumed(&self) -> usize {
        self.offset
    }

    fn take(&mut self, len: usize) -> Result<&'a [u8], Error> {
        let end = self.offset.checked_add(len).ok_or(Error::Overflow)?;
        let result = self.bytes.get(self.offset..end).ok_or(Error::Truncated {
            offset: self.offset,
            needed: len,
        })?;
        self.offset = end;
        Ok(result)
    }

    fn next_block(&mut self) -> Result<Block<'a>, Error> {
        let start = self.offset;
        let header = self.take(12)?;
        let read = |i| u32::from_le_bytes(header[i..i + 4].try_into().unwrap());
        let tag = read(0);
        let count = read(4);
        let address = read(8);
        let (kind, width) = match tag {
            0 => (Kind::Final, 6usize),
            1 => (Kind::ZeroData, 0),
            2 => (Kind::Zero48, 0),
            3 => (Kind::Init16, 2),
            4 => (Kind::Init32, 4),
            5 => (Kind::Init48, 6),
            6 => (Kind::Init64, 8),
            7 => (Kind::ZeroExternal8, 0),
            8 => (Kind::ZeroExternal16, 0),
            9 => (Kind::InitExternal8, 4),
            10 => (Kind::InitExternal16, 4),
            // Multiprocessor records are not ordinary data blocks. Do not
            // silently interpret their IDs/offsets as a destination/count.
            _ => return Err(Error::UnsupportedTag { offset: start, tag }),
        };
        if kind == Kind::Final {
            self.finished = true;
            let data = self.take(KERNEL_BYTES)?;
            return Ok(Block {
                kind,
                count: 256,
                address: None,
                data,
                saved_instruction: Some((u64::from(address) << 16) | u64::from(count >> 16)),
            });
        }
        let count_usize = usize::try_from(count).map_err(|_| Error::Overflow)?;
        let len = count_usize.checked_mul(width).ok_or(Error::Overflow)?;
        let padded = if matches!(kind, Kind::Init16 | Kind::Init48) && count & 1 != 0 {
            len.checked_add(width).ok_or(Error::Overflow)?
        } else {
            len
        };
        let data = &self.take(padded)?[..len];
        Ok(Block {
            kind,
            count,
            address: Some(address),
            data,
            saved_instruction: None,
        })
    }
}

impl<'a> Iterator for Blocks<'a> {
    type Item = Result<Block<'a>, Error>;
    fn next(&mut self) -> Option<Self::Item> {
        if self.finished {
            return None;
        }
        let result = self.next_block();
        if result.is_err() {
            self.finished = true;
        }
        Some(result)
    }
}
