use crate::{DecodeError, Instruction, decode16, decode32};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Header(u32);
impl Header {
    pub const fn from_word(word: u32) -> Option<Self> {
        if word >> 28 == 14 {
            Some(Self(word))
        } else {
            None
        }
    }
    pub const fn word(self) -> u32 {
        self.0
    }
    pub const fn expansion(self) -> u8 {
        (self.0 >> 14 & 127) as u8
    }
    pub const fn protected(self) -> bool {
        self.0 & (1 << 20) != 0
    }
    pub const fn high_registers(self) -> bool {
        self.0 & (1 << 19) != 0
    }
    pub const fn data_size(self) -> u8 {
        (self.0 >> 16 & 7) as u8
    }
    pub const fn branches(self) -> bool {
        self.0 & (1 << 15) != 0
    }
    pub const fn saturating(self) -> bool {
        self.0 & (1 << 14) != 0
    }
    pub const fn compact_word(self, index: u8) -> bool {
        index < 7 && self.0 & (1 << (21 + index)) != 0
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Slot {
    pub address: u32,
    pub next_address: u32,
    pub raw: u32,
    pub len: u8,
    /// The p-bit joins this instruction to the *following* instruction.
    pub parallel: bool,
    pub header: Option<Header>,
    /// Unknown encodings retain their framing and address, but cannot execute.
    pub instruction: Result<Instruction, DecodeError>,
}

#[derive(Clone, Copy, Debug)]
pub struct FetchPacket {
    address: u32,
    words: [u32; 8],
    pub header: Option<Header>,
}
impl FetchPacket {
    /// Words are in fetch order; compact halves are ordered low then high as
    /// in SPRUFE8B table 3-16. This API does not guess a memory byte order.
    pub fn from_words(address: u32, words: [u32; 8]) -> Result<Self, DecodeError> {
        if address & 31 != 0 {
            return Err(DecodeError::Unaligned);
        }
        let header = Header::from_word(words[7]);
        if let Some(h) = header {
            for n in 0..7 {
                if !h.compact_word(n) && h.word() >> (n * 2) & 3 != 0 {
                    return Err(DecodeError::InvalidHeader);
                }
            }
        }
        Ok(Self {
            address,
            words,
            header,
        })
    }
    pub fn from_le_bytes(address: u32, bytes: &[u8]) -> Result<Self, DecodeError> {
        if bytes.len() < 32 {
            return Err(DecodeError::Truncated { needed: 32 });
        }
        let mut words = [0; 8];
        for (w, b) in words.iter_mut().zip(bytes.chunks_exact(4)) {
            *w = u32::from_le_bytes(b.try_into().unwrap());
        }
        Self::from_words(address, words)
    }
    pub fn slots(&self) -> Slots<'_> {
        Slots {
            fetch: self,
            offset: 0,
        }
    }
    pub fn at(&self, address: u32) -> Result<Slot, DecodeError> {
        // Locate framing without decoding every earlier instruction. Branches
        // into a packet are legal even if an earlier slot is unsupported.
        let offset = address.wrapping_sub(self.address);
        let limit = if self.header.is_some() { 28 } else { 32 };
        let mut at = 0;
        while at < limit {
            if at == offset {
                return Slots {
                    fetch: self,
                    offset: at as u8,
                }
                .next()
                .ok_or(DecodeError::NotInstruction);
            }
            at += if self.header.is_some_and(|h| h.compact_word((at / 4) as u8)) {
                2
            } else {
                4
            };
        }
        Err(DecodeError::NotInstruction)
    }
}

pub struct Slots<'a> {
    fetch: &'a FetchPacket,
    offset: u8,
}
impl Iterator for Slots<'_> {
    type Item = Slot;
    fn next(&mut self) -> Option<Slot> {
        let f = self.fetch;
        let limit = if f.header.is_some() { 28 } else { 32 };
        if self.offset >= limit {
            return None;
        }
        let offset = self.offset;
        let compact = f.header.is_some_and(|h| h.compact_word(offset / 4));
        let len = if compact { 2 } else { 4 };
        let word = f.words[offset as usize / 4];
        let raw = if compact {
            word >> ((offset % 4) * 8) & 65535
        } else {
            word
        };
        let parallel = if compact {
            f.header.unwrap().word() >> (offset / 2) & 1 != 0
        } else {
            word & 1 != 0
        };
        self.offset += len;
        let next_address = f.address.wrapping_add(if self.offset == limit {
            32
        } else {
            self.offset as u32
        });
        let mut instruction = if compact {
            decode16(raw as u16, f.header.unwrap())
        } else {
            decode32(raw)
        };
        if let Ok(ref mut i) = instruction {
            i.header = f.header;
        }
        Some(Slot {
            address: f.address.wrapping_add(offset as u32),
            next_address,
            raw,
            len,
            parallel,
            header: f.header,
            instruction,
        })
    }
}

/// A stream keeps fetch boundaries while joining execute packets across them.
/// Branch entry into the middle of an execute packet is allowed: only the
/// suffix starting at that address is returned (SPRUFE8B section 3.5.2).
pub struct Stream<'a> {
    base: u32,
    bytes: &'a [u8],
}
impl<'a> Stream<'a> {
    pub fn new(base: u32, bytes: &'a [u8]) -> Result<Self, DecodeError> {
        if base & 31 != 0 {
            return Err(DecodeError::Unaligned);
        }
        Ok(Self { base, bytes })
    }
    pub fn at(&self, address: u32) -> Result<Slot, DecodeError> {
        let packet = address & !31;
        let off = packet
            .checked_sub(self.base)
            .ok_or(DecodeError::NotInstruction)? as usize;
        let bytes = self.bytes.get(off..).ok_or(DecodeError::Truncated {
            needed: off.saturating_add(32),
        })?;
        FetchPacket::from_le_bytes(packet, bytes)?.at(address)
    }
    pub fn execute_packet(&self, address: u32) -> Result<ExecutePacket, DecodeError> {
        let mut slots = [None; 8];
        let mut next = address;
        let mut header = false;
        for n in 0..8 {
            let slot = self.at(next)?;
            header |= slot.header.is_some();
            if n == 7 && header {
                return Err(DecodeError::TooManyParallel);
            }
            next = slot.next_address;
            slots[n] = Some(slot);
            if !slot.parallel {
                return Ok(ExecutePacket {
                    slots,
                    len: (n + 1) as u8,
                    next_address: next,
                });
            }
        }
        Err(DecodeError::TooManyParallel)
    }
}

#[derive(Clone, Copy, Debug)]
pub struct ExecutePacket {
    slots: [Option<Slot>; 8],
    pub len: u8,
    pub next_address: u32,
}
impl ExecutePacket {
    pub fn slots(&self) -> impl Iterator<Item = &Slot> {
        self.slots.iter().flatten()
    }
    pub fn cycles(&self) -> Result<u8, DecodeError> {
        self.slots()
            .try_fold(1, |n, s| Ok(n.max(s.instruction?.cycles())))
    }
}
