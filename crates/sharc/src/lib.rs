//! SHARC ADSP-214xx encoding decoder and partial functional interpreter.
//!
//! Independently implemented from Analog Devices' SHARC Processor Programming
//! Reference, revision 2.4 (April 2013), chapters 9, 10 and 12. No firmware or
//! third-party decoder code is used here. Both normal-word ISA and short-word
//! VISA are supported. A caller must select the address space: identical bits
//! can have different meanings in ISA and VISA (notably type 10 vs type 2c).
//!
//! Operands remain encoded when their interpretation depends on MODE1, SIMD,
//! circular addressing or the peripheral memory map. This is not a legality
//! checker: reserved operand combinations, parallel resource conflicts and
//! instructions forbidden in delay slots are not validated by the decoder.
//! `execute` adds a faulting functional core; `machine` adds borrowed SRAM and
//! SPORT DMA. See the crate README for execution limits and private boot status.
//! Unknown instruction
//! prefixes are errors; the decoder never advances over an unknown opcode.
#![no_std]

pub mod boot;
pub mod compute;
pub mod execute;
pub mod machine;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    /// One PC unit is a 48-bit normal word.
    Isa,
    /// One PC unit is a 16-bit short word. Instructions occupy 1..=3 units.
    Visa,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ByteOrder {
    Little,
    Big,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DecodeError {
    /// Total bytes needed at this instruction boundary, not additional bytes.
    Truncated {
        needed: usize,
    },
    Unknown,
    /// Bits above the 48-bit instruction window were set.
    OutsideWord,
}

/// Chapter 10 instruction types. The number is ADI's type number. Types 23
/// and 24 are not assigned in the reference. Width distinguishes a/b/c forms.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Format {
    pub number: u8,
    pub bits: u8,
}

impl Format {
    pub const fn suffix(self) -> char {
        match self.bits {
            48 => 'a',
            32 => 'b',
            _ => 'c',
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Instruction {
    /// Always MSB aligned in a 48-bit window, including short VISA forms.
    word: u64,
    mode: Mode,
    pub format: Format,
}

/// Decode bytes in fetch order. For VISA, byte order applies *within each
/// 16-bit short word*, not to the whole variable-length instruction. For ISA,
/// byte order applies to the whole six-byte word. Bus bit reversal/boot packing
/// belong to the loader, not this API.
pub fn decode(bytes: &[u8], mode: Mode, order: ByteOrder) -> Result<Instruction, DecodeError> {
    let needed = if mode == Mode::Isa { 6 } else { 2 };
    if bytes.len() < needed {
        return Err(DecodeError::Truncated { needed });
    }
    if mode == Mode::Isa {
        let mut word = 0;
        for i in 0..6 {
            let shift = if order == ByteOrder::Little { i } else { 5 - i };
            word |= u64::from(bytes[i]) << (shift * 8);
        }
        return decode_word(word, mode);
    }
    let mut word = 0;
    for i in 0..core::cmp::min(bytes.len() / 2, 3) {
        let pair = [bytes[2 * i], bytes[2 * i + 1]];
        let short = match order {
            ByteOrder::Little => u16::from_le_bytes(pair),
            ByteOrder::Big => u16::from_be_bytes(pair),
        };
        word |= u64::from(short) << (32 - 16 * i);
    }
    // Types with an optional omitted compute field use bits 22..16 as the
    // discriminator. The first short word alone cannot determine their size.
    let prefix = (word >> 40) as u8;
    if bytes.len() < 4 && (matches!(prefix, 0x04 | 0x08 | 0x09) || (0x20..=0x7f).contains(&prefix))
    {
        return Err(DecodeError::Truncated { needed: 4 });
    }
    let instruction = decode_word(word, mode)?;
    let needed = instruction.byte_len();
    if bytes.len() < needed {
        return Err(DecodeError::Truncated { needed });
    }
    Ok(instruction)
}

/// Decode a numeric 48-bit word/window. Short forms must already be MSB
/// aligned. Bits below a short instruction are ignored (they may be the next
/// instruction in the fetch buffer).
pub fn decode_word(word: u64, mode: Mode) -> Result<Instruction, DecodeError> {
    if word >> 48 != 0 {
        return Err(DecodeError::OutsideWord);
    }
    let prefix = (word >> 40) as u8;
    let visa = mode == Mode::Visa;
    let omitted_compute = visa && (word >> 16) & 0x7f == 0x3f;
    let compute_width = if omitted_compute { 32 } else { 48 };
    let (number, bits) = match prefix {
        0x00 => {
            let number = if word & (3 << 38) == 0 { 21 } else { 22 };
            (
                number,
                if visa && word & (1 << 32) != 0 {
                    16
                } else {
                    48
                },
            )
        }
        0x01 => (
            2,
            if visa && word & (1 << 39) != 0 {
                32
            } else {
                48
            },
        ),
        // Type 6's shift-only form has its own prefix; it must not be
        // mistaken for a compute or a shift with a memory transfer. See
        // also SHARC+ programming reference, fig. 14-18 (legacy format).
        0x02 => (6, 48),
        0x04 => (7, compute_width),
        0x06 | 0x07 => (8, 48),
        0x08 | 0x09 => (9, compute_width),
        0x0a | 0x0b => (
            11,
            if visa && word & (1 << 39) != 0 {
                16
            } else {
                48
            },
        ),
        0x0c | 0x0d => (12, 48),
        0x0e => (13, 48),
        0x0f => (
            17,
            if visa && word & (1 << 39) != 0 {
                32
            } else {
                48
            },
        ),
        0x10..=0x13 => (14, 48),
        0x14 => (18, 48),
        0x16 => (19, 48),
        0x17 => (20, 48),
        0x18 if matches!(word >> 24, 0x180400 | 0x184400) => (25, 48),
        0x19 if word == 0x190000000000 => (25, 48),
        0x19 if visa && word >> 32 == 0x1901 => (25, 16),
        0x20..=0x3f => (1, compute_width),
        0x40..=0x5f => (3, compute_width),
        0x60..=0x6f => (4, compute_width),
        0x70..=0x7f => (5, compute_width),
        0x80..=0x8f => (6, 48),
        0x90..=0x9f => {
            if !visa {
                (16, 48)
            } else if word & (1 << 36) != 0 {
                (3, 16)
            } else {
                match (word >> 34) & 7 {
                    0 => (16, 48),
                    1 => (16, 32),
                    2 => (15, 32),
                    _ => return Err(DecodeError::Unknown),
                }
            }
        }
        0xa0..=0xbf => (15, 48),
        0xc0..=0xcf if visa => (2, 16),
        0xc0..=0xff if !visa => (10, 48),
        _ => return Err(DecodeError::Unknown),
    };
    let mask = ((1u64 << bits) - 1) << (48 - bits);
    Ok(Instruction {
        word: word & mask,
        mode,
        format: Format { number, bits },
    })
}

/// Condition/termination code (table 10-4). Code 15 is NOT LCE for IF,
/// LCE for UNTIL; code 31 is TRUE for IF, FOREVER for UNTIL.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Condition(pub u8);

impl Condition {
    pub const TRUE: Self = Self(31);
    pub const fn is_unconditional(self) -> bool {
        self.0 == 31
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Target {
    Absolute(u32),
    Relative(i32),
    /// Pre-modify PM(I,M); these registers are not updated by the branch.
    Indirect {
        index: u8,
        modifier: u8,
    },
}

impl Target {
    /// Relative offsets use the address of the branch instruction itself.
    /// PC addresses are words in ISA and short words in VISA, never bytes.
    pub const fn resolve(self, pc: u32) -> Option<u32> {
        match self {
            Self::Absolute(address) => Some(address),
            Self::Relative(offset) => Some(pc.wrapping_add_signed(offset)),
            Self::Indirect { .. } => None,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Flow {
    Next,
    Branch {
        target: Target,
        call: bool,
        condition: Condition,
        delay_slots: u8,
    },
    Return {
        interrupt: bool,
        condition: Condition,
        delay_slots: u8,
    },
    /// Hardware loops do not transfer control at the DO instruction. The
    /// endpoint is inclusive. Counter/termination operands remain encoded.
    Loop {
        end: Target,
    },
    /// IDLE resumes after an interrupt; an analysis may follow its successor.
    Idle,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Space {
    Dm,
    Pm,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Address {
    Direct(u32),
    Register {
        index: u8,
        modifier: u8,
        post_modify: bool,
    },
    Offset {
        index: u8,
        offset: i32,
        post_modify: bool,
    },
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct MemoryAccess {
    pub space: Space,
    pub address: Address,
    pub write: bool,
    pub long_word: bool,
    /// Universal register code, or None for an immediate store (type 16).
    pub register: Option<u8>,
}

const fn signed(value: u32, width: u32) -> i32 {
    ((value << (32 - width)) as i32) >> (32 - width)
}

impl Instruction {
    pub const fn word(self) -> u64 {
        self.word
    }
    pub const fn mode(self) -> Mode {
        self.mode
    }
    pub const fn byte_len(self) -> usize {
        self.format.bits as usize / 8
    }
    pub const fn pc_units(self) -> u32 {
        match self.mode {
            Mode::Isa => 1,
            Mode::Visa => self.format.bits as u32 / 16,
        }
    }
    /// Encoded bit-field access, using the reference's 47..0 numbering.
    /// Useful for secondary operands not given a semantic wrapper here.
    pub const fn field(self, lsb: u8, width: u8) -> u32 {
        assert!(width <= 32 && width > 0 && (lsb as u16 + width as u16) <= 48);
        ((self.word >> lsb) & ((1u64 << width) - 1)) as u32
    }
    pub const fn flag(self, bit: u8) -> bool {
        self.field(bit, 1) != 0
    }

    pub fn condition(self) -> Condition {
        let conditional = match self.format.number {
            2 => self.format.bits == 48,
            3 => self.format.bits != 16,
            4..=11 | 13 => true,
            _ => false,
        };
        if conditional {
            Condition(self.field(33, 5) as u8)
        } else {
            Condition::TRUE
        }
    }

    pub fn flow(self) -> Flow {
        let condition = self.condition();
        let relative = |lsb, width| Target::Relative(signed(self.field(lsb, width), width as u32));
        let indirect = || Target::Indirect {
            index: 8 + self.field(30, 3) as u8,
            modifier: 8 + self.field(27, 3) as u8,
        };
        let prefix = self.field(40, 8);
        match self.format.number {
            8 | 9 => Flow::Branch {
                target: match prefix {
                    6 => Target::Absolute(self.field(0, 24)),
                    7 => relative(0, 24),
                    8 => indirect(),
                    _ => relative(27, 6),
                },
                call: self.flag(39),
                condition,
                delay_slots: if self.flag(26) { 2 } else { 0 },
            },
            10 => Flow::Branch {
                target: if self.flag(45) {
                    relative(27, 6)
                } else {
                    indirect()
                },
                call: false,
                condition,
                delay_slots: 0,
            },
            11 => Flow::Return {
                interrupt: prefix == 0x0b,
                condition,
                delay_slots: if self.flag(if self.format.bits == 16 { 38 } else { 26 }) {
                    2
                } else {
                    0
                },
            },
            12 | 13 => Flow::Loop {
                end: relative(0, 24),
            },
            22 => Flow::Idle,
            25 if prefix == 0x18 => Flow::Branch {
                target: if self.flag(38) {
                    relative(0, 24)
                } else {
                    Target::Absolute(self.field(0, 24))
                },
                call: false,
                condition: Condition::TRUE,
                delay_slots: 2,
            },
            _ => Flow::Next,
        }
    }

    /// Parallel compute subinstruction. A no-compute VISA marker is not a
    /// computation; neither are the unused low bits of a short instruction.
    pub fn computation(self) -> Option<compute::Compute> {
        match (self.format.number, self.format.bits) {
            (2, 16) => Some(compute::Compute::short(self.field(32, 12) as u16)),
            (2, 32) => Some(compute::Compute::full(self.field(16, 23))),
            (6, _) => Some(compute::Compute::immediate(
                self.field(0, 23),
                self.field(27, 4) as u8,
            )),
            (1..=5 | 7 | 9..=11, 48) => {
                let bits = self.field(0, 23);
                if bits == 0 {
                    None
                } else {
                    Some(compute::Compute::full(bits))
                }
            }
            _ => None,
        }
    }

    /// Type 17 immediate load: register, encoded value, immediate width.
    /// This preserves the encoding rather than guessing a host signed type.
    pub fn immediate_load(self) -> Option<(u8, u32, u8)> {
        if self.format.number != 17 {
            return None;
        }
        let (value, width) = if self.format.bits == 32 {
            (self.field(16, 16), 16)
        } else {
            (self.field(0, 32), 32)
        };
        Some((self.field(32, 7) as u8, value, width))
    }

    /// Explicit memory operations. Parallel compute and SIMD companion
    /// accesses are separate: this reports encoded PEx accesses only.
    pub fn memory_accesses(self) -> [Option<MemoryAccess>; 2] {
        let f = |lsb, width| self.field(lsb, width) as u8;
        let space = |pm| if pm { Space::Pm } else { Space::Dm };
        let dag = |pm: bool| if pm { 8 } else { 0 };
        let regaddr = |i, m, post_modify| Address::Register {
            index: i,
            modifier: m,
            post_modify,
        };
        let access = |pm, address, write, long_word, register| {
            Some(MemoryAccess {
                space: space(pm),
                address,
                write,
                long_word,
                register,
            })
        };
        let single = match self.format.number {
            1 => {
                return [
                    access(
                        false,
                        regaddr(f(41, 3), f(38, 3), true),
                        self.flag(44),
                        false,
                        Some(f(33, 4)),
                    ),
                    access(
                        true,
                        regaddr(8 + f(30, 3), 8 + f(27, 3), true),
                        self.flag(37),
                        false,
                        Some(f(23, 4)),
                    ),
                ];
            }
            3 if self.format.bits == 16 => access(
                false,
                regaddr(f(41, 3), f(38, 3), true),
                self.flag(37),
                false,
                Some(f(32, 4)),
            ),
            3 => {
                let pm = self.flag(32);
                access(
                    pm,
                    regaddr(dag(pm) + f(41, 3), dag(pm) + f(38, 3), self.flag(44)),
                    self.flag(31),
                    self.flag(30),
                    Some(f(23, 7)),
                )
            }
            4 => {
                let pm = self.flag(40);
                access(
                    pm,
                    Address::Offset {
                        index: dag(pm) + f(41, 3),
                        offset: signed(self.field(27, 6), 6),
                        post_modify: self.flag(38),
                    },
                    self.flag(39),
                    false,
                    Some(f(23, 4)),
                )
            }
            6 if self.field(44, 4) == 8 => {
                let pm = self.flag(32);
                access(
                    pm,
                    regaddr(dag(pm) + f(41, 3), dag(pm) + f(38, 3), true),
                    self.flag(31),
                    false,
                    Some(f(23, 4)),
                )
            }
            10 => access(
                false,
                regaddr(f(41, 3), f(38, 3), true),
                self.flag(44),
                false,
                Some(f(23, 4)),
            ),
            14 => access(
                self.flag(41),
                Address::Direct(self.field(0, 32)),
                self.flag(40),
                self.flag(39),
                Some(f(32, 7)),
            ),
            15 if self.format.bits == 48 => {
                let pm = self.flag(44);
                access(
                    pm,
                    Address::Offset {
                        index: dag(pm) + f(41, 3),
                        offset: self.field(0, 32) as i32,
                        post_modify: false,
                    },
                    self.flag(40),
                    self.flag(39),
                    Some(f(32, 7)),
                )
            }
            15 => {
                let pm = self.flag(37);
                access(
                    pm,
                    Address::Offset {
                        index: dag(pm) + f(41, 3),
                        offset: signed(self.field(16, 7), 7),
                        post_modify: false,
                    },
                    self.flag(40),
                    self.flag(39),
                    Some(f(23, 7)),
                )
            }
            16 => {
                let pm = self.flag(37);
                access(
                    pm,
                    regaddr(dag(pm) + f(41, 3), dag(pm) + f(38, 3), true),
                    true,
                    false,
                    None,
                )
            }
            _ => None,
        };
        [single, None]
    }
}
