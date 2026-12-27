//! C55x instruction encoding decoder, independent of platform and firmware.
//!
//! Facts: TI SPRU374G chapters 2, 3, 5 and 6; SPRU371F section 1.2.2.
//! C5517 packet envelope: SWPU073E section 1.2.2 (v3.x CPU, eight bytes).
//! Code addresses and lengths are bytes; data and I/O addresses are words.
//! An instruction is normally 1..=6 bytes; k23-extended four-byte forms can
//! occupy seven bytes (SPRU371F table 1-1). The older six-byte packet limit
//! does not describe the C5517's eight-byte decoder window.
//!
//! `exec` provides a partial functional interpreter and explicit execution faults;
//! `peripherals` provides a functional C5517 bus. The private IC-9700 harness
//! covers loader/main IDLE; full application and audio execution remain partial.
//! The encoding API is not an execution-ready semantic IR or assembly formatter.
//! `form.syntax()` identifies an operand layout; `fields()` returns its encoded
//! operands without assuming CPU status bits or register values. Repeated
//! field names are distinguished by occurrence, in most-significant-bit order.
//! `address()` describes Smem/Lmem/Baddr addressing without evaluating it.
//! It deliberately does not validate every reserved operand combination or
//! parallel resource conflict. Soft-dual encodings use the packet API. The
//! older opcode table is a baseline, not full C5517
//! instruction coverage.
#![no_std]

pub mod board;
pub mod exec;
mod forms;
mod parallel;
pub mod peripherals;
pub mod peer;
pub mod regcat;
pub mod sar;
pub mod spi;

/// Maximum size of a single extended instruction, including its qualifier.
pub const MAX_INSTRUCTION_BYTES: usize = 7;
pub const MAX_PACKET_BYTES: usize = 8;
pub const FORM_COUNT: usize = forms::FORMS.len();

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DecodeError {
    /// Minimum total input length needed at this boundary.
    Truncated {
        needed: usize,
    },
    /// No documented form matches. No length is guessed.
    Unknown,
    /// An operand/instruction qualifier cannot stand alone.
    StandaloneQualifier,
    OrphanParallel,
    InvalidParallel,
    TooLong,
    /// This prefix encodes two operations; use `decode_packet`.
    RequiresPacket,
}

/// One documented instruction form. Its identity is its pattern, not an index
/// that callers should persist. Fields and syntax use SPRU374G table 6-2 names.
#[derive(Debug, PartialEq, Eq)]
pub struct Form {
    pattern: &'static str,
    syntax: &'static str,
    page: u8,
    mask: u64,
    value: u64,
}

impl Form {
    const fn new(page: u8, pattern: &'static str, syntax: &'static str) -> Self {
        let bytes = pattern.as_bytes();
        assert!(!bytes.is_empty() && bytes.len() <= 40 && bytes.len().is_multiple_of(8));
        let mut mask = 0;
        let mut value = 0;
        let mut i = 0;
        while i < bytes.len() {
            mask = (mask << 1) | (bytes[i] == b'0' || bytes[i] == b'1') as u64;
            value = (value << 1) | (bytes[i] == b'1') as u64;
            i += 1;
        }
        Self {
            pattern,
            syntax,
            page,
            mask,
            value,
        }
    }

    pub const fn pattern(&self) -> &'static str {
        self.pattern
    }
    pub const fn syntax(&self) -> &'static str {
        self.syntax
    }
    /// Page 6-N of SPRU374G; zero denotes a v3 or tool-specific addition.
    pub const fn manual_page(&self) -> u8 {
        self.page
    }
    pub const fn opcode_len(&self) -> usize {
        self.pattern.len() / 8
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Qualifier {
    #[default]
    None,
    MemoryMapped,
    ReadPort,
    WritePort,
    Linear,
    Circular,
}

impl Qualifier {
    fn from_byte(byte: u8) -> Option<Self> {
        Some(match byte {
            0x98 => Self::MemoryMapped,
            0x99 => Self::ReadPort,
            0x9a => Self::WritePort,
            0x9c => Self::Linear,
            0x9d => Self::Circular,
            _ => return None,
        })
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Instruction {
    pub form: &'static Form,
    pub len: u8,
    /// This instruction is the second member of a parallel pair.
    pub parallel: bool,
    pub qualifier: Qualifier,
    opcode: u64,
    extension: u32,
    extension_len: u8,
    // Packed X/Y addressing retains its own C54CM-dependent interpretation.
    dual: Option<u8>,
}

/// Decode one instruction at a known byte boundary. Supply up to eight bytes
/// of lookahead so trailing qualifiers can be attached. With a slice ending
/// immediately after an opcode, the caller declares that no qualifier follows.
/// Extra bytes beyond the instruction and its optional qualifier are ignored.
/// A packed soft-dual prefix returns `RequiresPacket`: its operations share
/// fields and have no independent byte boundaries.
pub fn decode(bytes: &[u8]) -> Result<Instruction, DecodeError> {
    if bytes.first().is_some_and(|b| (0x8a..=0x8f).contains(b)) {
        return Err(DecodeError::RequiresPacket);
    }
    decode_instruction(bytes, true)
}

fn decode_instruction(bytes: &[u8], qualifiers: bool) -> Result<Instruction, DecodeError> {
    if bytes
        .first()
        .copied()
        .and_then(Qualifier::from_byte)
        .is_some()
    {
        return Err(DecodeError::StandaloneQualifier);
    }
    let mut needed = usize::MAX;
    for form in forms::FORMS {
        let base = form.opcode_len();
        let available = bytes.len().min(base);
        let shift = (base - available) * 8;
        let prefix = be(&bytes[..available]);
        if prefix & (form.mask >> shift) != form.value >> shift {
            continue;
        }
        if available < base {
            needed = needed.min(base);
            continue;
        }
        let extension_len = if form.pattern.contains("AAAAAAAI") {
            address_extension_len(bytes[1])
        } else {
            0
        };
        let mut len = base + extension_len;
        if bytes.len() < len {
            return Err(DecodeError::Truncated { needed: len });
        }
        let qualifier = qualifiers
            .then(|| bytes.get(len).copied().and_then(Qualifier::from_byte))
            .flatten();
        if qualifier.is_some() {
            len += 1;
        }
        if len > MAX_INSTRUCTION_BYTES {
            return Err(DecodeError::TooLong);
        }
        let opcode = be(&bytes[..base]);
        return Ok(Instruction {
            form,
            len: len as u8,
            parallel: form.pattern.as_bytes()[7] == b'E' && bytes[0] & 1 != 0,
            qualifier: qualifier.unwrap_or_default(),
            opcode,
            extension: be(&bytes[base..base + extension_len]) as u32,
            extension_len: extension_len as u8,
            dual: None,
        });
    }
    if needed != usize::MAX {
        Err(DecodeError::Truncated { needed })
    } else {
        Err(DecodeError::Unknown)
    }
}

fn be(bytes: &[u8]) -> u64 {
    bytes
        .iter()
        .fold(0, |value, byte| (value << 8) | u64::from(*byte))
}

fn address_extension_len(mode: u8) -> usize {
    match mode {
        0x31 => 3,
        0x11 | 0x51 | 0xd1 | 0xf1 => 2,
        _ if mode & 0x1f == 0x0d || mode & 0x1f == 0x0f => 2,
        _ => 0,
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Field {
    pub name: &'static str,
    pub value: u32,
    pub width: u8,
}

pub struct Fields {
    pattern: &'static str,
    opcode: u64,
    position: usize,
}

impl Iterator for Fields {
    type Item = Field;

    fn next(&mut self) -> Option<Self::Item> {
        let pattern = self.pattern.as_bytes();
        while self.position < pattern.len() {
            let start = self.position;
            let ch = pattern[start];
            if matches!(ch, b'0' | b'1' | b'x') {
                self.position += 1;
                continue;
            }
            // Multi-character field names in table 6-2; others are runs.
            let named = [
                "AAAAAAAI", "SHIFTW", "SHFT", "FSSS", "FDDD", "XSSS", "XDDD", "XACS", "XACD",
            ]
            .iter()
            .find(|name| self.pattern[start..].starts_with(**name));
            self.position += if let Some(name) = named {
                name.len()
            } else {
                pattern[start..].iter().take_while(|b| **b == ch).count()
            };
            let width = self.position - start;
            return Some(Field {
                name: &self.pattern[start..self.position],
                value: ((self.opcode >> (pattern.len() - self.position)) & ((1u64 << width) - 1))
                    as u32,
                width: width as u8,
            });
        }
        None
    }
}

impl Instruction {
    pub fn fields(&self) -> Fields {
        Fields {
            pattern: self.form.pattern,
            opcode: self.opcode,
            position: 0,
        }
    }

    pub fn field(&self, name: &str, occurrence: usize) -> Option<Field> {
        self.fields()
            .filter(|field| field.name == name)
            .nth(occurrence)
    }

    /// Base opcode with bit zero at its least significant end. Extensions and
    /// qualifiers are excluded. For soft-dual members this is the expanded
    /// per-operation opcode, not a contiguous slice of program bytes; consult
    /// `address()` for the original X/Y addressing interpretation.
    pub const fn opcode_bits(&self) -> u64 {
        self.opcode
    }

    pub const fn address_extension(&self) -> Option<u32> {
        if self.extension_len == 0 {
            None
        } else {
            Some(self.extension)
        }
    }

    /// Mnemonic with encoded U, R, and 40 suffixes applied. Built-in parallel
    /// operations remain described by `form.syntax()`.
    pub fn mnemonic(&self) -> Mnemonic {
        self.render_mnemonic(self.form.syntax)
    }

    /// The second built-in operation, when the form contains `::`.
    pub fn builtin_companion(&self) -> Option<Mnemonic> {
        self.form
            .syntax
            .split_once("::")
            .map(|(_, s)| self.render_mnemonic(s.trim()))
    }

    fn render_mnemonic(&self, syntax: &str) -> Mnemonic {
        let mut result = Mnemonic {
            bytes: [0; 16],
            len: 0,
        };
        let template = syntax.split_whitespace().next().unwrap_or("");
        let mut pos = 0;
        while pos < template.len() {
            let rest = &template[pos..];
            let modifier = if rest.starts_with("[R]") {
                Some(("%", "R", 3))
            } else if rest.starts_with("[U]") {
                Some(("u", "U", 3))
            } else if rest.starts_with("[40]") {
                Some(("g", "40", 4))
            } else {
                None
            };
            if let Some((field, suffix, length)) = modifier {
                if self.field(field, 0).is_some_and(|f| f.value != 0) {
                    for byte in suffix.bytes() {
                        result.push(byte);
                    }
                }
                pos += length;
            } else {
                result.push(template.as_bytes()[pos]);
                pos += 1;
            }
        }
        result
    }

    pub fn address(&self) -> Option<Address> {
        if let Some(xy) = self.dual {
            return Some(Address::Dual {
                register: xy >> 3,
                mode: xy & 7,
            });
        }
        let mode = self.field("AAAAAAAI", 0)?.value as u8;
        Some(if mode & 1 == 0 {
            Address::Direct { offset: mode >> 1 }
        } else {
            match mode {
                0x11 => Address::Absolute16(self.extension as u16),
                0x31 => Address::Absolute23(self.extension & 0x7f_ffff),
                0x51 => Address::Port16(self.extension as u16),
                0x71 | 0x91 | 0xb1 => Address::Coefficient {
                    mode,
                    displacement: None,
                },
                0xd1 | 0xf1 => Address::Coefficient {
                    mode,
                    displacement: Some(self.extension as i16),
                },
                _ => Address::Auxiliary {
                    register: mode >> 5,
                    mode: mode & 0x1f,
                    displacement: if self.extension_len == 0 {
                        None
                    } else {
                        Some(self.extension as i16)
                    },
                },
            }
        })
    }

    /// Resolve a byte target from the instruction start, wrapping in 24-bit
    /// program space. Relative displacements are added to the following PC
    /// (SPRU371F section 2.7; SPRU374G branch/call descriptions). For a
    /// parallel pair the caller must include the companion length in `pc`,
    /// so the following PC is the end of the entire packet.
    /// Repeat endpoints are not branch targets.
    pub fn control_flow(&self, pc: u32) -> Flow {
        let name = self.mnemonic();
        match name.as_str() {
            "B" | "BCC" | "BCCU" | "CALL" | "CALLCC" => {
                let target = if let Some(f) = self.fields().find(|f| f.name.starts_with('P')) {
                    Some(f.value & 0xff_ffff)
                } else if let Some(f) = self
                    .fields()
                    .find(|f| f.name.starts_with('L') || f.name.starts_with('l'))
                {
                    // Table 6-2 distinguishes lower-case l (unsigned) from
                    // upper-case L (signed). The l4 field crosses a byte edge.
                    let offset = if f.name.starts_with('l') {
                        f.value as i32
                    } else {
                        ((f.value << (32 - f.width)) as i32) >> (32 - f.width)
                    };
                    Some(
                        pc.wrapping_add(u32::from(self.len))
                            .wrapping_add_signed(offset)
                            & 0xff_ffff,
                    )
                } else {
                    None
                };
                Flow::Branch {
                    target,
                    conditional: matches!(name.as_str(), "BCC" | "BCCU" | "CALLCC"),
                    call: matches!(name.as_str(), "CALL" | "CALLCC"),
                }
            }
            "RET" | "RETCC" => Flow::Return {
                conditional: name.as_str() == "RETCC",
                interrupt: false,
            },
            "RETI" => Flow::Return {
                conditional: false,
                interrupt: true,
            },
            "INTR" | "TRAP" | "RESET" => Flow::Trap,
            _ => Flow::Next,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Address {
    /// Six-bit Xmem/Ymem addressing inside a soft-dual packet (table 6-2).
    /// Mode interpretation depends on C54CM, not just the opcode.
    Dual {
        register: u8,
        mode: u8,
    },
    /// DP-relative, SP-relative, register-bit, or PDP-relative according to
    /// instruction and CPU status. A qualifier may override the address space.
    Direct {
        offset: u8,
    },
    Absolute16(u16),
    Absolute23(u32),
    Port16(u16),
    /// Mode retains the ARMS/C54CM-dependent encoding (SPRU374G table 6-2).
    Auxiliary {
        register: u8,
        mode: u8,
        displacement: Option<i16>,
    },
    Coefficient {
        mode: u8,
        displacement: Option<i16>,
    },
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Flow {
    Next,
    Branch {
        target: Option<u32>,
        conditional: bool,
        call: bool,
    },
    Return {
        conditional: bool,
        interrupt: bool,
    },
    Trap,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Mnemonic {
    bytes: [u8; 16],
    len: usize,
}

impl Mnemonic {
    fn push(&mut self, byte: u8) {
        assert!(self.len < self.bytes.len());
        self.bytes[self.len] = byte;
        self.len += 1;
    }
    pub fn as_str(&self) -> &str {
        // All instruction form names and suffixes are ASCII.
        core::str::from_utf8(&self.bytes[..self.len]).unwrap_or("")
    }
}

impl core::fmt::Display for Mnemonic {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(self.as_str())
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Packet {
    pub first: Instruction,
    pub second: Option<Instruction>,
    pub len: u8,
    /// Operations share packed fields; neither has a separate byte boundary.
    /// Instruction lengths describe their expanded forms and sum to `len`.
    pub soft_dual: bool,
}

/// Decode an ordinary instruction, E-bit pair, or packed soft-dual pair.
/// This checks framing constraints, not all execution-unit resource conflicts.
pub fn decode_packet(bytes: &[u8]) -> Result<Packet, DecodeError> {
    if bytes.first().is_some_and(|b| (0x8a..=0x8f).contains(b)) {
        return parallel::decode_soft(bytes);
    }
    let first = decode(bytes)?;
    if first.parallel {
        return Err(DecodeError::OrphanParallel);
    }
    let next = &bytes[first.len as usize..];
    let second = match decode(next) {
        Ok(second) if second.parallel => Some(second),
        // An E-bit opcode prefix needs its remaining bytes to decide the pair.
        Err(DecodeError::Truncated { needed })
            if next.first().is_some_and(|b| *b < 0x60 && b & 1 == 1) =>
        {
            return Err(DecodeError::Truncated {
                needed: first.len as usize + needed,
            });
        }
        _ => None,
    };
    let len = first.len + second.map_or(0, |i| i.len);
    if let Some(second) = second
        && (len as usize > MAX_PACKET_BYTES
            || first.extension_len != 0
            || second.extension_len != 0
            || first.qualifier != Qualifier::None
            || second.qualifier != Qualifier::None
            || forbids_parallel(first)
            || forbids_parallel(second))
    {
        return Err(DecodeError::InvalidParallel);
    }
    Ok(Packet {
        first,
        second,
        len,
        soft_dual: false,
    })
}

fn forbids_parallel(i: Instruction) -> bool {
    matches!(i.mnemonic().as_str(), "IDLE" | "INTR" | "RESET" | "TRAP")
        || i.form.syntax.starts_with("BCC P24")
        || i.form.syntax.starts_with("CALLCC P24")
}
