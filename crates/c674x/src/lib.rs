//! Clean-room C674x encoding decoder. Source: TI SPRUFE8B, July 2010.
//!
//! Covers the C64x+/C67x+ instruction encodings of the C674x, including the
//! compact maps in appendices C-H. The `execute` module interprets a documented
//! subset; successful decoding does not imply execution support.
//! Fields are *encoded bit slices*, not normalized semantic operands: repeated
//! names distinguish pieces of a split field in decreasing opcode-bit order.
//! Register pairs, compact immediate remapping, and implicit operands require
//! the cited manual page. Reserved operand combinations and unit hazards are
//! not exhaustively validated. Unknown opcodes never become NOPs.
#![no_std]

mod compact;
pub mod configuration;
pub mod execute;
mod float;
mod full;
pub mod ic7300;
pub mod machine;
mod packet;
pub mod spi;
pub use packet::{ExecutePacket, FetchPacket, Header, Slot, Stream};

pub const FULL_FORM_COUNT: usize = full::FORMS.len();
pub const COMPACT_FORM_COUNT: usize = compact::FORMS.len();
pub const FETCH_BYTES: usize = 32;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DecodeError {
    Unknown,
    Truncated { needed: usize },
    Unaligned,
    NotInstruction,
    InvalidHeader,
    TooManyParallel,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Unit {
    None,
    D,
    L,
    M,
    S,
}

#[inline(always)]
const fn field_hash(bytes: &[u8], start: usize, len: usize) -> usize {
    let mut hash = 0u32;
    let mut n = start;
    while n < start + len {
        hash = hash.wrapping_mul(31).wrapping_add(bytes[n] as u32);
        n += 1;
    }
    hash as usize & 31
}
// Parsed at compile time from the public encoding descriptions. Operand
// lookup in the interpreter must not repeatedly parse decimal text.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct FieldSlice {
    name: u8,
    len: u8,
    lsb: u8,
    width: u8,
}
#[derive(Debug, PartialEq, Eq)]
pub struct Form {
    pub mnemonic: &'static str,
    pub unit: Unit,
    /// Mask/value refer to the opcode; compact bits 16..22 are the header
    /// expansion (SAT, BR, DSZ, RS, PROT, in increasing bit order).
    pub mask: u32,
    pub value: u32,
    pub manual_page: u16,
    pub layout: &'static str,
    fields: &'static str,
    slices: [FieldSlice; 16],
    lookup: [u8; 32],
}
impl Form {
    const fn new(
        mnemonic: &'static str,
        unit: Unit,
        mask: u32,
        value: u32,
        manual_page: u16,
        layout: &'static str,
        fields: &'static str,
    ) -> Self {
        let text = fields.as_bytes();
        let mut slices = [FieldSlice {
            name: 0,
            len: 0,
            lsb: 0,
            width: 0,
        }; 16];
        let mut lookup = [0; 32];
        let mut pos = 0;
        let mut count = 0;
        while pos < text.len() {
            let start = pos;
            while text[pos] != b':' {
                pos += 1;
            }
            let len = pos - start;
            pos += 1;
            let mut lsb = 0;
            while text[pos] != b':' {
                lsb = lsb * 10 + text[pos] - b'0';
                pos += 1;
            }
            pos += 1;
            let mut width = 0;
            while pos < text.len() && text[pos] != b' ' {
                width = width * 10 + text[pos] - b'0';
                pos += 1;
            }
            assert!(count < 16 && start <= 255 && len <= 255 && lsb < 32 && width < 32);
            slices[count] = FieldSlice {
                name: start as u8,
                len: len as u8,
                lsb,
                width,
            };
            let mut slot = field_hash(text, start, len);
            while lookup[slot] != 0 {
                slot = (slot + 1) & 31;
            }
            lookup[slot] = count as u8 + 1;
            count += 1;
            pos += 1;
        }
        Self {
            mnemonic,
            unit,
            mask,
            value,
            manual_page,
            layout,
            fields,
            slices,
            lookup,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Instruction {
    pub form: &'static Form,
    pub opcode: u32,
    /// Header expansion is retained even for full-width instructions: PROT
    /// inserts four cycles after *all* loads in a header-based fetch packet.
    pub header: Option<Header>,
    pub len: u8,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Field {
    pub name: &'static str,
    pub lsb: u8,
    pub width: u8,
    pub value: u32,
}
pub struct Fields {
    words: core::str::SplitWhitespace<'static>,
    opcode: u32,
}
impl Iterator for Fields {
    type Item = Field;
    fn next(&mut self) -> Option<Field> {
        let mut p = self.words.next()?.split(':');
        let name = p.next()?;
        let lsb = p.next()?.parse::<u8>().ok()?;
        let width = p.next()?.parse::<u8>().ok()?;
        Some(Field {
            name,
            lsb,
            width,
            value: (self.opcode >> lsb) & ((1u32 << width) - 1),
        })
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Condition {
    Always,
    /// Register 0..31 is A; 32..63 is B. `zero` selects equality to zero.
    Register {
        register: u8,
        zero: bool,
    },
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BranchTarget {
    Address(u32),
    Register(u8),
    Irp,
    Nrp,
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BranchTest {
    Predicate,
    /// BDEC additionally tests its general register and may decrement it.
    Bdec {
        register: u8,
    },
    Bpos {
        register: u8,
    },
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Branch {
    pub target: BranchTarget,
    pub condition: Condition,
    pub call: bool,
    /// Additional counted-branch test, ANDed with `condition`.
    pub test: BranchTest,
    /// Five branch delay cycles, less the NOPs implicit in BNOP/CALLP.
    pub delay_cycles: u8,
}

fn choose(forms: &'static [Form], key: u32) -> Result<&'static Form, DecodeError> {
    forms
        .iter()
        .find(|f| key & f.mask == f.value)
        .ok_or(DecodeError::Unknown)
}

/// Decode an architecturally ordered 32-bit instruction word. Byte loading and
/// fetch packet header detection belong to `FetchPacket`/`Stream`.
pub fn decode32(opcode: u32) -> Result<Instruction, DecodeError> {
    let form = choose(full::FORMS, opcode)?;
    if form.fields.starts_with("creg:") && (opcode >> 28 == 1 || opcode >> 29 == 7) {
        return Err(DecodeError::Unknown);
    }
    if form.mnemonic == "NOP" && (opcode >> 13 & 15) > 8 {
        return Err(DecodeError::Unknown);
    }
    // These DP unary operations read the high and low halves in E1 through
    // separate ports. Accept the consecutive pair emitted by TI's assembler;
    // do not turn arbitrary formerly reserved bits into ignored operands.
    if matches!(
        form.mnemonic,
        "ABSDP" | "DPINT" | "DPSP" | "DPTRUNC" | "RCPDP"
    ) {
        let high = opcode >> 18 & 31;
        let low = opcode >> 13 & 31;
        if high & 1 == 0 || low + 1 != high || opcode & (1 << 12) != 0 {
            return Err(DecodeError::Unknown);
        }
    }
    Ok(Instruction {
        form,
        opcode,
        header: None,
        len: 4,
    })
}

/// Compact opcodes have no independent meaning without their own fetch header.
pub fn decode16(opcode: u16, header: Header) -> Result<Instruction, DecodeError> {
    let key = opcode as u32 | (header.expansion() as u32) << 16;
    let form = choose(compact::FORMS, key)?;
    let inst = Instruction {
        form,
        opcode: opcode as u32,
        header: Some(header),
        len: 2,
    };
    if inst.field("unit") == Some(3) {
        return Err(DecodeError::Unknown);
    }
    Ok(inst)
}

impl Instruction {
    pub fn fields(self) -> Fields {
        Fields {
            words: self.form.fields.split_whitespace(),
            opcode: self.opcode,
        }
    }
    /// First encoded slice with this name. Inspect `fields()` for split fields.
    #[inline(always)]
    pub fn field(self, name: &str) -> Option<u32> {
        let mut slot = field_hash(name.as_bytes(), 0, name.len());
        while self.form.lookup[slot] != 0 {
            let f = self.form.slices[self.form.lookup[slot] as usize - 1];
            let start = f.name as usize;
            if &self.form.fields[start..start + f.len as usize] == name {
                return Some((self.opcode >> f.lsb) & ((1u32 << f.width) - 1));
            }
            slot = (slot + 1) & 31;
        }
        None
    }
    pub fn condition(self) -> Condition {
        let pred = |r, z| Condition::Register {
            register: r,
            zero: z,
        };
        if let Some(c) = self.field("creg") {
            return match c {
                1 => pred(32, self.field("z") == Some(1)),
                2 => pred(33, self.field("z") == Some(1)),
                3 => pred(34, self.field("z") == Some(1)),
                4 => pred(1, self.field("z") == Some(1)),
                5 => pred(2, self.field("z") == Some(1)),
                6 => pred(0, self.field("z") == Some(1)),
                _ => Condition::Always,
            };
        }
        if let Some(cc) = self.field("CC") {
            return pred(if cc & 2 != 0 { 32 } else { 0 }, cc & 1 != 0);
        }
        if self.len == 2 && self.field("z").is_some() {
            return pred(
                if self.field("s") == Some(1) { 32 } else { 0 },
                self.field("z") == Some(1),
            );
        }
        if self.form.layout == "Uspldr" {
            return pred(if self.opcode & 1 != 0 { 32 } else { 0 }, false);
        }
        Condition::Always
    }
    /// Branch PC is the address of the containing fetch packet (SPRUFE8B
    /// pp.151,165-167), never the instruction address or execute-packet start.
    /// Full-width BNOP uses halfword units in a header-based fetch packet;
    /// compact CALLP still uses word units (F-19 and pp.172-173).
    pub fn branch(self, address: u32) -> Option<Branch> {
        let pc = address & !31;
        let disp = |v, bits, shift| {
            BranchTarget::Address(pc.wrapping_add((sign_extend(v, bits) << shift) as u32))
        };
        let mut delay = 5;
        let call = self.form.mnemonic == "CALLP";
        let target = match self.form.mnemonic {
            "B" | "CALLP" if self.len == 4 => {
                if let Some(v) = self.field("cst21") {
                    disp(v, 21, 2)
                } else {
                    BranchTarget::Register(
                        self.field("src2")? as u8 + if self.field("x") == Some(1) { 0 } else { 32 },
                    )
                }
            }
            "B_IRP" => BranchTarget::Irp,
            "B_NRP" => BranchTarget::Nrp,
            "BDEC" | "BPOS" => disp(self.field("src")?, 10, 2),
            "BNOP" if self.len == 4 => {
                delay = 5u8.saturating_sub(self.field("src1")? as u8);
                if self.form.manual_page == 165 {
                    disp(
                        self.field("src2")?,
                        12,
                        if self.header.is_some() { 1 } else { 2 },
                    )
                } else {
                    BranchTarget::Register(
                        self.field("src2")? as u8 + if self.field("x") == Some(1) { 0 } else { 32 },
                    )
                }
            }
            "BNOP" | "CALLP" if self.len == 2 => {
                delay = 5u8.saturating_sub(self.field("N3").unwrap_or(5) as u8);
                if let Some(v) = self.field("scst7") {
                    disp(v, 7, 1)
                } else if let Some(v) = self.field("ucst8") {
                    disp(v, 9, 1)
                } else if let Some(v) = self.field("scst10") {
                    disp(v, 10, 2)
                } else {
                    BranchTarget::Register(32 + self.field("src2")? as u8)
                }
            }
            _ => return None,
        };
        if call {
            delay = 0;
        }
        Some(Branch {
            target,
            condition: self.condition(),
            call,
            test: match self.form.mnemonic {
                "BDEC" => BranchTest::Bdec {
                    register: self.field("dst")? as u8
                        + if self.field("s") == Some(1) { 32 } else { 0 },
                },
                "BPOS" => BranchTest::Bpos {
                    register: self.field("dst")? as u8
                        + if self.field("s") == Some(1) { 32 } else { 0 },
                },
                _ => BranchTest::Predicate,
            },
            delay_cycles: delay,
        })
    }
    /// Instruction cycles relevant to static branch-delay accounting. PROT
    /// applies to full and compact loads in this instruction's fetch packet.
    pub fn cycles(self) -> u8 {
        if self.form.mnemonic == "NOP" {
            return self.field("N3").or_else(|| self.field("src")).unwrap_or(0) as u8 + 1;
        }
        if self.form.mnemonic.starts_with("LD") && self.header.is_some_and(|h| h.protected()) {
            return 5;
        }
        if self.form.mnemonic == "CALLP" {
            return 6;
        }
        if self.form.mnemonic == "ADDKPC" {
            return self.field("src2").unwrap_or(0) as u8 + 1;
        }
        if self.form.mnemonic == "BNOP" {
            return self.field("N3").or_else(|| self.field("src1")).unwrap_or(5) as u8 + 1;
        }
        1
    }
}

pub const fn sign_extend(value: u32, bits: u8) -> i32 {
    ((value << (32 - bits)) as i32) >> (32 - bits)
}

#[cfg(test)]
mod field_tests {
    use super::*;
    #[test]
    fn compiled_slices_preserve_all_public_encodings_and_first_split_field() {
        for form in full::FORMS.iter().chain(compact::FORMS) {
            for opcode in [0, 0x12345678, 0x87654321, u32::MAX] {
                let i = Instruction {
                    form,
                    opcode,
                    header: None,
                    len: 4,
                };
                for f in i.fields() {
                    let first = i.fields().find(|v| v.name == f.name).unwrap().value;
                    assert_eq!(i.field(f.name), Some(first), "{} {}", form.mnemonic, f.name);
                }
                assert_eq!(i.field("absent"), None);
            }
        }
    }
}
