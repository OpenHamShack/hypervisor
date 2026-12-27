//! Allocation-free, little-endian ARMv7-A instruction decoding for Cortex-A9
//! debugger and trace views. Standalone: no platform, memory access or symbols.
//!
//! Specification: Arm Architecture Reference Manual, ARMv7-A and ARMv7-R
//! edition, ARM DDI 0406C.d, A5 (encoding), A8 (instruction descriptions),
//! A6.1-A6.3 (Thumb), A2.5.2/A8.8.55 (IT), B4/B3.17-B3.18 (CP15),
//! A7 (Advanced SIMD/floating-point encoding) and B9 (system instructions);
//! Cortex-A9 Technical Reference Manual, ARM DDI 0388I, chapter 4 (CP15);
//! Cortex-A9 NEON Media Processing Engine TRM, DDI 0409I, chapters 1-3;
//! Cortex-A9 Floating-Point Unit TRM, DDI 0408B, chapters 1-2.
//! Implements A32 integer, memory, branch, system, media and coprocessor
//! instructions, 16/32-bit Thumb-2, VFPv3-D32 and Advanced SIMD (NEON).
//! ARMv8 AArch32 additions, Jazelle bytecode, ThumbEE and MVE are outside
//! scope. BXJ's ARM encoding is recognized, without decoding Jazelle bytes.
//! Decoding and formatting need neither alloc nor platform dependencies.
//! `decode` returns one owned `Insn` with fixed-capacity `Text`, length,
//! condition, flow, optional target/extension and raw-fallback status.
//!
//! # Stable text and metadata contract
//!
//! Text is lower-case UAL, with `s` before the condition (`addseq`). Conditions
//! use `eq ne cs cc mi pl vs vc hi ls ge lt gt le`; AL has no suffix. Registers
//! are `r0` through `r12`, `sp`, `lr`, `pc`. Operands use comma-space separators.
//! Immediates are `#0` through `#9`, otherwise lower-case `#0x...`; a minus
//! follows `#`. Zero address offsets are omitted within brackets, but explicit
//! after post-index brackets. Register offsets use `-rN` when subtracting.
//! Shift operands use `r1, lsl #2`; zero LSR/ASR fields mean 32, and zero ROR
//! means `rrx`. MOV shifts use their UAL aliases (`lsl`, `lsr`, `asr`, `ror`,
//! `rrx`); LSL #0 is `mov`. A32 ADD/SUB with PC retain their arithmetic spelling
//! rather than ADR. NOP is the architectural hint, not MOV r0,r0.
//! Register lists enumerate ascending registers (`{r4, r5, lr}`), never ranges.
//! Stack aliases are PUSH for STMDB sp! and POP for LDMIA sp!, without `^`;
//! single-register STR sp pre-decrement/LDR sp post-increment by four also
//! use PUSH/POP. Other block transfers retain an explicit ia/ib/da/db suffix.
//! Literal loads append ` ; 0x0800_1234`, always eight hex digits grouped 4+4.
//! In A32 their `target` uses Align(addr+8,4), wrapping at
//! 32 bits. Other memory references have no target, even PC-based stores.
//! Branch operands are absolute `0x0800_1234` addresses (A32 uses wrapping PC+8).
//! A32 BLX immediate targets are even Thumb instruction addresses, without a
//! synthetic state bit. CP15 MCR/MRC append uppercase register names in a
//! trailing comment. Coprocessor numbers/opcodes use decimal UAL fields.
//! MSR retains CPSR/SPSR plus `_fsxc` mask spelling, including flag-only masks.
//! `extension` identifies optional architectural requirements; decoding
//! does not depend on a configured CPU. Banked MRS/MSR require virtualization.
//! `VfpV4` identifies fused arithmetic; `VfpV3Half` identifies half-precision
//! conversion, which requires the optional VFPv3-HP feature (present in A9's
//! NEON MPE). These tags describe requirements, not the configured hardware.
//! Floating registers use s0-s31, d0-d31 and q0-q15. Vector types follow the
//! condition (`vaddne.f32`); bitwise register operations have no type suffix.
//! Float immediates are exact decimal, including a fractional digit for whole
//! values and #0.0 for compares. Vector modified immediates are expanded hex
//! element values, rather than a replication to the whole destination vector.
//! Fixed-point and vector shift/lane counts use decimal. Structure lists use
//! dN, dN[index] or dN[]; alignment is `[rN:128]`, followed by ! or a post-index
//! register. VMRS to the flags prints `vmrs APSR_nzcv, fpscr`.
//!
//! `flow` describes the instruction if its condition passes. Ordinary PC
//! writes are Indirect; MOV pc,lr and writeback LDMs from SP loading PC
//! (including POP) are Return; flag-setting
//! DP writes to PC and LDM^ including PC are Exception (exception return).
//! Recognized traps, including UDF, also have Exception flow. `undefined`
//! indicates a raw fallback, rather than whether execution raises an exception.
//! No register contents or processor status are assumed. `cond` preserves the
//! A32 field, including 0xf for the unconditional encoding space.
//!
//! Other invalid, UNDEFINED/UNPREDICTABLE and unimplemented encodings
//! print `.word 0x12345678` (Thumb-16: `.short 0x1234`), with no target and Next
//! flow. Deprecated but defined ARMv7 forms remain decodable. Checks concern
//! encoding constraints, not runtime state (privilege, alignment or memory).
//! Short input returns len 0, empty text, undefined true and Next flow. Extra
//! input is ignored. Thumb length probing already recognizes 32-bit prefixes;
//! Thumb-2 fallback words join the first and second halfwords in fetch order
//! (`.word 0xffff1234` for bytes `ff ff 34 12`), unlike A32 data-word order.
//! Thumb uses PC=addr+4, aligned to four for literal loads and ADR. ADR retains
//! its alias (`adr r0, #4`) and appends the computed target as a comment.
//! Narrow register data processing uses two operands, except three-operand
//! ADD/SUB and MUL; narrow immediate ADD/SUB with imm8 uses two operands.
//! Thumb-2 appends `.w` (after the condition) when that mnemonic also has a
//! 16-bit encoding, regardless of whether these operands fit the narrow form.
//! Plain 12-bit ADD/SUB use UAL `addw`/`subw`; their PC aliases use `adr.w`.
//! Explicit Thumb-2 S bits remain visible inside IT. Encoded conditional wide
//! branches are legal only outside IT. BLX immediate uses Align(addr+4,4) and
//! an ARM-aligned target. TBB/TBH have Indirect flow; a PC base gives target
//! addr+4 (without alignment), while a register base cannot be resolved.
//! Literal prefetch hints also expose their aligned effective address. Generic
//! coprocessor encodings share A32 decoding, including CP15 names. VFP/NEON
//! operand decoding is shared after normalizing their ARM/Thumb class bits.
//! Stateless Thumb decoding assumes it is outside an IT block. A view starting
//! at an arbitrary address may therefore print the wrong condition and flag
//! suffix for up to four instructions after an unseen IT. This is accepted:
//! the state cannot be recovered without decoding from a known boundary.
//! Use `Decoder` for sequential views and `Decoder::reset_it` after a jump.
#![no_std]

mod arm;
mod cp15;
mod fmt;
mod it;
mod simd;
mod thumb;

pub use cp15::cp15_name;
pub use fmt::Text;

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Extension {
    Virtualization,
    IntegerDivide,
    VfpV4,
    VfpV3Half,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Mode {
    Arm,
    Thumb,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Flow {
    Next,
    Branch,
    Call,
    Return,
    Indirect,
    Exception,
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub struct Insn {
    /// Instruction width, or zero when the complete instruction is unavailable.
    pub len: u8,
    pub text: Text,
    pub target: Option<u32>,
    pub flow: Flow,
    pub cond: u8,
    /// Optional architectural feature required beyond the Cortex-A9 set.
    pub extension: Option<Extension>,
    /// True for unknown/invalid fallback or incomplete input. Recognized UDF
    /// is false.
    pub undefined: bool,
}

impl Insn {
    fn empty() -> Self {
        Self {
            len: 0,
            text: Text::new(),
            target: None,
            flow: Flow::Next,
            cond: 0xe,
            extension: None,
            undefined: true,
        }
    }

    fn word(word: u32) -> Self {
        use core::fmt::Write;
        let mut insn = Self::empty();
        insn.len = 4;
        insn.cond = (word >> 28) as u8;
        let _ = write!(insn.text, ".word 0x{word:08x}");
        insn
    }

    fn valid(word: u32) -> Self {
        let mut insn = Self::empty();
        insn.len = 4;
        insn.cond = (word >> 28) as u8;
        insn.undefined = false;
        insn
    }
}

/// Decode one instruction without consulting memory or allocating.
/// Thumb decoding assumes no IT block; use `Decoder` to retain IT state.
pub fn decode(bytes: &[u8], addr: u32, mode: Mode) -> Insn {
    match mode {
        Mode::Arm => {
            let Some(bytes) = bytes.get(..4) else {
                return Insn::empty();
            };
            let word = u32::from_le_bytes([bytes[0], bytes[1], bytes[2], bytes[3]]);
            arm::decode(word, addr).unwrap_or_else(|| Insn::word(word))
        }
        Mode::Thumb => thumb::decode(bytes, addr, &mut it::State::new()),
    }
}

/// Sequential decoder. Complete instructions consume one IT slot, including
/// unknown encodings. Incomplete input consumes none.
pub struct Decoder {
    mode: Mode,
    it: it::State,
}

impl Decoder {
    pub const fn new(mode: Mode) -> Self {
        Self {
            mode,
            it: it::State::new(),
        }
    }

    pub fn reset(&mut self, mode: Mode) {
        self.mode = mode;
        self.reset_it();
    }

    pub fn reset_it(&mut self) {
        self.it = it::State::new();
    }

    pub fn decode(&mut self, bytes: &[u8], addr: u32) -> Insn {
        match self.mode {
            Mode::Arm => decode(bytes, addr, self.mode),
            Mode::Thumb => thumb::decode(bytes, addr, &mut self.it),
        }
    }
}
