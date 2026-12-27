//! The V3D 4.2 QPU instruction word. The first three tiny shaders were
//! packed from Mesa's `src/broadcom/qpu/qpu_pack.c` and `qpu_instr.h`
//! (MIT; LICENSES/mesa-v3d-MIT.txt, read 12 November). Everything added
//! since 13 November - the signal table, conditions, unpacks, the TMU
//! and SFU operations, two register-file reads - was read off Mesa's own
//! programs as this board ran them: `V3D_DEBUG=qpu` prints each word
//! beside its disassembly (tools/pi400-capture, tests/scenes.sh), and
//! the fields of every word are where the layout below says. Mesa's
//! source was not opened for them (13 Nov). Our own assembler in
//! our own shape: a builder per instruction, packed to 64 bits.
//!
//! Layout (bit positions): mul op 63:58, signal 57:53, condition 52:46,
//! mul magic-write 45, add magic-write 44, mul write address 43:38, add
//! write address 37:32, add op 31:24, mul b mux 23:21, mul a mux 20:18,
//! add b mux 17:15, add a mux 14:12, read address A 11:6, read address B
//! 5:0. A mux of 0-5 reads accumulator r0-r5, 6 the register file at
//! read address A, 7 the register file at read address B - or, with the
//! small-immediate signal, the immediate coded in read address B. A write
//! address is a register-file index, or with the magic bit one of the
//! magic destinations (r0-r5, nop, tlb, tlbu, ...).
//!
//! Opcodes carry their operands' unpack and the result's pack: for the
//! float add ops the opcode is base | pack << 4 | a_unpack << 2 |
//! b_unpack, "no unpack" being 1 and "no pack" 0, so fadd with plain
//! operands is 5 and fmul 16 | 5 = 21. The packer's one twist is kept:
//! for fadd and fmin the operands are swapped when a's (unpack, mux)
//! sorts above b's, for fmax and faddnf when it does not.
//!
//! The thread end: a thread switch signalled on two consecutive
//! instructions, then two more instructions (nops) for its delay slots.
//! A nop packs to 0x3c003186bb800000 and `nop; thrsw` to
//! 0x3c203186bb800000 - the words Mesa's shader dumps end with, which
//! is the check the tests rest on.

use alloc::vec::Vec;

/// Accumulators and the register file, as operands.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Src {
    R(u8),
    /// Register file rf0..rf63. Two different ones may be read in one
    /// instruction (through read addresses A and B), unless a small
    /// immediate takes B.
    Rf(u8),
    /// A small immediate, by its value (0..15, -16..-1 and the powers
    /// of two from 2^-8 to 2^7 as floats): one per instruction, and none
    /// beside a signal (the immediate is itself signalled).
    Imm(u32),
}

/// Where a result goes.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Dst {
    R(u8),
    Rf(u8),
    Nop,
    Tlb,
    Tlbu,
    /// The TMU's coordinate and parameter registers: `Tmus` (s, the
    /// last write, which issues the lookup), `Tmut` (t) and `Tmub`
    /// (the LOD bias).
    Tmus,
    Tmut,
    Tmub,
}

/// Magic write addresses, as Mesa's disassembly names them beside the
/// words (13-14 Nov captures): `nop` 6, `tlb` 7, `tlbu` 8, `tmus` 33,
/// `tmut` 34, `tmub` 37.
pub mod magic {
    pub const NOP: u8 = 6;
    pub const TLB: u8 = 7;
    pub const TLBU: u8 = 8;
    pub const TMUS: u8 = 33;
    pub const TMUT: u8 = 34;
    pub const TMUB: u8 = 37;
}

/// Signals, as a set of our own bits; [`signal_code`] turns a set into
/// the 5-bit field. The field is an enumeration of combinations, not a
/// bit set: only the combinations seen in Mesa's programs on this board
/// are known, so only those are accepted.
pub mod sig {
    pub const NONE: u32 = 0;
    pub const THRSW: u32 = 1;
    pub const LDUNIF: u32 = 2;
    pub const LDTMU: u32 = 4;
    pub const LDVARY: u32 = 8;
    /// ldunif into a named register rather than r5.
    pub const LDUNIFRF: u32 = 16;
    /// The next uniform to the TMU's configuration (a lookup's P0/P1).
    pub const WRTMUC: u32 = 32;
    /// Internal: the small-immediate signal, added when an operand is one.
    pub const SMIMM_B: u32 = 64;
}

/// (signal set, field value), each pair read off a captured word whose
/// disassembly names the signals (tasks/pi400-v3d-render.REPORT.md).
const SIGNALS: [(u32, u32); 11] = [
    (sig::NONE, 0),
    (sig::THRSW, 1),
    (sig::LDUNIF, 2),
    (sig::LDTMU, 4),
    (sig::LDVARY, 8),
    (sig::THRSW | sig::LDVARY, 9),
    (sig::LDUNIFRF, 12),
    (sig::THRSW | sig::LDUNIFRF, 13),
    (sig::SMIMM_B, 15),
    (sig::THRSW | sig::WRTMUC, 19),
    (sig::LDVARY | sig::WRTMUC, 20),
];

pub fn signal_code(set: u32) -> Option<u32> {
    SIGNALS.iter().find(|&&(s, _)| s == set).map(|&(_, c)| c)
}

/// An operand's unpack: the whole 32 bits, or one f16 half as a float.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Unpack {
    None,
    /// The low f16 (`.l`).
    L,
    /// The high f16 (`.h`).
    H,
}
impl Unpack {
    fn code(self) -> u32 {
        match self {
            Unpack::None => 1,
            Unpack::L => 2,
            Unpack::H => 3,
        }
    }
}

/// The add ALU's condition field: pushing a flag from a comparison, or
/// writing only where flag A is set. Values from the captures:
/// `fcmp.pushz` 1, `.pushn` 2, `.pushc` 3, `.ifa` 32.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Cond {
    None,
    PushZ,
    PushN,
    PushC,
    IfA,
}
impl Cond {
    fn field(self) -> u32 {
        match self {
            Cond::None => 0,
            Cond::PushZ => 1,
            Cond::PushN => 2,
            Cond::PushC => 3,
            Cond::IfA => 32,
        }
    }
}

/// Add-ALU operations, with what the opcode becomes once the
/// no-unpack/no-pack codes are folded in.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum AddOp {
    Nop,
    Fadd,
    Fsub,
    Fmin,
    Fmax,
    Or,
    Vfpack,
    /// Float to integer, rounding to nearest.
    Ftoin,
    /// Float to integer, toward zero.
    Ftoiz,
    Ffloor,
    /// The SFU's reciprocal: its result is readable two instructions on.
    Recip,
    /// Compare (a - b), for its pushed flag; no result.
    Fcmp,
    /// Set the multisample flags: with `.ifa` and 0, drops the pixels
    /// where flag A is set (a discard).
    Setmsf,
    LdVpmvIn,
    StVpmv,
    Vpmwt,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum MulOp {
    Nop,
    Fmul,
    Mov,
}

const SMALL_IMMEDIATES: [u32; 48] = [
    0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, //
    0xFFFF_FFF0, 0xFFFF_FFF1, 0xFFFF_FFF2, 0xFFFF_FFF3, 0xFFFF_FFF4, 0xFFFF_FFF5, 0xFFFF_FFF6, 0xFFFF_FFF7, //
    0xFFFF_FFF8, 0xFFFF_FFF9, 0xFFFF_FFFA, 0xFFFF_FFFB, 0xFFFF_FFFC, 0xFFFF_FFFD, 0xFFFF_FFFE, 0xFFFF_FFFF, //
    0x3B80_0000, 0x3C00_0000, 0x3C80_0000, 0x3D00_0000, 0x3D80_0000, 0x3E00_0000, 0x3E80_0000, 0x3F00_0000, //
    0x3F80_0000, 0x4000_0000, 0x4080_0000, 0x4100_0000, 0x4180_0000, 0x4200_0000, 0x4280_0000, 0x4300_0000,
];

pub fn small_immediate(value: u32) -> Option<u8> {
    SMALL_IMMEDIATES.iter().position(|&v| v == value).map(|i| i as u8)
}

/// One instruction being assembled.
#[derive(Clone, Debug)]
pub struct Instr {
    pub(crate) add: AddOp,
    pub(crate) add_dst: Dst,
    pub(crate) add_a: Option<Src>,
    pub(crate) add_b: Option<Src>,
    pub(crate) add_unpack: (Unpack, Unpack),
    pub(crate) cond: Cond,
    pub(crate) mul: MulOp,
    pub(crate) mul_dst: Dst,
    pub(crate) mul_a: Option<Src>,
    pub(crate) mul_b: Option<Src>,
    pub(crate) mul_unpack: (Unpack, Unpack),
    pub(crate) sig: u32,
    /// Where a register-writing signal (ldunifrf, ldvary, ldtmu) puts its
    /// value; ldunif alone always writes r5.
    pub(crate) sig_dst: Option<Dst>,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Error {
    TwoRegisterFileReads,
    TwoImmediates,
    NoSuchImmediate,
    /// A signal combination no capture has shown the code of.
    UnknownSignals,
    /// A small immediate beside another signal, or a signal destination
    /// beside a condition: each needs the field the other uses.
    FieldClash,
}

impl Instr {
    pub fn nop() -> Instr {
        Instr {
            add: AddOp::Nop,
            add_dst: Dst::Nop,
            add_a: None,
            add_b: None,
            add_unpack: (Unpack::None, Unpack::None),
            cond: Cond::None,
            mul: MulOp::Nop,
            mul_dst: Dst::Nop,
            mul_a: None,
            mul_b: None,
            mul_unpack: (Unpack::None, Unpack::None),
            sig: sig::NONE,
            sig_dst: None,
        }
    }
    pub fn add(op: AddOp, dst: Dst, a: Src, b: Src) -> Instr {
        Instr { add: op, add_dst: dst, add_a: Some(a), add_b: Some(b), ..Instr::nop() }
    }
    pub fn add1(op: AddOp, dst: Dst, a: Src) -> Instr {
        Instr { add: op, add_dst: dst, add_a: Some(a), add_b: None, ..Instr::nop() }
    }
    pub fn mul(op: MulOp, dst: Dst, a: Src, b: Src) -> Instr {
        Instr { mul: op, mul_dst: dst, mul_a: Some(a), mul_b: Some(b), ..Instr::nop() }
    }
    /// `mov dst, a` on the add ALU (an OR of a with itself).
    pub fn mov(dst: Dst, a: Src) -> Instr {
        Instr::add(AddOp::Or, dst, a, a)
    }
    /// `mov dst, a` on the mul ALU.
    pub fn mmov(dst: Dst, a: Src) -> Instr {
        Instr { mul: MulOp::Mov, mul_dst: dst, mul_a: Some(a), mul_b: None, ..Instr::nop() }
    }
    pub fn with_sig(mut self, s: u32) -> Instr {
        self.sig |= s;
        self
    }
    /// A register-writing signal and where it writes.
    pub fn with_sig_to(mut self, s: u32, dst: Dst) -> Instr {
        self.sig |= s;
        self.sig_dst = Some(dst);
        self
    }
    pub fn with_cond(mut self, c: Cond) -> Instr {
        self.cond = c;
        self
    }
    /// Unpack the mul operands (f16 halves as floats).
    pub fn mul_unpack(mut self, a: Unpack, b: Unpack) -> Instr {
        self.mul_unpack = (a, b);
        self
    }
    pub fn add_unpack(mut self, a: Unpack, b: Unpack) -> Instr {
        self.add_unpack = (a, b);
        self
    }
    /// Put this instruction's mul half into `other`'s (which must have
    /// none): one instruction doing both.
    pub fn and_mul(mut self, other: Instr) -> Instr {
        self.mul = other.mul;
        self.mul_dst = other.mul_dst;
        self.mul_a = other.mul_a;
        self.mul_b = other.mul_b;
        self.mul_unpack = other.mul_unpack;
        self.sig |= other.sig;
        if other.sig_dst.is_some() {
            self.sig_dst = other.sig_dst;
        }
        self
    }

    /// The registers and accumulators this instruction's ALUs read.
    pub fn reads(&self) -> Vec<Src> {
        let mut v = Vec::new();
        for s in [self.add_a, self.add_b, self.mul_a, self.mul_b].into_iter().flatten() {
            v.push(s);
        }
        v
    }

    /// The 64-bit word.
    pub fn pack(&self) -> Result<u64, Error> {
        // Operand muxes and the read addresses they share: the first
        // register-file operand takes read address A (mux 6), a second
        // different one read address B (mux 7), which a small immediate
        // otherwise holds.
        //
        // With two, the lower-numbered goes to A, as in every word of
        // Mesa's seen: either way round is the same instruction, and
        // matching keeps our words comparable with the captures.
        let mut rfs: Vec<u8> = Vec::new();
        for s in [self.add_a, self.add_b, self.mul_a, self.mul_b].into_iter().flatten() {
            if let Src::Rf(n) = s
                && !rfs.contains(&n) {
                rfs.push(n);
            }
        }
        rfs.sort_unstable();
        if rfs.len() > 2 {
            return Err(Error::TwoRegisterFileReads);
        }
        let raddr_a: Option<u8> = rfs.first().copied();
        let raddr_b: Option<u8> = rfs.get(1).copied();
        let mut imm: Option<u8> = None;
        let mut mux = |s: Src| -> Result<u32, Error> {
            Ok(match s {
                Src::R(n) => n as u32,
                Src::Rf(n) => {
                    if raddr_a == Some(n) {
                        6
                    } else {
                        7
                    }
                }
                Src::Imm(v) => {
                    let code = small_immediate(v).ok_or(Error::NoSuchImmediate)?;
                    if imm.is_some_and(|i| i != code) {
                        return Err(Error::TwoImmediates);
                    }
                    if raddr_b.is_some() {
                        return Err(Error::TwoRegisterFileReads);
                    }
                    imm = Some(code);
                    7
                }
            })
        };
        let (au, bu) = (self.add_unpack.0.code(), self.add_unpack.1.code());
        let (add_op, add_a_mux, add_b_mux) = {
            let a = self.add_a.map(&mut mux).transpose()?;
            let b = self.add_b.map(&mut mux).transpose()?;
            match self.add {
                // nop: opcode 187, both muxes 0.
                AddOp::Nop => (187, 0, 0),
                // The float ops: base | unpacks, operands ordered as the
                // packer orders them.
                AddOp::Fadd | AddOp::Fsub | AddOp::Fmin | AddOp::Fmax => {
                    let (mut a, mut b) = (a.unwrap(), b.unwrap());
                    let (mut ua, mut ub) = (au, bu);
                    let ordering = (ua, a) > (ub, b);
                    if ((matches!(self.add, AddOp::Fmin | AddOp::Fadd)) && ordering) || (matches!(self.add, AddOp::Fmax) && !ordering) {
                        core::mem::swap(&mut a, &mut b);
                        core::mem::swap(&mut ua, &mut ub);
                    }
                    let base = match self.add {
                        AddOp::Fadd => 0,
                        AddOp::Fsub => 64,
                        AddOp::Fmin | AddOp::Fmax => 128,
                        _ => unreachable!(),
                    };
                    (base | (ua << 2) | ub, a, b)
                }
                AddOp::Or => (182, a.unwrap(), b.unwrap()),
                // vfpack: 49 with the operands' unpacks folded in (53 for
                // plain operands, 59 for `.l, .h`: both captured).
                AddOp::Vfpack => (49 | (au << 2) | bu, a.unwrap(), b.unwrap()),
                // fcmp: 192 with the unpacks (205 for `.h` against plain).
                AddOp::Fcmp => (192 | (au << 2) | bu, a.unwrap(), b.unwrap()),
                // ftoin and ftoiz: 245 with mux b 3 and 7; ffloor 246 with
                // mux b 0; recip and setmsf 186 with mux b 5 and 6.
                AddOp::Ftoin => (245, a.unwrap(), 3),
                AddOp::Ftoiz => (245, a.unwrap(), 7),
                AddOp::Ffloor => (246, a.unwrap(), 0),
                AddOp::Recip => (186, a.unwrap(), 5),
                AddOp::Setmsf => (186, a.unwrap(), 6),
                // ldvpmv_in: 188, mux b 0, a is the VPM index.
                AddOp::LdVpmvIn => (188, a.unwrap(), 0),
                // stvpmv: 248, a the index, b the value; no destination.
                AddOp::StVpmv => (248, a.unwrap(), b.unwrap()),
                // vpmwt: 187 with mux a 6, mux b 2.
                AddOp::Vpmwt => (187, 6, 2),
            }
        };
        let (mul_op, mul_a_mux, mul_b_mux) = {
            let a = self.mul_a.map(&mut mux).transpose()?;
            let b = self.mul_b.map(&mut mux).transpose()?;
            match self.mul {
                // nop: 15 with mux b 4, mux a 0.
                MulOp::Nop => (15, 0, 4),
                // fmul: 16 | a's unpack << 2 | b's (21 plain; 25, 26, 29
                // and 31 with halves, all captured).
                MulOp::Fmul => (16 | (self.mul_unpack.0.code() << 2) | self.mul_unpack.1.code(), a.unwrap(), b.unwrap()),
                // mov: 15 with mux b 7.
                MulOp::Mov => (15, a.unwrap(), 7),
            }
        };
        let (waddr_a, ma) = waddr(self.add_dst, matches!(self.add, AddOp::StVpmv));
        let (waddr_m, mm) = waddr(self.mul_dst, false);
        let mut set = self.sig;
        if imm.is_some() {
            if set != 0 {
                return Err(Error::FieldClash);
            }
            set = sig::SMIMM_B;
        }
        let code = signal_code(set).ok_or(Error::UnknownSignals)?;
        // The condition field: an ALU condition, or a signal's destination.
        let cond = match self.sig_dst {
            Some(d) => {
                if self.cond != Cond::None {
                    return Err(Error::FieldClash);
                }
                let (w, m) = waddr(d, false);
                w as u32 | (m as u32) << 6
            }
            None => self.cond.field(),
        };
        let mut w: u64 = 0;
        w |= (mul_op as u64) << 58;
        w |= (code as u64) << 53;
        w |= (cond as u64) << 46;
        if mm {
            w |= 1 << 45;
        }
        if ma {
            w |= 1 << 44;
        }
        w |= (waddr_m as u64) << 38;
        w |= (waddr_a as u64) << 32;
        w |= (add_op as u64) << 24;
        w |= (mul_b_mux as u64) << 21;
        w |= (mul_a_mux as u64) << 18;
        w |= (add_b_mux as u64) << 15;
        w |= (add_a_mux as u64) << 12;
        w |= (raddr_a.unwrap_or(0) as u64) << 6;
        w |= imm.or(raddr_b).unwrap_or(0) as u64;
        Ok(w)
    }
}

/// (write address, magic) for a destination. A VPM store has no
/// destination: its write address is 0 and not magic.
fn waddr(d: Dst, stvpm: bool) -> (u8, bool) {
    if stvpm {
        return (0, false);
    }
    match d {
        Dst::R(n) => (n, true),
        Dst::Rf(n) => (n, false),
        Dst::Nop => (magic::NOP, true),
        Dst::Tlb => (magic::TLB, true),
        Dst::Tlbu => (magic::TLBU, true),
        Dst::Tmus => (magic::TMUS, true),
        Dst::Tmut => (magic::TMUT, true),
        Dst::Tmub => (magic::TMUB, true),
    }
}

/// A program: instructions packed to little-endian bytes, ending with
/// the thread end.
/// `body`, then the program's end: one `thrsw` and its two delay slots.
///
/// Until 13 November this appended two `thrsw` in a row. Mesa's own
/// programs on the Pi 400 (tools/pi400-capture, V3D_DEBUG=qpu,
/// tasks/pi400-mesa-capture.REPORT.md) end with a single one, and use
/// two in a row for something else: the *last thread switch* before the
/// end, the one that puts a fragment shader into its final section,
/// where it holds the tile buffer's scoreboard and may write the TLB
/// (see [`triangle::fragment`]). A program whose only switch is its end
/// starts in that section, which the shader record says ("start in
/// final thread section", set for our coordinate and vertex shaders as
/// Mesa sets it).
pub fn assemble(body: &[Instr]) -> Result<Vec<u8>, Error> {
    let mut words: Vec<u64> = body.iter().map(|i| i.pack()).collect::<Result<_, _>>()?;
    words.push(Instr::nop().with_sig(sig::THRSW).pack()?);
    words.push(Instr::nop().pack()?);
    words.push(Instr::nop().pack()?);
    Ok(words.iter().flat_map(|w| w.to_le_bytes()).collect())
}

/// The TLB colour write configuration the fragment shader's `tlbu` write
/// takes from its uniform stream (Mesa's nir_to_vir.c): render target 0,
/// per-pixel, f16 with the halves swapped, four components - every bit
/// set, as it happens, with the top 24 bits ones as Mesa leaves them.
pub const TLB_CONFIG_RT0_RGBA8: u32 = 0xFFFF_FFFF;

/// The three programs of the flat-coloured triangle.
pub mod triangle {
    use super::*;
    use AddOp::{Fadd, Ftoin, LdVpmvIn, StVpmv, Vfpack, Vpmwt};

    /// The coordinate shader (binning): the four attribute words to the
    /// VPM output as clip coordinates, then x and y scaled to the
    /// viewport (24.8 fixed, as integers) from the two scale uniforms.
    /// The vertices carry w = 1, so 1/w is not computed.
    pub fn coordinate() -> Vec<Instr> {
        let mut p = Vec::new();
        for i in 0..4u8 {
            p.push(Instr::add1(LdVpmvIn, Dst::Rf(i), Src::Imm(i as u32)));
        }
        for i in 0..4u8 {
            p.push(Instr::add(StVpmv, Dst::Nop, Src::Imm(i as u32), Src::Rf(i)));
        }
        p.extend(scaled_xy());
        p.push(Instr::add(StVpmv, Dst::Nop, Src::Imm(4), Src::R(0)));
        p.push(Instr::add(StVpmv, Dst::Nop, Src::Imm(5), Src::R(1)));
        p.push(Instr::add1(Vpmwt, Dst::Nop, Src::R(0)));
        p
    }

    /// The vertex shader (rendering): scaled x and y, then z scaled and
    /// offset from two more uniforms, then 1/w = 1.
    pub fn vertex() -> Vec<Instr> {
        let mut p = Vec::new();
        for i in 0..3u8 {
            p.push(Instr::add1(LdVpmvIn, Dst::Rf(i), Src::Imm(i as u32)));
        }
        p.extend(scaled_xy());
        p.push(Instr::add(StVpmv, Dst::Nop, Src::Imm(0), Src::R(0)));
        p.push(Instr::add(StVpmv, Dst::Nop, Src::Imm(1), Src::R(1)));
        p.push(Instr::nop().with_sig(sig::LDUNIF));
        p.push(Instr::mul(MulOp::Fmul, Dst::R(2), Src::Rf(2), Src::R(5)));
        p.push(Instr::nop().with_sig(sig::LDUNIF));
        p.push(Instr::add(Fadd, Dst::R(2), Src::R(2), Src::R(5)));
        p.push(Instr::add(StVpmv, Dst::Nop, Src::Imm(2), Src::R(2)));
        p.push(Instr::mov(Dst::R(3), Src::Imm(0x3F80_0000)));
        p.push(Instr::add(StVpmv, Dst::Nop, Src::Imm(3), Src::R(3)));
        p.push(Instr::add1(Vpmwt, Dst::Nop, Src::R(0)));
        p
    }

    /// A vertex shader that ignores its inputs: corners at fixed 24.8
    /// screen offsets from the viewport centre - (-128, -128), (128,
    /// -128), (0, 128) pixels - zs 0.5, 1/w 1, from small immediates
    /// (2^15 and 2^7 scaled: 128 px = 32768 in 24.8, not an immediate,
    /// so built as 2^7 * 2^8 with one fmul), to tell a geometry fault
    /// from a fragment one.
    pub fn vertex_fixed() -> Vec<Instr> {
        use MulOp::Fmul;
        // r4 = 256.0 (2^8 is not a small immediate: 2^7 * 2).
        let mut p = alloc::vec![
            Instr::mov(Dst::R(4), Src::Imm(0x4300_0000)),
            Instr::mul(Fmul, Dst::R(4), Src::R(4), Src::Imm(0x4000_0000)),
            // r3 = vertex index 0..2 as a float: the VPM input's fourth
            // word is w = 1 for every vertex, so the index is not there;
            // instead this shader reads x from the attribute to pick a
            // corner: x < 0 -> left, x > 0.25 -> right, else top.
            Instr::add1(LdVpmvIn, Dst::Rf(0), Src::Imm(0)),
            Instr::nop(),
            // xs = rf0 * 128 * 256 (x is -0.5, 0.5 or 0 -> -64, 64, 0 px... scaled below to +-128)
            Instr::mul(Fmul, Dst::R(0), Src::Rf(0), Src::Imm(0x4300_0000)),
            Instr::mul(Fmul, Dst::R(0), Src::R(0), Src::R(4)),
            Instr::mul(Fmul, Dst::R(0), Src::R(0), Src::Imm(0x4000_0000)),
            Instr::add1(Ftoin, Dst::R(0), Src::R(0)),
            Instr::add(StVpmv, Dst::Nop, Src::Imm(0), Src::R(0)),
            // ys = -128 px for the base corners, +128 for the top: y attribute likewise.
            Instr::add1(LdVpmvIn, Dst::Rf(1), Src::Imm(1)),
            Instr::nop(),
            Instr::mul(Fmul, Dst::R(1), Src::Rf(1), Src::Imm(0x4300_0000)),
            Instr::mul(Fmul, Dst::R(1), Src::R(1), Src::R(4)),
            Instr::mul(Fmul, Dst::R(1), Src::R(1), Src::Imm(0x4000_0000)),
            Instr::add1(Ftoin, Dst::R(1), Src::R(1)),
            Instr::add(StVpmv, Dst::Nop, Src::Imm(1), Src::R(1)),
            Instr::mov(Dst::R(2), Src::Imm(0x3F00_0000)),
            Instr::add(StVpmv, Dst::Nop, Src::Imm(2), Src::R(2)),
            Instr::mov(Dst::R(3), Src::Imm(0x3F80_0000)),
            Instr::add(StVpmv, Dst::Nop, Src::Imm(3), Src::R(3)),
            Instr::add1(Vpmwt, Dst::Nop, Src::R(0)),
        ];
        p.retain(|_| true);
        p
    }

    /// r0 = ftoin(rf0 * uniform), r1 = ftoin(rf1 * uniform).
    fn scaled_xy() -> Vec<Instr> {
        alloc::vec![
            Instr::nop().with_sig(sig::LDUNIF),
            Instr::mul(MulOp::Fmul, Dst::R(0), Src::Rf(0), Src::R(5)),
            Instr::nop().with_sig(sig::LDUNIF),
            Instr::mul(MulOp::Fmul, Dst::R(1), Src::Rf(1), Src::R(5)),
            Instr::add1(Ftoin, Dst::R(0), Src::R(0)),
            Instr::add1(Ftoin, Dst::R(1), Src::R(1)),
        ]
    }

    /// The fragment shader: one colour, (1, 0.5, 0.25, 1) from small
    /// immediates, packed as two f16 pairs to the tile buffer, in the
    /// shape Mesa gives the same shader on the Pi 400 (13 Nov capture):
    /// first the last thread switch - two `thrsw` in a row and a delay
    /// slot - which takes the fragment's place in the tile buffer's
    /// scoreboard, then the two TLB writes, then the end. Both writes go
    /// to `tlb`: Mesa writes no configuration word for an RGBA8 target
    /// (its computed word is all ones, the default, and it then leaves
    /// out the `tlbu` write that would carry it).
    pub fn fragment() -> Vec<Instr> {
        fragment_variant(FsVariant::Mesa)
    }

    /// The forms tried on the board. `Mesa` is the one above. The rest
    /// write the TLB with no thread switch before - outside the final
    /// section, which is why no pixel of them ever reached the frame
    /// buffer (11 probes, 13 Nov): f16 pairs through `tlbu`, f32 one
    /// component per write, and f16 after a single (not last) switch.
    #[derive(Clone, Copy, PartialEq, Eq, Debug)]
    pub enum FsVariant {
        Mesa,
        F16,
        F32,
        F16AfterSwitch,
    }

    pub fn fragment_variant(v: FsVariant) -> Vec<Instr> {
        let mut p = Vec::new();
        if v == FsVariant::Mesa {
            p.push(Instr::nop().with_sig(sig::THRSW));
            p.push(Instr::nop().with_sig(sig::THRSW));
            p.push(Instr::nop());
            p.push(Instr::mov(Dst::R(0), Src::Imm(0x3F80_0000)));
            p.push(Instr::mov(Dst::R(1), Src::Imm(0x3F00_0000)));
            p.push(Instr::add(Vfpack, Dst::Tlb, Src::R(0), Src::R(1)));
            p.push(Instr::mov(Dst::R(2), Src::Imm(0x3E80_0000)));
            p.push(Instr::add(Vfpack, Dst::Tlb, Src::R(2), Src::R(0)));
            return p;
        }
        if v == FsVariant::F16AfterSwitch {
            p.push(Instr::nop().with_sig(sig::THRSW));
            p.push(Instr::nop());
            p.push(Instr::nop());
        }
        match v {
            FsVariant::Mesa => unreachable!(),
            FsVariant::F16 | FsVariant::F16AfterSwitch => {
                p.push(Instr::mov(Dst::R(0), Src::Imm(0x3F80_0000)));
                p.push(Instr::mov(Dst::R(1), Src::Imm(0x3F00_0000)));
                p.push(Instr::add(Vfpack, Dst::Tlbu, Src::R(0), Src::R(1)));
                p.push(Instr::mov(Dst::R(2), Src::Imm(0x3E80_0000)));
                p.push(Instr::add(Vfpack, Dst::Tlb, Src::R(2), Src::R(0)));
            }
            FsVariant::F32 => {
                p.push(Instr::mov(Dst::Tlbu, Src::Imm(0x3F80_0000)));
                p.push(Instr::mov(Dst::Tlb, Src::Imm(0x3F00_0000)));
                p.push(Instr::mov(Dst::Tlb, Src::Imm(0x3E80_0000)));
                p.push(Instr::mov(Dst::Tlb, Src::Imm(0x3F80_0000)));
            }
        }
        p
    }

    /// The TLB configuration for the f32 form: per-pixel, render target
    /// 0, f32 colour, vector size 4 (encoded as 3).
    #[allow(clippy::identity_op)] // `(0 << n)` terms document the fields left clear.
    pub const TLB_CONFIG_RT0_F32: u32 = 0xFFFF_FF00 | (1 << 2) | (7 << 3) | (0 << 6) | 3;

    /// The uniforms each program reads, in order.
    pub fn coordinate_uniforms(x_scale: f32, y_scale: f32) -> [u32; 2] {
        [x_scale.to_bits(), y_scale.to_bits()]
    }
    pub fn vertex_uniforms(x_scale: f32, y_scale: f32, z_scale: f32, z_offset: f32) -> [u32; 4] {
        [x_scale.to_bits(), y_scale.to_bits(), z_scale.to_bits(), z_offset.to_bits()]
    }
    pub fn fragment_uniforms() -> [u32; 1] {
        [TLB_CONFIG_RT0_RGBA8]
    }
    pub fn fragment_uniforms_variant(v: FsVariant) -> [u32; 1] {
        [if v == FsVariant::F32 { TLB_CONFIG_RT0_F32 } else { TLB_CONFIG_RT0_RGBA8 }]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn nop_and_thrsw_pack_to_mesas_words() {
        assert_eq!(Instr::nop().pack().unwrap(), 0x3c00_3186_bb80_0000);
        assert_eq!(Instr::nop().with_sig(sig::THRSW).pack().unwrap(), 0x3c20_3186_bb80_0000);
    }

    /// Words from Mesa 26.2.6's programs for the same draw on the Pi 400
    /// (V3D_DEBUG=qpu, 13 Nov; tasks/pi400-mesa-capture.REPORT.md): what
    /// the hardware ran and drew with.
    const MESA_THRSW: u64 = 0x3c20_3186_bb80_0000;
    const MESA_NOP: u64 = 0x3c00_3186_bb80_0000;
    /// The last three words of Mesa's vertex and coordinate shaders.
    const MESA_VS_END: [u64; 3] = [MESA_THRSW, MESA_NOP, MESA_NOP];
    /// The first three words of Mesa's fragment shader: the last thread
    /// switch, before any TLB write.
    const MESA_FS_START: [u64; 3] = [MESA_THRSW, MESA_THRSW, MESA_NOP];

    fn words(bytes: &[u8]) -> Vec<u64> {
        bytes.chunks(8).map(|c| u64::from_le_bytes(c.try_into().unwrap())).collect()
    }

    #[test]
    fn a_program_ends_as_mesas_do_with_one_thrsw_and_two_delay_slots() {
        let w = words(&assemble(&[Instr::nop()]).unwrap());
        assert_eq!(w.len(), 4);
        assert_eq!(w[1..], MESA_VS_END);
        for p in [triangle::coordinate(), triangle::vertex()] {
            let w = words(&assemble(&p).unwrap());
            assert_eq!(w[w.len() - 3..], MESA_VS_END);
            assert_eq!(w.iter().filter(|&&x| x == MESA_THRSW).count(), 1, "no other switch: it starts in its final section");
        }
    }

    #[test]
    fn the_fragment_shader_takes_its_last_switch_before_writing_the_tlb() {
        let w = words(&assemble(&triangle::fragment()).unwrap());
        assert_eq!(w[..3], MESA_FS_START);
        assert_eq!(w[w.len() - 3..], MESA_VS_END);
        // Every TLB write (waddr 6 on the add side: `tlb`; 7 would be
        // `tlbu`) after the switch pair and before the end.
        let p = triangle::fragment();
        let tlb: Vec<usize> = p.iter().enumerate().filter(|(_, i)| matches!(i.add_dst, Dst::Tlb | Dst::Tlbu)).map(|(n, _)| n).collect();
        assert_eq!(tlb.len(), 2);
        assert!(tlb.iter().all(|&n| n >= 3));
        assert!(p.iter().all(|i| i.add_dst != Dst::Tlbu), "no configuration word: the default, as Mesa leaves it");
    }

    #[test]
    fn fields_land_where_the_layout_says() {
        // fmul r0, rf3, r5: mul op 21, mux a 6 (rf, raddr_a 3), mux b 5, waddr_m 0 magic.
        let w = Instr::mul(MulOp::Fmul, Dst::R(0), Src::Rf(3), Src::R(5)).pack().unwrap();
        assert_eq!(w >> 58, 21);
        assert_eq!((w >> 18) & 7, 6);
        assert_eq!((w >> 21) & 7, 5);
        assert_eq!((w >> 6) & 63, 3);
        assert_eq!((w >> 38) & 63, 0);
        assert_eq!((w >> 45) & 1, 1);
        // The add side is a nop: op 187, waddr 6 magic.
        assert_eq!((w >> 24) & 0xFF, 187);
        assert_eq!((w >> 32) & 63, 6);
        assert_eq!((w >> 44) & 1, 1);
        // mov r1, 0.5: or with the immediate on mux b, sig 15, raddr_b 39.
        let w = Instr::mov(Dst::R(1), Src::Imm(0x3F00_0000)).pack().unwrap();
        assert_eq!((w >> 53) & 31, 15);
        assert_eq!(w & 63, 39);
        assert_eq!((w >> 12) & 7, 7);
        assert_eq!((w >> 15) & 7, 7);
        assert_eq!((w >> 24) & 0xFF, 182);
        assert_eq!((w >> 32) & 63, 1);
        // stvpmv 2, r0: no destination, not magic, op 248.
        let w = Instr::add(AddOp::StVpmv, Dst::Nop, Src::Imm(2), Src::R(0)).pack().unwrap();
        assert_eq!((w >> 24) & 0xFF, 248);
        assert_eq!((w >> 32) & 63, 0);
        assert_eq!((w >> 44) & 1, 0);
        assert_eq!((w >> 15) & 7, 0); // b = r0
        // ftoin r1, r1: op 245 (its unpack bit is already set), mux b 3.
        let w = Instr::add1(AddOp::Ftoin, Dst::R(1), Src::R(1)).pack().unwrap();
        assert_eq!((w >> 24) & 0xFF, 245);
        assert_eq!((w >> 15) & 7, 3);
        // vpmwt: op 187 with mux a 6, mux b 2.
        let w = Instr::add1(AddOp::Vpmwt, Dst::Nop, Src::R(0)).pack().unwrap();
        assert_eq!((w >> 24) & 0xFF, 187);
        assert_eq!((w >> 12) & 7, 6);
        assert_eq!((w >> 15) & 7, 2);
        // vfpack tlbu, r0, r1: op 53 and the magic TLBU destination.
        let w = Instr::add(AddOp::Vfpack, Dst::Tlbu, Src::R(0), Src::R(1)).pack().unwrap();
        assert_eq!((w >> 24) & 0xFF, 53);
        assert_eq!((w >> 32) & 63, 8);
        assert_eq!((w >> 44) & 1, 1);
    }

    #[test]
    fn fadd_orders_its_operands_as_the_packer_does() {
        // fadd r2, r2, r5: a mux 2, b mux 5, no swap.
        let w = Instr::add(AddOp::Fadd, Dst::R(2), Src::R(2), Src::R(5)).pack().unwrap();
        assert_eq!((w >> 12) & 7, 2);
        assert_eq!((w >> 15) & 7, 5);
        assert_eq!((w >> 24) & 0xFF, 5);
        // fadd r2, r5, r2: swapped so the lower mux comes first.
        let w = Instr::add(AddOp::Fadd, Dst::R(2), Src::R(5), Src::R(2)).pack().unwrap();
        assert_eq!((w >> 12) & 7, 2);
        assert_eq!((w >> 15) & 7, 5);
        // fmax swaps the other way.
        let w = Instr::add(AddOp::Fmax, Dst::R(2), Src::R(2), Src::R(5)).pack().unwrap();
        assert_eq!((w >> 12) & 7, 5);
        assert_eq!((w >> 24) & 0xFF, 133);
    }

    #[test]
    fn operand_conflicts_are_refused() {
        // Two register-file reads fit (read addresses A and B); a third,
        // or a second beside an immediate, does not.
        assert!(Instr::add(AddOp::Fadd, Dst::R(0), Src::Rf(1), Src::Rf(2)).pack().is_ok());
        let three = Instr::add(AddOp::Fadd, Dst::R(0), Src::Rf(1), Src::Rf(2)).and_mul(Instr::mul(MulOp::Fmul, Dst::R(1), Src::Rf(3), Src::R(0)));
        assert_eq!(three.pack(), Err(Error::TwoRegisterFileReads));
        assert_eq!(Instr::add(AddOp::Fadd, Dst::R(0), Src::Rf(1), Src::Imm(1)).and_mul(Instr::mul(MulOp::Fmul, Dst::R(1), Src::Rf(3), Src::R(0))).pack(), Err(Error::TwoRegisterFileReads));
        assert_eq!(Instr::add(AddOp::Fadd, Dst::R(0), Src::Imm(1), Src::Imm(2)).pack(), Err(Error::TwoImmediates));
        assert_eq!(Instr::mov(Dst::R(0), Src::Imm(0x1234)).pack(), Err(Error::NoSuchImmediate));
        assert!(Instr::add(AddOp::Fadd, Dst::R(0), Src::Rf(1), Src::Rf(1)).pack().is_ok());
        // An immediate is a signal of its own; so is an unseen combination.
        assert_eq!(Instr::mov(Dst::R(0), Src::Imm(1)).with_sig(sig::LDUNIF).pack(), Err(Error::FieldClash));
        assert_eq!(Instr::nop().with_sig(sig::LDTMU | sig::THRSW).pack(), Err(Error::UnknownSignals));
        assert_eq!(Instr::nop().with_cond(Cond::IfA).with_sig_to(sig::LDVARY, Dst::R(0)).pack(), Err(Error::FieldClash));
    }

    /// Words from Mesa 26.2.6's programs on the Pi 400 (13 Nov captures,
    /// tools/pi400-capture tests/scenes.sh: V3D_DEBUG=qpu prints each
    /// word beside its disassembly), with the instruction as ours builds
    /// it: every operation, signal, unpack and condition the renderer's
    /// shaders use is held to a word the hardware ran.
    #[test]
    fn instructions_pack_to_the_words_mesa_ran() {
        use AddOp::*;
        use Dst as D;
        use Src::{Imm, R, Rf};
        let fmul = |d, a, b| Instr::mul(MulOp::Fmul, d, a, b);
        let cases: [(u64, Instr); 24] = [
            // ldvary.r0
            (0x3d103186bb800000, Instr::nop().with_sig_to(sig::LDVARY, D::R(0))),
            // nop ; fmul r1, r0, rf0 ; ldvary.r2
            (0x5510b046bbc00000, fmul(D::R(1), R(0), Rf(0)).with_sig_to(sig::LDVARY, D::R(2))),
            // fadd rf3, r1, r5 ; fmul r3, r2, rf0 ; ldvary.r4
            (0x551120c305ca9000, Instr::add(Fadd, D::Rf(3), R(1), R(5)).and_mul(fmul(D::R(3), R(2), Rf(0))).with_sig_to(sig::LDVARY, D::R(4))),
            // fadd rf4, r3, r5 ; fmul r0, r4, rf0 ; thrsw; ldvary.r1
            (0x5530600405d2b000, Instr::add(Fadd, D::Rf(4), R(3), R(5)).and_mul(fmul(D::R(0), R(4), Rf(0))).with_sig_to(sig::THRSW | sig::LDVARY, D::R(1))),
            // vfpack tlb, rf3, rf4 ; nop ; thrsw
            (0x3c2031873583e0c4, Instr::add(Vfpack, D::Tlb, Rf(3), Rf(4)).with_sig(sig::THRSW)),
            // vfpack tlb, rf4.l, rf4.h
            (0x3c0031873b836100, Instr::add(Vfpack, D::Tlb, Rf(4), Rf(4)).add_unpack(Unpack::L, Unpack::H)),
            // ldunifrf.r0
            (0x3d903186bb800000, Instr::nop().with_sig_to(sig::LDUNIFRF, D::R(0))),
            // ldvpmv_in rf3, r5 ; nop ; ldunif
            (0x3c402183bc805000, Instr::add1(LdVpmvIn, D::Rf(3), R(5)).with_sig(sig::LDUNIF)),
            // fadd r4, r0, r4 ; fmul rf19, rf7, rf4 ; ldunifrf.r1
            (0x559054c405de0107, Instr::add(Fadd, D::R(4), R(0), R(4)).and_mul(fmul(D::Rf(19), Rf(7), Rf(4))).with_sig_to(sig::LDUNIFRF, D::R(1))),
            // recip rf26, r1 ; fmul r2, rf10, rf5
            (0x5400209abade914a, Instr::add1(Recip, D::Rf(26), R(1)).and_mul(fmul(D::R(2), Rf(10), Rf(5)))),
            // ffloor r2, r3 ; fmul r3, r4, r5 ; ldunifrf.r0
            (0x559030c2f6b03000, Instr::add1(Ffloor, D::R(2), R(3)).and_mul(fmul(D::R(3), R(4), R(5))).with_sig_to(sig::LDUNIFRF, D::R(0))),
            // ftoiz r0, r2
            (0x3c003180f583a000, Instr::add1(Ftoiz, D::R(0), R(2))),
            // stvpmv r5, rf26
            (0x3c002180f8835680, Instr::add(StVpmv, D::Nop, R(5), Rf(26))),
            // vpmwt
            (0x3c003186bb816000, Instr::add1(Vpmwt, D::Nop, R(0))),
            // fadd r3, r2, r5 ; fmul r4, r0, 0.5
            (0x55e0310305e2a027, Instr::add(Fadd, D::R(3), R(2), R(5)).and_mul(fmul(D::R(4), R(0), Imm(0x3F00_0000)))),
            // mov tmut, r3 (mul)
            (0x3c003886bbec0000, Instr::mmov(D::Tmut, R(3))),
            // mov tmus, r4 ; thrsw; wrtmuc
            (0x3e603846bbf00000, Instr::mmov(D::Tmus, R(4)).with_sig(sig::THRSW | sig::WRTMUC)),
            // fadd r0, r4, r5 ; mov tmub, r1 ; thrsw; wrtmuc
            (0x3e60394005e6c000, Instr::add(Fadd, D::R(0), R(4), R(5)).and_mul(Instr::mmov(D::Tmub, R(1))).with_sig(sig::THRSW | sig::WRTMUC)),
            // ldvary.r0; wrtmuc
            (0x3e903186bb800000, Instr::nop().with_sig_to(sig::LDVARY | sig::WRTMUC, D::R(0))),
            // ldtmu.rf3
            (0x3c80f186bb800000, Instr::nop().with_sig_to(sig::LDTMU, D::Rf(3))),
            // fcmp.pushn -, r0.h, 0.5 ; fmul rf9, r4.h, rf4
            (0x75e09246cdd38127, Instr::add(Fcmp, D::Nop, R(0), Imm(0x3F00_0000)).add_unpack(Unpack::H, Unpack::None).with_cond(Cond::PushN).and_mul(fmul(D::Rf(9), R(4), Rf(4)).mul_unpack(Unpack::H, Unpack::None))),
            // fcmp.pushz -, r0.h, 0 ; fmul rf9, r4.h, rf4 (14 Nov capture)
            (0x75e05246cdd38100, Instr::add(Fcmp, D::Nop, R(0), Imm(0)).add_unpack(Unpack::H, Unpack::None).with_cond(Cond::PushZ).and_mul(fmul(D::Rf(9), R(4), Rf(4)).mul_unpack(Unpack::H, Unpack::None))),
            // fcmp.pushc -, 0.5, r0.h ; fmul rf9, r4.h, rf4
            (0x75e0d246c7d07127, Instr::add(Fcmp, D::Nop, Imm(0x3F00_0000), R(0)).add_unpack(Unpack::None, Unpack::H).with_cond(Cond::PushC).and_mul(fmul(D::Rf(9), R(4), Rf(4)).mul_unpack(Unpack::H, Unpack::None))),
            // setmsf.ifa -, 0 ; fmul rf7, r0.l, rf5
            (0x65e811c6bac37140, Instr::add1(Setmsf, D::Nop, Imm(0)).with_cond(Cond::IfA).and_mul(fmul(D::Rf(7), R(0), Rf(5)).mul_unpack(Unpack::L, Unpack::None))),
        ];
        for (i, (want, ins)) in cases.iter().enumerate() {
            assert_eq!(ins.pack(), Ok(*want), "case {i}: {:#018x} vs {want:#018x}", ins.pack().unwrap_or(0));
        }
    }

    #[test]
    fn the_triangle_programs_assemble() {
        for p in [triangle::coordinate(), triangle::vertex(), triangle::fragment()] {
            let b = assemble(&p).unwrap();
            assert_eq!(b.len(), (p.len() + 3) * 8);
        }
        // The coordinate shader reads two uniforms, the vertex shader four,
        // the fragment shader none (no tlbu configuration word).
        let count = |p: &[Instr]| p.iter().filter(|i| i.sig & sig::LDUNIF != 0).count();
        assert_eq!(count(&triangle::coordinate()), 2);
        assert_eq!(count(&triangle::vertex()), 4);
        assert_eq!(count(&triangle::fragment()), 0);
        assert_eq!(triangle::fragment_variant(triangle::FsVariant::F16).iter().filter(|i| i.add_dst == Dst::Tlbu).count(), 1, "the old probe form still carries its word");
    }
}
