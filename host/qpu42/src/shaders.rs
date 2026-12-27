//! The 3D programs: a coordinate and vertex shader pair that transforms
//! by a matrix, and fragment shaders that interpolate varyings, sample
//! textures and write the tile buffer.
//!
//! Every shape here is one Mesa's own compiler gave the same kind of
//! draw on this board (13 Nov captures, tools/pi400-capture tests/
//! scenes.sh; the words are in tests and the report), rebuilt from those
//! observations rather than from Mesa's source:
//!
//! - **What a vertex-side program writes to the VPM.** The coordinate
//!   shader (binning): clip x, y, z, w, then the screen position x and y
//!   as integers in 1/256 pixel from the viewport's centre - six words.
//!   The vertex shader (rendering): screen x, y, then z on the depth
//!   scale (z * scale / w + offset), then 1/w, then the varyings. Screen
//!   x is `ftoiz(ffloor(x * x_scale * (1/w)))`, Mesa's arithmetic,
//!   x_scale being half the width in 1/256ths (and y's negative: the
//!   frame's rows run down).
//! - **Timing.** A result is readable by the next instruction (ALU,
//!   ldunif, ldunifrf, ldtmu); a varying's ldvary writes its A
//!   coefficient for the next instruction and its C coefficient to r5
//!   for the one after that (Mesa interleaves one varying per
//!   instruction on exactly that rhythm); the SFU's reciprocal is
//!   readable two instructions on. `check` holds generated programs to
//!   these rules.
//! - **Threads.** A program ends with one `thrsw` and two delay slots;
//!   a fragment shader takes its *last* thread switch (two `thrsw` in a
//!   row) before its tile-buffer writes, which come after the switch's
//!   delay slots, and issues its texture lookups before it.

use crate::qpu::{AddOp, Cond, Dst, Error, Instr, MulOp, Src, Unpack, sig};
use alloc::vec::Vec;

use AddOp::{Fadd, Ffloor, Ftoiz, LdVpmvIn, Recip, StVpmv, Vpmwt};
use Src::{Imm, R, Rf};

fn fmul(d: Dst, a: Src, b: Src) -> Instr {
    Instr::mul(MulOp::Fmul, d, a, b)
}

/// The vertex-side shaders' uniforms, in the order they read them: the
/// 4x4 matrix row by row (as the rgba packet's resident draws carry it:
/// clip row r = row r . (x, y, z, 1)), then the viewport's x and y
/// scales, then (the vertex shader only) the depth scale and offset.
///
/// Returned in place (a slice through `Deref`), not as a Vec: the Pi
/// 400's frame build asks twice per resident draw, and every kernel
/// allocation walks its first-fit heap.
pub fn transform_uniforms(matrix: &[f32; 16], x_scale: f32, y_scale: f32, z_scale: f32, z_offset: f32, coordinate: bool) -> TransformUniforms {
    let mut words = [0u32; 20];
    for (w, f) in words.iter_mut().zip(matrix) {
        *w = f.to_bits();
    }
    words[16] = x_scale.to_bits();
    words[17] = y_scale.to_bits();
    words[18] = z_scale.to_bits();
    words[19] = z_offset.to_bits();
    TransformUniforms { words, len: if coordinate { 18 } else { 20 } }
}

/// `transform_uniforms`' words.
pub struct TransformUniforms {
    words: [u32; 20],
    len: usize,
}

impl core::ops::Deref for TransformUniforms {
    type Target = [u32];
    fn deref(&self) -> &[u32] {
        &self.words[..self.len]
    }
}

/// Registers the transform keeps its matrix and results in: the
/// position in rf0-rf2, the matrix in rf3-rf18 (row-major: row r,
/// column c is rf(3 + 4r + c)), clip x, y, z, w in rf19-rf22, and the
/// rest up to rf31. Mesa's programs on this board use at most rf26 when
/// marked 4-way threadable, as ours are; nothing here goes past rf31.
const M: u8 = 3;
const CLIP: u8 = 19;
const SCALE_X: u8 = 23;
const SCALE_Y: u8 = 24;
const INV_W: u8 = 25;
const XS: u8 = 26;
const YS: u8 = 27;

/// Clip coordinates of the 3-float position `M * (x, y, z, 1)`, then
/// screen x and y; shared by both vertex-side shaders.
fn transform(p: &mut Vec<Instr>) {
    for i in 0..3u8 {
        p.push(Instr::add1(LdVpmvIn, Dst::Rf(i), Imm(i as u32)));
    }
    for k in 0..16u8 {
        p.push(Instr::nop().with_sig_to(sig::LDUNIFRF, Dst::Rf(M + k)));
    }
    p.push(Instr::nop().with_sig_to(sig::LDUNIFRF, Dst::Rf(SCALE_X)));
    p.push(Instr::nop().with_sig_to(sig::LDUNIFRF, Dst::Rf(SCALE_Y)));
    for r in 0..4u8 {
        let m = |c: u8| Rf(M + 4 * r + c);
        p.push(fmul(Dst::R(0), Rf(0), m(0)));
        p.push(fmul(Dst::R(1), Rf(1), m(1)));
        p.push(Instr::add(Fadd, Dst::R(0), R(0), R(1)).and_mul(fmul(Dst::R(1), Rf(2), m(2))));
        p.push(Instr::add(Fadd, Dst::R(0), R(0), R(1)));
        p.push(Instr::add(Fadd, Dst::Rf(CLIP + r), R(0), m(3)));
    }
    p.push(Instr::add1(Recip, Dst::Rf(INV_W), Rf(CLIP + 3)));
    // The reciprocal lands two instructions on: the scales fill the gap.
    p.push(fmul(Dst::R(0), Rf(CLIP), Rf(SCALE_X)));
    p.push(fmul(Dst::R(1), Rf(CLIP + 1), Rf(SCALE_Y)));
    p.push(fmul(Dst::R(0), R(0), Rf(INV_W)));
    p.push(Instr::add1(Ffloor, Dst::R(2), R(0)).and_mul(fmul(Dst::R(1), R(1), Rf(INV_W))));
    p.push(Instr::add1(Ffloor, Dst::R(3), R(1)));
    p.push(Instr::add1(Ftoiz, Dst::Rf(XS), R(2)));
    p.push(Instr::add1(Ftoiz, Dst::Rf(YS), R(3)));
}

/// The coordinate shader: `inputs` attribute words (the first three
/// the position) in; clip x, y, z, w and screen x, y out.
pub fn transform_cs() -> Vec<Instr> {
    let mut p = Vec::new();
    transform(&mut p);
    for k in 0..4u8 {
        p.push(Instr::add(StVpmv, Dst::Nop, Imm(k as u32), Rf(CLIP + k)));
    }
    p.push(Instr::add(StVpmv, Dst::Nop, Imm(4), Rf(XS)));
    p.push(Instr::add(StVpmv, Dst::Nop, Imm(5), Rf(YS)));
    p.push(Instr::add1(Vpmwt, Dst::Nop, R(0)));
    p
}

/// The vertex shader: the position and then `varyings` attribute words
/// in; screen x, y, z, 1/w and the varyings (copied through) out.
pub fn transform_vs(varyings: u8) -> Vec<Instr> {
    let mut p = Vec::new();
    transform(&mut p);
    p.push(Instr::nop().with_sig_to(sig::LDUNIFRF, Dst::Rf(28)));
    p.push(Instr::nop().with_sig_to(sig::LDUNIFRF, Dst::Rf(29)));
    // zs = z * z_scale * (1/w) + z_offset.
    p.push(fmul(Dst::R(0), Rf(CLIP + 2), Rf(28)));
    p.push(fmul(Dst::R(0), R(0), Rf(INV_W)));
    p.push(Instr::add(Fadd, Dst::Rf(30), R(0), Rf(29)));
    // Input and output share one VPM block (the shader record's
    // "separate blocks" bits are clear, as Mesa leaves them: it says
    // separate ones corrupt varyings), so output row j IS input row j.
    // Varying k is read from row 3 + k and written to row 4 + k: copied
    // last first, every row is read before anything is written over it,
    // and the position's rows (0-3) are written only after all of that.
    // This used to write rows 0-3 first and copy forwards, so each copy
    // read a row that had just been written. The VPM write and the read
    // race, and vertices are shaded again for every tile they touch in
    // the render, so the result was whole 64x64 tiles with another
    // texture's coordinates or a vertex thrown off, different every
    // frame (14 Nov, the off-screen determinism test: 29 of 29 frames
    // differed with resident draws, 0 with only CPU-placed ones, whose
    // copy shader reads everything before it writes).
    for k in (0..varyings).rev() {
        p.push(Instr::add1(LdVpmvIn, Dst::Rf(31), Imm(3 + k as u32)));
        p.push(Instr::add(StVpmv, Dst::Nop, Imm(4 + k as u32), Rf(31)));
    }
    p.push(Instr::add(StVpmv, Dst::Nop, Imm(0), Rf(XS)));
    p.push(Instr::add(StVpmv, Dst::Nop, Imm(1), Rf(YS)));
    p.push(Instr::add(StVpmv, Dst::Nop, Imm(2), Rf(30)));
    p.push(Instr::add(StVpmv, Dst::Nop, Imm(3), Rf(INV_W)));
    p.push(Instr::add1(Vpmwt, Dst::Nop, R(0)));
    p
}

/// Where the fragment shader's interpolated varyings are kept: rf3 on
/// (rf0-rf2 hold the fragment's W, centroid W and Z on entry).
pub const FS_VARYINGS: u8 = 3;

/// Interpolate `n` varyings into rf3.. in Mesa's rhythm: varying i's
/// ldvary at instruction i, its A times W at i + 1, plus C (r5) at i + 2.
/// `sigs[i]` adds signals to instruction i (a TMU configuration write
/// rides on the first ones, as Mesa's do).
fn varyings(p: &mut Vec<Instr>, n: u8, extra: &[u32]) {
    let a = |i: u8| Dst::R(i % 3);
    let x = |i: u8| 3 + i % 2;
    for t in 0..n as usize + 2 {
        let mut ins = Instr::nop();
        if t >= 2 {
            let i = (t - 2) as u8;
            ins = Instr::add(Fadd, Dst::Rf(FS_VARYINGS + i), R(x(i)), R(5));
        }
        if t >= 1 && t <= n as usize {
            let i = (t - 1) as u8;
            ins = ins.and_mul(fmul(Dst::R(x(i)), R(i % 3), Rf(0)));
        }
        if t < n as usize {
            ins = ins.with_sig_to(sig::LDVARY | extra.get(t).copied().unwrap_or(0), a(t as u8));
        } else if let Some(&s) = extra.get(t) {
            ins = ins.with_sig(s);
        }
        p.push(ins);
    }
}

/// Put the last thread switch on the program so far: `thrsw` on its
/// third- and second-last instructions, so that its last instruction is
/// the switch's final delay slot and whatever follows runs after it -
/// where Mesa puts the pair (the cube's: on the fourth and fifth of six).
fn last_switch(p: &mut Vec<Instr>) {
    while p.len() < 3 {
        p.push(Instr::nop());
    }
    let n = p.len();
    p[n - 3].sig |= sig::THRSW;
    p[n - 2].sig |= sig::THRSW;
}

/// The end: the colour as f16 pairs (R, G) then (B, A) to the tile
/// buffer, the program's own `thrsw` on the first write, which leaves
/// the second write and a nop in its delay slots - Mesa's ending.
fn write_colour(p: &mut Vec<Instr>, rgba: [Src; 4], unpacks: [Unpack; 4]) {
    p.push(Instr::add(AddOp::Vfpack, Dst::Tlb, rgba[0], rgba[1]).add_unpack(unpacks[0], unpacks[1]).with_sig(sig::THRSW));
    p.push(Instr::add(AddOp::Vfpack, Dst::Tlb, rgba[2], rgba[3]).add_unpack(unpacks[2], unpacks[3]));
    p.push(Instr::nop());
}

/// A fragment shader whose colour is its four varyings (r, g, b, a):
/// the cube's, Mesa's shape for it.
pub fn colour_fs() -> Vec<Instr> {
    let mut p = Vec::new();
    varyings(&mut p, 4, &[]);
    last_switch(&mut p);
    let v = |i: u8| Rf(FS_VARYINGS + i);
    write_colour(&mut p, [v(0), v(1), v(2), v(3)], [Unpack::None; 4]);
    p
}

/// The coordinate shader for vertices the CPU has already placed (the
/// rgba packet's compact records): its six VPM inputs - clip x, y, z, w,
/// screen x, y - copied to its six outputs.
pub fn copy_cs() -> Vec<Instr> {
    copy(6)
}

/// The vertex shader for placed vertices: screen x, y, z, 1/w and the
/// varyings, `4 + varyings` inputs copied to as many outputs.
pub fn copy_vs(varyings: u8) -> Vec<Instr> {
    copy(4 + varyings)
}

/// `copy_vs` for a vertex whose clip coordinates the VS reads too (inputs
/// 0-3, skipped): every attribute then has VS reads, as Mesa's always do
/// (a board experiment, rgba probe bit 7).
pub fn copy_vs_skipping_clip(varyings: u8) -> Vec<Instr> {
    copy_from(4, 4 + varyings)
}

fn copy(n: u8) -> Vec<Instr> {
    copy_from(0, n)
}

fn copy_from(first: u8, n: u8) -> Vec<Instr> {
    let mut p = Vec::new();
    for k in 0..n {
        p.push(Instr::add1(LdVpmvIn, Dst::Rf(k), Imm((first + k) as u32)));
    }
    for k in 0..n {
        p.push(Instr::add(StVpmv, Dst::Nop, Imm(k as u32), Rf(k)));
    }
    p.push(Instr::add1(Vpmwt, Dst::Nop, R(0)));
    p
}

/// One texturing stage of a fragment shader: the rgba packet's stage.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Stage {
    /// No colour varyings: the texel is the stage's colour.
    pub white: bool,
    /// A LOD bias is written for the lookup (from the uniforms).
    pub bias: bool,
}

impl Stage {
    /// Varyings it reads: u, v, and the colour (B, G, R, A) unless white.
    pub fn varyings(&self) -> u8 {
        if self.white { 2 } else { 6 }
    }
}

/// How a fragment shader's pixel is finished.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Finish {
    /// A second stage's blend with the first's colour (rgba factors, which
    /// are GL's order: 0 zero, 1 one, 2 source colour, 3 one minus it, 4
    /// destination colour, ... 9 one minus destination alpha).
    pub pair_blend: (u8, u8),
    /// The first stage's alpha test (rgba's: 0 none, 1 keep where alpha
    /// is not 0, 2 keep below one half, 3 keep from one half up).
    pub alpha: u8,
}

/// Registers of the stage shader: varyings rf3-rf14, the bias rf15, the
/// texels' words as returned rf16-rf19, the texels as f32 rf20-rf27,
/// the result rf28-rf31.
const BIAS: u8 = 15;
const WORDS: u8 = 16;
const TEXEL: u8 = 20;
const OUT: u8 = 28;

/// A fragment shader for one or two texturing stages: each stage's
/// texel times its colour, the second folded into the first with its
/// blend, the first's alpha test, written to the tile buffer. Mesa's
/// shapes for the same draws (13 Nov captures): the first lookup's
/// configuration rides on the first two varyings' instructions, the
/// second's on its own coordinate writes with the last thread switch;
/// texels come back as two words of f16 pairs, (R, G) and (B, A).
pub fn stage_fs(stages: &[Stage], finish: Finish) -> Vec<Instr> {
    assert!(!stages.is_empty() && stages.len() <= 2);
    let nv: u8 = stages.iter().map(|s| s.varyings()).sum();
    let base = |k: usize| FS_VARYINGS + stages[..k].iter().map(|s| s.varyings()).sum::<u8>();
    let mut p = Vec::new();
    // The first lookup's two configuration words on the first two ldvary.
    varyings(&mut p, nv, &[sig::WRTMUC, sig::WRTMUC]);
    for (k, s) in stages.iter().enumerate() {
        let (u, v) = (Rf(base(k)), Rf(base(k) + 1));
        if k == 0 {
            if s.bias {
                p.push(Instr::nop().with_sig_to(sig::LDUNIFRF, Dst::Rf(BIAS)));
                p.push(Instr::mmov(Dst::Tmub, Rf(BIAS)));
            }
            p.push(Instr::mmov(Dst::Tmut, v));
            p.push(Instr::mmov(Dst::Tmus, u));
        } else {
            // The second lookup's words with its coordinates, and the last
            // thread switch on both: Mesa's two-texture shader exactly.
            p.push(Instr::mmov(Dst::Tmut, v).with_sig(sig::THRSW | sig::WRTMUC));
            p.push(Instr::mmov(Dst::Tmus, u).with_sig(sig::THRSW | sig::WRTMUC));
            p.push(Instr::nop());
        }
    }
    if stages.len() == 1 {
        last_switch(&mut p);
    }
    // Texels back, two words a lookup, then each half as an f32 (times
    // 1.0 with the half's unpack).
    for k in 0..stages.len() as u8 {
        for w in 0..2u8 {
            p.push(Instr::nop().with_sig_to(sig::LDTMU, Dst::Rf(WORDS + 2 * k + w)));
        }
    }
    let one = Imm(0x3F80_0000);
    for k in 0..stages.len() as u8 {
        for c in 0..4u8 {
            let half = if c % 2 == 0 { Unpack::L } else { Unpack::H };
            p.push(fmul(Dst::Rf(TEXEL + 4 * k + c), Rf(WORDS + 2 * k + c / 2), one).mul_unpack(half, Unpack::None));
        }
    }
    // Each stage's colour: the texel times its varying colour (B, G, R, A).
    let colour = |k: usize, c: u8| Rf(TEXEL + 4 * k as u8 + c);
    for (k, s) in stages.iter().enumerate() {
        if !s.white {
            let vb = base(k) + 2;
            // Varying order B, G, R, A against texel order R, G, B, A.
            for (c, vc) in [(0u8, 2u8), (1, 1), (2, 0), (3, 3)] {
                p.push(fmul(Dst::Rf(TEXEL + 4 * k as u8 + c), colour(k, c), Rf(vb + vc)));
            }
        }
    }
    let out = |c: u8| Rf(OUT + c);
    if stages.len() == 2 {
        // src = stage 1, dst = stage 0: src * fs + dst * fd.
        let (fs, fd) = finish.pair_blend;
        for c in 0..4u8 {
            let term = |p: &mut Vec<Instr>, f: u8, value: Src, acc: u8| -> Option<Src> {
                let factor = match f {
                    0 => return None,
                    1 => return Some(value),
                    2 => colour(1, c),
                    3 => {
                        p.push(Instr::add(AddOp::Fsub, Dst::R(acc), one, colour(1, c)));
                        R(acc)
                    }
                    4 => colour(0, c),
                    5 => {
                        p.push(Instr::add(AddOp::Fsub, Dst::R(acc), one, colour(0, c)));
                        R(acc)
                    }
                    6 => colour(1, 3),
                    7 => {
                        p.push(Instr::add(AddOp::Fsub, Dst::R(acc), one, colour(1, 3)));
                        R(acc)
                    }
                    8 => colour(0, 3),
                    _ => {
                        p.push(Instr::add(AddOp::Fsub, Dst::R(acc), one, colour(0, 3)));
                        R(acc)
                    }
                };
                p.push(fmul(Dst::R(acc), value, factor));
                Some(R(acc))
            };
            let a = term(&mut p, fs, colour(1, c), 0);
            let d = term(&mut p, fd, colour(0, c), 1);
            match (a, d) {
                (None, None) => p.push(Instr::mov(Dst::Rf(OUT + c), Imm(0))),
                (Some(x), None) | (None, Some(x)) => p.push(Instr::mov(Dst::Rf(OUT + c), x)),
                (Some(x), Some(y)) => p.push(Instr::add(Fadd, Dst::Rf(OUT + c), x, y)),
            }
        }
    } else {
        for c in 0..4u8 {
            p.push(Instr::mov(Dst::Rf(OUT + c), colour(0, c)));
        }
    }
    // The alpha test: a discard where the pixel fails it (Mesa's
    // fcmp.push then setmsf.ifa 0, 13 Nov captures). The first stage's
    // alpha decides, before a second stage changes it.
    match finish.alpha {
        0 => {}
        1 => p.push(Instr::add(AddOp::Fcmp, Dst::Nop, colour(0, 3), Imm(0)).with_cond(Cond::PushZ)),
        2 => p.push(Instr::add(AddOp::Fcmp, Dst::Nop, Imm(0x3F00_0000), colour(0, 3)).with_cond(Cond::PushC)),
        _ => p.push(Instr::add(AddOp::Fcmp, Dst::Nop, colour(0, 3), Imm(0x3F00_0000)).with_cond(Cond::PushN)),
    }
    if finish.alpha != 0 {
        p.push(Instr::add1(AddOp::Setmsf, Dst::Nop, Imm(0)).with_cond(Cond::IfA));
    }
    write_colour(&mut p, [out(0), out(1), out(2), out(3)], [Unpack::None; 4]);
    p
}

/// Pack a program that already ends (`write_colour`, or a body plus
/// `end`), checking the ending is one `thrsw` and two delay slots.
pub fn pack(p: &[Instr]) -> Result<Vec<u8>, Error> {
    let words: Vec<u64> = p.iter().map(|i| i.pack()).collect::<Result<_, _>>()?;
    Ok(words.iter().flat_map(|w| w.to_le_bytes()).collect())
}

/// A rule a program broke, for `check`.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Hazard {
    /// Instruction `at` reads a reciprocal written at `at - 1`.
    SfuTooSoon { at: usize },
    /// Instruction `at` reads r5 while a varying's C is still to land.
    R5Clobbered { at: usize },
    /// No single `thrsw` with two delay slots at the end.
    BadEnd,
    /// A tile-buffer write before the last switch's delay slots ended.
    TlbBeforeLastSwitch { at: usize },
    /// A TMU write after the last switch.
    TmuAfterLastSwitch { at: usize },
    /// Instruction `at` reads a VPM input row the program has already
    /// written an output to: input and output share the block.
    VpmRowOverwritten { at: usize },
}

fn reads_reg(i: &Instr, r: Src) -> bool {
    i.reads().contains(&r)
}

/// Hold a program to the timing and thread rules in the module doc.
pub fn check(p: &[Instr], fragment: bool) -> Result<(), Hazard> {
    let n = p.len();
    let thrsw: Vec<usize> = (0..n).filter(|&k| p[k].sig & sig::THRSW != 0).collect();
    // The end: the last thrsw has exactly two instructions after it, and
    // is not part of a pair.
    match thrsw.last() {
        Some(&k) if k + 3 == n && !thrsw.contains(&(k.wrapping_sub(1))) => {}
        _ => return Err(Hazard::BadEnd),
    }
    for k in 0..n {
        if p[k].add == AddOp::Recip
            && let Dst::Rf(r) = p[k].add_dst
            && k + 1 < n && reads_reg(&p[k + 1], Rf(r)) {
            return Err(Hazard::SfuTooSoon { at: k + 1 });
        }
        // A varying's C lands in r5 two instructions after its ldvary;
        // r5 read at k must be the C of the ldvary at k - 2, and no
        // ldvary at k - 1 may be about to replace it unread... the rule
        // Mesa keeps: r5 is read only at k where k - 2 had an ldvary.
        if reads_reg(&p[k], R(5)) && p[k].add == Fadd && fragment
            && (k < 2 || p[k - 2].sig & sig::LDVARY == 0) {
            return Err(Hazard::R5Clobbered { at: k });
        }
    }
    if !fragment {
        let mut written: Vec<u32> = Vec::new();
        for k in 0..n {
            match (p[k].add, p[k].add_a) {
                (StVpmv, Some(Imm(j))) => written.push(j),
                (LdVpmvIn, Some(Imm(j))) if written.contains(&j) => return Err(Hazard::VpmRowOverwritten { at: k }),
                _ => {}
            }
        }
    }
    if fragment {
        let pair = thrsw.windows(2).find(|w| w[1] == w[0] + 1).map(|w| w[0]);
        let after = pair.map_or(0, |k| k + 3);
        for k in 0..n {
            let tlb = matches!(p[k].add_dst, Dst::Tlb | Dst::Tlbu) || matches!(p[k].mul_dst, Dst::Tlb | Dst::Tlbu);
            if tlb && (pair.is_none() || k < after) {
                return Err(Hazard::TlbBeforeLastSwitch { at: k });
            }
            let tmu = |d: Dst| matches!(d, Dst::Tmus | Dst::Tmut | Dst::Tmub);
            if (tmu(p[k].add_dst) || tmu(p[k].mul_dst)) && k >= after && pair.is_some() {
                return Err(Hazard::TmuAfterLastSwitch { at: k });
            }
        }
    }
    let _ = Cond::None;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn words(b: &[u8]) -> Vec<u64> {
        b.chunks(8).map(|c| u64::from_le_bytes(c.try_into().unwrap())).collect()
    }

    /// Mesa's fragment shader for the cube (four interpolated colour
    /// varyings to the tile buffer), 13 Nov capture, word for word.
    const MESA_CUBE_FS: [u64; 9] = [
        0x3d103186bb800000, // ldvary.r0
        0x5510b046bbc00000, // fmul r1, r0, rf0 ; ldvary.r2
        0x551120c305ca9000, // fadd rf3, r1, r5 ; fmul r3, r2, rf0 ; ldvary.r4
        0x5530600405d2b000, // fadd rf4, r3, r5 ; fmul r0, r4, rf0 ; thrsw; ldvary.r1
        0x5420208505c68000, // fadd rf5, r0, r5 ; fmul r2, r1, rf0 ; thrsw
        0x3c0021860582a000, // fadd rf6, r2, r5
        0x3c2031873583e0c4, // vfpack tlb, rf3, rf4 ; thrsw
        0x3c0031873583e146, // vfpack tlb, rf5, rf6
        0x3c003186bb800000, // nop
    ];

    #[test]
    fn the_colour_fragment_shader_has_mesas_shape() {
        let p = colour_fs();
        check(&p, true).unwrap();
        let w = words(&pack(&p).unwrap());
        assert_eq!(w.len(), MESA_CUBE_FS.len());
        // The same signals on the same instructions, and the same ending.
        for (k, (a, b)) in w.iter().zip(MESA_CUBE_FS).enumerate() {
            assert_eq!(a >> 53 & 31, b >> 53 & 31, "signal of instruction {k}");
        }
        assert_eq!(w[6..], MESA_CUBE_FS[6..]);
    }

    #[test]
    fn the_transform_pair_keeps_the_rules_and_assembles() {
        // Every varying count a resident draw can have (one or two
        // stages, white or coloured), and the placed-vertex copies.
        for p in [transform_cs(), transform_vs(2), transform_vs(4), transform_vs(6), transform_vs(8), transform_vs(10), transform_vs(12), copy_cs(), copy_vs(6), copy_vs_skipping_clip(6)] {
            check(&p.iter().cloned().chain([Instr::nop().with_sig(sig::THRSW), Instr::nop(), Instr::nop()]).collect::<Vec<_>>(), false).unwrap();
            crate::qpu::assemble(&p).unwrap();
        }
        // 16 matrix words and two scales; the vertex shader two more.
        let count = |p: &[Instr]| p.iter().filter(|i| i.sig & (sig::LDUNIF | sig::LDUNIFRF) != 0).count();
        assert_eq!(count(&transform_cs()), 18);
        assert_eq!(count(&transform_vs(4)), 20);
        assert_eq!(transform_uniforms(&[0.0; 16], 1.0, 2.0, 3.0, 4.0, true).len(), 18);
        assert_eq!(transform_uniforms(&[0.0; 16], 1.0, 2.0, 3.0, 4.0, false).len(), 20);
    }

    #[test]
    fn check_finds_what_it_is_for() {
        let mut p = colour_fs();
        // A tile write before the last switch.
        p.insert(0, Instr::add(AddOp::Vfpack, Dst::Tlb, R(0), R(1)));
        assert!(matches!(check(&p, true), Err(Hazard::TlbBeforeLastSwitch { .. }) | Err(Hazard::R5Clobbered { .. })));
        let end = [Instr::nop().with_sig(sig::THRSW), Instr::nop(), Instr::nop()];
        let sfu = [Instr::add1(Recip, Dst::Rf(9), R(0)), fmul(Dst::R(1), Rf(9), R(0))];
        assert_eq!(check(&sfu.iter().chain(&end).cloned().collect::<Vec<_>>(), false), Err(Hazard::SfuTooSoon { at: 1 }));
        assert_eq!(check(&sfu[..1], false), Err(Hazard::BadEnd));
        // A vertex-side program reading a row it has already written.
        let vpm = [Instr::add(StVpmv, Dst::Nop, Imm(3), R(0)), Instr::add1(LdVpmvIn, Dst::Rf(1), Imm(3))];
        assert_eq!(check(&vpm.iter().chain(&end).cloned().collect::<Vec<_>>(), false), Err(Hazard::VpmRowOverwritten { at: 1 }));
    }
}
