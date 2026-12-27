//! Read-only recursive descent; prints addresses/aggregate counts, never bytes
//! or disassembly. Not an emulator. No peripheral writes are performed.
#[path = "support/image.rs"]
mod image;
use c674x::{Branch, BranchTarget, Condition, Instruction, Slot, Unit, sign_extend};
use image::{Image, canonical};
use std::{
    collections::{BTreeMap, BTreeSet, VecDeque},
    path::Path,
};
type Registers = [Option<u32>; 64];
#[derive(Clone)]
struct Pending {
    branch: Branch,
    target: Option<u32>,
    delay: u8,
    conditional: bool,
    origin: u32,
}
#[derive(Default)]
struct Report {
    decoded: BTreeMap<u32, u8>,
    unknown: BTreeSet<u32>,
    stopped: BTreeMap<u32, String>,
    functions: BTreeSet<u32>,
    vectors: BTreeSet<u32>,
    edges: BTreeSet<(u32, u32)>,
    calls: BTreeSet<(u32, u32, u32)>,
    refs: BTreeSet<(u32, &'static str, u32, &'static str)>,
    indirect: BTreeSet<u32>,
    external: BTreeSet<(u32, u32)>,
    opaque_stops: BTreeSet<u32>,
    seen: BTreeMap<(u32, u32, Option<(u32, u8)>), Registers>,
}
fn peripheral(a: u32) -> Option<&'static str> {
    Some(match a {
        0x01c00000..=0x01c07fff => "EDMA3 CC",
        0x01c08000..=0x01c087ff => "EDMA3 TC",
        0x01d00000..=0x01d02fff => "McASP0",
        0x01d04000..=0x01d06fff => "McASP1",
        0x01d08000..=0x01d0afff => "McASP2 (reserved on C6745)",
        0x68000000..=0x68007fff => "EMIFA control",
        0xb0000000..=0xb0007fff => "EMIFB control",
        0x60000000..=0x67ffffff => "EMIFA data",
        0xc0000000..=0xc7ffffff => "EMIFB data",
        0x01e10000..=0x01e10fff => "HPI (reserved on C6745)",
        0x01e16000..=0x01e16fff => "uPP (reserved on C6745)",
        _ => return None,
    })
}
fn side(i: Instruction) -> usize {
    if i.field("s") == Some(1) { 32 } else { 0 }
}
fn reg(r: &Registers, n: Option<u32>, bank: usize) -> Option<u32> {
    r.get(n? as usize + bank).copied().flatten()
}
fn src2(i: Instruction, r: &Registers) -> Option<u32> {
    reg(
        r,
        i.field("src2"),
        side(i) ^ if i.field("x") == Some(1) { 32 } else { 0 },
    )
}
fn field_register(i: Instruction, name: &str) -> Option<usize> {
    // F-27: EXTU Sc5 reads src2/dst but defines the predicate register,
    // unlike SET/CLR in the same layout. RS does not change A0/B0.
    if i.len == 2 && i.form.layout == "Sc5" && i.form.mnemonic == "EXTU" {
        return (name == "src2/dst").then_some(side(i));
    }
    if i.len == 2 && i.form.layout.starts_with('D') && i.form.mnemonic.starts_with("LD") {
        let n = i.field(name)? as usize;
        let n = if matches!(i.form.layout, "Doff4DW" | "DindDW" | "DincDW" | "DdecDW") {
            n * 2
        } else {
            n
        };
        return Some(
            if i.field("t") == Some(1) { 32 } else { 0 }
                + n
                + if i.form.layout == "Dpp" {
                    0
                } else if i.header.is_some_and(|h| h.high_registers()) {
                    16
                } else {
                    0
                },
        );
    }
    if i.len == 2 && i.form.layout == "LSDmvfr" && name == "dst" {
        return Some(side(i) + i.field("dst")? as usize + (i.field("dstms")? as usize) * 8);
    }
    let high = if i.header.is_some_and(|h| h.high_registers()) {
        16
    } else {
        0
    };
    Some(side(i) + i.field(name)? as usize + if i.len == 2 { high } else { 0 })
}
fn transfer(i: Instruction, address: u32, r: &Registers) -> Option<u32> {
    match i.form.mnemonic {
        "MVKH" => Some((reg(r, i.field("dst"), side(i))? & 65535) | (i.field("cst16")? << 16)),
        "MVK" if i.len == 4 => {
            if let Some(v) = i.field("cst16") {
                Some(sign_extend(v, 16) as u32)
            } else {
                Some(sign_extend(i.field("cst5").or_else(|| i.field("src2"))?, 5) as u32)
            }
        }
        "MV" if i.len == 4 => src2(i, r),
        "MV" if i.len == 2 => {
            let high = if i.header.is_some_and(|h| h.high_registers()) {
                16
            } else {
                0
            };
            let n = i.field("src2")? as usize
                + if i.form.layout == "LSDmvto" {
                    i.field("srcms")? as usize * 8
                } else {
                    high
                };
            r[(side(i) ^ if i.field("x") == Some(1) { 32 } else { 0 }) + n]
        }
        "ADDK" if i.len == 4 => Some(reg(r, i.field("dst"), side(i))?.wrapping_add(sign_extend(
            i.field("cst16")?,
            16,
        )
            as u32)),
        "AND" | "OR" | "ADD" if i.len == 4 => {
            let op = i.field("op")?;
            let immediate = match i.form.unit {
                Unit::D => matches!(op, 7 | 9 | 11 | 1 | 3 | 18 | 19),
                Unit::L => matches!(op, 2 | 6 | 122 | 126),
                Unit::S => matches!(op, 6 | 22 | 30 | 26),
                _ => false,
            };
            let a = if immediate {
                Some(sign_extend(i.field("src1")?, 5) as u32)
            } else {
                reg(r, i.field("src1"), side(i))
            }?;
            let b = src2(i, r)?;
            Some(match i.form.mnemonic {
                "AND" => a & b,
                "OR" => a | b,
                "ADD" => a.wrapping_add(b),
                _ => b.wrapping_sub(a),
            })
        }
        "ADDKPC" => {
            Some((address & !31).wrapping_add((sign_extend(i.field("src1")?, 7) << 2) as u32))
        }
        "MVK" if i.len == 2 => match i.form.layout {
            "Lx5" => Some(sign_extend(((i.opcode >> 13) & 7) | ((i.opcode >> 8) & 24), 5) as u32),
            "Smvk8" => Some(
                (i.opcode >> 13 & 7)
                    | (i.opcode >> 8 & 24)
                    | (i.opcode >> 3 & 128)
                    | (i.opcode & 96),
            ),
            "LSDx1" => Some(if i.opcode >> 13 & 7 == 1 { 1 } else { 0 }),
            "LSDx1c" => i.field("ucst1"),
            _ => None,
        },
        _ => None,
    }
}
fn observe(
    im: &Image,
    i: Instruction,
    s: &Slot,
    r: &Registers,
    rep: &mut Report,
) -> Vec<(usize, Option<u32>)> {
    let mut writes = Vec::new();
    // The compact memory field is a source on stores, not a definition.
    if let Some(d) = (!i.form.mnemonic.starts_with("ST"))
        .then(|| {
            field_register(i, "dst")
                .or_else(|| field_register(i, "src/dst"))
                .or_else(|| field_register(i, "src2/dst"))
                .or_else(|| field_register(i, "src1/dst"))
        })
        .flatten()
    {
        let mut v = transfer(i, s.address, r);
        if i.form.mnemonic == "LDW" && i.len == 4 {
            let base = if let Some(b) = i.field("baseR") {
                reg(r, Some(b), if i.field("y") == Some(1) { 32 } else { 0 })
            } else {
                reg(r, Some(if i.field("y") == Some(1) { 15 } else { 14 }), 32)
            };
            let off = if i.field("baseR").is_some() && i.field("mode").is_some_and(|m| m & 4 != 0) {
                reg(
                    r,
                    i.field("offsetR/ucst5"),
                    if i.field("y") == Some(1) { 32 } else { 0 },
                )
            } else {
                i.field("offsetR/ucst5").or_else(|| i.field("ucst15"))
            };
            if let (Some(base), Some(off)) = (base, off) {
                let mode = i.field("mode").unwrap_or(1);
                let a = if mode & 2 != 0 {
                    base
                } else if mode & 1 != 0 {
                    base.wrapping_add(off * 4)
                } else {
                    base.wrapping_sub(off * 4)
                };
                v = im.initial_word(a);
            }
        }
        // A conditional definition is known only when both alternatives agree.
        if i.condition() != Condition::Always && r[d] != v {
            v = None;
        }
        if let Some(a) = v.and_then(|a| {
            peripheral(a)
                .filter(|_| {
                    !(0x40000000..0x68000000).contains(&a) && !(0xc0000000..0xe0000000).contains(&a)
                })
                .map(|p| (a, p))
        }) {
            rep.refs.insert((s.address, a.1, a.0, "address"));
        }
        writes.push((d, v));
        // Unmodelled operations can write a pair. Conservatively discard both.
        if v.is_none()
            && d % 32 < 31
            && (i.form.mnemonic.ends_with("DP")
                || matches!(
                    i.form.mnemonic,
                    "LDDW" | "LDNDW" | "ADDSUB" | "ADDSUB2" | "DMV" | "MPY2"
                ))
        {
            writes.push((d + 1, None));
        }
    }
    if i.len == 4 && (i.form.mnemonic.starts_with("LD") || i.form.mnemonic.starts_with("ST")) {
        let bank = if i.field("y") == Some(1) { 32 } else { 0 };
        let base = reg(r, i.field("baseR"), bank);
        if let Some(a) = base {
            if let Some(p) = peripheral(a) {
                rep.refs.insert((
                    s.address,
                    p,
                    a,
                    if i.form.mnemonic.starts_with("LD") {
                        "read base"
                    } else {
                        "write base"
                    },
                ));
            }
        }
        // Address update is not simulated: never retain a stale base value.
        if i.field("mode").is_some_and(|m| m & 8 != 0) {
            if let Some(b) = i.field("baseR") {
                writes.push((b as usize + bank, None));
            }
        }
    }
    writes
}
fn walk(im: &Image, roots: Vec<u32>, opaque: &[(u32, u32)]) -> Report {
    let mut rep = Report::default();
    let mut q = VecDeque::new();
    for root in roots {
        let root = canonical(root);
        rep.functions.insert(root);
        q.push_back((root, [None; 64], None::<Pending>, root));
    }
    while let Some((mut pc, mut regs, mut pending, owner)) = q.pop_front() {
        loop {
            if opaque
                .iter()
                .any(|(a, b)| (pc & !31) < *b && *a < (pc & !31).saturating_add(32))
            {
                rep.opaque_stops.insert(pc);
                break;
            }
            let key = (owner, pc, pending.as_ref().map(|p| (p.origin, p.delay)));
            if let Some(old) = rep.seen.get_mut(&key) {
                let mut changed = false;
                for n in 0..64 {
                    if old[n].is_some() && old[n] != regs[n] {
                        old[n] = None;
                        changed = true;
                    }
                }
                if !changed {
                    break;
                }
                regs = *old;
            } else {
                rep.seen.insert(key, regs);
            }
            let slots = match im.packet(pc) {
                Ok(v) => v,
                Err(e) => {
                    rep.stopped.insert(pc, format!("{e:?}"));
                    break;
                }
            };
            let before = regs;
            let mut writes = Vec::new();
            let mut branch = None;
            let mut cycles = 1;
            let mut unknown = false;
            for s in &slots {
                let i = match s.instruction {
                    Ok(i) => i,
                    Err(_) => {
                        rep.unknown.insert(s.address);
                        unknown = true;
                        continue;
                    }
                };
                rep.decoded.insert(s.address, s.len);
                cycles = cycles.max(i.cycles());
                writes.extend(observe(im, i, s, &before, &mut rep));
                if i.form.mnemonic == "MVC"
                    && i.field("crlo") == Some(5)
                    && i.field("crhi") == Some(0)
                    && i.form.value & 0x40 == 0
                {
                    if let Some(base) = reg(
                        &before,
                        i.field("src2"),
                        if i.field("x") == Some(1) { 0 } else { 32 },
                    ) {
                        let base = canonical(base & !1023);
                        if rep.vectors.insert(base) {
                            for n in 0..16 {
                                let v = base + n * 32;
                                if im.byte(v).is_some() {
                                    rep.functions.insert(v);
                                    q.push_back((v, [None; 64], None, v));
                                }
                            }
                        }
                    }
                }
                if let Some(b) = i.branch(s.address) {
                    let target = match b.target {
                        BranchTarget::Address(a) => Some(canonical(a)),
                        BranchTarget::Register(n) if n != 35 => before[n as usize].map(canonical),
                        _ => None,
                    };
                    if matches!(b.target,BranchTarget::Register(n) if n!=35) && target.is_none() {
                        rep.indirect.insert(s.address);
                    }
                    if branch.is_some() {
                        unknown = true;
                        rep.stopped.insert(pc, "multiple branches".into());
                    }
                    let known = match b.condition {
                        Condition::Always => Some(true),
                        Condition::Register { register, zero } => {
                            before[register as usize].map(|v| (v == 0) == zero)
                        }
                    };
                    if known == Some(false) {
                        continue;
                    }
                    branch = Some(Pending {
                        branch: b,
                        target,
                        delay: b.delay_cycles,
                        conditional: known.is_none() || matches!(i.form.mnemonic, "BDEC" | "BPOS"),
                        origin: s.address,
                    });
                }
            }
            if unknown {
                break;
            }
            for (d, v) in writes {
                regs[d] = v;
            }
            let next = slots.last().unwrap().next_address;
            if let Some(mut p) = pending.take() {
                p.delay = p.delay.saturating_sub(cycles);
                if p.delay > 0 {
                    pending = Some(p);
                    pc = next;
                    continue;
                }
                let is_call = p.branch.call || regs[35].map(canonical) == Some(next);
                if let Some(target) = p.target.filter(|a| im.byte(*a).is_some()) {
                    rep.edges.insert((p.origin, target));
                    if is_call {
                        rep.functions.insert(target);
                        rep.calls.insert((owner, p.origin, target));
                    }
                    q.push_back((target, regs, None, if is_call { target } else { owner }));
                } else if let Some(a) = p.target {
                    rep.external.insert((p.origin, a));
                }
                if is_call {
                    let dp = regs[46];
                    regs = [None; 64];
                    regs[46] = dp;
                    pc = next;
                    continue;
                }
                break;
            }
            if let Some(p) = branch {
                if p.conditional {
                    q.push_back((next, regs, None, owner));
                }
                if p.delay == 0 {
                    if let Some(target) = p.target.filter(|a| im.byte(*a).is_some()) {
                        rep.edges.insert((p.origin, target));
                        if p.branch.call {
                            rep.functions.insert(target);
                            rep.calls.insert((owner, p.origin, target));
                        }
                        q.push_back((
                            target,
                            regs,
                            None,
                            if p.branch.call { target } else { owner },
                        ));
                    } else if let Some(a) = p.target {
                        rep.external.insert((p.origin, a));
                    }
                    if p.branch.call {
                        let dp = regs[46];
                        regs = [None; 64];
                        regs[46] = dp;
                        pc = next;
                        continue;
                    }
                    break;
                }
                pending = Some(p);
            }
            pc = next;
        }
    }
    rep
}
fn hex(s: &str) -> Result<u32, String> {
    u32::from_str_radix(s.trim_start_matches("0x"), 16).map_err(|e| e.to_string())
}
fn range(s: &str) -> Result<(u32, u32), String> {
    let (a, b) = s.split_once(':').ok_or("range must be START:END")?;
    let (a, b) = (canonical(hex(a)?), canonical(hex(b)?));
    if a >= b {
        return Err("empty/reversed range".into());
    }
    Ok((a, b))
}
/// Explicit, bounded initial-memory pointer roots. This neither discovers a
/// table nor proves that every entry is executable. It never prints its words.
fn pointer_roots(
    im: &Image,
    bounds: (u32, u32),
    opaque: &[(u32, u32)],
) -> Result<Vec<u32>, String> {
    let (a, b) = bounds;
    if a >= b || a & 3 != 0 || b & 3 != 0 || b - a > 4096 * 4 {
        return Err("pointer roots require an aligned range of at most 4096 words".into());
    }
    if opaque.iter().any(|(x, y)| a < *y && *x < b) {
        return Err("pointer root table intersects an opaque range".into());
    }
    let mut roots = BTreeSet::new();
    for p in (a..b).step_by(4) {
        let target = canonical(
            im.initial_word(p)
                .ok_or("pointer root table is not loaded")?,
        );
        if target & 1 == 0 && im.byte(target).is_some() {
            roots.insert(target);
        }
    }
    Ok(roots.into_iter().collect())
}
fn main() -> Result<(), String> {
    let mut args = std::env::args().skip(1);
    let path = args.next().ok_or(
        "usage: analyze7300 RELEASE.dat|PROGRAM.ais [extra-root-hex ...] [--pointer-roots=START:END] [--opaque=START:END]",
    )?;
    let mut im = Image::read(Path::new(&path))?;
    let initializers = im.coff_initializers()?;
    let mut roots = vec![im.entry];
    // AIS has no section names. A vector candidate must be 1-KiB aligned,
    // fit the architectural vector table, and contain a branch in each slot.
    for s in &im.sections {
        if s.address & 1023 == 0 && (64..=1024).contains(&s.data.len()) && s.data.len() % 32 == 0 {
            let candidates: Vec<_> = (0..s.data.len())
                .step_by(32)
                .map(|n| s.address + n as u32)
                .collect();
            if candidates.iter().all(|a| {
                im.fetch(*a).is_ok_and(|f| {
                    f.slots()
                        .any(|s| s.instruction.is_ok_and(|i| i.branch(s.address).is_some()))
                })
            }) {
                roots.extend(candidates);
            }
        }
    }
    let mut opaque = Vec::new();
    let mut tables = Vec::new();
    for a in args {
        if let Some(s) = a.strip_prefix("--opaque=") {
            opaque.push(range(s)?);
            continue;
        }
        if let Some(s) = a.strip_prefix("--pointer-roots=") {
            tables.push(range(s)?);
            continue;
        }
        roots.push(hex(&a)?);
    }
    for table in tables {
        roots.extend(pointer_roots(&im, table, &opaque)?);
    }
    let rep = walk(&im, roots, &opaque);
    println!(
        "entry {:#010x}; sections {}; inferred COFF init records {initializers}",
        im.entry,
        im.sections.len()
    );
    for s in &im.sections {
        println!(
            "load {:#010x}..{:#010x}",
            s.address,
            s.address + s.data.len() as u32
        );
    }
    let loaded: usize = im.sections.iter().map(|s| s.data.len()).sum();
    let bytes = rep
        .decoded
        .iter()
        .flat_map(|(a, n)| *a..a + *n as u32)
        .collect::<BTreeSet<_>>()
        .len();
    let short = rep.decoded.values().filter(|&&n| n == 2).count();
    println!(
        "loaded {loaded}; decoded {bytes} ({:.4}%); instructions {}; compact {short}; unknown {}; framing stops {}; unresolved register branches {}",
        bytes as f64 / loaded as f64 * 100.,
        rep.decoded.len(),
        rep.unknown.len(),
        rep.stopped.len(),
        rep.indirect.len()
    );
    println!(
        "vector bases: {:?}",
        rep.vectors
            .iter()
            .map(|a| format!("{a:#010x}"))
            .collect::<Vec<_>>()
    );
    println!(
        "function candidates (entry/vector/call targets), {}:",
        rep.functions.len()
    );
    for a in rep.functions {
        println!("function {a:#010x}");
    }
    for (a, b) in rep.edges {
        println!("edge {a:#010x} {b:#010x}");
    }
    for (owner, site, target) in rep.calls {
        println!("call {owner:#010x} at {site:#010x} -> {target:#010x}");
    }
    for a in rep.unknown {
        println!("unknown {a:#010x}");
    }
    for (a, e) in rep.stopped {
        println!("stop {a:#010x} {e}");
    }
    for a in rep.indirect {
        println!("indirect {a:#010x}");
    }
    for a in rep.opaque_stops {
        println!("opaque stop {a:#010x}");
    }
    for (a, b) in rep.external {
        println!("external {a:#010x} {b:#010x}");
    }
    for (pc, p, a, kind) in rep.refs {
        println!("xref {pc:#010x} {p} {a:#010x} {kind}");
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    fn synthetic(words: &[u32]) -> Image {
        Image {
            rom_functions: Vec::new(),
            flash: None,
            configuration: None,
            entry: 0x1000,
            sections: vec![image::Section {
                address: 0x1000,
                data: words.iter().flat_map(|v| v.to_le_bytes()).collect(),
            }],
            initial: Default::default(),
        }
    }
    #[test]
    fn descent_respects_multicycle_branch_delay_and_return() {
        let mut words = [0; 24];
        words[0] = (16 << 7) | 0x10; // B 0x1040
        words[1] = 4 << 13; // NOP 5 fills all five delay cycles
        words[16] = (3 << 18) | (5 << 13) | 0x800362; // BNOP B3,5, no known return target
        let rep = walk(&synthetic(&words), vec![0x1000], &[]);
        assert!(rep.decoded.contains_key(&0x1040));
        assert!(!rep.decoded.contains_key(&0x1008));
        assert_eq!(rep.unknown.len(), 0);
    }
    #[test]
    fn unknown_predicate_explores_both_successors() {
        let mut words = [0; 24];
        words[0] = (1 << 29) | (16 << 7) | 0x10; // [B0] B 0x1040
        words[1] = 4 << 13;
        words[2] = (3 << 18) | (5 << 13) | 0x800362;
        words[16] = words[2];
        let rep = walk(&synthetic(&words), vec![0x1000], &[]);
        assert!(rep.decoded.contains_key(&0x1008));
        assert!(rep.decoded.contains_key(&0x1040));
    }
    #[test]
    fn calls_have_separate_owners_and_branches_are_not_calls() {
        let mut words = [0; 32];
        words[0] = (16 << 7) | 0x10000012; // CALLP .S2 0x1040
        words[1] = (3 << 18) | (5 << 13) | 0x800362; // return
        words[16] = (8 << 7) | 0x10000012; // CALLP .S2 0x1060
        words[17] = words[1];
        words[24] = (2 << 16) | (5 << 13) | 0x120; // BNOP 0x1068,5
        words[26] = words[1];
        let rep = walk(&synthetic(&words), vec![0x1000, 0x1040], &[]);
        assert_eq!(
            rep.calls,
            BTreeSet::from([(0x1000, 0x1000, 0x1040), (0x1040, 0x1040, 0x1060),])
        );
        assert!(rep.edges.contains(&(0x1060, 0x1068)));
        assert!(!rep.functions.contains(&0x1068));
    }
    #[test]
    fn explicit_pointer_roots_are_bounded_and_respect_opaque_tables() {
        let mut words = [0; 32];
        words[..4].copy_from_slice(&[0x1040, 0x1040, 0x1061, 0x2000]);
        let im = synthetic(&words);
        assert_eq!(
            pointer_roots(&im, (0x1000, 0x1010), &[]).unwrap(),
            vec![0x1040]
        );
        assert!(pointer_roots(&im, (0x1001, 0x1010), &[]).is_err());
        assert!(pointer_roots(&im, (0x1000, 0x1000), &[]).is_err());
        assert!(pointer_roots(&im, (0x1000, 0x6000), &[]).is_err());
        assert!(pointer_roots(&im, (0x2000, 0x2004), &[]).is_err());
        assert!(pointer_roots(&im, (0x1000, 0x1010), &[(0x1008, 0x100c)]).is_err());
        let roots = pointer_roots(&im, (0x1000, 0x1010), &[]).unwrap();
        let rep = walk(&im, roots, &[(0x1040, 0x1044)]);
        assert!(rep.opaque_stops.contains(&0x1040));
        assert!(!rep.decoded.contains_key(&0x1040));
    }
    #[test]
    fn compact_store_does_not_define_its_source() {
        let header = c674x::Header::from_word(0xe0000000).unwrap();
        let i = c674x::decode16(0x0044, header).unwrap(); // STW A4,*A4[0]
        assert_eq!(i.form.mnemonic, "STW");
        let slot = Slot {
            address: 0x1000,
            next_address: 0x1002,
            raw: 0x0044,
            len: 2,
            parallel: false,
            header: Some(header),
            instruction: Ok(i),
        };
        let mut regs = [None; 64];
        regs[4] = Some(0x1040);
        assert!(observe(&synthetic(&[0; 8]), i, &slot, &regs, &mut Report::default()).is_empty());
    }
    #[test]
    fn compact_bit_test_invalidates_predicate_instead_of_source() {
        let header = c674x::Header::from_word(0xe0000000).unwrap();
        let i = c674x::decode16((3 << 7) | 2, header).unwrap(); // EXTU A3,0,31,A0 (F-27)
        assert_eq!(i.form.mnemonic, "EXTU");
        let slot = Slot {
            address: 0x1000,
            next_address: 0x1002,
            raw: i.opcode,
            len: 2,
            parallel: false,
            header: Some(header),
            instruction: Ok(i),
        };
        let mut regs = [None; 64];
        regs[0] = Some(1);
        regs[3] = Some(0x1040);
        assert_eq!(
            observe(&synthetic(&[0; 8]), i, &slot, &regs, &mut Report::default()),
            vec![(0, None)]
        );
    }
    #[test]
    fn compact_immediate_separates_bits_seven_and_three() {
        // F-24 (p.752): opcode bit 10 is ucst[7]; bit 11 is ucst[3].
        let header = c674x::Header::from_word(0xe0000000).unwrap();
        for (bits, expected) in [(1 << 10, 128), (1 << 11, 8), ((1 << 10) | (1 << 11), 136)] {
            let i = c674x::decode16(bits | (4 << 7) | 0x12, header).unwrap();
            assert_eq!(i.form.layout, "Smvk8");
            assert_eq!(transfer(i, 0x1000, &[None; 64]), Some(expected));
        }
    }
}
