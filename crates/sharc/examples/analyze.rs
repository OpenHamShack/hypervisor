//! Read-only, host-only loader and recursive-descent analysis. Deliberately
//! emits addresses/access directions and aggregate counts, never instruction
//! words, operands, strings or a disassembly. No firmware output files exist.
use sharc::{Address, ByteOrder, DecodeError, Flow, Instruction, Mode, Space, boot};
use std::{
    collections::{BTreeMap, BTreeSet, VecDeque},
    env, fs,
    ops::Range,
};

struct Section {
    base: u32,
    mode: Mode,
    data: Vec<u8>,
}

impl Section {
    fn unit_bytes(&self) -> usize {
        if self.mode == Mode::Isa { 6 } else { 2 }
    }
    fn end(&self) -> u32 {
        self.base + (self.data.len() / self.unit_bytes()) as u32
    }
}

struct Image {
    sections: Vec<Section>,
    opaque: Vec<Range<u32>>,
    // Only explicit initialized 32-bit DM loader records. Never scan these
    // for plausible code pointers: tables must be selected by the caller.
    dm32: BTreeMap<u32, u32>,
}

impl Image {
    fn table_roots(&self, start: u32, count: u32) -> Result<Vec<u32>, String> {
        if count == 0 || count > 0x100000 {
            return Err("invalid pointer-table size".into());
        }
        let end = start.checked_add(count).ok_or("pointer-table overflow")?;
        (start..end)
            .map(|address| {
                let target = *self.dm32.get(&address).ok_or_else(|| {
                    format!("table word 0x{address:06x} is not initialized 32-bit DM")
                })?;
                if self.at(target).is_none() {
                    return Err(format!(
                        "table word 0x{address:06x} targets unloaded/opaque program memory"
                    ));
                }
                Ok(target)
            })
            .collect()
    }

    fn at(&self, pc: u32) -> Option<(&Section, usize)> {
        if self.opaque.iter().any(|r| r.contains(&pc)) {
            return None;
        }
        self.sections.iter().find_map(|s| {
            if (s.base..s.end()).contains(&pc) {
                Some((s, (pc - s.base) as usize * s.unit_bytes()))
            } else {
                None
            }
        })
    }

    fn decode(&self, pc: u32) -> Result<Instruction, DecodeError> {
        let (s, offset) = self.at(pc).ok_or(DecodeError::Truncated { needed: 2 })?;
        // VISA instructions can straddle contiguous loader sections. Never
        // cross an unloaded hole, an opaque boundary or a change of mode.
        let mut bytes = [0u8; 6];
        let mut n = 0;
        for unit in 0..3 {
            let address = pc.checked_add(unit).ok_or(DecodeError::OutsideWord)?;
            let Some((part, off)) = self.at(address) else {
                break;
            };
            if part.mode != s.mode {
                break;
            }
            let count = s.unit_bytes();
            if n + count > 6 {
                break;
            }
            bytes[n..n + count].copy_from_slice(&part.data[off..off + count]);
            n += count;
        }
        let _ = offset;
        sharc::decode(&bytes[..n], s.mode, ByteOrder::Little)
    }
}

#[derive(Default)]
struct Report {
    instructions: BTreeMap<u32, Instruction>,
    occupied: BTreeMap<u32, u32>,
    functions: BTreeSet<u32>,
    calls: BTreeMap<u32, BTreeSet<u32>>,
    io: BTreeMap<u32, BTreeSet<(u32, bool)>>,
    unknown: BTreeSet<u32>,
    holes: BTreeSet<u32>,
    overlaps: BTreeSet<u32>,
    indirect: BTreeSet<u32>,
    bad_delay: BTreeSet<u32>,
    frame_calls: BTreeSet<u32>,
    loops: BTreeSet<(u32, u32)>,
}

impl Report {
    fn record(&mut self, image: &Image, pc: u32) -> Option<Instruction> {
        if let Some(instruction) = self.instructions.get(&pc) {
            return Some(*instruction);
        }
        if image.at(pc).is_none() {
            self.holes.insert(pc);
            return None;
        }
        let instruction = match image.decode(pc) {
            Ok(i) => i,
            Err(_) => {
                self.unknown.insert(pc);
                return None;
            }
        };
        for offset in 0..instruction.pc_units() {
            let address = pc.checked_add(offset)?;
            if self
                .occupied
                .get(&address)
                .is_some_and(|&start| start != pc)
            {
                self.overlaps.insert(pc);
                return None;
            }
        }
        for offset in 0..instruction.pc_units() {
            self.occupied.insert(pc + offset, pc);
        }
        for access in instruction.memory_accesses().into_iter().flatten() {
            if access.space == Space::Dm {
                if let Address::Direct(address) = access.address {
                    // ADSP-214xx IOP logical address range (not a product table).
                    if address < 0x40000 {
                        self.io
                            .entry(address)
                            .or_default()
                            .insert((pc, access.write));
                    }
                }
            }
        }
        self.instructions.insert(pc, instruction);
        Some(instruction)
    }
}

fn walk(image: &Image, roots: &[u32]) -> Report {
    descend(image, roots, None)
}

// With boundaries, walk one function's CFG, retaining call continuations but
// not descending into callees. Entry boundaries also separate direct tails.
fn descend(image: &Image, roots: &[u32], boundaries: Option<&BTreeSet<u32>>) -> Report {
    let mut report = Report::default();
    let mut queue: VecDeque<u32> = roots.iter().copied().collect();
    let mut visited = BTreeSet::new();
    while let Some(mut pc) = queue.pop_front() {
        // Iterative depth-first straight-line descent, with a worklist for
        // branches. No recursive host stack growth on malformed inputs.
        loop {
            if !visited.insert(pc) {
                break;
            }
            let Some(instruction) = report.record(image, pc) else {
                break;
            };
            let Some(mut next) = pc.checked_add(instruction.pc_units()) else {
                break;
            };
            let flow = instruction.flow();
            let delay_slots = match flow {
                Flow::Branch { delay_slots, .. } | Flow::Return { delay_slots, .. } => delay_slots,
                _ => 0,
            };
            let mut valid_delay = true;
            let mut saves_pc = false;
            let mut saved_literal = None;
            let mut saves_frame = false;
            for _ in 0..delay_slots {
                let Some(slot) = report.record(image, next) else {
                    valid_delay = false;
                    break;
                };
                if matches!(
                    slot.flow(),
                    Flow::Branch { .. } | Flow::Return { .. } | Flow::Loop { .. }
                ) {
                    report.bad_delay.insert(next);
                    valid_delay = false;
                    break;
                }
                // Compiler frame calls use a JUMP/CJUMP and save PC in a
                // delay slot. Treat this as an inferred call edge, retaining
                // the architectural jump classification in the decoder.
                saves_pc |= slot.memory_accesses().into_iter().flatten().any(|a| {
                    a.space == Space::Dm
                        && a.write
                        && a.register == Some(0x63)
                        && matches!(
                            a.address,
                            Address::Register {
                                index: 7,
                                post_modify: true,
                                ..
                            }
                        )
                });
                saves_frame |= slot.memory_accesses().into_iter().flatten().any(|a| {
                    a.space == Space::Dm
                        && a.write
                        && a.register == Some(2)
                        && matches!(
                            a.address,
                            Address::Register {
                                index: 7,
                                modifier: 7,
                                post_modify: true
                            }
                        )
                });
                if slot.format.number == 16
                    && slot.format.bits == 48
                    && slot.memory_accesses().into_iter().flatten().any(|a| {
                        a.space == Space::Dm
                            && a.write
                            && matches!(
                                a.address,
                                Address::Register {
                                    index: 7,
                                    modifier: 7,
                                    post_modify: true
                                }
                            )
                    })
                {
                    saved_literal = Some(slot.field(0, 32));
                }
                let Some(after) = next.checked_add(slot.pc_units()) else {
                    valid_delay = false;
                    break;
                };
                next = after;
            }
            if !valid_delay {
                break;
            }
            // Compiler indirect frame calls can save the return address as
            // an immediate instead of PC. The return convention adds one.
            // An arbitrary stack literal is insufficient evidence of a call.
            saves_pc |= saves_frame
                && saved_literal.is_some_and(|value| next.checked_sub(1) == Some(value));
            match flow {
                Flow::Branch {
                    target,
                    call,
                    condition,
                    ..
                } => {
                    let frame_call = !call
                        && condition.is_unconditional()
                        && (saves_pc || instruction.format.number == 25);
                    if frame_call {
                        report.frame_calls.insert(pc);
                    }
                    if let Some(address) = target.resolve(pc) {
                        if boundaries.is_none() || (!call && !frame_call) {
                            if boundaries.is_some_and(|b| b.contains(&address))
                                && !roots.contains(&address)
                            {
                                report.calls.entry(address).or_default().insert(pc);
                            } else {
                                queue.push_front(address);
                            }
                        }
                        if call || frame_call {
                            report.functions.insert(address);
                            report.calls.entry(address).or_default().insert(pc);
                        }
                    } else {
                        report.indirect.insert(pc);
                    }
                    if !call && !frame_call && condition.is_unconditional() {
                        break;
                    }
                }
                Flow::Return { condition, .. } if condition.is_unconditional() => break,
                Flow::Loop { end } => {
                    if let Some(address) = end.resolve(pc) {
                        report.loops.insert((pc, address));
                    }
                }
                _ => (),
            }
            pc = next;
        }
    }
    report
}

fn print_graph(image: &Image, report: &Report, roots: &[u32]) {
    let entries: BTreeSet<_> = roots
        .iter()
        .copied()
        .chain(report.functions.iter().copied())
        .collect();
    for &entry in &entries {
        let local = descend(image, &[entry], Some(&entries));
        for (&target, sites) in &local.calls {
            for &site in sites {
                let kind = if local.frame_calls.contains(&site) {
                    "frame-call"
                } else if matches!(
                    local.instructions[&site].flow(),
                    Flow::Branch { call: true, .. }
                ) {
                    "call"
                } else {
                    "tail"
                };
                println!("edge 0x{entry:06x} -> 0x{target:06x} {kind}@0x{site:06x}");
            }
        }
        for &site in &local.indirect {
            let kind = if local.frame_calls.contains(&site) {
                "frame-call"
            } else if matches!(
                local.instructions[&site].flow(),
                Flow::Branch { call: true, .. }
            ) {
                "call"
            } else {
                "jump-or-return"
            };
            println!("edge 0x{entry:06x} -> unresolved {kind}@0x{site:06x}");
        }
    }
}

fn number(s: &str) -> Result<u32, String> {
    if let Some(s) = s.strip_prefix("0x") {
        u32::from_str_radix(s, 16)
    } else {
        s.parse()
    }
    .map_err(|_| format!("invalid address: {s}"))
}

fn load(bytes: &[u8], vector_base: u32) -> Result<(Image, usize), String> {
    if bytes.len() < boot::KERNEL_BYTES {
        return Err("truncated boot kernel".into());
    }
    let mut sections = Vec::new();
    let mut dm32 = BTreeMap::new();
    let mut blocks = boot::Blocks::new(&bytes[boot::KERNEL_BYTES..]);
    let mut count = 0;
    let mut final_found = false;
    for block in blocks.by_ref() {
        let block = block.map_err(|e| format!("loader: {e:?}"))?;
        count += 1;
        if block.kind == boot::Kind::Init32 {
            let base = block.address.unwrap();
            base.checked_add(block.count)
                .ok_or("DM section address overflow")?;
            for (index, word) in block.data.chunks_exact(4).enumerate() {
                // Loader order matters for overlapping initialization writes.
                dm32.insert(
                    base + index as u32,
                    u32::from_le_bytes(word.try_into().unwrap()),
                );
            }
        } else if block.kind == boot::Kind::ZeroData {
            let start = block.address.unwrap();
            let end = start
                .checked_add(block.count)
                .ok_or("DM zero section overflow")?;
            dm32.retain(|address, _| !(start..end).contains(address));
        }
        let (base, mode, mut data) = match block.kind {
            boot::Kind::ZeroData if (0x100000..0x200000).contains(&block.address.unwrap()) => {
                if block.count > 0x100000 {
                    return Err("oversized zero section".into());
                }
                (
                    block.address.unwrap(),
                    Mode::Visa,
                    vec![0; block.count as usize * 2],
                )
            }
            boot::Kind::Zero48 => {
                if block.count > 0x100000 {
                    return Err("oversized zero section".into());
                }
                (
                    block.address.unwrap(),
                    Mode::Isa,
                    vec![0; block.count as usize * 6],
                )
            }
            boot::Kind::Init16 => (block.address.unwrap(), Mode::Visa, block.data.to_vec()),
            boot::Kind::Init48 => (block.address.unwrap(), Mode::Isa, block.data.to_vec()),
            boot::Kind::Final => {
                final_found = true;
                (vector_base, Mode::Isa, block.data.to_vec())
            }
            _ => continue,
        };
        if block.kind == boot::Kind::Final {
            // Restore SPI vector replaced by loader's temporary RTI (manual
            // 6-32). The reset slot's self-modifying startup is retained.
            let saved = block.saved_instruction.unwrap().to_le_bytes();
            data[0x30 * 6..0x31 * 6].copy_from_slice(&saved[..6]);
        }
        let unit = if mode == Mode::Isa { 6 } else { 2 };
        base.checked_add((data.len() / unit) as u32)
            .ok_or("section address overflow")?;
        sections.push(Section { base, mode, data });
    }
    if !final_found {
        return Err("no FINAL_INIT vector block".into());
    }
    sections.sort_by_key(|s| s.base);
    for pair in sections.windows(2) {
        if pair[0].end() > pair[1].base {
            return Err("overlapping logical program sections".into());
        }
    }
    Ok((
        Image {
            sections,
            opaque: Vec::new(),
            dm32,
        },
        count,
    ))
}

fn main() {
    if let Err(error) = run() {
        eprintln!("sharc analyze: {error}");
        std::process::exit(1);
    }
}

fn run() -> Result<(), String> {
    let mut args = env::args().skip(1);
    let mut input = None;
    let mut offset = 0;
    let mut length = None;
    let mut vector_base = None;
    let mut bit_reverse = false;
    let mut functions = false;
    let mut peripherals = false;
    let mut graph = false;
    let mut references = false;
    let mut tables = Vec::new();
    let mut opaque = Vec::new();
    let mut extra_roots = Vec::new();
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--input" => input = Some(args.next().ok_or("missing input")?),
            "--offset" => offset = number(&args.next().ok_or("missing offset")?)? as usize,
            "--length" => length = Some(number(&args.next().ok_or("missing length")?)? as usize),
            "--vector-base" => vector_base = Some(number(&args.next().ok_or("missing vector base")?)?),
            "--bit-reverse" => bit_reverse = true,
            "--functions" => functions = true,
            "--peripherals" => peripherals = true,
            "--graph" => graph = true,
            "--references" => references = true,
            "--table-roots" => {
                let span = args.next().ok_or("missing pointer-table range")?;
                let (start, count) = span.split_once(':').ok_or("expected DM_START:COUNT")?;
                tables.push((number(start)?, number(count)?));
            }
            "--root" => extra_roots.push(number(&args.next().ok_or("missing root")?)?),
            "--opaque" => {
                let span = args.next().ok_or("missing opaque range")?;
                let (start, end) = span.split_once(':').ok_or("expected START:END")?;
                let (start, end) = (number(start)?, number(end)?);
                if start >= end { return Err("empty/reversed opaque range".into()); }
                opaque.push(start..end);
            }
            _ => return Err("usage: analyze --input FILE --vector-base ADDRESS [--offset N] [--length N] [--bit-reverse] [--root ADDRESS] [--table-roots DM_START:COUNT] [--opaque START:END] [--functions] [--peripherals] [--graph] [--references]".into()),
        }
    }
    let input = fs::read(input.ok_or("--input is required")?).map_err(|e| e.to_string())?;
    let end = match length {
        Some(len) => offset.checked_add(len).ok_or("input range overflow")?,
        None => input.len(),
    };
    let mut bytes = input
        .get(offset..end)
        .ok_or("input range outside file")?
        .to_vec();
    if bit_reverse {
        bytes.iter_mut().for_each(|b| *b = b.reverse_bits());
    }
    let base = vector_base.ok_or("--vector-base is required (part-specific memory map)")?;
    base.checked_add(256).ok_or("vector address overflow")?;
    let (mut image, blocks) = load(&bytes, base)?;
    image.opaque = opaque;
    // Appendix B: core interrupt vector indices 1..41 (index 0 is emulator).
    let mut roots: Vec<u32> = (1..=41)
        .filter(|index| *index != 7)
        .map(|index| base + index * 4)
        .collect();
    roots.extend(extra_roots);
    for (start, count) in tables {
        roots.extend(image.table_roots(start, count)?);
    }
    roots.sort_unstable();
    roots.dedup();
    let report = walk(&image, &roots);
    let mut widths = BTreeMap::new();
    for instruction in report.instructions.values() {
        *widths.entry(instruction.format.bits).or_insert(0usize) += 1;
    }
    let available: usize = image.sections.iter().map(|s| s.data.len()).sum();
    let reached: usize = report.instructions.values().map(|i| i.byte_len()).sum();
    println!(
        "loader_blocks={blocks} program_sections={} candidate_bytes={available}",
        image.sections.len()
    );
    println!(
        "reached_instructions={} reached_bytes={reached} widths={widths:?}",
        report.instructions.len()
    );
    println!(
        "call_targets={} unresolved_indirect={} unknown={} unloaded_or_opaque={} overlaps={} invalid_delay={}",
        report.functions.len(),
        report.indirect.len(),
        report.unknown.len(),
        report.holes.len(),
        report.overlaps.len(),
        report.bad_delay.len()
    );
    println!("inferred_frame_calls={}", report.frame_calls.len());
    for (name, set) in [
        ("unknown", &report.unknown),
        ("unloaded_or_opaque", &report.holes),
        ("overlap", &report.overlaps),
        ("indirect", &report.indirect),
        ("invalid_delay", &report.bad_delay),
    ] {
        if !set.is_empty() {
            println!(
                "{name}: {}",
                set.iter()
                    .map(|a| format!("0x{a:06x}"))
                    .collect::<Vec<_>>()
                    .join(" ")
            );
        }
    }
    if functions {
        for (target, sites) in &report.calls {
            println!(
                "function 0x{target:06x} callers {}",
                sites
                    .iter()
                    .map(|a| format!("0x{a:06x}"))
                    .collect::<Vec<_>>()
                    .join(" ")
            );
        }
    }
    if peripherals {
        for (address, sites) in &report.io {
            println!(
                "io 0x{address:06x}: {}",
                sites
                    .iter()
                    .map(|(pc, write)| format!("{}@0x{pc:06x}", if *write { "W" } else { "R" }))
                    .collect::<Vec<_>>()
                    .join(" ")
            );
        }
    }
    if graph {
        print_graph(&image, &report, &roots);
    }
    if references {
        for (&pc, &instruction) in &report.instructions {
            if let Some((_, address, _)) = instruction.immediate_load() {
                if image.at(address).is_some() {
                    println!("program-address-reference 0x{pc:06x} -> 0x{address:06x}");
                }
            }
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn visa(shorts: &[u16]) -> Vec<u8> {
        shorts.iter().flat_map(|s| s.to_le_bytes()).collect()
    }

    #[test]
    fn branch_delay_counts_instructions_and_skips_literal_pool() {
        // Delayed jump over a literal pool, with 16- and 32-bit delay slots.
        // The unknown word after the slots must never be treated as code.
        let image = Image {
            sections: vec![Section {
                base: 0x100,
                mode: Mode::Visa,
                data: visa(&[
                    0x063e, 0x0400, 0x010a, 0x0001, 0x0f80, 0x1234, 0xffff, 0xffff, 0xffff, 0xffff,
                    0x0abe,
                ]),
            }],
            opaque: vec![],
            dm32: BTreeMap::new(),
        };
        let report = walk(&image, &[0x100]);
        assert!(report.unknown.is_empty());
        assert!(report.bad_delay.is_empty());
        assert!(report.instructions.contains_key(&0x10a));
        assert!(!report.instructions.contains_key(&0x106));
        assert_eq!(report.instructions.len(), 4);
    }

    #[test]
    fn cross_section_fetch_and_opaque_boundary() {
        let mut image = Image {
            sections: vec![
                Section {
                    base: 0x100,
                    mode: Mode::Visa,
                    data: visa(&[0x0f80]),
                },
                Section {
                    base: 0x101,
                    mode: Mode::Visa,
                    data: visa(&[0x1234, 0x0abe]),
                },
            ],
            opaque: vec![],
            dm32: BTreeMap::new(),
        };
        assert_eq!(image.decode(0x100).unwrap().byte_len(), 4);
        image.opaque.push(0x101..0x102);
        assert_eq!(
            image.decode(0x100),
            Err(DecodeError::Truncated { needed: 4 })
        );
    }

    #[test]
    fn unresolved_jump_does_not_fall_through_but_call_does() {
        for (header, expected) in [(0x083e, 1), (0x08be, 2)] {
            let image = Image {
                sections: vec![Section {
                    base: 0x100,
                    mode: Mode::Visa,
                    data: visa(&[header, 0x003f, 0x0abe]),
                }],
                opaque: vec![],
                dm32: BTreeMap::new(),
            };
            let report = walk(&image, &[0x100]);
            assert_eq!(report.indirect.len(), 1);
            assert_eq!(report.instructions.len(), expected);
        }
    }

    #[test]
    fn compiler_frame_call_keeps_a_return_continuation() {
        let mut shorts = vec![0x1804, 0, 0x0110, 0x0001, 0x0001, 0x0abe];
        shorts.resize(0x10, 0xffff);
        shorts.push(0x0abe);
        let image = Image {
            sections: vec![Section {
                base: 0x100,
                mode: Mode::Visa,
                data: visa(&shorts),
            }],
            opaque: vec![],
            dm32: BTreeMap::new(),
        };
        let report = walk(&image, &[0x100]);
        assert_eq!(report.functions, BTreeSet::from([0x110]));
        assert_eq!(report.frame_calls, BTreeSet::from([0x100]));
        assert!(report.instructions.contains_key(&0x105));
        assert!(report.unknown.is_empty());
    }

    #[test]
    fn indirect_frame_call_requires_frame_and_exact_literal_continuation() {
        for (saved_register, literal, is_call) in
            [(2, 0x105, true), (2, 0x104, false), (3, 0x105, false)]
        {
            let branch = (8u64 << 40) | (31 << 33) | (1 << 26) | (0x3f << 16);
            let frame = (0x90u64 << 40)
                | (7 << 41)
                | (7 << 38)
                | (1 << 37)
                | (1 << 36)
                | (saved_register << 32);
            let saved = (0x90u64 << 40) | (7 << 41) | (7 << 38) | literal;
            let mut data = Vec::new();
            for (word, units) in [(branch, 2), (frame, 1), (saved, 3), (0x0abeu64 << 32, 1)] {
                for n in 0..units {
                    data.extend_from_slice(&((word >> (32 - n * 16)) as u16).to_le_bytes());
                }
            }
            let image = Image {
                sections: vec![Section {
                    base: 0x100,
                    mode: Mode::Visa,
                    data,
                }],
                opaque: vec![],
                dm32: BTreeMap::new(),
            };
            let report = walk(&image, &[0x100]);
            assert_eq!(report.frame_calls.contains(&0x100), is_call);
            assert_eq!(report.instructions.contains_key(&0x106), is_call);
            assert_eq!(report.indirect, BTreeSet::from([0x100]));
            assert!(report.bad_delay.is_empty());
        }
    }

    #[test]
    fn local_graph_keeps_continuation_without_inheriting_callees_edges() {
        let mut shorts = vec![0x1804, 0, 0x0110, 0x0001, 0x0001, 0x0abe];
        shorts.resize(0x10, 0xffff);
        shorts.extend([0x1804, 0, 0x0120, 0x0001, 0x0001, 0x0abe]);
        shorts.resize(0x20, 0xffff);
        shorts.push(0x0abe);
        let image = Image {
            sections: vec![Section {
                base: 0x100,
                mode: Mode::Visa,
                data: visa(&shorts),
            }],
            opaque: vec![],
            dm32: BTreeMap::new(),
        };
        let full = walk(&image, &[0x100]);
        assert!(full.functions.contains(&0x120));
        let boundaries = BTreeSet::from([0x100, 0x110, 0x120]);
        let local = descend(&image, &[0x100], Some(&boundaries));
        assert_eq!(local.calls.keys().copied().collect::<Vec<_>>(), [0x110]);
        assert!(local.instructions.contains_key(&0x105));
        assert!(!local.instructions.contains_key(&0x110));
    }

    #[test]
    fn local_graph_records_a_direct_tail_boundary() {
        let image = Image {
            sections: vec![Section {
                base: 0x100,
                mode: Mode::Visa,
                data: visa(&[0x063e, 0, 0x0104, 0xffff, 0x0abe]),
            }],
            opaque: vec![],
            dm32: BTreeMap::new(),
        };
        let local = descend(&image, &[0x100], Some(&BTreeSet::from([0x100, 0x104])));
        assert_eq!(local.calls[&0x104], BTreeSet::from([0x100]));
        assert!(!local.instructions.contains_key(&0x104));
        assert!(local.unknown.is_empty());
    }

    #[test]
    fn pointer_tables_are_explicit_bounded_initialized_and_respect_opaque_code() {
        let mut image = Image {
            sections: vec![Section {
                base: 0x100,
                mode: Mode::Visa,
                data: visa(&[0x0abe; 3]),
            }],
            opaque: vec![],
            dm32: BTreeMap::from([(0x500, 0x100), (0x501, 0x102), (0x502, 0x100)]),
        };
        assert_eq!(image.table_roots(0x500, 3).unwrap(), [0x100, 0x102, 0x100]);
        // Ordinary traversal never treats even an explicitly loaded pointer
        // as an entry unless requested.
        assert!(!walk(&image, &[0x100]).instructions.contains_key(&0x102));
        assert!(image.table_roots(0x500, 4).is_err());
        assert!(image.table_roots(0x500, 0).is_err());
        assert!(image.table_roots(u32::MAX, 2).is_err());
        image.dm32.insert(0x501, 0x300);
        assert!(image.table_roots(0x500, 2).is_err());
        image.opaque.push(0x100..0x101);
        assert!(image.table_roots(0x500, 1).is_err());
    }
}
