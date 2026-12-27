//! Export candidate function ranges from a user-selected executable RAM region.
//! No firmware is embedded. Decode in one known ISA; split mixed regions first.
use armdis::{Decoder, Flow, Mode};
use std::{collections::BTreeSet, env, fs, process};

fn targets(code: &[u8], base: u32, mode: Mode) -> Vec<(u32, u64)> {
    let end = base as u64 + code.len() as u64;
    let mut decoder = Decoder::new(mode);
    let mut at = 0;
    let mut starts = BTreeSet::new();
    while at < code.len() {
        let insn = decoder.decode(&code[at..], base + at as u32);
        if insn.len == 0 {
            break;
        }
        if insn.flow == Flow::Call {
            if let Some(target) = insn.target {
                let target = target & !1;
                if target >= base && (target as u64) < end {
                    starts.insert(target);
                }
            }
        }
        at += insn.len as usize;
    }
    let starts: Vec<_> = starts.into_iter().collect();
    starts
        .iter()
        .enumerate()
        .map(|(i, &start)| (start, starts.get(i + 1).map_or(end, |&v| v as u64)))
        .collect()
}

fn run() -> Result<(), String> {
    let args: Vec<_> = env::args().skip(1).collect();
    if args.len() != 3 {
        return Err("usage: fw_calltargets RAM.bin HEXBASE arm|thumb".into());
    }
    let code = fs::read(&args[0]).map_err(|e| e.to_string())?;
    let base =
        u32::from_str_radix(args[1].trim_start_matches("0x"), 16).map_err(|e| e.to_string())?;
    let mode = match args[2].as_str() {
        "arm" => Mode::Arm,
        "thumb" => Mode::Thumb,
        _ => return Err("ISA must be arm or thumb".into()),
    };
    let align = if mode == Mode::Arm { 4 } else { 2 };
    if base % align != 0 || base as u64 + code.len() as u64 > 1u64 << 32 {
        return Err("unaligned base or RAM range wraps".into());
    }
    println!(
        "# Candidate ranges between direct call targets; data/indirect calls/tail calls may defeat this heuristic."
    );
    for (start, end) in targets(&code, base, mode) {
        println!("{start:08x} {:x} sub_{start:08x}", end - start as u64);
    }
    Ok(())
}
fn main() {
    if let Err(e) = run() {
        eprintln!("fw_calltargets: {e}");
        process::exit(1);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn arm_direct_calls_define_bounded_ranges_not_branches() {
        let words = [0xeb000000u32, 0xeb000000, 0xeafffffe, 0xe12fff1e];
        let code: Vec<_> = words.iter().flat_map(|w| w.to_le_bytes()).collect();
        assert_eq!(
            targets(&code, 0x20000000, Mode::Arm),
            vec![(0x20000008, 0x2000000c), (0x2000000c, 0x20000010)]
        );
    }
    #[test]
    fn thumb_call_and_truncated_instruction() {
        // bl +0 (target PC+4), bx lr; trailing incomplete wide prefix.
        assert_eq!(
            targets(
                &[0x00, 0xf0, 0x00, 0xf8, 0x70, 0x47, 0x00, 0xf0],
                0x1000,
                Mode::Thumb
            ),
            vec![(0x1004, 0x1008)]
        );
    }
    #[test]
    fn outside_targets_and_register_calls_have_no_guessed_extent() {
        assert!(targets(&[0xff, 0xff, 0xff, 0xeb], 0x1000, Mode::Arm).is_empty());
        assert!(targets(&[0x30, 0xff, 0x2f, 0xe1], 0x1000, Mode::Arm).is_empty());
    }
}
