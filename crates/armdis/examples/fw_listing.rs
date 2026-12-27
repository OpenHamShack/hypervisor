//! Print a disassembly listing of one address range of a RAM image, for
//! reading a firmware's behaviour around a PC an emulator reported (a
//! lock-up PC, a slow routine). Nothing is embedded; the image is the
//! user's. Decode in one ISA.
use armdis::{Decoder, Mode};
use std::{env, fs, process};

fn run() -> Result<(), String> {
    let a: Vec<_> = env::args().skip(1).collect();
    if a.len() != 5 {
        return Err("usage: fw_listing RAM.bin HEXBASE HEXSTART HEXEND arm|thumb".into());
    }
    let code = fs::read(&a[0]).map_err(|e| e.to_string())?;
    let hex = |s: &str| u32::from_str_radix(s.trim_start_matches("0x"), 16).map_err(|e| e.to_string());
    let (base, start, end) = (hex(&a[1])?, hex(&a[2])?, hex(&a[3])?);
    let mode = match a[4].as_str() {
        "arm" => Mode::Arm,
        "thumb" => Mode::Thumb,
        _ => return Err("ISA must be arm or thumb".into()),
    };
    if start < base || end as u64 > base as u64 + code.len() as u64 || start >= end {
        return Err("range outside the image".into());
    }
    let mut d = Decoder::new(mode);
    let mut at = start;
    while at < end {
        let off = (at - base) as usize;
        let insn = d.decode(&code[off..], at);
        let len = if insn.len == 0 { 4 } else { insn.len as usize };
        let word = u32::from_le_bytes(code[off..off + 4].try_into().unwrap());
        println!("{at:08x}  {word:08x}  {}", insn.text);
        at += len as u32;
    }
    Ok(())
}

fn main() {
    if let Err(e) = run() {
        eprintln!("fw_listing: {e}");
        process::exit(2);
    }
}
