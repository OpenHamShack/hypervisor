//! Synthetic update files, for tests here and in the apps that import
//! updates: the container shapes of `crate::container` filled with the
//! caller's bytes or with an obviously made-up program. Nothing of any
//! real firmware is involved. Built for this crate's tests and, through
//! the `synthetic` feature, for a dependent's dev-dependency.
use crate::container::{lengths, FORMATS};
use crate::Model;

/// A synthetic update for `model`: the header with this format's length
/// words filled in for `domains` (whose bytes are the caller's), each
/// domain sealed, then the trailer. No firmware is involved.
pub fn container(model: Model, units: &[&str], domains: &[Vec<u8>]) -> Vec<u8> {
    let f = FORMATS.iter().find(|f| f.model == model).unwrap();
    let mut raw = vec![0u8; f.header];
    raw[..4].copy_from_slice(&f.magic);
    let mut at = 4;
    for (&n, u) in f.units.iter().zip(units) {
        raw[at..at + u.len()].copy_from_slice(u.as_bytes());
        at += n;
    }
    let mut put = |at: usize, v: usize| raw[at..at + 4].copy_from_slice(&(v as u32).to_le_bytes());
    let len = |i: usize| domains.get(i).map_or(0, Vec::len);
    // Split pairs put everything in the first word: only the sum is a
    // domain length.
    match model {
        Model::Ic705 => [0x38, 0x44, 0x54, 0x5C].iter().enumerate().for_each(|(i, &a)| put(a, len(i))),
        Model::Ic7300 => [0x10, 0x14, 0x1C, 0x24].iter().enumerate().for_each(|(i, &a)| put(a, len(i))),
        Model::Ic9700 => [0x1C, 0x20, 0x30].iter().enumerate().for_each(|(i, &a)| put(a, len(i))),
        Model::Ic7610 => [0x1C, 0x20, 0x2C].iter().enumerate().for_each(|(i, &a)| put(a, len(i))),
    }
    let count = lengths(model, &raw).unwrap().len();
    for i in 0..count {
        let d = domains.get(i).cloned().unwrap_or_default();
        let seal = if d.is_empty() { [0; 16] } else { crate::md5::digest(&d) };
        raw.extend(d);
        raw.extend(seal);
    }
    raw.extend(vec![0u8; f.tail - 2]);
    raw.extend(f.trailer);
    raw
}


/// The smallest IC-7300 update `crate::import` accepts: a bootstrap of
/// ARM vectors, then a literal-only LZSS "program" naming `version`, no
/// autokey (the IC-7300 has none). It imports; it does not run.
pub fn ic7300(version: &str) -> Vec<u8> {
    let mut program = crate::ARM_VECTORS.repeat(4);
    program.extend(b"\0Ver\0");
    program.extend(version.as_bytes());
    program.push(0);
    program.resize(0x400, 0x5A);
    let mut stream = Vec::new();
    for chunk in program.chunks(8) {
        stream.push(0xFF);
        stream.extend(chunk);
    }
    let mut main = vec![0xFF; 0x2_0000];
    main[..8].copy_from_slice(&crate::ARM_VECTORS);
    let at = crate::BOOTSTRAP;
    main[at..at + 4].copy_from_slice(&(program.len() as u32).to_le_bytes());
    main[at + 4..at + 4 + stream.len()].copy_from_slice(&stream);
    container(Model::Ic7300, &["3.11", "2.00", "3.16"], &[main])
}
