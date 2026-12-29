//! The Front CPU program as Main's flash carries it, and the LZSS that packs
//! it. Main keeps a copy of the RX210's program (so it can reflash the Front
//! CPU after an update); the emulator reads that copy at
//! run time rather than shipping one, so nothing here holds firmware bytes.
//!
//! Layout (notes/ic7610-front-cpu.md, "Where the program lives"): a 16-byte
//! header of four little-endian words - loader packed length, loader length,
//! program packed length, program length - then the loader's packed stream,
//! and the program's packed stream at a fixed 16 KiB offset from the header.
//!
//! Where that header sits in Main's flash is Icom's business and may move
//! between releases, so it is found by its shape, not by an offset written
//! here: `front_program` checks every word-aligned position for a header
//! whose two streams decode to exactly the lengths it states, using exactly
//! the packed lengths it states, with a 64 KiB program whose reset vector
//! (RX fixed vector table) points into that ROM. Stray bytes do not pass
//! all of that; erased flash fails at the first word.
//!
//! The coding is the common 4 KiB-ring LZSS: one flag byte per eight items,
//! least significant bit first, 1 = literal byte, 0 = a two-byte pair whose
//! low byte and the second byte's high nibble give a ring position and whose
//! low nibble is the length minus three. The ring starts zeroed with its
//! write position at 0xFEE. Written from that description (it is the same
//! algorithm crates/c674x's support code decodes for the 9700's DSP images);
//! the tests pack their own data.
extern crate std;
use std::{string::String, vec::Vec};

/// The program's packed stream, relative to the header.
const PROGRAM_AT: usize = 0x4000;
/// The loader's packed stream follows the header and must end before the
/// program's begins.
const LOADER_AT: usize = 16;
/// The RX210's ROM: what a decoded program must fill exactly.
pub const PROGRAM_BYTES: usize = 0x1_0000;
/// The ROM's base and the RX fixed vector table's reset entry (RX210
/// hardware manual, sections 4 and 2.6.1: the table is FFFFFF80h..FFFFFFFFh,
/// the reset vector its last word).
const ROM_BASE: u32 = 0xffff_0000;
const FIXED_VECTORS: u32 = 0xffff_ff80;
/// LZSS never grows data by more than one flag byte per eight literals.
const MAX_PACKED: usize = PROGRAM_BYTES + PROGRAM_BYTES / 8 + 1;

pub fn decompress(packed: &[u8], n: usize) -> Result<Vec<u8>, String> {
    decode(packed, n).map(|(out, _)| out)
}

/// Decode `n` bytes, also returning how many packed bytes that took.
fn decode(packed: &[u8], n: usize) -> Result<(Vec<u8>, usize), String> {
    let mut out = Vec::with_capacity(n);
    let mut ring = [0u8; 4096];
    let mut r = 0xfee;
    let mut p = 0;
    let mut flags = 0u16;
    let next = |p: &mut usize| {
        let b = packed.get(*p).copied().ok_or_else(|| String::from("LZSS stream ends early"));
        *p += 1;
        b
    };
    while out.len() < n {
        flags >>= 1;
        if flags & 0x100 == 0 {
            flags = next(&mut p)? as u16 | 0xff00;
        }
        if flags & 1 != 0 {
            let v = next(&mut p)?;
            out.push(v);
            ring[r] = v;
            r = (r + 1) & 4095;
        } else {
            let lo = next(&mut p)? as usize;
            let hi = next(&mut p)? as usize;
            let at = lo | (hi & 0xf0) << 4;
            for k in 0..(hi & 15) + 3 {
                if out.len() == n {
                    return Err("LZSS pair runs past the declared length".into());
                }
                let v = ring[(at + k) & 4095];
                out.push(v);
                ring[r] = v;
                r = (r + 1) & 4095;
            }
        }
    }
    Ok((out, p))
}

/// `stream` decodes to exactly `n` bytes using all of it, or None.
fn decode_exact(stream: &[u8], n: usize) -> Option<Vec<u8>> {
    decode(stream, n).ok().filter(|(_, used)| *used == stream.len()).map(|(out, _)| out)
}

/// The program behind a header at `at`, if everything about it holds up.
fn candidate(flash: &[u8], at: usize) -> Option<Vec<u8>> {
    let word = |i: usize| -> Option<usize> {
        Some(u32::from_le_bytes(flash.get(at + 4 * i..at + 4 * i + 4)?.try_into().ok()?) as usize)
    };
    // Cheapest test first: this rejects all but a handful of positions.
    if word(3)? != PROGRAM_BYTES {
        return None;
    }
    let (loader_packed, loader_len, packed) = (word(0)?, word(1)?, word(2)?);
    if loader_packed == 0
        || loader_len == 0
        || loader_packed > PROGRAM_AT - LOADER_AT
        || loader_len > PROGRAM_BYTES
        || packed == 0
        || packed > MAX_PACKED
    {
        return None;
    }
    let loader = flash.get(at + LOADER_AT..at + LOADER_AT + loader_packed)?;
    decode_exact(loader, loader_len)?;
    let stream = flash.get(at + PROGRAM_AT..at + PROGRAM_AT + packed)?;
    let program = decode_exact(stream, PROGRAM_BYTES)?;
    let reset = u32::from_le_bytes(program[PROGRAM_BYTES - 4..].try_into().ok()?);
    (ROM_BASE..FIXED_VECTORS).contains(&reset).then_some(program)
}

/// The Front CPU's 64 KiB program from Main's flash image, found by the
/// shape of its header (module doc) so a different layout, another model
/// or a corrupt dump is refused rather than run. Two headers that decode
/// to different programs are refused too: there is no telling which the
/// radio would use.
pub fn front_program(flash: &[u8]) -> Result<Vec<u8>, String> {
    let mut found: Option<Vec<u8>> = None;
    for at in (0..flash.len().saturating_sub(15)).step_by(4) {
        if let Some(program) = candidate(flash, at) {
            match &found {
                Some(p) if *p != program => {
                    return Err("two different Front CPU programs in this flash image".into());
                }
                _ => found = Some(program),
            }
        }
    }
    found.ok_or_else(|| "no Front CPU program in this flash image".into())
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::vec;

    /// A deliberately simple packer: literals, plus a pair whenever the last
    /// written bytes repeat at least three long. Enough to exercise both
    /// item kinds and ring wrap.
    fn pack(data: &[u8]) -> Vec<u8> {
        let mut out = Vec::new();
        let mut ring = [0u8; 4096];
        let mut r = 0xfeeusize;
        let mut i = 0;
        while i < data.len() {
            let flag_at = out.len();
            out.push(0);
            for bit in 0..8 {
                if i >= data.len() {
                    break;
                }
                // Search the ring for the longest match (3..=18).
                let mut best = (0usize, 0usize);
                for start in 0..4096 {
                    let mut l = 0;
                    // Only bytes already in the ring (behind the write
                    // position), so the packer's view matches the decoder's.
                    let behind = (r + 4096 - start) & 4095;
                    while l < 18.min(behind) && i + l < data.len()
                        && ring[(start + l) & 4095] == data[i + l]
                    {
                        l += 1;
                    }
                    if l > best.1 {
                        best = (start, l);
                    }
                }
                let take = if best.1 >= 3 {
                    out.push(best.0 as u8);
                    out.push(((best.0 >> 4) & 0xf0) as u8 | (best.1 - 3) as u8);
                    best.1
                } else {
                    out[flag_at] |= 1 << bit;
                    out.push(data[i]);
                    1
                };
                for _ in 0..take {
                    ring[r] = data[i];
                    r = (r + 1) & 4095;
                    i += 1;
                }
            }
        }
        out
    }

    #[test]
    fn literals_pairs_and_the_zeroed_ring_decode() {
        // A pair into the untouched ring reads zeros: the start state matters.
        let packed = [0b0000_0001, b'A', 0x00, 0x02];
        assert_eq!(decompress(&packed, 6).unwrap(), b"A\0\0\0\0\0");
        let text = b"front panel, front panel, front panel: dial dial dial".repeat(3);
        let packed = pack(&text);
        assert!(packed.len() < text.len());
        assert_eq!(decompress(&packed, text.len()).unwrap(), text);
    }

    #[test]
    fn truncated_or_overlong_streams_are_errors() {
        let packed = pack(b"abcabcabcabc");
        assert!(decompress(&packed[..packed.len() - 1], 12).is_err());
        // A pair asking for 18 bytes where 4 remain must not overrun.
        assert!(decompress(&[0b0000_0001, b'x', 0x00, 0x0f], 4).is_err());
    }

    /// A stand-in program: patterned (so it packs) with its reset vector
    /// at `reset`. Packed once, as the simple packer is slow on 64 KiB.
    fn program(reset: u32) -> Vec<u8> {
        let mut p: Vec<u8> = (0..PROGRAM_BYTES).map(|i| (i * 7 % 251) as u8).collect();
        p[PROGRAM_BYTES - 4..].copy_from_slice(&reset.to_le_bytes());
        p
    }
    fn packed(reset: u32) -> Vec<u8> {
        use std::{collections::HashMap, sync::Mutex};
        static CACHE: Mutex<Option<HashMap<u32, Vec<u8>>>> = Mutex::new(None);
        let mut c = CACHE.lock().unwrap();
        c.get_or_insert_with(HashMap::new).entry(reset).or_insert_with(|| pack(&program(reset))).clone()
    }
    const LOADER: &[u8] = b"a loader stands in here; a loader stands in here";

    /// Flash of `len` bytes of noise (not erased: noise is a harder
    /// background), with a header at `at` stating the true packed lengths
    /// plus `extra` on the program's.
    fn flash_with(len: usize, at: usize, program: &[u8], extra: usize) -> Vec<u8> {
        let mut flash = noise(len);
        place(&mut flash, at, program, extra);
        flash
    }
    fn noise(len: usize) -> Vec<u8> {
        let mut x = 0x2545_f491_u32;
        (0..len)
            .map(|_| {
                x ^= x << 13;
                x ^= x >> 17;
                x ^= x << 5;
                x as u8
            })
            .collect()
    }
    fn place(flash: &mut [u8], at: usize, program: &[u8], extra: usize) {
        let loader = pack(LOADER);
        let header = [loader.len(), LOADER.len(), program.len() + extra, PROGRAM_BYTES];
        for (i, w) in header.iter().enumerate() {
            flash[at + 4 * i..][..4].copy_from_slice(&(*w as u32).to_le_bytes());
        }
        flash[at + LOADER_AT..][..loader.len()].copy_from_slice(&loader);
        flash[at + PROGRAM_AT..][..program.len()].copy_from_slice(program);
    }

    #[test]
    fn the_header_is_found_wherever_it_sits() {
        let good = packed(0xffff_0100);
        let len = 0x2_0000 + PROGRAM_AT + good.len();
        for at in [0, 4, 0x1_2344, 0x2_0000] {
            assert_eq!(front_program(&flash_with(len, at, &good, 0)).unwrap(), program(0xffff_0100), "header at {at:#x}");
        }
        // Erased flash holds nothing.
        assert!(front_program(&vec![0xff; len]).is_err());
    }

    #[test]
    fn near_misses_are_refused() {
        let good = packed(0xffff_0100);
        let len = 0x1_0000 + PROGRAM_AT + good.len() + 4;
        let at = 0x8000;
        // The header's packed length one byte longer than the stream uses.
        assert!(front_program(&flash_with(len, at, &good, 1)).is_err());
        // A header that is right in every word over a stream of noise (a
        // flipped literal would still decode: LZSS has no check of its own).
        let mut f = flash_with(len, at, &good, 0);
        f[at + PROGRAM_AT..][..good.len()].copy_from_slice(&noise(good.len()));
        assert!(front_program(&f).is_err());
        // Streams fine, reset vector not in ROM, or into the fixed vector
        // table itself.
        for reset in [0x0000_1000, 0xffff_ff90] {
            assert!(front_program(&flash_with(len, at, &packed(reset), 0)).is_err(), "reset {reset:#x}");
        }
        // Off the word grid: not where a header can be.
        assert!(front_program(&flash_with(len, at + 2, &good, 0)).is_err());
    }

    #[test]
    fn a_second_copy_must_agree() {
        let good = packed(0xffff_0100);
        let other = packed(0xffff_0200);
        let len = 0x4_0000;
        let mut f = flash_with(len, 0x1000, &good, 0);
        place(&mut f, 0x2_0000, &good, 0);
        assert_eq!(front_program(&f).unwrap(), program(0xffff_0100));
        place(&mut f, 0x2_0000, &other, 0);
        assert!(front_program(&f).unwrap_err().contains("two different"));
    }
}
