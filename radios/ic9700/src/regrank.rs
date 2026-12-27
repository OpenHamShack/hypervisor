//! Version 2 register census: v1 dense access rows plus bounded serial summaries.
use crate::{board::{Board, CS1_BASE, CS2_BASE}, fpga::access::Accesses};

pub const ROWS: usize = (1024 + 8) * 2;
pub const BYTES: usize = 32 + ROWS * 16 + 16 + crate::cpld_serial::ROWS * 16;

pub fn context(board: &mut Board, pc: u32, address: u32, width: u8, write: bool, phase: u8) {
    if let off @ 0..0x1000 = address.wrapping_sub(CS1_BASE) {
        board.parts.fpga.accesses.context(off as usize / 4, write, pc, width, phase);
    } else if let off @ 0..0x10 = address.wrapping_sub(CS2_BASE) {
        board.parts.cpld.accesses.context(off as usize / 2, write, pc, width, phase);
    }
}

/// Core 0 only, between guest instructions. All integers are little endian.
/// Header: magic, version u16, row size u16, guest ns u64, boot id u64,
/// current phase u32, row count u32. Row: address/count/PC u32, then
/// first phase/width/direction(0=R,1=W)/incomplete u8.
/// A versioned ISRL trailer records serial target/count/latest word only;
/// capture files are private, like LCD/log output. No firmware tables copied.
pub fn dump(board: &Board, ns: u64, boot: u64, phase: u8, out: &mut [u8]) -> usize {
    assert!(out.len() >= BYTES);
    out[..4].copy_from_slice(b"IHRK");
    out[4..6].copy_from_slice(&2u16.to_le_bytes());
    out[6..8].copy_from_slice(&16u16.to_le_bytes());
    out[8..16].copy_from_slice(&ns.to_le_bytes());
    out[16..24].copy_from_slice(&boot.to_le_bytes());
    out[24..28].copy_from_slice(&(phase as u32).to_le_bytes());
    out[28..32].copy_from_slice(&(ROWS as u32).to_le_bytes());
    let mut pos = 32;
    rows(&board.parts.fpga.accesses, CS1_BASE, 4, out, &mut pos);
    rows(&board.parts.cpld.accesses, CS2_BASE, 2, out, &mut pos);
    out[pos..pos + 4].copy_from_slice(b"ISRL");
    out[pos + 4..pos + 8].copy_from_slice(&[1, 0, 16, 0]);
    out[pos + 8..pos + 12].copy_from_slice(&(crate::cpld_serial::ROWS as u32).to_le_bytes());
    out[pos + 12..pos + 16].fill(0);
    pos += 16;
    for (index, r) in board.parts.cpld.serial.rows.iter().enumerate() {
        out[pos..pos + 4].copy_from_slice(&(index as u32).to_le_bytes());
        out[pos + 4..pos + 8].copy_from_slice(&r.count.to_le_bytes());
        out[pos + 8..pos + 12].copy_from_slice(&r.value.to_le_bytes());
        out[pos + 12..pos + 16].copy_from_slice(&[r.bits, r.select, 0, 0]);
        pos += 16;
    }
    pos
}

fn rows<const N: usize>(a: &Accesses<N>, base: u32, stride: u32, out: &mut [u8], pos: &mut usize) {
    for index in 0..N {
        for direction in 0..2 {
            let first = a.first[index][direction];
            let count = a.counts[index];
            let count = if direction == 0 { count.reads } else { count.writes };
            let row = &mut out[*pos..*pos + 16];
            row[..4].copy_from_slice(&(base + index as u32 * stride).to_le_bytes());
            row[4..8].copy_from_slice(&count.to_le_bytes());
            row[8..12].copy_from_slice(&first.pc.to_le_bytes());
            row[12..].copy_from_slice(&[first.phase, first.width, direction as u8, first.incomplete as u8]);
            *pos += 16;
        }
    }
}
