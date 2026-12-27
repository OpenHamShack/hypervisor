//! Diagnostic owner-core capture. Adjacent identical records are losslessly RLE'd.
//! No device state, snapshot state or output routes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Row {
    pub kind: u8, // 0 CPU store, 1 DMA store, 2 MOSI frame, 3 serial latch, 4 snapshot
    pub address: u32,
    pub size: u8,
    pub data: [u8; 48],
    pub count: u32,
}
impl Row {
    pub const ZERO: Self = Self { kind: 0, address: 0, size: 0, data: [0; 48], count: 0 };
    pub fn store(kind: u8, address: u32, size: u8, value: u32) -> Self {
        let mut row = Self { kind, address, size, count: 1, ..Self::ZERO };
        row.data[..4].copy_from_slice(&value.to_le_bytes()); row
    }
    pub fn bytes(kind: u8, bytes: &[u8]) -> Option<Self> {
        if bytes.len() > 48 { return None; }
        let mut row = Self { kind, size: bytes.len() as u8, count: 1, ..Self::ZERO };
        row.data[..bytes.len()].copy_from_slice(bytes); Some(row)
    }
}
pub struct Capture<const N: usize> {
    pub rows: [Row; N], pub len: usize, pub overflow: bool,
}
impl<const N: usize> Capture<N> {
    pub const fn new() -> Self { Self { rows: [Row::ZERO; N], len: 0, overflow: false } }
    pub fn clear(&mut self) { self.len = 0; self.overflow = false; }
    pub fn push(&mut self, row: Row) {
        if self.len > 0 {
            let last = &mut self.rows[self.len - 1];
            if (last.kind, last.address, last.size, last.data) == (row.kind, row.address, row.size, row.data)
                && last.count < u32::MAX {
                last.count += 1; return;
            }
        }
        if self.len == N { self.overflow = true; return; }
        self.rows[self.len] = row; self.len += 1;
    }
}
/// Include overlaps, not just aligned base addresses; malformed widths fail offline.
pub fn relevant(address: u32, size: u8) -> bool {
    let end = address.saturating_add(size as u32);
    [(0x0400_0000, 0x0400_0800), (0x0800_0000, 0x0800_0020),
     (0xe820_b000, 0xe820_e000), (0xe820_0000, 0xe820_0800),
     (0xfcfe_1000, 0xfcfe_1020), (0xfcfe_3000, 0xfcfe_8000)]
        .iter().any(|&(lo, hi)| address < hi && end > lo)
}
