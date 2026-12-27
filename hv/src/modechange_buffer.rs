//! Lossless owner-core store buffer. No devices, allocation or output routes.
/// Full-duplex DSP reply framing, including the length byte. Track across
/// trace boundaries; do not manufacture packets from dummy/idle clocks.
pub struct Reply {
    bytes: [u8; 128],
    used: usize,
    length: usize,
}
impl Reply {
    pub const fn new() -> Self { Self { bytes: [0; 128], used: 0, length: 0 } }
    pub fn byte(&mut self, byte: u8) -> Option<&[u8]> {
        if self.used == 0 {
            if byte == 0xff || byte == 0 { return None; }
            assert!((byte as usize) < self.bytes.len(), "DSP reply exceeds observer capacity");
            self.length = byte as usize;
        }
        self.bytes[self.used] = byte;
        self.used += 1;
        if self.used == self.length + 1 {
            assert_eq!(byte, 0xff, "invalid DSP reply terminator");
            self.used = 0;
            Some(&self.bytes[..self.length + 1])
        } else { None }
    }
}

#[derive(Clone, Copy)]
#[repr(C)]
pub struct Store {
    pub ns: u64,
    pub pc: u32,
    pub address: u32,
    pub value: u32,
    pub size: u8,
}
impl Store {
    const ZERO: Self = Self { ns: 0, pc: 0, address: 0, value: 0, size: 0 };
}

pub struct Buffer<const N: usize> {
    rows: [Store; N],
    len: usize,
    last: u64,
}
impl<const N: usize> Buffer<N> {
    pub const fn new() -> Self { Self { rows: [Store::ZERO; N], len: 0, last: 0 } }
    pub fn count(&self) -> u64 { self.last }
    pub fn empty(&self) -> bool { self.len == 0 }
    pub fn push(&mut self, row: Store) -> bool {
        if self.len == N { return false; }
        self.rows[self.len] = row;
        self.len += 1;
        self.last += 1;
        true
    }
    /// Frozen observer records only, exported by standalone QEMU's owner.
    pub fn raw(&self) -> (*const Store, usize, u64) {
        (self.rows.as_ptr(), self.len, self.last - self.len as u64 + 1)
    }
    pub fn clear(&mut self) { self.len = 0; }
    pub fn drain(&mut self, mut emit: impl FnMut(u64, Store)) {
        let base = self.last - self.len as u64;
        for i in 0..self.len { emit(base + i as u64 + 1, self.rows[i]); }
        self.len = 0;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn reply_framing_preserves_payload_ff_and_separate_packets() {
        let mut reply = Reply::new();
        let mut frames = Vec::new();
        for byte in [0xff, 0, 4, 2, 0xff, 0, 0xff, 3, 0x73, 7, 0xff, 0xff] {
            if let Some(frame) = reply.byte(byte) { frames.push(frame.to_vec()); }
        }
        assert_eq!(frames, [vec![4, 2, 0xff, 0, 0xff], vec![3, 0x73, 7, 0xff]]);
    }
    #[test]
    fn frozen_export_preserves_native_rows_after_clear_and_never_rewinds_ordinals() {
        assert_eq!(core::mem::size_of::<Store>(), 24);
        let mut b = Buffer::<2>::new();
        b.push(Store { ns: 123456, pc: 0x20102468, address: 0x0800000e, value: 1, size: 1 });
        let (ptr, count, first) = b.raw();
        assert_eq!((count, first), (1, 1));
        let raw = unsafe { core::slice::from_raw_parts(ptr.cast::<u8>(), count * 24) };
        assert_eq!(u64::from_le_bytes(raw[..8].try_into().unwrap()), 123456);
        assert_eq!(u32::from_le_bytes(raw[8..12].try_into().unwrap()), 0x20102468);
        assert_eq!(u32::from_le_bytes(raw[12..16].try_into().unwrap()), 0x0800000e);
        assert_eq!(u32::from_le_bytes(raw[16..20].try_into().unwrap()), 1);
        assert_eq!(raw[20], 1);
        b.clear();
        assert!(b.empty());
        assert_eq!(unsafe { (*ptr).value }, 1, "frozen bytes remain readable until the next arm");
        assert_eq!(b.count(), 1);
        b.push(Store::ZERO);
        assert_eq!(b.raw().2, 2);
    }
    #[test]
    fn overflow_never_overwrites_or_invents_events() {
        let mut b = Buffer::<2>::new();
        assert!(b.push(Store { value: 17, ..Store::ZERO }));
        assert!(b.push(Store { value: 23, ..Store::ZERO }));
        assert!(!b.push(Store::ZERO));
        assert_eq!(b.count(), 2);
        let mut rows = Vec::new();
        b.drain(|id, row| rows.push((id, row.value)));
        assert_eq!(rows, [(1, 17), (2, 23)]);
        assert!(b.empty());
        assert!(b.push(Store::ZERO));
        b.drain(|id, _| assert_eq!(id, 3));
    }
    #[test]
    fn drains_preserve_chronology_and_global_numbering() {
        let mut b = Buffer::<8>::new();
        let mut rows = Vec::new();
        for n in 0..20 {
            assert!(b.push(Store { ns: n, pc: n as u32 + 100, ..Store::ZERO }));
            if n % 3 == 0 { b.drain(|id, row| rows.push((id, row.ns, row.pc))); }
        }
        b.drain(|id, row| rows.push((id, row.ns, row.pc)));
        assert_eq!(rows, (0..20).map(|n| (n+1, n, n as u32+100)).collect::<Vec<_>>());
    }
}
