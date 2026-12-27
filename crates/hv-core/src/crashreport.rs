//! Shared Pi/QEMU crash format and bounded, firmware-free recovery helpers.
use crate::{crc32, vcpu::{Frame, mode, x_index}};

pub const MAGIC: &[u8; 8] = b"IHVDMP1\0";
pub const SIZE: usize = 16384;
pub const TRACE_TAIL: u64 = 64;
pub const IRQ_TAIL: u64 = 32;
pub const UNDEFINED: u32 = 8;
pub const PREFETCH: u32 = 9;
pub const DATA: u32 = 2;

/// TLVs retain the pidebug v1 header and existing section numbers.
pub struct Writer<'a> { bytes: &'a mut [u8], len: usize }
impl<'a> Writer<'a> {
    pub fn new(bytes: &'a mut [u8], hz: u64, ticks: u64, guest: u32, reason: u32) -> Self {
        assert!(bytes.len() >= 32 && hz != 0);
        bytes[..8].copy_from_slice(MAGIC);
        bytes[8..16].copy_from_slice(&hz.to_le_bytes());
        bytes[16..24].copy_from_slice(&ticks.to_le_bytes());
        bytes[24..28].copy_from_slice(&guest.to_le_bytes());
        bytes[28..32].copy_from_slice(&reason.to_le_bytes());
        Self { bytes, len: 32 }
    }
    pub fn section(&mut self, kind: u32, data: &[u8]) -> bool {
        let Some(end) = self.len.checked_add(8).and_then(|n| n.checked_add(data.len())) else { return false };
        if end > self.bytes.len() { return false; }
        self.bytes[self.len..self.len+4].copy_from_slice(&kind.to_le_bytes());
        self.bytes[self.len+4..self.len+8].copy_from_slice(&(data.len() as u32).to_le_bytes());
        self.bytes[self.len+8..end].copy_from_slice(data);
        self.len = end;
        true
    }
    pub fn words(&mut self, kind: u32, words: &[u32]) {
        let mut b = [0; 256];
        assert!(words.len() <= b.len()/4);
        for (chunk, word) in b.chunks_exact_mut(4).zip(words) { chunk.copy_from_slice(&word.to_le_bytes()); }
        self.section(kind, &b[..words.len()*4]);
    }
    pub fn bytes(&self) -> &[u8] { &self.bytes[..self.len] }
}

/// Architectural LR offsets at the *entry* to a guest exception vector.
/// A sampled ABT handler cannot distinguish instruction/data abort: leave
/// its PC as observed rather than inventing the faulting instruction.
pub fn fault_pc(f: &Frame, reason: u32, saved_cpsr: u32) -> u32 {
    let (bank, offset) = match reason {
        UNDEFINED if f.spsr & 31 == mode::UND => (mode::UND, if saved_cpsr & 32 != 0 { 2 } else { 4 }),
        PREFETCH if f.spsr & 31 == mode::ABT => (mode::ABT, 4),
        DATA if f.spsr & 31 == mode::ABT => (mode::ABT, 8),
        _ => return f.pc(),
    };
    (f.x[x_index(bank, 14)] as u32).wrapping_sub(offset)
}

/// AAPCS [previous FP, LR] and APCS [FP-12=previous FP, FP-4=LR].
/// Every read is fallible; chains must move upwards within a bounded stack.
pub fn walk(
    sp: u32, fp: u32, mut read: impl FnMut(u32) -> Option<u32>,
    mut code: impl FnMut(u32) -> bool, mut emit: impl FnMut(u32, u32, u32),
) {
    let end = sp.saturating_add(64*1024);
    let mut current = fp;
    for _ in 0..16 {
        if current & 3 != 0 || current < sp || current >= end { break; }
        let mut found = None;
        for (prev, lr) in [(Some(current), current.checked_add(4)), (current.checked_sub(12), current.checked_sub(4))] {
            let (Some(prev), Some(lr)) = (prev, lr) else { continue };
            if prev < sp || lr >= end { continue; }
            if let (Some(next), Some(ret)) = (read(prev), read(lr)) {
                if next > current && next < end && next & 3 == 0 && code(ret) {
                    found = Some((next, lr, ret)); break;
                }
            }
        }
        let Some((next, slot, ret)) = found else { break };
        emit(1, slot, ret);
        current = next;
    }
    // Candidate LRs are explicitly marked heuristic. No reads below SP,
    // wrapping addresses, MMIO, or requests to the guest are permitted.
    let mut hits = 0;
    for i in 0..256u32 {
        let Some(at) = sp.checked_add(i*4) else { break };
        let Some(ret) = read(at) else { break };
        if code(ret) { emit(2, at, ret); hits += 1; if hits == 32 { break; } }
    }
}

/// Reset-surviving bytes. The caller serializes access and cleans cache lines
/// with a barrier in `flush`. Commit magic is written and cleaned *last*.
/// Two slots per guest keep the previous report if reset interrupts a write.
#[repr(C, align(64))]
pub struct Retained { header: [u8; 64], data: [u8; SIZE] }
impl Retained {
    pub const fn new() -> Self { Self { header: [0; 64], data: [0; SIZE] } }
    pub fn load(&self) -> Option<(u64, &[u8])> {
        if &self.header[..8] != b"IHVKEEP1" { return None; }
        let sequence = u64::from_le_bytes(self.header[8..16].try_into().ok()?);
        let len = u32::from_le_bytes(self.header[16..20].try_into().ok()?) as usize;
        let crc = u32::from_le_bytes(self.header[20..24].try_into().ok()?);
        let data = self.data.get(..len)?;
        // Include length and sequence in checksum; random/torn metadata must
        // never select an out-of-bounds slice or masquerade as a newer report.
        if len < 32 || &data[..8] != MAGIC || crc32::update(crc32::update(0, &self.header[8..20]), data) != crc { return None; }
        Some((sequence, data))
    }
    pub fn store(&mut self, sequence: u64, data: &[u8], mut flush: impl FnMut(usize, usize)) {
        assert!((32..=SIZE).contains(&data.len()) && &data[..8] == MAGIC);
        self.header[..8].fill(0);
        flush(self.header.as_ptr() as usize, 64);
        self.header[8..16].copy_from_slice(&sequence.to_le_bytes());
        self.header[16..20].copy_from_slice(&(data.len() as u32).to_le_bytes());
        self.data[..data.len()].copy_from_slice(data);
        let crc = crc32::update(crc32::update(0, &self.header[8..20]), data);
        self.header[20..24].copy_from_slice(&crc.to_le_bytes());
        flush(self as *const Self as usize, core::mem::size_of::<Self>());
        self.header[..8].copy_from_slice(b"IHVKEEP1");
        flush(self.header.as_ptr() as usize, 64);
    }
}
impl Default for Retained { fn default() -> Self { Self::new() } }

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn synthetic_faults_have_architectural_pcs() {
        let mut f = Frame::reset(0x10, mode::ABT);
        f.x[20] = 0x108;
        assert_eq!(fault_pc(&f, DATA, 0x13), 0x100);
        assert_eq!(fault_pc(&f, PREFETCH, 0x13), 0x104);
        f.spsr = mode::UND; f.x[22] = 0x202;
        assert_eq!(fault_pc(&f, UNDEFINED, 0x33), 0x200);
        assert_eq!(fault_pc(&f, UNDEFINED, 0x13), 0x1fe);
    }
    #[test]
    fn walkers_bound_bad_chains_and_label_guesses() {
        let mut out = std::vec::Vec::new();
        walk(0x100, 0x100, |a| match a { 0x100 => Some(0x110), 0x104 => Some(0x801), 0x110 => Some(0x100), 0x114 => Some(0x805), _ => None }, |v| v >= 0x800, |m,s,r| out.push((m,s,r)));
        assert_eq!(out, [(1,0x104,0x801), (2,0x104,0x801)]);
        let mut reads = 0;
        walk(u32::MAX-3, 0, |_| { reads+=1; Some(0) }, |_| false, |_,_,_| panic!());
        assert_eq!(reads, 1);
        out.clear();
        walk(0x100, 0x110, |a| match a { 0x104 => Some(0x120), 0x10c => Some(0x800), _ => None }, |_| true, |m,s,r| out.push((m,s,r)));
        assert_eq!(out, [(1,0x10c,0x800)]);
    }
    #[test]
    fn retained_reboot_corruption_and_interrupted_writes() {
        let mut b = [0; 64]; let mut w = Writer::new(&mut b, 1000, 42, 1, DATA);
        assert!(w.section(7, &[1,2,3,4])); assert!(!w.section(9, &[0;64]));
        let mut r = Retained::new(); assert!(r.load().is_none());
        r.store(17, w.bytes(), |_,_| {});
        assert_eq!(r.load(), Some((17, w.bytes())));
        r.header[8] ^= 1; assert!(r.load().is_none());
        for cut in 1..=2 {
            let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                let mut stage = 0;
                r.store(18, w.bytes(), |_,_| { stage += 1; if stage == cut { panic!("reset"); } });
            }));
            assert!(result.is_err()); assert!(r.load().is_none());
        }
        r.store(19, w.bytes(), |_,_| {}); r.data[35] ^= 1;
        assert!(r.load().is_none());
    }
}
