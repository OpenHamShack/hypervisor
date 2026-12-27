//! Bounded OUT snapshots, read from the DMA allocation after cache maintenance.
//! Arm and record are serialized by the USB/control-port owner (core 3).
use core::sync::atomic::{AtomicU8, AtomicU32, Ordering::{Acquire, Relaxed, Release}};
use crate::xhci::isoch::ISO_BYTES;

pub const TAP_PACKETS: usize = 8;
struct Packet {
    bytes: [AtomicU8; ISO_BYTES],
    len: AtomicU32,
    frame: AtomicU32,
    address: [AtomicU32; 2],
    endpoint: AtomicU32,
}
impl Packet {
    const NEW: Self = Self {
        bytes: [const { AtomicU8::new(0) }; ISO_BYTES],
        len: AtomicU32::new(0), frame: AtomicU32::new(0),
        address: [const { AtomicU32::new(0) }; 2], endpoint: AtomicU32::new(0),
    };
}
pub struct PacketTap {
    requested: AtomicU32,
    captured: AtomicU32,
    packets: [Packet; TAP_PACKETS],
}
impl Default for PacketTap { fn default() -> Self { Self::new() } }
impl PacketTap {
    pub const fn new() -> Self {
        Self { requested: AtomicU32::new(0), captured: AtomicU32::new(0),
            packets: [const { Packet::NEW }; TAP_PACKETS] }
    }
    pub fn arm(&self, count: u8) -> Result<(), &'static str> {
        if !(1..=TAP_PACKETS as u8).contains(&count) { return Err("use tap 1..8"); }
        self.requested.store(0, Release);
        self.captured.store(0, Release);
        self.requested.store(count as u32, Release);
        Ok(())
    }
    pub fn status(&self) -> (u32, u32) {
        (self.captured.load(Acquire), self.requested.load(Acquire))
    }
    pub fn pending(&self) -> bool { let (n, total) = self.status(); n < total }
    pub(crate) fn record(&self, bytes: &[u8], frame: u16, slot: u8, dci: u8) {
        let (n, total) = self.status();
        if n >= total { return; }
        let p = &self.packets[n as usize];
        let address = bytes.as_ptr() as u64;
        p.address[0].store(address as u32, Relaxed);
        p.address[1].store((address >> 32) as u32, Relaxed);
        p.len.store(bytes.len() as u32, Relaxed);
        p.frame.store(frame as u32, Relaxed);
        p.endpoint.store((slot as u32) << 8 | dci as u32, Relaxed);
        for (i, byte) in bytes.iter().enumerate() {
            p.bytes[i].store(unsafe { core::ptr::read_volatile(byte) }, Relaxed);
        }
        self.captured.store(n + 1, Release);
    }
    /// Zero-based packet index. Complete packets remain until the next arm.
    pub fn packet(&self, index: u8) -> Option<Snapshot> {
        if index as u32 >= self.captured.load(Acquire) { return None; }
        let p = &self.packets[index as usize];
        let mut s = Snapshot { bytes: [0; ISO_BYTES], len: p.len.load(Relaxed) as usize,
            frame: p.frame.load(Relaxed) as u16,
            address: p.address[0].load(Relaxed) as u64 | (p.address[1].load(Relaxed) as u64) << 32,
            endpoint: p.endpoint.load(Relaxed) };
        for (to, from) in s.bytes[..s.len].iter_mut().zip(&p.bytes) { *to = from.load(Relaxed); }
        Some(s)
    }
}
pub struct Snapshot {
    pub bytes: [u8; ISO_BYTES],
    pub len: usize,
    pub frame: u16,
    pub address: u64,
    pub endpoint: u32,
}
impl core::fmt::Display for Snapshot {
    fn fmt(&self, f: &mut core::fmt::Formatter) -> core::fmt::Result {
        write!(f, "slot={} dci={} frame={} dma={:016x} len={} hex=",
            self.endpoint >> 8, self.endpoint & 255, self.frame, self.address, self.len)?;
        for b in &self.bytes[..self.len] { write!(f, "{b:02x}")?; }
        Ok(())
    }
}
