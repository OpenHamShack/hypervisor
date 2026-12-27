//! Firmware-free driver contract: all device setup uses MMIO, never model fields.
#![cfg(feature = "ether-wire")]
use hv_core::mmio::{Ctx, Device, GuestMem, Io, testkit::{Irqs, Ram}};
use rza1::ether::Ether;
#[cfg(not(feature = "snapshot"))]
use rza1::ether::RxResult;
const BASE: u32 = 0x2080_0000;
const RX: u32 = BASE + 0x100;
const DATA: u32 = BASE + 0x2000;
const ACTIVE: u32 = 1 << 31;
const END: u32 = 1 << 30;
const WHOLE: u32 = 3 << 28;
const FR: u32 = 1 << 18;
const RDE: u32 = 1 << 17;
struct Ring {
    ether: Ether,
    mem: Ram,
    irq: Irqs,
    count: u32,
    capacity: u32,
    stock: bool,
}
impl Ring {
    fn new(count: u32, stock: bool) -> Self {
        let mut r = Self { ether: Ether::new(359), mem: Ram::new(BASE, 1 << 20),
            irq: Irqs::default(), count, capacity: if stock { 1600 } else { 1536 }, stock };
        r.configure();
        r
    }
    fn put(&mut self, at: u32, v: u32) { self.mem.write(at, &v.to_le_bytes()).unwrap(); }
    fn word(&mut self, at: u32) -> u32 {
        let mut b = [0; 4]; self.mem.read(at, &mut b).unwrap(); u32::from_le_bytes(b)
    }
    fn w(&mut self, offset: u32, v: u32) {
        self.ether.write(&Ctx::default(), offset, 4, v);
        self.ether.update(&Ctx::default(), &mut Io { mem: &mut self.mem, irq: &mut self.irq });
    }
    fn r(&mut self, offset: u32) -> u32 { self.ether.read(&Ctx::default(), offset, 4) }
    fn owned(&self, k: u32) -> u32 { ACTIVE | if k == self.count - 1 { END } else { 0 } }
    fn rearm(&mut self, k: u32) {
        self.put(RX + 16*k + 4, self.capacity << 16);
        self.put(RX + 16*k, self.owned(k));
    }
    fn configure(&mut self) {
        self.w(0x500, 0);
        self.w(0x400, 3);
        assert_eq!((self.r(0x400), self.r(0x410), self.r(0x408)), (0, 0, 0));
        for k in 0..self.count {
            self.rearm(k);
            if self.stock { self.put(RX + 16*k, self.owned(k) | WHOLE); }
            self.put(RX + 16*k + 8, DATA + self.capacity*k);
            // Stock uses this word for its software walk. OHS leaves it zero;
            // DMA walks EDMR.DL strides and RDLE, not a next-pointer chain.
            self.put(RX + 16*k + 12, if self.stock { RX + 16*((k+1)%self.count) } else { 0 });
        }
        for (o, v) in [(0x000, 3), (0x400, 0x40), (0x030, RX), (0x034, RX),
            (0x038, RX+16*(self.count-1)), (0x03c, 1), (0x438, 0x80),
            (0x450, 0x70f), (0x458, 1), (0x460, 0), (0x4e4, 0),
            (0x508, 1518), (0x5c0, 0x0212_3456), (0x5c8, 0x789a),
            (0x430, FR | RDE), (0x428, 0xff3f_009f), (0x500, 0x62), (0x410, 1)] {
            self.w(o, v);
        }
    }
    fn feed(&mut self, frame: &[u8]) -> bool {
        self.ether.receive_frame(frame, &mut Io { mem: &mut self.mem, irq: &mut self.irq })
    }
}
#[test]
fn stock_and_ohs_rings_deliver_crc_free_frames_through_wrap() {
    for (count, stock) in [(50, true), (8, false), (320, false)] {
        let mut r = Ring::new(count, stock);
        for i in 0..count + 3 {
            let k = i % count;
            let n = [42, 54, 1514][i as usize % 3];
            let mut frame = vec![0x5a; n];
            frame[..6].fill(0xff);
            let mut sentinel = vec![0xa5; r.capacity as usize];
            r.mem.write(DATA+r.capacity*k, &sentinel).unwrap();
            // Old RFS bits cannot poison a good completion on reuse.
            if i >= count { r.put(RX+16*k, r.owned(k) | 0x0a1f_0000); }
            assert!(r.feed(&frame), "count={count} i={i}");
            let status = r.word(RX+16*k);
            assert_eq!(status, WHOLE | (r.owned(k) & END));
            assert_eq!(r.word(RX+16*k+4), r.capacity << 16 | n.max(60) as u32);
            r.mem.read(DATA+r.capacity*k, &mut sentinel).unwrap();
            assert_eq!(&sentinel[..n], &frame);
            assert!(sentinel[n..n.max(60)].iter().all(|&b| b == 0));
            assert!(sentinel[n.max(60)..].iter().all(|&b| b == 0xa5), "CRC must not enter RAM");
            assert_eq!(r.r(0x034), RX+16*((k+1)%count));
            assert_eq!(r.r(0x038), RX+16*k);
            assert_eq!(r.r(0x410), 1);
            assert!(r.irq.high(359));
            r.rearm(k);
            r.w(0x428, FR);
            assert!(!r.irq.high(359));
        }
    }
}
#[test]
fn full_ring_stops_at_cpu_ownership_and_restarts_after_refill() {
    let mut r = Ring::new(8, false);
    let frame = [0xff; 60];
    for _ in 0..8 { assert!(r.feed(&frame)); }
    assert_eq!(r.r(0x410), 0, "RNC prefetch must detect the full ring now");
    assert_ne!(r.r(0x428) & RDE, 0);
    let before = r.word(RX);
    assert!(!r.feed(&frame));
    assert_eq!(r.word(RX), before);
    #[cfg(not(feature = "snapshot"))]
    assert_eq!(r.ether.last_rx.result, RxResult::DmaStopped);
    // Rearming against a CPU-owned descriptor must keep reception stopped.
    r.w(0x410, 1);
    assert_eq!(r.r(0x410), 0);
    r.rearm(0);
    r.w(0x428, FR | RDE);
    r.w(0x410, 1);
    assert!(r.feed(&frame));
    assert_eq!(r.r(0x034), RX+16);
}
#[test]
fn reset_or_disabled_mac_never_forces_frames_into_the_guest() {
    let mut r = Ring::new(8, false);
    let frame = [0xff; 60];
    r.w(0x500, 0);
    assert!(!r.feed(&frame));
    #[cfg(not(feature = "snapshot"))]
    assert_eq!(r.ether.last_rx.result, RxResult::MacDisabled);
    r.w(0x400, 3);
    assert_eq!((r.r(0x458), r.r(0x410), r.r(0x034), r.r(0x030)), (0, 0, 0, RX));
    assert!(!r.feed(&frame));
    #[cfg(not(feature = "snapshot"))]
    {
        let d = r.ether.last_rx;
        assert_eq!((d.rmcr, d.edrrr, d.ecmr, d.rdfar), (0, 0, 0, 0));
        assert_eq!(d.descriptor, None);
    }
    r.configure();
    // One-frame mode clears RR even with an owned next descriptor.
    r.w(0x458, 0);
    assert!(r.feed(&frame));
    assert_eq!(r.r(0x410), 0);
    r.w(0x410, 1);
    assert!(r.feed(&frame));
}
