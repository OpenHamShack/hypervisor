#![cfg(feature = "snapshot")]
use hv_core::{
    mmio::{Ctx, GuestMem, testkit::Ram},
    snapshot::{Result, State, Write},
};
use ic7300::board::Board;
use rza1::map;
struct Bytes(Vec<u8>);
impl Write for Bytes {
    fn bytes(&mut self, b: &[u8]) -> Result<()> {
        self.0.extend_from_slice(b);
        Ok(())
    }
}
fn encode(b: &Board) -> Vec<u8> {
    let mut w = Bytes(vec![]);
    b.save(&mut w).unwrap();
    w.0
}
fn write(b: &mut Board, m: &mut dyn GuestMem, ns: u64, a: u32, size: u8, v: u32) {
    assert!(b.write(&Ctx { now_ns: ns }, a, size, v, m).is_some());
}

#[test]
fn restore_in_flight_links_interrupts_dma_and_partial_panel_frames() {
    let mut a = Box::new(Board::new(&[], 1700000000, &[]));
    let mut m = Ram::new(map::RAM_BASE, 4096);
    let ns = 1_000_000;
    m.write(map::RAM_BASE, &[0x5a; 16]).unwrap();
    // An OSTM deadline, enabled GIC, queued line bytes and a half-received
    // sub-CPU command. No firmware-derived data or main-image shortcuts.
    write(&mut a, &mut m, ns, map::OSTM0_BASE, 4, 32000);
    write(&mut a, &mut m, ns, map::OSTM0_BASE + 0x14, 1, 1);
    write(&mut a, &mut m, ns, map::GIC_DIST_BASE, 4, 1);
    a.parts.fp.cpu_write(ns, 0xfe);
    a.parts.fp.cpu_write(ns, 0xf0);
    a.parts.dsp.cpu_write(ns, 0xe0);
    a.parts.dsp.cpu_write(ns, 0);
    a.civ_feed(&[0xfe, 0xfe]);
    // DMAC armed, not serviced yet: N0 source/destination/length.
    for (off, v) in [
        (0, map::RAM_BASE),
        (4, map::RAM_BASE + 64),
        (8, 16),
        (0x28, 1),
    ] {
        write(&mut a, &mut m, ns, map::DMAC_BASE + off, 4, v);
    }
    let saved = encode(&a);
    let mut b = Box::new(Board::new(&[], 0, &[]));
    let mut r = &saved[..];
    b.load(&mut r).unwrap();
    assert!(r.is_empty());
    assert_eq!(encode(&b), saved);
    let mut mb = Ram::new(map::RAM_BASE, 4096);
    mb.bytes.clone_from(&m.bytes);
    for t in [
        ns,
        ns + 1000,
        ns + 1_000_000,
        ns + 2_000_000,
        ns + 20_000_000,
    ] {
        let ctx = Ctx { now_ns: t };
        a.run_due(&ctx, &mut m);
        b.run_due(&ctx, &mut mb);
        assert_eq!(a.next_event_ns(), b.next_event_ns());
        assert_eq!(a.irq_line(), b.irq_line());
        for addr in [
            map::OSTM0_BASE + 4,
            map::SCIF0_BASE + 0x10,
            map::GIC_CPU_BASE + 0x18,
        ] {
            assert_eq!(
                a.read(&ctx, addr, 4, &mut m),
                b.read(&ctx, addr, 4, &mut mb)
            );
        }
    }
    assert_eq!(encode(&a), encode(&b));
    let mut ra = [0; 128];
    let mut rb = [0; 128];
    m.read(map::RAM_BASE, &mut ra).unwrap();
    mb.read(map::RAM_BASE, &mut rb).unwrap();
    assert_eq!(ra, rb);
    assert_eq!(&ra[64..80], &[0x5a; 16]);
    // Every root model rejects a new version before consuming fields.
    let mut bad = saved.clone();
    bad[0] ^= 1;
    assert!(b.load(&mut &bad[..]).is_err());
    for n in [0, 4, 100, saved.len() - 1] {
        assert!(b.load(&mut &saved[..n]).is_err());
    }
}
