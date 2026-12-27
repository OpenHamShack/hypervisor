#![cfg(feature = "snapshot")]
use hv_core::{
    mmio::{Ctx, testkit::Ram},
    snapshot::{Result, State, Write},
};
use ic705::board::Board;
use rza1::{map, spi::SpiTarget};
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

#[test]
fn subcpu_scack_partial_commands_pins_usb_and_board_deadlines_continue() {
    let mut a = Box::new(Board::new(&[], 1_700_000_000, &[&[0x52, 0x73, 0x19]]));
    let ns = 2_000_000_000;
    let mut ma = Ram::new(map::RAM_BASE, 4096);
    a.run_due(&Ctx { now_ns: ns }, &mut ma);
    a.parts.sub.set_request_line(false);
    for b in [0xfc, 0x01, 0xff] {
        a.parts.sub.cpu_byte(ns, b);
    }
    a.parts.enc.turn(ns, 1, 3);
    a.parts.ifdsp.select(ns, 0);
    for b in [0x12, 0x34] {
        a.parts.ifdsp.transfer(ns, b);
    }
    a.parts.flash.select(ns, 0);
    for b in [3, 0, 0] {
        a.parts.flash.transfer(ns, b);
    }
    a.civ_feed(&[0xfe, 0xfe]);
    let saved = encode(&a);
    let mut b = Box::new(Board::new(&[], 0, &[&[0x52, 0x73, 0x19]]));
    b.load(&mut &saved[..]).unwrap();
    assert_eq!(encode(&b), saved);
    // The binding is fresh, but the selected command/address is saved.
    assert_eq!(a.parts.flash.transfer(ns, 0), b.parts.flash.transfer(ns, 0));
    assert_eq!(b.parts.flash.transfer(ns, 0xff), 0x52);
    assert_eq!(a.parts.flash.transfer(ns, 0xff), 0x52);
    for byte in [0x03, 0xfe] {
        a.parts.sub.cpu_byte(ns, byte);
        b.parts.sub.cpu_byte(ns, byte);
    }
    for byte in [0x56, 0x78, 0xff, 0xff] {
        assert_eq!(
            a.parts.ifdsp.transfer(ns, byte),
            b.parts.ifdsp.transfer(ns, byte)
        );
    }
    let mut mb = Ram::new(map::RAM_BASE, 4096);
    mb.bytes.clone_from(&ma.bytes);
    for dt in [0, 5_000, 400_000, 925_000, 5_000_000, 100_000_000] {
        let ctx = Ctx { now_ns: ns + dt };
        a.run_due(&ctx, &mut ma);
        b.run_due(&ctx, &mut mb);
        assert_eq!(a.next_event_ns(), b.next_event_ns());
        assert_eq!(a.irq_line(), b.irq_line());
    }
    assert_eq!(encode(&a), encode(&b));
    assert_eq!(ma.bytes, mb.bytes);
    a.snapshot_ready().unwrap();
    a.parts.sub.key(ns, 3, true);
    assert!(a.snapshot_ready().is_err());
    for n in [0, 4, saved.len() - 1] {
        assert!(b.load(&mut &saved[..n]).is_err());
    }
}
