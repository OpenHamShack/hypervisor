#![cfg(feature = "fpga-trace")]
use std::cell::RefCell;
use hv_core::mmio::{Ctx, testkit::Ram};
use ic9700::{board::{Board, CS2_BASE}, control_trace};
use rza1::{map, spi::SpiTarget};
thread_local! { static EVENTS: RefCell<Vec<(String, Vec<u8>)>> = const { RefCell::new(Vec::new()) }; }

#[test]
fn capture_keeps_every_select_latch_and_request_before_tx_masking() {
    control_trace::install(|kind, bytes| EVENTS.with(|e| e.borrow_mut().push((kind.into(), bytes.into()))));
    let mut b = Board::new(&[], 0, &[]);
    let mut ram = Ram::new(0, 0);
    let mut write = |addr, size, value| { b.write(&Ctx { now_ns: 123 }, addr, size, value, &mut ram); };
    write(CS2_BASE + 14, 1, 1);
    write(map::GPIO_BASE + 0x328, 2, 0);
    // Two distinct synthetic requests on one select: a summary would lose one.
    for value in [0x1258, 0x2487] {
        for bit in (0..16).rev() {
            write(map::GPIO_BASE + 0x128, 4, 0x30000000 | (((value >> bit) & 1) << 13));
            write(map::GPIO_BASE + 0x128, 4, 0x10001000);
        }
        write(map::GPIO_BASE + 0x128, 4, 0x80000000);
        write(map::GPIO_BASE + 0x128, 4, 0x80008000);
    }
    b.parts.sub.request(0, false);
    for byte in [0xfc, 5, 1, 0xfe] { b.parts.sub.cpu_byte(byte); }
    b.parts.sub.request(0, true);
    b.parts.dsp.set_reset(false);
    for byte in [3, 0, 1, 0xff] { b.parts.dsp.transfer(0, byte); }
    let e = EVENTS.with(|e| e.borrow().clone());
    let mut expected: Vec<(String, Vec<u8>)> = vec![
        ("select".into(), vec![1]),
        ("serial".into(), vec![1, 16, 0, 0x58, 0x12, 0, 0]),
        ("serial".into(), vec![1, 16, 0, 0x87, 0x24, 0, 0]),
    ];
    #[cfg(feature = "subcpu-trace")]
    expected.push(("sub-raw".into(), vec![0xfc, 5, 1, 0xfe]));
    expected.extend([
        ("sub".into(), vec![0xfc, 5, 1]),
        ("dsp".into(), vec![0, 1]),
    ]);
    assert_eq!(e, expected);
    assert_eq!(b.parts.sub.control[5] & 1, 0);
    assert_eq!(b.parts.cpld.serial.control16, 0);
}
