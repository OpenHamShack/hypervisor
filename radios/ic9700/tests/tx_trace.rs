//! Synthetic device transactions; no private firmware or physical endpoints.
#![cfg(feature = "tx-trace")]
use ic9700::{cpld::Cpld, fpga::Fpga};

fn latch(c: &mut Cpld, select: u8, bits: u8, value: u32) {
    c.write(14, select);
    for n in (0..bits).rev() {
        c.serial.pin(12, false);
        c.serial.pin(13, value & (1 << n) != 0);
        c.serial.pin(12, true);
    }
    c.serial.pin(15, false);
    c.serial.pin(15, true);
}

#[test]
fn emulated_front_outputs_and_power_dacs_receive_requested_values() {
    let mut c = Cpld::new();
    latch(&mut c, 1, 16, 0xa5a5);
    latch(&mut c, 2, 8, 0x81);
    latch(&mut c, 4, 12, 0xe73); // reversed channel 7, zero-based 6
    latch(&mut c, 4, 12, 0x1b6); // reversed channel 8, zero-based 7
    assert_eq!((c.serial.control16, c.serial.control8), (0xa5a5, 0x81));
    assert_eq!((c.serial.levels[6], c.serial.levels[7]), (0x73, 0xb6));
    c.trace_send = true;
    assert_eq!(c.read(4, false) & 2, 2);
    c.trace_send = false;
    assert_eq!(c.read(4, false) & 2, 0);
}

#[test]
fn common_bank_and_tx_bits_survive_byte_and_word_stores() {
    let mut f = Fpga::new("3.27");
    f.write(0x600, 0x12345678);
    f.write_sized(0x601, 1, 0xab);
    f.write(0x704, 0x87654321);
    f.write(0x404, 1 << 15);
    f.write(0x400, 1 << 23);
    assert_eq!(f.read(0x600, 4), 0x1234ab78);
    assert_eq!(f.read(0x704, 4), 0x87654321);
    assert_eq!(f.read(0x404, 4), 1 << 15);
    assert_eq!(f.read(0x400, 4), 1 << 23);
    // The write lands in every build; the observer counts it too (the two
    // +600 stores, one +704 store, and one TX bit each at +404/+400).
    for (kind, count) in [(tx_guard::GuestTxKind::FpgaCommon, 2), (tx_guard::GuestTxKind::FpgaPower, 1),
                 (tx_guard::GuestTxKind::FpgaBand, 1), (tx_guard::GuestTxKind::FpgaReceiver, 1)] {
        assert_eq!(f.tx.count(kind), count);
    }
}

#[test]
fn partial_sub_frames_preserve_all_tx_fields_and_unkey() {
    let mut sub = ic9700::subcpu::SubCpu::new("100E00", "210E00");
    for frame in [&[0xfc, 5, 1, 0x21, 0xfe][..], &[0xfc, 12, 0x11, 0xfe]] {
        sub.request(1, false);
        for &b in frame { sub.cpu_byte(b); }
        sub.request(2, true);
    }
    assert_eq!((sub.control[5], sub.control[6], sub.control[12]), (1, 0x21, 0x11));
    sub.request(3, false);
    for b in [0xfc, 5, 0, 0x20, 0xfe] { sub.cpu_byte(b); }
    sub.request(4, true);
    assert_eq!((sub.control[5], sub.control[6]), (0, 0x20));
}

#[test]
fn trace_ingress_is_narrow_and_normal_ingress_now_admits_ptt() {
    let mut board = Box::new(ic9700::board::Board::new(&[], 0, &[]));
    let original = board.civ_room();
    let frame = [0xfe, 0xfe, 0xa2, 0xe0, 0x1c, 0, 1, 0xfd];
    // Phase 1 removed the ingress gate: a normal CI-V PTT frame is admitted
    // to the firmware like any other, consuming input room.
    assert_eq!(board.civ_feed(&frame), frame.len());
    let after_feed = board.civ_room();
    assert!(after_feed < original, "the PTT frame is admitted now");
    // trace_civ stays a narrow standalone path: only specific command bodies.
    assert!(board.trace_civ(&[0x1c, 0, 1]));
    assert!(board.civ_room() < after_feed);
    assert!(!board.trace_civ(&[0x1c, 1, 1]));
    assert!(!board.trace_civ(&[0x14, 0x0a, 2, 0x56]));
    assert!(!board.trace_civ(&[0x1a, 5, 0, 0, 1]));
}
