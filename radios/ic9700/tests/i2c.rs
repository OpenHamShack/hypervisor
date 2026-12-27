//! The fitted target inventory, including absence of a software-controlled
//! codec. See notes/ic9700-i2c-devices.md and the service schematic straps.
use ic9700::board::Board;
use rza1::Peers;

#[test]
fn only_the_settings_halves_and_rtc_acknowledge() {
    let mut board = Board::new(&[], 0, &[]);
    for ch in 0..4 {
        for addr in 0..128 {
            for read in [false, true] {
                let expected = match ch {
                    0 => (0x50..=0x53).contains(&addr),
                    1 => addr == 0x32,
                    _ => false,
                };
                let ack = if let Some(bus) = board.parts.i2c(ch) {
                    let ack = bus.start(0, addr, read);
                    bus.stop(0);
                    ack
                } else { false };
                assert_eq!(ack, expected, "RIIC{ch} address {addr:02x}, read={read}");
            }
        }
    }
}
