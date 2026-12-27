#![cfg(feature = "usb-gps")]
use hv_core::mmio::{Ctx, GuestMem, testkit::Ram};
use ic9700::{
    board::Board,
    gps::{DATA_FUNCTION, DATA_SCIF, GPS_WEATHER},
};
use rza1::map;
const UART: u32 = map::SCIF0_BASE + DATA_SCIF as u32 * map::SCIF_STRIDE;
fn at(t: u64) -> Ctx {
    Ctx { now_ns: t }
}
fn read(b: &mut Board, m: &mut Ram, t: u64, reg: u32) -> u32 {
    b.read(&at(t), UART + reg, 2, m).unwrap().0
}
fn drain(b: &mut Board, m: &mut Ram, t: &mut u64, until: u64) -> Vec<u8> {
    let mut out = Vec::new();
    let mut events = 0;
    while *t < until {
        *t = b.next_event_ns().unwrap_or(until).min(until).max(*t);
        b.run_due(&at(*t), m);
        while read(b, m, *t, 0x1c) & 0x1f != 0 {
            out.push(read(b, m, *t, 0x14) as u8);
        }
        events += 1;
        assert!(events < 100000, "stalled UART spun its timer");
    }
    out
}
fn sample() -> (gps::Snapshot, Vec<u8>) {
    let mut p = gps::Parser::new();
    let mut raw = Vec::new();
    for body in [
        "GPRMC,123519.00,A,5130.000,N,00007.200,W,0,0,251126,,,A",
        "GPGGA,123519.00,5130.000,N,00007.200,W,1,08,0.8,123.4,M,45.0,M,,",
        "GPGSV,1,1,02,07,70,100,48,12,45,270,39",
    ] {
        let line = format!("${body}*{:02X}\r\n", body.bytes().fold(0, |a, b| a ^ b));
        for b in line.bytes() {
            p.byte(0, b);
            raw.push(b);
        }
    }
    (p.state, raw)
}
#[test]
fn data_jack_gets_nmea_at_the_menu_baud_only_for_gps_weather() {
    for (cks, brr) in [(0, 207), (1, 103)] {
        let mut b = Board::new(&[], 0, &[]);
        let mut m = Ram::new(map::RAM_BASE, 0x500000);
        let mut t = 0;
        m.write(DATA_FUNCTION, &[GPS_WEATHER]).unwrap();
        b.write(&at(0), UART, 2, cks, &mut m).unwrap();
        b.write(&at(0), UART + 4, 1, brr, &mut m).unwrap();
        b.write(&at(0), UART + 8, 2, 0x50, &mut m).unwrap();
        let (s, raw) = sample();
        b.set_gps(0, 0, s);
        assert_eq!(b.gps_feed(&at(t), &mut m, &raw), raw.len());
        let received = drain(&mut b, &mut m, &mut t, 900_000_000);
        assert_eq!(received, raw, "SCIF5 bytes and checksums survive pacing");
        assert_eq!(read(&mut b, &mut m, t, 0x24) & 1, 0, "no overrun");
        let until = t + 1_100_000_000;
        assert!(
            drain(&mut b, &mut m, &mut t, until).is_empty(),
            "do not replay an old fix"
        );
        for function in [0, 1, 2, 4] {
            m.write(DATA_FUNCTION, &[function]).unwrap();
            b.gps_feed(&at(t), &mut m, &raw);
            let until = t + 1_100_000_000;
            assert!(drain(&mut b, &mut m, &mut t, until).is_empty());
        }
        m.write(DATA_FUNCTION, &[GPS_WEATHER]).unwrap();
        let mut p = gps::Parser::new();
        let body = "GPRMC,123520.00,V,,,,,,,251126,,,N";
        let nofix = format!("${body}*{:02X}\r\n", body.bytes().fold(0, |a, b| a ^ b));
        for byte in nofix.bytes() {
            p.byte(0, byte);
        }
        assert!(p.state.connected && !p.state.fix);
        b.set_gps(t, 0, p.state);
        b.gps_feed(&at(t), &mut m, nofix.as_bytes());
        let until = t + 900_000_000;
        assert_eq!(
            drain(&mut b, &mut m, &mut t, until),
            nofix.as_bytes(),
            "raw no-fix data also reaches the firmware"
        );
        b.set_gps(t, 0, gps::Snapshot::EMPTY);
        let until = t + 1_100_000_000;
        assert!(drain(&mut b, &mut m, &mut t, until).is_empty());
    }
}
