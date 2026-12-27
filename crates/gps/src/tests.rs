extern crate std;
use super::*;
use std::{format, string::String};
fn sentence(body: &str) -> String {
    format!("${body}*{:02X}\r\n", body.bytes().fold(0, |a, b| a ^ b))
}
fn feed(p: &mut Parser, t: u64, body: &str) {
    let accepted = p.accepted;
    for b in sentence(body).bytes() {
        p.byte(t, b);
    }
    assert_eq!(p.accepted, accepted + 1, "{body}");
}
const RMC: &str = "GPRMC,123519.25,A,4807.038,N,01131.000,E,22.4,84.4,251126,,,A";
const GGA: &str = "GPGGA,123519.25,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,";
#[test]
fn fragments_checksums_and_garbage_cannot_create_a_fix() {
    let mut p = Parser::new();
    p.connect();
    for b in b"noise\0\xff$broken\n$GPRMC,123*00\r\n" {
        p.byte(0, *b);
    }
    assert!(!p.state.fix);
    let line = sentence(RMC);
    let split = line.len() / 2;
    for b in line[..split].bytes() {
        p.byte(20, b);
    }
    assert_eq!(p.accepted, 0);
    for b in line[split..].bytes() {
        p.byte(20, b);
    }
    assert_eq!(p.accepted, 1);
    assert!(p.state.fix);
    for b in sentence("GPXXX,1,2,3").bytes() {
        assert!(!p.byte(21, b));
    }
    let good = p.state.lat_e6;
    let mut bad = sentence(RMC).into_bytes();
    bad[20] ^= 1;
    for b in bad {
        p.byte(22, b);
    }
    assert_eq!(p.accepted, 1);
    assert_eq!(p.state.lat_e6, good);
    for _ in 0..1000 {
        p.byte(23, b'$');
        for _ in 0..150 {
            p.byte(23, b'X');
        }
    }
    feed(&mut p, 24, GGA);
    assert_eq!(p.accepted, 2);
}
#[test]
fn receiver_fields_and_satellite_signal_strength_are_live() {
    let mut p = Parser::new();
    feed(&mut p, 10, RMC);
    feed(&mut p, 11, GGA);
    feed(
        &mut p,
        12,
        "GPGSA,A,3,04,05,09,12,24,25,29,31,,,,,1.8,0.9,1.2",
    );
    feed(
        &mut p,
        13,
        "GPGSV,2,1,08,04,77,123,47,05,33,300,38,09,10,022,,12,40,100,41",
    );
    feed(
        &mut p,
        14,
        "GPGSV,2,2,08,24,20,030,30,25,15,200,29,29,05,040,20,31,60,080,48",
    );
    feed(&mut p, 15, "GPVTG,84.40,T,,M,22.40,N,41.49,K,A");
    let s = p.state;
    assert_eq!((s.lat_e6, s.lon_e6), (48_117_300, 11_516_667));
    assert_eq!((s.altitude_mm, s.hdop_centi), (Some(545400), Some(90)));
    assert_eq!(
        (s.speed_milliknots, s.course_centi),
        (Some(22400), Some(8440))
    );
    assert_eq!((s.used, s.in_view), (8, 8));
    let sat = s.satellites.iter().find(|s| s.id == 4).unwrap();
    assert!(sat.used);
    assert_eq!(
        (sat.elevation, sat.azimuth, sat.snr),
        (Some(77), Some(123), Some(47))
    );
    assert_eq!(s.satellites.iter().find(|s| s.id == 9).unwrap().snr, None);
    assert_eq!(s.utc_us, Some(1_795_610_119_250_000));
    let mut raw = [0; BATCH];
    let n = s.batch(16, &mut raw);
    assert!(
        core::str::from_utf8(&raw[..n])
            .unwrap()
            .contains("77,123,47")
    );
    assert_eq!(s.batch(5_000_015, &mut raw), 0);
}
#[test]
fn loss_reacquisition_disconnect_and_silence() {
    let mut p = Parser::new();
    p.connect();
    assert!(p.state.connected);
    assert!(!p.state.fix);
    feed(&mut p, 0, RMC);
    assert!(p.state.fresh_fix(0));
    assert!(p.state.time(0).is_some());
    feed(&mut p, 1, "GPRMC,123520.00,V,,,,,,,251126,,,N");
    assert!(!p.state.fix);
    assert_eq!(p.state.time(1), None);
    feed(&mut p, 2, GGA);
    assert!(p.state.fix);
    assert_eq!(p.state.time(2), None);
    feed(&mut p, 3, RMC);
    assert!(!p.expire(5_000_002));
    assert!(p.expire(5_000_003));
    assert!(!p.state.fix);
    assert_eq!(p.state.time(5_000_003), None);
    feed(&mut p, 6_000_000, RMC);
    assert!(p.state.fix);
    feed(&mut p, 6_000_001, "GPGGA,123521.00,,,,,0,00,99.9,,M,,M,,");
    assert!(!p.state.fix);
    feed(&mut p, 6_000_002, RMC);
    feed(&mut p, 6_000_003, "GPGSA,A,1,,,,,,,,,,,,,99.9,99.9,99.9");
    assert!(!p.state.fix);
    p.disconnect();
    assert!(!p.state.connected);
    assert_eq!(p.state.sentences[0].bytes(), b"");
}
#[test]
fn hemispheres_dates_boundaries_and_invalid_fields() {
    assert_eq!(grid(51_500_000, -120_000), Some(*b"IO91wm"));
    assert_eq!(grid(0, 0), Some(*b"JJ00aa"));
    assert_eq!(grid(-90_000_000, -180_000_000), Some(*b"AA00aa"));
    assert_eq!(grid(90_000_000, 180_000_000), Some(*b"RR99xx"));
    assert_eq!(grid(91_000_000, 0), None);
    let mut p = Parser::new();
    feed(
        &mut p,
        0,
        "GNRMC,235959.00,A,3352.128,S,15112.558,E,0.0,0.0,290224,,,A",
    );
    assert_eq!((p.state.lat_e6, p.state.lon_e6), (-33_868_800, 151_209_300));
    assert_eq!(p.state.utc_us, Some(1_709_251_199_000_000));
    for body in [
        RMC.replace("251126", "310226"),
        RMC.replace("4807.038", "4867.038"),
        RMC.replace("123519.25", "246000"),
        RMC.replace("123519.25", "12"),
        RMC.replace("4807.038", "07.038"),
        RMC.replace(",N,", ",Q,"),
    ] {
        let count = p.accepted;
        for b in sentence(&body).bytes() {
            p.byte(1, b);
        }
        assert_eq!(p.accepted, count, "{body}");
    }
}

#[test]
fn a_shorter_satellite_cycle_does_not_replay_old_gsv_pages() {
    let mut p = Parser::new();
    feed(
        &mut p,
        0,
        "GPGSV,2,1,05,01,70,100,48,02,45,270,39,03,10,100,20,04,20,100,30",
    );
    feed(&mut p, 0, "GPGSV,2,2,05,05,70,100,48");
    feed(&mut p, 1, "GPGSV,1,1,01,01,70,100,48");
    let mut raw = [0; BATCH];
    let n = p.state.batch(1, &mut raw);
    let text = core::str::from_utf8(&raw[..n]).unwrap();
    assert_eq!(text.matches("GPGSV").count(), 1);
    assert!(!text.contains("GPGSV,2,2"));
}
