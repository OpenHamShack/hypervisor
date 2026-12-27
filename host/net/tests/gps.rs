#![cfg(feature = "usb-gps")]
use bcm2710_net::{
    ctl,
    gps::{self, Clock, NETWORK_HOLD_US, Shared, Snapshot, Source},
};
fn fixed(now: u64) -> Snapshot {
    Snapshot {
        connected: true,
        fix: true,
        utc_us: Some(1_795_610_119_000_000),
        time_at_us: now,
        position_at_us: now,
        lat_e6: 51_500_000,
        lon_e6: -120_000,
        used: 8,
        ..Snapshot::EMPTY
    }
}
#[test]
fn clock_uses_gps_offline_and_fresh_network_answers_take_precedence() {
    let mut c = Clock::new();
    let mut s = fixed(0);
    assert!(c.gps(0, &Snapshot::EMPTY).is_none());
    assert_eq!(c.gps(0, &s), s.utc_us);
    assert_eq!(c.source, Some(Source::Gps));
    assert_eq!(
        c.gps(1_000_000, &s),
        None,
        "do not step the RTC every sentence"
    );
    c.network(2_000_000);
    assert_eq!(c.source, Some(Source::Network));
    s = fixed(3_000_000);
    assert_eq!(c.gps(3_000_000, &s), None);
    s = fixed(NETWORK_HOLD_US + 2_000_000);
    assert_eq!(c.gps(NETWORK_HOLD_US + 2_000_000, &s), s.utc_us);
    assert_eq!(c.source, Some(Source::Gps));
    s.fix = false;
    assert_eq!(c.gps(NETWORK_HOLD_US + 70_000_000, &s), None);
    c.network(NETWORK_HOLD_US + 71_000_000);
    assert_eq!(c.source, Some(Source::Network));
}
#[test]
fn snapshot_delivery_status_and_control_command() {
    let shared = Shared::new();
    let mut seen = 0;
    assert!(shared.take(&mut seen).is_none());
    assert!(shared.publish(fixed(0)));
    assert_eq!(shared.take(&mut seen).unwrap().used, 8);
    assert!(shared.take(&mut seen).is_none());
    assert_eq!(
        format!("{}", gps::Status(fixed(0))),
        "gps=fix sats=8 grid=IO91wm"
    );
    assert_eq!(
        format!(
            "{}",
            gps::Status(Snapshot {
                connected: true,
                ..Snapshot::EMPTY
            })
        ),
        "gps=nofix sats=0 grid=------"
    );
    assert_eq!(
        format!("{}", gps::Status(Snapshot::EMPTY)),
        "gps=none sats=0 grid=------"
    );
    assert_eq!(
        ctl::parse(b"gps status\r"),
        Ok(ctl::Cmd::Host("gps status"))
    );
    assert!(!ctl::writes(&ctl::parse(b"gps status").unwrap()));
    assert!(ctl::parse(b"gps status extra").is_err());
}

#[test]
fn remote_clock_status_requires_fresh_dated_fix() {
    let s = fixed(1_000_000);
    assert_eq!(format!("{}", gps::TimeStatus(s, 1_250_000)),
        "gps=fix sats=8 grid=IO91wm utc_us=1795610119250000 time_age_us=250000 fix_age_us=250000 time_sentence=RMC");
    for bad in [
        Snapshot { fix: false, ..s },
        Snapshot { connected: false, ..s },
        Snapshot { utc_us: None, ..s },
        Snapshot { time_at_us: 0, ..s },
        Snapshot { position_at_us: 0, ..s },
    ] {
        assert!(format!("{}", gps::TimeStatus(bad, 5_000_000)).ends_with(
            "utc_us=- time_age_us=- fix_age_us=- time_sentence=-"));
    }
    assert!(format!("{}", gps::TimeStatus(s, 6_000_000)).contains("utc_us=-"));
}

#[test]
fn serial_lines_cross_the_core_boundary_once_and_preserve_loss_of_fix() {
    use bcm2710_net::gps::{NMEA, raw};
    let mut seen = 0;
    NMEA.connected();
    NMEA.change(&mut seen);
    let mut parser = gps::Parser::new();
    let mut expected = Vec::new();
    for body in [
        "GPRMC,123519.00,A,5130.000,N,00007.200,W,0,0,251126,,,A",
        "GPRMC,123520.00,V,,,,,,,251126,,,N",
    ] {
        let line = format!("${body}*{:02X}\r\n", body.bytes().fold(0, |a, b| a ^ b));
        for byte in line.bytes() {
            if parser.byte(0, byte) {
                assert!(raw(parser.last.bytes()));
            }
        }
        expected.extend_from_slice(line.as_bytes());
    }
    for byte in b"$GPRMC,bad*00\r\n" {
        if parser.byte(0, *byte) {
            panic!("unchecked raw line");
        }
    }
    let mut bytes = [0; 512];
    let n = NMEA.receive(&mut bytes);
    assert_eq!(&bytes[..n], expected);
    assert_eq!(NMEA.receive(&mut bytes), 0);
    assert!(!parser.state.fix);
    assert!(raw(b"old receiver"));
    NMEA.disconnected();
    NMEA.connected();
    NMEA.change(&mut seen);
    assert_eq!(
        NMEA.receive(&mut bytes),
        0,
        "replug cannot replay old bytes"
    );
    NMEA.disconnected();
}
