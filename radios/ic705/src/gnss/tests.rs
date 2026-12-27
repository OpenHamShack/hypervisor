use super::*;

const BOOT: &[&str] = &[
    "GSTP",
    "GVI",
    "GSOP 1 1000 0",
    "GSBA 1",
    "BSSL 0x000040EF",
    "ABPT 60",
    "ABUP 1",
    "AEPS 1",
    "PSPM 0x1",
    "GNS 0x09",
    "GSP",
];
const UNIX: i64 = 1_795_564_799; // 2026-11-24 23:59:59 UTC

fn command(g: &mut Gnss, now: u64, text: &str) {
    for b in [b"@".as_slice(), text.as_bytes(), b"\r\n"].concat() {
        g.cpu_byte(now, b);
    }
}

fn drain(g: &mut Gnss, now: u64) -> String {
    String::from_utf8(std::iter::from_fn(|| g.take(now)).collect()).unwrap()
}

fn fixed() -> Gnss {
    let mut g = Gnss::new();
    g.set_position(0, Position::parse("48.117300,11.516667"));
    command(&mut g, 0, "GSP");
    assert_eq!(drain(&mut g, REPLY_NS), "[GSP] Done\r\n");
    g
}

fn sentences(batch: &str) -> Vec<Vec<&str>> {
    assert!(batch.ends_with("\r\n"));
    batch
        .split_terminator("\r\n")
        .map(|line| {
            assert!(line.len() + 2 <= 82, "NMEA maximum line length");
            let (body, checksum) = line.strip_prefix('$').unwrap().split_once('*').unwrap();
            let expected = body.bytes().fold(0, |a, b| a ^ b);
            assert_eq!(checksum.len(), 2);
            assert_eq!(u8::from_str_radix(checksum, 16).unwrap(), expected);
            body.split(',').collect()
        })
        .collect()
}

#[test]
fn boot_and_shutdown_answer_without_a_fix_or_periodic_wakeups() {
    let mut g = Gnss::new();
    for text in BOOT.iter().copied().chain(["GSTP", "BUP"]) {
        command(&mut g, 0, text);
        assert_eq!(g.next_event_ns(true), Some(REPLY_NS));
        assert_eq!(g.next_event_ns(false), None);
        assert_eq!(g.take(REPLY_NS - 1), None);
        let word = text.split(' ').next().unwrap();
        assert_eq!(drain(&mut g, REPLY_NS), format!("[{word}] Done\r\n"));
        g.step(100 * SECOND, UNIX);
        assert_eq!(g.take(100 * SECOND), None);
        assert_eq!(g.next_event_ns(true), None);
    }
    assert_eq!(g.commands, 13);
}

#[test]
fn boot_commands_can_be_queued_and_lines_recover_from_overflow() {
    let mut g = Gnss::new();
    for text in BOOT {
        command(&mut g, 0, text);
    }
    let want: String = BOOT
        .iter()
        .map(|s| format!("[{}] Done\r\n", s.split(' ').next().unwrap()))
        .collect();
    assert_eq!(drain(&mut g, REPLY_NS), want);
    assert_eq!(g.reply_overflows, 0);
    for _ in 0..100 {
        command(&mut g, 0, "GVI");
    }
    let replies = drain(&mut g, REPLY_NS);
    assert!(g.reply_overflows > 0);
    assert_eq!(replies, "[GVI] Done\r\n".repeat(replies.len() / 12));
    for b in b"@GSP"
        .iter()
        .copied()
        .chain(std::iter::repeat_n(b' ', 64))
        .chain([b'\n'])
    {
        g.cpu_byte(0, b);
    }
    assert_eq!(drain(&mut g, REPLY_NS), "");
    command(&mut g, 0, "GSTP");
    assert_eq!(drain(&mut g, REPLY_NS), "[GSTP] Done\r\n");
}

#[test]
fn fix_format_checksums_and_one_batch_each_second() {
    let mut g = fixed();
    g.step(SECOND - 1, UNIX);
    assert_eq!(g.take(SECOND - 1), None);
    assert_eq!(g.next_event_ns(true), Some(SECOND));
    g.step(SECOND, UNIX);
    let got = drain(&mut g, SECOND);
    assert_eq!(
        got,
        concat!(
            "$GPGGA,235959.00,4807.0380,N,01131.0000,E,1,04,1.0,0.0,M,0.0,M,,*5A\r\n",
            "$GPGSA,A,3,01,02,03,04,,,,,,,,,1.0,1.0,1.0*37\r\n",
            "$GPRMC,235959.00,A,4807.0380,N,01131.0000,E,0.0,0.0,241126,,,A*5F\r\n",
        )
    );
    let fields = sentences(&got);
    assert_eq!(fields.len(), 3);
    assert_eq!(fields[1].len(), 18, "twelve satellite slots and three DOPs");
    for n in 2..=4 {
        g.step(n * SECOND - 1, UNIX + n as i64 - 1);
        assert_eq!(g.take(n * SECOND - 1), None);
        g.step(n * SECOND, UNIX + n as i64 - 1);
        let batch = drain(&mut g, n * SECOND);
        let fields = sentences(&batch);
        assert_eq!(fields.len(), 3);
        assert_eq!(fields[0][1], format!("00000{}.00", n - 2));
        assert_eq!(fields[2][9], "251126");
        assert_eq!(g.next_event_ns(true), Some((n + 1) * SECOND));
    }
}

#[test]
fn stop_backup_restart_and_later_position() {
    for stop in ["GSTP", "BUP"] {
        let mut g = fixed();
        g.step(SECOND, UNIX); // An unstarted batch can be discarded.
        command(&mut g, SECOND, stop);
        assert_eq!(
            drain(&mut g, SECOND + REPLY_NS),
            format!("[{stop}] Done\r\n")
        );
        assert_eq!(g.next_event_ns(true), None);
        g.step(10 * SECOND, UNIX);
        assert_eq!(g.take(10 * SECOND), None);
        command(&mut g, 10 * SECOND, "GSP");
        drain(&mut g, 10 * SECOND + REPLY_NS);
        assert_eq!(g.next_event_ns(true), Some(11 * SECOND));
        g.set_position(10 * SECOND, None);
        assert_eq!(g.next_event_ns(true), None);
        g.set_position(20 * SECOND, Position::new(0, 0));
        assert_eq!(g.next_event_ns(true), Some(21 * SECOND));
        g.step(21 * SECOND, UNIX);
        assert_eq!(sentences(&drain(&mut g, 21 * SECOND)).len(), 3);
    }
}

#[test]
fn delayed_service_and_backpressure_do_not_burst_or_split_sentences() {
    let mut g = fixed();
    g.step(10 * SECOND + 123, UNIX);
    assert_eq!(sentences(&drain(&mut g, 10 * SECOND + 123)).len(), 3);
    assert_eq!(g.next_event_ns(true), Some(11 * SECOND));
    g.step(11 * SECOND, UNIX);
    assert_eq!(g.take(11 * SECOND), Some(b'$'));
    command(&mut g, 11 * SECOND, "GVI");
    for n in 12..100 {
        g.step(n * SECOND, UNIX + n as i64);
        assert_eq!(g.next_event_ns(false), Some((n + 1) * SECOND));
    }
    let output = format!("${}", drain(&mut g, 100 * SECOND));
    let (batch, reply) = output.split_at(output.find("[GVI]").unwrap());
    assert_eq!(sentences(batch).len(), 3);
    assert_eq!(reply, "[GVI] Done\r\n");
    assert_eq!(g.take(100 * SECOND), None, "no accumulated fixes");
}

#[test]
fn coordinates_are_validated_and_round_minutes_at_boundaries() {
    for s in [
        "",
        "1",
        "NaN,0",
        "0,inf",
        "91,0",
        "0,-181",
        "0,0,0",
        "0.0000001,0",
        "1.,0",
        ".5,0",
        "1.2.3,0",
        " 1,0",
        "2147483648,0",
        "2147,0",
    ] {
        assert_eq!(Position::parse(s), None, "{s}");
    }
    assert_eq!(
        Position::parse("+90,-180"),
        Position::new(90_000_000, -180_000_000)
    );
    for (text, lat, lon) in [
        ("-33.868800,151.209300", "3352.1280,S", "15112.5580,E"),
        ("89.999999,-179.999999", "8959.9999,N", "17959.9999,W"),
        ("90,-180", "9000.0000,N", "18000.0000,W"),
        ("0,0", "0000.0000,N", "00000.0000,E"),
    ] {
        let p = Position::parse(text).unwrap();
        assert_eq!(format!("{}", Coordinate(p.lat_e6, false)), lat);
        assert_eq!(format!("{}", Coordinate(p.lon_e6, true)), lon);
    }
}

#[test]
fn utc_dates_cover_midnight_leap_day_and_pre_epoch() {
    for (unix, date, time) in [
        (1_835_395_199, "280228", "235959.00"),
        (1_835_395_200, "290228", "000000.00"),
        (951_782_400, "290200", "000000.00"),
        (-1, "311269", "235959.00"),
        (0, "010170", "000000.00"),
    ] {
        assert_eq!(format!("{}", UtcDate(unix)), date);
        assert_eq!(format!("{}", UtcTime(unix)), time);
    }
}

#[cfg(feature="usb-gps")]
#[test]
fn live_satellites_and_position_replace_the_standin_then_fall_back() {
    let mut g=fixed();let mut p=gps::Parser::new();
    let bodies=["GPRMC,123519.00,A,5130.000,N,00007.200,W,2.5,12.5,251126,,,A",
        "GPGGA,123519.00,5130.000,N,00007.200,W,1,09,0.8,123.4,M,45.0,M,,",
        "GPGSV,1,1,02,07,70,100,48,12,45,270,39"];
    let mut raw=String::new();
    for body in bodies {
        let line=format!("${body}*{:02X}\r\n",body.bytes().fold(0,|a,b|a^b));
        for b in line.bytes(){p.byte(100,b);}raw.push_str(&line);
    }
    g.set_live(0,100,p.state);
    // Many updates before the deadline must not starve the periodic feed.
    for t in [100,200,500,900] {g.set_live(t*1_000_000,100+t*1000,p.state);}
    g.step(SECOND,0);assert_eq!(drain(&mut g,SECOND),raw);
    p.state.fix=false;g.set_live(SECOND,1_000_100,p.state);
    g.step(2*SECOND,UNIX);let fallback=drain(&mut g,2*SECOND);
    assert!(fallback.contains("4807.0380,N,01131.0000,E,1,04,1.0,0.0"));
    assert!(!fallback.contains("GPGSV"));
    p.state.fix=true;g.set_live(2*SECOND,100,p.state);
    g.step(3*SECOND,0);assert_eq!(drain(&mut g,3*SECOND),raw);
    g.set_live(3*SECOND,2_000_100,gps::Snapshot::EMPTY);
    g.step(4*SECOND,UNIX);assert!(drain(&mut g,4*SECOND).contains("4807.0380,N"));
}

#[cfg(feature="usb-gps")]
#[test]
fn a_live_receiver_can_start_an_unconfigured_gnss_and_obeys_stop() {
    let mut g=Gnss::new();let mut p=gps::Parser::new();
    let body="GPRMC,123519.00,A,5130.000,N,00007.200,W,0,0,251126,,,A";
    let raw=format!("${body}*{:02X}\r\n",body.bytes().fold(0,|a,b|a^b));
    for b in raw.bytes(){p.byte(0,b);}
    g.set_live(0,0,p.state);command(&mut g,0,"GSP");drain(&mut g,REPLY_NS);
    g.step(SECOND,0);assert_eq!(drain(&mut g,SECOND),raw);
    command(&mut g,SECOND,"GSTP");drain(&mut g,SECOND+REPLY_NS);
    g.step(2*SECOND,0);assert_eq!(drain(&mut g,2*SECOND),"");
    g.set_live(2*SECOND,0,gps::Snapshot::EMPTY);
    command(&mut g,2*SECOND,"GSP");drain(&mut g,2*SECOND+REPLY_NS);
    assert_eq!(g.next_event_ns(true),None);
}
