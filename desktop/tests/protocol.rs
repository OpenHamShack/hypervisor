use icom_hv_desktop::{
    client::{Client, Info},
    image::{Geometry, MAX_IMAGE, crc32, tagged},
    log::LogTail,
    panel,
    worker::{Command, Event, Worker},
};
use std::{
    io::{BufRead, BufReader, Read, Write},
    net::{SocketAddr, TcpListener, TcpStream},
    sync::mpsc,
    thread::{self, JoinHandle},
    time::{Duration, Instant},
};

fn listener() -> TcpListener {
    TcpListener::bind("127.0.0.1:0").unwrap()
}
fn accept(listener: &TcpListener) -> BufReader<TcpStream> {
    listener.set_nonblocking(true).unwrap();
    let until = Instant::now() + Duration::from_secs(4);
    loop {
        match listener.accept() {
            Ok((s, _)) => {
                // macOS (BSD) hands back the accepted socket non-blocking
                // like the listener; Linux does not. Without this the
                // reads below fail with WouldBlock on a Mac.
                s.set_nonblocking(false).unwrap();
                s.set_read_timeout(Some(Duration::from_secs(3))).unwrap();
                s.set_write_timeout(Some(Duration::from_secs(3))).unwrap();
                return BufReader::new(s);
            }
            Err(e) if e.kind() == std::io::ErrorKind::WouldBlock && Instant::now() < until => {
                thread::sleep(Duration::from_millis(2))
            }
            Err(e) => panic!("fake server accept: {e}"),
        }
    }
}
fn expect(s: &mut BufReader<TcpStream>, expected: &str) {
    let mut line = String::new();
    s.read_line(&mut line).unwrap();
    assert_eq!(line, format!("{expected}\n"));
}
fn reply(s: &mut BufReader<TcpStream>, text: &str) {
    s.get_mut().write_all(text.as_bytes()).unwrap();
}
fn fake(f: impl FnOnce(TcpListener) + Send + 'static) -> (SocketAddr, JoinHandle<()>) {
    let listener = listener();
    let addr = listener.local_addr().unwrap();
    (addr, thread::spawn(move || f(listener)))
}
fn client(addr: SocketAddr) -> Client {
    Client::with_ports(addr, addr, addr)
}

fn worker_tap(
    radio: &str,
    lcd: Geometry,
    click: Geometry,
    x: usize,
    y: usize,
    fp: SocketAddr,
    pointer: SocketAddr,
) -> String {
    let info = format!(
        "ok tag=test radio={radio} lcd={},{},{}\n",
        lcd.width, lcd.height, lcd.stride
    );
    let (stop, stopped) = mpsc::channel();
    let (ctl, server) = fake(move |listener| {
        listener.set_nonblocking(true).unwrap();
        let until = Instant::now() + Duration::from_secs(4);
        while stopped.try_recv().is_err() {
            assert!(Instant::now() < until, "worker did not finish its click");
            match listener.accept() {
                Ok((s, _)) => {
                    s.set_read_timeout(Some(Duration::from_secs(3))).unwrap();
                    let mut s = BufReader::new(s);
                    let mut line = String::new();
                    s.read_line(&mut line).unwrap();
                    match line.trim_end() {
                        "info" => reply(&mut s, &info),
                        "card ls radios" => reply(&mut s, "ok 0 00000000\n"),
                        "panel status" => reply(&mut s, "err unsupported\n"),
                        line if line.starts_with("read lcd ") || line == "read log 0 65536" => {
                            reply(&mut s, "err unavailable in fake\n");
                        }
                        other => panic!("unexpected control command: {other}"),
                    }
                }
                Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => {
                    thread::sleep(Duration::from_millis(2));
                }
                Err(e) => panic!("fake control accept: {e}"),
            }
        }
    });
    let worker = Worker::start(Client::with_ports(ctl, fp, pointer));
    worker.commands.send(Command::Tap(click, x, y)).unwrap();
    let status = loop {
        if let Event::Status(status) = worker.events.recv_timeout(Duration::from_secs(4)).unwrap() {
            break status;
        }
    };
    worker.stop();
    stop.send(()).unwrap();
    server.join().unwrap();
    status
}

fn no_connection(listener: &TcpListener) {
    listener.set_nonblocking(true).unwrap();
    assert_eq!(
        listener.accept().unwrap_err().kind(),
        std::io::ErrorKind::WouldBlock
    );
}

#[test]
fn worker_picker_clicks_press_and_release_in_800x480_framebuffer_pixels() {
    let g = Geometry {
        width: 800,
        height: 480,
        stride: 3200,
    };
    for (x, y) in [(0, 0), (237, 153), (400, 240), (799, 479)] {
        let fp = listener();
        let (pointer, server) = fake(move |listener| {
            let mut s = accept(&listener);
            expect(&mut s, &format!("pointer {x} {y} down"));
            let pressed = Instant::now();
            // The pointer service sends no replies; both lines use one connection.
            expect(&mut s, &format!("pointer {x} {y} up"));
            assert!(pressed.elapsed() < Duration::from_secs(1));
        });
        assert_eq!(
            worker_tap("picker", g, g, x, y, fp.local_addr().unwrap(), pointer),
            "Ready"
        );
        server.join().unwrap();
        no_connection(&fp);
    }
}

#[test]
fn worker_radio_click_still_uses_fpctl_tap() {
    let g = Geometry {
        width: 480,
        height: 272,
        stride: 960,
    };
    let pointer = listener();
    let (fp, server) = fake(|listener| {
        let mut s = accept(&listener);
        expect(&mut s, "tap 479 271");
        reply(&mut s, "ok\n");
    });
    assert_eq!(
        worker_tap("ic7300", g, g, 479, 271, fp, pointer.local_addr().unwrap()),
        "Ready"
    );
    server.join().unwrap();
    no_connection(&pointer);
}

#[test]
fn worker_rejects_a_click_on_an_old_frame_before_opening_either_input_port() {
    let old = Geometry {
        width: 480,
        height: 272,
        stride: 960,
    };
    let current = Geometry {
        width: 800,
        height: 480,
        stride: 3200,
    };
    for radio in ["picker", "ic7300"] {
        let fp = listener();
        let pointer = listener();
        assert_eq!(
            worker_tap(
                radio,
                current,
                old,
                10,
                20,
                fp.local_addr().unwrap(),
                pointer.local_addr().unwrap()
            ),
            "LCD changed; tap ignored"
        );
        no_connection(&fp);
        no_connection(&pointer);
    }
}

#[test]
fn cancelling_a_picker_press_still_sends_release() {
    let (pressed, down) = mpsc::channel();
    let (pointer, server) = fake(move |listener| {
        let mut s = accept(&listener);
        expect(&mut s, "pointer 600 300 down");
        pressed.send(()).unwrap();
        expect(&mut s, "pointer 600 300 up");
    });
    let client = client(pointer);
    let pressing = client.clone();
    let tap = thread::spawn(move || {
        pressing.picker_tap(
            Geometry {
                width: 800,
                height: 480,
                stride: 3200,
            },
            600,
            300,
        )
    });
    down.recv_timeout(Duration::from_secs(4)).unwrap();
    client.cancel();
    assert_eq!(
        tap.join().unwrap().unwrap_err().kind(),
        std::io::ErrorKind::Interrupted
    );
    server.join().unwrap();
}

#[test]
fn control_port_short_connections_info_frame_log_and_ram_boot() {
    let (addr, server) = fake(|listener| {
        {
            let mut s = accept(&listener);
            expect(&mut s, "info");
            reply(
                &mut s,
                "ok tag=old-run radio=ic7300 flash=1 eeprom=2 sd=out:0 lcd=2,1,4\r\n",
            );
        }
        {
            let mut s = accept(&listener);
            expect(&mut s, "read lcd 0 4");
            // Header and raw bytes share a write; the client must keep read-ahead.
            let raw = [0x00, 0xf8, 0xe0, 0x07];
            let mut response = format!("ok 4 {:08x}\n", crc32(&raw)).into_bytes();
            response.extend(raw);
            s.get_mut().write_all(&response).unwrap();
        }
        {
            let mut s = accept(&listener);
            expect(&mut s, "read log 0 65536");
            reply(&mut s, "err out of range (size 3)\n");
        }
        {
            let mut s = accept(&listener);
            expect(&mut s, "read log 0 3");
            reply(&mut s, &format!("ok 3 {:08x}\n", crc32(b"log")));
            reply(&mut s, "log");
        }
        {
            let mut s = accept(&listener);
            expect(&mut s, "boot 9 cbf43926 old-run");
            let mut bytes = [0; 9];
            s.read_exact(&mut bytes).unwrap();
            assert_eq!(&bytes, b"123456789");
            reply(&mut s, "ok booting\n");
        }
    });
    let client = client(addr);
    let info = client.info().unwrap();
    assert_eq!(info.tag, "old-run");
    assert_eq!(info.radio, "ic7300");
    assert_eq!(client.lcd(info.lcd).unwrap(), [255, 0, 0, 0, 255, 0]);
    assert_eq!(client.log().unwrap(), b"log");
    client.boot(&info.tag, b"123456789").unwrap();
    server.join().unwrap();
}

#[test]
fn fpctl_tap_press_release_and_dial_use_the_documented_grammar() {
    let (addr, server) = fake(|listener| {
        {
            let mut s = accept(&listener);
            expect(&mut s, "tap 10 20");
            reply(&mut s, "ok\n");
        }
        {
            let mut s = accept(&listener);
            expect(&mut s, "press MENU 300");
            reply(&mut s, "ok\n");
            expect(&mut s, "status");
            reply(&mut s, "ok keys=MENU vms=0\n");
            expect(&mut s, "status");
            reply(&mut s, "ok keys=- vms=300\n");
            expect(&mut s, "key MENU 0");
            reply(&mut s, "ok\n");
        }
        {
            let mut s = accept(&listener);
            expect(&mut s, "enc MAIN_DIAL -1");
            reply(&mut s, "ok\n");
        }
    });
    let client = client(addr);
    client
        .tap(
            Geometry {
                width: 480,
                height: 272,
                stride: 960,
            },
            10,
            20,
        )
        .unwrap();
    client.press("ic7300", "MENU", 300).unwrap();
    client.turn("ic7300", "MAIN_DIAL", -1).unwrap();
    server.join().unwrap();
}

#[test]
fn failed_press_status_still_sends_release_on_the_same_connection() {
    let (addr, server) = fake(|listener| {
        let mut s = accept(&listener);
        expect(&mut s, "press POWER 300");
        reply(&mut s, "ok\n");
        expect(&mut s, "status");
        reply(&mut s, "err guest stalled\n");
        expect(&mut s, "key POWER 0");
        reply(&mut s, "ok\n");
    });
    assert!(
        client(addr)
            .press("ic705", "POWER", 300)
            .unwrap_err()
            .to_string()
            .contains("stalled")
    );
    server.join().unwrap();
}

#[test]
fn refused_connection_is_retried_until_the_listener_returns() {
    let socket = listener();
    let addr = socket.local_addr().unwrap();
    drop(socket);
    let server = thread::spawn(move || {
        thread::sleep(Duration::from_millis(40));
        let listener = TcpListener::bind(addr).unwrap();
        let mut s = accept(&listener);
        expect(&mut s, "info");
        reply(
            &mut s,
            "ok tag=retry radio=ic705 flash=0 eeprom=0 sd=none lcd=0,0,0\n",
        );
    });
    let mut client = client(addr);
    client.retry_delay = Duration::from_millis(10);
    assert_eq!(client.info().unwrap().tag, "retry");
    server.join().unwrap();
}

#[test]
fn corrupt_short_and_misframed_reads_are_errors() {
    for response in [
        b"ok 4 00000000\n1234".as_slice(),
        b"ok 4 00000000\n12",
        b"ok 500000000 0\n",
        b"ok 4 zz\n",
        b"err LCD unavailable\n",
    ] {
        let response = response.to_vec();
        let (addr, server) = fake(move |listener| {
            let mut s = accept(&listener);
            expect(&mut s, "read lcd 0 4");
            s.get_mut().write_all(&response).unwrap();
        });
        assert!(
            client(addr)
                .lcd(Geometry {
                    width: 2,
                    height: 1,
                    stride: 4
                })
                .is_err()
        );
        server.join().unwrap();
    }
}

#[test]
fn info_requires_a_valid_reply_and_geometry() {
    for bad in [
        "err busy",
        "ok tag=t radio=ic7300",
        "ok tag=t radio=ic7300 lcd=1,2",
        "ok tag=t radio=ic7300 lcd=x,2,3",
    ] {
        assert!(Info::parse(bad.into()).is_err());
    }
    assert_eq!(
        Info::parse("ok tag= radio=picker lcd=0,0,0".into())
            .unwrap()
            .tag,
        ""
    );
}

#[test]
fn oversized_and_unterminated_reply_lines_fail() {
    for response in [vec![b'x'; 4097], b"ok tag=t radio=ic705 lcd=0,0,0".to_vec()] {
        let (addr, server) = fake(move |listener| {
            let mut s = accept(&listener);
            expect(&mut s, "info");
            s.get_mut().write_all(&response).unwrap();
        });
        assert!(client(addr).info().is_err());
        server.join().unwrap();
    }
}

#[test]
fn stale_tag_rejection_is_reported_and_never_retried_with_a_new_tag() {
    let (addr, server) = fake(|listener| {
        let mut s = accept(&listener);
        expect(&mut s, "boot 9 cbf43926 old");
        let mut bytes = [0; 9];
        s.read_exact(&mut bytes).unwrap();
        reply(&mut s, "err the run up is not the one named\n");
    });
    let e = client(addr).boot("old", b"123456789").unwrap_err();
    assert!(e.to_string().contains("not the one named"));
    server.join().unwrap();
}

#[test]
fn local_transmit_keys_and_aliases_are_refused_before_connecting() {
    // A cancelled connector fails with Interrupted if reached. Every
    // refused command must instead return its local validation error.
    let client = client("127.0.0.1:9".parse().unwrap());
    client.cancel();
    for radio in ["ic7300", "ic705", "ic9700", "ic7610"] {
        for name in [
            "TRANSMIT",
            "transmit",
            "VOX",
            "vox/bk-in",
            "VOX_BK_IN",
            "TUNE",
            "AUTO_TUNE",
            "AFC_AUTO_TUNE",
            "TUNER",
            "PTT",
            "SEND",
            "BK_IN",
            "MENU\nptt 1",
        ] {
            assert!(
                client
                    .press(radio, name, 300)
                    .unwrap_err()
                    .to_string()
                    .contains("refused"),
                "{radio} {name}"
            );
        }
        let panel = panel::for_radio(radio).unwrap();
        assert!(panel.keys.contains(&"MENU"));
        assert!(!panel::refused("MENU"));
        assert!(!panel::refused("NR"));
        assert_eq!(
            client.turn(radio, "PTT", 1).unwrap_err().kind(),
            std::io::ErrorKind::InvalidData
        );
        assert_eq!(
            client
                .turn(radio, "MAIN_DIAL\nptt 1", 1)
                .unwrap_err()
                .kind(),
            std::io::ErrorKind::InvalidData
        );
    }
    assert_eq!(
        client.boot("tag\ninfo", b"image").unwrap_err().kind(),
        std::io::ErrorKind::InvalidData
    );
    assert_eq!(
        client.boot("", b"image").unwrap_err().kind(),
        std::io::ErrorKind::InvalidData
    );
    assert_eq!(
        client
            .turn("ic705", "MAIN_DIAL", i32::MIN)
            .unwrap_err()
            .kind(),
        std::io::ErrorKind::InvalidData
    );
}

#[test]
fn local_cancelled_client_opens_no_socket() {
    let client = client("127.0.0.1:9".parse().unwrap());
    client.cancel();
    assert_eq!(
        client.info().unwrap_err().kind(),
        std::io::ErrorKind::Interrupted
    );
}

#[test]
fn rgb565_decodes_padded_rows_and_scales_channels() {
    let g = Geometry {
        width: 3,
        height: 2,
        stride: 8,
    };
    let raw = [
        0, 0xf8, 0xe0, 7, 0x1f, 0, 99, 99, 0xff, 0xff, 0, 0, 0x10, 0x84, 88, 88,
    ];
    assert_eq!(
        g.decode(&raw).unwrap(),
        [
            255, 0, 0, 0, 255, 0, 0, 0, 255, 255, 255, 255, 0, 0, 0, 131, 129, 131
        ]
    );
    assert!(g.decode(&raw[..15]).is_err());
}

#[test]
fn picker_frame_decodes_bgrx_with_row_padding() {
    let g = Geometry {
        width: 2,
        height: 2,
        stride: 12,
    };
    let raw = [
        3, 2, 1, 0, 6, 5, 4, 0, 9, 9, 9, 9, 30, 20, 10, 0, 60, 50, 40, 0, 8, 8, 8, 8,
    ];
    assert_eq!(
        g.decode(&raw).unwrap(),
        [1, 2, 3, 4, 5, 6, 10, 20, 30, 40, 50, 60]
    );
}

#[test]
fn local_bad_geometry_and_outside_taps_are_rejected() {
    let client = client("127.0.0.1:9".parse().unwrap());
    client.cancel();
    for g in [
        Geometry {
            width: 0,
            height: 2,
            stride: 4,
        },
        Geometry {
            width: 10,
            height: 2,
            stride: 1,
        },
        Geometry {
            width: 1,
            height: usize::MAX,
            stride: 4,
        },
        Geometry {
            width: 1,
            height: 1,
            stride: usize::MAX,
        },
    ] {
        assert!(g.byte_len().is_err());
        assert_eq!(
            client.picker_tap(g, 0, 0).unwrap_err().kind(),
            std::io::ErrorKind::InvalidData
        );
    }
    let g = Geometry {
        width: 480,
        height: 272,
        stride: 960,
    };
    assert_eq!(
        client.tap(g, 480, 0).unwrap_err().kind(),
        std::io::ErrorKind::InvalidData
    );
    assert_eq!(
        client.tap(g, 0, 272).unwrap_err().kind(),
        std::io::ErrorKind::InvalidData
    );
    assert_eq!(
        client.picker_tap(g, 480, 0).unwrap_err().kind(),
        std::io::ErrorKind::InvalidData
    );
    assert_eq!(
        client.picker_tap(g, 0, 272).unwrap_err().kind(),
        std::io::ErrorKind::InvalidData
    );
}

#[test]
fn tagging_matches_sess_record_layout_and_preserves_trailing_stop() {
    let stop = b"IHVX\0\0\0\0\0\0\0\0STOP";
    let mut input = b"synthetic board image".to_vec();
    input.extend_from_slice(stop);
    let output = tagged(input, "123456789").unwrap();
    let record = &output[21..];
    assert_eq!(&record[..4], b"IHVX");
    assert_eq!(&record[4..8], &9u32.to_le_bytes());
    assert_eq!(&record[8..12], &0xcbf43926u32.to_le_bytes());
    assert_eq!(&record[12..16], b"SESS");
    assert_eq!(&record[16..25], b"123456789");
    assert_eq!(&record[25..32], &[0; 7]);
    assert_eq!(&record[32..], stop);
    let no_stop = tagged(b"image".to_vec(), "t").unwrap();
    assert!(!no_stop.ends_with(stop));
    assert!(tagged(vec![], "t").is_err());
    assert!(tagged(vec![0; MAX_IMAGE], "t").is_err());
    assert!(tagged(vec![1], "invalid tag").is_err());
}

#[test]
fn crc_matches_zlib_known_vectors() {
    assert_eq!(crc32(b""), 0);
    assert_eq!(crc32(b"123456789"), 0xcbf43926);
}

#[test]
fn log_handles_leading_padding_repeated_snapshots_wraps_and_restarts() {
    let mut log = LogTail::default();
    log.update(b"\0\0hello\n");
    log.update(b"\0hello\nworld\n");
    log.update(b"hello\nworld\n");
    assert_eq!(log.text, "hello\nworld\n");
    log.update(b"world\nnext\n");
    assert_eq!(log.text, "hello\nworld\nnext\n");
    log.update(b"different run\n");
    assert!(log.text.contains("[log restarted or ring overlap lost]"));
    assert!(log.text.ends_with("different run\n"));
    log.update(b"");
    log.update(b"\0\0");
    log.restart();
    log.update(b"boot\n");
    assert!(log.text.ends_with("[new run]\nboot\n"));
}

#[test]
fn log_overlap_is_linear_on_repeated_patterns_and_history_is_bounded() {
    let mut log = LogTail::default();
    log.update(b"ababab");
    log.update(b"ababac");
    assert_eq!(log.text, "abababac");
    for _ in 0..20 {
        log.restart();
        log.update(&vec![b'x'; 65536]);
    }
    assert!(log.text.len() <= 1 << 20);
}

#[test]
fn radio_menu_lists_card_images_and_marks_info_names_or_tags() {
    use icom_hv_desktop::radio;
    let (addr, server) = fake(|listener| {
        let mut s = accept(&listener);
        expect(&mut s, "card ls radios");
        let data = b"# radios: free 42 of 100 bytes\nIC705.IMG 10 abcdef00\nic7300.img 20 00000000\nic705.eep 4 00000000\nic7610.img 10 00000000\nother/ dir\n";
        reply(&mut s, &format!("ok {} {:08x}\n", data.len(), crc32(data)));
        s.get_mut().write_all(data).unwrap();
    });
    assert_eq!(client(addr).radios().unwrap(), ["ic705", "ic7300", "ic7610"]);
    for (tag, name, expected) in [
        ("custom", "IC-705", "ic705"),
        ("card-ic9700", "unknown", "ic9700"),
        ("picker-tag", "picker", "picker"),
    ] {
        let info = Info::parse(format!("ok tag={tag} radio={name} lcd=0,0,0")).unwrap();
        assert_eq!(radio::name(&info), expected);
    }
    server.join().unwrap();
}

#[test]
fn radio_menu_switch_saves_returns_waits_then_picks_once() {
    use icom_hv_desktop::radio;
    let (addr, server) = fake(|listener| {
        for (command, response) in [
            ("info", "ok tag=card-ic7300 radio=IC-7300 lcd=2,1,4\n"),
            ("pick picker", "ok pick picker requested\n"),
            ("info", "ok tag=card-ic7300 radio=IC-7300 lcd=2,1,4\n"),
            ("info", "ok tag=menu radio=picker lcd=2,1,8\n"),
            ("pick ic705", "ok pick ic705 requested\n"),
            ("info", "ok tag=menu radio=picker lcd=2,1,8\n"),
            ("info", "ok tag=card-ic705 radio=IC-705 lcd=2,1,4\n"),
        ] {
            let mut s = accept(&listener);
            expect(&mut s, command);
            reply(&mut s, response);
        }
    });
    let mut c = client(addr);
    c.retry_delay = Duration::from_millis(2);
    let mut progress = Vec::new();
    let info = radio::switch(&c, "ic705", Duration::from_secs(1), |s| progress.push(s)).unwrap();
    assert_eq!(info.tag, "card-ic705");
    assert!(progress[0].contains("Saving settings"));
    assert!(progress[1].contains("Starting ic705"));
    server.join().unwrap();
}

#[test]
fn radio_menu_selecting_the_running_radio_still_boots_it_through_the_picker() {
    let (addr, server) = fake(|listener| {
        for (command, response) in [
            ("info", "ok tag=card-ic705 radio=IC-705 lcd=2,1,4\n"),
            ("pick picker", "ok pick picker requested\n"),
            ("info", "ok tag=menu radio=picker lcd=2,1,8\n"),
            ("pick ic705", "ok pick ic705 requested\n"),
            ("info", "ok tag=card-ic705 radio=IC-705 lcd=2,1,4\n"),
        ] {
            let mut s = accept(&listener);
            expect(&mut s, command);
            reply(&mut s, response);
        }
    });
    let info =
        icom_hv_desktop::radio::switch(&client(addr), "ic705", Duration::from_secs(1), |_| {})
            .unwrap();
    assert_eq!(info.tag, "card-ic705");
    server.join().unwrap();
}

#[test]
fn radio_menu_timeout_and_wrong_radio_are_failures_without_repeating_pick() {
    use icom_hv_desktop::radio;
    use std::sync::{
        Arc,
        atomic::{AtomicBool, Ordering},
    };
    for wrong in [false, true] {
        let done = Arc::new(AtomicBool::new(false));
        let finished = done.clone();
        let (addr, server) = fake(move |listener| {
            let mut s = accept(&listener);
            expect(&mut s, "info");
            reply(&mut s, "ok tag=menu radio=picker lcd=2,1,8\n");
            drop(s);
            let mut s = accept(&listener);
            expect(&mut s, "pick ic705");
            reply(&mut s, "ok pick ic705 requested\n");
            drop(s);
            listener.set_nonblocking(true).unwrap();
            while !finished.load(Ordering::Relaxed) {
                match listener.accept() {
                    Ok((s, _)) => {
                        // As in accept(): on macOS the accepted socket
                        // inherits the listener's non-blocking mode, and a
                        // read before the client's line lands panics with
                        // WouldBlock, which killed this fake server there.
                        s.set_nonblocking(false).unwrap();
                        s.set_read_timeout(Some(Duration::from_secs(3))).unwrap();
                        let mut s = BufReader::new(s);
                        expect(&mut s, "info");
                        reply(
                            &mut s,
                            if wrong {
                                "ok tag=card-ic9700 radio=IC-9700 lcd=2,1,4\n"
                            } else {
                                "ok tag=menu radio=picker lcd=2,1,8\n"
                            },
                        );
                    }
                    Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => {
                        thread::sleep(Duration::from_millis(1))
                    }
                    Err(e) => panic!("{e}"),
                }
            }
        });
        let mut c = client(addr);
        c.retry_delay = Duration::from_millis(3);
        let error = radio::switch(&c, "ic705", Duration::from_millis(80), |_| {})
            .unwrap_err()
            .to_string();
        done.store(true, Ordering::Relaxed);
        server.join().unwrap();
        assert!(error.contains("Timed out waiting for ic705"), "{error}");
        assert!(
            error.contains(if wrong { "ic9700" } else { "picker" }),
            "{error}"
        );
    }
}

#[test]
fn radio_menu_timeout_reports_the_last_answer_not_the_final_polls_timeout() {
    // The last poll before the deadline is cut short by it. That timeout is
    // not news about the board, so the error must still name the radio the
    // board last reported. Here the board answers once with the wrong radio
    // and then accepts but never replies, so the final poll always times out.
    use icom_hv_desktop::radio;
    let (addr, server) = fake(move |listener| {
        let mut s = accept(&listener);
        expect(&mut s, "info");
        reply(&mut s, "ok tag=menu radio=picker lcd=2,1,8\n");
        drop(s);
        let mut s = accept(&listener);
        expect(&mut s, "pick ic705");
        reply(&mut s, "ok pick ic705 requested\n");
        drop(s);
        let mut s = accept(&listener);
        expect(&mut s, "info");
        reply(&mut s, "ok tag=card-ic9700 radio=IC-9700 lcd=2,1,4\n");
        drop(s);
        // Hold the next connection silent until the client gives up on it.
        let mut s = accept(&listener);
        let mut rest = String::new();
        let _ = s.read_to_string(&mut rest);
    });
    let mut c = client(addr);
    c.retry_delay = Duration::from_millis(3);
    let error = radio::switch(&c, "ic705", Duration::from_millis(300), |_| {})
        .unwrap_err()
        .to_string();
    server.join().unwrap();
    assert!(error.contains("Timed out waiting for ic705"), "{error}");
    assert!(error.contains("still reports ic9700"), "{error}");
}

// Exercise the same command/event worker the menu uses, including resumed views.
use icom_hv_desktop::worker;

#[test]
fn radio_menu_worker_reconnects_lcd_and_log_after_switch() {
    let (addr, server) = fake(|listener| {
        for (command, response) in [
            ("info", "ok tag=menu radio=picker lcd=0,0,0\n"),
            ("card ls radios", ""),
        ] {
            let mut s = accept(&listener);
            expect(&mut s, command);
            if command == "card ls radios" {
                let data = b"ic705.img 1 00000000\n";
                reply(&mut s, &format!("ok {} {:08x}\n", data.len(), crc32(data)));
                s.get_mut().write_all(data).unwrap();
            } else {
                reply(&mut s, response);
            }
        }
        let mut picked = false;
        let mut saw_frame = false;
        let mut saw_log = false;
        while !saw_frame || !saw_log {
            let mut s = accept(&listener);
            let mut command = String::new();
            s.read_line(&mut command).unwrap();
            match command.trim() {
                "info" => reply(
                    &mut s,
                    if picked {
                        "ok tag=card-ic705 radio=ic705 lcd=2,1,4\n"
                    } else {
                        "ok tag=menu radio=picker lcd=0,0,0\n"
                    },
                ),
                "pick ic705" => {
                    assert!(!picked);
                    picked = true;
                    reply(&mut s, "ok pick ic705 requested\n");
                }
                "card ls radios" if picked => {
                    let data = b"ic705.img 1 00000000\n";
                    reply(&mut s, &format!("ok {} {:08x}\n", data.len(), crc32(data)));
                    s.get_mut().write_all(data).unwrap();
                }
                "iq status" => reply(&mut s, "ok iq stopped\n"),
                "read lcd 0 4" if picked => {
                    let data = [0, 0xf8, 0xe0, 7];
                    reply(&mut s, &format!("ok 4 {:08x}\n", crc32(&data)));
                    s.get_mut().write_all(&data).unwrap();
                    saw_frame = true;
                }
                "read log 0 65536" => {
                    let data = vec![if picked { b'n' } else { b'p' }; 65536];
                    reply(&mut s, &format!("ok 65536 {:08x}\n", crc32(&data)));
                    s.get_mut().write_all(&data).unwrap();
                    saw_log |= picked;
                }
                other => panic!("unexpected worker command: {other}"),
            }
        }
    });
    let w = worker::Worker::start(client(addr));
    let mut listings = 0;
    let mut complete = false;
    let mut frame = false;
    let mut log = false;
    loop {
        match w.events.recv_timeout(Duration::from_secs(3)).unwrap() {
            worker::Event::Radios(Ok(names)) => {
                assert_eq!(names, ["ic705"]);
                listings += 1;
                if listings == 1 {
                    w.commands.send(worker::Command::Pick(names[0].clone())).unwrap();
                }
            }
            worker::Event::PickFinished(result) => {
                assert_eq!(result.unwrap().radio, "ic705");
                complete = true;
            }
            worker::Event::Frame(g, data) if complete => {
                assert_eq!(g.width, 2);
                assert_eq!(data, [255, 0, 0, 0, 255, 0]);
                frame = true;
            }
            worker::Event::Log(bytes) if complete => {
                assert_eq!(bytes[0], b'n');
                log = true;
            }
            _ => {}
        }
        if complete && frame && log {
            assert_eq!(listings, 2, "card listing refreshed after the switch");
            break;
        }
    }
    w.stop();
    server.join().unwrap();
}

#[test]
fn layout_switch_reconnects_to_advertised_debug_ip() {
    // A second loopback address lets both endpoints use the same real port,
    // so the test proves the client moved to the advertised IP rather than
    // to some other port. Linux answers on all of 127/8; macOS's lo0 carries
    // only 127.0.0.1 (binding 127.0.0.2 fails with AddrNotAvailable), so
    // there the IPv6 loopback stands in: the advertised address is an
    // IpAddr, and following it to ::1 exercises the same code. Skip loudly
    // only if a host has neither, rather than pass without testing.
    let mut debug = None;
    for ip in ["127.0.0.2", "::1"] {
        let ip: std::net::IpAddr = ip.parse().unwrap();
        match TcpListener::bind((ip, 0)) {
            Ok(l) => {
                debug = Some((ip, l));
                break;
            }
            Err(e) if e.kind() == std::io::ErrorKind::AddrNotAvailable => {
                eprintln!("{ip} unavailable for the debug endpoint: {e}")
            }
            Err(e) => panic!("bind {ip}: {e}"),
        }
    }
    let Some((debug_ip, debug)) = debug else {
        eprintln!("SKIPPED layout_switch_reconnects_to_advertised_debug_ip: no second loopback address (neither 127.0.0.2 nor ::1)");
        return;
    };
    let port = debug.local_addr().unwrap().port();
    let original = TcpListener::bind((std::net::Ipv4Addr::LOCALHOST, port)).unwrap();
    let info = format!("ok tag=run radio=IC-705 lcd=2,1,4 layout=split builtin_role=debug builtin_addr={debug_ip} usb_role=radio usb_addr=127.0.0.3 usb_eth=up usb_speed=100 debug_addr={debug_ip} radio_addr=127.0.0.3\n");
    let worker = thread::spawn(move || {
        let mut s = accept(&original);
        expect(&mut s, "net layout split"); reply(&mut s, "ok layout=split\n");
        let mut s = accept(&original); expect(&mut s, "info"); reply(&mut s, &info);
        let mut s = accept(&debug); expect(&mut s, "info"); reply(&mut s, &info);
    });
    let mut c = client(SocketAddr::from(([127,0,0,1], port)));
    let updated = c.set_layout(true).unwrap();
    assert_eq!(updated.radio, "ic705");
    let network = updated.network.unwrap();
    assert_eq!(network.builtin_role, "debug");
    assert_eq!(network.usb_role, "radio");
    assert_eq!(network.radio_addr, "127.0.0.3");
    worker.join().unwrap();
}

#[test]
fn rsba1_login_password_is_only_in_the_request_body_and_never_in_status() {
    let (addr, server) = fake(|listener| {
        for response in ["ok rsba1 login saved\n", "err secret stuff\n"] {
            let mut s = accept(&listener);
            expect(&mut s,"rsba1 user guest 12");
            let mut password = [0;12];
            s.read_exact(&mut password).unwrap();
            assert_eq!(&password,b"secret stuff");
            reply(&mut s,response);
        }
    });
    let client = client(addr);
    assert!(client.set_rsba1_login("bad name","secret stuff").is_err());
    assert!(client.set_rsba1_login("guest","line\nbreak").is_err());
    client.set_rsba1_login("guest","secret stuff").unwrap();
    let error = client.set_rsba1_login("guest","secret stuff").unwrap_err().to_string();
    assert!(!error.contains("secret stuff"));
    server.join().unwrap();
}

#[test]
fn wifi_panel_protocol_keeps_invented_keys_in_the_body_and_decodes_public_fields() {
    const KEY: &[u8]=b"invented-client-key-64";
    let (addr,server)=fake(|listener| {
        let mut s=accept(&listener);
        let mut header=String::new(); s.read_line(&mut header).unwrap();
        let body=icom_hv_desktop::wifi::body(*b"GB",b"Radio club",KEY).unwrap();
        assert_eq!(header,format!("wifi add {}\n",body.len()));
        assert!(!header.contains(std::str::from_utf8(KEY).unwrap()));
        let mut got=vec![0;body.len()]; s.read_exact(&mut got).unwrap(); assert_eq!(got,body);
        reply(&mut s,"ok saved\n"); drop(s);
        let mut s=accept(&listener); expect(&mut s,"wifi status"); reply(&mut s,"ok mode=ap ssid=49636f6d48562d41424344 rssi=unknown address=192.168.4.1 scanning=0\n"); drop(s);
        let mut s=accept(&listener); expect(&mut s,"wifi list"); reply(&mut s,"ok 526164696f20636c7562\n"); drop(s);
        let mut s=accept(&listener); expect(&mut s,"wifi scan results"); reply(&mut s,"ok scanning=0 526164696f20636c7562,-42,6,wpa2\n"); drop(s);
        let mut s=accept(&listener); expect(&mut s,"wifi forget hex:526164696f20636c7562"); reply(&mut s,"ok forgotten\n");
    });
    let client=client(addr);
    client.wifi_add(*b"GB",b"Radio club",KEY).unwrap();
    let s=client.wifi_snapshot().unwrap(); assert_eq!(s.status.mode,"ap"); assert_eq!(s.status.address.to_string(),"192.168.4.1");
    assert_eq!(s.saved,[b"Radio club".to_vec()]); assert_eq!(s.networks[0].rssi,-42);
    client.wifi_forget(b"Radio club").unwrap(); server.join().unwrap();
}

#[test]
fn a_broken_peers_secret_echo_is_not_reported_by_a_key_request() {
    let (addr,server)=fake(|listener| {
        let mut s=accept(&listener); let mut header=String::new(); s.read_line(&mut header).unwrap();
        let n=header.split_ascii_whitespace().last().unwrap().parse().unwrap();
        let mut body=vec![0;n]; s.read_exact(&mut body).unwrap();
        reply(&mut s,"err invented-echo-key-14\n");
    });
    let error=client(addr).wifi_add(*b"GB",b"Club",b"invented-echo-key-14").unwrap_err().to_string();
    assert!(!error.contains("invented-echo-key-14")); server.join().unwrap();
}

#[test]
fn panel_led_poll_uses_only_the_read_only_control_port() {
    use radio3d::leds::{Leds, POWER, RX, TX};
    let (addr, server) = fake(|listener| {
        for value in [0, 3, 5, 1, 0] {
            let mut s = accept(&listener);
            expect(&mut s, "panel status");
            reply(&mut s, &format!("ok radio=ic7300 panel-v=1 leds={value:02x} leds-known=07\n"));
        }
        let mut s = accept(&listener); expect(&mut s,"panel status");
        reply(&mut s,"err unknown command\n");
    });
    let client=client(addr); let mut indicators=panel::Indicators::default();
    for (value, power, rx) in [(0,0xff18_201c,0xff18_201c), (3,0xff30_e060,0xff30_e060),
        (5,0xff30_e060,0xffff_3020), (1,0xff30_e060,0xff18_201c), (0,0xff18_201c,0xff18_201c)] {
        let now=Instant::now(); let leds=client.panel_leds().unwrap();
        indicators.accept(leds,now);
        let displayed=indicators.current(now);
        assert_eq!(displayed,Leds::ic7300(value));
        assert_eq!(displayed.colour(POWER),power);
        assert_eq!(displayed.colour(RX|TX),rx);
    }
    assert!(client.panel_leds().is_err());
    server.join().unwrap();
}
