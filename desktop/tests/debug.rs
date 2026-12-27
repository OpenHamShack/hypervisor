mod support;
use icom_hv_desktop::{
    debug::{self, Access, Action, Request, TraceMode, View, Watch},
    image::crc32,
};
use std::io::{self, BufReader, Cursor, Read, Write};
fn frame(bytes: &[u8]) -> Vec<u8> {
    let mut out = format!("ok {} {:08x}\n", bytes.len(), crc32(bytes)).into_bytes();
    out.extend_from_slice(bytes);
    out
}
fn trace() -> Vec<u8> {
    let mut b = b"IHVDBG1\0".to_vec();
    for v in [1000u64, 3, 2] {
        b.extend(v.to_le_bytes());
    }
    b.extend(1u32.to_le_bytes());
    b.extend(32u32.to_le_bytes());
    b.extend(500u64.to_le_bytes());
    b.extend([1, 1, 9, 1]);
    for v in [0x20001000u32, 0x20002000, 7, 8, 0] {
        b.extend(v.to_le_bytes());
    }
    b
}
fn dump() -> Vec<u8> {
    let mut b = b"IHVDMP1\0".to_vec();
    b.extend(1000u64.to_le_bytes());
    b.extend(500u64.to_le_bytes());
    b.extend(1u32.to_le_bytes());
    b.extend(4u32.to_le_bytes());
    for (kind, body) in [
        (1u32, vec![0; 244]),
        (
            2,
            [0u32.to_le_bytes(), 2u32.to_le_bytes()]
                .concat()
                .into_iter()
                .chain([1, 2])
                .collect(),
        ),
        (3, trace()[40..].to_vec()),
        (99, vec![0xff]),
    ] {
        b.extend(kind.to_le_bytes());
        b.extend((body.len() as u32).to_le_bytes());
        b.extend(body);
    }
    b
}
#[test]
fn fake_board_drives_all_diagnostic_views_and_editors() {
    let w = Watch {
        guest: 1,
        address: 0x20002000,
        length: 4,
        access: Access::Write,
        action: Action::Dump,
    };
    let cases = vec![
        (
            Request::View(View::Guests),
            "guests",
            b"guest=0 name=Main\nguest=1 name=D2\n".to_vec(),
        ),
        (
            Request::View(View::Tasks),
            "tasks",
            b"guest=1 task=synthetic state=ready\n".to_vec(),
        ),
        (
            Request::View(View::Events),
            "events",
            b"guest=1 dialog=synthetic-error\n".to_vec(),
        ),
        (Request::View(View::Perf), "perf", b"exits=42\n".to_vec()),
        (
            Request::View(View::Dumps),
            "dumps",
            b"guest=1 saved=1 failed=0\n".to_vec(),
        ),
        (
            Request::DumpList,
            "card ls debug/dumps",
            b"g1-00000001.bin 512\n../bad.bin 4\ng0-00000002.bin 512\n".to_vec(),
        ),
        (
            Request::Dump("g1-00000001.bin".into()),
            "card get debug/dumps/g1-00000001.bin",
            dump(),
        ),
        (
            Request::Capture(1),
            "capture 1",
            b"applied (capture requests are asynchronous)\n".to_vec(),
        ),
        (
            Request::TraceStart {
                mode: TraceMode::Mmio,
                address: 0x1000,
                length: 256,
                seconds: 10,
            },
            "trace mmio 0x1000 256 10",
            b"applied\n".to_vec(),
        ),
        (
            Request::TraceStart {
                mode: TraceMode::All,
                address: 0,
                length: 0,
                seconds: 2,
            },
            "trace start 2",
            b"applied\n".to_vec(),
        ),
        (
            Request::TraceStart {
                mode: TraceMode::Events,
                address: 0,
                length: 0,
                seconds: 3,
            },
            "trace events 3",
            b"applied\n".to_vec(),
        ),
        (Request::TraceStop, "trace stop", b"applied\n".to_vec()),
        (Request::TraceRead, "read trace", trace()),
        (
            Request::Ram {
                guest: 1,
                offset: 16,
                length: 4,
            },
            "read ram@1 16 4",
            vec![1, 2, 3, 4],
        ),
        (
            Request::Watch(w),
            "watch write 0x20002000 4 dump 1",
            b"applied\n".to_vec(),
        ),
        (
            Request::WatchClear(1),
            "watch clear 1",
            b"applied\n".to_vec(),
        ),
    ];
    let (client, server) = support::control_bytes(
        cases
            .iter()
            .map(|(_, c, b)| (c.to_string(), frame(b)))
            .collect(),
    );
    for (req, _, expected) in cases {
        assert_eq!(req.run(&client).unwrap(), expected);
    }
    server.join().unwrap();
    assert_eq!(
        debug::dump_list(b"g1-1.bin 64\ng1-1.bin 64\n../../flash.bin\ng2-1.bin").unwrap(),
        vec!["g1-1.bin"]
    );
}
#[test]
fn optional_features_refusals_and_crc_failures_remain_visible() {
    let (client, server) = support::control_bytes(vec![
        ("tasks".into(), b"err unknown command\n".to_vec()),
        ("events".into(), b"err unsupported\n".to_vec()),
        ("perf".into(), b"err feature unavailable\n".to_vec()),
        ("watch clear 1".into(), b"err detach GDB first\n".to_vec()),
        ("trace stop".into(), b"err access denied\n".to_vec()),
        ("read trace".into(), b"ok 4 00000000\nabcd".to_vec()),
        ("read ram@0 0 4".into(), frame(&[1, 2])),
        ("dumps".into(), b"ok no card\n".to_vec()),
    ]);
    for (req, want) in [
        (Request::View(View::Tasks), "unknown command"),
        (Request::View(View::Events), "unsupported"),
        (Request::View(View::Perf), "unavailable"),
        (Request::WatchClear(1), "detach GDB"),
        (Request::TraceStop, "access denied"),
        (Request::TraceRead, "CRC mismatch"),
        (
            Request::Ram {
                guest: 0,
                offset: 0,
                length: 4,
            },
            "length mismatch",
        ),
    ] {
        assert!(req.run(&client).unwrap_err().to_string().contains(want));
    }
    assert_eq!(
        Request::View(View::Dumps).run(&client).unwrap(),
        b"ok no card\n"
    );
    server.join().unwrap();
}
#[test]
fn decoder_checks_records_tlvs_and_loss_metadata() {
    let b = trace();
    let text = debug::decode(&b).unwrap();
    for want in [
        "counter_hz=1000",
        "overwritten=3",
        "concurrent_misses=2",
        "guest=1",
        "watch/pc",
        "pc=0x20001000",
    ] {
        assert!(text.contains(want));
    }
    let d = dump();
    let text = debug::decode(&d).unwrap();
    for want in [
        "reason=watch(4)",
        "cpsr=",
        "SPSR_fiq=",
        "address=0x00000000",
        "section=99",
        "ff",
    ] {
        assert!(text.contains(want));
    }
    for good in [&b, &d] {
        for i in 0..32 {
            assert!(debug::decode(&good[..i]).is_err());
        }
    }
    let mut bad = b.clone();
    bad[8..16].fill(0);
    assert!(debug::decode(&bad).is_err());
    let mut bad = b.clone();
    bad[32] = 2;
    assert!(debug::decode(&bad).is_err());
    let mut bad = b.clone();
    bad[71] = 1;
    assert!(debug::decode(&bad).is_err());
    let mut bad = b.clone();
    bad[36] = 31;
    assert!(debug::decode(&bad).is_err());
    let mut bad = d.clone();
    bad[36..40].copy_from_slice(&u32::MAX.to_le_bytes());
    assert!(debug::decode(&bad).is_err());
    for cut in [33, 39, 50, d.len() - 1] {
        assert!(debug::decode(&d[..cut]).is_err());
    }
}
#[test]
fn typed_commands_refuse_overflow_injection_and_bad_watch_ranges() {
    for name in [
        "../FLASH.bin",
        "g0-1.bin\nboot",
        "g0-.bin",
        "g2-1.bin",
        "g0-a.bin",
    ] {
        assert!(Request::Dump(name.into()).command().is_err());
    }
    for (address, length) in [(0, 0), (0, 9), (7, 2), (u32::MAX, 1)] {
        assert!(
            Request::Watch(Watch {
                guest: 0,
                address,
                length,
                access: Access::Access,
                action: Action::Start
            })
            .command()
            .is_err()
        );
    }
    assert!(Request::Capture(2).command().is_err());
    assert!(
        Request::TraceStart {
            mode: TraceMode::All,
            address: 0,
            length: 0,
            seconds: 3601
        }
        .command()
        .is_err()
    );
    assert!(
        Request::Ram {
            guest: 0,
            offset: 0,
            length: (debug::MAX_REPLY + 1) as u32
        }
        .command()
        .is_err()
    );
    assert!(
        Request::Ram {
            guest: 0,
            offset: u32::MAX,
            length: 2
        }
        .command()
        .is_err()
    );
    let c = debug::memdiff(16, &[0, 1, 2], &[0, 4, 2]).unwrap();
    assert_eq!(
        c,
        vec![debug::Change {
            offset: 17,
            before: 1,
            after: 4
        }]
    );
    assert!(debug::memdiff(0, &[1], &[]).is_err());
    assert!(debug::memdiff(u32::MAX, &[1], &[2]).is_err());
}
struct Wire {
    input: Cursor<Vec<u8>>,
    sent: Vec<u8>,
}
impl Read for Wire {
    fn read(&mut self, b: &mut [u8]) -> io::Result<usize> {
        self.input.read(b)
    }
}
impl Write for Wire {
    fn write(&mut self, b: &[u8]) -> io::Result<usize> {
        self.sent.extend(b);
        Ok(b.len())
    }
    fn flush(&mut self) -> io::Result<()> {
        Ok(())
    }
}
#[test]
fn framing_is_bounded_and_preserves_coalesced_binary_data() {
    for raw in [
        b"ok 1048577 00000000\n".to_vec(),
        b"ok 4 nope\n".to_vec(),
        b"ok 4 00000000\na".to_vec(),
        b"ok\n"
            .repeat(2000)
            .into_iter()
            .skip(3)
            .map(|_| b'x')
            .collect(),
        b"ok".to_vec(),
        b"err refused\n".to_vec(),
    ] {
        let mut w = BufReader::new(Wire {
            input: Cursor::new(raw),
            sent: vec![],
        });
        assert!(debug::reply(&mut w, "read trace", None).is_err());
    }
    let payload = [0, 255, b'\n', 128];
    let mut w = BufReader::new(Wire {
        input: Cursor::new(frame(&payload)),
        sent: vec![],
    });
    assert_eq!(debug::reply(&mut w, "read trace", None).unwrap(), payload);
    assert_eq!(w.get_ref().sent, b"read trace\n");
}
#[test]
fn selected_board_and_run_are_checked_before_mutations_and_cancel() {
    use icom_hv_desktop::{client::Info, debug::Session};
    let raw = "ok tag=chosen radio=ic7610 lcd=2,1,4";
    let info = Info::parse(raw.into()).unwrap();
    let (client, server) = support::control(vec![
        ("info".into(), format!("{raw}\n")),
        ("capture 1".into(), "ok queued\n".into()),
        (
            "info".into(),
            "ok tag=rebooted radio=ic7610 lcd=2,1,4\n".into(),
        ),
    ]);
    let session = Session::new(client, &info);
    assert_eq!(session.run(&Request::Capture(1)).unwrap(), b"ok queued\n");
    assert!(
        session
            .run(&Request::WatchClear(1))
            .unwrap_err()
            .to_string()
            .contains("run/radio changed")
    );
    server.join().unwrap();
    session.client.cancel();
    assert_eq!(
        session.run(&Request::TraceStop).unwrap_err().kind(),
        std::io::ErrorKind::Interrupted
    );
}
#[test]
fn diagnostic_transactions_authenticate_with_the_selected_boards_pin() {
    use std::{
        io::{BufRead, Write},
        net::TcpListener,
        thread,
    };
    let listener = TcpListener::bind("127.0.0.1:0").unwrap();
    let addr = listener.local_addr().unwrap();
    let server = thread::spawn(move || {
        let (s, _) = listener.accept().unwrap();
        s.set_nonblocking(false).unwrap();
        s.set_read_timeout(Some(std::time::Duration::from_secs(3)))
            .unwrap();
        let mut s = BufReader::new(s);
        let mut line = String::new();
        s.read_line(&mut line).unwrap();
        assert_eq!(line, "auth synthetic-pin\n");
        s.get_mut().write_all(b"ok authenticated\n").unwrap();
        line.clear();
        s.read_line(&mut line).unwrap();
        assert_eq!(line, "tasks\n");
        s.get_mut().write_all(&frame(b"task=synthetic\n")).unwrap();
    });
    let client = icom_hv_desktop::client::Client::with_ports(addr, addr, addr)
        .with_pin("synthetic-pin".into());
    assert_eq!(
        Request::View(View::Tasks).run(&client).unwrap(),
        b"task=synthetic\n"
    );
    server.join().unwrap();
}

#[test]
fn current_crash_and_event_ids_remain_distinct_from_instruction_ids() {
    let mut report = dump();
    report[28..32].copy_from_slice(&8u32.to_le_bytes());
    let mut e = trace()[40..].to_vec();
    e[10] = 12;
    for kind in [9u32, 11] {
        report.extend(kind.to_le_bytes());
        report.extend(32u32.to_le_bytes());
        report.extend(&e);
    }
    let text = debug::decode(&report).unwrap();
    assert!(text.contains("reason=undefined(8)"));
    assert!(text.contains("host-irq(12)"));
    let mut instruction = b"IHVINS1\0".to_vec();
    instruction.extend(1000u64.to_le_bytes());
    for word in [1u32, 32, 1, 1, 16, 1, 1, 0, 0xfcfec000, 2048, 10, 0] {
        instruction.extend(word.to_le_bytes());
    }
    e[11] = 0;
    e[16..20].fill(0);
    e[24..28].fill(0);
    instruction.extend(&e);
    let text = debug::decode(&instruction).unwrap();
    assert!(text.contains("pc(12)"));
    assert!(!text.contains("host-irq"));
    instruction[28..32].copy_from_slice(&2u32.to_le_bytes());
    assert!(debug::decode(&instruction).is_err());
}
