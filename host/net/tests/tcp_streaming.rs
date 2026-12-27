//! Firmware-free real TCP: three minutes per service/policy plus FIN/reconnect.
//! Control uses its production framing/auth/parser helpers; board dispatch is
//! covered by the separate loopback QEMU harness, not emulated in this test.
include!("support/settings_ethernet.rs");
include!("support/tcp_pair.rs");
use bcm2710_net::{
    access, audio, ctl, ctl_stream, links, pointer_service, settings, tcp_close, usb_service,
};
use hv_core::pcm::PcmSink;
use std::sync::atomic::Ordering;

const DURATION_MS: i64 = 180_000;
const PIN: &[u8] = b"invented-test-token";

struct Mover {
    client: bool,
    guard: access::Guard,
    usb: Option<bcm2710_net::serial7300::Service>,
}
fn step<const I: usize, const O: usize>(
    p: &mut Pair,
    port: u16,
    link: &links::Link<I, O>,
    mover: &mut Mover,
) {
    let now = p.time as u64;
    if let Some(service) = &mut mover.usb {
        service.step_link_at(&mut p.server, link, true, now);
    } else {
        usb_service::step_guarded_at(
            p.server(),
            port,
            &mut mover.client,
            link,
            &mut mover.guard,
            now,
        );
    }
}
fn establish<const I: usize, const O: usize>(
    p: &mut Pair,
    port: u16,
    link: &links::Link<I, O>,
    mover: &mut Mover,
    policy: u8,
) {
    step(p, port, link, mover);
    if policy == 1 {
        assert!(
            !link.is_connected(),
            "unauthenticated port {port} reached core 0"
        );
        let mut auth = b"auth ".to_vec();
        auth.extend(PIN);
        auth.push(b'\n');
        p.send(&auth);
        step(p, port, link, mover);
        p.poll();
        assert_eq!(p.received(), b"ok authenticated\n");
    }
    assert!(link.is_connected());
}
fn byte_stream<const I: usize, const O: usize>(port: u16, link: &links::Link<I, O>, policy: u8) {
    let mut mover = Mover {
        client: false,
        guard: access::Guard::new(),
        usb: None,
    };
    let mut p = Pair::with_factory(port, |sockets| {
        if port == 7309 {
            let service = bcm2710_net::serial7300::Service::new(
                sockets,
                Box::leak(vec![0; 8192].into_boxed_slice()),
                Box::leak(vec![0; 4096].into_boxed_slice()),
                0,
            );
            let h = service.handle;
            mover.usb = Some(service);
            h
        } else {
            sockets.add(socket(4096))
        }
    });
    p.server()
        .set_timeout(Some(smoltcp::time::Duration::from_secs(20)));
    p.server()
        .set_keep_alive(Some(smoltcp::time::Duration::from_secs(5)));
    let clients_before = link.clients.load(Ordering::Relaxed);
    let mut seen = 0;
    establish(&mut p, port, link, &mut mover, policy);
    link.change(&mut seen);
    // RF carries both raw-IQ and demodulated-audio wire formats. The 7300
    // consumes A (the external bridge demodulates); the 7610 consumes I.
    let mut frame = b"RFI\0".to_vec();
    frame.extend(972u32.to_le_bytes());
    frame.extend(12000u32.to_le_bytes());
    frame.extend(14_074_000f64.to_le_bytes());
    frame.extend([0x17; 960]);
    frame.extend(b"RFA\0");
    frame.extend(484u32.to_le_bytes());
    frame.extend(12000u32.to_le_bytes());
    frame.extend([0x19; 480]);
    let data: &[u8] = if port == links::RF_PORT {
        &frame
    } else {
        b"status\n"
    };
    let reply: &[u8] = if port == links::RF_PORT {
        b"status listening=1 scope=1\n"
    } else {
        b"ok status\n"
    };
    let mut got = [0; 2048];
    let start = p.time;
    let before = link.bytes_in.load(Ordering::Relaxed);
    let mut frames = 0;
    while p.time - start < DURATION_MS {
        p.send(data);
        step(&mut p, port, link, &mut mover);
        assert_eq!(link.receive(&mut got), data.len());
        assert_eq!(&got[..data.len()], data);
        assert_eq!(link.from_radio.push(reply), reply.len());
        step(&mut p, port, link, &mut mover);
        p.poll();
        assert_eq!(p.received(), reply);
        assert_eq!(
            p.server().state(),
            tcp::State::Established,
            "port {port} frame {frames}"
        );
        assert_eq!(link.change(&mut seen), links::Change::default());
        p.time += 4; // 20 ms per source frame, including the two poll passes.
        frames += 1;
    }
    assert_eq!(
        link.bytes_in.load(Ordering::Relaxed) - before,
        frames * data.len() as u32
    );
    assert_eq!(link.clients.load(Ordering::Relaxed) - clients_before, 1);
    // A full radio ring must apply TCP backpressure without closing a client.
    while link.to_radio.free() > 0 {
        link.to_radio.push(&got);
    }
    p.send(data);
    step(&mut p, port, link, &mut mover);
    assert!(p.server().can_recv());
    p.time += 1000;
    p.poll();
    assert_eq!(p.server().state(), tcp::State::Established);
    link.to_radio.clear();
    step(&mut p, port, link, &mut mover);
    assert_eq!(link.receive(&mut got), data.len());
    p.close(false);
    step(&mut p, port, link, &mut mover);
    p.poll();
    p.reconnect(port, |p| step(p, port, link, &mut mover));
    establish(&mut p, port, link, &mut mover, policy);
    assert_eq!(
        link.change(&mut seen),
        links::Change {
            gone: true,
            came: true
        }
    );
    p.send(data);
    step(&mut p, port, link, &mut mover);
    assert_eq!(link.receive(&mut got), data.len());
    p.close(true);
    step(&mut p, port, link, &mut mover);
    assert!(!link.is_connected());
    println!(
        "port={port} access={policy}: {frames} frames, {} ms, FIN/reconnect <100 ms, RST released",
        p.time - start
    );
}

fn rf_fin_before_first_tick(policy: u8) {
    let port = links::RF_PORT;
    let link = &links::RF;
    let mut p = Pair::with_tx(port, 4096);
    let mut mover = Mover {
        client: false,
        guard: access::Guard::new(),
        usb: None,
    };
    let frame = b"RFL\0\x04\0\0\0\x18\xfc\xff\xff";
    let mut data = Vec::new();
    if policy == 1 {
        data.extend(b"auth ");
        data.extend(PIN);
        data.push(b'\n');
    }
    data.extend(frame);
    p.send(&data);
    p.close(false);
    step(&mut p, port, link, &mut mover);
    assert_eq!(p.server().state(), tcp::State::CloseWait);
    link.change(&mut 0);
    let mut got = [0; 32];
    assert_eq!(link.receive(&mut got), frame.len());
    assert_eq!(&got[..frame.len()], frame);
    link.from_radio.push(b"status listening=1 scope=0\n");
    step(&mut p, port, link, &mut mover);
    p.poll();
    let mut expected = Vec::new();
    if policy == 1 {
        expected.extend(b"ok authenticated\n");
    }
    expected.extend(b"status listening=1 scope=0\n");
    assert_eq!(p.received(), expected);
    p.reconnect(port, |p| step(p, port, link, &mut mover));
    establish(&mut p, port, link, &mut mover, policy);
    p.close(true);
    step(&mut p, port, link, &mut mover);
    assert!(!link.is_connected());
}

fn pointer_stream(policy: u8) {
    let mut p = Pair::new(7303);
    let mut service = pointer_service::Service::new(p.h);
    service.step_socket(p.server(), 0);
    if policy == 1 {
        p.send(b"pointer 12 34 down\n");
        service.step_socket(p.server(), 1);
        p.poll();
        assert_eq!(p.received(), b"err authentication required\n");
        assert_eq!(service.lines(), 0);
        let mut auth = b"auth ".to_vec();
        auth.extend(PIN);
        auth.push(b'\n');
        p.send(&auth);
        service.step_socket(p.server(), 2);
        p.poll();
        assert_eq!(p.received(), b"ok authenticated\n");
    }
    let start = p.time;
    while p.time - start < DURATION_MS {
        p.send(b"pointer 12 34 down\n");
        let now = p.time as u64;
        service.step_socket(p.server(), now);
        assert!(service.word().down);
        assert_eq!(p.server().state(), tcp::State::Established);
        p.time += 92;
    }
    p.close(false);
    service.step_socket(p.server(), 180001);
    p.poll();
    p.reconnect(7303, |p| service.step_socket(p.server(), 180002));
    assert!(!service.word().present);
    service.step_socket(p.server(), 180003);
    if policy == 1 {
        let mut auth = b"auth ".to_vec();
        auth.extend(PIN);
        auth.push(b'\n');
        p.send(&auth);
        service.step_socket(p.server(), 180004);
        p.poll();
        assert_eq!(p.received(), b"ok authenticated\n");
    }
    p.send(b"pointer 56 78 up\n");
    service.step_socket(p.server(), 180005);
    assert!(service.word().present);
    assert!(!service.word().down);
    p.close(true);
    service.step_socket(p.server(), 180006);
    assert!(!service.word().present);
    println!("port=7303 access={policy}: 180 s, FIN/reconnect <100 ms, pointer released");
}

// Only the framing boundary is run here; no board command or RAM access.
fn control_step(p: &mut Pair, session: &mut access::Session, line: &mut ctl_stream::Line) {
    let peer = access::peer(p.server());
    let now = p.time as u64;
    while p.server().can_recv() {
        let mut byte = [0];
        p.server().recv_slice(&mut byte).unwrap();
        if let Some(n) = line.push(byte[0]) {
            let n = n.unwrap();
            let auth = session.control(&line.bytes[..n], peer, now).unwrap();
            let response: &[u8] = if auth {
                b"ok authenticated\n"
            } else {
                assert!(matches!(ctl::parse(&line.bytes[..n]), Ok(ctl::Cmd::Info)));
                b"ok synthetic-control\n"
            };
            p.server().send_slice(response).unwrap();
            line.clear();
        }
    }
    tcp_close::finish(p.server(), true);
}
fn control_stream(policy: u8) {
    let mut p = Pair::new(7305);
    let mut session = access::Session::new();
    let mut line = ctl_stream::Line::new();
    if policy == 1 {
        let mut auth = b"auth ".to_vec();
        auth.extend(PIN);
        auth.push(b'\n');
        p.send(&auth);
        control_step(&mut p, &mut session, &mut line);
        p.poll();
        assert_eq!(p.received(), b"ok authenticated\n");
    }
    let start = p.time;
    while p.time - start < DURATION_MS {
        p.send(b"in");
        control_step(&mut p, &mut session, &mut line);
        p.send(b"fo\n");
        control_step(&mut p, &mut session, &mut line);
        p.poll();
        assert_eq!(p.received(), b"ok synthetic-control\n");
        assert_eq!(p.server().state(), tcp::State::Established);
        p.time += 76;
    }
    p.close(false);
    control_step(&mut p, &mut session, &mut line);
    p.poll();
    p.reconnect(7305, |p| p.server().listen(7305).unwrap());
    session.reset();
    line.clear();
    if policy == 1 {
        assert!(!session.allowed(access::peer(p.server())));
        let mut auth = b"auth ".to_vec();
        auth.extend(PIN);
        auth.push(b'\n');
        p.send(&auth);
        control_step(&mut p, &mut session, &mut line);
        p.poll();
        assert_eq!(p.received(), b"ok authenticated\n");
    }
    p.send(b"info\n");
    control_step(&mut p, &mut session, &mut line);
    p.poll();
    assert_eq!(p.received(), b"ok synthetic-control\n");
    println!(
        "port=7305 access={policy}: 180 s of production framing/auth/parser, FIN/reconnect <100 ms"
    );
}

fn audio_stream() {
    let mut p = Pair::with_tx(7308, 8192);
    let ring = audio::AudioRing::<8>::new();
    ring.configure(1);
    let mut service = audio::Service::new(p.h);
    service.step_ring(&mut p.server, p.time, &ring);
    let start = p.time;
    let mut frames = 0;
    while p.time - start < DURATION_MS {
        ring.push(&[123; speaker_wire::SAMPLES]);
        service.step_ring(&mut p.server, p.time, &ring);
        p.poll();
        let bytes = p.received();
        let header =
            speaker_wire::Header::parse(bytes[..speaker_wire::HEADER].try_into().unwrap()).unwrap();
        assert_eq!(header.sequence, frames);
        assert_eq!(bytes.len(), speaker_wire::HEADER + header.pcm_bytes());
        assert!(
            bytes[speaker_wire::HEADER..]
                .chunks_exact(2)
                .all(|b| b == 123i16.to_le_bytes())
        );
        assert_eq!(p.server().state(), tcp::State::Established);
        p.time += 12;
        frames += 1;
    }
    assert_eq!(ring.dropped.load(Ordering::Relaxed), 0);
    p.close(false);
    service.step_ring(&mut p.server, p.time, &ring);
    p.poll();
    p.reconnect(7308, |p| service.step_ring(&mut p.server, p.time, &ring));
    service.step_ring(&mut p.server, p.time, &ring);
    ring.push(&[321; speaker_wire::SAMPLES]);
    service.step_ring(&mut p.server, p.time, &ring);
    p.poll();
    assert_eq!(
        p.received().len(),
        speaker_wire::HEADER + speaker_wire::SAMPLES * 2
    );
    println!("port=7308: {frames} frames, 180 s, no drops, FIN/reconnect <100 ms");
}

#[test]
fn all_seven_services_stream_and_reconnect_under_each_access_policy() {
    // Settings and RF ownership are global; keep the whole matrix in one test.
    settings::initialize(Ok(None)).unwrap();
    for policy in 0..=2 {
        // Access changes must cross the explicit, verified-save gate. Runtime
        // publication deliberately cannot edit access/PIN/hosts anymore.
        let command = match policy {
            0 => "access open".to_owned(),
            1 => format!("access token {}", core::str::from_utf8(PIN).unwrap()),
            _ => "access hosts 10.0.0.2".to_owned(),
        };
        settings::update(&command, |_| Ok(())).unwrap();
        assert_eq!(settings::snapshot().access, policy);
        settings::RF_ENABLED.store(true, Ordering::Relaxed);
        for port in [7300, 7302, 7309] {
            byte_stream(port, &links::Link::<4096, 4096>::new(), policy);
        }
        byte_stream(7301, &links::RF, policy);
        rf_fin_before_first_tick(policy);
        pointer_stream(policy);
        control_stream(policy);
        audio_stream(); // Receive-only: no authentication preamble on 7308.
    }
    settings::update("access open", |_| Ok(())).unwrap();
}
