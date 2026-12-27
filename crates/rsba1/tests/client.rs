mod common;
use common::*;
use rsba1::SERIAL;

#[test]
fn login_frequency_read_keepalive_logout_and_reconnect() {
    let mut s = server();
    let mut c = Client::new(42, 1);
    c.start(&mut s, 0);
    let p = c.serial(None, READ);
    c.send(&mut s, 1, &p, 1);
    assert_eq!(civ(&mut s), READ);
    assert!(civ(&mut s).is_empty());
    assert_eq!(s.write_civ(READ), READ.len()); // SCIF0's echo
    assert_eq!(s.write_civ(ANSWER), ANSWER.len());
    s.poll(2);
    let r = take(&mut s);
    assert_eq!(r.len(), 2);
    assert_eq!(&r[0].data()[21..], READ);
    assert_eq!(&r[1].data()[21..], ANSWER);
    assert_eq!(&r[1].data()[16..21], &[0xc1, ANSWER.len() as u8, 0, 0, 1]);
    assert_eq!((seq(r[0].data()), seq(r[1].data())), (1, 2));
    for d in r {
        assert_eq!((d.port, d.peer), (SERIAL, c.peer(1)));
    }
    // Server idles occupy the same counter, pings do not.
    s.poll(1000);
    let r = take(&mut s);
    assert!(
        r.iter()
            .any(|d| d.port == SERIAL && d.data().len() == 16 && seq(d.data()) == 3)
    );
    for k in 0..2 {
        let mut p = c.base(k, 21, 7, 0x1234);
        p[17..21].copy_from_slice(&[9, 8, 7, 6]);
        c.send(&mut s, k, &p, 1001);
        let r = take(&mut s);
        assert_eq!(r.len(), 1);
        assert_eq!(&r[0].data()[6..8], &[0x34, 0x12]);
        assert_eq!(&r[0].data()[16..], &[1, 9, 8, 7, 6]);
    }
    // Reauthentication preserves the session and radio access.
    let p = c.control(64, 5);
    c.send(&mut s, 0, &p, 1002);
    assert_eq!(take(&mut s)[0].data()[21], 5);
    let p = c.control(64, 1);
    c.send(&mut s, 0, &p, 1003);
    assert!(!s.serial_open());
    c.send(&mut s, 1, &c.base(1, 16, 5, 0), 1004);
    let mut next = Client::new(43, 0);
    next.start(&mut s, 1005);
    assert_ne!(next.remote[0], c.remote[0]);
    // A stale packet on the old session cannot affect the replacement.
    let stale = c.serial(None, READ);
    c.send(&mut s, 1, &stale, 1006);
    assert!(civ(&mut s).is_empty());
    let p = next.serial(None, READ);
    next.send(&mut s, 1, &p, 1007);
    assert_eq!(civ(&mut s), READ);
}

#[test]
fn gaps_are_requested_reordered_and_duplicates_do_not_execute_again() {
    let mut s = server();
    let mut c = Client::new(42, 0);
    c.start(&mut s, 0);
    let lost = c.serial(None, &READ[..4]);
    let later = c.serial(None, &READ[4..]);
    c.send(&mut s, 1, &later, 1);
    assert!(civ(&mut s).is_empty());
    let requests = take(&mut s);
    assert_eq!(requests.len(), 2);
    assert_eq!(&requests[0].data()[..8], &[16, 0, 0, 0, 1, 0, 2, 0]);
    c.send(&mut s, 1, &lost, 2);
    c.send(&mut s, 1, &lost, 2);
    assert_eq!(civ(&mut s), READ);
    assert!(civ(&mut s).is_empty());
    s.write_civ(ANSWER);
    s.poll(3);
    let original = take(&mut s).remove(0);
    let request = c.base(1, 16, 1, seq(original.data()));
    c.send(&mut s, 1, &request, 4);
    let repeated = take(&mut s);
    assert_eq!(repeated.len(), 2);
    assert!(repeated.iter().all(|d| d.data() == original.data()));
    // Range wire length is literal 24, despite a single pair being 20 bytes.
    let mut p = c.base(1, 20, 1, 0);
    p[0] = 24;
    p[16..18].copy_from_slice(&1u16.to_le_bytes());
    p[18..20].copy_from_slice(&2u16.to_le_bytes());
    c.send(&mut s, 1, &p, 5);
    let r = take(&mut s);
    assert_eq!(r.len(), 4);
    assert_eq!(r[0].data(), original.data());
    assert_eq!((r[2].data().len(), seq(r[2].data())), (16, 2));
    // Exhausted history supplies the same-sequence idle, not stale CI-V.
    c.send(&mut s, 1, &request, 4000);
    let r = take(&mut s);
    assert_eq!((r[0].data().len(), seq(r[0].data())), (16, 1));
}

#[test]
fn second_client_is_refused_without_displacing_the_first() {
    let mut s = server();
    let mut owner = Client::new(42, 0);
    owner.start(&mut s, 0);
    let mut other = Client::new(43, 1);
    other.handshake(&mut s, 0, 1);
    let p = other.login();
    other.send(&mut s, 0, &p, 1);
    let r = take(&mut s);
    assert_eq!(&r[0].data()[..8], &[96, 0, 0, 0, 0, 0, 1, 0]);
    let p = other.control(64, 5);
    other.send(&mut s, 0, &p, 2);
    let r = take(&mut s);
    assert_eq!(r[0].data().len(), 80);
    assert_eq!(&r[0].data()[48..51], &[0xff; 3]);
    other.send(&mut s, 0, &other.base(0, 16, 5, 0), 3);
    let p = owner.serial(None, READ);
    owner.send(&mut s, 1, &p, 4);
    assert_eq!(civ(&mut s), READ);
}

#[test]
fn bad_credentials_tokens_and_unopened_serial_never_reach_radio() {
    let mut s = server();
    let mut c = Client::new(42, 0);
    c.handshake(&mut s, 0, 0);
    let mut p = c.login();
    p[80] ^= 1;
    c.send(&mut s, 0, &p, 0);
    assert_eq!(&take(&mut s)[0].data()[48..52], &[0xff, 0xff, 0xff, 0xfe]);
    s.poll(5000);
    c = Client::new(42, 0);
    c.authenticate(&mut s, 5001);
    let mut p = c.control(144, 3);
    p[26] ^= 1;
    c.send(&mut s, 0, &p, 5002);
    assert!(take(&mut s).is_empty());
    let p = c.serial(None, READ);
    c.send(&mut s, 1, &p, 5003);
    assert!(civ(&mut s).is_empty());
    assert!(!s.serial_open());
}

#[test]
fn well_framed_civ_now_reaches_the_radio_including_former_tx_commands() {
    // TX gate removed (21 Dec 2026): tx_guard::civ is framing-only
    // now, so every well-formed command - keying included - reaches the
    // radio's own civ() queue instead of drawing an NG reply.
    let mut s = server();
    let mut c = Client::new(42, 0);
    c.start(&mut s, 0);
    for body in [
        &[0x1c, 0, 1][..],
        &[0x1c, 1, 2],
        &[0x16, 0x46, 1],
        &[0x17, 0x41],
        &[0x1a, 5, 0, 0, 1],
    ] {
        let mut f = vec![0xfe, 0xfe, 0x94, 0xe0];
        f.extend_from_slice(body);
        f.push(0xfd);
        let p = c.serial(None, &f);
        c.send(&mut s, 1, &p, 1);
        assert_eq!(civ(&mut s), f);
    }
    let p = c.serial(None, &READ.repeat(2));
    c.send(&mut s, 1, &p, 2);
    assert_eq!(civ(&mut s), READ);
    assert_eq!(civ(&mut s), READ);
    let p = c.serial(Some(false), &[]);
    c.send(&mut s, 1, &p, 3);
    assert!(!s.serial_open());
}

#[test]
fn malformed_packets_audio_timeouts_and_lost_login_are_bounded() {
    let mut s = server();
    let mut c = Client::new(42, 0);
    c.handshake(&mut s, 0, 0);
    let p = c.login();
    c.send(&mut s, 0, &p, 0);
    let first = take(&mut s).remove(0);
    c.send(&mut s, 0, &p, 1);
    assert_eq!(take(&mut s)[0].data(), first.data());
    for n in 0..=256 {
        let p = c.base(0, n.max(16), 0, 2);
        c.send(&mut s, 0, &p[..n], 2);
    }
    let p = c.base(0, 16, 3, 0);
    s.receive(3, 50003, c.peer, &p);
    assert!(take(&mut s).is_empty());
    s.poll(10_002);
    let mut c = Client::new(43, 1);
    c.start(&mut s, 10_003);
}

#[test]
fn twenty_packet_burst_and_full_civ_queue_apply_backpressure() {
    let mut s = server();
    let mut c = Client::new(42, 0);
    c.start(&mut s, 0);
    // More than the real client's startup burst, enough to fill byte queues.
    let frames = READ.repeat(30);
    for _ in 0..20 {
        let p = c.serial(None, &frames);
        c.send(&mut s, 1, &p, 1);
    }
    let mut got = 0;
    for _ in 0..25 {
        while !civ(&mut s).is_empty() {
            got += 1;
        }
        s.poll(2);
        take(&mut s);
    }
    assert_eq!(got, 600);
}

#[test]
fn serial_outer_sequence_wraps_through_zero_without_replaying_a_command() {
    let mut s = server();
    let mut c = Client::new(42, 0);
    c.start(&mut s, 0);
    for _ in 2..=65535 {
        let p = c.base(1, 16, 0, c.outer[1]);
        c.outer[1] = c.outer[1].wrapping_add(1);
        c.send(&mut s, 1, &p, 1);
    }
    assert_eq!(c.outer[1], 0);
    let p = c.serial(None, READ);
    c.send(&mut s, 1, &p, 2);
    c.send(&mut s, 1, &p, 2);
    assert_eq!(civ(&mut s), READ);
    assert!(civ(&mut s).is_empty());
}

#[test]
fn partial_frames_remain_whole_when_queues_fill_and_logout_always_releases_them() {
    let mut s = server();
    let mut c = Client::new(42, 0);
    c.start(&mut s, 0);
    // Arrange an almost-full CI-V queue, then finish an earlier partial
    // frequency write in a packet that also has many complete reads.
    for n in [30, 30, 30, 30, 30, 30, 30, 30, 30, 30, 2] {
        let p = c.serial(None, &READ.repeat(n));
        c.send(&mut s, 1, &p, 1);
    }
    let frequency = [0xfe, 0xfe, 0x94, 0xe0, 5, 0, 0, 0x10, 0x14, 0, 0xfd];
    let p = c.serial(None, &frequency[..10]);
    c.send(&mut s, 1, &p, 1);
    let mut data = vec![0xfd];
    data.extend(READ.repeat(38));
    data.extend(&READ[..5]);
    let p = c.serial(None, &data);
    c.send(&mut s, 1, &p, 1);
    let p = c.serial(None, &[0xfd]);
    c.send(&mut s, 1, &p, 1);
    let mut got = Vec::new();
    for _ in 0..20 {
        loop {
            let f = civ(&mut s);
            if f.is_empty() {
                break;
            }
            got.push(f);
        }
        s.poll(2);
        take(&mut s);
    }
    let mut expected = vec![READ.to_vec(); 302];
    expected.push(frequency.to_vec());
    expected.extend(vec![READ.to_vec(); 39]);
    assert_eq!(got, expected);
    // A filled data queue must never prevent token release on control.
    for _ in 0..20 {
        let p = c.serial(None, &READ.repeat(30));
        c.send(&mut s, 1, &p, 3);
    }
    let p = c.control(64, 1);
    c.send(&mut s, 0, &p, 4);
    assert!(!s.serial_open());
    assert!(civ(&mut s).is_empty());
}

fn audio_handshake(s: &mut rsba1::Server, c: &Client, now: u64, port: u16) -> (rsba1::Peer, u32, u32) {
    let peer = rsba1::Peer { port, ..c.peer };
    let local = 0x12345003;
    s.receive(now, rsba1::AUDIO, peer, &packet(16, 3, 0, local, 0));
    let r = take(s);
    assert_eq!(r.len(), 1);
    let remote = u32::from_be_bytes(r[0].data()[8..12].try_into().unwrap());
    s.receive(now, rsba1::AUDIO, peer, &packet(16, 6, 1, local, remote));
    assert_eq!(take(s)[0].data()[4], 6);
    (peer, local, remote)
}

#[test]
fn kappanhang_audio_cadence_payload_retransmit_and_receive_only_teardown() {
    let mut s = server();
    let mut c = Client::new(42, 2);
    c.start(&mut s, 0);
    let (peer, local, remote) = audio_handshake(&mut s, &c, 0, rsba1::AUDIO);
    let pcm = core::array::from_fn(|i| i as i16 - 480);
    let mut seen = Vec::new();
    for now in 0..101 {
        s.poll(now);
        s.write_audio(now, &pcm);
        for d in take(&mut s).into_iter().filter(|d| d.port == rsba1::AUDIO) {
            assert_eq!(d.peer, peer);
            let b = d.data();
            assert_eq!(u32::from_le_bytes(b[..4].try_into().unwrap()) as usize, b.len());
            assert_eq!(b[16], 0x80);
            assert_eq!(u16::from_be_bytes(b[22..24].try_into().unwrap()) as usize, b.len()-24);
            seen.push((now, d));
        }
    }
    assert_eq!(seen.iter().map(|(t,d)| (*t,d.data().len())).collect::<Vec<_>>(),
        (1..=5).flat_map(|i| [(i*20,1388),(i*20,580)]).collect::<Vec<_>>());
    for (i, pair) in seen.chunks_exact(2).enumerate() {
        let samples = pair.iter().flat_map(|(_,d)| d.data()[24..].chunks_exact(2).map(|b| i16::from_le_bytes([b[0],b[1]]))).collect::<Vec<_>>();
        assert_eq!(samples, pcm);
        assert_eq!(seq(pair[0].1.data()), i as u16*2+1);
        assert_eq!(u16::from_be_bytes(pair[0].1.data()[18..20].try_into().unwrap()), i as u16*2);
    }
    s.receive(101, rsba1::AUDIO, peer, &packet(16,1,1,local,remote));
    let r = take(&mut s);
    assert_eq!(r.len(),2);
    assert_eq!(r[0].data(),seen[0].1.data());
    // Incoming PCM, including the exact accepted RX sizes, is discarded.
    for n in [24, 580, 1388] {
        let mut tx = packet(n,0,1,local,remote);
        tx[16] = 0x80;
        s.receive(102,rsba1::AUDIO,peer,&tx);
    }
    assert!(civ(&mut s).is_empty());
    assert!(take(&mut s).is_empty());
    let close = c.serial(Some(false), &[]);
    c.send(&mut s,1,&close,103);
    assert!(!s.audio_open());
    assert!(!s.write_audio(120,&pcm));
    assert!(take(&mut s).is_empty());
    let logout = c.control(64,1);
    c.send(&mut s,0,&logout,104);
    let mut c = Client::new(43,0);
    c.start(&mut s,105);
    audio_handshake(&mut s,&c,105,rsba1::AUDIO);
    assert!(s.audio_open());
    s.poll(10_106);
    assert!(!s.audio_open());
}

#[test]
fn audio_requires_grant_same_interface_port_and_supported_format() {
    let mut s = server();
    let mut c = Client::new(42,0);
    let p = packet(16,3,0,123,0);
    s.receive(0,rsba1::AUDIO,rsba1::Peer{port:rsba1::AUDIO,..c.peer},&p);
    assert!(take(&mut s).is_empty());
    c.authenticate(&mut s,0);
    let mut request = c.control(144,3);
    request[32..48].copy_from_slice(&c.id);
    request[96..112].copy_from_slice(&USER);
    request[124..128].copy_from_slice(&50002u32.to_be_bytes());
    request[128..132].copy_from_slice(&50003u32.to_be_bytes());
    request[112] = 1;
    request[114] = 4;
    request[116..120].copy_from_slice(&16000u32.to_be_bytes());
    c.send(&mut s,0,&request,0);
    assert_eq!(&take(&mut s)[0].data()[48..52], &[0xff;4]);
    c.grant(&mut s,1);
    for peer in [rsba1::Peer{port:50004,..c.peer},rsba1::Peer{port:50003,interface:1,..c.peer}] {
        s.receive(1,rsba1::AUDIO,peer,&p);
        assert!(take(&mut s).is_empty());
    }
}

#[test]
fn a_transmit_stream_request_is_granted_like_any_other_now() {
    // TX gate removed (21 Dec 2026): tx_guard::rsba1_receive_only is
    // now a pass-through (the native IC-705/IC-7610 RS-BA1 server honours
    // this flag; there is no RF output behind the grant), so the stream
    // request with tx_enable=1 is granted exactly like an RX-only one.
    let mut s = server();
    let mut c = Client::new(42, 0);
    c.authenticate(&mut s, 0);
    let mut request = c.control(144, 3);
    request[32..48].copy_from_slice(&c.id);
    request[96..112].copy_from_slice(&USER);
    request[112..116].copy_from_slice(&[1, 1, 4, 4]);
    request[116..120].copy_from_slice(&48000u32.to_be_bytes());
    request[124..128].copy_from_slice(&50002u32.to_be_bytes());
    request[128..132].copy_from_slice(&50003u32.to_be_bytes());
    c.send(&mut s, 0, &request, 1);
    let replies = take(&mut s);
    assert_eq!(replies.len(), 1);
    let r = replies[0].data();
    assert_eq!(r.len(), 144);
    assert_eq!(r[20], 3);
    assert_eq!(&r[64..71], c.name);
    assert_eq!(r[96], 1);
    // Granting the request does not itself open either stream - that still
    // needs the client's own follow-up packet on each, unrelated to TX.
    assert!(!s.serial_open() && !s.audio_open());
    let mut log = String::new();
    tx_guard::log(&mut log).unwrap();
    assert!(log.split_whitespace().any(|v| v == "network-transmit=0"));
}

#[test]
fn scope_output_controls_and_ptt_now_all_reach_the_radio() {
    // TX gate removed: PTT (0x1c 0 1) and the scope commands once past the
    // RX allowlist now all reach civ() unchanged, like any other command.
    let mut s = server();
    let mut c = Client::new(42,0);
    c.start(&mut s,0);
    for body in [&[0x27,0][..],&[0x27,0x10,1],&[0x27,0x11,1],
                 &[0x27,0x11,2],&[0x27,0x12,1],&[0x1c,0,1]] {
        let mut f=vec![0xfe,0xfe,0x94,0xe0]; f.extend_from_slice(body); f.push(0xfd);
        let p=c.serial(None,&f); c.send(&mut s,1,&p,1);
        assert_eq!(civ(&mut s),f);
    }
}

#[test]
fn unconfigured_listener_never_authenticates_zero_credentials() {
    let mut s = rsba1::Server::new(rsba1::Config::disabled(0x12345678));
    let mut c = Client::new(42,0);
    c.handshake(&mut s,0,0);
    let mut p = c.login(); p[64..96].fill(0);
    c.send(&mut s,0,&p,0);
    assert_eq!(&take(&mut s)[0].data()[48..52], &[0xff,0xff,0xff,0xfe]);
}
