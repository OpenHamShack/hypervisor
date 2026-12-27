//! No firmware, devices or network outside two in-memory smoltcp peers.
#![cfg(feature = "pi400")]
include!("support/settings_ethernet.rs");
use bcm2710_net::{netboot::{self, http::Url, Client}, netboot_wire as wire, radios};
use std::{cell::Cell, sync::atomic::Ordering};

fn image() -> Vec<u8> {
    let mut b = cardstore::image::fixture(8192, 0x39);
    b[4..8].copy_from_slice(&wire::MARKER.to_le_bytes());
    b
}
fn descriptor() -> Vec<u8> {
    let mut b = vec![0; 256];
    b[..8].copy_from_slice(b"IHVNBL01");
    b[8..12].copy_from_slice(&8192u32.to_le_bytes());
    let url = b"http://10.0.0.1:8080/versions/one/catalog.bin";
    b[16..16+url.len()].copy_from_slice(url);
    let crc = wire::crc(&b[..252]);
    b[252..].copy_from_slice(&crc.to_le_bytes());
    b
}
#[test]
fn format_rejects_bad_addresses_corruption_and_card_capable_images() {
    assert_eq!(wire::crc(b"123456789"), 0xcbf43926);
    assert_eq!(wire::POLICY, zboot_slots::policy::ADDRESS);
    assert_eq!(zboot_slots::policy::Policy::decode(&wire::network_policy()),
        Some(zboot_slots::policy::Policy { medium: zboot_slots::policy::NETWORK, id: 0 }));
    let mut d = descriptor();
    assert_eq!(wire::Descriptor::parse(&d).unwrap().picker_len, 8192);
    d[50] ^= 1;
    assert!(wire::Descriptor::parse(&d).is_err());
    let mut m = cardstore::handoff::Mailbox { image: wire::STAGING as u64, len: 8192, crc: 123 }.encode();
    assert_eq!(wire::mailbox(&m), Some((wire::STAGING, 8192, 123)));
    m[8] ^= 1;
    assert!(wire::mailbox(&m).is_none());
    m = cardstore::handoff::Mailbox { image: 0x4000000, len: 8192, crc: 123 }.encode();
    assert!(wire::mailbox(&m).is_none());
    let good = image();
    netboot::check_image(&good, good.len(), wire::crc(&good)).unwrap();
    let mut card = good.clone();
    card[4..8].fill(0);
    assert!(netboot::check_image(&card, card.len(), wire::crc(&card)).is_err());
    card = good.clone();
    card[500] ^= 1;
    assert!(netboot::check_image(&card, card.len(), wire::crc(&good)).is_err());
    assert!(netboot::check_image(&good, good.len()+1, wire::crc(&good)).is_err());
    assert!(wire::Catalog::parse(b"bad").is_err());
}
#[test]
fn no_local_card_probe_read_or_write_can_run_in_network_mode() {
    let probes = Cell::new(0);
    // Every operation routes through the same production open gate. A denied
    // open cannot initialize EMMC2, probe sectors or reach any FAT operation.
    for operation in ["install", "put", "trial", "settings", "eeprom", "flash", "guest-sd", "boot-history", "USB-install", "read"] {
        let result = netboot::local_card(true, || { probes.set(probes.get()+1); Ok(operation) });
        assert_eq!(result, Err(wire::READ_ONLY));
    }
    assert_eq!(probes.get(), 0);
    assert_eq!(netboot::local_card(false, || { probes.set(1); Ok(42) }), Ok(42));
    assert_eq!(probes.get(), 1);
}

#[derive(Clone, Copy, Debug)]
enum End { Good, Truncated, Corrupt, Unmarked, Timeout, WrongLength }
#[test]
fn production_http_client_downloads_pinned_release_and_never_accepts_partial_or_wrong_images() {
    for end in [End::Good, End::Truncated, End::Corrupt, End::Unmarked, End::Timeout, End::WrongLength] {
        radios::ON_CARD.store(0, Ordering::Release);
        radios::LIST_WANTED.store(false, Ordering::Release);
        radios::LAUNCH.store(0, Ordering::Release);
        let failures = radios::failure().0;
        let a: Frames = Default::default();
        let b: Frames = Default::default();
        let mut pi = Nic { rx: a.clone(), tx: b.clone() };
        let mut server_nic = Nic { rx: b, tx: a };
        let mut iface = interface(&mut pi, 2);
        let mut host_iface = interface(&mut server_nic, 1);
        let mut storage = [SocketStorage::EMPTY];
        let mut sockets = SocketSet::new(&mut storage[..]);
        let handle = sockets.add(socket(2048));
        let mut host_storage = [SocketStorage::EMPTY];
        let mut hosts = SocketSet::new(&mut host_storage[..]);
        let peer = hosts.add(socket(32768));
        hosts.get_mut::<tcp::Socket>(peer).listen(8080).unwrap();
        let mut client = Client::new(handle, Url::parse("http://10.0.0.1:8080/versions/one/catalog.bin"), true);
        let good = image();
        let crc = wire::crc(&good);
        let mut catalog = Vec::from(*b"IHVNBC01");
        catalog.extend_from_slice(&(good.len() as u32).to_le_bytes());
        catalog.extend_from_slice(&crc.to_le_bytes());
        catalog.resize(40, 0);
        let mut out = vec![0; 16384];
        let mut request = Vec::new();
        let mut response = Vec::new();
        let mut sent = 0;
        let mut launched = false;
        let mut completed = None;
        let mut requests = Vec::new();
        for tick in 1..40_000u64 {
            let now = tick * 1000;
            let instant = Instant::from_micros(now as i64);
            iface.poll(instant, &mut pi, &mut sockets);
            host_iface.poll(instant, &mut server_nic, &mut hosts);
            let s = hosts.get_mut::<tcp::Socket>(peer);
            if !s.is_open() {
                s.listen(8080).unwrap();
                request.clear(); response.clear(); sent = 0;
            }
            while s.can_recv() {
                let mut buf = [0; 1024];
                let n = s.recv_slice(&mut buf).unwrap();
                request.extend_from_slice(&buf[..n]);
            }
            if response.is_empty() && request.ends_with(b"\r\n\r\n") {
                let line = core::str::from_utf8(&request).unwrap().lines().next().unwrap().to_string();
                requests.push(line.clone());
                let mut data = if line == "GET /versions/one/catalog.bin HTTP/1.0" {
                    catalog.clone()
                } else {
                    assert_eq!(line, "GET /versions/one/radios/ic7300.img HTTP/1.0");
                    let mut bytes = good.clone();
                    match end {
                        End::Corrupt => bytes[500] ^= 1,
                        End::Unmarked => bytes[4..8].fill(0),
                        _ => {}
                    }
                    bytes
                };
                let is_image = data.len() != 40;
                let length = data.len() + usize::from(is_image && matches!(end, End::WrongLength));
                response = format!("HTTP/1.0 200 OK\r\nContent-Length: {length}\r\n\r\n").into_bytes();
                if is_image && matches!(end, End::Truncated) { data.truncate(data.len()/2); }
                if is_image && matches!(end, End::Timeout) { data.clear(); }
                response.extend(data);
            }
            if s.can_send() && sent < response.len() {
                sent += s.send_slice(&response[sent..]).unwrap();
            }
            if !response.is_empty() && sent == response.len() && !(launched && matches!(end, End::Timeout)) { s.close(); }
            if !launched && radios::ON_CARD.load(Ordering::Acquire) == radios::LISTED | 1 {
                launched = true;
                radios::LAUNCH.store(1, Ordering::Release);
            }
            if let Some(done) = client.step(&mut sockets, &mut iface, &mut out, true, true, now) { completed = Some(done); break; }
            if launched && radios::failure().0 != failures { break; }
        }
        assert!(launched, "{end:?}: catalog did not load");
        assert_eq!(requests.len(), 2, "{end:?}: no unpinned URL or extra request expected");
        if matches!(end, End::Good) {
            assert_eq!(completed, Some((good.len(), crc)));
            assert_eq!(&out[..good.len()], good.as_slice());
        } else {
            assert_eq!(completed, None, "{end:?}");
            assert_ne!(radios::failure().0, failures, "{end:?}");
        }
        assert!(!netboot::BUSY.load(Ordering::Acquire));
    }
}
