//! Synthetic bytes only. Exercise real FAT publication and zboot rollback.
use super::*;
use crate::update::{self as u, *};
use ed25519_dalek::{Signer, SigningKey};
fn key() -> SigningKey {
    SigningKey::from_bytes(&[0x42; 32])
}
fn image(generation: u64, release: u64, fill: u8) -> Vec<u8> {
    let mut b = cardstore::image::fixture(8192, fill);
    b[128..168].copy_from_slice(format!("IHVGEN01{generation:016x}{release:016x}").as_bytes());
    b
}
fn signed(release: u64, generation: u64, images: &[(usize, Vec<u8>)]) -> Vec<u8> {
    let mut b = Vec::from(*b"IHVUPD01");
    b.extend_from_slice(&release.to_le_bytes());
    b.extend_from_slice(&generation.to_le_bytes());
    b.push(images.len() as u8);
    b.extend_from_slice(&[0; 7]);
    for (id, bytes) in images {
        b.push(*id as u8);
        b.extend_from_slice(&[0; 7]);
        b.extend_from_slice(&generation.to_le_bytes());
        let mut version = [0; 24];
        version[..2].copy_from_slice(b"v1");
        b.extend_from_slice(&version);
        b.extend_from_slice(&(bytes.len() as u64).to_le_bytes());
        b.extend_from_slice(&u::hash(bytes));
    }
    resign(&mut b, false);
    b
}
fn resign(b: &mut Vec<u8>, already: bool) {
    if already {
        b.truncate(b.len() - 64);
    }
    let sig = key().sign(b);
    b.extend_from_slice(&sig.to_bytes());
}
fn release(r: u64, generation: u64) -> (Vec<u8>, Manifest, Vec<u8>, Vec<u8>) {
    let picker = image(generation, r, r as u8);
    let radio = image(generation, 0, 0x33);
    let b = signed(r, generation, &[(0, picker.clone()), (1, radio.clone())]);
    let m = Manifest::verify(&b, &key().verifying_key().to_bytes()).unwrap();
    (b, m, picker, radio)
}
fn baseline() -> Disk {
    let (b, m, p, r) = release(1, 7);
    let disk = card(&p);
    let key = key().verifying_key().to_bytes();
    stage_radio(disk.clone(), &m, &m.entries[1], &r, &key).unwrap();
    u::install(disk.clone(), &b, &key, 0, &p).unwrap();
    let (source, _, sequence) = zboot_boots(&disk);
    assert_eq!(source, Source::Trial);
    confirm(disk.clone(), sequence).unwrap();
    disk
}
#[test]
fn bad_signature_and_zero_key_leave_the_card_untouched() {
    let (mut b, _, p, _) = release(2, 7);
    let disk = baseline();
    let before = disk.0.borrow().0.clone();
    assert!(Manifest::verify(&b, &[0; 32]).is_err());
    b[35] ^= 1;
    assert_eq!(
        u::install(disk.clone(), &b, &key().verifying_key().to_bytes(), 1, &p),
        Err("bad manifest signature")
    );
    assert_eq!(disk.0.borrow().0, before);
    // A structurally valid attacker-signed manifest also fails.
    resign(&mut b, true);
    assert!(
        Manifest::verify(
            &b,
            &SigningKey::from_bytes(&[7; 32]).verifying_key().to_bytes()
        )
        .is_err()
    );
}
#[test]
fn hash_mismatch_and_wrong_generation_are_refused_before_writes() {
    let (_, m, _, mut r) = release(2, 7);
    let disk = baseline();
    let before = disk.0.borrow().0.clone();
    r[200] ^= 1;
    assert_eq!(
        stage_radio(
            disk.clone(),
            &m,
            &m.entries[1],
            &r,
            &key().verifying_key().to_bytes()
        ),
        Err("image hash or length mismatch")
    );
    let wrong = image(8, 0, 3);
    let p = image(7, 2, 2);
    let bytes = signed(2, 7, &[(0, p), (1, wrong.clone())]);
    let m = Manifest::verify(&bytes, &key().verifying_key().to_bytes()).unwrap();
    assert_eq!(
        stage_radio(
            disk.clone(),
            &m,
            &m.entries[1],
            &wrong,
            &key().verifying_key().to_bytes()
        ),
        Err("mixed image generations")
    );
    assert_eq!(disk.0.borrow().0, before);
}
#[test]
fn a_signed_mixed_manifest_duplicate_target_and_replay_are_refused() {
    let (mut b, m, _, _) = release(2, 7);
    let public = key().verifying_key().to_bytes();
    b[32 + 80 + 8..32 + 80 + 16].copy_from_slice(&8u64.to_le_bytes());
    resign(&mut b, true);
    assert_eq!(
        Manifest::verify(&b, &public),
        Err("mixed image generations")
    );
    b[32 + 80 + 8..32 + 80 + 16].copy_from_slice(&7u64.to_le_bytes());
    b[32 + 80] = 0;
    resign(&mut b, true);
    assert_eq!(
        Manifest::verify(&b, &public),
        Err("invalid or duplicate update target")
    );
    assert!(m.newer_than(2).is_err());
    assert!(m.newer_than(3).is_err());
}
#[test]
fn interrupted_http_never_publishes_a_trial_and_retry_starts_at_zero() {
    use u::http::Response;
    let (_, m, p, r) = release(2, 7);
    let disk = baseline();
    let before = disk.0.borrow().0.clone();
    let wire = [
        format!("HTTP/1.0 200 OK\r\nContent-Length: {}\r\n\r\n", r.len()).as_bytes(),
        &r,
    ]
    .concat();
    for n in [0, 1, 20, 50, wire.len() - 1] {
        let mut response = Response::new(r.len(), Some(r.len()));
        let mut out = vec![0; r.len()];
        for chunk in wire[..n].chunks(17) {
            response.feed(chunk, &mut out).unwrap();
        }
        assert!(response.finish().is_err());
        assert_eq!(disk.0.borrow().0, before);
    }
    // Even a caller that skips the download result cannot publish without all radios.
    assert!(
        u::install(
            disk.clone(),
            &signed(2, 7, &[(0, p.clone()), (1, r.clone())]),
            &key().verifying_key().to_bytes(),
            1,
            &p
        )
        .is_err()
    );
    assert_eq!(disk.0.borrow().0, before);
    let mut response = Response::new(r.len(), Some(r.len()));
    let mut out = vec![0; r.len()];
    for chunk in wire.chunks(13) {
        response.feed(chunk, &mut out).unwrap();
    }
    assert_eq!(response.finish().unwrap(), r.len());
    verify_image(&m, &m.entries[1], &out).unwrap();
}
#[test]
fn unchanged_radios_are_copied_locally_and_partial_banks_are_reused() {
    let (_, m, _, r) = release(2, 7);
    let disk = baseline();
    let public = key().verifying_key().to_bytes();
    assert!(reuse(disk.clone(), &m, &m.entries[1], 1, &public).unwrap());
    assert_eq!(disk.file(&image_path(2, "ic7300")).unwrap(), r);
    let before = disk.writes();
    assert!(reuse(disk.clone(), &m, &m.entries[1], 1, &public).unwrap());
    assert_eq!(disk.writes(), before);
    let (_, new, _, _) = release(3, 8);
    assert!(!reuse(disk.clone(), &new, &new.entries[1], 1, &public).unwrap());
}
#[test]
fn radios_go_first_then_trial_and_rollback_keeps_the_matching_old_bank() {
    let disk = baseline();
    let (b, m, p, r) = release(2, 7);
    let public = key().verifying_key().to_bytes();
    assert!(u::install(disk.clone(), &b, &public, 1, &p).is_err());
    stage_radio(disk.clone(), &m, &m.entries[1], &r, &public).unwrap();
    let old = disk.file(&image_path(1, "ic7300")).unwrap();
    u::install(disk.clone(), &b, &public, 1, &p).unwrap();
    assert!(attempted(disk.clone(), 2));
    let (source, trial, _) = zboot_boots(&disk);
    assert_eq!(source, Source::Trial);
    assert_eq!(image_identity(&trial).unwrap(), (7, 2));
    validate_bank(disk.clone(), 2, 7, &public).unwrap();
    let (source, rolled, _) = zboot_boots(&disk);
    assert_eq!(source, Source::Card);
    assert_eq!(image_identity(&rolled).unwrap(), (7, 1));
    assert_eq!(disk.file(&image_path(1, "ic7300")).unwrap(), old);
    validate_bank(disk.clone(), 1, 7, &public).unwrap();
    assert!(attempted(disk.clone(), 2));
    assert!(!attempted(disk.clone(), 3));
}
#[test]
fn confirmed_release_stays_and_bad_or_missing_banks_fail_validation() {
    let disk = baseline();
    let (b, m, p, r) = release(2, 7);
    let public = key().verifying_key().to_bytes();
    stage_radio(disk.clone(), &m, &m.entries[1], &r, &public).unwrap();
    u::install(disk.clone(), &b, &public, 1, &p).unwrap();
    let (_, _, sequence) = zboot_boots(&disk);
    validate_bank(disk.clone(), 2, 7, &public).unwrap();
    confirm(disk.clone(), sequence).unwrap();
    assert_eq!(zboot_boots(&disk).1, p);
    assert!(validate_bank(disk.clone(), 2, 8, &public).is_err());
    {
        let mut v = fatfs::Volume::open(disk.clone()).unwrap();
        v.write(&image_path(2, "ic7300"), b"damaged").unwrap();
        v.flush().unwrap();
    }
    assert_eq!(
        validate_bank(disk.clone(), 2, 7, &public),
        Err("radio bank hash mismatch")
    );
}
#[test]
fn a_published_release_number_cannot_be_reused_for_different_content() {
    let disk = baseline();
    let (_, m, _, r) = release(1, 8);
    assert_eq!(
        stage_radio(
            disk.clone(),
            &m,
            &m.entries[1],
            &r,
            &key().verifying_key().to_bytes()
        ),
        Err("release number reused")
    );
}
#[test]
fn power_cuts_in_staging_or_trial_publication_preserve_a_bootable_matching_set() {
    let disk = baseline();
    let (b, m, p, r) = release(2, 7);
    let public = key().verifying_key().to_bytes();
    let measured = disk.copy();
    stage_radio(measured.clone(), &m, &m.entries[1], &r, &public).unwrap();
    let writes = measured.writes();
    for cut in 0..=writes {
        let d = disk.copy();
        d.cut_after(cut);
        let _ = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            stage_radio(d.clone(), &m, &m.entries[1], &r, &public)
        }));
        d.0.borrow_mut().1 = None;
        let (_, running, _) = zboot_boots(&d);
        assert_eq!(image_identity(&running).unwrap(), (7, 1));
        validate_bank(d, 1, 7, &public).unwrap();
    }
    stage_radio(disk.clone(), &m, &m.entries[1], &r, &public).unwrap();
    let measured = disk.copy();
    u::install(measured.clone(), &b, &public, 1, &p).unwrap();
    let writes = measured.writes();
    for cut in 0..=writes {
        let d = disk.copy();
        d.cut_after(cut);
        let _ = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            u::install(d.clone(), &b, &public, 1, &p)
        }));
        d.0.borrow_mut().1 = None;
        let (_, running, _) = zboot_boots(&d);
        let (generation, release) = image_identity(&running).unwrap();
        assert!(release == 1 || release == 2);
        validate_bank(d.clone(), release, generation, &public).unwrap();
        // Unconfirmed candidates, including cuts after program publication, roll back.
        assert_eq!(image_identity(&zboot_boots(&d).1).unwrap(), (7, 1));
    }
}

#[test]
fn real_tcp_pull_waits_for_a_tap_skips_identical_radios_and_handles_disconnects() {
    // Synthetic card waits exercise the production network hook during every
    // sector transfer, without borrowing updater sockets in the FAT phase.
    struct Serviced(Disk);
    impl BlockDevice for Serviced {
        fn sectors(&self) -> u64 { self.0.sectors() }
        fn read(&mut self, lba: u64, bytes: &mut [u8]) -> fatfs::Result<()> {
            crate::card_io::service(); self.0.read(lba, bytes)
        }
        fn write(&mut self, lba: u64, bytes: &[u8]) -> fatfs::Result<()> {
            crate::card_io::service(); self.0.write(lba, bytes)
        }
        fn flush(&mut self) -> fatfs::Result<()> { crate::card_io::service(); self.0.flush() }
    }
    use smoltcp::{
        iface::{Config, Interface, SocketSet, SocketStorage},
        phy::{self, DeviceCapabilities, Medium},
        socket::tcp,
        time::Instant,
        wire::{EthernetAddress, HardwareAddress, IpCidr, Ipv4Address},
    };
    use std::{collections::VecDeque, sync::atomic::Ordering};
    use u::client::{self, Client};
    let _guard = client::TEST_LOCK.lock().unwrap();
    type Frames = Rc<RefCell<VecDeque<Vec<u8>>>>;
    struct Nic {
        rx: Frames,
        tx: Frames,
    }
    struct Rx(Vec<u8>);
    struct Tx(Frames);
    impl phy::RxToken for Rx {
        fn consume<R, F: FnOnce(&[u8]) -> R>(self, f: F) -> R {
            f(&self.0)
        }
    }
    impl phy::TxToken for Tx {
        fn consume<R, F: FnOnce(&mut [u8]) -> R>(self, n: usize, f: F) -> R {
            let mut b = vec![0; n];
            let r = f(&mut b);
            self.0.borrow_mut().push_back(b);
            r
        }
    }
    impl phy::Device for Nic {
        type RxToken<'a> = Rx;
        type TxToken<'a> = Tx;
        fn receive(&mut self, _: Instant) -> Option<(Rx, Tx)> {
            Some((Rx(self.rx.borrow_mut().pop_front()?), Tx(self.tx.clone())))
        }
        fn transmit(&mut self, _: Instant) -> Option<Tx> {
            Some(Tx(self.tx.clone()))
        }
        fn capabilities(&self) -> DeviceCapabilities {
            let mut c = DeviceCapabilities::default();
            c.medium = Medium::Ethernet;
            c.max_transmission_unit = 1514;
            c
        }
    }
    fn make_iface(n: &mut Nic, id: u8) -> Interface {
        let mut i = Interface::new(
            Config::new(HardwareAddress::Ethernet(EthernetAddress([
                2, 0, 0, 0, 0, id,
            ]))),
            n,
            Instant::from_millis(0),
        );
        i.update_ip_addrs(|a| {
            a.push(IpCidr::new(Ipv4Address::new(10, 0, 0, id).into(), 24))
                .unwrap()
        });
        i
    }
    for interrupted in [false, true] {
        let (signed, m, p, r) = release(2, 7);
        let old = image(7, 0, 9);
        let disk = card(&old);
        crate::radios::put(disk.clone(), "ic7300", &r).unwrap();
        let a: Frames = Default::default();
        let b: Frames = Default::default();
        let mut nic = Nic {
            rx: a.clone(),
            tx: b.clone(),
        };
        let mut server = Nic { rx: b, tx: a };
        let mut iface = make_iface(&mut nic, 2);
        let mut host_iface = make_iface(&mut server, 1);
        let mut storage = [SocketStorage::EMPTY];
        let mut sockets = SocketSet::new(&mut storage[..]);
        let mut crx = [0; 32768];
        let mut ctx = [0; 2048];
        let handle = sockets.add(tcp::Socket::new(
            tcp::SocketBuffer::new(&mut crx[..]),
            tcp::SocketBuffer::new(&mut ctx[..]),
        ));
        let mut host_storage = [SocketStorage::EMPTY];
        let mut hosts = SocketSet::new(&mut host_storage[..]);
        let mut hrx = [0; 2048];
        let mut htx = [0; 32768];
        let peer = hosts.add(tcp::Socket::new(
            tcp::SocketBuffer::new(&mut hrx[..]),
            tcp::SocketBuffer::new(&mut htx[..]),
        ));
        hosts.get_mut::<tcp::Socket>(peer).listen(8080).unwrap();
        let mut updater = Client::new(handle, key().verifying_key().to_bytes());
        let mut cfg = cardstore::settings::Settings::default();
        cfg.update_url =
            cardstore::settings::Text::new("http://10.0.0.1:8080/release/manifest.bin").unwrap();
        client::JOB.store(0, Ordering::Release);
        let mut out = vec![0; 16384];
        let mut request = Vec::new();
        let mut response = Vec::new();
        let mut sent = 0;
        let mut requests = Vec::new();
        let mut offered = None;
        let mut reset = false;
        let initial = disk.writes();
        for tick in 1..10_000u64 {
            let now = tick * 1000;
            let instant = Instant::from_micros(now as i64);
            iface.poll(instant, &mut nic, &mut sockets);
            host_iface.poll(instant, &mut server, &mut hosts);
            let s = hosts.get_mut::<tcp::Socket>(peer);
            if !s.is_open() {
                s.listen(8080).unwrap();
                request.clear();
                response.clear();
                sent = 0;
            }
            while s.can_recv() {
                let mut buf = [0; 1024];
                let n = s.recv_slice(&mut buf).unwrap();
                request.extend_from_slice(&buf[..n]);
            }
            if response.is_empty() && request.ends_with(b"\r\n\r\n") {
                let line = core::str::from_utf8(&request)
                    .unwrap()
                    .lines()
                    .next()
                    .unwrap()
                    .to_string();
                requests.push(line.clone());
                let data = if line == "GET /release/manifest.bin HTTP/1.0" {
                    &signed
                } else {
                    assert_eq!(
                        line,
                        format!(
                            "GET /release/{}.img HTTP/1.0",
                            client::hex(&m.entries[0].hash)
                        )
                    );
                    &p
                };
                response = format!("HTTP/1.0 200 OK\r\nContent-Length: {}\r\n\r\n", data.len())
                    .into_bytes();
                response.extend_from_slice(if interrupted && data == &p {
                    &data[..100]
                } else {
                    data
                });
            }
            if !response.is_empty() && sent < response.len() && s.can_send() {
                sent += s.send_slice(&response[sent..]).unwrap();
                if sent == response.len() {
                    s.close();
                }
            }
            if client::status().phase == client::AVAILABLE {
                let first = *offered.get_or_insert(tick);
                assert_eq!(disk.writes(), initial, "checking/offering must not write");
                if tick - first >= 20 {
                    client::JOB.store(2, Ordering::Release);
                }
            }
            let restarting = updater.network_step(&mut sockets, &mut iface, &mut out, &cfg, true, now);
            // Poll transport only while the updater owns FAT, as on the Pi.
            unsafe { crate::card_io::with(|_| {
                iface.poll(instant, &mut nic, &mut sockets);
                host_iface.poll(instant, &mut server, &mut hosts);
                Ok(0)
            }, || updater.card_work(Serviced(disk.clone()), &out, cfg.update_auto)); }
            if restarting {
                reset = true;
                break;
            }
            if client::status().phase == client::ERROR {
                assert!(interrupted, "{}", client::status().message.as_str());
                break;
            }
        }
        assert!(offered.is_some());
        assert_eq!(
            requests.len(),
            2,
            "only manifest and changed picker are downloaded"
        );
        if interrupted {
            assert!(!reset);
            assert_eq!(zboot_boots(&disk).1, old);
            assert!(state(disk.clone()).unwrap().is_none());
        } else {
            assert!(reset, "{}", client::status().message.as_str());
            assert_eq!(zboot_boots(&disk).0, Source::Trial);
            validate_bank(disk.clone(), 2, 7, &key().verifying_key().to_bytes()).unwrap();
            assert_eq!(zboot_boots(&disk).1, old);
        }
        assert_eq!(disk.file("radios/ic7300.img").unwrap(), r);
    }
}

#[test]
fn preexisting_wrong_generation_cannot_bypass_staging_checks_and_split_markers_work() {
    let disk = baseline();
    let public = key().verifying_key().to_bytes();
    let picker = image(7, 2, 2);
    let wrong = image(8, 0, 3);
    let bytes = signed(2, 7, &[(0, picker.clone()), (1, wrong.clone())]);
    let m = Manifest::verify(&bytes, &public).unwrap();
    {
        let mut f = match fatfs::Volume::open(disk.clone()).unwrap() {
            fatfs::Volume::Fat(f) => f,
            _ => panic!(),
        };
        f.mkdir(&bank(2)).unwrap();
        f.write_verified(&image_path(2, "ic7300"), &wrong).unwrap();
    }
    assert!(!reuse(disk.clone(), &m, &m.entries[1], 1, &public).unwrap());
    assert_eq!(
        u::install(disk.clone(), &bytes, &public, 1, &picker),
        Err("radio bank hash mismatch")
    );
    assert_eq!(image_identity(&zboot_boots(&disk).1).unwrap(), (7, 1));
    // A marker crossing a streaming hash chunk boundary must still be recognized.
    let mut radio = cardstore::image::fixture(32768, 5);
    radio[16..20].copy_from_slice(&16384u32.to_le_bytes());
    radio[20..24].copy_from_slice(&16384u32.to_le_bytes());
    radio[16384..].fill(0);
    radio[16384..16388].copy_from_slice(cardstore::image::RAW);
    radio[16396..16400].copy_from_slice(&0x18000000u32.to_le_bytes());
    cardstore::handoff::put_record(&mut radio[16400..], b"TEST", &vec![0; 32768 - 16400 - 32]);
    cardstore::handoff::put_record(&mut radio[32752..], b"STOP", &[]);
    radio[8180..8220].copy_from_slice(b"IHVGEN0100000000000000070000000000000000");
    let bytes = signed(3, 7, &[(0, image(7, 3, 3)), (1, radio.clone())]);
    let m = Manifest::verify(&bytes, &public).unwrap();
    stage_radio(disk.clone(), &m, &m.entries[1], &radio, &public).unwrap();
    assert!(file_matches(disk.clone(), &image_path(3, "ic7300"), &m.entries[1]).unwrap());
}
#[test]
fn publisher_manifest_interoperates_with_rust_strict_verification() {
    use std::{fs, process::Command};
    let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../..")
        .canonicalize()
        .unwrap();
    let dir = root.join(format!(
        "private/out/pickerupdate/publisher-test-{}",
        std::process::id()
    ));
    fs::create_dir_all(&dir).unwrap();
    let (_, _, p, r) = release(2, 7);
    fs::write(dir.join("picker.img"), p).unwrap();
    fs::write(dir.join("radio.img"), r).unwrap();
    let mut der = Vec::from([
        0x30, 0x2e, 0x02, 0x01, 0x00, 0x30, 0x05, 0x06, 0x03, 0x2b, 0x65, 0x70, 0x04, 0x22, 0x04,
        0x20,
    ]);
    der.extend_from_slice(&[0x42; 32]);
    fs::write(dir.join("key.der"), der).unwrap();
    assert!(
        Command::new("openssl")
            .args(["pkey", "-inform", "DER", "-in"])
            .arg(dir.join("key.der"))
            .arg("-out")
            .arg(dir.join("key.pem"))
            .status()
            .unwrap()
            .success()
    );
    assert!(
        Command::new("python3")
            .arg(root.join("tools/publish_update.py"))
            .arg("--key")
            .arg(dir.join("key.pem"))
            .args(["--generation", "7", "--release", "2", "--output"])
            .arg(dir.join("release"))
            .arg("--image")
            .arg(format!("picker=v1:{}", dir.join("picker.img").display()))
            .arg("--image")
            .arg(format!("ic7300=v1:{}", dir.join("radio.img").display()))
            .status()
            .unwrap()
            .success()
    );
    let b = fs::read(dir.join("release/manifest.bin")).unwrap();
    let m = Manifest::verify(&b, &key().verifying_key().to_bytes()).unwrap();
    assert_eq!(m.release, 2);
    assert_eq!(m.generation, 7);
    for e in &m.entries {
        let data = fs::read(
            dir.join("release")
                .join(format!("{}.img", u::client::hex(&e.hash))),
        )
        .unwrap();
        verify_image(&m, e, &data).unwrap();
    }
    fs::remove_dir_all(dir).unwrap();
}
