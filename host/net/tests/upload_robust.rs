//! Production upload/FAT code over real smoltcp TCP, synthetic images only.
include!("support/settings_ethernet.rs");
include!("support/tcp_pair.rs");
#[path = "../../../crates/fatfs/tests/common/mod.rs"]
mod common;
use bcm2710_net::{card_io, radios, upload};
use fatfs::{BlockDevice, Error, fat::Fat};
use std::cell::Cell;

#[derive(Clone)]
struct Disk(Rc<RefCell<common::Sparse>>, usize);
impl Disk {
    fn new() -> Self {
        Self(Rc::new(RefCell::new(common::fat32(131072))), 0)
    }
    fn wait(&self) {
        for _ in 0..self.1 {
            card_io::service();
        }
    }
    fn bytes(&self, path: &str) -> Vec<u8> {
        let mut fat = Fat::mount(self.clone()).unwrap();
        let len = fat.stat(path).unwrap().size as usize;
        let mut bytes = vec![0; len];
        fat.read_at(path, 0, &mut bytes).unwrap();
        bytes
    }
    fn free(&self) -> u64 {
        Fat::mount(self.clone()).unwrap().free_bytes().unwrap()
    }
}
impl BlockDevice for Disk {
    fn sectors(&self) -> u64 {
        self.0.borrow().sectors
    }
    fn read(&mut self, lba: u64, bytes: &mut [u8]) -> fatfs::Result<()> {
        card_io::service();
        self.wait();
        self.0.borrow_mut().read(lba, bytes)
    }
    fn write(&mut self, lba: u64, bytes: &[u8]) -> fatfs::Result<()> {
        card_io::service();
        self.wait();
        self.0.borrow_mut().write(lba, bytes)
    }
    fn flush(&mut self) -> fatfs::Result<()> {
        card_io::service();
        self.wait();
        Ok(())
    }
}
fn image() -> Vec<u8> {
    cardstore::image::fixture(5 * 1024 * 1024, 0x39)
}

// Inject an Ethernet/IPv4 ICMP echo into the server-facing wire and inspect
// its actual transmitted echo reply. Both interfaces get independent wires.
fn checksum(b: &[u8]) -> u16 {
    let mut sum = 0u32;
    for w in b.chunks(2) {
        sum += u16::from_be_bytes([w[0], *w.get(1).unwrap_or(&0)]) as u32;
    }
    while sum > 0xffff {
        sum = (sum & 0xffff) + (sum >> 16);
    }
    !(sum as u16)
}
fn ping(p: &mut Pair) {
    let mut f = vec![0; 14 + 20 + 8];
    f[..6].copy_from_slice(&[2, 0, 0, 0, 0, 1]);
    f[6..12].copy_from_slice(&[2, 0, 0, 0, 0, 2]);
    f[12..14].copy_from_slice(&[8, 0]);
    let ip = &mut f[14..34];
    ip[0] = 0x45;
    ip[2..4].copy_from_slice(&28u16.to_be_bytes());
    ip[8] = 64;
    ip[9] = 1;
    ip[12..16].copy_from_slice(&[10, 0, 0, 2]);
    ip[16..20].copy_from_slice(&[10, 0, 0, 1]);
    let crc = checksum(ip);
    ip[10..12].copy_from_slice(&crc.to_be_bytes());
    f[34] = 8;
    f[38..42].copy_from_slice(&[0, 1, 0, 2]);
    let crc = checksum(&f[34..]);
    f[36..38].copy_from_slice(&crc.to_be_bytes());
    p.a.rx.borrow_mut().push_back(f);
    p.time += 1;
    p.ia.poll(Instant::from_millis(p.time), &mut p.a, &mut p.server);
    assert!(
        p.b.rx
            .borrow()
            .iter()
            .any(|f| f.len() >= 42 && f[23] == 1 && f[34] == 0),
        "ping was not answered"
    );
    p.poll();
}

#[derive(Clone, Copy)]
enum End {
    Complete,
    HalfClose,
    CancelValidation,
    Fin(usize),
    Reset(usize),
    Silence(usize),
    Link(usize),
}
fn transfer(
    p: &mut Pair,
    other: &mut Pair,
    disk: Disk,
    radio: &str,
    data: &[u8],
    end: End,
    crc: u32,
) -> (usize, radios::Result<()>) {
    transfer_target(p, other, disk, upload::Target::Image(radio), data, end, crc)
}
fn transfer_target<D: BlockDevice>(
    p: &mut Pair, other: &mut Pair, disk: D, target: upload::Target<'_>,
    data: &[u8], end: End, crc: u32,
) -> (usize, radios::Result<()>) {
    let mut sent = 0;
    let mut delivered = 0;
    let mut ended = false;
    let mut unplugged = false;
    let wires=(p.a.tx.clone(),p.b.tx.clone());
    let clock = Cell::new(p.time as u64 * 1000);
    let mut passes = 0;
    let mut staging = vec![0xa5; data.len()];
    let result = unsafe {
        card_io::with(
            |bytes| {
                passes += 1;
                let limit = match end {
                    End::Complete | End::HalfClose | End::CancelValidation => data.len(),
                    End::Fin(n) | End::Reset(n) | End::Silence(n) | End::Link(n) => n,
                };
                if sent < limit {
                    let n = p
                        .client
                        .get_mut::<tcp::Socket>(p.c)
                        .send_slice(&data[sent..limit.min(sent + 65536)])
                        .unwrap_or(0);
                    sent += n;
                } else if !ended {
                    match end {
                        End::Fin(_) | End::HalfClose => p.client.get_mut::<tcp::Socket>(p.c).close(),
                        End::Reset(_) => p.client.get_mut::<tcp::Socket>(p.c).abort(),
                        End::Link(_) => {
                            p.a.tx=Frames::default();p.b.tx=Frames::default();
                            p.a.rx.borrow_mut().clear();p.b.rx.borrow_mut().clear();
                            unplugged=true;
                        }
                        _ => {}
                    }
                    ended = true;
                }
                p.poll();
                other.poll();
                clock.set(p.time as u64 * 1000);
                if passes % 1024 == 0 {
                    if !unplugged {ping(p);}
                    ping(other);
                }
                if matches!(end, End::CancelValidation) && delivered == data.len() && bytes.is_empty() {
                    return Err("upload access changed");
                }
                let s = p.server();
                if !s.is_active() || (!bytes.is_empty() && !s.may_recv()) {
                    return Err("upload disconnected");
                }
                let n = if bytes.is_empty() { 0 } else { s.recv_slice(bytes).unwrap_or(0) };
                delivered += n;
                Ok(n)
            },
            || upload::put_target(disk, target, data.len(), crc, &mut staging, || clock.get()),
        )
    };
    assert!(
        staging[..result.0].iter().all(|&b| b == 0),
        "abandoned image survived in staging"
    );
    (p.a.tx,p.b.tx)=wires;
    ping(p);
    ping(other);
    result
}

#[test]
fn ten_large_uploads_of_each_radio_with_sleep_and_slow_card_keep_both_networks_alive() {
    let mut disk = Disk::new();
    let data = image();
    let crc = hv_core::crc32::update(0, &data);
    let mut display = input::flat::Sleep::new(1);
    let pointer = input::share::POINTER.get();
    display.step(&pointer, 2);
    assert!(display.dark());
    for pass in 0..10 {
        for radio in ["ic7300", "ic9700", "ic705", "ic7610"] {
            let mut eth = Pair::new(7305);
            let mut wifi = Pair::new(7305);
            // The first transfer simulates hundreds of seconds of card wait
            // time, much longer than TCP's 20-second inactivity timeout.
            disk.1 = if pass == 0 && radio == "ic7300" { 2 } else { 0 };
            let (n, result) = transfer(
                &mut eth,
                &mut wifi,
                disk.clone(),
                radio,
                &data,
                End::Complete,
                crc,
            );
            assert_eq!(result, Ok(()));
            assert_eq!(n, data.len());
            assert_eq!(disk.bytes(&radios::image_path(radio)), data);
            assert!(display.dark());
            eth.server().send_slice(b"ok\n").unwrap();
            eth.poll();
            assert_eq!(eth.received(), b"ok\n");
            eth.close(false);
            bcm2710_net::tcp_close::finish(eth.server(), true);
            eth.poll();
            eth.reconnect(7305, |p| p.server().listen(7305).unwrap());
        }
    }
}

#[test]
fn disconnect_timeout_crc_and_invalid_image_retire_the_unpublished_chain() {
    let disk = Disk::new();
    let data = image();
    let crc = hv_core::crc32::update(0, &data);
    radios::put(disk.clone(), "ic705", &data).unwrap();
    let free = disk.free();
    for end in [End::Fin(70000), End::Reset(70000), End::Silence(70000)] {
        let mut eth = Pair::new(7305);
        let mut wifi = Pair::new(7305);
        let (_, result) = transfer(&mut eth, &mut wifi, disk.clone(), "ic705", &data, end, crc);
        assert!(result.is_err());
        assert_eq!(disk.free(), free);
        assert_eq!(disk.bytes("radios/ic705.img"), data);
    }
    for bad_crc in [true, false] {
        let mut data = data.clone();
        if !bad_crc {
            data[8] = 0;
        }
        let sum = hv_core::crc32::update(0, &data) ^ u32::from(bad_crc);
        let mut eth = Pair::new(7305);
        let mut wifi = Pair::new(7305);
        assert!(
            transfer(
                &mut eth,
                &mut wifi,
                disk.clone(),
                "ic705",
                &data,
                End::Complete,
                sum
            )
            .1
            .is_err()
        );
        assert_eq!(disk.free(), free);
    }
    // A new owner can immediately write successfully after every failure.
    let mut eth = Pair::new(7305);
    let mut wifi = Pair::new(7305);
    assert_eq!(
        transfer(
            &mut eth,
            &mut wifi,
            disk.clone(),
            "ic705",
            &data,
            End::Complete,
            crc
        )
        .1,
        Ok(())
    );
}

#[test]
fn old_unserviced_card_wait_reproduces_tcp_timeout() {
    let mut p = Pair::new(7305);
    p.send(b"part of an image");
    // Old put()/card ls blocked this poll for a complete card operation.
    p.time += 45_000;
    p.poll();
    assert_ne!(p.server().state(), tcp::State::Established);
}

#[test]
fn card_io_scope_does_not_reenter_and_is_removed_after_an_error() {
    let calls = Cell::new(0);
    unsafe {
        card_io::with(
            |_| {
                calls.set(calls.get() + 1);
                card_io::service();
                Ok(0)
            },
            || {
                card_io::service();
                Err::<(), _>(Error::Invalid)
            },
        )
    }
    .unwrap_err();
    card_io::service();
    assert_eq!(calls.get(), 1);
}

#[test]
fn reconnect_during_last_ack_is_refused_then_next_attempt_succeeds() {
    let mut p=Pair::new(7305);
    p.close(false);
    bcm2710_net::tcp_close::finish(p.server(),true);
    assert_eq!(p.server().state(),tcp::State::LastAck);
    let next=p.client.add(socket(8192));
    p.client.get_mut::<tcp::Socket>(next).connect(p.ib.context(),(Ipv4Address::new(10,0,0,1),7305),40001).unwrap();
    p.poll();
    assert_eq!(p.client.get_mut::<tcp::Socket>(next).state(),tcp::State::Closed);
    assert_eq!(p.server().state(),tcp::State::Closed);
    p.server().listen(7305).unwrap();
    p.client.get_mut::<tcp::Socket>(next).connect(p.ib.context(),(Ipv4Address::new(10,0,0,1),7305),40002).unwrap();
    p.c=next;p.poll();
    assert_eq!(p.server().state(),tcp::State::Established);
}

#[test]
fn unplugged_ethernet_keeps_wifi_answering_then_reconnect_uploads() {
    let disk=Disk::new();let data=image();let crc=hv_core::crc32::update(0,&data);
    radios::put(disk.clone(),"ic705",&data).unwrap();let free=disk.free();
    let mut eth=Pair::new(7305);let mut wifi=Pair::new(7305);
    assert!(transfer(&mut eth,&mut wifi,disk.clone(),"ic705",&data,End::Link(70000),crc).1.is_err());
    assert_eq!(disk.free(),free);assert_eq!(disk.bytes("radios/ic705.img"),data);
    assert_eq!(eth.server().state(),tcp::State::Closed);
    eth.server().listen(7305).unwrap();
    let next=eth.client.add(socket(8192));
    eth.client.get_mut::<tcp::Socket>(next).connect(eth.ib.context(),(Ipv4Address::new(10,0,0,1),7305),40001).unwrap();
    eth.c=next;eth.poll();
    assert_eq!(transfer(&mut eth,&mut wifi,disk,"ic705",&data,End::Complete,crc).1,Ok(()));
}

// Invented hashes and addresses only; these tables contain no firmware data.
fn dialogs() -> Vec<u8> {
    format!("dialog 0 {} 0x1000 0x2000 4\ndialog 1 {} 0x3001 0 0\n",
        "ab".repeat(32), "cd".repeat(32)).into_bytes()
}

#[test]
fn debug_files_stream_validate_replace_and_read_back_through_card_get() {
    use upload::Target;
    let mut disk = Disk::new();
    disk.1 = 2; // card waits still service both interfaces
    for (target, body) in [(Target::Dialogs, dialogs()),
        (Target::Config, b"debug hang 0 5 256\ndebug sample 1 off\n".to_vec())] {
        // Fill the exact 16 KiB boundary with a legal comment.
        let mut large = body.clone();
        large.push(b'#');
        large.resize(16383, b'x');
        large.push(b'\n');
        for (data, end) in [(body.as_slice(), End::Complete), (large.as_slice(), End::HalfClose),
            (body.as_slice(), End::Complete), (&[][..], End::Complete)] {
            let mut eth = Pair::new(7305);
            let mut wifi = Pair::new(7305);
            let (n, result) = transfer_target(&mut eth, &mut wifi, disk.clone(),
                target, data, end, hv_core::crc32::update(0, data));
            assert_eq!(result, Ok(()));
            assert_eq!(n, data.len());
            // Same file reader called by the board's card get dispatch.
            assert_eq!(bcm2710_net::cardinstall::file(disk.clone(), &target.path()).unwrap(), data);
        }
    }
}

#[test]
fn debug_failures_preserve_old_file_and_free_unpublished_clusters() {
    use upload::Target;
    let disk = Disk::new();
    for (target, old) in [(Target::Dialogs, dialogs()),
        (Target::Config, b"debug sample 0 on\n".to_vec())] {
        let send = |data: &[u8], end, crc| {
            transfer_target(&mut Pair::new(7305), &mut Pair::new(7305),
                disk.clone(), target, data, end, crc)
        };
        assert_eq!(send(&old, End::Complete, hv_core::crc32::update(0, &old)).1, Ok(()));
        let free = disk.free();
        let mut replacement = old.clone();
        replacement.extend_from_slice(b"# replacement\n");
        let crc = hv_core::crc32::update(0, &replacement);
        for end in [End::Fin(7), End::Reset(7), End::Silence(7), End::Link(7), End::CancelValidation] {
            assert!(send(&replacement, end, crc).1.is_err());
            assert_eq!(disk.bytes(&target.path()), old);
            assert_eq!(disk.free(), free);
        }
        assert_eq!(send(&replacement, End::Complete, crc ^ 1).1, Err("upload CRC mismatch"));
        let mut malformed = old.clone();
        malformed.extend_from_slice(b"malformed command\n");
        for bad in [malformed, vec![0xff], vec![b'x'; 16385]] {
            assert!(send(&bad, End::Complete, hv_core::crc32::update(0, &bad)).1.is_err());
            assert_eq!(disk.bytes(&target.path()), old);
            assert_eq!(disk.free(), free);
        }
        assert_eq!(send(&replacement, End::Complete, crc).1, Ok(()));
        assert_eq!(disk.bytes(&target.path()), replacement);
    }
}

#[test]
fn put_allowlist_size_and_picker_gate_are_exact() {
    use upload::Target;
    for path in ["debug/dialogs.txt", "debug/config.txt"] {
        let target = Target::parse(path).unwrap();
        assert_eq!(target.path(), path);
        assert!(target.check(16384, b"picker").is_ok());
        assert!(target.check(0, b"picker").is_ok());
        assert!(target.check(16385, b"picker").is_err());
        for radio in [b"ic7610".as_slice(), b"ic7300", b"", b"picker-dual"] {
            assert!(target.check(1, radio).is_err());
        }
        assert!(radios::parse_path(path).is_err(), "card rm allowlist expanded");
        let line = format!("put {path} 16 0123abcd test-tag");
        assert!(matches!(bcm2710_net::ctl::parse(line.as_bytes()).unwrap(),
            bcm2710_net::ctl::Cmd::Put { len: 16, crc: 0x0123abcd, tag: b"test-tag", .. }));
        let line = format!("card get {path}");
        assert!(matches!(bcm2710_net::ctl::parse(line.as_bytes()).unwrap(),
            bcm2710_net::ctl::Cmd::CardGet { .. }));
    }
    for path in ["debug/other.txt", "debug/dialogs.txt/extra", "debug/dialogs.txt ",
        "DEBUG/dialogs.txt", "debug/CONFIG.TXT", "/debug/dialogs.txt",
        "debug//dialogs.txt", "debug/./dialogs.txt", "debug/../config.txt",
        "debug\\dialogs.txt", "debug/dialogs.txt\0", "debug", "config.txt", "zboot.bin",
        "radios/ic7610.eep", "radios/ic7610.flash", "radios/ic7610.flash.prev", "radios"] {
        assert!(Target::parse(path).is_err(), "accepted {path:?}");
    }
    let image = Target::parse("radios/ic7610.img").unwrap();
    assert!(image.check(1, b"ic7610").is_ok());
    assert!(image.check(0, b"picker").is_err());
}

#[test]
fn debug_write_readback_corruption_cannot_publish_the_replacement() {
    struct BadRead { disk: Disk, hit: Rc<Cell<bool>> }
    const MARKER: &[u8] = b"# synthetic replacement readback marker";
    impl BlockDevice for BadRead {
        fn sectors(&self) -> u64 { self.disk.sectors() }
        fn read(&mut self, lba: u64, bytes: &mut [u8]) -> fatfs::Result<()> {
            self.disk.read(lba, bytes)?;
            if let Some(at) = bytes.windows(MARKER.len()).position(|w| w == MARKER) {
                bytes[at] ^= 1;
                self.hit.set(true);
            }
            Ok(())
        }
        fn write(&mut self, lba: u64, bytes: &[u8]) -> fatfs::Result<()> { self.disk.write(lba, bytes) }
        fn flush(&mut self) -> fatfs::Result<()> { self.disk.flush() }
    }
    let disk = Disk::new();
    let old = dialogs();
    let target = upload::Target::Dialogs;
    assert_eq!(transfer_target(&mut Pair::new(7305), &mut Pair::new(7305), disk.clone(),
        target, &old, End::Complete, hv_core::crc32::update(0, &old)).1, Ok(()));
    let mut replacement = old.clone();
    replacement.extend_from_slice(MARKER);
    let hit = Rc::new(Cell::new(false));
    let result = transfer_target(&mut Pair::new(7305), &mut Pair::new(7305),
        BadRead { disk: disk.clone(), hit: hit.clone() }, target, &replacement,
        End::Complete, hv_core::crc32::update(0, &replacement));
    assert!(hit.get(), "did not exercise verified write readback");
    assert!(result.1.is_err());
    assert_eq!(disk.bytes(&target.path()), old);
}
