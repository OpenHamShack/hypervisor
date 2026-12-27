#[path = "../../../crates/fatfs/tests/common/mod.rs"]
mod common;
use bcm2710_net::sdimage::{Image, Mailbox, READ, Request, WRITE};
use common::Sparse;
use fatfs::{
    Error,
    fat::Fat,
    format::{self, Options},
};
use std::{
    sync::{
        Arc,
        atomic::{AtomicBool, Ordering},
    },
    time::{Duration, Instant},
};

#[test]
fn nested_image_is_durable_and_cannot_escape_its_file() {
    let mut disk = Sparse::new(65536);
    format::format(
        &mut disk,
        &Options {
            fat16: true,
            spc: 2,
            ..Options::for_size(65536)
        },
    )
    .unwrap();
    {
        let mut fs = Fat::mount(&mut disk).unwrap();
        fs.mkdir("radios").unwrap();
        fs.write("radios/ic705.sd", &[11; 512]).unwrap();
        fs.write("keep", &[55; 512]).unwrap();
        fs.append("radios/ic705.sd", &[12; 1536]).unwrap();
    }
    let image = Image::open(&mut disk).unwrap();
    assert_eq!(image.blocks(), 4);
    let mut request = Request::new(WRITE, 1);
    request.data = [99; 512];
    image.transfer(&mut disk, &mut request);
    assert_eq!(request.result, Ok(0));
    let mut request = Request::new(READ, 1);
    image.transfer(&mut disk, &mut request);
    assert_eq!(request.data, [99; 512]);
    request.op = WRITE;
    request.lba = 4;
    image.transfer(&mut disk, &mut request);
    assert_eq!(request.result, Err(Error::Io));
    disk.writes_left = Some(0);
    request.lba = 2;
    image.transfer(&mut disk, &mut request);
    assert_eq!(request.result, Err(Error::Io));
    disk.writes_left = None;
    let image = Image::open(&mut disk).unwrap();
    let mut request = Request::new(READ, 1);
    image.transfer(&mut disk, &mut request);
    assert_eq!(request.data, [99; 512]);
    let mut fs = Fat::mount(&mut disk).unwrap();
    let mut b = [0; 512];
    fs.read_at("keep", 0, &mut b).unwrap();
    assert_eq!(b, [55; 512]);
}

#[test]
fn mailbox_delivers_complete_blocks_and_worker_errors() {
    let mail = Arc::new(Mailbox::new());
    let stopped = Arc::new(AtomicBool::new(false));
    let worker_mail = mail.clone();
    let worker_stop = stopped.clone();
    let worker = std::thread::spawn(move || {
        while !worker_stop.load(Ordering::Acquire) {
            worker_mail.service(|r| {
                assert!(r.data.iter().all(|b| *b == r.lba as u8));
                r.data.fill(!r.lba as u8);
                r.result = if r.lba == 255 {
                    Err(Error::Io)
                } else {
                    Ok(r.lba)
                };
            });
            std::thread::yield_now();
        }
    });
    for lba in 0..256 {
        let mut request = Request::new(WRITE, lba);
        request.data.fill(lba as u8);
        let until = Instant::now() + Duration::from_secs(5);
        let response = mail.transact(request, || Instant::now() >= until).unwrap();
        assert_eq!(
            response.result,
            if lba == 255 { Err(Error::Io) } else { Ok(lba) }
        );
        assert_eq!(response.data, [!lba as u8; 512]);
    }
    stopped.store(true, Ordering::Release);
    worker.join().unwrap();
}

#[test]
fn timeout_cannot_reuse_a_buffer_or_accept_a_late_acknowledgement() {
    let mail = Mailbox::new();
    assert!(mail.transact(Request::new(READ, 4), || true).is_err());
    // Completion after expiry is harmless, and cannot re-enable the mailbox.
    mail.service(|r| {
        assert_eq!(r.lba, 4);
        r.result = Ok(0);
    });
    assert!(mail.transact(Request::new(WRITE, 5), || false).is_err());
}

#[test]
fn nonblocking_mailbox_cannot_publish_or_consume_partial_responses() {
    let mail = Mailbox::new();
    let mut request = Request::new(WRITE, 19);
    request.data.fill(72);
    mail.begin(request).unwrap();
    assert!(mail.response().is_none());
    assert!(mail.begin(Request::new(READ, 20)).is_err());
    mail.service(|r| {
        assert_eq!(r.lba, 19);
        assert_eq!(r.data, [72; 512]);
        r.result = Ok(0);
    });
    let response = mail.response().unwrap();
    assert_eq!(response.result, Ok(0));
    assert!(mail.response().is_none());
    mail.begin(Request::new(READ, 20)).unwrap();
}

#[test]
fn cancelled_same_sector_write_cannot_consume_the_previous_ack() {
    use bcm2710_net::sdimage::Client;
    use core::task::Poll;
    let mail = Mailbox::new();
    let mut client = Client::new();
    let mut first = Request::new(WRITE, 8);
    first.data.fill(1);
    assert!(client.poll(&mail, first, 0, 100).is_pending());
    client.cancel();
    let mut second = Request::new(WRITE, 8);
    second.data.fill(2);
    assert!(client.poll(&mail, second, 1, 100).is_pending());
    mail.service(|r| {
        assert_eq!(r.data, [1; 512]);
        r.result = Ok(0);
    });
    assert!(matches!(
        client.poll(&mail, second, 2, 100),
        Poll::Ready(Err(Error::Io))
    ));
    assert!(client.poll(&mail, second, 3, 100).is_pending());
    mail.service(|r| {
        assert_eq!(r.data, [2; 512]);
        r.result = Ok(0);
    });
    assert!(matches!(client.poll(&mail, second, 4, 100), Poll::Ready(Ok(r)) if r.result == Ok(0)));
}

#[test]
fn expired_async_io_latches_off_even_if_the_worker_finishes_late() {
    use bcm2710_net::sdimage::Client;
    use core::task::Poll;
    let mail = Mailbox::new();
    let mut client = Client::new();
    let request = Request::new(READ, 8);
    assert!(client.poll(&mail, request, 10, 100).is_pending());
    assert!(client.poll(&mail, request, 109, 100).is_pending());
    assert!(matches!(
        client.poll(&mail, request, 110, 100),
        Poll::Ready(Err(Error::Io))
    ));
    mail.service(|r| r.result = Ok(0));
    assert!(matches!(
        client.poll(&mail, request, 111, 100),
        Poll::Ready(Err(Error::Io))
    ));
}

fn outer(sectors: u64) -> Sparse {
    let mut disk = Sparse::new(sectors);
    format::format(
        &mut disk,
        &Options {
            fat16: true,
            spc: 8,
            ..Options::for_size(sectors)
        },
    )
    .unwrap();
    let mut fs = Fat::mount(&mut disk).unwrap();
    fs.mkdir("radios").unwrap();
    fs.write("config.txt", b"boot sentinel").unwrap();
    fs.write("radios/ic7610.eep", b"EEPROM sentinel").unwrap();
    disk
}

struct Inner<'a>(&'a Image, &'a mut Sparse);
impl fatfs::BlockDevice for Inner<'_> {
    fn sectors(&self) -> u64 {
        self.0.blocks() as u64
    }
    fn read(&mut self, lba: u64, b: &mut [u8]) -> fatfs::Result<()> {
        for (i, dst) in b.chunks_exact_mut(512).enumerate() {
            let mut r = Request::new(READ, lba as u32 + i as u32);
            self.0.transfer(&mut *self.1, &mut r);
            r.result?;
            dst.copy_from_slice(&r.data);
        }
        Ok(())
    }
    fn write(&mut self, lba: u64, b: &[u8]) -> fatfs::Result<()> {
        for (i, src) in b.chunks_exact(512).enumerate() {
            let mut r = Request::new(WRITE, lba as u32 + i as u32);
            r.data.copy_from_slice(src);
            self.0.transfer(&mut *self.1, &mut r);
            r.result?;
        }
        Ok(())
    }
}

#[test]
fn first_7610_open_creates_empty_fat_and_cold_open_keeps_guest_files() {
    use bcm2710_net::{guest_sd, sdimage::Card};
    let mut disk = outer(128 * 2048);
    let image = Image::open_card(&mut disk, Card::Ic7610).unwrap();
    assert_eq!(image.blocks() as usize * 512, guest_sd::DEFAULT_BYTES);
    {
        let mut inner = Fat::mount(Inner(&image, &mut disk)).unwrap();
        assert!(inner.read_dir("").unwrap().is_empty());
        inner.mkdir("IC-7610").unwrap();
        inner.mkdir("IC-7610/Setting").unwrap();
        inner
            .write("IC-7610/Setting/COLD.dat", b"synthetic settings fixture")
            .unwrap();
        inner.flush().unwrap();
    }
    let writes = disk.writes;
    let cold = Image::open_card(&mut disk, Card::Ic7610).unwrap();
    assert_eq!(disk.writes, writes, "cold open must not reformat or reseed");
    let mut inner = Fat::mount(Inner(&cold, &mut disk)).unwrap();
    let mut b = [0; 26];
    assert_eq!(
        inner
            .read_at("IC-7610/Setting/COLD.dat", 0, &mut b)
            .unwrap(),
        26
    );
    assert_eq!(&b, b"synthetic settings fixture");
    let mut fs = Fat::mount(&mut disk).unwrap();
    assert_eq!(
        fs.stat(guest_sd::PATH).unwrap().size,
        guest_sd::DEFAULT_BYTES as u64
    );
    assert_eq!(fs.stat("radios/ic7610.sd.new").err(), Some(Error::NotFound));
    let mut b = [0; 13];
    fs.read_at("config.txt", 0, &mut b).unwrap();
    assert_eq!(&b, b"boot sentinel");
    let mut b = [0; 15];
    fs.read_at("radios/ic7610.eep", 0, &mut b).unwrap();
    assert_eq!(&b, b"EEPROM sentinel");
}

#[test]
fn first_9700_open_creates_empty_fat_and_cold_open_keeps_guest_files() {
    use bcm2710_net::{guest_sd, sdimage::Card};
    let mut disk = outer(128 * 2048);
    let image = Image::open_card(&mut disk, Card::Ic9700).unwrap();
    assert_eq!(image.blocks() as usize * 512, guest_sd::DEFAULT_BYTES);
    {
        let mut inner = Fat::mount(Inner(&image, &mut disk)).unwrap();
        assert!(inner.read_dir("").unwrap().is_empty());
        inner.mkdir("IC-9700").unwrap();
        inner.mkdir("IC-9700/Setting").unwrap();
        inner
            .write("IC-9700/Setting/COLD.dat", b"synthetic settings fixture")
            .unwrap();
        inner.flush().unwrap();
    }
    let writes = disk.writes;
    let cold = Image::open_card(&mut disk, Card::Ic9700).unwrap();
    assert_eq!(disk.writes, writes, "cold open must not reformat or reseed");
    let mut inner = Fat::mount(Inner(&cold, &mut disk)).unwrap();
    let mut b = [0; 26];
    assert_eq!(
        inner
            .read_at("IC-9700/Setting/COLD.dat", 0, &mut b)
            .unwrap(),
        26
    );
    assert_eq!(&b, b"synthetic settings fixture");
    let mut fs = Fat::mount(&mut disk).unwrap();
    assert_eq!(
        fs.stat(Card::Ic9700.path()).unwrap().size,
        guest_sd::DEFAULT_BYTES as u64
    );
    assert_eq!(fs.stat("radios/ic9700.sd.new").err(), Some(Error::NotFound));
    let mut b = [0; 13];
    fs.read_at("config.txt", 0, &mut b).unwrap();
    assert_eq!(&b, b"boot sentinel");
    let mut b = [0; 15];
    fs.read_at("radios/ic7610.eep", 0, &mut b).unwrap();
    assert_eq!(&b, b"EEPROM sentinel");
}

#[test]
fn absent_705_full_host_and_interrupted_creation_do_not_publish_a_7610_card() {
    use bcm2710_net::{guest_sd, sdimage::Card};
    let mut small = outer(32 * 2048);
    let writes = small.writes;
    assert!(matches!(
        Image::open_card(&mut small, Card::Ic705),
        Err(Error::NotFound)
    ));
    assert!(matches!(
        Image::open_card(&mut small, Card::Ic7610),
        Err(Error::NoSpace)
    ));
    assert_eq!(small.writes, writes);
    let mut disk = outer(128 * 2048);
    Fat::mount(&mut disk)
        .unwrap()
        .write("radios/ic7610.sd.new", b"interrupted")
        .unwrap();
    let writes = disk.writes;
    assert_eq!(guest_sd::ensure(&mut disk), Err(Error::Exists));
    assert_eq!(disk.writes, writes);
    assert_eq!(
        Fat::mount(&mut disk).unwrap().stat(guest_sd::PATH).err(),
        Some(Error::NotFound)
    );
    let mut disk = outer(128 * 2048);
    disk.writes_left = Some(5);
    assert!(Image::open_card(&mut disk, Card::Ic7610).is_err());
    disk.writes_left = None;
    assert_eq!(
        Fat::mount(&mut disk).unwrap().stat(guest_sd::PATH).err(),
        Some(Error::NotFound)
    );
}

#[test]
fn malformed_existing_7610_card_is_preserved_without_first_use_repair() {
    use bcm2710_net::{guest_sd, sdimage::Card};
    let mut disk = outer(32 * 2048);
    Fat::mount(&mut disk)
        .unwrap()
        .write(guest_sd::PATH, b"not sector aligned")
        .unwrap();
    let writes = disk.writes;
    assert!(Image::open_card(&mut disk, Card::Ic7610).is_err());
    assert_eq!(disk.writes, writes);
}

#[test]
fn first_use_respects_outer_mbr_partition_and_existing_read_only_card() {
    use bcm2710_net::{guest_sd, sdimage::Card};
    use fatfs::BlockDevice;
    let mut disk = Sparse::new(128 * 2048 + 2048);
    let mut mbr = [0; 512];
    mbr[450] = 6;
    mbr[454..458].copy_from_slice(&2048u32.to_le_bytes());
    mbr[458..462].copy_from_slice(&(128u32 * 2048).to_le_bytes());
    mbr[510..].copy_from_slice(&[0x55, 0xaa]);
    disk.write(0, &mbr).unwrap();
    let mut part = fatfs::Part {
        dev: &mut disk,
        first: 2048,
        count: 128 * 2048,
    };
    format::format(
        &mut part,
        &Options {
            fat16: true,
            spc: 8,
            ..Options::for_size(128 * 2048)
        },
    )
    .unwrap();
    Fat::mount(&mut part).unwrap().mkdir("radios").unwrap();
    let image = Image::open_card(&mut disk, Card::Ic7610).unwrap();
    assert!(
        Fat::mount(Inner(&image, &mut disk))
            .unwrap()
            .read_dir("")
            .unwrap()
            .is_empty()
    );
    assert_eq!(disk.sector(0), mbr);
    // Set only the outer short directory entry's standard read-only bit.
    // Locate it by name; no firmware filesystem content is involved.
    let name = b"IC7610  SD ";
    let mut found = false;
    for lba in 2048..disk.sectors() {
        let mut sector = disk.sector(lba);
        if let Some(at) = sector.chunks_exact(32).position(|e| &e[..11] == name) {
            sector[at * 32 + 11] |= 1;
            disk.write(lba, &sector).unwrap();
            found = true;
            break;
        }
    }
    assert!(found, "outer entry {}", guest_sd::PATH);
    let ro = Image::open_card(&mut disk, Card::Ic7610).unwrap();
    assert!(ro.read_only());
    let writes = disk.writes;
    let mut request = Request::new(WRITE, 0);
    ro.transfer(&mut disk, &mut request);
    assert_eq!(request.result, Err(Error::ReadOnly));
    assert_eq!(disk.writes, writes);
}
