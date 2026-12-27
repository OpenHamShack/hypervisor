use super::*;
use hv_core::i2c::I2cTarget;
use hv_core::mmio::{
    Ctx, Device, Io,
    testkit::{Irqs as Lines, Ram},
};
use ic7610::board::Board;
use rza1::sdhi::{EVENT_NS, Irqs, Sdhi};
use std::{
    boxed::Box,
    fs::{File, OpenOptions},
    io::{Read, Seek, SeekFrom, Write},
    path::{Path, PathBuf},
    vec,
    vec::Vec,
};

const INNER: usize = 8 << 20;
struct FileDisk(File);
impl FileDisk {
    fn open(p: &Path) -> Self {
        Self(OpenOptions::new().read(true).write(true).open(p).unwrap())
    }
}
impl BlockDevice for FileDisk {
    fn sectors(&self) -> u64 {
        self.0.metadata().unwrap().len() / 512
    }
    fn read(&mut self, lba: u64, b: &mut [u8]) -> fatfs::Result<()> {
        self.0
            .seek(SeekFrom::Start(lba * 512))
            .and_then(|_| self.0.read_exact(b))
            .map_err(|_| Error::Io)
    }
    fn write(&mut self, lba: u64, b: &[u8]) -> fatfs::Result<()> {
        self.0
            .seek(SeekFrom::Start(lba * 512))
            .and_then(|_| self.0.write_all(b))
            .map_err(|_| Error::Io)
    }
    fn flush(&mut self) -> fatfs::Result<()> {
        self.0.sync_data().map_err(|_| Error::Io)
    }
}
struct Image {
    path: PathBuf,
    mapping: crate::sdimage::Image,
    native: bool,
}
impl rza1::sdcard::BlockDevice for Image {
    fn blocks(&self) -> u32 {
        (INNER / 512) as u32
    }
    fn read(&mut self, lba: u32, b: &mut [u8; 512]) -> Result<(), ()> {
        let mut r = crate::sdimage::Request::new(crate::sdimage::READ, lba);
        if self.native {
            self.mapping.transfer(fatfs::card::Card::open(FileDisk::open(&self.path)).unwrap(), &mut r);
        } else {
            self.mapping.transfer(FileDisk::open(&self.path), &mut r);
        }
        r.result.map_err(|_| ())?;
        *b = r.data;
        Ok(())
    }
    fn write(&mut self, lba: u32, b: &[u8; 512]) -> Result<(), ()> {
        let mut r = crate::sdimage::Request::new(crate::sdimage::WRITE, lba);
        r.data = *b;
        if self.native {
            self.mapping.transfer(fatfs::card::Card::open(FileDisk::open(&self.path)).unwrap(), &mut r);
        } else {
            self.mapping.transfer(FileDisk::open(&self.path), &mut r);
        }
        r.result.map(|_| ()).map_err(|_| ())
    }
}
// The filesystem uses the SD command/data protocol, including a fresh
// enumeration on every power cycle, rather than reaching into the image.
pub(crate) struct Guest {
    s: Sdhi,
    now: u64,
    irq: Lines,
    ram: Ram,
    rca: u32,
}
impl Guest {
    fn update(&mut self) {
        self.s.update(
            &Ctx { now_ns: self.now },
            &mut Io {
                irq: &mut self.irq,
                mem: &mut self.ram,
            },
        );
    }
    fn rd(&mut self, off: u32, size: u8) -> u32 {
        let v = self.s.read(&Ctx { now_ns: self.now }, off, size);
        self.update();
        v
    }
    fn wr(&mut self, off: u32, size: u8, v: u32) {
        self.s.write(&Ctx { now_ns: self.now }, off, size, v);
        self.update();
    }
    fn run(&mut self) {
        while let Some(t) = self.s.next_event_ns() {
            self.now = t;
            self.update();
        }
    }
    fn cmd(&mut self, cmd: u16, arg: u32) -> u32 {
        self.wr(0x1c, 2, 0xfffa);
        self.wr(0x1e, 2, 0);
        self.wr(4, 4, arg);
        self.wr(0, 2, cmd as u32);
        self.now += EVENT_NS;
        self.update();
        self.rd(0x0c, 4)
    }
    fn boot(path: &Path) -> Self {
        Self::boot_card(path, false)
    }
    pub(crate) fn boot_card(path: &Path, native: bool) -> Self {
        let mut s = Sdhi::new(Irqs {
            card_detect: 302,
            access: 303,
            sdio: 304,
        });
        s.insert(Box::leak(Box::new(Image {
            path: path.into(),
            mapping: if native {
                crate::sdimage::Image::open_card(
                    fatfs::card::Card::open(FileDisk::open(path)).unwrap(),
                    crate::sdimage::Card::Ic9700,
                ).unwrap()
            } else { crate::sdimage::Image::open_card(
                FileDisk::open(path),
                crate::sdimage::Card::Ic7610,
            )
            .unwrap() },
            native,
        })));
        let mut g = Self {
            s,
            now: 0,
            irq: Lines::default(),
            ram: Ram::new(0, 16),
            rca: 0,
        };
        g.wr(0xe0, 2, 0);
        g.wr(0xe0, 2, 1);
        assert_ne!(g.rd(0x1c, 2) & (1 << 5), 0, "card detect");
        g.cmd(0, 0);
        assert_eq!(g.cmd(8, 0x1aa), 0x1aa);
        g.cmd(55, 0);
        g.cmd(41, 0x40ff8000);
        g.cmd(2, 0);
        let rca = g.cmd(3, 0) & 0xffff0000;
        g.rca = rca;
        g.cmd(9, rca);
        g.cmd(7, rca);
        g.cmd(16, 512);
        g
    }
    fn status(&mut self) -> fatfs::Result<()> {
        if self.cmd(13, self.rca) & 0xfff80000 != 0 {
            Err(Error::Io)
        } else {
            Ok(())
        }
    }
}
impl BlockDevice for Guest {
    fn sectors(&self) -> u64 {
        (INNER / 512) as u64
    }
    fn read(&mut self, lba: u64, b: &mut [u8]) -> fatfs::Result<()> {
        for (i, dst) in b.chunks_exact_mut(512).enumerate() {
            self.cmd(17, ((lba + i as u64) * 512) as u32);
            self.run();
            assert_ne!(self.rd(0x1e, 2) & (1 << 8), 0, "BRE");
            for word in dst.chunks_exact_mut(4) {
                word.copy_from_slice(&self.rd(0x30, 4).to_le_bytes());
            }
            self.status()?;
        }
        Ok(())
    }
    fn write(&mut self, lba: u64, b: &[u8]) -> fatfs::Result<()> {
        for (i, src) in b.chunks_exact(512).enumerate() {
            self.cmd(24, ((lba + i as u64) * 512) as u32);
            self.run();
            assert_ne!(self.rd(0x1e, 2) & (1 << 9), 0, "BWE");
            for word in src.chunks_exact(4) {
                self.wr(0x30, 4, u32::from_le_bytes(word.try_into().unwrap()));
            }
            self.status()?;
        }
        Ok(())
    }
}
fn fat(dev: impl BlockDevice) -> fatfs::fat::Fat<impl BlockDevice> {
    let Volume::Fat(f) = Volume::open(dev).unwrap() else {
        panic!("FAT required")
    };
    f
}
fn payload(n: usize) -> Vec<u8> {
    (0..n).map(|i| (i.wrapping_mul(17) >> 3) as u8).collect()
}
const FILES: [(&str, usize); 3] = [
    ("IC-7610/Capture/test.bmp", 12017),
    ("IC-7610/Setting/test.dat", 7003),
    ("IC-7610/Voice/test.wav", 66013),
];
fn write_phase(path: &Path) {
    let file = File::create(path).unwrap();
    file.set_len(64 << 20).unwrap();
    drop(file);
    let options = fatfs::format::Options {
        spc: 4,
        fat16: true,
        label: *b"TEST PI    ",
        serial: 1,
        hidden: 0,
    };
    let mut dev = FileDisk::open(path);
    fatfs::format::format(&mut dev, &options).unwrap();
    let mut outer = fat(dev);
    outer.mkdir("radios").unwrap();
    outer
        .write("config.txt", b"synthetic boot sentinel")
        .unwrap();
    // Force a fragmented image; its last block must still map correctly.
    outer.write(PATH, &vec![0; INNER / 2]).unwrap();
    outer.write("barrier", &vec![0x5a; 8192]).unwrap();
    outer.append(PATH, &vec![0; INNER / 2]).unwrap();
    outer.flush().unwrap();
    drop(outer);
    assert_eq!(blocks(FileDisk::open(path)).unwrap(), (INNER / 512) as u32);
    let mut guest = Guest::boot(path);
    let opts = fatfs::format::Options {
        spc: 2,
        fat16: true,
        label: *b"IC-7610    ",
        serial: 2,
        hidden: 0,
    };
    fatfs::format::format(&mut guest, &opts).unwrap();
    let mut inner = fat(guest);
    inner.mkdir("IC-7610").unwrap();
    for dir in ["Capture", "Setting", "Voice"] {
        inner.mkdir(&std::format!("IC-7610/{dir}")).unwrap();
    }
    for (p, n) in FILES {
        inner.write(p, &payload(n)).unwrap();
    }
    inner.flush().unwrap();
    drop(inner);
    let mut last = [0x69; 512];
    sector(
        FileDisk::open(path),
        (INNER / 512 - 1) as u32,
        &mut last,
        true,
    )
    .unwrap();
    let mut main = Board::new(&[], 0, &[]);
    let e = &mut main.parts.eeprom;
    // Guest menu write and changed VFO, through the actual serial part.
    for (addr, bytes) in [
        (0x184c, &[0u8; 7][..]),
        (0x1e24, &14_200_000u32.to_le_bytes()[..]),
    ] {
        assert!(e.start(0, 0x50, false));
        e.write((addr >> 8) as u8);
        e.write(addr as u8);
        for &b in bytes {
            e.write(b);
        }
        e.stop(0);
    }
    crate::radios::save(FileDisk::open(path), "ic7610", e.contents()).unwrap();
}
fn read_phase(path: &Path) {
    let mut outer = fat(FileDisk::open(path));
    let mut sentinel = [0; b"synthetic boot sentinel".len()];
    outer.read_at("config.txt", 0, &mut sentinel).unwrap();
    assert_eq!(&sentinel, b"synthetic boot sentinel");
    let p = crate::radios::save_path("ic7610");
    let mut save = vec![0; outer.stat(&p).unwrap().size as usize];
    outer.read_at(&p, 0, &mut save).unwrap();
    drop(outer);
    let mut main = Board::new(crate::radios::decode_save(&save).unwrap(), 0, &[]);
    assert_eq!(
        &main.parts.eeprom.contents()[0x1e24..0x1e28],
        &14_200_000u32.to_le_bytes()
    );
    assert_eq!(&main.parts.eeprom.contents()[0x184c..0x1853], &[0; 7]);
    assert!(!main.parts.eeprom.take_dirty());
    let mut inner = fat(Guest::boot(path));
    for (p, n) in FILES {
        let mut actual = vec![0; n];
        assert_eq!(inner.read_at(p, 0, &mut actual).unwrap(), n);
        assert_eq!(actual, payload(n));
    }
    drop(inner);
    let mut last = [0; 512];
    sector(
        FileDisk::open(path),
        (INNER / 512 - 1) as u32,
        &mut last,
        false,
    )
    .unwrap();
    assert_eq!(last, [0x69; 512]);
    let mut replacement = [0x99; 512];
    assert!(matches!(
        sector(
            RejectWrites(FileDisk::open(path)),
            (INNER / 512 - 1) as u32,
            &mut replacement,
            true
        ),
        Err(Error::Io)
    ));
    sector(
        FileDisk::open(path),
        (INNER / 512 - 1) as u32,
        &mut last,
        false,
    )
    .unwrap();
    assert_eq!(last, [0x69; 512]);
    assert!(sector(FileDisk::open(path), (INNER / 512) as u32, &mut last, true).is_err());
    assert!(sector(FileDisk::open(path), (INNER / 512) as u32, &mut last, false).is_err());
}
#[test]
fn file_power_cycle() {
    let path = std::env::var_os("ICOM_STORAGE_TEST_CARD").map(PathBuf::from);
    if let Some(path) = path {
        match std::env::var("ICOM_STORAGE_TEST_PHASE").unwrap().as_str() {
            "write" => write_phase(&path),
            "read" => read_phase(&path),
            _ => panic!("write|read"),
        }
    } else {
        let path =
            std::env::temp_dir().join(std::format!("ihv-storage-{}.img", std::process::id()));
        write_phase(&path);
        read_phase(&path);
        std::fs::remove_file(path).unwrap();
    }
}

struct RejectWrites(FileDisk);
impl BlockDevice for RejectWrites {
    fn sectors(&self) -> u64 {
        self.0.sectors()
    }
    fn read(&mut self, lba: u64, data: &mut [u8]) -> fatfs::Result<()> {
        self.0.read(lba, data)
    }
    fn write(&mut self, _: u64, _: &[u8]) -> fatfs::Result<()> {
        Err(Error::Io)
    }
}
