//! Native IC-9700 storage on regular host files, including torn USB writes.
use super::*;
use fatfs::{
    card::Card as Journal,
    layout::{Extent, Layout},
};
use std::{
    fs::{File, OpenOptions},
    io::{Read, Seek, SeekFrom, Write},
    path::{Path, PathBuf},
    vec,
};

struct Disk {
    file: File,
    cut: Option<usize>,
    steps: usize,
    tear: usize,
}
impl Disk {
    fn open(path: &Path) -> Self {
        Self {
            file: OpenOptions::new()
                .read(true)
                .write(true)
                .open(path)
                .unwrap(),
            cut: None,
            steps: 0,
            tear: 0,
        }
    }
    fn step(&mut self) -> fatfs::Result<()> {
        let step = self.steps;
        self.steps += 1;
        if self.cut.is_some_and(|cut| step >= cut) {
            Err(Error::Io)
        } else {
            Ok(())
        }
    }
}
impl BlockDevice for Disk {
    fn sectors(&self) -> u64 {
        self.file.metadata().unwrap().len() / 512
    }
    fn read(&mut self, lba: u64, b: &mut [u8]) -> fatfs::Result<()> {
        self.file
            .seek(SeekFrom::Start(lba * 512))
            .and_then(|_| self.file.read_exact(b))
            .map_err(|_| Error::Io)
    }
    fn write(&mut self, lba: u64, b: &[u8]) -> fatfs::Result<()> {
        self.file.seek(SeekFrom::Start(lba * 512)).unwrap();
        if self.step().is_err() {
            // A power cut can persist a prefix while the rest retains old bytes.
            // Persist it before losing the process; recovery gets a fresh Card.
            self.file.write_all(&b[..self.tear.min(b.len())]).unwrap();
            self.file.sync_all().unwrap();
            return Err(Error::Io);
        }
        self.file.write_all(b).map_err(|_| Error::Io)
    }
    fn flush(&mut self) -> fatfs::Result<()> {
        self.step()?;
        self.file.sync_all().map_err(|_| Error::Io)
    }
}
struct Temp(PathBuf);
impl Temp {
    fn new(label: &str) -> Self {
        Self(std::env::temp_dir().join(std::format!("ihv-9700-{label}-{}.img", std::process::id())))
    }
}
impl Drop for Temp {
    fn drop(&mut self) {
        let _ = std::fs::remove_file(&self.0);
    }
}
const INNER: usize = 8 << 20;
fn fixture(path: &Path) -> Layout {
    let l = Layout {
        id: 9700,
        boot: Extent {
            first: 2048,
            count: 4096,
        },
        data: Extent {
            first: 8192,
            count: 32768,
        },
        journal: Extent {
            first: 40960,
            count: 1024,
        },
        slots: [
            Extent {
                first: 2100,
                count: 1,
            },
            Extent {
                first: 2101,
                count: 1,
            },
        ],
        recovery: Extent {
            first: 2102,
            count: 1,
        },
        state: Extent {
            first: 2103,
            count: 2,
        },
        recovery_len: 1,
        recovery_crc: 0,
    };
    File::create(path).unwrap().set_len(41984 * 512).unwrap();
    let mut d = Disk::open(path);
    let mut mbr = [0; 512];
    mbr[510..].copy_from_slice(&[0x55, 0xaa]);
    for (i, e) in [l.boot, l.data, l.journal].iter().enumerate() {
        let p = 446 + i * 16;
        mbr[p + 4] = if i == 2 { 0xda } else { 0x0c };
        mbr[p + 8..p + 12].copy_from_slice(&(e.first as u32).to_le_bytes());
        mbr[p + 12..p + 16].copy_from_slice(&(e.count as u32).to_le_bytes());
    }
    d.write(0, &mbr).unwrap();
    for at in [1, 2] {
        d.write(at, &l.encode()).unwrap();
    }
    for at in [l.journal.first, l.journal.first + 1] {
        d.write(at, &fatfs::card::empty_journal()).unwrap();
    }
    fatfs::format::format(
        &mut Part {
            dev: &mut d,
            first: l.data.first,
            count: l.data.count,
        },
        &fatfs::format::Options {
            spc: 2,
            fat16: true,
            label: *b"PI USB TEST",
            serial: 9700,
            hidden: l.data.first as u32,
        },
    )
    .unwrap();
    let Volume::Fat(mut f) = Volume::open_data(&mut d).unwrap() else {
        panic!()
    };
    f.mkdir("radios").unwrap();
    f.write("sentinel.txt", b"keep host storage").unwrap();
    // Deliberately fragment the native image across a second file.
    f.write("radios/ic9700.sd", &vec![0; INNER / 2]).unwrap();
    f.write("barrier", &[0x77; 4096]).unwrap();
    f.append("radios/ic9700.sd", &vec![0; INNER / 2]).unwrap();
    f.flush().unwrap();
    l
}
fn image(path: &Path) -> (Image, Journal<Disk>) {
    let mut d = Journal::open(Disk::open(path)).unwrap();
    let image = Image::open_card(&mut d, Card::Ic9700).unwrap();
    assert!(!image.read_only());
    assert_eq!(image.blocks(), (INNER / 512) as u32);
    (image, d)
}
#[test]
fn ic9700_native_journal_and_power_cuts() {
    let base = Temp::new("base");
    let trial = Temp::new("cut");
    let l = fixture(&base.0);
    let (map, mut d) = image(&base.0);
    let mut request = Request::new(WRITE, (INNER / 512 - 1) as u32);
    request.data = [0x39; 512];
    map.transfer(&mut d, &mut request);
    assert_eq!(request.result, Ok(0));
    drop(d);
    // Count the actual production journal's writes and cache flushes.
    std::fs::copy(&base.0, &trial.0).unwrap();
    let (map, d) = image(&trial.0);
    let before = d.into_device().steps;
    let mut raw = Disk::open(&trial.0);
    raw.steps = before;
    let mut d = Journal::open(raw).unwrap();
    request.data = [0xa6; 512];
    map.transfer(&mut d, &mut request);
    assert_eq!(request.result, Ok(0));
    let steps = d.into_device().steps - before;
    // Fail every write and flush; also tear each write at several offsets.
    for cut in 0..=steps {
        for tear in [0, 1, 257, 511] {
            std::fs::copy(&base.0, &trial.0).unwrap();
            let (map, d) = image(&trial.0);
            let mut raw = d.into_device();
            raw.steps = 0;
            raw.cut = Some(cut);
            raw.tear = tear;
            let mut d = Journal::open(raw).unwrap();
            map.transfer(&mut d, &mut request);
            let acknowledged = request.result.is_ok();
            if !acknowledged {
                assert!(d.write_locked());
                let mut next = Request::new(WRITE, 0);
                map.transfer(&mut d, &mut next);
                assert_eq!(next.result, Err(Error::WriteLocked));
            }
            drop(d);
            let (map, mut recovered) = image(&trial.0);
            let mut read = Request::new(READ, request.lba);
            map.transfer(&mut recovered, &mut read);
            assert_eq!(read.result, Ok(0), "cut={cut}, tear={tear}");
            assert!(read.data == [0x39; 512] || read.data == [0xa6; 512]);
            if acknowledged {
                assert_eq!(read.data, [0xa6; 512]);
            }
            let Volume::Fat(mut f) = Volume::open_data(&mut recovered).unwrap() else {
                panic!()
            };
            let mut sentinel = [0; 17];
            assert_eq!(
                f.read_at("sentinel.txt", 0, &mut sentinel).unwrap(),
                sentinel.len()
            );
            assert_eq!(&sentinel, b"keep host storage");
            assert_eq!(f.stat("radios/ic9700.sd").unwrap().size, INNER as u64);
            drop(f);
            assert!(!fatfs::card::journal_pending(&mut recovered, l).unwrap());
        }
    }
}
#[test]
fn ic9700_plain_or_readonly_backing_never_writes() {
    let path = Temp::new("readonly");
    fixture(&path.0);
    for readonly in [false, true] {
        let mut d = if readonly {
            Journal::read_only(Disk::open(&path.0)).unwrap()
        } else {
            Journal::open(Disk::open(&path.0)).unwrap()
        };
        // A plain file has fsync, but supplies no torn-sector recovery.
        let map = if readonly {
            Image::open_card(&mut d, Card::Ic9700).unwrap()
        } else {
            Image::open_card(Disk::open(&path.0), Card::Ic9700).unwrap()
        };
        assert!(map.read_only());
        let mut write = Request::new(WRITE, 0);
        map.transfer(&mut d, &mut write);
        assert_eq!(write.result, Err(Error::ReadOnly));
        let mut read = Request::new(READ, 0);
        map.transfer(&mut d, &mut read);
        assert_eq!(read.result, Ok(0));
    }
}

#[test]
fn ic9700_sdhi_files_survive_native_reopen() {
    let path = Temp::new("media");
    fixture(&path.0);
    let mut guest = crate::guest_sd::tests::Guest::boot_card(&path.0, true);
    fatfs::format::format(
        &mut guest,
        &fatfs::format::Options {
            spc: 2,
            fat16: true,
            label: *b"IC-9700    ",
            serial: 9700,
            hidden: 0,
        },
    )
    .unwrap();
    let Volume::Fat(mut fs) = Volume::open(guest).unwrap() else {
        panic!()
    };
    for dir in [
        "IC-9700",
        "IC-9700/Capture",
        "IC-9700/Voice",
        "IC-9700/Voice/20261204",
        "IC-9700/Setting",
    ] {
        fs.mkdir(dir).unwrap();
    }
    let mut files = vec![(
        "IC-9700/Setting/synthetic.icf",
        b"original test settings\r\n".to_vec(),
    )];
    if let Some(root) = std::env::var_os("ICOM_SD_MEDIA_FIXTURES") {
        let root = PathBuf::from(root);
        for (source, dest) in [
            ("capture.bmp", "IC-9700/Capture/20261204_120000.bmp"),
            ("capture.png", "IC-9700/Capture/20261204_120001.png"),
            (
                "recording-1.wav",
                "IC-9700/Voice/20261204/20261204_120002.wav",
            ),
            (
                "recording-2.wav",
                "IC-9700/Voice/20261204/20261204_120003.wav",
            ),
        ] {
            files.push((dest, std::fs::read(root.join(source)).unwrap()));
        }
    }
    for (name, bytes) in &files {
        fs.write(name, bytes).unwrap();
    }
    // Native storage must persist arbitrary GR-FILE effects, including rename,
    // overwrite/delete and reformat, without knowing request opcodes itself.
    fs.write("IC-9700/Setting/old.icf", b"discard").unwrap();
    fs.rename("IC-9700/Setting/old.icf", "IC-9700/Setting/new.icf")
        .unwrap();
    fs.remove("IC-9700/Setting/new.icf").unwrap();
    fs.flush().unwrap();
    drop(fs);
    let guest = crate::guest_sd::tests::Guest::boot_card(&path.0, true);
    let Volume::Fat(mut fs) = Volume::open(guest).unwrap() else {
        panic!()
    };
    assert_eq!(
        fs.stat("IC-9700/Setting/new.icf").err(),
        Some(Error::NotFound)
    );
    for (name, expected) in files {
        let mut actual = vec![0; expected.len()];
        assert_eq!(fs.read_at(name, 0, &mut actual).unwrap(), expected.len());
        assert_eq!(actual, expected, "{name}");
        if let Some(root) = std::env::var_os("ICOM_SD_MEDIA_ROUNDTRIP") {
            let dir = PathBuf::from(root);
            std::fs::create_dir_all(&dir).unwrap();
            std::fs::write(dir.join(name.rsplit('/').next().unwrap()), actual).unwrap();
        }
    }
}
