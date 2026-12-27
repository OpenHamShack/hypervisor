//! Writes checked against a separate disk walker and an in-memory model.
mod common;
#[path = "exfat_image/check.rs"]
mod exfat_check;
mod exfat_image;

use common::{Rng, Sparse, pattern};
use exfat_image::*;
use fatfs::{BlockDevice, Error, exfat::ExFat};
use std::collections::BTreeMap;

fn read(f: &mut ExFat<&mut Sparse>, path: &str) -> Vec<u8> {
    let n = f.stat(path).unwrap().size as usize;
    let mut out = vec![0xCC; n];
    assert_eq!(f.read_at(path, 0, &mut out).unwrap(), n);
    out
}

#[test]
fn operations_survive_remount_with_exact_bitmap_accounting() {
    for shift in [0, 3, 8] {
        let mut img = build(Options { spc_shift: shift, ..Options::default() }, vec![]);
        let initial;
        {
            let mut f = ExFat::mount(&mut img.dev).unwrap();
            initial = f.free_bytes().unwrap();
            f.mkdir("/Café 🎮").unwrap();
            f.write("/Café 🎮/Été.txt", b"abc").unwrap();
            f.append("/CAFÉ 🎮/été.TXT", &pattern(13001, 1)).unwrap();
            let mut want = b"abc".to_vec();
            want.extend(pattern(13001, 1));
            assert_eq!(read(&mut f, "/Café 🎮/Été.txt"), want);
            f.truncate("/Café 🎮/Été.txt", 517).unwrap();
            want.truncate(517);
            f.truncate("/Café 🎮/Été.txt", 15000).unwrap();
            want.resize(15000, 0);
            f.write_at("/Café 🎮/Été.txt", 16000, b"tail").unwrap();
            want.resize(16000, 0);
            want.extend(b"tail");
            assert_eq!(read(&mut f, "/Café 🎮/Été.txt"), want);
            f.rename("/Café 🎮/Été.txt", "/a much longer 🎮 name.txt").unwrap();
            f.rename("/Café 🎮", "/Renamed").unwrap();
            f.remove("/Renamed").unwrap();
            f.write("/a much longer 🎮 name.txt", b"replacement").unwrap();
            assert_eq!(read(&mut f, "/a much longer 🎮 name.txt"), b"replacement");
            f.flush().unwrap();
        }
        exfat_check::check(&img.dev, false, false);
        let mut f = ExFat::mount(&mut img.dev).unwrap();
        assert_eq!(read(&mut f, "/A MUCH LONGER 🎮 NAME.TXT"), b"replacement");
        f.truncate("/a much longer 🎮 name.txt", 0).unwrap();
        f.remove("/a much longer 🎮 name.txt").unwrap();
        assert_eq!(f.free_bytes().unwrap(), initial);
        f.flush().unwrap();
        drop(f);
        exfat_check::check(&img.dev, false, false);
    }
}

#[test]
fn contiguous_extension_and_conversion_preserve_preexisting_data() {
    for layout in [Layout::Contiguous, Layout::Chained, Layout::Fragmented] {
        let old = pattern(1024, 9);
        let mut img = build(Options::default(), vec![file("old", old.clone(), layout), file("blocker", pattern(512, 3), Layout::Contiguous)]);
        let mut f = ExFat::mount(&mut img.dev).unwrap();
        f.append("old", &pattern(1700, 2)).unwrap();
        let mut want = old;
        want.extend(pattern(1700, 2));
        assert_eq!(read(&mut f, "old"), want);
        assert_eq!(read(&mut f, "blocker"), pattern(512, 3));
        f.write("fresh", &pattern(1024, 4)).unwrap();
        f.append("fresh", &pattern(1536, 5)).unwrap();
        f.flush().unwrap();
        drop(f);
        let streams = exfat_check::check(&img.dev, false, false);
        assert!(!streams["old"].contiguous, "must convert when tail is occupied");
        assert!(streams["fresh"].contiguous, "fresh contiguous file should extend in place");
    }
}

#[test]
fn directory_growth_moves_case_only_rename_and_long_names() {
    let mut img = build(Options::default(), vec![dir("existing", Layout::Contiguous, vec![file("keep", b"safe".to_vec(), Layout::Contiguous)])]);
    let mut f = ExFat::mount(&mut img.dev).unwrap();
    f.mkdir("other").unwrap();
    for i in 0..100 {
        f.write(&format!("existing/{i} — {}", "é".repeat(80)), &pattern(11, i)).unwrap();
    }
    f.rename("existing/keep", "other/Keep").unwrap();
    f.rename("other/Keep", "other/KEEP").unwrap();
    assert_eq!(f.read_dir("other").unwrap()[0].name, "KEEP");
    f.rename("existing", "other/moved").unwrap();
    assert_eq!(f.read_dir("other/moved").unwrap().len(), 100);
    assert_eq!(f.rename("other", "OTHER/moved/cycle"), Err(Error::Invalid));
    assert_eq!(f.remove("other"), Err(Error::NotEmpty));
    let longest = "🎮".repeat(127) + "a";
    f.write(&longest, b"long").unwrap();
    assert_eq!(f.write(&(longest + "a"), b"x"), Err(Error::NameTooLong));
    for bad in ["bad?", "bad.", "a/../bad", "bad ", "bad\\name"] {
        assert_eq!(f.write(bad, b"x"), Err(Error::Invalid));
    }
    f.flush().unwrap();
    drop(f);
    exfat_check::check(&img.dev, false, false);
}

#[test]
fn vdl_never_exposes_the_old_contents_of_reused_clusters() {
    let mut img = build(Options::default(), vec![Node::File { name: "partial".into(), data: vec![0xCC; 3000], layout: Layout::Contiguous, valid: Some(17) }]);
    let mut f = ExFat::mount(&mut img.dev).unwrap();
    f.append("partial", b"end").unwrap();
    let got = read(&mut f, "partial");
    assert_eq!(&got[..17], &[0xCC; 17]);
    assert!(got[17..3000].iter().all(|&b| b == 0));
    assert_eq!(&got[3000..], b"end");
    f.truncate("partial", 2).unwrap();
    f.truncate("partial", 3000).unwrap();
    let got = read(&mut f, "partial");
    assert_eq!(&got[..2], &[0xCC; 2]);
    assert!(got[2..].iter().all(|&b| b == 0));
    f.flush().unwrap();
    drop(f);
    exfat_check::check(&img.dev, false, false);
}

#[test]
fn full_volume_refusals_do_not_lose_existing_files_or_space() {
    let mut img = build(Options { clusters: 45, ..Options::default() }, vec![]);
    let mut f = ExFat::mount(&mut img.dev).unwrap();
    f.write("keep", &pattern(512, 1)).unwrap();
    let free = f.free_bytes().unwrap();
    assert_eq!(f.write("too big", &vec![1; free as usize + 512]), Err(Error::NoSpace));
    assert_eq!(f.free_bytes().unwrap(), free);
    assert_eq!(read(&mut f, "keep"), pattern(512, 1));
    f.write("fill", &vec![2; free as usize]).unwrap();
    assert_eq!(f.append("keep", &[3; 512]), Err(Error::NoSpace));
    assert_eq!(f.write("keep", b"replace"), Err(Error::NoSpace));
    f.truncate("fill", 0).unwrap();
    f.remove("fill").unwrap();
    f.flush().unwrap();
    drop(f);
    exfat_check::check(&img.dev, false, false);
}

#[test]
fn random_round_trips_match_an_in_memory_model() {
    for seed in [1, 0x5EED, 0x123456789] {
        let mut img = build(Options { clusters: 4093, ..Options::default() }, vec![]);
        let mut rng = Rng(seed);
        let mut model: BTreeMap<String, Vec<u8>> = BTreeMap::new();
        for step in 0..1500 {
            let name = format!("file {} é 🎮.bin", rng.below(24));
            let op = rng.below(7);
            let n = rng.below(3500) as usize;
            let bytes = rng.bytes(n);
            let mut f = ExFat::mount(&mut img.dev).unwrap();
            match op {
                0 => {
                    f.write(&name, &bytes).unwrap();
                    model.insert(name, bytes);
                }
                1 => {
                    f.append(&name, &bytes).unwrap();
                    model.entry(name).or_default().extend(bytes);
                }
                2 if model.contains_key(&name) => {
                    f.remove(&name).unwrap();
                    model.remove(&name);
                }
                3 if model.contains_key(&name) => {
                    f.truncate(&name, n as u64).unwrap();
                    model.get_mut(&name).unwrap().resize(n, 0);
                }
                4 if model.contains_key(&name) => {
                    let off = rng.below(4000) as usize;
                    f.write_at(&name, off as u64, &bytes).unwrap();
                    if !bytes.is_empty() {
                        let v = model.get_mut(&name).unwrap();
                        v.resize(v.len().max(off + bytes.len()), 0);
                        v[off..off + bytes.len()].copy_from_slice(&bytes);
                    }
                }
                5 if model.contains_key(&name) => {
                    let to = format!("file {} é 🎮.bin", rng.below(24));
                    if !model.contains_key(&to) {
                        f.rename(&name, &to).unwrap();
                        let data = model.remove(&name).unwrap();
                        model.insert(to, data);
                    }
                }
                _ => {}
            }
            assert_eq!(f.read_dir("/").unwrap().len(), model.len(), "seed {seed} step {step}");
            for (name, want) in &model {
                assert_eq!(&read(&mut f, name), want, "seed {seed} step {step} {name}");
            }
            f.flush().unwrap();
            drop(f);
            exfat_check::check(&img.dev, false, false);
        }
    }
}

fn operation<D: BlockDevice>(f: &mut ExFat<D>, op: usize) -> fatfs::Result<()> {
    match op {
        0 => f.write("target", &pattern(1300, 44)),
        1 => f.append("target", &pattern(1100, 55)),
        2 => f.truncate("target", 111),
        3 => f.remove("target"),
        4 => f.mkdir("new directory"),
        5 => f.rename("target", "a very long renamed target 🎮.bin"),
        6 => f.rename("folder", "renamed folder"),
        7 => f.write("folder/new child", b"new"),
        8 => f.write_at("target", 1500, b"tail"),
        _ => f.truncate("target", 2000),
    }
}

#[test]
fn power_cut_at_every_write_keeps_unrelated_files_reachable() {
    for layout in [Layout::Contiguous, Layout::Fragmented] {
        // Raw padding puts the folder primary in the last slot of a
        // sector: updating its Stream Extension crosses a sector boundary.
        let mut padding = [0; 32];
        padding[0] = 0x01;
        let nodes = vec![
            file("keep", pattern(777, 1), layout),
            file("target", pattern(900, 2), layout),
            Node::Raw(vec![padding; 6]),
            dir("folder", layout, (0..5).map(|i| file(&format!("child{i}"), pattern(30, i), layout)).collect()),
        ];
        let img = build(Options::default(), nodes);
        for op in 0..10 {
            let mut whole = img.dev.snapshot();
            {
                let mut f = ExFat::mount(&mut whole).unwrap();
                operation(&mut f, op).unwrap();
                f.flush().unwrap();
            }
            let writes = whole.writes;
            exfat_check::check(&whole, false, false);
            for cut in 0..=writes {
                let mut d = img.dev.snapshot();
                d.writes_left = Some(cut);
                {
                    let mut f = ExFat::mount(&mut d).unwrap();
                    let _ = operation(&mut f, op).and_then(|_| f.flush());
                }
                d.writes_left = None;
                let dirty = d.sector(0)[106] & 2 != 0;
                exfat_check::check(&d, dirty, dirty);
                let mut f = ExFat::mount(&mut d).unwrap();
                assert_eq!(read(&mut f, "keep"), pattern(777, 1), "op {op} cut {cut}");
                // A moved directory can have either name during the cut.
                let folder = if f.stat("folder").is_ok() { "folder" } else { "renamed folder" };
                for i in 0..5 {
                    assert_eq!(read(&mut f, &format!("{folder}/child{i}")), pattern(30, i), "op {op} cut {cut}");
                }
            }
        }
    }
}

#[test]
fn dirty_flag_lifecycle_and_failed_write_cannot_be_marked_clean() {
    let mut img = build(Options::default(), vec![]);
    {
        let mut f = ExFat::mount(&mut img.dev).unwrap();
        f.write("x", b"x").unwrap();
    }
    assert_eq!(img.dev.sector(0)[106] & 2, 2);
    {
        let mut f = ExFat::mount(&mut img.dev).unwrap();
        assert!(f.read_only());
        assert_eq!(f.write("unsafe before repair", b"x"), Err(Error::ReadOnly));
        f.flush().unwrap();
    }
    assert_eq!(img.dev.sector(0)[106] & 2, 2, "mounted dirty remains dirty");
    let mut img = build(Options::default(), vec![]);
    {
        img.dev.writes_left = Some(1);
        let mut f = ExFat::mount(&mut img.dev).unwrap();
        assert_eq!(f.write("x", b"x"), Err(Error::Io));
        f.device().writes_left = None;
        assert!(f.read_only());
        assert_eq!(f.write("y", b"y"), Err(Error::ReadOnly));
        assert_eq!(f.flush(), Err(Error::Io));
    }
    assert_eq!(img.dev.sector(0)[106] & 2, 2);
    let mut img = build(Options::default(), vec![]);
    {
        let mut f = ExFat::mount(&mut img.dev).unwrap();
        f.write("x", b"x").unwrap();
        f.flush().unwrap();
    }
    assert_eq!(img.dev.sector(0)[106] & 2, 0);
}

fn save_image(d: &Sparse, path: &std::path::Path) {
    use std::io::{Seek, SeekFrom, Write};
    let mut f = std::fs::File::create(path).unwrap();
    f.set_len(d.sectors * 512).unwrap();
    for s in 0..d.sectors {
        let bytes = d.sector(s);
        if bytes.iter().any(|&x| x != 0) {
            f.seek(SeekFrom::Start(s * 512)).unwrap();
            f.write_all(&bytes).unwrap();
        }
    }
}

struct Scratch(std::path::PathBuf);
impl Scratch {
    // A missing TMPDIR is as good a reason to skip this interchange test
    // as a missing format tool: a CI/merge-train container with neither
    // set nor exfat-utils installed should see one SKIP, not a panic that
    // takes the rest of the suite down with it (train boot8, 9 Nov).
    fn new(label: &str) -> Option<Self> {
        let tmp = std::env::var_os("TMPDIR")?;
        Some(Self(std::path::PathBuf::from(tmp).join(format!("fsrw-{label}-{}.img", std::process::id()))))
    }
}
impl Drop for Scratch {
    fn drop(&mut self) {
        let _ = std::fs::remove_file(&self.0);
    }
}

/// Both macOS tools require an ioctl-capable disk device here; do not
/// silently call a failed format/fsck a passing compatibility check.
fn native_image(label: &str) -> Option<(Sparse, Scratch, &'static str)> {
    use std::io::Read;
    let Some(path) = Scratch::new(label) else {
        eprintln!("SKIP native exFAT interchange: TMPDIR is not set");
        return None;
    };
    let file = std::fs::File::create(&path.0).unwrap();
    file.set_len(64 << 20).unwrap();
    drop(file);
    let mac = cfg!(target_os = "macos");
    let format = if mac { "/sbin/newfs_exfat" } else { "mkfs.exfat" };
    let check = if mac { "/sbin/fsck_exfat" } else { "fsck.exfat" };
    let args = if mac { vec!["-v", "FSRW", "-S", "512", "-s", "131072"] } else { vec!["-L", "FSRW"] };
    let output = match std::process::Command::new(format).args(args).arg(&path.0).output() {
        Ok(o) => o,
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => {
            eprintln!("SKIP native exFAT interchange: {format} unavailable");
            return None;
        }
        Err(e) => panic!("{format}: {e}"),
    };
    if !output.status.success() && mac && String::from_utf8_lossy(&output.stderr).contains("could not get total sectors") {
        eprintln!("SKIP native exFAT interchange: newfs_exfat requires a disk device; regular-file ioctl is unavailable");
        return None;
    }
    assert!(output.status.success(), "{format}: {}{}", String::from_utf8_lossy(&output.stdout), String::from_utf8_lossy(&output.stderr));
    let mut file = std::fs::File::open(&path.0).unwrap();
    let mut dev = Sparse::new(file.metadata().unwrap().len() / 512);
    let mut bytes = [0; 512];
    for lba in 0..dev.sectors {
        file.read_exact(&mut bytes).unwrap();
        dev.put(lba, &bytes);
    }
    Some((dev, path, check))
}

fn fsck(tool: &str, path: &std::path::Path, repair: bool) -> std::process::Output {
    std::process::Command::new(tool).arg(if repair { "-y" } else { "-n" }).arg(path).output().unwrap()
}
fn assert_fsck_clean(output: std::process::Output) {
    assert!(output.status.success(), "{}{}", String::from_utf8_lossy(&output.stdout), String::from_utf8_lossy(&output.stderr));
}

#[test]
fn native_fsck_accepts_clean_writes() {
    let Some((mut dev, path, tool)) = native_image("clean") else {
        return;
    };
    {
        let mut f = ExFat::mount(&mut dev).unwrap();
        f.mkdir("Saves").unwrap();
        for i in 0..40 {
            f.write(&format!("Saves/Été 🎮 {i}.sav"), &pattern(800, i)).unwrap();
        }
        f.append("Saves/Été 🎮 0.sav", &[0xEE; 1024]).unwrap();
        f.truncate("Saves/Été 🎮 1.sav", 13).unwrap();
        f.rename("Saves/Été 🎮 2.sav", "renamed file").unwrap();
        f.remove("Saves/Été 🎮 3.sav").unwrap();
        f.flush().unwrap();
    }
    save_image(&dev, &path.0);
    assert_fsck_clean(fsck(tool, &path.0, false));
}

#[test]
fn native_fsck_repairs_every_interrupted_write_without_losing_other_files() {
    use std::io::Read;
    let Some((mut base, path, tool)) = native_image("cuts") else {
        return;
    };
    {
        let mut f = ExFat::mount(&mut base).unwrap();
        f.write("keep", &pattern(777, 1)).unwrap();
        f.write("target", &pattern(900, 2)).unwrap();
        f.mkdir("folder").unwrap();
        for i in 0..5 {
            f.write(&format!("folder/child{i}"), &pattern(30, i)).unwrap();
        }
        f.flush().unwrap();
    }
    for op in 0..10 {
        let mut whole = base.snapshot();
        {
            let mut f = ExFat::mount(&mut whole).unwrap();
            operation(&mut f, op).unwrap();
            f.flush().unwrap();
        }
        for cut in 0..=whole.writes {
            let mut d = base.snapshot();
            d.writes_left = Some(cut);
            {
                let mut f = ExFat::mount(&mut d).unwrap();
                let _ = operation(&mut f, op).and_then(|_| f.flush());
            }
            save_image(&d, &path.0);
            // A repair may report its repairs with a nonzero exit status;
            // the following read-only pass must accept the result.
            let _ = fsck(tool, &path.0, true);
            assert_fsck_clean(fsck(tool, &path.0, false));
            let mut file = std::fs::File::open(&path.0).unwrap();
            let mut repaired = Sparse::new(d.sectors);
            let mut b = [0; 512];
            for lba in 0..repaired.sectors {
                file.read_exact(&mut b).unwrap();
                repaired.put(lba, &b);
            }
            let mut f = ExFat::mount(&mut repaired).unwrap();
            assert_eq!(read(&mut f, "keep"), pattern(777, 1), "op {op} cut {cut}");
            let folder = if f.stat("folder").is_ok() { "folder" } else { "renamed folder" };
            for i in 0..5 {
                assert_eq!(read(&mut f, &format!("{folder}/child{i}")), pattern(30, i), "op {op} cut {cut}");
            }
        }
    }
}

/// A device with a volatile, reorderable write cache. A command can fail
/// after any sector, and a flush can fail before or after persistence.
/// On power loss arbitrary subsets of the unflushed writes survive.
struct PowerDevice {
    live: Sparse,
    durable: Sparse,
    pending: Vec<(u64, [u8; 512])>,
    events: usize,
    left: Option<usize>,
    dead: bool,
}
impl PowerDevice {
    fn new(d: &Sparse, left: Option<usize>) -> Self {
        Self { live: d.snapshot(), durable: d.snapshot(), pending: vec![], events: 0, left, dead: false }
    }
    fn event(&mut self) -> fatfs::Result<()> {
        if self.dead {
            return Err(Error::Io);
        }
        if let Some(left) = &mut self.left {
            if *left == 0 {
                self.dead = true;
                return Err(Error::Io);
            }
            *left -= 1;
        }
        self.events += 1;
        Ok(())
    }
    fn crash(mut self, mode: usize) -> Sparse {
        // Reversing writes also checks that durability depends on flush
        // boundaries rather than on device command order within a phase.
        for (i, &(lba, sec)) in self.pending.iter().enumerate().rev() {
            if mode == 1 || (mode >= 2 && i % 2 == mode - 2) {
                self.durable.put(lba, &sec);
            }
        }
        self.durable
    }
}
impl BlockDevice for PowerDevice {
    fn sectors(&self) -> u64 {
        self.live.sectors
    }
    fn read(&mut self, lba: u64, buf: &mut [u8]) -> fatfs::Result<()> {
        if self.dead {
            return Err(Error::Io);
        }
        self.live.read(lba, buf)
    }
    fn write(&mut self, lba: u64, buf: &[u8]) -> fatfs::Result<()> {
        assert_eq!(buf.len() % 512, 0);
        for (i, sec) in buf.chunks_exact(512).enumerate() {
            self.event()?;
            let lba = lba + i as u64;
            let sec: [u8; 512] = sec.try_into().unwrap();
            self.live.put(lba, &sec);
            self.pending.push((lba, sec));
        }
        Ok(())
    }
    fn flush(&mut self) -> fatfs::Result<()> {
        self.event()?;
        for (lba, sec) in self.pending.drain(..) {
            self.durable.put(lba, &sec);
        }
        self.event()
    }
}

#[test]
fn power_cuts_with_volatile_reordered_sector_writes_and_failed_flushes() {
    let mut padding = [0; 32];
    padding[0] = 1;
    let img = build(
        Options::default(),
        vec![
            file("keep", pattern(777, 1), Layout::Contiguous),
            file("target", pattern(900, 2), Layout::Contiguous),
            Node::Raw(vec![padding; 6]),
            dir("folder", Layout::Contiguous, (0..5).map(|i| file(&format!("child{i}"), pattern(30, i), Layout::Contiguous)).collect()),
        ],
    );
    for op in 0..10 {
        let mut d = PowerDevice::new(&img.dev, None);
        {
            let mut f = ExFat::mount(&mut d).unwrap();
            operation(&mut f, op).unwrap();
            f.flush().unwrap();
        }
        for cut in 0..=d.events {
            for mode in 0..4 {
                let mut d = PowerDevice::new(&img.dev, Some(cut));
                {
                    let mut f = ExFat::mount(&mut d).unwrap();
                    let _ = operation(&mut f, op).and_then(|_| f.flush());
                }
                let mut reboot = d.crash(mode);
                let dirty = reboot.sector(0)[106] & 2 != 0;
                exfat_check::check(&reboot, dirty, dirty);
                let mut f = ExFat::mount(&mut reboot).unwrap();
                assert_eq!(read(&mut f, "keep"), pattern(777, 1), "op {op} cut {cut} mode {mode}");
                let folder = if f.stat("folder").is_ok() { "folder" } else { "renamed folder" };
                for i in 0..5 {
                    assert_eq!(read(&mut f, &format!("{folder}/child{i}")), pattern(30, i), "op {op} cut {cut} mode {mode}");
                }
            }
        }
    }
}

#[test]
fn allocation_and_conversion_cross_metadata_cache_evictions() {
    for layout in [Layout::Contiguous, Layout::Fragmented] {
        let original = pattern(7500 * 512, 6);
        let mut img = build(
            Options { clusters: 30000, ..Options::default() },
            vec![file("large", original.clone(), layout), file("keep", pattern(512, 1), Layout::Contiguous)],
        );
        let mut f = ExFat::mount(&mut img.dev).unwrap();
        let extra = pattern(1700, 7);
        f.append("large", &extra).unwrap();
        let mut want = original;
        want.extend(extra);
        assert_eq!(read(&mut f, "large"), want);
        // This replacement is fragmented through the old fixture's gaps
        // and changes more FAT sectors than the metadata cache can hold.
        f.write("large", &pattern(8000 * 512, 8)).unwrap();
        assert_eq!(read(&mut f, "large"), pattern(8000 * 512, 8));
        f.truncate("large", 123).unwrap();
        assert_eq!(read(&mut f, "keep"), pattern(512, 1));
        f.flush().unwrap();
        drop(f);
        exfat_check::check(&img.dev, false, false);
    }
}

#[test]
fn malformed_system_metadata_stays_read_only_and_clear_to_zero_is_honoured() {
    for corruption in 0..3 {
        let mut img = build(Options::default(), vec![]);
        let boot = img.dev.sector(0);
        let heap = u32::from_le_bytes(boot[88..92].try_into().unwrap()) as u64;
        match corruption {
            0 => {
                // The fixture allocates the bitmap first, then the table.
                let mut table = img.dev.sector(heap + 1);
                table[5] ^= 1;
                img.dev.put(heap + 1, &table);
            }
            1 => {
                let mut bitmap = img.dev.sector(heap);
                bitmap[0] &= !1; // its own allocation must be protected
                img.dev.put(heap, &bitmap);
            }
            _ => {
                let mut boot = boot;
                boot[106] |= 4; // MediaFailure: leave it to a repair tool
                img.dev.put(0, &boot);
            }
        }
        let writes = img.dev.writes;
        let mut f = ExFat::mount(&mut img.dev).unwrap();
        assert!(f.read_only(), "corruption {corruption}");
        assert_eq!(f.write("x", b"x"), Err(Error::ReadOnly));
        f.flush().unwrap();
        drop(f);
        assert_eq!(img.dev.writes, writes);
    }
    let mut img = build(Options::default(), vec![]);
    let mut boot = img.dev.sector(0);
    boot[106] |= 8;
    img.dev.put(0, &boot);
    {
        let mut f = ExFat::mount(&mut img.dev).unwrap();
        f.write("x", b"x").unwrap();
    }
    assert_eq!(img.dev.sector(0)[106] & 0x0A, 2);
}

#[test]
fn volume_routes_exfat_mutations_and_preserves_timestamps_on_rename() {
    let mut img = build(Options::default(), vec![]);
    {
        let mut f = fatfs::Volume::open(&mut img.dev).unwrap();
        assert!(!f.read_only());
        f.set_time(1_700_000_000);
        f.mkdir("saves").unwrap();
        f.write("saves/a", b"a").unwrap();
        f.append("saves/a", b"b").unwrap();
        f.set_time(1_800_000_000);
        f.rename("saves/a", "longer").unwrap();
        assert_eq!(f.read("longer", 10).unwrap(), b"ab");
        f.remove("saves").unwrap();
        f.flush().unwrap();
    }
    assert_eq!(img.dev.sector(0)[106] & 2, 0);
    let streams = exfat_check::check(&img.dev, false, false);
    let timestamp = (((43u32 << 9) | (11 << 5) | 14) << 16) | (22 << 11) | (13 << 5) | 10;
    assert_eq!(streams["longer"].created, timestamp);
    assert_eq!(streams["longer"].modified, timestamp);
}

#[test]
fn sizes_above_four_gib_use_64_bit_lengths_without_initialising_invalid_data() {
    let mut img = build(Options { spc_shift: 8, clusters: 524288, ..Options::default() }, vec![]);
    let mut f = ExFat::mount(&mut img.dev).unwrap();
    let free = f.free_bytes().unwrap();
    let len = (1u64 << 32) + 17;
    f.write("huge", &[]).unwrap();
    f.truncate("huge", len).unwrap();
    assert_eq!(f.stat("huge").unwrap().size, len);
    let mut data = [0xCC; 40];
    assert_eq!(f.read_at("huge", (1u64 << 32) - 7, &mut data).unwrap(), 24);
    assert_eq!(&data[..24], &[0; 24]);
    assert_eq!(f.free_bytes().unwrap(), free - len.div_ceil(128 << 10) * (128 << 10));
    f.rename("huge", "still huge").unwrap();
    f.truncate("still huge", 0).unwrap();
    f.remove("still huge").unwrap();
    assert_eq!(f.free_bytes().unwrap(), free);
    f.flush().unwrap();
}

#[test]
fn growing_nested_legacy_directories_keeps_relocated_ancestor_locations() {
    let mut unused = [0; 32];
    unused[0] = 1;
    let inner = dir("inner", Layout::Contiguous, vec![file("keep", b"kept".to_vec(), Layout::Contiguous)]);
    let outer = dir("outer", Layout::Contiguous, vec![Node::Raw(vec![unused; 15]), inner]);
    let mut img = build(Options::default(), vec![Node::Raw(vec![unused; 12]), outer]);
    let mut f = ExFat::mount(&mut img.dev).unwrap();
    // Both old directory entry sets straddle sectors. Growing inner
    // relocates its entry; growing outer while doing so relocates that
    // entry too. Later growth must use the new ancestor locations.
    for i in 0..100 {
        f.write(&format!("outer/inner/long name {i} {}", "é".repeat(50)), b"x").unwrap();
    }
    assert_eq!(read(&mut f, "outer/inner/keep"), b"kept");
    assert_eq!(f.read_dir("outer/inner").unwrap().len(), 101);
    f.flush().unwrap();
    drop(f);
    exfat_check::check(&img.dev, false, false);
}

#[test]
fn power_cut_during_contiguous_conversion_with_fat_cache_evictions() {
    let img = build(
        Options { clusters: 12000, ..Options::default() },
        vec![
            Node::File { name: "target".into(), data: vec![0; 5000 * 512], layout: Layout::Contiguous, valid: Some(0) },
            file("keep", pattern(777, 1), Layout::Contiguous),
        ],
    );
    let mut whole = img.dev.snapshot();
    {
        let mut f = ExFat::mount(&mut whole).unwrap();
        f.truncate("target", 5002 * 512).unwrap();
        f.flush().unwrap();
    }
    for cut in 0..=whole.writes {
        let mut d = img.dev.snapshot();
        d.writes_left = Some(cut);
        {
            let mut f = ExFat::mount(&mut d).unwrap();
            let _ = f.truncate("target", 5002 * 512).and_then(|_| f.flush());
        }
        d.writes_left = None;
        let dirty = d.sector(0)[106] & 2 != 0;
        exfat_check::check(&d, dirty, dirty);
        let mut f = ExFat::mount(&mut d).unwrap();
        assert_eq!(read(&mut f, "keep"), pattern(777, 1), "cut {cut}");
    }
}
