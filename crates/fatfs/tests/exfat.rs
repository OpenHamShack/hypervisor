//! exFAT reading, on images built in the test (exfat_image) from the
//! specification.

mod common;
mod exfat_image;

use common::{Rng, Sparse, pattern};
use exfat_image::*;
use fatfs::{Error, Volume};

fn names(v: &mut Volume<&mut Sparse>, path: &str) -> Vec<String> {
    let mut n: Vec<String> = v.read_dir(path).unwrap().into_iter().map(|e| e.name).collect();
    n.sort();
    n
}

fn music() -> Vec<Node> {
    vec![
        file("Funky Chunk.mp3", pattern(70_001, 1), Layout::Contiguous),
        file("fragmented.bin", pattern(9_999, 2), Layout::Fragmented),
        file("chained.bin", pattern(4_096 * 3 + 5, 3), Layout::Chained),
        file("empty.txt", Vec::new(), Layout::Contiguous),
        dir("Empty Folder", Layout::Contiguous, Vec::new()),
        dir(
            "Albums",
            Layout::Fragmented,
            vec![dir("Café Músic", Layout::Contiguous, vec![file("Élan.flac", pattern(1500, 4), Layout::Fragmented)])],
        ),
    ]
}

#[test]
fn checksums_agree_with_the_specification() {
    for name in ["a", "Funky Chunk.mp3", &"x".repeat(255), "Ünïcødé"] {
        let set = file_set(name, false, 5, 1234, 1000, true);
        let set: Vec<[u8; 32]> = set;
        assert_eq!(fatfs::exfat::set_checksum(&set), spec_set_checksum(&set));
        assert_eq!(u16::from_le_bytes([set[0][2], set[0][3]]), spec_set_checksum(&set));
    }
}

#[test]
fn superfloppy_lists_and_reads() {
    let mut img = build(Options::default(), music());
    let mut v = Volume::open(&mut img.dev).unwrap();
    assert_eq!(v.kind(), "exFAT");
    assert!(!v.read_only());
    assert_eq!(v.label().as_deref(), Some("Stick"));
    assert_eq!(
        names(&mut v, "/"),
        ["Albums", "Empty Folder", "Funky Chunk.mp3", "chained.bin", "empty.txt", "fragmented.bin"]
    );
    let e = v.stat("/Funky Chunk.mp3").unwrap();
    assert_eq!((e.dir, e.size), (false, 70_001));
    assert!(v.stat("/Albums").unwrap().dir);
    assert_eq!(v.read("/Funky Chunk.mp3", 1 << 20).unwrap(), pattern(70_001, 1));
    assert_eq!(v.read("/fragmented.bin", 1 << 20).unwrap(), pattern(9_999, 2));
    assert_eq!(v.read("/chained.bin", 1 << 20).unwrap(), pattern(4_096 * 3 + 5, 3));
    assert_eq!(v.read("/empty.txt", 10).unwrap(), b"");
    assert!(v.read_dir("/Empty Folder").unwrap().is_empty());
    // An empty directory owns no clusters: looking inside it is "not
    // found", not a corrupt volume.
    assert_eq!(v.stat("/Empty Folder/x").unwrap_err(), Error::NotFound);
    assert_eq!(v.read_dir("/Empty Folder/x").unwrap_err(), Error::NotFound);
    assert_eq!(names(&mut v, "/Albums/Café Músic"), ["Élan.flac"]);
    assert_eq!(v.read("/Albums/Café Músic/Élan.flac", 1 << 20).unwrap(), pattern(1500, 4));
    assert_eq!(v.read_dir("/empty.txt").unwrap_err(), Error::NotDir);
    assert_eq!(v.read("/Albums/nope", 10).unwrap_err(), Error::NotFound);
    assert_eq!(v.read("/Albums", 10).unwrap_err(), Error::IsDir);
}

#[test]
fn inside_an_mbr_partition() {
    let mut img = build(Options { first: 2048, mbr: true, spc_shift: 3, clusters: 1001, ..Options::default() }, music());
    let mut v = Volume::open(&mut img.dev).unwrap();
    assert_eq!(v.kind(), "exFAT");
    assert_eq!(v.read("/albums/CAFÉ MÚSIC/élan.FLAC", 1 << 20).unwrap(), pattern(1500, 4));
    assert_eq!(v.read("/Funky Chunk.mp3", 1 << 20).unwrap(), pattern(70_001, 1));
}

#[test]
fn read_at_across_cluster_edges() {
    for spc_shift in [0u8, 1, 3] {
        let mut img = build(Options { spc_shift, clusters: 2000, ..Options::default() }, music());
        let cb = img.cluster_bytes as usize;
        let mut v = Volume::open(&mut img.dev).unwrap();
        for (path, len, seed) in [("/Funky Chunk.mp3", 70_001usize, 1u32), ("/fragmented.bin", 9_999, 2), ("/chained.bin", 4_096 * 3 + 5, 3)] {
            let whole = pattern(len, seed);
            let mut r = Rng(spc_shift as u64 + 11);
            let mut cases = vec![(0, 1), (cb - 1, 2), (cb, cb), (cb - 3, cb + 7), (len - 1, 10), (len, 5), (len + 100, 5)];
            for _ in 0..60 {
                cases.push((r.below(len as u64) as usize, 1 + r.below(3 * cb as u64) as usize));
            }
            for (pos, n) in cases {
                let mut b = vec![0xAAu8; n];
                let got = v.read_at(path, pos as u64, &mut b).unwrap();
                let want = &whole[pos.min(len)..(pos + n).min(len)];
                assert_eq!(got, want.len(), "{path} {pos}+{n}");
                assert_eq!(&b[..got], want, "{path} {pos}+{n} at {cb}-byte clusters");
            }
        }
    }
}

#[test]
fn past_the_valid_data_length_reads_zeros() {
    let data = pattern(5000, 8);
    let root = vec![Node::File { name: "prealloc.bin".into(), data: data.clone(), layout: Layout::Fragmented, valid: Some(1234) }];
    let mut img = build(Options::default(), root);
    let mut v = Volume::open(&mut img.dev).unwrap();
    let got = v.read("/prealloc.bin", 1 << 20).unwrap();
    assert_eq!(got.len(), 5000);
    assert_eq!(&got[..1234], &data[..1234]);
    assert!(got[1234..].iter().all(|&b| b == 0));
    let mut b = [0xFFu8; 100];
    assert_eq!(v.read_at("/prealloc.bin", 1200, &mut b).unwrap(), 100);
    assert_eq!(&b[..34], &data[1200..1234]);
    assert!(b[34..].iter().all(|&x| x == 0));
}

#[test]
fn many_entries_across_sector_and_cluster_edges() {
    // 512-byte clusters hold 16 entries; sets of 3 and 4 entries straddle
    // the edges of a fragmented directory again and again.
    let mut kids = Vec::new();
    for i in 0..300 {
        let name = if i % 2 == 0 { format!("t{i}.mp3") } else { format!("A somewhat longer name {i}.ogg") };
        kids.push(file(&name, pattern(i * 7 + 1, i as u32), if i % 3 == 0 { Layout::Fragmented } else { Layout::Contiguous }));
    }
    let mut img = build(Options { clusters: 8000, ..Options::default() }, vec![dir("Lots", Layout::Fragmented, kids)]);
    let mut v = Volume::open(&mut img.dev).unwrap();
    let listed = v.read_dir("/Lots").unwrap();
    assert_eq!(listed.len(), 300);
    for i in 0..300usize {
        let name = if i % 2 == 0 { format!("t{i}.mp3") } else { format!("A somewhat longer name {i}.ogg") };
        let e = listed.iter().find(|e| e.name == name).unwrap();
        assert_eq!(e.size, i as u64 * 7 + 1);
        assert_eq!(v.read(&format!("/LOTS/{}", name.to_uppercase()), 1 << 20).unwrap(), pattern(i * 7 + 1, i as u32));
    }
}

#[test]
fn deep_nesting_and_long_names() {
    let long: String = "é".repeat(100) + &"n".repeat(151) + ".mp3";
    assert_eq!(long.encode_utf16().count(), 255);
    let mut node = file(&long, pattern(3000, 9), Layout::Fragmented);
    for depth in (0..30).rev() {
        node = dir(&format!("Level {depth} — ünïcode"), if depth % 2 == 0 { Layout::Fragmented } else { Layout::Contiguous }, vec![node]);
    }
    let mut img = build(Options::default(), vec![node]);
    let mut v = Volume::open(&mut img.dev).unwrap();
    let mut path = String::new();
    for depth in 0..30 {
        path.push_str(&format!("/LEVEL {depth} — ÜNÏCODE"));
    }
    let listed = v.read_dir(&path).unwrap();
    assert_eq!(listed.len(), 1);
    assert_eq!(listed[0].name, long);
    assert_eq!(v.read(&format!("{path}/{}", long.to_uppercase()), 1 << 20).unwrap(), pattern(3000, 9));
}

#[test]
fn case_folds_through_the_table_or_ascii_without_one() {
    let root = || vec![file("Été.txt", b"summer".to_vec(), Layout::Contiguous), file("Readme.TXT", b"r".to_vec(), Layout::Contiguous)];
    let mut img = build(Options::default(), root());
    let mut v = Volume::open(&mut img.dev).unwrap();
    assert_eq!(v.read("/éTÉ.TXT", 10).unwrap(), b"summer");
    assert_eq!(v.read("/readme.txt", 10).unwrap(), b"r");
    let mut img = build(Options { upcase: false, ..Options::default() }, root());
    let mut v = Volume::open(&mut img.dev).unwrap();
    assert_eq!(v.read("/README.txt", 10).unwrap(), b"r");
    // Without the table only ASCII folds.
    assert_eq!(v.read("/Été.TXT", 10).unwrap(), b"summer");
    assert_eq!(v.read("/éTÉ.TXT", 10).unwrap_err(), Error::NotFound);
}

#[test]
fn damaged_and_deleted_sets_are_skipped() {
    let mut bad = file_set("bad checksum.txt", false, 0, 0, 0, false);
    bad[0][2] ^= 1;
    let mut deleted = file_set("deleted.txt", false, 0, 0, 0, false);
    for e in deleted.iter_mut() {
        e[0] &= 0x7F;
    }
    // A set cut short: its File entry says three secondaries, two follow,
    // then a primary entry starts the next set.
    let mut short = file_set("cut short name.txt", false, 0, 0, 0, false);
    short[0][1] = 3;
    let short = short[..2].to_vec();
    // A stray secondary with no File entry before it, and a vendor GUID
    // entry (0xA0), both meaningless here.
    let mut stray = [0u8; 32];
    stray[0] = 0xC1;
    let mut vendor = [0u8; 32];
    vendor[0] = 0xA0;
    let root = vec![
        file("before.txt", b"b".to_vec(), Layout::Contiguous),
        Node::Raw(bad),
        Node::Raw(deleted),
        Node::Raw(short),
        Node::Raw(vec![stray, vendor]),
        file("after.txt", b"a".to_vec(), Layout::Fragmented),
    ];
    let mut img = build(Options::default(), root);
    let mut v = Volume::open(&mut img.dev).unwrap();
    assert_eq!(names(&mut v, "/"), ["after.txt", "before.txt"]);
    assert_eq!(v.read("/after.txt", 10).unwrap(), b"a");
    assert_eq!(v.stat("/deleted.txt").unwrap_err(), Error::NotFound);
}

#[test]
fn writes_are_refused_without_a_valid_upcase_table() {
    let mut img = build(Options { upcase: false, ..Options::default() }, music());
    let mut v = Volume::open(&mut img.dev).unwrap();
    assert_eq!(v.write("/new.txt", b"x").unwrap_err(), Error::ReadOnly);
    assert_eq!(v.append("/empty.txt", b"x").unwrap_err(), Error::ReadOnly);
    assert_eq!(v.remove("/empty.txt").unwrap_err(), Error::ReadOnly);
    assert_eq!(v.mkdir("/d").unwrap_err(), Error::ReadOnly);
    assert_eq!(v.rename("/empty.txt", "/e.txt").unwrap_err(), Error::ReadOnly);
    assert!(v.flush().is_ok());
}

#[test]
fn free_space_from_the_bitmap() {
    for (clusters, junk) in [(4093u32, true), (4093, false), (4096, true), (1001, true)] {
        let mut img = build(Options { clusters, junk_tail_bits: junk, ..Options::default() }, music());
        let used = img.used as u64;
        let cb = img.cluster_bytes;
        let mut v = Volume::open(&mut img.dev).unwrap();
        assert_eq!(v.size(), clusters as u64 * cb);
        assert_eq!(v.free().unwrap(), (clusters as u64 - used) * cb, "{clusters} clusters");
    }
}

#[test]
fn a_large_volume_costs_only_what_is_on_it() {
    // 64 GB in 128 KB clusters: 512 Ki clusters, a 64 KB bitmap.
    let clusters = 524_288;
    let mut img = build(Options { spc_shift: 8, clusters, ..Options::default() }, music());
    assert!(img.dev.sectors > 64 * (1 << 21) - 1);
    let mut v = Volume::open(&mut img.dev).unwrap();
    assert_eq!(v.size(), 64 << 30);
    assert_eq!(v.read("/Albums/Café Músic/Élan.flac", 1 << 20).unwrap(), pattern(1500, 4));
    let free = v.free().unwrap();
    drop(v);
    assert_eq!(free, (clusters as u64 - img.used as u64) << 17);
    // Reads stay small: mount and one lookup touch a few dozen sectors,
    // not the FAT or the heap.
    let mut img = build(Options { spc_shift: 8, clusters, ..Options::default() }, music());
    let mut v = Volume::open(&mut img.dev).unwrap();
    v.stat("/Funky Chunk.mp3").unwrap();
    drop(v);
    assert!(img.dev.reads < 100, "{} reads", img.dev.reads);
}

/// Walk everything, bounded, and read a little of every file: what a
/// corrupt image is put through.
fn walk(v: &mut Volume<&mut Sparse>, path: &str, depth: u32, budget: &mut u32) {
    let Ok(entries) = v.read_dir(path) else { return };
    for e in entries {
        if *budget == 0 {
            return;
        }
        *budget -= 1;
        let p = format!("{}/{}", path.trim_end_matches('/'), e.name);
        let _ = v.stat(&p);
        if e.dir {
            if depth < 6 {
                walk(v, &p, depth + 1, budget);
            }
        } else {
            let mut b = vec![0u8; 3000];
            let _ = v.read_at(&p, 0, &mut b);
            let _ = v.read_at(&p, e.size.saturating_sub(1), &mut b);
            let _ = v.read_at(&p, e.size / 2, &mut b);
        }
    }
}

#[test]
fn corrupt_images_never_panic() {
    let img = build(Options { clusters: 3000, ..Options::default() }, music());
    let mut r = Rng(0x5EED);
    let mut mounted = 0;
    for _ in 0..400 {
        let mut d = img.dev.snapshot();
        for _ in 0..1 + r.below(6) {
            let lba = img.meta[r.below(img.meta.len() as u64) as usize];
            let mut s = d.sector(lba);
            for _ in 0..1 + r.below(8) {
                let at = r.below(512) as usize;
                s[at] = if r.below(3) == 0 { 0xFF } else { r.next() as u8 };
            }
            d.put(lba, &s);
        }
        if let Ok(mut v) = Volume::open(&mut d) {
            mounted += 1;
            let mut budget = 400;
            walk(&mut v, "/", 0, &mut budget);
            let _ = v.free();
            let _ = v.label();
        }
    }
    // Most corruptions miss the boot sector: the walk must have run.
    assert!(mounted > 100, "{mounted}");
}

#[test]
fn a_garbage_boot_sector_is_refused() {
    let mut img = build(Options::default(), music());
    let mut s = img.dev.sector(0);
    s[20] = 1; // inside MustBeZero
    img.dev.put(0, &s);
    let mut d = img.dev.snapshot();
    assert!(Volume::open(&mut d).is_err());
    assert_eq!(fatfs::exfat::ExFat::mount(&mut img.dev).err(), Some(Error::Corrupt));
}

/// If mkfs.exfat is on this machine, its image mounts and reads as empty.
#[test]
fn an_image_from_mkfs_exfat() {
    let Ok(tmp) = std::env::var("TMPDIR") else { return };
    let path = format!("{tmp}/fatfs-mkfs-exfat.img");
    let f = std::fs::File::create(&path).unwrap();
    f.set_len(64 << 20).unwrap();
    drop(f);
    let ok = std::process::Command::new("mkfs.exfat").args(["-L", "MKFS", &path]).output().is_ok_and(|o| o.status.success());
    if !ok {
        let _ = std::fs::remove_file(&path);
        return; // not installed: nothing to compare against
    }
    let bytes = std::fs::read(&path).unwrap();
    let _ = std::fs::remove_file(&path);
    let mut d = Sparse::new(bytes.len() as u64 / 512);
    for (i, s) in bytes.chunks(512).enumerate() {
        d.put(i as u64, s.try_into().unwrap());
    }
    let mut v = Volume::open(&mut d).unwrap();
    assert_eq!(v.kind(), "exFAT");
    assert_eq!(v.label().as_deref(), Some("MKFS"));
    assert!(v.read_dir("/").unwrap().is_empty());
    assert!(v.free().unwrap() > 60 << 20);
}

#[test]
fn chains_that_loop_end_in_an_error() {
    // Every FAT entry in use made to point at its own cluster: the root,
    // directories and chained files all become loops.
    let img = build(Options::default(), music());
    let mut d = img.dev.snapshot();
    for lba in 24..24 + 64u64 {
        let mut s = d.sector(lba);
        for k in 0..128 {
            let c = (lba - 24) as u32 * 128 + k as u32;
            let v = u32::from_le_bytes(s[k * 4..k * 4 + 4].try_into().unwrap());
            if c >= 2 && v != 0 {
                s[k * 4..k * 4 + 4].copy_from_slice(&c.to_le_bytes());
            }
        }
        d.put(lba, &s);
    }
    let started = std::time::Instant::now();
    match Volume::open(&mut d) {
        Err(e) => assert_eq!(e, Error::Corrupt),
        Ok(mut v) => {
            let mut budget = 100;
            walk(&mut v, "/", 0, &mut budget);
        }
    }
    assert!(started.elapsed().as_secs() < 20);
    // A loop only in a file's chain: the file fails, its neighbours read.
    let mut img = build(Options::default(), vec![file("a", pattern(10, 1), Layout::Contiguous), file("loop.bin", pattern(5000, 2), Layout::Fragmented)]);
    let mut v = Volume::open(&mut img.dev).unwrap();
    assert_eq!(v.read("/loop.bin", 1 << 20).unwrap(), pattern(5000, 2));
    drop(v);
    // Its first cluster's entry pointed back at itself.
    let first = (2..200u32).find(|&c| {
        let s = img.dev.sector(24 + c as u64 / 128);
        let at = (c % 128) as usize * 4;
        let v = u32::from_le_bytes(s[at..at + 4].try_into().unwrap());
        v == c + 2
    });
    let c = first.unwrap();
    let mut s = img.dev.sector(24 + c as u64 / 128);
    let at = (c % 128) as usize * 4;
    s[at..at + 4].copy_from_slice(&c.to_le_bytes());
    img.dev.put(24 + c as u64 / 128, &s);
    let mut v = Volume::open(&mut img.dev).unwrap();
    assert!(v.read("/loop.bin", 1 << 20).is_err() || v.read("/loop.bin", 1 << 20).unwrap() != pattern(5000, 2));
    assert_eq!(v.read("/a", 100).unwrap(), pattern(10, 1));
}

#[test]
fn recording_larger_than_four_gib_reads_across_boundary_and_remounts_read_only() {
    // A synthetic 5 GiB contiguous recording on a sparse 64 GiB stick.
    // Only the sectors around 4 GiB exist; no recording/library bytes.
    let first=1000u32;let size=5u64<<30;
    let raw=file_set("large.sigmf-data",false,first,size,size,true);
    let mut img=build(Options {spc_shift:8,clusters:524_288,..Options::default()},vec![Node::Raw(raw)]);
    let boot=img.dev.sector(0);let heap=u32::from_le_bytes(boot[88..92].try_into().unwrap()) as u64;
    let data_lba=heap+(first as u64-2)*256;
    let boundary=1u64<<32;
    for n in 0..4 {img.dev.put(data_lba+boundary/512-1+n,&[0x50+n as u8;512]);}
    img.dev.writes_left=Some(0);let writes=img.dev.writes;
    let mut file={let mut v=Volume::open(&mut img.dev).unwrap();assert_eq!(v.stat("large.sigmf-data").unwrap().size,size);v.reader("large.sigmf-data").unwrap()};
    let mut b=[0;1536];
    {let mut v=Volume::open(&mut img.dev).unwrap();assert_eq!(v.read_file(&mut file,boundary-512,&mut b).unwrap(),1536);}
    assert_eq!(&b[..512],&[0x50;512]);assert_eq!(&b[512..1024],&[0x51;512]);assert_eq!(&b[1024..],&[0x52;512]);
    {let mut v=Volume::open(&mut img.dev).unwrap();assert_eq!(v.read_file(&mut file,boundary+1024,&mut b[..512]).unwrap(),512);assert_eq!(&b[..512],&[0x53;512]);assert_eq!(v.read_file(&mut file,size,&mut b).unwrap(),0);}
    assert_eq!(img.dev.writes,writes,"stream reads never flush metadata");
}
