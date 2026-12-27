use fwmod::{Artifact, Code, Result, err, obj};
use icom_hv_desktop::{
    firmware_files as files,
    image::crc32,
    wizard::{Backend, Phase, Summary, Wizard},
};
use std::{
    fs,
    path::{Path, PathBuf},
    sync::{Arc, Mutex},
};
struct Temp(PathBuf);
impl Temp {
    fn new(name: &str) -> Self {
        let p = std::env::temp_dir().join(format!("fwmod-{name}-{}", std::process::id()));
        fs::create_dir(&p).unwrap();
        Self(p)
    }
}
impl Drop for Temp {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.0);
    }
}
fn artifact() -> Artifact {
    Artifact {
        bytes: b"synthetic firmware".to_vec(),
        manifest: obj! {"fwmod":1},
        diff: "synthetic diff\n".into(),
    }
}
struct Fake(Arc<Mutex<usize>>);
impl Backend for Fake {
    fn inspect(&mut self, p: &Path) -> Result<Summary> {
        if p == Path::new("bad") {
            return Err(err(Code::E_MD5_MISMATCH, "fake damaged stock"));
        }
        Ok(Summary {
            model: "Test Radio".into(),
            version: "1.0".into(),
            options: vec![],
            logo: Ok(()),
            labels: Ok(()),
            capabilities: obj! {},
            build_mode: fwmod::codec::BuildMode::Recipes,
            media_available: true,
        })
    }
    fn review(&mut self, c: &icom_hv_desktop::wizard::Choices, gate: bool) -> Result<Artifact> {
        *self.0.lock().unwrap() += 1;
        if c.gc_tx && !gate {
            return Err(err(Code::E_RESTRICTED, "gate missing"));
        }
        if c.labels.iter().any(|(from, _)| from == "bad") {
            return Err(err(Code::E_PARAMETER, "fake invalid label"));
        }
        Ok(artifact())
    }
    fn save_stock(&mut self, p: &Path) -> Result<()> {
        files::save_stock(p, b"verified synthetic stock")
    }
    fn sd_folder(&self) -> Result<String> {
        Ok("TEST-RADIO".into())
    }
    fn pi_name(&self) -> Result<String> {
        Ok("test-radio".into())
    }
    fn pi_image(&self, _: &Path, _: &Artifact) -> Result<Vec<u8>> {
        Ok(b"synthetic Pi image".to_vec())
    }
}
fn code<T>(r: Result<T>, expected: Code) {
    match r {
        Ok(_) => panic!("expected {expected:?}"),
        Err(e) => assert_eq!(e.code, expected, "{e}"),
    }
}
#[test]
fn wizard_requires_open_confirmation_current_review_and_completed_build() {
    let t = Temp::new("wizard");
    let calls = Arc::new(Mutex::new(0));
    let mut w = Wizard::new(Box::new(Fake(calls.clone())));
    code(w.review(), Code::E_PARAMETER);
    code(w.save(&t.0.join("out.dat")), Code::E_PARAMETER);
    code(w.save_stock(&t.0.join("stock.dat")), Code::E_PARAMETER);
    code(w.save_sd(&t.0), Code::E_PARAMETER);
    code(w.try_command(), Code::E_PARAMETER);
    w.open(Path::new("stock.dat")).unwrap();
    assert_eq!(w.phase, Phase::Choices);
    assert!(!w.choices().gc_tx);
    assert!(w.choices().region.is_none());
    assert!(w.choices().logo.is_none());
    let mut c = w.choices().clone();
    c.gc_tx = true;
    w.edit(c);
    code(w.review(), Code::E_RESTRICTED);
    assert_eq!(*calls.lock().unwrap(), 0);
    w.confirm(true);
    w.review().unwrap();
    assert_eq!(w.phase, Phase::Review);
    let c = w.choices().clone();
    w.edit(c);
    assert_eq!(w.phase, Phase::Choices);
    assert!(!w.confirmed());
    assert!(w.artifact.is_none());
    code(w.save(&t.0.join("out.dat")), Code::E_PARAMETER);
    w.confirm(true);
    w.review().unwrap();
    w.save(&t.0.join("out.dat")).unwrap();
    assert_eq!(w.phase, Phase::Complete);
    assert_eq!(fs::read(t.0.join("out.dat")).unwrap(), artifact().bytes);
    assert!(t.0.join("out.json").exists());
    assert!(t.0.join("out.diff").exists());
    let sd = w.save_sd(&t.0).unwrap();
    assert_eq!(sd, t.0.join("TEST-RADIO/out.dat"));
    assert_eq!(fs::read(sd).unwrap(), artifact().bytes);
    let pi = w.save_usb(&t.0, Path::new("fake template.img")).unwrap();
    assert_eq!(pi, t.0.join("ICOMHV/test-radio.img"));
    let bytes = fs::read(&pi).unwrap();
    assert_eq!(
        fs::read_to_string(pi.with_extension("img.crc")).unwrap(),
        format!("IHV1 {} {:08x} 0\n", bytes.len(), crc32(&bytes))
    );
    assert!(
        w.try_command()
            .unwrap()
            .contains("tools/fw_try test-radio '")
    );
    w.save_stock(&t.0.join("revert.dat")).unwrap();
    assert_eq!(
        fs::read(t.0.join("revert.dat")).unwrap(),
        b"verified synthetic stock"
    );
    code(w.open(Path::new("bad")), Code::E_MD5_MISMATCH);
    assert_eq!(w.phase, Phase::Open);
    assert!(w.summary.is_none());
    assert!(w.artifact.is_none());
    assert!(w.saved.is_none());
    assert!(!w.confirmed());
}
#[test]
fn failed_review_or_save_never_advances_or_overwrites_files() {
    let t = Temp::new("failure");
    let mut w = Wizard::new(Box::new(Fake(Arc::new(Mutex::new(0)))));
    w.open(Path::new("stock.dat")).unwrap();
    let mut c = w.choices().clone();
    c.labels = vec![("bad".into(), "x".into())];
    w.edit(c);
    code(w.review(), Code::E_PARAMETER);
    assert_eq!(w.phase, Phase::Choices);
    assert!(w.artifact.is_none());
    let mut c = w.choices().clone();
    c.labels.clear();
    w.edit(c);
    w.review().unwrap();
    let dest = t.0.join("new.dat");
    fs::write(dest.with_extension("json"), b"existing").unwrap();
    code(w.save(&dest), Code::E_OUTPUT_PATH);
    assert!(!dest.exists());
    assert_eq!(w.phase, Phase::Review);
    assert_eq!(fs::read(dest.with_extension("json")).unwrap(), b"existing");
    code(
        files::save(&t.0.join("new.bin"), &artifact()),
        Code::E_OUTPUT_PATH,
    );
}
#[test]
fn output_guards_canonicalise_symlinks_and_never_write_into_a_repository() {
    let t = Temp::new("paths");
    let repo = t.0.join("repo");
    fs::create_dir(&repo).unwrap();
    fs::create_dir(repo.join(".git")).unwrap();
    fs::write(repo.join(".git/HEAD"), b"ref: refs/heads/test\n").unwrap();
    fs::create_dir(repo.join("private")).unwrap();
    fs::create_dir(t.0.join(".git")).unwrap();
    files::save(&t.0.join("outside.dat"), &artifact()).unwrap();
    code(
        files::save(&repo.join("out.dat"), &artifact()),
        Code::E_OUTPUT_PATH,
    );
    assert!(!repo.join("out.dat").exists());
    files::save(&repo.join("private/out.dat"), &artifact()).unwrap();
    #[cfg(unix)]
    {
        std::os::unix::fs::symlink(&repo, t.0.join("link")).unwrap();
        code(
            files::save(&t.0.join("link/out.dat"), &artifact()),
            Code::E_OUTPUT_PATH,
        );
        std::os::unix::fs::symlink(repo.join("private/out.dat"), t.0.join("existing.dat")).unwrap();
        code(
            files::save(&t.0.join("existing.dat"), &artifact()),
            Code::E_OUTPUT_PATH,
        );
    }
    fs::write(t.0.join("big"), vec![0; 10]).unwrap();
    code(files::read_limited(&t.0.join("big"), 9), Code::E_BOUNDS);
    code(
        files::read_limited(&t.0.join("absent"), 9),
        Code::E_PARAMETER,
    );
}
fn record(tag: &[u8; 4], data: &[u8]) -> Vec<u8> {
    let mut b = b"IHVX".to_vec();
    b.extend_from_slice(&(data.len() as u32).to_le_bytes());
    b.extend_from_slice(&crc32(data).to_le_bytes());
    b.extend_from_slice(tag);
    b.extend_from_slice(data);
    b.resize(b.len().next_multiple_of(16), 0);
    b
}
fn template(zlib: bool) -> (Vec<u8>, Vec<u8>) {
    let mut flash = vec![0x7f; 64];
    flash[16..].fill(0x21);
    let data = if zlib {
        miniz_oxide::deflate::compress_to_vec_zlib(&flash, 6)
    } else {
        flash.clone()
    };
    let mut img = vec![0xaa; 1 << 20];
    img.extend_from_slice(if zlib { b"IHVZ" } else { b"IHVF" });
    img.extend_from_slice(&(data.len() as u32).to_le_bytes());
    img.extend_from_slice(&crc32(&data).to_le_bytes());
    img.extend_from_slice(&0x8000u32.to_le_bytes());
    img.extend(data);
    img.resize(img.len().next_multiple_of(16), 0);
    img.extend(record(b"EEPR", b"settings"));
    img.extend(record(b"FDUP", &[0; 12]));
    img.extend(record(b"RUNS", &40u64.to_le_bytes()));
    img.extend(record(b"SESS", b"old"));
    img.extend(record(b"STOP", &[]));
    (img, flash)
}
#[test]
fn pi_export_replaces_firmware_preserves_settings_removes_stale_copies_and_checks_template() {
    for zlib in [false, true] {
        let (img, mut flash) = template(zlib);
        flash[16..].fill(0x42);
        let out = files::pi_image(&img, &flash, 16, 0x8000, "new").unwrap();
        assert_eq!(&out[..1 << 20], &img[..1 << 20]);
        assert_eq!(&out[1 << 20..(1 << 20) + 4], b"IHVF");
        assert_eq!(&out[(1 << 20) + 16..(1 << 20) + 16 + 64], &flash);
        assert_eq!(
            u32::from_le_bytes(out[(1 << 20) + 8..(1 << 20) + 12].try_into().unwrap()),
            crc32(&flash)
        );
        let mut p = ((1 << 20) + 16 + flash.len()).next_multiple_of(16);
        let mut records = Vec::new();
        while p < out.len() {
            let n = u32::from_le_bytes(out[p + 4..p + 8].try_into().unwrap()) as usize;
            records.push((
                out[p + 12..p + 16].to_vec(),
                out[p + 16..p + 16 + n].to_vec(),
            ));
            p = (p + 16 + n).next_multiple_of(16)
        }
        assert_eq!(
            records,
            vec![
                (b"EEPR".to_vec(), b"settings".to_vec()),
                (b"RUNS".to_vec(), 0u64.to_le_bytes().to_vec()),
                (b"SESS".to_vec(), b"new".to_vec()),
                (b"STOP".to_vec(), vec![])
            ]
        );
        let mut wrong = flash.clone();
        wrong[0] ^= 1;
        code(
            files::pi_image(&img, &wrong, 16, 0x8000, "new"),
            Code::E_WRONG_RADIO,
        );
        code(
            files::pi_image(&img, &flash, 16, 0x9000, "new"),
            Code::E_EXPECT_MISMATCH,
        );
    }
    let (img, flash) = template(false);
    code(
        files::pi_image(&img[..100], &flash, 16, 0x8000, "new"),
        Code::E_BOUNDS,
    );
    let mut damaged = img.clone();
    damaged[(1 << 20) + 16] ^= 1;
    code(
        files::pi_image(&damaged, &flash, 16, 0x8000, "new"),
        Code::E_EXPECT_MISMATCH,
    );
    code(
        files::pi_image(&img[..img.len() - 16], &flash, 16, 0x8000, "new"),
        Code::E_RECIPE,
    );
}

#[path = "../fwmod/tests/conformance/fixture.rs"]
mod fixture;
#[test]
fn actual_engine_uses_loaded_identity_and_explains_a_missing_stock_table() {
    let t = Temp::new("neutral-identity");
    let path = t.0.join("arbitrary-filename.dat");
    fs::write(&path, fixture::stock()).unwrap();
    let catalogue = fwmod::Catalogue {
        profiles: vec![fixture::profile(true)],
        recipes: vec![],
    };
    let capabilities = catalogue.capabilities(&fixture::stock()).unwrap();
    assert_eq!(
        capabilities["logo"]["code"].as_str(),
        Some("E_ASSET_NOT_IN_CONTAINER")
    );
    let mut engine = icom_hv_desktop::wizard::Engine::new(catalogue);
    let summary = engine.inspect(&path).unwrap();
    assert_eq!((&*summary.model, &*summary.version), ("TEST", "1.0"));
    assert_eq!(
        summary.capabilities["logo"]["code"].as_str(),
        Some("E_ASSET_NOT_IN_CONTAINER")
    );
    assert!(summary.logo.unwrap_err().contains("IC6211"));
    let mut changed = fixture::stock();
    changed[0] ^= 1;
    fs::write(&path, changed).unwrap();
    let refusal = match engine.inspect(&path) {
        Ok(_) => panic!("unknown firmware accepted"),
        Err(e) => e,
    };
    assert_eq!(refusal.code, Code::E_UNKNOWN_FIRMWARE);
    assert!(
        refusal
            .to_string()
            .contains("no recipe table for this radio yet")
    );
    assert!(refusal.to_string().contains("[E_UNKNOWN_FIRMWARE]"));
    code(engine.review(&Default::default(), false), Code::E_PARAMETER);
}

#[test]
fn actual_engine_offers_only_the_loaded_releases_proved_features() {
    let Some(stock) = std::env::var_os("FWMOD_STOCK").map(PathBuf::from) else {
        eprintln!("SKIP private wizard capabilities: set FWMOD_STOCK");
        return;
    };
    let mut engine = icom_hv_desktop::wizard::Engine::bundled().unwrap();
    let summary = engine.inspect(&stock).unwrap();
    assert_eq!(summary.version, "1.42");
    assert!(summary.logo.is_ok() && summary.labels.is_ok());
    let loader = summary.options.iter().find(|r| r.id == "loader").unwrap();
    assert!(loader.available);
    assert!(!loader.warnings.is_empty());
    assert!(
        summary
            .options
            .iter()
            .filter(|r| r.group == "region")
            .all(|r| r.available && !r.warnings.is_empty())
    );
    let older = stock.with_file_name("7300_141.dat");
    if older.is_file() {
        let summary = engine.inspect(&older).unwrap();
        assert_eq!(summary.version, "1.41");
        assert!(summary.logo.is_ok() && summary.labels.is_ok());
        assert!(
            summary
                .options
                .iter()
                .filter(|r| r.group == "loader")
                .all(|r| !r.available && r.reason.contains("E_NO_TABLE"))
        );
    }
}

fn private_stock(hash: &str) -> Option<PathBuf> {
    fn find(dir: &Path, hash: &str) -> Option<PathBuf> {
        for entry in fs::read_dir(dir).ok()? {
            let path = entry.ok()?.path();
            if path.is_dir() {
                if let Some(found) = find(&path, hash) {
                    return Some(found);
                }
            } else if path
                .extension()
                .is_some_and(|s| s.eq_ignore_ascii_case("dat"))
                && fwmod::md5(&fs::read(&path).unwrap()) == hash
            {
                return Some(path);
            }
        }
        None
    }
    let root = std::env::var_os("ICOM_FW_DIR")
        .map(PathBuf::from)
        .unwrap_or_else(|| Path::new(env!("CARGO_MANIFEST_DIR")).join("../private"));
    let result = find(&root, hash);
    if result.is_none() {
        eprintln!("SKIP private wizard stock MD5 {hash}");
    }
    result
}

#[test]
fn ic705_wizard_offers_only_explicit_stock_repack_and_refuses_customisation() {
    use fwmod::{codec::BuildMode, data::FEATURES};
    let Some(stock) = private_stock("2c9c1d7f3fc80ef173e01d841cd1248a") else {
        return;
    };
    let t = Temp::new("705-wizard");
    let misleading = t.0.join("7300_142.dat");
    fs::copy(stock, &misleading).unwrap();
    let mut w = Wizard::new(Box::new(
        icom_hv_desktop::wizard::Engine::bundled().unwrap(),
    ));
    w.open(&misleading).unwrap();
    let s = w.summary.as_ref().unwrap();
    assert_eq!((&*s.model, &*s.version), ("IC-705", "1.40-E"));
    assert_eq!(s.build_mode, BuildMode::StockRepack);
    assert!(!s.media_available && s.options.is_empty());
    assert!(s.logo.is_err() && s.labels.is_err());
    for feature in FEATURES {
        assert_eq!(s.capabilities[feature]["code"].as_str(), Some("E_NO_TABLE"));
        assert!(
            !s.capabilities[feature]["reason"]
                .as_str()
                .unwrap()
                .is_empty()
        );
    }
    code(w.review(), Code::E_PARAMETER);
    let mut c = w.choices().clone();
    c.stock_repack = true;
    for attempt in 0..5 {
        let mut unavailable = c.clone();
        match attempt {
            0 => unavailable.region = Some("region-eur".into()),
            1 => unavailable.logo = Some(PathBuf::from("absent.png")),
            2 => unavailable.labels.push(("Format".into(), "Test".into())),
            3 => unavailable.loader = Some("loader".into()),
            _ => unavailable
                .custom_recipes
                .push(PathBuf::from("absent.json")),
        }
        w.edit(unavailable);
        w.confirm(true);
        code(w.review(), Code::E_NO_TABLE);
        assert!(w.artifact.is_none());
    }
    w.edit(c);
    w.review().unwrap();
    let a = w.artifact.as_ref().unwrap();
    assert_eq!(fwmod::md5(&a.bytes), "8d299c94d4debce2d4c4d2c1dbc5cac5");
    assert!(a.manifest["recipes"].as_array().unwrap().is_empty());
    assert!(a.manifest["changes"].as_array().unwrap().is_empty());
    w.save(&t.0.join("repack.dat")).unwrap();
    assert_eq!(w.phase, Phase::Complete);
    code(w.save_sd(&t.0), Code::E_NO_TABLE);
    w.save_stock(&t.0.join("stock.dat")).unwrap();
    assert_eq!(
        fwmod::md5(&fs::read(t.0.join("stock.dat")).unwrap()),
        "2c9c1d7f3fc80ef173e01d841cd1248a"
    );
}

#[test]
fn ic9700_wizard_identifies_stock_and_explains_why_building_is_disabled() {
    use fwmod::{codec::BuildMode, data::FEATURES};
    let Some(stock) = private_stock("6f04fd2248ba39254ed01b30b52ce36a") else {
        return;
    };
    let t = Temp::new("9700-wizard");
    let misleading = t.0.join("705E140.dat");
    fs::copy(stock, &misleading).unwrap();
    let mut w = Wizard::new(Box::new(
        icom_hv_desktop::wizard::Engine::bundled().unwrap(),
    ));
    w.open(&misleading).unwrap();
    let s = w.summary.as_ref().unwrap();
    assert_eq!((&*s.model, &*s.version), ("IC-9700", "1.50"));
    assert!(matches!(s.build_mode, BuildMode::Disabled(_)));
    assert!(!s.media_available && s.options.is_empty());
    for feature in FEATURES {
        assert_eq!(s.capabilities[feature]["code"].as_str(), Some("E_NO_TABLE"));
        assert!(
            s.capabilities[feature]["reason"]
                .as_str()
                .unwrap()
                .contains("building disabled")
        );
    }
    code(w.review(), Code::E_CODEC);
    let mut c = w.choices().clone();
    c.stock_repack = true;
    w.edit(c);
    code(w.review(), Code::E_CODEC);
    w.save_stock(&t.0.join("stock.dat")).unwrap();
    assert_eq!(
        fwmod::md5(&fs::read(t.0.join("stock.dat")).unwrap()),
        "6f04fd2248ba39254ed01b30b52ce36a"
    );
    let mut corrupt = fs::read(&misleading).unwrap();
    corrupt[12] ^= 1;
    fs::write(&misleading, corrupt).unwrap();
    code(w.open(&misleading), Code::E_UNKNOWN_FIRMWARE);
    assert!(w.summary.is_none());
}
