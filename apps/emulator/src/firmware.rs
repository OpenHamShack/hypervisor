//! The Firmware field's file, turned into what `radio::Loaded` and
//! `ic7610::Loaded` open.
//!
//! Two kinds of file are accepted. The one for users is Icom's official
//! update, exactly as downloaded: the `.zip`, or the `.dat` inside it. The
//! app decodes it (`icomfw`), checks it is for the radio selected, and
//! writes the images into its own data folder, one folder per release, so
//! several versions sit side by side and a second Start of the same file
//! decodes nothing. The other, for developers, is a flat flash image with
//! its companion files beside it, used as it is (apps/emulator/README.md).
//!
//! The EEPROM is where the two differ most. An update carries none, so an
//! imported release runs on the app's own EEPROM file for that radio, kept
//! between runs and shared by every version of the radio, as a real radio
//! keeps its settings across a firmware update. A new one starts erased
//! (0xFF), which is what a radio's EEPROM holds before its own firmware
//! first initialises it; nothing Icom-derived is supplied.
use crate::radio::Model;
use std::path::{Path, PathBuf};

/// What a Start runs.
pub struct Prepared {
    /// The flat main flash; its companions are beside it.
    pub flash: PathBuf,
    /// Where the EEPROM comes from and goes back to.
    pub eeprom: Eeprom,
    /// For an imported update, what it is.
    pub release: Option<Release>,
}

pub enum Eeprom {
    /// The developer route: `eeprom.img` (or the 9700's seed halves)
    /// beside the flash, read and never written.
    Beside,
    /// An imported release: this radio's own EEPROM file, read at Start
    /// and written back while running and at Stop.
    Kept(PathBuf),
}

#[derive(Clone, Debug, PartialEq)]
pub struct Release {
    pub md5: String,
    pub version: String,
    /// "E", "J", or "" where the radio has one build for everyone.
    pub region: String,
    /// The update header's unit versions, in its order.
    pub units: Vec<String>,
    /// IC-705: the WLAN module versions the main program was built
    /// against (icomfw::Release::wlan_versions); `None` keeps the model's.
    pub wlan_versions: Option<[u8; 12]>,
}

impl Release {
    /// "1.45", "1.50 E".
    pub fn label(&self) -> String {
        if self.region.is_empty() { self.version.clone() } else { format!("{} {}", self.version, self.region) }
    }
}

/// The physical EEPROM, as each radio's Board takes it.
pub fn eeprom_bytes(model: Model) -> usize {
    match model {
        Model::Ic705 => ic705::board::EEPROM_BYTES,
        Model::Ic7300 => ic7300::pchost::EEPROM_BYTES,
        Model::Ic9700 => ic9700::pchost::EEPROM_BYTES,
        Model::Ic7610 => ic7610::pchost::EEPROM_BYTES,
    }
}

/// An update by name or by content: Icom's .zip or .dat, whatever the user
/// called it. A flat flash image is neither a zip nor starts with one of
/// the four update magics.
fn is_update(path: &Path, head: &[u8]) -> bool {
    let ext = path.extension().and_then(|e| e.to_str()).map(str::to_ascii_lowercase);
    matches!(ext.as_deref(), Some("zip" | "dat"))
        || head.starts_with(b"PK\x03\x04")
        || icomfw::container::model_of_header(head).is_some()
}

/// The .dat's bytes, from the .dat itself or from the .zip it came in.
pub fn read_update(path: &Path) -> Result<Vec<u8>, String> {
    let bytes = std::fs::read(path).map_err(|e| format!("{}: {e}", path.display()))?;
    if bytes.len() > icomfw::container::MAX_BYTES {
        return Err(format!("{}: too large to be an Icom update", path.display()));
    }
    if bytes.starts_with(b"PK") {
        return crate::zip::only_dat(&bytes).map_err(|e| format!("{}: {e}", path.display()));
    }
    Ok(bytes)
}

/// Where imported releases and kept EEPROMs live: beside the settings file.
pub fn data_dir() -> PathBuf {
    crate::settings::Settings::path().parent().map(Path::to_path_buf).unwrap_or_default()
}

/// Resolve the Firmware field for `model`: an update is imported (once)
/// into `data`, anything else is taken as a developer's flat flash.
pub fn prepare(model: Model, path: &Path, data: &Path) -> Result<Prepared, String> {
    let head = {
        use std::io::Read;
        let mut head = [0u8; 4];
        let n = std::fs::File::open(path)
            .and_then(|mut f| f.read(&mut head))
            .map_err(|e| format!("{}: {e}", path.display()))?;
        head[..n].to_vec()
    };
    if !is_update(path, &head) {
        return Ok(Prepared::flat(path.to_path_buf()));
    }
    let raw = read_update(path)?;
    let release = import(model, &raw, data)?;
    let key = model_key(model);
    let eeprom = data.join("eeprom").join(format!("{key}.img"));
    if !eeprom.exists() {
        write_atomically(&eeprom, &vec![0xFF; eeprom_bytes(model)])?;
    }
    Ok(Prepared { flash: release.0, eeprom: Eeprom::Kept(eeprom), release: Some(release.1) })
}

fn model_key(model: Model) -> &'static str {
    model.key()
}

fn icomfw_model(model: Model) -> icomfw::Model {
    match model {
        Model::Ic705 => icomfw::Model::Ic705,
        Model::Ic7300 => icomfw::Model::Ic7300,
        Model::Ic9700 => icomfw::Model::Ic9700,
        Model::Ic7610 => icomfw::Model::Ic7610,
    }
}

/// The release's folder under `data/firmware/<radio>/`, building it the
/// first time: `<version>[-<region>]-<first 8 of the file's MD5>`, holding
/// `flash.bin`, its companions, and `release.json` (what it is). Returns
/// the flash's path and the release.
fn import(model: Model, raw: &[u8], data: &Path) -> Result<(PathBuf, Release), String> {
    let found = icomfw::container::model_of(raw)
        .ok_or("not an Icom IC-705, IC-7300, IC-9700 or IC-7610 firmware update")?;
    if found != icomfw_model(model) {
        return Err(format!(
            "this is {} firmware, but the {} is selected",
            found.label(),
            model.label()
        ));
    }
    let md5 = icomfw::md5::hex(&icomfw::md5::digest(raw));
    let radio_dir = data.join("firmware").join(model_key(model));
    if let Some(done) = find_built(&radio_dir, &md5) {
        return Ok(done);
    }
    let r = icomfw::import(raw)?;
    let release = Release {
        md5: r.md5.clone(),
        version: r.version.clone().unwrap_or_else(|| "unknown".into()),
        region: r.region.map(String::from).unwrap_or_default(),
        units: r.units.clone(),
        wlan_versions: r.wlan_versions,
    };
    let name = match r.region {
        Some(region) => format!("{}-{region}-{}", release.version, &md5[..8]),
        None => format!("{}-{}", release.version, &md5[..8]),
    };
    // Built under a temporary name and renamed into place, so a Start that
    // dies part-way (or two windows importing at once) never leaves a
    // folder that looks finished but is not.
    let partial = radio_dir.join(format!(".{name}.partial-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&partial);
    std::fs::create_dir_all(&partial).map_err(|e| format!("{}: {e}", partial.display()))?;
    let mut flash = r.images.flash;
    // The Boards map a 16 MiB flash window for the IC-7610, whose part is
    // 8 MiB: the rest reads erased, as an absent part would.
    flash.resize(model.flash_bytes().max(flash.len()), 0xFF);
    let files = [
        ("flash.bin", Some(flash)),
        ("fpga-flash.bin", r.images.fpga_flash),
        ("sub-program.bin", r.images.sub_program),
        ("sub-flash.bin", r.images.sub_flash),
    ];
    for (file, bytes) in files {
        if let Some(bytes) = bytes {
            let path = partial.join(file);
            std::fs::write(&path, bytes).map_err(|e| format!("{}: {e}", path.display()))?;
        }
    }
    let info = serde_json::json!({
        "radio": model.key(), "version": release.version, "region": release.region,
        "md5": release.md5, "units": release.units, "wlan_versions": release.wlan_versions,
    });
    std::fs::write(partial.join("release.json"), serde_json::to_vec_pretty(&info).unwrap())
        .map_err(|e| format!("{}: {e}", partial.display()))?;
    let done = radio_dir.join(&name);
    let _ = std::fs::remove_dir_all(&done);
    std::fs::rename(&partial, &done).map_err(|e| format!("{}: {e}", done.display()))?;
    Ok((done.join("flash.bin"), release))
}

/// A finished folder for the file with this MD5, if one exists.
fn find_built(radio_dir: &Path, md5: &str) -> Option<(PathBuf, Release)> {
    for entry in std::fs::read_dir(radio_dir).ok()?.flatten() {
        let dir = entry.path();
        let name = entry.file_name();
        let name = name.to_string_lossy();
        if name.starts_with('.') || !name.ends_with(&md5[..8]) {
            continue;
        }
        let Ok(text) = std::fs::read(dir.join("release.json")) else { continue };
        let Ok(v) = serde_json::from_slice::<serde_json::Value>(&text) else { continue };
        if v["md5"].as_str() != Some(md5) || !dir.join("flash.bin").is_file() {
            continue;
        }
        let units = v["units"].as_array().map_or(vec![], |a| {
            a.iter().map(|u| u.as_str().unwrap_or_default().to_string()).collect()
        });
        let release = Release {
            md5: md5.into(),
            version: v["version"].as_str().unwrap_or("unknown").into(),
            region: v["region"].as_str().unwrap_or_default().into(),
            units,
            wlan_versions: serde_json::from_value(v["wlan_versions"].clone()).ok().flatten(),
        };
        return Some((dir.join("flash.bin"), release));
    }
    None
}

/// Write `bytes` to `path` through a temporary file and a rename, so a
/// crash mid-write leaves the old file whole rather than half of each.
pub fn write_atomically(path: &Path, bytes: &[u8]) -> Result<(), String> {
    if let Some(parent) = path.parent() {
        std::fs::create_dir_all(parent).map_err(|e| format!("{}: {e}", parent.display()))?;
    }
    let tmp = path.with_extension(format!("tmp-{}", std::process::id()));
    std::fs::write(&tmp, bytes).map_err(|e| format!("{}: {e}", tmp.display()))?;
    std::fs::rename(&tmp, path).map_err(|e| format!("{}: {e}", path.display()))
}

/// Read an EEPROM for `model`: the kept file, which must be the radio's
/// size (a damaged one is refused by name rather than silently replaced:
/// it holds the user's settings).
pub fn read_kept_eeprom(model: Model, path: &Path) -> Result<Vec<u8>, String> {
    let bytes = std::fs::read(path).map_err(|e| format!("{}: {e}", path.display()))?;
    if bytes.len() != eeprom_bytes(model) {
        return Err(format!(
            "{}: the {} EEPROM is {} bytes, this is {}; delete it to start from a blank one",
            path.display(),
            model.label(),
            eeprom_bytes(model),
            bytes.len()
        ));
    }
    Ok(bytes)
}

/// The running radio's EEPROM file, written back when the guest has
/// changed it: every few seconds while running (so a crash or a killed
/// window loses at most that much), and once more at Stop.
pub struct Keeper {
    path: PathBuf,
    saved: Vec<u8>,
    checked: std::time::Instant,
}

/// How often a running radio's EEPROM is compared with the file.
const KEEP_EVERY: std::time::Duration = std::time::Duration::from_secs(5);

impl Keeper {
    /// For `eeprom` as read from `path` at Start.
    pub fn new(path: PathBuf, eeprom: Vec<u8>) -> Keeper {
        Keeper { path, saved: eeprom, checked: std::time::Instant::now() }
    }

    /// Whether it is time to look (cheap; the caller reads the EEPROM only
    /// when this says so, since that copies up to 256 KiB).
    pub fn due(&self) -> bool {
        self.checked.elapsed() >= KEEP_EVERY
    }

    /// Write `now` if it differs from what the file holds.
    pub fn offer(&mut self, now: Vec<u8>) -> Result<(), String> {
        self.checked = std::time::Instant::now();
        if now != self.saved {
            write_atomically(&self.path, &now)?;
            self.saved = now;
        }
        Ok(())
    }
}

impl Prepared {
    /// A developer's flat flash, as `prepare` takes one.
    pub fn flat(flash: PathBuf) -> Prepared {
        Prepared { flash, eeprom: Eeprom::Beside, release: None }
    }

    /// The kept EEPROM file and its contents, for an imported release;
    /// `None` on the developer route.
    pub fn kept_eeprom(&self, model: Model) -> Result<Option<(PathBuf, Vec<u8>)>, String> {
        match &self.eeprom {
            Eeprom::Beside => Ok(None),
            Eeprom::Kept(path) => Ok(Some((path.clone(), read_kept_eeprom(model, path)?))),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A scratch data folder (small: a synthetic IC-7300 import is 8 MiB).
    struct Dir(PathBuf);
    impl Dir {
        fn new(tag: &str) -> Self {
            let d = std::env::temp_dir().join(format!("ohs-firmware-{tag}-{}", std::process::id()));
            let _ = std::fs::remove_dir_all(&d);
            std::fs::create_dir_all(&d).unwrap();
            Self(d)
        }
    }
    impl Drop for Dir {
        fn drop(&mut self) {
            let _ = std::fs::remove_dir_all(&self.0);
        }
    }

    #[test]
    fn a_zip_or_its_dat_imports_once_into_a_folder_per_release() {
        let dir = Dir::new("import");
        let data = dir.0.join("data");
        let dat = icomfw::synthetic::ic7300("1.43");
        let zip_path = dir.0.join("7300_143.zip");
        std::fs::write(&zip_path, crate::zip::tests::zip_of(&[("7300_143.dat", &dat)], true)).unwrap();
        let p = prepare(Model::Ic7300, &zip_path, &data).unwrap();
        let release = p.release.clone().unwrap();
        assert_eq!((release.version.as_str(), release.region.as_str()), ("1.43", ""));
        assert_eq!(release.md5, icomfw::md5::hex(&icomfw::md5::digest(&dat)));
        assert!(p.flash.starts_with(data.join("firmware/ic7300")));
        assert_eq!(std::fs::metadata(&p.flash).unwrap().len() as usize, Model::Ic7300.flash_bytes());
        // The same file again, now as the bare .dat: nothing is rebuilt.
        let built = std::fs::metadata(&p.flash).unwrap().modified().unwrap();
        let dat_path = dir.0.join("7300_143.dat");
        std::fs::write(&dat_path, &dat).unwrap();
        let again = prepare(Model::Ic7300, &dat_path, &data).unwrap();
        assert_eq!(again.flash, p.flash);
        assert_eq!(again.release, p.release);
        assert_eq!(std::fs::metadata(&again.flash).unwrap().modified().unwrap(), built);
        // Another version sits beside it.
        let other = dir.0.join("7300_142.dat");
        std::fs::write(&other, icomfw::synthetic::ic7300("1.42")).unwrap();
        let older = prepare(Model::Ic7300, &other, &data).unwrap();
        assert_ne!(older.flash.parent(), p.flash.parent());
        assert!(p.flash.exists() && older.flash.exists());
    }

    #[test]
    fn the_eeprom_starts_erased_and_is_shared_by_every_version_of_a_radio() {
        let dir = Dir::new("eeprom");
        let data = dir.0.join("data");
        let file = dir.0.join("u.dat");
        std::fs::write(&file, icomfw::synthetic::ic7300("1.43")).unwrap();
        let p = prepare(Model::Ic7300, &file, &data).unwrap();
        let (path, bytes) = p.kept_eeprom(Model::Ic7300).unwrap().unwrap();
        assert_eq!(bytes, vec![0xFF; eeprom_bytes(Model::Ic7300)]);
        // What the guest wrote survives to the next Start, of any version.
        let mut keeper = Keeper::new(path.clone(), bytes.clone());
        let mut written = bytes;
        written[0x123] = 0x42;
        keeper.offer(written.clone()).unwrap();
        std::fs::write(&file, icomfw::synthetic::ic7300("1.42")).unwrap();
        let next = prepare(Model::Ic7300, &file, &data).unwrap();
        assert_eq!(next.kept_eeprom(Model::Ic7300).unwrap().unwrap(), (path.clone(), written));
        // A damaged file is refused by name, never silently replaced.
        std::fs::write(&path, [0u8; 10]).unwrap();
        assert!(next.kept_eeprom(Model::Ic7300).unwrap_err().contains("delete it"));
    }

    #[test]
    fn an_update_for_another_radio_is_refused_in_one_line() {
        let dir = Dir::new("wrong");
        let file = dir.0.join("7300.zip");
        let dat = icomfw::synthetic::ic7300("1.43");
        std::fs::write(&file, crate::zip::tests::zip_of(&[("x.dat", &dat)], true)).unwrap();
        let err = prepare(Model::Ic9700, &file, &dir.0.join("data")).err().unwrap();
        assert_eq!(err, "this is IC-7300 firmware, but the IC-9700 is selected");
        // Nothing was built or created for the radio that was refused.
        assert!(!dir.0.join("data").exists());
        let junk = dir.0.join("notes.dat");
        std::fs::write(&junk, b"hello").unwrap();
        assert!(prepare(Model::Ic7300, &junk, &dir.0.join("data")).err().unwrap().contains("not an Icom"));
    }

    #[test]
    fn a_flat_flash_is_the_developer_route_and_left_as_it_is() {
        let dir = Dir::new("flat");
        let flash = dir.0.join("flash.bin");
        std::fs::write(&flash, vec![0xFF; 4096]).unwrap();
        let p = prepare(Model::Ic7300, &flash, &dir.0.join("data")).unwrap();
        assert_eq!(p.flash, flash);
        assert!(p.release.is_none() && p.kept_eeprom(Model::Ic7300).unwrap().is_none());
        assert!(!dir.0.join("data").exists());
    }

    /// Every IC-7610 update held: the RF FPGA's flash decodes, and its
    /// record is the version the header repeats. Real files, so ignored;
    /// ICOM7610_UPDATES names the folder of `.zip`s. In release mode it
    /// takes a few seconds.
    #[test]
    #[ignore = "reads Icom's own updates from ICOM7610_UPDATES"]
    fn every_held_ic7610_update_decodes_its_rf_flash() {
        let dir = PathBuf::from(std::env::var_os("ICOM7610_UPDATES").expect("ICOM7610_UPDATES: a folder of IC-7610 update .zips"));
        let mut seen = 0;
        for entry in std::fs::read_dir(&dir).unwrap().flatten() {
            let path = entry.path();
            if path.extension().is_none_or(|e| e != "zip") {
                continue;
            }
            // An empty placeholder (1.20 is held as one there) is no update.
            let Some(raw) = read_update(&path).ok().filter(|r| !r.is_empty()) else {
                eprintln!("{}: empty or unreadable, skipped", path.display());
                continue;
            };
            let r = icomfw::import(&raw).unwrap_or_else(|e| panic!("{}: {e}", path.display()));
            let flash = r.images.fpga_flash.unwrap_or_else(|| panic!("{}: no RF flash", path.display()));
            let record: String = flash[..3].iter().map(|&b| b as char).collect();
            assert_eq!(record, r.units[3].replace('.', ""), "{}", path.display());
            eprintln!("{}: {:?} RF flash {}", path.display(), r.version, r.units[3]);
            seen += 1;
        }
        assert!(seen > 0, "no updates in {}", dir.display());
    }
}
