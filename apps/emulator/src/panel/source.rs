//! Where a radio's 3D model (IHVMDL01, notes/radio-asset.md) comes from.
//!
//! A user's own model first, then the unbranded one built into the app.
//! The models made from Icom's panels (radios/<radio>/asset) are baked
//! from photographs and measured drawings with the maker's marks on them:
//! personal use only, never published, so the public app is built without
//! them (the radio crates' `asset` feature is off here). It reads one from
//! disk at run time if the user has one, in this order:
//!
//! 1. the file the user chose for this radio in the window (settings);
//! 2. `<radio>.ihvm` beside the firmware file, where somebody who has one
//!    naturally puts it next to the update they downloaded;
//! 3. `<radio>.ihvm` in the app's data folder (crate::firmware::data_dir);
//! 4. the unbranded model compiled in (apps/emulator/assets/<radio>-
//!    plain.ihvm, no maker's marks, MIT; its README says how it was made),
//!    with the `bundled-<radio>` features, which are on by default.
//!
//! With none of them the window shows the bare screen, as it did before
//! the panel existed. A file that is not a model for this radio's control
//! table is refused with the reason, and the search goes on to the next
//! place rather than stopping at a broken file.
use crate::radio::Model;
use std::path::{Path, PathBuf};

/// Where a loaded model came from, for the window to say.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Origin {
    Chosen(PathBuf),
    BesideFirmware(PathBuf),
    DataFolder(PathBuf),
    Bundled,
}

impl std::fmt::Display for Origin {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Origin::Chosen(p) | Origin::BesideFirmware(p) | Origin::DataFolder(p) => write!(f, "{}", p.display()),
            Origin::Bundled => write!(f, "the model built into this app"),
        }
    }
}

/// The file name a radio's model goes by.
pub fn file_name(model: Model) -> String {
    format!("{}.ihvm", model.key())
}

/// The model compiled into this build for `model`, if one was.
pub fn bundled(model: Model) -> Option<Vec<u8>> {
    let blob: &[u8] = match model {
        #[cfg(feature = "bundled-ic705")]
        Model::Ic705 => include_bytes!(concat!(env!("OUT_DIR"), "/ic705-plain.ihvmz")),
        #[cfg(feature = "bundled-ic7300")]
        Model::Ic7300 => include_bytes!(concat!(env!("OUT_DIR"), "/ic7300-plain.ihvmz")),
        #[cfg(feature = "bundled-ic9700")]
        Model::Ic9700 => include_bytes!(concat!(env!("OUT_DIR"), "/ic9700-plain.ihvmz")),
        #[cfg(feature = "bundled-ic7610")]
        Model::Ic7610 => include_bytes!(concat!(env!("OUT_DIR"), "/ic7610-plain.ihvmz")),
        #[allow(unreachable_patterns)]
        _ => return None,
    };
    Some(inflate(blob))
}

/// A body build.rs deflated: `IHVMZ001`, the model's length, zlib. A
/// fault here is a broken build, not a user's file, so it panics.
#[allow(dead_code)]
fn inflate(blob: &[u8]) -> Vec<u8> {
    assert_eq!(&blob[..8], b"IHVMZ001", "not a bundled body");
    let len = u32::from_le_bytes(blob[8..12].try_into().unwrap()) as usize;
    let model = miniz_oxide::inflate::decompress_to_vec_zlib_with_limit(&blob[12..], len).expect("the bundled body does not inflate");
    assert_eq!(model.len(), len, "the bundled body inflated to the wrong length");
    model
}

/// The places to look, in order, for `model`'s file: `chosen` (the
/// settings' path, blank for none), beside `firmware`, then in `data`.
pub fn candidates(model: Model, chosen: &str, firmware: &str, data: &Path) -> Vec<Origin> {
    let mut out = Vec::new();
    if !chosen.trim().is_empty() {
        out.push(Origin::Chosen(PathBuf::from(chosen.trim())));
    }
    let name = file_name(model);
    if let Some(dir) = Path::new(firmware.trim()).parent().filter(|_| !firmware.trim().is_empty()) {
        out.push(Origin::BesideFirmware(dir.join(&name)));
    }
    out.push(Origin::DataFolder(data.join(&name)));
    out
}

/// What a search found: the model's bytes and where from, or nothing, and
/// what was wrong with each file passed over on the way.
#[derive(Debug, Default)]
pub struct Found {
    pub model: Option<(Origin, Vec<u8>)>,
    pub refused: Vec<String>,
}

/// Search `candidates`, then the bundled model; `check` says whether a
/// file is usable (crate::panel::scene::check).
pub fn find(model: Model, candidates: &[Origin], check: impl Fn(&[u8]) -> Result<(), String>) -> Found {
    let mut found = Found::default();
    for origin in candidates {
        let (Origin::Chosen(path) | Origin::BesideFirmware(path) | Origin::DataFolder(path)) = origin else { continue };
        let bytes = match std::fs::read(path) {
            Ok(b) => b,
            // A place with no file in it is the ordinary case, not an error;
            // a chosen file that is missing is worth saying.
            Err(e) => {
                if matches!(origin, Origin::Chosen(_)) {
                    found.refused.push(format!("{}: {e}", path.display()));
                }
                continue;
            }
        };
        match check(&bytes) {
            Ok(()) => {
                found.model = Some((origin.clone(), bytes));
                return found;
            }
            Err(e) => found.refused.push(format!("{}: {e}", path.display())),
        }
    }
    if let Some(bytes) = bundled(model) {
        match check(&bytes) {
            Ok(()) => found.model = Some((Origin::Bundled, bytes)),
            Err(e) => found.refused.push(format!("the built-in model: {e}")),
        }
    }
    found
}

#[cfg(test)]
mod tests {
    use super::*;

    struct Dir(PathBuf);
    impl Dir {
        fn new(tag: &str) -> Dir {
            let d = std::env::temp_dir().join(format!("ohs-panel-source-{tag}-{}", std::process::id()));
            let _ = std::fs::remove_dir_all(&d);
            std::fs::create_dir_all(&d).unwrap();
            Dir(d)
        }
    }
    impl Drop for Dir {
        fn drop(&mut self) {
            let _ = std::fs::remove_dir_all(&self.0);
        }
    }

    /// A stand-in check: a "model" is any file starting with "OK", or a
    /// real one (the bundled model).
    fn check(b: &[u8]) -> Result<(), String> {
        if b.starts_with(b"OK") || b.starts_with(radio3d::MAGIC) { Ok(()) } else { Err("not a model".into()) }
    }

    #[test]
    fn the_chosen_file_wins_then_beside_the_firmware_then_the_data_folder() {
        let d = Dir::new("order");
        let (fw, data) = (d.0.join("fw"), d.0.join("data"));
        std::fs::create_dir_all(&fw).unwrap();
        std::fs::create_dir_all(&data).unwrap();
        let firmware = fw.join("7300_142.zip");
        let chosen = d.0.join("mine.ihvm");
        let list = candidates(Model::Ic7300, chosen.to_str().unwrap(), firmware.to_str().unwrap(), &data);
        assert_eq!(list, [
            Origin::Chosen(chosen.clone()),
            Origin::BesideFirmware(fw.join("ic7300.ihvm")),
            Origin::DataFolder(data.join("ic7300.ihvm")),
        ]);
        // Nothing on disk: the model built in, if this build has one, and
        // absence alone is not a complaint except for the file the user
        // chose.
        let f = find(Model::Ic7300, &list, check);
        assert_eq!(f.model.map(|m| m.0), bundled(Model::Ic7300).map(|_| Origin::Bundled));
        assert_eq!(f.refused.len(), 1, "{:?}", f.refused);
        std::fs::write(data.join("ic7300.ihvm"), b"OK data").unwrap();
        assert_eq!(find(Model::Ic7300, &list, check).model.unwrap().1, b"OK data");
        std::fs::write(fw.join("ic7300.ihvm"), b"OK beside").unwrap();
        assert_eq!(find(Model::Ic7300, &list, check).model.unwrap().1, b"OK beside");
        std::fs::write(&chosen, b"OK chosen").unwrap();
        let f = find(Model::Ic7300, &list, check);
        assert_eq!(f.model.unwrap(), (Origin::Chosen(chosen.clone()), b"OK chosen".to_vec()));
        assert!(f.refused.is_empty());
        // A broken chosen file is passed over, with the reason kept.
        std::fs::write(&chosen, b"junk").unwrap();
        let f = find(Model::Ic7300, &list, check);
        assert_eq!(f.model.unwrap().1, b"OK beside");
        assert_eq!(f.refused.len(), 1);
        assert!(f.refused[0].contains("not a model"));
    }

    #[test]
    fn no_firmware_path_means_no_beside_the_firmware() {
        let list = candidates(Model::Ic705, "  ", "", Path::new("/data"));
        assert_eq!(list, [Origin::DataFolder(PathBuf::from("/data/ic705.ihvm"))]);
    }
}
