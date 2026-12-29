//! Remember PC window/audio preferences, the radio and the last firmware
//! path. No credentials or guest radio state - a fresh
//! Reset always starts from the firmware file on disk.
use crate::pace::Speed;
use crate::radio::Model;
use std::{fs, io, path::PathBuf};

#[derive(Clone)]
pub struct Settings {
    /// Which radio the firmware path is for. Files from before the radio
    /// selector have no such field and load as the IC-705, the only radio
    /// the app ran then.
    pub radio: Model,
    pub flash_path: String,
    pub speed: Speed,
    pub muted: bool,
    pub volume: f32,
    pub window_size: [f32; 2],
}
impl Default for Settings {
    fn default() -> Self {
        Self {
            radio: Model::Ic705,
            flash_path: String::new(),
            speed: Speed::Fastest,
            muted: true,
            volume: 0.5,
            window_size: [720.0, 640.0],
        }
    }
}
impl Settings {
    pub fn path() -> PathBuf {
        #[cfg(windows)]
        let base = std::env::var_os("APPDATA").map(PathBuf::from).or_else(|| {
            std::env::var_os("USERPROFILE").map(|h| PathBuf::from(h).join("AppData/Roaming"))
        });
        #[cfg(target_os = "macos")]
        let base =
            std::env::var_os("HOME").map(|h| PathBuf::from(h).join("Library/Application Support"));
        #[cfg(not(any(windows, target_os = "macos")))]
        let base = std::env::var_os("XDG_CONFIG_HOME")
            .map(PathBuf::from)
            .or_else(|| std::env::var_os("HOME").map(|h| PathBuf::from(h).join(".config")));
        let base = base.unwrap_or_else(std::env::temp_dir);
        base.join("ohs-emulator").join("settings.json")
    }
    pub fn load(path: &std::path::Path) -> Self {
        let mut s = Self::default();
        if let Ok(bytes) = fs::read(path) {
            if let Ok(v) = serde_json::from_slice::<serde_json::Value>(&bytes) {
                s.radio = Model::parse(v["radio"].as_str().unwrap_or(""));
                if let Some(p) = v["flash_path"].as_str() {
                    s.flash_path = p.into();
                }
                s.speed = Speed::parse(v["speed"].as_str().unwrap_or(""));
                s.muted = v["muted"].as_bool().unwrap_or(true);
                if let Some(volume) = v["volume"].as_f64().filter(|n| n.is_finite()) {
                    s.volume = volume.clamp(0.0, 1.0) as f32;
                }
                if let (Some(w), Some(h)) =
                    (v["window_size"][0].as_f64(), v["window_size"][1].as_f64())
                {
                    let size = [w as f32, h as f32];
                    if Self::valid_size(size) {
                        s.window_size = size;
                    }
                }
            }
        }
        s
    }
    pub fn valid_size(size: [f32; 2]) -> bool {
        (480.0..=7680.0).contains(&size[0]) && (400.0..=4320.0).contains(&size[1])
    }
    pub fn save(&self, path: &std::path::Path) -> io::Result<()> {
        if let Some(parent) = path.parent() {
            fs::create_dir_all(parent)?;
        }
        let v = serde_json::json!({
            "radio": self.radio.key(),
            "flash_path": self.flash_path, "speed": self.speed.key(),
            "muted": self.muted, "volume": self.volume, "window_size": self.window_size,
        });
        fs::write(path, serde_json::to_vec_pretty(&v)?)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::atomic::{AtomicU64, Ordering};
    static NEXT: AtomicU64 = AtomicU64::new(0);
    struct File(PathBuf);
    impl File {
        fn new() -> Self {
            Self(std::env::temp_dir().join(format!(
                "ohs-settings-{}-{}.json",
                std::process::id(),
                NEXT.fetch_add(1, Ordering::Relaxed)
            )))
        }
    }
    impl Drop for File {
        fn drop(&mut self) {
            let _ = fs::remove_file(&self.0);
        }
    }
    #[test]
    fn all_preferences_round_trip_including_unicode_firmware_path() {
        let file = File::new();
        let saved = Settings {
            radio: Model::Ic9700,
            flash_path: "firmware/世界/flash.bin".into(),
            speed: Speed::Faithful,
            muted: false,
            volume: 0.37,
            window_size: [1010.0, 810.0],
        };
        saved.save(&file.0).unwrap();
        let loaded = Settings::load(&file.0);
        assert_eq!(loaded.radio, saved.radio);
        assert_eq!(loaded.flash_path, saved.flash_path);
        assert_eq!(loaded.speed, saved.speed);
        assert_eq!(loaded.muted, saved.muted);
        assert_eq!(loaded.volume, saved.volume);
        assert_eq!(loaded.window_size, saved.window_size);
    }
    #[test]
    fn old_missing_and_corrupt_settings_are_silent_by_default() {
        let file = File::new();
        assert!(Settings::load(&file.0).muted);
        fs::write(&file.0, b"broken JSON").unwrap();
        assert!(Settings::load(&file.0).muted);
        fs::write(&file.0, br#"{"flash_path":"last.bin","speed":"realtime"}"#).unwrap();
        let loaded = Settings::load(&file.0);
        assert!(loaded.muted);
        assert_eq!(loaded.flash_path, "last.bin");
        assert_eq!(loaded.speed, Speed::RealTime);
        assert_eq!(loaded.window_size, [720.0, 640.0]);
        // No "radio" field: written before the selector, so an IC-705.
        assert_eq!(loaded.radio, Model::Ic705);
    }
    #[test]
    fn every_radio_choice_round_trips_and_nonsense_is_the_705() {
        let file = File::new();
        for radio in Model::ALL {
            let saved = Settings { radio, ..Settings::default() };
            saved.save(&file.0).unwrap();
            assert_eq!(Settings::load(&file.0).radio, radio);
        }
        for bad in [r#""ic9999""#, "7300", "null", r#""""#] {
            fs::write(&file.0, format!("{{\"radio\":{bad},\"flash_path\":\"x.bin\"}}")).unwrap();
            let loaded = Settings::load(&file.0);
            assert_eq!(loaded.radio, Model::Ic705, "{bad}");
            assert_eq!(loaded.flash_path, "x.bin", "{bad} must not discard the rest");
        }
    }
    #[test]
    fn invalid_sizes_are_rejected_and_gain_is_bounded() {
        let file = File::new();
        for size in ["[0,0]", "[-1,600]", "[1e30,600]", "[800,null]", "[500]"] {
            fs::write(
                &file.0,
                format!("{{\"window_size\":{size},\"volume\":2.0}}"),
            )
            .unwrap();
            let loaded = Settings::load(&file.0);
            assert_eq!(loaded.window_size, Settings::default().window_size);
            assert_eq!(loaded.volume, 1.0);
        }
        assert!(!Settings::valid_size([f32::NAN, 640.0]));
    }
}
