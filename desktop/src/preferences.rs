//! Public desktop preferences only. Connection credentials stay in settings::pin_path.
use crate::theme::Appearance;
use std::{
    fs, io,
    net::IpAddr,
    path::{Path, PathBuf},
};
#[derive(Clone)]
pub struct Preferences {
    pub appearance: Appearance,
    pub show_welcome: bool,
    pub expert: bool,
    pub setup_seen: bool,
    pub last_pi: String,
    pub private_dir: String,
}
impl Default for Preferences {
    fn default() -> Self {
        Self {
            appearance: Appearance::System,
            show_welcome: true,
            expert: false,
            setup_seen: false,
            last_pi: String::new(),
            private_dir: std::env::var("ICOM_FW_DIR").unwrap_or_default(),
        }
    }
}
impl Preferences {
    pub fn path() -> PathBuf {
        crate::settings::pin_path().with_file_name("desktop.json")
    }
    pub fn load(path: &Path) -> Self {
        let mut p = Self::default();
        if let Ok(bytes) = fs::read(path) {
            if let Ok(v) = serde_json::from_slice::<serde_json::Value>(&bytes) {
                p.appearance = Appearance::parse(v["appearance"].as_str().unwrap_or("system"));
                p.show_welcome = v["show_welcome"].as_bool().unwrap_or(true);
                p.expert = v["expert"].as_bool().unwrap_or(false);
                p.setup_seen = v["setup_seen"].as_bool().unwrap_or(false);
                p.last_pi = v["last_pi"]
                    .as_str()
                    .filter(|s| s.parse::<IpAddr>().is_ok())
                    .unwrap_or("")
                    .into();
                if let Some(s) = v["private_dir"].as_str() {
                    p.private_dir = s.into();
                }
            }
        }
        p
    }
    pub fn save(&self, path: &Path) -> io::Result<()> {
        if let Some(parent) = path.parent() {
            fs::create_dir_all(parent)?;
        }
        let v = serde_json::json!({ "appearance": self.appearance.key(), "expert": self.expert, "show_welcome": self.show_welcome,
            "setup_seen": self.setup_seen, "last_pi": self.last_pi, "private_dir": self.private_dir });
        let tmp = path.with_extension("new");
        fs::write(&tmp, serde_json::to_vec_pretty(&v)?)?;
        // Windows does not replace an existing destination with rename.
        #[cfg(windows)]
        if path.exists() {
            fs::remove_file(path)?;
        }
        fs::rename(tmp, path)
    }
}
