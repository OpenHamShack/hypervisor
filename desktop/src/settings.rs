//! Public settings snapshots and per-Pi connection secrets. No Debug for PINs.
use std::{
    collections::BTreeMap,
    fs, io,
    net::IpAddr,
    path::{Path, PathBuf},
};
#[derive(Default, Clone)]
pub struct Snapshot(pub BTreeMap<String, String>);
impl Snapshot {
    pub fn parse(s: &str) -> Self {
        Self(
            s.split_ascii_whitespace()
                .filter_map(|w| w.split_once('='))
                .map(|(k, v)| (k.into(), v.into()))
                .collect(),
        )
    }
    pub fn get(&self, k: &str) -> &str {
        self.0.get(k).map_or("", String::as_str)
    }
}
pub fn pin_path() -> PathBuf {
    std::env::var_os("XDG_CONFIG_HOME")
        .map(PathBuf::from)
        .unwrap_or_else(|| {
            PathBuf::from(std::env::var_os("HOME").unwrap_or_default()).join(".config")
        })
        .join("icom-hv/access")
}
pub fn environment_token() -> String {
    std::env::var("ICOM_HV_TOKEN")
        .or_else(|_| std::env::var("ICOM_HV_PIN"))
        .unwrap_or_default()
}
pub fn load_pin(path: &Path, ip: IpAddr) -> String {
    let Ok(s) = fs::read_to_string(path) else {
        return String::new();
    };
    let name = ip.to_string();
    for l in s.lines() {
        if let Some((host, hex)) = l.split_once('\t') {
            if host == name && hex.len() % 2 == 0 {
                let bytes: Option<Vec<u8>> = hex
                    .as_bytes()
                    .chunks_exact(2)
                    .map(|b| u8::from_str_radix(std::str::from_utf8(b).ok()?, 16).ok())
                    .collect();
                return bytes
                    .and_then(|b| String::from_utf8(b).ok())
                    .unwrap_or_default();
            }
        }
    }
    String::new()
}
pub fn save_pin(path: &Path, ip: IpAddr, pin: &str) -> io::Result<()> {
    use std::io::Write;
    if pin.len() > 64 || !pin.bytes().all(|b| (32..=126).contains(&b)) {
        return Err(io::Error::new(
            io::ErrorKind::InvalidInput,
            "invalid PIN/passphrase",
        ));
    }
    let mut lines: Vec<String> = fs::read_to_string(path)
        .unwrap_or_default()
        .lines()
        .filter(|l| l.split_once('\t').is_some_and(|(h, _)| h != ip.to_string()))
        .map(str::to_owned)
        .collect();
    if !pin.is_empty() {
        lines.push(format!(
            "{}\t{}",
            ip,
            pin.as_bytes()
                .iter()
                .map(|b| format!("{b:02x}"))
                .collect::<String>()
        ));
    }
    if let Some(parent) = path.parent() {
        fs::create_dir_all(parent)?;
    }
    let tmp = path.with_extension("new");
    let mut options = fs::OpenOptions::new();
    options.write(true).create(true).truncate(true);
    #[cfg(unix)]
    {
        use std::os::unix::fs::OpenOptionsExt;
        options.mode(0o600);
    }
    let mut f = options.open(&tmp)?;
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        f.set_permissions(fs::Permissions::from_mode(0o600))?;
    }
    for l in lines {
        writeln!(f, "{l}")?;
    }
    f.sync_all()?;
    fs::rename(tmp, path)
}
