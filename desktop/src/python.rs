//! Local Python helpers. Arguments are passed directly, without a shell.
use std::{
    io,
    path::PathBuf,
    process::{Command, Stdio},
};
#[derive(Clone)]
pub struct Python {
    pub executable: String,
    pub root: PathBuf,
}
impl Default for Python {
    fn default() -> Self {
        let root = std::env::var_os("ICOM_HV_TOOLS")
            .map(PathBuf::from)
            .unwrap_or_else(|| {
                let cwd = std::env::current_dir().unwrap_or_default();
                [
                    cwd.clone(),
                    cwd.join(".."),
                    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join(".."),
                ]
                .into_iter()
                .find(|p| p.join("tools/ft8/__main__.py").is_file())
                .unwrap_or(cwd)
            });
        let venv = [root.join(".venv"), root.join("emu/.venv")].into_iter()
            .map(|p| p.join(if cfg!(windows) { "Scripts/python.exe" } else { "bin/python3" }))
            .find(|p| p.is_file());
        Self {
            executable: std::env::var("ICOM_HV_PYTHON")
                .unwrap_or_else(|_| venv.map(|p|p.display().to_string()).unwrap_or_else(|| if cfg!(windows) { "python" } else { "python3" }.into())),
            root,
        }
    }
}
impl Python {
    pub fn command(&self) -> Command {
        let mut cmd = Command::new(&self.executable);
        cmd.current_dir(&self.root).stdin(Stdio::null());
        #[cfg(windows)]
        {
            use std::os::windows::process::CommandExt;
            cmd.creation_flags(0x08000000);
        }
        cmd
    }
    pub fn json(&self, code: &str, args: &[&str]) -> io::Result<serde_json::Value> {
        let output = self.command().args(["-c", code]).args(args).output()?;
        if !output.status.success() {
            return Err(io::Error::other(
                String::from_utf8_lossy(&output.stderr).trim().to_owned(),
            ));
        }
        serde_json::from_slice(&output.stdout).map_err(io::Error::other)
    }
}
