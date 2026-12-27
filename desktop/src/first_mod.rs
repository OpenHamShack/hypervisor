//! Adapter to the existing first-mod bench. No firmware transformation lives here.
use crate::{firmware_files, python::Python};
use std::{
    io,
    path::{Path, PathBuf},
    process::{Child, Stdio},
    sync::atomic::{AtomicBool, Ordering},
    time::Duration,
};
#[derive(Clone)]
pub enum Input {
    Example,
    Patch(PathBuf),
    Firmware(PathBuf),
}
#[derive(Clone)]
pub struct Run {
    pub stock: PathBuf,
    pub baseline: PathBuf,
    pub eeprom: PathBuf,
    pub output: PathBuf,
    pub input: Input,
}
impl Run {
    pub fn arguments(&self) -> io::Result<Vec<String>> {
        for p in [&self.baseline, &self.eeprom] {
            if !p.is_file() {
                return Err(io::Error::other(
                    "Choose the matching stock flash and settings files first.",
                ));
            }
        }
        let mut args = vec![
            "tools/fwmod_bench.py".into(),
            "--baseline".into(),
            self.baseline.display().to_string(),
            "--eeprom".into(),
            self.eeprom.display().to_string(),
            "--profiles".into(),
            "pi400-ic7300".into(),
            "--seconds".into(),
            "10".into(),
            "--timeout".into(),
            "600".into(),
            "--build-timeout".into(),
            "600".into(),
            "--require-lcd".into(),
            "--out".into(),
            self.output.display().to_string(),
        ];
        match &self.input {
            Input::Example => {
                if !self.stock.is_file() {
                    return Err(io::Error::other(
                        "Choose your original IC-7300 1.42 update file first.",
                    ));
                }
                args.extend([
                    "--stock-dat".into(),
                    self.stock.display().to_string(),
                    "--flow".into(),
                ]);
            }
            Input::Patch(p) | Input::Firmware(p) => {
                if !p.is_file() {
                    return Err(io::Error::other(
                        "Choose an existing patch or firmware file first.",
                    ));
                }
                args.extend([
                    if matches!(self.input, Input::Patch(_)) {
                        "--patch"
                    } else {
                        "--image"
                    }
                    .into(),
                    p.display().to_string(),
                ]);
            }
        }
        Ok(args)
    }
    pub fn execute(&self, python: &Python, cancel: &AtomicBool) -> io::Result<Evidence> {
        let args = self.arguments()?;
        // The default local result path also works in a fresh checkout.
        std::fs::create_dir_all(python.root.join("private/out"))?;
        // The bench enforces the private-directory and no-overwrite guards too.
        firmware_files::guard(&self.output).map_err(io::Error::other)?;
        if self.output.exists() {
            return Err(io::Error::other(
                "That result folder already exists. Choose a new folder name.",
            ));
        }
        let mut command = python.command();
        command
            .args(args)
            .env("CARGO_NET_OFFLINE", "true")
            .env("CARGO_BUILD_JOBS", "16")
            .stdout(Stdio::null())
            .stderr(Stdio::null());
        #[cfg(unix)]
        {
            use std::os::unix::process::CommandExt;
            command.process_group(0);
        }
        let mut process = Process {
            child: command.spawn()?,
            finished: false,
        };
        let status = loop {
            if cancel.load(Ordering::Relaxed) {
                return Err(io::Error::new(
                    io::ErrorKind::Interrupted,
                    "Local comparison stopped. Its partial report stays in the result folder.",
                ));
            }
            if let Some(status) = process.child.try_wait()? {
                process.finished = true;
                break status;
            }
            std::thread::sleep(Duration::from_millis(100));
        };
        let mut evidence = Evidence::load(&self.output)?;
        if !status.success() && evidence.status == "pass" {
            evidence.status = "error — helper did not finish successfully".into();
        }
        Ok(evidence)
    }
}
#[derive(Clone)]
pub struct Evidence {
    pub folder: PathBuf,
    pub status: String,
    pub report: String,
    pub before: Option<PathBuf>,
    pub after: Option<PathBuf>,
}
impl Evidence {
    pub fn load(folder: &Path) -> io::Result<Self> {
        let bytes = firmware_files::read_limited(&folder.join("report.json"), 2 * 1024 * 1024)
            .map_err(io::Error::other)?;
        let json: serde_json::Value = serde_json::from_slice(&bytes)?;
        let status = json["status"].as_str().unwrap_or("incomplete").to_owned();
        let report = String::from_utf8(
            firmware_files::read_limited(&folder.join("report.md"), 2 * 1024 * 1024)
                .map_err(io::Error::other)?,
        )
        .map_err(io::Error::other)?;
        // Only the existing capture path for the documented first profile. We do
        // not execute report links or accept arbitrary paths supplied by its JSON.
        let pair = folder.join("pi400-ic7300/attempt-1");
        let captured = |side: &str| {
            json["runs"]
                .as_array()?
                .iter()
                .find(|r| r["profile"] == "pi400-ic7300" && r["attempt"] == 1)
                .filter(|r| r[side]["lcd"]["available"] == true)?;
            let p = pair.join(side).join("lcd.png");
            p.is_file().then_some(p)
        };
        Ok(Self {
            folder: folder.into(),
            status,
            report,
            before: captured("stock"),
            after: captured("modified"),
        })
    }
}
/// Read a screenshot through the same bounded, RGB capture model used by the LCD.
pub fn capture_frame(path: &Path) -> io::Result<crate::capture::Frame> {
    use image::ImageReader;
    let bytes = firmware_files::read_limited(path, 16 * 1024 * 1024).map_err(io::Error::other)?;
    let mut reader = ImageReader::new(io::Cursor::new(bytes)).with_guessed_format()?;
    let mut limits = image::Limits::default();
    limits.max_image_width = Some(4096);
    limits.max_image_height = Some(4096);
    limits.max_alloc = Some(64 * 1024 * 1024);
    reader.limits(limits);
    let rgb = reader.decode().map_err(io::Error::other)?.to_rgb8();
    let geometry = crate::image::Geometry {
        width: rgb.width() as usize,
        height: rgb.height() as usize,
        stride: rgb.width() as usize * 2,
    };
    geometry.byte_len()?;
    Ok(crate::capture::Frame {
        geometry,
        rgb: rgb.into_raw(),
    })
}

// Reap the helper and its build/QEMU children on cancellation or application exit.
// The Unix child owns its process group. Windows' built-in taskkill handles the
// corresponding process tree without a shell or a new runtime dependency.
struct Process {
    child: Child,
    finished: bool,
}
impl Drop for Process {
    fn drop(&mut self) {
        if self.finished {
            return;
        }
        #[cfg(unix)]
        unsafe {
            unsafe extern "C" {
                fn kill(pid: i32, signal: i32) -> i32;
            }
            kill(-(self.child.id() as i32), 9);
        }
        #[cfg(windows)]
        {
            use std::os::windows::process::CommandExt;
            let _ = std::process::Command::new("taskkill")
                .args(["/PID", &self.child.id().to_string(), "/T", "/F"])
                .creation_flags(0x08000000)
                .stdout(Stdio::null())
                .stderr(Stdio::null())
                .status();
        }
        let _ = self.child.kill();
        let _ = self.child.wait();
    }
}

#[cfg(all(test, unix))]
mod tests {
    use super::*;
    #[test]
    fn cancelled_process_is_terminated_and_reaped() {
        use std::os::unix::process::CommandExt;
        let child = std::process::Command::new("sleep")
            .arg("30")
            .process_group(0)
            .spawn()
            .unwrap();
        let pid = child.id() as i32;
        drop(Process {
            child,
            finished: false,
        });
        unsafe extern "C" {
            fn kill(pid: i32, signal: i32) -> i32;
        }
        assert_eq!(unsafe { kill(pid, 0) }, -1);
    }
}
