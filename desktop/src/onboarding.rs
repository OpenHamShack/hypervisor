//! Guided navigation and setup checks, independent of egui and transport.
use crate::{client::Info, radio};
use std::{
    net::IpAddr,
    path::{Path, PathBuf},
};

// notes/desktop.md and notes/wifi.md (recovery access point). No discovery scan.
pub const DEFAULT_PIS: [&str; 2] = ["192.168.1.144", "192.168.4.1"];
pub fn candidates(last: &str) -> Vec<IpAddr> {
    let mut out = Vec::new();
    for s in std::iter::once(last).chain(DEFAULT_PIS) {
        if let Ok(ip) = s.parse() {
            if !out.contains(&ip) {
                out.push(ip);
            }
        }
    }
    out
}
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Step {
    #[default]
    Connect,
    Pick,
    Try,
    Result,
}
impl Step {
    pub const ALL: [Self; 4] = [Self::Connect, Self::Pick, Self::Try, Self::Result];
    pub fn title(self) -> &'static str {
        match self {
            Self::Connect => "Connect to Pi",
            Self::Pick => "Pick a radio",
            Self::Try => "Try a mod",
            Self::Result => "See the result",
        }
    }
}
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub enum Link {
    #[default]
    Offline,
    Connecting(String),
    Online {
        radio: String,
        build: String,
    },
    Failed(String),
}
#[derive(Default)]
pub struct Welcome {
    pub step: Step,
    pub link: Link,
    pub picking: Option<String>,
    pub pick_error: Option<String>,
    pub bench_running: bool,
    pub has_result: bool,
}
impl Welcome {
    pub fn can_open(&self, step: Step) -> bool {
        match step {
            Step::Connect => true,
            Step::Pick => matches!(self.link, Link::Online { .. }),
            Step::Try => self.picking.is_none(), // The local QEMU example needs no Pi.
            Step::Result => self.has_result,
        }
    }
    pub fn navigate(&mut self, step: Step) {
        if self.can_open(step) {
            self.step = step;
        }
    }
    pub fn connecting(&mut self, address: String) {
        self.link = Link::Connecting(address);
    }
    pub fn connected(&mut self, info: &Info) {
        let first = !matches!(self.link, Link::Online { .. });
        self.link = Link::Online {
            radio: display_radio(&radio::name(info)),
            build: firmware_build(info),
        };
        if first && self.step == Step::Connect {
            self.step = Step::Pick;
        }
    }
    pub fn failed(&mut self, message: String) {
        self.link = Link::Failed(message);
        self.picking = None;
        self.step = Step::Connect;
    }
    pub fn disconnect(&mut self) {
        self.link = Link::Offline;
        self.picking = None;
        self.pick_error = None;
        self.step = Step::Connect;
    }
    pub fn pick_started(&mut self, name: String) {
        self.step = Step::Pick;
        self.picking = Some(name);
        self.pick_error = None;
    }
    pub fn pick_finished(&mut self, result: Result<&Info, String>) {
        self.picking = None;
        match result {
            Ok(info) => {
                self.connected(info);
                self.step = Step::Try;
                self.pick_error = None;
            }
            Err(e) => {
                self.pick_error = Some(e);
                self.step = Step::Pick;
            }
        }
    }
    pub fn bench_started(&mut self) {
        self.bench_running = true;
        self.has_result = false;
    }
    /// Failed/incomplete reports are evidence too; never turn their presence into a pass.
    pub fn bench_finished(&mut self, report_available: bool) {
        self.bench_running = false;
        self.has_result = report_available;
        if report_available {
            self.step = Step::Result;
        }
    }
}
pub fn display_radio(name: &str) -> String {
    if name == "picker" {
        "Radio picker".into()
    } else if let Some(n) = name.strip_prefix("ic") {
        format!("IC-{n}")
    } else {
        name.to_owned()
    }
}
pub fn firmware_build(info: &Info) -> String {
    info.raw
        .split_ascii_whitespace()
        .find_map(|w| {
            w.strip_prefix("build=")
                .or_else(|| w.strip_prefix("version="))
        })
        .map(str::to_owned)
        .unwrap_or_else(|| format!("Run {} · build not reported", info.tag))
}
/// No peer text is returned: an old peer can echo a secret in its error line.
pub fn connection_help(message: &str) -> String {
    let s = message.to_ascii_lowercase();
    if s.contains("auth") || s.contains("pin") || s.contains("token") || s.contains("denied") {
        "The Pi needs a valid connection token. Open Connection details, enter its shared token and try again. If access was rate limited, wait a minute.".into()
    } else if s.contains("busy") || s.contains("another client") || s.contains("in use") {
        "The Pi answered but another app is connected to it. Close the other app or disconnect it, then try again.".into()
    } else if s.contains("refused") {
        "The Pi is not accepting connections. Close any other connected app, check that icom-hv has started on the Pi, then try again.".into()
    } else if s.contains("timed out")
        || s.contains("timeout")
        || s.contains("unreachable")
        || s.contains("no route")
    {
        "The Pi did not answer. Check its power, cable or Wi-Fi and the Pi address. Join the Pi's recovery Wi-Fi if needed, then try Find my Pi.".into()
    } else if s.contains("closed")
        || s.contains("reset")
        || s.contains("eof")
        || s.contains("reply line")
    {
        "The Pi closed the connection. Close any other connected app, check the shared token and try again.".into()
    } else {
        "The Pi's reply could not be read. Check the shared token, close any other connected app and try again. If this continues, check that the Pi and desktop builds match.".into()
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CheckKind {
    Python,
    Firmware,
    Pi,
    Rf,
    Audio,
}
#[derive(Clone, Debug)]
pub struct Check {
    pub kind: CheckKind,
    pub title: &'static str,
    pub passed: bool,
    pub summary: String,
    pub fix: String,
}
pub trait SetupProbe {
    fn python(&self) -> bool;
    fn firmware(&self, dir: &Path) -> bool;
    fn audio(&self) -> bool;
}
pub struct LocalProbe {
    pub python: crate::python::Python,
}
impl SetupProbe for LocalProbe {
    fn python(&self) -> bool {
        let p = Path::new(&self.python.executable);
        p.is_file()
            && p.parent()
                .and_then(Path::parent)
                .is_some_and(|p| p.join("pyvenv.cfg").is_file())
            && self.python.root.join("tools/fwmod_bench.py").is_file()
    }
    fn firmware(&self, dir: &Path) -> bool {
        firmware_present(dir)
    }
    fn audio(&self) -> bool {
        // Open/close the default output without playing samples or connecting a stream.
        speaker_output::Output::open("default").is_ok()
    }
}
/// Bounded inspection of the chosen folder and its immediate radio folders.
/// File presence is not firmware validation; the existing engines do that on use.
pub fn firmware_present(dir: &Path) -> bool {
    if !dir.is_dir() || dir.as_os_str().is_empty() {
        return false;
    }
    let has = |p: &Path| {
        std::fs::read_dir(p).is_ok_and(|rows| {
            rows.take(512).flatten().any(|e| {
                let p = e.path();
                p.is_file()
                    && (p.extension().is_some_and(|s| {
                        ["dat", "bin", "img", "zip"]
                            .iter()
                            .any(|x| s.eq_ignore_ascii_case(x))
                    }))
            })
        })
    };
    has(dir) || crate::rf::RADIOS.iter().any(|r| has(&dir.join(r)))
}
pub fn setup_checks(
    probe: &impl SetupProbe,
    private_dir: &Path,
    pi: bool,
    rf: Option<&str>,
) -> Vec<Check> {
    vec![
        Check { kind: CheckKind::Python, title: "Python helpers", passed: probe.python(), summary: "Virtual environment and helper checkout".into(),
            fix: "Choose the checkout's .venv/bin/python3 (Windows: .venv/Scripts/python.exe), or set ICOM_HV_PYTHON to your prepared environment. Set ICOM_HV_TOOLS to the icom-hv checkout. No packages are downloaded here.".into() },
        Check { kind: CheckKind::Firmware, title: "Your firmware files", passed: probe.firmware(private_dir), summary: "Files in your private folder (validated when opened)".into(),
            fix: "Enter a private folder containing your permitted firmware copy. The first example needs 7300_142.dat, matching FLASH.bin and a working eeprom.img. These may be in separate folders; choose each in Try a mod.".into() },
        Check { kind: CheckKind::Pi, title: "Pi connection", passed: pi, summary: if pi {"Pi answered"} else {"Not connected"}.into(),
            fix: "Use Connect to Pi or Find my Pi in Welcome. Check power and the cable or Wi-Fi, then enter the address shown by the Pi.".into() },
        Check { kind: CheckKind::Rf, title: "Receive source", passed: rf.is_some(), summary: rf.unwrap_or("Not checked — connect to Pi").into(),
            fix: "Connect, choose a radio, then open Receive source in the full console. Choose KiwiSDR, a recording, or None. None is fine for a display-text mod.".into() },
        Check { kind: CheckKind::Audio, title: "Audio output", passed: probe.audio(), summary: "System default output opens (no sound played)".into(),
            fix: "Select an output in your computer's sound settings. In the full console, use Audio > Refresh outputs to choose another device. Audio is optional for a display-text mod.".into() },
    ]
}
pub fn first_mod_inputs(dir: &Path) -> [PathBuf; 3] {
    let stock = [dir.join("7300_142.dat"), dir.join("ic7300/7300_142.dat")]
        .into_iter()
        .find(|p| p.is_file())
        .unwrap_or_else(|| dir.join("7300_142.dat"));
    [stock, dir.join("FLASH.bin"), dir.join("eeprom.img")]
}
