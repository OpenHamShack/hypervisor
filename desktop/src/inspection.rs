//! Local inspection subprocesses share the CLI's rules and never use the board client.
use std::{
    ffi::{OsStr, OsString},
    path::{Path, PathBuf},
    process::{Command, Output},
};

#[derive(Debug)]
pub struct Inspection {
    pub diff: String,
    pub checks: String,
    pub passed: bool,
}

pub struct Tools {
    pub root: PathBuf,
    pub python: OsString,
}

impl Default for Tools {
    fn default() -> Self {
        Self {
            root: std::env::var_os("ICOM_HV_ROOT")
                .map(PathBuf::from)
                .unwrap_or_else(|| {
                    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
                        .parent()
                        .unwrap()
                        .into()
                }),
            python: std::env::var_os("ICOM_HV_PYTHON")
                .unwrap_or_else(|| if cfg!(windows) { "python" } else { "python3" }.into()),
        }
    }
}

fn output(result: std::io::Result<Output>) -> (bool, String) {
    match result {
        Ok(result) => {
            let ok = result.status.success();
            let mut text = String::from_utf8_lossy(&result.stdout).into_owned();
            text.push_str(&String::from_utf8_lossy(&result.stderr));
            if !ok {
                text.insert_str(0, &format!("Tool failed ({}).\n", result.status));
            }
            if text.is_empty() {
                return (false, "Tool returned no inspection results".into());
            }
            (ok, text)
        }
        Err(e) => (false, format!("Inspection unavailable: {e}")),
    }
}

impl Tools {
    fn run(&self, tool: &str, args: &[&OsStr]) -> (bool, String) {
        output(
            Command::new(&self.python)
                .arg(self.root.join("tools").join(tool))
                .args(args)
                .output(),
        )
    }

    /// A is explicitly the trusted baseline; B is the candidate. Paths are
    /// individual arguments, never shell commands, including unusual filenames.
    pub fn inspect(&self, a: &Path, b: &Path, radio: &str, eeprom: bool) -> Inspection {
        let mut args = vec![
            a.as_os_str(),
            b.as_os_str(),
            OsStr::new("--radio"),
            OsStr::new(radio),
        ];
        if eeprom {
            args.push(OsStr::new("--eeprom"));
        }
        let (diff_ok, diff) = self.run("fw_flashdiff", &args);
        if eeprom {
            return Inspection {
                diff,
                checks: "EEPROM comparison only. Flash safety checks require flash/.dat images; EEPROM changes have no safety approval.".into(),
                passed: false,
            };
        }
        let (check_ok, checks) = self.run(
            "fw_safe",
            &[
                b.as_os_str(),
                OsStr::new("--baseline"),
                a.as_os_str(),
                OsStr::new("--radio"),
                OsStr::new(radio),
            ],
        );
        Inspection {
            diff,
            checks,
            passed: diff_ok && check_ok,
        }
    }
}
