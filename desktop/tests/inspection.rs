use icom_hv_desktop::inspection::Tools;
use std::{
    fs,
    path::PathBuf,
    sync::atomic::{AtomicUsize, Ordering},
};

struct Fixture(PathBuf);
impl Fixture {
    fn new() -> Self {
        static NEXT: AtomicUsize = AtomicUsize::new(0);
        let root = std::env::temp_dir().join(format!(
            "fw-inspection-{}-{}",
            std::process::id(),
            NEXT.fetch_add(1, Ordering::Relaxed)
        ));
        fs::create_dir_all(root.join("tools")).unwrap();
        Self(root)
    }
    fn tools(&self) -> Tools {
        Tools {
            root: self.0.clone(),
            python: "python3".into(),
        }
    }
    fn fake(&self, fail_diff: bool, fail_check: bool) {
        for (name, fail) in [("fw_flashdiff", fail_diff), ("fw_safe", fail_check)] {
            fs::write(self.0.join("tools").join(name), format!(
                "import sys,json\nprint(json.dumps(sys.argv[1:]))\nprint('FAKE {name}')\nprint('diagnostic',file=sys.stderr)\nsys.exit({})\n", if fail {1} else {0}
            )).unwrap();
        }
    }
}
impl Drop for Fixture {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.0);
    }
}

#[test]
fn paths_are_arguments_and_the_candidate_is_checked_against_the_baseline() {
    let f = Fixture::new();
    f.fake(false, false);
    let a = PathBuf::from("stock with spaces.dat");
    let b = PathBuf::from("candidate 'quoted' $(no-shell).dat");
    let result = f.tools().inspect(&a, &b, "ic7300", false);
    assert!(result.passed);
    assert!(result.diff.contains("stock with spaces.dat"));
    assert!(result.checks.starts_with("[\"candidate 'quoted' $(no-shell).dat\", \"--baseline\", \"stock with spaces.dat\", \"--radio\", \"ic7300\"]"));
    assert!(result.diff.contains("diagnostic"));
}

#[test]
fn failures_and_missing_tools_never_receive_a_pass() {
    let f = Fixture::new();
    for (diff, check) in [(true, false), (false, true), (true, true)] {
        f.fake(diff, check);
        let result = f
            .tools()
            .inspect("a".as_ref(), "b".as_ref(), "ic705", false);
        assert!(!result.passed);
        assert!(result.diff.contains("FAKE fw_flashdiff"));
        assert!(result.checks.contains("FAKE fw_safe"));
    }
    fs::remove_file(f.0.join("tools/fw_safe")).unwrap();
    assert!(
        !f.tools()
            .inspect("a".as_ref(), "b".as_ref(), "ic9700", false)
            .passed
    );
    let mut tools = f.tools();
    tools.python = "nonexistent-inspection-python".into();
    let result = tools.inspect("a".as_ref(), "b".as_ref(), "ic7300", false);
    assert!(!result.passed);
    assert!(result.checks.contains("Inspection unavailable"));
}

#[test]
fn eeprom_comparison_is_explicit_and_does_not_run_a_flash_check() {
    let f = Fixture::new();
    f.fake(false, false);
    fs::remove_file(f.0.join("tools/fw_safe")).unwrap();
    let result = f
        .tools()
        .inspect("a.eep".as_ref(), "b.eep".as_ref(), "ic9700", true);
    assert!(result.diff.contains("--eeprom"));
    assert!(!result.passed);
    assert!(result.checks.contains("EEPROM comparison only"));
}
