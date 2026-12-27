use icom_hv_desktop::{
    client::Info,
    onboarding::{self, CheckKind, Link, SetupProbe, Step, Welcome},
    preferences::Preferences,
    theme::Appearance,
};
use std::{
    net::IpAddr,
    path::{Path, PathBuf},
};
fn info(radio: &str) -> Info {
    Info::parse(format!(
        "ok tag=fake-run radio={radio} lcd=2,2,4 build=fake-build"
    ))
    .unwrap()
}
#[test]
fn guided_steps_require_connection_radio_and_evidence() {
    let mut w = Welcome::default();
    assert_eq!(w.step, Step::Connect);
    for step in [Step::Pick, Step::Result] {
        w.navigate(step);
        assert_eq!(w.step, Step::Connect);
    }
    w.connecting("192.0.2.1".into());
    assert!(matches!(w.link, Link::Connecting(_)));
    w.connected(&info("picker"));
    assert_eq!(w.step, Step::Pick);
    assert!(w.can_open(Step::Try)); // The QEMU flow remains available offline.
    w.pick_started("ic7300".into());
    assert!(!w.can_open(Step::Try));
    // Routine info polls must not advance or discard an in-progress switch.
    w.connected(&info("picker"));
    assert_eq!(w.picking.as_deref(), Some("ic7300"));
    w.pick_finished(Err("try again".into()));
    assert_eq!(w.step, Step::Pick);
    assert!(w.pick_error.is_some());
    w.pick_started("ic7300".into());
    w.pick_finished(Ok(&info("ic7300")));
    assert_eq!(w.step, Step::Try);
    assert!(w.pick_error.is_none());
    w.bench_started();
    assert!(!w.has_result);
    w.bench_finished(false);
    assert_eq!(w.step, Step::Try);
    assert!(!w.can_open(Step::Result));
    w.bench_started();
    w.bench_finished(true); // Even a failed report can be inspected, never a claim of success.
    assert_eq!(w.step, Step::Result);
    w.disconnect();
    assert_eq!(w.step, Step::Connect);
    assert!(!w.can_open(Step::Pick));
    assert!(w.can_open(Step::Try));
    assert!(w.can_open(Step::Result)); // Local evidence survives a lost Pi.
    w.navigate(Step::Result);
    assert_eq!(w.step, Step::Result);
}
#[test]
fn reconnect_and_info_polls_preserve_the_users_place() {
    let mut w = Welcome::default();
    w.failed("fix the cable".into());
    assert!(matches!(w.link, Link::Failed(_)));
    w.connecting("192.0.2.2".into());
    w.connected(&info("ic705"));
    assert_eq!(w.step, Step::Pick);
    w.navigate(Step::Try);
    w.connected(&info("ic705"));
    assert_eq!(w.step, Step::Try);
    if let Link::Online { radio, build } = &w.link {
        assert_eq!(radio, "IC-705");
        assert_eq!(build, "fake-build");
    } else {
        panic!();
    }
    w.disconnect();
    assert!(w.picking.is_none());
}
#[test]
fn discovery_is_only_the_saved_ip_and_documented_defaults_without_duplicates() {
    let expected: Vec<IpAddr> = ["192.0.2.10", "192.168.1.144", "192.168.4.1"]
        .map(|s| s.parse().unwrap())
        .into();
    assert_eq!(onboarding::candidates("192.0.2.10"), expected);
    assert_eq!(onboarding::candidates("192.168.1.144").len(), 2);
    assert_eq!(
        onboarding::candidates("a-hostname.invalid"),
        onboarding::candidates("")
    );
    assert_eq!(
        onboarding::candidates("::1")[0],
        "::1".parse::<IpAddr>().unwrap()
    );
}
#[test]
fn recovery_messages_give_a_fix_without_echoing_peer_or_secret_text() {
    for detail in [
        "busy secret-123",
        "authentication failed secret-123",
        "Connection refused secret-123",
        "timed out secret-123",
        "bad reply secret-123",
    ] {
        let text = onboarding::connection_help(detail);
        assert!(!text.contains("secret-123"));
        assert!(text.contains("try") || text.contains("Try"));
    }
    assert!(onboarding::connection_help("busy").contains("another app"));
    assert!(onboarding::connection_help("auth failed").contains("shared token"));
}
struct Fake {
    python: bool,
    files: bool,
    audio: bool,
}
impl SetupProbe for Fake {
    fn python(&self) -> bool {
        self.python
    }
    fn firmware(&self, _: &Path) -> bool {
        self.files
    }
    fn audio(&self) -> bool {
        self.audio
    }
}
#[test]
fn setup_checks_report_every_failure_and_allow_an_explicit_none_source() {
    let p = Path::new("does-not-need-to-exist");
    let checks = onboarding::setup_checks(
        &Fake {
            python: false,
            files: false,
            audio: false,
        },
        p,
        false,
        None,
    );
    assert_eq!(checks.len(), 5);
    assert!(checks.iter().all(|c| !c.passed && !c.fix.is_empty()));
    let checks = onboarding::setup_checks(
        &Fake {
            python: true,
            files: true,
            audio: true,
        },
        p,
        true,
        Some("None"),
    );
    assert!(checks.iter().all(|c| c.passed));
    assert_eq!(checks[3].kind, CheckKind::Rf);
    assert_eq!(checks[3].summary, "None");
    let checks = onboarding::setup_checks(
        &Fake {
            python: true,
            files: false,
            audio: true,
        },
        p,
        true,
        None,
    );
    assert_eq!(
        checks.iter().map(|c| c.passed).collect::<Vec<_>>(),
        [true, false, true, false, true]
    );
}
struct Temp(PathBuf);
impl Temp {
    fn new(name: &str) -> Self {
        let dir =
            std::env::temp_dir().join(format!("desktop-stage1-{name}-{}", std::process::id()));
        std::fs::create_dir(&dir).unwrap();
        Self(dir)
    }
}
impl Drop for Temp {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}
#[test]
fn public_preferences_round_trip_and_default_safely_on_damage() {
    let t = Temp::new("preferences");
    let path = t.0.join("desktop.json");
    let mut p = Preferences::load(&path);
    assert!(p.show_welcome);
    assert!(!p.expert);
    assert_eq!(p.appearance, Appearance::System);
    p.last_pi = "192.0.2.10".into();
    p.show_welcome = false;
    p.expert = true;
    p.setup_seen = true;
    p.appearance = Appearance::Dark;
    p.private_dir = "/private/my permitted files".into();
    p.save(&path).unwrap();
    let saved = Preferences::load(&path);
    assert_eq!(saved.last_pi, p.last_pi);
    assert!(!saved.show_welcome && saved.setup_seen);
    assert!(saved.expert);
    assert_eq!(saved.appearance, Appearance::Dark);
    assert_eq!(saved.private_dir, p.private_dir);
    assert!(!std::fs::read_to_string(&path).unwrap().contains("token"));
    std::fs::write(
        &path,
        r#"{"last_pi":"username:secret@host","appearance":"alien"}"#,
    )
    .unwrap();
    let p = Preferences::load(&path);
    assert!(!p.expert); // Stage-1 preferences without this field migrate to Simple.
    assert!(p.last_pi.is_empty());
    assert!(p.show_welcome);
    assert_eq!(p.appearance, Appearance::System);
    std::fs::write(&path, "broken").unwrap();
    assert!(Preferences::load(&path).show_welcome);
}
#[test]
fn firmware_check_finds_only_the_selected_folder_and_direct_radio_folders() {
    let t = Temp::new("files");
    assert!(!onboarding::firmware_present(&t.0));
    std::fs::write(t.0.join("note.txt"), "not firmware").unwrap();
    assert!(!onboarding::firmware_present(&t.0));
    std::fs::create_dir(t.0.join("ic7300")).unwrap();
    std::fs::write(t.0.join("ic7300/7300_142.dat"), "synthetic").unwrap();
    assert!(onboarding::firmware_present(&t.0));
    assert_eq!(
        onboarding::first_mod_inputs(&t.0)[0],
        t.0.join("ic7300/7300_142.dat")
    );
}
#[test]
fn example_and_own_file_use_existing_bench_without_hardware_commands() {
    use icom_hv_desktop::first_mod::{Input, Run};
    let t = Temp::new("arguments");
    for f in ["stock.dat", "FLASH.bin", "eeprom.img", "my patch.patch"] {
        std::fs::write(t.0.join(f), "synthetic").unwrap();
    }
    let mut run = Run {
        stock: t.0.join("stock.dat"),
        baseline: t.0.join("FLASH.bin"),
        eeprom: t.0.join("eeprom.img"),
        output: t.0.join("new result"),
        input: Input::Example,
    };
    let args = run.arguments().unwrap();
    assert_eq!(args[0], "tools/fwmod_bench.py");
    assert!(args.contains(&"--flow".into()));
    assert!(args.contains(&"--require-lcd".into()));
    assert!(
        !args
            .iter()
            .any(|a| a.contains("board_run") || a.contains("ssh") || a == "--pi-images")
    );
    run.input = Input::Patch(t.0.join("my patch.patch"));
    let args = run.arguments().unwrap();
    assert!(args.contains(&"--patch".into()));
    assert!(!args.contains(&"--label".into()));
    assert!(args.contains(&t.0.join("my patch.patch").display().to_string()));
    run.input = Input::Firmware(t.0.join("stock.dat"));
    assert!(run.arguments().unwrap().contains(&"--image".into()));
    std::fs::remove_file(&run.baseline).unwrap();
    assert!(run.arguments().is_err());
}
#[test]
fn results_keep_failed_status_and_use_only_the_existing_checked_capture_path() {
    use icom_hv_desktop::{
        capture::{Frame, save_png},
        first_mod::{Evidence, capture_frame},
        image::Geometry,
    };
    let t = Temp::new("evidence");
    let pair = t.0.join("pi400-ic7300/attempt-1");
    for side in ["stock", "modified"] {
        std::fs::create_dir_all(pair.join(side)).unwrap();
        save_png(
            &pair.join(side).join("lcd.png"),
            &Frame::new(
                Geometry {
                    width: 2,
                    height: 2,
                    stride: 4,
                },
                vec![128; 12],
            )
            .unwrap(),
        )
        .unwrap();
    }
    std::fs::write(t.0.join("report.md"), "Synthetic failure report").unwrap();
    std::fs::write(t.0.join("report.json"),r#"{"status":"fail","runs":[{"profile":"pi400-ic7300","attempt":1,"stock":{"lcd":{"available":true,"png":"/untrusted.png"}},"modified":{"lcd":{"available":false}}}]}"#).unwrap();
    let e = Evidence::load(&t.0).unwrap();
    assert_eq!(e.status, "fail");
    assert_eq!(e.report, "Synthetic failure report");
    assert_eq!(e.before, Some(pair.join("stock/lcd.png")));
    assert!(e.after.is_none());
    let frame = capture_frame(e.before.as_ref().unwrap()).unwrap();
    assert_eq!(frame.rgb, vec![128; 12]);
    std::fs::remove_file(t.0.join("report.json")).unwrap();
    assert!(Evidence::load(&t.0).is_err());
}
