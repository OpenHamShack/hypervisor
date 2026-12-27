//! Private reset-to-input UART capture. Build with frontcpu-real; image paths
//! and E1.50 hash are checked by build.rs. Trace bytes never enter the repo.
use ic9700::frontpanel::{Config, FrontPanel};
use std::{fs, io::Write, path::PathBuf};
#[cfg(feature = "regcat")]
#[path = "common/regcat_sink.rs"]
mod regcat_sink;
/// REGCAT_DIR (feature regcat): every front SFR access to a private
/// capture, marked at each stimulus below (tools/regcat.py).
#[cfg(feature = "regcat")]
fn mark(now: u64, label: &str) {
    regcat_sink::NOW.store(now, std::sync::atomic::Ordering::Relaxed);
    regcat_sink::mark(label);
}
#[cfg(not(feature = "regcat"))]
fn mark(_: u64, _: &str) {}
fn main() {
    #[cfg(feature = "regcat")]
    let regcat = std::env::var_os("REGCAT_DIR").map(|d| regcat_sink::start(std::path::Path::new(&d)).unwrap());
    let root = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../..")
        .canonicalize()
        .unwrap();
    let out = std::env::args()
        .nth(1)
        .map(PathBuf::from)
        .unwrap_or_else(|| root.join("private/out/rl78cpu/probe"));
    fs::create_dir_all(&out).unwrap();
    let out = out.canonicalize().unwrap();
    assert!(
        // Canonical on both sides: worktrees symlink private/ to the main checkout's.
        out.starts_with(root.join("private/out").canonicalize().unwrap()),
        "captures must stay in private/out/"
    );
    let mut trace = fs::File::create(out.join("wire.jsonl")).unwrap();
    let mut f = FrontPanel::new(Config::default());
    let mut count = 0;
    for ms in 0..=650 {
        let now = ms * 1_000_000;
        #[cfg(feature = "regcat")]
        regcat_sink::NOW.store(now, std::sync::atomic::Ordering::Relaxed);
        if let Some(label) = match ms { 50 => Some("main-hello"), 100 => Some("idle"), 150 => Some("key-down"),
            200 => Some("key-up"), 250 => Some("dial"), 300 => Some("touch"), 500 => Some("touch-release"), _ => None } {
            mark(now, label);
        }
        match ms {
            50 => {
                for b in [0xfe, 0xf0, 0xfd] {
                    f.cpu_write(now, b);
                }
            }
            150 => f.key(now, 0x0d, 3, true),
            200 => f.key(now, 0x0d, 3, false),
            250 => f.knob(now, 0x18, 1),
            300 => f.touch(now, Some((200, 100))),
            500 => f.touch(now, None),
            _ => {}
        }
        f.step(now);
        assert!(
            !f.failed(),
            "front fault {:?}, bus {:?}",
            f.machine.cpu.fault,
            f.machine.hw.bad_access
        );
        let mut wire = vec![];
        while let Some(b) = f.take_byte(now) {
            wire.push(b);
            count += 1;
        }
        if !wire.is_empty() {
            writeln!(
                trace,
                "{{\"ns\":{now},\"pc\":{},\"wire\":{wire:?}}}",
                f.machine.cpu.pc
            )
            .unwrap();
        }
    }
    #[cfg(feature = "regcat")]
    if regcat.is_some() { regcat_sink::finish(); }
    fs::write(out.join("summary.json"),format!("{{\"instructions\":{},\"wire_bytes\":{count},\"report\":{:?},\"fault\":null,\"unmapped\":null}}\n",f.machine.cpu.instructions,f.report())).unwrap();
    println!(
        "PASS: stock front boot and input capture, {} instructions, {count} UART bytes",
        f.machine.cpu.instructions
    );
}
