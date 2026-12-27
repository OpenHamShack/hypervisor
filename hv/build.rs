use std::process::Command;
fn main() {
    let dir = std::env::var("CARGO_MANIFEST_DIR").unwrap();
    println!("cargo:rustc-link-arg-bins=-T{dir}/link.ld");
    println!("cargo:rerun-if-env-changed=FW_TRY_UNCACHED_K");
    let uncached_k = std::env::var("FW_TRY_UNCACHED_K").unwrap_or_else(|_| "60".into());
    let uncached_k: u32 = uncached_k.parse().expect("FW_TRY_UNCACHED_K must be an integer 0..1000");
    assert!(uncached_k <= 1000, "FW_TRY_UNCACHED_K must be 0..1000 (0/1 disable)");
    std::fs::write(std::path::Path::new(&std::env::var("OUT_DIR").unwrap()).join("uncached_k.rs"),
                   format!("{uncached_k}u32")).unwrap();
    println!("cargo:rerun-if-changed=link.ld");
    println!("cargo:rerun-if-changed=src/boot.s");
    println!("cargo:rerun-if-changed=src/vectors.s");
    if std::env::var_os("CARGO_FEATURE_PIDEBUG").is_some() {
        let path = std::path::Path::new(&dir).join("../notes/firmware-symbols.tsv");
        println!("cargo:rerun-if-changed={}", path.display());
        let mut generated = String::from("const KNOWN_SYMBOLS: &[(&str, &str, u8, &str, u32)] = &[\n");
        for line in std::fs::read_to_string(path).unwrap().lines() {
            if line.is_empty() || line.starts_with('#') { continue; }
            let w: Vec<_> = line.split_whitespace().collect();
            assert_eq!(w.len(), 7);
            generated.push_str(&format!("({:?}, {:?}, {}, {:?}, {}),\n", w[0], w[1], w[2], w[4], w[5]));
        }
        generated.push_str("];\n");
        std::fs::write(std::path::Path::new(&std::env::var("OUT_DIR").unwrap()).join("known_symbols.rs"), generated).unwrap();
    }

    // observer-pi: the RAM observer image under test (private, never in
    // git). Unset or empty builds the same instrumentation with nothing to
    // install: the baseline run.
    if std::env::var_os("CARGO_FEATURE_OBSERVER_PI").is_some() {
        println!("cargo:rerun-if-env-changed=ICOM_HV_OBSERVER_IMAGE");
        let out = std::path::Path::new(&std::env::var("OUT_DIR").unwrap()).join("observer.bin");
        let image = match std::env::var("ICOM_HV_OBSERVER_IMAGE") {
            Ok(p) if !p.is_empty() => {
                // Relative to the checkout: tools/dev builds in a container
                // that sees the checkout, not the host's home.
                let p = std::path::Path::new(&std::env::var("CARGO_MANIFEST_DIR").unwrap()).join("..").join(p);
                println!("cargo:rerun-if-changed={}", p.display());
                std::fs::read(&p).expect("ICOM_HV_OBSERVER_IMAGE")
            }
            _ => Vec::new(),
        };
        assert!(image.len() <= 0x4ff0, "observer image larger than its 20 KiB text allocation");
        std::fs::write(out, image).unwrap();
    }
    println!("cargo:rerun-if-env-changed=IHV_BUILD_ID");
    for p in [
        "src",
        "../crates/cardstore/src",
        "../crates/rza1/src",
        "../host/net/src",
        "../.git/HEAD",
        "../.git/index",
        "../.git/refs",
    ] {
        println!("cargo:rerun-if-changed={p}");
    }
    let id = std::env::var("IHV_BUILD_ID").unwrap_or_else(|_| {
        Command::new("git")
            .args(["describe", "--always", "--dirty", "--abbrev=12"])
            .output()
            .ok()
            .filter(|o| o.status.success())
            .and_then(|o| String::from_utf8(o.stdout).ok())
            .unwrap_or_else(|| "unknown".into())
            .trim()
            .into()
    });
    assert!(
        !id.is_empty() && id.len() <= 64 && id.bytes().all(|b| (0x21..0x7f).contains(&b)),
        "IHV_BUILD_ID must be 1..64 printable ASCII bytes without spaces"
    );
    println!("cargo:rustc-env=IHV_BUILD_ID={id}");
    let mut features: Vec<_> = std::env::vars()
        .filter(|(k, _)| k.starts_with("CARGO_FEATURE_"))
        .map(|(k, _)| k)
        .collect();
    features.push(format!("opt={}", std::env::var("OPT_LEVEL").unwrap()));
    features.push(format!("uncached_k={uncached_k}"));
    features.sort();
    let mut hash = 0xcbf29ce484222325u64;
    for b in features.join(",").bytes() {
        hash = (hash ^ b as u64).wrapping_mul(0x100000001b3);
    }
    println!("cargo:rustc-env=IHV_BOOT_PROFILE={hash:016x}");
}
