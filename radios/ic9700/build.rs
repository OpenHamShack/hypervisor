use std::path::PathBuf;

// A worktree links private/ to the main checkout's (the images are never copied), and tools/dev
// mounts that target at its own path: so "inside private" is judged on private/'s resolved
// location, or every worktree build of a real-CPU feature would be refused as leaking an image.
fn private(root: &std::path::Path, sub: &str) -> PathBuf {
    let p = root.join("private").join(sub);
    p.canonicalize().unwrap_or(p)
}

fn main() {
    println!("cargo:rerun-if-env-changed=ICOM_SUBCPU_IMAGE");
    if std::env::var_os("CARGO_FEATURE_FPGA_REAL").is_some() {
        for (name, file, bytes) in [
            ("ICOM_NIOS_SYSTEM_IMAGE", "nios-system-runtime.bin", 0x28000),
            ("ICOM_NIOS_DSP_IMAGE", "nios-dsp-runtime.bin", 0x10000),
        ] {
            println!("cargo:rerun-if-env-changed={name}");
            let root = PathBuf::from(std::env::var_os("CARGO_MANIFEST_DIR").unwrap()).join("../..").canonicalize().unwrap();
            let path = std::env::var_os(name).map(PathBuf::from)
                .unwrap_or_else(|| root.join("private/ic9700").join(file));
            let path = path.canonicalize().expect("fpga-real requires the after-section-copy Nios runtime images; set ICOM_NIOS_SYSTEM_IMAGE / ICOM_NIOS_DSP_IMAGE to their paths");
            assert!(path.starts_with(private(&root, "")),
                "Nios runtime images must remain in private storage");
            assert_eq!(std::fs::metadata(&path).unwrap().len(), bytes, "wrong Nios runtime image length");
            println!("cargo:rerun-if-changed={}", path.display());
            println!("cargo:rustc-env={name}={}", path.display());
        }
    }
    if std::env::var_os("CARGO_FEATURE_FRONTCPU_REAL").is_some() {
        for (name, default, len) in [
            (
                "ICOM_FRONTCPU_IMAGE",
                "private/out/rl78cpu/front.bin",
                32768,
            ),
            (
                "ICOM_FRONTCPU_DATA_FLASH",
                "private/out/rl78cpu/data-flash.bin",
                4096,
            ),
        ] {
            println!("cargo:rerun-if-env-changed={name}");
            let root = PathBuf::from(std::env::var_os("CARGO_MANIFEST_DIR").unwrap())
                .join("../..")
                .canonicalize()
                .unwrap();
            let path = std::env::var_os(name)
                .map(PathBuf::from)
                .unwrap_or_else(|| root.join(default));
            let path=path.canonicalize().expect("frontcpu-real requires a 32768-byte front.bin and a 4096-byte data-flash.bin; set ICOM_FRONTCPU_IMAGE / ICOM_FRONTCPU_DATA_FLASH to their paths");
            assert!(
                path.starts_with(private(&root, "out")),
                "front images must remain private"
            );
            assert_eq!(std::fs::metadata(&path).unwrap().len(), len);
            println!("cargo:rerun-if-changed={}", path.display());
            println!("cargo:rustc-env={name}={}", path.display());
        }
    }
    if std::env::var_os("CARGO_FEATURE_SUBCPU_REAL").is_none() { return; }
    let root = PathBuf::from(std::env::var_os("CARGO_MANIFEST_DIR").unwrap()).join("../..").canonicalize().unwrap();
    let path = std::env::var_os("ICOM_SUBCPU_IMAGE").map(PathBuf::from)
        .unwrap_or_else(|| root.join("private/ic9700/subcpu.bin"));
    let path = path.canonicalize().expect("subcpu-real requires a 32 KiB STM32 sub-CPU image; set ICOM_SUBCPU_IMAGE to its path");
    assert!(path.starts_with(private(&root, "")),
        "sub CPU firmware must remain in private storage");
    assert_eq!(std::fs::metadata(&path).unwrap().len(), 32768, "expected a 32 KiB STM32 application");
    println!("cargo:rerun-if-changed={}", path.display());
    println!("cargo:rustc-env=ICOM_SUBCPU_IMAGE={}", path.display());
}
