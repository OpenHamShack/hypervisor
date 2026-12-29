//! Deflates the unbranded radio bodies (assets/<radio>-plain.ihvm) for
//! src/panel/source.rs to compile in.
//!
//! The four bodies are about 24 MB as files and deflate to about 5.6: most
//! of a model is RGB565 texels of near-uniform plastic and f32 vertices on
//! a millimetre grid. Compressed here rather than in tools/asset, so the
//! checked-in .ihvm stays the one format everything else reads (the Pi,
//! tools/asset/preview.py, a user's own model file), and nothing has to be
//! kept in step by hand: change an asset and the next build deflates it.
//!
//! Each blob is framed as `IHVMZ001`, the model's length (u32 LE), then a
//! zlib stream. The magic is so tools/package_emulator.sh can still find
//! every model inside a published binary, inflate it, and refuse one that
//! is not an unbranded body; the length lets the loader bound the inflate.
use std::path::PathBuf;

const RADIOS: [&str; 4] = ["ic705", "ic7300", "ic9700", "ic7610"];

fn main() {
    let out = PathBuf::from(std::env::var_os("OUT_DIR").unwrap());
    let assets = PathBuf::from(std::env::var_os("CARGO_MANIFEST_DIR").unwrap()).join("assets");
    for radio in RADIOS {
        // Only the bodies this build compiles in: a build without the
        // bundled-<radio> features neither needs nor reads the files.
        if std::env::var_os(format!("CARGO_FEATURE_BUNDLED_{}", radio.to_uppercase())).is_none() {
            continue;
        }
        let src = assets.join(format!("{radio}-plain.ihvm"));
        println!("cargo::rerun-if-changed={}", src.display());
        let model = std::fs::read(&src).unwrap_or_else(|e| panic!("{}: {e}", src.display()));
        // Level 6, not 9/10: within 1% of the size, and a build script is
        // built unoptimised, where the best level takes many seconds a
        // model on every asset change.
        let packed = miniz_oxide::deflate::compress_to_vec_zlib(&model, 6);
        let mut blob = Vec::with_capacity(packed.len() + 12);
        blob.extend_from_slice(b"IHVMZ001");
        blob.extend_from_slice(&u32::try_from(model.len()).unwrap().to_le_bytes());
        blob.extend_from_slice(&packed);
        std::fs::write(out.join(format!("{radio}-plain.ihvmz")), blob).unwrap();
    }
}
