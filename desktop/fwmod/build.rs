//! Embed every release table without a model/release list in the core.
use std::{
    env, fs,
    path::{Path, PathBuf},
};
fn collect(dir: &Path, out: &mut Vec<PathBuf>) {
    for entry in fs::read_dir(dir).unwrap() {
        let p = entry.unwrap().path();
        if p.is_dir() {
            collect(&p, out)
        } else if p.extension().is_some_and(|s| s == "json") {
            out.push(p)
        }
    }
}
fn main() {
    let root = PathBuf::from(env::var("CARGO_MANIFEST_DIR").unwrap()).join("data/radios");
    println!("cargo:rerun-if-changed={}", root.display());
    let mut files = Vec::new();
    // A public bring-your-own tree ships no bundled tables: tolerate the
    // directory being absent (or empty) instead of panicking in read_dir, and
    // emit an empty table list that data.rs iterates to an empty catalogue.
    if root.is_dir() {
        collect(&root, &mut files);
    }
    files.sort();
    let items = files
        .iter()
        .map(|p| format!("include_bytes!({:?}).as_slice()", p))
        .collect::<Vec<_>>()
        .join(",\n");
    fs::write(
        PathBuf::from(env::var("OUT_DIR").unwrap()).join("tables.rs"),
        format!("&[{items}] as &[&[u8]]"),
    )
    .unwrap();
}
