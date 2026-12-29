//! `cargo run --release -p icomfw --example import -- FILE.dat OUTDIR`
//!
//! Writes the images `icomfw::import` lays out from an official update
//! (`flash.bin`, and `fpga-flash.bin`, `sub-program.bin`, `sub-flash.bin`
//! where the radio has them) and prints what the file is. For checking the
//! layout against another builder; the emulator app does this itself.
use std::path::PathBuf;

fn main() -> Result<(), String> {
    let mut args = std::env::args_os().skip(1);
    let (Some(src), Some(out)) = (args.next(), args.next()) else {
        return Err("usage: import FILE.dat OUTDIR".into());
    };
    let raw = std::fs::read(&src).map_err(|e| format!("{}: {e}", PathBuf::from(&src).display()))?;
    let r = icomfw::import(&raw)?;
    let out = PathBuf::from(out);
    std::fs::create_dir_all(&out).map_err(|e| e.to_string())?;
    let i = &r.images;
    for (name, data) in [
        ("flash.bin", Some(&i.flash)),
        ("fpga-flash.bin", i.fpga_flash.as_ref()),
        ("sub-program.bin", i.sub_program.as_ref()),
        ("sub-flash.bin", i.sub_flash.as_ref()),
    ] {
        if let Some(data) = data {
            std::fs::write(out.join(name), data).map_err(|e| e.to_string())?;
        }
    }
    println!("{} {} {} md5 {} units {:?}", r.model.label(), r.version.as_deref().unwrap_or("?"),
        r.region.map_or("-".into(), String::from), r.md5, r.units);
    Ok(())
}
