//! Export reviewed receive-only synthetic I/Q; no sockets or firmware input.
#[path = "../tests/support/dv.rs"]
mod dv;
use std::{fs, io::Write, path::Path};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let out = std::env::args_os()
        .nth(1)
        .ok_or("usage: dv_fixture private/out/NAME")?;
    let repo = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../..")
        .canonicalize()?;
    let private = repo.join("private/out");
    fs::create_dir_all(&private)?;
    let out = Path::new(&out);
    // Reject escapes through .. or symlinks before creating any artifacts.
    let parent = out.parent().ok_or("missing parent")?.canonicalize()?;
    if !parent.starts_with(private.canonicalize()?) || out.file_name().is_none() {
        return Err("output must be below this checkout's private/out/".into());
    }
    fs::create_dir(out)?;
    for (name, loss) in [("clean", false), ("loss", true)] {
        let iq = dv::fixture::acceptance_iq(loss);
        let mut data = fs::File::create(out.join(format!("{name}.sigmf-data")))?;
        for sample in &iq {
            for value in sample {
                data.write_all(&(*value as i16).to_le_bytes())?;
            }
        }
        let mut wire = fs::File::create(out.join(format!("{name}.rf")))?;
        for frame in dv::wire(&iq) {
            wire.write_all(&frame)?;
        }
        // .rf deliberately has no O: the harness tests clean end before O,
        // and independently tests disconnect or stale-RF loss for the cut.
        let header = dv::fixture::acceptance_header(loss);
        let message = if loss {
            dv::fixture::LOSS_MESSAGE
        } else {
            dv::fixture::MESSAGE
        };
        fs::write(
            out.join(format!("{name}.sigmf-meta")),
            format!(
                "{{\"global\":{{\"core:datatype\":\"ci16_le\",\"core:sample_rate\":48000,\"core:version\":\"1.2.0\",\"core:description\":\"Synthetic D-STAR RX only, BT=0.5, opaque AMBE placeholders\"}},\"captures\":[{{\"core:sample_start\":0,\"core:frequency\":145500000}}],\"annotations\":[{{\"core:sample_start\":0,\"core:sample_count\":{},\"core:comment\":\"{}; {}; {}\"}}]}}\n",
                iq.len(),
                std::str::from_utf8(&header[27..39])?,
                std::str::from_utf8(message)?,
                if loss {
                    "carrier cut mid-frame; no end pattern"
                } else {
                    "clean end pattern"
                }
            ),
        )?;
    }
    println!("synthetic receive fixtures: {}", out.display());
    Ok(())
}
