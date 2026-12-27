//! Local-only firmware publication. Files never go into tracked repository paths.
use crate::image::crc32;
use fwmod::{Artifact, Code, Result, err, json};
use std::{
    fs::{self, OpenOptions},
    io::{Read, Write},
    path::{Path, PathBuf},
};
fn io(e: std::io::Error) -> fwmod::Error {
    err(Code::E_PARAMETER, e.to_string())
}
pub fn read_limited(path: &Path, limit: usize) -> Result<Vec<u8>> {
    let mut b = Vec::new();
    fs::File::open(path)
        .map_err(io)?
        .take(limit as u64 + 1)
        .read_to_end(&mut b)
        .map_err(io)?;
    if b.len() > limit {
        return Err(err(Code::E_BOUNDS, "input exceeds size limit"));
    }
    Ok(b)
}
pub use fwmod::storage::guard;
fn publish(files: Vec<(PathBuf, Vec<u8>)>) -> Result<()> {
    let mut checked = Vec::new();
    for (path, bytes) in files {
        checked.push((guard(&path)?, bytes))
    }
    let mut created = Vec::new();
    let result = (|| {
        for (path, bytes) in checked {
            let mut f = OpenOptions::new()
                .write(true)
                .create_new(true)
                .open(&path)
                .map_err(io)?;
            created.push(path);
            f.write_all(&bytes).map_err(io)?;
            f.sync_all().map_err(io)?;
        }
        Ok(())
    })();
    if result.is_err() {
        for p in created {
            let _ = fs::remove_file(p);
        }
    }
    result
}
pub fn save(path: &Path, a: &Artifact) -> Result<()> {
    if path
        .extension()
        .is_none_or(|x| !x.eq_ignore_ascii_case("dat"))
    {
        return Err(err(
            Code::E_OUTPUT_PATH,
            "firmware destination must end in .dat",
        ));
    }
    // Publish data last: an interrupted write has no apparently complete update file.
    publish(vec![
        (
            path.with_extension("json"),
            json::pretty(&a.manifest).into_bytes(),
        ),
        (path.with_extension("diff"), a.diff.as_bytes().to_vec()),
        (path.to_path_buf(), a.bytes.clone()),
    ])
}
pub fn save_stock(path: &Path, stock: &[u8]) -> Result<()> {
    if path
        .extension()
        .is_none_or(|x| !x.eq_ignore_ascii_case("dat"))
    {
        return Err(err(
            Code::E_OUTPUT_PATH,
            "stock destination must end in .dat",
        ));
    }
    publish(vec![(path.to_path_buf(), stock.to_vec())])
}
pub fn save_sd(root: &Path, folder: &str, name: &str, a: &Artifact) -> Result<PathBuf> {
    component(folder)?;
    component(name)?;
    let dir = root.join(folder);
    safe_directory(&dir)?;
    let path = dir.join(name);
    save(&path, a)?;
    Ok(path)
}
fn component(s: &str) -> Result<()> {
    if s.is_empty() || s.contains(['/', '\\', ':']) || s == "." || s == ".." {
        return Err(err(Code::E_OUTPUT_PATH, "invalid media name"));
    }
    Ok(())
}
fn safe_directory(dir: &Path) -> Result<()> {
    // Guard even when the directory does not exist yet, before creating anything.
    if !dir.exists() {
        let probe = dir
            .parent()
            .unwrap_or(Path::new("."))
            .join(".fwmod-output-probe");
        guard(&probe)?;
        fs::create_dir(dir).map_err(io)?;
    }
    guard(&dir.join(".fwmod-output-probe"))?;
    Ok(())
}
const CODE_SLOT: usize = 1 << 20;
const IMAGE_MAX: usize = 0x1000000 - 0x80000 - (1 << 20);
fn u32at(b: &[u8], p: usize) -> Result<usize> {
    fwmod::codec::word(b, p)
}
fn record(tag: &[u8; 4], data: &[u8]) -> Vec<u8> {
    let mut b = b"IHVX".to_vec();
    b.extend_from_slice(&(data.len() as u32).to_le_bytes());
    b.extend_from_slice(&crc32(data).to_le_bytes());
    b.extend_from_slice(tag);
    b.extend_from_slice(data);
    b.resize(b.len().next_multiple_of(16), 0);
    b
}
/// IHVF/IHVZ is the documented Pi image protocol, independent of the radio.
/// The per-radio hook supplies the flash payload and loader compatibility bytes.
pub fn pi_image(
    template: &[u8],
    flash: &[u8],
    loader_len: usize,
    flash_address: usize,
    tag: &str,
) -> Result<Vec<u8>> {
    if template.len() > IMAGE_MAX || template.len() < CODE_SLOT + 32 {
        return Err(err(Code::E_BOUNDS, "Pi template size invalid"));
    }
    let n = u32at(template, CODE_SLOT + 4)?;
    let end = (CODE_SLOT + 16)
        .checked_add(n)
        .ok_or_else(|| err(Code::E_BOUNDS, "Pi payload overflow"))?;
    let data = template
        .get(CODE_SLOT + 16..end)
        .ok_or_else(|| err(Code::E_BOUNDS, "truncated Pi payload"))?;
    if crc32(data) as usize != u32at(template, CODE_SLOT + 8)?
        || flash_address != u32at(template, CODE_SLOT + 12)?
    {
        return Err(err(
            Code::E_EXPECT_MISMATCH,
            "Pi template payload CRC or flash address mismatch",
        ));
    }
    let old = match template.get(CODE_SLOT..CODE_SLOT + 4) {
        Some(b"IHVF") => data.to_vec(),
        Some(b"IHVZ") => miniz_oxide::inflate::decompress_to_vec_zlib_with_limit(data, 64 << 20)
            .map_err(|_| err(Code::E_RECIPE, "Pi template zlib payload invalid"))?,
        _ => return Err(err(Code::E_RECIPE, "Pi template has no firmware payload")),
    };
    if loader_len == 0
        || flash.get(..loader_len).is_none()
        || old.get(..loader_len) != flash.get(..loader_len)
    {
        return Err(err(
            Code::E_WRONG_RADIO,
            "Pi template base loader differs from the supplied stock; choose an image for this radio/release",
        ));
    }
    let mut out = template[..CODE_SLOT].to_vec();
    out.extend_from_slice(b"IHVF");
    out.extend_from_slice(&(flash.len() as u32).to_le_bytes());
    out.extend_from_slice(&crc32(flash).to_le_bytes());
    out.extend_from_slice(&(flash_address as u32).to_le_bytes());
    out.extend_from_slice(flash);
    out.resize(out.len().next_multiple_of(16), 0);
    let mut pos = end.next_multiple_of(16);
    let mut stopped = false;
    while pos < template.len() {
        let hdr = template
            .get(pos..pos + 16)
            .ok_or_else(|| err(Code::E_RECIPE, "truncated Pi record"))?;
        if &hdr[..4] != b"IHVX" {
            return Err(err(Code::E_RECIPE, "Pi record magic invalid"));
        }
        let size = u32at(hdr, 4)?;
        let end = pos
            .checked_add(16)
            .and_then(|n| n.checked_add(size))
            .ok_or_else(|| err(Code::E_BOUNDS, "record overflow"))?;
        let payload = template
            .get(pos + 16..end)
            .ok_or_else(|| err(Code::E_RECIPE, "truncated Pi record payload"))?;
        if crc32(payload) as usize != u32at(hdr, 8)? {
            return Err(err(Code::E_EXPECT_MISMATCH, "Pi record CRC mismatch"));
        }
        let kind = &hdr[12..16];
        if kind == b"STOP" {
            if size != 0 || end != template.len() {
                return Err(err(Code::E_RECIPE, "Pi STOP record invalid"));
            }
            stopped = true;
            break;
        }
        let next = end.next_multiple_of(16);
        if !matches!(kind, b"FDUP" | b"SESS" | b"RUNS") {
            out.extend_from_slice(
                template
                    .get(pos..next)
                    .ok_or_else(|| err(Code::E_RECIPE, "record padding absent"))?,
            )
        }
        pos = next;
    }
    if !stopped {
        return Err(err(Code::E_RECIPE, "Pi template has no STOP record"));
    }
    out.extend(record(b"RUNS", &0u64.to_le_bytes()));
    out.extend(record(b"SESS", tag.as_bytes()));
    out.extend(record(b"STOP", &[]));
    if out.len() > IMAGE_MAX {
        return Err(err(Code::E_BUDGET, "Pi image exceeds installer limit"));
    }
    Ok(out)
}
pub fn save_usb(root: &Path, name: &str, image: &[u8], a: &Artifact) -> Result<PathBuf> {
    component(name)?;
    let dir = root.join("ICOMHV");
    safe_directory(&dir)?;
    let path = dir.join(format!("{name}.img"));
    let crc = format!("IHV1 {} {:08x} 0\n", image.len(), crc32(image));
    publish(vec![
        (
            path.with_extension("json"),
            json::pretty(&a.manifest).into_bytes(),
        ),
        (path.clone(), image.to_vec()),
        (path.with_extension("img.crc"), crc.into_bytes()),
    ])?;
    Ok(path)
}
