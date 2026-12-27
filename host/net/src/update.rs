//! Signed, bounded updates. No network or device side effects in the parser.
use crate::{cardinstall, radios};
use alloc::{format, string::String, vec::Vec};
use ed25519_dalek::{Signature, VerifyingKey};
use fatfs::BlockDevice;
use sha2::{Digest, Sha256};

pub type Result<T> = core::result::Result<T, &'static str>;
pub const MANIFEST_MAX: usize = 32 + 5 * 80 + 64;
pub const NAMES: [&str; 5] = ["picker", "ic7300", "ic9700", "ic705", "ic7610"];
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Entry {
    pub id: usize,
    pub generation: u64,
    pub version: String,
    pub len: usize,
    pub hash: [u8; 32],
}
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Manifest {
    pub release: u64,
    pub generation: u64,
    pub entries: Vec<Entry>,
}
fn u64_at(b: &[u8], at: usize) -> u64 {
    u64::from_le_bytes(b[at..at + 8].try_into().unwrap())
}
impl Manifest {
    pub fn verify(b: &[u8], key: &[u8; 32]) -> Result<Self> {
        if b.len() < 32 + 2 * 80 + 64 || b.len() > MANIFEST_MAX || &b[..8] != b"IHVUPD01" {
            return Err("invalid manifest size or format");
        }
        let n = b[24] as usize;
        if !(2..=5).contains(&n) || b.len() != 32 + n * 80 + 64 || b[25..32] != [0; 7] {
            return Err("invalid manifest fields");
        }
        if *key == [0; 32] {
            return Err("no update key baked into this picker");
        }
        let key = VerifyingKey::from_bytes(key).map_err(|_| "invalid update key")?;
        let sig = Signature::from_slice(&b[b.len() - 64..]).map_err(|_| "invalid signature")?;
        key.verify_strict(&b[..b.len() - 64], &sig)
            .map_err(|_| "bad manifest signature")?;
        let release = u64_at(b, 8);
        let generation = u64_at(b, 16);
        if release == 0 || generation == 0 {
            return Err("zero update identity");
        }
        let mut entries = Vec::with_capacity(n);
        for row in b[32..b.len() - 64].chunks_exact(80) {
            let id = row[0] as usize;
            if id >= NAMES.len()
                || row[1..8] != [0; 7]
                || entries.last().is_some_and(|e: &Entry| e.id >= id)
                || (entries.is_empty() && id != 0)
            {
                return Err("invalid or duplicate update target");
            }
            if u64_at(row, 8) != generation {
                return Err("mixed image generations");
            }
            let end = row[16..40]
                .iter()
                .position(|&b| b == 0)
                .ok_or("invalid image version")?;
            if end == 0
                || row[16..16 + end]
                    .iter()
                    .any(|b| !b.is_ascii_alphanumeric() && !b"._-".contains(b))
                || row[16 + end..40].iter().any(|&b| b != 0)
            {
                return Err("invalid image version");
            }
            let len = u64_at(row, 40);
            if len == 0 || len > radios::IMAGE_MAX as u64 {
                return Err("update image too large");
            }
            entries.push(Entry {
                id,
                generation,
                version: core::str::from_utf8(&row[16..16 + end]).unwrap().into(),
                len: len as usize,
                hash: row[48..80].try_into().unwrap(),
            });
        }
        Ok(Self {
            release,
            generation,
            entries,
        })
    }
    pub fn newer_than(&self, current: u64) -> Result<()> {
        if self.release <= current {
            Err("update is not newer than this picker")
        } else {
            Ok(())
        }
    }
}
pub fn hash(b: &[u8]) -> [u8; 32] {
    Sha256::digest(b).into()
}
pub fn image_identity(b: &[u8]) -> Result<(u64, u64)> {
    let layout = cardstore::image::validate(b, cardstore::image::FLASH)?;
    let mut found = None;
    scan_identity(&b[..layout.code], &mut found)?;
    found.ok_or("image has no update identity")
}
fn scan_identity(b: &[u8], found: &mut Option<(u64, u64)>) -> Result<()> {
    for w in b.windows(40).filter(|w| &w[..8] == b"IHVGEN01") {
        if !w[8..40].iter().all(u8::is_ascii_hexdigit) {
            continue;
        }
        let number = |s| {
            core::str::from_utf8(s)
                .ok()
                .and_then(|s| u64::from_str_radix(s, 16).ok())
                .ok_or("invalid image identity")
        };
        let value = (number(&w[8..24])?, number(&w[24..40])?);
        if found.is_some_and(|old| old != value) {
            return Err("ambiguous image identity");
        }
        *found = Some(value);
    }
    Ok(())
}

pub fn verify_image(m: &Manifest, e: &Entry, b: &[u8]) -> Result<()> {
    if b.len() != e.len || hash(b) != e.hash {
        return Err("image hash or length mismatch");
    }
    let (generation, release) = image_identity(b)?;
    if generation != m.generation
        || generation != e.generation
        || (e.id == 0 && release != m.release)
    {
        return Err("mixed image generations");
    }
    Ok(())
}
pub fn bank(release: u64) -> String {
    format!("updates/r{release:016x}")
}
pub fn image_path(release: u64, name: &str) -> String {
    format!("{}/{name}.img", bank(release))
}
fn manifest_path(release: u64) -> String {
    format!("{}/release.bin", bank(release))
}
fn io<T>(r: fatfs::Result<T>) -> Result<T> {
    r.map_err(fatfs::Error::describe)
}
fn mount<D: BlockDevice>(dev: D) -> Result<fatfs::fat::Fat<fatfs::Part<D>>> {
    match io(fatfs::Volume::open_data(dev))? {
        fatfs::Volume::Fat(f) => Ok(f),
        _ => Err("boot partition is not FAT"),
    }
}
fn mkdir<D: BlockDevice>(v: &mut fatfs::fat::Fat<fatfs::Part<D>>, path: &str) -> Result<()> {
    match v.stat(path) {
        Ok(e) if e.dir => Ok(()),
        Err(fatfs::Error::NotFound) => io(v.mkdir(path)),
        _ => Err("invalid update directory"),
    }
}
pub fn load<D: BlockDevice>(dev: D, release: u64, key: &[u8; 32]) -> Result<Manifest> {
    Manifest::verify(&cardinstall::file(dev, &manifest_path(release))?, key).and_then(|m| {
        if m.release != release {
            Err("wrong radio bank")
        } else {
            Ok(m)
        }
    })
}
/// Validate an existing bank before overwriting anything. A published release is immutable.
fn writable<D: BlockDevice>(dev: D, m: &Manifest, key: &[u8; 32]) -> Result<()> {
    let mut v = mount(dev)?;
    match v.stat(&manifest_path(m.release)) {
        Err(fatfs::Error::NotFound) => Ok(()),
        Ok(_) => {
            let mut b = [0; MANIFEST_MAX];
            let n = io(v.read_at(&manifest_path(m.release), 0, &mut b))?;
            let b = &b[..n];
            if Manifest::verify(b, key)? == *m {
                Ok(())
            } else {
                Err("release number reused")
            }
        }
        Err(e) => Err(e.describe()),
    }
}
pub fn stage_radio<D: BlockDevice>(
    mut dev: D,
    m: &Manifest,
    e: &Entry,
    bytes: &[u8],
    key: &[u8; 32],
) -> Result<()> {
    if e.id == 0 || !m.entries.contains(e) {
        return Err("radio is not in signed release");
    }
    verify_image(m, e, bytes)?;
    writable(&mut dev, m, key)?;
    let mut v = mount(dev)?;
    mkdir(&mut v, "updates")?;
    mkdir(&mut v, &bank(m.release))?;
    io(v.write_verified_if_changed(&image_path(m.release, NAMES[e.id]), bytes))
}
/// Hash existing content before reusing it. A version string alone is never sufficient.
pub fn reuse<D: BlockDevice>(
    mut dev: D,
    m: &Manifest,
    e: &Entry,
    current: u64,
    key: &[u8; 32],
) -> Result<bool> {
    let dest = image_path(m.release, NAMES[e.id]);
    if file_matches(&mut dev, &dest, e).unwrap_or(false) {
        return Ok(true);
    }
    if e.id == 0 {
        return Ok(false);
    }
    let old = if current == 0 {
        format!("radios/{}.img", NAMES[e.id])
    } else {
        image_path(current, NAMES[e.id])
    };
    if let Ok(b) = cardinstall::file(&mut dev, &old)
        && verify_image(m, e, &b).is_ok() {
        stage_radio(dev, m, e, &b, key)?;
        return Ok(true);
    }
    Ok(false)
}
/// Recheck every radio on disk before the zboot trial can be published.
pub fn install<D: BlockDevice>(
    mut dev: D,
    signed: &[u8],
    key: &[u8; 32],
    current: u64,
    picker: &[u8],
) -> Result<()> {
    let m = Manifest::verify(signed, key)?;
    m.newer_than(current)?;
    verify_image(&m, &m.entries[0], picker)?;
    writable(&mut dev, &m, key)?;
    for e in &m.entries[1..] {
        if !file_matches(&mut dev, &image_path(m.release, NAMES[e.id]), e)? {
            return Err("radio bank hash mismatch");
        }
    }
    {
        let mut v = mount(&mut dev)?;
        io(v.write_verified(&manifest_path(m.release), signed))?;
        // Durable attempt prevents an automatic boot/fail/retry loop. Manual retry is allowed.
        io(v.write_verified("updates/attempt.bin", &m.release.to_le_bytes()))?;
    }
    cardinstall::install(dev, picker)?;
    Ok(())
}
pub fn attempted<D: BlockDevice>(dev: D, release: u64) -> bool {
    // Unreadable storage is a reason to withhold unattended installation.
    mount(dev).and_then(|mut v| match v.stat("updates/attempt.bin") {
        Err(fatfs::Error::NotFound) => Ok(false),
        Err(e) => Err(e.describe()),
        Ok(e) => {
            let mut b = [0; 8];
            if e.size != 8 || io(v.read_at("updates/attempt.bin", 0, &mut b))? != 8 {
                return Err("invalid update attempt");
            }
            Ok(u64::from_le_bytes(b) >= release)
        }
    }).unwrap_or(true)
}
/// Called on bank listing and on launch; missing/mismatched radios fail closed.
pub fn validate_bank<D: BlockDevice>(
    mut dev: D,
    release: u64,
    generation: u64,
    key: &[u8; 32],
) -> Result<Manifest> {
    let m = load(&mut dev, release, key)?;
    if m.generation != generation {
        return Err("mixed image generations");
    }
    for e in &m.entries[1..] {
        if !file_matches(&mut dev, &image_path(release, NAMES[e.id]), e)? {
            return Err("radio bank hash mismatch");
        }
    }
    Ok(m)
}

/// Stream card hashes so verification never holds several image allocations.
pub fn file_matches<D: BlockDevice>(dev: D, path: &str, e: &Entry) -> Result<bool> {
    let mut v = mount(dev)?;
    let stat = match v.stat(path) {
        Ok(s) => s,
        Err(fatfs::Error::NotFound) => return Ok(false),
        Err(e) => return Err(e.describe()),
    };
    if stat.dir || stat.size != e.len as u64 {
        return Ok(false);
    }
    let mut hash = Sha256::new();
    let mut at = 0;
    let mut buf = [0; 8192 + 39];
    let mut carry = 0;
    let mut code = 0;
    let mut identity = None;
    while at < e.len {
        let n = (e.len - at).min(8192);
        if io(v.read_at(path, at as u64, &mut buf[carry..carry + n]))? != n {
            return Err("short update file read");
        }
        hash.update(&buf[carry..carry + n]);
        if at == 0 {
            let layout = cardstore::image::Layout::decode(&buf[..n])?;
            if layout.len != e.len || layout.kind != cardstore::image::FLASH {
                return Ok(false);
            }
            code = layout.code;
        }
        let code_n = code.saturating_sub(at).min(n);
        let end = carry + code_n;
        scan_identity(&buf[..end], &mut identity)?;
        carry = end.min(39);
        buf.copy_within(end - carry..end, 0);
        at += n;
    }
    Ok(<[u8; 32]>::from(hash.finalize()) == e.hash
        && identity.is_some_and(|(generation, _)| generation == e.generation))
}

#[cfg(any(test, feature = "self-update"))]
#[path = "update_client.rs"]
pub mod client;
#[path = "update_http.rs"]
pub mod http;
