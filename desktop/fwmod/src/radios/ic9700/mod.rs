//! IC-9700 read-only RZ/A1 strategy, ported from icom-emu d25ee7a (MIT).
//! Embedded component seals and the inverse encoder are unproved. No writable spaces.
mod sha256;
mod validation;
use crate::{
    Build, Code, Profile, Recipe, Result,
    codec::{BuildMode, ContainerCodec, Image, SealDomain, word},
    err,
    json::Value,
    lzss, md5, obj, require,
};
use sha256::sha256;
use std::collections::BTreeMap;
const ARM_VECTORS: [u8; 8] = [0x18, 0xf0, 0x9f, 0xe5, 0x18, 0xf0, 0x9f, 0xe5];
const BOOTSTRAP_LENGTH: usize = 0x10000;
const MAX_LENGTH: usize = 64 * 1024 * 1024;
pub const BUILD_DISABLED: &str = "IC-9700 building is not yet supported; inverse encoder unproven";
pub struct IC9700;
struct Unpacked {
    body: Vec<u8>,
    main: Vec<u8>,
    tag: String,
    layout: Value,
}
fn header(stock: &[u8]) -> bool {
    stock.len() >= 0x800038
        && stock.len() <= MAX_LENGTH
        && stock[0x14].is_ascii_digit()
        && stock[0x15] == b'.'
        && stock[0x16..0x19].iter().all(u8::is_ascii_digit)
        && stock[0x19] == b'.'
        && stock[0x1a..0x1c].iter().all(u8::is_ascii_digit)
        && word(stock, 0x1c).ok() == Some(0x800000)
}
fn recover_autokey(stock: &[u8]) -> Result<(u8, usize, u8, usize)> {
    let mut anchors = Vec::new();
    let mut run = 1;
    for pos in 1..stock.len().min(4096) {
        run = if stock[pos] == stock[pos - 1].wrapping_sub(1) {
            run + 1
        } else {
            1
        };
        if run == 16 {
            anchors.push(pos - 15);
            require(
                anchors.len() <= 32,
                Code::E_CODEC,
                "too many padding anchors",
            )?;
        }
    }
    let mut candidates = BTreeMap::new();
    for anchor in anchors {
        let key = stock[anchor].wrapping_add(anchor as u8);
        let mut plain = vec![0; anchor + 1];
        plain[anchor] = 255;
        for pos in (1..=anchor).rev() {
            plain[pos - 1] = (stock[pos] ^ plain[pos])
                .wrapping_sub(pos as u8)
                .wrapping_add(key);
        }
        for start in 0x20..0x100.min(anchor.saturating_sub(7)) {
            if plain[start..start + 8] == ARM_VECTORS {
                candidates
                    .entry((key, start, plain[start - 1]))
                    .or_insert(anchor);
            }
        }
    }
    require(
        candidates.len() == 1,
        Code::E_CODEC,
        "no unique autokey/vector anchor",
    )?;
    let ((key, start, iv), anchor) = candidates.into_iter().next().unwrap();
    Ok((key, start, iv, anchor))
}
fn locate_main(body: &[u8]) -> Result<(Vec<u8>, usize, usize, usize)> {
    let mut candidates = Vec::new();
    let mut work = 0;
    for offset in (BOOTSTRAP_LENGTH + 8..BOOTSTRAP_LENGTH + 0x40).step_by(4) {
        if offset > body.len() {
            break;
        }
        let packed = word(body, offset - 8)?;
        let length = word(body, offset - 4)?;
        if !(8..=body.len() - offset).contains(&packed) || !(8..=MAX_LENGTH).contains(&length) {
            continue;
        }
        let stream = &body[offset..offset + packed];
        if lzss::decompress(stream, 8)?.0 != ARM_VECTORS {
            continue;
        }
        work += length;
        require(
            work <= MAX_LENGTH,
            Code::E_CODEC,
            "main-image search exceeds output bound",
        )?;
        let (main, consumed) = lzss::decompress(stream, length)?;
        if consumed.next_multiple_of(4) == packed {
            candidates.push((main, offset, consumed, packed));
        }
    }
    require(
        candidates.len() == 1,
        Code::E_CODEC,
        "no unique complete main-image stream",
    )?;
    Ok(candidates.pop().unwrap())
}
/// Read the firmware's own version out of the decompressed main image. The
/// model build tag is used purely as a search anchor (exactly as the IC-7300
/// codec scans for "IC-7300 Ver\0"); no tag value is pinned, and the returned
/// string is the file's own version (e.g. "5.43-E00"), which the bring-your-own
/// table then declares to match. Nothing firmware-specific is hardcoded.
fn version_tag(main: &[u8]) -> Result<String> {
    let marker = b"AVSX3913 V"; // search anchor only, never a required value
    let mut versions = Vec::new();
    for (i, w) in main.windows(marker.len()).enumerate() {
        if w != marker {
            continue;
        }
        let tail = &main[i + marker.len()..];
        let n = tail.iter().take_while(|b| b.is_ascii_digit()).count();
        if n == 0 || tail.get(n) != Some(&b'.') {
            continue;
        }
        let m = tail[n + 1..]
            .iter()
            .take_while(|b| b.is_ascii_digit())
            .count();
        let at = n + 1 + m;
        if m > 0
            && tail.get(at) == Some(&b'-')
            && matches!(tail.get(at + 1), Some(b'E' | b'J'))
            && tail.get(at + 2).is_some_and(u8::is_ascii_digit)
            && tail.get(at + 3).is_some_and(u8::is_ascii_digit)
            && !tail.get(at + 4).is_some_and(u8::is_ascii_digit)
        {
            versions.push(String::from_utf8(tail[..at + 4].to_vec()).unwrap());
            require(
                versions.len() == 1,
                Code::E_CODEC,
                "no unique IC-9700 model/version tag",
            )?;
        }
    }
    versions
        .pop()
        .ok_or_else(|| err(Code::E_CODEC, "no unique IC-9700 model/version tag"))
}
fn unpack(stock: &[u8]) -> Result<Unpacked> {
    require(
        header(stock),
        Code::E_CODEC,
        "missing IC-9700 header or invalid container size",
    )?;
    let (key, start, iv, anchor) = recover_autokey(stock)?;
    let mut previous = iv;
    let body: Vec<_> = stock[start..]
        .iter()
        .enumerate()
        .map(|(i, v)| {
            previous = v ^ previous.wrapping_add((start + i) as u8).wrapping_sub(key);
            previous
        })
        .collect();
    require(
        body.starts_with(&ARM_VECTORS),
        Code::E_CODEC,
        "bootstrap vectors",
    )?;
    let (main, offset, consumed, packed) = locate_main(&body)?;
    let tag = version_tag(&main)?;
    Ok(Unpacked {
        body,
        main,
        tag,
        layout: obj! {"key":key as usize,"start":start,"iv":iv as usize,"padding_ramp":anchor,"stream_offset":offset,"bytes_consumed":consumed,"packed_length":packed},
    })
}
impl ContainerCodec for IC9700 {
    fn name(&self) -> &str {
        "ic9700-rza1-v1"
    }
    fn model(&self) -> &str {
        "IC-9700"
    }
    fn build_mode(&self) -> BuildMode {
        BuildMode::Disabled(BUILD_DISABLED)
    }
    fn probe(&self, stock: &[u8]) -> bool {
        unpack(stock).is_ok()
    }
    fn decode(&self, stock: &[u8]) -> Result<Image> {
        // Decode ANY container that unpacks correctly via the generic
        // header/autokey/main-locator path; no one proved image's layout
        // literals, lengths or digests are pinned. The digests below are the
        // supplied file's own hashes, used by the bring-your-own table's
        // identity cross-check, not compared against any hardcoded value.
        let u = unpack(stock)?;
        let digests = obj! {"container_md5":md5(stock),"container_sha256":sha256(stock),"main_sha256":sha256(&u.main),"bootstrap_sha256":sha256(&u.body[..BOOTSTRAP_LENGTH])};
        let mut meta = u.layout.as_object().unwrap().clone();
        meta.extend(digests.as_object().unwrap().clone());
        meta.extend(obj!{"model":self.model(),"version_tag":u.tag,"main_length":u.main.len(),"bootstrap_length":BOOTSTRAP_LENGTH,"container_length":stock.len(),"embedded_seals":"unproven; complete stock authenticated by whole-file MD5 and SHA-256"}.as_object().unwrap().clone());
        Ok(Image {
            spaces: BTreeMap::new(),
            domains: vec![SealDomain {
                name: "main".into(),
                start: 0,
                end: stock.len(),
                digest_offset: 0,
                algorithm: "external-md5".into(),
                editable: false,
            }],
            metadata: Value::Object(meta),
        })
    }
    fn release(&self, _stock: &[u8], image: &Image) -> Result<String> {
        // Return the version read out of the supplied file; the bring-your-own
        // table declares the same string, which Build::new then checks. No
        // version, tag or digest is hardcoded.
        image
            .metadata["version_tag"]
            .as_str()
            .map(str::to_string)
            .ok_or_else(|| err(Code::E_CODEC, "no IC-9700 version in decoded image"))
    }
    fn validate_table(&self, p: &Profile, image: Option<&Image>) -> Result<()> {
        validation::validate(p, image)
    }
    fn generate(&self, b: &Build, feature: &str, _: &Value) -> Result<Recipe> {
        Err(err(
            Code::E_NO_TABLE,
            format!(
                "{}; {BUILD_DISABLED}",
                b.profile.unavailable[feature]
                    .as_str()
                    .unwrap_or("no proven IC-9700 feature table")
            ),
        ))
    }
    fn encode(&self, _: &[u8], _: &Image) -> Result<Vec<u8>> {
        Err(err(Code::E_CODEC, BUILD_DISABLED))
    }
    fn verify(&self, _: &[u8], _: &[u8], _: &Image) -> Result<()> {
        Err(err(Code::E_CODEC, BUILD_DISABLED))
    }
    fn budget(&self, _: &[u8], _: &[u8], _: &Image) -> Result<Value> {
        Err(err(Code::E_CODEC, BUILD_DISABLED))
    }
    fn summary(&self, _: &[u8], image: &Image) -> Result<Value> {
        Ok(Value::Object(
            [
                "main_sha256",
                "main_length",
                "bootstrap_sha256",
                "bootstrap_length",
                "stream_offset",
                "bytes_consumed",
            ]
            .iter()
            .map(|k| (k.to_string(), image.metadata[*k].clone()))
            .collect(),
        ))
    }
}
