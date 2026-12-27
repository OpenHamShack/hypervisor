//! IC-7300 codec, adapted from the supplied MIT aadc8ee reference.
//! This package owns every IC-7300 address and strategy.
pub mod generators;
mod validation;
use crate::{
    Build, Code, Profile, Recipe, Result,
    codec::{ByteOrder, ContainerCodec, Image, Media, SealDomain, Space, word},
    digest, err, h, hex,
    json::Value,
    lzss, md5, obj, require,
};
use std::collections::BTreeMap;
pub const BODY_BASE: usize = 0x20005000;
pub const MAX_BODY_END: usize = 0x20800000;
pub const FLASH_EDIT_START: usize = 0x210000;
const ORIGIN: usize = 0x2c;
const BODY_LENGTH: usize = 0x1002c;
const BODY_START: usize = 0x10030;
const BODY_END: usize = 0x21002c;
const BODY_SLOT: usize = BODY_END - BODY_START;
pub struct IC7300;
impl ContainerCodec for IC7300 {
    fn name(&self) -> &str {
        "ic7300-lzss-v1"
    }
    fn model(&self) -> &str {
        "IC-7300"
    }
    fn probe(&self, s: &[u8]) -> bool {
        s.starts_with(b"3wfU") && s.len() >= BODY_END
    }
    fn decode(&self, s: &[u8]) -> Result<Image> {
        (|| {
            require(
                self.probe(s),
                Code::E_CODEC,
                "missing header or truncated container",
            )?;
            let size = word(s, 0x10)?;
            let end = ORIGIN
                .checked_add(size)
                .ok_or_else(|| err(Code::E_CODEC, "size overflow"))?;
            let n = word(s, BODY_LENGTH)?;
            require(
                end >= BODY_END
                    && end <= s.len().saturating_sub(16)
                    && n > 0
                    && n <= MAX_BODY_END - BODY_BASE,
                Code::E_CODEC,
                "invalid main extent or body length",
            )?;
            let mut domains = vec![SealDomain {
                name: "main".into(),
                start: ORIGIN,
                end,
                digest_offset: end,
                algorithm: "md5".into(),
                editable: true,
            }];
            let mut off = end + 16;
            for (i, p) in [0x14, 0x1c, 0x24].into_iter().enumerate() {
                let len = word(s, p)?;
                let e = off
                    .checked_add(len)
                    .ok_or_else(|| err(Code::E_CODEC, "component overflow"))?;
                require(
                    e.checked_add(16).is_some_and(|e| e <= s.len()),
                    Code::E_CODEC,
                    "truncated sealed component",
                )?;
                domains.push(SealDomain {
                    name: format!("dsp{i}"),
                    start: off,
                    end: e,
                    digest_offset: e,
                    algorithm: "md5".into(),
                    editable: false,
                });
                off = e + 16;
            }
            for d in &domains {
                require(
                    digest(&s[d.start..d.end]) == s[d.digest_offset..d.digest_offset + 16],
                    Code::E_MD5_MISMATCH,
                    format!("{} seal differs", d.name),
                )?;
            }
            let (body, compressed) = lzss::decompress(&s[BODY_START..BODY_END], n)?;
            let spaces = BTreeMap::from([
                (
                    "body".into(),
                    Space {
                        data: body,
                        base: BODY_BASE,
                        write_start: BODY_BASE,
                        limit: MAX_BODY_END,
                        domain: "main".into(),
                        grow: true,
                        byteorder: ByteOrder::Little,
                    },
                ),
                (
                    "flash".into(),
                    Space {
                        data: s[ORIGIN..end].to_vec(),
                        base: 0,
                        write_start: FLASH_EDIT_START,
                        limit: size,
                        domain: "main".into(),
                        grow: false,
                        byteorder: ByteOrder::Little,
                    },
                ),
            ]);
            Ok(Image {
                spaces,
                domains,
                metadata: obj! {"size1":size,"stock_body_len":n,"compressed_size":compressed},
            })
        })()
        .map_err(|e: crate::Error| {
            if e.code == Code::E_MD5_MISMATCH {
                e
            } else {
                err(Code::E_CODEC, e.reason)
            }
        })
    }
    fn release(&self, _s: &[u8], image: &Image) -> Result<String> {
        let body = &image["body"].data;
        let prefix = b"IC-7300 Ver\0";
        for (i, w) in body.windows(prefix.len()).enumerate() {
            if w == prefix {
                let tail = &body[i + prefix.len()..];
                let a = tail.iter().take_while(|b| b.is_ascii_digit()).count();
                if a > 0 && tail.get(a) == Some(&b'.') {
                    let b = tail[a + 1..]
                        .iter()
                        .take_while(|b| b.is_ascii_digit())
                        .count();
                    if b > 0 {
                        return Ok(std::str::from_utf8(&tail[..a + 1 + b]).unwrap().into());
                    }
                }
            }
        }
        Err(err(Code::E_CODEC, "no IC-7300 version literal in body"))
    }
    fn validate_table(&self, p: &Profile, image: Option<&Image>) -> Result<()> {
        validation::validate(p, image)
    }
    fn generate(&self, b: &Build, feature: &str, params: &Value) -> Result<Recipe> {
        match feature {
            "region" => generators::region(
                b,
                crate::recipe::text(params, "region")
                    .map_err(|e| err(Code::E_PARAMETER, e.reason))?,
            ),
            "gc-tx" => generators::gc_tx(b),
            "labels" => {
                let rs = params["renames"]
                    .as_array()
                    .ok_or_else(|| err(Code::E_PARAMETER, "renames must be pairs"))?;
                let mut renames = Vec::new();
                for r in rs {
                    require(
                        r.as_array().is_some_and(|a| a.len() == 2),
                        Code::E_PARAMETER,
                        "rename must be a pair",
                    )?;
                    renames.push((
                        r[0].as_str()
                            .ok_or_else(|| err(Code::E_PARAMETER, "label must be text"))?
                            .into(),
                        r[1].as_str()
                            .ok_or_else(|| err(Code::E_PARAMETER, "label must be text"))?
                            .into(),
                    ));
                }
                generators::labels(
                    b,
                    &renames,
                    params["allow_tx_related"].as_bool().unwrap_or(false),
                )
            }
            "logo" => {
                let n = |k: &str, default: usize| -> Result<usize> {
                    match params.get(k) {
                        Some(v) => v
                            .as_u64()
                            .and_then(|v| v.try_into().ok())
                            .ok_or_else(|| err(Code::E_PARAMETER, format!("invalid {k}"))),
                        None => Ok(default),
                    }
                };
                let rgba = crate::recipe::bytes(&params["rgba"])
                    .map_err(|e| err(Code::E_PARAMETER, e.reason))?;
                let mask = generators::mask_from_rgba(
                    n("width", 0)?,
                    n("height", 0)?,
                    &rgba,
                    n("target_h", 44)?,
                    n("max_w", 440)?,
                    params["invert"].as_bool().unwrap_or(false),
                )?;
                let position = if let Some(p) = params.get("pos") {
                    require(
                        p.as_array().is_some_and(|a| a.len() == 2),
                        Code::E_PARAMETER,
                        "position must be x,y",
                    )?;
                    Some((
                        p[0].as_u64()
                            .ok_or_else(|| err(Code::E_PARAMETER, "bad x"))?
                            as usize,
                        p[1].as_u64()
                            .ok_or_else(|| err(Code::E_PARAMETER, "bad y"))?
                            as usize,
                    ))
                } else {
                    None
                };
                generators::logo(
                    b,
                    &mask,
                    params["keep_ring"].as_bool().unwrap_or(true),
                    position,
                    params["name"].as_str().unwrap_or("logo"),
                )
            }
            "loader" => {
                // The proved SDK loader hooks are Icom-patch recipe bytes and are
                // not bundled in the public tree. Supply them as a bring-your-own
                // recipe and apply it directly instead of generating it here.
                Err(err(
                    Code::E_NO_TABLE,
                    "loader recipe is not bundled; supply it as a bring-your-own recipe",
                ))
            }
            _ => Err(err(Code::E_NO_TABLE, format!("no generator for {feature}"))),
        }
    }
    fn encode(&self, stock: &[u8], image: &Image) -> Result<Vec<u8>> {
        let body = &image["body"].data;
        let flash = &image["flash"].data;
        require(
            body.len() <= MAX_BODY_END - BODY_BASE,
            Code::E_BUDGET,
            "body exceeds RAM limit",
        )?;
        let c = lzss::compress(body);
        require(
            c.len() <= BODY_SLOT,
            Code::E_BUDGET,
            "compressed body exceeds slot",
        )?;
        let size = word(stock, 0x10)?;
        require(
            size >= 0x10000 && size - 0x10000 <= 0x3f0000,
            Code::E_BUDGET,
            "flash exceeds slot",
        )?;
        require(
            flash.len() == size,
            Code::E_INTERNAL,
            "flash plan size changed",
        )?;
        let mut out = stock.to_vec();
        out[BODY_LENGTH..BODY_LENGTH + 4].copy_from_slice(&(body.len() as u32).to_le_bytes());
        out[BODY_START..BODY_END].fill(0);
        out[BODY_START..BODY_START + c.len()].copy_from_slice(&c);
        out[BODY_END..ORIGIN + size].copy_from_slice(&flash[FLASH_EDIT_START..]);
        let d = digest(&out[ORIGIN..ORIGIN + size]);
        out[ORIGIN + size..ORIGIN + size + 16].copy_from_slice(&d);
        Ok(out)
    }
    fn verify(&self, stock: &[u8], output: &[u8], image: &Image) -> Result<()> {
        let check = self
            .decode(output)
            .map_err(|e| err(Code::E_INTERNAL, e.reason))?;
        let end = ORIGIN + word(stock, 0x10)? + 16;
        require(
            check["body"].data == image["body"].data
                && check["flash"].data[FLASH_EDIT_START..]
                    == image["flash"].data[FLASH_EDIT_START..],
            Code::E_INTERNAL,
            "decoded output differs from plan",
        )?;
        require(
            output.len() == stock.len()
                && output[..BODY_LENGTH] == stock[..BODY_LENGTH]
                && output[end..] == stock[end..],
            Code::E_INTERNAL,
            "protected bytes or output length changed",
        )
    }
    fn budget(&self, _stock: &[u8], out: &[u8], image: &Image) -> Result<Value> {
        let (_, compressed) =
            lzss::decompress(&out[BODY_START..BODY_END], image["body"].data.len())?;
        let size = image["flash"].data.len();
        require(
            size >= 0x10000 && size - 0x10000 <= 0x3f0000 && compressed <= BODY_SLOT,
            Code::E_BUDGET,
            "storage capacity exceeded",
        )?;
        Ok(
            obj! {"body_slot":obj!{"used":compressed,"capacity":BODY_SLOT,"free":BODY_SLOT-compressed},"flash_slot":obj!{"used":size-0x10000,"capacity":0x3f0000usize,"free":0x3f0000-(size-0x10000),"note":"the blob is a fixed size1 bytes whatever the recipes do; the body slot above is what can fill"},"body_ram":obj!{"end":h(BODY_BASE+image["body"].data.len()),"limit":h(MAX_BODY_END),"stock_end":h(BODY_BASE+image.metadata["stock_body_len"].as_u64().unwrap() as usize)}},
        )
    }
    fn summary(&self, out: &[u8], image: &Image) -> Result<Value> {
        let end = ORIGIN + image["flash"].data.len();
        Ok(
            obj! {"body_md5":md5(&image["body"].data),"body_length":image["body"].data.len(),"update_md5":hex(&out[end..end+16])},
        )
    }
    fn choices(&self, p: &Profile) -> Result<Vec<crate::codec::RecipeChoice>> {
        use crate::codec::RecipeChoice;
        let mut choices = Vec::new();
        if let Some(t) = p.features.get("region") {
            for (name, r) in t["regions_by_name"].as_object().unwrap() {
                choices.push(RecipeChoice {
                    id: format!("region-{name}"),
                    feature: "region".into(),
                    params: obj! {"region":name.clone()},
                    title: format!(
                        "Band plan: {} ({})",
                        name.to_ascii_uppercase(),
                        crate::recipe::text(r, "number")?
                    ),
                    summary: crate::recipe::text(r, "plan")?.into(),
                    group: "region".into(),
                    warnings: vec![crate::recipe::text(t, "region_warning")?.into()],
                });
            }
        }
        choices.push(RecipeChoice {
            id: "gc-tx".into(),
            feature: "gc-tx".into(),
            params: obj! {},
            title: "General-coverage transmit (0.1–74.8 MHz)".into(),
            summary: "Use the continuous transmit table".into(),
            group: String::new(),
            warnings: p.features["gc-tx"]["general_warning"]
                .as_str()
                .map(|s| vec![s.into()])
                .unwrap_or_default(),
        });
        // The loader recipes are not bundled in the public tree, so the UI must
        // not offer loader options that `generate("loader", ..)` can no longer
        // produce; supply a loader recipe as bring-your-own and apply it directly.
        Ok(choices)
    }
    fn media(&self) -> Result<Media> {
        Ok(Media {
            sd_directory: "IC-7300",
            pi_name: "ic7300",
            flash_space: "flash",
            loader_len: 0x10000,
            flash_address: 0x18000000,
        })
    }
}
