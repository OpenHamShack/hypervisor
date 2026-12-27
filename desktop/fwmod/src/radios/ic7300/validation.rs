//! Schema and stock evidence for the IC-7300 strategies (§15).
use crate::{
    Code, Profile, Result,
    codec::Image,
    err,
    json::Value,
    recipe::{address, keys, number, text},
    require,
};
fn need(ok: bool, what: &str) -> Result<()> {
    require(ok, Code::E_TABLE, what)
}
fn count(v: &Value, lo: u64, hi: u64) -> bool {
    v.as_u64().is_some_and(|n| n >= lo && n <= hi)
}
fn align(v: &Value) -> bool {
    v.as_u64()
        .is_some_and(|n| n.is_power_of_two() && n <= u32::MAX as u64)
}
fn pair(v: &Value, signed: bool) -> bool {
    v.as_array().is_some_and(|a| {
        a.len() == 2
            && a.iter().all(|v| {
                if signed {
                    v.as_i64().is_some()
                } else {
                    count(v, 1, u32::MAX as u64)
                }
            })
    })
}
fn word(v: &Value) -> Result<usize> {
    let a = address(v)?;
    need(a <= u32::MAX as usize, "word exceeds u32")?;
    Ok(a)
}
fn aligned(v: &Value) -> Result<()> {
    need(word(v)? % 4 == 0, "unaligned table address")
}
pub fn validate(p: &Profile, image: Option<&Image>) -> Result<()> {
    (|| {
        for (name, f) in p
            .features
            .as_object()
            .ok_or_else(|| err(Code::E_TABLE, "features must be object"))?
        {
            let strategy = text(f, "strategy")?;
            let required: &[&str] = match strategy {
                "arm-diode-v1" => &[
                    "body_base",
                    "scan_head",
                    "scan_tail",
                    "remap",
                    "remap_offset",
                    "mov_stock",
                    "mov_general",
                    "common_diodes",
                    "regions_by_name",
                    "region_warning",
                    "general_warning",
                    "bands",
                ],
                "pointer-text-v1" => &[
                    "body_base",
                    "encoding",
                    "printable",
                    "icon_below",
                    "alignment",
                    "relocation_region",
                    "tables",
                ],
                "a8-arm-splash-v1" => &[
                    "body_base",
                    "container_bias",
                    "space",
                    "region",
                    "pixel_format",
                    "stride_alignment",
                    "placement_alignment",
                    "pointer_base",
                    "pointer_bias",
                    "screen",
                    "subtitle_top",
                    "centre",
                    "ring_offset",
                    "headers",
                    "positions",
                ],
                "sdk-loader-v1" => &[
                    "body_base",
                    "registry_sd_card",
                    "menu_draw_call",
                    "menu_tile_entry",
                    "recipe_builder",
                    "license",
                ],
                "loader-menu-v1" => &["draw_call", "command_entry", "command"],
                _ => return Err(err(Code::E_TABLE, "unsupported IC-7300 strategy")),
            };
            let mut allowed = vec!["strategy", "asset_classes", "evidence", "checks", "regions"];
            allowed.extend_from_slice(required);
            if name == "gc-tx" {
                allowed.extend(["restricted", "default"]);
            }
            keys(f, &allowed)?;
            need(
                required.iter().all(|k| f.get(k).is_some()),
                "missing strategy field",
            )?;
            let expected = match name.as_str() {
                "region" | "gc-tx" => "arm-diode-v1",
                "logo" => "a8-arm-splash-v1",
                "labels" => "pointer-text-v1",
                "loader" => "sdk-loader-v1",
                "menu-tiles" => "loader-menu-v1",
                _ => return Err(err(Code::E_TABLE, "unknown IC-7300 feature")),
            };
            need(strategy == expected, "wrong feature strategy")?;
            if f.get("body_base").is_some() {
                need(
                    word(&f["body_base"])? == super::BODY_BASE,
                    "wrong IC-7300 body base",
                )?;
            }
            match strategy {
                "arm-diode-v1" => {
                    for key in ["scan_head", "scan_tail", "remap"] {
                        let sig = f[key]
                            .as_array()
                            .ok_or_else(|| err(Code::E_TABLE, "signature must be array"))?;
                        need(!sig.is_empty(), "empty signature")?;
                        for pair in sig {
                            need(
                                pair.as_array().is_some_and(|a| a.len() == 2),
                                "signature pair",
                            )?;
                            let v = word(&pair[0])?;
                            let m = word(&pair[1])?;
                            need(v & m == v, "signature mask")?;
                        }
                    }
                    for key in ["mov_stock", "mov_general", "common_diodes"] {
                        word(&f[key])?;
                    }
                    need(
                        count(&f["remap_offset"], 0, u32::MAX as u64)
                            && number(f, "remap_offset")? % 4 == 0,
                        "remap offset",
                    )?;
                    let rs = f["regions_by_name"]
                        .as_object()
                        .ok_or_else(|| err(Code::E_TABLE, "regions map"))?;
                    need(!rs.is_empty(), "empty market map")?;
                    for r in rs.values() {
                        keys(r, &["number", "extra_diodes", "code", "plan"])?;
                        need(
                            !text(r, "number")?.is_empty()
                                && !text(r, "plan")?.is_empty()
                                && count(&r["code"], 0, 15),
                            "region metadata",
                        )?;
                        need(
                            r["extra_diodes"]
                                .as_array()
                                .is_some_and(|a| a.iter().all(|d| count(d, 401, 424))),
                            "extra diodes",
                        )?;
                    }
                    for key in ["region_warning", "general_warning"] {
                        need(!text(f, key)?.is_empty(), "missing coverage warning")?;
                    }
                    let bands = &f["bands"];
                    keys(bands, &["rx_hz", "general_tx_hz", "general_selector"])?;
                    let valid = |p: &Value| pair(p, false) && p[0].as_u64() < p[1].as_u64();
                    need(
                        valid(&bands["rx_hz"])
                            && bands["general_tx_hz"]
                                .as_array()
                                .is_some_and(|a| !a.is_empty() && a.iter().all(valid))
                            && count(&bands["general_selector"], 0, u32::MAX as u64),
                        "band endpoints",
                    )?;
                    if let Some(image) = image {
                        super::generators::scan(&image["body"].data, f)?;
                        super::generators::remap(&image["body"].data, f)?;
                    }
                }
                "pointer-text-v1" => {
                    need(
                        f["encoding"].as_str() == Some("ascii")
                            && f["printable"]
                                == crate::obj! {"v":vec![32usize.into(),126usize.into()]}["v"],
                        "encoding",
                    )?;
                    need(
                        count(&f["icon_below"], 0, 256) && align(&f["alignment"]),
                        "label icon/alignment",
                    )?;
                    p.region(text(f, "relocation_region")?)?;
                    let ds = f["tables"]
                        .as_array()
                        .ok_or_else(|| err(Code::E_TABLE, "label descriptors"))?;
                    need(!ds.is_empty(), "empty label descriptors")?;
                    for d in ds {
                        let mut fields = vec![
                            "name",
                            "record",
                            "count",
                            "field",
                            "index_base",
                            "icon",
                            "max_length",
                        ];
                        fields.push(if d.get("base").is_some() {
                            "base"
                        } else {
                            "locator"
                        });
                        keys(d, &fields)?;
                        need(
                            fields.iter().all(|k| d.get(k).is_some())
                                && !text(d, "name")?.is_empty(),
                            "label descriptor fields",
                        )?;
                        for key in ["record", "count", "max_length"] {
                            need(count(&d[key], 1, u32::MAX as u64), "label positive count")?;
                        }
                        need(
                            count(&d["field"], 0, u32::MAX as u64)
                                && number(d, "field")? + 4 <= number(d, "record")?
                                && number(d, "field")? % 4 == 0
                                && count(&d["index_base"], 0, u32::MAX as u64)
                                && d["icon"].as_bool().is_some(),
                            "label field",
                        )?;
                        if d.get("base").is_some() {
                            aligned(&d["base"])?;
                        } else {
                            let loc = &d["locator"];
                            keys(loc, &["anchor", "index", "next"])?;
                            need(
                                number(d, "count")? >= 2
                                    && count(
                                        &loc["index"],
                                        0,
                                        number(d, "count")?.saturating_sub(2) as u64,
                                    )
                                    && text(loc, "anchor")?.is_ascii()
                                    && text(loc, "next")?.is_ascii(),
                                "label locator",
                            )?;
                        }
                    }
                    if let Some(image) = image {
                        super::generators::validate_label_image(image, f)?;
                    }
                }
                "a8-arm-splash-v1" => {
                    need(
                        f["pixel_format"].as_str() == Some("a8")
                            && align(&f["stride_alignment"])
                            && align(&f["placement_alignment"]),
                        "logo format/alignment",
                    )?;
                    word(&f["container_bias"])?;
                    word(&f["pointer_base"])?;
                    need(
                        count(&f["pointer_bias"], 0, u32::MAX as u64)
                            && pair(&f["screen"], false)
                            && pair(&f["centre"], true)
                            && pair(&f["ring_offset"], true),
                        "logo geometry",
                    )?;
                    need(
                        count(&f["subtitle_top"], 1, f["screen"][1].as_u64().unwrap()),
                        "subtitle",
                    )?;
                    p.region(text(f, "region")?)?;
                    need(text(f, "space")? == "flash", "logo space")?;
                    let hs = f["headers"]
                        .as_array()
                        .ok_or_else(|| err(Code::E_TABLE, "logo headers"))?;
                    need(hs.len() == 2, "two logo headers")?;
                    for hd in hs {
                        keys(hd, &["addr", "width", "height", "pointer"])?;
                        aligned(&hd["addr"])?;
                        word(&hd["pointer"])?;
                        need(
                            count(&hd["width"], 1, u32::MAX as u64)
                                && count(&hd["height"], 1, u32::MAX as u64),
                            "header dimensions",
                        )?;
                        if let Some(image) = image {
                            let b = image.read("body", address(&hd["addr"])?, 20)?;
                            need(
                                crate::codec::word(b, 4)? == number(hd, "width")?
                                    && crate::codec::word(b, 8)? == number(hd, "height")?
                                    && crate::codec::word(b, 16)? == address(&hd["pointer"])?,
                                "logo header differs from stock",
                            )?;
                        }
                    }
                    keys(&f["positions"], &["ring_x", "ring_y", "word_x", "word_y"])?;
                    for key in ["ring_x", "ring_y", "word_x", "word_y"] {
                        aligned(&f["positions"][key])?;
                    }
                }
                "sdk-loader-v1" => {
                    for key in ["registry_sd_card", "menu_draw_call", "menu_tile_entry"] {
                        aligned(&f[key])?;
                    }
                    need(
                        f["recipe_builder"].as_str() == Some("sdk/loader/build.py")
                            && f["license"].as_str() == Some("MIT (LICENSE)"),
                        "loader provenance",
                    )?;
                    p.region("registry-gap")?;
                    p.region("homebrew-loader")?;
                }
                "loader-menu-v1" => {
                    aligned(&f["draw_call"])?;
                    aligned(&f["command_entry"])?;
                    need(count(&f["command"], 0, 255), "menu command")?;
                }
                _ => unreachable!(),
            }
        }
        Ok(())
    })()
    .map_err(|e: crate::Error| err(Code::E_TABLE, e.reason))
}
