//! Parameterised generators. All release addresses, table shapes and asset
//! locations come from Profile data. ARM immediates are a reusable ISA hook.
use crate::{
    Build, Code, Recipe, Result, err, h, hex,
    json::Value,
    md5, obj,
    recipe::{address, number, text},
    require,
};
use std::collections::{BTreeMap, BTreeSet};
#[derive(Clone, Debug)]
pub struct Mask {
    pub width: usize,
    pub height: usize,
    pub rows: Vec<u8>,
}
pub fn mask_from_rgba(
    width: usize,
    height: usize,
    rgba: &[u8],
    target_h: usize,
    max_w: usize,
    invert: bool,
) -> Result<Mask> {
    require(
        width > 0
            && height > 0
            && width.checked_mul(height).and_then(|n| n.checked_mul(4)) == Some(rgba.len())
            && rgba.len() <= 64 * 1024 * 1024,
        Code::E_PARAMETER,
        "image pixels do not match dimensions or exceed 16 Mpixels",
    )?;
    require(
        (1..=4096).contains(&target_h) && (1..=4096).contains(&max_w),
        Code::E_PARAMETER,
        "mask dimensions must be 1..4096",
    )?;
    let op = rgba
        .chunks_exact(4)
        .map(|p| {
            let mut y = (299 * p[0] as u32 + 587 * p[1] as u32 + 114 * p[2] as u32 + 500) / 1000;
            if invert {
                y = 255 - y
            }
            ((y * p[3] as u32 + 127) / 255) as u8
        })
        .collect::<Vec<_>>();
    let (mut x0, mut x1, mut y0, mut y1) = (width, 0, height, 0);
    for y in 0..height {
        for x in 0..width {
            if op[y * width + x] > 8 {
                x0 = x0.min(x);
                x1 = x1.max(x + 1);
                y0 = y0.min(y);
                y1 = y1.max(y + 1)
            }
        }
    }
    require(
        x1 > x0 && y1 > y0,
        Code::E_PARAMETER,
        "image is empty; a dark logo may need invert",
    )?;
    let (cw, ch) = (x1 - x0, y1 - y0);
    let mut dh = target_h;
    let mut dw = ((2 * cw * dh + ch) / (2 * ch)).max(1);
    if dw > max_w {
        dw = max_w;
        dh = ((2 * ch * dw + cw) / (2 * cw)).max(1)
    }
    fn weights(ns: usize, nd: usize) -> Vec<Vec<(usize, u64)>> {
        (0..nd)
            .map(|d| {
                let (lo, hi) = (d * ns, (d + 1) * ns);
                (lo / nd..ns.min(hi.div_ceil(nd)))
                    .filter_map(|s| {
                        let w = ((s + 1) * nd).min(hi) - (s * nd).max(lo);
                        (w > 0).then_some((s, w as u64))
                    })
                    .collect()
            })
            .collect()
    }
    let wx = weights(cw, dw);
    let wy = weights(ch, dh);
    let mut horizontal = vec![0u64; ch * dw];
    for y in 0..ch {
        for x in 0..dw {
            horizontal[y * dw + x] = wx[x]
                .iter()
                .map(|(s, w)| op[(y + y0) * width + x0 + s] as u64 * w)
                .sum()
        }
    }
    let total = (cw * ch) as u64;
    let mut rows = Vec::with_capacity(dw * dh);
    for row in wy {
        for x in 0..dw {
            let sum: u64 = row.iter().map(|(s, w)| horizontal[s * dw + x] * w).sum();
            rows.push(((sum + total / 2) / total) as u8)
        }
    }
    Ok(Mask {
        width: dw,
        height: dh,
        rows,
    })
}
pub fn arm_mov_r0(value: u32) -> Result<Vec<u8>> {
    for rot in 0..16 {
        let imm = value.rotate_left(2 * rot);
        if imm < 256 {
            return Ok((0xe3a00000 | (rot << 8) | imm).to_le_bytes().to_vec());
        }
    }
    Err(err(
        Code::E_PARAMETER,
        "position cannot be encoded as ARM immediate",
    ))
}
fn rb(b: &Build, at: usize, new: Vec<u8>, note: &str) -> Result<Value> {
    Ok(
        obj! {"op":"replace_bytes","space":"body","addr":h(at),"expect":hex(b.read("body",at,new.len())?),"new":hex(&new),"note":note},
    )
}
pub fn logo(
    b: &Build,
    mask: &Mask,
    keep_ring: bool,
    position: Option<(usize, usize)>,
    name: &str,
) -> Result<Recipe> {
    let t = b.profile.table("logo")?;
    let base = address(&t["body_base"])?;
    let word = |at: usize| -> Result<usize> {
        crate::codec::word(
            &b.image["body"].data,
            at.checked_sub(base)
                .ok_or_else(|| err(Code::E_BOUNDS, "header before body"))?,
        )
    };
    let headers = t["headers"]
        .as_array()
        .ok_or_else(|| err(Code::E_NO_TABLE, "logo headers missing"))?;
    for hd in headers {
        let a = address(&hd["addr"])?;
        require(
            word(a + 4)? == number(hd, "width")?
                && word(a + 8)? == number(hd, "height")?
                && word(a + 16)? == address(&hd["pointer"])?,
            Code::E_EXPECT_MISMATCH,
            "logo header is not stock",
        )?
    }
    let (w, ht) = (mask.width, mask.height);
    require(
        w > 0 && ht > 0 && w.checked_mul(ht) == Some(mask.rows.len()),
        Code::E_PARAMETER,
        "mask size mismatch",
    )?;
    let (x, y) = match position {
        Some(p) => p,
        None => (
            number(&obj! {"value":t["centre"][0].clone()}, "value")?
                .checked_sub(w / 2)
                .ok_or_else(|| err(Code::E_PARAMETER, "logo too wide"))?,
            number(&obj! {"value":t["centre"][1].clone()}, "value")?
                .checked_sub(ht / 2)
                .ok_or_else(|| err(Code::E_PARAMETER, "logo too tall"))?,
        ),
    };
    require(
        x.checked_add(w)
            .is_some_and(|e| e <= t["screen"][0].as_u64().unwrap_or(0) as usize)
            && y.checked_add(ht)
                .is_some_and(|e| e <= number(t, "subtitle_top").unwrap_or(0)),
        Code::E_PARAMETER,
        "logo does not fit above radio subtitle",
    )?;
    let region = b.profile.region(text(t, "region")?)?;
    let align = number(t, "placement_alignment")?;
    require(
        align.is_power_of_two(),
        Code::E_TABLE,
        "logo alignment invalid",
    )?;
    let at = (region.start + align - 1) & !(align - 1);
    let stride_align = number(t, "stride_alignment")?;
    let stride = (w + stride_align - 1) & !(stride_align - 1);
    let mut padded = vec![0; stride * ht];
    for row in 0..ht {
        padded[row * stride..row * stride + w].copy_from_slice(&mask.rows[row * w..row * w + w])
    }
    require(
        at + padded.len() <= region.end,
        Code::E_BUDGET,
        "logo does not fit padding region",
    )?;
    let hd = address(&headers[1]["addr"])?;
    let mut size = (w as u32).to_le_bytes().to_vec();
    size.extend_from_slice(&(ht as u32).to_le_bytes());
    let mut ops = vec![
        obj! {"op":"write_into_padding","region":region.id.clone(),"at":h(at),"bytes":hex(&padded),"note":format!("the {w}x{ht} mask, stride {stride}")},
        rb(b, hd + 4, size, "wordmark header: width, height")?,
        obj! {"op":"set_pointer","addr":h(hd+16),"expect":h(word(hd+16)?),"value":h(address(&t["pointer_base"])?+at-number(t,"pointer_bias")?),"note":"wordmark header: XIP pointer (data at pointer + 4)"},
        rb(
            b,
            address(&t["positions"]["word_x"])?,
            arm_mov_r0(x as u32)?,
            "splash renderer: wordmark x",
        )?,
        rb(
            b,
            address(&t["positions"]["word_y"])?,
            arm_mov_r0(y as u32)?,
            "wordmark y",
        )?,
    ];
    let ring = if keep_ring {
        let dx = t["ring_offset"][0]
            .as_i64()
            .ok_or_else(|| err(Code::E_TABLE, "ring_dx missing"))?;
        let dy = t["ring_offset"][1]
            .as_i64()
            .ok_or_else(|| err(Code::E_TABLE, "ring_dy missing"))?;
        let (rx, ry) = (x as i64 + dx, y as i64 + dy);
        require(
            rx >= 0 && ry >= 0,
            Code::E_PARAMETER,
            "ring would sit off screen",
        )?;
        ops.push(rb(
            b,
            address(&t["positions"]["ring_x"])?,
            arm_mov_r0(rx as u32)?,
            "ring x",
        )?);
        ops.push(rb(
            b,
            address(&t["positions"]["ring_y"])?,
            arm_mov_r0(ry as u32)?,
            "ring y",
        )?);
        Some((rx, ry))
    } else {
        let a = address(&headers[0]["addr"])?;
        let n = ((word(a + 4)? + 3) & !3) * word(a + 8)?;
        let at = word(a + 16)? + number(t, "pointer_bias")? - address(&t["pointer_base"])?;
        ops.push(obj!{"op":"replace_chunk_region","space":text(t,"space")?,"addr":h(at),"len":n,"expect_md5":md5(b.read(text(t,"space")?,at,n)?),"fill":0,"note":"the red ring's mask, zeroed: it draws nothing"});
        None
    };
    ops.retain(|o| o["op"].as_str() != Some("replace_bytes") || o["expect"] != o["new"]);
    let ring_text = ring
        .map(|(x, y)| format!("moves with it to ({x}, {y})"))
        .unwrap_or_else(|| "is removed".into());
    Recipe::generated(
        obj! {"fwmod":1,"id":format!("logo-{name}"),"title":"Boot logo","summary":format!("A {w}x{ht} logo in place of the ICOM wordmark at ({x},{y}); the red ring {ring_text}. Shown white: the splash paints every mask one colour."),"group":"logo","restricted":false,"default":"off","warnings":Vec::<Value>::new(),"firmware":vec![b.profile.identity.clone()],"generator":obj!{"name":"logo","version":1,"params":obj!{"width":w,"height":ht,"x":x,"y":y,"keep_ring":keep_ring,"mask_md5":md5(&mask.rows)}},"ops":ops},
    )
}
#[derive(Clone)]
struct Field {
    table: String,
    cap_group: String,
    index: usize,
    field: usize,
    pointer: usize,
    icon: Vec<u8>,
    text: Vec<u8>,
}
pub(super) fn validate_label_image(image: &crate::codec::Image, t: &Value) -> Result<()> {
    let entries = fields_image(image, t)?;
    for d in t["tables"].as_array().unwrap() {
        let family = text(d, "name")?.split('-').next().unwrap();
        let longest = entries
            .iter()
            .filter(|e| e.cap_group == family)
            .map(|e| e.text.len())
            .max();
        require(
            longest == Some(number(d, "max_length")?),
            Code::E_TABLE,
            "maximum label length differs from stock",
        )?;
    }
    Ok(())
}
fn fields(b: &Build, t: &Value) -> Result<Vec<Field>> {
    fields_image(&b.image, t)
}
fn fields_image(image: &crate::codec::Image, t: &Value) -> Result<Vec<Field>> {
    let mut result = Vec::new();
    let base = address(&t["body_base"])?;
    let body = &image["body"].data;
    let string = |p: usize| -> Option<&[u8]> {
        let rest = body.get(p.checked_sub(base)?..)?;
        Some(&rest[..rest.iter().position(|b| *b == 0)?])
    };
    for d in t["tables"]
        .as_array()
        .ok_or_else(|| err(Code::E_TABLE, "label tables missing"))?
    {
        let record = number(d, "record")?;
        let count = number(d, "count")?;
        let field = number(d, "field")?;
        let at = if d.get("base").is_some() {
            address(&d["base"])?
        } else {
            let loc = &d["locator"];
            let index = number(loc, "index")?;
            let anchor = text(loc, "anchor")?;
            let next = text(loc, "next")?;
            let mut hits = Vec::new();
            for off in (0..body.len().saturating_sub(3)).step_by(4) {
                let p = crate::codec::word(body, off)?;
                if string(p) == Some(anchor.as_bytes()) && off >= index * record + field {
                    let start = off - index * record - field;
                    if start
                        .checked_add(count * record)
                        .is_some_and(|e| e <= body.len())
                        && crate::codec::word(body, off + record).ok().and_then(string)
                            == Some(next.as_bytes())
                    {
                        hits.push(base + start);
                    }
                }
            }
            require(
                hits.len() == 1,
                Code::E_TABLE,
                "label locator must match exactly once",
            )?;
            hits[0]
        };
        let size = record
            .checked_mul(count)
            .ok_or_else(|| err(Code::E_TABLE, "label array overflow"))?;
        image
            .read("body", at, size)
            .map_err(|e| err(Code::E_TABLE, e.reason))?;
        let name = text(d, "name")?;
        for i in 0..count {
            let fa = at + i * record + field;
            let p = crate::codec::word(body, fa - base)?;
            if let Some(s) = string(p) {
                if s.is_empty() {
                    continue;
                }
                let n = usize::from(
                    d["icon"].as_bool() == Some(true) && (s[0] as usize) < number(t, "icon_below")?,
                );
                result.push(Field {
                    table: name.into(),
                    cap_group: name.split('-').next().unwrap().into(),
                    index: i + number(d, "index_base")?,
                    field: fa,
                    pointer: p,
                    icon: s[..n].to_vec(),
                    text: s[n..].to_vec(),
                });
            }
        }
    }
    // Screen title/label descriptors are visited interleaved by row (§10.4).
    result.sort_by_key(|e| {
        (
            match e.cap_group.as_str() {
                "catalog" => 0,
                "screen" => 1,
                "setting" => 2,
                _ => 3,
            },
            e.index,
            e.field,
        )
    });
    Ok(result)
}
fn tx_related(s: &str, _t: &Value) -> bool {
    let upper = s.to_ascii_uppercase();
    let word = |c: char| c.is_ascii_alphanumeric() || c == '_';
    for token in [
        "TX",
        "RF",
        "POWER",
        "PWR",
        "TUNER",
        "TUNE",
        "VOX",
        "SPLIT",
        "PTT",
        "TIME-OUT",
        "TIMER",
        "EMERGENCY",
        "ANT",
        "ALC",
        "DRIVE",
        "BAND EDGE",
        "INHIBIT",
        "KEY",
        "KEYING",
        "BK-IN",
        "SEND",
        "TRANSMIT",
    ] {
        for (i, _) in upper.match_indices(token) {
            let end = i + token.len();
            if (i == 0 || !word(upper.as_bytes()[i - 1] as char))
                && (end == upper.len() || !word(upper.as_bytes()[end] as char))
            {
                return true;
            }
        }
    }
    // The spec also treats a whole frequency token such as 4630KHZ as TX-related.
    upper.split(|c: char| !word(c)).any(|w| {
        w.strip_suffix("KHZ")
            .is_some_and(|s| !s.is_empty() && s.bytes().all(|b| b.is_ascii_digit()))
    })
}
pub fn labels(b: &Build, renames: &[(String, String)], allow_tx_related: bool) -> Result<Recipe> {
    let t = b.profile.table("labels")?;
    let entries = fields(b, t)?;
    let mut caps: BTreeMap<&str, usize> = BTreeMap::new();
    for e in &entries {
        let v = caps.entry(&e.cap_group).or_default();
        *v = (*v).max(e.text.len())
    }
    let words = b.image["body"]
        .data
        .chunks_exact(4)
        .map(|w| u32::from_le_bytes(w.try_into().unwrap()) as usize)
        .collect::<Vec<_>>();
    let mut refs = BTreeMap::<usize, usize>::new();
    for w in words {
        *refs.entry(w).or_default() += 1
    }
    let ram = b.profile.region(text(t, "relocation_region")?)?;
    let mut cursor = ram.start;
    let mut ops = Vec::new();
    let mut notes = Vec::new();
    let mut seen = BTreeSet::new();
    for (frm, to) in renames {
        require(seen.insert(frm), Code::E_PARAMETER, "label renamed twice")?;
        require(
            [frm, to]
                .iter()
                .all(|s| !s.is_empty() && s.bytes().all(|b| (32..=126).contains(&b))),
            Code::E_PARAMETER,
            "labels require printable ASCII",
        )?;
        let hits = entries
            .iter()
            .filter(|e| e.text == frm.as_bytes())
            .collect::<Vec<_>>();
        require(
            !hits.is_empty(),
            Code::E_PARAMETER,
            format!("no menu item is labelled {frm:?}"),
        )?;
        require(
            allow_tx_related || (!tx_related(frm, t) && !tx_related(to, t)),
            Code::E_PARAMETER,
            "transmit- or safety-related label requires allow_tx_related",
        )?;
        let limit = hits
            .iter()
            .map(|e| caps[e.cap_group.as_str()])
            .min()
            .unwrap();
        require(
            to.len() <= limit,
            Code::E_PARAMETER,
            format!("new label exceeds longest table text ({limit})"),
        )?;
        for p in hits.iter().map(|e| e.pointer).collect::<BTreeSet<_>>() {
            let group = hits
                .iter()
                .filter(|e| e.pointer == p)
                .copied()
                .collect::<Vec<_>>();
            let mut old = group[0].icon.clone();
            old.extend_from_slice(frm.as_bytes());
            old.push(0);
            let mut new = group[0].icon.clone();
            new.extend_from_slice(to.as_bytes());
            let interior = refs.range(p + 1..p + old.len()).next().is_some();
            let others = refs
                .get(&p)
                .copied()
                .unwrap_or(0)
                .saturating_sub(group.len());
            if new.len() < old.len() && !interior {
                new.resize(old.len(), 0);
                let names = group
                    .iter()
                    .map(|e| format!("{} {:#x}", e.table, e.index))
                    .collect::<Vec<_>>()
                    .join(", ");
                ops.push(obj!{"op":"replace_bytes","space":"body","addr":h(p),"expect":hex(&old),"new":hex(&new),"note":format!("\"{frm}\" -> \"{to}\" in place ({names})")});
                notes.push(format!(
                    "{frm} -> {to}: in place{}",
                    if others > 0 {
                        format!(", also wherever else it is used ({others} more)")
                    } else {
                        String::new()
                    }
                ));
            } else {
                new.push(0);
                let align = number(t, "alignment")?;
                let at = (cursor + align - 1) & !(align - 1);
                require(
                    at + new.len() <= ram.end,
                    Code::E_BUDGET,
                    "new labels do not fit RAM region",
                )?;
                cursor = at + new.len();
                ops.push(obj!{"op":"write_into_padding","region":ram.id.clone(),"at":h(at),"bytes":hex(&new),"note":format!("\"{to}\"")});
                for e in group {
                    ops.push(obj!{"op":"set_pointer","addr":h(e.field),"expect":h(p),"value":h(at),"note":format!("{} {:#x}: \"{frm}\" -> \"{to}\"",e.table,e.index)})
                }
                notes.push(format!(
                    "{frm} -> {to}: relocated{}",
                    if others > 0 {
                        format!("; {others} other reference(s) keep \"{frm}\"")
                    } else {
                        String::new()
                    }
                ));
            }
        }
    }
    Recipe::generated(
        obj! {"fwmod":1,"id":"labels","title":"Menu labels","summary":notes.join("; "),"group":"labels","restricted":false,"default":"off","warnings":vec![Value::from("Labels must not misdescribe what an item does. Do not rename transmit- or safety-related items (TX, power, tuner, VOX, split, time-out timers, emergency) so that their meaning changes; the radio's behaviour is not changed by a label, only what it says.")],"firmware":vec![b.profile.identity.clone()],"generator":obj!{"name":"labels","version":1,"params":obj!{"renames":renames.iter().map(|(a,b)|Value::Array(vec![a.clone().into(),b.clone().into()])).collect::<Vec<_>>(),"allow_tx_related":allow_tx_related}},"ops":ops},
    )
}

pub(super) fn signature_hits(body: &[u8], signature: &Value) -> Result<Vec<usize>> {
    let pairs = signature
        .as_array()
        .ok_or_else(|| err(Code::E_TABLE, "signature missing"))?
        .iter()
        .map(|p| Ok((address(&p[0])? as u32, address(&p[1])? as u32)))
        .collect::<Result<Vec<_>>>()?;
    let words = body
        .chunks_exact(4)
        .map(|w| u32::from_le_bytes(w.try_into().unwrap()))
        .collect::<Vec<_>>();
    if pairs.is_empty() || pairs.len() > words.len() {
        return Ok(Vec::new());
    }
    Ok(words
        .windows(pairs.len())
        .enumerate()
        .filter(|(_, w)| w.iter().zip(&pairs).all(|(w, (v, m))| w & m == *v))
        .map(|(i, _)| i * 4)
        .collect())
}
pub(super) fn scan(body: &[u8], t: &Value) -> Result<(usize, usize)> {
    let heads = signature_hits(body, &t["scan_head"])?;
    require(heads.len() == 1, Code::E_TABLE, "scan head must match once")?;
    let start = heads[0];
    let tails = signature_hits(body, &t["scan_tail"])?;
    let tails = tails
        .into_iter()
        .filter(|i| *i >= start && *i < start + 64 * 4)
        .collect::<Vec<_>>();
    require(
        tails.len() == 1,
        Code::E_TABLE,
        "scan tail must match once within 64 words",
    )?;
    let s = tails[0] + 4;
    let literal = s + 8 + (crate::codec::word(body, s)? & 0xfff);
    require(
        literal >= start + 8 && literal - (start + 8) < 0x1000 && literal + 4 <= body.len(),
        Code::E_TABLE,
        "scan literal outside PC-relative range",
    )?;
    Ok((start, literal))
}
pub(super) fn remap(body: &[u8], t: &Value) -> Result<usize> {
    let off = number(t, "remap_offset")?;
    let hits = signature_hits(body, &t["remap"])?;
    let hits = hits
        .into_iter()
        .filter_map(|p| p.checked_add(off))
        .filter(|p| crate::codec::word(body, *p).ok() == Some(address(&t["mov_stock"]).unwrap()))
        .collect::<Vec<_>>();
    require(hits.len() == 1, Code::E_TABLE, "TX remap must match once")?;
    Ok(hits[0])
}
pub fn region(b: &Build, name: &str) -> Result<Recipe> {
    let t = b.profile.table("region")?;
    let r = t["regions_by_name"]
        .get(name)
        .ok_or_else(|| err(Code::E_PARAMETER, "unknown market region"))?;
    let body = &b.image["body"].data;
    let (start, literal) = scan(body, t)?;
    let base = address(&t["body_base"])?;
    let mut d = address(&t["common_diodes"])? as u32;
    for diode in r["extra_diodes"].as_array().unwrap() {
        let diode = diode.as_u64().unwrap() as u32 - 401;
        d |= 1 << (8 * (diode % 3) + diode / 3);
    }
    let off = literal - (start + 8);
    let words = [
        0xe59f1000 | off as u32,
        0xe3000000 | ((d & 0xf000) << 4) | (d & 0xfff),
        0xe3400000 | ((d >> 12) & 0xf0000) | ((d >> 16) & 0xfff),
        0xe5810000,
        0xe12fff1e,
    ];
    let new = words
        .into_iter()
        .flat_map(u32::to_le_bytes)
        .collect::<Vec<_>>();
    let op = obj! {"op":"replace_bytes","space":"body","addr":h(base+start),"expect":hex(&body[start..start+20]),"new":hex(&new),"note":format!("diode_matrix_scan: store {d:#08x} instead of scanning")};
    Recipe::generated(
        obj! {"fwmod":1,"id":format!("region-{name}"),"title":format!("Band plan: {} ({})",name.to_ascii_uppercase(),text(r,"number")?),"summary":format!("Transmit band plan of the {} version ({}, region code {}): {}. Overrides the configuration diode scan with that version's diodes ({d:#08x}).",name.to_ascii_uppercase(),text(r,"number")?,number(r,"code")?,text(r,"plan")?),"group":"region","restricted":false,"default":"off","warnings":vec![t["region_warning"].clone()],"firmware":vec![b.profile.identity.clone()],"generator":obj!{"name":"region","version":1,"params":obj!{"region":name}},"ops":vec![op]},
    )
}
pub fn gc_tx(b: &Build) -> Result<Recipe> {
    let t = b.profile.table("gc-tx")?;
    let at = address(&t["body_base"])? + remap(&b.image["body"].data, t)?;
    let op = rb(
        b,
        at,
        (address(&t["mov_general"])? as u32).to_le_bytes().to_vec(),
        "TX-table remap: D419+D422 fitted -> selector 3 (0.1-74.8 MHz)",
    )?;
    Recipe::generated(
        obj! {"fwmod":1,"id":"gc-tx","title":"General-coverage transmit (0.1-74.8 MHz)","summary":"The firmware equivalent of removing D422: the TX-table selector picks the continuous 0.1-74.8 MHz table instead of the region's band plan. Receive is unchanged (already 0.03-74.8 MHz).","restricted":true,"default":"off","warnings":vec![t["general_warning"].clone()],"firmware":vec![b.profile.identity.clone()],"generator":obj!{"name":"gc-tx","version":1,"params":obj!{}},"ops":vec![op]},
    )
}
