use super::{BODY_BASE, RAM_END, RAM_START};
use crate::{
    Code, Profile, Result,
    codec::Image,
    md5,
    recipe::{address, hash, number, text},
    require,
};
pub fn validate(p: &Profile, image: Option<&Image>) -> Result<()> {
    require(
        p.model() == "IC-705" && !p.version().trim().is_empty(),
        Code::E_TABLE,
        "IC-705 model/version",
    )?;
    require(
        p.features.as_object().is_some_and(|f| f.is_empty()),
        Code::E_TABLE,
        "no IC-705 feature strategy is proved",
    )?;
    require(
        p.regions.len() == 1,
        Code::E_TABLE,
        "only the marker-proved RAM region is permitted",
    )?;
    let r = &p.regions[0];
    require(
        r.id == "fwmod-ram"
            && r.space == "body"
            && r.kind == "free-ram"
            && (r.start, r.end) == (RAM_START, RAM_END)
            && !r.evidence.is_empty(),
        Code::E_TABLE,
        "free RAM bounds/evidence differ",
    )?;
    for field in ["body", "header", "ej_lock"] {
        require(
            p.facts[field].as_object().is_some(),
            Code::E_TABLE,
            format!("missing {field} evidence"),
        )?;
    }
    let checks = p.facts["ej_lock"]["checks"]
        .as_array()
        .ok_or_else(|| crate::err(Code::E_TABLE, "missing E/J checks"))?;
    require(
        checks.len() == 2,
        Code::E_TABLE,
        "both E/J codes must be recorded",
    )?;
    // Generic evidence structure only: each record declares its own length and
    // MD5, and the body/E-J records declare the address they cover. No stock
    // offset, body length or per-build address is pinned here; the declared MD5s
    // are cross-checked against the supplied image below.
    for c in [&p.facts["body"]].into_iter().chain(checks.iter()) {
        address(&c["addr"])?;
    }
    for c in [&p.facts["body"], &p.facts["header"]]
        .into_iter()
        .chain(checks)
    {
        require(
            number(c, "length")? > 0 && hash(text(c, "md5")?),
            Code::E_TABLE,
            "invalid evidence length/MD5",
        )?;
        if let Some(a) = c.get("addr") {
            address(a)?;
        }
    }
    if let Some(image) = image {
        require(
            p.facts["header"]["md5"] == image.metadata["header_md5"],
            Code::E_TABLE,
            "header evidence differs",
        )?;
        for c in [&p.facts["body"]].into_iter().chain(checks) {
            let at = address(&c["addr"])?;
            let n = number(c, "length")?;
            let body = &image.space("body")?.data;
            let data = at
                .checked_sub(BODY_BASE)
                .and_then(|pos| pos.checked_add(n).and_then(|end| body.get(pos..end)))
                .ok_or_else(|| crate::err(Code::E_TABLE, "evidence outside body"))?;
            require(
                Some(md5(data).as_str()) == c["md5"].as_str(),
                Code::E_TABLE,
                "body/E-J evidence differs",
            )?;
        }
        let mut names = image
            .domains
            .iter()
            .map(|d| d.name.as_str())
            .collect::<Vec<_>>();
        names.sort_unstable();
        require(
            names == ["dsp", "main", "subcpu", "wlan"]
                && image.spaces.len() == 1
                && image.spaces.contains_key("body"),
            Code::E_TABLE,
            "unproved domain/space set",
        )?;
    }
    Ok(())
}
