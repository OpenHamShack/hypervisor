use crate::{
    Code, Profile, Result,
    codec::Image,
    data::{ASSETS, FEATURES},
    require,
};
pub fn validate(p: &Profile, image: Option<&Image>) -> Result<()> {
    require(
        p.codec.name() == "ic9700-rza1-v1"
            && p.model() == "IC-9700"
            && !p.version().trim().is_empty(),
        Code::E_TABLE,
        "IC-9700 model/version/codec",
    )?;
    require(
        p.regions.is_empty() && p.features.as_object().is_some_and(|f| f.is_empty()),
        Code::E_TABLE,
        "no IC-9700 writable regions or feature strategies are proved",
    )?;
    let reasons = p.unavailable.as_object().unwrap();
    require(
        reasons.len() == FEATURES.len()
            && FEATURES.iter().all(|f| {
                reasons
                    .get(*f)
                    .and_then(|v| v.as_str())
                    .is_some_and(|s| !s.trim().is_empty())
            }),
        Code::E_TABLE,
        "every standard feature needs an omission reason",
    )?;
    for name in ASSETS {
        let asset = &p.assets[name];
        let entries: Vec<_> = asset
            .as_array()
            .map(|a| a.iter().collect())
            .unwrap_or_else(|| vec![asset]);
        require(!entries.is_empty(), Code::E_TABLE, "empty placements")?;
        for record in entries {
            let container = record["placement"].as_str() == Some("container");
            let fields = record.as_object().unwrap();
            require(
                fields.len() == if container { 4 } else { 3 }
                    && fields
                        .values()
                        .all(|v| v.as_str().is_some_and(|s| !s.trim().is_empty()))
                    && (!container || record["domain"].as_str() == Some("main")),
                Code::E_TABLE,
                "invalid IC-9700 placement; no writable space exists",
            )?;
        }
    }
    if let Some(image) = image {
        require(
            image.spaces.is_empty()
                && image.domains.len() == 1
                && image.domains[0].name == "main"
                && !image.domains[0].editable,
            Code::E_TABLE,
            "read-only main domain required",
        )?;
        // Identity is the bring-your-own table's; cross-check it generically
        // against the decoded file. The model is the codec's declared model and
        // the container MD5 is computed from the supplied file; no version, tag
        // or digest is hardcoded here.
        require(
            p.identity["model"] == image.metadata["model"]
                && p.identity["container_md5"] == image.metadata["container_md5"],
            Code::E_TABLE,
            "identity disagrees with decoded stock",
        )?;
        p.check_image(image)?;
    }
    Ok(())
}
