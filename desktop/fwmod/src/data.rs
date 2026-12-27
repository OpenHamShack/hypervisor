//! Schema-1 release tables. Identity is authoritative; paths are only for people.
use crate::{
    Code, Result,
    codec::{ContainerCodec, Image},
    err,
    json::{self, Value},
    obj,
    recipe::{address, hash, keys, number, text},
    require,
};
use std::{collections::BTreeMap, path::Path, sync::Arc};
pub const FEATURES: [&str; 7] = [
    "region",
    "gc-tx",
    "logo",
    "labels",
    "loader",
    "menu-tiles",
    "fonts",
];
pub const ASSETS: [&str; 6] = [
    "boot_logo",
    "menu_tiles",
    "fonts",
    "label_text",
    "coverage_tables",
    "code",
];
#[derive(Clone, Debug)]
pub struct Region {
    pub id: String,
    pub space: String,
    pub kind: String,
    pub start: usize,
    pub end: usize,
    pub evidence: String,
}
#[derive(Clone)]
pub struct Profile {
    pub identity: Value,
    pub facts: Value,
    pub regions: Vec<Region>,
    pub features: Value,
    pub assets: Value,
    pub unavailable: Value,
    pub codec: Arc<dyn ContainerCodec>,
}
fn nonempty<'a>(v: &'a Value, k: &str) -> Result<&'a str> {
    let s = text(v, k)?;
    require(!s.is_empty(), Code::E_TABLE, format!("empty {k}"))?;
    Ok(s)
}
fn object(v: &Value) -> Result<&BTreeMap<String, Value>> {
    v.as_object()
        .ok_or_else(|| err(Code::E_TABLE, "expected table object"))
}
fn placements(v: &Value) -> Vec<&Value> {
    v.as_array()
        .map(|a| a.iter().collect())
        .unwrap_or_else(|| vec![v])
}
impl Profile {
    pub fn load(raw: &[u8]) -> Result<Self> {
        let v = json::parse(raw).map_err(|e| err(Code::E_TABLE, e.reason))?;
        let codec =
            crate::radios::get_codec(text(&v, "codec").map_err(|e| err(Code::E_TABLE, e.reason))?)?;
        Self::from_value(v, codec)
    }
    /// Explicit codec injection supports radio contributions and test-only codecs.
    pub fn from_value(v: Value, codec: Arc<dyn ContainerCodec>) -> Result<Self> {
        Self::parse(v, codec).map_err(|e| {
            if matches!(e.code, Code::E_CODEC | Code::E_WRONG_RADIO) {
                e
            } else {
                err(Code::E_TABLE, e.reason)
            }
        })
    }
    fn parse(v: Value, codec: Arc<dyn ContainerCodec>) -> Result<Self> {
        keys(
            &v,
            &[
                "fwmod_table",
                "firmware",
                "codec",
                "facts",
                "regions",
                "assets",
                "features",
                "unavailable",
            ],
        )?;
        require(
            v["fwmod_table"].as_u64() == Some(1),
            Code::E_TABLE,
            "unsupported table version",
        )?;
        keys(&v["firmware"], &["model", "version", "container_md5"])?;
        nonempty(&v["firmware"], "model")?;
        nonempty(&v["firmware"], "version")?;
        require(
            hash(text(&v["firmware"], "container_md5")?),
            Code::E_TABLE,
            "invalid stock MD5",
        )?;
        require(
            text(&v, "codec")? == codec.name(),
            Code::E_CODEC,
            "table codec is not registered",
        )?;
        // Model agreement is checked against the decoded stock by Build, too.
        require(
            text(&v["firmware"], "model")? == codec.model(),
            Code::E_WRONG_RADIO,
            "codec and table model differ",
        )?;
        object(&v["facts"])?;
        let mut regions: Vec<Region> = Vec::new();
        for r in v["regions"]
            .as_array()
            .ok_or_else(|| err(Code::E_TABLE, "regions must be an array"))?
        {
            keys(r, &["id", "space", "kind", "start", "end", "evidence"])?;
            let r = Region {
                id: nonempty(r, "id")?.into(),
                space: nonempty(r, "space")?.into(),
                kind: text(r, "kind")?.into(),
                start: address(&r["start"])?,
                end: address(&r["end"])?,
                evidence: nonempty(r, "evidence")?.into(),
            };
            require(
                matches!(r.kind.as_str(), "padding" | "free-ram")
                    && r.start < r.end
                    && !regions.iter().any(|x| x.id == r.id),
                Code::E_TABLE,
                "invalid or duplicate region",
            )?;
            regions.push(r);
        }
        let assets = object(&v["assets"])?;
        require(
            assets.len() == ASSETS.len() && ASSETS.iter().all(|a| assets.contains_key(*a)),
            Code::E_TABLE,
            "declare all six asset classes",
        )?;
        for a in assets.values() {
            let ps = placements(a);
            require(!ps.is_empty(), Code::E_TABLE, "empty asset placements")?;
            for p in ps {
                keys(p, &["placement", "location", "evidence", "domain", "space"])?;
                nonempty(p, "location")?;
                nonempty(p, "evidence")?;
                match text(p, "placement")? {
                    "container" => {
                        nonempty(p, "domain")?;
                        if p.get("space").is_some() {
                            nonempty(p, "space")?;
                        }
                    }
                    "factory" => require(
                        p.get("domain").is_none() && p.get("space").is_none(),
                        Code::E_TABLE,
                        "factory asset cannot claim a domain or space",
                    )?,
                    _ => return Err(err(Code::E_TABLE, "invalid placement")),
                }
            }
        }
        let features = object(&v["features"])?;
        let unavailable = object(&v["unavailable"])?;
        for (name, reason) in unavailable {
            require(
                !features.contains_key(name) && reason.as_str().is_some_and(|s| !s.is_empty()),
                Code::E_TABLE,
                "invalid unavailable reason",
            )?;
        }
        for name in FEATURES {
            require(
                features.contains_key(name) || unavailable.contains_key(name),
                Code::E_TABLE,
                format!("missing reason for {name}"),
            )?;
        }
        for (name, f) in features {
            nonempty(f, "strategy")?;
            nonempty(f, "evidence")?;
            let cs = f["asset_classes"]
                .as_array()
                .ok_or_else(|| err(Code::E_TABLE, "feature asset classes missing"))?;
            require(
                !cs.is_empty()
                    && cs
                        .iter()
                        .all(|a| a.as_str().is_some_and(|s| ASSETS.contains(&s))),
                Code::E_TABLE,
                "unknown asset dependency",
            )?;
            if let Some(rs) = f.get("regions") {
                for r in rs
                    .as_array()
                    .ok_or_else(|| err(Code::E_TABLE, "required regions must be array"))?
                {
                    require(
                        r.as_str()
                            .is_some_and(|id| regions.iter().any(|r| r.id == id)),
                        Code::E_TABLE,
                        "feature needs undeclared region",
                    )?;
                }
            }
            if let Some(cs) = f.get("checks") {
                for c in cs
                    .as_array()
                    .ok_or_else(|| err(Code::E_TABLE, "checks must be array"))?
                {
                    keys(c, &["space", "addr", "length", "md5"])?;
                    nonempty(c, "space")?;
                    address(&c["addr"])?;
                    require(
                        number(c, "length")? > 0 && hash(text(c, "md5")?),
                        Code::E_TABLE,
                        "bad evidence check",
                    )?;
                }
            }
            if name == "gc-tx" {
                require(
                    f["restricted"].as_bool() == Some(true) && f["default"].as_str() == Some("off"),
                    Code::E_TABLE,
                    "general TX must be restricted and default off",
                )?;
            }
        }
        let p = Self {
            identity: v["firmware"].clone(),
            facts: v["facts"].clone(),
            regions,
            features: v["features"].clone(),
            assets: v["assets"].clone(),
            unavailable: v["unavailable"].clone(),
            codec,
        };
        p.codec.validate_table(&p, None)?;
        Ok(p)
    }
    pub fn model(&self) -> &str {
        self.identity["model"].as_str().unwrap()
    }
    pub fn version(&self) -> &str {
        self.identity["version"].as_str().unwrap()
    }
    pub fn region(&self, id: &str) -> Result<&Region> {
        self.regions
            .iter()
            .find(|r| r.id == id)
            .ok_or_else(|| err(Code::E_NO_TABLE, format!("no region {id}")))
    }
    pub fn asset(&self, class: &str) -> Result<()> {
        let a = self
            .assets
            .get(class)
            .ok_or_else(|| err(Code::E_NO_TABLE, format!("no placement for {class}")))?;
        for p in placements(a) {
            if p["placement"].as_str() == Some("factory") {
                return Err(err(
                    Code::E_ASSET_NOT_IN_CONTAINER,
                    format!("{class}: {}", text(p, "location")?),
                ));
            }
        }
        Ok(())
    }
    pub fn table(&self, name: &str) -> Result<&Value> {
        // Placement wins even when the feature is absent.
        let fallback: &[&str] = match name {
            "logo" => &["boot_logo", "code"],
            "menu-tiles" => &["menu_tiles", "code"],
            "fonts" => &["fonts"],
            "labels" => &["label_text", "code"],
            "region" | "gc-tx" => &["coverage_tables", "code"],
            "loader" => &["code", "label_text", "menu_tiles"],
            _ => &[],
        };
        if let Some(f) = self.features.get(name) {
            for a in f["asset_classes"].as_array().into_iter().flatten() {
                self.asset(a.as_str().unwrap())?;
            }
            Ok(f)
        } else {
            for a in fallback {
                self.asset(a)?;
            }
            Err(err(
                Code::E_NO_TABLE,
                self.unavailable[name]
                    .as_str()
                    .unwrap_or("no proven table for this feature"),
            ))
        }
    }
    pub fn feature_status(&self, name: &str) -> Value {
        match self.table(name) {
            Ok(_) => obj! {"status":"available"},
            Err(e) => obj! {"status":"unavailable","code":format!("{:?}",e.code),"reason":e.reason},
        }
    }
    pub fn capabilities(&self) -> Value {
        Value::Object(
            FEATURES
                .iter()
                .map(|n| (n.to_string(), self.feature_status(n)))
                .collect(),
        )
    }
    pub fn check_image(&self, image: &Image) -> Result<()> {
        (|| {
            for a in object(&self.assets)?.values() {
                for p in placements(a) {
                    if p["placement"].as_str() != Some("container") {
                        continue;
                    }
                    let domain = text(p, "domain")?;
                    require(
                        image.domains.iter().any(|d| d.name == domain),
                        Code::E_TABLE,
                        "asset domain missing",
                    )?;
                    if let Some(s) = p["space"].as_str() {
                        require(
                            image.space(s)?.domain == domain,
                            Code::E_TABLE,
                            "asset space/domain mismatch",
                        )?;
                    }
                }
            }
            for f in object(&self.features)?.values() {
                for c in f["checks"].as_array().into_iter().flatten() {
                    let got = image.read(
                        text(c, "space")?,
                        address(&c["addr"])?,
                        number(c, "length")?,
                    )?;
                    require(
                        Some(crate::md5(got).as_str()) == c["md5"].as_str(),
                        Code::E_TABLE,
                        "table evidence MD5 differs from stock",
                    )?;
                }
            }
            Ok(())
        })()
        .map_err(|e: crate::Error| err(Code::E_TABLE, e.reason))
    }
}
pub struct Catalogue {
    pub profiles: Vec<Profile>,
    pub recipes: Vec<crate::Recipe>,
}
impl Catalogue {
    /// The public tree bundles no Icom tables or recipes; the build script
    /// emits an empty table list and this returns an empty catalogue. Supply
    /// your own tables and recipes through `load(dir)`.
    pub fn bundled() -> Result<Self> {
        let mut c = Self {
            profiles: Vec::new(),
            recipes: Vec::new(),
        };
        for raw in include!(concat!(env!("OUT_DIR"), "/tables.rs")) {
            c.add_profile(raw)?;
        }
        Ok(c)
    }
    pub fn load(dir: &Path) -> Result<Self> {
        fn files(dir: &Path, out: &mut Vec<std::path::PathBuf>) -> Result<()> {
            for e in std::fs::read_dir(dir).map_err(|e| err(Code::E_TABLE, e.to_string()))? {
                let p = e.map_err(|e| err(Code::E_TABLE, e.to_string()))?.path();
                if p.is_dir() {
                    files(&p, out)?
                } else if p.extension().is_some_and(|s| s == "json") {
                    out.push(p);
                }
            }
            Ok(())
        }
        let mut c = Self {
            profiles: Vec::new(),
            recipes: Vec::new(),
        };
        let mut ps = Vec::new();
        files(&dir.join("radios"), &mut ps)?;
        ps.sort();
        for p in ps {
            c.add_profile(&std::fs::read(p).map_err(|e| err(Code::E_TABLE, e.to_string()))?)?;
        }
        let mut ps = Vec::new();
        if dir.join("recipes").is_dir() {
            files(&dir.join("recipes"), &mut ps)?;
        }
        ps.sort();
        for p in ps {
            c.recipes.push(crate::Recipe::load(
                &std::fs::read(p).map_err(|e| err(Code::E_RECIPE, e.to_string()))?,
            )?);
        }
        Ok(c)
    }
    fn add_profile(&mut self, raw: &[u8]) -> Result<()> {
        let p = Profile::load(raw)?;
        require(
            !self
                .profiles
                .iter()
                .any(|x| x.identity["container_md5"] == p.identity["container_md5"]),
            Code::E_TABLE,
            "duplicate stock MD5",
        )?;
        self.profiles.push(p);
        Ok(())
    }
    pub fn identify(&self, stock: &[u8]) -> Result<Profile> {
        let hash = crate::md5(stock);
        self.profiles.iter().find(|p|p.identity["container_md5"].as_str()==Some(&hash)).cloned()
            .ok_or_else(||err(Code::E_UNKNOWN_FIRMWARE,format!("no recipe table for this radio yet, or no exact stock release match (MD5 {hash})")))
    }
    pub fn for_profile(&self, p: &Profile) -> Vec<&crate::Recipe> {
        self.recipes
            .iter()
            .filter(|r| {
                r.data()["firmware"]
                    .as_array()
                    .unwrap()
                    .contains(&p.identity)
            })
            .collect()
    }
    /// A capability query for a supplied file validates its complete stock first.
    pub fn capabilities(&self, stock: &[u8]) -> Result<Value> {
        let build = crate::Build::new(stock, self.identify(stock)?, false)?;
        Ok(build.profile.capabilities())
    }
}
