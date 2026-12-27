use crate::{
    Code, Result, err,
    json::{self, Value},
    md5, require,
};
pub fn text<'a>(v: &'a Value, key: &str) -> Result<&'a str> {
    v[key]
        .as_str()
        .ok_or_else(|| err(Code::E_RECIPE, format!("{key} must be a string")))
}
pub fn number(v: &Value, key: &str) -> Result<usize> {
    v[key]
        .as_u64()
        .and_then(|n| usize::try_from(n).ok())
        .ok_or_else(|| err(Code::E_RECIPE, format!("{key} must be an unsigned count")))
}
pub fn address(v: &Value) -> Result<usize> {
    let s = v
        .as_str()
        .ok_or_else(|| err(Code::E_HEX, "address must be lowercase hex"))?;
    require(
        s.starts_with("0x")
            && s.len() > 2
            && s[2..]
                .bytes()
                .all(|b| b.is_ascii_digit() || (b'a'..=b'f').contains(&b)),
        Code::E_HEX,
        "invalid lowercase hex address",
    )?;
    usize::from_str_radix(&s[2..], 16)
        .map_err(|_| err(Code::E_RECIPE, "address exceeds platform range"))
}
pub fn bytes(v: &Value) -> Result<Vec<u8>> {
    let s = v
        .as_str()
        .ok_or_else(|| err(Code::E_HEX, "byte string must be lowercase hex"))?;
    require(
        s.len() % 2 == 0
            && s.bytes()
                .all(|b| b.is_ascii_digit() || (b'a'..=b'f').contains(&b)),
        Code::E_HEX,
        "byte string must be even lowercase hex",
    )?;
    Ok(s.as_bytes()
        .chunks_exact(2)
        .map(|c| u8::from_str_radix(std::str::from_utf8(c).unwrap(), 16).unwrap())
        .collect())
}
pub fn hash(s: &str) -> bool {
    s.len() == 32
        && s.bytes()
            .all(|b| b.is_ascii_digit() || (b'a'..=b'f').contains(&b))
}
pub fn keys(v: &Value, allowed: &[&str]) -> Result<()> {
    let o = v
        .as_object()
        .ok_or_else(|| err(Code::E_RECIPE, "expected JSON object"))?;
    for k in o.keys() {
        require(
            allowed.contains(&k.as_str()),
            Code::E_RECIPE,
            format!("unknown key {k}"),
        )?
    }
    Ok(())
}
#[derive(Clone, Debug, PartialEq)]
pub struct Recipe {
    pub(crate) data: Value,
    pub file_md5: String,
}
impl Recipe {
    pub fn load(raw: &[u8]) -> Result<Self> {
        let data = json::parse(raw)?;
        validate(&data)?;
        Ok(Self {
            data,
            file_md5: md5(raw),
        })
    }
    pub fn generated(v: Value) -> Result<Self> {
        Self::load(json::pretty(&v).as_bytes())
    }
    pub fn data(&self) -> &Value {
        &self.data
    }
    pub fn id(&self) -> &str {
        self.data["id"].as_str().unwrap()
    }
    pub fn canonical(&self) -> String {
        json::pretty(&self.data)
    }
    pub fn restricted(&self) -> bool {
        self.data["restricted"].as_bool().unwrap()
    }
    pub fn warnings(&self) -> Vec<&str> {
        self.data["warnings"]
            .as_array()
            .unwrap()
            .iter()
            .map(|v| v.as_str().unwrap())
            .collect()
    }
    pub fn affects_transmit(&self) -> bool {
        self.restricted() || self.data["group"].as_str() == Some("region")
    }
}
pub fn validate(v: &Value) -> Result<()> {
    keys(
        v,
        &[
            "fwmod",
            "id",
            "title",
            "summary",
            "group",
            "restricted",
            "default",
            "warnings",
            "firmware",
            "generator",
            "ops",
        ],
    )?;
    require(
        v["fwmod"].as_u64() == Some(1),
        Code::E_RECIPE,
        "unsupported fwmod version",
    )?;
    for k in ["id", "title", "summary"] {
        require(
            !text(v, k)?.is_empty(),
            Code::E_RECIPE,
            format!("missing {k}"),
        )?
    }
    let id = text(v, "id")?;
    require(
        id.bytes().enumerate().all(|(i, b)| {
            b.is_ascii_lowercase() || b.is_ascii_digit() || (i > 0 && (b == b'.' || b == b'-'))
        }),
        Code::E_RECIPE,
        "invalid recipe id",
    )?;
    let restricted = v["restricted"]
        .as_bool()
        .ok_or_else(|| err(Code::E_RECIPE, "restricted must be boolean"))?;
    let default = text(v, "default")?;
    require(
        matches!(default, "on" | "off") && (!restricted || default == "off"),
        Code::E_RECIPE,
        "restricted recipes must default off",
    )?;
    let warnings = v["warnings"]
        .as_array()
        .ok_or_else(|| err(Code::E_RECIPE, "warnings must be array"))?;
    require(
        warnings.iter().all(|v| v.as_str().is_some()) && (!restricted || !warnings.is_empty()),
        Code::E_RECIPE,
        "restricted recipe requires warnings",
    )?;
    if let Some(g) = v.get("group") {
        require(g.as_str().is_some(), Code::E_RECIPE, "group must be string")?
    }
    if let Some(g) = v.get("generator") {
        keys(g, &["name", "version", "params"])?;
        text(g, "name")?;
        number(g, "version")?;
        require(
            g["params"].as_object().is_some(),
            Code::E_RECIPE,
            "generator params must be object",
        )?
    }
    let fw = v["firmware"]
        .as_array()
        .ok_or_else(|| err(Code::E_RECIPE, "firmware must be array"))?;
    require(
        !fw.is_empty(),
        Code::E_RECIPE,
        "firmware identities missing",
    )?;
    for f in fw {
        keys(f, &["model", "version", "container_md5"])?;
        text(f, "model")?;
        text(f, "version")?;
        require(
            hash(text(f, "container_md5")?),
            Code::E_RECIPE,
            "invalid firmware MD5",
        )?
    }
    let ops = v["ops"]
        .as_array()
        .ok_or_else(|| err(Code::E_RECIPE, "ops must be array"))?;
    require(!ops.is_empty(), Code::E_RECIPE, "recipe has no operations")?;
    for op in ops {
        let kind = text(op, "op")?;
        let allowed: &[&str] = match kind {
            "replace_bytes" => &["op", "note", "space", "addr", "expect", "new"],
            "replace_chunk_region" => &[
                "op",
                "note",
                "space",
                "addr",
                "len",
                "expect_md5",
                "expect_fill",
                "new",
                "fill",
            ],
            "write_into_padding" => &["op", "note", "region", "at", "bytes"],
            "set_pointer" => &["op", "note", "space", "addr", "expect", "value"],
            _ => return Err(err(Code::E_RECIPE, "unknown operation")),
        };
        keys(op, allowed)?;
        if let Some(n) = op.get("note") {
            require(n.as_str().is_some(), Code::E_RECIPE, "note must be text")?
        }
        match kind {
            "replace_bytes" => {
                space(op)?;
                address(&op["addr"])?;
                let a = bytes(&op["expect"])?;
                let b = bytes(&op["new"])?;
                require(
                    !a.is_empty() && a.len() == b.len(),
                    Code::E_REPLACE_LENGTH,
                    "replacement lengths differ",
                )?;
                require(
                    a.len() <= 256,
                    Code::E_EXPECT_TOO_LONG,
                    "replace_bytes quotes more than 256 original bytes",
                )?
            }
            "replace_chunk_region" => {
                space(op)?;
                address(&op["addr"])?;
                let n = number(op, "len")?;
                require(
                    (1..=1048576).contains(&n),
                    Code::E_RECIPE,
                    "invalid chunk length",
                )?;
                require(
                    op.get("expect_md5").is_some() != op.get("expect_fill").is_some(),
                    Code::E_RECIPE,
                    "choose one expectation",
                )?;
                require(
                    op.get("new").is_some() != op.get("fill").is_some(),
                    Code::E_RECIPE,
                    "choose new or fill",
                )?;
                if op.get("expect_md5").is_some() {
                    require(
                        hash(text(op, "expect_md5")?),
                        Code::E_RECIPE,
                        "invalid expectation MD5",
                    )?
                }
                for k in ["expect_fill", "fill"] {
                    if op.get(k).is_some() {
                        require(number(op, k)? <= 255, Code::E_RECIPE, "fill must fit byte")?
                    }
                }
                if op.get("new").is_some() {
                    require(
                        bytes(&op["new"])?.len() == n,
                        Code::E_RECIPE,
                        "new chunk length mismatch",
                    )?
                }
            }
            "write_into_padding" => {
                text(op, "region")?;
                address(&op["at"])?;
                require(
                    !bytes(&op["bytes"])?.is_empty(),
                    Code::E_RECIPE,
                    "empty padding write",
                )?
            }
            "set_pointer" => {
                require(
                    op.get("space").is_none() || op["space"].as_str().is_some(),
                    Code::E_RECIPE,
                    "pointer space must be a string",
                )?;
                require(
                    address(&op["addr"])? % 4 == 0,
                    Code::E_RECIPE,
                    "unaligned pointer",
                )?;
                require(
                    address(&op["expect"])? <= u32::MAX as usize
                        && address(&op["value"])? <= u32::MAX as usize,
                    Code::E_RECIPE,
                    "pointer exceeds u32",
                )?;
            }
            _ => unreachable!(),
        }
    }
    Ok(())
}
fn space(v: &Value) -> Result<()> {
    require(
        !text(v, "space")?.is_empty(),
        Code::E_RECIPE,
        "invalid address space",
    )
}
