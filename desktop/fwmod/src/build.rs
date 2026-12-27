use crate::{
    Code, Profile, Recipe, Result, err, h, hex,
    json::Value,
    md5, obj,
    recipe::{address, bytes, number, text},
    require,
};
use std::{collections::BTreeMap, ops::Range};
#[derive(Clone, Debug, PartialEq)]
pub struct Change {
    pub space: String,
    pub start: usize,
    pub end: usize,
    pub recipe: String,
    pub op: usize,
    pub kind: String,
    pub old: Vec<u8>,
    pub new: Vec<u8>,
}
#[derive(Clone)]
pub struct Build {
    stock: Vec<u8>,
    pub profile: Profile,
    pub image: crate::codec::Image,
    stock_lengths: BTreeMap<String, usize>,
    pub changes: Vec<Change>,
    pub recipes: Vec<Recipe>,
    pub groups: BTreeMap<String, String>,
    pub allow_restricted: bool,
}
#[derive(Clone)]
pub struct Artifact {
    pub bytes: Vec<u8>,
    pub manifest: Value,
    pub diff: String,
}
impl Build {
    pub fn new(stock: &[u8], profile: Profile, allow_restricted: bool) -> Result<Self> {
        require(
            profile.identity["container_md5"].as_str() == Some(&md5(stock)),
            Code::E_MD5_MISMATCH,
            "profile is for a different stock file",
        )?;
        let decoded = profile.codec.decode(stock)?;
        require(
            profile.model() == profile.codec.model(),
            Code::E_WRONG_RADIO,
            "table is for another radio",
        )?;
        require(
            profile.version() == profile.codec.release(stock, &decoded)?,
            Code::E_WRONG_RELEASE,
            "table is for another release",
        )?;
        profile.check_image(&decoded)?;
        profile.codec.validate_table(&profile, Some(&decoded))?;
        let b = Self {
            stock: stock.to_vec(),
            profile,
            stock_lengths: decoded
                .spaces
                .iter()
                .map(|(k, s)| (k.clone(), s.data.len()))
                .collect(),
            image: decoded,
            changes: Vec::new(),
            recipes: Vec::new(),
            groups: BTreeMap::new(),
            allow_restricted,
        };
        for r in &b.profile.regions {
            b.check_region(r)?;
        }
        Ok(b)
    }
    pub fn stock(&self) -> &[u8] {
        &self.stock
    }
    pub fn revert(&self) -> Vec<u8> {
        self.stock.clone()
    }
    pub fn check_region(&self, r: &crate::data::Region) -> Result<()> {
        let s = self.image.space(&r.space)?;
        require(r.start < r.end, Code::E_TABLE, "invalid region range")?;
        if r.kind == "padding" {
            self.bounds(&r.space, r.start, r.end - r.start)?;
            require(
                self.read(&r.space, r.start, r.end - r.start)?
                    .iter()
                    .all(|b| *b == 0),
                Code::E_PADDING_NOT_ZERO,
                format!("region {} is not zero", r.id),
            )?;
        } else {
            require(
                r.kind == "free-ram"
                    && s.grow
                    && r.start >= s.base + s.data.len()
                    && r.end <= s.limit,
                Code::E_BOUNDS,
                "free RAM overlaps stock or exceeds space limit",
            )?;
        }
        Ok(())
    }
    fn bounds(&self, space: &str, addr: usize, n: usize) -> Result<Range<usize>> {
        self.image.space(space)?.range(addr, n, true)
    }
    pub fn read(&self, space: &str, addr: usize, n: usize) -> Result<&[u8]> {
        self.image.read(space, addr, n)
    }
    pub fn generate(&self, feature: &str, params: &Value) -> Result<Recipe> {
        self.profile.table(feature)?;
        self.profile.codec.generate(self, feature, params)
    }
    fn write(
        &mut self,
        space: &str,
        addr: usize,
        new: Vec<u8>,
        rid: &str,
        op: usize,
        kind: &str,
    ) -> Result<()> {
        let r = self.bounds(space, addr, new.len())?;
        let end = addr + new.len();
        if let Some(c) = self
            .changes
            .iter()
            .find(|c| c.space == space && c.start < end && addr < c.end)
        {
            return Err(err(
                Code::E_OVERLAP,
                format!("{rid} op {op} overlaps {} op {}", c.recipe, c.op),
            ));
        }
        let buf = &mut self.image[space].data;
        let old = buf[r.clone()].to_vec();
        buf[r].copy_from_slice(&new);
        self.changes.push(Change {
            space: space.into(),
            start: addr,
            end,
            recipe: rid.into(),
            op,
            kind: kind.into(),
            old,
            new,
        });
        Ok(())
    }
    pub fn apply(&mut self, recipe: &Recipe) -> Result<()> {
        crate::recipe::validate(recipe.data())?;
        let data = recipe.data();
        let fs = data["firmware"].as_array().unwrap();
        require(
            fs.iter()
                .any(|f| f["model"] == self.profile.identity["model"]),
            Code::E_WRONG_RADIO,
            "recipe is for a different radio",
        )?;
        require(
            fs.iter().any(|f| f == &self.profile.identity),
            Code::E_WRONG_RELEASE,
            "recipe is for a different stock release",
        )?;
        require(
            !recipe.restricted() || self.allow_restricted,
            Code::E_RESTRICTED,
            "restricted recipe requires explicit operator confirmation",
        )?;
        if let Some(g) = data["group"].as_str().filter(|s| !s.is_empty()) {
            if let Some(owner) = self.groups.get(g) {
                return Err(err(
                    Code::E_GROUP,
                    format!("{} and {owner} both use group {g}", recipe.id()),
                ));
            }
        }
        let mut scratch = self.clone();
        for (i, op) in data["ops"].as_array().unwrap().iter().enumerate() {
            scratch.op(recipe.id(), i, op)?
        }
        if let Some(g) = data["group"].as_str().filter(|s| !s.is_empty()) {
            scratch.groups.insert(g.into(), recipe.id().into());
        }
        scratch.recipes.push(recipe.clone());
        *self = scratch;
        Ok(())
    }
    fn op(&mut self, rid: &str, i: usize, op: &Value) -> Result<()> {
        let kind = text(op, "op")?;
        match kind {
            "replace_bytes" => {
                let space = text(op, "space")?;
                let at = address(&op["addr"])?;
                let old = bytes(&op["expect"])?;
                self.bounds(space, at, old.len())?;
                require(
                    self.read(space, at, old.len())? == old,
                    Code::E_EXPECT_MISMATCH,
                    format!("{rid} op {i}: bytes differ from expectation"),
                )?;
                self.write(space, at, bytes(&op["new"])?, rid, i, kind)
            }
            "replace_chunk_region" => {
                let space = text(op, "space")?;
                let at = address(&op["addr"])?;
                let n = number(op, "len")?;
                self.bounds(space, at, n)?;
                let old = self.read(space, at, n)?;
                if let Some(hash) = op.get("expect_md5") {
                    require(
                        hash.as_str() == Some(&md5(old)),
                        Code::E_MD5_MISMATCH,
                        "chunk MD5 mismatch",
                    )?
                } else {
                    require(
                        old.iter()
                            .all(|b| *b == number(op, "expect_fill").unwrap() as u8),
                        Code::E_EXPECT_MISMATCH,
                        "chunk fill mismatch",
                    )?
                }
                let new = if op.get("new").is_some() {
                    bytes(&op["new"])?
                } else {
                    vec![number(op, "fill")? as u8; n]
                };
                self.write(space, at, new, rid, i, kind)
            }
            "write_into_padding" => {
                let reg = self.profile.region(text(op, "region")?)?.clone();
                let at = address(&op["at"])?;
                let data = bytes(&op["bytes"])?;
                require(
                    at >= reg.start && at.checked_add(data.len()).is_some_and(|e| e <= reg.end),
                    Code::E_BOUNDS,
                    "write does not fit declared region",
                )?;
                let s = &mut self.image[reg.space.as_str()];
                if reg.kind == "free-ram" && at + data.len() > s.base + s.data.len() {
                    s.data.resize(at + data.len() - s.base, 0);
                }
                require(
                    self.read(&reg.space, at, data.len())?
                        .iter()
                        .all(|b| *b == 0),
                    Code::E_PADDING_NOT_ZERO,
                    "padding is already used",
                )?;
                self.write(&reg.space, at, data, rid, i, kind)
            }
            "set_pointer" => {
                let at = address(&op["addr"])?;
                let space = op["space"].as_str().unwrap_or("body");
                let order = self.image.space(space)?.byteorder;
                let encode = |v: u32| match order {
                    crate::codec::ByteOrder::Little => v.to_le_bytes(),
                    crate::codec::ByteOrder::Big => v.to_be_bytes(),
                };
                let old = encode(address(&op["expect"])? as u32);
                self.bounds(space, at, 4)?;
                require(
                    self.read(space, at, 4)? == old,
                    Code::E_EXPECT_MISMATCH,
                    "pointer expectation mismatch",
                )?;
                self.write(
                    space,
                    at,
                    encode(address(&op["value"])? as u32).to_vec(),
                    rid,
                    i,
                    kind,
                )
            }
            _ => Err(err(Code::E_RECIPE, "unknown op")),
        }
    }
    pub fn seal(&self) -> Result<Artifact> {
        let out = self.profile.codec.encode(&self.stock, &self.image)?;
        self.profile.codec.verify(&self.stock, &out, &self.image)?;
        Ok(Artifact {
            manifest: self.manifest(&out)?,
            bytes: out,
            diff: self.diff_text(),
        })
    }
    fn sorted(&self) -> Vec<&Change> {
        let mut cs = self.changes.iter().collect::<Vec<_>>();
        cs.sort_by_key(|c| (&c.space, c.start));
        cs
    }
    pub fn budget(&self, out: &[u8]) -> Result<Value> {
        let mut budget = self
            .profile
            .codec
            .budget(&self.stock, out, &self.image)?
            .as_object()
            .cloned()
            .ok_or_else(|| err(Code::E_INTERNAL, "codec budget must be object"))?;
        let mut regions = BTreeMap::new();
        for r in &self.profile.regions {
            let used: usize = self
                .changes
                .iter()
                .filter(|c| {
                    c.kind == "write_into_padding"
                        && c.space == r.space
                        && c.start >= r.start
                        && c.start < r.end
                })
                .map(|c| c.end - c.start)
                .sum();
            regions.insert(r.id.clone(),obj!{"space":r.space.clone(),"kind":r.kind.clone(),"start":h(r.start),"end":h(r.end),"size":r.end-r.start,"used":used,"evidence":r.evidence.clone()});
        }
        budget.insert("regions".into(), Value::Object(regions));
        Ok(Value::Object(budget))
    }
    pub fn manifest(&self, out: &[u8]) -> Result<Value> {
        let mut stock = self.profile.identity.as_object().unwrap().clone();
        stock.insert("size".into(), self.stock.len().into());
        let rs=self.recipes.iter().map(|r|obj!{"id":r.id(),"title":r.data()["title"].clone(),"file_md5":r.file_md5.clone(),"restricted":r.restricted(),"warnings":r.data()["warnings"].clone(),"generator":r.data()["generator"].clone()}).collect::<Vec<_>>();
        let changes=self.sorted().iter().map(|c|obj!{"space":c.space.clone(),"start":h(c.start),"end":h(c.end),"bytes":c.end-c.start,"recipe":c.recipe.clone(),"op":c.op,"kind":c.kind.clone(),"old_md5":md5(&c.old),"new_md5":md5(&c.new)}).collect::<Vec<_>>();
        let mut output = self
            .profile
            .codec
            .summary(out, &self.image)?
            .as_object()
            .cloned()
            .ok_or_else(|| err(Code::E_INTERNAL, "codec summary must be object"))?;
        output.insert("container_md5".into(), md5(out).into());
        output.insert("size".into(), out.len().into());
        Ok(
            obj! {"fwmod":1,"stock":Value::Object(stock),"output":Value::Object(output),"recipes":rs,"changes":changes,"budget":self.budget(out)?},
        )
    }
    pub fn diff_text(&self) -> String {
        let mut lines = vec![format!(
            "fwmod diff against stock {} {} ({})",
            self.profile.model(),
            self.profile.version(),
            self.profile.identity["container_md5"].as_str().unwrap()
        )];
        for c in self.sorted() {
            let n = c.end - c.start;
            lines.push(format!(
                "{} {:#010x}-{:#010x} ({} bytes)  {} op {} {}",
                c.space, c.start, c.end, n, c.recipe, c.op, c.kind
            ));
            if n <= 64 {
                lines.push(format!("  - {}", hex(&c.old)));
                lines.push(format!("  + {}", hex(&c.new)))
            } else {
                lines.push(format!(
                    "  - md5 {}{}",
                    md5(&c.old),
                    if c.old.iter().all(|b| *b == 0) {
                        " (all zero)"
                    } else {
                        ""
                    }
                ));
                lines.push(format!("  + md5 {}", md5(&c.new)))
            }
        }
        for (name, s) in &self.image.spaces {
            if s.data.len() != self.stock_lengths[name] {
                lines.push(format!(
                    "{name} length {} -> {} (ends {:#x})",
                    self.stock_lengths[name],
                    s.data.len(),
                    s.base + s.data.len()
                ));
            }
        }
        lines.join("\n") + "\n"
    }
}
