//! Entirely synthetic fixture v1, ported from the MIT conformance reference.
use fwmod::{
    Code, Profile, Result,
    codec::{ByteOrder, ContainerCodec, Image, SealDomain, Space},
    digest, err,
    json::Value,
    md5, obj,
};
use std::{collections::BTreeMap, sync::Arc};
pub struct FixtureCodec;
impl ContainerCodec for FixtureCodec {
    fn name(&self) -> &str {
        "conformance-synthetic-v1"
    }
    fn model(&self) -> &str {
        "TEST"
    }
    fn probe(&self, s: &[u8]) -> bool {
        s.len() == 224
    }
    fn decode(&self, s: &[u8]) -> Result<Image> {
        if s.len() != 224 {
            return Err(err(Code::E_CODEC, "synthetic length"));
        }
        let mut domains = Vec::new();
        for (name, start, end, off) in [("main", 0, 128, 192), ("display", 128, 192, 208)] {
            if digest(&s[start..end]) != s[off..off + 16] {
                return Err(err(Code::E_MD5_MISMATCH, "synthetic seal mismatch"));
            }
            domains.push(SealDomain {
                name: name.into(),
                start,
                end,
                digest_offset: off,
                algorithm: "md5".into(),
                editable: true,
            });
        }
        let space = |data, base, limit, domain: &str, grow| Space {
            data,
            base,
            write_start: base,
            limit,
            domain: domain.into(),
            grow,
            byteorder: ByteOrder::Little,
        };
        Ok(Image {
            spaces: BTreeMap::from([
                (
                    "cpu".into(),
                    space(s[..64].to_vec(), 0x1000, 0x1100, "main", true),
                ),
                (
                    "assets".into(),
                    space(s[64..128].to_vec(), 0, 64, "main", false),
                ),
                (
                    "display".into(),
                    space(s[128..192].to_vec(), 0x2000, 0x2040, "display", false),
                ),
            ]),
            domains,
            metadata: obj! {},
        })
    }
    fn release(&self, _: &[u8], _: &Image) -> Result<String> {
        Ok("1.0".into())
    }
    fn validate_table(&self, _: &Profile, _: Option<&Image>) -> Result<()> {
        Ok(())
    }
    fn encode(&self, _: &[u8], i: &Image) -> Result<Vec<u8>> {
        if i["cpu"].data.len() > 64 {
            return Err(err(Code::E_BUDGET, "synthetic CPU slot overflow"));
        }
        let mut data = Vec::new();
        for n in ["cpu", "assets", "display"] {
            data.extend_from_slice(&i[n].data);
        }
        let main = digest(&data[..128]);
        let display = digest(&data[128..192]);
        data.extend_from_slice(&main);
        data.extend_from_slice(&display);
        Ok(data)
    }
    fn verify(&self, _: &[u8], out: &[u8], i: &Image) -> Result<()> {
        let check = self
            .decode(out)
            .map_err(|e| err(Code::E_INTERNAL, e.reason))?;
        if i.spaces.iter().any(|(n, s)| check.spaces[n].data != s.data) {
            return Err(err(Code::E_INTERNAL, "synthetic round trip differs"));
        }
        Ok(())
    }
    fn budget(&self, _: &[u8], _: &[u8], i: &Image) -> Result<Value> {
        let used = i["cpu"].data.len();
        if used > 64 {
            return Err(err(Code::E_BUDGET, "CPU slot"));
        }
        Ok(obj! {"cpu_slot":obj!{"used":used,"capacity":64,"free":64-used}})
    }
    fn summary(&self, out: &[u8], i: &Image) -> Result<Value> {
        Ok(
            obj! {"domains":Value::Object(i.domains.iter().map(|d|(d.name.clone(),fwmod::hex(&out[d.digest_offset..d.digest_offset+16]).into())).collect())},
        )
    }
}
pub fn stock() -> Vec<u8> {
    let mut s = vec![0; 192];
    s.extend_from_slice(&digest(&[0; 128]));
    s.extend_from_slice(&digest(&[0; 64]));
    s
}
pub fn table(factory: bool) -> Value {
    let s = stock();
    let placement = obj! {"placement":"container","space":"cpu","domain":"main","location":"synthetic main","evidence":"synthetic fixture"};
    let mut assets = BTreeMap::new();
    for a in fwmod::data::ASSETS {
        assets.insert(a.into(), placement.clone());
    }
    assets.insert("code".into(),vec![placement,obj!{"placement":"container","space":"display","domain":"display","location":"synthetic display CPU","evidence":"synthetic second sealed domain"}].into());
    if factory {
        for a in ["boot_logo", "menu_tiles", "fonts"] {
            assets.insert(a.into(),obj!{"placement":"factory","location":"sub CPU factory serial flash IC6211","evidence":"synthetic placement example, not a real codec"});
        }
    }
    let region = |id: &str, kind: &str, start: &str, end: &str, evidence: &str| obj! {"id":id,"space":"cpu","kind":kind,"start":start,"end":end,"evidence":evidence};
    obj! {"fwmod_table":1,"codec":"conformance-synthetic-v1","firmware":obj!{"model":"TEST","version":"1.0","container_md5":md5(&s)},"facts":obj!{},"regions":vec![region("zero","padding","0x1010","0x1040","synthetic zeros"),region("grow","free-ram","0x1040","0x1100","synthetic extension")],"features":obj!{},"unavailable":Value::Object(fwmod::data::FEATURES.iter().map(|f|(f.to_string(),"no proven table in synthetic fixture".into())).collect()),"assets":Value::Object(assets)}
}
pub fn profile(factory: bool) -> Profile {
    Profile::from_value(table(factory), Arc::new(FixtureCodec)).unwrap()
}
