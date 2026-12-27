#![allow(dead_code)]
use fwmod::{
    Build, Code, Profile, Recipe, Result,
    codec::{ByteOrder, ContainerCodec, Image, SealDomain, Space},
    data::Region,
    err,
    json::Value,
    obj,
};
use std::{collections::BTreeMap, sync::Arc};
pub fn put(v: &mut Value, k: &str, value: impl Into<Value>) {
    if let Value::Object(o) = v {
        o.insert(k.into(), value.into());
    } else {
        panic!("not object")
    }
}
pub fn refused<T>(r: Result<T>, code: Code) {
    match r {
        Ok(_) => panic!("expected {code:?}"),
        Err(e) => assert_eq!(e.code, code, "{e}"),
    }
}
/// The original three-seal fixture, kept independently of the new portable adapter.
pub struct TestCodec;
impl ContainerCodec for TestCodec {
    fn name(&self) -> &str {
        "test-layout"
    }
    fn model(&self) -> &str {
        "Test Radio"
    }
    fn probe(&self, s: &[u8]) -> bool {
        s.len() == 400
    }
    fn decode(&self, s: &[u8]) -> Result<Image> {
        if !self.probe(s) {
            return Err(err(Code::E_CODEC, "test length"));
        }
        let mut domains = Vec::new();
        for (i, (a, b, d)) in [(16, 336, 336), (352, 360, 360), (376, 384, 384)]
            .into_iter()
            .enumerate()
        {
            if fwmod::digest(&s[a..b]) != s[d..d + 16] {
                return Err(err(Code::E_MD5_MISMATCH, "test seal"));
            }
            domains.push(SealDomain {
                name: format!("domain{i}"),
                start: a,
                end: b,
                digest_offset: d,
                algorithm: "md5".into(),
                editable: i == 0,
            });
        }
        let n = fwmod::codec::word(s, 32)?;
        if n > 512 {
            return Err(err(Code::E_CODEC, "test RAM"));
        }
        let (body, _) = fwmod::lzss::decompress(&s[36..256], n)?;
        let space = |data, base, write_start, limit, grow| Space {
            data,
            base,
            write_start,
            limit,
            grow,
            domain: "domain0".into(),
            byteorder: ByteOrder::Little,
        };
        Ok(Image {
            spaces: BTreeMap::from([
                ("body".into(), space(body, 0x1000, 0x1000, 0x1200, true)),
                (
                    "flash".into(),
                    space(s[16..336].to_vec(), 0, 240, 320, false),
                ),
            ]),
            domains,
            metadata: obj! {"stock_body_len":128},
        })
    }
    fn release(&self, _: &[u8], i: &Image) -> Result<String> {
        if !i["body"].data.starts_with(b"Test Radio Ver\0") {
            return Err(err(Code::E_CODEC, "test model"));
        }
        Ok("1.0".into())
    }
    fn validate_table(&self, _: &Profile, _: Option<&Image>) -> Result<()> {
        Ok(())
    }
    fn encode(&self, s: &[u8], i: &Image) -> Result<Vec<u8>> {
        if i["body"].data.len() > 512 {
            return Err(err(Code::E_BUDGET, "test RAM"));
        }
        let c = fwmod::lzss::compress(&i["body"].data);
        if c.len() > 220 {
            return Err(err(Code::E_BUDGET, "test slot"));
        }
        let mut out = s.to_vec();
        out[32..36].copy_from_slice(&(i["body"].data.len() as u32).to_le_bytes());
        out[36..256].fill(0);
        out[36..36 + c.len()].copy_from_slice(&c);
        out[256..336].copy_from_slice(&i["flash"].data[240..]);
        let d = fwmod::digest(&out[16..336]);
        out[336..352].copy_from_slice(&d);
        Ok(out)
    }
    fn verify(&self, s: &[u8], out: &[u8], i: &Image) -> Result<()> {
        let c = self
            .decode(out)
            .map_err(|e| err(Code::E_INTERNAL, e.reason))?;
        if c["body"].data != i["body"].data
            || c["flash"].data[240..] != i["flash"].data[240..]
            || out[..32] != s[..32]
            || out[352..] != s[352..]
        {
            return Err(err(Code::E_INTERNAL, "test readback"));
        }
        Ok(())
    }
    fn budget(&self, _: &[u8], out: &[u8], i: &Image) -> Result<Value> {
        let (_, used) = fwmod::lzss::decompress(&out[36..256], i["body"].data.len())?;
        Ok(
            obj! {"body_slot":obj!{"used":used,"capacity":220,"free":220-used},"body_ram":obj!{"end":fwmod::h(0x1000+i["body"].data.len()),"limit":"0x1200","stock_end":"0x1080"}},
        )
    }
    fn summary(&self, _: &[u8], i: &Image) -> Result<Value> {
        Ok(obj! {"body_md5":fwmod::md5(&i["body"].data)})
    }
}
pub fn fixture() -> Build {
    let mut body = vec![0; 128];
    body[..18].copy_from_slice(b"Test Radio Ver\x001.0");
    body[40] = 0x7f;
    let mut stock = vec![0; 400];
    stock[..4].copy_from_slice(&320u32.to_le_bytes());
    stock[32..36].copy_from_slice(&128u32.to_le_bytes());
    let c = fwmod::lzss::compress(&body);
    stock[36..36 + c.len()].copy_from_slice(&c);
    stock[348..352].fill(0x83);
    stock[352..360].fill(0x74);
    stock[376..384].fill(0x47);
    for (a, b, d) in [(16, 336, 336), (352, 360, 360), (376, 384, 384)] {
        let hash = fwmod::digest(&stock[a..b]);
        stock[d..d + 16].copy_from_slice(&hash)
    }
    let region = |id: &str, space: &str, kind: &str, start, end| Region {
        id: id.into(),
        space: space.into(),
        kind: kind.into(),
        start,
        end,
        evidence: "synthetic fixture".into(),
    };
    let p = Profile {
        identity: obj! {"model":"Test Radio","version":"1.0","container_md5":fwmod::md5(&stock)},
        facts: obj! {},
        regions: vec![
            region("gap", "body", "padding", 0x1040, 0x1050),
            region("ram", "body", "free-ram", 0x1100, 0x1120),
            region("flash-gap", "flash", "padding", 260, 280),
        ],
        features: obj! {},
        assets: obj! {},
        unavailable: obj! {},
        codec: Arc::new(TestCodec),
    };
    Build::new(&stock, p, false).unwrap()
}
pub fn value(b: &Build, ops: Vec<Value>) -> Value {
    obj! {"fwmod":1,"id":"test","title":"Test","summary":"Test recipe","restricted":false,"default":"off","warnings":Vec::<Value>::new(),"firmware":vec![b.profile.identity.clone()],"ops":ops}
}
pub fn recipe(b: &Build, ops: Vec<Value>) -> Recipe {
    Recipe::generated(value(b, ops)).unwrap()
}
pub fn rb(at: usize, old: &str, new: &str) -> Value {
    obj! {"op":"replace_bytes","space":"body","addr":fwmod::h(at),"expect":old,"new":new}
}
pub fn padding(region: &str, at: usize, data: &str) -> Value {
    obj! {"op":"write_into_padding","region":region,"at":fwmod::h(at),"bytes":data}
}
