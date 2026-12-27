//! A fully synthetic demonstration codec.
//!
//! `Demo` emulates no real radio and carries no firmware. It exists so the
//! wizard, the test-suite and the format documentation have one complete,
//! runnable example of a container the engine can decode, patch and re-seal
//! end to end, without any Icom data present. The "DEMO" container format
//! defined here is invented for this project; it is the worked example behind
//! `docs/RECIPE-FORMAT.md` and `docs/TABLE-FORMAT.md`.
//!
//! The layout deliberately mirrors the shape of a real codec: a header, an
//! LZSS-compressed main body decompressed into a RAM space, a separate flash
//! space, and MD5 seals the encoder re-computes. A recipe patches the body with
//! the same `replace_bytes` / `write_into_padding` operations a real recipe uses.
use crate::{
    Code, Profile, Recipe, Result,
    codec::{ByteOrder, ContainerCodec, Image, SealDomain, Space, word},
    data::Catalogue,
    digest, err, h,
    json::Value,
    lzss, md5, obj, require,
};
use std::{collections::BTreeMap, sync::Arc};

/// The decoded body embeds its version behind this marker, the same way a real
/// codec finds a version literal in the body (compare IC-7300's `IC-7300 Ver\0`).
const VERSION_MARKER: &[u8] = b"DEMO-RX Ver\0";

pub struct Demo;

impl ContainerCodec for Demo {
    fn name(&self) -> &str {
        "demo-v1"
    }
    fn model(&self) -> &str {
        "DEMO-RX"
    }
    fn probe(&self, s: &[u8]) -> bool {
        s.len() == 400 && s.starts_with(b"DEMO")
    }
    fn decode(&self, s: &[u8]) -> Result<Image> {
        require(self.probe(s), Code::E_CODEC, "not a DEMO container")?;
        let mut domains = Vec::new();
        for (i, (a, b, d)) in [(16usize, 336usize, 336usize), (352, 360, 360), (376, 384, 384)]
            .into_iter()
            .enumerate()
        {
            require(
                digest(&s[a..b]) == s[d..d + 16],
                Code::E_MD5_MISMATCH,
                format!("demo domain{i} seal differs"),
            )?;
            domains.push(SealDomain {
                name: format!("domain{i}"),
                start: a,
                end: b,
                digest_offset: d,
                algorithm: "md5".into(),
                editable: i == 0,
            });
        }
        let n = word(s, 32)?;
        require(n <= 512, Code::E_CODEC, "demo body length out of range")?;
        let (body, compressed) = lzss::decompress(&s[36..256], n)?;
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
                ("flash".into(), space(s[16..336].to_vec(), 0, 240, 320, false)),
            ]),
            domains,
            metadata: obj! {"stock_body_len":n,"compressed_size":compressed},
        })
    }
    fn release(&self, _: &[u8], image: &Image) -> Result<String> {
        let body = &image["body"].data;
        for (i, w) in body.windows(VERSION_MARKER.len()).enumerate() {
            if w == VERSION_MARKER {
                let tail = &body[i + VERSION_MARKER.len()..];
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
        Err(err(Code::E_CODEC, "no DEMO-RX version literal in body"))
    }
    fn validate_table(&self, _: &Profile, _: Option<&Image>) -> Result<()> {
        Ok(())
    }
    fn encode(&self, s: &[u8], image: &Image) -> Result<Vec<u8>> {
        let body = &image["body"].data;
        require(body.len() <= 512, Code::E_BUDGET, "demo body exceeds RAM")?;
        let c = lzss::compress(body);
        require(c.len() <= 220, Code::E_BUDGET, "demo body exceeds slot")?;
        let mut out = s.to_vec();
        out[32..36].copy_from_slice(&(body.len() as u32).to_le_bytes());
        out[36..256].fill(0);
        out[36..36 + c.len()].copy_from_slice(&c);
        out[256..336].copy_from_slice(&image["flash"].data[240..]);
        let d = digest(&out[16..336]);
        out[336..352].copy_from_slice(&d);
        Ok(out)
    }
    fn verify(&self, s: &[u8], out: &[u8], image: &Image) -> Result<()> {
        let c = self
            .decode(out)
            .map_err(|e| err(Code::E_INTERNAL, e.reason))?;
        require(
            c["body"].data == image["body"].data
                && c["flash"].data[240..] == image["flash"].data[240..]
                && out[..32] == s[..32]
                && out[352..] == s[352..],
            Code::E_INTERNAL,
            "demo readback differs from plan",
        )
    }
    fn budget(&self, _: &[u8], out: &[u8], image: &Image) -> Result<Value> {
        let (_, used) = lzss::decompress(&out[36..256], image["body"].data.len())?;
        Ok(
            obj! {"body_slot":obj!{"used":used,"capacity":220,"free":220-used},"body_ram":obj!{"end":h(0x1000+image["body"].data.len()),"limit":"0x1200","stock_end":"0x1080"}},
        )
    }
    fn summary(&self, _: &[u8], image: &Image) -> Result<Value> {
        Ok(obj! {"body_md5":md5(&image["body"].data),"body_length":image["body"].data.len()})
    }
}

/// The synthetic DEMO stock container, built deterministically in code so the
/// examples and tests never depend on a real firmware file.
pub fn stock() -> Vec<u8> {
    let mut body = vec![0u8; 128];
    body[..VERSION_MARKER.len()].copy_from_slice(VERSION_MARKER);
    body[VERSION_MARKER.len()..VERSION_MARKER.len() + 3].copy_from_slice(b"1.0");
    body[0x28] = 0x7f; // a demo "flag" byte the example recipe flips
    let mut s = vec![0u8; 400];
    s[..4].copy_from_slice(b"DEMO");
    s[32..36].copy_from_slice(&(body.len() as u32).to_le_bytes());
    let c = lzss::compress(&body);
    s[36..36 + c.len()].copy_from_slice(&c);
    // synthetic flash tail + the two protected (non-editable) domains
    s[348..352].fill(0x83);
    s[352..360].fill(0x74);
    s[376..384].fill(0x47);
    for (a, b, d) in [(16usize, 336usize, 336usize), (352, 360, 360), (376, 384, 384)] {
        let hash = digest(&s[a..b]);
        s[d..d + 16].copy_from_slice(&hash);
    }
    s
}

/// A placement that lives outside the container (the demo declares every asset
/// class this way, since the synthetic body carries none of them).
fn factory() -> Value {
    obj! {"placement":"factory","location":"n/a (synthetic demo)","evidence":"synthetic demo"}
}

/// The full schema-1 table for the DEMO-RX, as a JSON value. Running it through
/// the ordinary parser (see [`profile`]) exercises the exact bring-your-own path
/// a real table takes; `data/examples/radios/demo.json` is this value on disk.
pub fn table_value() -> Value {
    obj! {
        "fwmod_table":1u32,
        "firmware":obj!{"model":"DEMO-RX","version":"1.0","container_md5":md5(&stock())},
        "codec":"demo-v1",
        "facts":obj!{},
        "regions":vec![
            obj!{"id":"scratch","space":"body","kind":"padding","start":"0x1040","end":"0x1050","evidence":"synthetic demo"},
            obj!{"id":"ram","space":"body","kind":"free-ram","start":"0x1100","end":"0x1120","evidence":"synthetic demo"},
        ],
        "assets":obj!{
            "boot_logo":factory(),"menu_tiles":factory(),"fonts":factory(),
            "label_text":factory(),"coverage_tables":factory(),"code":factory(),
        },
        "features":obj!{},
        "unavailable":obj!{
            "region":"the demo radio has no coverage table",
            "gc-tx":"the demo radio cannot transmit",
            "logo":"the demo radio has no boot logo asset",
            "labels":"the demo radio has no label assets",
            "loader":"the demo radio has no loader",
            "menu-tiles":"the demo radio has no menu tiles",
            "fonts":"the demo radio has no font assets"
        }
    }
}

/// The DEMO-RX profile, parsed through the normal table path so the in-code
/// example and the on-disk `demo.json` are validated identically.
pub fn profile() -> Profile {
    Profile::from_value(table_value(), Arc::new(Demo)).expect("the demo table is valid")
}

/// The worked example recipe for the DEMO-RX, as a JSON value.
pub fn recipe_value() -> Value {
    obj! {
        "fwmod":1u32,
        "id":"demo-rename",
        "title":"Demo: flip the flag and stamp free RAM",
        "summary":"A worked example recipe for the DEMO-RX synthetic radio.",
        "restricted":false,
        "default":"off",
        "warnings":Vec::<Value>::new(),
        "firmware":vec![obj!{"model":"DEMO-RX","version":"1.0","container_md5":md5(&stock())}],
        "ops":vec![
            obj!{"op":"replace_bytes","space":"body","addr":"0x1028","expect":"7f","new":"7e","note":"flip the demo flag byte"},
            obj!{"op":"write_into_padding","region":"ram","at":"0x1100","bytes":"68656c6c6f","note":"stamp 'hello' into declared free RAM"},
        ]
    }
}

/// The bundled example catalogue: the DEMO-RX profile plus one worked recipe.
/// This is what the wizard offers as "Try the demo" when no real table is loaded.
pub fn examples() -> Catalogue {
    Catalogue {
        profiles: vec![profile()],
        recipes: vec![Recipe::generated(recipe_value()).expect("the demo recipe is valid")],
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn demo_decodes_and_reports_its_version() {
        let s = stock();
        assert!(Demo.probe(&s));
        let img = Demo.decode(&s).unwrap();
        assert_eq!(Demo.release(&s, &img).unwrap(), "1.0");
    }

    #[test]
    fn demo_round_trips_the_example_recipe() {
        let cat = examples();
        let s = stock();
        let mut build = crate::Build::new(&s, cat.profiles[0].clone(), false).unwrap();
        for r in &cat.recipes {
            build.apply(r).unwrap();
        }
        let art = build.seal().unwrap();
        // Re-decoding proves the output is a valid DEMO container with the change in place.
        let img = Demo.decode(&art.bytes).unwrap();
        assert_eq!(img["body"].data[0x28], 0x7e);
    }

    fn examples_dir() -> std::path::PathBuf {
        std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("data/examples")
    }

    // Regenerates the on-disk example files from the in-code source of truth.
    // Run explicitly: `cargo test -p fwmod --lib -- --ignored regenerate_example_files`.
    #[test]
    #[ignore = "writes into data/examples; run with --ignored to regenerate"]
    fn regenerate_example_files() {
        use std::fs;
        let base = examples_dir();
        fs::create_dir_all(base.join("radios")).unwrap();
        fs::create_dir_all(base.join("recipes")).unwrap();
        fs::write(base.join("demo-stock.bin"), stock()).unwrap();
        fs::write(base.join("radios/demo.json"), crate::json::pretty(&table_value())).unwrap();
        fs::write(
            base.join("recipes/demo-rename.json"),
            Recipe::generated(recipe_value()).unwrap().canonical(),
        )
        .unwrap();
    }

    // Drives the full bring-your-own path against the committed example files:
    // load a table directory, identify the stock by MD5, apply its recipe, re-seal.
    #[test]
    fn examples_load_from_disk_and_apply() {
        let base = examples_dir();
        let stock_bytes = std::fs::read(base.join("demo-stock.bin"))
            .expect("run `--ignored regenerate_example_files` first");
        assert_eq!(
            stock_bytes,
            stock(),
            "data/examples/demo-stock.bin is stale; rerun regenerate_example_files"
        );
        let cat = Catalogue::load(&base).unwrap();
        let profile = cat.identify(&stock_bytes).unwrap();
        let recipes = cat.for_profile(&profile);
        assert_eq!(recipes.len(), 1, "the on-disk recipe should match the demo table");
        let mut build = crate::Build::new(&stock_bytes, profile.clone(), false).unwrap();
        for r in recipes {
            build.apply(r).unwrap();
        }
        let art = build.seal().unwrap();
        assert_eq!(Demo.decode(&art.bytes).unwrap()["body"].data[0x28], 0x7e);
    }
}
