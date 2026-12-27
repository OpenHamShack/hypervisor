//! Portable action adapter driven by an in-tree synthetic case set.
//! No firmware bytes are read; no synthetic codec is registered in production.
#![allow(dead_code)]
#[path = "conformance/fixture.rs"]
mod fixture;
#[path = "conformance/ic705.rs"]
mod ic705;
use fwmod::{
    Build, Catalogue, Profile, Recipe, Result,
    codec::ContainerCodec,
    json::{self, Value},
    md5, obj,
    recipe::{address, bytes, number, text},
};
use std::{
    collections::BTreeMap,
    path::{Path, PathBuf},
};
fn subset(got: &Value, expected: &Value, where_: &str) {
    if let Some(o) = expected.as_object() {
        let g = got
            .as_object()
            .unwrap_or_else(|| panic!("{where_}: expected object, got {got:?}"));
        for (k, v) in o {
            subset(
                g.get(k).unwrap_or_else(|| panic!("{where_}: missing {k}")),
                v,
                &format!("{where_}.{k}"),
            );
        }
    } else {
        assert_eq!(got, expected, "{where_}");
    }
}
fn mutate(obj: &mut Value, path: &[Value], value: Value, delete: bool) {
    if path.is_empty() {
        *obj = value;
        return;
    }
    if path.len() == 1 {
        match obj {
            Value::Object(o) => {
                let key = path[0].as_str().unwrap();
                if delete {
                    o.remove(key).expect("delete key");
                } else {
                    o.insert(key.into(), value);
                }
            }
            Value::Array(a) => {
                let i = path[0].as_u64().unwrap() as usize;
                if delete {
                    a.remove(i);
                } else {
                    a[i] = value;
                }
            }
            _ => panic!("mutation parent"),
        }
        return;
    }
    let next = match obj {
        Value::Object(o) => o.get_mut(path[0].as_str().unwrap()).expect("mutation key"),
        Value::Array(a) => &mut a[path[0].as_u64().unwrap() as usize],
        _ => panic!("mutation parent"),
    };
    mutate(next, &path[1..], value, delete);
}
fn counter(n: usize) -> Vec<u8> {
    let mut x = 0x12345678u32;
    (0..n)
        .map(|_| {
            x ^= x << 13;
            x ^= x >> 17;
            x ^= x << 5;
            x as u8
        })
        .collect()
}
fn lzss_input(input: &Value) -> Vec<u8> {
    match input["kind"].as_str().unwrap() {
        "hex" => bytes(&input["hex"]).unwrap(),
        "zeros" => vec![0; number(input, "length").unwrap()],
        "counter" => counter(number(input, "length").unwrap()),
        "max-distance" => {
            let mut d = counter(4095);
            let tail = d[..18].to_vec();
            d.extend(tail);
            d
        }
        "golden" => {
            let mut d = (0..20000)
                .map(|i| ((i * 7 + (i >> 5)) & 255) as u8)
                .collect::<Vec<_>>();
            d.extend(b"ABCDEFGH".repeat(300));
            d.extend([0; 5000]);
            d.extend((0..=255u8).cycle().take(1024));
            d
        }
        k => panic!("unknown LZSS descriptor {k}"),
    }
}
fn synthetic_rgba() -> Vec<u8> {
    let mut rgba = Vec::new();
    for y in 0..32 {
        for x in 0..64 {
            if x < 4 || y < 4 || x >= 60 || y >= 28 {
                rgba.extend([0; 4])
            } else {
                let v = (8 * x) as u8;
                rgba.extend([v, v, v, if (x + y) % 5 == 0 { 128 } else { 255 }]);
            }
        }
    }
    rgba
}
fn make_recipe(desc: &Value, b: &Build) -> Result<Recipe> {
    if let Some(ops) = desc.get("ops") {
        let mut r = obj! {"fwmod":1,"id":desc["id"].as_str().unwrap_or("case"),"title":"Conformance","summary":"Synthetic conformance operations","restricted":false,"default":"off","warnings":Vec::<Value>::new(),"firmware":vec![desc.get("identity").unwrap_or(&b.profile.identity).clone()],"ops":ops.clone()};
        if let (Value::Object(o), Some(meta)) = (&mut r, desc["metadata"].as_object()) {
            o.extend(meta.clone());
        }
        Recipe::generated(r)
    } else {
        let feature = text(desc, "generator")?;
        let mut params = desc.get("params").cloned().unwrap_or_else(|| obj! {});
        if feature == "logo" {
            let Value::Object(p) = &mut params else {
                panic!("params object")
            };
            p.insert("width".into(), 64usize.into());
            p.insert("height".into(), 32usize.into());
            p.insert("rgba".into(), fwmod::hex(&synthetic_rgba()).into());
            p.insert("name".into(), "synthetic".into());
        }
        b.generate(feature, &params)
    }
}
fn execute(case: &Value, catalogue: &Catalogue, stock_path: Option<&Path>) -> Result<Value> {
    let action = text(case, "action")?;
    let inp = &case["input"];
    if action.starts_with("ic705-") {
        return ic705::execute(action, inp, catalogue, stock_path);
    }
    match action {
        "lzss" => {
            let data = lzss_input(inp);
            let enc = fwmod::lzss::compress(&data);
            let (dec, consumed) = fwmod::lzss::decompress(&enc, data.len())?;
            assert_eq!(dec, data);
            assert_eq!(consumed, enc.len());
            return Ok(obj! {"length":enc.len(),"md5":md5(&enc)});
        }
        "decode-lzss" => {
            let (data, consumed) =
                fwmod::lzss::decompress(&bytes(&inp["encoded"])?, number(inp, "length")?)?;
            return Ok(obj! {"length":data.len(),"md5":md5(&data),"consumed":consumed});
        }
        "output-path" => {
            // The case means "a path inside a repository but outside private/
            // and scratch/". It used to borrow the surrounding checkout for
            // that, so it silently became "a path outside any repository" -
            // which the guard rightly accepts - wherever the tree came from
            // `git archive` with no .git, as on the Mac build (25 Nov). Build
            // the repository it needs instead. The temp directory also gives
            // macOS its /var -> /private/var symlinked spelling for free.
            let repo = std::env::temp_dir().join(format!("fwmod-output-path-{}", std::process::id()));
            let _ = std::fs::remove_dir_all(&repo);
            std::fs::create_dir_all(repo.join(".git")).unwrap();
            std::fs::write(repo.join(".git/HEAD"), "ref: refs/heads/main\n").unwrap();
            std::fs::create_dir_all(repo.join("tasks")).unwrap();
            let result = fwmod::storage::guard(&repo.join("tasks/forbidden-output.dat"));
            std::fs::remove_dir_all(&repo).unwrap();
            result?;
            return Ok(obj! {"accepted":true});
        }
        "truncate-codec" => {
            fixture::FixtureCodec.decode(&fixture::stock()[..223])?;
            return Ok(obj! {"accepted":true});
        }
        "unknown-stock" => {
            let mut stock = fixture::stock();
            stock[0] ^= 1;
            catalogue.identify(&stock)?;
            return Ok(obj! {"accepted":true});
        }
        "mask" => {
            fwmod::generators::mask_from_rgba(
                number(inp, "width")?,
                number(inp, "height")?,
                &bytes(&inp["rgba"])?,
                inp["target_h"].as_u64().unwrap_or(44) as usize,
                440,
                false,
            )?;
            return Ok(obj! {"accepted":true});
        }
        "validate" => {
            fwmod::recipe::validate(&inp["recipe"])?;
            return Ok(obj! {"valid":true});
        }
        "validate-table" => {
            let path = Path::new(env!("CARGO_MANIFEST_DIR"))
                .join("data/conformance")
                .join(text(inp, "table")?);
            let mut table = json::parse(&std::fs::read(path).unwrap())?;
            for m in inp["mutations"].as_array().unwrap() {
                let path = m["path"].as_array().unwrap();
                mutate(
                    &mut table,
                    path,
                    m["value"].clone(),
                    m["delete"].as_bool().unwrap_or(false),
                );
            }
            Profile::load(json::pretty(&table).as_bytes())?;
            return Ok(obj! {"valid":true});
        }
        "table-capabilities" => {
            let p = catalogue
                .profiles
                .iter()
                .find(|p| p.identity == inp["stock"])
                .unwrap();
            return Ok(Value::Object(
                inp["features"]
                    .as_array()
                    .unwrap()
                    .iter()
                    .map(|n| {
                        let n = n.as_str().unwrap();
                        (n.into(), p.feature_status(n))
                    })
                    .collect(),
            ));
        }
        "duplicate-stock-table" => {
            let source = Path::new(env!("CARGO_MANIFEST_DIR"))
                .join("data/conformance")
                .join(text(inp, "table")?);
            let temp = std::env::temp_dir().join(format!("fwmod-duplicate-{}", std::process::id()));
            std::fs::create_dir_all(temp.join("radios/a")).unwrap();
            std::fs::create_dir_all(temp.join("radios/b")).unwrap();
            std::fs::copy(&source, temp.join("radios/a/table.json")).unwrap();
            std::fs::copy(&source, temp.join("radios/b/table.json")).unwrap();
            let result = Catalogue::load(&temp);
            std::fs::remove_dir_all(&temp).unwrap();
            result?;
            return Ok(obj! {"accepted":true});
        }
        "probe" => {
            let stock = std::fs::read(stock_path.expect("probe stock located")).unwrap();
            return Ok(
                obj! {"recognized":fwmod::radios::get_codec(text(inp,"codec")?)?.probe(&stock)},
            );
        }
        "identity" => {
            let stock = std::fs::read(stock_path.expect("identity stock located")).unwrap();
            let b = Build::new(&stock, catalogue.identify(&stock)?, false)?;
            return Ok(b.profile.identity);
        }
        _ => {}
    }
    let synthetic = inp["fixture"].as_str() == Some("synthetic-v1");
    let stock = if synthetic {
        fixture::stock()
    } else {
        std::fs::read(stock_path.expect("private stock located")).unwrap()
    };
    let prof = if synthetic {
        fixture::profile(inp["factory_assets"].as_bool().unwrap_or(false))
    } else {
        catalogue.identify(&stock)?
    };
    let mut b = Build::new(
        &stock,
        prof,
        inp["allow_restricted"].as_bool().unwrap_or(false),
    )?;
    if !synthetic {
        assert_eq!(
            b.profile.identity, inp["stock"],
            "loaded identity differs from input"
        );
    }
    match action {
        "decode" => {
            return Ok(
                obj! {"identity":b.profile.identity.clone(),"summary":b.profile.codec.summary(&stock,&b.image)?,"writable_spaces":b.image.spaces.keys().cloned().map(Value::from).collect::<Vec<_>>()},
            );
        }
        "table-identity" => {
            let mut p = b.profile.clone();
            if let Value::Object(o) = &mut p.identity {
                o.extend(inp["identity"].as_object().unwrap().clone());
            }
            Build::new(&stock, p, false)?;
            return Ok(obj! {"accepted":true});
        }
        "codec-call" => {
            let codec = &b.profile.codec;
            match text(inp, "method")? {
                "generate" => {
                    codec.generate(
                        &b,
                        text(inp, "feature")?,
                        inp.get("params").unwrap_or(&obj! {}),
                    )?;
                }
                "encode" => {
                    codec.encode(&stock, &b.image)?;
                }
                "verify" => {
                    codec.verify(&stock, &stock, &b.image)?;
                }
                "budget" => {
                    codec.budget(&stock, &stock, &b.image)?;
                }
                method => panic!("unsupported codec-call {method}"),
            }
            return Ok(obj! {"accepted":true});
        }
        "capabilities" => return Ok(b.profile.capabilities()),
        "factory-capabilities" => {
            return Ok(Value::Object(
                inp["features"]
                    .as_array()
                    .unwrap()
                    .iter()
                    .map(|n| {
                        let n = n.as_str().unwrap();
                        (n.into(), b.profile.feature_status(n))
                    })
                    .collect(),
            ));
        }
        "feature" => {
            b.profile.table(text(inp, "feature")?)?;
            return Ok(obj! {"available":true});
        }
        "corrupt-seal" => {
            let mut bad = stock.clone();
            let offset = inp["offset"].as_i64().unwrap();
            let at = if offset < 0 {
                (bad.len() as i64 + offset) as usize
            } else {
                offset as usize
            };
            bad[at] ^= 1;
            let mut p = b.profile.clone();
            if let Value::Object(id) = &mut p.identity {
                id.insert("container_md5".into(), md5(&bad).into());
            }
            Build::new(&bad, p, false)?;
            return Ok(obj! {"accepted":true});
        }
        "verify-tamper" => {
            let mut output = b.profile.codec.encode(&stock, &b.image)?;
            output[0] ^= 1;
            let d = fwmod::digest(&output[..128]);
            output[192..208].copy_from_slice(&d);
            b.profile.codec.verify(&stock, &output, &b.image)?;
            return Ok(obj! {"accepted":true});
        }
        "table-evidence" => {
            b.profile.features = obj! {"logo":obj!{"asset_classes":vec![Value::from("boot_logo")],"checks":vec![obj!{"space":"cpu","addr":"0x1000","length":4,"md5":"0".repeat(32)}]}};
            b.profile.check_image(&b.image)?;
            return Ok(obj! {"accepted":true});
        }
        "profile-padding" => {
            b.image["cpu"].data[16] = 1;
            b.check_region(b.profile.region("zero")?)?;
            return Ok(obj! {"accepted":true});
        }
        _ => {}
    }
    let recipes = inp["recipes"]
        .as_array()
        .into_iter()
        .flatten()
        .map(|r| make_recipe(r, &b))
        .collect::<Result<Vec<_>>>()?;
    if action == "atomic" {
        for r in &recipes[..recipes.len() - 1] {
            b.apply(r)?;
        }
        let snap = (
            b.image.clone(),
            b.changes.clone(),
            b.recipes.clone(),
            b.groups.clone(),
        );
        let refusal = b
            .apply(recipes.last().unwrap())
            .expect_err("atomic case must refuse");
        assert_eq!(
            (b.image, b.changes, b.recipes, b.groups),
            snap,
            "all state must roll back"
        );
        return Ok(obj! {"refusal":format!("{:?}",refusal.code),"unchanged":true});
    }
    if action == "order" {
        let mut reverse = b.clone();
        for r in &recipes {
            b.apply(r)?;
        }
        for r in recipes.iter().rev() {
            reverse.apply(r)?;
        }
        let a = b.seal()?;
        let other = reverse.seal()?;
        assert_eq!(a.bytes, other.bytes);
        assert_eq!(a.manifest["budget"], other.manifest["budget"]);
        assert_eq!(
            a.manifest["recipes"][0]["id"],
            other.manifest["recipes"][recipes.len() - 1]["id"]
        );
        return Ok(obj! {"independent":true,"md5":md5(&a.bytes),"length":a.bytes.len()});
    }
    assert_eq!(action, "build", "unsupported action");
    for r in &recipes {
        b.apply(r)?;
    }
    let artifact = b.seal()?;
    assert_eq!(b.revert(), stock);
    for check in inp["reads"].as_array().into_iter().flatten() {
        let expected = bytes(&check["hex"])?;
        assert_eq!(
            b.read(
                text(check, "space")?,
                address(&check["addr"])?,
                expected.len()
            )?,
            expected
        );
    }
    Ok(
        obj! {"md5":md5(&artifact.bytes),"length":artifact.bytes.len(),"length_equals_stock":artifact.bytes.len()==stock.len(),"recipes":b.recipes.iter().map(|r|Value::from(r.id())).collect::<Vec<_>>(),"changes":b.changes.len(),"budget":artifact.manifest["budget"].clone(),"manifest":artifact.manifest},
    )
}
fn stock_index(directory: &Path, index: &mut BTreeMap<String, PathBuf>) {
    let Ok(entries) = std::fs::read_dir(directory) else {
        return;
    };
    let mut paths = entries
        .filter_map(|e| e.ok().map(|e| e.path()))
        .collect::<Vec<_>>();
    paths.sort();
    for p in paths {
        if p.is_dir() {
            stock_index(&p, index)
        } else if p.extension().is_some_and(|e| e.eq_ignore_ascii_case("dat")) {
            let s = std::fs::read(&p).expect("read private stock");
            index.insert(md5(&s), p);
        }
    }
}
/// Entirely synthetic, firmware-free case set. Every case runs against the
/// synthetic fixture or a pure algorithm: none supplies `input.stock`, so no
/// private firmware is read and nothing here carries an Icom fingerprint.
fn synthetic_cases() -> Vec<Value> {
    let ops = |space: &str, addr: &str, expect: &str, new: &str| {
        obj! {"op":"replace_bytes","space":space,"addr":addr,"expect":expect,"new":new}
    };
    let valid_recipe = obj! {"fwmod":1,"id":"syn","title":"Synthetic","summary":"Synthetic recipe","restricted":false,"default":"off","warnings":Vec::<Value>::new(),"firmware":vec![obj!{"model":"TEST","version":"1.0","container_md5":"0".repeat(32)}],"ops":vec![ops("cpu","0x1000","00","ff")]};
    let bad_recipe = obj! {"fwmod":1,"id":"syn"};
    let syn = |extra: Value| {
        let mut o = obj! {"fixture":"synthetic-v1"};
        if let (Value::Object(o), Value::Object(e)) = (&mut o, extra) {
            o.extend(e);
        }
        o
    };
    vec![
        obj! {"id":"lzss-golden","action":"lzss","input":obj!{"kind":"golden"},"expected":obj!{}},
        obj! {"id":"lzss-zeros","action":"lzss","input":obj!{"kind":"zeros","length":4097},"expected":obj!{}},
        obj! {"id":"lzss-counter","action":"lzss","input":obj!{"kind":"counter","length":9000},"expected":obj!{}},
        obj! {"id":"lzss-maxdist","action":"lzss","input":obj!{"kind":"max-distance"},"expected":obj!{}},
        obj! {"id":"lzss-hex-empty","action":"lzss","input":obj!{"kind":"hex","hex":""},"expected":obj!{}},
        obj! {"id":"decode-lzss","action":"decode-lzss","input":obj!{"encoded":"000000","length":2},"expected":obj!{"length":2}},
        obj! {"id":"mask","action":"mask","input":obj!{"width":64,"height":32,"rgba":fwmod::hex(&synthetic_rgba()),"target_h":20},"expected":obj!{"accepted":true}},
        obj! {"id":"mask-bad","action":"mask","input":obj!{"width":0,"height":1,"rgba":"","target_h":1},"expected":obj!{"refusal":"E_PARAMETER"}},
        obj! {"id":"validate-ok","action":"validate","input":obj!{"recipe":valid_recipe},"expected":obj!{"valid":true}},
        obj! {"id":"validate-bad","action":"validate","input":obj!{"recipe":bad_recipe},"expected":obj!{"refusal":"E_RECIPE"}},
        obj! {"id":"output-path","action":"output-path","input":obj!{},"expected":obj!{"refusal":"E_OUTPUT_PATH"}},
        obj! {"id":"truncate-codec","action":"truncate-codec","input":obj!{},"expected":obj!{"refusal":"E_CODEC"}},
        obj! {"id":"unknown-stock","action":"unknown-stock","input":obj!{},"expected":obj!{"refusal":"E_UNKNOWN_FIRMWARE"}},
        obj! {"id":"ic705-feedback","action":"ic705-feedback","input":obj!{},"expected":obj!{"inverse":true}},
        obj! {"id":"decode","action":"decode","input":syn(obj!{}),"expected":obj!{"identity":obj!{"model":"TEST","version":"1.0"}}},
        obj! {"id":"build","action":"build","input":syn(obj!{"recipes":vec![obj!{"id":"b","ops":vec![ops("cpu","0x1000","00","ff")]}]}),"expected":obj!{"length":224,"length_equals_stock":true,"changes":1}},
        obj! {"id":"atomic","action":"atomic","input":syn(obj!{"recipes":vec![obj!{"id":"r1","ops":vec![ops("cpu","0x1000","00","ff")]},obj!{"id":"r2","ops":vec![ops("cpu","0x1000","ff","aa")]}]}),"expected":obj!{"refusal":"E_OVERLAP","unchanged":true}},
        obj! {"id":"order","action":"order","input":syn(obj!{"recipes":vec![obj!{"id":"r1","ops":vec![ops("cpu","0x1000","00","11")]},obj!{"id":"r2","ops":vec![ops("cpu","0x1001","00","22")]}]}),"expected":obj!{"independent":true}},
        obj! {"id":"corrupt-seal","action":"corrupt-seal","input":syn(obj!{"offset":0}),"expected":obj!{"refusal":"E_MD5_MISMATCH"}},
        obj! {"id":"feature","action":"feature","input":syn(obj!{"feature":"region"}),"expected":obj!{"refusal":"E_NO_TABLE"}},
        obj! {"id":"capabilities","action":"capabilities","input":syn(obj!{}),"expected":obj!{"region":obj!{"status":"unavailable"}}},
        obj! {"id":"factory-capabilities","action":"factory-capabilities","input":syn(obj!{"factory_assets":true,"features":vec![Value::from("logo")]}),"expected":obj!{"logo":obj!{"status":"unavailable"}}},
        obj! {"id":"profile-padding","action":"profile-padding","input":syn(obj!{}),"expected":obj!{"refusal":"E_PADDING_NOT_ZERO"}},
        obj! {"id":"table-evidence","action":"table-evidence","input":syn(obj!{}),"expected":obj!{"refusal":"E_TABLE"}},
        obj! {"id":"verify-tamper","action":"verify-tamper","input":syn(obj!{}),"expected":obj!{"refusal":"E_INTERNAL"}},
        obj! {"id":"table-identity","action":"table-identity","input":syn(obj!{"identity":obj!{"version":"9.9"}}),"expected":obj!{"refusal":"E_WRONG_RELEASE"}},
        obj! {"id":"codec-call-encode","action":"codec-call","input":syn(obj!{"method":"encode"}),"expected":obj!{"accepted":true}},
    ]
}
#[test]
fn all_portable_conformance_cases() {
    let cases = synthetic_cases();
    let catalogue = Catalogue::bundled().unwrap();
    let mut index = BTreeMap::new();
    let dir = std::env::var_os("ICOM_FW_DIR")
        .map(PathBuf::from)
        .unwrap_or_else(|| Path::new(env!("CARGO_MANIFEST_DIR")).join("../../private"));
    stock_index(&dir, &mut index);
    let (mut pass, mut skip, mut fail) = (0usize, 0usize, 0usize);
    let mut results = Vec::new();
    let mut ids = std::collections::BTreeSet::new();
    for c in &cases {
        let id = text(c, "id").unwrap();
        assert!(ids.insert(id));
        let input = &c["input"];
        let expected = &c["expected"];
        let path =
            if input.get("stock").is_some() && c["action"].as_str() != Some("table-capabilities") {
                match index.get(input["stock"]["container_md5"].as_str().unwrap()) {
                    Some(p) => Some(p.as_path()),
                    None => {
                        skip += 1;
                        let detail = format!(
                            "missing stock {} {} MD5 {}",
                            input["stock"]["model"].as_str().unwrap(),
                            input["stock"]["version"].as_str().unwrap(),
                            input["stock"]["container_md5"].as_str().unwrap()
                        );
                        println!("SKIP {id}: {detail}");
                        results.push(obj! {"id":id,"status":"SKIP","detail":detail});
                        continue;
                    }
                }
            } else {
                None
            };
        let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            match execute(c, &catalogue, path) {
                Err(e) => assert_eq!(
                    expected["refusal"].as_str(),
                    Some(format!("{:?}", e.code).as_str()),
                    "{id}: {e}"
                ),
                Ok(got) => {
                    assert!(
                        expected.get("refusal").is_none() || c["action"].as_str() == Some("atomic"),
                        "{id}: expected refusal, got {got:?}"
                    );
                    subset(&got, expected, id);
                }
            }
        }));
        match result {
            Ok(()) => {
                pass += 1;
                println!("PASS {id}");
                results.push(obj! {"id":id,"status":"PASS"});
            }
            Err(e) => {
                fail += 1;
                let detail = e
                    .downcast_ref::<String>()
                    .map(String::as_str)
                    .or_else(|| e.downcast_ref::<&str>().copied())
                    .unwrap_or("case panicked");
                println!("FAIL {id}: {detail}");
                results.push(obj! {"id":id,"status":"FAIL","detail":detail});
            }
        }
    }
    let report = obj! {"counts":obj!{"PASS":pass,"SKIP":skip,"FAIL":fail},"cases":results};
    println!("conformance: {pass} PASS, {skip} SKIP, {fail} FAIL");
    if let Some(path) = std::env::var_os("FWMOD_CONFORMANCE_REPORT") {
        std::fs::write(path, json::pretty(&report)).unwrap();
    }
    assert_eq!(fail, 0, "conformance failures");
    assert_eq!(pass + skip, cases.len());
    if std::env::var_os("FWMOD_REQUIRE_ALL_STOCK").is_some() {
        assert_eq!(skip, 0, "required stock is absent");
    }
}
