mod common;
use common::*;
use fwmod::{
    Build, Code,
    json::{self, Value},
    obj,
};
use std::path::Path;

/// A minimal, firmware-free IC-9700 table: a dummy stock MD5 and empty
/// strategy set, enough to exercise the schema loader without any Icom bytes.
fn synthetic_ic9700_table() -> Value {
    let placement =
        obj! {"placement":"container","domain":"main","location":"synthetic","evidence":"synthetic"};
    let assets = Value::Object(
        fwmod::data::ASSETS
            .iter()
            .map(|a| (a.to_string(), placement.clone()))
            .collect(),
    );
    let unavailable = Value::Object(
        fwmod::data::FEATURES
            .iter()
            .map(|f| (f.to_string(), Value::from("no proven table in the public tree")))
            .collect(),
    );
    obj! {"fwmod_table":1,"codec":"ic9700-rza1-v1","firmware":obj!{"model":"IC-9700","version":"0.0-test","container_md5":"0".repeat(32)},"facts":obj!{},"regions":Vec::<Value>::new(),"assets":assets,"features":obj!{},"unavailable":unavailable}
}
#[test]
fn hashes_json_and_ascii_canonicalisation() {
    assert_eq!(fwmod::md5(b""), "d41d8cd98f00b204e9800998ecf8427e");
    assert_eq!(fwmod::md5(b"abc"), "900150983cd24fb0d6963f7d28e17f72");
    assert_eq!(
        fwmod::md5(&vec![b'a'; 1_000_000]),
        "7707d6ae4e027c70eea2a935c2296f21"
    );
    let v = json::parse(br#" {"z": [true,null,1.2e-3], "a":"\ud83d\ude03\n\u00e4"} "#).unwrap();
    let text = json::pretty(&v);
    assert!(text.contains("\\ud83d\\ude03\\n\\u00e4"));
    assert_eq!(json::parse(text.as_bytes()).unwrap(), v);
    for bad in [
        "",
        "{",
        "[1,]",
        "[01]",
        "1.",
        "1e",
        "true false",
        "{\"a\":1,\"a\":2}",
        "\"\\ud800\"",
        "\"\\udc00\"",
        "\"\\u+001\"",
        "\"\n\"",
    ] {
        refused(json::parse(bad.as_bytes()), Code::E_RECIPE)
    }
}
#[test]
fn lzss_edges_and_g1() {
    let mut input = (0..20000)
        .map(|i| ((i * 7 + (i >> 5)) & 255) as u8)
        .collect::<Vec<_>>();
    input.extend(b"ABCDEFGH".repeat(300));
    input.extend(vec![0; 5000]);
    input.extend((0..=255u8).cycle().take(1024));
    let c = fwmod::lzss::compress(&input);
    assert_eq!(c.len(), 4200);
    assert_eq!(fwmod::md5(&c), "eb21e681b7c9e66b711e70c09f049afd");
    assert_eq!(fwmod::lzss::decompress(&c, input.len()).unwrap().0, input);
    let mut random = Vec::new();
    let mut rng = 0x12345678u32;
    for _ in 0..18000 {
        rng ^= rng << 13;
        rng ^= rng >> 17;
        rng ^= rng << 5;
        random.push(rng as u8)
    }
    for data in [
        vec![],
        vec![1],
        vec![1, 2],
        vec![1; 3],
        vec![0; 4097],
        b"ab".repeat(5000),
        (0..=255u8).cycle().take(9000).collect(),
        random,
    ] {
        let c = fwmod::lzss::compress(&data);
        assert_eq!(fwmod::lzss::decompress(&c, data.len()).unwrap().0, data)
    }
    for bad in [vec![], vec![1], vec![0], vec![0, 0]] {
        refused(fwmod::lzss::decompress(&bad, 1), Code::E_CODEC)
    }
    assert_eq!(
        fwmod::lzss::decompress(&[0, 0, 0], 2).unwrap().0,
        vec![0, 0]
    ); // match clipped to out_len
    assert_eq!(
        fwmod::lzss::decompress(&[1, b'x', 0xee, 0xff], 19)
            .unwrap()
            .0,
        vec![b'x'; 19]
    ); // overlapping ring copy
}
#[test]
fn masks_g2_g3_g5_and_edge_cases() {
    let mut rgba = Vec::new();
    for y in 0..32 {
        for x in 0..64 {
            if x < 4 || y < 4 || x >= 60 || y >= 28 {
                rgba.extend([0; 4])
            } else {
                let v = (x * 8) as u8;
                rgba.extend([v, v, v, if (x + y) % 5 == 0 { 128 } else { 255 }])
            }
        }
    }
    for (height, width, expected, hash) in [
        (20, 440, (47, 20), "8d80a110fe699c3907d51d0f68e15c99"),
        (100, 120, (120, 51), "e6c0d5f6705e769f239d26ebdda479e0"),
    ] {
        let m = fwmod::generators::mask_from_rgba(64, 32, &rgba, height, width, false).unwrap();
        assert_eq!((m.width, m.height), expected);
        assert_eq!(fwmod::md5(&m.rows), hash)
    }
    for (w, h, data, th, mw) in [
        (0, 1, vec![], 1, 1),
        (2, 2, vec![0; 16], 44, 440),
        (1, 1, vec![255; 3], 44, 440),
        (1, 1, vec![255; 4], 0, 440),
    ] {
        refused(
            fwmod::generators::mask_from_rgba(w, h, &data, th, mw, false),
            Code::E_PARAMETER,
        )
    }
    assert_eq!(
        fwmod::generators::mask_from_rgba(1, 1, &[0, 0, 0, 255], 1, 1, true)
            .unwrap()
            .rows,
        vec![255]
    );
    assert_eq!(
        fwmod::generators::mask_from_rgba(2, 1, &[7, 7, 7, 255, 9, 9, 9, 255], 2, 4, false)
            .unwrap()
            .rows,
        vec![9; 4]
    ); // visible crop excludes opacity <=8
    refused(fwmod::generators::arm_mov_r0(257), Code::E_PARAMETER);
}
#[test]
fn container_three_seals_roundtrip_manifest_budget_and_revert() {
    let mut b = fixture();
    let stock = b.stock().to_vec();
    let untouched = b.revert();
    assert_eq!(stock, untouched);
    let r = recipe(
        &b,
        vec![
            rb(0x1028, "7f", "42"),
            padding("ram", 0x1100, "41424300"),
            obj! {"op":"set_pointer","addr":"0x1030","expect":"0x0","value":"0x1100"},
            obj! {"op":"replace_chunk_region","space":"flash","addr":"0x104","len":4,"expect_fill":0,"new":"01020304"},
        ],
    );
    b.apply(&r).unwrap();
    let a = b.seal().unwrap();
    let decoded = b.profile.codec.decode(&a.bytes).unwrap();
    assert_eq!(decoded.domains.len(), 3);
    assert_eq!(decoded["body"].data, b.image["body"].data);
    assert_eq!(b.revert(), stock);
    assert_eq!(a.bytes.len(), stock.len());
    assert_eq!(&a.bytes[352..], &stock[352..]);
    assert_eq!(
        a.manifest["budget"]["regions"]["ram"]["used"].as_u64(),
        Some(4)
    );
    assert_eq!(
        a.manifest["budget"]["body_ram"]["end"].as_str(),
        Some("0x1104")
    );
    assert_eq!(
        a.manifest["recipes"][0]["file_md5"].as_str(),
        Some(r.file_md5.as_str())
    );
    assert!(a.diff.contains("body length 128 -> 260"));
    assert_eq!(a.diff, b.diff_text());
    assert_eq!(
        json::pretty(&a.manifest),
        json::pretty(&b.seal().unwrap().manifest)
    );
    let mut planned = stock.clone();
    planned[32..352].copy_from_slice(&a.bytes[32..352]);
    assert_eq!(planned, a.bytes);
}

#[test]
fn public_tree_bundles_no_tables_and_loads_byo_tables_from_disk() {
    // The public tree ships no Icom tables or recipes; the catalogue is empty
    // until the user supplies their own with Catalogue::load(dir).
    let c = fwmod::Catalogue::bundled().unwrap();
    assert!(c.profiles.is_empty());
    assert!(c.recipes.is_empty());
    let disk = fwmod::Catalogue::load(&Path::new(env!("CARGO_MANIFEST_DIR")).join("data")).unwrap();
    assert!(disk.profiles.is_empty());
    assert!(disk.recipes.is_empty());
    refused(c.identify(b"unknown radio"), Code::E_UNKNOWN_FIRMWARE);
}
#[test]
fn schema_loader_rejects_missing_fields_and_duplicate_regions() {
    // Exercise the schema loader with a firmware-free bring-your-own table.
    let good = synthetic_ic9700_table();
    fwmod::Profile::load(json::pretty(&good).as_bytes()).expect("clean synthetic table loads");
    for key in [
        "fwmod_table",
        "firmware",
        "codec",
        "facts",
        "regions",
        "assets",
        "features",
        "unavailable",
    ] {
        let mut bad = good.clone();
        if let Value::Object(o) = &mut bad {
            o.remove(key);
        }
        assert!(
            fwmod::Profile::load(json::pretty(&bad).as_bytes()).is_err(),
            "{key}"
        );
    }
    let mut bad = good.clone();
    let region = obj! {"id":"dup","space":"body","kind":"padding","start":"0x1","end":"0x2","evidence":"synthetic"};
    put(&mut bad, "regions", vec![region.clone(), region]);
    refused(
        fwmod::Profile::load(json::pretty(&bad).as_bytes()),
        Code::E_TABLE,
    );
}
#[test]
fn duplicate_stock_tables_refuse_before_any_firmware_is_read() {
    let dir = std::env::temp_dir().join(format!("fwmod-duplicate-{}", std::process::id()));
    std::fs::create_dir_all(dir.join("radios/new-radio")).unwrap();
    let table = json::pretty(&synthetic_ic9700_table());
    std::fs::write(dir.join("radios/new-radio/first.json"), &table).unwrap();
    std::fs::write(dir.join("radios/new-radio/second.json"), &table).unwrap();
    let result = fwmod::Catalogue::load(&dir);
    std::fs::remove_dir_all(dir).unwrap();
    refused(result, Code::E_TABLE);
}

#[test]
fn endian_pointer_and_identity_checks_are_core_behaviour() {
    let mut b = fixture();
    b.image["body"].byteorder = fwmod::codec::ByteOrder::Big;
    let r = recipe(
        &b,
        vec![
            obj! {"op":"set_pointer","space":"body","addr":"0x1030","expect":"0x0","value":"0x12345678"},
        ],
    );
    b.apply(&r).unwrap();
    assert_eq!(b.read("body", 0x1030, 4).unwrap(), [0x12, 0x34, 0x56, 0x78]);
    let original = fixture();
    let mut p = original.profile.clone();
    put(&mut p.identity, "model", "Other");
    refused(Build::new(original.stock(), p, false), Code::E_WRONG_RADIO);
    let mut p = original.profile.clone();
    put(&mut p.identity, "version", "2.0");
    refused(
        Build::new(original.stock(), p, false),
        Code::E_WRONG_RELEASE,
    );
    let mut p = original.profile.clone();
    put(&mut p.identity, "container_md5", "0".repeat(32));
    refused(Build::new(original.stock(), p, false), Code::E_MD5_MISMATCH);
}

#[test]
fn synthetic_codec_cannot_be_selected_by_a_production_table() {
    refused(
        fwmod::Profile::load(br#"{"codec":"conformance-synthetic-v1"}"#),
        Code::E_CODEC,
    );
}
