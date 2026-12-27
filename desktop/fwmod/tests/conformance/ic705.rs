//! Port of the MIT per-radio conformance adapter. No firmware bytes are retained.
use super::*;
use fwmod::radios::ic705::{
    self as radio, BODY_BASE, HEADER, IC705, MAIN_SIZE, RAM_END, RAM_START, SLOT, STREAM,
    STREAM_HEADER,
    transform::{feedback_decode, feedback_encode, feedback_reverse, lzss_decode},
};
pub fn execute(
    action: &str,
    inp: &Value,
    catalogue: &Catalogue,
    path: Option<&Path>,
) -> Result<Value> {
    if action == "ic705-feedback" {
        let mut plain: Vec<_> = (0..=255u8).cycle().take(256 * 33).collect();
        plain.push(255);
        let (cipher, last) = feedback_encode(&plain, 100, 155);
        let (decoded, end) = feedback_decode(&cipher, 100, 155);
        let (reverse, initial) = feedback_reverse(&cipher, 100, last);
        assert_eq!(plain, decoded);
        assert_eq!(plain, reverse);
        assert_eq!(initial, 155);
        assert_eq!(last, end);
        let (mut left, previous) = feedback_encode(&plain[..939], 100, 31);
        left.extend(feedback_encode(&plain[939..], 1039, previous).0);
        assert_eq!(left, feedback_encode(&plain, 100, 31).0);
        return Ok(obj! {"inverse":true,"length":cipher.len(),"md5":md5(&cipher)});
    }
    let stock = std::fs::read(path.expect("private stock located")).unwrap();
    if action == "ic705-wrong-table" {
        let table = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("data")
            .join(text(inp, "table")?);
        let mut p = Profile::load(&std::fs::read(table).unwrap())?;
        put(&mut p.identity, "container_md5", md5(&stock));
        Build::new(&stock, p, false)?;
        return Ok(obj! {"accepted":true});
    }
    let mut b = Build::new(&stock, catalogue.identify(&stock)?, false)?;
    assert_eq!(b.profile.identity, inp["stock"]);
    let codec = b.profile.codec.clone();
    let mut u = radio::unpack(&stock)?;
    match action {
        "ic705-ram-marker" => {
            let marker: Vec<_> = (0..RAM_END - RAM_START)
                .map(|i| (i * 73 + 41) as u8)
                .collect();
            let r = make_recipe(
                &obj! {"id":"ram-marker","ops":vec![obj!{"op":"write_into_padding","region":"fwmod-ram","at":fwmod::h(RAM_START),"bytes":fwmod::hex(&marker)}]},
                &b,
            )?;
            b.apply(&r)?;
            let out = b.seal()?;
            let decoded = codec.decode(&out.bytes)?;
            assert_eq!(decoded["body"].data[RAM_START - BODY_BASE..], marker);
            Ok(
                obj! {"md5":md5(&out.bytes),"length":out.bytes.len(),"budget":out.manifest["budget"].clone(),"body_length":decoded["body"].data.len(),"marker_md5":md5(&marker)},
            )
        }
        "ic705-inverses" => {
            assert_eq!(
                feedback_encode(&u.clear, HEADER, u.iv).0,
                stock[HEADER..HEADER + MAIN_SIZE]
            );
            let mut streams = vec![(
                "main",
                u.clear[STREAM..STREAM + u.csize].to_vec(),
                u.body.len(),
                true,
            )];
            let (sizes, _) = radio::layout(&stock)?;
            for domain in &u.domains[1..] {
                if domain.start == domain.end {
                    continue;
                }
                let cipher = &stock[domain.start..domain.end];
                let previous = (cipher[0] ^ 255).wrapping_sub(0x4b);
                let (decoded, _) = feedback_decode(cipher, HEADER, previous);
                assert_eq!(feedback_encode(&decoded, HEADER, previous).0, cipher);
                if domain.name == "subcpu" {
                    streams.push(("aux1", decoded[..sizes[3]].to_vec(), sizes[4], false));
                    streams.push(("aux2", decoded[sizes[3]..].to_vec(), sizes[6], false));
                } else {
                    streams.push((
                        if domain.name == "dsp" { "dsp" } else { "wlan" },
                        decoded,
                        sizes[if domain.name == "dsp" { 8 } else { 10 }],
                        false,
                    ));
                }
            }
            let mut checks = BTreeMap::new();
            for (name, stream, length, tail) in streams {
                let result = radio::checked_lzss(&stream, length, tail)?;
                let independent = lzss_decode(&stream, length)?;
                assert_eq!(result, independent);
                checks.insert(
                    name.into(),
                    obj! {"length":length,"md5":md5(&result.0),"consumed":result.1},
                );
            }
            Ok(
                obj! {"feedback_inverse":true,"lzss_same_as_section_7":true,"streams":Value::Object(checks)},
            )
        }
        "ic705-overflow" => {
            if text(inp, "kind")? == "ram" {
                b.image["body"].data.resize(RAM_END - BODY_BASE + 1, 0);
            } else {
                b.image["body"].data = counter(u.body.len());
            }
            codec.encode(&stock, &b.image)?;
            Ok(obj! {"accepted":true})
        }
        "ic705-malformed" => {
            let mut changed = stock.clone();
            match text(inp, "kind")? {
                "truncated" => {
                    codec.decode(&stock[..stock.len() - 1])?;
                    return Ok(obj! {"accepted":true});
                }
                "header-size" => {
                    changed[0x54..0x58].fill(255);
                    codec.decode(&changed)?;
                    return Ok(obj! {"accepted":true});
                }
                "stream-size" => u.clear[STREAM_HEADER..STREAM_HEADER + 4]
                    .copy_from_slice(&((SLOT + 1) as u32).to_le_bytes()),
                "output-size" => u.clear[STREAM_HEADER + 4..STREAM_HEADER + 8].fill(255),
                "bootstrap" => u.clear[0] ^= 1,
                "embedded-subcpu" => u.clear[0x262010] ^= 1,
                "ej-lock" | "build-tag" => {
                    let mut image = b.image.clone();
                    image["body"].data[if text(inp, "kind")? == "ej-lock" {
                        0x40
                    } else {
                        0x58
                    }] ^= 1;
                    codec.release(&stock, &image)?;
                    return Ok(obj! {"accepted":true});
                }
                "header-tag" => {
                    changed[4] ^= 1;
                    codec.release(&changed, &b.image)?;
                    return Ok(obj! {"accepted":true});
                }
                kind => panic!("unsupported malformed {kind}"),
            }
            reseal_main(&mut changed, &u.clear, u.iv);
            codec.decode(&changed)?;
            Ok(obj! {"accepted":true})
        }
        "ic705-tamper" => {
            let mut output = codec.encode(&stock, &b.image)?;
            if text(inp, "kind")? == "header" {
                output[12] ^= 1;
            } else {
                let mut plan = radio::unpack(&output)?;
                plan.clear[0x26b000] ^= 1;
                reseal_main(&mut output, &plan.clear, plan.iv);
            }
            codec.verify(&stock, &output, &b.image)?;
            Ok(obj! {"accepted":true})
        }
        "ic705-domains" => {
            let out = b.seal()?;
            let planned = codec.decode(&out.bytes)?;
            for d in &planned.domains {
                assert_eq!(
                    fwmod::digest(&out.bytes[d.start..d.end]),
                    out.bytes[d.digest_offset..d.digest_offset + 16]
                );
            }
            let after = radio::unpack(&out.bytes)?;
            let mut protected = BTreeMap::new();
            for check in b.profile.facts["protected_main"].as_array().unwrap() {
                let (start, length) = (number(check, "offset")?, number(check, "length")?);
                assert_eq!(
                    after.clear[start..start + length],
                    u.clear[start..start + length]
                );
                protected.insert(text(check,"name")?.into(),obj!{"offset":start,"length":length,"md5":md5(&after.clear[start..start+length])});
            }
            assert_eq!(
                stock[u.domains[0].end + 16..],
                out.bytes[u.domains[0].end + 16..]
            );
            assert!(IC705.probe(&stock));
            let matches: Vec<_> = fwmod::radios::codecs()
                .into_iter()
                .filter(|c| c.probe(&stock))
                .collect();
            assert_eq!(matches.len(), 1);
            assert_eq!(matches[0].model(), "IC-705");
            Ok(
                obj! {"md5":md5(&out.bytes),"length":out.bytes.len(),"seals":out.manifest["output"]["seals"].clone(),"protected":Value::Object(protected)},
            )
        }
        _ => panic!("unsupported 705 action {action}"),
    }
}
fn put(v: &mut Value, key: &str, value: impl Into<Value>) {
    let Value::Object(o) = v else {
        panic!("object")
    };
    o.insert(key.into(), value.into());
}
fn reseal_main(output: &mut [u8], clear: &[u8], iv: u8) {
    let (cipher, _) = feedback_encode(clear, HEADER, iv);
    output[HEADER..HEADER + MAIN_SIZE].copy_from_slice(&cipher);
    output[HEADER + MAIN_SIZE..HEADER + MAIN_SIZE + 16].copy_from_slice(&fwmod::digest(&cipher));
}
