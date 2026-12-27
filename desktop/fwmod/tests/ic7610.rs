//! Entirely synthetic IC-7610 codec tests: a fake 8-bit-vector program in the
//! emulator-crate slot framing (length word + Okumura LZSS at BOOT), a fake
//! model identity, no real firmware bytes, digests or build tags anywhere. A
//! separate test exercises a real extracted flash only when ICOM7610_FLASH
//! points at a private one, and skips cleanly otherwise.
use fwmod::{
    Build, Code, Profile,
    codec::{BuildMode, ContainerCodec},
    json::Value,
    md5, obj,
    radios::ic7610::IC7610,
};
use std::{path::PathBuf, sync::Arc};

const BOOT: usize = 0x10000;

/// A synthetic extracted flash: 64 KiB of zero bootstrap, then the main slot
/// (a little-endian decompressed-length word, then the LZSS stream). The
/// "program" is a generic ARM reset vector plus a conventional version literal.
fn synthetic_flash() -> Vec<u8> {
    let mut main = vec![0u8; 0x400];
    main[..4].copy_from_slice(&[0x18, 0xf0, 0x9f, 0xe5]); // generic ARM ldr pc,[pc,#24]
    let tag = b"IC-7610 Ver\x001.00";
    main[0x40..0x40 + tag.len()].copy_from_slice(tag);
    let stream = fwmod::lzss::compress(&main);
    let mut flash = vec![0u8; BOOT];
    flash.extend_from_slice(&(main.len() as u32).to_le_bytes());
    flash.extend_from_slice(&stream);
    flash
}

fn synthetic_table(flash: &[u8]) -> Value {
    let placement = || {
        obj! {"placement":"container","domain":"main","location":"synthetic main program","evidence":"synthetic fixture, not a real codec"}
    };
    let assets = obj! {
        "boot_logo": placement(),
        "menu_tiles": placement(),
        "fonts": placement(),
        "label_text": placement(),
        "coverage_tables": placement(),
        "code": placement()
    };
    let reason = "synthetic fixture: IC-7610 is decode-only; no proven modification table";
    let unavailable = obj! {
        "region": reason,
        "gc-tx": reason,
        "logo": reason,
        "labels": reason,
        "loader": reason,
        "menu-tiles": reason,
        "fonts": reason
    };
    obj! {
        "fwmod_table": 1usize,
        "codec": "ic7610-rza1-v1",
        "firmware": obj!{"model":"IC-7610","version":"1.00","container_md5":md5(flash)},
        "facts": obj!{},
        "regions": Vec::<Value>::new(),
        "assets": assets,
        "features": obj!{},
        "unavailable": unavailable
    }
}

#[test]
fn synthetic_profile_decodes_read_only_and_refuses_building() {
    let flash = synthetic_flash();
    let profile =
        Profile::from_value(synthetic_table(&flash), Arc::new(IC7610)).expect("valid table");
    let build = Build::new(&flash, profile, false).expect("decode and validate synthetic stock");

    // Version came from the program literal, not the table.
    assert_eq!(build.profile.version(), "1.00");
    // Read-only: no writable spaces, one sealed-external main domain.
    assert!(build.image.spaces.is_empty());
    assert_eq!(build.image.domains.len(), 1);
    assert!(!build.image.domains[0].editable);
    assert_eq!(build.image.metadata["main_length"].as_u64(), Some(0x400));

    // Build mode is Disabled, and every standard feature reports unavailable.
    assert!(matches!(IC7610.build_mode(), BuildMode::Disabled(_)));
    let caps = build.profile.capabilities();
    for f in fwmod::data::FEATURES {
        assert_eq!(
            caps[f]["status"].as_str(),
            Some("unavailable"),
            "feature {f} must be unavailable",
        );
    }

    // Modification paths refuse.
    assert_eq!(
        build.generate("region", &obj! {}).unwrap_err().code,
        Code::E_NO_TABLE,
    );
    assert_eq!(
        build
            .profile
            .codec
            .encode(&flash, &build.image)
            .unwrap_err()
            .code,
        Code::E_CODEC,
    );
    assert_eq!(
        build.profile.codec.summary(&flash, &build.image).unwrap()["main_length"].as_u64(),
        Some(0x400),
    );
}

#[test]
fn probe_is_structural_not_a_fingerprint() {
    assert!(IC7610.probe(&synthetic_flash()));
    // An erased/zero slot has no program; a truncated image is rejected.
    assert!(!IC7610.probe(&vec![0u8; BOOT + 0x40]));
    assert!(!IC7610.probe(&[0u8; 16]));
    // A wrong identity MD5 in the table is refused by the engine.
    let flash = synthetic_flash();
    let mut table = synthetic_table(&flash);
    if let Value::Object(o) = &mut table {
        o.insert("firmware".into(), obj! {"model":"IC-7610","version":"1.00","container_md5":md5(b"not this file")});
    }
    let profile = Profile::from_value(table, Arc::new(IC7610)).expect("valid schema");
    match Build::new(&flash, profile, false) {
        Err(e) => assert_eq!(e.code, Code::E_MD5_MISMATCH),
        Ok(_) => panic!("expected E_MD5_MISMATCH"),
    }
}

#[test]
fn real_flash_decodes_read_only_when_present() {
    let Some(path) = std::env::var_os("ICOM7610_FLASH").map(PathBuf::from) else {
        eprintln!("SKIP: set ICOM7610_FLASH to a private extracted IC-7610 flash image");
        return;
    };
    let flash = std::fs::read(path).expect("explicit private input must be readable");
    assert!(
        IC7610.probe(&flash),
        "codec must recognise the supplied IC-7610 flash image",
    );
    let image = IC7610.decode(&flash).expect("decode real extracted flash");
    assert!(image.spaces.is_empty());
    assert_eq!(image.metadata["model"].as_str(), Some("IC-7610"));
    assert_eq!(image.metadata["container_md5"].as_str(), Some(md5(&flash).as_str()));
    // Building stays refused on real firmware too.
    assert_eq!(
        IC7610.encode(&flash, &image).unwrap_err().code,
        Code::E_CODEC,
    );
}
