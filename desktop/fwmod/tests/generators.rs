mod common;
use common::*;
use fwmod::{
    Build, Code,
    generators::{self, Mask},
    json::Value,
    obj,
};
fn label_fixture() -> Build {
    let mut b = fixture();
    b.image["body"].data.resize(400, 0);
    b.profile.regions[1].start = 0x11c0;
    b.profile.regions[1].end = 0x1200;
    for (a, p) in [
        (64, 0x1080u32),
        (72, 0x1090),
        (80, 0x10a0),
        (88, 0x1090),
        (96, 0x10c0),
    ] {
        b.image["body"].data[a..a + 4].copy_from_slice(&p.to_le_bytes())
    }
    for (at, s) in [
        (128, b"Format\0".as_slice()),
        (144, b"Unmount\0"),
        (160, b"Very Long Text Name\0"),
        (192, b"\x06Card\0"),
    ] {
        b.image["body"].data[at..at + s.len()].copy_from_slice(s)
    }
    b.profile.features = obj! {"labels":obj!{"asset_classes":vec![Value::from("label_text")],"body_base":"0x1000","encoding":"ascii","printable":vec![32usize.into(),126usize.into()],"icon_below":32,"alignment":4,"relocation_region":"ram","tables":vec![obj!{"name":"catalog","base":"0x1040","record":8,"count":3,"index_base":0,"field":0,"icon":false,"max_length":19},obj!{"name":"screen-label","base":"0x1060","record":8,"count":1,"index_base":19,"field":0,"icon":true,"max_length":4}]}};
    b.profile.assets = obj! {"label_text":obj!{"placement":"container"}};
    b
}
fn pairs(a: &[(&str, &str)]) -> Vec<(String, String)> {
    a.iter()
        .map(|(a, b)| (a.to_string(), b.to_string()))
        .collect()
}
#[test]
fn labels_relocate_preserve_icons_shared_refs_and_refuse_unsafe_inputs() {
    let mut b = label_fixture();
    let r = generators::labels(
        &b,
        &pairs(&[
            ("Format", "Format Card"),
            ("Unmount", "Eject"),
            ("Card", "Deck"),
        ]),
        false,
    )
    .unwrap();
    b.apply(&r).unwrap();
    assert_eq!(&b.image["body"].data[144..152], b"Eject\0\0\0");
    assert_eq!(&b.image["body"].data[192..198], b"\x06Deck\0");
    assert_eq!(
        u32::from_le_bytes(b.image["body"].data[64..68].try_into().unwrap()),
        0x11c0
    );
    assert_eq!(&b.image["body"].data[448..460], b"Format Card\0");
    assert!(r.data()["summary"].as_str().unwrap().contains("1 more"));
    for ps in [
        pairs(&[("Format", "A"), ("Format", "B")]),
        pairs(&[("Unknown", "X")]),
        pairs(&[("Format", "Fórmat")]),
        pairs(&[("Format", "")]),
        pairs(&[("Format", "X".repeat(20).as_str())]),
        pairs(&[("Format", "TX")]),
        pairs(&[("Format", "KEY")]),
        pairs(&[("Format", "BAND EDGE")]),
        pairs(&[("Format", "4630KHZ")]),
    ] {
        refused(
            generators::labels(&label_fixture(), &ps, false),
            Code::E_PARAMETER,
        )
    }
    generators::labels(&label_fixture(), &pairs(&[("Format", "TX")]), true).unwrap();
    generators::labels(&label_fixture(), &pairs(&[("Format", "KEYBOARD")]), false).unwrap();
    let mut b = label_fixture();
    b.image["body"].data[104..108].copy_from_slice(&0x1091u32.to_le_bytes());
    let r = generators::labels(&b, &pairs(&[("Unmount", "Eject")]), false).unwrap();
    assert_eq!(
        r.data()["ops"][0]["op"].as_str(),
        Some("write_into_padding")
    );
    b.profile.regions[1].end = b.profile.regions[1].start + 1;
    refused(
        generators::labels(&b, &pairs(&[("Format", "Format Card")]), false),
        Code::E_BUDGET,
    );
}
fn logo_fixture() -> Build {
    let mut b = fixture();
    let word = |b: &mut Build, a: usize, n: u32| {
        b.image["body"].data[a..a + 4].copy_from_slice(&n.to_le_bytes())
    };
    for (a, n) in [
        (68, 2),
        (72, 2),
        (80, 0x8114),
        (100, 4),
        (104, 4),
        (112, 0x8200),
    ] {
        word(&mut b, a, n)
    }
    b.profile.assets =
        obj! {"boot_logo":obj!{"placement":"container"},"code":obj!{"placement":"container"}};
    b.profile.features = obj! {"logo":obj!{"asset_classes":vec![Value::from("boot_logo"),"code".into()],"body_base":"0x1000","space":"flash","region":"flash-gap","placement_alignment":4,"stride_alignment":4,"pointer_bias":4,"headers":vec![obj!{"addr":"0x1040","width":2,"height":2,"pointer":"0x8114"},obj!{"addr":"0x1060","width":4,"height":4,"pointer":"0x8200"}],"positions":obj!{"word_x":"0x1020","word_y":"0x1024","ring_x":"0x1028","ring_y":"0x102c"},"ring_offset":vec![(-2).into(),(-2).into()],"centre":vec![40usize.into(),40usize.into()],"screen":vec![100usize.into(),100usize.into()],"subtitle_top":80,"pointer_base":"0x8000"}};
    b
}
#[test]
fn logo_placement_header_expectations_space_and_asset_refusals() {
    let m = Mask {
        width: 2,
        height: 2,
        rows: vec![255; 4],
    };
    for keep in [true, false] {
        let mut b = logo_fixture();
        let r = generators::logo(&b, &m, keep, None, "test").unwrap();
        b.apply(&r).unwrap();
        assert_eq!(
            &b.image["flash"].data[260..268],
            &[255, 255, 0, 0, 255, 255, 0, 0]
        );
        assert_eq!(b.read("body", 0x1064, 8).unwrap(), [2, 0, 0, 0, 2, 0, 0, 0]);
    }
    let b = logo_fixture();
    refused(
        generators::logo(&b, &m, true, Some((0, 0)), "test"),
        Code::E_PARAMETER,
    );
    refused(
        generators::logo(&b, &m, false, Some((99, 0)), "test"),
        Code::E_PARAMETER,
    );
    let large = Mask {
        width: 50,
        height: 1,
        rows: vec![255; 50],
    };
    refused(
        generators::logo(&b, &large, false, Some((0, 0)), "test"),
        Code::E_BUDGET,
    );
    let mut b = logo_fixture();
    b.image["body"].data[68] = 3;
    refused(
        generators::logo(&b, &m, true, None, "test"),
        Code::E_EXPECT_MISMATCH,
    );
    let mut b = logo_fixture();
    b.profile.features = Value::Null;
    refused(
        generators::logo(&b, &m, true, None, "test"),
        Code::E_NO_TABLE,
    );
    b.profile.assets = obj! {"boot_logo":obj!{"placement":"factory","location":"On a different processor's factory flash"}};
    refused(
        generators::logo(&b, &m, true, None, "test"),
        Code::E_ASSET_NOT_IN_CONTAINER,
    );
}
