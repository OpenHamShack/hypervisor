//! Address/hash facts only. Inputs, if requested, remain private and read only.
use ic7300::{PROBES, PROBES_V143, probes_for_image};

#[test]
fn unknown_or_short_images_do_not_get_release_breakpoints() {
    assert!(probes_for_image(&[]).is_empty());
    assert!(probes_for_image(&vec![0x55; 0xc0000]).is_empty());
    for ((old, old_name), (new, new_name)) in PROBES.iter().zip(PROBES_V143) {
        assert_eq!(old_name, new_name);
        let delta = if *old < 0x20051938 { 0x24 } else { 0x1c };
        assert_eq!(*new, old + delta);
    }
}

#[test]
fn explicit_private_code_profiles_select_stock_and_reject_a_code_edit() {
    let Some(dir) = std::env::var_os("ICOM7300_PROFILE_BODIES") else {
        eprintln!("SKIP: ICOM7300_PROFILE_BODIES unset");
        return;
    };
    for (version, expected) in [("142", PROBES), ("143", PROBES_V143)] {
        let mut body = std::fs::read(std::path::Path::new(&dir).join(version).join("body.bin")).unwrap();
        assert_eq!(probes_for_image(&body), expected);
        body[0xc0000] ^= 1; // A cosmetic/data edit beyond every timing probe.
        assert_eq!(probes_for_image(&body), expected);
        body[0x20] ^= 1;
        assert!(probes_for_image(&body).is_empty());
    }
}
