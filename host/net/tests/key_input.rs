#![cfg(feature = "usb-key")]
use bcm2710_net::{ctl, settings};
#[test]
fn key_configuration_is_card_backed_and_status_is_read_only() {
    let mut s = settings::Settings::default();
    for command in [
        "cw-input on",
        "cw-input device 1234 5678",
        "cw-input keys 2f 30",
        "cw-input serial ri dsr",
    ] {
        settings::change(&mut s, command).unwrap();
    }
    let decoded = settings::Settings::decode(&s.encode().unwrap()).unwrap();
    assert!(decoded == s);
    assert_eq!(decoded.cw_input.keys, [0x2f, 0x30]);
    assert_eq!(decoded.cw_input.serial, [3, 1]);
    assert!(!ctl::writes(&ctl::parse(b"cw-input list").unwrap()));
    assert!(!ctl::writes(&ctl::parse(b"cw-input status").unwrap()));
    assert!(ctl::writes(&ctl::parse(b"cw-input on").unwrap()));
    assert!(settings::change(&mut s, "cw-input serial cts dsr").is_err());
    assert!(settings::change(&mut s, "cw-input keys 01 e4").is_err());
}
