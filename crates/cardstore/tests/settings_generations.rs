//! Synthetic files emitted by the real integration 9/10 writers. No firmware.
use cardstore::settings::{BYTES, CwInput, Settings, Text, UsbSpeaker};

const FILES: [[&[u8]; 3]; 2] = [
    [include_bytes!("fixtures/integration9-access0.settings"),
     include_bytes!("fixtures/integration9-access1.settings"),
     include_bytes!("fixtures/integration9-access2.settings")],
    [include_bytes!("fixtures/integration10-access0.settings"),
     include_bytes!("fixtures/integration10-access1.settings"),
     include_bytes!("fixtures/integration10-access2.settings")],
];

fn policy(s: &Settings, access: u8) {
    assert_eq!(s.access, access);
    assert_eq!(s.pin.as_str(), "synthetic-generation-pin");
    assert_eq!(s.host_count, 2);
    assert_eq!(s.hosts[..2], [[10, 44, 0, 2], [10, 44, 0, 3]]);
    assert_eq!(s.hostname.as_str(), "compat-fixture");
}

#[test]
fn actual_older_writers_keep_access_and_optional_fields() {
    for (generation, files) in FILES.iter().enumerate() {
        for (access, bytes) in files.iter().enumerate() {
            let s = Settings::decode(bytes).unwrap();
            policy(&s, access as u8);
            if generation == 0 {
                assert!(s.cw_input == CwInput::default());
                assert!(s.usb_speakers.iter().all(|k| *k == UsbSpeaker::EMPTY));
            } else {
                assert!(s.cw_input.enabled);
                assert_eq!((s.cw_input.vendor, s.cw_input.product), (0x1234, 0x5678));
                assert!(s.usb_speakers[0] == UsbSpeaker::new(0x08bb, 0x2902, b"A\0", 1, 0).unwrap());
            }
            policy(&Settings::decode(&s.encode().unwrap()).unwrap(), access as u8);
        }
    }
}

// An independent reader with fixed IHVSET01 base offsets and only USB1 support.
// It has no CW settings type or knowledge of the production section decoder.
fn older_reader(bytes: &[u8]) -> (u8, &str, u8, &[u8], usize) {
    assert_eq!(bytes.len(), BYTES);
    assert_eq!(&bytes[..8], b"IHVSET01");
    assert_eq!(hv_core::crc32::update(0, &bytes[..2044]).to_le_bytes(), bytes[2044..]);
    let access = bytes[127];
    let hosts = bytes[128];
    let pin = core::str::from_utf8(&bytes[132..132 + bytes[131] as usize]).unwrap();
    let tail = 8 + 3 * 14 + 64 + 1 + 3 + 3 + 4 + 2 + 4 + 65 + 8 * 4 + 4 + 2 + 33 + 4 * 194;
    assert_eq!(&bytes[tail..tail + 8], b"XSET\xff\x01\0\0");
    let mut at = tail + 8;
    let mut speakers = 0;
    while at < 2044 && bytes[at..2044].iter().any(|b| *b != 0) {
        assert!(at + 6 <= 2044);
        let tag = &bytes[at..at + 4];
        let len = u16::from_le_bytes(bytes[at + 4..at + 6].try_into().unwrap()) as usize;
        at += 6;
        assert!(at + len <= 2044);
        if tag == b"USB1" {
            assert_eq!(len, 786);
            speakers += 1;
        }
        at += len;
    }
    (access, pin, hosts, &bytes[196..228], speakers)
}

#[test]
fn current_writer_loads_in_reader_with_fewer_sections() {
    for access in 0..=2 {
        let mut s = Settings::decode(FILES[1][access as usize]).unwrap();
        s.pin = Text::new("synthetic-generation-pin").unwrap();
        let bytes = s.encode().unwrap();
        let old = older_reader(&bytes);
        assert_eq!(old.0, access);
        assert_eq!(old.1, s.pin.as_str());
        assert_eq!(old.2, s.host_count);
        assert_eq!(&old.3[..8], &[10, 44, 0, 2, 10, 44, 0, 3]);
        assert_eq!(old.4, 1);
    }
}
