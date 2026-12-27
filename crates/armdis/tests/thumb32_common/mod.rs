#![allow(dead_code)]
use armdis::{Extension, Flow, Mode, decode};

pub fn bytes(first: u16, second: u16) -> [u8; 4] {
    let a = first.to_le_bytes();
    let b = second.to_le_bytes();
    [a[0], a[1], b[0], b[1]]
}

pub fn check(cases: &[(u16, u16, &str)]) {
    for &(first, second, text) in cases {
        let i = decode(&bytes(first, second), 0x1000, Mode::Thumb);
        assert_eq!(
            (i.len, i.undefined, i.cond),
            (4, false, 14),
            "{first:04x} {second:04x}: {}",
            i.text
        );
        assert_eq!(i.text.as_str(), text, "{first:04x} {second:04x}");
        assert_eq!((i.flow, i.target), (Flow::Next, None), "{text}");
        assert_eq!(
            i.extension,
            if text.starts_with("sdiv") || text.starts_with("udiv") {
                Some(Extension::IntegerDivide)
            } else {
                None
            }
        );
    }
}
