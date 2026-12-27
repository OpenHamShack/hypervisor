#![allow(dead_code)]
use armdis::{Extension, Flow, Mode, decode};

pub fn thumb_word(w: u32) -> u32 {
    match w >> 24 {
        0xf2 | 0xf3 => 0xef00_0000 | ((w & 0x0100_0000) << 4) | (w & 0x00ff_ffff),
        0xf4 => 0xf900_0000 | (w & 0x00ff_ffff),
        _ => 0xe000_0000 | (w & 0x0fff_ffff),
    }
}
pub fn bytes(w: u32, mode: Mode) -> [u8; 4] {
    if mode == Mode::Arm {
        w.to_le_bytes()
    } else {
        let w = thumb_word(w);
        let a = (w >> 16) as u16;
        let b = w as u16;
        [a as u8, (a >> 8) as u8, b as u8, (b >> 8) as u8]
    }
}
pub fn check(cases: &[(u32, &str)]) {
    for &(w, text) in cases {
        for mode in [Mode::Arm, Mode::Thumb] {
            let i = decode(&bytes(w, mode), 0x1000, mode);
            assert!(!i.undefined, "{mode:?} {w:08x}: {}", i.text);
            assert_eq!(i.text.as_str(), text, "{mode:?} {w:08x}");
            assert_eq!((i.len, i.flow, i.target), (4, Flow::Next, None));
            assert_eq!(
                i.cond,
                if mode == Mode::Arm {
                    (w >> 28) as u8
                } else {
                    14
                }
            );
            let extension =
                if text.starts_with("vfma") || text.starts_with("vfms") || text.starts_with("vfnm")
                {
                    Some(Extension::VfpV4)
                } else if text.contains("f16") {
                    Some(Extension::VfpV3Half)
                } else {
                    None
                };
            assert_eq!(i.extension, extension, "{text}");
        }
    }
}
