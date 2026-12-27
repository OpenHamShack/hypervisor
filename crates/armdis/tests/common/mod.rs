use armdis::{Flow, Mode, decode};
// All expectations come from DDI 0406C.d A5/A8/B9 field tables. LLVM output
// is only a cross-check: our hex radix, cs/cc conditions, expanded lists,
// grouped absolute addresses and CPSR mask spelling are intentional.
pub fn check(cases: &[(u32, u32, &str, Flow, Option<u32>)]) {
    for &(word, addr, text, flow, target) in cases {
        let i = decode(&word.to_le_bytes(), addr, Mode::Arm);
        assert!(!i.undefined, "{word:08x}: {}", i.text);
        assert_eq!((i.len, i.cond), (4, (word >> 28) as u8), "{word:08x}");
        assert_eq!(i.text.as_str(), text, "{word:08x}");
        assert_eq!((i.flow, i.target), (flow, target), "{word:08x}");
    }
}
