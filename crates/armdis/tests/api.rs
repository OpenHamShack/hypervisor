use armdis::{Decoder, Flow, Mode, decode};

#[test]
fn incomplete_input_and_sequential_decoder() {
    for len in 0..4 {
        let i = decode(&[0xff; 4][..len], 0, Mode::Arm);
        assert_eq!(i.len, 0);
        assert!(i.undefined);
        assert_eq!(i.text.as_str(), "");
        assert_eq!((i.flow, i.target, i.cond), (Flow::Next, None, 14));
    }
    for len in 0..2 {
        assert_eq!(decode(&[0; 2][..len], 0, Mode::Thumb).len, 0);
    }
    for prefix in [0xe800u16, 0xf000, 0xf800] {
        let [a, b] = prefix.to_le_bytes();
        for len in 2..4 {
            assert_eq!(decode(&[a, b, 0][..len], 0, Mode::Thumb).len, 0);
        }
    }
    let mut decoder = Decoder::new(Mode::Arm);
    let bytes = [0x01, 0x00, 0xa0, 0xe3, 0xff, 0xff];
    assert_eq!(decoder.decode(&bytes, 0), decode(&bytes[..4], 0, Mode::Arm));
    assert_eq!(decoder.decode(&bytes, 0).text.as_str(), "mov r0, #1");
    decoder.reset(Mode::Thumb);
    let i = decoder.decode(&[0x00, 0xbf], 0);
    assert_eq!((i.len, i.text.as_str(), i.undefined), (2, "nop", false));
    let i = decoder.decode(&[0x00, 0xf0, 0x00, 0x80], 0);
    assert_eq!(
        (i.len, i.text.as_str(), i.undefined),
        (4, "beq.w 0x0000_0004", false)
    );
}

#[test]
fn invalid_encoding_constraints() {
    // DDI 0406C.d A8.8 encoding restrictions, not assumed runtime state.
    let cases = [
        (0xe300f000, ".word 0xe300f000"), // MOVW Rd=15
        (0xe340f000, ".word 0xe340f000"), // MOVT Rd=15
        (0xe16fff11, ".word 0xe16fff11"), // CLZ Rd=15
        (0xe16f0f1f, ".word 0xe16f0f1f"), // CLZ Rm=15
        (0xe102f051, ".word 0xe102f051"), // QADD Rd=15
        (0xe10f0051, ".word 0xe10f0051"), // QADD Rn=15
        (0xe102005f, ".word 0xe102005f"), // QADD Rm=15
        (0xe081f312, ".word 0xe081f312"), // register-shifted ADD Rd=15
        (0xe08f0312, ".word 0xe08f0312"), // register-shifted ADD Rn=15
        (0xe081031f, ".word 0xe081031f"), // register-shifted ADD Rm=15
        (0xe0810f12, ".word 0xe0810f12"), // register-shifted ADD Rs=15
        (0xe00f0291, ".word 0xe00f0291"), // MUL Rd=15
        (0xe0000f91, ".word 0xe0000f91"), // MUL Rs=15
        (0xe020f291, ".word 0xe020f291"), // MLA Ra=15
        (0xe0800392, ".word 0xe0800392"), // UMULL RdHi=RdLo=0
        (0xe0400392, ".word 0xe0400392"), // UMAAL RdHi=RdLo=0
        (0xe1411382, ".word 0xe1411382"), // SMLALBB RdHi=RdLo=1
        (0xe100f281, ".word 0xe100f281"), // SMLABB Ra=15
        (0xe5b11010, ".word 0xe5b11010"), // LDR W=1 Rn=Rt=1
        (0xe5bf0010, ".word 0xe5bf0010"), // LDR W=1 Rn=15
        (0xe4811004, ".word 0xe4811004"), // STR post-index Rn=Rt=1
        (0xe5d1f000, ".word 0xe5d1f000"), // LDRB Rt=15
        (0xe5c1f000, ".word 0xe5c1f000"), // STRB Rt=15
        (0xe4b1f000, ".word 0xe4b1f000"), // LDRT Rt=15
        (0xe791000f, ".word 0xe791000f"), // LDR register Rm=15
        (0xe1d1f0b4, ".word 0xe1d1f0b4"), // LDRH Rt=15
        (0xe1f110b4, ".word 0xe1f110b4"), // LDRH W=1 Rn=Rt=1
        (0xe19100bf, ".word 0xe19100bf"), // LDRH register Rm=15
        (0xe1c110d8, ".word 0xe1c110d8"), // LDRD odd Rt=1
        (0xe1c1e0d8, ".word 0xe1c1e0d8"), // LDRD Rt=14 => Rt2=15
        (0xe0e120d8, ".word 0xe0e120d8"), // LDRD P=0 W=1 has no T form
        (0xe1e220f8, ".word 0xe1e220f8"), // STRD W=1 Rn=Rt=2
        (0xe1e320d8, ".word 0xe1e320d8"), // LDRD W=1 Rn=Rt2=3
        (0xe18120d2, ".word 0xe18120d2"), // LDRD register Rm=Rt=2
        (0xe18120d3, ".word 0xe18120d3"), // LDRD register Rm=Rt2=3
        (0xe19f0f9f, ".word 0xe19f0f9f"), // LDREX Rn=15
        (0xe191ff9f, ".word 0xe191ff9f"), // LDREX Rt=15
        (0xe1811f92, ".word 0xe1811f92"), // STREX Rd=Rn=1
        (0xe1812f92, ".word 0xe1812f92"), // STREX Rd=Rt=2
        (0xe1b13f9f, ".word 0xe1b13f9f"), // LDREXD odd Rt=3
        (0xe1a13f92, ".word 0xe1a13f92"), // STREXD Rd=Rt2=3
        (0xe1010091, ".word 0xe1010091"), // SWP Rn=Rm=1
        (0xe1011092, ".word 0xe1011092"), // SWP Rn=Rd=1
        (0xe8900000, ".word 0xe8900000"), // LDM empty register list
        (0xe88f0030, ".word 0xe88f0030"), // STM Rn=15
        (0xe8b00001, ".word 0xe8b00001"), // LDM W=1 Rn=0 in list
        (0xe8e00030, ".word 0xe8e00030"), // STM user registers W=1
        (0xe8f00030, ".word 0xe8f00030"), // LDM user registers no PC W=1
    ];
    for (word, text) in cases {
        let i = decode(&u32::to_le_bytes(word), 0x1000, Mode::Arm);
        assert!(i.undefined, "{word:08x}: {}", i.text);
        assert_eq!(i.text.as_str(), text);
        assert_eq!((i.len, i.flow, i.target), (4, Flow::Next, None));
    }
}

#[test]
fn neighboring_classes_do_not_alias() {
    for word in [
        0xf2810f01u32, // unallocated NEON different-length operation
        0xee000a11,    // VFP core transfer has fixed Vm=0
        0xe1910e9f,    // malformed exclusive fixed bits
        0xe19101b2,    // extra register offset bits[11:8] must be zero
        0xe0500291,    // unallocated multiply op=010 S=1
        0xe0703291,    // unallocated multiply op=011 S=1
    ] {
        let i = decode(&word.to_le_bytes(), 0, Mode::Arm);
        assert!(i.undefined, "{word:08x}: {}", i.text);
        assert_eq!(i.cond, (word >> 28) as u8);
        assert_eq!((i.len, i.flow, i.target), (4, Flow::Next, None));
        assert_eq!(i.text.as_str(), format!(".word 0x{word:08x}"));
    }
}

#[test]
fn sixty_four_k_random_words_never_panic() {
    let mut word = 0x6a09e667u32;
    for count in 0u32..65536 {
        word ^= word << 13;
        word ^= word >> 17;
        word ^= word << 5;
        let i = decode(&word.to_le_bytes(), count.wrapping_mul(4), Mode::Arm);
        assert_eq!(i.len, 4);
        assert_eq!(i.cond, (word >> 28) as u8);
        assert!(!i.text.as_str().is_empty());
        assert!(i.text.as_str().is_ascii());
        assert!(i.text.as_str().len() <= 256);
        if i.undefined {
            assert_eq!((i.flow, i.target), (Flow::Next, None));
        }
    }
}
