mod thumb32_common;
use armdis::{Decoder, Flow, Mode, decode};
use thumb32_common::bytes;

#[test]
fn unallocated_reserved_and_operand_constraints() {
    for (a, b) in [
        (0xf000, 0x1000), // ThumbExpandImm replication 01 with imm8=0
        (0xf000, 0x2000), // replication 10 with imm8=0
        (0xf000, 0x3000), // replication 11 with imm8=0
        (0xf0a1, 0x0201), // modified immediate op=0101 unallocated
        (0xea01, 0x8203), // shifted register fixed bit15=1
        (0xea01, 0x020d), // Rm=SP
        (0xea0d, 0x0203), // logical Rn=SP
        (0xea01, 0x0d03), // logical Rd=SP
        (0xf201, 0x0d01), // ADDW normal base cannot produce SP
        (0xf20f, 0x0d01), // ADR Rd=SP
        (0xf2af, 0x0d01), // subtract ADR Rd=SP
        (0xf101, 0x0d01), // ADD normal base cannot produce SP
        (0xeba1, 0x0d02), // SUB normal base cannot produce SP
        (0xeb0d, 0x1d02), // ADD SP,SP LSL #4 forbidden
        (0xebad, 0x0d12), // SUB SP,SP LSR forbidden
        (0xf241, 0x2f34), // MOVW Rd=PC
        (0xf241, 0x2d34), // MOVW Rd=SP
        (0xf341, 0x72df), // SBFX lsb=31 width=32 overflows
        (0xf361, 0x2200), // BFI msb=0 < lsb=8
        (0xf301, 0x0227), // saturation reserved bit5
        (0xf321, 0x021f), // SSAT16 sat_imm bit4 reserved
        (0xfa91, 0xf283), // REV duplicated Rn/Rm mismatch
        (0xfab1, 0xf283), // CLZ duplicated Rn/Rm mismatch
        (0xfa01, 0x0203), // register DP fixed top nibble not F
        (0xfa31, 0xf273), // shift/extension unallocated op2=7
        (0xfb01, 0xf213), // MLS Ra=15 is unallocated
    ] {
        let i = decode(&bytes(a, b), 0, Mode::Thumb);
        assert!(i.undefined, "{a:04x} {b:04x}: {}", i.text);
        assert_eq!(i.text.as_str(), format!(".word 0x{a:04x}{b:04x}"));
        assert_eq!((i.len, i.flow, i.target, i.cond), (4, Flow::Next, None, 14));
    }
    for (a, b) in [
        (0xfb81, 0x2203), // long multiply RdLo=RdHi
        (0xfb91, 0xe2f3), // divide fixed Ra field not F
        (0xfb91, 0xf203), // divide fixed op2 not F
        (0xf000, 0xe801), // BLX bit0 must be zero
        (0xf3af, 0x8005), // ARMv7 unallocated hint (no ARMv8 aliases)
        (0xf3bf, 0x8f20), // CLREX option fixed F
        (0xf3af, 0x8400), // CPSIE AIF=000
        (0xf3af, 0x8240), // CPS imod=01
        (0xf3af, 0x8453), // CPS mode without M
        (0xf3ef, 0x8d00), // MRS SP
        (0xf381, 0x8000), // MSR mask=0
        (0xf38f, 0x8800), // MSR PC
        (0xf3e7, 0x8020), // banked MRS reserved SYSm=7
        (0xf8cf, 0x2000), // store Rn=PC
        (0xf8c1, 0xf000), // store Rt=PC
        (0xf881, 0xd000), // byte store Rt=SP
        (0xf811, 0x2043), // register offset reserved bit6
        (0xf811, 0x200f), // register offset Rm=PC
        (0xf851, 0x1904), // writeback Rn=Rt
        (0xf851, 0x2804), // P=0 W=0 invalid addressing
        (0xf851, 0xfe04), // LDRT Rt=PC
        (0xf811, 0xff04), // indexed byte load Rt=PC not preload
        (0xe9d1, 0x2200), // dual Rt=Rt2
        (0xe9d1, 0x2d00), // dual Rt2=SP
        (0xe9f1, 0x1200), // dual WB base equals Rt
        (0xe851, 0x2e00), // LDREX fixed low-middle nibble not F
        (0xe841, 0x2200), // STREX Rd=Rt
        (0xe8c1, 0x2f42), // STREXB Rd=Rt
        (0xe8d1, 0x2f40), // LDREXB low nibble must be F
        (0xe8d1, 0x224f), // LDREXB fixed Rt2 field must be F
        (0xe8d1, 0x227f), // LDREXD Rt=Rt2
        (0xe8dd, 0xf002), // table branch Rn=SP
        (0xe8d1, 0xf00d), // table branch Rm=SP
        (0xe881, 0x0000), // empty multiple list
        (0xe881, 0x0010), // wide multiple needs at least two registers
        (0xe8b1, 0x0032), // writeback base in list
        (0xe881, 0x8030), // STM cannot store PC
        (0xe8b1, 0xc030), // LDM cannot load LR and PC together
        (0xe8b1, 0x2030), // SP cannot occur in multiple list
        (0xe82d, 0xc000), // SRS reserved mode
        (0xe830, 0xc001), // RFE fixed low halfword
        (0xef80, 0x0f30), // reserved SIMD immediate cmode=15, op=1
        (0xff80, 0x0f30), // reserved SIMD immediate cmode=15, op=1
        (0xf900, 0x0f00), // unallocated SIMD multiple structure type=15
        (0xee00, 0x0a11), // VFP single/core transfer fixed Vm
        (0xee00, 0x0b11), // VFP element/core transfer fixed Vm
        (0xee01, 0xdf10), // MCR core Rt=SP
        (0xee01, 0xff10), // MCR core Rt=PC forbidden in Thumb
        (0xee11, 0xdf10), // MRC core Rt=SP
        (0xec41, 0xd304), // MCRR core Rt=SP
        (0xec5d, 0x2304), // MRRC core Rt2=SP
        (0xed8f, 0x2304), // STC base=PC forbidden in Thumb
    ] {
        let i = decode(&bytes(a, b), 0, Mode::Thumb);
        assert!(i.undefined, "{a:04x} {b:04x}: {}", i.text);
        assert_eq!((i.len, i.flow, i.target, i.cond), (4, Flow::Next, None, 14));
    }
}

#[test]
fn million_random_wide_pairs_with_and_without_it() {
    let mut word = 0x6a09e667u32;
    let mut decoder = Decoder::new(Mode::Thumb);
    for count in 0..1_048_576u32 {
        word ^= word << 13;
        word ^= word >> 17;
        word ^= word << 5;
        // Cycle the three width prefixes; all other fields come from xorshift.
        let a = (((word >> 16) as u16) & 0x7ff) | ([0xe800, 0xf000, 0xf800][(count % 3) as usize]);
        let b = word as u16;
        let data = bytes(a, b);
        let addr = word.wrapping_mul(2);
        let i = decode(&data, addr, Mode::Thumb);
        assert_eq!(
            (i.len, i.cond),
            (
                4,
                if a & 0xf800 == 0xf000 && b & 0xd000 == 0x8000 && (a >> 6) & 15 < 14 {
                    (a >> 6) as u8 & 15
                } else {
                    14
                }
            )
        );
        assert!(!i.text.as_str().is_empty());
        assert!(i.text.as_str().is_ascii());
        assert!(i.text.as_str().len() <= 256);
        if i.undefined {
            assert_eq!((i.flow, i.target), (Flow::Next, None));
        }
        decoder.reset_it();
        decoder.decode(&0xbf05u16.to_le_bytes(), 0);
        // Truncation must consume no slot, even before an invalid wide word.
        assert_eq!(decoder.decode(&data[..3], addr).len, 0);
        let pred = decoder.decode(&data, addr);
        assert_eq!((pred.len, pred.cond), (4, 0));
        let next = decoder.decode(&0x2001u16.to_le_bytes(), addr.wrapping_add(4));
        assert_eq!(
            (next.len, next.cond, next.text.as_str()),
            (2, 0, "moveq r0, #1")
        );
    }
}
