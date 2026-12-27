//! Known encodings and round trips.

use qpu::{assemble, disassemble};

fn one(src: &str) -> u64 {
    let w = assemble(src).unwrap_or_else(|e| panic!("{src}: {e:?}"));
    assert_eq!(w.len(), 1);
    w[0]
}

#[test]
fn reference_encodings() {
    // nop, thread end and scoreboard wait as Broadcom's examples and every
    // VideoCore IV toolchain encode them.
    assert_eq!(one("nop"), 0x1000_09E7_009E_7000);
    assert_eq!(one("thrend"), 0x3000_09E7_009E_7000);
    assert_eq!(one("sbwait"), 0x4000_09E7_009E_7000);
    assert_eq!(one("sbdone"), 0x5000_09E7_009E_7000);
    // ldi r0, 0x12345678: signal 14, add cond always, add writes r0 (32),
    // mul writes nothing (39).
    assert_eq!(one("ldi r0, 0x12345678"), 0xE002_0827_1234_5678);
}

#[test]
fn fields_land_where_they_should() {
    let w = one("fadd.setf.ifz ra5, r1, rb7 ; fmul r2, r3, ra9");
    assert_eq!((w >> 60) & 0xF, 1); // no signal
    assert_eq!((w >> 49) & 7, 2); // cond_add = zs
    assert_eq!((w >> 46) & 7, 1); // cond_mul = always
    assert_ne!(w & (1 << 45), 0); // sf
    assert_eq!(w & (1 << 44), 0); // ws = 0: add writes A
    assert_eq!((w >> 38) & 63, 5);
    assert_eq!((w >> 32) & 63, 34); // r2
    assert_eq!((w >> 29) & 7, 1); // fmul
    assert_eq!((w >> 24) & 31, 1); // fadd
    assert_eq!((w >> 18) & 63, 9); // ra9
    assert_eq!((w >> 12) & 63, 7); // rb7
    assert_eq!((w >> 9) & 7, 1); // add a = r1
    assert_eq!((w >> 6) & 7, 7); // add b = B
    assert_eq!((w >> 3) & 7, 3); // mul a = r3
    assert_eq!(w & 7, 6); // mul b = A
}

#[test]
fn write_swap_when_add_writes_b() {
    let w = one("add rb3, r0, r1 ; fmul ra4, r0, r1");
    assert_ne!(w & (1 << 44), 0);
    assert!(assemble("add rb3, r0, r1 ; fmul rb4, r0, r1").is_err());
}

#[test]
fn port_conflicts_are_errors() {
    assert!(assemble("add r0, ra1, ra2").is_err());
    assert!(assemble("add r0, rb1, 3").is_err());
    assert!(assemble("add r0, r1, 3 ; nop ; thrsw").is_err());
    // A special readable from either file goes wherever is free.
    assert!(assemble("add r0, ra1, unif").is_ok());
    // One small immediate per instruction (it occupies B's read address).
    assert!(assemble("fadd r0, r0, 2.0 ; fmul r1, r0, 1/4").is_err());
}

#[test]
fn round_trip() {
    let src = "\
        mov r0, unif\n\
        fadd.setf ra1, r0, 2.0 ; fmul r1, r0, 2.0\n\
        sub.ifnz rb2, ra1, -3\n\
        mov tmu0_s, r0 ; nop ; ldtmu0\n\
        v8adds r3, r4, rb31 ; v8muld ra30, r0, r1\n\
        ldi.setf rb6, -1\n\
        brr.anynz ra5, -64\n\
        sacq 2\n\
        srel 2\n\
        nop ; nop ; thrsw\n\
        or vw_setup, r0, r0\n\
        thrend\n";
    let words = assemble(src).unwrap();
    for (i, &w) in words.iter().enumerate() {
        let text = disassemble(w);
        let again = assemble(&text).unwrap_or_else(|e| panic!("line {i}: {text}: {e:?}"));
        assert_eq!(disassemble(again[0]), text, "line {i}");
    }
}

#[test]
fn labels_and_relative_branches() {
    let w = assemble("top:\n nop\n nop\n brr.anyz top\n nop\n nop\n nop\n").unwrap();
    // Branch at index 2, target 0: (0 - (2 + 4)) * 8 = -48 bytes.
    assert_eq!(w[2] as u32 as i32, -48);
}

/// The fragment shader every bare-metal V3D example since hackdriver has
/// used (interpolate r, g, b; pack to a colour; write the tile buffer),
/// known to run on real Pis. Our text must assemble to its exact words.
#[test]
fn hackdriver_colour_shader() {
    let src = "\
        mov r0, vary ; mov r3.8d, 1.0\n\
        fadd r0, r0, r5 ; mov r1, vary ; sbwait\n\
        fadd r1, r1, r5 ; mov r2, vary\n\
        fadd r2, r2, r5 ; mov r3.8a, r0\n\
        nop ; mov r3.8b, r1\n\
        nop ; mov r3.8c, r2\n\
        mov tlb_colour_all, r3 ; nop ; thrend\n\
        nop\n\
        sbdone\n";
    let want: [(u32, u32); 9] = [
        (0x958e0dbf, 0xd1724823),
        (0x818e7176, 0x40024821),
        (0x818e7376, 0x10024862),
        (0x819e7540, 0x114248a3),
        (0x809e7009, 0x115049e3),
        (0x809e7012, 0x116049e3),
        (0x159e76c0, 0x30020ba7),
        (0x009e7000, 0x100009e7),
        (0x009e7000, 0x500009e7),
    ];
    let got = assemble(src).unwrap();
    for (i, (&g, &(lo, hi))) in got.iter().zip(want.iter()).enumerate() {
        let w = (hi as u64) << 32 | lo as u64;
        assert_eq!(g, w, "instruction {i}: {} vs {}", disassemble(g), disassemble(w));
    }
}
