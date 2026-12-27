use armdis::{Decoder, Flow, Mode, decode};

fn step(decoder: &mut Decoder, half: u16, addr: u32, text: &str, cond: u8) {
    let i = decoder.decode(&half.to_le_bytes(), addr);
    assert_eq!(
        (i.len, i.undefined, i.cond),
        (2, false, cond),
        "{half:04x}: {}",
        i.text
    );
    assert_eq!(i.text.as_str(), text, "{half:04x}");
}

#[test]
fn ittet_eq_suppresses_flags_then_restores_them() {
    let mut decoder = Decoder::new(Mode::Thumb);
    step(&mut decoder, 0xbf05, 0x1000, "ittet eq", 14); // firstcond=0 mask=0101
    step(&mut decoder, 0x1888, 0x1002, "addeq r0, r1, r2", 0);
    step(&mut decoder, 0x1e48, 0x1004, "subeq r0, r1, #1", 0);
    step(&mut decoder, 0x2101, 0x1006, "movne r1, #1", 1);
    step(&mut decoder, 0x4008, 0x1008, "andeq r0, r1", 0);
    step(&mut decoder, 0x1888, 0x100a, "adds r0, r1, r2", 14);
    step(&mut decoder, 0x1e48, 0x100c, "subs r0, r1, #1", 14);
    step(&mut decoder, 0x2101, 0x100e, "movs r1, #1", 14);
    step(&mut decoder, 0x4008, 0x1010, "ands r0, r1", 14);
}

#[test]
fn every_it_mask_for_even_and_odd_first_conditions() {
    // DDI 0406C.d A8.8.55 mask table: lowest set bit terminates the block;
    // bits above it specify subsequent condition LSBs. Expectations explicitly
    // enumerate every form for both parities, not the implementation's shift.
    let cases: &[(u16, &str, &[u8])] = &[
        (0xbf01, "itttt eq", &[0, 0, 0, 0]), // cond=0 mask=0001
        (0xbf02, "ittt eq", &[0, 0, 0]),     // cond=0 mask=0010
        (0xbf03, "ittte eq", &[0, 0, 0, 1]), // cond=0 mask=0011
        (0xbf04, "itt eq", &[0, 0]),         // cond=0 mask=0100
        (0xbf05, "ittet eq", &[0, 0, 1, 0]), // cond=0 mask=0101
        (0xbf06, "itte eq", &[0, 0, 1]),     // cond=0 mask=0110
        (0xbf07, "ittee eq", &[0, 0, 1, 1]), // cond=0 mask=0111
        (0xbf08, "it eq", &[0]),             // cond=0 mask=1000
        (0xbf09, "itett eq", &[0, 1, 0, 0]), // cond=0 mask=1001
        (0xbf0a, "itet eq", &[0, 1, 0]),     // cond=0 mask=1010
        (0xbf0b, "itete eq", &[0, 1, 0, 1]), // cond=0 mask=1011
        (0xbf0c, "ite eq", &[0, 1]),         // cond=0 mask=1100
        (0xbf0d, "iteet eq", &[0, 1, 1, 0]), // cond=0 mask=1101
        (0xbf0e, "itee eq", &[0, 1, 1]),     // cond=0 mask=1110
        (0xbf0f, "iteee eq", &[0, 1, 1, 1]), // cond=0 mask=1111
        (0xbf11, "iteee ne", &[1, 0, 0, 0]), // cond=1 mask=0001
        (0xbf12, "itee ne", &[1, 0, 0]),     // cond=1 mask=0010
        (0xbf13, "iteet ne", &[1, 0, 0, 1]), // cond=1 mask=0011
        (0xbf14, "ite ne", &[1, 0]),         // cond=1 mask=0100
        (0xbf15, "itete ne", &[1, 0, 1, 0]), // cond=1 mask=0101
        (0xbf16, "itet ne", &[1, 0, 1]),     // cond=1 mask=0110
        (0xbf17, "itett ne", &[1, 0, 1, 1]), // cond=1 mask=0111
        (0xbf18, "it ne", &[1]),             // cond=1 mask=1000
        (0xbf19, "ittee ne", &[1, 1, 0, 0]), // cond=1 mask=1001
        (0xbf1a, "itte ne", &[1, 1, 0]),     // cond=1 mask=1010
        (0xbf1b, "ittet ne", &[1, 1, 0, 1]), // cond=1 mask=1011
        (0xbf1c, "itt ne", &[1, 1]),         // cond=1 mask=1100
        (0xbf1d, "ittte ne", &[1, 1, 1, 0]), // cond=1 mask=1101
        (0xbf1e, "ittt ne", &[1, 1, 1]),     // cond=1 mask=1110
        (0xbf1f, "itttt ne", &[1, 1, 1, 1]), // cond=1 mask=1111
    ];
    for &(half, text, conditions) in cases {
        let stateless = decode(&half.to_le_bytes(), 0, Mode::Thumb);
        assert_eq!(
            (stateless.len, stateless.undefined, stateless.cond),
            (2, false, 14)
        );
        assert_eq!(stateless.text.as_str(), text);
        let mut decoder = Decoder::new(Mode::Thumb);
        step(&mut decoder, half, 0, text, 14);
        for (slot, &cond) in conditions.iter().enumerate() {
            step(
                &mut decoder,
                0x3001,
                2 + slot as u32 * 2,
                if cond == 0 {
                    "addeq r0, #1"
                } else {
                    "addne r0, #1"
                },
                cond,
            );
        }
        step(&mut decoder, 0x3001, 10, "adds r0, #1", 14);
    }
}

#[test]
fn all_first_conditions_and_al_blocks() {
    for (cond, suffix) in [
        "eq", "ne", "cs", "cc", "mi", "pl", "vs", "vc", "hi", "ls", "ge", "lt", "gt", "le", "al",
    ]
    .iter()
    .enumerate()
    {
        let mut decoder = Decoder::new(Mode::Thumb);
        step(
            &mut decoder,
            0xbf08 | ((cond as u16) << 4),
            0,
            &format!("it {suffix}"),
            14,
        );
        let text = if cond == 14 {
            "add r0, #1".to_owned()
        } else {
            format!("add{suffix} r0, #1")
        };
        step(&mut decoder, 0x3001, 2, &text, cond as u8);
        step(&mut decoder, 0x3001, 4, "adds r0, #1", 14);
    }
    // AL masks with exactly one set bit have no Else slots and remain active
    // even though their condition metadata equals that of ordinary code.
    for (half, text, count) in [
        (0xbfe8, "it al", 1),
        (0xbfe4, "itt al", 2),
        (0xbfe2, "ittt al", 3),
        (0xbfe1, "itttt al", 4),
    ] {
        let mut decoder = Decoder::new(Mode::Thumb);
        step(&mut decoder, half, 0, text, 14);
        for slot in 0..count {
            step(&mut decoder, 0x3001, 2 + slot * 2, "add r0, #1", 14);
        }
        step(&mut decoder, 0x3001, 10, "adds r0, #1", 14);
    }
}

#[test]
fn every_flag_suppressed_family_and_comparisons_in_it() {
    let cases = [
        (0x0048, "lsleq r0, r1, #1"),    // LSL imm5=1
        (0x0808, "lsreq r0, r1, #0x20"), // LSR imm5=0
        (0x1008, "asreq r0, r1, #0x20"), // ASR imm5=0
        (0x1888, "addeq r0, r1, r2"),    // ADD register
        (0x1a88, "subeq r0, r1, r2"),    // SUB register
        (0x1c48, "addeq r0, r1, #1"),    // ADD imm3
        (0x1e48, "subeq r0, r1, #1"),    // SUB imm3
        (0x2001, "moveq r0, #1"),        // MOV imm8
        (0x3001, "addeq r0, #1"),        // ADD imm8
        (0x3801, "subeq r0, #1"),        // SUB imm8
        (0x4008, "andeq r0, r1"),        // DP op=0
        (0x4048, "eoreq r0, r1"),        // DP op=1
        (0x4088, "lsleq r0, r1"),        // DP op=2
        (0x40c8, "lsreq r0, r1"),        // DP op=3
        (0x4108, "asreq r0, r1"),        // DP op=4
        (0x4148, "adceq r0, r1"),        // DP op=5
        (0x4188, "sbceq r0, r1"),        // DP op=6
        (0x41c8, "roreq r0, r1"),        // DP op=7
        (0x4208, "tsteq r0, r1"),        // DP op=8 still sets flags
        (0x4248, "rsbeq r0, r1, #0"),    // DP op=9
        (0x4288, "cmpeq r0, r1"),        // DP op=10 still sets flags
        (0x42c8, "cmneq r0, r1"),        // DP op=11 still sets flags
        (0x4308, "orreq r0, r1"),        // DP op=12
        (0x4348, "muleq r0, r1, r0"),    // DP op=13
        (0x4388, "biceq r0, r1"),        // DP op=14
        (0x43c8, "mvneq r0, r1"),        // DP op=15
        (0x2801, "cmpeq r0, #1"),        // CMP imm8 always sets flags
        (0x4540, "cmpeq r0, r8"),        // CMP high register always sets flags
    ];
    for (half, text) in cases {
        let mut decoder = Decoder::new(Mode::Thumb);
        step(&mut decoder, 0xbf08, 0, "it eq", 14);
        step(&mut decoder, half, 2, text, 0);
        step(&mut decoder, 0x3001, 4, "adds r0, #1", 14);
    }
}

#[test]
fn predication_also_applies_to_memory_hints_and_flow() {
    let cases = [
        (
            0x4801,
            "ldreq r0, [pc, #4] ; 0x0000_0008",
            Flow::Next,
            Some(8),
        ),
        (0xa001, "adreq r0, #4 ; 0x0000_0008", Flow::Next, Some(8)),
        (0x6048, "streq r0, [r1, #4]", Flow::Next, None),
        (0xb208, "sxtheq r0, r1", Flow::Next, None),
        (0xba08, "reveq r0, r1", Flow::Next, None),
        (0xb530, "pusheq {r4, r5, lr}", Flow::Next, None),
        (0xc930, "ldmiaeq r1!, {r4, r5}", Flow::Next, None),
        (0xbf00, "nopeq", Flow::Next, None),
        (0xbf10, "yieldeq", Flow::Next, None),
        (0xbf20, "wfeeq", Flow::Next, None),
        (0xbf30, "wfieq", Flow::Next, None),
        (0xbf40, "seveq", Flow::Next, None),
        (0x4608, "moveq r0, r1", Flow::Next, None),
        (0x4487, "addeq pc, r0", Flow::Indirect, None),
        (0x46f7, "moveq pc, lr", Flow::Return, None),
        (0x4770, "bxeq lr", Flow::Return, None),
        (0x4780, "blxeq r0", Flow::Call, None),
        (0xbd30, "popeq {r4, r5, pc}", Flow::Return, None),
        (0xe000, "beq 0x0000_0006", Flow::Branch, Some(6)),
        (0xdf01, "svceq #1", Flow::Exception, None),
        (0xde01, "udfeq #1", Flow::Exception, None), // deprecated in IT but defined
    ];
    for (half, text, flow, target) in cases {
        let mut decoder = Decoder::new(Mode::Thumb);
        step(&mut decoder, 0xbf08, 0, "it eq", 14);
        let i = decoder.decode(&u16::to_le_bytes(half), 2);
        assert_eq!((i.len, i.undefined, i.cond), (2, false, 0), "{half:04x}");
        assert_eq!(
            (i.text.as_str(), i.flow, i.target),
            (text, flow, target),
            "{half:04x}"
        );
    }
    let mut decoder = Decoder::new(Mode::Thumb);
    step(&mut decoder, 0xbf04, 0, "itt eq", 14);
    step(&mut decoder, 0xbe01, 2, "bkpt #1", 14); // BKPT ignores condition, still consumes slot
    step(&mut decoder, 0x3001, 4, "addeq r0, #1", 0);
    step(&mut decoder, 0x3001, 6, "adds r0, #1", 14);
}

#[test]
fn incomplete_wide_and_unknown_slots_preserve_boundaries() {
    let mut decoder = Decoder::new(Mode::Thumb);
    step(&mut decoder, 0xbf05, 0, "ittet eq", 14);
    for bytes in [
        &[][..],
        &[0x01][..],
        &[0x00, 0xf0][..],
        &[0x00, 0xf0, 0x12][..],
    ] {
        let i = decoder.decode(bytes, 2);
        assert_eq!((i.len, i.undefined, i.text.as_str()), (0, true, ""));
    }
    let i = decoder.decode(&[0x4f, 0xf0, 0x01, 0x00], 2);
    assert_eq!(
        (i.len, i.undefined, i.cond, i.text.as_str()),
        (4, false, 0, "moveq.w r0, #1")
    );
    let i = decoder.decode(&0xba80u16.to_le_bytes(), 6);
    assert_eq!(
        (i.len, i.undefined, i.cond, i.text.as_str()),
        (2, true, 0, ".short 0xba80")
    );
    step(&mut decoder, 0x3001, 8, "addne r0, #1", 1);
    step(&mut decoder, 0x3001, 10, "addeq r0, #1", 0);
    step(&mut decoder, 0x3001, 12, "adds r0, #1", 14);
}

#[test]
fn forbidden_it_forms_are_raw_but_consume_one_slot() {
    for half in [
        0x0008u16, // MOVS register T2 cannot suppress its S bit
        0xbf18,    // nested IT must not replace the surrounding state
        0xb100,    // CBZ forbidden even as last instruction
        0xb900,    // CBNZ forbidden even as last instruction
        0xb662,    // CPS forbidden
        0xb658,    // SETEND forbidden
        0xd001,    // B<cond> T1 forbidden even as last instruction
    ] {
        for mask in [4, 8] {
            // first of ITT EQ or sole IT EQ slot
            let mut decoder = Decoder::new(Mode::Thumb);
            decoder.decode(&(0xbf00u16 | mask).to_le_bytes(), 0);
            let i = decoder.decode(&half.to_le_bytes(), 2);
            assert_eq!(
                (i.len, i.undefined, i.cond, i.flow, i.target),
                (2, true, 0, Flow::Next, None),
                "{half:04x}"
            );
            assert_eq!(i.text.as_str(), format!(".short 0x{half:04x}"));
            if mask == 4 {
                step(&mut decoder, 0x3001, 4, "addeq r0, #1", 0);
            }
            step(&mut decoder, 0x3001, 6, "adds r0, #1", 14);
        }
    }
    for half in [0x4487u16, 0x4687, 0x4700, 0x4780, 0xbd00, 0xe000] {
        let mut decoder = Decoder::new(Mode::Thumb);
        step(&mut decoder, 0xbf04, 0, "itt eq", 14);
        let i = decoder.decode(&half.to_le_bytes(), 2);
        assert_eq!((i.undefined, i.flow), (true, Flow::Next), "{half:04x}");
        step(&mut decoder, 0x3001, 4, "addeq r0, #1", 0);
        step(&mut decoder, 0x3001, 6, "adds r0, #1", 14);
    }
    // Invalid IT does not seed any state when decoded outside a block.
    for half in [0xbff8u16, 0xbfec, 0xbfef] {
        let mut decoder = Decoder::new(Mode::Thumb);
        assert!(decoder.decode(&half.to_le_bytes(), 0).undefined);
        step(&mut decoder, 0x3001, 2, "adds r0, #1", 14);
    }
}

#[test]
fn reset_and_stateless_views_do_not_retain_it() {
    let mut decoder = Decoder::new(Mode::Thumb);
    step(&mut decoder, 0xbf05, 0xffff_fffc, "ittet eq", 14);
    step(&mut decoder, 0x3001, 0xffff_fffe, "addeq r0, #1", 0);
    step(&mut decoder, 0x3001, 0, "addeq r0, #1", 0); // sequential address wraps
    decoder.reset_it();
    step(&mut decoder, 0x3001, 0x8000, "adds r0, #1", 14);
    step(&mut decoder, 0xbf05, 0, "ittet eq", 14);
    decoder.reset(Mode::Arm);
    assert_eq!(
        decoder
            .decode(&0xe3a00001u32.to_le_bytes(), 4)
            .text
            .as_str(),
        "mov r0, #1"
    );
    decoder.reset(Mode::Thumb);
    step(&mut decoder, 0x3001, 0x1000, "adds r0, #1", 14);
    step(&mut decoder, 0xbf05, 0, "ittet eq", 14);
    decoder.reset(Mode::Thumb); // reset to the same mode also clears state
    step(&mut decoder, 0x3001, 2, "adds r0, #1", 14);
    assert_eq!(
        decode(&0xbf05u16.to_le_bytes(), 0, Mode::Thumb)
            .text
            .as_str(),
        "ittet eq"
    );
    assert_eq!(
        decode(&0x3001u16.to_le_bytes(), 2, Mode::Thumb)
            .text
            .as_str(),
        "adds r0, #1"
    );
}
