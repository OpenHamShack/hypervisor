// Hand-assembled ARMv7-A Thumb function. TBB's four data bytes are skipped
// by this code view; they contain halfword offsets to the four case labels.
// DDI 0406C.d A6.1, A6.3 and A8: no assembler or decoder generates expectations.
use armdis::{Decoder, Flow, Mode};

#[test]
fn forty_instruction_function() {
    let code: &[u8] = &[
        0x2d, 0xe9, 0x30, 0x40, 0x84, 0xb0, 0x04, 0x46, 0x41, 0xf2, 0x34, 0x25, 0xc2, 0xf2, 0x00,
        0x05, 0xdf, 0xf8, 0x8c, 0x20, 0x03, 0x2c, 0x00, 0xf2, 0x1a, 0x80, 0x06, 0xbf, 0x4f, 0xf0,
        0x01, 0x00, 0x00, 0xf1, 0x02, 0x00, 0x00, 0x20, 0x05, 0xeb, 0x84, 0x01, 0xd1, 0xf8, 0x00,
        0x30, 0xdf, 0xe8, 0x04, 0xf0, 0x02, 0x05, 0x08, 0x0b, 0x00, 0x20, 0x00, 0xf0, 0x25, 0xb8,
        0x01, 0x20, 0x00, 0xf0, 0x22, 0xb8, 0x02, 0x20, 0x00, 0xf0, 0x1f, 0xb8, 0x03, 0x20, 0x00,
        0xf0, 0x1c, 0xb8, 0x4f, 0xf6, 0xff, 0x70, 0xcf, 0xf6, 0xff, 0x70, 0x82, 0xea, 0x02, 0x02,
        0xcd, 0xf8, 0x04, 0x20, 0xdd, 0xf8, 0x04, 0x10, 0xb1, 0xfa, 0x81, 0xf1, 0x91, 0xfa, 0xa1,
        0xf1, 0x91, 0xfa, 0x81, 0xf1, 0x00, 0xfb, 0x01, 0xf0, 0x00, 0xeb, 0x03, 0x00, 0x95, 0xf8,
        0x01, 0x20, 0x02, 0xf0, 0xff, 0x02, 0x8d, 0xf8, 0x08, 0x20, 0xdf, 0xf8, 0x20, 0x20, 0x01,
        0x30, 0x04, 0xb0, 0xbd, 0xe8, 0x30, 0x80,
    ];
    let expected = [
        (0x00, 4, "push.w {r4, r5, lr}", Flow::Next, None, 14),
        (0x04, 2, "sub sp, #0x10", Flow::Next, None, 14),
        (0x06, 2, "mov r4, r0", Flow::Next, None, 14),
        (0x08, 4, "movw r5, #0x1234", Flow::Next, None, 14),
        (0x0c, 4, "movt r5, #0x2000", Flow::Next, None, 14),
        (
            0x10,
            4,
            "ldr.w r2, [pc, #0x8c] ; 0x0000_10a0",
            Flow::Next,
            Some(0x10a0),
            14,
        ),
        (0x14, 2, "cmp r4, #3", Flow::Next, None, 14),
        (0x16, 4, "bhi.w 0x0000_104e", Flow::Branch, Some(0x104e), 8),
        (0x1a, 2, "itte eq", Flow::Next, None, 14),
        (0x1c, 4, "moveq.w r0, #1", Flow::Next, None, 0),
        (0x20, 4, "addeq.w r0, r0, #2", Flow::Next, None, 0),
        (0x24, 2, "movne r0, #0", Flow::Next, None, 1),
        (0x26, 4, "add.w r1, r5, r4, lsl #2", Flow::Next, None, 14),
        (0x2a, 4, "ldr.w r3, [r1]", Flow::Next, None, 14),
        (0x2e, 4, "tbb [pc, r4]", Flow::Indirect, Some(0x1032), 14),
        (0x36, 2, "movs r0, #0", Flow::Next, None, 14),
        (0x38, 4, "b.w 0x0000_1086", Flow::Branch, Some(0x1086), 14),
        (0x3c, 2, "movs r0, #1", Flow::Next, None, 14),
        (0x3e, 4, "b.w 0x0000_1086", Flow::Branch, Some(0x1086), 14),
        (0x42, 2, "movs r0, #2", Flow::Next, None, 14),
        (0x44, 4, "b.w 0x0000_1086", Flow::Branch, Some(0x1086), 14),
        (0x48, 2, "movs r0, #3", Flow::Next, None, 14),
        (0x4a, 4, "b.w 0x0000_1086", Flow::Branch, Some(0x1086), 14),
        (0x4e, 4, "movw r0, #0xffff", Flow::Next, None, 14),
        (0x52, 4, "movt r0, #0xffff", Flow::Next, None, 14),
        (0x56, 4, "eor.w r2, r2, r2", Flow::Next, None, 14),
        (0x5a, 4, "str.w r2, [sp, #4]", Flow::Next, None, 14),
        (0x5e, 4, "ldr.w r1, [sp, #4]", Flow::Next, None, 14),
        (0x62, 4, "clz r1, r1", Flow::Next, None, 14),
        (0x66, 4, "rbit r1, r1", Flow::Next, None, 14),
        (0x6a, 4, "rev.w r1, r1", Flow::Next, None, 14),
        (0x6e, 4, "mul.w r0, r0, r1", Flow::Next, None, 14),
        (0x72, 4, "add.w r0, r0, r3", Flow::Next, None, 14),
        (0x76, 4, "ldrb.w r2, [r5, #1]", Flow::Next, None, 14),
        (0x7a, 4, "and.w r2, r2, #0xff", Flow::Next, None, 14),
        (0x7e, 4, "strb.w r2, [sp, #8]", Flow::Next, None, 14),
        (
            0x82,
            4,
            "ldr.w r2, [pc, #0x20] ; 0x0000_10a4",
            Flow::Next,
            Some(0x10a4),
            14,
        ),
        (0x86, 2, "adds r0, #1", Flow::Next, None, 14),
        (0x88, 2, "add sp, #0x10", Flow::Next, None, 14),
        (0x8a, 4, "pop.w {r4, r5, pc}", Flow::Return, None, 14),
    ];
    assert_eq!(expected.len(), 40);
    let mut d = Decoder::new(Mode::Thumb);
    let mut boundary = 0;
    for (offset, len, text, flow, target, cond) in expected {
        if boundary == 0x32 {
            assert_eq!(&code[boundary..boundary + 4], &[2, 5, 8, 11]);
            for (entry, destination) in [0x36, 0x3c, 0x42, 0x48].into_iter().enumerate() {
                assert_eq!(0x32 + usize::from(code[boundary + entry]) * 2, destination);
            }
            boundary += 4;
        }
        assert_eq!(boundary, offset);
        let i = d.decode(&code[offset..], 0x1000 + offset as u32);
        assert_eq!(
            (i.len, i.undefined, i.cond),
            (len, false, cond),
            "offset {offset:x}: {}",
            i.text
        );
        assert_eq!(
            (i.text.as_str(), i.flow, i.target),
            (text, flow, target),
            "offset {offset:x}"
        );
        boundary += usize::from(i.len);
    }
    assert_eq!(boundary, code.len());
}
