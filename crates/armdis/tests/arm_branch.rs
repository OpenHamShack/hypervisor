mod common;
use armdis::Flow::*;
use common::check;

#[test]
fn branches_and_exchange_targets() {
    check(&[
        (
            0xea000000,
            0x00001000,
            "b 0x0000_1008",
            Branch,
            Some(0x00001008),
        ), // cond=e imm24=000000
        (
            0xea000001,
            0x00001000,
            "b 0x0000_100c",
            Branch,
            Some(0x0000100c),
        ), // cond=e imm24=000001
        (
            0xeafffffd,
            0x00001000,
            "b 0x0000_0ffc",
            Branch,
            Some(0x00000ffc),
        ), // cond=e imm24=fffffd
        (
            0xeafffffe,
            0x00001000,
            "b 0x0000_1000",
            Branch,
            Some(0x00001000),
        ), // cond=e imm24=fffffe
        (
            0xeb000004,
            0x00001000,
            "bl 0x0000_1018",
            Call,
            Some(0x00001018),
        ), // cond=e imm24=000004
        (
            0xebfffffc,
            0x00001000,
            "bl 0x0000_0ff8",
            Call,
            Some(0x00000ff8),
        ), // cond=e imm24=fffffc
        (
            0x0a000001,
            0x00001000,
            "beq 0x0000_100c",
            Branch,
            Some(0x0000100c),
        ), // cond=0 imm24=000001
        (
            0x1bffffff,
            0x00001000,
            "blne 0x0000_1004",
            Call,
            Some(0x00001004),
        ), // cond=1 imm24=ffffff
        (
            0xea7fffff,
            0x00000000,
            "b 0x0200_0004",
            Branch,
            Some(0x02000004),
        ), // cond=e imm24=7fffff
        (
            0xea800000,
            0x00000000,
            "b 0xfe00_0008",
            Branch,
            Some(0xfe000008),
        ), // cond=e imm24=800000
        (
            0xea000000,
            0xfffffffc,
            "b 0x0000_0004",
            Branch,
            Some(0x00000004),
        ), // cond=e imm24=000000
        (
            0xeafffffd,
            0x00000000,
            "b 0xffff_fffc",
            Branch,
            Some(0xfffffffc),
        ), // cond=e imm24=fffffd
        (
            0xea000001,
            0xfffffff8,
            "b 0x0000_0004",
            Branch,
            Some(0x00000004),
        ), // cond=e imm24=000001
        (
            0xea800000,
            0xfffffff8,
            "b 0xfe00_0000",
            Branch,
            Some(0xfe000000),
        ), // cond=e imm24=800000
        (
            0xfa000000,
            0x00001000,
            "blx 0x0000_1008",
            Call,
            Some(0x00001008),
        ), // cond=f imm24=000000 H=0
        (
            0xfb000000,
            0x00001000,
            "blx 0x0000_100a",
            Call,
            Some(0x0000100a),
        ), // cond=f imm24=000000 H=1
        (
            0xfaffffff,
            0x00001000,
            "blx 0x0000_1004",
            Call,
            Some(0x00001004),
        ), // cond=f imm24=ffffff H=0
        (
            0xfbffffff,
            0x00001000,
            "blx 0x0000_1006",
            Call,
            Some(0x00001006),
        ), // cond=f imm24=ffffff H=1
        (
            0xfa800000,
            0x00000000,
            "blx 0xfe00_0008",
            Call,
            Some(0xfe000008),
        ), // cond=f imm24=800000 H=0
        (
            0xfb7fffff,
            0x00000000,
            "blx 0x0200_0006",
            Call,
            Some(0x02000006),
        ), // cond=f imm24=7fffff H=1
        (
            0xfb000000,
            0xfffffffc,
            "blx 0x0000_0006",
            Call,
            Some(0x00000006),
        ), // cond=f imm24=000000 H=1
        (
            0xfafffffd,
            0x00000000,
            "blx 0xffff_fffc",
            Call,
            Some(0xfffffffc),
        ), // cond=f imm24=fffffd H=0
        (0xe12fff1e, 0x00000000, "bx lr", Return, None), // misc op[5:4], Rm=14
        (0x112fff10, 0x00000000, "bxne r0", Indirect, None), // misc op[5:4], Rm=0
        (0xe12fff3e, 0x00000000, "blx lr", Call, None),  // misc op[5:4], Rm=14
        (0xe12fff32, 0x00000000, "blx r2", Call, None),  // misc op[5:4], Rm=2
        (0xe12fff22, 0x00000000, "bxj r2", Indirect, None), // misc op[5:4], Rm=2
    ]);
}

use armdis::{Mode, decode};
#[test]
fn thirty_control_flow_cases_across_both_parts() {
    for (word, expected) in [
        (0xea000000u32, Branch),    // A8/B9: direct branch
        (0xeb000000u32, Call),      // A8/B9: link write
        (0xfa000000u32, Call),      // A8/B9: link write
        (0xfb000000u32, Call),      // A8/B9: link write
        (0xe12fff1eu32, Return),    // A8/B9: LR or writeback SP return
        (0x012fff1eu32, Return),    // A8/B9: LR or writeback SP return
        (0xe12fff10u32, Indirect),  // A8/B9: other PC write
        (0xe12fff3eu32, Call),      // A8/B9: link write
        (0xe12fff22u32, Indirect),  // A8/B9: other PC write
        (0xe8bd8010u32, Return),    // A8/B9: LR or writeback SP return
        (0xe49df004u32, Return),    // A8/B9: LR or writeback SP return
        (0xe9bd8010u32, Return),    // A8/B9: LR or writeback SP return
        (0xe83d8010u32, Return),    // A8/B9: LR or writeback SP return
        (0xe93d8010u32, Return),    // A8/B9: LR or writeback SP return
        (0xe89d8010u32, Indirect),  // A8/B9: other PC write
        (0xe8fd8010u32, Exception), // A8/B9: exception entry/return
        (0xe8b18010u32, Indirect),  // A8/B9: other PC write
        (0xe1a0f00eu32, Return),    // A8/B9: LR or writeback SP return
        (0x11a0f00eu32, Return),    // A8/B9: LR or writeback SP return
        (0xe1b0f00eu32, Exception), // A8/B9: exception entry/return
        (0xe1a0f001u32, Indirect),  // A8/B9: other PC write
        (0xe3a0f001u32, Indirect),  // A8/B9: other PC write
        (0xe08ef000u32, Indirect),  // A8/B9: other PC write
        (0xe25ef004u32, Exception), // A8/B9: exception entry/return
        (0xe591f000u32, Indirect),  // A8/B9: other PC write
        (0xe59ff000u32, Indirect),  // A8/B9: other PC write
        (0xe320f003u32, Next),      // A8/B9: no PC write
        (0xef000001u32, Exception), // A8/B9: exception entry/return
        (0xe160006eu32, Exception), // A8/B9: exception entry/return
        (0xf8b00a00u32, Exception), // A8/B9: exception entry/return
    ] {
        let i = decode(&word.to_le_bytes(), 0, Mode::Arm);
        assert!(!i.undefined, "{word:08x}");
        assert_eq!(i.flow, expected, "{word:08x}: {}", i.text);
    }
}
