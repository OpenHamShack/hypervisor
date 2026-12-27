mod common;
use armdis::Flow::*;
use common::check;

#[test]
fn exceptions_status_and_hints() {
    check(&[
        (0xef000000, 0x00000000, "svc #0", Exception, None), // cond=e imm24=000000
        (0x1f123456, 0x00000000, "svcne #0x123456", Exception, None), // cond=1 imm24=123456
        (0xe1200070, 0x00000000, "bkpt #0", Exception, None), // cond=e imm12=000 imm4=0
        (0xe12abc7d, 0x00000000, "bkpt #0xabcd", Exception, None), // cond=e imm12=abc imm4=d
        (0xe7f000f0, 0x00000000, "udf #0", Exception, None), // cond=e imm12=000 imm4=0
        (0xe7ffffff, 0x00000000, "udf #0xffff", Exception, None), // A8.8.248: fixed AL, imm12=fff imm4=f
        (0xe1600070, 0x00000000, "smc #0", Exception, None),      // cond=e imm4=0
        (0x1160007f, 0x00000000, "smcne #0xf", Exception, None),  // cond=1 imm4=f
        (0xe1400070, 0x00000000, "hvc #0", Exception, None),      // cond=e imm12=000 imm4=0
        (0xe14abc7d, 0x00000000, "hvc #0xabcd", Exception, None), // cond=e imm12=abc imm4=d
        (0xe160006e, 0x00000000, "eret", Exception, None),        // cond=e fixed ERET (ARMv7VE)
        (0x1160006e, 0x00000000, "eretne", Exception, None),      // cond=1 fixed ERET (ARMv7VE)
        (0xe10f0000, 0x00000000, "mrs r0, cpsr", Next, None),     // cond=e R=0 Rd=0
        (0xe14f1000, 0x00000000, "mrs r1, spsr", Next, None),     // cond=e R=1 Rd=1
        (0x110fe000, 0x00000000, "mrsne lr, cpsr", Next, None),   // cond=1 R=0 Rd=14
        (0xe320f000, 0x00000000, "nop", Next, None),              // hint=00 cond=e
        (0x1320f000, 0x00000000, "nopne", Next, None),            // hint=00 cond=1
        (0xe320f001, 0x00000000, "yield", Next, None),            // hint=01 cond=e
        (0x1320f001, 0x00000000, "yieldne", Next, None),          // hint=01 cond=1
        (0xe320f002, 0x00000000, "wfe", Next, None),              // hint=02 cond=e
        (0x1320f002, 0x00000000, "wfene", Next, None),            // hint=02 cond=1
        (0xe320f003, 0x00000000, "wfi", Next, None),              // hint=03 cond=e
        (0x1320f003, 0x00000000, "wfine", Next, None),            // hint=03 cond=1
        (0xe320f004, 0x00000000, "sev", Next, None),              // hint=04 cond=e
        (0x1320f004, 0x00000000, "sevne", Next, None),            // hint=04 cond=1
        (0xe320f0f0, 0x00000000, "dbg #0", Next, None),           // hint=f0 cond=e
        (0x1320f0f0, 0x00000000, "dbgne #0", Next, None),         // hint=f0 cond=1
        (0xe320f0ff, 0x00000000, "dbg #0xf", Next, None),         // hint=ff cond=e
        (0x1320f0ff, 0x00000000, "dbgne #0xf", Next, None),       // hint=ff cond=1
    ]);
}

#[test]
fn every_status_mask() {
    check(&[
        (0xe121f001, 0x00000000, "msr cpsr_c, r1", Next, None), // R=0 mask=0001 I=0 Rm/imm8=1
        (0xe321f001, 0x00000000, "msr cpsr_c, #1", Next, None), // R=0 mask=0001 I=1 Rm/imm8=1
        (0xe161f001, 0x00000000, "msr spsr_c, r1", Next, None), // R=1 mask=0001 I=0 Rm/imm8=1
        (0xe361f001, 0x00000000, "msr spsr_c, #1", Next, None), // R=1 mask=0001 I=1 Rm/imm8=1
        (0xe122f001, 0x00000000, "msr cpsr_x, r1", Next, None), // R=0 mask=0010 I=0 Rm/imm8=1
        (0xe322f001, 0x00000000, "msr cpsr_x, #1", Next, None), // R=0 mask=0010 I=1 Rm/imm8=1
        (0xe162f001, 0x00000000, "msr spsr_x, r1", Next, None), // R=1 mask=0010 I=0 Rm/imm8=1
        (0xe362f001, 0x00000000, "msr spsr_x, #1", Next, None), // R=1 mask=0010 I=1 Rm/imm8=1
        (0xe123f001, 0x00000000, "msr cpsr_xc, r1", Next, None), // R=0 mask=0011 I=0 Rm/imm8=1
        (0xe323f001, 0x00000000, "msr cpsr_xc, #1", Next, None), // R=0 mask=0011 I=1 Rm/imm8=1
        (0xe163f001, 0x00000000, "msr spsr_xc, r1", Next, None), // R=1 mask=0011 I=0 Rm/imm8=1
        (0xe363f001, 0x00000000, "msr spsr_xc, #1", Next, None), // R=1 mask=0011 I=1 Rm/imm8=1
        (0xe124f001, 0x00000000, "msr cpsr_s, r1", Next, None), // R=0 mask=0100 I=0 Rm/imm8=1
        (0xe324f001, 0x00000000, "msr cpsr_s, #1", Next, None), // R=0 mask=0100 I=1 Rm/imm8=1
        (0xe164f001, 0x00000000, "msr spsr_s, r1", Next, None), // R=1 mask=0100 I=0 Rm/imm8=1
        (0xe364f001, 0x00000000, "msr spsr_s, #1", Next, None), // R=1 mask=0100 I=1 Rm/imm8=1
        (0xe125f001, 0x00000000, "msr cpsr_sc, r1", Next, None), // R=0 mask=0101 I=0 Rm/imm8=1
        (0xe325f001, 0x00000000, "msr cpsr_sc, #1", Next, None), // R=0 mask=0101 I=1 Rm/imm8=1
        (0xe165f001, 0x00000000, "msr spsr_sc, r1", Next, None), // R=1 mask=0101 I=0 Rm/imm8=1
        (0xe365f001, 0x00000000, "msr spsr_sc, #1", Next, None), // R=1 mask=0101 I=1 Rm/imm8=1
        (0xe126f001, 0x00000000, "msr cpsr_sx, r1", Next, None), // R=0 mask=0110 I=0 Rm/imm8=1
        (0xe326f001, 0x00000000, "msr cpsr_sx, #1", Next, None), // R=0 mask=0110 I=1 Rm/imm8=1
        (0xe166f001, 0x00000000, "msr spsr_sx, r1", Next, None), // R=1 mask=0110 I=0 Rm/imm8=1
        (0xe366f001, 0x00000000, "msr spsr_sx, #1", Next, None), // R=1 mask=0110 I=1 Rm/imm8=1
        (0xe127f001, 0x00000000, "msr cpsr_sxc, r1", Next, None), // R=0 mask=0111 I=0 Rm/imm8=1
        (0xe327f001, 0x00000000, "msr cpsr_sxc, #1", Next, None), // R=0 mask=0111 I=1 Rm/imm8=1
        (0xe167f001, 0x00000000, "msr spsr_sxc, r1", Next, None), // R=1 mask=0111 I=0 Rm/imm8=1
        (0xe367f001, 0x00000000, "msr spsr_sxc, #1", Next, None), // R=1 mask=0111 I=1 Rm/imm8=1
        (0xe128f001, 0x00000000, "msr cpsr_f, r1", Next, None), // R=0 mask=1000 I=0 Rm/imm8=1
        (0xe328f001, 0x00000000, "msr cpsr_f, #1", Next, None), // R=0 mask=1000 I=1 Rm/imm8=1
        (0xe168f001, 0x00000000, "msr spsr_f, r1", Next, None), // R=1 mask=1000 I=0 Rm/imm8=1
        (0xe368f001, 0x00000000, "msr spsr_f, #1", Next, None), // R=1 mask=1000 I=1 Rm/imm8=1
        (0xe129f001, 0x00000000, "msr cpsr_fc, r1", Next, None), // R=0 mask=1001 I=0 Rm/imm8=1
        (0xe329f001, 0x00000000, "msr cpsr_fc, #1", Next, None), // R=0 mask=1001 I=1 Rm/imm8=1
        (0xe169f001, 0x00000000, "msr spsr_fc, r1", Next, None), // R=1 mask=1001 I=0 Rm/imm8=1
        (0xe369f001, 0x00000000, "msr spsr_fc, #1", Next, None), // R=1 mask=1001 I=1 Rm/imm8=1
        (0xe12af001, 0x00000000, "msr cpsr_fx, r1", Next, None), // R=0 mask=1010 I=0 Rm/imm8=1
        (0xe32af001, 0x00000000, "msr cpsr_fx, #1", Next, None), // R=0 mask=1010 I=1 Rm/imm8=1
        (0xe16af001, 0x00000000, "msr spsr_fx, r1", Next, None), // R=1 mask=1010 I=0 Rm/imm8=1
        (0xe36af001, 0x00000000, "msr spsr_fx, #1", Next, None), // R=1 mask=1010 I=1 Rm/imm8=1
        (0xe12bf001, 0x00000000, "msr cpsr_fxc, r1", Next, None), // R=0 mask=1011 I=0 Rm/imm8=1
        (0xe32bf001, 0x00000000, "msr cpsr_fxc, #1", Next, None), // R=0 mask=1011 I=1 Rm/imm8=1
        (0xe16bf001, 0x00000000, "msr spsr_fxc, r1", Next, None), // R=1 mask=1011 I=0 Rm/imm8=1
        (0xe36bf001, 0x00000000, "msr spsr_fxc, #1", Next, None), // R=1 mask=1011 I=1 Rm/imm8=1
        (0xe12cf001, 0x00000000, "msr cpsr_fs, r1", Next, None), // R=0 mask=1100 I=0 Rm/imm8=1
        (0xe32cf001, 0x00000000, "msr cpsr_fs, #1", Next, None), // R=0 mask=1100 I=1 Rm/imm8=1
        (0xe16cf001, 0x00000000, "msr spsr_fs, r1", Next, None), // R=1 mask=1100 I=0 Rm/imm8=1
        (0xe36cf001, 0x00000000, "msr spsr_fs, #1", Next, None), // R=1 mask=1100 I=1 Rm/imm8=1
        (0xe12df001, 0x00000000, "msr cpsr_fsc, r1", Next, None), // R=0 mask=1101 I=0 Rm/imm8=1
        (0xe32df001, 0x00000000, "msr cpsr_fsc, #1", Next, None), // R=0 mask=1101 I=1 Rm/imm8=1
        (0xe16df001, 0x00000000, "msr spsr_fsc, r1", Next, None), // R=1 mask=1101 I=0 Rm/imm8=1
        (0xe36df001, 0x00000000, "msr spsr_fsc, #1", Next, None), // R=1 mask=1101 I=1 Rm/imm8=1
        (0xe12ef001, 0x00000000, "msr cpsr_fsx, r1", Next, None), // R=0 mask=1110 I=0 Rm/imm8=1
        (0xe32ef001, 0x00000000, "msr cpsr_fsx, #1", Next, None), // R=0 mask=1110 I=1 Rm/imm8=1
        (0xe16ef001, 0x00000000, "msr spsr_fsx, r1", Next, None), // R=1 mask=1110 I=0 Rm/imm8=1
        (0xe36ef001, 0x00000000, "msr spsr_fsx, #1", Next, None), // R=1 mask=1110 I=1 Rm/imm8=1
        (0xe12ff001, 0x00000000, "msr cpsr_fsxc, r1", Next, None), // R=0 mask=1111 I=0 Rm/imm8=1
        (0xe32ff001, 0x00000000, "msr cpsr_fsxc, #1", Next, None), // R=0 mask=1111 I=1 Rm/imm8=1
        (0xe16ff001, 0x00000000, "msr spsr_fsxc, r1", Next, None), // R=1 mask=1111 I=0 Rm/imm8=1
        (0xe36ff001, 0x00000000, "msr spsr_fsxc, #1", Next, None), // R=1 mask=1111 I=1 Rm/imm8=1
        (
            0xe328f102,
            0x00000000,
            "msr cpsr_f, #0x80000000",
            Next,
            None,
        ), // R=0 mask=1000 rotate=1 imm8=2
    ]);
}

#[test]
fn every_banked_register() {
    check(&[
        (0xe1000200, 0x00000000, "mrs r0, r8_usr", Next, None), // R=0 SYSm=00000 Rd=0 (ARMv7VE)
        (0xe120f201, 0x00000000, "msr r8_usr, r1", Next, None), // R=0 SYSm=00000 Rn=1 (ARMv7VE)
        (0xe1010200, 0x00000000, "mrs r0, r9_usr", Next, None), // R=0 SYSm=00001 Rd=0 (ARMv7VE)
        (0xe121f201, 0x00000000, "msr r9_usr, r1", Next, None), // R=0 SYSm=00001 Rn=1 (ARMv7VE)
        (0xe1020200, 0x00000000, "mrs r0, r10_usr", Next, None), // R=0 SYSm=00010 Rd=0 (ARMv7VE)
        (0xe122f201, 0x00000000, "msr r10_usr, r1", Next, None), // R=0 SYSm=00010 Rn=1 (ARMv7VE)
        (0xe1030200, 0x00000000, "mrs r0, r11_usr", Next, None), // R=0 SYSm=00011 Rd=0 (ARMv7VE)
        (0xe123f201, 0x00000000, "msr r11_usr, r1", Next, None), // R=0 SYSm=00011 Rn=1 (ARMv7VE)
        (0xe1040200, 0x00000000, "mrs r0, r12_usr", Next, None), // R=0 SYSm=00100 Rd=0 (ARMv7VE)
        (0xe124f201, 0x00000000, "msr r12_usr, r1", Next, None), // R=0 SYSm=00100 Rn=1 (ARMv7VE)
        (0xe1050200, 0x00000000, "mrs r0, sp_usr", Next, None), // R=0 SYSm=00101 Rd=0 (ARMv7VE)
        (0xe125f201, 0x00000000, "msr sp_usr, r1", Next, None), // R=0 SYSm=00101 Rn=1 (ARMv7VE)
        (0xe1060200, 0x00000000, "mrs r0, lr_usr", Next, None), // R=0 SYSm=00110 Rd=0 (ARMv7VE)
        (0xe126f201, 0x00000000, "msr lr_usr, r1", Next, None), // R=0 SYSm=00110 Rn=1 (ARMv7VE)
        (0xe1080200, 0x00000000, "mrs r0, r8_fiq", Next, None), // R=0 SYSm=01000 Rd=0 (ARMv7VE)
        (0xe128f201, 0x00000000, "msr r8_fiq, r1", Next, None), // R=0 SYSm=01000 Rn=1 (ARMv7VE)
        (0xe1090200, 0x00000000, "mrs r0, r9_fiq", Next, None), // R=0 SYSm=01001 Rd=0 (ARMv7VE)
        (0xe129f201, 0x00000000, "msr r9_fiq, r1", Next, None), // R=0 SYSm=01001 Rn=1 (ARMv7VE)
        (0xe10a0200, 0x00000000, "mrs r0, r10_fiq", Next, None), // R=0 SYSm=01010 Rd=0 (ARMv7VE)
        (0xe12af201, 0x00000000, "msr r10_fiq, r1", Next, None), // R=0 SYSm=01010 Rn=1 (ARMv7VE)
        (0xe10b0200, 0x00000000, "mrs r0, r11_fiq", Next, None), // R=0 SYSm=01011 Rd=0 (ARMv7VE)
        (0xe12bf201, 0x00000000, "msr r11_fiq, r1", Next, None), // R=0 SYSm=01011 Rn=1 (ARMv7VE)
        (0xe10c0200, 0x00000000, "mrs r0, r12_fiq", Next, None), // R=0 SYSm=01100 Rd=0 (ARMv7VE)
        (0xe12cf201, 0x00000000, "msr r12_fiq, r1", Next, None), // R=0 SYSm=01100 Rn=1 (ARMv7VE)
        (0xe10d0200, 0x00000000, "mrs r0, sp_fiq", Next, None), // R=0 SYSm=01101 Rd=0 (ARMv7VE)
        (0xe12df201, 0x00000000, "msr sp_fiq, r1", Next, None), // R=0 SYSm=01101 Rn=1 (ARMv7VE)
        (0xe10e0200, 0x00000000, "mrs r0, lr_fiq", Next, None), // R=0 SYSm=01110 Rd=0 (ARMv7VE)
        (0xe12ef201, 0x00000000, "msr lr_fiq, r1", Next, None), // R=0 SYSm=01110 Rn=1 (ARMv7VE)
        (0xe1000300, 0x00000000, "mrs r0, lr_irq", Next, None), // R=0 SYSm=10000 Rd=0 (ARMv7VE)
        (0xe120f301, 0x00000000, "msr lr_irq, r1", Next, None), // R=0 SYSm=10000 Rn=1 (ARMv7VE)
        (0xe1010300, 0x00000000, "mrs r0, sp_irq", Next, None), // R=0 SYSm=10001 Rd=0 (ARMv7VE)
        (0xe121f301, 0x00000000, "msr sp_irq, r1", Next, None), // R=0 SYSm=10001 Rn=1 (ARMv7VE)
        (0xe1020300, 0x00000000, "mrs r0, lr_svc", Next, None), // R=0 SYSm=10010 Rd=0 (ARMv7VE)
        (0xe122f301, 0x00000000, "msr lr_svc, r1", Next, None), // R=0 SYSm=10010 Rn=1 (ARMv7VE)
        (0xe1030300, 0x00000000, "mrs r0, sp_svc", Next, None), // R=0 SYSm=10011 Rd=0 (ARMv7VE)
        (0xe123f301, 0x00000000, "msr sp_svc, r1", Next, None), // R=0 SYSm=10011 Rn=1 (ARMv7VE)
        (0xe1040300, 0x00000000, "mrs r0, lr_abt", Next, None), // R=0 SYSm=10100 Rd=0 (ARMv7VE)
        (0xe124f301, 0x00000000, "msr lr_abt, r1", Next, None), // R=0 SYSm=10100 Rn=1 (ARMv7VE)
        (0xe1050300, 0x00000000, "mrs r0, sp_abt", Next, None), // R=0 SYSm=10101 Rd=0 (ARMv7VE)
        (0xe125f301, 0x00000000, "msr sp_abt, r1", Next, None), // R=0 SYSm=10101 Rn=1 (ARMv7VE)
        (0xe1060300, 0x00000000, "mrs r0, lr_und", Next, None), // R=0 SYSm=10110 Rd=0 (ARMv7VE)
        (0xe126f301, 0x00000000, "msr lr_und, r1", Next, None), // R=0 SYSm=10110 Rn=1 (ARMv7VE)
        (0xe1070300, 0x00000000, "mrs r0, sp_und", Next, None), // R=0 SYSm=10111 Rd=0 (ARMv7VE)
        (0xe127f301, 0x00000000, "msr sp_und, r1", Next, None), // R=0 SYSm=10111 Rn=1 (ARMv7VE)
        (0xe10c0300, 0x00000000, "mrs r0, lr_mon", Next, None), // R=0 SYSm=11100 Rd=0 (ARMv7VE)
        (0xe12cf301, 0x00000000, "msr lr_mon, r1", Next, None), // R=0 SYSm=11100 Rn=1 (ARMv7VE)
        (0xe10d0300, 0x00000000, "mrs r0, sp_mon", Next, None), // R=0 SYSm=11101 Rd=0 (ARMv7VE)
        (0xe12df301, 0x00000000, "msr sp_mon, r1", Next, None), // R=0 SYSm=11101 Rn=1 (ARMv7VE)
        (0xe10e0300, 0x00000000, "mrs r0, elr_hyp", Next, None), // R=0 SYSm=11110 Rd=0 (ARMv7VE)
        (0xe12ef301, 0x00000000, "msr elr_hyp, r1", Next, None), // R=0 SYSm=11110 Rn=1 (ARMv7VE)
        (0xe10f0300, 0x00000000, "mrs r0, sp_hyp", Next, None), // R=0 SYSm=11111 Rd=0 (ARMv7VE)
        (0xe12ff301, 0x00000000, "msr sp_hyp, r1", Next, None), // R=0 SYSm=11111 Rn=1 (ARMv7VE)
        (0xe14e0200, 0x00000000, "mrs r0, spsr_fiq", Next, None), // R=1 SYSm=01110 Rd=0 (ARMv7VE)
        (0xe16ef201, 0x00000000, "msr spsr_fiq, r1", Next, None), // R=1 SYSm=01110 Rn=1 (ARMv7VE)
        (0xe1400300, 0x00000000, "mrs r0, spsr_irq", Next, None), // R=1 SYSm=10000 Rd=0 (ARMv7VE)
        (0xe160f301, 0x00000000, "msr spsr_irq, r1", Next, None), // R=1 SYSm=10000 Rn=1 (ARMv7VE)
        (0xe1420300, 0x00000000, "mrs r0, spsr_svc", Next, None), // R=1 SYSm=10010 Rd=0 (ARMv7VE)
        (0xe162f301, 0x00000000, "msr spsr_svc, r1", Next, None), // R=1 SYSm=10010 Rn=1 (ARMv7VE)
        (0xe1440300, 0x00000000, "mrs r0, spsr_abt", Next, None), // R=1 SYSm=10100 Rd=0 (ARMv7VE)
        (0xe164f301, 0x00000000, "msr spsr_abt, r1", Next, None), // R=1 SYSm=10100 Rn=1 (ARMv7VE)
        (0xe1460300, 0x00000000, "mrs r0, spsr_und", Next, None), // R=1 SYSm=10110 Rd=0 (ARMv7VE)
        (0xe166f301, 0x00000000, "msr spsr_und, r1", Next, None), // R=1 SYSm=10110 Rn=1 (ARMv7VE)
        (0xe14c0300, 0x00000000, "mrs r0, spsr_mon", Next, None), // R=1 SYSm=11100 Rd=0 (ARMv7VE)
        (0xe16cf301, 0x00000000, "msr spsr_mon, r1", Next, None), // R=1 SYSm=11100 Rn=1 (ARMv7VE)
        (0xe14e0300, 0x00000000, "mrs r0, spsr_hyp", Next, None), // R=1 SYSm=11110 Rd=0 (ARMv7VE)
        (0xe16ef301, 0x00000000, "msr spsr_hyp, r1", Next, None), // R=1 SYSm=11110 Rn=1 (ARMv7VE)
    ]);
}

#[test]
fn unconditional_system() {
    check(&[
        (0xf1080040, 0x00000000, "cpsie f", Next, None), // imod=10 AIF=001 M=0 mode=00000
        (0xf10a0053, 0x00000000, "cpsie f, #0x13", Next, None), // imod=10 AIF=001 M=1 mode=10011
        (0xf1080080, 0x00000000, "cpsie i", Next, None), // imod=10 AIF=010 M=0 mode=00000
        (0xf10a0093, 0x00000000, "cpsie i, #0x13", Next, None), // imod=10 AIF=010 M=1 mode=10011
        (0xf10800c0, 0x00000000, "cpsie if", Next, None), // imod=10 AIF=011 M=0 mode=00000
        (0xf10a00d3, 0x00000000, "cpsie if, #0x13", Next, None), // imod=10 AIF=011 M=1 mode=10011
        (0xf1080100, 0x00000000, "cpsie a", Next, None), // imod=10 AIF=100 M=0 mode=00000
        (0xf10a0113, 0x00000000, "cpsie a, #0x13", Next, None), // imod=10 AIF=100 M=1 mode=10011
        (0xf1080140, 0x00000000, "cpsie af", Next, None), // imod=10 AIF=101 M=0 mode=00000
        (0xf10a0153, 0x00000000, "cpsie af, #0x13", Next, None), // imod=10 AIF=101 M=1 mode=10011
        (0xf1080180, 0x00000000, "cpsie ai", Next, None), // imod=10 AIF=110 M=0 mode=00000
        (0xf10a0193, 0x00000000, "cpsie ai, #0x13", Next, None), // imod=10 AIF=110 M=1 mode=10011
        (0xf10801c0, 0x00000000, "cpsie aif", Next, None), // imod=10 AIF=111 M=0 mode=00000
        (0xf10a01d3, 0x00000000, "cpsie aif, #0x13", Next, None), // imod=10 AIF=111 M=1 mode=10011
        (0xf10c0040, 0x00000000, "cpsid f", Next, None), // imod=11 AIF=001 M=0 mode=00000
        (0xf10e0053, 0x00000000, "cpsid f, #0x13", Next, None), // imod=11 AIF=001 M=1 mode=10011
        (0xf10c0080, 0x00000000, "cpsid i", Next, None), // imod=11 AIF=010 M=0 mode=00000
        (0xf10e0093, 0x00000000, "cpsid i, #0x13", Next, None), // imod=11 AIF=010 M=1 mode=10011
        (0xf10c00c0, 0x00000000, "cpsid if", Next, None), // imod=11 AIF=011 M=0 mode=00000
        (0xf10e00d3, 0x00000000, "cpsid if, #0x13", Next, None), // imod=11 AIF=011 M=1 mode=10011
        (0xf10c0100, 0x00000000, "cpsid a", Next, None), // imod=11 AIF=100 M=0 mode=00000
        (0xf10e0113, 0x00000000, "cpsid a, #0x13", Next, None), // imod=11 AIF=100 M=1 mode=10011
        (0xf10c0140, 0x00000000, "cpsid af", Next, None), // imod=11 AIF=101 M=0 mode=00000
        (0xf10e0153, 0x00000000, "cpsid af, #0x13", Next, None), // imod=11 AIF=101 M=1 mode=10011
        (0xf10c0180, 0x00000000, "cpsid ai", Next, None), // imod=11 AIF=110 M=0 mode=00000
        (0xf10e0193, 0x00000000, "cpsid ai, #0x13", Next, None), // imod=11 AIF=110 M=1 mode=10011
        (0xf10c01c0, 0x00000000, "cpsid aif", Next, None), // imod=11 AIF=111 M=0 mode=00000
        (0xf10e01d3, 0x00000000, "cpsid aif, #0x13", Next, None), // imod=11 AIF=111 M=1 mode=10011
        (0xf1020013, 0x00000000, "cps #0x13", Next, None), // imod=00 M=1 AIF=000 mode=10011
        (0xf1010000, 0x00000000, "setend le", Next, None), // fixed system encoding, E=bit9 for SETEND
        (0xf1010200, 0x00000000, "setend be", Next, None), // fixed system encoding, E=bit9 for SETEND
        (0xf57ff01f, 0x00000000, "clrex", Next, None), // fixed system encoding, E=bit9 for SETEND
        (0xf57ff04f, 0x00000000, "dsb sy", Next, None), // op=4 option=1111
        (0xf57ff04e, 0x00000000, "dsb st", Next, None), // op=4 option=1110
        (0xf57ff04b, 0x00000000, "dsb ish", Next, None), // op=4 option=1011
        (0xf57ff04a, 0x00000000, "dsb ishst", Next, None), // op=4 option=1010
        (0xf57ff047, 0x00000000, "dsb nsh", Next, None), // op=4 option=0111
        (0xf57ff046, 0x00000000, "dsb nshst", Next, None), // op=4 option=0110
        (0xf57ff043, 0x00000000, "dsb osh", Next, None), // op=4 option=0011
        (0xf57ff042, 0x00000000, "dsb oshst", Next, None), // op=4 option=0010
        (0xf57ff040, 0x00000000, "dsb #0", Next, None), // op=4 option=0000
        (0xf57ff05f, 0x00000000, "dmb sy", Next, None), // op=5 option=1111
        (0xf57ff05e, 0x00000000, "dmb st", Next, None), // op=5 option=1110
        (0xf57ff05b, 0x00000000, "dmb ish", Next, None), // op=5 option=1011
        (0xf57ff05a, 0x00000000, "dmb ishst", Next, None), // op=5 option=1010
        (0xf57ff057, 0x00000000, "dmb nsh", Next, None), // op=5 option=0111
        (0xf57ff056, 0x00000000, "dmb nshst", Next, None), // op=5 option=0110
        (0xf57ff053, 0x00000000, "dmb osh", Next, None), // op=5 option=0011
        (0xf57ff052, 0x00000000, "dmb oshst", Next, None), // op=5 option=0010
        (0xf57ff050, 0x00000000, "dmb #0", Next, None), // op=5 option=0000
        (0xf57ff06f, 0x00000000, "isb sy", Next, None), // op=6 option=1111
        (0xf57ff06e, 0x00000000, "isb #0xe", Next, None), // op=6 option=1110
        (0xf57ff06b, 0x00000000, "isb #0xb", Next, None), // op=6 option=1011
        (0xf57ff06a, 0x00000000, "isb #0xa", Next, None), // op=6 option=1010
        (0xf57ff067, 0x00000000, "isb #7", Next, None), // op=6 option=0111
        (0xf57ff066, 0x00000000, "isb #6", Next, None), // op=6 option=0110
        (0xf57ff063, 0x00000000, "isb #3", Next, None), // op=6 option=0011
        (0xf57ff062, 0x00000000, "isb #2", Next, None), // op=6 option=0010
        (0xf57ff060, 0x00000000, "isb #0", Next, None), // op=6 option=0000
        (0xf84d0513, 0x00000000, "srsda sp, #0x13", Next, None), // P=0 U=0 W=0 mode=10011
        (0xf8100a00, 0x00000000, "rfeda r0", Exception, None), // P=0 U=0 W=0 Rn=0
        (0xf86d0513, 0x00000000, "srsda sp!, #0x13", Next, None), // P=0 U=0 W=1 mode=10011
        (0xf8300a00, 0x00000000, "rfeda r0!", Exception, None), // P=0 U=0 W=1 Rn=0
        (0xf8cd0513, 0x00000000, "srsia sp, #0x13", Next, None), // P=0 U=1 W=0 mode=10011
        (0xf8900a00, 0x00000000, "rfeia r0", Exception, None), // P=0 U=1 W=0 Rn=0
        (0xf8ed0513, 0x00000000, "srsia sp!, #0x13", Next, None), // P=0 U=1 W=1 mode=10011
        (0xf8b00a00, 0x00000000, "rfeia r0!", Exception, None), // P=0 U=1 W=1 Rn=0
        (0xf94d0513, 0x00000000, "srsdb sp, #0x13", Next, None), // P=1 U=0 W=0 mode=10011
        (0xf9100a00, 0x00000000, "rfedb r0", Exception, None), // P=1 U=0 W=0 Rn=0
        (0xf96d0513, 0x00000000, "srsdb sp!, #0x13", Next, None), // P=1 U=0 W=1 mode=10011
        (0xf9300a00, 0x00000000, "rfedb r0!", Exception, None), // P=1 U=0 W=1 Rn=0
        (0xf9cd0513, 0x00000000, "srsib sp, #0x13", Next, None), // P=1 U=1 W=0 mode=10011
        (0xf9900a00, 0x00000000, "rfeib r0", Exception, None), // P=1 U=1 W=0 Rn=0
        (0xf9ed0513, 0x00000000, "srsib sp!, #0x13", Next, None), // P=1 U=1 W=1 mode=10011
        (0xf9b00a00, 0x00000000, "rfeib r0!", Exception, None), // P=1 U=1 W=1 Rn=0
        (0xf5d1f000, 0x00000000, "pld [r1]", Next, None), // I=0 data=1 U=1 R=1 Rn=1 offset=000
        (0xf5d1f020, 0x00000000, "pld [r1, #0x20]", Next, None), // I=0 data=1 U=1 R=1 Rn=1 offset=020
        (0xf551f020, 0x00000000, "pld [r1, #-0x20]", Next, None), // I=0 data=1 U=0 R=1 Rn=1 offset=020
        (0xf5dff008, 0x00000000, "pld [pc, #8]", Next, None), // I=0 data=1 U=1 R=1 Rn=15 offset=008
        (0xf591f020, 0x00000000, "pldw [r1, #0x20]", Next, None), // I=0 data=1 U=1 R=0 Rn=1 offset=020
        (0xf511f020, 0x00000000, "pldw [r1, #-0x20]", Next, None), // I=0 data=1 U=0 R=0 Rn=1 offset=020
        (0xf4d1f020, 0x00000000, "pli [r1, #0x20]", Next, None), // I=0 data=0 U=1 R=1 Rn=1 offset=020
        (0xf451f020, 0x00000000, "pli [r1, #-0x20]", Next, None), // I=0 data=0 U=0 R=1 Rn=1 offset=020
        (0xf7d1f102, 0x00000000, "pld [r1, r2, lsl #2]", Next, None), // I=1 data=1 U=1 R=1 Rn=1 offset=102
        (0xf751f062, 0x00000000, "pld [r1, -r2, rrx]", Next, None), // I=1 data=1 U=0 R=1 Rn=1 offset=062
        (
            0xf791f022,
            0x00000000,
            "pldw [r1, r2, lsr #0x20]",
            Next,
            None,
        ), // I=1 data=1 U=1 R=0 Rn=1 offset=022
        (
            0xf6d1f042,
            0x00000000,
            "pli [r1, r2, asr #0x20]",
            Next,
            None,
        ), // I=1 data=0 U=1 R=1 Rn=1 offset=042
    ]);
}

use armdis::{Extension, Mode, decode};
#[test]
fn virtualization_is_explicit() {
    for word in [
        0xe160006eu32,
        0x1160006e,
        0xe1400070,
        0xe1050200,
        0xe121f301,
    ] {
        assert_eq!(
            decode(&word.to_le_bytes(), 0, Mode::Arm).extension,
            Some(Extension::Virtualization)
        );
    }
    assert_eq!(
        decode(&0xe10f0000u32.to_le_bytes(), 0, Mode::Arm).extension,
        None
    );
}

#[test]
fn generic_coprocessor_and_addressing() {
    check(&[
        (
            0xee6102b4,
            0x00000000,
            "mcr p2, 3, r0, c1, c4, 5",
            Next,
            None,
        ), // cond=e L=0 cp=2 opc1=3 Rt=0 CRn=1 CRm=4 opc2=5
        (0xec410293, 0x00000000, "mcrr p2, 9, r0, r1, c3", Next, None), // cond=e L=0 cp=2 opc1=9 Rt=0 Rt2=1 CRm=3
        (
            0xee7102b4,
            0x00000000,
            "mrc p2, 3, r0, c1, c4, 5",
            Next,
            None,
        ), // cond=e L=1 cp=2 opc1=3 Rt=0 CRn=1 CRm=4 opc2=5
        (0xec510293, 0x00000000, "mrrc p2, 9, r0, r1, c3", Next, None), // cond=e L=1 cp=2 opc1=9 Rt=0 Rt2=1 CRm=3
        (
            0xee7543a6,
            0x00000000,
            "cdp p3, 7, c4, c5, c6, 5",
            Next,
            None,
        ), // cond=e opc1=7 CRd=4 CRn=5 cp=3 CRm=6 opc2=5
        (
            0xfe6102b4,
            0x00000000,
            "mcr2 p2, 3, r0, c1, c4, 5",
            Next,
            None,
        ), // cond=f L=0 cp=2 opc1=3 Rt=0 CRn=1 CRm=4 opc2=5
        (
            0xfc410293,
            0x00000000,
            "mcrr2 p2, 9, r0, r1, c3",
            Next,
            None,
        ), // cond=f L=0 cp=2 opc1=9 Rt=0 Rt2=1 CRm=3
        (
            0xfe7102b4,
            0x00000000,
            "mrc2 p2, 3, r0, c1, c4, 5",
            Next,
            None,
        ), // cond=f L=1 cp=2 opc1=3 Rt=0 CRn=1 CRm=4 opc2=5
        (
            0xfc510293,
            0x00000000,
            "mrrc2 p2, 9, r0, r1, c3",
            Next,
            None,
        ), // cond=f L=1 cp=2 opc1=9 Rt=0 Rt2=1 CRm=3
        (
            0xfe7543a6,
            0x00000000,
            "cdp2 p3, 7, c4, c5, c6, 5",
            Next,
            None,
        ), // cond=f opc1=7 CRd=4 CRn=5 cp=3 CRm=6 opc2=5
        (
            0xed910204,
            0x00000000,
            "ldc p2, c0, [r1, #0x10]",
            Next,
            None,
        ), // cond=e PUDWL=11001 CRn=1 Rt/CRd=0 cp=2 imm8=04 opc1=4 opc2=0
        (
            0xed010204,
            0x00000000,
            "stc p2, c0, [r1, #-0x10]",
            Next,
            None,
        ), // cond=e PUDWL=10000 CRn=1 Rt/CRd=0 cp=2 imm8=04 opc1=0 opc2=0
        (
            0xedf10204,
            0x00000000,
            "ldcl p2, c0, [r1, #0x10]!",
            Next,
            None,
        ), // cond=e PUDWL=11111 CRn=1 Rt/CRd=0 cp=2 imm8=04 opc1=7 opc2=0
        (
            0xece10204,
            0x00000000,
            "stcl p2, c0, [r1], #0x10",
            Next,
            None,
        ), // cond=e PUDWL=01110 CRn=1 Rt/CRd=0 cp=2 imm8=04 opc1=7 opc2=0
        (
            0xec310204,
            0x00000000,
            "ldc p2, c0, [r1], #-0x10",
            Next,
            None,
        ), // cond=e PUDWL=00011 CRn=1 Rt/CRd=0 cp=2 imm8=04 opc1=1 opc2=0
        (
            0xec9102ff,
            0x00000000,
            "ldc p2, c0, [r1], {255}",
            Next,
            None,
        ), // cond=e PUDWL=01001 CRn=1 Rt/CRd=0 cp=2 imm8=ff opc1=4 opc2=7
        (
            0xed9f0204,
            0x00001000,
            "ldc p2, c0, [pc, #0x10] ; 0x0000_1018",
            Next,
            Some(0x00001018),
        ), // cond=e PUDWL=11001 CRn=15 Rt/CRd=0 cp=2 imm8=04 opc1=4 opc2=0
        (
            0xfd1f0204,
            0x00000000,
            "ldc2 p2, c0, [pc, #-0x10] ; 0xffff_fff8",
            Next,
            Some(0xfffffff8),
        ), // cond=f PUDWL=10001 CRn=15 Rt/CRd=0 cp=2 imm8=04 opc1=0 opc2=0
        (0xfdd10200, 0x00000000, "ldc2l p2, c0, [r1]", Next, None), // cond=f PUDWL=11101 CRn=1 Rt/CRd=0 cp=2 imm8=00 opc1=6 opc2=0
        (0xfdc10200, 0x00000000, "stc2l p2, c0, [r1]", Next, None), // cond=f PUDWL=11100 CRn=1 Rt/CRd=0 cp=2 imm8=00 opc1=6 opc2=0
        (
            0x1e61f2b4,
            0x00000000,
            "mcrne p2, 3, pc, c1, c4, 5",
            Next,
            None,
        ), // cond=1 PUDWL=00110 CRn=1 Rt/CRd=15 cp=2 imm8=b4 opc1=3 opc2=5
        (
            0xee71f2b4,
            0x00000000,
            "mrc p2, 3, apsr_nzcv, c1, c4, 5",
            Next,
            None,
        ), // cond=e PUDWL=00111 CRn=1 Rt/CRd=15 cp=2 imm8=b4 opc1=3 opc2=5
        (
            0xee010f10,
            0x00000000,
            "mcr p15, 0, r0, c1, c0, 0 ; SCTLR",
            Next,
            None,
        ), // cond=e PUDWL=00000 CRn=1 Rt/CRd=0 cp=15 imm8=10 opc1=0 opc2=0
        (
            0xee7f0ff7,
            0x00000000,
            "mrc p15, 3, r0, c15, c7, 7",
            Next,
            None,
        ), // cond=e PUDWL=00111 CRn=15 Rt/CRd=0 cp=15 imm8=f7 opc1=3 opc2=7
    ]);
}

// The ARMv7 barrier option remains numeric even where newer LLVM versions
// choose an ARMv8 speculation-barrier alias (DSB #0 becomes SSBB). MRS CPSR
// retains the full status-register spelling rather than LLVM's APSR alias.
#[test]
fn reserved_and_unpredictable_fields_stay_raw() {
    for word in [
        0xe12fff1fu32, // BX Rm=PC
        0xe12fff3f,    // BLX Rm=PC
        0xe12fff2f,    // BXJ Rm=PC
        0xf12fff1e,    // conditional miscellaneous slot in unconditional space
        0x11200070,    // BKPT condition must be AL
        0x11400070,    // HVC condition must be AL
        0x07ffffff,    // UDF condition is fixed AL (A8.8.248)
        0xe1600170,    // SMC reserved bits[11:8]
        0xe10ff000,    // MRS Rd=PC
        0xe10ff200,    // banked MRS Rd=PC
        0xe1070200,    // banked MRS SYSm=7 is unallocated
        0xe1600200,    // SPSR bank selector 0 is unallocated
        0xe121f20f,    // banked MSR Rn=PC
        0xe120f000,    // register MSR mask=0
        0xe121f00f,    // MSR Rm=PC
        0xe360f000,    // immediate SPSR MSR mask=0
        0xe320f100,    // hints reserve bits[11:8]
        0xf1000000,    // CPS imod=00 M=0
        0xf1040080,    // CPS imod=01
        0xf1080000,    // CPSIE AIF=000
        0xf10c0000,    // CPSID AIF=000
        0xf1020080,    // CPS mode-only with I bit
        0xf1080093,    // CPSIE M=0 with nonzero mode
        0xf1020000,    // CPS mode=0 is not a processor mode
        0xf84d0500,    // SRS mode=0
        0xf8100a01,    // RFE fixed low bits
        0xf81f0a00,    // RFE Rn=PC
        0xf57ff010,    // CLREX fixed option=1111
        0xf1010001,    // SETEND reserved bits
        0xf59ff000,    // PLDW has no literal form
        0xf7d1f012,    // register PLD bit4 must be zero
        0xf7d1f00f,    // register PLD Rm=PC
        0xf491f000,    // unallocated instruction-prefetch slot
        0xec010200,    // LDC/STC P=U=W=0
        0xedbf0200,    // LDC writeback Rn=PC
        0xec41f293,    // MCRR Rt=PC
        0xec4f0293,    // MCRR Rt2=PC
        0xec500293,    // MRRC Rt=Rt2=0
        0xedbf0a00,    // VFP memory writeback with Rn=PC
        0xee010b12,    // VFP element/core transfer has fixed Vm=0
        0xfe010a10,    // unconditional CP10 is unallocated
    ] {
        let i = decode(&word.to_le_bytes(), 0, Mode::Arm);
        assert!(i.undefined, "{word:08x}: {}", i.text);
        assert_eq!(i.text.as_str(), format!(".word 0x{word:08x}"));
        assert_eq!((i.flow, i.target, i.extension), (Next, None, None));
    }
}
