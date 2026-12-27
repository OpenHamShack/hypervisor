// EL2 exception vectors. Every entry saves the interrupted context as a
// hv_core::vcpu::Frame (x0-x30, a pad word, ELR_EL2, SPSR_EL2: 272 bytes)
// on SP_EL2 and calls hv_trap(frame, kind). For a guest exception the
// frame IS the guest's register file (vcpu.rs says why), and hv_trap edits
// it in place; guest_resume puts it back and erets.
//
// SP_EL2 sits at the installed core's stack top whenever its guest runs.
// Each core owns its trap frame at stack_top - 272.

.equ FRAME, 272
.equ PERF_OFFSET, {perf_offset}
.equ FAST_CPACR, {fast_cpacr}
.equ FAST_CHECK, {fast_check}
.equ TIMING_ENABLED, {timing_enabled}
.equ RESIDENCY_OFFSET, {residency_offset}
.equ CPACR_CHECKED_OFFSET, {fast_checked_offset}
// X0-X3 must be saved. The final restore/ERET is charged to the next
// guest interval; both the common and CPACR-only path use these boundaries.
.macro PERF_ENTER
    mrs     x0, tpidr_el2
    add     x0, x0, #PERF_OFFSET
    mrs     x1, cntpct_el0
    ldr     x2, [x0]
    cbz     x2, 91f
    sub     x2, x1, x2
    ldr     x3, [x0, #24]
    add     x3, x3, x2
    str     x3, [x0, #24]
91: str     x1, [x0, #8]
.if TIMING_ENABLED
    mrs     x0, tpidr_el2
    add     x0, x0, #RESIDENCY_OFFSET
    str     x1, [x0]                  // active segment start
    str     xzr, [x0, #8]             // fast CPACR; Rust classifies full exits
.endif
.endm
.macro PERF_EXIT
    mrs     x0, tpidr_el2
    add     x0, x0, #PERF_OFFSET
    mrs     x1, cntpct_el0
    ldr     x2, [x0, #8]
    cbz     x2, 92f
    sub     x2, x1, x2
    ldr     x3, [x0, #16]
    add     x3, x3, x2
    str     x3, [x0, #16]
92: str     x1, [x0]
.if TIMING_ENABLED
    mrs     x0, tpidr_el2
    add     x0, x0, #RESIDENCY_OFFSET
    ldr     x2, [x0]
    sub     x1, x1, x2
    ldr     x2, [x0, #8]
    add     x0, x0, x2, lsl #8
    add     x0, x0, #16               // count, sum, max, 29 bins
    ldr     x2, [x0]
    add     x2, x2, #1
    str     x2, [x0]
    ldr     x2, [x0, #8]
    add     x2, x2, x1
    str     x2, [x0, #8]
    ldr     x2, [x0, #16]
    cmp     x1, x2
    csel    x2, x1, x2, hi
    str     x2, [x0, #16]
    orr     x1, x1, #1
    clz     x2, x1
    mov     x1, #63
    sub     x2, x1, x2
    mov     x1, #28
    cmp     x2, x1
    csel    x2, x2, x1, lo
    add     x0, x0, #24
    ldr     x1, [x0, x2, lsl #3]
    add     x1, x1, #1
    str     x1, [x0, x2, lsl #3]
.endif
.endm

.macro VEC kind
    .balign 0x80
    sub     sp, sp, #FRAME
    stp     x0, x1, [sp]
    mov     x1, #\kind
    b       trap_common
.endm

.section .text.vectors, "ax"
.balign 0x800
.global el2_vectors
el2_vectors:
    VEC 8       // current EL, SP0: sync
    VEC 8       // irq
    VEC 8       // fiq
    VEC 8       // serror
    VEC 4       // current EL, SPx: sync (a fault in the hypervisor)
    VEC 5       // irq
    VEC 5       // fiq
    VEC 5       // serror
    VEC 6       // lower EL, AArch64: never, our guest is AArch32
    VEC 6
    VEC 6
    VEC 6
.if FAST_CPACR
    .balign 0x80    // lower EL, AArch32: sync, CPACR first (below)
    sub     sp, sp, #FRAME
    stp     x0, x1, [sp]
    b       sync32
.else
    VEC 0       // lower EL, AArch32: sync
.endif
    VEC 1       // irq
    VEC 2       // fiq
    VEC 3       // serror

.if FAST_CPACR
// The guest's MCR/MRC of CPACR, answered here with no frame and no call:
// CPTR_EL2.TCPAC traps it only so that our ERET synchronises the write
// (main.rs, at the CPTR_EL2 set-up, says why the A72 needs that), and
// RTX's context switch makes it 20,000-30,000 traps a second. The slow
// path's work for it is the register itself, the cp11 view of a read and
// the step over the instruction (guest_sync's Trap::Cp15 arm), so that is
// all this does. Everything that path would do after it (deadlines, the
// IRQ line, list registers) concerns devices this cannot touch.
//
// Only the plain case: unconditional (CV 1, COND 0xe), a transfer
// register among X0-X7 (ESR's Rt is the AArch64 view, and these are the
// ones saved here), not single-stepping (SPSR.SS) and outside an IT
// block. Anything else, and every other trap, falls through to
// trap_common with the registers as the vector left them.
//
// With FAST_CHECK (hv's `fast-check`) each access is also logged, inputs
// and outputs, in CPACR_LOG, and hv_trap replays it through the Rust
// path's own code (main.rs `check_cpacr`) at its next exit.
sync32:
    stp     x2, x3, [sp, #16]
    mrs     x0, esr_el2
    lsr     x1, x0, #26
    cmp     x1, #0x03
    b.ne    9f
    ubfx    x1, x0, #20, #5             // CV:COND
    cmp     x1, #0x1e
    b.ne    9f
    mov     w2, #0xfc1e                 // Opc2, Opc1, CRn, CRm
    movk    w2, #0xf, lsl #16
    and     w1, w0, w2
    mov     w3, #0x0400                 // Opc2 2, Opc1 0, CRn 1, CRm 0
    movk    w3, #0x4, lsl #16
    cmp     w1, w3
    b.ne    9f
    mrs     x2, spsr_el2
    mov     w3, #0xfc00                 // IT[7:2]
    movk    w3, #0x0620, lsl #16        // SS, IT[1:0]
    tst     w2, w3
    b.ne    9f
    ubfx    x1, x0, #5, #5              // Rt
    cmp     x1, #8
    b.hs    9f
    stp     x4, x5, [sp, #32]
    stp     x6, x7, [sp, #48]
.if FAST_CHECK
    // Drain through the ordinary exit before overwriting an unchecked
    // record. No guest state or CPACR side effect has changed yet.
    mrs     x3, tpidr_el2
    ldr     x4, [x3]
    ldr     x5, [x3, #CPACR_CHECKED_OFFSET]
    sub     x4, x4, x5
    cmp     x4, #16
    b.lo    8f
    ldp     x4, x5, [sp, #32]
    ldp     x6, x7, [sp, #48]
    b       9f
8:
.endif
    // Accepted short path; all scratch registers below have been saved.
    // Preserve the syndrome and Rt until timing has used X0-X3.
    mov     x6, x0
    mov     x7, x1
    PERF_ENTER
    mov     x0, x6
    mov     x1, x7
    add     x1, sp, x1, lsl #3          // Rt's slot in the frame
.if FAST_CHECK
    ldr     x4, [x1]                    // the inputs, for the log
    mrs     x5, cpacr_el1
    mrs     x6, elr_el2
.endif
    tbnz    x0, #0, 1f                  // direction: 1 is a read
    ldr     w2, [x1]
    msr     cpacr_el1, x2
    b       2f
1:  mrs     x2, cpacr_el1
    ubfx    x3, x2, #20, #2             // cp10's field read back as cp11's
    orr     w2, w2, w3, lsl #22
    str     x2, [x1]
2:  mrs     x2, elr_el2
    add     w2, w2, #2
    tbz     x0, #25, 3f                 // IL: a 32-bit instruction
    add     w2, w2, #2
3:  msr     elr_el2, x2
.if FAST_CHECK
    mrs     x3, tpidr_el2               // this core's FastState
    ldr     x7, [x3]
    and     x7, x7, #15
    add     x3, x3, #8
    add     x3, x3, x7, lsl #6
    mrs     x7, spsr_el2
    stp     x0, x7, [x3]                // ESR, SPSR
    stp     x6, x2, [x3, #16]           // ELR before and after
    ldr     x7, [x1]
    stp     x4, x7, [x3, #32]           // Rt before and after
    mrs     x7, cpacr_el1
    stp     x5, x7, [x3, #48]           // CPACR before and after
.endif
    mrs     x2, tpidr_el2
    ldr     x3, [x2]
    add     x3, x3, #1
    str     x3, [x2]
    PERF_EXIT
    ldp     x0, x1, [sp]
    ldp     x2, x3, [sp, #16]
    ldp     x4, x5, [sp, #32]
    ldp     x6, x7, [sp, #48]
    add     sp, sp, #FRAME
    eret
9:  ldp     x2, x3, [sp, #16]
    mov     x1, #0
.endif

trap_common:
    stp     x2, x3, [sp, #16]
    stp     x4, x5, [sp, #32]
    stp     x6, x7, [sp, #48]
    stp     x8, x9, [sp, #64]
    stp     x10, x11, [sp, #80]
    stp     x12, x13, [sp, #96]
    stp     x14, x15, [sp, #112]
    stp     x16, x17, [sp, #128]
    stp     x18, x19, [sp, #144]
    stp     x20, x21, [sp, #160]
    stp     x22, x23, [sp, #176]
    stp     x24, x25, [sp, #192]
    stp     x26, x27, [sp, #208]
    stp     x28, x29, [sp, #224]
    str     x30, [sp, #240]
    mrs     x2, elr_el2
    mrs     x3, spsr_el2
    stp     x2, x3, [sp, #256]
    mov     x19, x1
    PERF_ENTER
    mov     x1, x19
    mov     x0, sp
    bl      hv_trap
.global guest_resume
guest_resume:
    PERF_EXIT
    ldp     x2, x3, [sp, #256]
    msr     elr_el2, x2
    msr     spsr_el2, x3
    ldp     x0, x1, [sp]
    ldp     x2, x3, [sp, #16]
    ldp     x4, x5, [sp, #32]
    ldp     x6, x7, [sp, #48]
    ldp     x8, x9, [sp, #64]
    ldp     x10, x11, [sp, #80]
    ldp     x12, x13, [sp, #96]
    ldp     x14, x15, [sp, #112]
    ldp     x16, x17, [sp, #128]
    ldp     x18, x19, [sp, #144]
    ldp     x20, x21, [sp, #160]
    ldp     x22, x23, [sp, #176]
    ldp     x24, x25, [sp, #192]
    ldp     x26, x27, [sp, #208]
    ldp     x28, x29, [sp, #224]
    ldr     x30, [sp, #240]
    add     sp, sp, #FRAME
    eret

// enter_guest(frame: *const Frame, stack_top: usize) -> !: the first entry. Copies the frame
// to where a trap would have left it and resumes it.
.global enter_guest
enter_guest:
    sub     sp, x1, #FRAME
    mov     x2, sp
    mov     x3, #(FRAME / 8)
1:  ldr     x4, [x0], #8
    str     x4, [x2], #8
    subs    x3, x3, #1
    b.ne    1b
    b       guest_resume
