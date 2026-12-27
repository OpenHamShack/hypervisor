// Entry from zboot: core 0, EL2, MMU and caches off, image at 0x80000.
// Set up a stack, clear .bss, install the EL2 vectors and call hv_main
// with the exception level we were started at (it refuses anything but
// EL2 - the hypervisor cannot exist below it).

.section .text.boot
.global _start
_start:
    b       boot_entry
    .word   {netboot_marker}       // baked no-card-write policy
    .ascii  "IHVIMG02"
    .word   __image_end - _start
    .word   0                       // payload offset, patched by packers
    .word   0                       // file length, patched by packers
    .word   0                       // kind: 1 flash, 2 installer, 3 standby
boot_entry:
    mrs     x0, mpidr_el1
    and     x0, x0, #3
    cbz     x0, 1f
    // The QEMU OHS transport releases secondary CPUs here from its ROM
    // spin table. MTTCG treats WFE as a yield,
    // so its parked CPUs spin and contend on every UART MMIO access.
    // The headless OHS profile starts no secondary services; WFI really
    // sleeps those CPUs. Keep the physical Pi's firmware entry unchanged.
.if {qemu_ohs_park}
    msr     daifset, #0xf
0:  wfi
    b       0b
.else
0:  wfe                         // the firmware only starts core 0 here
    b       0b
.endif

1:  msr     daifset, #0xf
    ldr     x0, =__stack_top
    mov     sp, x0
    ldr     x0, =__bss_start
    ldr     x1, =__bss_end
2:  cmp     x0, x1
    b.hs    3f
    stp     xzr, xzr, [x0], #16
    b       2b
3:  mrs     x0, CurrentEL
    lsr     x0, x0, #2
    cmp     x0, #2
    b.ne    4f
    ldr     x1, =el2_vectors
    msr     vbar_el2, x1
    isb
4:  bl      hv_main
5:  wfe
    b       5b
