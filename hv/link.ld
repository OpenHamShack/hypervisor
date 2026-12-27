/* zboot loads at 0x80000, enters EL2 with MMU off. Standalone image v2:
 *   0x00080000..0x01080000  code/rodata/data, at most 16 MiB
 *   ALIGN(__image_end,4096) payload header + up to 16 MiB of boot flash,
 *                          then extra records; the file ends at STOP
 *   0x03000000             .bss, page tables, stacks (NOLOAD)
 *   0x08000000             guest RAM backing (10 MiB)
 *   0x0a000000             guest flash backing (up to 16 MiB)
 *
 * No 16 MiB padding: pack_image.py patches the descriptor in .text.boot
 * (image +8: IHVIMG02, +16: code length, +20: payload offset, +24: file
 * length, +28: kind). Only the next 4 KiB boundary is padded. Header
 * magics IHF2/IHZ2 reject the old fixed 0x180000 layout. notes/payload.md
 * specifies this format. All loaded bytes must end before BSS; all
 * zero-initialised state must stay below host::memmap::GUEST_RAM.
 */
ENTRY(_start)
CODE_END = 0x1080000;
BSS = 0x3000000;
SECTIONS
{
    . = 0x80000;
    .text : { KEEP(*(.text.boot)) *(.text .text.*) }
    .rodata : ALIGN(16) { *(.rodata .rodata.*) }
    .data : ALIGN(16) { *(.data .data.*) }
    __image_end = .;
    ASSERT(__image_end <= CODE_END, "the code exceeds its 16 MiB slot")
    . = BSS;
    .bss (NOLOAD) : ALIGN(4096) {
        __bss_start = .;
        *(.bss .bss.*) *(COMMON)
        . = ALIGN(16);
        __bss_end = .;
    }
    /* 16 MB: the radio's Board is built once on this stack before it is
     * moved into its static, and the OpenVG model alone is 330 KB; a few
     * copies of it in flight overflowed the 256 KB this used to be. Then
     * 4 MB did too (23 Nov 2026): the IC-705's Board::new reached about
     * 4.9 MB, and as the stack grows down into .bss its first victim
     * was the EL2 page tables - a level-1 translation fault at the next
     * new page touched (fwup's SD card at 0x16000000), on the board only
     * from the card's picker by chance of what was in the TLB. Nothing
     * catches an overflow here, so the margin is generous: .bss and the
     * stack may use everything up to the guest's RAM (the ASSERT). */
    .stack (NOLOAD) : ALIGN(4096) {
        __stack_bottom = .;
        . += 0x1000000;
        __stack_top = .;
    }
    ASSERT(__bss_end <= 0x8000000, ".bss has grown into the guest RAM")
    ASSERT(__stack_top <= 0x7fe0000, "the stack has grown into crash retention")
    .crash_retained 0x7fe0000 (NOLOAD) : ALIGN(64) { KEEP(*(.crash_retained)) }
    ASSERT(. <= 0x8000000, "crash retention has grown into guest RAM")
    /DISCARD/ : { *(.comment) *(.eh_frame*) }
}
