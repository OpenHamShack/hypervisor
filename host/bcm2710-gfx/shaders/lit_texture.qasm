# Fragment shader: one texel, nearest or bilinear as the texture's P1 word
# says, times the vertex light, opaque, with its Z. Three varyings: s, t
# (0..1 across the texture) and light (0..1). Uniforms: the texture's P0
# and P1, read by the TMU itself when s is written.
#
# The sibling kernel's opaque.qasm (libs/engine/src/render, the shader its GL
# worlds draw with on the board) without its fog and its see-through
# discard: the radio has neither. Varyings are perspective-corrected by
# multiplying by W (ra15) and adding C (r5), as every shader there does.
# Two-threaded: the texture wait is the last thread switch (lthrsw).
    nop ; fmul r0, vary, ra15
    fadd r0, r0, r5
    nop ; fmul r1, vary, ra15
    fadd r1, r1, r5
    nop ; fmul r2, vary, ra15
    fadd r2, r2, r5
    nop ; mov ra0.8888, r2          # the light, packed for a byte multiply
    mov tmu0_t, r1
    mov tmu0_s, r0 ; nop ; lthrsw
    nop
    nop
    nop ; nop ; ldtmu0
    nop ; v8muld r0, r4, ra0
    ldi r2, 0xff000000              # opaque, whatever the texel's alpha
    or r0, r0, r2
    sbwait
    mov tlb_z, rb15
    mov tlb_colour_all, r0 ; nop ; thrend
    nop
    sbdone
