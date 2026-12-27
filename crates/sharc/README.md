# sharc

Allocation-free `#![no_std]` encoding decoder for the fourth-generation SHARC
core, including ADSP-21478. No dependencies. It also provides a partial
functional interpreter; private IC-705 boot is currently blocked before the
foreground loop. It is not an assembler-compatible disassembly printer.

`decode(bytes, Mode, ByteOrder)` accepts one ISA word or a VISA instruction
window. ISA byte order covers the whole six-byte word. VISA byte order covers
each successive short word; the first short word supplies instruction bits
47–32. `decode_word` takes that already normalized 48-bit window. Bus bit order
and loader packing are deliberately outside the instruction API.

The decoder identifies all reference types 1–22 and 25 (23/24 are unassigned),
including the 32-bit forms 1b–5b, 7b, 9b, 15b–17b and 16-bit forms 2c, 3c,
11c, 21c, 22c, 25c. Type 10 is ISA-only; its VISA opcode space contains short
compute instructions. Type 6 includes both the shift-only and memory-move
variants. No SHARC+ double-precision or newer core extensions are enabled.

`Instruction::flow` describes branches, calls, returns, delay slots and loop
endpoints. Relative targets are based on the branch PC, in PC units: normal
words in ISA, short words in VISA. Delays count **instructions**, not bytes or
short words. `computation` decomposes full, short and immediate compute fields,
including ALU, multiply, shift, dual ALU and parallel multiply/ALU forms.
Operation selectors/modifier bits remain encoded. `memory_accesses` reports
explicit PEx transfers, including parallel DM/PM moves and signed offsets.
Other operand fields are accessible using the reference's bit numbering.

This decoder does not validate every reserved operand, arithmetic opcode or
resource conflict. It does not evaluate conditions, SIMD companion transfers,
register-bank selection, circular addressing, memory aliases, pipeline effects
or floating-point results. Execution is provided separately by `execute`, with
the limits below.
The typed memory API excludes implicit compiler frame operations; these remain
described by the instruction format and raw fields.

`boot::Blocks` walks already normalized loader records without allocation. It
handles initialized and zero sections, even-count padding, and the special
FINAL_INIT header/vector payload. Multiprocessor-selection records are rejected
explicitly. The caller supplies the initial kernel boundary and the part's
vector placement. Firmware wrappers and flash offsets are not built into it.

## Sources and provenance

Written independently from ADI publications, retrieved 25 November 2026:

- [SHARC Processor Programming Reference, revision 2.4, April 2013](https://www.analog.com/media/en/dsp-documentation/processor-manuals/ADSP-2136x_2137x_214xx_pgr_rev2.4.pdf),
  chapters 9, 10, 12, appendix B.
- [VisualDSP++ 5.0 Loader and Utilities Manual, revision 2.5](https://www.analog.com/media/en/dsp-documentation/software-manuals/50_ldr_mn_rev_2.5.pdf),
  section 6, especially tables 6-14 through 6-17 and FINAL_INIT restoration.
- [SHARC+ Core Programming Reference, revision 1.5](https://www.analog.com/media/en/dsp-documentation/processor-manuals/sc58x-2158x-prm.pdf),
  legacy-format diagrams in chapter 14, used to distinguish type 6's two
  encodings; its additional instructions are outside this crate's scope.

No third-party decoder/engine source was consulted. Tests use synthetic field
combinations, not firmware bytes, listings, constants, coefficient tables or
vendor tool output. Manuals are linked, not redistributed.

## Host checks

```sh
CARGO_BUILD_JOBS=16 cargo test -p sharc --all-targets \
  --target x86_64-unknown-linux-gnu --offline -j16
```

The host-only `analyze` example loads a user-selected normalized loader stream
or a bit-reversed stream inside a larger file. It traverses the final reset and
interrupt vectors, follows direct branches and calls, and recognizes compiler
frame calls as an explicitly inferred class. It preserves loader zero fills,
checks overlapping decodes and follows two variable-length delay instructions.
It stops at unresolved indirect transfers, unloaded addresses and opaque
ranges; it never scans arbitrary data looking for executable opcodes. `--root`
adds an independently established entry, and `--opaque START:END` excludes a
licensed or otherwise uninterpreted region before any payload decode.

`--table-roots DM_START:COUNT` adds targets from an explicitly selected,
initialized 32-bit DM pointer table. The caller must first establish the
table's use and bounds; there is no automatic pointer scan, memory alias
guessing or claim that a table entry is a function rather than a switch case.
Missing data, address overflow and targets outside loaded, non-opaque program
storage are errors. Table contents are never printed. `--references` reports
immediate loads pointing into program storage as **candidates**, without
following them. Data addresses can also reference program storage.

`--graph` reports address-only caller/callee/site edges from per-entry CFG
walks, distinguishing architectural calls, inferred compiler frame calls,
direct tails to known entries and unresolved indirect transfers. It preserves
continuations for delayed indirect jumps that save a frame and the precise
continuation literal. It does not resolve arbitrary register/table dispatch,
and indirect returns remain unresolved. Explicit roots and table roots are
graph boundaries; shared code can appear under more than one entry. See
`notes/sharc-map.md` for the evidence supporting the IC-705 roots and stages.

Its output contains aggregate coverage, function/call-site addresses and direct
IOP read/write addresses. There is no disassembly, coefficient or byte-dump
output mode, and no firmware export. Coverage is against **candidate loaded
program storage**, which also contains constants and alignment; it is not a
claim to have found every function. See `notes/sharc.md` for the private-input
run and remaining control-flow limits.

## Functional execution (partial stage 2)

`execute::Core::step(&mut impl Bus)` retires ISA/VISA instructions without
allocation. It retains two processing elements, primary/alternate data and
DAG banks, 40-bit data registers, 80-bit accumulators, circular pre/post
modification, six hardware loop entries, 30 PC entries and 15 status entries.
It implements fixed/float ALU, multiply/accumulate, shifter/field operations,
short compute, multifunction forms, register/memory transfers, compiler
frames, two decoded delay instructions, IDLE and nested interrupt entry/RTI.
MODE1 bank/SIMD changes have one instruction of effect latency. Parallel
loads and stores use pre-compute operands; loads retire after computation.

`machine::Machine` borrows `RAM_SHORTS` u16s and `IOP_WORDS` u32s from its
caller. It aliases the ADSP-21478's short/normal/48-bit/64-bit SRAM views,
fetches self-modifying code without a host instruction cache, loads ADI
records and restores FINAL_INIT's saved SPI vector. Boot begins at the
**final loader handoff**: initial SPI boot DMA and the external loader kernel
are not interpreted. No firmware file, path, flash wrapper or board command is
part of the library.

SPORT DMA advances only on explicit `sport_word` requests from an external
clock/frame source. It applies internal-index aliases, modifier/count updates,
TCB chaining and completion interrupts, and returns outgoing serial words to
the caller. It does not key or connect to a transmitter. IRQ events use
**vector slot numbers**, translated into IRPTL or LIRPTL latch/mask positions
by the core. The core timer advances with functional retirement ticks.

This is a scaffold, not a complete or cycle-accurate radio DSP. RECIPS/RSQRTS
handle documented exceptional inputs directly, including signed zeros,
denormals, NaNs, infinities, the reciprocal exponent cutoff and instruction
specific ASTAT/STKY effects. Normal inputs needing a ROM lookup still fault
with `MissingSeedRom`: ADI PRM rev. 2.4, 11-41..44 gives indexing and accuracy
but no ROM entries or exact generation rule. Accuracy alone cannot authorize
a replacement: synthetic refinement counterexamples and an opt-in replay of the
reached firmware helper show seed sensitivity, including returned binary32 bits.
See [the seed investigation](../../notes/sharc-seeds.md) for primary references,
integer accuracy bounds, reproduction and the limits of that evidence.
Bit-reversed DAG operations, unimplemented
compute selectors and SPORT packing/companding also fault. Floating arithmetic
uses host binary64 intermediates rounded to SHARC register formats; exhaustive
40-bit rounding/exception conformance is unproven. Loop termination is modeled
at retirement, without the real pipeline's early condition sampling. IOP
storage retains configuration writes; SPI/TWI/PLL, peripheral timers, SRU pin
routing and arbitrary PICR remapping are not functional devices. SPORT events
currently use the documented default routing. Faulting instructions may have
changed core or bus state: stop on fault, rather than attempting to resume.

Synthetic tests cover each implemented instruction-format family, compute
units, register banks, independent SIMD conditions, mixed-width delays, loops,
interrupts, SRAM aliases, self-modification and request-driven SPORT chaining.
Seed special-case tests check both precision boundaries, input flushing,
unused operands, sign/invalid precedence and sticky flag preservation against
the manual. They do not establish normal seed ROM contents or exact seeds.
Three additional unit tests check admissible reciprocal intervals over all
ROM buckets and seed-sensitive public division/inverse-square-root examples.
The private sensitivity unit test uses hypothetical seeds only inside tests;
it does not enable normal seed execution or claim a successful firmware boot.
The opt-in private tests separately verify the ordered reset/runtime/application/
board path through the first normal-input RECIPS, and require three subsequent
foreground-loop entries. The prefix test passes; the foreground acceptance test
still fails at `0x1243dc` with `MissingSeedRom`. A passing prefix is not a
successful boot or a command exchange:

```sh
CARGO_BUILD_JOBS=16 CARGO_PROFILE_TEST_OPT_LEVEL=2 \
SHARC_PRIVATE_IMAGE=/path/to/private/decoded/fpga-flash.bin \
cargo test -p sharc --test private_boot --target x86_64-unknown-linux-gnu \
  --offline -j16 -- --ignored --nocapture
```

They read only the IF-DSP loader slice and report addresses/counts, never
instruction words or operands. They do not interpret the separate DV/vocoder
images. Current execution evidence and the blocking instruction are recorded
in [the execution note](../../notes/sharc-execution.md).

Alternatively, prepare the complete ARM-clocked SPI boot transfer before the
test build and set `SHARC_PRIVATE_BOOT_STREAM` instead of `SHARC_PRIVATE_IMAGE`:

```sh
python3 tools/ic705_sharc_boot.py --flash /path/to/private/fpga-flash.bin
SHARC_PRIVATE_BOOT_STREAM="$PWD/private/out/ic705-if-boot.ldr" \
  CARGO_BUILD_JOBS=16 CARGO_PROFILE_TEST_OPT_LEVEL=2 \
  cargo test -p sharc --test private_boot --target x86_64-unknown-linux-gnu \
  --offline -j16 -- --ignored --nocapture
```

The full stream reproduces the same RECIPS stop. `MissingSeedRom` names the
instruction's internal arithmetic lookup, independent of boot SRAM contents;
see [the ARM loader audit](../../notes/ic705-seed-boot.md). Supplying a boot
kernel cannot provide those arithmetic entries.
