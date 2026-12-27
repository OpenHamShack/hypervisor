# c674x

Dependency-free `no_std` encoding decoder for the C674x union of C64x+ and
C67x+ instructions. Numeric encoding facts come from TI
[SPRUFE8B](https://www.ti.com/lit/ug/sprufe8b/sprufe8b.pdf), July 2010:
individual instruction diagrams and appendices C–H. No disassembler,
simulator, driver, or GPL source was consulted or ported.

`decode32` identifies a full-width word. `decode16` requires the instruction's
fetch header. `Instruction::fields()` exposes encoded slices, including repeated
names for split constants. These are not normalized assembly operands. Each
form cites its manual page and compact layout. Aliases use the most-specific
matching pattern; form indices are not a stable identifier.

`FetchPacket` detects the eighth-word header and enumerates 2/4-byte slots.
`Stream::execute_packet` joins slots by the p-bit, skipping headers and crossing
fetch boundaries. A packet retains each slot's own header. Unknown instructions
retain framing but return an error for their identity. The eight-instruction
limit is reduced to seven when a header is involved. The decoder alone does not
validate functional-unit conflicts, all reserved operands, SPLOOP legality, or
branch-entry spanning restrictions. `branch()` separates the predicate and counted-branch test;
it reports intrinsic delay cycles after inserted NOPs.

`execute::Cpu` adds a bounded, allocation-free packet interpreter and PC/event
trace. `machine::Machine` supplies caller-owned C6745 RAM and a limited peripheral
model. The interpreter remains partial. IC902 flash and the shared opaque FPGA
configuration path are described in [the SPI follow-up](../../notes/c674x-spi.md).
The [foreground/command continuation](../../notes/c674x-next.md) resolves the
unary DP encodings with TI's assembler, adds signed long subtraction and
spec-bounded reciprocal seeds, and models caller-clocked McASP replies and
interrupt edges. See that note and its report for measured boot/command status
and the [earlier execution limits](../../notes/c674x-exec.md) for other subsets.
The [McASP0 continuation](../../notes/c674x-mcasp.md) adds a caller-supplied
FPGA sample/status peer and simultaneous receive slots. Its private acceptance
also requires recurring live status and repeated receive-block processing;
see the task report linked there for the measured result and remaining limits.

The byte-stream API reads little-endian code. `from_words` accepts architectural
words, with compact halves ordered low then high. No big-endian byte loader is
claimed. Full-width BNOP uses halfword displacement units inside a header-based
fetch packet (p.167); compact CALLP retains word units (F-19, pp.172–173).

The host example reads a release/AIS script without writing firmware. It uses
bounded LZSS and the AIS commands needed here, recognizes COFF initialization
records, and recursively follows entry/vectors and resolved calls/branches.
Its initial-memory constant propagation is an analysis aid, not execution:
mutable memory, load-result latency, software-pipelined loop iteration,
callee register effects, and all indirect dispatch are not modeled. Outputs
are addresses, aggregate coverage and behavior categories only. License-owned
ranges can be excluded with `--opaque=START:END`; any intersecting fetch packet
is left uninterpreted. Do not supply a licensed payload as a new root.

`call OWNER at SITE -> TARGET` distinguishes inferred calls from the existing
`edge SITE TARGET` control-flow edges. Ownership follows descent from each root
and changes at a call, including calls recognized through B3 continuation setup.
Shared branch blocks retain the referring owner; there is no nearest-address
function-boundary guess. Tail calls, register/load latency, and overlapping
delayed transfers still require manual review.

An explicit `--pointer-roots=START:END` adds distinct, aligned, loaded targets
from an initial-memory pointer range (hex addresses, exclusive end, at most
4096 words). This does not discover or authenticate a function table. Supply
only a range independently identified as code pointers. Its words are never
printed. An opaque source table is rejected; opaque targets stop at fetch
boundaries as usual. Arguments are collected before tables are inspected, so
exclusion order does not matter. See [the function map](../../notes/c674x-map.md)
for selected roots and the evidence behind their roles.

```sh
CARGO_BUILD_JOBS=16 cargo test -p c674x --all-targets --target x86_64-unknown-linux-gnu --offline
CARGO_BUILD_JOBS=16 cargo check -p c674x --lib --target aarch64-unknown-none-softfloat --offline
CARGO_BUILD_JOBS=16 cargo run -p c674x --example analyze7300 --target x86_64-unknown-linux-gnu --offline -- /path/to/7300_release.dat
```

The example's release reader checks extents, not MD5s; verify component seals
separately when authenticating inputs. Missing private inputs skip only the
private smoke test; `C674X_PRIVATE_RELEASE` overrides its input path. All other
tests use synthetic encodings. See [the analysis notes](../../notes/c674x.md)
for the measured denominator and unresolved firmware encodings.

The opt-in private boot test is intentionally stricter than the loading smoke
check: a missing input, unsupported instruction/device, or cycle-budget expiry
fails it. It requires 128 visits to the foreground polling load and a complete
matching FPGA configuration. It loads AIS sections only; the guest executes its
own COFF initialization. Flash content, including DSP Data and FPGA configuration,
comes from the release in memory; no extracted image is written to disk.

```sh
CARGO_BUILD_JOBS=16 cargo test -p c674x --release --all-targets --target x86_64-unknown-linux-gnu --offline -- --include-ignored --nocapture
CARGO_BUILD_JOBS=16 cargo run -p c674x --release --example boot7300 --target x86_64-unknown-linux-gnu --offline -- /path/to/7300_release.dat --cycles=150000000
```

`--commands` boots to the foreground target, then sends read-only main-CPU
identity queries through the guest's McASP1 ISR and queue, and clocks its reply
buffers through EDMA. The acceptance test requires five replies matching tags
read from the private release in memory, after discarding the first two read
frames per query. It tests the DSP transport boundary; no ARM CPU or serial bit
clock runs. The harness also clocks McASP0 silence/status through guest EDMA and requires
repeated receive-block processing and returns. This does not establish audio
quality, analog behavior or cycle-exact board timing.

The default target is `0x11812688`, the actual EDMA polling load; the function
prologue runs once. The bounded budget includes the software-clocked FPGA
configuration transfer. `--until=HEX` selects another PC (three visits for an
alternate target).
`--commands` cannot be combined with an alternate polling target.
`--opaque=START:END` excludes a licensed range from instruction, data and DMA
access, including aliases. Input bytes stay in memory; the runner never writes
an extracted image or opcode/register dump. The default trace keeps 64 entries.

The [IRQ/steady-run continuation](../../notes/c674x-irq.md) implements maskable
interrupt draining and restart for the supported unconditional SPLOOP/SPLOOPD
subset. ISR loop use and nested interrupts rely on guest saves/restores of
IRP, ITSR, ILC, RILC and CSR; no host context stack or guest patch is used.
Conditional loop reload and SPLOOPW remain unsupported.

`--seconds=N --core-hz=HZ` extends the private command acceptance with sustained
96 kHz two-slot input and a comparison against `ic7300::dsp_audio::Audio`.
The core frequency is an explicit caller assumption, not a measured board clock.
The default budget includes boot plus the requested interval. For example, the
previous harness's functional 2048-cycle slot cadence is expressed as:

```sh
CARGO_BUILD_JOBS=16 cargo run -p c674x --release --example boot7300 --target x86_64-unknown-linux-gnu --offline -- path/to/your-ic7300-firmware.dat --seconds=10 --core-hz=393216000
```

The model's deterministic 1 kHz, quarter-scale tone (noise disabled) supplies
the exact FPGA input words. CPU input lanes are silent. The interval begins at
a frame boundary after the existing five identity checks. Every measured second
must complete processing; slot/frame counts are checked. The runner reports
per-lane nonzero counts, peak, RMS and unaligned error against the corresponding
model audio-scope slot, retaining cold-boot controls. These metrics do not assign
physical serializers to codec/DX_REC/DX_FMT or establish demodulator equivalence.
The RF band scope belongs to a separate FPGA endpoint. Output words, firmware
images and tables are never saved.
The IC-7300 [SPEECH continuation](../../notes/ic7300-speech.md) boots the same
unmodified program, then supplies receive-only speech commands through McASP1.
`ic7300`'s opt-in `private_speech` tests compare a short native decoder window
with the behavioral decoder and check every private phrase directory slot.
All PCM remains in memory. This verifies native decoding and an 8 kHz cadence;
it does not certify the post-mix output filters, final DAC lane, or Pi audio.
