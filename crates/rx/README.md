# RX610 / RX210 interpreter

Original MIT Rust, `no_std`, no dependencies, no unsafe code and no allocation
in decoding, stepping, cache invalidation or execution. This is an initial
functional core; **job 1 performance is not accepted**: the Pi throughput
target remains open. Job 2 now validates private E8 application boot on the
[RX610 board](../../radios/id5100/README.md), including sustained execution.

## Specification and provenance

Only these specifications were used for the CPU implementation:

* [Renesas RX Family RXv1 ISA Software Manual, R01US0032EJ0130, Rev.1.30,
  26 December 2019](https://www.renesas.com/en/document/mas/rx-family-rxv1-instruction-set-architecture-users-manual-software-rev130?r=1054351):
  chapter 1 registers/FPSW/ACC, chapter 2 addressing, chapter 3 operation and
  flag descriptions, chapter 4 bit encodings, chapter 5 exceptions.
* [Renesas RX610 Hardware Manual, R01UH0032EJ0120, Rev.1.20,
  20 February 2013](https://www.renesas.com/en/document/mah/rx610-group-users-manual-hardware-rev120?r=1054406):
  chapter 2 CPU, particularly 2.2 registers and 2.5 endian/access lanes;
  chapter 10 ICU for the board-facing interrupt contract.

The supplied MIT `ref/docs_radios_id5100-emulator.md` and
`ref/machines_id5100_hw_id5100.c` establish board addresses and clock context.
No QEMU CPU source, big-endian patch, other instruction engine, assembler,
disassembler or driver source was opened or ported. QEMU was not built or run.
Downloaded specification copies and extracted text are private working files.
The only differential test uses the host's IEEE binary32 arithmetic on invented
finite normal inputs. No firmware bytes, executable excerpts, hashes of
firmware, or firmware-derived test programs are included.

`decode.rs` transcribes fields directly from chapter 4. `execute.rs` implements
the chapter 3 operations; `float.rs` uses integer significands with guard,
rounding and sticky bits, retaining guest FPSW rounding independently of host
FPU state. NaN payload selection, denormal input flush/trap, underflow flush,
conversion saturation, causes, sticky flags and enabled exception cancellation
are represented explicitly.

### Cores: RX610 and RX210

`Cpu::new()` is the RX610 core this crate was first written for;
`Cpu::with_core(Core::RX210)` is the IC-7610 Front CPU's (radios/ic7610,
`notes/ic7610-front-cpu.md`). The RX210 differences come only from
[Renesas RX210 Group Hardware Manual, R01UH0037EJ0150, Rev.1.50, October
2013](https://www.renesas.com/en/document/mah/rx210-group-users-manual-hardware-rev150)
chapter 2: eight control registers and no FPSW or FPU (so FADD..ROUND are
undefined-instruction exceptions and MVFC FPSW reads zero), four IPL bits
with NMI and the fast interrupt at level 15, and MVTIPL implemented as a
privileged instruction. Data endianness is the Bus's `LITTLE_ENDIAN`; with
it set, fetch uses plain byte addresses (no lane swap) and widths, vectors
and stack frames are little endian. tests/rx210.rs covers each difference
with invented programs.

RX610-specific differences from generic RXv1 are intentional: IPL is three
bits, fast IRQ priority is 7, and MVTIPL generates undefined-instruction because
RX610 does not implement it. MOVU and MVFC share MOV's semantic operation;
BCnd and BRA share Branch. The integer/control, bit, eight floating-point,
nine DSP and eight repeat/string families have execution paths. This is not
exhaustive certification of every encoding/operand combination: reserved
combinations are checked in several important groups, but validation is not
complete. Unsupported/reserved opcodes do not become NOPs.

## Big-endian fetch derivation

The hardware manual 2.5 says instruction order is always little endian, while
data arrangement is selected by the MDE pin. Its 32-bit access lane tables
(2.1–2.4), 8-bit access lane tables (2.9–2.12), and data arrangement figure 2.7
show that the same longword's low-byte instruction lane corresponds to the
highest byte address when the backing bytes represent big-endian data. Thus,
for a physical-address byte Bus, logical instruction byte `i` is fetched at
`(PC.wrapping_add(i)) ^ 3`. This is a per-byte fetch transform; it is not a
whole-image reversal and is not a change to the architectural PC.

For example, invented logical bytes `FB 12 78 56 34 12` at aligned PC 0x100
occupy physical bytes `56 78 12 FB 00 00 12 34` at 0x100..0x107 (zero padding).
The immediate is still decoded as 0x12345678. Software manual figure 4.1,
page 167, separately specifies immediate/displacement bytes least significant
first. Apply the fetch transform first, then that instruction encoding. Do
not read immediates through the big-endian data read32 method.

Data read16/read32, stores, reset and exception vector fetches, and stack
frames use ordinary big-endian byte order, without XOR. I/O registers retain
their documented physical addresses regardless of MDE (hardware 2.5.2).
Tests cover an unaligned reset twice, an immediate straddling a longword and
4 KiB boundary, non-speculative fetch, unaligned data, big-endian stores,
string stores, and IRQ PC/PSW stacking followed by RTE.

## Board interface

Implement Bus with physical byte addresses. Default width methods compose
big-endian bytes; override all MMIO widths so a 16/32-bit peripheral access
happens exactly once. peek8 is required and side-effect-free; peek16/peek32
and the decoder only use peeks. Non-executable/unmapped fetches may return
None, producing a Fetch fault without touching guest registers or PC.

Create Cpu, map the original flash, call reset(bus), and set four physical
CodeRange slots. Default ranges conservatively cover the entire address
space. Executable ranges should cover complete aligned longwords, including
fetch lanes and instructions crossing boundaries. An unused range is EMPTY.

The cache is direct-mapped by PC and compares the full PC and generation.
Writes intersecting any code range advance the generation in O(1),
conservatively invalidating every decoded entry. Wrap clears tags. CPU stores,
stack pushes and string stores all use this path. Board DMA, debugger writes,
flash replacement and any bus writes made outside the CPU must call
invalidate(addr, length), or flush_cache. Use actual executable RAM ranges:
registering all RAM as code invalidates the cache on every stack/data write.
There is no mutable instruction prefetch state to save across an interrupt.
Cpu<1024> occupies 41,136 bytes in the measured host build; cache size is a
const generic. CACHE=0 returns InvalidCacheSize. The board owns CPU allocation.

Call step, advance peripherals by its cycle count, then pass the winning ICU
request to interrupt(Some(Interrupt { vector, level, fast })). Levels 1..7 are
accepted only with PSW.I set and above current IPL; fast requests must be level
7. interrupt(None) cancels a deasserted request. Event::Interrupt is the
acknowledgement; the board clears its own IR bit and re-arbitrates. nmi latches
an edge and wins over IRQ. reset is an explicit immediate operation.

Synchronous exceptions can be injected with exception(bus, kind). Undefined,
privileged and FP exceptions from instructions save the faulting PC; BRK/INT
save the next PC. Ordinary IRQ/NMI frames use ISP and preserve the previous
stack selection; fast IRQ uses BPC/BPSW and FINTV. RTE/RTFI restore user mode
and its USP. FPSW is not automatically stacked. Strings perform one element
per step, leave PC on the string instruction while work remains, and expose
StringIteration, allowing IRQ/NMI between elements. No hidden continuation
state prevents RTE from resuming according to the architectural registers.

The public r array includes the active R0. Use set_psw/set_isp/set_usp to
change banking. Other architecturally undefined reset registers are set to
zero for determinism. Undefined DIV destination results are retained. ACC
clobbers permitted by non-DSP multiplies/RMPA are deterministic but must not
be relied on by a board or guest. No pipeline, MPU, DTC or DMAC is modeled.
Bus data errors are board-owned; the current infallible data Bus does not
implement precise mid-instruction fault rollback. Fetch faults are explicit.

## Cycle approximation

Cycles are ICLK ticks; the ID-5100 supplies 49,152,000 ticks per second.
This is a scheduling approximation, not the hardware pipeline timing table:

| Operation | Ticks |
| --- | ---: |
| Integer, bit, register move, untaken branch | 1 |
| Memory operand | add 1 per operand |
| Taken BRA/BCnd/JMP | 2 |
| JSR/BSR, RTS | 3 |
| PUSH/POP/control stack | 2, plus explicit source-memory cost for PUSH |
| PUSHM/POPM | 1 + register count |
| RTSD | 3 + register count, if present |
| Extended multiply, DSP multiply/MAC | 2, plus memory-operand cost for extended multiply |
| DIV/DIVU/FDIV | 16 |
| Other FP | 4 |
| String/repeat element (including zero-count completion) | 3; RMPA 4 |
| Normal exception/IRQ/RTE | 6 |
| Fast IRQ/RTFI | 3 |
| WAIT entry/idle step | 1 |

StringIteration steps consume ticks but only the final step retires the
instruction. IRQ entry and Waiting events do not increment retired. run(bus,
budget) may overshoot by one instruction. It consumes idle WAIT time in one
operation; a board using run must bound slices by its next peripheral event
and update ICU between slices. step is the precise integration point. Bus
wait states, flash stalls, branch prediction and instruction prefetch are not
modeled. Timer correctness must not depend on instruction count as elapsed
time.

## Validation and performance

Run from the workspace, with CARGO_BUILD_JOBS at most 16:

```
cargo check --offline --target x86_64-unknown-linux-gnu -p rx
cargo test --offline --target x86_64-unknown-linux-gnu -p rx
cargo build --offline --release --target aarch64-unknown-none -p rx
cargo run --offline --release --target x86_64-unknown-linux-gnu -p rx --example bench -- 20
cargo test --offline --release --target x86_64-unknown-linux-gnu -p id5100 --test private_e8 -- --ignored --nocapture
```

92 public tests passed (78 instruction/interface, 9 FP, 5 string). These
include 65,536 first-two-byte decoder combinations and 20,000 generated
operand pairs with four normal-result FP comparisons. A release aarch64
bare-metal library build passed. No Pi, full hv build, hardware, transmission
or QEMU validation was performed.

The job-1 private stub test has been replaced by the board-owned private
regression in radios/id5100. The old stub stopped at WAIT without a timer;
requiring a CMT write was also inappropriate for this E8 boot, which runs
TPU6/7/11. The board regression requires original reset, both accepted DSP
versions, normal screen state delivered through SCI1, continuing idle and
at least five million retired instructions. CMT timing is tested separately
with invented traffic. No CPU-PC-specific shortcuts or forced flags are used.
See notes/id5100.md for job-2 measurements; the historical CPU microbenchmark
below is unchanged.

On this Intel Xeon Gold 6148 (2.40 GHz nominal, turbo active), Rust 1.98.1,
workspace release/LTO, 20 million warm-cache instructions per workload:

| Workload | Host MIPS | Approx guest ticks/insn | Host guest-tick rate |
| --- | ---: | ---: | ---: |
| Integer ALU/rotate/branch | 19.634 | 1.20 | 23.561 MHz |
| Longword load/add/store/branch | 18.740 | 1.75 | 32.795 MHz |

A frequency-only estimate at equal cycles per instruction for a 1.5 GHz A72
is 12.27/11.71 MIPS using the nominal 2.4 GHz host clock. Assuming the A72
needs twice the host cycles gives 6.14/5.86 MIPS. Turbo and microarchitecture
make both estimates uncertain; these are not Pi measurements. Even the
optimistic estimates miss the required 98.304 million guest ticks/s (2x
49.152 MHz). **Performance acceptance fails.** Profiling and a more compact
cached execution path or block interpreter are required before Pi integration
can be accepted. The benchmark is synthetic, includes step bookkeeping, and
does not predict how much real firmware time is spent asleep.
