#!/usr/bin/env python3
"""Boot the stock IC-7300 flat flash on a Unicorn Cortex-A9 + the production
Rust Board (radios/ic7300/examples/firmware_host.rs), desktop-reproducible
with no QEMU and no Pi. Mirrors radios/ic7610/tests/boot_main.py's shared
design (ctypes-shared RAM/flash so DMA and the CPU see one memory), trimmed
to the IC-7300's single CPU: no Front/SUB split, no CS1/CS2 glue.

No firmware decoding, PC skips or code patches. The firmware image and
EEPROM are Icom's private bytes and stay under private/, never read here
as anything but opaque memory contents - the flash is mapped exactly as
captured, including its erased A/B slot marker (see the slot-selection note
near the end of this docstring).

The earlier "RAM-resident unpack loop runs away" failure here was NOT a
CPU/core-state fidelity gap: it was this harness feeding the loader the
wrong A/B selector. The RZ/A1H boot loader reads a 16-byte slot marker at
0x7f0000 and, only when it equals the loader's identity tag, boots the
update bank (slot B, flash 0x400000); otherwise it boots the factory bank
(slot A, flash 0x010000). private/FLASH.bin's capture has slot B fully
erased and the marker fully erased - internally consistent: an unused
update bank, so the loader runs slot A, where the real v1.42 MAIN lives
(length word 0x390b18 at 0x010000, fw_image.py's own lzss() decodes
0x010004..0x1a9569 to exactly 3,738,392 bytes, SHA-256 4686728c...). A
previous version of this file "restored" the erased marker to the identity
tag, believing it a capture gap; that flipped the loader to the erased
slot B, so its LZSS source was all-0xFF with a 0xffffffff length word and
the decode never terminated - it overran RAM and took a data abort. The
marker is left as captured; the capture is right.

STATUS (2026-12-26): with the slot fix the loader decodes slot A, MAIN
runs, the RTX kernel starts, and the boot reaches the first landmark,
os_tick_init / OSTM0 started (0x200b93d8), at ~7.69 s guest.

A second bug, now fixed here, kept it from going further: the RTX 1 ms
tick (OSTM0, GIC IRQ 134) was never delivered because this harness
delivered IRQs off a stale snapshot of the GIC line (see the live-line
note in `block`). RTX enters its scheduler through SGI0, whose handler
runs with interrupts re-enabled; the stale snapshot injected a storm of
spurious (1023) interrupts into that handler so it never returned to EOI
its own SGI. With SGI0 stuck active at priority 0xf0, the equal-priority
OSTM0 tick could never preempt it, so the kernel never ticked. Delivering
on the live line clears the storm: SGI0 completes, the tick runs (IRQ 134
is acknowledged ~1 ms after os_tick_init and every millisecond after), and
RTX schedules normally.

A third bug then took the firmware into its fatal spin (0x200b9634) at
~8.18 s: when the tick IRQ landed in a leaf register helper's first
instruction, the harness returned PAST the interrupted block instead of to
it (pc + size vs pc + 4), so the helper's `push {r4, lr}` was skipped while
its `pop {r4, pc}` still ran, returning through a garbage address. The IRQ
must resume AT the interrupted instruction (see the pc + 4 note in
`block`): the block hook fires, and this stop lands, before the block runs.

With those three fixed the boot runs to completion: os_tick_init,
front-panel and DSP handshakes, the OpenVG graphics stack, cold_boot_hw_init
returning, and main_idle_loop - all six v1.42 landmarks, last at ~32 s
guest. firmware_boot.rs is GREEN against private/FLASH.bin, and
--screenshot renders the GR2 plane at the operating panel for comparison
against the board-lcd captures.
"""
import argparse
import ctypes as C
import hashlib
import json
import mmap
import os
from pathlib import Path
import subprocess
import sys
import time

REPO = Path(__file__).resolve().parents[3]
# The RZ/A1H map (crates/rza1/src/map.rs), shared with the IC-7610: FLASH0_BASE,
# RAM_BASE and the three peripheral-cluster windows below are chip facts, not
# IC-7300 choices, and the real hv hypervisor traps the same addresses.
RAM_BASE = 0x2000_0000
RAM_BYTES = 10 << 20
FLASH_BASE = 0x1800_0000
FLASH_BYTES = 8 << 20
# crates/rza1/src/map.rs: area() decodes the whole 0x1800_0000..=0x1bff_ffff
# span (bit 26 clear) as SPI channel 0 - a 64 MiB window - not just the 8 MiB
# EN25Q64 actually wired to it. A chip with fewer address pins than the
# window simply ignores the high bits CS leaves don't-care, so real silicon
# mirrors its 8 MiB every 8 MiB across the window; it never faults. Unicorn's
# flat memory map has no such "fewer pins than decoded" concept, so the CPU
# fetch/load path (which bypasses the Board - ordinary XIP reads are not
# MMIO) gets that mirroring built by hand below, matching the silicon: any
# XIP read with address bit[26] clear returns flash[addr & 0x7fffff],
# wherever in the 64 MiB window it lands.
FLASH_XIP_WINDOW = 1 << 26
# The loader's A/B slot marker is at the last 64 KiB sector (fw_image.py's
# LAYOUTS["ic7300"].marker, 0x7f0000). cold_boot reads it at pc=0x20004340
# (tools/ic7300_boot.py's bounded "loader selection" range) and boots slot B
# (flash 0x400000) only if it equals the identity tag "SX3765 V1.00-003\0" -
# otherwise slot A (flash 0x010000). In private/FLASH.bin the marker and the
# whole of slot B read back erased (all 0xff): a factory image with an empty
# update bank, so the erased marker correctly steers the loader to slot A.
# The marker is therefore NOT restored here (an earlier version did, which
# wrongly selected the erased slot B and the LZSS unpacker never terminated);
# the flash is mapped exactly as captured.
MMIO_WINDOWS = [
    (0x3fe0_0000, 0x20_0000),   # SPIBSC0/1, BSC, L2C
    (0xe800_0000, 0x90_0000),   # GIC, OpenVG, SDHI0, SCIF, RSPI, USB, SSIF, DMAC
    (0xfc00_0000, 0x400_0000),  # CPG, WDT, DMARS, GPIO, OSTM, RIIC, MTU2, VDC5
]
# radios/ic7300/src/lib.rs PROBES / PROBES_V143: hardware-breakpoint addresses
# the real hv hypervisor arms on board 1, one release's set at a time. Which
# set it arms is decided by the image's identity (release_of below), exactly
# as hv's probes_for_image does - not by arming both and seeing which
# completes. 1.42 and 1.43 moved these landmarks only slightly, so a 1.42
# boot runs straight through most of 1.43's addresses as well: "both sets were
# hit" is coincidence, not ambiguity, and must not be read as either.
PROBE_SETS = {
    "v1.42": {
        0x200b_93d8: "OSTM0 started (os_tick_init)",
        0x2002_b004: "front-panel handshake complete",
        0x2002_b094: "dsp_boot_handshake returned (DSP link up)",
        0x2007_9240: "graphics_stack_startup_egl_openvg",
        0x2002_b1c4: "cold_boot_hw_init returns",
        0x2005_2e30: "main_idle_loop entered",
    },
    "v1.43": {
        0x200b_93f4: "OSTM0 started (os_tick_init)",
        0x2002_b028: "front-panel handshake complete",
        0x2002_b0b8: "dsp_boot_handshake returned (DSP link up)",
        0x2007_925c: "graphics_stack_startup_egl_openvg",
        0x2002_b1e8: "cold_boot_hw_init returns",
        0x2005_2e4c: "main_idle_loop entered",
    },
}
ALL_MARKS = {addr: (release, label) for release, marks in PROBE_SETS.items() for addr, label in marks.items()}

# lib.rs probes_for_image's own SHA-256s of the decoded MAIN's 0xc0000-byte
# code prefix (the span that holds every probe). Kept in sync with that
# function by construction: this runner must arm the same breakpoints hv
# would for the same image. These identify a release for diagnostics; they
# grant nothing else.
RELEASE_DIGESTS = {
    "v1.42": bytes((0x15, 0x92, 0x2b, 0xe2, 0xca, 0xba, 0xb3, 0xac, 0xd4, 0x5e, 0xbc, 0x29,
                    0xd0, 0x89, 0x9d, 0x60, 0x31, 0xf4, 0xcb, 0xf1, 0x33, 0xe2, 0x26, 0xc1,
                    0x0e, 0xce, 0x4f, 0xda, 0xa6, 0xd6, 0x5d, 0x72)),
    "v1.43": bytes((0xe8, 0xba, 0x02, 0x86, 0xec, 0x3b, 0x3b, 0xb4, 0xa1, 0x5f, 0xfe, 0xe2,
                    0x41, 0xf8, 0x9f, 0x3b, 0x81, 0xd5, 0x50, 0x0b, 0x4e, 0x49, 0xde, 0xae,
                    0x3a, 0x8c, 0xc4, 0x57, 0x2a, 0xce, 0x51, 0x24)),
}


def release_of(flash_bytes):
    """The firmware release, from the image alone. Decode just the slot-A
    LZSS prefix hv hashes (0xc0000 decoded bytes) and match its SHA-256, so
    this runner arms the same release's landmarks hv would."""
    sys.path.insert(0, str(REPO / "tools"))
    import fw_image
    length = fw_image.word(flash_bytes, 0x1_0000)
    main, _ = fw_image.lzss(flash_bytes[0x1_0004:], min(length, 0xc_0000))
    digest = hashlib.sha256(main[:0xc_0000]).digest()
    for release, known in RELEASE_DIGESTS.items():
        if digest == known:
            return release
    raise AssertionError(
        f"unknown IC-7300 firmware: decoded-MAIN prefix SHA-256 {digest.hex()} "
        f"matches no release this runner has landmarks for")


def default_flash():
    if os.getenv("ICOM7300_FLASH"):
        return Path(os.environ["ICOM7300_FLASH"])
    sys.path.insert(0, str(REPO / "tools"))
    import fw_image
    return fw_image.default_baseline("ic7300")


def default_eeprom():
    if os.getenv("ICOM7300_EEPROM"):
        return Path(os.environ["ICOM7300_EEPROM"])
    path = REPO / "private/eeprom.img"
    return path if path.is_file() else None


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--flash", type=Path, default=default_flash())
    parser.add_argument("--eeprom", type=Path, default=default_eeprom())
    parser.add_argument("--model", type=Path)
    parser.add_argument("--seconds", type=float, default=55, help="guest-time boot budget (headroom for a --screenshot to settle; the landmark run still stops ~3 s past the last mark)")
    parser.add_argument("--instruction-ns", type=int, default=128, help="deterministic instruction clock")
    parser.add_argument("--after-idle", type=float, default=3, help="guest seconds to run past the last milestone before the screenshot")
    parser.add_argument("--unix-time", type=int, default=1_700_000_000)
    parser.add_argument("--screenshot", type=Path, help="write the GR2 plane as a PNG here")
    parser.add_argument("--ram-dump", type=Path, help="also save the raw RAM, for tools/fb_dump.py")
    parser.add_argument("--civ-out", type=Path,
                        help="drive the shared read-only CI-V catalog (tools/civ_conform.py) over the "
                             "REMOTE jack once booted, and write the per-command conformance report here")
    parser.add_argument("--civ-tx", action="store_true",
                        help="after the catalog, also run a small separate emulator-only TX exchange "
                             "(tools/ic7300_civ_native.py's TX_SCRIPT); every result is tagged "
                             "emulator-only/unconfirmed-on-silicon. Requires --civ-out")
    parser.add_argument("--civ-settle-s", type=float, help="override the ~10-12.5s CI-V settle gate")
    parser.add_argument("--civ-timeout-s", type=float, help="override the per-command reply timeout")
    parser.add_argument("--civ-limit", type=int, help="drive only the first N catalog commands (smoke runs)")
    parser.add_argument("--tx-trace-out", type=Path,
                        help="in place of the CI-V catalog/smoke TX_SCRIPT, drive the keyed TX-mode "
                             "sweep (tools/ic7300_civ_native.CivDriver's sibling TxTraceDriver: "
                             "SSB/CW/AM/FM/RTTY/USB-D/LSB-D) and write its report here. Mutually "
                             "exclusive with --civ-out/--civ-tx")
    args = parser.parse_args()
    if not 1 <= args.instruction_ns <= 1000:
        parser.error("instruction clock must be 1..1000 ns")
    if args.civ_tx and not args.civ_out:
        parser.error("--civ-tx requires --civ-out")
    if args.tx_trace_out and (args.civ_out or args.civ_tx):
        parser.error("--tx-trace-out is mutually exclusive with --civ-out/--civ-tx")
    return run(args)


def run(args, driver=None):
    """Boot once; `driver`, if given, is called after the settled-panel
    screenshot (so it never races the operating-panel capture) with a dict
    of handles - `ram`, `key(name, down) -> bool`, `touch(xy_or_None)`,
    `run_until(target_ns)` and `ns()` - so radios/ic7300/tests/
    display_regression.py can press front-panel keys and capture further
    pages without a second boot. The plain CLI (firmware_boot.rs) never
    passes one, so its behaviour is unchanged."""
    if args.flash is None or not args.flash.is_file():
        print(f"SKIP: IC-7300 baseline flash absent: {args.flash}")
        return
    if args.eeprom is None or not args.eeprom.is_file():
        print(f"SKIP: IC-7300 stock EEPROM absent: {args.eeprom}")
        return
    # A supplied flash makes a missing/invalid dependency an error, not a skip.
    from unicorn import Uc, UcError, UC_ARCH_ARM, UC_MODE_ARM, UC_HOOK_BLOCK, UC_HOOK_CODE, UC_HOOK_INTR, UC_ERR_INSN_INVALID
    from unicorn import UC_PROT_READ, UC_PROT_EXEC, UC_PROT_ALL
    from unicorn.arm_const import (UC_CPU_ARM_CORTEX_A9, UC_ARM_REG_PC, UC_ARM_REG_LR,
        UC_ARM_REG_CPSR, UC_ARM_REG_SPSR, UC_ARM_REG_CP_REG)
    sys.path.insert(0, str(REPO / "tools"))
    import fw_image

    if args.model is None:
        # Always build the desktop host with `tx-trace`. The feature is purely
        # additive - it adds Board::trace_civ and the model_civ_raw FFI symbol
        # and changes no other path - so boot/civ/screenshot behaviour is
        # byte-identical, while the keyed TX-trace sweep (--tx-trace-out) can
        # reach the firmware's 1C handler past tx_guard's host-edge allowlist.
        # This host is emulator-only and never a Pi/hv image.
        subprocess.run([os.getenv("CARGO", "cargo"), "build", "-p", "ic7300", "--release",
            "--target", "x86_64-unknown-linux-gnu", "--example", "firmware_host",
            "--features", "tx-trace"],
            cwd=REPO, check=True, env={**os.environ, "CARGO_BUILD_JOBS": "16"})
        target = Path(os.getenv("CARGO_TARGET_DIR", REPO / "target"))
        args.model = target / "x86_64-unknown-linux-gnu/release/examples/libfirmware_host.so"

    raw = fw_image.read_file(args.flash)
    flash_bytes = bytearray(fw_image.normalize_flash(raw, "ic7300"))
    assert len(flash_bytes) == FLASH_BYTES, f"expected the IC-7300's 8 MiB physical flash, got {len(flash_bytes):#x}"
    eeprom_bytes = args.eeprom.read_bytes()

    # Arm exactly the release hv would for this image, found from the image
    # itself (see release_of). Hooking only this set keeps 1.43's near-twin
    # addresses out of the picture entirely.
    release = release_of(flash_bytes)
    marks = dict(PROBE_SETS[release])

    lib = C.CDLL(str(args.model.resolve()))
    ptr, u64, u32, u8, i64, i32 = C.c_void_p, C.c_uint64, C.c_uint32, C.c_uint8, C.c_int64, C.c_int32
    bindings = [
        ("model_new", [ptr, ptr, ptr, C.c_size_t, i64], ptr), ("model_free", [ptr], None),
        ("model_read", [ptr, u64, u32, u8], u32), ("model_write", [ptr, u64, u32, u8, u32], None),
        ("model_tick", [ptr, u64], C.c_bool), ("model_next", [ptr], u64), ("model_irq", [ptr], C.c_bool),
        ("model_civ", [ptr, ptr, C.c_size_t], C.c_size_t), ("model_civ_take", [ptr], C.c_int32)]
    if driver is not None:
        # Front-panel input, bound only for the display-regression driver;
        # the plain boot regression never presses a key.
        bindings += [
            ("model_key", [ptr, u64, C.c_char_p, C.c_size_t, C.c_bool], C.c_bool),
            ("model_touch", [ptr, u64, i32, i32, C.c_bool], None),
        ]
    for name, types, result in bindings:
        fn = getattr(lib, name); fn.argtypes = types; fn.restype = result
    # Emulator-only raw CI-V ingress (present when the host was built with the
    # tx-trace feature, which this runner's own build enables): injects a
    # command body past tx_guard's allowlist so the keyed TX-trace sweep can
    # drive 1C/1A-06. Bound only if the symbol exists, so a host built without
    # the feature still loads.
    if hasattr(lib, "model_civ_raw"):
        lib.model_civ_raw.argtypes = [ptr, ptr, C.c_size_t]; lib.model_civ_raw.restype = C.c_int32

    ram = mmap.mmap(-1, RAM_BYTES)
    flash = mmap.mmap(-1, FLASH_BYTES)
    flash[:] = flash_bytes
    address = lambda m: C.addressof(C.c_char.from_buffer(m))
    eeprom_buf = C.create_string_buffer(eeprom_bytes, len(eeprom_bytes))
    model = lib.model_new(address(ram), address(flash), eeprom_buf, len(eeprom_bytes), args.unix_time)

    civ = None
    if args.civ_out or args.civ_tx:
        sys.path.insert(0, str(REPO / "tools"))
        import ic7300_civ_native
        kwargs = {}
        if args.civ_settle_s is not None: kwargs["settle_s"] = args.civ_settle_s
        if args.civ_timeout_s is not None: kwargs["timeout_s"] = args.civ_timeout_s
        if args.civ_limit is not None: kwargs["limit"] = args.civ_limit
        civ = ic7300_civ_native.CivDriver(lib, model, tx=args.civ_tx, **kwargs)
    elif args.tx_trace_out:
        sys.path.insert(0, str(REPO / "tools"))
        import ic7300_civ_native
        kwargs = {}
        if args.civ_settle_s is not None: kwargs["settle_s"] = args.civ_settle_s
        if args.civ_timeout_s is not None: kwargs["timeout_s"] = args.civ_timeout_s
        civ = ic7300_civ_native.TxTraceDriver(lib, model, **kwargs)

    # The CPU's own XIP fetches/loads go straight to Unicorn's mapped memory
    # (flash is never mmio_map'd - see FLASH_XIP_WINDOW above), so the mirror
    # has to live in the buffer Unicorn reads, separate from the 8 MiB `flash`
    # buffer hand to the Rust model above (DMA/SPI-controller-driven reads
    # stay bounded to the real chip; only raw CPU XIP needs the wider window).
    xip = mmap.mmap(-1, FLASH_XIP_WINDOW)
    for tile in range(0, FLASH_XIP_WINDOW, FLASH_BYTES):
        xip[tile:tile + FLASH_BYTES] = flash_bytes

    uc = Uc(UC_ARCH_ARM, UC_MODE_ARM)
    uc.ctl_set_cpu_model(UC_CPU_ARM_CORTEX_A9)
    uc.mem_map_ptr(RAM_BASE, RAM_BYTES, UC_PROT_ALL, address(ram))
    uc.mem_map_ptr(FLASH_BASE, FLASH_XIP_WINDOW, UC_PROT_READ | UC_PROT_EXEC, address(xip))

    # booting stays True only through the initial boot loop below; see the
    # block() hook's own comment for why it must flip False before any
    # post-boot driver (display_regression.py's press()) runs another
    # instruction.
    state = dict(ns=0, irq=False, pending=None, next_ns=0, undefined=0, release=None, idle=False, booting=True)
    seen = set()

    def trace(label):
        print(f"{state['ns'] / 1e9:9.6f}s  {label}", flush=True)

    def tick():
        state["irq"] = lib.model_tick(model, state["ns"])
        state["next_ns"] = lib.model_next(model)
        if civ is not None:
            civ.advance(state["ns"])

    def read(uc, offset, size, base):
        value = lib.model_read(model, state["ns"], base + offset, size)
        state["irq"] = lib.model_irq(model)
        return value

    def write(uc, offset, size, value, base):
        lib.model_write(model, state["ns"], base + offset, size, value)
        state["irq"] = lib.model_irq(model)

    for base, size in MMIO_WINDOWS:
        uc.mmio_map(base, size, read, base, write, base)

    def cp15(crn, crm, opc1, opc2):
        # This binding's CP15 access (unicorn 2.x's UC_ARM_REG_CP_REG, not
        # the older cpr_read): (coproc, is64, secure, CRn, CRm, opc1, opc2).
        return uc.reg_read(UC_ARM_REG_CP_REG, (15, 0, 0, crn, crm, opc1, opc2))

    def exception(vector, mode, lr):
        old = uc.reg_read(UC_ARM_REG_CPSR)
        uc.reg_write(UC_ARM_REG_CPSR, (old & ~0x3f) | mode | 0x80)
        uc.reg_write(UC_ARM_REG_SPSR, old)
        uc.reg_write(UC_ARM_REG_LR, lr)
        sctlr = cp15(1, 0, 0, 0)  # SCTLR
        vbar = 0xffff0000 if sctlr & (1 << 13) else cp15(12, 0, 0, 0)  # SCTLR.V / VBAR
        uc.reg_write(UC_ARM_REG_PC, vbar + vector)

    def intr(uc, number, _):
        pc = uc.reg_read(UC_ARM_REG_PC)
        if number == 2:  # SWI/SVC: PC already points beyond the instruction
            state["pending"] = (8, 0x13, pc)
        elif number == 1:  # undefined / lazy VFP context trap
            state["pending"] = (4, 0x1b, pc + 4)
        elif number == 3:  # prefetch abort: ARM ARM B1.8.2, mode abt, vector 0xc
            state["pending"] = (0xc, 0x17, pc + 4)
        elif number == 4:
            # Data abort, vector 0x10, mode abt. ic7610's boot_main.py never
            # needed this (its boot never takes one). Dispatching it is
            # completing the generic ARM exception model, not a guess at what
            # the firmware wants: whatever handler MAIN installed at
            # VBAR+0x10 runs, same as on silicon. (It was the earlier
            # wrong-slot boot - see the docstring - that took a real data
            # abort here; the fixed boot does not.)
            state["pending"] = (0x10, 0x17, pc + 8)
        else:
            raise RuntimeError(f"unexpected ARM exception {number} pc={pc:08x}")
        uc.emu_stop()

    def done():
        if state["release"] is None:
            return False
        # A screenshot wants the settled operating screen, not the boot. The
        # firmware paints a transient "RF Power" adjustment overlay on the UI
        # plane during start-up and only clears it to the frequency/mode panel
        # ~13 s after main_idle_loop; stop late enough to capture that, not the
        # overlay. The landmark run keeps the short budget - it only needs to
        # have reached the marks.
        settle = max(args.after_idle, 16.0) if args.screenshot else args.after_idle
        if civ is not None:
            settle = max(settle, civ.settle_ns / 1e9)
        if state["ns"] - state["milestones_at"] < settle * 1e9:
            return False
        return civ is None or civ.finished

    def block(uc, pc, size, _):
        instructions = max(1, size // 4)
        state["ns"] += instructions * args.instruction_ns  # deterministic instruction clock
        if state["ns"] >= state["next_ns"]:
            tick()
        # A core samples its IRQ input every cycle, so deliver on the live
        # GIC line, not only on `state["irq"]`. That flag is refreshed at a
        # device tick or an MMIO access; between the two it can hold a line
        # that has since dropped. The MTU2 250 us tick is level-sensitive:
        # it asserts at one tick and the model drops it at the next, often
        # while the firmware is still in the handful of instructions that
        # enter its vector. Delivering off the stale flag then injects an
        # IRQ the distributor is no longer signalling, which acknowledges as
        # spurious (1023). Left unchecked that becomes a storm inside RTX's
        # SGI0 scheduler handler (it runs with IRQs re-enabled): the handler
        # never returns to EOI its own SGI, so the equal-priority OSTM0 tick
        # (IRQ 134, the 1 ms kernel tick) can never preempt it and the
        # kernel stops ticking. `model_irq` is a pure read of the line, so
        # re-checking it here costs nothing and never adds a delivery the
        # flag would have suppressed.
        # Return to the start of the interrupted block, not past it. The
        # block hook fires before the block runs, and `emu_stop` here stops
        # before it, so the interrupted instruction is `pc` itself. The
        # firmware's IRQ vector does `sub lr, lr, #4`, so the saved link
        # must be pc + 4 for the handler to resume at pc and re-run the
        # block. `pc + size` instead skipped the whole block: harmless in a
        # loop that re-enters, but when the skipped block was a leaf's
        # `push {r4, lr}` (a register read-modify-write helper), its matching
        # `pop {r4, pc}` then ran against a frame that was never pushed and
        # returned through a garbage address into the firmware's fatal spin.
        if state["irq"] and not uc.reg_read(UC_ARM_REG_CPSR) & 0x80 and lib.model_irq(model):
            state["pending"] = (0x18, 0x12, pc + 4)
            uc.emu_stop()
        # Stop the instant the boot loop's own exit condition is met, rather
        # than waiting for cpu_step's 100000-instruction batch to run out -
        # but ONLY while that outer loop is still running (state["booting"]).
        # This hook is not scoped to the boot loop: it stays armed on `uc`
        # for the rest of the process, so once the settle window passed,
        # done() latches True forever and, left unguarded, called emu_stop()
        # here on every single block for good. Per the note above, the block
        # hook fires BEFORE its block runs and emu_stop here cancels that
        # block outright - so with no further instruction ever executing,
        # the guest CPU was silently frozen at whatever pc it reached when
        # settle was first reached, while state["ns"] kept being charged (the
        # charge above already happened this call) as if real guest time were
        # still passing. That makes every post-boot driver call a no-op that
        # LOOKS like it ran: radios/ic7300/tests/display_regression.py's
        # press() advanced run_until's target ns and returned normally, but
        # model_key/model_touch's queued front-panel frames were never
        # delivered to a CPU that could no longer fetch them - the firmware
        # never saw the key or the touch. Found by comparing a FrontPanel
        # key press's unique-PC trace against a no-input idle window of the
        # same guest-time length: idle alone also showed "no further
        # progress", which is only explainable by the CPU not running at all
        # (notes/ic7300-touchnav.md has the capture). Confirmed by lifting
        # this scoping in a standalone reimplementation of this loop: MENU
        # then redrew 186,691 of the GR2 plane's 261,120 bytes and rendered
        # the real MENU page.
        if state["booting"] and done():
            uc.emu_stop()

    def milestone(uc, pc, size, _):
        # One exact-PC hook per landmark: the real hv arms a hardware
        # breakpoint on each, which traps the instruction wherever it sits
        # in its basic block. A UC_HOOK_BLOCK fires only at block entry, so
        # it silently misses any landmark that is mid-block (e.g. v1.42's
        # 0x200b93d8, the single STR inside os_tick_init that starts OSTM0):
        # that landmark would never be seen even on a correct boot. Matching
        # hv's per-PC breakpoints is what makes the milestone set faithful.
        if pc in marks and pc not in seen:
            seen.add(pc)
            trace(f"[{release}] {marks[pc]}")
            if state["release"] is None and marks.keys() <= seen:
                state["release"] = release
                state["milestones_at"] = state["ns"]
                trace(f"all {release} boot milestones reached")
                if civ is not None:
                    civ.arm(state["ns"])

    uc.hook_add(UC_HOOK_BLOCK, block, begin=RAM_BASE, end=RAM_BASE + RAM_BYTES - 1)
    for mark in marks:
        uc.hook_add(UC_HOOK_CODE, milestone, begin=mark, end=mark)
    uc.hook_add(UC_HOOK_INTR, intr)
    uc.reg_write(UC_ARM_REG_CPSR, 0xd3)
    uc.reg_write(UC_ARM_REG_PC, FLASH_BASE)
    start = time.monotonic()

    def cpu_step():
        # One batch, exactly as the boot loop below used to run inline;
        # pulled out unchanged so a post-boot driver can call it too
        # (see run_until below) without a second copy of this logic.
        pc = uc.reg_read(UC_ARM_REG_PC)
        state["idle"] = False
        try:
            uc.emu_start(pc | ((uc.reg_read(UC_ARM_REG_CPSR) >> 5) & 1), 0, count=100000)
        except UcError as error:
            fault_pc = uc.reg_read(UC_ARM_REG_PC)
            opcode = int.from_bytes(uc.mem_read(fault_pc, 4), "little")
            if error.errno == UC_ERR_INSN_INVALID and opcode in (0xe320f002, 0xe320f003):
                # Unicorn reports an idle exit as INSN_INVALID. Execute
                # WFE/WFI's architectural wait, never a guest-code patch.
                # Nothing else happens until a device's deadline, so this
                # is the one case allowed to jump the clock ahead below.
                uc.reg_write(UC_ARM_REG_PC, fault_pc + 4)
                state["idle"] = True
            elif error.errno == UC_ERR_INSN_INVALID:
                state["undefined"] += 1
                if state["undefined"] > 100:
                    raise RuntimeError("repeated undefined instruction traps") from error
                state["pending"] = (4, 0x1b, fault_pc + 4)
            else:
                raise RuntimeError(f"{error}; pc={fault_pc:08x}, guest={state['ns']/1e9:.6f}s") from error
        if state["pending"]:
            exception(*state["pending"]); state["pending"] = None
        else:
            if uc.reg_read(UC_ARM_REG_PC) < RAM_BASE:
                state["ns"] += 100000 * args.instruction_ns  # loader runs without block callbacks
            # A normal (non-idle) batch is already timed by the per-block
            # hook above the RAM threshold, or the loader addition just
            # above; jumping to the next device deadline here too would
            # skip straight to u64::MAX before anything has armed a
            # timer (nothing schedules one at reset). Only a real WFI/WFE
            # exit, where no further instructions ran, needs the jump.
            if state["idle"]:
                state["ns"] = max(state["ns"], lib.model_next(model))
            tick()

    # A CI-V sweep is self-bounding (tools/ic7300_civ_native.py: a fixed
    # per-command timeout, ~400 commands, an opt-in TX script after), but the
    # catalog can take longer guest time than a plain boot's fixed --seconds
    # budget; let it run past that budget, and raise the wall-clock backstop
    # to match (still a hard ceiling - this is not an unbounded wait).
    wall_limit = 1800 if civ is not None else 600
    try:
        while state["ns"] < args.seconds * 1e9 or (civ is not None and not civ.finished):
            cpu_step()
            if done():
                break
            if time.monotonic() - start > wall_limit:
                raise AssertionError(f"host boot exceeded {wall_limit} s wall limit; pc={uc.reg_read(UC_ARM_REG_PC):08x}, guest={state['ns']/1e9:.6f}s")
        # From here on nothing may call block()'s done() check again: see
        # that hook's own comment for why leaving it armed freezes the CPU
        # the first time it is (truthfully) evaluated again post-boot.
        state["booting"] = False
        assert marks.keys() <= seen, (
            f"missing {release} milestones: {sorted(hex(a) for a in marks.keys() - seen)}; "
            f"reached {sorted(hex(a) for a in seen)}; "
            f"pc={uc.reg_read(UC_ARM_REG_PC):08x}, guest={state['ns']/1e9:.6f}s"
        )
        trace(f"boot complete on {release}; {len(seen)} milestones")
        if args.screenshot or args.ram_dump:
            data = bytes(ram)
            if args.ram_dump:
                args.ram_dump.parent.mkdir(parents=True, exist_ok=True)
                args.ram_dump.write_bytes(data)
            if args.screenshot:
                import fb_dump
                ui = fb_dump.IC7300_UI
                rows = fb_dump.decode(data, RAM_BASE, ui["addr"], ui["stride"],
                                      ui["width"], ui["height"], ui["format"])
                args.screenshot.parent.mkdir(parents=True, exist_ok=True)
                fb_dump.write_png(str(args.screenshot), rows, ui["width"])
                trace(f"screenshot: {args.screenshot}")
        if civ is not None and args.tx_trace_out:
            assert civ.finished, "TX-mode sweep did not finish before the boot loop stopped"
            report = civ.report()
            trace(f"TX trace (emulator-only): {sum(c['keyed'] and c['unkeyed'] for c in report['cases'])}"
                  f"/{len(report['cases'])} modes keyed and unkeyed")
            args.tx_trace_out.parent.mkdir(parents=True, exist_ok=True)
            args.tx_trace_out.write_text(json.dumps(report, indent=2) + "\n")
            return report
        if civ is not None:
            assert civ.finished, "CI-V sweep did not finish before the boot loop stopped"
            report = civ.report()
            trace(f"CI-V: {report['counts']}; {len(report['unrun'])} unrun"
                  + (f"; TX (emulator-only): {sum(r['status'] == 'answered as documented' for r in report['tx_results'])}"
                     f"/{len(report['tx_results'])}" if report["tx_results"] else ""))
            if args.civ_out:
                args.civ_out.parent.mkdir(parents=True, exist_ok=True)
                args.civ_out.write_text(json.dumps(report, indent=2) + "\n")
            return report
        if driver is not None:
            # After the settled operating panel, never before: the driver
            # presses keys, which is exactly the transient state the
            # screenshot above is written to avoid capturing instead.
            def key(name, down):
                encoded = name.encode()
                return bool(lib.model_key(model, state["ns"], encoded, len(encoded), down))

            def touch(xy):
                if xy is None:
                    lib.model_touch(model, state["ns"], 0, 0, False)
                else:
                    x, y = xy
                    lib.model_touch(model, state["ns"], x, y, True)

            def run_until(target_ns, wall_limit=600):
                start2 = time.monotonic()
                while state["ns"] < target_ns:
                    cpu_step()
                    if time.monotonic() - start2 > wall_limit:
                        raise AssertionError(
                            f"exceeded {wall_limit}s wall limit driving to {target_ns/1e9:.3f}s guest")

            driver(dict(ram=ram, key=key, touch=touch, run_until=run_until, ns=lambda: state["ns"]))
    finally:
        lib.model_free(model)


if __name__ == "__main__":
    main()
