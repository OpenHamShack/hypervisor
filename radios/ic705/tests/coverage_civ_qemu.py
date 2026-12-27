#!/usr/bin/env python3
"""Drive tools/coverage_705.py's plan against the Unicorn/QEMU IC-705 model
(parity dimension 5: CI-V conformance), promoting its "qemu" column from
authored-but-unrun to MEASURED.

tools/coverage.py's own `drive()` already knows how to execute a plan
against a pluggable `backend` (coverage_pi4.py is the only one that
exists today, talking to a real Pi 4 card over TCP), but that function
drives `wait` steps with a real `time.sleep()` and assumes a backend that
is already live and running in real time. This Unicorn boot is a
single-threaded, deterministically-stepped ARM core with no background
thread advancing it between calls - real-time sleeps would leave the
guest clock standing still - so this file is a SEPARATE, Unicorn-native
driver, not a `backend` plugged into `drive()`. It still reuses the real
pieces that are backend-agnostic: coverage_705.ROWS (the plan's own row/
step data - never re-authored here) and coverage.check_civ/coverage.frames
(the real pass/fail oracle for a CI-V reply), so a row's CI-V verdict
here is judged by the exact same rule a Pi 4 run would use.

What is modelled, and what is not (reported honestly per row/step, never
silently skipped):
  - civ, sweep, same/differ: fully supported (model_civ/model_civ_take,
    same as radios/ic705/tests/firmware_rx.py's existing RX/DV fixtures).
  - fp: only the four panel keys firmware_rx.py's own panel() already
    maps (MENU, M_SCOPE, QUICK, EXIT) and "tap X Y" (model_touch) are
    executed; "enc MAIN_DIAL", "hold POWER"/"press POWER N" and any other
    panel key have no bound model entry point in this test harness and
    are reported as unsupported, not guessed at.
  - wait: advances the GUEST clock by exactly that many simulated
    seconds (deterministic - no real-time sleep), via the same
    instruction-count-driven clock firmware_rx.py already uses.
  - shot, control, rf, audio, probe, status, log: need a real/Pi4
    backend (HDMI capture, network RF, audio capture, pidebug) this
    harness does not have; reported as skipped, never faked as a pass.

No radios/ic705/src/** edit of any kind - this is a read-only CI-V/panel
driver built from firmware_rx.py's own already-debugged ctypes bindings.
No firmware patch, no TX: coverage_705.py's own module docstring already
guarantees its plan sends no PTT/TX/VOX/tuner/recorder/pairing/network-
enable action, and this driver adds none either.
"""
from __future__ import annotations

import argparse
import ctypes as C
import json
import mmap
import os
import sys
import time
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(REPO / "tools"))
import coverage  # noqa: E402  (Row data + check_civ/frames oracle, not re-authored here)
import coverage_705 as plan  # noqa: E402

INSTRUCTION_NS = 32  # firmware_rx.py's default (host instruction clock)
ADDR = plan.CIV_ADDR       # 0xA4
CTRL = coverage.CTRL       # 0xE0, the controller's own CI-V address
KEYS = {"MENU": 3, "M_SCOPE": 8, "QUICK": 9, "EXIT": 10}  # firmware_rx.py's panel() map


def flash_path():
    if os.getenv("ICOM705_FLASH"):
        return Path(os.environ["ICOM705_FLASH"])
    return REPO / "private/ic705/flash.bin"


def main() -> int:
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--flash", type=Path, default=flash_path())
    p.add_argument("--model", type=Path)
    p.add_argument("--settle-seconds", type=float, default=plan.SETTLE_S,
                    help="extra guest-time settle after boot before driving any row")
    p.add_argument("--wall-seconds", type=float, default=2400)
    p.add_argument("--out", type=Path, default=REPO / "private/out/ihv-705civ-coverage")
    args = p.parse_args()

    if not args.flash.is_file():
        print(f"SKIP: IC-705 main flash absent: {args.flash}")
        return 0
    args.out.mkdir(parents=True, exist_ok=True)

    from unicorn import Uc, UcError, UC_ARCH_ARM, UC_MODE_ARM, UC_HOOK_CODE, UC_HOOK_INTR, UC_ERR_INSN_INVALID, UC_HOOK_MEM_INVALID
    from unicorn import UC_PROT_ALL
    from unicorn.arm_const import (UC_CPU_ARM_CORTEX_A9, UC_ARM_REG_PC, UC_ARM_REG_LR,
        UC_ARM_REG_CPSR, UC_ARM_REG_SPSR, UC_ARM_REG_R0, UC_ARM_REG_SP)

    if args.model is None:
        import subprocess
        subprocess.run([os.getenv("CARGO", "cargo"), "build", "--offline", "-p", "ic705", "--release",
            "--target", "x86_64-unknown-linux-gnu", "--example", "firmware_host"],
            cwd=REPO, check=True, env={**os.environ, "CARGO_BUILD_JOBS": "16"})
        target = Path(os.getenv("CARGO_TARGET_DIR", REPO / "target"))
        args.model = target / "x86_64-unknown-linux-gnu/release/examples/libfirmware_host.so"
    lib = C.CDLL(str(args.model.resolve()))
    ptr, u64, u32, u8 = C.c_void_p, C.c_uint64, C.c_uint32, C.c_uint8
    for name, types, result in [
        ("model_panel_key", [ptr, u64, u8, C.c_bool], C.c_bool),
        ("model_touch", [ptr, u64, C.c_int32, C.c_int32, C.c_bool], None),
        ("model_new", [ptr, ptr, ptr], ptr), ("model_free", [ptr], None),
        ("model_read", [ptr, u64, u32, u8], u32),
        ("model_write", [ptr, u64, u32, u8, u32], None),
        ("model_tick", [ptr, u64], C.c_bool), ("model_next", [ptr], u64),
        ("model_stat", [ptr, u32], u64),
        ("model_irq", [ptr], C.c_bool), ("model_civ", [ptr, ptr, C.c_size_t], C.c_size_t),
        ("model_civ_take", [ptr], C.c_int)]:
        fn = getattr(lib, name); fn.argtypes = types; fn.restype = result

    ram = mmap.mmap(-1, 10 << 20)
    flash = mmap.mmap(-1, 16 << 20)
    ext = mmap.mmap(-1, 2 << 20)
    ext[:] = args.flash.with_name("fpga-flash.bin").read_bytes()
    data = args.flash.read_bytes()
    assert len(data) == len(flash), "expected the QEMU 16 MiB flat main flash"
    flash[:] = data
    address = lambda m: C.addressof(C.c_char.from_buffer(m))
    model = lib.model_new(address(ram), address(flash), address(ext))

    uc = Uc(UC_ARCH_ARM, UC_MODE_ARM)
    uc.ctl_set_cpu_model(UC_CPU_ARM_CORTEX_A9)
    uc.mem_map_ptr(0x18000000, len(flash), UC_PROT_ALL, address(flash))
    uc.mem_map_ptr(0x20000000, len(ram), UC_PROT_ALL, address(ram))

    from native_callbacks import NativeCallbacks
    native = NativeCallbacks(uc, lib, model, INSTRUCTION_NS)

    state = dict(ns=0, irq=False, pending=None, next_ns=0, undefined=0)
    marks = {0x20005000: "main entry", 0x2007b81c: "radio bringup",
              0x2007b820: "radio ready", 0x2007b974: "versions checked"}
    seen = set()

    def sync_clock():
        for key in ("ns", "next_ns"):
            state[key] = getattr(native.clock, key)
        state["irq"] = bool(native.clock.irq)
        if native.clock.error:
            raise RuntimeError(f"native callback error {native.clock.error}")

    def trace(label):
        print(f"{state['ns'] / 1e9:9.6f}s  {label}", flush=True)

    def tick():
        state["irq"] = lib.model_tick(model, state["ns"])
        state["next_ns"] = lib.model_next(model)

    def watch(uc, pc, size, _):
        sync_clock()
        if pc not in seen:
            seen.add(pc); trace(marks[pc])
    for pc in marks:
        uc.hook_add(UC_HOOK_CODE, watch, begin=pc, end=pc)

    version_warning = {}
    def warning(uc, pc, size, _):
        sync_clock()
        version_warning["kind"] = uc.reg_read(UC_ARM_REG_R0)
        version_warning["guest_seconds"] = state["ns"] / 1e9
        raise AssertionError(f"firmware version warning {version_warning['kind']} at {pc:08x}")
    uc.hook_add(UC_HOOK_CODE, warning, begin=0x20043150, end=0x20043150)

    def exception(vector, mode, lr):
        old = uc.reg_read(UC_ARM_REG_CPSR)
        uc.reg_write(UC_ARM_REG_CPSR, (old & ~0x3f) | mode | 0x80)
        uc.reg_write(UC_ARM_REG_SPSR, old)
        uc.reg_write(UC_ARM_REG_LR, lr)
        sctlr = uc.cpr_read(15, 0, 1, 0, 0, 0, False)
        vbar = 0xffff0000 if sctlr & (1 << 13) else uc.cpr_read(15, 0, 12, 0, 0, 0, False)
        uc.reg_write(UC_ARM_REG_PC, vbar + vector)

    def fault(kind):
        sync_clock()
        raise RuntimeError(f"unhandled ARM {kind} at pc={uc.reg_read(UC_ARM_REG_PC):08x}, "
                            f"guest={state['ns']/1e9:.6f}s")

    def invalid(uc, access, address_, size, value, _):
        fault(f"memory-{access}")
        return False
    uc.hook_add(UC_HOOK_MEM_INVALID, invalid)

    def intr(uc, number, _):
        sync_clock()
        if number == 2:  # SWI/SVC
            state["pending"] = (8, 0x13, uc.reg_read(UC_ARM_REG_PC))
        elif number == 1:  # undefined / lazy VFP context trap
            state["pending"] = (4, 0x1b, uc.reg_read(UC_ARM_REG_PC) + 4)
        else:
            fault(f"exception-{number}")
        uc.emu_stop()
    uc.hook_add(UC_HOOK_INTR, intr)

    for base, size in [(0x04000000, 0x1000), (0x08000000, 0x10000),
                       (0x3fe00000, 0x200000), (0xe8000000, 0x900000), (0xfc000000, 0x4000000)]:
        native.map(base, size)

    uc.reg_write(UC_ARM_REG_CPSR, 0xd3)
    uc.reg_write(UC_ARM_REG_PC, 0x18000000)

    start_wall = time.monotonic()

    def run_until(target_ns):
        while state["ns"] < target_ns:
            if time.monotonic() - start_wall > args.wall_seconds:
                raise AssertionError(f"host run exceeded {args.wall_seconds:g} s wall limit "
                                      f"at {state['ns']/1e9:.6f} guest s")
            pc = uc.reg_read(UC_ARM_REG_PC)
            native.clock.ns = state["ns"]
            try:
                uc.emu_start(pc | ((uc.reg_read(UC_ARM_REG_CPSR) >> 5) & 1), 0, count=100000)
            except UcError as error:
                sync_clock()
                fault_pc = uc.reg_read(UC_ARM_REG_PC)
                opcode = int.from_bytes(uc.mem_read(fault_pc, 4), "little")
                if error.errno == UC_ERR_INSN_INVALID and opcode in (0xe320f002, 0xe320f003):
                    uc.reg_write(UC_ARM_REG_PC, fault_pc + 4)  # WFE/WFI
                elif error.errno == UC_ERR_INSN_INVALID:
                    state["undefined"] += 1
                    if state["undefined"] > 100:
                        raise RuntimeError("repeated undefined instruction traps") from error
                    state["pending"] = (4, 0x1b, fault_pc + 4)
                else:
                    raise RuntimeError(f"{error}; pc={fault_pc:08x}, guest={state['ns']/1e9:.6f}s") from error
            sync_clock()
            if native.clock.pending_irq:
                assert state["pending"] is None, "two concurrent CPU exceptions"
                state["pending"] = (0x18, 0x12, uc.reg_read(UC_ARM_REG_PC) + 4)
                native.clock.pending_irq = 0
            if state["pending"]:
                exception(*state["pending"]); state["pending"] = None
            else:
                state["ns"] = max(state["ns"], min(state["ns"] + 100_000, lib.model_next(model)))
                tick()
            tick()
            native.clock.ns = state["ns"]

    def advance(seconds):
        run_until(state["ns"] + int(seconds * 1e9))

    # ---------------------------------------------------------------- panel
    def press_key(name):
        if name not in KEYS:
            return False
        lib.model_panel_key(model, state["ns"], KEYS[name], True)
        advance(0.3)
        lib.model_panel_key(model, state["ns"], KEYS[name], False)
        return True

    def tap(x, y):
        lib.model_touch(model, state["ns"], x, y, True)
        advance(0.3)
        lib.model_touch(model, state["ns"], 0, 0, False)

    # ---------------------------------------------------------------- CI-V
    civ_buf = bytearray()
    broadcasts = 0

    def civ_cmd(hexcmd, timeout):
        nonlocal broadcasts
        body = bytes.fromhex(hexcmd)
        pending = bytearray(b"\xfe\xfe" + bytes([ADDR, CTRL]) + body + b"\xfd")
        deadline_ns = state["ns"] + int(timeout * 1e9)
        reply = None
        while state["ns"] < deadline_ns:
            if pending:
                used = lib.model_civ(model, bytes(pending), len(pending))
                del pending[:used]
            while True:
                b = lib.model_civ_take(model)
                if b < 0:
                    break
                civ_buf.append(b)
            for f in coverage.frames(bytes(civ_buf)):
                if len(f) >= 2 and f[0] == 0x00 and f[1] == ADDR:
                    broadcasts += 1
                if len(f) >= 3 and f[0] == CTRL and f[1] == ADDR:
                    reply = f[2:]
            if reply is not None:
                civ_buf.clear()
                return reply
            advance(0.02)
        civ_buf.clear()
        return None

    # ---------------------------------------------------------------- boot
    trace("boot: waiting for versions checked + tuned receiver")
    boot_deadline = state["ns"] + int(60e9)
    while not ({0x2007b974} <= seen and lib.model_stat(model, 0) > 0):
        run_until(state["ns"] + int(1e9))
        if state["ns"] > boot_deadline:
            raise AssertionError("boot never reached versions-checked + tuned receiver")
    assert "kind" not in version_warning, f"firmware version warning: {version_warning}"
    trace(f"boot settled; waiting {args.settle_seconds:g}s more (plan.SETTLE_S)")
    advance(args.settle_seconds)
    trace("driving coverage_705.ROWS")

    # ---------------------------------------------------------------- drive
    reads: dict[str, bytes | None] = {}
    rows_report = []
    totals = dict(civ_total=0, civ_pass=0, civ_fail=0, fp_supported=0, fp_unsupported=0, skipped_steps=0)
    mismatches = []

    for row in plan.ROWS:
        if not row.steps:
            continue
        checks = []
        for st in row.steps:
            kind = st[0]
            if kind == "wait":
                advance(st[1])
            elif kind == "fp":
                words = st[1].split()
                verb = words[0].upper() if words else ""
                if verb == "PRESS" and len(words) == 2 and press_key(words[1]):
                    checks.append({"step": f"fpctl {st[1]}", "pass": True, "got": "ok"})
                    totals["fp_supported"] += 1
                elif verb == "TAP" and len(words) == 3:
                    tap(int(words[1]), int(words[2]))
                    checks.append({"step": f"fpctl {st[1]}", "pass": True, "got": "ok"})
                    totals["fp_supported"] += 1
                else:
                    checks.append({"step": f"fpctl {st[1]}", "pass": None,
                                    "got": "unsupported: no bound model entry point in this harness"})
                    totals["fp_unsupported"] += 1
            elif kind == "civ":
                _, cmd, expect, name = st
                rep = civ_cmd(cmd, plan.CIV_TIMEOUT)
                if name:
                    reads[name] = rep
                passed, got = coverage.check_civ(rep, cmd, expect)
                totals["civ_total"] += 1
                totals["civ_pass" if passed else "civ_fail"] += 1
                checks.append({"step": f"CI-V {cmd}", "pass": passed, "got": got})
                if not passed:
                    mismatches.append({"row": row.id, "cmd": cmd,
                                        "expect": expect if isinstance(expect, str) or expect is None else "(rule)",
                                        "got": got})
            elif kind in ("same", "differ"):
                a, b = reads.get(st[1]), reads.get(st[2])
                passed = a is not None and b is not None and ((a == b) == (kind == "same"))
                checks.append({"step": f"{st[1]} {kind} {st[2]}", "pass": passed,
                                "got": f"{a.hex(' ') if a else None} / {b.hex(' ') if b else None}"})
            elif kind == "sweep":
                _, lo, hi, what, expect = st
                ans = ng = none = 0
                for item in range(lo, hi + 1):
                    rep = civ_cmd(f"1A 05 {item // 100:02d} {item % 100:02d}", 1.0)
                    totals["civ_total"] += 1
                    if rep is None:
                        none += 1
                    elif rep == b"\xfa":
                        ng += 1
                    else:
                        ans += 1
                    totals["civ_pass" if rep not in (None, b"\xfa") else "civ_fail"] += 1
                checks.append({"step": f"1A 05 {lo:04d}..{hi:04d} {what}",
                                "got": f"{ans} answered, {ng} NG, {none} silent"})
            else:  # shot, control, rf, audio, probe, status, log
                checks.append({"step": f"{kind} {st[1] if len(st) > 1 else ''}".strip(), "pass": None,
                                "got": "skipped: requires a real/Pi4 backend (HDMI, RF, audio, pidebug)"})
                totals["skipped_steps"] += 1
            print(f"  {row.id}: {checks[-1]['step']} -> {checks[-1].get('pass')} {checks[-1].get('got', '')}",
                  flush=True)
        rows_report.append({"id": row.id, "checks": checks})

    (args.out / "results.json").write_text(json.dumps(
        {"rows": rows_report, "totals": totals, "mismatches": mismatches,
         "civ_broadcasts": broadcasts}, indent=2) + "\n")

    print(f"\nCI-V commands attempted: {totals['civ_total']}")
    print(f"CI-V commands answered as expected: {totals['civ_pass']}")
    print(f"CI-V commands that mismatched: {totals['civ_fail']}")
    print(f"fp steps executed: {totals['fp_supported']}; unsupported in this harness: {totals['fp_unsupported']}")
    print(f"steps skipped (need a real/Pi4 backend): {totals['skipped_steps']}")
    if mismatches:
        print("\nmismatches:")
        for m in mismatches:
            print(f"  {m['row']}: CI-V {m['cmd']}: expected {m['expect']!r}, got {m['got']!r}")
    print(f"\nfull report: {args.out / 'results.json'}")
    lib.model_free(model)
    return 0


if __name__ == "__main__":
    sys.exit(main())
