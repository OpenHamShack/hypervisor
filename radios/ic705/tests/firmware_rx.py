#!/usr/bin/env python3
"""Boot private IC-705 main flash on a Unicorn A9 + the production Rust Board.

No firmware decoding, PC skips, code patches, or firmware patches. ctypes shares
RAM/flash with Rust so DMA and peer reads see precisely the CPU's memory.
"""
import argparse
import ctypes as C
import json
import mmap
import os
from pathlib import Path
import subprocess
import sys
import re
import time


def flash_path():
    if os.getenv("ICOM705_FLASH"):
        return Path(os.environ["ICOM705_FLASH"])
    # In-scope location, matching private/ic9700/flash.bin: the old
    # icom-emu checkout this once pointed at is gone, and it was never
    # in this repo's scope regardless.
    repo = Path(__file__).resolve().parents[3]
    return repo / "private/ic705/flash.bin"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--flash", type=Path, default=flash_path())
    parser.add_argument("--model", type=Path)
    parser.add_argument("--python-callbacks", action="store_true", help="slow reference callback path for parity/debugging")
    parser.add_argument("--instruction-ns", type=int, choices=(2, 32), default=32,
                        help="32 retains the host instruction clock; 2 is the slower reference icount shift=1 profile")
    parser.add_argument("--seconds", type=float, default=70)
    parser.add_argument("--wall-seconds", type=float)
    parser.add_argument("--dv-review-seconds", type=float, default=0,
                        help="extra native UI time after both fixtures; panel.jsonl accepts key/tap/capture")
    parser.add_argument("--boot-only", action="store_true", help="cold boot regression; no RF stimulus")
    parser.add_argument("--eeprom", type=Path, help="restore physical EEPROM from a previous private capture")
    parser.add_argument("--history-only", action="store_true", help="boot restored EEPROM without RF, then review history")
    parser.add_argument("--dv", action="store_true", help="run synthetic D-STAR RX scenario")
    repo = Path(__file__).resolve().parents[3]
    parser.add_argument("--out", type=Path, default=repo / "private/out/ihv-705dvrx/firmware")
    args = parser.parse_args()
    if args.history_only and (not args.eeprom or args.dv or args.boot_only):
        parser.error("--history-only requires --eeprom and no other scenario")
    if not args.out.resolve().is_relative_to((repo / "private/out").resolve()):
        parser.error("--out must be inside this checkout's private/out/")
    args.out.mkdir(parents=True, exist_ok=False)
    if args.boot_only and args.dv: parser.error("--boot-only and --dv are exclusive")
    if args.boot_only and args.seconds < 40: parser.error("--boot-only requires at least 40 guest seconds")
    if args.wall_seconds is None: args.wall_seconds = 1200 if args.dv else 600
    if not args.flash.is_file():
        if args.boot_only: raise FileNotFoundError(args.flash)
        print(f"SKIP: IC-705 main flash absent: {args.flash}")
        return
    # A supplied flash makes missing dependencies/failures errors, never skips.
    from unicorn import Uc, UcError, UC_ARCH_ARM, UC_MODE_ARM, UC_HOOK_BLOCK, UC_HOOK_CODE, UC_HOOK_INTR, UC_ERR_INSN_INVALID, UC_HOOK_MEM_INVALID
    from unicorn import UC_PROT_ALL
    from unicorn.arm_const import (UC_CPU_ARM_CORTEX_A9, UC_ARM_REG_PC, UC_ARM_REG_LR,
        UC_ARM_REG_CPSR, UC_ARM_REG_SPSR, UC_ARM_REG_R0, UC_ARM_REG_SP, UC_ARM_REG_R1, UC_ARM_REG_R2)
    if args.model is None:
        subprocess.run([os.getenv("CARGO", "cargo"), "build", "--offline", "-p", "ic705", "--release",
            "--target", "x86_64-unknown-linux-gnu", "--example", "firmware_host"],
            cwd=repo, check=True, env={**os.environ, "CARGO_BUILD_JOBS": "16"})
        target = Path(os.getenv("CARGO_TARGET_DIR", repo / "target"))
        args.model = target / "x86_64-unknown-linux-gnu/release/examples/libfirmware_host.so"
    lib = C.CDLL(str(args.model.resolve()))
    ptr, u64, u32, u8 = C.c_void_p, C.c_uint64, C.c_uint32, C.c_uint8
    for name, types, result in [
        ("model_panel_key", [ptr, u64, u8, C.c_bool], C.c_bool),
        ("model_touch", [ptr, u64, C.c_int32, C.c_int32, C.c_bool], None),
        ("model_new", [ptr, ptr, ptr], ptr), ("model_free", [ptr], None),
        ("model_new_with_eeprom", [ptr, ptr, ptr, ptr, C.c_size_t], ptr),
        ("model_eeprom", [ptr, ptr, C.c_size_t], C.c_size_t),
        ("model_read", [ptr, u64, u32, u8], u32),
        ("model_write", [ptr, u64, u32, u8, u32], None),
        ("model_tick", [ptr, u64], C.c_bool), ("model_next", [ptr], u64),
        ("model_enable", [ptr], None), ("model_pcm", [ptr, ptr, C.c_size_t], C.c_size_t),
        ("model_stat", [ptr, u32], u64), ("model_scope_key", [ptr, u64, C.c_bool], None),
        ("model_irq", [ptr], C.c_bool), ("model_civ", [ptr, ptr, C.c_size_t], C.c_size_t), ("model_civ_take", [ptr], C.c_int)]:
        fn = getattr(lib, name); fn.argtypes = types; fn.restype = result
    if args.dv:
        lib.model_dv_start.argtypes = [ptr, C.c_bool]
        lib.model_dv_start.restype = None
    ram = mmap.mmap(-1, 10 << 20)
    flash = mmap.mmap(-1, 16 << 20)
    ext = mmap.mmap(-1, 2 << 20)
    ext[:] = args.flash.with_name("fpga-flash.bin").read_bytes()
    data = args.flash.read_bytes()
    assert len(data) == len(flash), "expected the QEMU 16 MiB flat main flash"
    flash[:] = data
    address = lambda m: C.addressof(C.c_char.from_buffer(m))
    if args.eeprom:
        eeprom = args.eeprom.read_bytes()
        assert len(eeprom) == 262144, "expected four physical 64 KiB EEPROM halves"
        model = lib.model_new_with_eeprom(address(ram), address(flash), address(ext), eeprom, len(eeprom))
    else:
        model = lib.model_new(address(ram), address(flash), address(ext))
    uc = Uc(UC_ARCH_ARM, UC_MODE_ARM)
    uc.ctl_set_cpu_model(UC_CPU_ARM_CORTEX_A9)
    uc.mem_map_ptr(0x18000000, len(flash), UC_PROT_ALL, address(flash))
    uc.mem_map_ptr(0x20000000, len(ram), UC_PROT_ALL, address(ram))
    native = None
    if not args.python_callbacks:
        from native_callbacks import NativeCallbacks
        native = NativeCallbacks(uc, lib, model, args.instruction_ns)
    state = dict(ns=0, irq=False, pending=None, blocks=0, svc=0, irq_count=0,
                 next_ns=0, undefined=0, power_at=None, released=False, instructions=0)
    def sync_clock():
        if native is None: return
        for key in ("ns", "next_ns", "blocks", "instructions", "irq_count"):
            state[key] = getattr(native.clock, key)
        state["irq"] = bool(native.clock.irq)
        if native.clock.error: raise RuntimeError(f"native callback error {native.clock.error}")
    seen = set()
    marks = {0x20005000: "main entry", 0x2007b81c: "radio bringup", 0x2007b820: "radio ready", 0x2007b974: "versions checked"}
    state.update(rx_at=None, step=-1, done=False, scope_down=False)
    pcm = (C.c_int16 * 8192)()
    audio = [[], [], []]
    replies = bytearray()
    frequencies = set()
    pending = bytearray()
    published = set()
    dma = {}
    def send(body):
        pending.extend(bytes.fromhex("fe fe a4 e0 " + body + " fd"))
    mmio = (args.out / "mmio.log").open("w")
    def capture(name):
        from firmware_lcd import capture as lcd_capture
        lcd_capture(lambda a: lib.model_read(model, state['ns'], a, 4), ram, args.out / (name+'.png'))
        eeprom = C.create_string_buffer(262144)
        assert lib.model_eeprom(model, eeprom, len(eeprom)) == len(eeprom)
        (args.out / (name+'.eeprom')).write_bytes(eeprom.raw)
    def trace(label):
        print(f"{state['ns'] / 1e9:9.6f}s  {label}", flush=True)
    panel_offset = 0
    panel_next = 0
    panel_release = None
    def panel():
        nonlocal panel_offset, panel_next, panel_release
        ns = state["ns"]
        if panel_release is not None and ns >= panel_release[0]:
            _, key = panel_release
            if key is None: lib.model_touch(model, ns, 0, 0, False)
            else: lib.model_panel_key(model, ns, key, False)
            panel_release = None
        if ns < panel_next: return
        panel_next = ns + 100_000_000
        path = args.out / "panel.jsonl"
        if not path.exists(): return
        with path.open() as stream:
            stream.seek(panel_offset)
            line = stream.readline()
            if not line.endswith("\n"): return
            panel_offset = stream.tell()
        command = json.loads(line)
        if set(command) == {"key"}:
            key = {"MENU":3, "M_SCOPE":8, "QUICK":9, "EXIT":10}[command["key"]]
            assert panel_release is None, "panel control still held"
            assert lib.model_panel_key(model, ns, key, True)
            panel_release = (ns+150_000_000, key)
        elif set(command) == {"tap"}:
            x,y = command["tap"]
            assert type(x) is int and type(y) is int and 0 <= x < 480 and 0 <= y < 272
            assert panel_release is None, "panel control still held"
            lib.model_touch(model, ns, x, y, True)
            panel_release = (ns+150_000_000, None)
        elif set(command) == {"capture"}:
            name = command["capture"]
            assert re.fullmatch(r"[A-Za-z0-9_-]{1,48}", name)
            capture(name)
            (args.out / (name+".ram")).write_bytes(ram[:])
        else: raise ValueError("panel command must be key, tap or capture")
        with (args.out / "panel-events.jsonl").open("a") as events:
            events.write(json.dumps(dict(guest_seconds=ns/1e9, command=command))+"\n")
    def tick():
        panel()
        if state["ns"]//1_000_000_000 != state.get("heartbeat"):
            state["heartbeat"] = state["ns"]//1_000_000_000
            print(f"{state['ns']} PC {uc.reg_read(UC_ARM_REG_PC):08x}", file=mmio, flush=True)
        state["irq"] = lib.model_tick(model, state["ns"])
        state["next_ns"] = lib.model_next(model)
        if 0x2007b974 in seen and state["rx_at"] is None and lib.model_stat(model,0)>0:
            state["rx_at"] = state["ns"] + 3_000_000_000
        if args.boot_only: return
        at = state["rx_at"]
        if at is None or state["ns"] < at: return
        age = (state["ns"] - at) / 1e9
        if args.history_only:
            if not state.get('history_started'):
                capture('restored')
                state['history_started'] = age
            if age >= args.dv_review_seconds:
                state['done'] = True
            return
        if args.dv:
            started = state.get("dv_started")
            if started is not None:
                if age >= started + 6 and not state.get("loss_started"):
                    capture("clean-post")
                    (args.out / "clean-post.ram").write_bytes(ram[:])
                    assert (lib.model_stat(model,10), lib.model_stat(model,11), lib.model_stat(model,12),
                            lib.model_stat(model,13), lib.model_stat(model,15)) == (1,126,1,0,0), "clean receive/end failed"
                    lib.model_dv_start(model, True)
                    state["loss_started"] = age
                if state.get("loss_started") and age >= state["loss_started"] + 6 + args.dv_review_seconds:
                    state["done"] = True
            step = int(age)
            if step != state["step"]:
                state["step"] = step
                if step == 0:
                    send("05 00 00 50 45 01")
                elif step == 1: send("06 17 01")
                else: send("04")
                if step >= 3 and state.get("dv_started") is None and lib.model_stat(model,9) == 0x17:
                    capture("before")
                    (args.out / "before.ram").write_bytes(ram[:])
                    lib.model_dv_start(model, False); state["dv_started"] = age
                trace(f"DV step {step}: mode={lib.model_stat(model,9):02x} header={lib.model_stat(model,10)} frames={lib.model_stat(model,11)} end={lib.model_stat(model,12)} operating={lib.model_stat(model,14):012x}")
                if step >= 3:
                    capture(f"dv-{step}")
            if pending:
                packet=bytes(pending); used=lib.model_civ(model,packet,len(packet)); del pending[:used]
            for _ in range(4096):
                b=lib.model_civ_take(model)
                if b < 0: break
                replies.append(b)
            return
        step = int(age)
        if step != state["step"]:
            state["step"] = step
            if step == 0:
                lib.model_enable(model)
                lib.model_scope_key(model, state["ns"], True); state["scope_down"] = True
                send("14 01 02 55"); send("14 03 00 00"); send("05 00 00 10 14 00")
            if step in (1, 3, 6, 10, 13): send("03"); send("04")
            if step == 4: send("05 00 40 10 14 00")
            if step == 9: send("05 00 00 10 14 00")
            trace(f"RX step {step}: RF={lib.model_stat(model,0)} observed CI-V={lib.model_stat(model,8)} level={lib.model_stat(model,2)} scope rows={lib.model_stat(model,3)}")
        if state["scope_down"] and age >= 0.15:
            lib.model_scope_key(model, state["ns"], False); state["scope_down"] = False
        if pending:
            packet = bytes(pending)
            used = lib.model_civ(model, packet, len(packet)); del pending[:used]
        for _ in range(4096):
            b = lib.model_civ_take(model)
            if b < 0: break
            replies.append(b)
        hz = lib.model_stat(model,8)
        if hz: frequencies.add(hz)
        n = lib.model_pcm(model, pcm, len(pcm))
        if 2 <= age < 4: audio[0].extend(pcm[:n])
        if 7 <= age < 9: audio[1].extend(pcm[:n])
        if 12 <= age < 14: audio[2].extend(pcm[:n])
        if 2 <= age < 4: published.update(ram[0x3e1bb8:0x3e1bb8+475])
        if age >= 14: state["done"] = True
    def read(uc, offset, size, base):
        addr = base + offset
        value = lib.model_read(model, state["ns"], addr, size)
        state["irq"] = lib.model_irq(model)
        state["next_ns"] = lib.model_next(model)
        if addr == 0xe800e004 and state["rx_at"] is None:
            print(f"{state['ns']} R {addr:08x} {size} {value:08x}", file=mmio)
        return value
    def write(uc, offset, size, value, base):
        addr = base + offset
        lib.model_write(model, state["ns"], addr, size, value)
        state["irq"] = lib.model_irq(model)
        state["next_ns"] = lib.model_next(model)
        if addr == 0xe800e004 and state["rx_at"] is None:
            print(f"{state['ns']} W {addr:08x} {size} {value:08x}", file=mmio)
        if 0xe8200000 <= addr < 0xe820e000 or 0xfcfe1000 <= addr < 0xfcfe1010 or addr == 0xe800e804:
            key = (addr, value)
            if key not in dma:
                dma[key] = 1
                print(f"{state['ns']} {uc.reg_read(UC_ARM_REG_PC):08x} W {addr:08x} {size} {value:08x}", file=mmio, flush=True)
    for base, size in [(0x04000000, 0x1000), (0x08000000, 0x10000),
                       (0x3fe00000, 0x200000), (0xe8000000, 0x900000), (0xfc000000, 0x4000000)]:
        if native is None: uc.mmio_map(base, size, read, base, write, base)
        else: native.map(base, size)

    def exception(vector, mode, lr):
        old = uc.reg_read(UC_ARM_REG_CPSR)
        uc.reg_write(UC_ARM_REG_CPSR, (old & ~0x3f) | mode | 0x80)
        uc.reg_write(UC_ARM_REG_SPSR, old)
        uc.reg_write(UC_ARM_REG_LR, lr)
        sctlr = uc.cpr_read(15, 0, 1, 0, 0, 0, False)
        vbar = 0xffff0000 if sctlr & (1 << 13) else uc.cpr_read(15, 0, 12, 0, 0, 0, False)
        uc.reg_write(UC_ARM_REG_PC, vbar + vector)
    def fault(kind, address=None, size=None):
        sync_clock()
        fault_pc = uc.reg_read(UC_ARM_REG_PC)
        try: instruction = int.from_bytes(uc.mem_read(fault_pc,4), "little")
        except UcError: instruction = 0
        # ARM immediate single-data-transfer: record its effective address.
        # Unicorn's internal data-abort path can leave DFAR unset.
        if kind == "exception-4" and instruction & 0x0e000000 == 0x04000000:
            rn = (instruction >> 16) & 15
            base = (fault_pc+8 if rn == 15 else uc.reg_read(
                UC_ARM_REG_SP if rn == 13 else UC_ARM_REG_LR if rn == 14 else UC_ARM_REG_R0+rn))
            offset = instruction & 0xfff if instruction & (1<<24) else 0
            address = (base + (offset if instruction & (1<<23) else -offset)) & 0xffffffff
            size = 1 if instruction & (1<<22) else 4
        state["fault"] = dict(kind=kind, address=address, size=size,
            pc=uc.reg_read(UC_ARM_REG_PC), lr=uc.reg_read(UC_ARM_REG_LR),
            sp=uc.reg_read(UC_ARM_REG_SP), cpsr=uc.reg_read(UC_ARM_REG_CPSR),
            registers=[uc.reg_read(UC_ARM_REG_R0+i) for i in range(13)],
            cp15={name: uc.cpr_read(15,0,crn,crm,op,0,False) for name,crn,crm,op in
                  [("sctlr",1,0,0),("dfsr",5,0,0),("ifsr",5,0,1),("dfar",6,0,0),("ifar",6,0,2)]})
        (args.out / "fault.json").write_text(json.dumps(state["fault"], indent=2)+"\n")
        (args.out / "fault.ram").write_bytes(ram[:])
    def invalid(uc, access, address, size, value, _):
        fault(f"memory-{access}", address, size)
        return False
    uc.hook_add(UC_HOOK_MEM_INVALID, invalid)
    def intr(uc, number, _):
        sync_clock()
        if number == 2:  # SWI/SVC: PC already points beyond the instruction
            state["svc"] += 1
            if state["svc"] == 10: trace("RTOS: ten SVC calls")
            state["pending"] = (8, 0x13, uc.reg_read(UC_ARM_REG_PC))
        elif number == 1:  # undefined / lazy VFP context trap
            state["pending"] = (4, 0x1b, uc.reg_read(UC_ARM_REG_PC) + 4)
        else:
            fault(f"exception-{number}")
            raise RuntimeError(f"unexpected ARM exception {number} pc={uc.reg_read(UC_ARM_REG_PC):08x}")
        uc.emu_stop()
    def block(uc, pc, size, _):
        state["blocks"] += 1
        state["instructions"] += max(1, size // 4)
        state["ns"] += max(1, size // 4) * args.instruction_ns  # deterministic, not a performance measurement
        if pc in marks and pc not in seen:
            seen.add(pc); trace(marks[pc])
        if state["ns"] >= state["next_ns"]: tick()
        if state["done"]: uc.emu_stop(); return
        if state["irq"] and not uc.reg_read(UC_ARM_REG_CPSR) & 0x80:
            state["pending"] = (0x18, 0x12, pc + 4)
            state["irq_count"] += 1
            uc.emu_stop()

    def warning(uc, pc, size, _):
        sync_clock()
        state["version_warning"] = uc.reg_read(UC_ARM_REG_R0)
        (args.out / "warning.json").write_text(json.dumps(dict(
            pc=pc, kind=state["version_warning"], guest_seconds=state["ns"]/1e9))+"\n")
        raise AssertionError(f"firmware version warning {state['version_warning']} at {pc:08x}")
    uc.hook_add(UC_HOOK_CODE, warning, begin=0x20043150, end=0x20043150)
    comparisons = []
    def compared(uc, pc, size, _):
        sync_clock()
        a,b,n = [uc.reg_read(r) for r in (UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2)]
        row = dict(pc=pc, actual_address=a, expected_address=b,
                   actual=bytes(uc.mem_read(a,n)).hex(), expected=bytes(uc.mem_read(b,n)).hex())
        comparisons.append(row)
        (args.out / "comparisons.json").write_text(json.dumps(comparisons,indent=2)+"\n")
    for pc in (0x20079a00,0x20079a18,0x20079a30,0x20079a58,0x20079a74,0x20079a90,0x20079aac):
        uc.hook_add(UC_HOOK_CODE, compared, begin=pc, end=pc)
    def watch(uc, pc, size, _):
        sync_clock()
        if pc not in seen:
            seen.add(pc); trace(marks[pc])
    for pc in marks:
        uc.hook_add(UC_HOOK_CODE, watch, begin=pc, end=pc)
    if native is None: uc.hook_add(UC_HOOK_BLOCK, block, begin=0x20000000, end=0x209fffff)
    uc.hook_add(UC_HOOK_INTR, intr)
    uc.reg_write(UC_ARM_REG_CPSR, 0xd3)
    uc.reg_write(UC_ARM_REG_PC, 0x18000000)
    start = time.monotonic()
    try:
        while state["ns"] < args.seconds * 1e9 and not state["done"]:
            pc = uc.reg_read(UC_ARM_REG_PC)
            if native is not None: native.clock.ns = state["ns"]
            try:
                uc.emu_start(pc | ((uc.reg_read(UC_ARM_REG_CPSR) >> 5) & 1), 0, count=100000)
            except UcError as error:
                sync_clock()
                fault_pc = uc.reg_read(UC_ARM_REG_PC)
                opcode = int.from_bytes(uc.mem_read(fault_pc, 4), "little")
                if error.errno == UC_ERR_INSN_INVALID and opcode in (0xe320f002, 0xe320f003):
                    # Unicorn reports an idle exit as INSN_INVALID. Execute
                    # WFE/WFI's architectural wait, never a guest-code patch.
                    uc.reg_write(UC_ARM_REG_PC, fault_pc + 4)
                elif error.errno == UC_ERR_INSN_INVALID:
                    state["undefined"] += 1
                    if state["undefined"] > 100:
                        raise RuntimeError("repeated undefined instruction traps") from error
                    fault_pc = uc.reg_read(UC_ARM_REG_PC)
                    trace(f"undefined/VFP trap at {fault_pc:08x}")
                    state["pending"] = (4, 0x1b, fault_pc + 4)
                else:
                    raise RuntimeError(f"{error}; pc={uc.reg_read(UC_ARM_REG_PC):08x}, guest={state['ns']/1e9:.6f}s") from error
            sync_clock()
            if native is not None and native.clock.pending_irq:
                assert state["pending"] is None, "two concurrent CPU exceptions"
                state["pending"] = (0x18, 0x12, uc.reg_read(UC_ARM_REG_PC)+4)
                native.clock.pending_irq = 0
            if state["pending"]:
                exception(*state["pending"]); state["pending"] = None
            else:
                # WFI stops Unicorn; advance only to the next real board event.
                state["ns"] = max(state["ns"], min(state["ns"] + 100_000, lib.model_next(model)))
                tick()
            if native is not None:
                tick()
                native.clock.ns = state["ns"]

            if time.monotonic() - start > args.wall_seconds: raise AssertionError(f"host run exceeded {args.wall_seconds:g} s wall limit at {state['ns']/1e9:.6f} guest s")
        trace(f"end PC={uc.reg_read(UC_ARM_REG_PC):08x} IRQ={state['irq_count']}")
        assert set(marks) <= seen, f"missing milestones: {set(marks) - seen}"
        if args.boot_only:
            assert args.seconds >= 40, "boot regression must run beyond the original 36 s abort"
            assert lib.model_stat(model,0) > 0, "firmware never tuned the receiver"
            assert lib.model_stat(model,20) >= 0x20000000, "native LCD absent"
            assert state.get("version_warning") is None, "firmware version warning"
            state["done"] = True
            capture("boot")
            print("PASS: stock cold boot, tuned receiver/LCD, no version warning or unexpected exception", flush=True)
            return
        assert state["done"], "RX sequence did not finish"
        sys.path.insert(0, str(repo / 'tools'))
        from coverage_705_history import retained
        if args.history_only:
            assert lib.model_stat(model,10) == 0, 'history restart injected RF'
            capture('history-restored')
            rows = retained((args.out/'history-restored.eeprom').read_bytes(), ram[:])
            assert rows == retained(args.eeprom.read_bytes()), 'restart changed received history'
            (args.out/'history.json').write_text(json.dumps(rows,indent=2)+'\n')
            print('PASS: CPU reboot rebuilt both history entries and timestamps from EEPROM without RF; LCD acceptance separate', flush=True)
            return
        if args.dv:
            assert lib.model_stat(model,9) == 0x17, "firmware did not select DV"
            assert lib.model_stat(model,10) == 2, "no decoded headers"
            assert lib.model_stat(model,11) == 252, "lost DV frames"
            assert lib.model_stat(model,12) == 2 and lib.model_stat(model,13) == 0, "bad end/backpressure"
            assert lib.model_stat(model,15) == 0, "receiver stuck active after loss"
            sys.path.insert(0, str(repo / "tools"))
            from coverage_705_dv import fresh_data
            before_data = (args.out / "before.ram").read_bytes()
            clean_data = (args.out / "clean-post.ram").read_bytes()
            fresh_data(before_data, clean_data, b"N0CALL  ", b"IC705 RX ONLY TEST  ")
            fresh_data(clean_data, ram[:], b"N0LOSS  ", b"IC705 ABRUPT LOSS   ")
            # The firmware's index packs eight 7-bit characters into seven
            # bytes. Full records live in EEPROM; arbitrary ASCII RAM copies
            # cannot establish history retention.
            capture('history-post')
            rows = retained((args.out/'history-post.eeprom').read_bytes(), ram[:])
            (args.out/'history.json').write_text(json.dumps(rows,indent=2)+'\n')
            print("PARTIAL: both fixtures retained with timestamps in EEPROM and firmware history index; native LCD popup/list acceptance remains unqualified", flush=True)
            return
        assert {14_100_000, 14_104_000} <= frequencies, f"CI-V tuning replies: {frequencies}; {replies.hex()}"
        import math
        def power(samples):
            assert samples, "no speaker PCM"
            return sum(v*v for v in samples) / len(samples)
        def tone(samples, hz):
            re = sum(v*math.cos(math.tau*hz*n/48000) for n,v in enumerate(samples))
            im = sum(v*math.sin(math.tau*hz*n/48000) for n,v in enumerate(samples))
            return 2*math.hypot(re,im)/len(samples)
        for samples in (audio[0],audio[2]):
            assert tone(samples,750)>1000 and tone(samples,2250)>500, "missing fixture tones in speaker PCM"
        assert power(audio[1]) < power(audio[0])*0.01, "CI-V retune did not reject the captured channel"
        assert len(published)>4, f"flat firmware scope: {published}"
        assert lib.model_stat(model,3)>0
        print(f"PASS: real firmware CI-V retunes chain, two speaker tones and {len(published)} firmware scope levels", flush=True)
    finally:
        capture("final")
        if args.dv or args.boot_only or args.history_only:
            (args.out / "final.ram").write_bytes(ram[:])
            (args.out / "state.json").write_text(json.dumps({
                "guest_seconds": state["ns"]/1e9, "version_warning": state.get("version_warning"),
                "pc": uc.reg_read(UC_ARM_REG_PC), "irq_count": state["irq_count"], "sequence_finished": state["done"],
                "if_commands": lib.model_stat(model,30), "if_replies": lib.model_stat(model,32),
                "config_bytes": lib.model_stat(model,33), "dsp_running": bool(lib.model_stat(model,37)),
                "fpga_configured": bool(lib.model_stat(model,38)),
                "headers": lib.model_stat(model,10), "frames": lib.model_stat(model,11),
                "ends": lib.model_stat(model,12), "dropped": lib.model_stat(model,13),
                "active": bool(lib.model_stat(model,15)),
                "native_popup_history_accepted": False}, indent=2)+"\n")
        mmio.close()
        uc._Uc__finalizer()
        lib.model_free(model)

if __name__ == "__main__":
    main()
