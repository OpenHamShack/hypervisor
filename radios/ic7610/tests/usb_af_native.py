#!/usr/bin/env python3
"""Check the USB AF adapter's state contract against private Main 1.45.

Runs only the native SQL getter and checks settings descriptor metadata.
No full boot, device, network, firmware patch, or transmit routine is used.
The firmware is read in place; this script writes no firmware-derived files.
"""
import argparse
import hashlib
from pathlib import Path
import struct
import sys


def check(main):
    sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'tools'))
    from ic7610_factory import MAIN_SHA256
    from unicorn import Uc, UC_ARCH_ARM, UC_MODE_ARM
    from unicorn.arm_const import (UC_CPU_ARM_CORTEX_A9, UC_ARM_REG_CPSR,
        UC_ARM_REG_SP, UC_ARM_REG_LR, UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_PC)
    program = main.read_bytes()
    assert hashlib.sha256(program).hexdigest() == MAIN_SHA256, 'requires Main 1.45'
    for field, pointer, maximum in ((91, 0x20868d4a, 1), (93, 0x20868d4b, 255),
                                    (94, 0x20868d4f, 1)):
        words = struct.unpack_from('<10I', program, 0x2011e248 - 0x20005000 + 40*field)
        assert words[0] == pointer and words[1] & 255 == 1
        assert words[3:5] == (0, maximum)
    cpu = Uc(UC_ARCH_ARM, UC_MODE_ARM)
    cpu.ctl_set_cpu_model(UC_CPU_ARM_CORTEX_A9)
    cpu.mem_map(0x20000000, 10 << 20)
    cpu.mem_write(0x20005000, program)
    for gates in ([0, 0], [2, 0], [0, 2], [2, 2], [1, 3]):
        cpu.mem_write(0x20200045, bytes(gates))
        for rx in range(2):
            cpu.reg_write(UC_ARM_REG_CPSR, 0xd3)
            cpu.reg_write(UC_ARM_REG_SP, 0x209fe000)
            cpu.reg_write(UC_ARM_REG_LR, 0x209ff000)
            cpu.reg_write(UC_ARM_REG_R0, rx)
            cpu.reg_write(UC_ARM_REG_R1, 1)  # receiver-only, without speaker selection
            cpu.emu_start(0x2000ad78, 0x209ff000, count=1000)
            assert cpu.reg_read(UC_ARM_REG_PC) == 0x209ff000
            assert cpu.reg_read(UC_ARM_REG_R0) == ((gates[rx] >> 1) & 1)
    print('PASS: Main 1.45 USB AF field addresses/ranges and independent SQL-open bits')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--main', type=Path, required=True)
    check(parser.parse_args().main)
