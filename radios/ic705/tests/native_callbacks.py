"""Register this project's Rust Board callbacks through Unicorn's public C ABI.

Only callback signatures and the engine handle come from the installed binding;
no emulator implementation is read or embedded.
"""
import ctypes as C
from unicorn import UC_HOOK_BLOCK
from unicorn.unicorn_py3.unicorn import uclib


class Clock(C.Structure):
    _fields_ = [(name, C.c_uint64) for name in
                ('ns', 'next_ns', 'blocks', 'instructions', 'irq_count', 'instruction_ns')] + [
                ('irq', C.c_uint32), ('pending_irq', C.c_uint32), ('error', C.c_int32)]


class NativeCallbacks:
    def __init__(self, uc, lib, model, instruction_ns):
        self.uc, self.lib, self.model = uc, lib, model
        lib.model_native_clock.argtypes = [C.c_void_p, C.c_void_p, C.c_void_p, C.c_uint64]
        lib.model_native_clock.restype = C.POINTER(Clock)
        lib.model_native_region.argtypes = [C.c_void_p, C.c_uint32]
        lib.model_native_region.restype = C.c_void_p
        self.clock = lib.model_native_clock(model, C.cast(uclib.uc_reg_read, C.c_void_p),
            C.cast(uclib.uc_emu_stop, C.c_void_p), instruction_ns).contents
        self.hook = C.c_size_t()
        error = uclib.uc_hook_add(uc._uch, C.byref(self.hook), UC_HOOK_BLOCK,
            C.cast(lib.model_native_block, C.c_void_p), model, 0x20000000, 0x209fffff)
        if error: raise RuntimeError(f'uc_hook_add: {error}')

    def map(self, base, size):
        region = self.lib.model_native_region(self.model, base)
        error = uclib.uc_mmio_map(self.uc._uch, base, size,
            C.cast(self.lib.model_native_read, C.c_void_p), region,
            C.cast(self.lib.model_native_write, C.c_void_p), region)
        if error: raise RuntimeError(f'uc_mmio_map: {error}')
