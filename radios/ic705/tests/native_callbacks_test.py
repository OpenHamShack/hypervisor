"""Firmware-free parity: timed DSP reply, byte MMIO and an unmasked GIC IRQ.

The ARM program below is original test code, not extracted firmware.
"""
import ctypes as C
import mmap
import os
from pathlib import Path
import struct
import unittest
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_ARM, UC_PROT_ALL, UC_HOOK_BLOCK, UC_HOOK_CODE
from unicorn.arm_const import UC_CPU_ARM_CORTEX_A9, UC_ARM_REG_CPSR, UC_ARM_REG_PC, UC_ARM_REG_R0
from native_callbacks import NativeCallbacks, Clock

ROOT = Path(__file__).resolve().parents[3]
MODEL = ROOT/'target/x86_64-unknown-linux-gnu/release/examples/libfirmware_host.so'


def program():
    words, loads = [], []
    def literal(reg, value):
        loads.append((len(words), reg, value)); words.append(0)
    literal(0, 0xfcfe321c)               # GPIO PPR7, DSP ready in bit 6
    poll = len(words)
    words += [0xe1d010b0, 0xe3110040]    # LDRH r1,[r0]; TST r1,#0x40
    at = len(words)
    words.append(0x0a000000 | ((poll-at-2) & 0xffffff))
    literal(0, 0xe800e000)               # RSPI3
    words += [0xe3a010e8, 0xe5c01000, 0xe3a010ff]
    words += [0xe5c01004]*4              # clock four reply bytes
    words += [0xe5d00004 | (reg << 12) for reg in range(4,8)]
    words += [0xe3a01008, 0xe5c01000]
    literal(0, 0xe800e800)               # new non-instant SPI4 completion
    words += [0xe3a010c8, 0xe5c01000, 0xe3a01003]
    arm = 0x20010000 + len(words)*4
    words += [0xe5c01004, 0xe3a08a01, 0xe2588001, 0x1afffffd]
    literal(0, 0xe8201f00)               # GICD software interrupt, self SGI 3
    words += [0xe3a02402, 0xe3822003, 0xe5802000, 0xeaffffff]
    words += [0xe3a0800a, 0xe2588001, 0x1afffffd]
    stop = 0x20010000 + len(words)*4
    for index, reg, value in loads:
        words[index] = 0xe59f0000 | (reg << 12) | (len(words)*4-index*4-8)
        words.append(value)
    return struct.pack('<'+'I'*len(words), *words), stop, arm


def execute(fast, instruction_ns):
    lib = C.CDLL(str(Path(os.getenv('ICOM705_HOST_MODEL', MODEL)).resolve()))
    ptr, u64, u32, u8 = C.c_void_p, C.c_uint64, C.c_uint32, C.c_uint8
    for name, args, result in [
        ('model_new',[ptr,ptr,ptr],ptr), ('model_free',[ptr],None),
        ('model_read',[ptr,u64,u32,u8],u32), ('model_write',[ptr,u64,u32,u8,u32],None),
        ('model_tick',[ptr,u64],C.c_bool), ('model_next',[ptr],u64),
        ('model_irq',[ptr],C.c_bool), ('model_stat',[ptr,u32],u64)]:
        fn = getattr(lib,name); fn.argtypes=args; fn.restype=result
    memory = [mmap.mmap(-1,n<<20) for n in (10,16,2)]
    address = lambda m: C.addressof(C.c_char.from_buffer(m))
    host = lib.model_new(*(address(m) for m in memory))
    cpu = Uc(UC_ARCH_ARM, UC_MODE_ARM)
    cpu.ctl_set_cpu_model(UC_CPU_ARM_CORTEX_A9)
    cpu.mem_map_ptr(0x20000000,len(memory[0]),UC_PROT_ALL,address(memory[0]))
    wire, stop, arm = program()
    cpu.mem_write(0x20010000,wire)
    cpu.reg_write(UC_ARM_REG_CPSR,0x13)
    def write(a,n,v): lib.model_write(host,0,a,n,v)
    for offset,value in [(0,0),(0,8),(2,0x20),(10,1),(11,0x20),(12,0),(13,0),(14,0),(8,0)]:
        write(0xe800e000+offset,1,value)
    write(0xe800e010,2,0xe70c)
    for offset,value in [(0x20,0xf2),(0x20,0x32),(0,0xe8),(4,0xe0),(4,0),(4,0),(4,0)]:
        write(0xe800e000+offset,1,value)
    for _ in range(4): lib.model_read(host,0,0xe800e004,1)
    write(0xe800e000,1,8)
    write(0xe8201000,4,1); write(0xe8202000,4,1); write(0xe8202004,4,255)
    write(0xe8201100,4,1<<3)
    write(0xe8201120,4,1<<27)  # SPRI4 = 283
    for offset,value in [(0,8),(10,1),(11,0x20),(0x20,0xf0),(0x20,0x30)]:
        write(0xe800e800+offset,1,value)
    write(0xe800e810,2,0xe70c)
    engine = NativeCallbacks(cpu,lib,host,instruction_ns) if fast else None
    clock = engine.clock if engine else Clock(instruction_ns=instruction_ns, next_ns=lib.model_next(host))
    def read(uc,offset,size,base):
        value = lib.model_read(host,clock.ns,base+offset,size)
        clock.irq = lib.model_irq(host)
        clock.next_ns = lib.model_next(host)
        return value
    def store(uc,offset,size,value,base):
        lib.model_write(host,clock.ns,base+offset,size,value)
        clock.irq = lib.model_irq(host)
        clock.next_ns = lib.model_next(host)
    def block(uc,pc,size,_):
        n=max(1,size//4); clock.ns+=n*instruction_ns; clock.blocks+=1; clock.instructions+=n
        if clock.ns >= clock.next_ns:
            clock.irq=lib.model_tick(host,clock.ns); clock.next_ns=lib.model_next(host)
        if clock.irq and not uc.reg_read(UC_ARM_REG_CPSR)&0x80:
            clock.pending_irq=1; clock.irq_count+=1; uc.emu_stop()
    if engine is None: cpu.hook_add(UC_HOOK_BLOCK,block,begin=0x20000000,end=0x209fffff)
    for base,size in [(0xfcfe3000,0x1000),(0xe800e000,0x1000),(0xe8201000,0x2000)]:
        if engine: engine.map(base,size)
        else: cpu.mmio_map(base,size,read,base,store,base)
    irqs=[]
    armed=[]
    cpu.hook_add(UC_HOOK_CODE,lambda *_: armed.append(clock.ns),begin=arm,end=arm)
    try:
        pc=0x20010000
        for _ in range(100):
            cpu.emu_start(pc,stop,count=100000)
            pc=cpu.reg_read(UC_ARM_REG_PC)
            assert not clock.error
            if clock.pending_irq:
                ack=lib.model_read(host,clock.ns,0xe820200c,4)
                irqs.append((clock.ns,pc,ack))
                if ack==283:
                    assert lib.model_read(host,clock.ns,0xe800e804,1)==0xff
                    lib.model_write(host,clock.ns,0xe800e800,1,8)
                lib.model_write(host,clock.ns,0xe8202010,4,ack)
                clock.irq=lib.model_tick(host,clock.ns)
                clock.next_ns=lib.model_next(host); clock.pending_irq=0
            if pc == stop: break
        else: raise AssertionError('synthetic program did not finish')
        regs=tuple(cpu.reg_read(UC_ARM_REG_R0+i) for i in range(9))
        assert regs[4:8] == (0xf0,ord('3'),ord('0'),ord('6')), regs
        assert [row[2] for row in irqs]==[283,3], irqs
        assert 0 < irqs[0][0]-armed[0] <= 20_000, (armed,irqs)
        assert lib.model_stat(host,32)==1
        return (regs,irqs,clock.ns,clock.blocks,clock.instructions,clock.irq_count)
    finally:
        cpu._Uc__finalizer(); lib.model_free(host)
        for m in memory: m.close()


class NativeParity(unittest.TestCase):
    def test_cpu_restart_bridge_preserves_all_physical_eeprom_halves(self):
        lib = C.CDLL(str(Path(os.getenv('ICOM705_HOST_MODEL', MODEL)).resolve()))
        ptr=C.c_void_p
        lib.model_new_with_eeprom.argtypes=[ptr,ptr,ptr,ptr,C.c_size_t]
        lib.model_new_with_eeprom.restype=ptr
        lib.model_eeprom.argtypes=[ptr,ptr,C.c_size_t]
        lib.model_eeprom.restype=C.c_size_t
        lib.model_free.argtypes=[ptr]
        memory=[mmap.mmap(-1,n<<20) for n in (10,16,2)]
        address=lambda m:C.addressof(C.c_char.from_buffer(m))
        original=bytearray(262144)
        for offset in (0,65535,65536,131071,131072,196607,196608,262143):
            original[offset]=(offset//65536+1)*17
        seed=bytes(original)
        host=lib.model_new_with_eeprom(*(address(m) for m in memory),seed,len(seed))
        try:
            short=C.create_string_buffer(b'unchanged')
            self.assertEqual(lib.model_eeprom(host,short,len(short)),len(seed))
            self.assertEqual(short.value,b'unchanged')
            captured=C.create_string_buffer(len(seed))
            self.assertEqual(lib.model_eeprom(host,captured,len(captured)),len(seed))
            self.assertEqual(captured.raw,seed)
        finally:
            lib.model_free(host)
            for m in memory:m.close()

    def test_callbacks_preserve_device_deadlines_mmio_values_and_irq_boundary(self):
        for ns in (2,32):
            with self.subTest(instruction_ns=ns):
                self.assertEqual(execute(False,ns),execute(True,ns))


if __name__=='__main__': unittest.main()
