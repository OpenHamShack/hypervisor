//! Direct callbacks into the existing Board, using Unicorn's public C ABI.
//! No engine implementation or firmware instruction is included here.
//! MMIO republishes deadlines: a newly armed frame can precede the cached event.
use super::Host;
use std::ffi::c_void;

type ReadReg = unsafe extern "C" fn(*mut c_void, i32, *mut c_void) -> i32;
type Stop = unsafe extern "C" fn(*mut c_void) -> i32;
pub struct Api {
    read: ReadReg,
    stop: Stop,
}
#[repr(C)]
#[derive(Default)]
pub struct Clock {
    pub ns: u64,
    pub next_ns: u64,
    pub blocks: u64,
    pub instructions: u64,
    pub irq_count: u64,
    pub instruction_ns: u64,
    pub irq: u32,
    pub pending_irq: u32,
    pub error: i32,
}
pub struct Region {
    host: *mut Host,
    base: u32,
}

#[unsafe(no_mangle)]
unsafe extern "C" fn model_native_clock(
    h: *mut Host,
    read: ReadReg,
    stop: Stop,
    instruction_ns: u64,
) -> *mut Clock {
    let h = unsafe { &mut *h };
    h.cpu = Some(Api { read, stop });
    h.clock.instruction_ns = instruction_ns;
    h.clock.next_ns = h.board.next_event_ns().unwrap_or(u64::MAX);
    &mut h.clock
}
#[unsafe(no_mangle)]
unsafe extern "C" fn model_native_region(h: *mut Host, base: u32) -> *mut Region {
    let host = unsafe { &mut *h };
    host.regions.push(Box::new(Region { host: h, base }));
    &mut **host.regions.last_mut().unwrap()
}
#[unsafe(no_mangle)]
unsafe extern "C" fn model_native_read(
    _uc: *mut c_void,
    offset: u64,
    size: u32,
    region: *mut Region,
) -> u64 {
    let r = unsafe { &*region };
    let ns = unsafe { (*r.host).clock.ns };
    let v = unsafe { super::model_read(r.host, ns, r.base + offset as u32, size as u8) };
    unsafe {
        (*r.host).clock.irq = u32::from((*r.host).board.irq_line());
        (*r.host).clock.next_ns = (*r.host).board.next_event_ns().unwrap_or(u64::MAX);
    }
    u64::from(v)
}
#[unsafe(no_mangle)]
unsafe extern "C" fn model_native_write(
    _uc: *mut c_void,
    offset: u64,
    size: u32,
    value: u64,
    region: *mut Region,
) {
    let r = unsafe { &*region };
    let ns = unsafe { (*r.host).clock.ns };
    unsafe {
        super::model_write(r.host, ns, r.base + offset as u32, size as u8, value as u32);
    }
    unsafe {
        (*r.host).clock.irq = u32::from((*r.host).board.irq_line());
        (*r.host).clock.next_ns = (*r.host).board.next_event_ns().unwrap_or(u64::MAX);
    }
}
#[unsafe(no_mangle)]
unsafe extern "C" fn model_native_block(uc: *mut c_void, _pc: u64, size: u32, host: *mut Host) {
    let due = {
        let h = unsafe { &mut *host };
        let n = u64::from((size / 4).max(1));
        h.clock.blocks += 1;
        h.clock.instructions += n;
        h.clock.ns += n * h.clock.instruction_ns;
        h.clock.ns >= h.clock.next_ns
    };
    if due {
        let ns = unsafe { (*host).clock.ns };
        unsafe {
            super::model_tick(host, ns);
        }
    }
    let h = unsafe { &mut *host };
    if h.clock.irq == 0 {
        return;
    }
    let api = h.cpu.as_ref().unwrap();
    let mut cpsr = 0u32;
    // UC_ARM_REG_CPSR = 3 in the public ARM register enumeration.
    let error = unsafe { (api.read)(uc, 3, (&mut cpsr as *mut u32).cast()) };
    if error != 0 {
        h.clock.error = error;
        unsafe {
            (api.stop)(uc);
        }
    } else if cpsr & 0x80 == 0 {
        h.clock.pending_irq = 1;
        h.clock.irq_count += 1;
        unsafe {
            (api.stop)(uc);
        }
    }
}
