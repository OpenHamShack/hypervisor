//! Host-only bridge to the production IC-7300 Board. CPU and DMA share RAM;
//! the front panel, DSP and FPGA retain their existing Board models.
//!
//! The Board-driving glue itself is `ic7300::pchost` (feature `pchost`),
//! shared with the in-process desktop app (apps/emulator); only the C ABI
//! stays here, and every exported function behaves as it did before that
//! move. `pc_run` includes this file as its `host` module.
pub(crate) use ic7300::pchost::Host;
use ic7300::pchost;
use std::slice;

pub(crate) fn new_host(ram: *mut u8, flash: *mut u8, eeprom: &[u8]) -> *mut Host {
    Box::into_raw(Box::new(pchost::new_host(ram, flash, eeprom)))
}

// The C ABI lets a CPU loop in another language execute the same Board.
// Callers keep the 10 MiB RAM and 8 MiB flash allocations alive until free.
#[unsafe(no_mangle)]
unsafe extern "C" fn model_new(
    ram: *mut u8,
    flash: *mut u8,
    eeprom: *const u8,
    len: usize,
) -> *mut Host {
    new_host(ram, flash, unsafe { slice::from_raw_parts(eeprom, len) })
}
#[unsafe(no_mangle)]
pub(crate) unsafe extern "C" fn model_free(h: *mut Host) {
    unsafe { drop(Box::from_raw(h)) };
}
#[unsafe(no_mangle)]
pub(crate) unsafe extern "C" fn model_read(h: *mut Host, ns: u64, addr: u32, size: u8) -> u32 {
    pchost::read(unsafe { &mut *h }, ns, addr, size)
}
#[unsafe(no_mangle)]
pub(crate) unsafe extern "C" fn model_write(
    h: *mut Host,
    ns: u64,
    addr: u32,
    size: u8,
    value: u32,
) {
    pchost::write(unsafe { &mut *h }, ns, addr, size, value);
}
#[unsafe(no_mangle)]
pub(crate) unsafe extern "C" fn model_tick(h: *mut Host, ns: u64) -> bool {
    pchost::tick(unsafe { &mut *h }, ns)
}
#[unsafe(no_mangle)]
unsafe extern "C" fn model_next(h: *mut Host) -> u64 {
    pchost::next_event_ns(unsafe { &*h })
}
#[unsafe(no_mangle)]
unsafe extern "C" fn model_irq(h: *mut Host) -> bool {
    pchost::irq(unsafe { &*h })
}
#[unsafe(no_mangle)]
pub(crate) unsafe extern "C" fn model_stat(h: *mut Host, which: u32) -> u64 {
    pchost::stat(unsafe { &*h }, which)
}

/// CI-V conformance driving: feed bytes to the REMOTE jack's single-wire
/// UART (`Board::civ_feed`, SCIF0) exactly as an external controller would,
/// and drain whatever the firmware answers with (`Board::civ_take`). No
/// different from radios/ic705/ic7610's own pair.
#[unsafe(no_mangle)]
unsafe extern "C" fn model_civ(h: *mut Host, p: *const u8, n: usize) -> usize {
    unsafe { &mut *h }.board.civ_feed(unsafe { slice::from_raw_parts(p, n) })
}

#[unsafe(no_mangle)]
unsafe extern "C" fn model_civ_take(h: *mut Host) -> i32 {
    unsafe { &mut *h }.board.civ_take().map_or(-1, |b| b as i32)
}

/// Emulator/test-only raw CI-V ingress (`tx-trace`): inject a command BODY
/// (e.g. `1C 00 01`, no framing) straight onto the REMOTE jack's receive
/// FIFO through `Board::trace_civ`, bypassing the host-edge `tx_guard`
/// allowlist that `model_civ`/`civ_feed` routes through. Returns 1 if the
/// frame was injected, 0 if the body is not an admitted TX-trace form (or
/// did not fit).
#[cfg(feature = "tx-trace")]
#[unsafe(no_mangle)]
unsafe extern "C" fn model_civ_raw(h: *mut Host, p: *const u8, n: usize) -> i32 {
    let body = unsafe { slice::from_raw_parts(p, n) };
    unsafe { &mut *h }.board.trace_civ(body) as i32
}

/// Press (`down`=true) or release a named front-panel key, so a test can
/// reach the menu/scope pages the plain boot never visits. `name` need not
/// be nul-terminated (Python's ctypes gives length-prefixed bytes); false
/// means the name is not a key this radio has (`Tables::lookup` miss), not
/// an error - the caller treats that as a usage bug in the test, not the
/// firmware.
#[unsafe(no_mangle)]
unsafe extern "C" fn model_key(
    h: *mut Host,
    ns: u64,
    name: *const u8,
    name_len: usize,
    down: bool,
) -> bool {
    use parts::fpctl::{Kind, Radio};
    let h = unsafe { &mut *h };
    let Ok(name) = (unsafe { std::str::from_utf8(slice::from_raw_parts(name, name_len)) }) else {
        return false;
    };
    let mut panel = h.board.panel();
    match panel.tables().lookup(Kind::Key, name) {
        Some(id) => {
            panel.key(ns, id, down);
            true
        }
        None => false,
    }
}

/// Finger down/moved at LCD pixel (x, y) (`down`=true), or lifted
/// (`down`=false, x/y ignored) - the touch half of `model_key`.
#[unsafe(no_mangle)]
unsafe extern "C" fn model_touch(h: *mut Host, ns: u64, x: i32, y: i32, down: bool) {
    pchost::panel_touch(unsafe { &mut *h }, ns, down.then_some((x, y)));
}
