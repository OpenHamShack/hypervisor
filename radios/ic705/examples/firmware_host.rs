//! Dlopen'ed cdylib: a plain C ABI over `ic705::pchost`'s Board wrapper,
//! for driving the production Board from another language's CPU loop.
//!
//! The wrapper logic itself (ic705::pchost) is shared with the in-process
//! desktop app (apps/emulator); only the C ABI - pointers, slices, no
//! panics across the boundary - stays here. Every exported function and
//! its behaviour is unchanged from before that move.
pub use ic705::pchost::Host;
use ic705::pchost;
use std::slice;

#[unsafe(no_mangle)]
extern "C" fn model_new(ram: *mut u8, flash: *mut u8, aux: *mut u8) -> *mut Host {
    new_host(ram, flash, aux, &[])
}

/// A CPU restart keeps the board's nonvolatile settings, including RX history.
/// The caller supplies an actual previous EEPROM capture, never seeded RX data.
#[unsafe(no_mangle)]
unsafe extern "C" fn model_new_with_eeprom(
    ram: *mut u8,
    flash: *mut u8,
    aux: *mut u8,
    eeprom: *const u8,
    len: usize,
) -> *mut Host {
    new_host(ram, flash, aux, unsafe { slice::from_raw_parts(eeprom, len) })
}

pub(crate) fn new_host(ram: *mut u8, flash: *mut u8, aux: *mut u8, eeprom: &[u8]) -> *mut Host {
    Box::into_raw(Box::new(pchost::new_host(ram, flash, aux, eeprom)))
}

#[unsafe(no_mangle)]
pub(crate) unsafe extern "C" fn model_eeprom(h: *mut Host, out: *mut u8, len: usize) -> usize {
    pchost::eeprom(unsafe { &*h }, unsafe { slice::from_raw_parts_mut(out, len) })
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
pub(crate) unsafe extern "C" fn model_write(h: *mut Host, ns: u64, addr: u32, size: u8, value: u32) {
    pchost::write(unsafe { &mut *h }, ns, addr, size, value);
}
#[unsafe(no_mangle)]
pub(crate) unsafe extern "C" fn model_tick(h: *mut Host, ns: u64) -> bool {
    pchost::tick(unsafe { &mut *h }, ns)
}
#[unsafe(no_mangle)]
pub(crate) unsafe extern "C" fn model_next(h: *mut Host) -> u64 {
    pchost::next_event_ns(unsafe { &*h })
}
#[unsafe(no_mangle)]
pub(crate) unsafe extern "C" fn model_irq(h: *mut Host) -> bool {
    pchost::irq(unsafe { &*h })
}

#[unsafe(no_mangle)]
unsafe extern "C" fn model_civ(h: *mut Host, p: *const u8, n: usize) -> usize {
    pchost::civ_feed(unsafe { &mut *h }, unsafe { slice::from_raw_parts(p, n) })
}
#[unsafe(no_mangle)]
unsafe extern "C" fn model_civ_take(h: *mut Host) -> i32 {
    pchost::civ_take(unsafe { &mut *h }).map_or(-1, i32::from)
}

#[unsafe(no_mangle)]
unsafe extern "C" fn model_enable(h: *mut Host) {
    pchost::enable(unsafe { &mut *h });
}
#[unsafe(no_mangle)]
unsafe extern "C" fn model_pcm(h: *mut Host, p: *mut i16, n: usize) -> usize {
    pchost::pcm(unsafe { &mut *h }, unsafe { slice::from_raw_parts_mut(p, n) })
}
#[unsafe(no_mangle)]
pub(crate) unsafe extern "C" fn model_stat(h: *mut Host, which: u32) -> u64 {
    pchost::stat(unsafe { &mut *h }, which)
}
#[unsafe(no_mangle)]
unsafe extern "C" fn model_scope_key(h: *mut Host, ns: u64, down: bool) {
    pchost::scope_key(unsafe { &mut *h }, ns, down);
}

/// Host fixture enters through the same I/Q Chain as file playback.
#[unsafe(no_mangle)]
unsafe extern "C" fn model_dv_enable(h: *mut Host) {
    pchost::dv_enable(unsafe { &mut *h });
}

#[unsafe(no_mangle)]
unsafe extern "C" fn model_dv_start(h: *mut Host, loss: bool) {
    pchost::dv_start(unsafe { &mut *h }, loss);
}

/// Receive acceptance uses only these non-keying panel controls.
#[unsafe(no_mangle)]
unsafe extern "C" fn model_panel_key(h: *mut Host, ns: u64, key: u8, down: bool) -> bool {
    pchost::legacy_panel_key(unsafe { &mut *h }, ns, key, down)
}

#[unsafe(no_mangle)]
unsafe extern "C" fn model_touch(h: *mut Host, ns: u64, x: i32, y: i32, down: bool) {
    pchost::legacy_touch(unsafe { &mut *h }, ns, x, y, down);
}
