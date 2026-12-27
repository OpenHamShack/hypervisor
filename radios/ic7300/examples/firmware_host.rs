//! Host-only bridge for the IC-7300: Unicorn (driven from Python) executes
//! ARM instructions against shared RAM/flash buffers it owns; every trapped
//! device access and timer event goes through the production `Board`, the
//! same model `hv` drives on the real Pi (notes/fwtry.md). This gives a
//! desktop-reproducible boot-to-panel run with no QEMU and no board: the
//! mirror of radios/ic7610/examples/firmware_host.rs, trimmed to what the
//! IC-7300's single CPU needs (no Front/SUB CPU split, no CS1/CS2 glue, no
//! layered CLUT compositing - GR2 is one direct RGB565 plane).
use hv_core::mmio::{Ctx, GuestMem};
use ic7300::board::Board;
use parts::fpctl::{Kind, Radio};
use std::slice;

/// Two raw guest regions, owned and `mmap`'d by the Python host and shared
/// with Unicorn by pointer (no copying, so DMA and CPU fetches see the same
/// bytes). Flash is read-only: nothing on this radio's boot path writes it.
struct Memory {
    ram: *mut u8,
    flash: *const u8,
}
impl Memory {
    fn ram_at(&self, a: u32, n: usize) -> Result<*mut u8, ()> {
        let off = a.checked_sub(0x2000_0000).ok_or(())?;
        if (off as usize).checked_add(n).ok_or(())? <= 10 << 20 {
            Ok(unsafe { self.ram.add(off as usize) })
        } else {
            Err(())
        }
    }
}
impl GuestMem for Memory {
    fn read(&mut self, a: u32, out: &mut [u8]) -> Result<(), ()> {
        if let Ok(p) = self.ram_at(a, out.len()) {
            out.copy_from_slice(unsafe { slice::from_raw_parts(p, out.len()) });
            return Ok(());
        }
        let off = a.checked_sub(0x1800_0000).ok_or(())?;
        if (off as usize).checked_add(out.len()).ok_or(())? <= 8 << 20 {
            out.copy_from_slice(unsafe {
                slice::from_raw_parts(self.flash.add(off as usize), out.len())
            });
            return Ok(());
        }
        Err(())
    }
    fn write(&mut self, a: u32, data: &[u8]) -> Result<(), ()> {
        let p = self.ram_at(a, data.len())?;
        unsafe { slice::from_raw_parts_mut(p, data.len()).copy_from_slice(data) };
        Ok(())
    }
}

struct Host {
    board: Board,
    mem: Memory,
}

#[unsafe(no_mangle)]
extern "C" fn model_new(
    ram: *mut u8,
    flash: *const u8,
    eeprom: *const u8,
    eeprom_len: usize,
    unix_time: i64,
) -> *mut Host {
    let eeprom = if eeprom.is_null() {
        &[][..]
    } else {
        unsafe { slice::from_raw_parts(eeprom, eeprom_len) }
    };
    let speaker = Box::leak(Box::new(hv_core::pcm::Ring::<65536>::new()));
    let mut board = Board::new(eeprom, unix_time, &[]);
    board.set_speaker(speaker);
    Box::into_raw(Box::new(Host { board, mem: Memory { ram, flash } }))
}

#[unsafe(no_mangle)]
unsafe extern "C" fn model_free(h: *mut Host) {
    unsafe { drop(Box::from_raw(h)) };
}

#[unsafe(no_mangle)]
unsafe extern "C" fn model_read(h: *mut Host, ns: u64, addr: u32, size: u8) -> u32 {
    let h = unsafe { &mut *h };
    h.board
        .read(&Ctx { now_ns: ns }, addr, size, &mut h.mem)
        .map_or(0, |r| r.0)
}

#[unsafe(no_mangle)]
unsafe extern "C" fn model_write(h: *mut Host, ns: u64, addr: u32, size: u8, value: u32) {
    let h = unsafe { &mut *h };
    h.board.write(&Ctx { now_ns: ns }, addr, size, value, &mut h.mem);
}

/// One timer tick: apply the (unchanging, during a passive boot) panel
/// lines, run every due device event, and report whether IRQ is asserted.
#[unsafe(no_mangle)]
unsafe extern "C" fn model_tick(h: *mut Host, ns: u64) -> bool {
    let h = unsafe { &mut *h };
    let ctx = Ctx { now_ns: ns };
    h.board.apply_lines(&ctx, &mut h.mem);
    h.board.run_due(&ctx, &mut h.mem);
    h.board.irq_line()
}

#[unsafe(no_mangle)]
unsafe extern "C" fn model_next(h: *mut Host) -> u64 {
    unsafe { &mut *h }.board.next_event_ns().unwrap_or(u64::MAX)
}

#[unsafe(no_mangle)]
unsafe extern "C" fn model_irq(h: *mut Host) -> bool {
    unsafe { &mut *h }.board.irq_line()
}

/// CI-V conformance driving (tools/ic7300_civ_native.py): feed bytes to the
/// REMOTE jack's single-wire UART (`Board::civ_feed`, SCIF0) exactly as an
/// external controller would, and drain whatever the firmware answers with
/// (`Board::civ_take`). No different from radios/ic705/ic7610's own pair.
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
/// allowlist that `model_civ`/`civ_feed` routes through and that silently
/// drops the IC-7300's PTT/DATA frames for 0x94. Returns 1 if the frame was
/// injected, 0 if the body is not an admitted TX-trace form (or did not fit).
/// The desktop keyed-TX campaign (tools/ic7300_civ_native.py TxTraceDriver)
/// uses this so the stock firmware's own `1C` handler actually runs.
#[cfg(feature = "tx-trace")]
#[unsafe(no_mangle)]
unsafe extern "C" fn model_civ_raw(h: *mut Host, p: *const u8, n: usize) -> i32 {
    let body = unsafe { slice::from_raw_parts(p, n) };
    unsafe { &mut *h }.board.trace_civ(body) as i32
}

/// Press (`down`=true) or release a named front-panel key, for
/// radios/ic7300/tests/display_regression.py to reach the menu/scope
/// pages the plain boot never visits. `name` need not be nul-terminated
/// (Python's ctypes gives length-prefixed bytes); false means the name is
/// not a key this radio has (`Tables::lookup` miss), not an error - the
/// Python side treats that as a usage bug in the test, not the firmware.
#[unsafe(no_mangle)]
unsafe extern "C" fn model_key(h: *mut Host, ns: u64, name: *const u8, name_len: usize, down: bool) -> bool {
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
/// (`down`=false, x/y ignored) - the touch half of `model_key`, for the
/// same reason.
#[unsafe(no_mangle)]
unsafe extern "C" fn model_touch(h: *mut Host, ns: u64, x: i32, y: i32, down: bool) {
    let h = unsafe { &mut *h };
    h.board.panel().touch(ns, down.then_some((x, y)));
}
