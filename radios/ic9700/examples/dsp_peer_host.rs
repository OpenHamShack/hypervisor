//! Host-only bridge: Unicorn executes instructions; the production Rust
//! Board handles every device access and DMA against the same memory.
use hv_core::mmio::{Ctx, GuestMem};
use ic9700::board::Board;
use ic9700::dvdsp::PeerEvent;
use std::slice;
#[cfg(feature = "regcat")]
#[path = "common/regcat_sink.rs"]
mod regcat_sink;

/// Register catalogue capture (feature regcat): start into a private
/// directory, label scenario steps, finish. tools/c55x_arm_peer.py --regcat.
#[cfg(feature = "regcat")]
#[unsafe(no_mangle)]
unsafe extern "C" fn model_regcat(op: u8, text: *const std::ffi::c_char) -> u64 {
    let text = if text.is_null() { "" } else { unsafe { std::ffi::CStr::from_ptr(text) }.to_str().unwrap_or("") };
    match op {
        0 => u64::from(regcat_sink::start(std::path::Path::new(text)).is_ok()),
        1 => { regcat_sink::mark(text); 1 }
        _ => regcat_sink::finish(),
    }
}
#[cfg(feature = "regcat")]
fn regcat_now(ns: u64) { regcat_sink::NOW.store(ns, std::sync::atomic::Ordering::Relaxed); }
#[cfg(not(feature = "regcat"))]
fn regcat_now(_: u64) {}

type PeerCallback = extern "C" fn(usize, u8, u64) -> u32;
// The diagnostic harness binds one Board/C5517 pair per host thread.
std::thread_local! {
    static DSP_BINDING: std::cell::Cell<Option<(usize, PeerCallback)>> = const { std::cell::Cell::new(None) };
    static DSP_FAULT: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
}
fn dsp_event(event: PeerEvent) -> u32 {
    let (kind, data) = match event {
        PeerEvent::Control(v) => (0, u64::from(v)),
        PeerEvent::Request => (1, 0),
        PeerEvent::Transfer(_, v) => (2, u64::from(v)),
    };
    let result = DSP_BINDING.with(|b| {
        let (h, callback) = b.get().expect("DSP binding");
        callback(h, kind, data)
    });
    if result & (1 << 31) != 0 {
        DSP_FAULT.with(|f| f.set(true));
        return 0;
    }
    result
}

#[unsafe(no_mangle)]
unsafe extern "C" fn model_bind_dsp(h: *mut Host, handle: usize, callback: PeerCallback) {
    DSP_BINDING.with(|b| b.set(Some((handle, callback))));
    DSP_FAULT.with(|f| f.set(false));
    let h = unsafe { &mut *h };
    h.board.parts.dsp.peer = Some(dsp_event);
    h.board.parts.dsp.set_control(h.board.parts.cpld.ctrl());
}

struct Memory {
    ram: *mut u8,
    flash: *mut u8,
    ext: *mut u8,
}
impl Memory {
    fn at(&self, a: u32, n: usize, write: bool) -> Result<*mut u8, ()> {
        for (base, size, p, ro) in [
            (0x20000000, 10 << 20, self.ram, false),
            (0x18000000, 16 << 20, self.flash, true),
            (0x0c000000, 8 << 20, self.ext, false),
        ] {
            if let Some(off) = a.checked_sub(base) {
                if off as usize + n <= size && (!ro || !write) {
                    return Ok(unsafe { p.add(off as usize) });
                }
            }
        }
        Err(())
    }
}
impl GuestMem for Memory {
    fn read(&mut self, a: u32, out: &mut [u8]) -> Result<(), ()> {
        unsafe {
            out.copy_from_slice(slice::from_raw_parts(
                self.at(a, out.len(), false)?,
                out.len(),
            ))
        };
        Ok(())
    }
    fn write(&mut self, a: u32, data: &[u8]) -> Result<(), ()> {
        unsafe {
            slice::from_raw_parts_mut(self.at(a, data.len(), true)?, data.len())
                .copy_from_slice(data)
        };
        Ok(())
    }
}
struct Host {
    board: Board,
    mem: Memory,
    bad_access: Option<(u32, bool)>,
}

#[cfg(feature = "dsp-c5517")]
fn host_ticks() -> u64 {
    static EPOCH: std::sync::OnceLock<std::time::Instant> = std::sync::OnceLock::new();
    EPOCH.get_or_init(std::time::Instant::now).elapsed().as_nanos() as u64
}

/// Caller retains immutable backing through model_free, as for the other
/// model memory spans. This selects the same backend as the Pi Board.
#[cfg(feature = "dsp-c5517")]
#[unsafe(no_mangle)]
unsafe extern "C" fn model_c5517(h: *mut Host, flash: *const u8, len: usize) -> bool {
    let dsp = &mut unsafe { &mut *h }.board.parts.dsp;
    dsp.firmware(unsafe { slice::from_raw_parts(flash, len) });
    dsp.bind_native_clock(host_ticks);
    dsp.native_fault().is_none()
}

#[cfg(feature = "dsp-c5517")]
#[unsafe(no_mangle)]
unsafe extern "C" fn model_c5517_stat(h: *mut Host, kind: u8) -> u64 {
    let dsp = &unsafe { &*h }.board.parts.dsp;
    let Some((s, pc, idle)) = dsp.native_state() else { return u64::MAX };
    let (calls, total, max) = dsp.native_timing();
    match kind {
        0 => u64::from(pc), 1 => s.steps, 2 => s.idle_entries, 3 => s.clocks,
        4 => u64::from(idle), 5 => s.yields, 6 => u64::from(s.max_slice),
        7 => calls, 8 => total, 9 => max, 10 => u64::from(dsp.native_fault().is_some()),
        _ => u64::MAX,
    }
}

#[unsafe(no_mangle)]
unsafe extern "C" fn model_new(
    ram: *mut u8,
    flash: *mut u8,
    ext: *mut u8,
    eeprom: *const u8,
    eeprom_len: usize,
) -> *mut Host {
    DSP_FAULT.with(|f| f.set(false));
    Box::into_raw(Box::new(Host {
        board: {
            let image = unsafe { slice::from_raw_parts(eeprom, eeprom_len) };
            let mut board = Board::new(image, 0, &[]);
            board.parts.dsp.wire_observer = Some(observe);
            board
        },
        mem: Memory { ram, flash, ext },
        bad_access: None,
    }))
}
#[unsafe(no_mangle)]
unsafe extern "C" fn model_free(h: *mut Host) {
    unsafe { drop(Box::from_raw(h)) };
}
#[unsafe(no_mangle)]
unsafe extern "C" fn model_read(h: *mut Host, ns: u64, addr: u32, size: u8) -> u32 {
    let h = unsafe { &mut *h };
    if let Some(value) = h.board.fast_access(ns, addr, false, 0) {
        return value & (u32::MAX >> (32 - u32::from(size) * 8));
    }
    match h.board.read(&Ctx { now_ns: ns }, addr, size, &mut h.mem) {
        Some(result) => result.0,
        None => {
            h.bad_access.get_or_insert((addr, false));
            0 // The CPU harness stops at this access; execution cannot resume.
        }
    }
}

#[unsafe(no_mangle)]
unsafe extern "C" fn model_fault(h: *mut Host) -> u64 {
    unsafe { &*h }.bad_access.map_or(0, |(addr, write)| {
        (1 << 32) | (u64::from(write) << 33) | u64::from(addr)
    })
}
#[unsafe(no_mangle)]
unsafe extern "C" fn model_write(h: *mut Host, ns: u64, addr: u32, size: u8, value: u32) {
    let h = unsafe { &mut *h };
    if h.board.fast_access(ns, addr, true, value).is_some() {
        return;
    }
    if h.board
        .write(&Ctx { now_ns: ns }, addr, size, value, &mut h.mem)
        .is_none()
    {
        h.bad_access.get_or_insert((addr, true));
    }
}
/// One FFI crossing per MMIO access. Flags carry IRQ and sticky rejection;
/// the value remains the low 32 bits, including a legitimate all-ones read.
#[unsafe(no_mangle)]
unsafe extern "C" fn model_access(
    h: *mut Host,
    ns: u64,
    addr: u32,
    size: u8,
    write: bool,
    value: u32,
) -> u64 {
    regcat_now(ns);
    let result = if write {
        unsafe { model_write(h, ns, addr, size, value) };
        0
    } else {
        unsafe { model_read(h, ns, addr, size) }
    };
    let host = unsafe { &*h };
    #[cfg(feature = "dsp-c5517")]
    if let Some(error) = host.board.parts.dsp.native_fault() {
        DSP_FAULT.with(|f| { if !f.replace(true) { eprintln!("C5517 Board stopped: {error:?}"); } });
    }
    u64::from(result)
        | (u64::from(host.board.irq_line()) << 32)
        | (u64::from(host.bad_access.is_some() || DSP_FAULT.with(|f| f.get())) << 33)
        | (u64::from(DSP_FAULT.with(|f| f.get())) << 34)
}

#[unsafe(no_mangle)]
unsafe extern "C" fn model_tick(h: *mut Host, ns: u64) -> bool {
    let h = unsafe { &mut *h };
    regcat_now(ns);
    h.board.run_due(&Ctx { now_ns: ns }, &mut h.mem);
    h.board.irq_line()
}
#[unsafe(no_mangle)]
unsafe extern "C" fn model_next(h: *mut Host) -> u64 {
    unsafe { &mut *h }.board.next_event_ns().unwrap_or(u64::MAX)
}
#[unsafe(no_mangle)]
unsafe extern "C" fn model_civ_feed(h: *mut Host, data: *const u8, len: usize) -> usize {
    let frame = unsafe { slice::from_raw_parts(data, len) };
    // Scenario inputs are complete frames. CivStream reports consumed
    // bytes even for refused frames; detect that before claiming delivery.
    if !tx_guard::civ(frame, 0xa2) {
        return 0;
    }
    unsafe { &mut *h }.board.civ_feed(frame)
}
#[unsafe(no_mangle)]
unsafe extern "C" fn model_civ_take(h: *mut Host) -> i32 {
    unsafe { &mut *h }.board.civ_take().map_or(-1, i32::from)
}

static WIRE: std::sync::Mutex<Vec<(u64, u8, u8)>> = std::sync::Mutex::new(Vec::new());
fn observe(ns: u64, mosi: u8, miso: u8) {
    let mut wire = WIRE.lock().unwrap();
    if wire.len() < 65536 {
        wire.push((ns, mosi, miso));
    }
}
#[unsafe(no_mangle)]
unsafe extern "C" fn model_capture(path: *const std::ffi::c_char) -> bool {
    let path = unsafe { std::ffi::CStr::from_ptr(path) }.to_str().unwrap();
    let wire = WIRE.lock().unwrap();
    let mut text = String::from("ns\tmosi\tmiso\n");
    for &(ns, mosi, miso) in wire.iter() {
        text.push_str(&format!("{ns}\t{mosi:02x}\t{miso:02x}\n"));
    }
    std::fs::write(path, text).is_ok()
}
#[unsafe(no_mangle)]
unsafe extern "C" fn model_irq(h: *mut Host) -> bool {
    unsafe { &mut *h }.board.irq_line()
}

#[cfg(test)]
mod tests {
    use super::*;
    struct Rig {
        h: *mut Host,
        _ram: Vec<u8>,
        _flash: Vec<u8>,
        _ext: Vec<u8>,
    }
    impl Rig {
        fn new() -> Self {
            let mut ram = vec![0; 10 << 20];
            let mut flash = vec![0; 16 << 20];
            let mut ext = vec![0; 8 << 20];
            let settings = [0u8];
            let h = unsafe {
                model_new(
                    ram.as_mut_ptr(),
                    flash.as_mut_ptr(),
                    ext.as_mut_ptr(),
                    settings.as_ptr(),
                    0,
                )
            };
            // These tests isolate the legacy FFI/callback fixture. Native
            // Board selection and missing-image refusal have separate tests.
            #[cfg(feature = "dsp-c5517")]
            unsafe {
                let dsp = &mut (*h).board.parts.dsp;
                *dsp = ic9700::dvdsp::DvDsp::new(ic9700::board::DVDSP_VERSION);
                dsp.set_reset(true);
            }
            Self {
                h,
                _ram: ram,
                _flash: flash,
                _ext: ext,
            }
        }
    }
    impl Drop for Rig {
        fn drop(&mut self) {
            unsafe { model_free(self.h) };
        }
    }
    #[test]
    fn civ_delivery_reports_refusal_instead_of_consumed_byte_count() {
        let r = Rig::new();
        for (body, allowed) in [
            (&[3][..], true),
            (&[7, 0xb0][..], true),
            (&[0x1c, 0, 1][..], false),
        ] {
            let mut frame = vec![0xfe, 0xfe, 0xa2, 0xe0];
            frame.extend_from_slice(body);
            frame.push(0xfd);
            assert_eq!(
                unsafe { model_civ_feed(r.h, frame.as_ptr(), frame.len()) },
                if allowed { frame.len() } else { 0 }
            );
        }
    }
    #[test]
    fn capture_readbacks_use_the_production_openvg_register_file() {
        use hv_core::mmio::testkit::{Irqs, Ram};
        use hv_core::mmio::{Device, Io};
        use rza1::{
            map,
            openvg::{CTRL, OpenVg},
        };
        let r = Rig::new();
        let mut vg = Box::new(OpenVg::new(map::OPENVG_INT0_IRQ));
        let mut irq = Irqs::default();
        let mut mem = Ram::new(0x2000_0000, 0x1000);
        // The init read offsets recorded by the ARM trace, followed by
        // synthetic FIFO packets exercising overwrite, adjacent words and
        // the high data bit. No private command payload is embedded here.
        for (n, words) in [
            &[][..],
            &[0xa000_0110, 0x8000_0001][..],
            &[0xa001_0040, 0x1234_5678, 0x8765_4321][..],
            &[0xa000_0110, 0x8000_0000][..],
        ]
        .into_iter()
        .enumerate()
        {
            let ctx = Ctx {
                now_ns: n as u64 * 100_000,
            };
            for &word in words {
                vg.write(&ctx, CTRL, 4, word);
                unsafe {
                    model_write(r.h, ctx.now_ns, map::OPENVG_BASE + CTRL, 4, word);
                }
            }
            let done = Ctx {
                now_ns: ctx.now_ns + 50_000,
            };
            vg.update(
                &done,
                &mut Io {
                    irq: &mut irq,
                    mem: &mut mem,
                },
            );
            unsafe {
                model_tick(r.h, done.now_ns);
            }
            for offset in [0x110, 0x40, 0x44] {
                let addr = map::OPENVG_STATE_BASE + offset;
                let expected = vg.read_state(addr, 4).unwrap();
                assert_eq!(unsafe { model_read(r.h, done.now_ns, addr, 4) }, expected);
            }
            assert_eq!(
                vg.read_state(map::OPENVG_STATE_BASE + 0x110, 4),
                Some([0, 0x8000_0001, 0x8000_0001, 0x8000_0000][n])
            );
            assert_eq!(unsafe { model_fault(r.h) }, 0);
        }
        assert!(vg.read_state(map::OPENVG_STATE_BASE + 0x111, 4).is_none());
        assert!(vg.read_state(map::OPENVG_STATE_BASE + 0x110, 2).is_none());
        assert!(vg.read_state(map::OPENVG_STATE_BASE + 0x9000, 4).is_none());
        assert!(vg.read_state(map::OPENVG_STATE_BASE + 0x64, 4).is_none());
    }
    #[test]
    fn unsupported_write_rejects_capture_and_fault_stays_latched() {
        let r = Rig::new();
        unsafe {
            assert_eq!(model_access(r.h, 0, 0x3fff_c020, 4, true, 0), 1 << 33);
            assert_eq!(model_fault(r.h), (3 << 32) | 0x3fff_c020);
            model_write(r.h, 0, 0x3fff_c04c, 4, 0xc00);
            assert_eq!(model_read(r.h, 0, 0x3fff_c04c, 4), 0xc00);
            assert_eq!(model_fault(r.h), (3 << 32) | 0x3fff_c020);
        }
    }
    #[test]
    fn unsupported_read_is_distinguished_from_write() {
        let r = Rig::new();
        unsafe {
            assert_eq!(model_access(r.h, 0, 0x3fff_c020, 4, false, 0), 1 << 33);
            assert_eq!(model_fault(r.h), (1 << 32) | 0x3fff_c020);
        }
    }

    #[test]
    fn interpreter_fault_is_sticky_and_distinct_from_unmapped_arm_mmio() {
        extern "C" fn fail_on_request(_: usize, kind: u8, _: u64) -> u32 {
            if kind == 1 { 1 << 31 } else { 0 }
        }
        let r = Rig::new();
        unsafe {
            model_bind_dsp(r.h, 0, fail_on_request);
            let flags = model_access(r.h, 0, ic9700::board::CS2_BASE + 10, 1, false, 0);
            assert_eq!(flags & (3 << 33), 3 << 33);
            assert_eq!(model_fault(r.h), 0, "ARM MMIO itself is mapped");
            assert_ne!(
                model_access(r.h, 0, ic9700::board::CS2_BASE, 1, false, 0) & (1 << 34),
                0
            );
        }
    }
}
