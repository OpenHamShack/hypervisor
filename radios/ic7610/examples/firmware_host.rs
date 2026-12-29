//! Host-only bridge: a PC CPU engine executes instructions; the production Rust
//! Board handles every device access and DMA against the same memory.
use hv_core::mmio::{Ctx, GuestMem};
use ic7610::board::Board;
use std::slice;
use parts::fpctl::Fpctl;
use std::collections::VecDeque;

struct Memory {
    ram: *mut u8,
    flash: *mut u8,
    ext: *mut u8,
    cs2: *mut u8,
    high: *mut u8,
}
impl Memory {
    fn at(&self, a: u32, n: usize, write: bool) -> Result<*mut u8, ()> {
        for (base, size, p, ro) in [
            (0x20000000, 10 << 20, self.ram, false),
            (0x18000000, 16 << 20, self.flash, true),
            (0x0c000000, 16 << 20, self.ext, false),
            (0x08000000, 64 << 10, self.cs2, false),
            (0xffff0000, 64 << 10, self.high, false),
        ] {
            if let Some(off) = a.checked_sub(base) {
                if off as usize + n <= size && (!ro || !write) {
                    if p.is_null() {
                        return Err(());
                    }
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
pub(crate) struct Host {
    board: ic7610::board::Made<Board>,
    mmio_capture: bool,
    mmio_tail: VecDeque<(u64, bool, u32, u8, u32)>,
    front_first: Vec<(u64, bool, u32, u8, u32)>,
    front_tail: VecDeque<(u64, bool, u32, u8, u32)>,
    front_accesses: u64,
    mem: Memory,
    fpctl: Fpctl,
    replies: VecDeque<String>,
    scope_trace: ic7610::gate_trace::ScopeTrace,
    speaker: &'static hv_core::pcm::Ring<65536>,
    sd: Option<Box<HostCard>>,
}

/// Host-only regular-file medium. No directory/filename interception: Main's
/// unmodified SDHI driver and filesystem own every guest sector and filename.
struct HostCard { file: std::fs::File, blocks: u32, writes: u64 }
impl rza1::sdcard::BlockDevice for HostCard {
    fn blocks(&self) -> u32 { self.blocks }
    fn read(&mut self, lba: u32, b: &mut [u8; 512]) -> Result<(), ()> {
        use std::io::{Read, Seek, SeekFrom};
        if lba >= self.blocks { return Err(()); }
        self.file.seek(SeekFrom::Start(lba as u64 * 512)).and_then(|_| self.file.read_exact(b)).map_err(|_| ())
    }
    fn write(&mut self, lba: u32, b: &[u8; 512]) -> Result<(), ()> {
        use std::io::{Write, Seek, SeekFrom};
        if lba >= self.blocks { return Err(()); }
        self.file.seek(SeekFrom::Start(lba as u64 * 512))
            .and_then(|_| self.file.write_all(b)).and_then(|_| self.file.sync_data()).map_err(|_| ())?;
        self.writes += 1;
        Ok(())
    }
}

/// The RF FPGA's version record, "d.dd": the release's own, which a
/// harness reads from the update it runs (rf_version.rs). Without it the
/// FPGA answers erased digits and Main reports the wrong FPGA version.
#[unsafe(no_mangle)]
unsafe extern "C" fn model_rf_version(h: *mut Host, text: *const u8, len: usize) -> bool {
    let h = unsafe { &mut *h };
    let Ok(text) = core::str::from_utf8(unsafe { slice::from_raw_parts(text, len) }) else { return false; };
    h.board.parts.rf_version.set_identity(text)
}

#[unsafe(no_mangle)]
unsafe extern "C" fn model_sd_open(h: *mut Host, path: *const u8, len: usize) -> bool {
    let h = unsafe { &mut *h };
    if h.sd.is_some() || h.board.soc.dev.sdhi0.card().is_some() { return false; }
    let Ok(path) = core::str::from_utf8(unsafe { slice::from_raw_parts(path, len) }) else { return false; };
    // Host harnesses may only edit disposable media below this checkout's
    // ignored output directory. Never open a block device or a firmware input.
    let Ok(path) = std::fs::canonicalize(path) else { return false; };
    let root = std::path::Path::new(concat!(env!("CARGO_MANIFEST_DIR"), "/../../private/out"));
    let Ok(root) = std::fs::canonicalize(root) else { return false; };
    if !path.starts_with(root) { return false; }
    let Ok(file) = std::fs::OpenOptions::new().read(true).write(true).open(path) else { return false; };
    let Ok(meta) = file.metadata() else { return false; };
    if !meta.is_file() || meta.len() == 0 || meta.len() % 512 != 0 || meta.len() / 512 > u32::MAX as u64 { return false; }
    h.sd = Some(Box::new(HostCard { file, blocks: (meta.len() / 512) as u32, writes: 0 }));
    // The Box keeps its address until model_free; SDHI borrows it exclusively.
    let card = &mut **h.sd.as_mut().unwrap() as *mut HostCard;
    h.board.soc.dev.sdhi0.insert(unsafe { &mut *card });
    true
}

#[unsafe(no_mangle)]
unsafe extern "C" fn model_sd_writes(h: *mut Host) -> u64 {
    unsafe { &*h }.sd.as_ref().map_or(0, |card| card.writes)
}

/// Main's Front CPU: a private behavioural profile if one is given (the
/// older harnesses' front-panel.bin), otherwise, in a `pchost` build, the
/// Front CPU's own program from the Main flash at `flash` (16 MiB, or
/// null), run on the RX210 model as the PC emulator does. A `dual`-only
/// build with no profile has no Front CPU, and Main stops at its check.
fn configured_board(image: &[u8], speaker: &'static hv_core::pcm::Ring<65536>, flash: *const u8) -> ic7610::board::Made<Board> {
    let mut board = Board::new(image, 0, &[]);
    board.set_speaker(speaker);
    let profile = std::env::var_os("ICOM7610_FRONT_PROFILE").map(std::path::PathBuf::from)
        .or_else(|| {
            let path = std::path::PathBuf::from(concat!(env!("CARGO_MANIFEST_DIR"), "/../../private/ic7610/front-panel.bin"));
            path.is_file().then_some(path)
        });
    if let Some(path) = profile {
        let bytes = std::fs::read(path).expect("read private Front CPU profile");
        assert!(board.configure_front_panel(&bytes), "invalid Front CPU profile");
        return board;
    }
    #[cfg(feature = "pchost")]
    if !flash.is_null() {
        let image = unsafe { slice::from_raw_parts(flash, ic7610::pchost::FLASH.1) };
        if let Ok(program) = ic7610::lzss::front_program(image) {
            board.attach_front_cpu(&program);
        }
    }
    #[cfg(not(feature = "pchost"))]
    let _ = flash;
    board
}

#[unsafe(no_mangle)]
pub(crate) extern "C" fn model_new(ram: *mut u8, flash: *mut u8, ext: *mut u8) -> *mut Host {
    let speaker = Box::leak(Box::new(hv_core::pcm::Ring::new()));
    let board = configured_board(&[], speaker, flash);
    Box::into_raw(Box::new(Host {
        board,
        mmio_capture: std::env::var_os("ICOM7610_MMIO_CAPTURE").is_some(),
        mmio_tail: VecDeque::with_capacity(128),
        front_first: Vec::with_capacity(128),
        front_tail: VecDeque::with_capacity(128),
        front_accesses: 0,
        sd: None,
        speaker,
        fpctl: Fpctl::receive_only(),
        replies: VecDeque::new(),
        scope_trace: ic7610::gate_trace::ScopeTrace::default(),
        mem: Memory {
            ram,
            flash,
            ext,
            cs2: core::ptr::null_mut(),
            high: core::ptr::null_mut(),
        },
    }))
}
#[unsafe(no_mangle)]
pub(crate) unsafe extern "C" fn model_free(h: *mut Host) {
    unsafe { drop(Box::from_raw(h)) };
}

/// Same passive transition accounting as the native stage-2 store trap.
#[unsafe(no_mangle)]
unsafe extern "C" fn model_scope_store(h: *mut Host, ns: u64, pc: u32, addr: u32, size: u8, old: u32, value: u32) {
    unsafe { &mut *h }.scope_trace.store(pc, addr, size, old, value, ns);
}
#[unsafe(no_mangle)]
unsafe extern "C" fn model_scope_trace(h: *mut Host, out: *mut u64) {
    let s = &unsafe { &*h }.scope_trace;
    let values = [s.imported[0], s.imported[1], s.dirty, s.published, s.consumed,
        s.first_ns.unwrap_or(u64::MAX), s.last_ns, u64::from(s.last_pc)];
    unsafe { core::ptr::copy_nonoverlapping(values.as_ptr(), out, values.len()) };
}
#[unsafe(no_mangle)]
pub(crate) unsafe extern "C" fn model_read(h: *mut Host, ns: u64, addr: u32, size: u8) -> u32 {
    let h = unsafe { &mut *h };
    let value = h.board
        .read(&Ctx { now_ns: ns }, addr, size, &mut h.mem)
        .map_or(0, |r| r.0);
    h.capture_mmio(ns, false, addr, size, value);
    value
}
#[unsafe(no_mangle)]
pub(crate) unsafe extern "C" fn model_write(h: *mut Host, ns: u64, addr: u32, size: u8, value: u32) {
    let h = unsafe { &mut *h };
    h.capture_mmio(ns, true, addr, size, value);
    h.board
        .write(&Ctx { now_ns: ns }, addr, size, value, &mut h.mem);
}
// Passive host evidence, enabled explicitly; never changes guest state.
impl Host {
    fn capture_mmio(&mut self, ns: u64, write: bool, addr: u32, size: u8, value: u32) {
        if !self.mmio_capture { return; }
        let event = (ns, write, addr, size, value);
        if self.mmio_tail.len() == 128 { self.mmio_tail.pop_front(); }
        self.mmio_tail.push_back(event);
        let base = 0xe800_b800; // RZ/A1 SCI registers used by the Front link
        if (base..base + 8).contains(&addr) {
            self.front_accesses += 1;
            if self.front_first.len() < 128 { self.front_first.push(event); }
            if self.front_tail.len() == 128 { self.front_tail.pop_front(); }
            self.front_tail.push_back(event);
        }
    }
}

#[unsafe(no_mangle)]
unsafe extern "C" fn model_diagnostics(h: *mut Host, path: *const u8, len: usize) -> bool {
    let h = unsafe { &*h };
    let Ok(path) = std::str::from_utf8(unsafe { slice::from_raw_parts(path, len) }) else { return false };
    // Tuples contain only integers/bools; Rust Debug is valid JSON for these arrays.
    let text = format!("{{\"event_fields\":[\"ns\",\"write\",\"addr\",\"size\",\"value\"],\"front_configured\":{},\"front_accesses\":{},\"last_mmio\":{:?},\"front_first\":{:?},\"front_tail\":{:?}}}\n",
        h.board.front_panel_configured(), h.front_accesses, h.mmio_tail, h.front_first, h.front_tail)
        .replace('(', "[").replace(')', "]");
    std::fs::write(path, text).is_ok()
}

#[unsafe(no_mangle)]
pub(crate) unsafe extern "C" fn model_tick(h: *mut Host, ns: u64) -> bool {
    let h = unsafe { &mut *h };
    h.fpctl.step(ns, &mut h.board.panel(), &mut |r| h.replies.push_back(r.to_owned()));
    h.board.apply_lines(&Ctx { now_ns: ns }, &mut h.mem);
    h.board.run_due(&Ctx { now_ns: ns }, &mut h.mem);
    h.board.irq_line()
}

/// The production parser and guest-time timers; no direct firmware stores.
#[unsafe(no_mangle)]
unsafe extern "C" fn model_input(h: *mut Host, ns: u64, data: *const u8, len: usize) -> usize {
    let h = unsafe { &mut *h };
    let n = h.fpctl.input(ns, &mut h.board.panel(), unsafe { slice::from_raw_parts(data, len) },
        &mut |r| h.replies.push_back(r.to_owned()));
    h.board.apply_lines(&Ctx { now_ns: ns }, &mut h.mem);
    n
}

#[unsafe(no_mangle)]
unsafe extern "C" fn model_reply(h: *mut Host, out: *mut u8, capacity: usize) -> i32 {
    let h = unsafe { &mut *h };
    let Some(reply) = h.replies.front() else { return 0 };
    if reply.len() > capacity { return -1; }
    let n = reply.len();
    unsafe { slice::from_raw_parts_mut(out, n).copy_from_slice(reply.as_bytes()); }
    h.replies.pop_front();
    n as i32
}
#[unsafe(no_mangle)]
pub(crate) unsafe extern "C" fn model_next(h: *mut Host) -> u64 {
    unsafe { &mut *h }.board.next_event_ns().unwrap_or(u64::MAX)
}
#[unsafe(no_mangle)]
pub(crate) unsafe extern "C" fn model_power(h: *mut Host, ns: u64, down: bool) {
    let h = unsafe { &mut *h };
    h.board.parts.power = down;
    h.board.apply_lines(&Ctx { now_ns: ns }, &mut h.mem);
}
#[unsafe(no_mangle)]
unsafe extern "C" fn model_stat(h: *mut Host, which: u32) -> u64 {
    let b = &unsafe { &mut *h }.board;
    match which {
        0 => b.stats.cs2_ready_reads,
        1 => b.stats.cs2_handshake_writes,
        2 => b.stats.paint_requests,
        3 => b.parts.rf_scope.writes,
        4 => b.parts.rf_version.queries,
        5 => b.parts.rf_version.first_query as u64,
        6 => b.parts.rf_version.first_reply as u64,
        7 => b.parts.rf_version.words,
        8 => b.parts.rf_version.reads,
        9 => b.parts.rf_version.last_word as u64,
        _ => 0,
    }
}

#[unsafe(no_mangle)]
pub(crate) unsafe extern "C" fn model_irq(h: *mut Host) -> bool {
    unsafe { &mut *h }.board.irq_line()
}

#[unsafe(no_mangle)]
pub(crate) unsafe extern "C" fn model_shared(h: *mut Host, cs2: *mut u8, high: *mut u8, display: bool) {
    let h = unsafe { &mut *h };
    h.mem.cs2 = cs2;
    h.mem.high = high;
    if display {
        h.board = Board::new_display();
    } else {
        h.board.use_shared_cs2();
    }
}
#[unsafe(no_mangle)]
unsafe extern "C" fn model_layer(h: *mut Host, index: usize, out: *mut u32) -> bool {
    let h = unsafe { &mut *h };
    let scan = h.board.soc.dev.vdc5.scanout();
    let Some(Some(l)) = scan.layers.get(index) else {
        return false;
    };
    unsafe {
        slice::from_raw_parts_mut(out, 4).copy_from_slice(&[l.addr, l.stride, l.width, l.height]);
    }
    true
}

/// Passive capture of both CLUT banks, including the one hidden from CPU MMIO.
#[cfg(feature = "dual")]
#[unsafe(no_mangle)]
unsafe extern "C" fn model_palette(h: *mut Host, plane: u8, bank: usize, out: *mut u32) {
    let h = unsafe { &*h };
    assert!(plane < 4 && bank < 2);
    unsafe { slice::from_raw_parts_mut(out, 256) }
        .copy_from_slice(h.board.soc.dev.vdc5_clut.colors(plane, bank));
}

/// Host execution of SUB's Pi address descriptor and core-2 layer handoff.
/// Numeric Pi PAs go through the real seqlock; only dereferences are rebased
/// into this process. This also detects scanouts outside the Pi's CS3 window.
#[cfg(feature = "dual")]
#[unsafe(no_mangle)]
unsafe extern "C" fn model_composite_pi(h: *mut Host, out: *mut u16, len: usize) -> bool {
    use gfx3d::{compose, share, texel::{Lt, Utiles}};
    if len != 800 * 480 { return false; }
    let h = unsafe { &*h };
    let map = hv_core::mmio::BusMap {
        ram: (0x2000_0000, 10 << 20, 0x0c00_0000),
        flash: (0x1800_0000, 16 << 20, 0x0d00_0000),
        ext: &[(0x0c00_0000, 8 << 20), (0xffff_0000, 64 << 10)],
        ext_pa: 0x0e00_0000, ext_align: 2 << 20,
    };
    let windows = [
        (map.ram.0, map.ram.1, map.ram.2 as usize),
        (map.flash.0, map.flash.1, map.flash.2 as usize),
        (0x0c00_0000, 8 << 20, 0x0e00_0000),
        (0xffff_0000, 64 << 10, 0x0e80_0000),
        (0x0800_0000, 64 << 10, 0x0e81_0000),
    ];
    let banks = h.board.soc.dev.vdc5.clut_banks();
    let layers = compose::from_vdc5_mapped(&h.board.soc.dev.vdc5.scanout(), (800, 480),
        |a, n| {
            if let Some(off) = a.checked_sub(0x0800_0000) {
                if off < 64 << 10 && off as usize + n <= 64 << 10 {
                    return Some(0x0e81_0000 + off as usize);
                }
            }
            map.pa(a, n, false).map(|p| p as usize)
        },
        |plane| h.board.soc.dev.vdc5_clut.colors(plane, banks[plane as usize]).as_ptr() as usize);
    share::LCD.publish(&layers);
    let layers = share::LCD.get();
    let t = Lt { w: 800, h: 480 };
    let mut pixels = vec![0; t.bytes() / 4];
    if !compose::panel_frame(&layers, &t, &mut pixels,
        |l| {
            let (guest, _, base) = *windows.iter().find(|(_, size, base)|
                l.pa >= *base && l.pa - base + l.span() <= *size as usize).unwrap();
            let p = h.mem.at(guest + (l.pa - base) as u32, l.span(), false).unwrap();
            unsafe { slice::from_raw_parts(p, l.span()) }
        },
        |l| if l.palette == 0 { &[] } else { unsafe { slice::from_raw_parts(l.palette as *const u32, 256) } }) {
        return false;
    }
    compose::rgb565_linear(&t, &pixels, unsafe { slice::from_raw_parts_mut(out, len) });
    true
}

#[cfg(feature = "dual")]
#[unsafe(no_mangle)]
pub(crate) unsafe extern "C" fn model_composite(h: *mut Host, out: *mut u16, len: usize) -> bool {
    use gfx3d::{compose, texel::{Lt, Utiles}};
    if len != 800 * 480 { return false; }
    let h = unsafe { &mut *h };
    let layers = compose::from_vdc5_mapped(&h.board.soc.dev.vdc5.scanout(), (800, 480),
        |a, n| h.mem.at(a, n, false).ok().map(|p| p as usize),
        |plane| h.board.soc.dev.vdc5_clut.colors(plane, h.board.soc.dev.vdc5.clut_banks()[plane as usize]).as_ptr() as usize);
    let shown: Vec<_> = layers.into_iter().flatten().collect();
    if shown.is_empty() { return false; }
    let t = Lt { w: 800, h: 480 };
    let mut pixels = vec![0; t.bytes() / 4];
    compose::compose_paletted(&shown, &t, &mut pixels,
        |l| unsafe { slice::from_raw_parts(l.pa as *const u8, l.span()) },
        |l| if l.palette == 0 { &[] } else { unsafe { slice::from_raw_parts(l.palette as *const u32, 256) } });
    compose::rgb565_linear(&t, &pixels, unsafe { slice::from_raw_parts_mut(out, len) });
    true
}

#[unsafe(no_mangle)]
unsafe extern "C" fn model_rf_feed(h: *mut Host, ns: u64, bytes: *const u8, len: usize) {
    let h = unsafe { &mut *h };
    h.board.rf_feed(&Ctx { now_ns: ns }, unsafe { slice::from_raw_parts(bytes, len) }, &mut h.mem);
    h.board.rf_tick(&Ctx { now_ns: ns }, &mut h.mem, true);
}
#[unsafe(no_mangle)]
unsafe extern "C" fn model_civ_feed(h: *mut Host, bytes: *const u8, len: usize) -> usize {
    unsafe { &mut *h }.board.civ_feed(unsafe { slice::from_raw_parts(bytes, len) })
}
#[unsafe(no_mangle)]
unsafe extern "C" fn model_civ_take(h: *mut Host) -> i32 {
    unsafe { &mut *h }.board.civ_take().map_or(-1, i32::from)
}

#[unsafe(no_mangle)]
unsafe extern "C" fn model_eeprom(h: *mut Host, out: *mut u8, len: usize) -> usize {
    let contents = unsafe { &mut *h }.board.parts.eeprom.contents();
    if len < contents.len() { return 0; }
    unsafe { slice::from_raw_parts_mut(out, contents.len()).copy_from_slice(contents) };
    contents.len()
}

#[unsafe(no_mangle)]
pub(crate) unsafe extern "C" fn model_restore(h: *mut Host, data: *const u8, len: usize) {
    let h = unsafe { &mut *h };
    h.board = configured_board(unsafe { slice::from_raw_parts(data, len) }, h.speaker, h.mem.flash);
    if let Some(card) = h.sd.as_mut() {
        h.board.soc.dev.sdhi0.insert(unsafe { &mut *(&mut **card as *mut HostCard) });
    }
    if !h.mem.cs2.is_null() { h.board.use_shared_cs2(); }
}

/// Private host-runner checkpoints; never linked into the hypervisor.
#[cfg(feature = "snapshot")]
#[unsafe(no_mangle)]
unsafe extern "C" fn model_save_devices(h: *mut Host, out: *mut u8, capacity: usize) -> usize {
    use hv_core::snapshot::{State, Write};
    struct Bytes(Vec<u8>);
    impl Write for Bytes {
        fn bytes(&mut self, bytes: &[u8]) -> hv_core::snapshot::Result<()> {
            self.0.extend_from_slice(bytes);
            Ok(())
        }
    }
    let mut bytes = Bytes(Vec::new());
    if unsafe { &*h }.board.save(&mut bytes).is_err() { return 0; }
    if capacity >= bytes.0.len() && !out.is_null() {
        unsafe { slice::from_raw_parts_mut(out, bytes.0.len()) }.copy_from_slice(&bytes.0);
    }
    bytes.0.len()
}

#[cfg(feature = "snapshot")]
#[unsafe(no_mangle)]
unsafe extern "C" fn model_load_devices(h: *mut Host, data: *const u8, len: usize) -> bool {
    use hv_core::snapshot::State;
    unsafe { &mut *h }.board.load(&mut unsafe { slice::from_raw_parts(data, len) }).is_ok()
}

#[unsafe(no_mangle)]
pub(crate) unsafe extern "C" fn model_speaker(h: *mut Host, out: *mut i16, len: usize) -> usize {
    unsafe { &mut *h }.speaker.pop(unsafe { slice::from_raw_parts_mut(out, len) })
}
