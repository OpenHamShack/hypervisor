//! Pi debug transport, published state, and bounded capture configuration.
//! Core 3 owns commands/files; each guest owns its snapshot and two rings.
use alloc::{format, string::String, vec::Vec};
use core::{
    cell::UnsafeCell,
    fmt::Write,
    sync::atomic::{AtomicBool, AtomicU32, AtomicU64, AtomicUsize, Ordering::*},
};
use hv_core::diagnostics::{Filter, Published, Record, Ring, histogram};
pub mod crashes;
pub use crate::debug_config::MAX_GUESTS;
pub const PCS: usize = 8192;
pub const EVENTS: usize = 2048;
pub const DUMP_SIZE: usize = hv_core::crashreport::SIZE;
pub const DUMP_FILES: usize = 16;
const DUMP_INTERVAL_S: u64 = 30;
pub static COUNT: AtomicUsize = AtomicUsize::new(0);
pub static FREQ: AtomicU64 = AtomicU64::new(0);
pub static READY: AtomicBool = AtomicBool::new(false);
pub static RAM: [crate::ctl::Region; MAX_GUESTS] =
    [const { crate::ctl::Region::new() }; MAX_GUESTS];
// Written by core 3 only before READY; immutable after its release store.
struct DialogTable(UnsafeCell<hv_core::errwatch::Table>);
unsafe impl Sync for DialogTable {}
static DIALOG_TABLE: DialogTable = DialogTable(UnsafeCell::new(hv_core::errwatch::Table::new()));
pub fn dialog_table() -> &'static hv_core::errwatch::Table {
    assert!(READY.load(Acquire));
    unsafe { &*DIALOG_TABLE.0.get() }
}
pub static CONFIG_ERROR: AtomicBool = AtomicBool::new(false);
pub struct Guest {
    #[cfg(feature="itrace")]
    pub itrace: hv_core::itrace::Trace<16384>,
    #[cfg(feature="itrace")]
    pub itrace_stop: AtomicBool,
    pub snapshot: Published,
    pub pcs: Ring<PCS>,
    pub events: Ring<EVENTS>,
    pub history: Ring<64>,
    pub interrupts: Ring<64>,
    pub trace_until: AtomicU64,
    pub trace_seconds: AtomicU32,
    pub filter: AtomicU64,
    pub mask: AtomicU32,
    pub sample: AtomicBool,
    pub hang_seconds: AtomicU32,
    pub hang_range: AtomicU32,
    pub halt_leaf: AtomicU32,
    pub watches: [AtomicU64; 4],
    pub ranges: [AtomicU64; 4],
    pub watch_generation: AtomicU32,
    pub trigger: AtomicU64,
    pub trigger_kind: AtomicU32,
    pub trigger_action: AtomicU32,
    pub capture: AtomicU32,
    pub dump: Dump,
}
impl Guest {
    const fn new() -> Self {
        Self {
            #[cfg(feature="itrace")]
            itrace: hv_core::itrace::Trace::new(),
            #[cfg(feature="itrace")]
            itrace_stop: AtomicBool::new(false),
            snapshot: Published::new(),
            pcs: Ring::new(),
            events: Ring::new(),
            history: Ring::new(),
            interrupts: Ring::new(),
            trace_until: AtomicU64::new(0),
            trace_seconds: AtomicU32::new(0),
            filter: AtomicU64::new(0),
            mask: AtomicU32::new(0),
            sample: AtomicBool::new(false),
            hang_seconds: AtomicU32::new(0),
            hang_range: AtomicU32::new(0),
            halt_leaf: AtomicU32::new(0),
            watches: [const { AtomicU64::new(0) }; 4],
            ranges: [const { AtomicU64::new(0) }; 4],
            watch_generation: AtomicU32::new(0),
            trigger: AtomicU64::new(0),
            trigger_kind: AtomicU32::new(0),
            trigger_action: AtomicU32::new(0),
            capture: AtomicU32::new(0),
            dump: Dump::new(),
        }
    }
}
pub static GUESTS: [Guest; MAX_GUESTS] = [const { Guest::new() }; MAX_GUESTS];
pub struct Dump {
    pub state: AtomicU32,
    next_save: AtomicU64,
    pub bytes: UnsafeCell<[u8; DUMP_SIZE]>,
    pub len: AtomicUsize,
    pub missed: AtomicU64,
    pub saved: AtomicU64,
    pub failed: AtomicU64,
    pub sequence: AtomicU64,
    pub retained: AtomicBool,
}
unsafe impl Sync for Dump {}
impl Dump {
    const fn new() -> Self {
        Self {
            state: AtomicU32::new(0),
            next_save: AtomicU64::new(0),
            bytes: UnsafeCell::new([0; DUMP_SIZE]),
            len: AtomicUsize::new(0),
            missed: AtomicU64::new(0),
            saved: AtomicU64::new(0),
            failed: AtomicU64::new(0),
            sequence: AtomicU64::new(0),
            retained: AtomicBool::new(false),
        }
    }
}
pub use crate::debug_config::{Command, config_validate, parse, recognizes};
pub fn writes(c: Command) -> bool {
    #[cfg(feature="itrace")]
    if matches!(c, Command::ItraceRead(_)) { return false; }
    !matches!(
        c,
        Command::Guests
            | Command::Regs(_)
            | Command::Ram(..)
            | Command::Phys(..)
            | Command::Pcs(..)
            | Command::TraceRead(_)
            | Command::Dumps
            | Command::CrashList
            | Command::CrashGet(_)
            | Command::ConfigShow
    )
}
fn valid(g: usize) -> Result<&'static Guest, &'static str> {
    if g < COUNT.load(Acquire) {
        Ok(&GUESTS[g])
    } else {
        Err("guest is not present in this image")
    }
}
pub fn configure(c: Command, now: u64) -> Result<(), &'static str> {
    match c {
        #[cfg(feature="itrace")]
        Command::Itrace(id, config) => {
            if crate::links::GDB.is_connected() { return Err("detach GDB before instruction tracing"); }
            let g = valid(id)?;
            if g.trigger_kind.load(Acquire) != 0 || g.watches.iter().any(|w|w.load(Acquire)!=0) {
                return Err("clear persistent watches/triggers before instruction tracing");
            }
            g.itrace.arm(config)?;
            g.itrace_stop.store(false,Release);
        }
        #[cfg(feature="itrace")]
        Command::ItraceStop(id) => { valid(id)?.itrace_stop.store(true,Release); }
        Command::Trace {
            range,
            seconds,
            mask,
        } => {
            for g in &GUESTS[..COUNT.load(Acquire)] {
                if let Some((a, n)) = range {
                    g.filter.store(a as u64 | ((n as u64) << 32), Release);
                }
                g.mask.store(mask, Release);
                g.trace_seconds.store(seconds, Relaxed);
                g.trace_until.store(
                    now.saturating_add(FREQ.load(Acquire) * seconds as u64),
                    Release,
                );
            }
        }
        Command::Stop => {
            trace_action(false, now);
        }
        Command::Watch {
            guest,
            addr,
            size,
            kind,
            action,
        } => {
            if crate::links::GDB.is_connected() {
                return Err("detach GDB before changing persistent watches");
            }
            let g = valid(guest)?;
            let packed = addr as u64
                | ((size as u64) << 32)
                | ((kind as u64) << 40)
                | ((action as u64) << 48);
            let slot = g
                .watches
                .iter()
                .find(|w| w.load(Acquire) == 0)
                .ok_or("four persistent watchpoints already configured")?;
            slot.store(packed, Release);
            g.watch_generation.fetch_add(1, Release);
        }
        Command::Clear(id) => {
            let g = valid(id)?;
            for w in &g.watches {
                w.store(0, Release);
            }
            g.watch_generation.fetch_add(1, Release);
        }
        Command::Hang(id, s, r) => {
            let g = valid(id)?;
            g.hang_range.store(r, Release);
            g.hang_seconds.store(s, Release);
        }
        Command::Range(id, a, n) => {
            let g = valid(id)?;
            let slot = g
                .ranges
                .iter()
                .find(|r| r.load(Acquire) == 0)
                .ok_or("four RAM ranges already configured")?;
            slot.store(a as u64 | ((n as u64) << 32), Release);
        }
        Command::Sample(id, on) => {
            valid(id)?.sample.store(on, Release);
        }
        Command::Trigger {
            guest,
            kind,
            addr,
            len,
            action,
        } => {
            if crate::links::GDB.is_connected() {
                return Err("detach GDB before changing triggers");
            }
            let g = valid(guest)?;
            g.trigger_kind.store(0, Release);
            g.trigger.store(addr as u64 | ((len as u64) << 32), Release);
            g.trigger_action.store(action, Release);
            g.trigger_kind.store(kind, Release);
            g.watch_generation.fetch_add(1, Release);
        }
        Command::Capture(id) => {
            valid(id)?.capture.store(5, Release);
        }
        _ => return Err("not a runtime configuration command"),
    }
    Ok(())
}
/// A hardware trigger on either owner controls the common capture window.
/// Each owner still applies its own stage-2 permissions at its next poll.
pub fn trace_action(start: bool, now: u64) {
    for g in &GUESTS[..COUNT.load(Acquire)] {
        let until = if start {
            now.saturating_add(FREQ.load(Relaxed).saturating_mul(g.trace_seconds.load(Relaxed) as u64))
        } else {
            0
        };
        g.trace_until.store(until, Release);
    }
}
pub fn event(id: usize, r: Record) {
    let g = &GUESTS[id];
    record(g, r);
}
fn record(g: &Guest, r: Record) {
    // The flight recorder is useful even before the operator starts tracing.
    // MMIO still obeys the existing explicit range/mask and time budget.
    if !matches!(r.kind, 1 | 2 | 7 | 8) {
        g.history.push(r);
    }
    if r.ticks >= g.trace_until.load(Relaxed) || g.mask.load(Relaxed) & (1u32 << r.kind) == 0 {
        return;
    }
    if r.kind == 1 || r.kind == 2 {
        let packed = g.filter.load(Relaxed);
        if !(Filter {
            start: packed as u32,
            len: (packed >> 32) as u32,
        })
        .contains(r.addr, r.width)
        {
            return;
        }
    }
    g.events.push(r);
    if matches!(r.kind, 1 | 2 | 7 | 8) { g.history.push(r); }
}
// Only explicitly registered memory can be read as host physical. Never MMIO.
struct Region {
    base: AtomicU64,
    host: AtomicU64,
    len: AtomicU64,
}
static PHYS: [Region; 48] = [const {
    Region {
        base: AtomicU64::new(0),
        host: AtomicU64::new(0),
        len: AtomicU64::new(0),
    }
}; 48];
pub fn region(slot: usize, base: u64, host: u64, len: u64) {
    let r = &PHYS[slot];
    r.base.store(base, Relaxed);
    r.host.store(host, Relaxed);
    r.len.store(len, Release);
}
fn resolve(addr: u64, len: usize) -> Option<u64> {
    for r in &PHYS {
        let size = r.len.load(Acquire);
        let base = r.base.load(Relaxed);
        if let Some(off) = addr.checked_sub(base) {
            if off < size && len as u64 <= size - off {
                return Some(r.host.load(Relaxed) + off);
            }
        }
    }
    None
}
fn memory(addr: u64, len: usize) -> Vec<u8> {
    (0..len)
        .map(|i| unsafe { ((addr + i as u64) as *const u8).read_volatile() })
        .collect()
}
fn trace(ids: impl Iterator<Item = usize>) -> Vec<u8> {
    let mut events = Vec::new();
    let mut dropped = 0;
    let mut missed = 0u64;
    for id in ids {
        let g = &GUESTS[id];
        let end = g.events.head();
        dropped += end.saturating_sub(EVENTS as u64);
        for n in end.saturating_sub(EVENTS as u64)..end {
            if let Some(r) = g.events.get(n) {
                events.push(r);
            } else {
                missed += 1;
            }
        }
    }
    events.sort_by_key(|r| (r.ticks, r.guest));
    let mut out = Vec::from(*b"IHVDBG1\0");
    out.extend_from_slice(&FREQ.load(Acquire).to_le_bytes());
    out.extend_from_slice(&dropped.to_le_bytes());
    out.extend_from_slice(&missed.to_le_bytes());
    out.extend_from_slice(&(events.len() as u32).to_le_bytes());
    out.extend_from_slice(&32u32.to_le_bytes());
    for r in events {
        let mut b = [0; 32];
        r.encode(&mut b);
        out.extend_from_slice(&b);
    }
    out
}
pub fn answer(c: Command, now: u64) -> Result<Vec<u8>, &'static str> {
    #[cfg(feature="itrace")]
    if let Command::ItraceRead(id) = c {
        let t = &valid(id)?.itrace;
        let _frozen = t.freeze()?;
        let header = t.header(FREQ.load(Acquire))?;
        let mut out = Vec::from(header);
        let mut i = 0;
        while let Some(r) = t.record(i) {
            let mut bytes = [0;32]; r.encode(&mut bytes); out.extend_from_slice(&bytes); i += 1;
        }
        return Ok(out);
    }
    let mut text = String::new();
    let freq = FREQ.load(Acquire).max(1);
    match c {
        Command::Guests => {
            let _ = writeln!(
                text,
                "counter_hz={freq} config_error={}",
                CONFIG_ERROR.load(Acquire)
            );
            for id in 0..COUNT.load(Acquire) {
                let s = GUESTS[id].snapshot.load().ok_or("snapshot busy; retry")?;
                let _ = writeln!(
                    text,
                    "guest={id} name={} core={} vmid={} state={} sample_ticks={} age_us={} exits={} irq_injections={} last_trap={:#x}",
                    if id == 0 { "Main" } else { "D2" },
                    if id == 0 { 0 } else { 1 },
                    id + 1,
                    ["running", "WFE/WFI", "trapped", "halted"]
                        .get(s.state as usize)
                        .unwrap_or(&"unknown"),
                    s.ticks,
                    now.saturating_sub(s.ticks).saturating_mul(1000000) / freq,
                    s.exits,
                    s.injected,
                    s.trap
                );
            }
        }
        Command::Regs(id) => {
            for id in 0..COUNT.load(Acquire) {
                if id == id_of(id, c) {
                    let s = GUESTS[id].snapshot.load().ok_or("snapshot busy; retry")?;
                    let _ = writeln!(
                        text,
                        "guest={id} ticks={} counter_hz={freq} pc={:#010x} cpsr={:#010x} mode={:#x}",
                        s.ticks,
                        s.r[15],
                        s.cpsr,
                        s.cpsr & 31
                    );
                    for i in 0..15 {
                        let _ = write!(
                            text,
                            "{}={:#010x} ",
                            if i == 13 {
                                format!("sp")
                            } else if i == 14 {
                                format!("lr")
                            } else {
                                format!("r{i}")
                            },
                            s.r[i]
                        );
                    }
                    text.push('\n');
                }
            }
            if let Some(id) = id {
                valid(id)?;
            }
        }
        Command::Ram(id, off, len) => {
            valid(id)?;
            let (pa, size) = RAM[id].get();
            if !crate::ctl::within(off, len, size) {
                return Err("RAM read out of range");
            }
            return Ok(memory((pa + off) as u64, len));
        }
        Command::Phys(addr, len) => {
            let mut data = Vec::with_capacity(len);
            let mut off = 0;
            while off < len {
                let n = (4096 - ((addr + off as u64) & 4095) as usize).min(len - off);
                let pa = resolve(addr.checked_add(off as u64).ok_or("address overflow")?, n)
                    .ok_or("physical region not registered")?;
                data.extend_from_slice(&memory(pa, n));
                off += n;
            }
            return Ok(data);
        }
        Command::Pcs(id, secs, shift) => {
            let g = valid(id)?;
            let end = g.pcs.head();
            let start = end.saturating_sub(PCS as u64);
            let since = now.saturating_sub(freq * secs as u64);
            let mut pcs = Vec::new();
            let mut missed = 0;
            let mut oldest = now;
            for n in start..end {
                if let Some(r) = g.pcs.get(n) {
                    if r.ticks >= since {
                        oldest = oldest.min(r.ticks);
                        pcs.push((r.pc >> shift) << shift);
                    }
                } else {
                    missed += 1;
                }
            }
            let count = pcs.len();
            let top = histogram::<32>(&mut pcs);
            let s = g.snapshot.load().ok_or("snapshot busy; retry")?;
            let _ = writeln!(
                text,
                "guest={id} samples={count} requested_secs={secs} retained_ms={} overwritten={} concurrent_misses={missed} stuck_range={:#010x} stuck_ms={} range_bytes={} sample_hz<=1000",
                now.saturating_sub(oldest).saturating_mul(1000) / freq,
                end.saturating_sub(PCS as u64),
                s.stuck_pc,
                s.stuck_ticks.saturating_mul(1000) / freq,
                g.hang_range.load(Acquire)
            );
            for (pc, count) in top {
                if count > 0 {
                    let _ = writeln!(text, "{pc:#010x} {count}");
                }
            }
        }
        Command::TraceRead(id) => {
            if let Some(id) = id {
                valid(id)?;
            }
            return Ok(trace(
                (0..COUNT.load(Acquire)).filter(|g| id.is_none_or(|id| id == *g)),
            ));
        }
        Command::Dumps => {
            for id in 0..COUNT.load(Acquire) {
                let d = &GUESTS[id].dump;
                let _ = writeln!(
                    text,
                    "guest={id} queued={} saved={} failed={} missed={} requested={}",
                    d.state.load(Acquire),
                    d.saved.load(Acquire),
                    d.failed.load(Acquire),
                    d.missed.load(Acquire),
                    GUESTS[id].capture.load(Acquire)
                );
            }
            text.push_str("card directory: debug/dumps (use card ls/card get)\n");
        }
        Command::CrashList => return Ok(crashes::list().into_bytes()),
        Command::CrashGet(n) => return crashes::get(n),
        Command::CrashDismiss => {
            crashes::dismiss();
            text.push_str("crash overlay dismissed\n");
        }
        Command::ConfigShow => return config_read(),
        Command::ConfigClear => {
            config_write(b"")?;
            text.push_str("next-boot configuration cleared\n");
        }
        Command::ConfigAdd(line) => {
            let mut bytes = config_read()?;
            if bytes.len() + line.len() + 1 > crate::debug_config::FILE_MAX {
                return Err("configuration exceeds 16384 bytes");
            }
            bytes.extend_from_slice(line.as_bytes());
            bytes.push(b'\n');
            config_validate(&bytes)?;
            config_write(&bytes)?;
            text.push_str("saved for next boot\n");
        }
        c => {
            configure(c, now)?;
            text.push_str("applied (capture requests are asynchronous)\n");
        }
    }
    Ok(text.into_bytes())
}
fn id_of(index: usize, c: Command) -> usize {
    match c {
        Command::Regs(Some(g)) => g,
        _ => index,
    }
}
#[cfg(target_arch = "aarch64")]
fn config_read() -> Result<Vec<u8>, &'static str> {
    let mut fs =
        fatfs::Volume::open_data(super::core3::genet3::card()?).map_err(fatfs::Error::describe)?;
    match fs.read("debug/config.txt", crate::debug_config::FILE_MAX) {
        Ok(b) => Ok(b),
        Err(fatfs::Error::NotFound) => Ok(Vec::new()),
        Err(e) => Err(e.describe()),
    }
}
#[cfg(not(target_arch = "aarch64"))]
fn config_read() -> Result<Vec<u8>, &'static str> {
    Err("card unavailable on host")
}
#[cfg(target_arch = "aarch64")]
fn config_write(bytes: &[u8]) -> Result<(), &'static str> {
    config_store(super::core3::genet3::card()?, bytes)
}
pub(crate) fn config_store<D: fatfs::BlockDevice>(dev: D, bytes: &[u8]) -> Result<(), &'static str> {
    config_validate(bytes)?;
    let mut fs = debug_card(dev)?;
    debug_dir(&mut fs, "debug")?;
    fs.write_verified_if_changed("debug/config.txt", bytes)
        .map_err(fatfs::Error::describe)
}
fn debug_card<D: fatfs::BlockDevice>(dev: D) -> Result<fatfs::fat::Fat<fatfs::Part<D>>, &'static str> {
    match fatfs::Volume::open_data(dev).map_err(fatfs::Error::describe)? {
        fatfs::Volume::Fat(fs) => Ok(fs),
        _ => Err("debug card is not FAT"),
    }
}
fn debug_dir<D: fatfs::BlockDevice>(fs: &mut fatfs::fat::Fat<D>, path: &str) -> Result<(), &'static str> {
    match fs.stat(path) {
        Ok(e) if e.dir => Ok(()),
        Ok(_) => Err("debug directory is a file"),
        Err(fatfs::Error::NotFound) => fs.mkdir(path).map_err(fatfs::Error::describe),
        Err(_) => Err("stat debug directory"),
    }
}
#[cfg(not(target_arch = "aarch64"))]
fn config_write(_: &[u8]) -> Result<(), &'static str> {
    Err("card unavailable on host")
}
/// Core 3, before either guest is released. A bad file is reported and no
/// user configuration is applied. Defaults still provide snapshots/sampling.
/// Picker starts reset into a fresh radio image, so this reloads both files
/// on every radio start; uploads never change a running guest's table.
#[cfg(target_arch = "aarch64")]
pub fn boot() {
    crashes::recover();
    let now = hv_core::arch::cntpct_el0();
    let result = (|| {
        let mut fs =
            fatfs::Volume::open_data(super::core3::genet3::card()?).map_err(fatfs::Error::describe)?;
        let bytes = match fs.read("debug/dialogs.txt", crate::debug_config::FILE_MAX) {
            Ok(bytes) => bytes,
            Err(fatfs::Error::NotFound) => Vec::new(),
            Err(e) => return Err(e.describe()),
        };
        let dialogs = hv_core::errwatch::Table::parse(&bytes)?;
        if dialogs.entries[..dialogs.len]
            .iter()
            .any(|e| e.guest as usize >= COUNT.load(Acquire))
        {
            return Err("dialog guest unavailable");
        }
        let bytes = config_read()?;
        config_validate(&bytes)?;
        let s = core::str::from_utf8(&bytes).map_err(|_| "config UTF-8")?;
        let commands = s
            .lines()
            .filter(|s| !s.trim().is_empty() && !s.starts_with('#'))
            .map(parse)
            .collect::<Result<Vec<_>, _>>()?;
        for c in &commands {
            match *c {
                Command::Watch { guest, .. } | Command::Trigger { guest, .. } => {
                    valid(guest)?;
                }
                Command::Hang(g, ..) | Command::Range(g, ..) | Command::Sample(g, ..) => {
                    valid(g)?;
                }
                _ => {}
            }
        }
        // All validation finished before publishing the immutable table.
        unsafe {
            *DIALOG_TABLE.0.get() = dialogs;
        }
        for c in commands {
            configure(c, now)?;
        }
        Ok::<_, &'static str>(())
    })();
    if let Err(why) = result {
        CONFIG_ERROR.store(true, Release);
        bcm2711::uart::print_line(format_args!("debug: configuration error: {why}"));
    }
    READY.store(true, Release);
}
/// Card writes are serialized with existing card operations on core 3. A dump
/// slot holds a pending capture in retained RAM; card retries are paced at 30 s.
#[cfg(target_arch = "aarch64")]
pub fn service() {
    for id in 0..COUNT.load(Acquire) {
        let d = &GUESTS[id].dump;
        if d.state.compare_exchange(2, 3, AcqRel, Acquire).is_err() {
            continue;
        }
        let n = d.len.load(Acquire).min(DUMP_SIZE);
        let bytes = unsafe { &(&*d.bytes.get())[..n] };
        if !d.retained.load(Acquire) {
            // A simultaneous RAM reader can delay the journal copy. Keep the
            // queued capture and complete it here, before any slow I/O.
            if crashes::retain(id, d.sequence.load(Acquire), bytes).is_err() {
                d.state.store(2, Release);
                continue;
            }
            d.retained.store(true, Release);
        }
        let now = hv_core::arch::cntpct_el0();
        if now < d.next_save.load(Acquire) { d.state.store(2, Release); continue; }
        d.next_save.store(now.saturating_add(DUMP_INTERVAL_S.saturating_mul(FREQ.load(Acquire))), Release);
        let ticks = u64::from_le_bytes(bytes[16..24].try_into().unwrap());
        let reason = u32::from_le_bytes(bytes[28..32].try_into().unwrap());
        bcm2711::uart::print_line(format_args!(
            "debug: dump guest={id} ticks={ticks} reason={reason} bytes={n} crc={:08x}",
            hv_core::crc32::update(0, bytes)
        ));
        // Hex lines can be decoded even if the card fails or is absent. No guest
        // core waits for UART or FAT. Each line is atomic in the existing log.
        for (index, chunk) in bytes.chunks(32).enumerate() {
            let mut text = String::new();
            for v in chunk {
                let _ = write!(text, "{v:02x}");
            }
            bcm2711::uart::print_line(format_args!(
                "debug: data guest={id} offset={} {text}",
                index * 32
            ));
        }
        let result = super::core3::genet3::card().and_then(|dev| persist_sequence(dev, id, d.sequence.load(Acquire), bytes));
        let saved = result.is_ok();
        match result {
            Ok(name) => {
                d.saved.fetch_add(1, Release);
                bcm2711::uart::print_line(format_args!("debug: saved {name}"));
            }
            Err(why) => {
                d.failed.fetch_add(1, Release);
                bcm2711::uart::print_line(format_args!("debug: card dump failed: {why}"));
            }
        }
        d.state.store(if saved { 0 } else { 2 }, Release);
    }
}

/// Persist a completed capture; kept generic for remount/rotation host tests.
#[cfg(test)]
pub(crate) fn persist<D: fatfs::BlockDevice>(
    dev: D,
    id: usize,
    bytes: &[u8],
) -> Result<String, &'static str> {
    if id >= MAX_GUESTS || bytes.is_empty() || bytes.len() > DUMP_SIZE {
        return Err("invalid dump bounds");
    }
    let mut fs = debug_card(dev)?;
    for path in ["debug", "debug/dumps"] { debug_dir(&mut fs, path)?; }
    let mut sequence = 0u64;
    for e in fs.read_dir("debug/dumps").map_err(fatfs::Error::describe)? {
        if let Some(n) = e.name.strip_prefix(&format!("g{id}-"))
            .and_then(|s| s.strip_suffix(".bin")).and_then(|s| s.parse::<u64>().ok()) {
            sequence = sequence.max(n.checked_add(1).ok_or("dump sequence exhausted")?);
        }
    }
    persist_sequence(fs.into_device(), id, sequence, bytes)
}

pub(crate) fn persist_sequence<D: fatfs::BlockDevice>(dev: D, id: usize, sequence: u64, bytes: &[u8]) -> Result<String, &'static str> {
    if id >= MAX_GUESTS || bytes.is_empty() || bytes.len() > DUMP_SIZE { return Err("invalid dump bounds"); }
    let mut fs = debug_card(dev)?;
    for path in ["debug", "debug/dumps"] { debug_dir(&mut fs, path)?; }
    let name = format!("debug/dumps/g{id}-{sequence:08}.bin");
    let mut entries = Vec::new();
    for e in fs.read_dir("debug/dumps").map_err(fatfs::Error::describe)? {
        if let Some(n) = e.name.strip_prefix(&format!("g{id}-"))
            .and_then(|s| s.strip_suffix(".bin")).and_then(|s| s.parse::<u64>().ok()) {
            if e.name != format!("g{id}-{sequence:08}.bin") { entries.push((n, e)); }
        }
    }
    entries.sort_by_key(|(n, _)| *n);
    let excess = entries.len().saturating_add(1).saturating_sub(DUMP_FILES);
    // Retire before creation, including legacy oversized files, while retaining
    // crash-journal sequence IDs and making retries of the same ID idempotent.
    for (i, (_, e)) in entries.into_iter().enumerate() {
        if i < excess || e.size > DUMP_SIZE as u64 {
            fs.remove(&format!("debug/dumps/{}", e.name)).map_err(fatfs::Error::describe)?;
        }
    }
    fs.write_verified_if_changed(&name, bytes).map_err(fatfs::Error::describe)?;
    Ok(name)
}

#[cfg(test)]
#[path = "debug/dual_tests.rs"]
mod dual_tests;
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn flight_recorder_survives_trace_stop_without_unfreezing_interactive_ring() {
        let g=Guest::new();
        record(&g,Record {ticks:1,kind:6,..Record::default()});
        assert_eq!((g.history.head(),g.events.head()),(1,0));
        g.trace_until.store(100,Relaxed);g.mask.store(1<<6,Relaxed);
        record(&g,Record {ticks:2,kind:6,..Record::default()});
        g.trace_until.store(0,Relaxed);
        record(&g,Record {ticks:3,kind:6,..Record::default()});
        assert_eq!((g.history.head(),g.events.head()),(3,1));
        assert_eq!(g.events.get(0).unwrap().ticks,2);
        record(&g,Record {ticks:4,kind:2,..Record::default()});
        assert_eq!(g.history.head(),3); // MMIO remains explicitly enabled.
    }
    #[test]
    fn crash_commands_are_strict_and_reads_follow_existing_access_policy() {
        assert_eq!(parse("crash list"),Ok(Command::CrashList));
        assert_eq!(parse("crash get 89"),Ok(Command::CrashGet(89)));
        assert!(!writes(Command::CrashGet(89)));
        assert!(!writes(Command::CrashList));
        assert!(writes(Command::CrashDismiss));
        for s in ["crash get -1","crash get 18446744073709551616","crash get 1 extra","crash delete 0"] { assert!(parse(s).is_err()); }
    }
    #[test]
    fn dialog_event_reads_use_the_read_only_protocol_path() {
        assert!(recognizes("events"));
        assert!(recognizes("events 1"));
        assert_eq!(parse("events").unwrap(), Command::TraceRead(None));
        assert_eq!(parse("events 1").unwrap(), Command::TraceRead(Some(1)));
        assert!(!writes(parse("events").unwrap()));
        assert!(parse("events 2").is_err());
        assert!(parse("events 0 extra").is_err());
    }
    #[test]
    fn parser_rejects_overflow_trailing_and_invalid_watch_ranges() {
        for line in [
            "regs 2",
            "read ram@9 0 4",
            "read phys 0 0",
            "read pcs 0 0",
            "trace mmio 0xffffffff 2",
            "watch write 0x1007 2 dump",
            "watch execute 1 1 dump",
            "config add guests",
            "trigger pc 0 1 run",
            "regs 1 extra",
        ] {
            assert!(parse(line).is_err(), "{line}");
        }
        assert_eq!(parse("read ram@1 0x48 16"), Ok(Command::Ram(1, 72, 16)));
        assert_eq!(
            parse("watch write 0x203e1da0 1 dump"),
            Ok(Command::Watch {
                guest: 0,
                addr: 0x203e1da0,
                size: 1,
                kind: 2,
                action: 0
            })
        );
    }
    #[test]
    fn configuration_is_bounded_and_validated_before_application() {
        let mut text = String::new();
        for _ in 0..5 {
            text.push_str("watch write 0x203e1da0 1 dump\n");
        }
        assert!(config_validate(text.as_bytes()).is_err());
        assert!(config_validate(b"debug hang 0 5 256\ntrace mmio 0xFCFEC000 256 10\n").is_ok());
    }
    #[test]
    fn read_commands_do_not_require_mutation_authorization() {
        assert!(!writes(parse("regs 1").unwrap()));
        assert!(!writes(parse("read trace").unwrap()));
        assert!(writes(parse("watch clear 0").unwrap()));
    }
    #[cfg(feature="itrace")]
    #[test]
    fn instruction_commands_are_bounded_and_boot_configuration_owns_debug_registers() {
        assert!(matches!(parse("itrace 1 512 10 0x20005001 0xfcfec000 2048"),Ok(Command::Itrace(1,_))));
        assert!(!writes(parse("read itrace 0").unwrap()));
        assert!(writes(parse("itrace stop 0").unwrap()));
        for command in ["itrace 0 0 1 boot 0 1", "itrace 0 16384 1 boot 0 1",
            "itrace 0 5 0 boot 0 1", "itrace 0 5 1 boot 0xffffffff 2",
            "itrace 2 5 1 boot 0 1", "itrace 0 5 1 typo 0 1"] {
            assert!(parse(command).is_err(),"{command}");
        }
        let arm = "itrace 0 512 10 boot 0xfcfec000 2048\n";
        assert!(config_validate(arm.as_bytes()).is_ok());
        assert!(config_validate(format!("{arm}{arm}").as_bytes()).is_err());
        assert!(config_validate(format!("{arm}watch write 0x1000 1 dump\n").as_bytes()).is_err());
        assert!(config_validate(format!("{arm}trigger pc 0 0x1000 dump\n").as_bytes()).is_err());
    }
}
