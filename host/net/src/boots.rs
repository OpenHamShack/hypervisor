//! Core 3's timing history service. Only this core touches the backend/cache;
//! guest CPUs publish first observations through Live's atomics.
use cardstore::boots::{History, Live, Record};
use cardstore::store::valid_name;
use core::cell::UnsafeCell;

pub struct Backend {
    pub load: fn(&str) -> Result<History, &'static str>,
    pub store: fn(&Record) -> Result<(), &'static str>,
}
struct State {
    live: Option<&'static Live>,
    template: Record,
    backend: Option<Backend>,
    current: Option<Record>,
    failed: bool,
    epoch: u64,
}
struct Shared(UnsafeCell<State>);
unsafe impl Sync for Shared {}
static STATE: Shared = Shared(UnsafeCell::new(State {
    live: None,
    template: Record::EMPTY,
    backend: None,
    current: None,
    failed: false,
    epoch: 0,
}));

/// Before core 3 starts. Backend is absent for a RAM-only boot; timings are
/// still available live, with sequence 0 and no writes to an unrelated card.
/// # Safety
/// Call once, before any core can call poll or answer.
pub unsafe fn register(live: &'static Live, template: Record, backend: Option<Backend>) {
    unsafe {
        *STATE.0.get() = State {
            live: Some(live),
            template,
            backend,
            current: None,
            failed: false,
            epoch: 0,
        };
    }
}

/// Core 3 idle callback: at most one checkpoint for each changed snapshot.
/// Card errors disable writes for this boot; status remains readable. No
/// retry loop can perturb a boot being measured or hammer a failing card.
pub fn poll() {
    let s = unsafe { &mut *STATE.0.get() };
    let Some(live) = s.live else { return };
    let Some((epoch, times)) = live.checkpoint() else {
        return;
    };
    if epoch != s.epoch {
        s.current = None;
        s.epoch = epoch;
    }
    if s.current.is_none() {
        let sequence = if let Some(b) = s.backend.as_ref() {
            match (b.load)(s.template.radio.as_str()).and_then(|h| h.next_sequence()) {
                Ok(seq) => seq,
                Err(_) => {
                    s.failed = true;
                    0
                }
            }
        } else {
            0
        };
        s.current = Some(Record {
            sequence,
            attempt: (epoch / 2).min(u32::MAX as u64) as u32,
            ..s.template
        });
    }
    let old = s.current.unwrap();
    if times == old.times {
        return;
    }
    let r = Record {
        times,
        revision: old.revision + 1,
        ..old
    };
    if !s.failed
        && let Some(b) = s.backend.as_ref()
        && (b.store)(&r).is_err() {
        s.failed = true;
    }
    s.current = Some(r);
}

/// JSONL body; the control transport prefixes its byte length and CRC.
/// Includes history plus this boot's live snapshot even if card I/O failed.
pub fn answer_into(
    name: Option<&str>,
    out: &mut impl core::fmt::Write,
) -> Result<(), &'static str> {
    poll();
    let s = unsafe { &*STATE.0.get() };
    if s.live.is_none() && s.backend.is_none() {
        return Err("boot history unavailable in this image");
    }
    if s.live.is_none() && name.is_none() {
        for radio in ["ic7300", "ic705", "ic9700", "ic7610"] {
            answer_into(Some(radio), out)?;
        }
        return Ok(());
    }
    let wanted = name.unwrap_or(s.template.radio.as_str());
    if !valid_name(wanted) {
        return Err("boots [radio-name]");
    }
    let current = wanted == s.template.radio.as_str();
    let loaded = if let Some(b) = s.backend.as_ref() {
        (b.load)(wanted)
    } else {
        Ok(History::EMPTY)
    };
    let read_failed = loaded.is_err();
    let mut history = match loaded {
        Ok(h) => h,
        Err(_) if current => History::EMPTY,
        Err(e) => return Err(e),
    };
    if current
        && let Some(r) = s.current {
        if r.sequence != 0 {
            history.insert(r);
        } else {
            r.json(out).map_err(|_| "boot output")?;
        }
    }
    history.json(out).map_err(|_| "boot output")?;
    // A distinct metadata line cannot be mistaken for a successful milestone.
    if current {
        writeln!(
            out,
            "{{\"status\":\"{}\",\"capacity\":{}}}",
            if s.failed || read_failed {
                "storage-error"
            } else if s.backend.is_some() {
                "persistent"
            } else {
                "volatile"
            },
            cardstore::boots::CAPACITY
        )
        .map_err(|_| "boot output too large")?;
    }
    Ok(())
}

/// An observer has checked the LCD. This only annotates telemetry and never
/// sends an input/CI-V byte to the radio. Timestamp supplied by the hypervisor.
pub fn mark_operate(guest: usize) -> Result<(), &'static str> {
    let s = unsafe { &*STATE.0.get() };
    let live = s.live.ok_or("no radio boot")?;
    if guest >= s.template.guests as usize {
        return Err("no such guest");
    }
    let times = live.snapshot();
    let at = times[guest][cardstore::boots::LCD];
    if at == cardstore::boots::MISSING {
        return Err("no LCD frame observed");
    }
    let mark = MARK.0.get();
    let f = unsafe { *mark }.ok_or("boot observer unavailable")?;
    f(guest);
    Ok(())
}
struct Mark(UnsafeCell<Option<fn(usize)>>);
unsafe impl Sync for Mark {}
static MARK: Mark = Mark(UnsafeCell::new(None));
/// # Safety
/// Set once before core 3 starts, alongside register.
pub unsafe fn observer(f: fn(usize)) {
    unsafe {
        *MARK.0.get() = Some(f);
    }
}

/// # Safety
/// Picker only, before networking starts. No live radio attempt is created.
pub unsafe fn register_history(backend: Backend) {
    unsafe {
        *STATE.0.get() = State {
            live: None,
            template: Record::EMPTY,
            backend: Some(backend),
            current: None,
            failed: false,
            epoch: 0,
        };
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::{string::String, vec::Vec};
    fn answer(name: Option<&str>) -> Result<Vec<u8>, &'static str> {
        let mut out = String::new();
        answer_into(name, &mut out)?;
        Ok(out.into_bytes())
    }
    use cardstore::{
        boots::{self, MISSING},
        store::Text,
    };
    use std::sync::Mutex;
    static DISK: Mutex<History> = Mutex::new(History::EMPTY);
    static WRITES: core::sync::atomic::AtomicU64 = core::sync::atomic::AtomicU64::new(0);
    fn load(_: &str) -> Result<History, &'static str> {
        Ok(*DISK.lock().unwrap())
    }
    fn store(r: &Record) -> Result<(), &'static str> {
        DISK.lock().unwrap().insert(*r);
        WRITES.fetch_add(1, core::sync::atomic::Ordering::Relaxed);
        Ok(())
    }
    fn bad(_: &str) -> Result<History, &'static str> {
        Err("unreadable")
    }
    #[test]
    fn largest_dual_guest_export_fits_without_allocation() {
        let mut history = History::EMPTY;
        for sequence in 1..=16 {
            history.insert(Record {
                sequence,
                radio: Text::new("ic7610").unwrap(),
                build: Text::new(&"\"".repeat(64)).unwrap(),
                profile: Text::new(&"\\".repeat(64)).unwrap(),
                guests: 2,
                times: [[u64::MAX - 1; 7]; 2],
                ..Record::EMPTY
            });
        }
        let mut out = Output::new();
        let radios = if cfg!(feature = "pi400") { 4 } else { 1 };
        for _ in 0..radios {
            history.json(&mut out).unwrap();
        }
        out.frame().unwrap();
    }
    #[test]
    fn bounded_transport_frames_whole_body_and_crc() {
        use core::fmt::Write;
        let mut out = Output::new();
        out.write_str("{\"synthetic\":true}\n").unwrap();
        out.frame().unwrap();
        let bytes = out.bytes();
        let nl = bytes.iter().position(|b| *b == b'\n').unwrap();
        let header = core::str::from_utf8(&bytes[..nl]).unwrap();
        let fields: Vec<_> = header.split_whitespace().collect();
        assert_eq!(fields[0], "ok");
        assert_eq!(fields[1].parse::<usize>().unwrap(), bytes.len() - nl - 1);
        assert_eq!(
            u32::from_str_radix(fields[2], 16).unwrap(),
            hv_core::crc32::update(0, &bytes[nl + 1..])
        );
        let mut delivered = Vec::new();
        for part in bytes.chunks(3) {
            delivered.extend_from_slice(part);
        }
        assert_eq!(delivered, bytes);
        out.clear();
        assert!(out.write_str(&"x".repeat(65537)).is_err());
    }
    #[test]
    fn service_checkpoints_once_reopens_retains_partial_boots_and_reports_errors() {
        let live = std::boxed::Box::leak(std::boxed::Box::new(Live::new()));
        let r = Record {
            radio: Text::new("ic7300").unwrap(),
            guests: 2,
            ..Record::EMPTY
        };
        live.mark(0, 0, 0);
        unsafe {
            register(live, r, Some(Backend { load, store }));
        }
        poll();
        poll();
        assert_eq!(WRITES.load(core::sync::atomic::Ordering::Relaxed), 1);
        live.mark(1, boots::GUEST, 42);
        poll();
        let h = load("").unwrap();
        assert_eq!(h.next_sequence(), Ok(2));
        assert_eq!(h.records[0].unwrap().times[0][boots::LCD], MISSING);
        let body = String::from_utf8(answer(None).unwrap()).unwrap();
        assert!(body.contains("\"guest\":42"));
        assert!(body.contains("persistent"));
        live.reset();
        live.mark(0, boots::GUEST, 1);
        poll();
        assert_eq!(load("").unwrap().next_sequence(), Ok(3));
        assert_eq!(load("").unwrap().records[1].unwrap().times[0][0], MISSING);
        unsafe {
            register(live, r, Some(Backend { load: bad, store }));
        }
        poll();
        let body = String::from_utf8(answer(None).unwrap()).unwrap();
        assert!(body.contains("storage-error"));
        assert!(body.contains("\"guest\":1"));
        assert!(mark_operate(2).is_err());
        assert!(mark_operate(0).is_err());
        unsafe {
            register(live, r, None);
        }
        assert!(
            String::from_utf8(answer(None).unwrap())
                .unwrap()
                .contains("volatile")
        );
        assert!(crate::ctl::parse(b"boots extra more").is_err());
        assert!(crate::ctl::parse(b"boots ../ic705").is_err());
        assert!(crate::ctl::parse(b"boots mark operate 2").is_err());
        assert!(!crate::ctl::writes(
            &crate::ctl::parse(b"boots ic705").unwrap()
        ));
        assert!(crate::ctl::writes(
            &crate::ctl::parse(b"boots mark operate 1").unwrap()
        ));
    }
}

/// A bounded transport buffer, also usable on the Zero where no allocator
/// exists. Owned by each control connection, so stopped clients cannot pin
/// the Pi's card-operation bump arena or prevent its reset between saves.
pub struct Output {
    bytes: [u8; if cfg!(feature = "pi400") {
        65536
    } else {
        32768
    }],
    len: usize,
}
impl Default for Output {
    fn default() -> Self {
        Self::new()
    }
}
impl Output {
    pub const fn new() -> Self {
        Self {
            bytes: [0; if cfg!(feature = "pi400") {
                65536
            } else {
                32768
            }],
            len: 64,
        }
    }
    pub fn clear(&mut self) {
        self.len = 64;
    }
    pub fn len(&self) -> usize {
        self.len
    }
    pub fn bytes(&self) -> &[u8] {
        &self.bytes[..self.len]
    }
    /// Reserve 64 bytes for the length/CRC header while rendering the body,
    /// then move it beside the body. The transport sends both with offsets.
    pub fn frame(&mut self) -> Result<(), &'static str> {
        use core::fmt::Write;
        struct Header {
            bytes: [u8; 64],
            len: usize,
        }
        impl Write for Header {
            fn write_str(&mut self, s: &str) -> core::fmt::Result {
                let n = self.len + s.len();
                if n > 64 {
                    return Err(core::fmt::Error);
                }
                self.bytes[self.len..n].copy_from_slice(s.as_bytes());
                self.len = n;
                Ok(())
            }
        }
        let mut header = Header {
            bytes: [0; 64],
            len: 0,
        };
        let size = self.len - 64;
        let crc = hv_core::crc32::update(0, &self.bytes[64..self.len]);
        writeln!(header, "ok {size} {crc:08x}").map_err(|_| "boot header")?;
        self.bytes.copy_within(64..self.len, header.len);
        self.bytes[..header.len].copy_from_slice(&header.bytes[..header.len]);
        self.len = size + header.len;
        Ok(())
    }
}
impl core::fmt::Write for Output {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        let end = self.len.checked_add(s.len()).ok_or(core::fmt::Error)?;
        let dst = self.bytes.get_mut(self.len..end).ok_or(core::fmt::Error)?;
        dst.copy_from_slice(s.as_bytes());
        self.len = end;
        Ok(())
    }
}
