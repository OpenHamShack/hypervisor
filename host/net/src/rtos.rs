//! Runtime-only image descriptions and RAM-only RTOS reads. Descriptions are
//! installed before networking starts; only verification state changes at reset.
use core::cell::UnsafeCell;
use core::{
    fmt::Write,
    sync::atomic::{AtomicU32, Ordering::*},
};
use hv_core::rtos::{self, Descriptor, Memory};
pub const MAX_GUESTS: usize = 2;
struct Slot {
    descriptor: crate::ctl::Region,
    ram: crate::ctl::Region,
    base: AtomicU32,
    state: AtomicU32, // 0 absent, 1 awaiting image, 2 verified, 3 mismatch
}
impl Slot {
    const fn new() -> Self {
        Self {
            descriptor: crate::ctl::Region::new(),
            ram: crate::ctl::Region::new(),
            base: AtomicU32::new(0),
            state: AtomicU32::new(0),
        }
    }
}
static SLOTS: [Slot; MAX_GUESTS] = [const { Slot::new() }; MAX_GUESTS];
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Selection {
    All,
    Guest(usize),
}
pub fn parse(line: &str) -> Result<Selection, &'static str> {
    let mut w = line.split_ascii_whitespace();
    if w.next() != Some("tasks") {
        return Err("tasks [G|all]");
    }
    let selection = match w.next() {
        None | Some("all") => Selection::All,
        Some(s) => {
            let id = s.parse::<usize>().map_err(|_| "tasks [G|all]")?;
            if id >= MAX_GUESTS {
                return Err("unknown guest");
            }
            Selection::Guest(id)
        }
    };
    if w.next().is_some() {
        return Err("tasks [G|all]");
    }
    Ok(selection)
}
/// Bytes remain immutable and alive for the run; call before readers start.
pub fn install(id: usize, bytes: &'static [u8]) -> Result<(), &'static str> {
    let s = SLOTS.get(id).ok_or("unknown RTOS guest")?;
    if s.state.load(Acquire) != 0 {
        return Err("duplicate RTOS descriptor");
    }
    Descriptor::parse(bytes)?;
    s.descriptor.set(bytes.as_ptr() as usize, bytes.len());
    s.state.store(1, Release);
    Ok(())
}
pub fn register(id: usize, base: u32, host: usize, len: usize) {
    let s = &SLOTS[id];
    s.base.store(base, Relaxed);
    s.ram.set(host, len);
}
fn descriptor(s: &Slot) -> Option<Descriptor<'static>> {
    let (p, n) = s.descriptor.get();
    if n == 0 {
        return None;
    }
    Descriptor::parse(unsafe { core::slice::from_raw_parts(p as *const u8, n) }).ok()
}
pub fn invalidate(id: usize) {
    let s = &SLOTS[id];
    if s.state.load(Acquire) != 0 {
        s.state.store(1, Release);
    }
}
pub fn verify(id: usize, base: u32, image: &[u8]) -> bool {
    let s = &SLOTS[id];
    let Some(d) = descriptor(s) else {
        return false;
    };
    let good = d.ram_base() == s.base.load(Acquire)
        && d.ram_len() == s.ram.get().1
        && d.matches(base, image);
    s.state.store(if good { 2 } else { 3 }, Release);
    good
}
struct Ram<'a>(&'a Slot);
impl Memory for Ram<'_> {
    fn read(&self, addr: u32, out: &mut [u8]) -> rtos::Result<()> {
        let (host, len) = self.0.ram.get();
        let off = addr
            .checked_sub(self.0.base.load(Acquire))
            .ok_or("RTOS RAM address")? as usize;
        if off > len || out.len() > len - off {
            return Err("RTOS RAM range");
        }
        for (i, b) in out.iter_mut().enumerate() {
            *b = unsafe { ((host + off + i) as *const u8).read_volatile() };
        }
        Ok(())
    }
}
pub fn report(selection: Selection, out: &mut (impl Write + ?Sized)) -> rtos::Result<()> {
    if let Selection::Guest(id) = selection {
        if id >= MAX_GUESTS || SLOTS[id].ram.get().1 == 0 {
            return Err("guest not present");
        }
    }
    for (id, s) in SLOTS.iter().enumerate() {
        if s.ram.get().1 == 0 || matches!(selection,Selection::Guest(g) if g!=id) {
            continue;
        }
        writeln!(
            out,
            "guest={id} name={}",
            if id == 0 { "Main" } else { "D2" }
        )
        .map_err(|_| "RTOS output")?;
        let reason = match s.state.load(Acquire) {
            0 => Some("no RTOS descriptor"),
            1 => Some("awaiting decompressed image hash"),
            3 => Some("image SHA-256 mismatch"),
            2 => None,
            _ => Some("invalid descriptor state"),
        };
        if let Some(reason) = reason {
            writeln!(out, "tasks unavailable: {reason}").map_err(|_| "RTOS output")?;
            continue;
        }
        let d = descriptor(s).ok_or("invalid RTOS descriptor")?;
        if let Err(why) = rtos::report(d, &Ram(s), out) {
            writeln!(out, "tasks unavailable: {why}").map_err(|_| "RTOS output")?;
        }
    }
    Ok(())
}
struct Output(UnsafeCell<([u8; 192 * 1024], usize)>);
unsafe impl Sync for Output {}
static OUTPUT: Output = Output(UnsafeCell::new(([0; 192 * 1024], 0)));
struct Text<'a>(&'a mut [u8], usize);
impl Write for Text<'_> {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        let end = self.1.checked_add(s.len()).ok_or(core::fmt::Error)?;
        let dst = self.0.get_mut(self.1..end).ok_or(core::fmt::Error)?;
        dst.copy_from_slice(s.as_bytes());
        self.1 = end;
        Ok(())
    }
}
/// # Safety
/// Only core 3's single control connection may call this, with no outstanding
/// output slice. GDB uses report() and never touches this transfer buffer.
pub unsafe fn answer(selection: Selection) -> Result<(usize, u32), &'static str> {
    let (bytes, len) = unsafe { &mut *OUTPUT.0.get() };
    *len = 0;
    let mut text = Text(bytes, 0);
    report(selection, &mut text)?;
    *len = text.1;
    Ok((*len, hv_core::crc32::update(0, &bytes[..*len])))
}
/// # Safety
/// Core 3 only; consume before another answer() or reset of the control state.
pub unsafe fn output(offset: usize) -> &'static [u8] {
    let (bytes, len) = unsafe { &*OUTPUT.0.get() };
    &bytes[offset.min(*len)..*len]
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn selection_is_strict_and_read_only() {
        assert_eq!(parse("tasks"), Ok(Selection::All));
        assert_eq!(parse("tasks 1"), Ok(Selection::Guest(1)));
        for s in [
            "tasks 2",
            "tasks -1",
            "tasks 0 extra",
            "tasks load",
            "tasks all all",
        ] {
            assert!(parse(s).is_err());
        }
        let cmd = crate::ctl::parse(b"tasks 0").unwrap();
        assert!(!crate::ctl::writes(&cmd));
        assert!(matches!(cmd, crate::ctl::Cmd::Tasks(Selection::Guest(0))));
    }

    #[test]
    fn descriptors_bind_to_the_selected_guest_and_expire_on_reset() {
        use std::{boxed::Box, string::String, vec};
        let mut bytes = vec![0; rtos::HEADER];
        bytes[..8].copy_from_slice(b"IHVRTX01");
        // Standard SHA-256 test vector for "abc"; no image-derived values.
        bytes[8..40].copy_from_slice(&[
            0xba, 0x78, 0x16, 0xbf, 0x8f, 0x01, 0xcf, 0xea, 0x41, 0x41, 0x40, 0xde, 0x5d, 0xae,
            0x22, 0x23, 0xb0, 0x03, 0x61, 0xa3, 0x96, 0x17, 0x7a, 0x9c, 0xb4, 0x10, 0xff, 0x61,
            0xf2, 0x00, 0x15, 0xad,
        ]);
        for (i, n) in [
            0x1000u32, 3, 0x1000, 4096, 0x1100, 1, 0x1120, 0x1140, 0x1160, 0x1180, 0x1200, 800,
            1000, 0, 0, 0, 0, 0,
        ]
        .into_iter()
        .enumerate()
        {
            bytes[40 + i * 4..44 + i * 4].copy_from_slice(&n.to_le_bytes());
        }
        let mut memory = vec![0; 4096];
        memory[..3].copy_from_slice(b"abc");
        let memory = Box::leak(memory.into_boxed_slice());
        register(1, 0x1000, memory.as_ptr() as usize, memory.len());
        let bytes = Box::leak(bytes.into_boxed_slice());
        install(1, bytes).unwrap();
        assert!(!verify(0, 0x1000, b"abc"));
        assert!(!verify(1, 0x1000, b"abd"));
        let mut out = String::new();
        report(Selection::Guest(1), &mut out).unwrap();
        assert!(out.contains("SHA-256 mismatch"));
        assert!(verify(1, 0x1000, b"abc"));
        assert_eq!(SLOTS[1].state.load(Acquire), 2);
        invalidate(1);
        out.clear();
        report(Selection::Guest(1), &mut out).unwrap();
        assert!(out.contains("awaiting"));
        assert!(install(1, bytes).is_err());
    }
}
