//! Test-only, bounded recovery evidence. Sequence numbers expose UART loss.
//! Raw CPU stores at sensitive addresses plus completed selector words.
use super::*;
use core::sync::atomic::{AtomicBool, AtomicU64, Ordering::Relaxed};
static SEQ: AtomicU64 = AtomicU64::new(0);
static NS: AtomicU64 = AtomicU64::new(0);
static PC: AtomicU64 = AtomicU64::new(0);
static POLL: AtomicBool = AtomicBool::new(false);
static ANSWERED: AtomicBool = AtomicBool::new(false);
fn serial() -> u64 { SEQ.fetch_add(1, Relaxed) + 1 }
pub fn context(ns: u64, pc: u32) { NS.store(ns, Relaxed); PC.store(pc as u64, Relaxed); }
pub fn event(what: &str) {
    println!("wdt-proof: seq={} ns={} event={what}", serial(), NS.load(Relaxed));
}
pub fn install() {
    radio::control_trace::install(observe);
    event("start");
    event("bootstrap");
}
pub fn reset(ns: u64) {
    context(ns, radio::RESET_PC);
    POLL.store(false, Relaxed); ANSWERED.store(false, Relaxed);
    unsafe { RX = (0, false, false, 0); }
    event("reset");
}
// Single MAIN executor owns the byte assemblers, like the board's MMIO.
static mut LINE: ([u8; 128], usize) = ([0; 128], 0);
// decoded length, escaped, started, first payload address
static mut RX: (usize, bool, bool, u8) = (0, false, false, 0);
pub fn read(ns: u64, addr: u32, value: u32) {
    if addr != 0xe800_8814 || !POLL.load(Relaxed) || ANSWERED.load(Relaxed) { return; }
    let (n, escape, started, offset) = unsafe { &mut *(&raw mut RX) };
    let mut b = value as u8;
    if !*started { if b == 0xfc { *started = true; *n = 0; *escape = false; } return; }
    if *escape { if !(0x0b..=0x0f).contains(&b) { *started = false; return; } b += 0xf0; *escape = false; }
    else if b == 0xff { *escape = true; return; }
    else if b == 0xfe {
        // FC 06 20 requests the ADC span 0x2d..0x32. A complete frame
        // consumed by MAIN, not an ACK/offer or merely a queued reply.
        if *offset <= 0x2d && *n >= (0x33 - *offset as usize) + 1 {
            context(ns, PC.load(Relaxed) as u32);
            event("answered-poll"); ANSWERED.store(true, Relaxed);
        }
        *started = false; return;
    } else if b >= 0xfb { *started = false; return; }
    if *n == 0 { *offset = b; }
    *n += 1;
    if *n > 65 { *started = false; }
}
pub fn write(ns: u64, pc: u32, addr: u32, size: u8, value: u32) {
    context(ns, pc);
    if addr == 0xe800_700c {
        let (line, n) = unsafe { &mut *(&raw mut LINE) };
        if value as u8 == b'\n' {
            if let Ok(s) = core::str::from_utf8(&line[..*n]) {
                if let Some(at) = s.find("WDTTEST ") {
                    let s = &s[at..];
                    println!("wdt-proof: seq={} ns={ns} card={s}", serial());
                    if s.starts_with("WDTTEST COMPLETE") { event("end"); }
                }
            }
            *n = 0;
        } else if *n < line.len() { line[*n] = value as u8; *n += 1; }
    }
    // Include all byte lanes and overlapping wide stores.
    let overlap = |a: u32, end: u32| addr < end && addr.saturating_add(size as u32) > a;
    let sensitive = overlap(0x0400_0404, 0x0400_0408)
        || overlap(0x0400_0600, 0x0400_064c)
        || overlap(0x0400_06c4, 0x0400_06c8)
        || overlap(0x0400_0704, 0x0400_0708)
        || overlap(0x0800_0000, 0x0800_0004)
        || overlap(0xe820_b000, 0xe820_b800) // SSIF0 / DR_MOD
        || overlap(0xe820_0100, 0xe820_0140) // DMA4
        || ((0xfcfe_3000..0xfcfe_8000).contains(&addr)
            && overlap((addr & !0xff) + 0x14, (addr & !0xff) + 0x18));
    if sensitive {
        println!("wdt-proof: seq={} ns={ns} store={addr:08x}/{size}/{value:08x}/{pc:08x}", serial());
    }
}
fn observe(kind: &str, bytes: &[u8]) {
    if kind == "power" { event("power-button"); }
    if kind == "sub" {
        POLL.store(bytes == [0xfc, 6, 0x20], Relaxed);
        unsafe { RX = (0, false, false, 0); }
    }
    if kind == "serial" {
        let mut hex = [0u8; 14];
        if bytes.len() != 7 { event("invalid-serial"); return; }
        for (i, &b) in bytes.iter().enumerate() {
            hex[2*i] = b"0123456789abcdef"[(b >> 4) as usize];
            hex[2*i+1] = b"0123456789abcdef"[(b & 15) as usize];
        }
        println!("wdt-proof: seq={} ns={} serial={} pc={:08x}", serial(), NS.load(Relaxed),
                 core::str::from_utf8(&hex).unwrap(), PC.load(Relaxed));
    }
}
