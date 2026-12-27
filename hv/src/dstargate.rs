//! RAM-only RX transition observer. Captures before existing refusal sinks.
//! Frozen records drain slowly enough for fw_try's UART ring; gaps fail offline.
use super::*;
use dstargate_buffer::{Capture, Row};
#[cfg(any(feature = "picked", feature = "card", feature = "picker", feature = "sd-image", feature = "netboot", feature = "tx-trace", feature = "ohs-store-log"))]
compile_error!("dstargate is an exclusive RAM-only receive observer");
static mut CAPTURE: Capture<131072> = Capture::new();
static mut ACTIVE: bool = false;
static mut DRAIN: Option<usize> = None;
static mut LAST: u64 = 0;
// MOSI framing is independent of peer acceptance, including rejected TX requests.
static mut FRAME: ([u8; 48], usize, usize) = ([0; 48], 0, 0);
fn capture() -> &'static mut Capture<131072> { unsafe { &mut *(&raw mut CAPTURE) } }
fn push(row: Row) { if unsafe { ACTIVE } { capture().push(row); } }
pub fn write(_ns: u64, _pc: u32, address: u32, size: u8, value: u32) {
    if dstargate_buffer::relevant(address, size) { push(Row::store(0, address, size, value)); }
}
pub fn read(address: u32, size: u8, value: u32) {
    if address == 0x08000000 { push(Row::store(5, address, size, value)); }
}
pub fn install(vm: &mut Vm) {
    radio::control_trace::install(|kind, bytes| {
        if kind == "serial" {
            if let Some(row) = Row::bytes(3, bytes) { push(row); }
            else if unsafe { ACTIVE } { capture().overflow = true; }
        } else if kind == "dma-store" {
            if bytes.len() < 5 { if unsafe { ACTIVE } { capture().overflow = true; } return; }
            let address = u32::from_le_bytes(bytes[..4].try_into().unwrap());
            let size = bytes[4];
            for value in bytes[5..].chunks_exact(4) {
                if dstargate_buffer::relevant(address, size) {
                    push(Row::store(1, address, size, u32::from_le_bytes(value.try_into().unwrap())));
                }
            }
        }
    });
    vm.board.parts.dsp.wire_observer = Some(|_, mosi, _| {
        let (buf, used, length) = unsafe { &mut *(&raw mut FRAME) };
        if *used == 0 {
            if mosi == 0xff { return; }
            if !(2..48).contains(&mosi) { if unsafe { ACTIVE } { capture().overflow = true; } return; }
            *length = mosi as usize + 1;
        }
        buf[*used] = mosi; *used += 1;
        if *used == *length {
            if let Some(row) = Row::bytes(2, &buf[..*used]) { push(row); }
            *used = 0;
        }
    });
}
/// Only these host diagnostic commands are intercepted on hv's 7309 bridge.
/// They never reach the guest; the token-gated OHS console is a separate socket.
pub fn command(board: &mut radio::board::Board, line: &[u8]) -> bool {
    let Ok(text) = core::str::from_utf8(line) else { return false; };
    if let Some(label) = text.strip_prefix("!dstargate begin ") {
        if !matches!(label, "fm-dv-1" | "dv-fm-1" | "fm-dv-2" | "dv-fm-2")
            || unsafe { ACTIVE || matches!(DRAIN, Some(_)) } {
            println!("dstargate: error busy-or-label"); return true;
        }
        capture().clear();
        let cpld = board.parts.cpld.read(0, false);
        println!("dstargate: begin {label} cpld={cpld:02x}");
        // Configuration only. Never read a FIFO, status ack or CHCTRL.
        use hv_core::mmio::Device;
        let ctx = Ctx { now_ns: 0 };
        let mut peer = rza1::ssif::NoPeer;
        for ch in 0..6 {
            for off in [0, 0x10, 0x24] {
                let offset = ch * rza1::map::SSIF_STRIDE + off;
                let value = board.soc.dev.ssif.port(&mut peer).read(&ctx, offset, 4);
                capture().push(Row::store(4, 0xe820_b000 + offset, 4, value));
            }
        }
        for ch in 0..16 {
            let base = (ch / 8) * 0x400 + (ch % 8) * 0x40;
            for off in [0, 4, 8, 0xc, 0x10, 0x14, 0x2c, 0x30, 0x38, 0x3c] {
                let value = board.soc.dmac.read(&ctx, base + off, 4);
                capture().push(Row::store(4, 0xe820_0000 + base + off, 4, value));
            }
        }
        for off in (0..0x20).step_by(4) {
            let value = board.soc.dmars.read(&ctx, off, 4);
            capture().push(Row::store(4, 0xfcfe_1000 + off, 4, value));
        }
        unsafe { ACTIVE = true; }
        if unsafe { FRAME.1 != 0 } { capture().overflow = true; }
        return true;
    }
    if text == "!dstargate finish" {
        // End this RAM try through hv's ordinary budget/holding path.
        unsafe { ACTIVE = false; DRAIN = None; }
        guest().budget.store(1, core::sync::atomic::Ordering::Relaxed);
        return true;
    }
    if text == "!dstargate end" {
        if !unsafe { ACTIVE } { println!("dstargate: error no-window"); return true; }
        unsafe { ACTIVE = false; DRAIN = Some(0); }
        if unsafe { FRAME.1 != 0 } { capture().overflow = true; }
        return true;
    }
    false
}
pub fn poll() {
    let Some(mut at) = (unsafe { DRAIN }) else { return; };
    let t = now();
    if t.wrapping_sub(unsafe { LAST }) < arch::cntfrq_el0() / 20 { return; }
    unsafe { LAST = t; }
    let c = capture();
    for _ in 0..8 {
        if at == c.len {
            println!("dstargate: end rows={} overflow={}", c.len, c.overflow as u8);
            unsafe { DRAIN = None; } return;
        }
        let r = c.rows[at];
        if r.kind == 2 || r.kind == 3 {
            let mut hex = [0; 96];
            for (i, &b) in r.data[..r.size as usize].iter().enumerate() {
                hex[2*i] = b"0123456789abcdef"[(b >> 4) as usize];
                hex[2*i+1] = b"0123456789abcdef"[(b & 15) as usize];
            }
            println!("dstargate: row {} {} {:08x} {} {} {}", at+1, r.kind, r.address, r.size,
                core::str::from_utf8(&hex[..r.size as usize*2]).unwrap(), r.count);
        } else {
            println!("dstargate: row {} {} {:08x} {} {:08x} {}", at+1, r.kind, r.address, r.size,
                u32::from_le_bytes(r.data[..4].try_into().unwrap()), r.count);
        }
        at += 1;
    }
    unsafe { DRAIN = Some(at); }
}
