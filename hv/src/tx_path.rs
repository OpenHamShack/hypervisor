//! Read-only requested-path snapshot. No guest control or peripheral reads.
use super::*;
use core::fmt::Write;
struct Line { bytes: [u8; 4096], n: usize }
impl Write for Line {
    fn write_str(&mut self, value: &str) -> core::fmt::Result {
        let end = self.n + value.len();
        if end > self.bytes.len() { return Err(core::fmt::Error); }
        self.bytes[self.n..end].copy_from_slice(value.as_bytes()); self.n = end;
        Ok(())
    }
}
pub fn command(vm: &mut Vm, line: &[u8], t: u64) -> bool {
    if line == b"txpath info" {
        println!("txpath-info: attempted-before-refusal dr-amod=unavailable");
        return true;
    }
    let Some(phase) = line.strip_prefix(b"txpath ") else { return false; };
    if !matches!(phase, b"pre" | b"keyed" | b"restore" | b"probe") {
        println!("sat-test: refused"); return true;
    }
    let mut out = Line { bytes: [0; 4096], n: 0 };
    radio::tx_path::dump(&mut out, core::str::from_utf8(phase).unwrap(), guest_ns(vm, t))
        .expect("txpath snapshot overflow");
    radio::tx_path::publish(&out.bytes[..out.n]);
    println!("txpath: {}", core::str::from_utf8(&out.bytes[..out.n]).unwrap());
    true
}
static DUE: core::sync::atomic::AtomicU64 = core::sync::atomic::AtomicU64::new(0);
pub fn tick(vm: &mut Vm, t: u64) {
    use core::sync::atomic::Ordering::Relaxed;
    let ns = guest_ns(vm, t);
    let code = radio::tx_path::take_request();
    if code & 0x10000 != 0 {
        radio::tx_path::waiting(true);
        DUE.store(ns + (code & 0xffff) as u64 * 1_000_000, Relaxed);
    }
    else if let Some(line) = match code {
        1 => Some(&b"txpath info"[..]), 2 => Some(&b"txpath pre"[..]),
        3 => Some(&b"txpath keyed"[..]), 4 => Some(&b"txpath restore"[..]),
        5 => Some(&b"txpath probe"[..]), _ => None,
    } { command(vm, line, t); }
    let due = DUE.load(Relaxed);
    if due != 0 && ns >= due {
        DUE.store(0, Relaxed);
        radio::tx_path::waiting(false);
        println!("txpath-settled: ns={ns}");
    }
}
