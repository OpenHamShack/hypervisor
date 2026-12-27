//! RAM-test observation only. Never changes a peripheral or TX refusal.
// `&raw` on a `static mut` is deliberate: the plain reference clippy
// suggests is what edition 2024's `static_mut_refs` rejects.
#![allow(clippy::deref_addrof)]
#[cfg(not(test))] use crate::uart;
use core::sync::atomic::{AtomicU64, Ordering::Relaxed};
static SEQ: AtomicU64 = AtomicU64::new(0);
static NS: AtomicU64 = AtomicU64::new(0);
static FIRST_CS: AtomicU64 = AtomicU64::new(0);
// Coordinator's checklist item 1 (8 Dec 2026, fmtx3-tx's own tx::boot,
// "PERMITTED"): is CS1 +0x7a0 (guest_rx::IDENT) actually read, and with
// what value - a direct check of the one register this whole chain
// stands on, independent of whether fm::emergency's own writes further
// downstream get traced at all.
static IDENT_SEEN: AtomicU64 = AtomicU64::new(0);
pub const DEFAULT_GUARD: u32 = 0x0c5f_ffc0;
pub fn guard_address() -> u32 {
    option_env!("ICOM_HV_TXCHECK_GUARD").and_then(|s| u32::from_str_radix(s.trim_start_matches("0x"), 16).ok()).unwrap_or(DEFAULT_GUARD)
}
pub fn context(ns: u64) { NS.store(ns, Relaxed); }
pub fn event(what: &str) {
    println!("txcheck: seq={} ns={} event={what}", SEQ.fetch_add(1, Relaxed)+1, NS.load(Relaxed));
}
pub fn install() {
    crate::radio::control_trace::install(observe);
    event("start"); event("bootstrap");
}
pub fn reset(ns: u64) { context(ns); FIRST_CS.store(0, Relaxed); event("reset"); }

// A real Pi 4 fixture run pushed 547,674 store/read lines through the UART
// ring (64 KiB, read once a second) in 520 s: the ring lost 476 stretches
// of lines before the harness ever saw them, failing the strict sequence
// check on every case (private/fw/runs/20261207-170045-ic9700-tx770-fixture-
// stock-b, 7 Dec 2026). The original filter logged every write anywhere in
// the 1 KiB CS1 window and the 16-byte CS2 window; almost all of that is
// ordinary RX chatter no TX case is judged on. Keep only the words a TX
// decision is actually judged on (transmit-sequence.md, cs2-cpld.md), and
// only when a kept word's value changes: `changed()` below is bandtrace.rs's
// address-keyed last-value table, reused here for the same reason.
const CS1_TX: [u32; 9] = [0x400, 0x488, 0x588, 0x600, 0x688, 0x68c, 0x704, 0x738, 0x73c];

#[derive(Clone, Copy)]
struct Row { address: u32, last: u32, count: u32, shown: u32 }
// 64, not 32: cs1_tx reads now keep their own slot alongside the matching
// write's (access()'s `key`, the high bit), doubling that address family's
// share alone; a full table only stops deduplicating the overflow (never
// drops a line), but there is no reason to pay that in volume when the
// fix is this cheap. 1024 since the whole CS1 +0x400..+0x7ff store window
// (256 words) and every GPIO register (14 families x 12 ports) joined it
// (8 Dec 2026, below): bandtrace.rs's own table size for the same job.
const SLOTS: usize = 1024;
static mut ROWS: [Row; SLOTS] = [Row { address: 0, last: 0, count: 0, shown: 0 }; SLOTS];
// True the first time an address is seen, or whenever its value differs
// from the last one kept for it; false for a repeat of the same value.
// A full table (should never happen: far fewer distinct addresses are
// watched than SLOTS) never silently drops an address - it just stops
// deduplicating it, which only adds lines, never loses one.
fn changed(address: u32, value: u32) -> bool { note(address, value, u32::MAX) == Note::Print }

#[derive(PartialEq, Debug)]
enum Note { Print, Skip, Quiet }
// changed(), plus a per-window ceiling on how many lines one key may print:
// the words added on 8 Dec 2026 (every CS1 +0x400..+0x7ff store, every GPIO
// register) have no history on the Pi's 64 KiB ring yet, unlike the nine
// CS1_TX words, and one of them turning out to be a loop that rewrites a
// changing value every few microseconds (an ALC or AGC word, say) would
// otherwise bring back the 547k-line overflow above. Past `cap` lines in one
// window the key goes quiet - one `quiet=` line says so, and its next change
// after the next input() prints again - rather than silently vanishing.
// Existing words pass u32::MAX, so their behaviour is exactly as before.
fn note(address: u32, value: u32, cap: u32) -> Note {
    let rows = unsafe { &mut *(&raw mut ROWS) };
    let mut slot = ((address ^ (address >> 12)) as usize) % SLOTS;
    for _ in 0..SLOTS {
        let r = &mut rows[slot];
        if r.count == 0 || r.address == address {
            let first = r.count == 0;
            if first { r.shown = 0; }
            r.address = address;
            r.count = r.count.wrapping_add(1);
            if !(first || r.last != value) { return Note::Skip; }
            r.last = value;
            if r.shown >= cap { return Note::Skip; }
            r.shown += 1;
            return if r.shown == cap && cap != u32::MAX { Note::Quiet } else { Note::Print };
        }
        slot = (slot + 1) % SLOTS;
    }
    Note::Print
}
// How many changed lines a newly watched key may print in one window
// (see note()). Stock's whole 3-cycle key capture printed under 2,000
// store lines in total; 32 per key per window is far past any real
// sequencing write, and only bounds a runaway one.
const NEW_CAP: u32 = 32;
// A console-send stimulus (the key-on mark `fresh_reference()` and every
// case judge actually key their window on, but also any other input: an
// arm, a fault trigger, an unkey) starts a fresh window: the dedup above is
// right across a window (a TX decision does not re-announce a register it
// left exactly as the last decision did), but wrong *across* one, where a
// second attempt that happens to want the same bits as an earlier one would
// otherwise vanish into "no change" and look like it was never attempted at
// all. 7 Dec 2026: stock-b's own cold-boot TX self-test left CS1 +0x400 at
// 0x00800100, and the later CI-V key-on's own write - the one
// fresh_reference() is actually looking for - asked for that same value, so
// nothing printed and "stock never attempted TX bit23" raised on a run that
// had plainly attempted one (private/fw/runs/20261207-201535-ic9700-
// tx770-stockfix-stock-b). Resetting on every input(), not only a key-on,
// keeps one rule rather than a list of which commands count as a boundary.
// A chain-load hand-over is the same kind of boundary and the same risk:
// hv/src/main.rs's ohs_check() calls this too, right beside the
// txcheck::event("handover") it already sends, since stock's own last
// pre-hand-over write to a watched word (fmtx3-tx, 8 Dec 2026: CS1 +0x400
// was last 0x00400300, bit 23 already clear) can just as easily match
// what the new image's own first write there asks for.
pub fn reset_changed() {
    let rows = unsafe { &mut *(&raw mut ROWS) };
    for r in rows.iter_mut() { r.count = 0; }
}

// Every CPU store to an RZ/A1 port register, all ports (8 Dec 2026). Port 2
// alone was printed (as store= lines, kept unchanged below for the tools that
// read them), so a TX-line, PA-power or bias-enable GPIO on any other port -
// P5, P10, anything - could change at key-up with no trace at all.
//
// Dedup is on the *resulting* register, not the write: a PSR5 "drive bit 3
// high" repeated while bit 3 is already high is no change, but the same
// write after a P5 store cleared it is one, and per-address dedup of the PSR
// value alone would have hidden it. So P/PSR/PNOT update one shadow of P,
// PM/PMSR one of PM, PMC/PMCSR one of PMC, and a line prints when that
// shadow's watched bits change (or on the first write after input(), as for
// every other key). The other families (PFC, PFCE, PFCAE, PIBC, PBDC, PIPC)
// are plain registers deduped by value.
//
// Excluded pins, which would otherwise swamp the 64 KiB ring and are each
// already traced as decoded traffic: P1_0/P1_1 (the bit-banged EEPROM I2C,
// ~4.5 million boot accesses: Board::fast_access), P5_3/P5_5 (the sub-CPU
// link's per-transaction handshake, traced as sub=), P10_12/13/15 (the
// port-10 serial clock/data/latch, traced as serial=; normally driven by
// DMA, which is not a CPU store and never reaches here at all). A write that
// moves only those prints nothing; one that moves any other bit prints in
// full, excluded bits included.
const GPIO_NOISY: [u16; 12] = [0, 0x0003, 0, 0, 0, 0x0028, 0, 0, 0, 0, 0xb000, 0];
// Shadows of P, PM, PMC per port (0 until first written, which only
// affects the derived value printed beside a set/reset write before any
// plain store to that register). input()/reset_changed() keep them - only
// the printed baseline in ROWS restarts - so a set/reset write in a fresh
// window still merges onto the right state.
static mut GPIO: [u16; 36] = [0; 36];
fn gpio_name(group: u32) -> Option<&'static str> {
    Some(match group {
        0x000 => "P", 0x100 => "PSR", 0x200 => "PPR", 0x300 => "PM", 0x400 => "PMC",
        0x500 => "PFC", 0x600 => "PFCE", 0x700 => "PNOT", 0x800 => "PMSR", 0x900 => "PMCSR",
        0xa00 => "PFCAE", 0x4000 => "PIBC", 0x4100 => "PBDC", 0x4200 => "PIPC",
        _ => return None,
    })
}
fn gpio(ns: u64, pc: u32, a: u32, size: u8, v: u32) {
    let off = a - 0xfcfe_3000;
    let (group, port) = (off & !0xff, ((off & 0xff) / 4) as usize);
    let lane = 8 * (off & 3);
    let v32 = if lane == 0 { v } else { v << lane };
    let width = if size >= 4 { u32::MAX } else { ((1u32 << (8 * size as u32)) - 1) << lane };
    let noisy = *GPIO_NOISY.get(port).unwrap_or(&0) as u32;
    // (shadow index, target name) for the three state-carrying registers.
    let target = match group { 0x000 | 0x100 | 0x700 => Some((0, "P")), 0x300 | 0x800 => Some((1, "PM")),
                               0x400 | 0x900 => Some((2, "PMC")), _ => None };
    let name = gpio_name(group);
    let mut moved = (width & 0xffff) & !noisy;
    let mut derived = None;
    let (key, value) = match (target, port < 12) {
        (Some((t, tname)), true) => {
            let s = unsafe { &mut (*(&raw mut GPIO))[t * 12 + port] };
            let old = *s as u32;
            let new = match group {
                0x100 | 0x800 | 0x900 => { let en = (v32 >> 16) & 0xffff; moved = en & !noisy; (old & !en) | (v32 & en) }
                0x700 => { moved = v32 & 0xffff & !noisy; old ^ (v32 & 0xffff) }
                _ => (old & !width) | (v32 & width),
            } & 0xffff;
            *s = new as u16;
            if group != 0x000 && group != 0x300 && group != 0x400 { derived = Some((tname, new)); }
            // The target register's address, in a key space no real address
            // shares (0x6000_xxxx), so the port-2 store= dedup and this one
            // never swallow each other's lines.
            (0x6000_0000 | (0x3000 + [0x000, 0x300, 0x400][t] + 4 * port as u32), new & !noisy)
        }
        _ => (0x6000_0000 | (off & 0xffff), v & !(noisy | noisy << 16)),
    };
    if moved == 0 && target.is_some() { return; }
    let n = note(key, value, NEW_CAP);
    if n == Note::Skip { return; }
    let seq = SEQ.fetch_add(1, Relaxed) + 1;
    match (name, derived) {
        (Some(nm), Some((t, st))) => println!("txcheck: seq={seq} ns={ns} gpio {nm}{port}={v:08x}/{a:08x}/{size}/{pc:08x} {t}{port}={st:04x}"),
        (Some(nm), None) => println!("txcheck: seq={seq} ns={ns} gpio {nm}{port}={v:08x}/{a:08x}/{size}/{pc:08x}"),
        (None, _) => println!("txcheck: seq={seq} ns={ns} gpio R{group:x}_{port}={v:08x}/{a:08x}/{size}/{pc:08x}"),
    }
    if n == Note::Quiet { println!("txcheck: seq={} ns={ns} quiet={a:08x}", SEQ.fetch_add(1, Relaxed)+1); }
}
pub fn access(ns: u64, pc: u32, a: u32, size: u8, v: u32, write: bool) {
    context(ns);
    let overlaps = |lo, hi| a < hi && a.saturating_add(size as u32) > lo;
    if !write && overlaps(0x0400_07a0, 0x0400_07a4) && IDENT_SEEN.swap(1, Relaxed) == 0 {
        println!("txcheck: seq={} ns={ns} ident-read={v:08x}/{pc:08x}", SEQ.fetch_add(1, Relaxed)+1);
    }
    let cs = overlaps(0x0400_0400, 0x0400_0800) || overlaps(0x0800_0000, 0x0800_0010);
    let cs1_tx = CS1_TX.iter().any(|&o| overlaps(0x0400_0000 + o, 0x0400_0000 + o + 4));
    // Was just +0/+1 (TRAS); widened to the whole CS2 window (0..0xf, the
    // same range `cs` already recognises) 8 Dec 2026 for the coordinator's
    // key-check: CS2+0xe is the select-1/2 transport strobe
    // (notes/ic9700-reference/cs2-cpld.md "+0x0e chooses the strobe"), and
    // the narrow range meant every write to it after the very first ever
    // (which `first_cs` alone caught) went unprinted. Still change-only,
    // still observation-only - no CS1 window reopened, so the ring-overflow
    // regression this file's own history warns about does not return.
    let cpld0 = overlaps(0x0800_0000, 0x0800_0010);
    // GPIO port 2: P, PSR, PM, PMSR, PFC, PFCE, PFCAE, PIBC, PBDC,
    // PIPC. All families retained so direction/mux cannot masquerade as PWRS.
    let p2 = (0xfcfe_3000..0xfcfe_8000).contains(&a) && overlaps((a & !255)+8, (a & !255)+12);
    let guard = overlaps(guard_address(), guard_address()+4);
    let sink = overlaps(0xe820_b000, 0xe820_b800) || overlaps(0xe820_0100, 0xe820_0140);
    // 11 Dec 2026, the OHS DV DSP link: stock sets up RSPI0 and DMA ch13/14 (with their
    // DMARS slots) once at boot, and M1-587's own set-up never completed a transfer on
    // silicon. Watch those writes too: ch13/ch14 (0x540..0x5c0), DMARS0-7, RSPI0.
    let dvlink = overlaps(0xe820_0540, 0xe820_05c0) || overlaps(0xfcfe_1000, 0xfcfe_1020)
        || overlaps(0xe800_c800, 0xe800_c840);
    let first_cs = cs && FIRST_CS.swap(1, Relaxed) == 0;
    // The coordinator's own checklist item 3 (8 Dec 2026, fmtx3-tx): "RX
    // words" are read live, not written, by whatever decides tx.key on's
    // "calibration/link/sensors unavailable" - the CS1 TX words were
    // watched on write only, so a pure read never printed and this
    // checklist had no way to see what fmtx3-tx's own check actually got
    // back. Watch cs1_tx reads too; a read tagged into its own dedup slot
    // (the high bit, never a real address here) so it is never swallowed
    // by a write to the same word a moment before or after, or vice versa
    // - both are worth seeing once.
    let watched = cs1_tx || (write && (cpld0 || p2 || guard || sink || dvlink || overlaps(0xfcfe_0000, 0xfcfe_0008)));
    let key = if cs1_tx && !write { a | 0x8000_0000 } else { a };
    if first_cs || watched && changed(key, v) {
        println!("txcheck: seq={} ns={ns} {}={a:08x}/{size}/{v:08x}/{pc:08x}",
                 SEQ.fetch_add(1, Relaxed)+1, if write {"store"} else {"read"});
    } else if write && !watched && overlaps(0x0400_0400, 0x0400_0800) {
        // 8 Dec 2026: every other CS1 +0x400..+0x7ff store too, in the same
        // store= form and the same change-only, reset-per-input window as
        // CS1_TX. The replacement firmware's r6 keyed with no RF while stock made it,
        // and r6 made two more writes than stock into +0x600..+0x64b per
        // key period - visible only as `fpga-common` counter steps, since
        // +0x404 and +0x620..+0x64b were never printed. Stores only: the
        // RX polling reads in this window are what overflowed the ring.
        match note(a, v, NEW_CAP) {
            Note::Print => println!("txcheck: seq={} ns={ns} store={a:08x}/{size}/{v:08x}/{pc:08x}", SEQ.fetch_add(1, Relaxed)+1),
            Note::Quiet => {
                println!("txcheck: seq={} ns={ns} store={a:08x}/{size}/{v:08x}/{pc:08x}", SEQ.fetch_add(1, Relaxed)+1);
                println!("txcheck: seq={} ns={ns} quiet={a:08x}", SEQ.fetch_add(1, Relaxed)+1);
            }
            Note::Skip => (),
        }
    }
    if write && (0xfcfe_3000..0xfcfe_8000).contains(&a) { gpio(ns, pc, a, size, v); }
    // Observe guest status/guard messages at the actual UART store clock.
    // The guard *store* above, not a message claiming it, proves panic order.
    if write && a == 0xe800_700c { uart(v as u8); }
}
// MAIN is the sole producer (including synchronous DMA callbacks).
static mut LINE: ([u8; 256], usize) = ([0; 256], 0);
fn uart(b: u8) {
    let (line, n) = unsafe { &mut *(&raw mut LINE) };
    if b == b'\n' || b == b'\r' {
        if *n != 0
            && let Ok(s) = core::str::from_utf8(&line[..*n])
            && (s.starts_with("tx.") || s.starts_with("TXCHECK ")) {
            println!("txcheck: seq={} ns={} guest={s}", SEQ.fetch_add(1, Relaxed)+1, NS.load(Relaxed));
        }
        let complete = &line[..*n] == b"TXCHECK COMPLETE";
        *n = 0;
        if complete { event("end"); }
    } else if *n < line.len() { line[*n] = b; *n += 1; }
    else { event("line-overflow"); *n = 0; }
}
pub fn input(bytes: &[u8]) {
    // Each transport chunk is retained, including fragmented binary CI-V.
    hex("input", bytes);
    if !bytes.is_empty() {
        println!("txcheck: seq={} ns={} counters={}", SEQ.fetch_add(1, Relaxed)+1, NS.load(Relaxed), Counters);
        reset_changed();
    }
}
struct Counters;
impl core::fmt::Display for Counters {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result { tx_guard::guest_tx_log(f) }
}
fn hex(kind: &str, bytes: &[u8]) {
    if bytes.is_empty() { return; }
    if bytes.len() > 256 { event("wire-overflow"); return; }
    let mut out = [0; 512];
    for (i, b) in bytes.iter().enumerate() {
        out[2*i] = b"0123456789abcdef"[(b >> 4) as usize];
        out[2*i+1] = b"0123456789abcdef"[(b & 15) as usize];
    }
    println!("txcheck: seq={} ns={} {kind}={}", SEQ.fetch_add(1, Relaxed)+1, NS.load(Relaxed),
             core::str::from_utf8(&out[..bytes.len()*2]).unwrap());
}
// Repeats of the last wire event of its kind (select-1/2, DAC6/7/8 for
// "serial"; the sub control-block for "sub") are the rest of this run's
// volume (1,966 "serial=" and 3,822 "sub=" lines in the 520 s fixture run
// above): MAIN polls these far more often than it changes them.
#[cfg_attr(feature = "test-coldtrace", allow(dead_code))]
static mut LAST_SERIAL: ([u8; 256], usize) = ([0; 256], 0);
static mut LAST_SUB: ([u8; 256], usize) = ([0; 256], 0);
fn unchanged(last: &mut ([u8; 256], usize), bytes: &[u8]) -> bool {
    let (buf, len) = last;
    if *len == bytes.len() && &buf[..*len] == bytes { return true; }
    let n = bytes.len().min(buf.len());
    buf[..n].copy_from_slice(&bytes[..n]); *len = n;
    false
}
fn observe(kind: &str, bytes: &[u8]) {
    match kind {
        "sub" => {
            if unsafe { unchanged(&mut *(&raw mut LAST_SUB), bytes) } { return; }
            // The validated model callback excludes its final delimiter.
            let mut complete = [0u8; 256];
            if bytes.len() >= complete.len() { event("wire-overflow"); return; }
            complete[..bytes.len()].copy_from_slice(bytes); complete[bytes.len()] = 0xfe;
            hex(kind, &complete[..bytes.len()+1]);
        }
        "serial" => {
            // test-coldtrace: every word. A cold bring-up is judged on how many
            // times a latch was written, not only on what it ended holding.
            #[cfg(not(feature = "test-coldtrace"))]
            if unsafe { unchanged(&mut *(&raw mut LAST_SERIAL), bytes) } { return; }
            hex(kind, bytes);
        }
        // MAIN -> front unit (SCIF4), one whole wire frame, escapes intact:
        // `front=fe0105fd` is the red TX lamp on (out-register 01 bit 2),
        // `front=fe0101fd` off. Hex like serial=/sub=, not spaced, so every
        // existing `kind=(\S+)` reader keeps the whole frame. No dedup:
        // E1.50 already sends only on change. The payload leads with the
        // guest time the FD left the SCIF; NS is moved up to it (never
        // back) so the line is stamped when the frame ended, not at the last
        // guest access before it, and the seq/ns order stays monotonic.
        "front" if bytes.len() > 8 => {
            let ns = u64::from_le_bytes(bytes[..8].try_into().unwrap());
            NS.fetch_max(ns, Relaxed);
            hex(kind, &bytes[8..]);
        }
        // TEST ONLY (test-sub-stall): every SUB frame, reply and silent
        // window edge, undeduplicated and stamped with the model's own
        // time, so reply gaps can be measured (radios/ic9700 sub_stall.rs).
        "subev" if bytes.len() > 8 => {
            let ns = u64::from_le_bytes(bytes[..8].try_into().unwrap());
            NS.fetch_max(ns, Relaxed);
            hex(kind, &bytes[8..]);
        }
        // TEST ONLY (test-sub-stall): whole SUB-link frames both ways,
        // undeduplicated (radios/ic9700 sub_stall.rs `wire`): `subwire=4d..`
        // MAIN->SUB, `subwire=53..` the SUB's reply.
        "subwire" if bytes.len() > 9 => {
            let ns = u64::from_le_bytes(bytes[..8].try_into().unwrap());
            NS.fetch_max(ns, Relaxed);
            hex(kind, &bytes[8..]);
        }
        "sub-overflow" | "front-overflow" => event("wire-overflow"),
        _ => (),
    }
}
