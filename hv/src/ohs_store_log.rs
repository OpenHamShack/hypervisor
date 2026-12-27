//! TEST ONLY (Pi 4, guest-ohs): after the replacement firmware's hook takes the CPU,
//! print every store the guest makes that a receive-mode change could
//! reach, so a run can be diffed against stock's trace (notes/
//! ic9700-mode-change.md). Observation only: it sits beside the existing
//! sinks, changes no model, guard or output, and every TX class stays
//! refused exactly as before.
//!
//! Before the hand-over it prints nothing: stock's own traffic would fill
//! the 64 KiB UART ring that fw_try reads once a second. After it, OHS's
//! traffic is small except three periodic streams, which are counted rather
//! than printed: the scope unit (CS1 +0x800 and above), the sub CPU's
//! status poll (`FC 06 20`) and DMA channels other than port 10's. The count of each is printed with every other
//! line, so a silent gap is still visible.
use super::*;
use core::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, Ordering::Relaxed};

// Physical counter and accumulated EL2 residency let a missed-window row
// separate time in hv from time between traps. Neither advances device time.
static EL2_TICKS: AtomicU64 = AtomicU64::new(0);
static ENTERED: AtomicU64 = AtomicU64::new(0);
pub struct Span { start: u64 }
impl Span {
    pub fn new() -> Self {
        let start = now();
        ENTERED.store(start, Relaxed);
        Self { start }
    }
}
impl Drop for Span {
    fn drop(&mut self) {
        EL2_TICKS.fetch_add(now().saturating_sub(self.start), Relaxed);
        ENTERED.store(0, Relaxed);
    }
}
#[cfg(not(feature = "subcpu-real"))]
pub fn link_clock() -> (u64, u64) {
    let host = now();
    let entry = ENTERED.load(Relaxed);
    (host, EL2_TICKS.load(Relaxed) + if entry == 0 { 0 } else { host.saturating_sub(entry) })
}

static ARMED: AtomicBool = AtomicBool::new(false);
static SCOPE: AtomicU32 = AtomicU32::new(0);
static POLLS: AtomicU32 = AtomicU32::new(0);
static OTHER_DMA: AtomicU32 = AtomicU32::new(0);

const CS1: u32 = 0x0400_0000;
const CS2: u32 = 0x0800_0000;
/// GPIO, where port 10's PSR/P/PM registers are (P10.12/13/15 carry the
/// expanders' clock, data and latch).
const GPIO: core::ops::Range<u32> = 0xfcfe_3000..0xfcfe_8000;
/// DMA channel registers: DMA10 is stock's port-10 waveform engine.
const DMA: core::ops::Range<u32> = 0xe820_0000..0xe820_0800;
/// DR_PLY, OHS's speaker playback (SSIF3 transmit, DMA ch9, DMARS4, the
/// SSIF3 module-stop bit in STBCR11), and the transmit sinks it must never
/// touch (SSIF0, DR_MOD's DMA ch4). Printed so a run shows the bring-up's
/// register order as the guest made it, not as the replacement firmware's own log says,
/// and so any store to a transmit sink after the hand-over is a visible line.
const SSIF0: core::ops::Range<u32> = 0xe820_b000..0xe820_b800;
const SSIF3: core::ops::Range<u32> = 0xe820_c800..0xe820_d000;
const DMA4: core::ops::Range<u32> = 0xe820_0100..0xe820_0140;
const DMA9: core::ops::Range<u32> = 0xe820_0440..0xe820_0480;
const DMARS4: core::ops::Range<u32> = 0xfcfe_1010..0xfcfe_1014;
const STBCR11: u32 = 0xfcfe_0440;
/// The DV DSP link (dsplink_trace.rs's own watched set, minus CS2 - already
/// named above - and DMARS6/7, folded into the generic GPIO/other-DMA
/// counters here rather than given their own name): RSPI0's control/status/
/// data registers and DMAC channels 13/14, which carry the frames to the
/// C5517. Named rather than counted, unlike DMA10/OTHER_DMA, on the bet that
/// a receive-only M1 build touches this link rarely if at all (13 Dec 2026:
/// the question this flag exists to answer) rather than every idle tick the
/// way stock polls CS2 - if that bet is wrong, OTHER_DMA/the ring overrunning
/// says so just as plainly as a named line would have.
const RSPI0: core::ops::Range<u32> = 0xe800_c800..0xe800_c840;
const DMA_DSP: core::ops::Range<u32> = 0xe820_0540..0xe820_05c0;
/// ch9 is acknowledged every 32 ms half while DR_PLY streams; the first
/// stores (the bring-up and a shutdown's) are what matter, the rest counted.
const DMA9_PRINTED: u32 = 96;
static DMA9_STORES: AtomicU32 = AtomicU32::new(0);

pub fn install(vm: &mut Vm) {
    radio::control_trace::install(observe);
    // The DV DSP link, for the stock-vs-OHS DV receive comparison (14 Dec): every wire
    // byte both ways and the executing C5517's own I2S0/I2S2 configuration, which is
    // the only in-model view of the FPGA<->DSP sample links (hv has no sample path).
    vm.board.parts.dsp.wire_observer = Some(|ns, mosi, miso| {
        if ARMED.load(Relaxed) { println!("ohs-store: wire {mosi:02x} {miso:02x} ns={ns}"); }
    });
    vm.board.parts.dsp.i2s_observer = Some(|ns, c0, r0, m0, c2, r2, m2| {
        static mut LAST: Option<(u16, u16, u16, u16, u16, u16)> = None;
        let now = (c0, r0, m0, c2, r2, m2);
        let last = unsafe { &mut *(&raw mut LAST) };
        if *last != Some(now) {
            *last = Some(now);
            println!("ohs-store: i2s {c0:04x} {r0:04x} {m0:04x} {c2:04x} {r2:04x} {m2:04x} ns={ns}");
        }
    });
}

/// GPIO stores other than port 10's are printed only when a register's value
/// changes: OHS's LED/keyer pins would otherwise repeat every tick.
static mut GPIO_LAST: [u32; 0x1400] = [u32::MAX; 0x1400];
static mut CS1_LAST: [(u32, u32); 0x1000] = [(0, 0); 0x1000];
fn cs1_changed(a: u32, v: u32) -> bool {
    // Direct-mapped by word offset; a collision only costs an extra line.
    let slot = unsafe { &mut (*(&raw mut CS1_LAST))[((a >> 2) & 0xfff) as usize] };
    let changed = *slot != (a, v);
    *slot = (a, v);
    changed
}
fn gpio_changed(a: u32, v: u32) -> bool {
    let slot = unsafe { &mut (*(&raw mut GPIO_LAST))[((a - GPIO.start) >> 2) as usize] };
    let changed = *slot != v;
    *slot = v;
    changed
}

/// Called at each hand-over sample; arms once, for the rest of the boot.
pub fn hand_over() {
    if !ARMED.swap(true, Relaxed) {
        println!("ohs-store: armed at the hand-over");
    }
}

pub fn write(ns: u64, pc: u32, ipa: u32, size: u8, v: u32) {
    if !ARMED.load(Relaxed) { return; }
    let what = match ipa {
        a if SSIF0.contains(&a) => "ssif0",
        a if DMA4.contains(&a) => "dma4",
        a if SSIF3.contains(&a) => "ssif3",
        a if DMARS4.contains(&a) => "dmars4",
        STBCR11 => "stbcr11",
        a if DMA9.contains(&a) => {
            // Keep lifecycle commands after the initial register window too:
            // a later restart storm must not disappear behind the cap.
            let lifecycle = a == DMA9.start + 0x28 && v & 0xb != 0;
            if DMA9_STORES.fetch_add(1, Relaxed) >= DMA9_PRINTED && !lifecycle { return; }
            "dma9"
        }
        a if (CS1..CS1 + 0x800).contains(&a) => "cs1",
        a if (CS1 + 0x800..CS1 + 0x10_0000).contains(&a) => {
            // Counted as before, and printed when a register's value changes, so the
            // state at any instant (DV entry) can be rebuilt without the periodic rows.
            SCOPE.fetch_add(1, Relaxed);
            if !cs1_changed(a, v) { return; }
            "cs1hi"
        }
        a if (CS2..CS2 + 0x20).contains(&a) => "cs2",
        a if RSPI0.contains(&a) => "rspi0",
        a if DMA_DSP.contains(&a) => "dma-dsp",
        a if GPIO.contains(&a) && is_port10(a) => "p10",
        // The DV DSP command link and its DMA (RSPI0, ch13 RX / ch14 TX, DMARS),
        // the other SSIF channels (SSIF5 is the DX_FMT side) and the rest of GPIO.
        a if (0xe800_c800..0xe800_c840).contains(&a) => "rspi0",
        a if (0xe820_0540..0xe820_05c0).contains(&a) => "dma1314",
        a if (0xfcfe_1000..0xfcfe_1020).contains(&a) => "dmars",
        a if (0xe820_b000..0xe820_e000).contains(&a) => "ssif",
        a if GPIO.contains(&a) => { if !gpio_changed(a, v) { return; } "gpio" }
        // DMA10 (channel 10, +0x480..+0x4bf) is stock's port-10 waveform engine. OHS's own
        // receive-audio channels 5 and 12 rearm every few ms and would overrun the ring
        // (about 1000 lines a second in the first gate run), so they are only counted.
        a if (0xe820_0480..0xe820_04c0).contains(&a) => "dma",
        a if DMA.contains(&a) => { OTHER_DMA.fetch_add(1, Relaxed); return; }
        _ => return,
    };
    println!("ohs-store: {what} +{:03x} = {v:08x} size={size} pc={pc:08x} ns={ns} scope={} polls={} dma={} dma9={} at={ipa:08x}",
             ipa & 0xfff, SCOPE.load(Relaxed), POLLS.load(Relaxed), OTHER_DMA.load(Relaxed),
             DMA9_STORES.load(Relaxed));
}

/// Port 10's registers in the RZ/A1 GPIO block: each register family is a
/// 0x100-wide bank with ports at 4-byte strides (PSR 0x100, PMSR 0x500, …),
/// so port 10 is offset 0x28 within its bank.
fn is_port10(a: u32) -> bool {
    (a - GPIO.start) & 0xff == 0x28
}

/// The console lines typed at the replacement firmware's console (TCP 7309 into SCIF0), printed
/// in the same stream as the stores so a diff can cut it per command
/// without trusting two clocks.
pub fn console(bytes: &[u8]) {
    static mut LINE: ([u8; 64], usize) = ([0; 64], 0);
    let (line, n) = unsafe { &mut *(&raw mut LINE) };
    for &b in bytes {
        if b == b'\r' || b == b'\n' {
            if *n > 0 {
                println!("ohs-store: console {}", core::str::from_utf8(&line[..*n]).unwrap_or("?"));
            }
            *n = 0;
        } else if *n < line.len() && (32..127).contains(&b) {
            line[*n] = b;
            *n += 1;
        }
    }
}

fn observe(kind: &str, bytes: &[u8]) {
    // Include stock's windows before the hand-over, for the same-load A/B.
    // Successful windows are counted silently; only exceptions carry rows.
    if kind == "sub-link-row" && bytes.len() == 48 {
        let word = |at| u64::from_le_bytes(bytes[at..at + 8].try_into().unwrap());
        let pc = u32::from_le_bytes(bytes[4..8].try_into().unwrap());
        println!("sub-link-row: event={} phase={} pins={:02x} pc={pc:08x} ns={} due={} wire={} host={} el2={}",
            bytes[0] as char, bytes[1], bytes[2], word(8), word(16), word(24), word(32), word(40));
        return;
    }
    if kind == "sub-link-counts" && bytes.len() == 64 {
        let word = |at| u64::from_le_bytes(bytes[at..at + 8].try_into().unwrap());
        println!("sub-link: windows={} acked={} model_late={} guest_protocol={} unexplained={} caught_up={} active={} final={} hz={}",
            word(0), word(8), word(16), word(24), word(32), word(40), word(48), word(56), arch::cntfrq_el0());
        return;
    }
    if !ARMED.load(Relaxed) { return; }
    match kind {
        "sub" if bytes.starts_with(&[0xfc, 0x06, 0x20]) => { POLLS.fetch_add(1, Relaxed); }
        "serial" | "sub" | "sub-overflow" => {
            let mut hex = [0u8; 2 * 32];
            let n = bytes.len().min(32);
            for (i, b) in bytes[..n].iter().enumerate() {
                hex[i * 2] = b"0123456789abcdef"[(b >> 4) as usize];
                hex[i * 2 + 1] = b"0123456789abcdef"[(b & 15) as usize];
            }
            println!("ohs-store: {kind} {}", core::str::from_utf8(&hex[..n * 2]).unwrap_or("?"));
        }
        _ => {}
    }
}
