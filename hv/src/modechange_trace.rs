//! Standalone emulator diagnostics. No model/guard mutation or output route.
use super::*;
use core::sync::atomic::{AtomicBool, AtomicU64, Ordering::Relaxed};
use modechange_buffer::{Buffer, Reply, Store};

#[cfg(any(feature = "picked", feature = "card", feature = "picker", feature = "sd-image", feature = "netboot"))]
compile_error!("ic9700-modechange-trace requires a standalone diagnostic image");

static ENABLED: AtomicBool = AtomicBool::new(false);
static WIRE_NS: AtomicU64 = AtomicU64::new(0);
pub fn enabled() -> bool { ENABLED.load(Relaxed) }
pub fn context(ns: u64) { WIRE_NS.store(ns, Relaxed); }
static mut REPLY: Reply = Reply::new();
pub fn install(vm: &mut Vm) {
    vm.board.parts.dsp.wire_observer = Some(|ns, _mosi, miso| {
        context(ns);
        let reply = unsafe { &mut *(&raw mut REPLY) };
        if let Some(frame) = reply.byte(miso) {
            radio::control_trace::emit("dsp-reply", frame);
        }
    });
}
// Standalone IC-9700 has one owner core. NOLOAD BSS, with the linker's
// existing bound keeping it below guest RAM. Overflow fails the run.
static mut BUFFER: Buffer<524288> = Buffer::new();
fn buffer() -> &'static mut Buffer<524288> { unsafe { &mut *(&raw mut BUFFER) } }

pub fn enable(vm: &mut Vm, on: bool) {
    let ns = guest_ns(vm, now());
    ENABLED.store(on, Relaxed);
    if !on { flush(vm); }
    println!("mode-trace: {} ns={ns} events={}", if on { "on" } else { "off" }, buffer().count());
}

/// Bind a synchronous wire observation to its preceding CPU-store number.
/// Payloads remain on the existing wire observer. Offline merge restores
/// total CPU/wire order even though stores are printed in barrier batches.
pub fn wire(id: u64) {
    if ENABLED.load(Relaxed) { println!("mode-wire-at: {id} {} {}", buffer().count(), WIRE_NS.load(Relaxed)); }
}

pub fn flush(_vm: &mut Vm) {
    if buffer().empty() { return; }
    #[cfg(feature = "tx-trace")]
    {
        // Disable has already frozen writes. The host reads only these
        // observer records through QMP before arming the next window.
        // Clearing len preserves their bytes, and never rewinds ordinals.
        let (ptr, count, first) = buffer().raw();
        const _: () = assert!(core::mem::size_of::<Store>() == 24);
        println!("tx-store-buffer: address={:x} count={count} first={first}", ptr as usize);
        buffer().clear();
        return;
    }
    #[cfg(not(feature = "tx-trace"))]
    flush_uart(_vm);
}

#[cfg(not(feature = "tx-trace"))]
fn flush_uart(vm: &mut Vm) {
    // Explicit pause is independent of bounded rendering debt. No guest or
    // model runs while printing; re-arm against the resumed clock afterward.
    vm.clock.pause(now());
    buffer().drain(|id, r| {
        let Store { ns, pc, address, size, value } = r;
        println!("mode-write: {id} {ns} {pc:08x} {address:08x} {size} {value:08x}");
    });
    vm.clock.resume(now());
    arm_timer(vm);
}

/// Observe the requested store before the board's unconditional TX sinks.
/// DMA payloads use the existing decoded serial/DSP/sub-CPU observers;
/// these rows describe CPU stores, including fast-path EEPROM GPIO writes.
pub fn write(ns: u64, pc: u32, address: u32, size: u8, value: u32) {
    context(ns);
    if !ENABLED.load(Relaxed) { return; }
    if !buffer().push(Store { ns, pc, address, size, value }) {
        println!("mode-trace-overflow: CPU store buffer");
        panic!("mode-change capture lost stores");
    }
}

/// Read configuration only: never touch SSIF data/FIFOs or DMA controls.
pub fn streams(vm: &mut Vm) {
    use hv_core::mmio::Device;
    let ctx = Ctx { now_ns: guest_ns(vm, now()) };
    let mut peer = rza1::ssif::NoPeer;
    for ch in 0..6 {
        let mut port = vm.board.soc.dev.ssif.port(&mut peer);
        let base = ch * rza1::map::SSIF_STRIDE;
        let cr = port.read(&ctx, base, 4);
        let fcr = port.read(&ctx, base + 0x10, 4);
        let tdm = port.read(&ctx, base + 0x24, 4);
        println!("mode-stream: ssif {ch} {cr:08x} {fcr:08x} {tdm:08x}");
    }
    for ch in 0..16 {
        let base = (ch / 8) * 0x400 + (ch % 8) * 0x40;
        let code = vm.board.soc.dmars.code(ch as usize);
        let mut words = [0u32; 10];
        for (word, off) in words.iter_mut().zip([0, 4, 8, 0xc, 0x10, 0x14, 0x2c, 0x30, 0x38, 0x3c]) {
            *word = vm.board.soc.dmac.read(&ctx, base + off, 4);
        }
        let [a, b, c, d, e, f, g, h, i, j] = words;
        println!("mode-stream: dma {ch} {code:08x} {a:08x} {b:08x} {c:08x} {d:08x} {e:08x} {f:08x} {g:08x} {h:08x} {i:08x} {j:08x}");
    }
}
