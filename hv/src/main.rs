//! icom-hv milestone 1: run an Icom radio's unmodified boot loader as an
//! AArch32 guest under our own EL2, on a Raspberry Pi Zero 2 W, until it
//! jumps into the main image it has decompressed, and prove that image is
//! byte-identical to what QEMU produces.
//!
//! The flow, all on core 0:
//!   1. hv_main: EL2 identity map, the flash payload into its backing,
//!      guest RAM zeroed, stage 2 built, trap configuration set, the EL2
//!      timer started (it pets the watchdog and bounds the run), guest
//!      entered at the radio's reset PC in SVC mode, MMU off.
//!   2. hv_trap, for every exit: MMIO through the SoC (rza1::Soc, whose
//!      devices are updated after each access and at their deadlines on
//!      the EL2 timer), trapped CP15 through hv_core::cp15, WFI/WFE as a
//!      sleep until the next device event, the rest logged. After each,
//!      HCR_EL2.VI follows the virtual GIC's output.
//!   3. Guest RAM is mapped non-executable at first, so the first fetch
//!      from RAM - base.dat's jump - traps. That is the milestone: the
//!      image is checksummed there and the time taken printed. Then RAM is
//!      made executable and the main image runs on (the stretch goal) until
//!      the time budget ends, with every unmodelled access logged.
//!   4. A report, then a watchdog reset back to zboot and the card.
#![no_std]
#![no_main]

#[cfg(all(feature = "qemu-sd", any(feature = "picked", feature = "card", feature = "picker", feature = "sd-image", feature = "netboot", feature = "snapshot", feature = "ic9700-sat-test")))]
compile_error!("qemu-sd requires exclusive RAM media and UART ownership");

// The fixture profile owns a standalone UART and forwards only TX console
// requests to OHS. Ordinary OHS QEMU images retain their network transport.
#[cfg(all(
    feature = "guest-ohs", feature = "qemu",
    not(all(feature = "pi400", any(feature = "net", feature = "ic9700-txfixtures")))
))]
compile_error!("guest-ohs QEMU transport requires pi400 with net or standalone ic9700-txfixtures");
#[cfg(all(any(feature = "test-keyjack-closed", feature = "test-dma-slow-stop", feature = "test-openvg-no-ack"), any(feature = "picked", feature = "card", feature = "picker", feature = "sd-image", feature = "netboot")))] compile_error!("test-keyjack-closed, test-dma-slow-stop and test-openvg-no-ack are RAM-only test builds: never with picked, card, picker, sd-image or netboot");
#[cfg(all(feature = "test-subcpu-knobs", any(feature = "picked", feature = "card", feature = "picker", feature = "sd-image", feature = "netboot", feature = "snapshot")))] compile_error!("test-subcpu-knobs is a RAM-only soak stimulus: never with picked, card, picker, sd-image, netboot or snapshot");
// The trace features flood the UART and print guest state per access: bench
// and QEMU builds only, never an image a radio runs from.
#[cfg(all(any(feature = "spibsc-trace", feature = "scope-trace", feature = "subcpu-trace"), any(feature = "picked", feature = "card", feature = "picker", feature = "sd-image", feature = "netboot")))] compile_error!("spibsc-trace, scope-trace and subcpu-trace are debug traces: never with picked, card, picker, sd-image or netboot");

#[cfg(all(feature = "test-wdt-recovery", any(feature = "picked", feature = "card", feature = "picker", feature = "sd-image", feature = "netboot", feature = "ohs-store-log")))]
compile_error!("test-wdt-recovery requires exclusive tracing in a RAM test build");
#[cfg(all(feature = "test-txcheck", any(feature = "tx-trace", feature = "picked", feature = "card", feature = "picker", feature = "sd-image", feature = "netboot", feature = "snapshot", feature = "ohs-store-log", feature = "test-wdt-recovery")))]
compile_error!("test-txcheck requires exclusive observation in a RAM build; TX refusal is mandatory");
use core::cell::UnsafeCell;
use core::fmt::Write;
use core::mem::MaybeUninit;

// The host, chosen at build time like the radio: the Zero 2 W (bcm2710)
// by default, the Pi 400 (bcm2711) with `pi400`. Both crates have the same
// module names and calls for everything this file uses on either, so this
// is the only place the choice is made; what only one host has (the Zero's
// renderer, network, card and HDMI audio player) stays behind its feature.
#[cfg(all(feature = "pi400", feature = "bcm2710"))]
compile_error!("one host: the default bcm2710 (Zero 2 W) or pi400, not both (the Makefile's HOST)");
#[cfg(not(any(feature = "pi400", feature = "bcm2710")))]
compile_error!("no host: build with the bcm2710 or the pi400 feature (the Makefile's HOST)");
#[cfg(feature = "pi400")]
use bcm2711 as host;


// The renderer's GPU, the host's own (crates/gfx3d behind either).
#[cfg(feature = "render")]
use bcm2710_gfx as gfx;
#[cfg(feature = "render42")]
use bcm2711_gfx as gfx;
#[cfg(not(feature = "pi400"))]
use bcm2710 as host;
use host::{irq, uart, watchdog};
use hv_core::arch::{self, hcr};
use hv_core::cond;
use hv_core::cp15::{Cp15, Outcome};
use hv_core::crc32;
use hv_core::esr::{self, Trap};
use hv_core::extabort;
use hv_core::guestclock::{GuestClock, HostEpoch};
type GuestRam = hv_core::guest::GuestRam<'static>;
#[cfg(feature="pidebug")] mod debug;
#[cfg(all(feature="pidebug", feature="panel2d"))] mod crash_overlay;
#[cfg(feature="itrace")] mod itrace;

#[cfg(all(feature = "snapshot", any(feature = "card", feature = "picked", feature = "net", feature = "gdb", feature = "usb-gps", feature = "rendering", feature = "ic7610-seeded")))]
compile_error!("snapshots require exclusive storage and model ownership (no net/card/picked/GDB/rendering/seeded peers)");
#[cfg(all(feature = "snapshot", feature = "pi400", not(feature = "soft-vgic")))]
compile_error!("Pi 4 snapshots require soft-vgic");
#[cfg(all(feature = "snapshot", feature = "ic7610", not(feature = "ic7610-dual")))]
compile_error!("7610 snapshots require both guests: ic7610-dual");
#[cfg(feature = "ic7300")] mod timing;
mod context; #[cfg(feature = "ic7610-dual")] mod display;
#[cfg(feature = "ic7610-dual")] mod ic7610_diag;
use context::guest;
fn guest_ram() -> GuestRam { guest().memory }
fn ram_pa() -> u64 { guest().memory.map.ram.2 }
fn flash_pa() -> u64 { guest().memory.map.flash.2 }
fn speaker() -> &'static host::hdmi_audio::SpeakerRing { &guest().speaker }
use hv_core::insn;
use hv_core::mmio::{Ctx, GuestMem};
use hv_core::stage2::{self, Attr, Mem};
use hv_core::stats::Stats;
use hv_core::vcpu::{self, Frame};
use parts::fpctl::{Fpctl, Radio};

#[cfg(feature = "ic7300")]
use ic7300 as radio;
#[cfg(feature = "ic705")]
use ic705 as radio;
#[cfg(feature = "ic9700")]
use ic9700 as radio;
#[cfg(feature = "ic7610")]
use ic7610 as radio;

                                    core::arch::global_asm!(include_str!("boot.s"),
    netboot_marker = const if cfg!(feature="netboot") { 0x4e425431u32 } else { 0 },
    qemu_ohs_park = const cfg!(all(feature = "guest-ohs", feature = "qemu")) as u32);
// The CPACR trap answered in the vector itself (vectors.s, `sync32`),
// unless `slow-cpacr` asks for the full exit, the "before" of its
// measurement (notes/fastpath.md). pidebug takes the full exit too.
// The switches reach vectors.s as `const` operands of the same global_asm!
// rather than `.set` lines in separate global_asm! blocks: separate blocks
// can land in different codegen units, and then `.if FAST_CPACR` meets an
// undefined symbol ("expected absolute expression"), which broke the
// qemu-ic705-pidebug build on 26 Nov.
const FAST_CPACR: u32 = if cfg!(any(feature = "slow-cpacr", feature = "pidebug", all(feature = "ic7610-dual", feature = "qemu"))) { 0 } else { 1 };
const FAST_CHECK: u32 = if cfg!(feature = "fast-check") { 1 } else { 0 };
core::arch::global_asm!(include_str!("vectors.s"), perf_offset = const core::mem::offset_of!(context::CoreContext, timing),
    fast_cpacr = const FAST_CPACR, fast_check = const FAST_CHECK,
    fast_checked_offset = const context::CPACR_CHECKED_OFFSET,
    timing_enabled = const cfg!(feature = "ic7300") as u32,
    residency_offset = const core::mem::offset_of!(context::CoreContext, residency));

struct PerfExit;
impl Drop for PerfExit {
    fn drop(&mut self) {
        let c = context::current();
        // Read only on the owner core, outside the assembly updates.
        let mut t = unsafe { *c.timing.get() };
        t.host += now().saturating_sub(t.entered);
        hv_core::perf::publish(t, unsafe { (*c.fast.get()).cpacr });
    }
}

/// A whole line at a time: the renderer on core 1 prints on the same
/// UART (bcm2710::uart::print_line).
macro_rules! println {
    ($($arg:tt)*) => {{ uart::print_line(format_args!($($arg)*)); }};
}

#[cfg(feature = "qemu-civ")]
mod qemu_civ;
#[cfg(feature = "fwmod-flow")]
mod fwmod_flow;
#[cfg(feature = "qemu-clock")]
mod qemu_clock;
#[cfg(feature = "qemu-dd")]
mod qemu_dd;
// The clock is core 0's alone (hv_trap, guest_ns): nothing on core 3
// reads guest time. qemu-lan's `net` is safe on that ground - its frames
// ride core 0's RF chardev - and is the one `net` profile vetted with it.
#[cfg(all(feature = "qemu-clock", any(feature = "ic7610-dual", feature = "gdb", all(feature = "net", not(feature = "qemu-lan")))))]
compile_error!("qemu-clock needs a standalone single CPU QEMU test");

/// The network on core 3 and the radio's links to it (the `net` feature).
#[cfg(feature = "snapshot")]
mod snapshot;
#[cfg(feature = "net")]
mod netlink;
#[cfg(all(feature = "guest-ohs", feature = "qemu", feature = "net", feature = "pi400"))]
mod qemu_ohs;
#[cfg(feature = "qemu-sd")]
mod qemu_gate;
mod boottimes;
#[cfg(feature = "ic9700")]
mod timeline;
#[cfg(feature = "test-v1")]
mod v1check;
#[cfg(feature = "test-ramfill")]
mod ramfill;
/// Firmware tries (tools/fw_try): the flash writable by the firmware, an
/// SD card, the guest's watchdog reset restarting it in place, and the
/// control port's view of the run.
#[cfg(all(feature="netboot", any(feature="card", feature="launcher", feature="snapshot", feature="bcm2710")))]
compile_error!("netboot requires the Pi 4 path and forbids card/launcher/snapshot/bcm2710 writers");
#[cfg(feature = "net")]
mod fwup;

/// A GDB stub for the guest, on the network core's tcp 7304.
#[cfg(feature = "gdb")]
mod gdb;

/// The main image's MMIO traps by address (`mmio-profile`).
#[cfg(feature = "mmio-profile")]
mod prof;

#[cfg(feature = "mmio-census")]
mod census;

/// Board 1's card: a radio's saves and `radio` lines (`card`), and the
/// picker and installer the card boots into (`launcher`).
#[cfg(feature = "card")]
mod card;
#[cfg(feature = "launcher")]
mod launcher;
#[cfg(any(feature = "launcher", feature = "panel2d", feature = "deck"))]
mod terminus;
/// The flat panel on core 1, in place of the 3D radio (`panel2d`).
#[cfg(feature = "panel2d")]
#[cfg_attr(feature = "ic7610-dual", path = "panel7610.rs")] mod panel2d;
#[cfg(all(feature = "panel2d", feature = "deck"))]
mod iqpage;
/// The Pi 4's radio picker, what its card boots into (`picker`), and a
/// radio it started, saving its settings and going back (`picked`).
#[cfg(feature = "picker")]
mod picker;
#[cfg(feature="picker")]
mod settings_page;
#[cfg(all(feature="net",feature="panel2d"))]
mod settings_canvas;
#[cfg(all(feature="net",feature="panel2d"))]
mod settings_recovery;
#[cfg(all(feature="usb-audio",feature="panel2d"))]
mod usb_speaker_prompt;
#[cfg(feature = "picker")]
mod firmware;
#[cfg(feature = "picked")]
mod picked;

/// Maximum carried or inflated boot flash length.
const PAYLOAD_MAX: usize = cardstore::image::PAYLOAD_MAX;
const PAYLOAD_MAGIC: u32 = u32::from_le_bytes(*cardstore::image::RAW);
const PAYLOAD_MAGIC_Z: u32 = u32::from_le_bytes(*cardstore::image::ZLIB);

/// Read the patched descriptor without trusting an address from it first.

fn image_layout() -> cardstore::image::Layout {
    let header = unsafe { (cardstore::image::LOAD as *const [u8; 32]).read_volatile() };
    cardstore::image::Layout::decode(&header).unwrap_or_else(|why| halt(why))
}
/// Base-phase MMIO accesses printed one by one; the rest only counted. The
/// IC-7300's loader makes a few hundred, the IC-705's polls its power key
/// about 320,000 times, which at a line each would hold the serial line
/// for twenty minutes.
const BASE_LOG_LINES: u64 = 256;
/// Marks an EOI in `Vm::recent` (otherwise interrupts acknowledged).
const EOI_MARK: u32 = 0x8000_0000;

/// Housekeeping ticks per second: each one pets the watchdog, looks for
/// "ZRST" on the serial line and samples the guest's PC. The EL2 timer
/// fires for these and for device deadlines, whichever is sooner.
const TICK_HZ: u64 = 10;
/// How long the main image may run after the milestone before we stop it:
/// 30 s, or ICOM_HV_MAIN_S at build time for a longer run (the live
/// receiver's tests want minutes: a KiwiSDR takes seconds to join, and the
/// band needs time to show on the scope).
fn main_budget_s() -> u64 {
    // Card and picked radios run until asked to stop. Ten
    // years is "for ever" without overflowing a budget in counter ticks.
    if cfg!(feature = "card")                                 || cfg!(feature = "picked") {
        return 10 * 365 * 86_400;
    }
    // A RUNS record (tools/fw_try): this image's own budget, 0 for ever.
    match guest().budget.load(core::sync::atomic::Ordering::Relaxed) {
        u64::MAX => {}
        0 => return 10 * 365 * 86_400,
        s => return s,
    }
    match option_env!("ICOM_HV_MAIN_S").map(str::parse) {
        Some(Ok(s)) => s,
        _ => 30,
    }
}
#[cfg_attr(not(feature = "net"), allow(dead_code))]
fn aux_slices() -> &'static [&'static [u8]] {
    unsafe { &(&*guest().aux.get())[..] }
}

/// Seconds of the main image whose UI tick rate and EL2 time are logged:
/// enough for the 4-minute runs that check the renderer holds 60 fps
/// (ICOM_HV_MAIN_S=240), which want the guest's rate over the whole run,
/// not its first half minute.
const SECONDS_LOGGED: usize = 256;
/// And the boot loader, should it never reach the jump.
const BASE_BUDGET_S: u64 = 10;

#[derive(Clone, Copy, PartialEq, Eq)]
enum Phase {
    /// The trap benchmark (trap_bench), before the radio starts.
    Bench,
    /// base.dat is running from flash.
    Base,
    /// The main image is running from RAM.
    Main,
}

/// One 4 KB page of unmodelled MMIO, for the end-of-run table. Per page,
/// not per address: the main image's GIC set-up alone writes about a
/// thousand distinct registers, and a line each would hold the serial line
/// for longer than the run.
#[derive(Clone, Copy)]
struct Unknown {
    page: u32,
    first: u32,
    reads: u32,
    writes: u32,
    first_pc: u32,
    /// The last access: when (host ticks), where from, and to what.
    last_t: u64,
    last_pc: u32,
    last: u32,
}

/// A hardware breakpoint on a radio landmark (`radio::PROBES`). Each hit
/// disarms it; the next timer service re-arms it, so `hits` counts the
/// timer periods (1 ms once RTX's tick runs) in which it was reached.
#[derive(Clone, Copy)]
struct Probe {
    addr: u32,
    name: &'static str,
    first: u64,
    last: u64,
    hits: u32,
    armed: bool,
}

struct Vm {
    board: radio::board::Board,
    cp15: Cp15,
    stats: Stats,
    phase: Phase,
    freq: u64,
    t_entry: u64,
    t_main: u64,
    traps_base: u64,
    /// Base-phase accesses printed so far (BASE_LOG_LINES).
    base_logged: u64,
    /// The last MMIO trap before the jump: base.dat's set-up is over and
    /// from here to the jump it only decompresses (and logs nothing).
    t_last_mmio: u64,
    unknown: [Unknown; 64],
    n_unknown: usize,
    /// An access to a reserved address (rza1::map::Area::Reserved) that
    /// silicon answers with an AXI decode error: (address, write), set by
    /// unknown() and turned into the guest's own abort by whichever trap
    /// path made the access (external_abort()).
    ext_abort: Option<(u32, bool)>,
    /// External aborts injected this run; any is a crash verdict.
    ext_aborts: u32,
    pcs: [u32; 64],
    n_pcs: usize,
    #[cfg(feature = "fwmod-flow")]
    flow_step: usize,
    #[cfg(feature = "ic7300-release-test")]
    release_step: usize,
    #[cfg(feature = "ic7300-release-test")]
    release_civ: u64,
    #[cfg(feature = "ic7300-release-test")]
    release_identified: bool,
    zrst: u32,
    first_gic: Option<(u64, u32, u32)>,
    /// The first timer access: time, PC, address, and the trap count then
    /// (for the rate of the settle delay's polling that follows it).
    first_timer: Option<(u64, u32, u32, u64)>,
    body_len: u32,
    /// The guest's clock (hv_core::guestclock): the host's counter, less
    /// the time charged to the hypervisor with `stolen-time`.
    clock: GuestClock,
    #[cfg(feature = "ic9700")]
    uncached: hv_core::uncached::UncachedCost,
    #[cfg(feature = "qemu-dd")]
    dd_console: qemu_dd::Console,
    /// OpenVg::spent at the last charge.
    vg_charged: u64,
    /// Host ticks spent this tick in `lcd_compose_step`/`lcd_compose_rows`,
    /// not yet excluded from the guest's clock. Set in `present_lcd`,
    /// consumed by the next `steal()` call (same timer event), so every
    /// device-time read already taken this tick sees the un-excluded
    /// value and nothing already handed to a device is undone.
    compose_ticks: u64,
    /// Receive FPGA slicing performed in a CPLD read, parallel on silicon.
    #[cfg(all(feature = "ic9700", feature = "stolen-time", not(feature = "subcpu-real")))]
    fpga_rx_ticks: u64,
    /// The guest is in WFI (`idle`): EL2's work costs it nothing then.
    asleep: bool,
    /// When the next housekeeping tick is due, and the device deadline the
    /// EL2 timer was last set with (u64::MAX for none).
    next_tick: u64,
    #[cfg(all(feature = "ic7610-dual", feature = "qemu", not(feature = "snapshot")))]
    checkpoint: hv_core::guestclock::Checkpoint,
    #[cfg(all(feature = "guest-ohs", feature = "qemu"))]
    ohs_checkpoint: hv_core::guestclock::Checkpoint,
    dev_ns: u64,
    /// HCR_EL2 as last written, VI included.
    hcr: u64,
    /// MMIO traps in the main image and the host ticks spent handling them
    /// (from the handler's entry to its exit; not the exception itself).
    mmio_n: u64,
    mmio_ticks: u64,
    /// WFI/WFE sleeps, and the host ticks spent asleep.
    idles: u64,
    idle_ticks: u64,
    /// Interrupts the guest acknowledged (ICCIAR): ID, count, and when the
    /// first was taken (host ticks), to set beside QEMU's order.
    acks: [(u32, u32, u64); 32],
    first_ack: Option<(u64, u32)>,
    probes: [Probe; 6],
    n_probes: usize,
    /// Loads and stores emulated for want of a syndrome.
    emulated: u64,
    /// Accesses the board's short path answered (`fast_access`), and the
    /// host ticks of the one in 64 that were timed.
    fast_n: u64,
    fast_ticks: u64,
    /// GIC accesses `fast_gic` answered, distributor and CPU interface:
    /// count and host ticks (folded into the board time lines).
    fast_gic: [(u64, u64); 2],
    /// `fast-check`: GIC accesses compared, mismatches, and short-path
    /// accesses in all (each checked for deadlines and drawing); the vector's
    /// CPACR answers checked, mismatched and missed (`check_cpacr`), and
    /// how far through its count the check has gone.
    #[cfg(feature = "fast-check")]
    check: (u64, u64, u64),
    #[cfg(feature = "fast-check")]
    check_rng: u64,
    #[cfg(feature = "fast-check")]
    cpacr_check: (u64, u64, u64),
    #[cfg(feature = "fast-check")]
    cpacr_checked: u64,
    /// Time in the board per device (by name): accesses and host ticks,
    /// and the timer path's (deadlines and the board's service).
    by_dev: [(&'static str, u64, u64); 24],
    by_dev_last: [usize; 2],
    /// The guest's LCD on HDMI, when zboot left a framebuffer, and the host
    /// ticks its copies have taken.
    lcd: Option<host::fb::Lcd>,
    lcd_ticks: u64,
    /// When the LCD first showed something other than black.
    lcd_first_drawn: Option<u64>,
    lcd_dumps: usize,
    /// When the LCD plane last changed (its CRC), and how often it did:
    /// QEMU's "main screen complete" is the last change before it settles.
    lcd_hash: [u64; LCD_STRIPES],
    lcd_stripe: usize,
    /// The next panel row `lcd_compose_step` composes into LCD_READBACK,
    /// how many whole passes it has made, and its longest tick's slice.
    lcd_row: usize,
    lcd_composed: u64,
    lcd_slice_max: u64,
    lcd_changed: Option<u64>,
    lcd_changes: u32,
    /// VDC5's plane layout as last logged (`vdc5_log`), the trace entries
    /// read so far, and per plane the GRn_UPDATE request combinations
    /// already reported (bit n: requests n, IBUS_VEN b0 / P_VEN b1 / UPDATE b2).
    #[cfg(not(feature = "ic7610-dual"))]
    vdc5_shape: Option<rza1::vdc5::Scanout>,
    #[cfg(not(feature = "ic7610-dual"))]
    vdc5_traced: u64,
    #[cfg(not(feature = "ic7610-dual"))]
    vdc5_requests: [u8; rza1::vdc5::NUM_PLANES],
    /// UI ticks (GIC 154) and OSTM0 ticks (134) taken in each second of
    /// the main image: the rate QEMU holds at 4,000 and 1,000.
    ticks_per_s: [(u32, u32); SECONDS_LOGGED],
    #[cfg(feature = "ic9700")]
    ui_rate: hv_core::timing::UiRate,
    /// MMIO traps and the host time spent on them, and in timer events,
    /// per second of the main image (ms).
    el2_per_s: [(u32, u32, u32); SECONDS_LOGGED],
    /// Host ticks in the OpenVG model per second, in accesses and timer
    /// events together: how much of the EL2 time above is drawing.
    vg_per_s: [u32; SECONDS_LOGGED],
    /// With stolen-time, the most the guest's clock was behind the wall in
    /// each second (host ticks): where the debt builds and where it is
    /// repaid.
    debt_per_s: [u32; SECONDS_LOGGED],
    /// The last interrupts taken (ID, host ticks), oldest overwritten:
    /// what led up to wherever the guest stopped taking them.
    recent: [(u32, u64); 64],
    n_recent: usize,
    timer_n: u64,
    timer_ticks: u64,
    /// GIC-400 maintenance interrupts taken (the Pi 400's list registers).
    maintenance: u64,
    /// Guest RAM made executable (ram_code), after its first fetch there.
    ram_code: bool,
    /// The trap benchmark's start (its first trap) and result, ns a round
    /// trip.
    bench_t0: u64,
    bench_ns: u64,
    /// The longest single stretch at EL2 for one timer event and for one
    /// access, and for timer events that found OpenVG with work queued:
    /// what keeps the guest from its interrupts.
    timer_max: u64,
    access_max: (u64, &'static str),
    /// Stretches at EL2 long enough to cost the guest a UI tick (its
    /// 250 us compare can pass unseen): timer events with OpenVG busy and
    /// without, and accesses, over 250 us and over 1 ms; and the device of
    /// the last long access.
    long: [[u32; 2]; 3],
    long_access_dev: &'static str,
    /// Timer events over 250 us by what took most of them (a device by
    /// name, "dmac", "hdmi copy", "housekeeping", "board" for the radio's
    /// parts, "net"): how many, how many over 1 ms, and the longest whole
    /// event, and the longest of that part alone. "OpenVG busy" above
    /// says only what else was going on. Housekeeping is named by its
    /// part (`hk_mark!`), "timer entry" for the rest of a tick's event.
    culprits: [(&'static str, u32, u32, u64, u64); 12],
    /// The slowest part of the current housekeeping tick and its name
    /// (`hk_mark!`), so a slow tick is charged to "housekeeping: fwup"
    /// rather than to housekeeping as a whole; and the last mark's time.
    hk_worst: (u64, &'static str),
    hk_last: u64,
    vg_n: u64,
    vg_ticks: u64,
    vg_max: u64,
    /// The front-panel control protocol for the pointer's lines
    /// (input::QUEUE), and how many lines it took and refused.
    fpctl: Fpctl, #[cfg(feature = "ic9700-sat-test")] sat_test: sat_test::State,
    #[cfg(feature = "observer-hv")] observer: observer_hv::State,
    #[cfg(feature = "observer-pi")] observer_pi: observer_pi::State,
    #[cfg(feature = "qemu-civ")]
    civ_console: qemu_civ::Console,
    input_lines: u32,
    input_errors: u32,
    /// The first lines, for the end-of-run report: printing them as they
    /// come would cost the guest the serial line's time at every tick.
    input_log: [(u32, [u8; input::spsc::LINE], u8, bool); INPUT_LOG],
    /// Sampled only at housekeeping; interrupts update its liveness timestamp.
    crash_watch: hv_core::crash::Watch, #[cfg(feature = "ic9700")] ohs_handover: radio::ohs::HandOver, #[cfg(feature = "ic9700")] ohs_dma_reported: bool,
}

const INPUT_LOG: usize = 160;
/// With `stolen-time`, the most the guest's clock may fall behind the
/// host's (guestclock's `max_debt`). Past it the drawing costs the guest
/// time again, as without the feature. Stolen time absorbs bursts, not
/// overload: with the IC-7300's band scope on, EL2 and the guest together
/// want more than the wall has, the guest seldom sleeps, and the debt grew
/// by 110 ms a second whatever the ceiling (1 s was tried: it reached it
/// in nine seconds and stayed, and the speaker dropped 2,025 buffers and
/// repeated 799). The speaker's ring holds about 20 ms (a mean fill of
/// 1,000 samples at 48 kHz), so a guest at most that far behind does not
/// starve it (28 repeats with the scope on, against 2 without the
/// feature) - but each repayment hands it up to 20 ms of samples at
/// once, and it still dropped 1,186 buffers (54 without). At idle and
/// with the meter moving the debt stays under 2 ms; on the IC-9700's
/// drawing it sat at the ceiling.
const MAX_DEBT_MS: u64 = 20;
/// The longest stretch of OpenVG work in one go (openvg::set_slice_time).
const VG_SLICE_US: u64 = 50;

/// Storage owned by a guest/core context. Initialize before get; only its
/// bound core may borrow it, with exceptions masked and without re-entry.
struct Global<T>(UnsafeCell<MaybeUninit<T>>);
unsafe impl<T> Sync for Global<T> {}
impl<T> Global<T> {
    const fn new() -> Self {
        Global(UnsafeCell::new(MaybeUninit::uninit()))
    }
    const fn ptr(&self) -> *mut T { self.0.get().cast::<T>() }
    unsafe fn shared(&self) -> &T { unsafe { &*self.ptr() } }
    unsafe fn init(&self, value: T) { unsafe { self.ptr().write(value) }; }
    #[allow(clippy::mut_from_ref)]
    unsafe fn get(&self) -> &mut T {
        unsafe { (*self.0.get()).assume_init_mut() }
    }
}

/// Main-image times at which the LCD also goes out over serial. None by
/// default: a dump holds EL2 for a quarter to half a second, and one at
/// 20 s left the guest's RTX with a full ISR queue after it (OS_ERR_FIFO_OVF,
/// a stall real silicon never has). The end-of-run dump and the LCD change
/// times below are what the comparison with QEMU uses.
const LCD_DUMPS_MS: [u64; 0] = [];
#[cfg(not(feature = "rendering"))]
const LCD_BYTES: usize = (radio::LCD_WIDTH * radio::LCD_HEIGHT * 2) as usize;

#[repr(C, align(4096))]
struct El2Tables {
    l1: [u64; 512],
    /// One level-2 table per gigabyte the host maps in 2 MB blocks.
    l2: [[u64; 512]; host::memmap::EL2_TABLE_GIGS.len()],
}
static EL2: Global<El2Tables> = Global::new();

unsafe extern "C" {
    fn enter_guest(frame: *const Frame, stack_top: usize) -> !;
}

fn now() -> u64 {
    arch::cntpct_el0()
}

fn us(ticks: u64, freq: u64) -> u64 {
    ticks * 1_000_000 / freq
}

/// EL2's own identity map: RAM normal write-back, the peripherals device.
/// Without it EL2 runs uncached and the payload copy and the checksums
/// take seconds instead of milliseconds.
fn el2_mmu_on() {
    let t = unsafe { EL2.get() };
    // RAM write-back, the peripherals device, and the renderer's GPU
    // memory non-cacheable: the host's memmap says why, and what is
    // where. The Zero's is one table for the first gigabyte and the local
    // block as one level-1 block; the Pi 400's a table each for the first
    // and the last gigabyte (RAM, then its peripherals and GIC).
    for g in 0..4 {
        t.l1[g] = host::memmap::el2_l1(g);
    }
    for (k, &g) in host::memmap::EL2_TABLE_GIGS.iter().enumerate() {
        for i in 0..512u64 {
            t.l2[k][i as usize] = host::memmap::el2_block((g as u64) << 30 | i << 21);
        }
        t.l1[g] = (t.l2[k].as_ptr() as u64) | 3;
    }
    arch::set_mair_el2(host::memmap::MAIR_EL2);
    arch::set_tcr_el2((1 << 31) | (1 << 23) | (3 << 12) | (1 << 10) | (1 << 8) | 32 | host::memmap::EL2_PS);
    arch::set_ttbr0_el2(t.l1.as_ptr() as u64);
    arch::dsb_sy();
    unsafe { core::arch::asm!("tlbi alle2", "dsb sy", "isb") };
    arch::set_sctlr_el2(arch::sctlr_el2() | 1 | (1 << 2) | (1 << 12));
    arch::isb();
}

/// The core's clock, measured: cycles over 2 ms of the system counter.
/// The firmware does not always leave the ARM at the same speed (one run
/// on the test host's board came up about 1.65 times slower in everything), so
/// every timing in a log needs this beside it.
fn cpu_mhz(freq: u64) -> u64 {
    // PMCCFILTR_EL0.NSH: the cycle counter counts at EL2 only if asked.
    arch::set_pmcr_el0(arch::pmcr_el0() | 1);
    unsafe { core::arch::asm!("msr pmccfiltr_el0, {}", "msr pmcntenset_el0, {}", "isb", in(reg) 1u64 << 27, in(reg) 1u64 << 31) };
    let ccnt = || {
        let v: u64;
        unsafe { core::arch::asm!("isb", "mrs {}, pmccntr_el0", out(reg) v) };
        v
    };
    let (t0, c0) = (now(), ccnt());
    while now() - t0 < freq / 500 {
        core::hint::spin_loop();
    }
    (ccnt() - c0) * 500 / 1_000_000
}

/// The Pi 400's own facts, printed and checked before anything is written
/// past the image: the firmware's RAM split against the memory map (a
/// card with a larger gpu_mem would otherwise have the guest's backing
/// land in the VideoCore's memory), and the GIC-400's identity, with its
/// virtual interface's list registers, which the hardware vGIC needs.
#[cfg(feature = "pi400")]
fn pi400_checks() {
    let mem = host::mbox::arm_memory();
    let (typer, iidr) = host::gic::ident();
    let (lrs, pri) = host::gic::Gich::vtr();
    println!("icom-hv: Pi 400: ARM memory {mem:x?}, GIC-400 TYPER {typer:#x} GICC_IIDR {iidr:#x}, GICH {lrs} list registers, {pri} priority bits");
    match mem {
        Some((0, size)) if host::memmap::fits_below(size as usize) => {}
        Some(_) => halt("the firmware's ARM memory ends below the memory map's regions (gpu_mem too large?)"),
        None => println!("icom-hv: the firmware did not say how much RAM is the ARM's; going on with the map's minimum"),
    }
}

fn halt(why: &str) -> ! {
    println!("icom-hv: {why}; resetting in 2 s");
    // Every path here ends in `watchdog::reset()` below: a host-level
    // restart, not the radio's own in-place one (fwup::restart, which
    // never calls halt). `boot.s` clears `.bss` unconditionally on every
    // `_start`, so whatever runs next rebuilds its WDT model from
    // `Wdt::new()` and reads no reset reason at all (0x1f) - true by
    // construction, not assumed: see rza1::wdt's
    // `power_on_wrcsr_shows_no_reset_reason` test. `halt` runs both
    // before any `Vm` exists and well after one may have been rebuilt in
    // place, so uptime comes from `boottimes`, not a `Vm` field.
    let cause = match why {
        "panic" => "hypervisor-detected fault: unhandled panic",
        "ZRST" => "operator reset (ZRST on the debug UART)",
        "hold time over" => "hypervisor-detected fault: guest stayed stopped past the hold timeout",
        _ => "hypervisor-detected fault",
    };
    println!("{}", hv_core::crash::ResetLine { cause, uptime_s: boottimes::uptime_s(now()), wrcsr: 0x1f });
    uart::flush();
    let freq = arch::cntfrq_el0();
    let until = now() + 2 * freq;
    while now() < until {
        core::hint::spin_loop();
    }
    #[cfg(feature = "deck")]
    bcm2710_net::usb3::quiesce(); // no USB transfer may land in the next program's RAM
    watchdog::reset()
}

/// How long a finished run keeps its last frame on HDMI before it resets
/// back to zboot by itself.
const HOLD_S: u64 = 600;

/// After a run that finished normally: the guest stays stopped and its
/// last frame stays on the TV, so the result can be looked at, until
/// "ZRST" on the serial line (tools/send.sh sends it before the next image)
/// or HOLD_S, whichever is first. The watchdog stays fed meanwhile; the cap
/// is so that a board left like this goes back to zboot, and to whoever
/// uses it next, without anyone at it.
fn hold() -> ! {
    println!("icom-hv: holding the last frame on HDMI for up to {} s; ZRST resets now", HOLD_S);
    uart::flush();
    let freq = arch::cntfrq_el0();
    let until = now() + HOLD_S * freq;
    let mut zrst = 0u32;
    while now() < until {
        watchdog::arm(15);
        let next = now() + freq / 10;
        while now() < next {
            while let Some(c) = uart::try_getc() {
                zrst = (zrst << 8) | c as u32;
                if zrst == u32::from_be_bytes(*b"ZRST") {
                    halt("ZRST");
                }
            }
            core::hint::spin_loop();
        }
    }
    halt("hold time over")
}

#[unsafe(no_mangle)]
#[cfg_attr(any(feature = "launcher", feature = "picker"), allow(unreachable_code))]
extern "C" fn hv_main(el: u64) -> ! {
    boottimes::early(arch::cntpct_el0());
    // The watchdog before anything else, even the first line: zboot armed
    // it for the hand-over, and every way this image can stop must end in
    // a reset back to zboot, a hang in the very first steps included.
    watchdog::arm(15);
    println!("\nicom-hv 0.1 ({}), EL{el}", radio::NAME);
    if el != 2 {
        // Not a hang: below EL2 there is nothing to do, and the board
        // goes back to zboot.
        halt("not started at EL2");
    }
    unsafe {
        #[cfg(feature = "ic7610-dual")] display::init_shared(); context::init_guest0();
        context::install(&context::CORE0);
        unsafe extern "C" { static __stack_top: u8; static __stack_bottom: u8; }
        *context::current().stack.get() = Some(context::StackBounds {
            bottom: &raw const __stack_bottom as usize, top: &raw const __stack_top as usize,
        });
    }
    el2_mmu_on();
    let arm_hz = host::mbox::arm_clock_max();
    let freq = arch::cntfrq_el0();
    println!("icom-hv: ARM clock set to its maximum: {:?} Hz", arm_hz);
    let measured_mhz = cpu_mhz(freq);
    #[cfg(all(feature = "ic7610-dual", feature = "qemu", not(feature = "snapshot")))]
    display::execution_rate(measured_mhz * 1_000_000);
    println!("icom-hv: host MIDR {:#010x} CTR {:#010x} CLIDR {:#010x} counter {} Hz, CPU {} MHz",
             arch::midr_el1(), arch::ctr_el0(), arch::clidr_el1(), freq, measured_mhz);
    #[cfg(feature = "pi400")]
    pi400_checks();
    // The picker and the installer have no guest: they take over here.
    #[cfg(feature = "launcher")]
    launcher::main(freq);
    // tools/fw_try's standby image: the network only, waiting for a boot.
    #[cfg(feature = "net")]
    fwup::standby_if_asked();


    // The flash payload tools/pack_image.py put after the code.

    let (payload_at, payload_end) = {
        let layout = image_layout();
        let image = unsafe { core::slice::from_raw_parts(cardstore::image::LOAD as *const u8, layout.len) };
        cardstore::image::validate(image, cardstore::image::FLASH).unwrap_or_else(|why| halt(why));
        (cardstore::image::LOAD + layout.payload, cardstore::image::LOAD + layout.len)
    };


    let hdr = unsafe { core::slice::from_raw_parts(payload_at as *const u32, 4) };
    let (magic, len, crc, base) = (hdr[0], hdr[1] as usize, hdr[2], hdr[3]);
    if (magic != PAYLOAD_MAGIC && magic != PAYLOAD_MAGIC_Z) || len > PAYLOAD_MAX || len > radio::SOC.flash_size as usize {
        halt("no flash payload after the image (tools/pack_image.py)");
    }
    let payload = unsafe { core::slice::from_raw_parts((payload_at + 16) as *const u8, len) };
    let got = crc32::update(0, payload);
    if got != crc {
        println!("icom-hv: payload CRC {got:08x}, header says {crc:08x}");
        halt("payload corrupt");
    }
    if base != rza1::map::FLASH0_BASE {
        halt("payload is not for the flash window");
    }
    let flash_window = (radio::SOC.flash_size as u64).next_multiple_of(stage2::BLOCK);
    let flash = unsafe { core::slice::from_raw_parts_mut(flash_pa() as *mut u8, flash_window as usize) };
                                        flash.fill(0xff);
    let flash_len = if magic == PAYLOAD_MAGIC_Z {
        let part = &mut flash[..radio::SOC.flash_size as usize];
        match hv_core::inflate::zlib(payload, part) {
            Ok(n) => n,
            Err(e) => {
                println!("icom-hv: flash payload does not inflate: {e:?}");
                halt("payload corrupt");
            }
        }
    } else {
        flash[..len].copy_from_slice(payload);
        len
    };
    #[cfg(feature = "snapshot")]
    { let layout=image_layout();snapshot::identity(unsafe {core::slice::from_raw_parts(cardstore::image::LOAD as *const u8,layout.len)}, &flash[..radio::SOC.flash_size as usize]); }
    let ram_size = radio::SOC.ram_size as u64;
    let ram = unsafe { core::slice::from_raw_parts_mut(ram_pa() as *mut u8, ram_size as usize) };
    ram.fill(0);
    #[allow(unused_mut)]
    let mut extras = extras(payload_at + 16 + len.next_multiple_of(16), payload_end);
    #[cfg(feature="pidebug")] debug::image(0, &flash[..radio::SOC.flash_size as usize]);
    // The sender's run tag (tools/send.sh), first of the run's own lines
    // after the payload: tools on the build host drive the board's ports only while
    // the last tag printed and the lock's are both theirs (board_guard.py).
    match core::str::from_utf8(extras.tag) {
        Ok(t) if !t.is_empty() => println!("icom-hv: image {t}"),
        _ => println!("icom-hv: image (untagged)"),
    } #[cfg(feature = "test-keyjack-closed")] { println!("icom-hv: *** TEST BUILD test-keyjack-closed: the IC-9700 key jack reads CLOSED, stock E1.50 keys its keyer (0x204105fa = 0x13); every TX guard still refuses ***"); if let Some((c, o)) = ic9700::subcpu::KEYJACK_PATTERN { println!("icom-hv: *** key jack schedule: closed {c} ms, open {o} ms, repeating from guest time 0 ***"); } } #[cfg(any(feature = "test-dma-slow-stop", feature = "test-openvg-no-ack"))] test_stimulus_banner(); #[cfg(feature = "test-subcpu-knobs")] println!("icom-hv: *** TEST BUILD test-subcpu-knobs: sub CPU stimulus {:?} ***", ic9700::subcpu_knobs::BUILT);
    println!("icom-hv: EEPROM image {} bytes, wall clock {} (Unix, at packing)", extras.eeprom.len(), extras.unix_time);
    #[cfg(feature="picked")] let boot_pick=extras.pick;
    #[cfg(not(feature="picked"))] let boot_pick=&[];
    #[cfg(feature="card")] let boot_saved=extras.save.is_some();
    #[cfg(not(feature="card"))] let boot_saved=false;
    boottimes::start(boot_pick,boot_saved);
    #[cfg(feature = "card")]
    card::start(extras.save, extras.dir);
    #[cfg(feature = "picked")]
    picked::start(extras.pick);
    let slot = (radio::SLOT_A - rza1::map::FLASH0_BASE) as usize;
    let at = slot + radio::IMAGE_LEN_AT as usize;
    let body_len = u32::from_le_bytes([flash[at], flash[at + 1], flash[at + 2], flash[at + 3]]);
    println!("icom-hv: flash payload {len} bytes ({flash_len} of flash), CRC {crc:08x}; slot A image {body_len} bytes");
    // The Pi's picker has no guest either: it takes over once the image's
    // records (its tag, the Wi-Fi's) are read.
    #[cfg(feature = "picker")]
    picker::main(freq, extras.tag);
    {
        // The whole part as the guest will see it, inflated and with the
        // FDUP copies made: pack_image.py prints the same CRC for its input.
        let part = unsafe { core::slice::from_raw_parts(flash_pa() as *const u8, radio::SOC.flash_size as usize) };
        println!("icom-hv: flash part CRC {:08x}", crc32::update(0, part));
    }
    for (id, a) in extras.aux.iter().enumerate().filter(|(_, a)| !a.is_empty()) {
        println!("icom-hv: aux flash {id}: {} bytes at {:#x}", a.len(), host::memmap::AUX_FLASH[id].start);
    }
    #[cfg(feature = "ic9700")]
    if let Some(image) = extras.ic331.as_ref() {
        println!("icom-hv: IC331: {} bytes on SPIBSC1 (AUXF 0)", image.len());
    }
    // The guest starts with its MMU off: its data accesses bypass the
    // caches, so what we just wrote must be in memory, not in our D-cache;
    // and its first fetches must not hit stale lines.
    arch::dc_civac_range(flash_pa(), flash_window);
    arch::dc_civac_range(ram_pa(), ram_size);
    arch::ic_iallu();

    // Stage 2: flash read-only, RAM read-write, everything else unmapped
    // (so it traps). The main image's first page is mapped non-executable,
    // so base.dat's jump into it traps (the milestone).
    //
    // The rest of RAM starts non-executable too, until the guest first
    // fetches from it (ram_code). base.dat copies a routine into RAM with
    // its caches off and jumps to it (0x18000050: 0x650 bytes to
    // 0x20004000, then 0x200045d0) with no cache maintenance at all, which
    // on an A9 with caches off is correct. Under us HCR_EL2.DC makes those
    // stores write-back cacheable, so the copy can sit dirty in the data
    // cache while the instruction side reads memory: on the Pi 400's A72
    // the routine ran half stale (its first board boot, 22 Nov: a copy loop
    // from 0xc12 and a jump to 0). The A53 happened not to show it. The
    // first fetch from RAM traps, and the hypervisor does what the A9's
    // uncached world made unnecessary: clean the guest's RAM to memory and
    // invalidate the instruction cache, once, then lets RAM execute.
    unsafe { guest().s2.init(stage2::Tables::new()) };
    let s2 = unsafe { guest().s2.get() };
    let ro_x = Attr { mem: Mem::Normal, write: false, no_exec: false };
    let rw_x = Attr { mem: Mem::Normal, write: true, no_exec: false };
    let ram_window = ram_size.next_multiple_of(stage2::BLOCK);
    let entry = radio::MAIN_ENTRY as u64;
    if let Err(e) = s2.map(rza1::map::FLASH0_BASE as u64, flash_pa(), flash_window, ro_x)
        .and_then(|_| s2.map(rza1::map::RAM_BASE as u64, ram_pa(), ram_window, Attr { no_exec: true, ..rw_x }))
        .and_then(|_| s2.split(entry))
    {
        halt(e);
    }
    #[cfg(feature = "ic7610")]
    ic7610_ram(s2, false, true);
    // RAM outside the SoC (the IC-9700's CS3 SDRAM), packed into its
    // backing in order, each window rounded up to 2 MB; it starts zeroed,
    // as RAM after power-up does not, but as QEMU's does.
    let mut ext_pa = guest().memory.map.ext_pa;
    for &(base, size) in radio::EXT_RAM {
        let len = (size as u64).next_multiple_of(stage2::BLOCK);
        if ext_pa + len > host::memmap::GUEST_EXT_RAM.end as u64 {
            halt("the radio's external RAM does not fit its backing");
        }
        unsafe { core::ptr::write_bytes(ext_pa as *mut u8, 0, len as usize) };
        arch::dc_civac_range(ext_pa, len);
        if let Err(e) = s2.map(base as u64, ext_pa, len, rw_x) {
            halt(e);
        }
        println!("icom-hv: external RAM {:#010x}, {} KB, at PA {ext_pa:#x}", base, size >> 10);
        ext_pa += len;
    }
    #[cfg(feature = "test-txcheck")]
    {
        let a = txcheck::guard_address() as u64;
        if a & 3 != 0 || !(0x0c00_0000..0x0c80_0000).contains(&a) { halt("txcheck guard must be an aligned SDRAM word"); }
        let page = a & !0xfff;
        let pa = guest_ram().pa(page as u32, 4096, true).unwrap_or_else(|_| halt("txcheck guard backing"));
        if let Err(e) = s2.split(page).and_then(|_| s2.map_page(page, pa, Attr { mem: Mem::Normal, write: false, no_exec: true })) { halt(e); }
    }
    #[cfg(feature = "ic9700")]
    fetch_pages_init(s2);
    #[cfg(feature = "test-ramfill")]
    ramfill::fill(ram_pa(), ram_size as usize);
    if let Err(e) = lr::map(s2) {
        halt(e);
    }
    arch::dc_civac_range(s2.l1_addr(), core::mem::size_of::<stage2::Tables>() as u64);

    unsafe {
        guest().vm.init(Vm {
            board: radio::board::Board::new(extras.eeprom, extras.unix_time, &extras.aux),
            cp15: Cp15::new(rza1::CORTEX_A9_R3P0),
            stats: Stats::new(),
            phase: if cfg!(any(feature = "ic7610-dual",feature="crash-selftest")) { Phase::Base } else { Phase::Bench },
            freq,
            t_entry: 0,
            t_main: 0,
            traps_base: 0,
            base_logged: 0,
            t_last_mmio: 0,
            unknown: [Unknown { page: 0, first: 0, reads: 0, writes: 0, first_pc: 0, last_t: 0, last_pc: 0, last: 0 }; 64],
            n_unknown: 0,
            ext_abort: None,
            ext_aborts: 0,
            pcs: [0; 64],
            n_pcs: 0,
            #[cfg(feature = "fwmod-flow")]
            flow_step: 0,
            #[cfg(feature = "ic7300-release-test")]
            release_step: 0,
            #[cfg(feature = "ic7300-release-test")]
            release_civ: 0,
            #[cfg(feature = "ic7300-release-test")]
            release_identified: false,
            zrst: 0,
            first_gic: None,
            first_timer: None,
            body_len,
            #[cfg(feature = "ic9700")]
            uncached: hv_core::uncached::UncachedCost::new(),
            clock: GuestClock::new(freq, if cfg!(feature = "stolen-time") { freq * MAX_DEBT_MS / 1000 } else { 0 }),
            vg_charged: 0,
            compose_ticks: 0,
            #[cfg(all(feature = "ic9700", feature = "stolen-time", not(feature = "subcpu-real")))]
            fpga_rx_ticks: 0,
            asleep: false,
            #[cfg(feature = "qemu-dd")]
            dd_console: qemu_dd::Console::new(),
            next_tick: 0,
            #[cfg(all(feature = "ic7610-dual", feature = "qemu", not(feature = "snapshot")))]
            checkpoint: hv_core::guestclock::Checkpoint::new(),
            #[cfg(all(feature = "guest-ohs", feature = "qemu"))]
            ohs_checkpoint: hv_core::guestclock::Checkpoint::new(),
            dev_ns: u64::MAX,
            hcr: 0,
            mmio_n: 0,
            mmio_ticks: 0,
            idles: 0,
            idle_ticks: 0,
            acks: [(0, 0, 0); 32],
            first_ack: None,
            probes: [Probe { addr: 0, name: "", first: 0, last: 0, hits: 0, armed: false }; 6],
            n_probes: 0,
            emulated: 0,
            fast_n: 0,
            fast_gic: [(0, 0); 2],
            #[cfg(feature = "fast-check")]
            check: (0, 0, 0),
            #[cfg(feature = "fast-check")]
            check_rng: 1,
            #[cfg(feature = "fast-check")]
            cpacr_check: (0, 0, 0),
            #[cfg(feature = "fast-check")]
            cpacr_checked: 0,
            fast_ticks: 0,
            by_dev: [("", 0, 0); 24],
            by_dev_last: [0; 2],
            lcd: None,
            lcd_ticks: 0,
            lcd_first_drawn: None,
            lcd_dumps: 0,
            lcd_hash: [0; LCD_STRIPES],
            lcd_stripe: 0,
            lcd_row: 0,
            lcd_composed: 0,
            lcd_slice_max: 0,
            lcd_changed: None,
            lcd_changes: 0,
            #[cfg(not(feature = "ic7610-dual"))]
            vdc5_shape: None,
            #[cfg(not(feature = "ic7610-dual"))]
            vdc5_traced: 0,
            #[cfg(not(feature = "ic7610-dual"))]
            vdc5_requests: [0; rza1::vdc5::NUM_PLANES],
            ticks_per_s: [(0, 0); SECONDS_LOGGED],
            #[cfg(feature = "ic9700")] ui_rate: hv_core::timing::UiRate::new(),
            el2_per_s: [(0, 0, 0); SECONDS_LOGGED],
            vg_per_s: [0; SECONDS_LOGGED],
            debt_per_s: [0; SECONDS_LOGGED],
            recent: [(0, 0); 64],
            n_recent: 0,
            timer_n: 0,
            timer_ticks: 0,
            maintenance: 0,
            ram_code: false,
            bench_t0: 0,
            bench_ns: 0,
            timer_max: 0,
            access_max: (0, ""),
            long: [[0; 2]; 3],
            long_access_dev: "",
            culprits: [("", 0, 0, 0, 0); 12],
            hk_worst: (0, ""),
            hk_last: 0,
            vg_n: 0,
            vg_ticks: 0,
            fpctl: Fpctl::receive_only(), #[cfg(feature = "ic9700-sat-test")] sat_test: sat_test::State::new(), #[cfg(feature = "observer-hv")] observer: observer_hv::State::new(), #[cfg(feature = "observer-pi")] observer_pi: observer_pi::State::new(),
            #[cfg(feature = "qemu-civ")]
            civ_console: qemu_civ::Console::new(),
            input_lines: 0,
            input_errors: 0,
            input_log: [(0, [0; input::spsc::LINE], 0, false); INPUT_LOG],
            vg_max: 0,
            crash_watch: hv_core::crash::Watch::default(), #[cfg(feature = "ic9700")] ohs_handover: Default::default(), #[cfg(feature = "ic9700")] ohs_dma_reported: false,
        })
    };
    let vm = unsafe { guest().vm.get() }; #[cfg(feature = "ic705-subcpu-stress")] subcpu_stress::init(vm, &extras);
    #[cfg(feature = "ic9700")]
    if let Some(image) = extras.ic331.take() {
        vm.board.attach_ic331(image, |at, len| arch::dc_civac_range(at as u64, len as u64));
    }
    #[cfg(feature = "subcpu-real")]
    vm.board.parts.sub.bind_host_clock(now);
    #[cfg(feature = "frontcpu-real")]
    vm.board.parts.fp.bind_host_clock(now);
    #[cfg(any(feature = "ic9700-fpga-trace", feature = "subcpu-trace", feature = "ic9700-i2c-trace", feature = "subcpu-wire"))] sat_test::install();
    #[cfg(all(feature = "ic9700-update-trace", not(any(feature = "ic9700-fpga-trace", feature = "subcpu-trace", feature = "ic9700-i2c-trace", feature = "subcpu-wire"))))]
    radio::control_trace::install(|kind, bytes| {
        let mut hex = [0u8; 256];
        assert!(bytes.len() * 2 <= hex.len());
        for (i, b) in bytes.iter().enumerate() {
            hex[i * 2] = b"0123456789abcdef"[(b >> 4) as usize];
            hex[i * 2 + 1] = b"0123456789abcdef"[(b & 15) as usize];
        }
        println!("update-wire: {kind} {}", core::str::from_utf8(&hex[..bytes.len() * 2]).unwrap());
    });
    #[cfg(feature = "ic9700-modechange-trace")] modechange_trace::install(vm);
    #[cfg(feature = "ohs-store-log")] ohs_store_log::install(vm);
    #[cfg(all(feature = "ohs-store-log", not(feature = "subcpu-real")))]
    { vm.board.sub_link_probe.clock = ohs_store_log::link_clock; }
    #[cfg(feature = "dstargate")] dstargate::install(vm);
    #[cfg(feature = "test-wdt-recovery")] wdt_recovery::install();
    #[cfg(feature = "test-txcheck")] txcheck::install();
    #[cfg(feature = "test-periph-window")] periph_window::install();
    #[cfg(feature = "test-dma4-rearm")] dma4_rearm::install();
    #[cfg(feature = "test-regcat")] regcat::install();
    #[cfg(feature = "test-vgcap")] vgcap::install();
    #[cfg(feature = "test-f9aleave")] f9aleave::install();
    #[cfg(feature = "test-giccsnap")] giccsnap::install(); #[cfg(feature = "test-handover-census")] handover_census::install();
    #[cfg(feature = "test-scif4-latched-err")] scif_latched_err::install();
    #[cfg(feature = "test-dsplink-trace")] dsplink_trace::install(vm);
    #[cfg(feature = "test-ic9700-bandtrace")] bandtrace::install();
    lr::start(vm);
    board_setup(vm); #[cfg(feature = "ic7610-dual")] { vm.board.use_shared_cs2(); display::prepare(&extras.aux, freq); }
    unsafe { *guest().aux.get() = extras.aux };
    #[cfg(feature = "net")]
    fwup::start(vm, extras.tag, extras.unix_time);
    #[cfg(all(feature = "fwtrace", not(feature = "fwtrace-boot")))]
    bcm2710_net::ctl::TRACE.enable(vm.freq);
    #[cfg(feature = "fwtrace-boot")]
    {
        // No network client exists yet. Complete each mailbox operation here,
        // on its sole owner, before core 3 or either guest can start.
        let trace = &bcm2710_net::ctl::TRACE;
        // 10 Hz retains roughly 409 seconds in the shared 4096-record ring.
        trace.enable_period(vm.freq, vm.freq.div_ceil(10));
        let ticks = now();
        for command in [hv_core::fwtrace::Command::Start,
                        hv_core::fwtrace::Command::Mark("boot-start")] {
            trace.request(command).expect("boot trace request");
            trace.service(ticks);
            trace.response().expect("boot trace completion").expect("boot trace result");
            trace.release();
        }
    }
    match host::hdmi_audio::start(speaker()) {
        Ok(()) => println!("icom-hv: speaker to HDMI audio from core 2"),
        Err(e) => println!("icom-hv: HDMI audio not started: {e:?}"),
    }
    // With the renderer, the LCD reaches HDMI on core 1, textured onto the
    // 3D radio by the GPU, and zboot's framebuffer is not shown at all;
    // without it, core 0 copies the plane into that framebuffer.
    // The flat panel instead of the 3D radio (panel2d.rs): the LCD large
    // and a strip of keys, for a display too small to read the radio on.
    #[cfg(feature = "panel2d")]
    let panel_frame = {
        #[cfg(feature = "ic7610-hdmi")]
        { let (w, h) = panel2d::EXTERNAL_MODE; host::fb::allocate_size(w, h) }
        #[cfg(not(feature = "ic7610-hdmi"))]
        {
            if cfg!(all(feature = "guest-ohs", feature = "qemu")) { None }
            else { gfx::render::frame_buffer().map(|(f, _)| f) }
        }
    };
    #[cfg(feature = "ic7610-hdmi")]
    println!("icom-hv: external display requested: 800x480 -> 800x600; core 2; boot HDMI timing must be DMT 9");
    #[cfg(feature = "panel2d")]
    match panel_frame {
        Some(f) => match panel2d::start(f) {
            Ok(()) => { #[cfg(feature = "ic7610-dual")] println!("icom-hv: the flat panel started on core 2 ({}x{})", f.width, f.height); #[cfg(not(feature = "ic7610-dual"))] println!("icom-hv: the flat panel started on core 1 ({}x{})", f.width, f.height); },
            Err(e) => println!("icom-hv: the flat panel not started: {e:?}"),
        },
        None => { println!("icom-hv: no frame buffer for the flat panel"); #[cfg(all(feature = "ic7610-dual", feature = "net"))] display::headless(); },
    }
    #[cfg(all(feature = "rendering", not(feature = "panel2d")))]
    match gfx::render::start(
        (!extras.model.is_empty()).then_some(extras.model),
        Some(gfx::render::Panel {
            controls: &radio::model::CONTROLS,
            screen: &radio::model::SCREEN,
            #[cfg(feature = "ic7300")]
            leds: &radio::LED_SURFACES,
            #[cfg(not(feature = "ic7300"))]
            leds: &[],
            #[cfg(feature = "demo-input")]
            script: Some(&radio::demo::SCRIPT),
            #[cfg(not(feature = "demo-input"))]
            script: None,
        }),
        // The Pi 400 renders into the firmware's frame buffer, asked for
        // here as the flat copy would have (render.rs, `frame_buffer`).
        #[cfg(feature = "render42")]
        gfx::render::frame_buffer(),
    ) {
        Ok(()) => println!("icom-hv: renderer started on core 1"),
        Err(e) => println!("icom-hv: renderer not started: {e:?}"),
    }
    #[cfg(not(feature = "rendering"))]
    match host::fb::screen() {
        Some(f) => {
            unsafe { guest().lcd_shadow.init([0; LCD_BYTES]) };
            let shadow = unsafe { guest().lcd_shadow.get() };
            let mut lcd = host::fb::Lcd::new(f, radio::LCD_WIDTH as usize, radio::LCD_HEIGHT as usize, shadow);
            lcd.clear();
            println!("icom-hv: HDMI {}x{} (stride {}) at {:#x}: the LCD at x{}", f.width, f.height, f.stride, f.base, lcd.scale());
            #[cfg(feature = "pi400")]
            println!("icom-hv: the firmware's overscan border {:?} switched off; {} whole screens for page flips",
                     host::fb::border(), host::fb::screens());
            vm.lcd = Some(lcd);
        }
        None => {
            println!("icom-hv: no framebuffer: the LCD goes to serial dumps only");
            #[cfg(feature = "pi400")]
            println!("icom-hv: the firmware's answer: {:x?}", host::fb::last_answer());
        }
    }
    for (i, &(addr, name)) in radio::PROBES.iter().take(vm.probes.len()).enumerate() {
        vm.probes[i] = Probe { addr, name, first: 0, last: 0, hits: 0, armed: false };
        vm.n_probes = i + 1;
    }

    // The guest's EL1, as a Cortex-A9 leaves reset: AArch32, MMU and
    // caches off, short-descriptor tables, VFP off. SCTLR: RES1 bits 3, 4,
    // 11, 22, 23; CP15BEN (5) so the old CP15 barrier forms work as on an
    // A9; nTWI/nTWE (16, 18) so WFI and WFE are not UNDEFINED at EL0.
    reset_cpu(vm);
    // MIDR and MPIDR reads never trap: the CPU answers from these.
    let id = &vm.cp15.id;
    arch::set_vpidr_el2(id.midr as u64);
    arch::set_vmpidr_el2(id.mpidr as u64);
    // TIDCP covers the IMPLEMENTATION DEFINED space (notes/cp15-scan.md).
    // T1 traps SCTLR (and ACTLR/CPACR, already emulated). Settle the
    // previous cache policy before applying each write, including short spans.
    arch::set_hstr_el2(if cfg!(feature = "ic9700") { 1 << 1 } else { 0 });
    // FP/SIMD not trapped: the guest's VFP runs natively, and EL2 is built
    // soft-float so it never touches the guest's FP registers.
    //
    // CPACR writes are (TCPAC, bit 31), for the A72: the firmware's lazy
    // VFP enable (0x20005458 in the IC-7300's main image, called from its
    // undefined-instruction handler) writes CPACR and reads FPEXC on the
    // very next instruction, with no ISB between. The architecture says
    // the write need not be seen until a context synchronisation; an A9
    // and the Zero's in-order A53 see it anyway, the Pi 400's out-of-order
    // A72 does not, and the VMRS is UNDEFINED again - inside the handler,
    // so for ever (its first board boot, 22 Nov: stuck in UND mode at
    // 0x200054b8). Emulated, the write is followed by our ERET, which is
    // the synchronisation the code left out. It happens a handful of times
    // a run.
    arch::set_cptr_el2(0x33ff | 1 << 31);
    // Debug and PMU registers trap; the firmware uses none of them. TDE
    // (bit 8) also sends debug exceptions from the guest here, which is
    // what the probes' breakpoints need; MDE turns breakpoints on, and the
    // OS lock, set from reset, would hold them off.
    let hpmn = (arch::pmcr_el0() >> 11) & 0x1f;
    arch::set_mdcr_el2((1 << 11) | (1 << 10) | (1 << 9) | (1 << 8) | (1 << 6) | (1 << 5) | hpmn);
    arch::debug_unlock();
    arch::set_mdscr_el1(1 << 15);
    #[cfg(feature = "test-ramwatch")] ramwatch::arm();
    // The A9 has no generic timer: EL1 counter and timer accesses trap.
    arch::set_cnthctl_el2(0);
    arch::set_vtcr_el2(stage2::VTCR);
    arch::set_vttbr_el2(guest().vmid.vttbr(s2));
    // DC: the main image runs LDREX/STREX (at 0x20187298, in its C
    // library) before it turns its MMU on. With stage 1 off an A53 makes
    // every data access Device-nGnRnE and refuses an exclusive there
    // (DFSR 0x405, "unsupported exclusive access"); the A9 it was written
    // for does not, and neither does QEMU, which is why only the board
    // showed it. Default Cacheable makes those accesses Normal write-back,
    // where the local monitor works. Devices are unaffected: every one is
    // unmapped at stage 2 and traps whatever stage 1 says.
    vm.hcr = hcr::VM | hcr::SWIO | hcr::DC | hcr::FMO | hcr::IMO | hcr::AMO | hcr::TWI | hcr::TWE
        | hcr::TID0 | hcr::TID1 | hcr::TID3 | hcr::TSC | hcr::TIDCP | hcr::TACR;
    #[cfg(feature = "ic9700")]
    { vm.hcr |= hcr::TPU; } // reset starts with caches off
    #[cfg(feature = "ic7610-dual")] { vm.hcr |= hcr::BSU_IS | hcr::FB; } arch::set_hcr_el2(vm.hcr);
    arch::isb();
    arch::tlbi_guest_all();

    // The network on core 3, before the guest starts: it takes a few seconds to enumerate
    // the adapter and get an address, and the radio takes longer than that to boot.

    #[cfg(feature="pidebug")] debug::init(freq);
    #[cfg(feature = "net")]
    netlink::start();

    // The EL2 physical timer: housekeeping ticks and device deadlines.
    irq::init();
    unsafe { guest().entry.init(if cfg!(feature = "ic7610-dual") { Frame::reset(radio::RESET_PC, vcpu::mode::SVC) } else { trap_bench_start() }) };
    let entry = unsafe { guest().entry.get() };
    if cfg!(feature = "ic7610-dual") { println!("icom-hv: dual firmware start at {:#010x}; synthetic trap benchmark skipped", radio::RESET_PC); } else { println!("icom-hv: trap benchmark: {BENCH_TRAPS} guest loads from an unmapped address, before the radio"); }
    uart::flush();
    vm.t_entry = now();
    let epoch = HostEpoch::new(vm.t_entry, vm.freq);
    unsafe { context::EPOCH.init(epoch) };
    #[cfg(feature = "ic7610-dual")] ic7610_diag::init();
    #[cfg(all(feature = "ic7610-dual", feature = "qemu", not(feature = "snapshot")))]
    unsafe { context::RADIO_CLOCK.init(hv_core::guestclock::PairClock::with_execution_samples(epoch,
        freq.div_ceil(1_000_000))) }; // one microsecond, rounded to counter ticks
    #[cfg(feature = "qemu-clock")] qemu_clock::init(epoch);
    vm.clock = GuestClock::from_epoch(unsafe { *context::EPOCH.shared() }, if cfg!(feature = "stolen-time") { freq * MAX_DEBT_MS / 1000 } else { 0 });
    vm.next_tick = vm.t_entry + freq / TICK_HZ;
    #[cfg(feature="pidebug")] {debug::boot_wait(vm);debug::arm_watches();}
    #[cfg(feature="itrace")] {itrace::configured();if vm.phase != Phase::Bench {itrace::resume(entry,true);}}

    #[cfg(feature = "snapshot")]
    if let Err(e)=snapshot::restore(vm,entry) {println!("snapshot: refused restore: {e}");halt(e);}
    arm_timer(vm);
    arch::set_cnthp_ctl_el2(1); #[cfg(feature = "ic7610-dual")] display::start();
    #[cfg(feature = "ic7610-dual")] display::resume_cpu();
    #[cfg(all(feature = "ic7610-dual", feature = "qemu", not(feature = "snapshot")))] arm_timer(vm);
    if cfg!(feature="ic7610-dual") {boottimes::mark(cardstore::boots::GUEST, now());}
    unsafe { enter_guest(entry, (*context::current().stack.get()).unwrap().top) }
}

#[cfg(feature = "dsp-c5517")]
fn dsp_health(vm: &Vm) {
    if let Some(error) = vm.board.parts.dsp.native_fault() {
        println!("icom-hv: C5517 stopped: {error:?}");
        println!("icom-hv: C5517 state={:?}", vm.board.parts.dsp.native_state());
        halt("C5517 backend failed; no frame-peer fallback");
    }
}

/// The radio's board as hv_main sets it up after building it, and as a
/// restart of the guest (fwup) sets it up again.
fn board_setup(vm: &mut Vm) {
    #[cfg(feature = "dsp-c5517")]
    { vm.board.parts.dsp.bind_native_clock(now); dsp_health(vm); }
    #[cfg(all(feature = "usb-audio", not(feature = "ic7610")))]
    unsafe { guest().usb_speaker.init(bcm2710_net::usb_audio::Fanout {
        #[cfg(all(feature = "ic7300", feature = "rsba1"))] hdmi: &RSBA1_SPEAKER,
        #[cfg(not(all(feature = "ic7300", feature = "rsba1")))] hdmi: speaker(),
    }) };
    vm.board.soc.clock = now;
    vm.board.soc.dev.openvg.clock = now;
    // A slice of drawing at EL2 no longer than a fifth of a UI tick
    // (250 us), so the guest takes its ticks on time while it draws. Not
    // with vg-reference, which is the model as it was.
    if !cfg!(feature = "vg-reference") {
        // With stolen time a slice takes no guest time, so the next is
        // asked for SLICE_NS after it in guest time without the slice's
        // own length added: the same half-and-half share of the wall.
        let slice_ns = if cfg!(feature = "stolen-time") { 0 } else { VG_SLICE_US * 1000 };
        vm.board.soc.dev.openvg.set_slice_time(vm.freq * VG_SLICE_US / 1_000_000, slice_ns);
    }
    vm.board.soc.dev.openvg.check = cfg!(feature = "vg-check");
    vm.board.soc.dev.openvg.reference = cfg!(feature = "vg-reference");
    if cfg!(feature = "vg-reference") {
        vm.board.soc.dev.openvg.set_batch(0);
    }
    // Route DSP speaker PCM to HDMI, USB and network sinks.
    // On the IC-9700 the FPGA drives it (radios/ic9700/src/audio.rs).
    // (The Pi 400 has no HDMI audio yet: its speaker is silent.)
    #[cfg(all(feature = "ic7300", not(feature = "pi400"), not(feature = "rsba1")))]
    vm.board.parts.dsp.audio.set_speaker(speaker());
    #[cfg(all(feature = "ic7300", feature = "rsba1"))]
    vm.board.parts.dsp.audio.set_speaker(&RSBA1_SPEAKER);
    #[cfg(all(feature = "ic7610", feature = "rsba1"))]
    if !vm.board.is_display() { vm.board.set_speaker(&RSBA1_SPEAKER); }
    #[cfg(all(feature = "ic7300", feature = "usb-audio"))]
    vm.board.parts.dsp.audio.set_speaker(unsafe { guest().usb_speaker.get() });
    #[cfg(all(feature = "ic9700", not(feature = "pi400")))]
    vm.board.parts.audio.set_speaker(speaker()); #[cfg(all(feature = "ic9700", feature = "usb-audio"))] vm.board.parts.audio.set_speaker(unsafe { guest().usb_speaker.get() });
    #[cfg(all(feature = "ic705", not(feature = "pi400")))]
    vm.board.set_speaker(speaker());
    // A separate core-0 -> core-3 SPSC consumer; never drains HDMI's ring.
    #[cfg(all(feature = "net", feature = "ic705"))] { bcm2710_net::links::AUDIO.configure(1); vm.board.set_stream({#[cfg(feature="pi400")] {&NETWORK_STREAM} #[cfg(not(feature="pi400"))] {&bcm2710_net::links::AUDIO}}); }
    #[cfg(all(feature = "net", feature = "ic7300"))]
    {
        bcm2710_net::links::AUDIO.configure(1);
        vm.board.parts.dsp.audio.set_stream({#[cfg(feature="pi400")] {&NETWORK_STREAM} #[cfg(not(feature="pi400"))] {&bcm2710_net::links::AUDIO}});
    }
    #[cfg(all(feature = "net", feature = "ic9700"))]
    {
        bcm2710_net::links::AUDIO.configure(2);
        #[cfg(not(feature = "ic9700-usb-codec"))]
        vm.board.parts.audio.set_stream({#[cfg(feature="pi400")] {&NETWORK_STREAM} #[cfg(not(feature="pi400"))] {&bcm2710_net::links::AUDIO}});
    }
    #[cfg(feature = "ic9700-usb-codec")]
    vm.board.parts.audio.usb.set_sink(&USB_CODEC_9700);
    #[cfg(all(feature = "ic705", feature = "usb-audio"))]
    vm.board.set_speaker(unsafe { guest().usb_speaker.get() });
    // `ft8tap`: the same SSIF0 RX L words, raw, out tcp 7306
    // (bcm2710_net::links::FT8TAP, drained by core 3's TapService) for a
    // decoder outside the guest to prove against (notes/ft8.md). Works on
    // either host: it is core 3's network, not HDMI audio.
    #[cfg(all(feature = "ic7300", feature = "ft8tap"))]
    vm.board.parts.dsp.audio.set_tap(&bcm2710_net::links::FT8TAP); #[cfg(feature = "ic7610-dual")] display::speaker_setup(vm);
}

#[cfg(all(any(feature = "ic7300", feature = "ic7610"), feature = "rsba1"))]
struct Rsba1Speaker;
#[cfg(all(any(feature = "ic7300", feature = "ic7610"), feature = "rsba1"))]
static RSBA1_SPEAKER: Rsba1Speaker = Rsba1Speaker;
#[cfg(all(any(feature = "ic7300", feature = "ic7610"), feature = "rsba1"))]
impl hv_core::pcm::PcmSink for Rsba1Speaker {
    fn push(&self, pcm: &[i16]) -> usize {
        #[cfg(not(feature = "pi400"))]
        speaker().push(pcm);
        bcm2710_net::rsba1::AUDIO_RX.push(pcm)
    }
}

/// The guest's EL1 as a Cortex-A9 leaves reset (see hv_main).
fn reset_cpu(vm: &mut Vm) {
    #[cfg(feature = "ic9700")]
    {
        vm.uncached.write_sctlr(0x00c5_0838);
        vm.hcr |= hcr::TPU;
        arch::set_hcr_el2(vm.hcr);
    }
    #[cfg(not(feature = "ic9700"))]
    let _ = vm;
    arch::set_sctlr_el1(0x00c5_0838);
    arch::set_tcr_el1(0);
    arch::set_ttbr0_el1(0);
    arch::set_ttbr1_el1(0);
    arch::set_vbar_el1(0);
    arch::set_cpacr_el1(0);
    arch::set_contextidr_el1(0);
    arch::set_dacr32_el2(0);
    arch::set_fpexc32_el2(0);
    arch::set_cntvoff_el2(0);
}

/// Exception kinds, as vectors.s numbers them.
mod kind {
    pub const GUEST_SYNC: u64 = 0;
    pub const GUEST_IRQ: u64 = 1;
    pub const GUEST_FIQ: u64 = 2;
    pub const GUEST_SERROR: u64 = 3;
    pub const EL2_SYNC: u64 = 4;
}

#[unsafe(no_mangle)]
extern "C" fn hv_trap(f: &mut Frame, k: u64) {
    #[cfg(feature = "ohs-store-log")]
    let _sub_link_span = ohs_store_log::Span::new();
    // qemu-dd: EL2 device work takes no radio time on the single-CPU
    // emulation clock; WFI and guest instructions still advance it.
    #[cfg(feature = "qemu-clock")]
    let _emulation = qemu_clock::Emulation::enter_from_vector();
    // Main's MMIO instruction must not consume the companion's reply
    // deadline while EL2 decodes/emulates it. WFI/idle time still passes.
    #[cfg(any(feature = "subcpu-real", feature = "frontcpu-real"))]
    let companion_clock = (k == kind::GUEST_SYNC && esr::data_abort(arch::esr_el2()).is_some())
        .then(subcpu_time::Scope::new);
    #[cfg(feature = "ic7300")] timing::classify(k);
    let _perf = PerfExit;
    hv_core::perf::trap(k, if k == kind::GUEST_SYNC { arch::esr_el2() } else { 0 });
    #[cfg(all(feature = "ic7610-dual", feature = "qemu", not(feature = "snapshot")))]
    if matches!(k, kind::GUEST_IRQ | kind::GUEST_FIQ) {
        unsafe { guest().vm.get() }.checkpoint.serviced();
    }
    #[cfg(feature = "ic7610-dual")] let _emulating = display::Emulation::enter();
    // A local GIC access touches neither CS2 nor a device deadline. The
    // shared clock's per-CPU quantum still bounds this interval; completing
    // the access renews only this CPU's grant. In particular
    // a deferred ISR can finish its GIC work without a rendezvous per MMIO.
    #[cfg(all(feature = "ic7610-dual", feature = "qemu", not(feature = "snapshot")))]
    if k == kind::GUEST_SYNC && !display::debugging() {
        let vm = unsafe { guest().vm.get() };
        if fast_gic(vm, f) {
            #[cfg(feature = "pidebug")]
            { debug::entered(f, k); debug::poll(vm, f, false); }
            return;
        }
    }
    let physical = None;
    #[cfg(feature="pidebug")] debug::entered(f,k); #[cfg(feature = "ic7610-dual")] if guest().id.0 == 1 { display::trap(f, k, physical); #[cfg(feature = "snapshot")] snapshot::peer_exit(f); return; }
    let vm = unsafe { guest().vm.get() }; #[cfg(feature = "test-handover-census")] handover_census::exit(vm, f);
    #[cfg(feature = "ic9700")]
    {
        let ticks = unsafe { (*context::current().timing.get()).guest };
        vm.uncached.sample(ticks, vm.freq, UNCACHED_K);
    }
    #[cfg(feature = "fast-check")]
    check_cpacr(vm);
    #[cfg(feature = "mmio-profile")]
    let t0 = now();
    // Observe before either short path. Restrict to valid stage-2 data
    // aborts from MAIN; no speculative effective-address reconstruction.
    #[cfg(feature = "mmio-census")]
    if k == kind::GUEST_SYNC && vm.phase == Phase::Main {
        if let Some(d) = esr::data_abort(arch::esr_el2()) {
            if d.isv && !d.s1ptw {
                if let Some(ipa) = abort_ipa(d.dfsc, false) {
                    census::observe(ipa, d.size, d.write, f.pc());
                }
            }
        }
    }
    if !cfg!(feature="pidebug") && k == kind::GUEST_SYNC && (fast_access(vm, f) || fast_gic(vm, f)) {
        #[cfg(feature = "mmio-profile")]
        prof::exit_done(esr::class(arch::esr_el2()) as usize, t0, now());
        #[cfg(any(feature = "subcpu-real", feature = "frontcpu-real"))]
        { drop(companion_clock); if steal(vm, 0) != 0 { arm_timer(vm); } }
        #[cfg(feature = "ic9700")]
        vm.uncached.resumed();
        return;
    }
    #[cfg(feature = "mmio-profile")]
    let tp = now();
    lr::observe(vm);
    #[cfg(feature = "mmio-profile")]
    prof::part(0, now() - tp);
    match k {
        kind::GUEST_SYNC => guest_sync(vm, f),
        kind::GUEST_IRQ | kind::GUEST_FIQ => {
            vm.stats.irqs += 1;
            let (what, raw) = physical.unwrap_or_else(irq::take);
            #[cfg(feature="pidebug")] debug::interrupt(12, f.pc(), raw as u32 & 1023, raw as u32);
            match what {
                irq::Irq::Timer => hv_core::perf::timer(),
                irq::Irq::Spurious => {}
                #[cfg(all(feature = "guest-ohs", feature = "qemu", feature = "net"))]
                irq::Irq::Other(crate::qemu_ohs::RF_IRQ) => {
                    service_ohs_irq(vm);
                },
                // Nothing to do here: every exit ends by servicing the
                // list registers (sync_irq), which is what it asks for.
                irq::Irq::Maintenance => vm.maintenance += 1,
                                                                                                               irq::Irq::Other(src) => {#[cfg(feature="pidebug")] debug::event(11,f.pc(),src,0,0);println!("icom-hv: IRQ that is not our timer (source {src:#x})");},
            }
            #[cfg(all(feature = "guest-ohs", feature = "qemu", feature = "net"))]
            let serial = matches!(what, irq::Irq::Other(crate::qemu_ohs::RF_IRQ));
            #[cfg(not(all(feature = "guest-ohs", feature = "qemu", feature = "net")))]
            let serial = false;
            if !serial { timer(vm, f); }
            irq::done(raw);
        }
        kind::GUEST_SERROR => {
            println!("icom-hv: SError from the guest, PC {:#010x} ESR {:#x}", f.pc(), arch::esr_el2());
            finish(vm, f, "guest SError");
        }
        kind::EL2_SYNC => {
            println!("icom-hv: fault in EL2: ESR {:#x} ELR {:#x} FAR {:#x}",
                     arch::esr_el2(), arch::elr_el2(), arch::far_el2());
            halt("hypervisor fault");
        }
        _ => {
            println!("icom-hv: unexpected exception kind {k}, ESR {:#x}", arch::esr_el2());
            halt("unexpected exception");
        }
    }
    // The guest's watchdog reset the chip during this trap: the radio
    // starts again in place (fwup), with a new frame.
    #[cfg(feature = "net")]
    fwup::take_restart(vm, f);
    // An access may have moved a device's deadline earlier (a timer
    // started): the EL2 timer must fire for it. Drawing in the access
    // (a tessellator kick, a slice) moves every deadline later.
    #[cfg(feature = "mmio-profile")]
    let tp = now();
    #[cfg(not(feature = "mmio-profile"))]
    if steal(vm, 0) != 0 || vm.board.next_event_ns().is_some_and(|ns| ns < vm.dev_ns) {
        arm_timer(vm);
    }
    // The same, each part timed.
    #[cfg(feature = "mmio-profile")]
    let tp = {
        let stolen = steal(vm, 0);
        let t1 = now();
        let sooner = vm.board.next_event_ns().is_some_and(|ns| ns < vm.dev_ns);
        let t2 = now();
        prof::part(1, t1 - tp);
        prof::part(3, t2 - t1);
        if stolen != 0 || sooner {
            arm_timer(vm);
            prof::part(4, now() - t2);
        }
        now()
    };
    lr::flush(vm);
    #[cfg(feature = "mmio-profile")]
    prof::part(2, now() - tp);

    #[cfg(feature="pidebug")] debug::poll(vm,f,false);
    #[cfg(feature="itrace")] if vm.phase != Phase::Bench {itrace::resume(f,false);}
    #[cfg(feature = "gdb")]
    gdb::exit(vm, f, matches!(k, kind::GUEST_IRQ | kind::GUEST_FIQ));
    #[cfg(feature = "observer-hv")]
    observer_hv::exit(vm, f, k == kind::GUEST_IRQ);
    #[cfg(feature = "observer-pi")]
    observer_pi::exit(vm, f, k == kind::GUEST_IRQ, now());
    #[cfg(feature="snapshot")] snapshot::exit(vm,f);
    #[cfg(feature = "mmio-profile")]
    prof::exit_done(if k == kind::GUEST_SYNC { esr::class(arch::esr_el2()) as usize } else { 64 }, t0, now());
    #[cfg(any(feature = "subcpu-real", feature = "frontcpu-real"))]
    { drop(companion_clock); if steal(vm, 0) != 0 { arm_timer(vm); } }
    #[cfg(all(feature = "guest-ohs", feature = "qemu"))]
    vm.ohs_checkpoint.resumed();
    #[cfg(feature = "ic9700")]
    vm.uncached.resumed();
}

/// How the guest's interrupts reach it, the one thing hv_trap does at the
/// start and the end of every exit for it.
///
/// With the Zero (and the Pi 400's `soft-vgic` build) the virtual GIC is
/// all model: every guest access to either GIC page traps, and the
/// guest's IRQ input is HCR_EL2.VI, set from the model after each exit.
///
/// With the Pi 400 the guest's CPU-interface page is the GIC-400's virtual
/// CPU interface (GICV) at stage 2, so its acknowledges, ends, masks and
/// priorities never trap; the distributor stays the model (the guest's IRQ
/// numbers are the RZ/A1H's), which hands its pending interrupts to the
/// hardware in list registers: observed at the start of an exit, made to
/// agree with the model at the end (hv_core::vgic's module docs). The
/// GICv1-on-GICv2 details are in notes/pi400.md.
#[cfg(all(feature = "pi400", not(feature = "soft-vgic")))]
mod lr {
    use super::*;

    fn lrs() -> &'static mut host::gic::ListRegs {
        unsafe { guest().lrs.get() }
    }

    /// The guest's CPU-interface page as GICV, read-write device memory.
    pub fn map(s2: &mut stage2::Tables) -> Result<(), &'static str> {
        let dev = Attr { mem: Mem::Device, write: true, no_exec: true };
        s2.map_page(rza1::map::GIC_CPU_BASE as u64, host::gic::GICV as u64, dev)
    }

    pub fn start(vm: &mut Vm) {
        unsafe { guest().lrs.init(host::gic::ListRegs::take()) };
        let n = hv_core::vgic::ListRegs::count(lrs());
        vm.board.soc.gic.use_list_regs(n);
        println!("icom-hv: virtual GIC: the distributor modelled, the CPU interface the GIC-400's GICV through {n} list registers");
    }

    pub fn observe(vm: &mut Vm) {
        let gic = &mut vm.board.soc.gic;
        gic.lr_observe(lrs());
        if !gic.has_acks() {
            return;
        }
        // The guest's acknowledges, which no longer trap, for the per-ID
        // and per-second counts note_ack keeps.
        let mut ids = [0u32; 32];
        let mut n = 0;
        gic.take_acks(|id| {
            ids[n % 32] = id;
            n += 1;
        });
        if n != 0 {
            let t = now();
            for &id in &ids[..n.min(32)] {
                note_ack(vm, id, t);
            }
        }
    }

    pub fn flush(vm: &mut Vm) -> bool {
        vm.board.soc.gic.lr_flush(lrs())
    }

    pub fn report(vm: &Vm) {
        #[cfg(feature = "ic7610-dual")]
        macro_rules! println { ($($a:tt)*) => { ic7610_diag::line(format_args!($($a)*)) }; }
        let (misr, elrsr, vmcr) = host::gic::Gich::status();
        let label = if guest().id.0 == 0 { "Main" } else { "SUB" };
        println!("icom-hv: {label} list registers: {} maintenance interrupts, {} fills with more pending than registers; GICH MISR {misr:#x} ELRSR {elrsr:#x} VMCR {vmcr:#x}",
                 vm.maintenance, vm.board.soc.gic.overflows);
        // The list registers at the stop: which interrupt is active and
        // which wait behind it is what tells a starved handler (the guest's
        // own priorities) from one the hypervisor never presented. Reads
        // only; GICV_IAR is never touched (Gich::diagnostic).
        {
            let [ctlr, pmr, bpr, rpr, hppir, hcr, apr] = host::gic::Gich::diagnostic();
            #[cfg(feature = "ic7610-dual")]
            println!("icom-hv: {label} GICV core {} CTLR {ctlr:#x} PMR {pmr:#x} BPR {bpr:#x} RPR {rpr:#x} HPPIR {hppir} GICH HCR {hcr:#x} APR {apr:#x}", ic7610_diag::core_id());
            #[cfg(not(feature = "ic7610-dual"))]
            println!("icom-hv: {label} GICV CTLR {ctlr:#x} PMR {pmr:#x} BPR {bpr:#x} RPR {rpr:#x} HPPIR {hppir} GICH HCR {hcr:#x} APR {apr:#x}");
            for n in 0..hv_core::vgic::ListRegs::count(lrs()) {
                let raw = host::gic::Gich::lr(n);
                let (id, prio, pending, active) = host::gic::gich::decode(raw);
                println!("icom-hv: {label} LR{n} raw {raw:#010x} id {id} priority {prio:#x} pending {pending} active {active}");
            }
        }
    }
}

#[cfg(not(all(feature = "pi400", not(feature = "soft-vgic"))))]
mod lr {
    use super::*;

    pub fn map(_: &mut stage2::Tables) -> Result<(), &'static str> {
        Ok(())
    }

    pub fn start(_: &mut Vm) {}

    pub fn observe(_: &mut Vm) {}

    /// HCR_EL2.VI from the model; whether it is up.
    pub fn flush(vm: &mut Vm) -> bool {
        sync_vi(vm);
        vm.board.irq_line()
    }

    pub fn report(_: &Vm) {}
}

/// `fast-check`: each access the vector logged since the last call, run
/// through `cpacr_access` (the full exit's own code for CPACR) from the
/// same inputs and compared with what the vector did. Accesses that fell
/// out of the 16-entry log before an exit came to check them are counted
/// as unchecked. The vector takes the full path when that log is full,
/// so a burst of CPACR-only traps cannot overwrite unverified answers.
#[cfg(feature = "fast-check")]
fn check_cpacr(vm: &mut Vm) {
    let n = unsafe { core::ptr::read_volatile(&raw const (*context::current().fast.get()).cpacr) };
    let from = vm.cpacr_checked.max(n.saturating_sub(16));
    vm.cpacr_check.2 += from - vm.cpacr_checked;
    for i in from..n {
        let [esr, spsr, elr0, elr1, rt0, rt1, cpacr0, cpacr1] = unsafe { core::ptr::read_volatile(&raw const (*context::current().fast.get()).log[(i % 16) as usize]) };
        let Trap::Cp15(c) = esr::decode(esr) else {
            vm.cpacr_check.1 += 1;
            continue;
        };
        let mut fr = Frame::default();
        (fr.elr, fr.spsr) = (elr0, spsr);
        fr.set_reg(c.rt, rt0 as u32);
        let write = cpacr_access(&mut fr, &c, esr::il32(esr), cpacr0);
        let want = (fr.elr, fr.x[c.rt as usize], write.unwrap_or(cpacr0));
        vm.cpacr_check.0 += 1;
        if want != (elr1, rt1, cpacr1) {
            vm.cpacr_check.1 += 1;
            if vm.cpacr_check.1 <= 8 {
                println!("icom-hv: fast-check MISMATCH: CPACR ESR {esr:#x}: vector ELR {elr1:#x} Rt {rt1:#x} CPACR {cpacr1:#x}, full exit {:#x} {:#x} {:#x}",
                         want.0, want.1, want.2);
            }
        }
    }
    vm.cpacr_checked = n;
    unsafe { core::ptr::write_volatile(context::current().cpacr_checked.get(), n) };
}

/// A trapped CPACR access as the full exit carries it out, on `f` with
/// CPACR at `cpacr`: the value to write to CPACR, if any. Shared with
/// `check_cpacr`, which holds the vector's answers against it.
fn cpacr_access(f: &mut Frame, c: &esr::Cp32, il32: bool, cpacr: u64) -> Option<u64> {
    let mut write = None;
    if cond::trapped_passes(c.cv, c.cond, f.spsr) {
        if c.read {
            // The AArch64 view has one FPEN field where AArch32
            // shows cp10 and cp11 (which must be equal): cp11
            // read back as cp10, as the AArch32 view would.
            let v = cpacr as u32;
            f.set_reg(c.rt, v | (v >> 20 & 3) << 22);
        } else {
            write = Some(f.reg(c.rt) as u64);
        }
    }
    f.skip(il32);
    write
}

/// Every trap so far: the counts hv_trap keeps plus the vector's own.
fn trap_total(vm: &Vm) -> u64 {
    vm.stats.total() + unsafe { core::ptr::read_volatile(&raw const (*context::current().fast.get()).cpacr) }
}

/// A trapped load or store the board answers on its short path
/// (`Board::fast_access`: the IC-9700's bit-banged EEPROM reads, millions
/// of GPIO accesses at boot), taken before anything else in the trap. It
/// returns straight to the guest: the board answers only accesses that can
/// move no device deadline and no interrupt, so hv_trap's re-arming and
/// sync_vi would change nothing, and none of `mmio`'s bookkeeping (the
/// first GIC or timer access, per-device times) concerns such an access.
/// One in 64 is timed, for the report. False, with nothing done, for every
/// other trap.
#[inline(always)]
fn fast_access(vm: &mut Vm, f: &mut Frame) -> bool {
    if cfg!(all(feature = "guest-ohs", feature = "qemu")) { return false; }
    // A wire callback on the fast path precedes the store ordinal. Use
    // ordinary bus_write during capture so the ordering is unambiguous.
    #[cfg(feature = "tx-trace")]
    if modechange_trace::enabled() { return false; }
    if !radio::board::Board::FAST_ACCESS {
        return false;
    }
    let esr = arch::esr_el2();
    let Some(d) = esr::data_abort(esr) else { return false };
    if vm.phase != Phase::Main || !d.isv || d.s1ptw || !esr::hpfar_valid(d.dfsc, false) {
        return false;
    }
    let ipa = esr::fault_ipa(arch::hpfar_el2(), arch::far_el2()) as u32;
    if !radio::board::Board::fast_candidate(ipa) {
        return false;
    }
    let t = now();
    let v = if d.write { store_value(f.reg(d.srt), d.size) } else { 0 };
    #[cfg(feature = "observer-hv")]
    if d.write { observer_hv::mmio(vm, f.pc(), ipa, d.size, v, true); }
    #[cfg(feature = "observer-hv")]
    if !d.write && observer_hv::read_override(vm, ipa).is_some() { return false; }
    #[cfg(feature = "ic9700-modechange-trace")]
    modechange_trace::context(guest_ns(vm, t));
    #[cfg(feature = "ic9700-stockdiff")]
    stockdiff::context(guest_ns(vm, t));
    #[cfg(feature = "test-txcheck")]
    txcheck::context(guest_ns(vm, t));
    let Some(r) = vm.board.fast_access(guest_ns(vm, t), ipa, d.write, v) else { return false };
    #[cfg(feature = "ic9700-stockdiff")]
    stockdiff::access(guest_ns(vm, t), f.pc(), ipa, d.size, d.write, if d.write { v } else { r });
    #[cfg(feature = "ic9700-modechange-trace")]
    if d.write { modechange_trace::write(guest_ns(vm, t), f.pc(), ipa, d.size, v); }
    #[cfg(feature = "tx-path")]
    if d.write { radio::tx_path::store(ipa, d.size, v, guest_ns(vm, t)); }
    #[cfg(feature = "test-wdt-recovery")]
    if d.write { wdt_recovery::write(guest_ns(vm, t), f.pc(), ipa, d.size, v); }
    #[cfg(feature = "dstargate")]
    if d.write { dstargate::write(guest_ns(vm, t), f.pc(), ipa, d.size, v); }
    #[cfg(feature = "ohs-store-log")]
    if d.write { ohs_store_log::write(guest_ns(vm, t), f.pc(), ipa, d.size, v); }
    #[cfg(feature = "test-ic9700-bandtrace")]
    if d.write { bandtrace::write(guest_ns(vm, t), f.pc(), ipa, d.size, v); }
    #[cfg(feature = "test-txcheck")]
    txcheck::access(guest_ns(vm, t), f.pc(), ipa, d.size, if d.write {v} else {r}, d.write);
    if !d.write {
        f.set_reg(d.srt, load_value(r, d.size, d.sign_extend));
    }
    f.skip(esr::il32(esr));
    vm.stats.count(esr::class(esr));
    hv_core::perf::mmio(if ipa & !0xfff == rza1::map::GPIO_BASE { "gpio" } else { "usb0" }, 0);
    vm.fast_n += 1;
    if vm.fast_n & 63 == 0 {
        vm.fast_ticks += now() - t;
    }
    #[cfg(feature = "mmio-profile")]
    prof::access(ipa, d.write, true, t, now());
    true
}

/// A load or store to either GIC page, answered without the rest of an
/// exit (unless `slow-mmio`): the GIC is a third of the Zero's IC-7300
/// traps (its CPU interface's PMR, IAR, EOIR and HPPIR, and the
/// distributor's enables and SGIR), and an exit spends as long again on
/// its decode and epilogue as on the access (notes/fastpath.md).
///
/// It does what the ordinary path does for such an access - the list
/// registers observed first, the access through the same `Soc::gic_read`
/// or `gic_write`, the trap counted, an acknowledge or EOI noted for the
/// tick counts, the time charged as MMIO, the instruction stepped over,
/// the IRQ line or list registers brought up to date last - and leaves
/// out only what cannot apply to it:
/// - the device deadline check and `steal`: nothing a GIC access does
///   moves a deadline or draws, and every path that does ends by
///   re-arming the timer, so the check would find nothing to do;
/// - `note_landmarks`: it is not taken before the first GIC access has
///   been noted, and GIC addresses are no timer's;
/// - the per-access `account` (a search of the device table), whose
///   counts it keeps by page for the report instead;

///   that the next ordinary exit or timer tick serves; it is not taken
///   while single-stepping (SPSR.SS), so a step still stops where it
///   would.
/// `fast-check` proves the first point on the board, access by access.
#[inline(always)]
fn fast_gic(vm: &mut Vm, f: &mut Frame) -> bool {
    if cfg!(all(feature = "guest-ohs", feature = "qemu")) { return false; }
    if cfg!(feature = "slow-mmio") {
        return false;
    }
    let esr = arch::esr_el2();
    let Some(d) = esr::data_abort(esr) else { return false };
    if vm.phase != Phase::Main || !d.isv || d.s1ptw || !esr::hpfar_valid(d.dfsc, false) || f.spsr & SPSR_SS != 0 {
        return false;
    }
    let ipa = esr::fault_ipa(arch::hpfar_el2(), arch::far_el2()) as u32;
    let page = ipa.wrapping_sub(rza1::map::GIC_DIST_BASE) / rza1::map::GIC_PAGE;
    if page > 1 || vm.first_gic.is_none() {
        return false;
    }
    let t = now();
    lr::observe(vm);
    vm.stats.count(esr::class(esr));
    // With `fast-check`, one access in CHECK_EVERY (`check::sample`) is
    // carried out both ways and compared; the ordinary way then does the
    // noting of acknowledges and EOIs as well.
    #[cfg(feature = "fast-check")]
    let (before, checked) = (check::before(vm), check::sample(vm));
    #[cfg(not(feature = "fast-check"))]
    let checked = false;
    if d.write {
        let v = store_value(f.reg(d.srt), d.size);
        #[cfg(feature = "fast-check")]
        if checked {
            check::write(vm, f.pc(), ipa, d.size, v, t);
        }
        if !checked {
            #[cfg(feature = "ic9700-modechange-trace")]
            modechange_trace::write(guest_ns(vm, t), f.pc(), ipa, d.size, v);
            #[cfg(feature = "test-ic9700-bandtrace")]
            bandtrace::write(guest_ns(vm, t), f.pc(), ipa, d.size, v);
            #[cfg(feature = "pidebug")]
            debug::mmio(f.pc(), ipa, v, d.size, true);
            rza1::Soc::gic_write(&mut vm.board.soc.gic, ipa, d.size, v);
            if ipa == rza1::map::GIC_CPU_BASE + hv_core::vgic::reg::ICCEOIR {
                vm.recent[vm.n_recent % 64] = ((v & 0x3ff) | EOI_MARK, t);
                vm.n_recent += 1;
            }
        }
    } else {
        #[cfg(feature = "fast-check")]
        let v = if checked { check::read(vm, f.pc(), ipa, d.size, t) } else { u32::MAX };
        #[cfg(not(feature = "fast-check"))]
        let v = u32::MAX;
        let v = if checked {
            v
        } else {
            let v = rza1::Soc::gic_read(&mut vm.board.soc.gic, ipa, d.size).map_or(0, |r| r.0);
            #[cfg(feature = "pidebug")]
            debug::mmio(f.pc(), ipa, v, d.size, false);
            if ipa == rza1::map::GIC_CPU_BASE + hv_core::vgic::reg::ICCIAR {
                note_ack(vm, v, t);
            }
            v
        };
        f.set_reg(d.srt, load_value(v, d.size, d.sign_extend));
    }
    #[cfg(feature = "fast-check")]
    check::after(vm, before);
    f.skip(esr::il32(esr));
    let end = now();
    let dt = end - t;
    vm.mmio_n += 1;
    vm.mmio_ticks += dt;
    hv_core::perf::mmio(if page == 0 { "gic-dist" } else { "gic-cpu" }, dt);
    let g = &mut vm.fast_gic[page as usize];
    g.0 += 1;
    g.1 += dt;
    if let Some(e) = vm.el2_per_s.get_mut(((t - vm.t_main) / vm.freq) as usize) {
        e.0 += 1;
        e.1 += dt as u32;
    }
    #[cfg(feature = "mmio-profile")]
    prof::access(ipa, d.write, true, t, end);
    lr::flush(vm);
    true
}

/// SPSR_EL2.SS: a software step is armed for the instruction ERET returns

const SPSR_SS: u64 = 1 << 21;

/// `fast-check`: every access `fast_gic` takes is checked for the two
/// things the short path skips - that no device deadline moved and no
/// drawing happened - and one in CHECK_EVERY is carried out twice, the
/// ordinary way (`Board::read`/`write`, everything the board does for
/// any access) on the real board and the short way (`Soc::gic_read`/
/// `write`) on a copy of the GIC taken just before, and the two compared:
/// the value read and the whole GIC afterwards. A mismatch is counted and
/// its first few printed; the report gives the totals. Slower than either
/// path alone; never in a timed run.
#[cfg(feature = "fast-check")]
mod check {
    use super::*;
    use hv_core::vgic::Gic;

    pub struct Before {
        next: Option<u64>,
        spent: u64,
    }

    fn shadow(vm: &Vm) -> &'static mut Gic {
        let s = unsafe { &mut *guest().gic_shadow.0.get() };
        s.write(vm.board.soc.gic.clone());
        unsafe { s.assume_init_mut() }
    }

    /// One access in this many is run both ways: every one was tried
    /// first, and the copy and comparison of the whole GIC (some 12 us on
    /// the Zero) at 120,000 accesses a second left the IC-7300 no time to
    /// boot, so nothing it checked was the radio's normal running. The
    /// deadline and drawing checks (`before`/`after`) stay on every one.
    const CHECK_EVERY: u64 = 16;

    /// Whether this access is one of the sampled: every CHECK_EVERY-th on
    /// average, at a varying stride so that no register's turn is locked
    /// to a pattern in the guest's.
    pub fn sample(vm: &mut Vm) -> bool {
        vm.check_rng = vm.check_rng.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        vm.check.2 += 1;
        (vm.check_rng >> 33) % CHECK_EVERY == 0
    }

    pub fn before(vm: &mut Vm) -> Before {
        Before { next: vm.board.next_event_ns(), spent: vm.board.soc.dev.openvg.spent }
    }

    fn mismatch(vm: &mut Vm, what: core::fmt::Arguments) {
        vm.check.1 += 1;
        if vm.check.1 <= 8 {
            println!("icom-hv: fast-check MISMATCH: {what}");
        }
    }

    pub fn read(vm: &mut Vm, pc: u32, ipa: u32, size: u8, t: u64) -> u32 {
        let g = shadow(vm);
        let fast = rza1::Soc::gic_read(g, ipa, size).map_or(0, |r| r.0);
        let slow = bus_read(vm, pc, ipa, size, t);
        vm.check.0 += 1;
        let same = *g == vm.board.soc.gic;
        if fast != slow || !same {
            mismatch(vm, format_args!("R {ipa:08x} ({size}) short {fast:#x} ordinary {slow:#x}, GIC {}", if same { "same" } else { "differs" }));
        }
        slow
    }

    pub fn write(vm: &mut Vm, pc: u32, ipa: u32, size: u8, v: u32, t: u64) {
        let g = shadow(vm);
        rza1::Soc::gic_write(g, ipa, size, v);
        bus_write(vm, pc, ipa, size, v, t);
        vm.check.0 += 1;
        if *g != vm.board.soc.gic {
            mismatch(vm, format_args!("W {ipa:08x} = {v:#x} ({size}): the GIC differs"));
        }
    }

    pub fn after(vm: &mut Vm, b: Before) {
        let next = vm.board.next_event_ns();
        if next != b.next || next.is_some_and(|ns| ns < vm.dev_ns) || vm.board.soc.dev.openvg.spent != b.spent {
            let armed = vm.dev_ns;
            mismatch(vm, format_args!("a deadline or OpenVG moved: next {:?} -> {next:?}, armed for {armed}", b.next));
        }
    }
}

/// A store's register as the device sees it: the low `size` bytes.
fn store_value(v: u32, size: u8) -> u32 {
    if size < 4 { v & ((1u32 << (size * 8)) - 1) } else { v }
}

/// A device's answer as the load puts it in its register.
fn load_value(v: u32, size: u8, sext: bool) -> u32 {
    if sext && size < 4 {
        let sh = 32 - 8 * size as u32;
        (((v << sh) as i32) >> sh) as u32
    } else {
        v
    }
}

/// HCR_EL2.VI, the guest's IRQ input, from the virtual GIC's output. The
/// CPU holds a virtual IRQ until the guest unmasks it, so this only has to
/// be right at each return to the guest.
#[cfg_attr(all(feature = "pi400", not(feature = "soft-vgic")), allow(dead_code))]
fn sync_vi(vm: &mut Vm) {
    if vm.board.irq_line() { vm.board.soc.gic.perf_inject_soft(); }
    let want = if vm.board.irq_line() { vm.hcr | hcr::VI } else { vm.hcr & !hcr::VI };
    if want != vm.hcr {
        vm.hcr = want;
        arch::set_hcr_el2(want);
    }
}

fn guest_sync(vm: &mut Vm, f: &mut Frame) {
    let esr = arch::esr_el2();
    #[cfg(feature="crash-selftest")] if debug::selftest_hvc(vm,f,esr) { return; }
    #[cfg(feature="itrace")] if itrace::exception(f,esr){return;}
    #[cfg(feature="pidebug")] if debug::exception(vm,f,esr){return;}
    #[cfg(feature = "test-ramwatch")] if ramwatch::exception(vm, f, esr) { return; }
    if vm.phase == Phase::Bench {
        trap_bench(vm, f, esr);
        return;
    }
    vm.stats.count(esr::class(esr));
    let il = esr::il32(esr);
    match esr::decode(esr) {
        Trap::DataAbort(d) => {
            let Some(ipa) = abort_ipa(d.dfsc, d.s1ptw) else {
                println!("icom-hv: data abort with no IPA (FAR {:#x}, ESR {esr:#x})", arch::far_el2());
                finish(vm, f, "unresolvable data abort");
            };
            // A store to a page the guest has run code from, while its
            // instruction cache is off (fetchcoh): writable again, and
            // fetches from it fault until hv has published it.
            #[cfg(feature = "ic9700")]
            if d.write && d.dfsc & 0x3c == 0x0c {
                // When the storing instruction lives in the very page it
                // writes, flipping that page writable and retrying would
                // re-fetch the instruction from a now-no-execute page, fault,
                // flip it back, and fault the store again: a two-fault
                // livelock that only the watchdog ends (seen as a store
                // parked on its own PC). Silicon with the I-cache off just
                // performs the store, so emulate it here with the page left
                // executed - guest_ram().write republishes the bytes to
                // instruction fetches (dc cvau/ic ivau, the DMA path) - and
                // step over the instruction. Must precede write_fault, which
                // would flip the page.
                if hv_core::fetchcoh::PAGES.executed(ipa)
                    && guest_ipa(f.pc()).map(|p| p & !0xfff) == Some(ipa & !0xfff) {
                    hv_core::fetchcoh::PAGES.self_page_stores.fetch_add(1, core::sync::atomic::Ordering::Relaxed);
                    emulate(vm, f, esr);
                    return;
                }
                if let Some(page) = hv_core::fetchcoh::PAGES.write_fault(ipa) {
                    fetch_page(page, false);
                    return; // retry the store
                }
            }
            // QEMU 10 raspi4b reports an unbanked SRT for AArch32 LR
            // stores (the firmware-free RX fixture programs DMARS with
            // LR_svc). Decode the instruction in this QEMU guest profile;
            // Frame's instruction register view handles all banks. Ordinary
            // Thumb-1 single transfers have a valid syndrome and are not
            // part of the fallback decoder; keep using that syndrome.
            if !d.isv || (cfg!(all(feature = "guest-ohs", feature = "qemu"))
                && matches!(d.srt, 13 | 14)) {
                emulate(vm, f, esr);
                return;
            }
            mmio(vm, f, ipa, d.size, d.write, d.srt, d.sign_extend);
            if let Some((_, write)) = vm.ext_abort.take() {
                // DFAR is the virtual address, FAR_EL2 for this trap.
                external_abort(vm, f, extabort::Kind::Data { write }, arch::far_el2() as u32);
                return; // the access never completed: no skip
            }
            f.skip(il);
        }
        Trap::InstrAbort { ifsc } => {
            let Some(ipa) = abort_ipa(ifsc, esr & (1 << 7) != 0) else {
                println!("icom-hv: instruction abort with no IPA (FAR {:#x}, ESR {esr:#x})", arch::far_el2());
                finish(vm, f, "unresolvable instruction abort");
            };
            if vm.phase == Phase::Base && ipa & !0xfff == radio::MAIN_ENTRY & !0xfff {
                milestone(vm, f);
                // Retry the same fetch, now allowed.
                return;
            }
            // A fetch from a page written since it was last published,
            // while the guest's instruction cache is off (fetchcoh).
            #[cfg(feature = "ic9700")]
            if let Some(page) = hv_core::fetchcoh::PAGES.exec_fault(ipa) {
                #[cfg(feature = "test-v1")] v1check::exec_fault(vm, f, page);
                fetch_page(page, true);
                return; // retry the fetch
            }
            if !vm.ram_code && ipa.wrapping_sub(rza1::map::RAM_BASE) < radio::SOC.ram_size {
                ram_code(vm);
                return;
            }
            // A fetch from a reserved address is a prefetch abort on
            // silicon (DECERR, Table 5.5). Anywhere else unmapped is real
            // hardware hv has no contents for (CS0, the mirrors, the boot
            // ROM: fidelity review 2.5) and the run still stops: silicon
            // would execute something there that hv cannot reproduce.
            if INJECT_EXT_ABORT && rza1::map::area(ipa) == rza1::map::Area::Reserved {
                external_abort(vm, f, extabort::Kind::Prefetch, f.pc());
                return;
            }
            println!("icom-hv: instruction abort at {ipa:#010x} (IFSC {ifsc:#x}), PC {:#010x} ({:?})", f.pc(), rza1::map::area(ipa));
            finish(vm, f, "guest fetched from unmapped memory");
        }
        #[cfg(feature = "ic9700")]
        Trap::Cp15(c) if (c.opc1, c.crn, c.crm, c.opc2) == (0, 1, 0, 0) => {
            if let Some(write) = vm.uncached.access_sctlr(f, &c, il) {
                if write.publish_code {
                    publish_guest_code();
                }
                arch::set_sctlr_el1(write.value);
                vm.hcr = if hv_core::uncached::UncachedCost::caches_off(write.value) {
                    vm.hcr | hcr::TPU
                } else { vm.hcr & !hcr::TPU };
                arch::set_hcr_el2(vm.hcr);
                arch::isb();
                fetch_policy(vm, false);
            }
            arm_timer(vm);
        }
        #[cfg(feature = "ic9700")]
        Trap::Cp15(c) if hv_core::uncached::CacheMaintenance::decode(&c).is_some() => {
            if cond::trapped_passes(c.cv, c.cond, f.spsr) {
                use hv_core::uncached::CacheMaintenance as Maintenance;
                let op = Maintenance::decode(&c).unwrap();
                if op == Maintenance::InstructionAll {
                    publish_guest_code();
                } else {
                    // AT changes PAR_EL1; preserve the guest's value.
                    let par = arch::par_el1();
                    let ipa = guest_ipa(f.reg(c.rt));
                    arch::set_par_el1(par);
                    let pa = ipa.and_then(|ipa| guest().memory.pa(ipa, 1, false).ok());
                    let Some(pa) = pa else {
                        finish(vm, f, "cache maintenance outside guest memory");
                    };
                    arch::dc_civac_range(pa, 1);
                    if op == Maintenance::InstructionLine { arch::ic_iallu(); }
                }
            }
            f.skip(il);
            arm_timer(vm);
        }
        Trap::Cp15(c) if (c.opc1, c.crn, c.crm, c.opc2) == (0, 1, 0, 2) => {
            // CPACR (TCPAC: why, at the CPTR_EL2 set-up): the real
            // register, written here so that the ERET synchronises it.
            // Usually answered in the vector instead (vectors.s, `sync32`);
            // this is the rest, and all of them with `slow-cpacr`.
            if let Some(v) = cpacr_access(f, &c, il, arch::cpacr_el1()) {
                arch::set_cpacr_el1(v);
            }
        }
        Trap::Cp15(c) => {
            if cond::trapped_passes(c.cv, c.cond, f.spsr) {
                // PMCCNTR is derived from the guest's own clock, the same
                // one its OSTM channels run on, not the host's: a guest
                // paused at a breakpoint or behind on stolen time must see
                // its cycle counter paused with it.
                let ns = guest_ns(vm, now());
                let (o, v) = vm.cp15.access(&c, f.reg(c.rt), ns);
                if o == Outcome::Unknown {
                    println!("icom-hv: CP15 {} p15, {}, r{}, c{}, c{}, {} at {:#010x}: unknown, {}",
                             if c.read { "MRC" } else { "MCR" }, c.opc1, c.rt, c.crn, c.crm, c.opc2, f.pc(),
                             if c.read { "reads 0" } else { "ignored" });
                }
                if c.read {
                    if c.rt == 15 {
                        // MRC to APSR_nzcv: the flags take bits 31:28.
                        f.spsr = (f.spsr & !0xf000_0000) | (v as u64 & 0xf000_0000);
                    } else {
                        f.set_reg(c.rt, v);
                    }
                }
            }
            f.skip(il);
        }
        Trap::FpId(c) => {
            let (o, v) = vm.cp15.fp_id(&c);
            if o == Outcome::Unknown {
                println!("icom-hv: VMRS of FP register {} at {:#010x}: unknown, reads 0", c.crn, f.pc());
            }
            f.set_reg(c.rt, v);
            f.skip(il);
        }
        Trap::Cp15Wide(c) | Trap::Cp14Wide(c) => {
            println!("icom-hv: MCRR/MRRC opc1 {} c{} at {:#010x} (EC {:#x}): not emulated, reads 0",
                     c.opc1, c.crm, f.pc(), esr::class(esr));
            if c.read {
                f.set_reg(c.rt, 0);
                f.set_reg(c.rt2, 0);
            }
            f.skip(il);
        }
        Trap::Cp14(c) => {
            println!("icom-hv: CP14 {} {}, c{}, c{}, {} at {:#010x}: debug, not emulated",
                     if c.read { "MRC" } else { "MCR" }, c.opc1, c.crn, c.crm, c.opc2, f.pc());
            if c.read {
                f.set_reg(c.rt, 0);
            }
            f.skip(il);
        }
        Trap::Wfi | Trap::Wfe => {
            f.skip(il);
            // The A9's cycle counter stops while the core sleeps.
            let t = guest_ns(vm, now());
            vm.cp15.pmu_sleep(t);
            idle(vm, f);
            let t = guest_ns(vm, now());
            vm.cp15.pmu_wake(t);
        }


        #[cfg(feature = "gdb")]
        Trap::Breakpoint | Trap::Other(esr::ec::STEP_LOW | esr::ec::WATCH_LOW | esr::ec::BKPT32) if gdb::attached() => {
            gdb::debug_exception(f, esr)
        }
        Trap::Breakpoint => probe_hit(vm, f),
        Trap::Smc => {
            println!("icom-hv: SMC at {:#010x}: no secure monitor, skipped", f.pc());
            f.skip(il);
        }
        // HVC's preferred return is already the next instruction.
        Trap::Hvc(imm) => {
            #[cfg(feature = "observer-hv")]
            if observer_hv::hvc(vm, f, imm) { return; }
            #[cfg(feature = "observer-pi")]
            if observer_pi::hvc(vm, f, imm, now()) { return; }
            println!("icom-hv: HVC #{imm} at {:#010x}, ignored", f.pc())
        }
        Trap::Other(ec) => {
            println!("icom-hv: unhandled trap EC {ec:#x} ESR {esr:#x} at PC {:#010x} CPSR {:#x}", f.pc(), f.spsr);
            finish(vm, f, "unhandled trap");
        }
    }
}

/// The IPA of a stage-2 abort: from HPFAR_EL2 where it is valid, else by
/// translating FAR_EL2 through the guest's stage 1 (FAR itself when the
/// guest's MMU is off).
fn abort_ipa(fsc: u8, s1ptw: bool) -> Option<u32> {
    let far = arch::far_el2();
    if esr::hpfar_valid(fsc, s1ptw) {
        return Some(esr::fault_ipa(arch::hpfar_el2(), far) as u32);
    }
    if arch::sctlr_el1() & 1 == 0 {
        return Some(far as u32);
    }
    // AT changes PAR_EL1, which is the guest's register: a stage-2
    // permission fault (no HPFAR) with its MMU on must not clobber it.
    let par = arch::par_el1();
    let ipa = arch::guest_va_to_ipa(far as u32).map(|ipa| ipa as u32);
    arch::set_par_el1(par);
    ipa
}

/// One trapped load or store to an unmapped guest address.
fn mmio(vm: &mut Vm, f: &mut Frame, ipa: u32, size: u8, write: bool, rt: u8, sext: bool) {
    let t = now();
    if vm.phase == Phase::Base {
        vm.t_last_mmio = t;
    }
    note_landmarks(vm, f, ipa, t);
    #[cfg(feature = "test-vgcap")] vgcap::frame(f.reg(vcpu::x_index(f.spsr, 14) as u8), f.spsr as u32);
    mmio_access(vm, f, ipa, size, write, rt, sext, t);
    if vm.phase == Phase::Main {
        let dt = now() - t;
        vm.mmio_n += 1;
        vm.mmio_ticks += dt;
        #[cfg(feature = "mmio-profile")]
        prof::access(ipa, write, false, t, t + dt);
        let sec = ((t - vm.t_main) / vm.freq) as usize;
        if let Some(e) = vm.el2_per_s.get_mut(sec) {
            e.0 += 1;
            e.1 += dt as u32;
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn mmio_access(vm: &mut Vm, f: &mut Frame, ipa: u32, size: u8, write: bool, rt: u8, sext: bool, t: u64) {
    if write {
        #[cfg(feature = "test-dma4-rearm")] dma4_rearm::frame(f, ipa);
        bus_write(vm, f.pc(), ipa, size, store_value(f.reg(rt), size), t);
        #[cfg(feature = "test-f9aleave")] f9aleave::after_write(vm, f, ipa, size, store_value(f.reg(rt), size));
        #[cfg(feature = "test-giccsnap")] giccsnap::after_write(vm, f);
        #[cfg(feature = "test-scif4-latched-err")] scif_latched_err::after_write(vm, f, ipa, size, store_value(f.reg(rt), size));
    } else {
        let v = bus_read(vm, f.pc(), ipa, size, t);
        // An aborted load leaves its register alone.
        if vm.ext_abort.is_none() {
            f.set_reg(rt, load_value(v, size, sext));
        }
    }
}

/// One device read: the SoC's answer, or 0 and a log line.
fn bus_read(vm: &mut Vm, pc: u32, ipa: u32, size: u8, t: u64) -> u32 {
    #[cfg(any(feature = "subcpu-real", feature = "frontcpu-real"))]
    let _companion_clock = subcpu_time::Scope::new();
    #[cfg(feature = "observer-hv")]
    if let Some(v) = observer_hv::read_override(vm, ipa) { return v; }
    let ctx = Ctx { now_ns: guest_ns(vm, t) };
    #[cfg(feature = "ic9700-stockdiff")]
    stockdiff::context(ctx.now_ns);
    #[cfg(feature = "ic9700-modechange-trace")]
    modechange_trace::context(ctx.now_ns);
    #[cfg(feature = "ic9700")]
    vm.board.tx_context(pc, ctx.now_ns);
    #[cfg(all(feature = "ic9700", feature = "stolen-time"))]
    let rx_start = if ipa == 0x0800_0004 { now() } else { 0 };
    #[cfg(feature = "test-wdt-recovery")] wdt_recovery::context(ctx.now_ns, pc);
    #[cfg(feature = "test-txcheck")] txcheck::context(ctx.now_ns);
    let r = vm.board.read(&ctx, ipa, size, &mut guest_ram());
    #[cfg(feature = "test-txcheck")] txcheck::access(ctx.now_ns, pc, ipa, size, r.map_or(0, |x| x.0), false);
    #[cfg(feature = "test-periph-window")] periph_window::access(ctx.now_ns, pc, ipa, size, r.map_or(0, |x| x.0), false);
    #[cfg(feature = "test-regcat")] regcat::read(ctx.now_ns, pc, ipa, size, r.map_or(0, |x| x.0));
    #[cfg(feature = "test-pirtrace")] pirtrace::access(ctx.now_ns, pc, ipa, r.map_or(0, |x| x.0), false);
    #[cfg(feature = "test-vgcap")] vgcap::read(ctx.now_ns, pc, ipa, size, r.map_or(0, |x| x.0));
    #[cfg(feature = "test-dsplink-trace")] if let Some((v, _)) = r { dsplink_trace::read(ctx.now_ns, pc, ipa, size, v); }
    #[cfg(feature = "tx-trace")]
    if modechange_trace::enabled() && ((0x04000738..0x04000800).contains(&ipa)
        || (0x08000000..0x08000010).contains(&ipa)) {
        let mut row = [0; 13];
        row[..4].copy_from_slice(&ipa.to_le_bytes()); row[4] = size;
        row[5..9].copy_from_slice(&r.map_or(0, |r| r.0).to_le_bytes());
        row[9..].copy_from_slice(&pc.to_le_bytes());
        radio::control_trace::emit("tx-read", &row);
    }
 #[cfg(feature = "ic9700")] fpga_diag::access(r.map(|(_, name)| name), false, pc, ipa, size); #[cfg(any(feature = "spibsc-trace", feature = "scope-trace", feature = "subcpu-trace"))] spibsc_trace(false, pc, ipa, size, r.map_or(0, |r| r.0), ctx.now_ns); #[cfg(any(feature = "ic9700-regrank", feature = "ic9700-fpga-trace"))] regrank::context(vm, pc, ipa, size, false);
    #[cfg(all(feature = "ic9700", feature = "stolen-time"))]
    let rx_cost = if rx_start != 0 { now() - rx_start } else { 0 };
    #[cfg(all(feature = "ic9700", feature = "stolen-time", not(feature = "subcpu-real")))]
    if vm.board.parts.audio.rf_live() { vm.fpga_rx_ticks += rx_cost; }
    #[cfg(feature = "ic9700-dxfmt-test")]
    if ipa == 0x0800_0004 {
        sat_test::rtd_sample(vm, pc, ctx.now_ns, (rx_cost as u128 * 1_000_000_000 / vm.freq as u128) as u64);
    }
    #[cfg(feature="pidebug")] debug::mmio(pc,ipa,r.map_or(0,|r|r.0),size,false);
    #[cfg(feature = "dsp-c5517")]
    dsp_health(vm);
    #[cfg(feature = "ic9700")] tx_observe(vm);
    account(vm, r.map(|r| r.1), t);
    match r {
        Some((v, name)) => {
            #[cfg(feature = "dstargate")]
            dstargate::read(ipa, size, v);
            #[cfg(feature = "test-wdt-recovery")] wdt_recovery::read(ctx.now_ns, ipa, v);
            #[cfg(feature = "ic9700-stockdiff")]
            stockdiff::access(ctx.now_ns, pc, ipa, size, false, v);
            if vm.phase == Phase::Base && vm.base_logged < BASE_LOG_LINES {
                vm.base_logged += 1;
                println!("mmio R {ipa:08x} = {v:08x} ({size}) {name}");
            }
            if ipa == rza1::map::GIC_CPU_BASE + hv_core::vgic::reg::ICCIAR {
                note_ack(vm, v, t);
            }
            v
        }
        None => {
            unknown(vm, pc, ipa, false, size, 0);
            0
        }
    }
}

fn bus_write(vm: &mut Vm, pc: u32, ipa: u32, size: u8, v: u32, t: u64) {
    #[cfg(feature = "test-dma4-rearm")] { let ns = guest_ns(vm, t); dma4_rearm::write(vm, ns, pc, ipa, size, v); }
    #[cfg(feature = "test-regcat")] regcat::write(guest_ns(vm, t), pc, ipa, size, v);
    #[cfg(feature = "test-pirtrace")] pirtrace::access(guest_ns(vm, t), pc, ipa, v, true);
    #[cfg(feature = "test-vgcap")] vgcap::write(guest_ns(vm, t), pc, ipa, size, v);
    #[cfg(feature = "test-periph-window")] periph_window::access(guest_ns(vm, t), pc, ipa, size, v, true);
    #[cfg(feature = "test-dsplink-trace")] dsplink_trace::write(guest_ns(vm, t), pc, ipa, size, v);
    #[cfg(feature = "test-txcheck")]
    {
        txcheck::access(guest_ns(vm, t), pc, ipa, size, v, true);
        if ipa & !0xfff == txcheck::guard_address() & !0xfff {
            // Preserve the original RAM store; only this test page traps.
            guest_ram().write(ipa, &v.to_le_bytes()[..size as usize]).unwrap_or_else(|_| halt("txcheck guard store"));
            return;
        }
    }
    #[cfg(feature = "tx-path")]
    radio::tx_path::store(ipa, size, v, guest_ns(vm, t));
    #[cfg(feature = "test-wdt-recovery")] wdt_recovery::write(guest_ns(vm, t), pc, ipa, size, v);
    #[cfg(feature = "ic9700-graphics-test")]
    graphics_trace::write(guest_ns(vm, t), pc, ipa, size, v);
    #[cfg(any(feature = "subcpu-real", feature = "frontcpu-real"))]
    let _companion_clock = subcpu_time::Scope::new();
    #[cfg(feature = "ic9700-modechange-trace")]
    modechange_trace::write(guest_ns(vm, t), pc, ipa, size, v);
    #[cfg(feature = "dstargate")]
    dstargate::write(guest_ns(vm, t), pc, ipa, size, v);
    #[cfg(feature = "ohs-store-log")]
    ohs_store_log::write(guest_ns(vm, t), pc, ipa, size, v);
    #[cfg(feature = "test-ic9700-bandtrace")]
    bandtrace::write(guest_ns(vm, t), pc, ipa, size, v);
    #[cfg(feature = "observer-hv")]
    observer_hv::mmio(vm, pc, ipa, size, v, true);
    #[cfg(feature = "ic7610-gate-trace")]
    if ic7610_diag::ram_store(pc, ipa, size, v, guest_ns(vm, t)) { return; }
    let ctx = Ctx { now_ns: guest_ns(vm, t) };
    #[cfg(feature = "ic9700-stockdiff")]
    stockdiff::access(ctx.now_ns, pc, ipa, size, true, v);
    #[cfg(feature="pidebug")] debug::mmio(pc,ipa,v,size,true);
    #[cfg(feature = "ic9700")]
    vm.board.tx_context(pc, ctx.now_ns);
    let r = vm.board.write(&ctx, ipa, size, v, &mut guest_ram()); #[cfg(feature = "ic9700")] fpga_diag::access(r, true, pc, ipa, size); #[cfg(any(feature = "spibsc-trace", feature = "scope-trace", feature = "subcpu-trace"))] spibsc_trace(true, pc, ipa, size, v, ctx.now_ns); #[cfg(any(feature = "ic9700-regrank", feature = "ic9700-fpga-trace"))] regrank::context(vm, pc, ipa, size, true);
    #[cfg(feature = "ic9700-update-trace")]
    update_trace(vm, pc, ipa, v, ctx.now_ns);
    #[cfg(feature = "ic9700-sat-test")] sat_test::observe(vm);
    // CS2 +0 releases the DSP's reset: boot it here, with the guest clock
    // stopped (DvDsp::boot_burst says why).
    #[cfg(feature = "dsp-c5517")]
    if ipa == 0x0800_0000 {
        let start = now();
        vm.clock.pause(start);
        if vm.board.parts.dsp.boot_burst(feed_burst_watchdog) {
            let end = now();
            vm.clock.resume(end);
            let cost = end - start;
            vm.next_tick = vm.next_tick.saturating_add(cost);
            exclude_from_crash_watch(vm, cost);
            vm.t_main = hv_core::guestclock::exclude_from_wall_budget(vm.t_main, cost);
            println!("icom-hv: C5517 booted in {} ms of host time, guest clock stopped; {:?}",
                     cost * 1000 / vm.freq, vm.board.parts.dsp.native_state());
            arm_timer(vm);
        } else {
            vm.clock.resume(start);
        }
    }
    #[cfg(feature = "dsp-c5517")]
    dsp_health(vm);
    #[cfg(feature = "ic9700")] tx_observe(vm);
    account(vm, r, t);
    #[cfg(feature = "rendering")]
    if r == Some("vdc5") {
        publish_lcd(vm);
    }
    if ipa == rza1::map::GIC_CPU_BASE + hv_core::vgic::reg::ICCEOIR && vm.phase == Phase::Main {
        // EOIs go in the same ring as the acknowledges, marked, so a stall
        // with an interrupt left active shows which handler never ended.
        vm.recent[vm.n_recent % 64] = ((v & 0x3ff) | EOI_MARK, t);
        vm.n_recent += 1;
    }
    match r {
        Some(name) if vm.phase == Phase::Base && vm.base_logged < BASE_LOG_LINES => {
            vm.base_logged += 1;
            println!("mmio W {ipa:08x} = {v:08x} ({size}) {name}")
        }
        Some(_) => {}
        None => unknown(vm, pc, ipa, true, size, v),
    }
}

/// Accepted NOR operations and updater serial/GPIO requests, without data
/// payloads. Diagnostic only: neither mutates a device nor answers a request.
#[cfg(feature = "ic9700-update-trace")]
fn update_trace(vm: &Vm, pc: u32, ipa: u32, v: u32, ns: u64) {
    use core::sync::atomic::{AtomicU32, Ordering::Relaxed};
    static ADDR: [AtomicU32; 2] = [AtomicU32::new(0), AtomicU32::new(0)];
    static ERASES: [AtomicU32; 2] = [AtomicU32::new(0), AtomicU32::new(0)];
    static PAGES: [AtomicU32; 2] = [AtomicU32::new(0), AtomicU32::new(0)];
    static WRR: [AtomicU32; 2] = [AtomicU32::new(0), AtomicU32::new(0)];
    if (0x3fefa000..0x3fefc000).contains(&ipa) {
        let ch = ((ipa - 0x3fefa000) / 0x1000) as usize;
        if ipa & 0xfff == rza1::spibsc::SMADR { ADDR[ch].store(v, Relaxed); }
        let d = if ch == 0 { &vm.board.soc.dev.spibsc0 } else { &vm.board.soc.dev.spibsc1 };
        let l = &d.log;
        if ERASES[ch].swap(l.erases, Relaxed) != l.erases && l.erases != 0 {
            let (at, kib, _) = l.erase_at[(l.erases as usize - 1).min(rza1::spibsc::ERASES - 1)];
            println!("update: ns={ns} pc={pc:08x} flash={ch} erase={at:08x} kib={kib} count={}", l.erases);
        }
        if PAGES[ch].swap(l.page_programs, Relaxed) != l.page_programs && l.page_programs != 0 {
            println!("update: ns={ns} pc={pc:08x} flash={ch} page={:08x} count={} bytes={}", ADDR[ch].load(Relaxed), l.page_programs, l.bytes_programmed);
        }
        if WRR[ch].swap(l.wrsr, Relaxed) != l.wrsr && l.wrsr != 0 {
            println!("update: ns={ns} pc={pc:08x} flash={ch} wrr={:02x} count={}", l.wrsr_last, l.wrsr);
        }
    }
    if (0x2005b000..0x20060100).contains(&pc) && matches!(ipa,
        0xe800880c | 0xe800900c | 0xfcfe3014 | 0xfcfe3114 | 0x08000000 | 0x08000002 | 0x0800000c) {
        println!("update: ns={ns} pc={pc:08x} write={ipa:08x} value={v:08x}");
    }
}

/// Host time spent in the board for one access, by device. The names are
/// static strings, so the same device's are the same pointer.
fn account(vm: &mut Vm, name: Option<&'static str>, t: u64) {
    let dt = now() - t;
    let name = name.unwrap_or("(unmodelled)");
    hv_core::perf::mmio(name, dt);
    if vm.phase != Phase::Main { return; }
    if name == "openvg" {
        if let Some(e) = vm.vg_per_s.get_mut(((t - vm.t_main) / vm.freq) as usize) {
            *e += dt as u32;
        }
    }
    if dt * 4000 > vm.freq {
        vm.long[2][(dt * 1000 > vm.freq) as usize] += 1;
        vm.long_access_dev = name;
    }
    if dt > vm.access_max.0 {
        vm.access_max = (dt, name);
    }
    hv_core::stats::account_device(&mut vm.by_dev, &mut vm.by_dev_last, name, dt);
}

/// A load or store the CPU gave no syndrome for (LDM/STM, LDRD/STRD, a
/// write-back form): fetched, decoded and carried out by hv_core::insn,
/// every access going to RAM or a device by its own address.
fn emulate(vm: &mut Vm, f: &mut Frame, esr: u64) {
    let pc = f.pc();
    let thumb = f.spsr & vcpu::SPSR_T != 0;
    let decoded = if thumb {
        let hw1 = guest_read(pc, 2).map(|v| v as u16);
        let hw2 = guest_read(pc.wrapping_add(2), 2).map(|v| v as u16);
        hw1.and_then(|a| insn::decode_thumb(a, hw2.unwrap_or(0)).map(|(op, n)| (op, n, (a as u32) << 16 | hw2.unwrap_or(0) as u32)))
    } else {
        guest_read(pc, 4).and_then(|w| insn::decode_arm(w).map(|op| (op, 4, w)))
    };
    let Some((op, len, word)) = decoded else {
        println!("icom-hv: data abort without a syndrome at PC {pc:#010x} (ESR {esr:#x}), instruction {:#010x}: not a load or store we emulate",
                 guest_read(pc, 4).unwrap_or(0));
        finish(vm, f, "unemulated instruction");
    };
    if vm.emulated < 8 {
        println!("icom-hv: emulating {} {word:#010x} at {pc:#010x} (no syndrome)", if thumb { "T32" } else { "A32" });
    }
    vm.emulated += 1;
    let t = now();
    let mut bus = GuestBus { vm, pc, t };
    match insn::execute(&op, f, &mut bus) {
        Ok(insn::Exec::Next) => f.skip(len == 4),
        Ok(insn::Exec::Branch { pc: to, thumb: t32 }) => {
            f.skip(len == 4);
            f.elr = to as u64;
            f.spsr = if t32 { f.spsr | vcpu::SPSR_T } else { f.spsr & !vcpu::SPSR_T };
        }
        Err(e) if vm.ext_abort.is_some() => {
            let (_, write) = vm.ext_abort.take().unwrap();
            external_abort(vm, f, extabort::Kind::Data { write }, e.va);
        }
        Err(e) => {
            println!("icom-hv: emulated access to {:#010x} has no translation (PC {pc:#010x})", e.va);
            finish(vm, f, "emulated access faulted");
        }
    }
}

/// Guest memory by virtual address for an emulated instruction: RAM and
/// flash directly, anything else through the SoC.
struct GuestBus<'a> {
    vm: &'a mut Vm,
    pc: u32,
    t: u64,
}

impl insn::Mem for GuestBus<'_> {
    fn load(&mut self, va: u32, size: u8) -> Result<u32, insn::Fault> {
        let ipa = guest_ipa(va).ok_or(insn::Fault { va })?;
        let mut b = [0u8; 4];
        if guest_ram().read(ipa, &mut b[..size as usize]).is_ok() {
            return Ok(u32::from_le_bytes(b));
        }
        let v = bus_read(self.vm, self.pc, ipa, size, self.t);
        // A decode error ends the instruction here (emulate() raises it).
        if self.vm.ext_abort.is_some() { return Err(insn::Fault { va }); }
        Ok(v)
    }
    fn store(&mut self, va: u32, size: u8, value: u32) -> Result<(), insn::Fault> {
        let ipa = guest_ipa(va).ok_or(insn::Fault { va })?;
        #[cfg(feature = "ic7610-gate-trace")]
        if ic7610_diag::ram_store(self.pc, ipa, size, value, guest_ns(self.vm, self.t)) { return Ok(()); }
        if guest_ram().write(ipa, &value.to_le_bytes()[..size as usize]).is_ok() {
            #[cfg(feature="pidebug")] if ipa.wrapping_sub(0x08000000)<0x10000 {debug::mmio(self.pc,ipa,value,size,true);}
            return Ok(());
        }
        bus_write(self.vm, self.pc, ipa, size, value, self.t);
        if self.vm.ext_abort.is_some() { return Err(insn::Fault { va }); }
        Ok(())
    }
}

/// A best-effort backtrace for the crash report: no frame-pointer chain is
/// promised by whatever compiled the firmware, so this is the "poor man's
/// unwind" - words on the stack above `sp` that fall in the code range are
/// printed as candidate return addresses, for tools/fw_symbols.py (or a
/// human with the same notes) to name. It can print nothing useful (a leaf
/// function, or a stack frame with no saved LR in view) and can print a
/// word that merely looks like an address; "best-effort", not a real walk.
fn backtrace_guess(sp: u32) {
    const CODE: core::ops::Range<u32> = 0x2000_0000..0x2020_0000;
    const WORDS: usize = 48;
    const MAX_HITS: usize = 12;
    let mut line = heapless_line();
    let mut hits = 0;
    let mut addr = sp;
    for _ in 0..WORDS {
        let mut b = [0u8; 4];
        if guest_ram().read(addr, &mut b).is_err() {
            break;
        }
        let w = u32::from_le_bytes(b);
        if CODE.contains(&w) {
            let _ = write!(line, " {w:08x}");
            hits += 1;
            if hits >= MAX_HITS {
                break;
            }
        }
        addr = addr.wrapping_add(4);
    }
    if hits > 0 {
        println!("icom-hv: backtrace guess (words above sp {sp:#010x} that look like code):{}", line.as_str());
    } else {
        println!("icom-hv: backtrace guess: no code-range words found above sp {sp:#010x}");
    }
}

/// Guest memory as a bus-mastering device sees it: RAM, the radio's RAM
/// outside the SoC, and flash for reads. EL2's view of all three is
/// cached, as the guest's is (stage 2 makes them Normal write-back, and
/// HCR_EL2.DC covers the guest's MMU-off phase), so a copy here is
/// coherent with the guest without maintenance.
///
/// The external RAM (`radio::EXT_RAM`, the IC-9700's CS3 SDRAM) was
/// mapped for the CPU from the start but left out of this view until 23
/// Nov, so every engine read of it failed and the operation was dropped
/// without a word: the IC-9700 keeps the small ARGB images it builds its
/// buttons from there (the FIL box's grey body, the TX box, the BSR and
/// MENU keys, all `0xa0020200` sources at 0x0c0xxxxx in the QEMU
/// reference's FIFO trace), so its screens came out as edge bars on
/// black. The IC-7300 and IC-705 have none, so nothing changes for them.
/// What tools/pack_image.py may put after the flash: records of a 16-byte
/// header ("IHVX", length, CRC-32, a four-letter tag) and their bytes,
/// each padded to 16. Anything unknown is skipped; a bad CRC stops the
/// run rather than booting the radio on a corrupt EEPROM.
struct Extras {
    eeprom: &'static [u8],
    unix_time: i64,
    /// From the picker (`card`): where the EEPROM saves go, and the store's
    /// directory with whether the host OS can be chained.
    #[cfg(feature = "card")]
    save: Option<cardstore::handoff::SaveTo>,
    #[cfg(feature = "card")]
    dir: Option<(cardstore::store::Directory, bool)>,
    /// From the Pi's picker (`picked`): the radio's name on the card,
    /// where its settings are saved; empty when it was not the picker
    /// that started it.
    #[cfg(feature = "picked")]
    pick: &'static [u8],
    /// The radio's 3D asset, for the renderer.
    #[cfg_attr(not(feature = "rendering"), allow(dead_code))]
    model: &'static [u8],
    /// The radio's other flashes (AUXF records: an id, then a zlib
    /// stream), inflated into host::memmap::AUX_FLASH by id; empty
    /// where none came. The radio's board binds each id to a device.
    aux: [&'static [u8]; host::memmap::AUX_SLOTS],
    /// Writable ownership, kept out of the shared auxiliary bindings.
    #[cfg(feature = "ic9700")]
    ic331: Option<&'static mut [u8]>,
    /// SESS: the run tag tools/send.sh appends to its copy of the image,
    /// printed at boot so a tool can tell its own run from another
    /// session's (both print "main image running"). Only [A-Za-z0-9._-],
    /// so a line of it is all one can match.
    tag: &'static [u8],
}

fn extras(mut at: usize, end: usize) -> Extras {
    let mut x = Extras {
        eeprom: &[],
        unix_time: 0,
        model: &[],
        aux: [&[]; host::memmap::AUX_SLOTS],
        #[cfg(feature = "ic9700")]
        ic331: None,
        tag: &[],
        #[cfg(feature = "card")]
        save: None,
        #[cfg(feature = "card")]
        dir: None,
        #[cfg(feature = "picked")]
        pick: &[],
    };
    while at + 16 <= end {
        let hdr = unsafe { core::slice::from_raw_parts(at as *const u32, 4) };
        let (magic, len, crc, tag) = (hdr[0], hdr[1] as usize, hdr[2], hdr[3]);
        if magic != u32::from_le_bytes(*b"IHVX") || len > end - at - 16 {
            return x;
        }
        let bytes = unsafe { core::slice::from_raw_parts((at + 16) as *const u8, len) };
        if crc32::update(0, bytes) != crc {
            halt("an extra payload record is corrupt");
        }
        match &tag.to_le_bytes() {
            b"EEPR" => x.eeprom = bytes,
            b"MODL" => x.model = bytes,
            #[cfg(feature="net")]
            b"RTOS" if len>=4 => {
                let id=u32::from_le_bytes(bytes[..4].try_into().unwrap()) as usize;
                if let Err(why)=bcm2710_net::rtos::install(id,&bytes[4..]) {
                    println!("icom-hv: RTOS description refused: {why}");
                }
            }
            b"AUXF" if len > 8 => {
                let id = u32::from_le_bytes(bytes[..4].try_into().unwrap_or([0xff; 4])) as usize;
                let Some(r) = host::memmap::AUX_FLASH.get(id) else {
                    halt("an AUXF record's id has no slot");
                };
                #[cfg(feature = "ic9700")]
                if id == radio::board::AUX_IC331 { x.ic331 = None; }
                let dst = unsafe { core::slice::from_raw_parts_mut(r.start as *mut u8, r.end - r.start) };
                dst.fill(0xff);
                match hv_core::inflate::zlib(&bytes[8..], dst) {
                    Ok(_) => {
                        #[cfg(feature = "ic9700")]
                        if id == radio::board::AUX_IC331 {
                            x.ic331 = Some(dst);
                        } else {
                            x.aux[id] = dst;
                        }
                        #[cfg(not(feature = "ic9700"))]
                        { x.aux[id] = dst; }
                    }
                    Err(e) => {
                        println!("icom-hv: aux flash {id} does not inflate: {e:?}");
                        halt("an extra payload record is corrupt");
                    }
                }
            }
            b"FDUP" if len % 12 == 0 => {
                // Copies within the guest's flash, applied after it has been
                // inflated (pack_image.py sends a block that repeats an
                // earlier one once: the IC-705's slot B is slot A again).
                let flash = unsafe { core::slice::from_raw_parts_mut(flash_pa() as *mut u8, radio::SOC.flash_size as usize) };
                for c in bytes.chunks_exact(12) {
                    let w = |k: usize| u32::from_le_bytes([c[k], c[k + 1], c[k + 2], c[k + 3]]) as usize;
                    let (dst, src, n) = (w(0), w(4), w(8));
                    if src.max(dst).checked_add(n).is_none_or(|end| end > flash.len()) {
                        halt("an FDUP record copies outside the flash");
                    }
                    flash.copy_within(src..src + n, dst);
                }
            }
            b"SESS" if len <= 64 && bytes.iter().all(|&b| b.is_ascii_alphanumeric() || b"._-".contains(&b)) => x.tag = bytes,
            b"RUNS" if len == 8 => guest().budget.store(u64::from_le_bytes(bytes.try_into().unwrap_or([0xff; 8])), core::sync::atomic::Ordering::Relaxed),
            b"TIME" if len == 8 => x.unix_time = i64::from_le_bytes(bytes.try_into().unwrap_or([0; 8])),
            // The end of the records: what follows in RAM is left over
            // from whatever ran before, and may look like records (an
            // older image's, a longer one's). tools/pack_image.py and the
            // picker both end with it.
            b"STOP" => return x,
            #[cfg(feature = "card")]
            b"SAVE" => x.save = cardstore::handoff::SaveTo::decode(bytes),
            #[cfg(feature = "picked")]
            b"PICK" if len <= 16 => x.pick = bytes,
            // The radio's saved flash (the card's radios/NAME.flash), which
            // the picker decoded into host::memmap::FLASH_STAGING beside
            // the image: over the image's own flash, as the last thing the
            // flash gets, so the radio runs what its updater or the USB
            // stick last left (bcm2710_net::radios, `save_flash`). Checked
            // before a byte is copied: anything wrong and the image's
            // flash runs, with a line saying so.
            #[cfg(feature = "picked")]
            b"FLSA" if len == 12 => {
                let w = |k: usize| u32::from_le_bytes([bytes[k], bytes[k + 1], bytes[k + 2], bytes[k + 3]]) as usize;
                let (pa, n, want) = (w(0), w(4), w(8) as u32);
                let st = host::memmap::FLASH_STAGING;
                let size = radio::SOC.flash_size as usize;
                if pa != st.start || n == 0 || n > size || n > st.end - st.start {
                    println!("icom-hv: the saved flash's record does not fit this radio ({n} bytes at {pa:#x}); the image's flash runs");
                } else {
                    let src = unsafe { core::slice::from_raw_parts(pa as *const u8, n) };
                    if crc32::update(0, src) != want {
                        println!("icom-hv: the saved flash did not survive the reset (CRC); the image's flash runs");
                    } else {
                        let flash = unsafe { core::slice::from_raw_parts_mut(flash_pa() as *mut u8, size) };
                        flash[..n].copy_from_slice(src);
                        flash[n..].fill(0xff);
                        println!("icom-hv: flash from the card's save: {n} bytes, CRC {want:08x}, over the image's");
                    }
                }
            }
            #[cfg(feature = "card")]
            b"DIRY" if len == 513 => {
                x.dir = cardstore::store::Directory::decode(&bytes[..512]).map(|d| (d, bytes[512] != 0))
            }
            #[cfg(feature = "wifi")] t @ (b"WIFF" | b"WIFN" | b"WIFC" | b"WIFK" | b"WIFA" | b"W55F" | b"W55N" | b"W55C") => bcm2710_net::wifi::record(t, bytes), _ => {} // Wi-Fi (bcm2710_net::wifi): on this line so no other moves
        }
        at += 16 + len.next_multiple_of(16);
    }
    x
}

#[cfg(feature = "ic9700")]
const UNCACHED_K: u32 = include!(concat!(env!("OUT_DIR"), "/uncached_k.rs"));

/// Guest time at host counter `t`: nanoseconds since the guest started,
/// less any time kept off its clock (`steal`).
///
/// This is the project's ONE authoritative real-time base, and every
/// real-time claim is made against it: device MMIO timing, TX keying
/// (`txcheck`/`tx_path`), the guest watchdog (`wdt_recovery`), DV/DMR slot
/// timing (`dstargate`) and the timer deadline all take `guest_ns`. The
/// raw CNTPCT counter (`us(t, vm.freq)`, printed on the boot landmark
/// lines) is NOT that base: QEMU with icount shift=0 retires one guest
/// instruction per counter tick and models no cache-miss stall, so while
/// the guest's caches are off its CNTPCT advances `UNCACHED_K` times too
/// fast relative to real RZ/A1H silicon. `uncached.guest_ns` adds back
/// exactly that hidden execution time (`extra_ns`), so `guest_ns` tracks
/// real-silicon wall time. The two therefore differ by precisely
/// `extra_ns` -- the whole divergence is accounted, never drift -- and
/// they are equal whenever the caches are on (`extra_ns` frozen). Prefer
/// `guest_ns` for any duration a real radio would observe; the raw counter
/// is only hv's own host-side wall clock (e.g. the hook lock-up watch).
#[allow(unused_braces)] fn guest_ns(vm: &Vm, t: u64) -> u64 {
    let ns = base_guest_ns(vm, t);
    #[cfg(feature = "ic9700")]
    let ns = vm.uncached.guest_ns(ns);
    #[cfg(feature = "ic9700-txfixtures")]
    let ns = vm.sat_test.clock.ns(ns);
    ns
}

#[allow(unused_braces)] fn base_guest_ns(vm: &Vm, t: u64) -> u64 {
    #[cfg(feature = "qemu-clock")] { let _ = vm; return qemu_clock::ns(t); }
    #[cfg(not(feature = "qemu-clock"))]
    {
        #[cfg(all(feature = "ic7610-dual", feature = "qemu", not(feature = "snapshot")))]
        { let _ = vm; unsafe { context::RADIO_CLOCK.shared().ns(t) } }
        #[cfg(all(feature = "ic7610-dual", any(not(feature = "qemu"), feature = "snapshot"), not(feature = "gdb")))]
        { let _ = vm; unsafe { context::EPOCH.shared().ns(t) } }
        #[cfg(any(not(feature = "ic7610-dual"), all(feature = "gdb", not(feature = "qemu"))))]
        {
            #[cfg(any(feature = "ic7300", feature = "subcpu-real", feature = "frontcpu-real", feature = "dsp-c5517"))] { vm.clock.sample(t) }
            #[cfg(not(any(feature = "ic7300", feature = "subcpu-real", feature = "frontcpu-real", feature = "dsp-c5517")))] { vm.clock.ns(t) }
        }
    }
}

/// The host counter value at guest time `ns`, rounded up so a deadline is
/// never served early.
#[allow(unused_braces)] fn host_ticks(vm: &Vm, ns: u64) -> u64 {
    #[cfg(feature = "ic9700-txfixtures")]
    let ns = vm.sat_test.clock.base(ns);
    #[cfg(feature = "ic9700")]
    let ns = vm.uncached.base_ns(ns);
    #[cfg(feature = "qemu-clock")] { let _ = vm; return qemu_clock::host_ticks(ns); }
    #[cfg(not(feature = "qemu-clock"))]
    {
        #[cfg(all(feature = "ic7610-dual", feature = "qemu", not(feature = "snapshot")))]
        { let _ = vm; unsafe { context::RADIO_CLOCK.shared().host_ticks(ns, now()) } }
        #[cfg(all(feature = "ic7610-dual", any(not(feature = "qemu"), feature = "snapshot"), not(feature = "gdb")))]
        { let _ = vm; unsafe { context::EPOCH.shared().host_ticks(ns) } }
        #[cfg(any(not(feature = "ic7610-dual"), all(feature = "gdb", not(feature = "qemu"))))]
        { vm.clock.host_ticks(ns) }
    }
}

/// With `stolen-time`, keep work the radio's CPU never does off the
/// guest's clock: OpenVG's drawing since the last charge (the radio's
/// engine draws beside the CPU), plus `own` ticks of the hypervisor's own
/// work (the housekeeping tick, the network). Not trap handling, nor DMA
/// or the other devices' deadlines: those stand in for the guest's own
/// bus accesses and are short, and charging them would put the guest a
/// third of the wall behind with nothing to repay it from.
/// IC-9700 receive slicing at CPLD +4 is also FPGA work, not ARM work;
/// collect it across the access and charge here after all guest-time reads.
/// Its instruction-clock QEMU profile uses the co-emulation path below.
///
/// Only while the guest runs. Work done while it sleeps in WFI took it
/// nothing (a GPU drawing beside a sleeping CPU), and charging it too was
/// tried first: with the IC-7300's band scope on, OpenVG is never idle,
/// a sleeping guest's next deadline is always the engine's next slice,
/// and the debt could only be repaid as fast as it was charged; it grew
/// by 115 ms a second to the ceiling and stayed there, and the speaker
/// dropped 2,227 buffers. Uncharged while the guest sleeps, the engine's
/// slices there take guest time as they take wall time, and the time to
/// each one's deadline repays debt instead.
///
/// Called at the end of a timer event and of a trap, after the last guest
/// time read in it (guestclock's ordering rule). Returns what was charged;
/// the caller re-arms the EL2 timer if it was anything, since every
/// deadline's host time has moved later by it.
fn steal(vm: &mut Vm, own: u64) -> u64 {
    // The LCD compose step (`present_lcd`) VDC5 scans out in hardware on
    // the radio, so it is excluded unconditionally - not gated by
    // `stolen-time` like the debt below, which is a deliberate choice to
    // leave the rest of EL2's own time guest-visible (notes/model-divergence.md).
    // `vm.compose_ticks` was recorded in `present_lcd`, earlier in this
    // same timer event, before any of this tick's device-time reads; by
    // the ordering rule, undoing it only here - after every one of those
    // reads - cannot move the clock's origin past a `t` already used for
    // one. First in the function, so no early return below skips it.
    let compose = core::mem::take(&mut vm.compose_ticks);
    if compose != 0 {
        vm.clock.exclude_coemulation(compose);
        vm.next_tick = vm.next_tick.saturating_add(compose);
        exclude_from_crash_watch(vm, compose);
        vm.t_main = hv_core::guestclock::exclude_from_wall_budget(vm.t_main, compose);
    }
    // `own` (the housekeeping tick's own cost) was measured across the
    // whole tick and so still includes `compose`, already excluded above;
    // without this it would also be charged (`stolen-time`) or tallied as
    // refused ("would have charged", the figure notes/model-divergence.md
    // and the A/B comparison both read) a second time.
    let own = own.saturating_sub(compose);
    #[cfg(any(feature = "subcpu-real", feature = "frontcpu-real"))]
    if subcpu_time::active() { return compose; }
    #[cfg(any(feature = "subcpu-real", feature = "frontcpu-real", feature = "dsp-c5517"))]
    let companion = {
        let mut core = 0u64;
        #[cfg(feature = "subcpu-real")]
        { core += core::mem::take(&mut vm.board.parts.sub.host_cost); }
        #[cfg(feature = "frontcpu-real")]
        { core += core::mem::take(&mut vm.board.parts.fp.host_cost); }
        #[cfg(feature = "dsp-c5517")]
        { core += vm.board.parts.dsp.take_native_cost(); }
        #[cfg(any(feature = "subcpu-real", feature = "frontcpu-real"))]
        let cost = subcpu_time::take().max(core);
        #[cfg(not(any(feature = "subcpu-real", feature = "frontcpu-real")))]
        let cost = core;
        vm.clock.exclude_coemulation(cost);
        // Housekeeping's physical checkpoint shares the shifted origin.
        // Otherwise a long companion slice leaves it permanently overdue
        // and EL2 re-enters its timer before Main can run again.
        vm.next_tick = vm.next_tick.saturating_add(cost);
        exclude_from_crash_watch(vm, cost);
        vm.t_main = hv_core::guestclock::exclude_from_wall_budget(vm.t_main, cost);
        cost
    };
    #[cfg(not(any(feature = "subcpu-real", feature = "frontcpu-real", feature = "dsp-c5517")))]
    let companion = 0;
    #[cfg(any(feature = "subcpu-real", feature = "frontcpu-real"))]
    { let _ = own; return companion + compose; }
    #[cfg(not(any(feature = "subcpu-real", feature = "frontcpu-real")))]
    {
    let spent = vm.board.soc.dev.openvg.spent;
    let vg = spent - vm.vg_charged;
    vm.vg_charged = spent;
    #[cfg(all(feature = "ic9700", feature = "stolen-time"))]
    let own = own + core::mem::take(&mut vm.fpga_rx_ticks);
    // Instruction-clock QEMU executes the virtual FPGA, DMA and display
    // on the same CPU as Main. E1.50's busy RTTY screen does not WFI, so
    // bounded debt never repays and starts charging that hardware work to
    // its 1 ms UART. Use the existing co-emulation epoch shift here; the
    // Pi retains bounded debt and real-time input pacing.
    #[cfg(all(feature = "ic9700", feature = "qemu", feature = "stolen-time"))]
    if vm.phase == Phase::Main {
        let cost = vg + own;
        if cost != 0 {
            vm.clock.exclude_coemulation(cost);
            vm.next_tick = vm.next_tick.saturating_add(cost);
            exclude_from_crash_watch(vm, cost);
            vm.t_main = hv_core::guestclock::exclude_from_wall_budget(vm.t_main, cost);
        }
        return cost + companion + compose;
    }
    if vm.phase != Phase::Main || vm.asleep {
        return companion + compose;
    }
    #[cfg(feature = "ic7300")]
    let c = vm.clock.charge_after(vg + own, now());
    #[cfg(not(feature = "ic7300"))]
    let c = vm.clock.charge(vg + own);
    if c != 0 {
        if let Some(d) = vm.debt_per_s.get_mut(((now() - vm.t_main) / vm.freq) as usize) {
            *d = (*d).max(vm.clock.debt() as u32);
        }
    }
    c + companion + compose
    }
}

/// CNTHP_CVAL: physical checkpoints for the QEMU execution clock, or the
/// sooner of housekeeping and device deadlines for the ordinary Pi clock.
fn arm_timer(vm: &mut Vm) {
    arm_timer_if_sooner(vm, false);
}

/// `arm_timer`, but with `only_sooner` leaving CNTHP alone unless the new
/// deadline is sooner than the one it holds. For qemu-clock's end of an
/// exit: the stop just taken has moved every deadline's host time later,
/// so the timer armed now is at worst early, and an early timer event
/// only re-arms (in full). Writing CNTHP_CVAL is what costs under TCG:
/// rewriting it at every exit took an MMIO exit from 3.0 to 6.8 us at EL2
/// (ohs9700's MDIO, 15 Dec) and halved the guest's instructions per wall
/// second - harmless to its clock, but a slower emulator for no gain.
fn arm_timer_if_sooner(vm: &mut Vm, only_sooner: bool) {
    vm.dev_ns = vm.board.next_event_ns().unwrap_or(u64::MAX);
    #[cfg(feature = "qemu-dd")]
    if let Some(ns) = qemu_dd::next_event_ns(vm) { vm.dev_ns = vm.dev_ns.min(ns); }
    // Logical deadlines pin shared time until the owning CPU services them.
    // Sampling at a bounded physical cadence also leaves room to ERET:
    // mapping a nearby virtual deadline straight to CNTHP can instead
    // repeatedly interrupt the EL2 epilogue before any guest instruction.
    #[cfg(all(feature = "ic7610-dual", feature = "qemu", not(feature = "snapshot")))]
    let at = vm.checkpoint.deadline(now(), vm.freq.div_ceil(10_000));
    #[cfg(not(all(feature = "ic7610-dual", feature = "qemu", not(feature = "snapshot"))))]
    let at = {
        let at = vm.next_tick;
        #[cfg(feature="pidebug")]
        let at = at.min(now()+vm.freq/1000);
        #[cfg(not(feature = "ic9700"))]
        let at = if vm.dev_ns != u64::MAX { at.min(host_ticks(vm, vm.dev_ns)) } else { at };
        at
    };
    #[cfg(feature = "ic9700")]
    let at = {
        let device_at = (vm.dev_ns != u64::MAX).then(|| host_ticks(vm, vm.dev_ns));
        vm.uncached.timer_deadline(now(), vm.freq, at, device_at, UNCACHED_K, !vm.asleep)
    };
    #[cfg(all(feature = "guest-ohs", feature = "qemu", feature = "net"))]
    // Keep one outstanding physical checkpoint across MMIO exits. Moving
    // "now + 50 us" at every exit starves console/RF service when companion
    // work shifts the guest epoch and causes every exit to re-arm the timer.
    let at = at.min(crate::qemu_ohs::deadline())
        .max(vm.ohs_checkpoint.deadline(now(), vm.freq.div_ceil(20_000)));
    if only_sooner && at >= arch::cnthp_cval_el2() { return; }
    arch::set_cnthp_cval_el2(at);
}

/// UART availability is independent of model device deadlines. Coalesce
/// a busy RF wire so EL1 also runs, including while its WFI is held at EL2.
#[cfg(all(feature = "guest-ohs", feature = "qemu", feature = "net"))]
fn service_ohs_irq(vm: &mut Vm) {
    vm.ohs_checkpoint.serviced();
    #[cfg(feature = "ic9700")]
    vm.uncached.timer_serviced();
    #[cfg(any(feature = "subcpu-real", feature = "frontcpu-real"))]
    let companion_clock = subcpu_time::Scope::new();
    let ctx = Ctx { now_ns: guest_ns(vm, now()) };
    netlink::service(&mut vm.board, &ctx);
    #[cfg(feature = "tx-path")]
    tx_path::tick(vm, now());
    #[cfg(any(feature = "subcpu-real", feature = "frontcpu-real"))]
    { drop(companion_clock); steal(vm, 0); }
    crate::qemu_ohs::defer(now() + vm.freq.div_ceil(20_000));
    arm_timer(vm);
}

/// The EL2 timer has fired (or a sleep has woken): housekeeping if it is
/// due, then every device deadline that has passed, then the next one.
fn timer(vm: &mut Vm, f: &Frame) {
    #[cfg(feature = "dsp-c5517")]
    dsp_health(vm);
    #[cfg(all(feature = "guest-ohs", feature = "qemu"))]
    vm.ohs_checkpoint.serviced();
    #[cfg(feature = "ic9700")]
    vm.uncached.timer_serviced();
    #[cfg(any(feature = "subcpu-real", feature = "frontcpu-real"))]
    let companion_clock = subcpu_time::Scope::new();
    hv_core::perf::timer_service();
    let t = now();
    // Instruction-clock QEMU can run far slower than wall time. Drain the
    // test UART at device deadlines, before its bounded FIFO can overflow.
    #[cfg(feature = "ic9700-sat-test")]
    console_input(vm, t);
    // A diagnostic dump explicitly pauses/resumes the guest clock.
    // Refresh the handler timestamp before giving time to any device.
    #[cfg(feature = "ic9700-modechange-trace")]
    let t = now();
    #[cfg(feature = "ic9700-dxfmt-test")]
    let fixture_start = now();
    #[cfg(feature = "ic9700-sat-test")]
    sat_test::tick(vm, t);
    #[cfg(feature = "tx-path")]
    tx_path::tick(vm, t);
    #[cfg(feature = "ic9700-dxfmt-test")]
    let fixture_cost = now() - fixture_start;
    #[cfg(feature = "ic7610-dual")] ic7610_diag::sample(vm, f, t);
    #[cfg(feature="pidebug")] debug::event(6,f.pc(),0,0,0);
    #[cfg(feature="pidebug")] debug::interrupt(6,f.pc(),0,0);
    #[cfg(feature = "fwtrace")]
    {
        bcm2710_net::ctl::TRACE.service(t);
        bcm2710_net::ctl::TRACE.sample(t, f.pc(), f.spsr as u32);
    }
    #[cfg(feature = "ic9700")]
    vm.board.tx_context(f.pc(), guest_ns(vm, t));
    // The largest part of this event, by name, for `culprits`.
    let mut worst: (u64, &'static str) = (0, "");
    let mut note = |dt: u64, name: &'static str| {
        if dt > worst.0 {
            worst = (dt, name);
        }
    };
    // The external receive fixture is test machinery, like the network
    // feed below. It must not consume the ARM UART's 1 ms sample period.
    #[cfg(feature = "ic9700-dxfmt-test")]
    let mut own = fixture_cost;
    #[cfg(not(feature = "ic9700-dxfmt-test"))]
    let mut own = 0;
    if t >= vm.next_tick {
        let copied = vm.lcd_ticks;
        vm.hk_worst = (0, "");
        let t0 = now();
        housekeeping(vm, f, t);
        vm.next_tick = t + vm.freq / TICK_HZ;
        let hdmi = vm.lcd_ticks - copied;
        own = now() - t;
        note(hdmi, "hdmi copy");
        note(vm.hk_worst.0, vm.hk_worst.1);
        note(own.saturating_sub(vm.hk_last - t0), "timer entry");
    }
    let ctx = Ctx { now_ns: guest_ns(vm, t) };
    let vg = vm.board.soc.dev.openvg.busy();
    let t1 = now();
    #[cfg(all(feature = "ic9700", feature = "qemu", feature = "stolen-time"))]
    let vg_before_due = vm.board.soc.dev.openvg.spent;
    #[cfg(feature = "ic9700")]
    vm.board.tx_context(f.pc(), ctx.now_ns);
    #[cfg(feature = "ic9700-modechange-trace")]
    modechange_trace::context(ctx.now_ns);
    #[cfg(feature = "ic9700-stockdiff")]
    stockdiff::context(ctx.now_ns);
    vm.board.run_due(&ctx, &mut guest_ram());
    #[cfg(feature = "qemu-dd")] qemu_dd::service(vm, &ctx);
    #[cfg(feature = "ic9700")] tx_observe(vm);
    #[cfg(all(feature = "ic9700", feature = "qemu", feature = "stolen-time"))]
    {
        // OpenVG is already counted by steal(); avoid charging it twice.
        let vg_due = vm.board.soc.dev.openvg.spent - vg_before_due;
        own += (now() - t1).saturating_sub(vg_due);
    }
    // guest-ohs: TX counters are on the control port's `info` and SCIF0's RS `tx status`,
    // never pushed onto SCIF0 unasked: a once-a-second line interleaved with OHS's console.
    #[cfg(all(feature = "guest-ohs", feature = "qemu", feature = "net"))]
    crate::qemu_ohs::publish_lcd(vm);
    let slowest = vm.board.soc.due_slowest;
    note(slowest.0, slowest.1);
    note((now() - t1).saturating_sub(slowest.0), "board");
    #[cfg(feature = "net")]
    {
        let t2 = now();
        netlink::service(&mut vm.board, &ctx);
        let dt = now() - t2;
        own += dt;
        note(dt, "net");
    }
    let dt = now() - t;
    if vm.phase == Phase::Main && dt * 4000 > vm.freq {
        let over_1ms = (dt * 1000 > vm.freq) as u32;
        if let Some(e) = vm.culprits.iter_mut().find(|e| e.1 == 0 || e.0 == worst.1) {
            *e = (worst.1, e.1 + 1, e.2 + over_1ms, e.3.max(dt), e.4.max(worst.0));
        }
    }
    vm.timer_n += 1;
    vm.timer_ticks += dt;
    if vm.phase == Phase::Main {
        if let Some(e) = vm.el2_per_s.get_mut(((t - vm.t_main) / vm.freq) as usize) {
            e.2 += dt as u32;
        }
    }
    vm.timer_max = vm.timer_max.max(dt);
    if vm.phase == Phase::Main && dt * 4000 > vm.freq {
        vm.long[!vg as usize][(dt * 1000 > vm.freq) as usize] += 1;
    }
    if vg {
        vm.vg_n += 1;
        vm.vg_ticks += dt;
        vm.vg_max = vm.vg_max.max(dt);
        if vm.phase == Phase::Main {
            if let Some(e) = vm.vg_per_s.get_mut(((t - vm.t_main) / vm.freq) as usize) {
                *e += dt as u32;
            }
        }
    }
    if vm.board.take_reset_request() {
        // A guest-initiated restart (the WDT armed and left to overflow,
        // as the firmware does after an update): the chip reset, done at
        // the end of the trap, where the frame can be replaced (fwup).
        #[cfg(feature = "net")]
        fwup::request_restart();
        #[cfg(not(feature = "net"))]
        finish(vm, f, "the guest's watchdog asked for a chip reset");
    }
    #[cfg(any(feature = "subcpu-real", feature = "frontcpu-real"))]
    drop(companion_clock);
    steal(vm, own);
    arm_timer(vm);
    if vm.phase == Phase::Main {
        arm_probes(vm);
    }
}

/// A guest WFI or WFE (already stepped over): sleep at EL2 until the
/// virtual GIC has something for it, serving timers meanwhile. A trapped
/// WFE means the event register was clear (TWE traps only a WFE that would
/// wait), and with one CPU nothing but an interrupt can set it, so both
/// wait for the same thing. The architecture allows either to wake early,
/// which is what the housekeeping tick does.
fn idle(vm: &mut Vm, f: &mut Frame) {
    vm.idles += 1;
    // E1.50's POWER off ends in software standby (STBCR1.STBY, then WFI):
    // the radio is off, not hung, until POWER (IRQ5) or CI-V activity
    // (IRQ0) wakes it.
    #[cfg(feature = "ic9700")]
    if vm.board.soc.dev.cpg.software_standby() && vm.crash_watch.standby() {
        println!("icom-hv: the radio is in software standby (POWER off): waiting for a wake interrupt");
    }
    let t0 = now();
    vm.asleep = true;
    // Whether the guest has an interrupt to take: the model's line, or a
    // pending list register (lr::flush makes them current first).
    while !lr::flush(vm) {
        // Stolen time repaid while the guest sleeps: its clock moves on to
        // its next deadline now rather than after the wall time to it
        // (guestclock's module comment). The EL2 timer, re-armed for the
        // deadline's new host time, then fires at once.
        if vm.clock.debt() != 0 {
            if let Some(d) = vm.board.next_event_ns() {
                #[cfg(feature = "ic9700-txfixtures")]
                let d = vm.sat_test.clock.base(d);
                #[cfg(feature = "ic9700")]
                let d = vm.uncached.base_ns(d);
                #[cfg(feature = "ic7300")]
                vm.clock.repay_idle_capped(now(), d, vm.freq.div_ceil(20_000)); // <= 50 us per WFI
                #[cfg(not(feature = "ic7300"))]
                vm.clock.repay_idle(now(), d);
                arm_timer(vm);
            }
        }
        #[cfg(feature="pidebug")] debug::sleeping(vm,f);
        #[cfg(feature="itrace")] itrace::waiting(f);
        #[cfg(feature="gdb")] gdb::exit(vm,f,true);
        #[cfg(feature = "ic7610-dual")] display::idle_cpu(vm);
        #[cfg(all(feature = "ic7610-dual", feature = "qemu", not(feature = "snapshot")))] arm_timer(vm);
        #[cfg(feature = "ic7300")] timing::before_wait();
        #[cfg(all(feature = "guest-ohs", feature = "qemu"))]
        vm.ohs_checkpoint.resumed();
        #[cfg(feature = "ic9700")]
        vm.uncached.resumed();
        #[cfg(feature = "qemu-clock")] { qemu_clock::resume(); arm_timer(vm); }
        arch::wfi();
        #[cfg(feature = "qemu-clock")] qemu_clock::stop();
        #[cfg(feature = "ic7300")] timing::after_wait();
        #[cfg(all(feature = "guest-ohs", feature = "qemu", feature = "net"))]
        let ohs_iar = {
            let (what, raw) = irq::take();
            if matches!(what, irq::Irq::Other(crate::qemu_ohs::RF_IRQ)) { service_ohs_irq(vm); }
            raw
        };
        #[cfg(all(feature = "ic7610-dual", feature = "qemu", not(feature = "snapshot")))]
        { let (_, raw) = irq::take(); irq::done(raw); vm.checkpoint.serviced(); }
        #[cfg(feature = "ic7610-dual")] display::emulate();

        if arch::cnthp_ctl_el2() & 4 != 0 {
            timer(vm, f);
        }
        #[cfg(all(feature = "guest-ohs", feature = "qemu", feature = "net"))]
        irq::done(ohs_iar);
        // The chip reset the firmware waits for in WFI: no interrupt will
        // come, so leave for the end of the trap, where it happens.
        #[cfg(feature = "net")]
        if fwup::restart_pending() {
            break;
        }
    }
    vm.asleep = false;
    vm.idle_ticks += now() - t0;
}

/// An interrupt the guest took: counted by ID, the first one logged.
fn note_ack(vm: &mut Vm, id: u32, t: u64) {
    #[cfg(feature = "ic7300")] timing::ack(id, t);
    if id == hv_core::vgic::SPURIOUS {
        return;
    }
    #[cfg(feature="pidebug")] debug::interrupt(13,arch::elr_el2() as u32,id,0);
    if vm.first_ack.is_none() {
        vm.first_ack = Some((t, id));
    }
    vm.recent[vm.n_recent % 64] = (id, t);
    vm.n_recent += 1;
    if vm.phase == Phase::Main {
        // Unconditional, not inside the `get_mut` below: a run past
        // SECONDS_LOGGED (a `--keep` or card run) must still see the UI
        // tick keep coming, or the lock-up check below would trip on the
        // report buckets filling up rather than on the guest.
        if id == 154 {
            #[cfg(feature = "ic9700")] vm.ui_rate.ack(t - vm.t_main, vm.freq);
            #[cfg(any(feature = "qemu-sd", all(feature = "ic7610-dual", feature = "qemu", not(feature = "snapshot"))))]
            vm.crash_watch.activity(guest_ns(vm, t));
            #[cfg(not(any(feature = "qemu-sd", all(feature = "ic7610-dual", feature = "qemu", not(feature = "snapshot")))))]
            vm.crash_watch.activity(t);
        }
        let sec = ((t - vm.t_main) / vm.freq) as usize;
        if let Some(b) = vm.ticks_per_s.get_mut(sec) {
            match id {
                154 => b.0 += 1,
                134 => b.1 += 1,
                _ => {}
            }
        }
    }
    if let Some(a) = vm.acks.iter_mut().find(|a| a.1 != 0 && a.0 == id) {
        a.1 += 1;
    } else if let Some(a) = vm.acks.iter_mut().find(|a| a.1 == 0) {
        *a = (id, 1, t);
    }
}

/// DBGBCR for an unlinked A32 instruction address match at EL1 and EL0,
/// either security state: E, PMC=0b11, BAS=0b1111.
const BCR_A32: u64 = (0xf << 5) | (3 << 1) | 1;

fn arm_probes(vm: &mut Vm) {
    #[cfg(feature="pidebug")] if debug::dialog_active() { return; }
    #[cfg(feature="pidebug")] if bcm2710_net::debug::GUESTS[guest().id.0 as usize].trigger_kind.load(core::sync::atomic::Ordering::Acquire)==1{return;}
    // A debugger holds every breakpoint register while attached.
    #[cfg(feature = "gdb")]
    if gdb::attached() {
        return;
    }
    for (n, p) in vm.probes[..vm.n_probes].iter_mut().enumerate() {
        #[cfg(feature="pidebug")] if debug::bp_reserved(n) { continue; }
        if !p.armed {
            arch::set_breakpoint(n, p.addr as u64, BCR_A32);
            p.armed = true;
        }
    }
    arch::isb();
}

/// One of our breakpoints: note it, disarm it, and let the instruction run.
fn probe_hit(vm: &mut Vm, f: &Frame) {
    let pc = f.pc(); #[cfg(feature = "ic705-subcpu-stress")] subcpu_stress::probe(vm, f);
    let t = now();
    let Some(n) = vm.probes[..vm.n_probes].iter().position(|p| p.addr == pc) else {
        println!("icom-hv: breakpoint at {pc:#010x} that is not a probe");
        finish(vm, f, "stray breakpoint");
    };
    arch::set_breakpoint(n, pc as u64, 0);
    arch::isb();
    let p = &mut vm.probes[n];
    p.armed = false;
    p.hits += 1;
    p.last = t;
    // Reported at the end, not here: a line on the serial port takes
    // about a millisecond, which is longer than some of the intervals
    // being measured.
    if p.first == 0 {
        p.first = t;
    }
}

/// The first GIC and the first timer access: "how far it gets".
fn note_landmarks(vm: &mut Vm, f: &Frame, ipa: u32, t: u64) {
    let gic = ipa & !0x1fff == rza1::map::GIC_DIST_BASE & !0x1fff;
    let timer = ipa & !0x7ff == rza1::map::OSTM0_BASE || ipa & !0x3ff == rza1::map::MTU2_BASE;
    if gic && vm.first_gic.is_none() {
        vm.first_gic = Some((t, f.pc(), ipa));
        println!("icom-hv: first GIC access {ipa:#010x} at PC {:#010x}, {} ms into the main image (raw CNTPCT; guest_ns={} is the real-silicon time base)",
                 f.pc(), us(t - vm.t_main, vm.freq) / 1000, guest_ns(vm, t));
        // From the first OSTM access to here the guest does nothing but
        // poll OSTM1's CNT: the trap rate is the round-trip cost of one.
        if let Some((t0, _, _, n0)) = vm.first_timer {
            let n = trap_total(vm) - n0;
            println!("icom-hv: the settle delay's polling: {n} traps in {} us, {} traps/s, {} ns each",
                     us(t - t0, vm.freq), Stats::rate(n, t - t0, vm.freq), us(t - t0, vm.freq) * 1000 / n.max(1));
            if let Some(each) = (vm.mmio_ticks * 1_000_000_000 / vm.freq).checked_div(vm.mmio_n) {
                println!("icom-hv: of which in the MMIO handler: {each} ns each (mean of {})", vm.mmio_n);
            }
        }
    }
    if timer && vm.first_timer.is_none() {
        vm.first_timer = Some((t, f.pc(), ipa, trap_total(vm)));
        println!("icom-hv: first timer access {ipa:#010x} at PC {:#010x}, {} ms into the main image",
                 f.pc(), us(t - vm.t_main, vm.freq) / 1000);
    }
}

/// Whether an access to a reserved address enters the guest's abort
/// handler (external_abort()). IC-9700 only for now: it is the radio the
/// classification was checked against (stock E1.50 and the OHS images,
/// notes/model-divergence.md); the other radios keep reading 0 and log
/// the access with its area until someone runs their stock firmware
/// with it on.
const INJECT_EXT_ABORT: bool = cfg!(feature = "ic9700");

/// Whether this access to nothing we model is one silicon would answer
/// with an external abort, and if so leave it for the trap path to raise.
///
/// Only reserved areas (no slave: DECERR) abort; everything else in
/// rza1::map::area() is real hardware hv does not model, which silicon
/// answers, so it keeps reading 0. Loads always abort precisely. A store
/// aborts precisely only while the guest's MMU is off: every data access
/// is then Strongly-ordered and the A9 waits for the write response
/// (j1dsnap: DFSR 0x808). With its MMU on the guest's own tables decide
/// the memory type, which hv does not walk (HCR.DC, review 2.1); a
/// Normal or Device store's error would arrive later as an imprecise
/// abort (or, behind a peripheral write buffer, not at all: manual 5.9),
/// so that case is logged and dropped as before rather than guessed.
fn decode_error(vm: &mut Vm, ipa: u32, write: bool) -> bool {
    use rza1::map::{area, Area};
    if !INJECT_EXT_ABORT || area(ipa) != Area::Reserved {
        return false;
    }
    if write && arch::sctlr_el1() & 1 != 0 {
        return false;
    }
    vm.ext_abort = Some((ipa, write));
    true
}

/// Enter the guest's abort handler for the access decode_error() kept,
/// in place of finishing the instruction (hv_core::extabort).
fn external_abort(vm: &mut Vm, f: &mut Frame, kind: extabort::Kind, far: u32) {
    let sctlr = arch::sctlr_el1() as u32;
    // TTBCR.EAE picks the long-descriptor fault status format.
    let lpae = arch::tcr_el1() & (1 << 31) != 0;
    let e = extabort::enter(f, kind, sctlr, arch::vbar_el1() as u32, lpae);
    vm.ext_aborts += 1;
    if vm.ext_aborts <= 16 {
        let (what, reg) = match kind {
            extabort::Kind::Data { write: true } => ("store to", "DFSR"),
            extabort::Kind::Data { write: false } => ("load from", "DFSR"),
            extabort::Kind::Prefetch => ("fetch from", "IFSR"),
        };
        println!("icom-hv: external abort: {what} {far:#010x} at PC {:#010x} (CPSR {:#x}), reserved (RZ/A1H Table 5.5): {reg} {:#x}, guest vector {:#010x}",
                 f.pc(), f.spsr as u32, e.fsr, e.pc);
    }
    match kind {
        extabort::Kind::Data { .. } => {
            arch::set_esr_el1(e.fsr as u64);
            arch::set_far_el1((arch::far_el1() & !0xffff_ffff) | far as u64);
        }
        extabort::Kind::Prefetch => {
            arch::set_ifsr32_el2(e.fsr as u64);
            arch::set_far_el1((arch::far_el1() & 0xffff_ffff) | (far as u64) << 32);
        }
    }
    arch::set_spsr_abt(e.spsr_abt);
    f.x[vcpu::x_index(vcpu::mode::ABT, 14)] = e.lr as u64;
    f.elr = e.pc as u64;
    f.spsr = e.cpsr;
}

/// An access to nothing we model: read as zero, write ignored, and logged
/// the first time its page is seen - unless it is to a reserved address
/// (decode_error()), which aborts instead.
fn unknown(vm: &mut Vm, pc: u32, ipa: u32, write: bool, size: u8, v: u32) {
    if decode_error(vm, ipa, write) {
        return;
    }
    vm.stats.mmio_unknown += 1;
    let n = vm.n_unknown;
    let page = ipa & !0xfff;
    let t = now();
    if let Some(u) = vm.unknown[..n].iter_mut().find(|u| u.page == page) {
        if write { u.writes += 1 } else { u.reads += 1 }
        (u.last_t, u.last_pc, u.last) = (t, pc, ipa);
        return;
    }
    if n < vm.unknown.len() {
        vm.unknown[n] = Unknown {
            page, first: ipa, reads: !write as u32, writes: write as u32, first_pc: pc, last_t: t, last_pc: pc, last: ipa,
        };
        vm.n_unknown += 1;
    }
    // The area says whether this is hardware hv lacks (Io, a CS space,
    // a mirror), or a reserved address the guest's MMU-on store skipped
    // aborting on (decode_error()).
    let area = rza1::map::area(ipa);
    if write {
        println!("mmio? W {ipa:08x} = {v:08x} ({size}) PC {pc:08x} [{area:?}]");
    } else {
        println!("mmio? R {ipa:08x} ({size}) PC {pc:08x}: reads 0 [{area:?}]");
    }
}

/// Round trips the trap benchmark makes.
const BENCH_TRAPS: u32 = 200_000;
/// Where its loads go: unmapped at stage 2, and in no device's window.
const BENCH_IPA: u32 = 0xe000_0000;

/// The trap benchmark's guest: a four-instruction AArch32 loop at the
/// start of guest RAM, a load from BENCH_IPA (a stage-2 data abort with a
/// syndrome, as most device accesses are) BENCH_TRAPS times, then HVC.
///
/// What it measures is the cost of one MMIO trap with no device behind it:
/// the exception into EL2, the vectors' register save, the syndrome decode
/// in guest_sync, the register write-back and the ERET. It is the same
/// path every device access takes before the model, so it compares hosts
/// (and the Zero's A53 at 1 GHz with the Pi 400's A72 at 1.8 GHz) on the
/// hypervisor's own cost rather than on the device models'. It runs before
/// base.dat, and leaves guest RAM and stage 2 as it found them.
#[cfg(feature="crash-selftest")]
fn trap_bench_start() -> Frame { Frame::reset(radio::RESET_PC, vcpu::mode::SVC) }
#[cfg(not(feature="crash-selftest"))]
fn trap_bench_start() -> Frame {
    const LOOP: [u32; 4] = [
        0xe591_0000, // ldr r0, [r1]
        0xe252_2001, // subs r2, r2, #1
        0x1aff_fffc, // bne the ldr
        0xe140_0070, // hvc #0
    ];
    let code = ram_pa() as *mut u32;
    for (i, w) in LOOP.iter().enumerate() {
        unsafe { code.add(i).write_volatile(*w) };
    }
    arch::dc_civac_range(ram_pa(), 64);
    arch::ic_iallu();
    let mut f = Frame::reset(rza1::map::RAM_BASE, vcpu::mode::SVC);
    f.set_reg(1, BENCH_IPA);
    f.set_reg(2, BENCH_TRAPS);
    f
}

fn trap_bench(vm: &mut Vm, f: &mut Frame, esr: u64) {
    match esr::decode(esr) {
        Trap::DataAbort(d) if d.isv && !d.write => {
            if vm.bench_t0 == 0 {
                vm.bench_t0 = now();
            }
            f.set_reg(d.srt, 0);
            f.skip(esr::il32(esr));
        }
        Trap::InstrAbort { .. } => ram_code(vm),
        Trap::Hvc(_) => {
            let t = now() - vm.bench_t0;
            let ns = t * 1_000_000_000 / vm.freq / BENCH_TRAPS as u64;
            println!("icom-hv: trap benchmark: {ns} ns a round trip (an unmodelled load trapped, decoded and stepped over; {} us for {BENCH_TRAPS}, CPU {} MHz)",
                     us(t, vm.freq), cpu_mhz(vm.freq));
            vm.bench_ns = ns;
            // RAM back as base.dat must find it: zero, non-executable.
            unsafe { core::ptr::write_bytes(ram_pa() as *mut u8, 0, 64) };
            arch::dc_civac_range(ram_pa(), 64);
            let s2 = unsafe { guest().s2.get() };
            let xn = Attr { mem: Mem::Normal, write: true, no_exec: true };
            let ram = (radio::SOC.ram_size as u64).next_multiple_of(stage2::BLOCK);
            s2.set_attr(rza1::map::RAM_BASE as u64, ram, xn);
            let block = (radio::MAIN_ENTRY as u64) & !(stage2::BLOCK - 1);
            for page in (block..block + stage2::BLOCK).step_by(stage2::PAGE as usize) {
                if let Err(e) = s2.set_page_attr(page, xn) {
                    halt(e);
                }
            }
            arch::dc_civac_range(s2.l1_addr(), core::mem::size_of::<stage2::Tables>() as u64);
            arch::tlbi_guest_all();
            arch::ic_iallu();
            vm.ram_code = false;
            vm.stats = Stats::new();
            vm.phase = Phase::Base;
            *f = Frame::reset(radio::RESET_PC, vcpu::mode::SVC);
            #[cfg(feature="itrace")] itrace::resume(f,true);
            println!("icom-hv: entering guest at {:#010x}, SVC, MMU off", radio::RESET_PC);
            vm.t_entry = now();
            boottimes::mark(cardstore::boots::GUEST,vm.t_entry);
        }
        _ => {
            println!("icom-hv: trap benchmark: unexpected trap ESR {esr:#x} at {:#010x}", f.pc());
            halt("trap benchmark");
        }
    }
}

/// The reference's exact 516-byte font-metric overlay, within native RAM.
/// Reads use seeded backing. Writes trap for its page: Board discards
/// metric writes and forwards neighbouring RAM writes through GuestMem.
#[cfg(feature = "ic7610")]
fn ic7610_ram(s2: &mut stage2::Tables, code: bool, seed: bool) {
    let font = radio::board::FONT_BASE as u64;
    if seed { radio::board::Board::init_ram(&mut guest_ram()); }
    if let Err(e) = s2.split(font) { halt(e); }
    let block = font & !(stage2::BLOCK - 1);
    for page in (block..block + stage2::BLOCK).step_by(stage2::PAGE as usize) {
        if let Err(e) = s2.set_page_attr(page, Attr {
            mem: Mem::Normal, write: page != font & !0xfff, no_exec: !code,
        }) { halt(e); }
    }
    arch::dc_civac_range(ram_pa() + (font & !0xfff) - rza1::map::RAM_BASE as u64, stage2::PAGE);
}

/// The guest's first fetch from RAM other than the main image's entry
/// page: code it wrote with what it thinks are uncached stores is about to
/// run (the stage-2 set-up in hv_main says why that needs us). Clean all
/// of its RAM to memory, invalidate the instruction cache, and let RAM
/// execute, but for the entry page, which stays the milestone's trap.
fn ram_code(vm: &mut Vm) {
    let ram_size = radio::SOC.ram_size as u64;
    arch::dc_civac_range(ram_pa(), ram_size);
    arch::ic_iallu();
    let s2 = unsafe { guest().s2.get() };
    let rw_x = Attr { mem: Mem::Normal, write: true, no_exec: false };
    let base = rza1::map::RAM_BASE as u64;
    s2.set_attr(base, ram_size.next_multiple_of(stage2::BLOCK), rw_x);
    let entry = radio::MAIN_ENTRY as u64;
    let block = entry & !(stage2::BLOCK - 1);
    for page in (block..block + stage2::BLOCK).step_by(stage2::PAGE as usize) {
        let a = if page == entry & !0xfff && vm.phase == Phase::Base { Attr { no_exec: true, ..rw_x } } else { rw_x };
        if let Err(e) = s2.set_page_attr(page, a) {
            halt(e);
        }
    }
    #[cfg(feature = "ic7610")]
    ic7610_ram(s2, true, false);
    arch::dc_civac_range(s2.l1_addr(), core::mem::size_of::<stage2::Tables>() as u64);
    arch::tlbi_guest_all();
    vm.ram_code = true;
}

/// RAM can be replaced after ram_code() has made it executable. With
/// HCR.DC the loader's caches-off stores still need a data clean before
/// either a native ICIALLU or an SCTLR.I=0 fetch can see the new image.
/// Use host aliases, independent of the guest's changing stage-1 tables.
#[cfg(feature = "ic9700")]
fn publish_guest_code() {
    arch::dc_civac_range(ram_pa(), radio::SOC.ram_size as u64);
    let mut pa = guest().memory.map.ext_pa;
    for &(_, size) in radio::EXT_RAM {
        arch::dc_civac_range(pa, size as u64);
        pa += (size as u64).next_multiple_of(stage2::BLOCK);
    }
    arch::ic_iallu();
}

/// Every 2 MB block of guest RAM (internal and CS3) split into pages, and
/// fetchcoh told where they are. Before the guest's first instruction:
/// splitting keeps each block's attributes, so nothing changes yet.
#[cfg(feature = "ic9700")]
fn fetch_pages_init(s2: &mut stage2::Tables) {
    let pages = &hv_core::fetchcoh::PAGES;
    let mut regions = [(rza1::map::RAM_BASE, radio::SOC.ram_size), (0, 0)];
    let n = 1 + radio::EXT_RAM.len();
    regions[1..n].copy_from_slice(radio::EXT_RAM);
    if let Err(e) = pages.set_regions(&regions[..n]) {
        halt(e);
    }
    // Its own RO/XN guard; its stage-2 attributes are not ours to change.
    #[cfg(feature = "test-txcheck")]
    if let Err(e) = pages.pin(txcheck::guard_address()) {
        halt(e);
    }
    for &(base, len) in &regions[..n] {
        for block in (base as u64..base as u64 + len as u64).step_by(stage2::BLOCK as usize) {
            if let Err(e) = s2.split(block) {
                halt(e);
            }
        }
    }
}

/// Stage 2 for guest RAM as the guest's instruction fetches require
/// (fetchcoh): write-xor-execute page by page while the main image runs
/// with SCTLR.I=0, ordinary RW and executable otherwise. Only on a change,
/// unless `force` (a snapshot restore rewrote RAM and its attributes).
#[cfg(feature = "ic9700")]
fn fetch_policy(vm: &Vm, force: bool) {
    let pages = &hv_core::fetchcoh::PAGES;
    let want = vm.phase == Phase::Main && vm.uncached.sctlr() & (1 << 12) == 0;
    if want == pages.active() && !force {
        return;
    }
    if want { pages.activate() } else { pages.deactivate() }
    let s2 = unsafe { guest().s2.get() };
    for ipa in pages.pages() {
        let (write, no_exec) = pages.attr(ipa);
        if let Err(e) = s2.set_page_attr(ipa as u64, Attr { mem: Mem::Normal, write, no_exec }) {
            halt(e);
        }
    }
    arch::dc_civac_range(s2.l1_addr(), core::mem::size_of::<stage2::Tables>() as u64);
    arch::tlbi_guest_all();
    static SAID: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
    if SAID.fetch_add(1, core::sync::atomic::Ordering::Relaxed) < 8 {
        println!("icom-hv: guest SCTLR {:#x}: RAM {}", vm.uncached.sctlr(),
                 if want { "write-xor-execute by page (instruction cache off)" } else { "read-write-execute" });
    }
}

/// One page's fetchcoh transition. To executed: clean it to the point of
/// unification and drop its instruction lines BEFORE stage 2 lets the
/// guest fetch from it, so not even a speculative fetch can refill a line
/// older than the last store. To written: only the permission changes;
/// fetches fault from the moment the TLB forgets the old entry.
#[cfg(feature = "ic9700")]
fn fetch_page(page: u32, exec: bool) {
    if exec {
        let Ok(pa) = guest_ram().pa(page, stage2::PAGE as usize, false) else {
            halt("fetchcoh: a tracked page outside guest memory");
        };
        arch::sync_icache_range(pa, stage2::PAGE);
    }
    let s2 = unsafe { guest().s2.get() };
    if let Err(e) = s2.set_page_attr(page as u64, Attr { mem: Mem::Normal, write: !exec, no_exec: !exec }) {
        halt(e);
    }
    arch::tlbi_ipa(page as u64);
}

/// Observation state is rebuilt from the decoded image on both cold entry
/// and snapshot restore. No release assumption is inherited from the host.
#[cfg(feature = "ic705")]
fn ic705_observation_probes(vm: &mut Vm, image: &[u8]) {
    for (n, p) in vm.probes[..vm.n_probes].iter_mut().enumerate() {
        if p.armed { arch::set_breakpoint(n, p.addr as u64, 0); }
        p.armed = false;
    }
    vm.n_probes = 0;
    let release = ic705::firmware::Release::identify(image);
    if let Some(release) = release {
        for (i, &(addr, name)) in release.probes().iter().take(vm.probes.len()).enumerate() {
            vm.probes[i] = Probe { addr, name, first: 0, last: 0, hits: 0, armed: false };
            vm.n_probes = i + 1;
        }
    }
    println!("icom-hv: IC-705 observation profile {release:?}");
}

/// The guest's first fetch from RAM: base.dat has jumped.
fn milestone(vm: &mut Vm, f: &mut Frame) {
    let t = now();
    let dt = t - vm.t_entry;
    vm.traps_base = trap_total(vm);
    println!("icom-hv: guest jumped to {:#010x} (CPSR {:#x}) after {} us, {} traps (raw CNTPCT; guest_ns={} is the real-silicon time base)",
             f.pc(), f.spsr, us(dt, vm.freq), vm.traps_base, guest_ns(vm, t));
    // The decompression proper: from the last device access (the end of
    // the SPI set-up, and of our per-access logging, which is slow on the
    // serial line) to the jump.
    println!("icom-hv: decompression {} us (last MMIO to jump)", us(t - vm.t_last_mmio, vm.freq));
    // base.dat cleaned its caches by set/way and turned its MMU off before
    // the jump; clean and invalidate our view too before reading.
    let ram_size = radio::SOC.ram_size as u64;
    arch::dc_civac_range(ram_pa(), ram_size);
    let ram = unsafe { core::slice::from_raw_parts(ram_pa() as *const u8, ram_size as usize) };
    // The image from its page: the IC-9700's entry is past its vectors.
    let off = ((radio::MAIN_ENTRY & !0xfff) - rza1::map::RAM_BASE) as usize;
    let image = &ram[off..(off + vm.body_len as usize).min(ram.len())];
    #[cfg(feature = "ic7300")]
    {
        // The bootstrap has now decoded the selected slot, so identify its
        // code rather than applying the 1.42 breakpoints to every release.
        vm.n_probes = 0;
        for (i, &(addr, name)) in radio::probes_for_image(image).iter().enumerate() {
            vm.probes[i] = Probe { addr, name, first: 0, last: 0, hits: 0, armed: false };
            vm.n_probes = i + 1;
        }
        println!("icom-hv: IC-7300 code profile: {} verified timing probes", vm.n_probes);
    }
    #[cfg(feature = "ic705")]
    ic705_observation_probes(vm, image);
    #[cfg(feature="pidebug")] debug::dialog_image(image, radio::MAIN_ENTRY & !0xfff);
    #[cfg(feature="net")]
    {
        let id=guest().id.0 as usize;
        bcm2710_net::rtos::register(id,rza1::map::RAM_BASE,ram_pa() as usize,ram_size as usize);
        if bcm2710_net::rtos::verify(id,radio::MAIN_ENTRY & !0xfff,image) {
            println!("icom-hv: guest {id} RTOS descriptor SHA-256 verified");
        }
    }
    println!("icom-hv: CRC image {:08x} ({} bytes at {:#010x}), CRC RAM {:08x} (10 MB)",
             crc32::update(0, image), image.len(), radio::MAIN_ENTRY, crc32::update(0, ram));
    println!("icom-hv: regs r0 {:08x} r1 {:08x} r2 {:08x} r3 {:08x} sp_svc {:08x} lr_svc {:08x}",
             f.reg(0), f.reg(1), f.reg(2), f.reg(3), f.reg(19), f.reg(18));
    // The rest of the hand-over state a replacement loader must reproduce
    // (v1check.rs compares its own hand-over against these).
    println!("icom-hv: hand-over SCTLR {:#x} VBAR {:#x}", arch::sctlr_el1(), arch::vbar_el1());
    if f.pc() != radio::MAIN_ENTRY {
        finish(vm, f, "jumped somewhere other than the main entry");
    }
    // The decompressed image was written through the data cache, as the
    // routine was (ram_code): to memory, and no stale instructions.
    arch::ic_iallu();
    if !vm.ram_code {
        ram_code(vm);
    }
    // On to the stretch goal: the page executable from here.
    let s2 = unsafe { guest().s2.get() };
    let entry = radio::MAIN_ENTRY as u64;
    if let Err(e) = s2.set_page_attr(entry, Attr { mem: Mem::Normal, write: true, no_exec: false }) {
        halt(e);
    }
    arch::dc_civac_range(s2.l1_addr(), core::mem::size_of::<stage2::Tables>() as u64);
    arch::tlbi_ipa(entry);
    vm.phase = Phase::Main;
    #[cfg(feature = "ic9700")] { vm.ui_rate = hv_core::timing::UiRate::new(); }
    // The main image starts with whatever SCTLR base.dat left (I=0 on the
    // IC-9700): from here its fetches are tracked page by page.
    #[cfg(feature = "ic9700")] fetch_policy(vm, false);
    vm.t_main = now(); #[cfg(all(feature = "net", feature = "pi400"))] bcm2710_net::links::MAIN_AT.store(vm.t_main, core::sync::atomic::Ordering::Relaxed); // the Pi's trial watch (host/net cardinstall.rs)
    #[cfg(feature = "ic7300")] timing::main_started(vm);
    arm_probes(vm);
    #[cfg(feature = "ic7610-gate-trace")] ic7610_diag::protect();
    println!("icom-hv: main image running; budget {} s", main_budget_s());
    #[cfg(feature = "ic9700")] timeline::main_image(guest_ns(vm, vm.t_main));
    #[cfg(feature = "test-wdt-recovery")] { wdt_recovery::context(guest_ns(vm, now()), radio::MAIN_ENTRY); wdt_recovery::event("stock-main"); }
    #[cfg(feature = "test-txcheck")] { txcheck::context(guest_ns(vm, now())); txcheck::event("stock-main"); }
}

/// A checkpoint in the housekeeping tick: the time since the last one
/// (`Vm::hk_last`) is charged to `name`, and the slowest part of the tick
/// is kept by name (`Vm::hk_worst`) for the culprit table. The tick as a
/// whole used to be charged to "housekeeping" (11 Dec: 3,251 events a run
/// over 1 ms, longest 10.7 ms, under OHS M1) and nothing said which part,
/// so the table could not answer the one question it exists for. Marks
/// rather than a wrapper per call, so every statement between two marks
/// is covered and nothing in the tick can go unnamed; a counter read a
/// mark, ten times a second.
macro_rules! hk_mark {
    ($vm:expr, $name:literal) => {{
        let t1 = now();
        let dt = t1 - $vm.hk_last;
        $vm.hk_last = t1;
        if dt > $vm.hk_worst.0 { $vm.hk_worst = (dt, concat!("housekeeping: ", $name)); }
    }};
}

/// The housekeeping tick: watchdog, ZRST, PC sample, budget.
fn housekeeping(vm: &mut Vm, f: &Frame, t: u64) {
    vm.hk_last = now();
    #[cfg(feature = "fwmod-flow")]
    fwmod_flow::tick(vm, f, t);
    #[cfg(all(feature = "ic7610-dual", feature = "qemu", not(feature = "snapshot")))] display::main_status(vm, f, t);
    #[cfg(feature = "ic7300")] timing::sample(vm);
    #[cfg(all(feature = "ic7300", feature = "net", feature = "pi400"))]
    netlink::status(&vm.board);
    boottimes::sample(vm,t);
    hk_mark!(vm, "boottimes");
    #[cfg(feature = "test-subcpu-knobs")] subcpu_soak(vm, t);
    #[cfg(feature = "ic9700-regrank")] regrank::service(vm, t);
    #[cfg(all(feature="net",feature="pi400"))] {
        let f=arch::cntfrq_el0();if bcm2710_net::progress::may_feed(t/f*1_000_000+t%f*1_000_000/f) {watchdog::arm(15);}
    }
    #[cfg(not(all(feature="net",feature="pi400")))] watchdog::arm(15);
    hk_mark!(vm, "watchdog");
    #[cfg(all(feature = "net", feature = "pi400"))] bcm2710_net::links::TICK_AT.store(t, core::sync::atomic::Ordering::Relaxed); // core 0 alive, for the trial watch
    #[cfg(not(feature = "ic9700-sat-test"))]
    #[cfg(not(feature = "ic9700-modechange-trace"))]
    console_input(vm, t);
    hk_mark!(vm, "console input");
    if vm.n_pcs < vm.pcs.len() {
        vm.pcs[vm.n_pcs] = f.pc();
        vm.n_pcs += 1;
    }
    pointer_input(vm, t);
    hk_mark!(vm, "pointer input");
    #[cfg(feature = "qemu-civ")]
    qemu_civ::drain(vm);
                                                         #[cfg(all(feature = "net", feature = "pi400", not(feature = "ic7610")))]                              netclock::tick(vm, t);
    hk_mark!(vm, "netclock");
    #[cfg(feature = "card")]
    card::tick(vm, t);
    hk_mark!(vm, "card");
    #[cfg(feature = "picked")]
    picked::tick(vm, t);
    #[cfg(feature = "net")]
    fwup::tick(vm);
    hk_mark!(vm, "fwup");
    // The picked image never calls finish during normal coverage. Emit a
    // small current window while it runs, so the live log has timing evidence.
    #[cfg(feature = "ic9700")]
    if vm.phase == Phase::Main {
        if let Some((from, to, mean)) = vm.ui_rate.sample(t - vm.t_main, vm.freq) {
            println!("icom-hv: UI ticks a second from {from} s to {to} s: mean {mean}");
            // Module standby (rza1 mstp.rs): accesses refused so far.
            let soc = &vm.board.soc;
            if let Some((addr, write)) = soc.stopped_first {
                println!("icom-hv: module standby: {} accesses to stopped modules, the first a {} at {addr:#010x}",
                         soc.stopped_accesses, if write { "write" } else { "read" });
            }
        }
    }
    #[cfg(feature = "observer-pi")]
    observer_pi::tick(vm);
    hk_mark!(vm, "ui rate");
    if vm.phase == Phase::Main {
        #[cfg(not(feature = "ic7610-dual"))] present_lcd(vm, t);
        hk_mark!(vm, "present lcd");
        // The LCD at the times the QEMU reference captures it
        // (private/ref/fb/fb_Ns.png), and a few more, for the comparison.
        let ms = us(t - vm.t_main, vm.freq) / 1000;
        if let Some(&at) = LCD_DUMPS_MS.get(vm.lcd_dumps) {
            if ms >= at {
                vm.lcd_dumps += 1;
                dump_lcd(vm, ms);
                hk_mark!(vm, "lcd dump");
            }
        }
        // Diagnostics retain the fault and keep the control/panel workers
        // available; the guest remains in its own exception handler.
        #[cfg(not(feature="pidebug"))] crash_checks(vm, f, t);
        hk_mark!(vm, "crash checks");
    }
    #[cfg(all(feature = "ic7610-dual", feature = "qemu", not(feature = "snapshot")))]
    let base_expired = guest_ns(vm, t) > BASE_BUDGET_S * 1_000_000_000;
    #[cfg(not(all(feature = "ic7610-dual", feature = "qemu", not(feature = "snapshot"))))]
    let base_expired = t - vm.t_entry > BASE_BUDGET_S * vm.freq;
    match vm.phase {
        Phase::Base if base_expired => {
            finish(vm, f, "base.dat did not reach the jump in time")
        }
        Phase::Main if t - vm.t_main > main_budget_s() * vm.freq => finish(vm, f, "main-image budget spent"),
        _ => {}
    }
    hk_mark!(vm, "budget");
}

/// The standalone SAT harness polls at device deadlines; ordinary images
/// retain housekeeping's UART cadence and reset/snapshot handling.
fn console_input(vm: &mut Vm, _t: u64) {
    while let Some(c) = uart::try_getc() {
        #[cfg(feature = "ic9700-modechange-trace")]
        let _t = now();
        #[cfg(feature = "ic9700-sat-test")] sat_test::byte(vm, c, _t);
        #[cfg(feature = "qemu-civ")] qemu_civ::byte(vm, c);
        #[cfg(feature = "qemu-dd")] qemu_dd::byte(vm, c);
        vm.zrst = (vm.zrst << 8) | c as u32;
        #[cfg(feature = "ic705-subcpu-stress")]
        subcpu_stress::command(vm);
        #[cfg(feature="snapshot")] snapshot::command(vm.zrst);
        #[cfg(feature="snapshot-test")] snapshot::test_command(vm.zrst);
        if vm.zrst == u32::from_be_bytes(*b"ZRST") {
            println!("icom-hv: ZRST");
            #[cfg(feature = "card")] card::before_reset(vm);
            #[cfg(feature = "picked")] picked::before_reset(vm);
            watchdog::reset();
        }
    }
    #[cfg(feature = "qemu-dd")] qemu_dd::drain(vm);
}

/// Catching a crash the guest never tells EL2 about (notes/fwtry.md): an
/// AArch32 EL1 guest's own undefined-instruction, prefetch-abort and
/// data-abort exceptions go to its own vectors, not EL2 - HCR_EL2 does not
/// route them here (hv_main's set-up traps CP15, debug and the SoC, not
/// synchronous exceptions generally), so nothing in hv_trap ever sees one
/// taken. What the housekeeping tick already has for free - the frame of
/// whichever exit last reached EL2, sampled ten times a second whether or
/// not the guest is doing anything in particular - is enough: a mode and a
/// "last UI tick" timestamp, no new trap and no breakpoint spent. Called
/// only in Phase::Main, from one place, so it costs nothing before the
/// radio's own code is running and nothing in the MMIO/CP15 hot path the
/// fastpath branch is working on.
#[cfg(not(feature="pidebug"))]
fn crash_checks(vm: &mut Vm, f: &Frame, t: u64) {
    use hv_core::crash::Reason;
    // The standalone RAM-card runner uses instruction-clock QEMU and
    // stolen-time. Charge silence to the same clock as its device timers.
    #[cfg(any(feature = "qemu-sd", all(feature = "ic7610-dual", feature = "qemu", not(feature = "snapshot"))))]
    let (t, freq) = (guest_ns(vm, t), 1_000_000_000);
    #[cfg(not(any(feature = "qemu-sd", all(feature = "ic7610-dual", feature = "qemu", not(feature = "snapshot")))))]
    let freq = vm.freq;
    #[cfg(feature = "ic9700")] ohs_check(vm, f); if let Some(reason) = vm.crash_watch.sample(f.spsr, t, freq) {
        finish(vm, f, match reason {
            Reason::Undefined => "the guest is in its own undefined-instruction handler",
            Reason::Abort => "the guest is in its own abort handler",
            Reason::Silent => "apparent lock-up: no UI tick for 3 s",
        });
    }
}

/// `vm.crash_watch`'s silence clock matches whichever clock feeds it above
/// (`guest_ns` under qemu-sd / ic7610-dual+qemu, raw host ticks otherwise).
/// A span already excluded from the *guest* clock (a companion core's
/// measured cost, the LCD compose step) leaves no gap on a guest-ns
/// silence clock on its own, because that clock did not advance during
/// it; `pause`-ing it there too, with a *host*-tick cost, drives it out of
/// step with guest_ns by exactly the host/guest divergence such a span
/// creates. A QEMU C5517 boot measured at up to 140 s of real host time
/// (the guest clock paused for all of it) was enough drift that the watch
/// read "apparent lock-up: no UI tick for 3 s" on a guest that was, in its
/// own time, nowhere near its 3 s liveness deadline (icom-hv task
/// c55coemu, 13 Dec 2026). On the host-tick clock the exclusion is still
/// needed, exactly as before `main_budget_s()`'s own fix for the same cause.
fn exclude_from_crash_watch(vm: &mut Vm, cost: u64) {
    #[cfg(not(any(feature = "qemu-sd", all(feature = "ic7610-dual", feature = "qemu", not(feature = "snapshot")))))]
    vm.crash_watch.pause(cost);
    #[cfg(any(feature = "qemu-sd", all(feature = "ic7610-dual", feature = "qemu", not(feature = "snapshot"))))]
    let _ = (vm, cost);
}

/// `DvDsp::boot_burst`'s hook onto the Pi's *hardware* watchdog
/// (`host::watchdog`, a third, separate liveness mechanism from the
/// software wall-budget/crash-watch `exclude_from_crash_watch` and
/// `exclude_from_wall_budget` already protect). Unlike those two, the
/// hardware timer has no notion of "excluded": it resets the whole board
/// through zboot if nothing feeds it for ~15-20 s
/// (`host::bcm2711::watchdog`, `notes/net.md`), and the housekeeping tick
/// that normally feeds it (`housekeeping`, below) is not reached at all
/// while `boot_burst`'s loop blocks main for the C5517's ~140 s real-time
/// boot - so on real Pi hardware the board always reset about 24 s in
/// before this existed (`~/.config/ohs/hv-dv-real-dsp.md`, "Pi path", 13
/// Dec 2026). `boot_burst` only calls this once a slice has actually
/// retired a DSP instruction (`should_feed_burst_watchdog`), so a genuine
/// hang inside the burst - hv's own interpreter stuck, not the DSP merely
/// taking its documented real time - still starves this exactly as it
/// would starve the ordinary per-tick feed below, and the hardware
/// watchdog still resets the board for it.
///
/// Mirrors `housekeeping`'s own feed condition exactly (core-3 progress
/// gates the net+pi400 build the same way in both places) rather than
/// feeding unconditionally here: the burst should not get an easier bar
/// to clear than ordinary operation just because it is also excluded from
/// the software watches.
#[cfg(feature = "dsp-c5517")]
fn feed_burst_watchdog() {
    #[cfg(all(feature = "net", feature = "pi400"))]
    {
        let t = now();
        let f = arch::cntfrq_el0();
        if bcm2710_net::progress::may_feed(t / f * 1_000_000 + t % f * 1_000_000 / f) {
            watchdog::arm(15);
        }
    }
    #[cfg(not(all(feature = "net", feature = "pi400")))]
    watchdog::arm(15);
}

/// The pointer's fpctl lines (input::QUEUE, from the gestures on core 1),
/// taken at the housekeeping tick and never otherwise: the queue is not
/// polled, and a line costs core 0 a parse and a model update ten times a
/// second at most. They go through `Fpctl` exactly as a network client's
/// would, so a pointer is just another fpctl client. Then the panel's
/// state goes back for the renderer to draw (input::share::PANEL): keys
/// down, from whichever client, and the pots' values.
fn pointer_input(vm: &mut Vm, t: u64) {
    let now_ns = guest_ns(vm, t);
    let (mut lines, mut errors) = (0u32, 0u32);
    let mut panel = vm.board.panel();
    // While a reply is deferred (a `tap` waiting out its 150 ms), lines
    // stay in the queue rather than piling up in fpctl's buffer, so its
    // input never has to refuse part of one.
    while !vm.fpctl.waiting() {
        // The pointer's lines, then the stream controller's (core 3's).
        let Some((q, line)) = input::QUEUE.front().map(|l| (&input::QUEUE, l)).or_else(|| input::DECK.front().map(|l| (&input::DECK, l))) else { break };
        let mut buf = [0u8; input::spsc::LINE + 1];
        buf[..line.len()].copy_from_slice(line);
        buf[line.len()] = b'\n';
        let mut refused = false;
        vm.fpctl.input(now_ns, &mut panel, &buf[..line.len() + 1], &mut |reply| {
            #[cfg(feature = "qemu-civ")]
            println!("IHV-FP {reply}");
            refused |= reply.starts_with("err");
        });
        errors += refused as u32;
        if let Some(e) = vm.input_log.get_mut((vm.input_lines + lines) as usize) {
            let ms = us(t - vm.t_main.max(vm.t_entry), vm.freq) / 1000;
            *e = (ms as u32, [0; input::spsc::LINE], line.len() as u8, refused);
            e.1[..line.len()].copy_from_slice(line);
        }
        q.pop();
        lines += 1;
    }
    vm.fpctl.step(now_ns, &mut panel, &mut |reply| {
        #[cfg(feature = "qemu-civ")]
        println!("IHV-FP {reply}");
        if reply.starts_with("err") {
            errors += 1;
        }
    });
    let mut keys = 0u64;
    for id in 0..panel.tables().keys.len().min(64) {
        keys |= (panel.key_down(id) as u64) << id;
    }
    let mut pots = [0u8; 7];
    let n = panel.tables().pots.len().min(pots.len());
    for (id, v) in pots[..n].iter_mut().enumerate() {
        *v = panel.pot_value(id).unwrap_or(0);
    }
    input::share::PANEL.publish(keys, &pots[..n]);
    input::share::PANEL.publish_leds(panel.leds());
    vm.input_lines += lines;
    vm.input_errors += errors;
    // POWER is a line into the CPU rather than a report bit.
    vm.board.apply_lines(&Ctx { now_ns }, &mut guest_ram());
}

/// The guest's LCD plane, as VDC5 scans it out: the topmost layer, if it
/// is the RGB565 plane the radio's panel takes, as a slice of guest RAM.
fn lcd_plane(vm: &Vm) -> Option<(rza1::vdc5::Layer, &'static [u8])> {
    let l = *vm.board.soc.dev.vdc5.scanout().top()?;
    if l.format != rza1::vdc5::PixelFormat::Rgb565 || l.width < radio::LCD_WIDTH || l.height < radio::LCD_HEIGHT {
        return None;
    }
    let len = l.stride * (radio::LCD_HEIGHT - 1) + radio::LCD_WIDTH * 2;
    let off = l.addr.checked_sub(guest().memory.map.ram.0)?;
    if off as u64 + len as u64 > guest().memory.map.ram.1 as u64 {
        return None;
    }
    Some((l, unsafe { core::slice::from_raw_parts((ram_pa() + off as u64) as *const u8, len as usize) }))
}

/// What the control port's `read lcd` serves when no single plane is the
/// screen: the planes composed (rza1 `Scanout::compose_rgb565`), RGB565,
/// `LCD_WIDTH * 2` bytes a row.
#[cfg(not(feature = "ic7610-dual"))]
static mut LCD_READBACK: [u8; (radio::LCD_WIDTH * radio::LCD_HEIGHT * 2) as usize] =
    [0; (radio::LCD_WIDTH * radio::LCD_HEIGHT * 2) as usize];

/// The LCD as the panel shows it, for the control port (fw_try's shots and
/// assertions): (row stride, pixels). A single full-screen plane - the
/// stock firmwares' GR2 - is read in place, as before. A picture split
/// across planes (the replacement firmware's LayeredScreen: GR2 the upper UI, GR3 the
/// lower sheet, GR0/GR1 the waterfall ring, each shorter than the panel)
/// is composed into LCD_READBACK a slice a tick (`lcd_compose_step`); reading the topmost plane
/// alone gave no picture at all there (it is shorter than the panel, so
/// lcd_plane refused it) and the control port kept serving whichever
/// full-screen frame came last - a menu or notice, never the main page.
/// None until something is shown.
#[cfg(not(feature = "ic7610-dual"))]
fn lcd_readback(vm: &Vm) -> Option<(u32, &'static [u8])> {
    let s = vm.board.soc.dev.vdc5.scanout();
    let size = (radio::LCD_WIDTH, radio::LCD_HEIGHT);
    if s.single_plane(radio::LCD_ORIGIN, size).is_some() {
        return lcd_plane(vm).map(|(l, p)| (l.stride, p));
    }
    if s.top().is_none() && s.fills.iter().all(Option::is_none) {
        return None;
    }
    // Composed a slice at a time by `lcd_compose_step`, never here: this
    // was called twice a tick (present_lcd, and fwup's publish for the
    // control port), and each whole compose of the replacement firmware's layered
    // screen cost about 5.3 ms at EL2 - a 10.7 ms pause of the guest ten
    // times a second (11 Dec, M1 643 on the Pi 4) that the radio, which
    // composes in VDC5's hardware, never has.
    #[allow(static_mut_refs)]
    let out = unsafe { &LCD_READBACK[..] };
    Some((radio::LCD_WIDTH * 2, out))
}

/// Panel rows composed in one step of `lcd_compose_step`, and the EL2 time
/// a tick may spend on them before stopping: the guest's UI tick is
/// 250 us and one held off longer misses its compare (present_lcd's
/// comment), so a tick's slice stays well under it. The rest of the panel
/// follows on later ticks; the readback is a view of the panel for HDMI
/// and the control port, where a stalled guest changes what it does.
/// On the Pi 4 a pass over the replacement firmware's layered screen then takes about
/// 2 s (11 Dec: 121 passes in a 300 s M1 run, longest tick's share
/// 149 us): HDMI and `read lcd` follow the guest that much later, but
/// they are hv's view of the panel, not anything the guest can see.
#[cfg(all(not(feature = "ic7610-dual"), not(feature = "qemu-sd")))]
const LCD_COMPOSE_ROWS: usize = 4;
#[cfg(all(not(feature = "ic7610-dual"), not(feature = "qemu-sd")))]
const LCD_COMPOSE_US: u64 = 120;
// On the QEMU gate there is no real radio to stay in step with, and the
// gate judges the composed picture, not timing, so compose the whole panel
// each housekeeping tick. A shot the gate pmemsaves (ctl::LCD) is then at
// most one tick stale, never a partial pass from several ticks ago - which
// otherwise let a picture check silently compare a stale frame (e.g. a
// waterfall palette swap not yet reached by the 4-row/tick budget). The
// slice budget above exists only to keep the real-time Pi targets from
// pausing the guest; both whole-panel constants are QEMU-only.
#[cfg(all(not(feature = "ic7610-dual"), feature = "qemu-sd"))]
const LCD_COMPOSE_ROWS: usize = radio::LCD_HEIGHT as usize;
#[cfg(all(not(feature = "ic7610-dual"), feature = "qemu-sd"))]
const LCD_COMPOSE_US: u64 = 1_000_000;

/// Compose panel rows `rows` of a layered screen into LCD_READBACK.
#[cfg(not(feature = "ic7610-dual"))]
fn lcd_compose_rows(vm: &Vm, rows: core::ops::Range<usize>) {
    let s = vm.board.soc.dev.vdc5.scanout();
    let (base, len) = (guest().memory.map.ram.0, guest().memory.map.ram.1);
    // The guest draws its frame buffers uncached (as VDC5 reads them); our
    // view is cached, so drop any line an earlier read left behind - for
    // the rows about to be read only, not each plane's whole span.
    // A plane's lines need not be in order (a frame loop, or lines read
    // downwards), so each is cleaned where `line_offset` puts it.
    for l in s.layers.iter().flatten() {
        let ly0 = (rows.start as i64 + radio::LCD_ORIGIN.1 as i64 - l.v_start as i64).clamp(0, l.height as i64) as u32;
        let ly1 = (rows.end as i64 + radio::LCD_ORIGIN.1 as i64 - l.v_start as i64).clamp(0, l.height as i64) as u32;
        let Some(off) = l.base().checked_sub(base) else { continue };
        if off as u64 + l.span() as u64 > len as u64 { continue; }
        for ly in ly0..ly1 {
            let from = l.line_offset(ly) as u64;
            let n = (l.line_bytes() as u64).min(l.span() as u64 - from.min(l.span() as u64));
            hv_core::arch::dc_civac_range(ram_pa() + off as u64 + from, n);
        }
    }
    #[allow(static_mut_refs)]
    let out = unsafe { &mut LCD_READBACK[..] };
    s.compose_rgb565_rows(radio::LCD_ORIGIN, (radio::LCD_WIDTH, radio::LCD_HEIGHT), rows, out, |addr, n| {
        let off = addr.checked_sub(base)?;
        if off as u64 + n as u64 > len as u64 {
            return None;
        }
        Some(unsafe { core::slice::from_raw_parts((ram_pa() + off as u64) as *const u8, n) })
    }, |plane| vm.board.soc.dev.vdc5_clut.colors(plane, vm.board.soc.dev.vdc5.clut_banks5()[plane as usize]));
}

/// Whether the panel is a layered screen, read back by composing.
#[cfg(not(feature = "ic7610-dual"))]
fn lcd_layered(vm: &Vm) -> bool {
    let s = vm.board.soc.dev.vdc5.scanout();
    s.single_plane(radio::LCD_ORIGIN, (radio::LCD_WIDTH, radio::LCD_HEIGHT)).is_none()
        && (s.top().is_some() || s.fills.iter().any(Option::is_some))
}

/// The housekeeping tick's share of composing a layered screen: rows from
/// where the last tick stopped, LCD_COMPOSE_ROWS at a time, until
/// LCD_COMPOSE_US is spent or the whole panel has been done once.
#[cfg(not(feature = "ic7610-dual"))]
fn lcd_compose_step(vm: &mut Vm) {
    if !lcd_layered(vm) { return; }
    let h = radio::LCD_HEIGHT as usize;
    let (t0, budget) = (now(), LCD_COMPOSE_US * vm.freq / 1_000_000);
    let mut done = 0;
    while done < h {
        let r0 = vm.lcd_row;
        let r1 = (r0 + LCD_COMPOSE_ROWS).min(h);
        lcd_compose_rows(vm, r0..r1);
        done += r1 - r0;
        vm.lcd_row = if r1 == h { vm.lcd_composed += 1; 0 } else { r1 };
        if now() - t0 >= budget { break; }
    }
    vm.lcd_slice_max = vm.lcd_slice_max.max(now() - t0);
}

/// The whole layered screen now, for a dump: rare, and asked for.
#[cfg(not(feature = "ic7610-dual"))]
fn lcd_compose_all(vm: &Vm) {
    if lcd_layered(vm) { lcd_compose_rows(vm, 0..radio::LCD_HEIGHT as usize); }
}

/// Tell the renderer which VDC5 planes the panel shows, and where they
/// are in host memory: after every VDC5 write (a homebrew app flips GR3
/// between its two buffers that way, and the renderer must follow at
/// once, not at the next tick) and from the housekeeping tick.
#[cfg(feature = "rendering")]
fn publish_lcd(vm: &Vm) { #[cfg(feature = "ic7610-dual")] { if guest().id.0 == 0 { return; } if guest().id.0 == 1 { display::publish_lcd(vm); return; } }
    // The 7610's compositor (gfx3d compose_7610) has its own from_vdc5,
    // reached through display::publish_lcd above; this one places planes
    // on the panel and paints the base colours VDC5 paints (Table 35.18).
    #[cfg(not(feature = "ic7610-dual"))]
    {
        let s = vm.board.soc.dev.vdc5.scanout();
        // A scanout the GPU compositor's layers cannot express (frame
        // loops, lines read downwards, chroma key, premultiplied alpha,
        // OIR...) is shown as rza1 composes it: LCD_READBACK, one plain
        // RGB565 layer over the panel. It follows the guest a compose pass
        // late (lcd_compose_step), as `read lcd` does.
        if !s.plain() {
            #[allow(static_mut_refs)]
            let pa = unsafe { LCD_READBACK.as_ptr() } as usize;
            let (w, h) = (radio::LCD_WIDTH, radio::LCD_HEIGHT);
            let mut layers: gfx::compose::Layers = [None; gfx::compose::MAX_LAYERS];
            layers[0] = Some(gfx::compose::Layer { pa, stride: w * 2, w, h, format: gfx::compose::Format::Rgb565,
                blend: false, x: 0, y: 0, swap: 6, alpha: None, palette: 0 });
            gfx::share::LCD.publish(&layers);
            return;
        }
        let layers = gfx::compose::from_vdc5_clut(&s, radio::LCD_ORIGIN,
                                             (radio::LCD_WIDTH, radio::LCD_HEIGHT), guest().memory.map.ram.0,
                                             ram_pa() as usize, guest().memory.map.ram.1,
                                             |plane| vm.board.soc.dev.vdc5_clut.colors(plane, vm.board.soc.dev.vdc5.clut_banks5()[plane as usize]).as_ptr() as usize);
        gfx::share::LCD.publish(&layers);
    }
}

/// VDC5 programming in hv's log, for tests that read it (`read log`) and
/// for anyone comparing hv's panel with a radio's: a `vdc5:` line per
/// plane whenever the planes' layout changes - not on a flip or a scroll,
/// which move only frame addresses, nor on a fade's step - and a
/// `vdc5-update:` line the first time each plane is sent each combination
/// of GRn_UPDATE requests, which is what says whether a driver relies on
/// IBUS_VEN alone to move a frame base (the manual says FLM2 needs P_VEN
/// too). The device's own trace (rza1 `Vdc5::trace`) has every write.
#[cfg(not(feature = "ic7610-dual"))]
fn vdc5_log(vm: &mut Vm) {
    use rza1::vdc5::{Trace, BLOCKS, TRACE_LEN};
    let v = &vm.board.soc.dev.vdc5;
    let from = vm.vdc5_traced.max(v.traced().saturating_sub(TRACE_LEN as u64));
    for i in from..v.traced() {
        if let Trace::Write { frame, offset, size: 4, value } = v.trace_entry(i) {
            let Some(p) = BLOCKS.iter().position(|&b| b == offset) else { continue };
            let combo = (value & 1 | (value >> 3) & 2 | (value >> 6) & 4) as usize;
            if combo != 0 && vm.vdc5_requests[p] & (1 << combo) == 0 {
                vm.vdc5_requests[p] |= 1 << combo;
                println!("vdc5-update: plane {p} requests {:#05x} first in frame {frame}", value & 0x111);
            }
        }
    }
    vm.vdc5_traced = v.traced();
    let s = v.scanout();
    if vm.vdc5_shape == Some(s.shape()) { return; }
    vm.vdc5_shape = Some(s.shape());
    println!("vdc5: layout changed in frame {}, {} plane(s), plain {}", v.frames,
        s.layers.iter().flatten().count(), s.plain());
    for (i, l) in s.layers.iter().enumerate() {
        if let Some(f) = s.fills[i] { println!("vdc5: plane {i} base colour {:06x}", f.colour); }
        let Some(l) = l else { continue };
        println!("vdc5: plane {i} {:?} {:?} {:08x} stride {} {}x{} at ({}, {}) swap {} loop {} down {} skip {} key {:?} alpha {:?} premul {}",
            l.sel, l.format, l.addr, l.stride, l.width, l.height, l.h_start, l.v_start, l.swap,
            l.loop_lines, l.lines_down, l.skip, l.key, l.alpha, l.premultiplied);
    }
}

/// Stripes of the LCD plane `present_lcd` hashes in turn, one a tick.
const LCD_STRIPES: usize = 4;

/// A 64-bit FNV-1a over 8-byte words (the tail bytewise): only for "did
/// this change", where a CRC's properties buy nothing and its table walk
/// a byte at a time cost a millisecond a plane.
fn word_hash(b: &[u8]) -> u64 {
    let mut h = 0xcbf2_9ce4_8422_2325u64;
    let mut words = b.chunks_exact(8);
    for w in &mut words {
        h = (h ^ u64::from_le_bytes(w.try_into().unwrap_or([0; 8]))).wrapping_mul(0x0100_0000_01b3);
    }
    for &x in words.remainder() {
        h = (h ^ x as u64).wrapping_mul(0x0100_0000_01b3);
    }
    h
}

/// Copy the LCD to HDMI (from the housekeeping tick, never a trap).
fn present_lcd(vm: &mut Vm, t: u64) {
    #[cfg(not(feature = "ic7610-dual"))]
    {
        // VDC5 scans these planes out in hardware for free; composing
        // them here stands in for that scanout and is never ARM work on
        // the radio, so it must not be ARM time in hv either - the same
        // reasoning `steal`'s companion-CPU exclusion already uses for
        // the real SUB/front-panel chips. Unlike that debt, this is not
        // gated by `stolen-time`: a stock single-plane screen never calls
        // `lcd_compose_step` at all (`lcd_layered` is false), so nothing
        // changes for the common case, but a layered screen (the replacement firmware's
        // GR2+GR3) must not pay ARM-visible time for a step the silicon
        // does not have. Recorded here, excluded in `steal()` once this
        // tick's housekeeping has handed every device its reading: undoing
        // it earlier would move `vm.clock`'s origin past a `t` already used
        // for this tick's `guest_ns`, which the clock's ordering rule forbids.
        let t0 = now();
        lcd_compose_step(vm);
        vm.compose_ticks += now() - t0;
        vdc5_log(vm);
    }
    hk_mark!(vm, "lcd compose");
    #[cfg(feature = "ic9700")] timeline::audio(guest_ns(vm, t), &vm.board.parts.audio);
    #[cfg(not(feature = "ic7610-dual"))]
    let Some((stride, plane)) = lcd_readback(vm) else { return };
    #[cfg(feature = "ic7610-dual")]
    let Some((stride, plane)) = lcd_plane(vm).map(|(l, p)| (l.stride, p)) else { return };
    if vm.lcd_first_drawn.is_none() && plane.iter().any(|&b| b != 0) {
        vm.lcd_first_drawn = Some(t);
        #[cfg(feature = "ic9700")] timeline::picture(guest_ns(vm, t));
        boottimes::mark(cardstore::boots::LCD,t);
        println!("icom-hv: the LCD plane has something on it, {} ms into the main image", us(t - vm.t_main, vm.freq) / 1000);
    }
    #[cfg(feature = "rendering")]
    publish_lcd(vm);
    // Whether the LCD changed, a stripe of it per tick. This was a CRC-32
    // of the whole 255 KB plane, byte by byte, ten times a second: over
    // 1 ms at EL2 each time, and a UI tick held off that long misses its
    // compare and waits out MTU2's 2 ms wrap - about 160 ticks a second,
    // the gap between the board's 3,836 and QEMU's 4,000. A quarter of the
    // rows, hashed a word at a time, is a few tens of microseconds; a
    // change is seen within 0.4 s rather than 0.1 s.
    let k = vm.lcd_stripe;
    vm.lcd_stripe = (k + 1) % LCD_STRIPES;
    let rows = radio::LCD_HEIGHT as usize;
    let stride = stride as usize;
    let (r0, r1) = (k * rows / LCD_STRIPES, (k + 1) * rows / LCD_STRIPES);
    let h = word_hash(&plane[r0 * stride..(r1 * stride).min(plane.len())]);
    hk_mark!(vm, "lcd first drawn, hash");
    if h != vm.lcd_hash[k] {
        vm.lcd_hash[k] = h;
        vm.lcd_changed = Some(t);
        vm.lcd_changes += 1;
    }
    if let Some(lcd) = vm.lcd.as_mut() {
        let t = now();
        // On the Pi 400 a quarter of the LCD a tick, the stripe just
        // hashed: the whole plane's compare and copy into the 1080p
        // framebuffer took about 0.5 ms at EL2 (22 Nov), longer than the
        // UI tick's 250 us, so the guest missed one compare every tick and
        // waited out MTU2's 2 ms wrap: 3,918 UI ticks a second, not 4,000.
        // The Zero is left drawing it whole, as its measurements were made.
        #[cfg(feature = "pi400")]
        lcd.present_part(plane, stride, k, LCD_STRIPES);
        #[cfg(feature = "pi400")]
        hk_mark!(vm, "lcd hdmi copy");
        #[cfg(not(feature = "pi400"))]
        lcd.present(plane, stride);
        vm.lcd_ticks += now() - t;
    }
}

/// The LCD plane over the serial line, for tools/fb_serial.py to turn
/// into a PNG: PackBits on 16-bit pixels (a byte n < 128: n + 1 literal
/// pixels follow; n >= 128: the next pixel n - 126 times), in hex lines.
/// The UI is mostly flat fills, so this is a fraction of the 255 KB
/// plane, which at 921600 baud would hold the line for six seconds as hex.
fn dump_lcd(vm: &Vm, label_ms: u64) {
    dump_lcd_to(vm, label_ms, &mut |a| println!("{a}"));
}

/// The same lines to `out` (the debugger's `monitor lcd` sends them to
/// GDB's console).
fn dump_lcd_to(vm: &Vm, label_ms: u64, out: &mut dyn FnMut(core::fmt::Arguments)) {
    #[cfg(not(feature = "ic7610-dual"))]
    lcd_compose_all(vm);
    #[cfg(not(feature = "ic7610-dual"))]
    let frame = lcd_readback(vm);
    #[cfg(feature = "ic7610-dual")]
    let frame = lcd_plane(vm).map(|(l, p)| (l.stride, p));
    let Some((stride, plane)) = frame else {
        out(format_args!("icom-hv: no LCD frame to dump"));
        return;
    };
    let (w, h) = (radio::LCD_WIDTH as usize, radio::LCD_HEIGHT as usize);
    #[cfg(not(feature = "ic7610-dual"))]
    let addr = vm.board.soc.dev.vdc5.scanout().single_plane(radio::LCD_ORIGIN, (radio::LCD_WIDTH, radio::LCD_HEIGHT)).map_or(0, |l| l.addr);
    #[cfg(feature = "ic7610-dual")]
    let addr = vm.board.soc.dev.vdc5.scanout().top().map_or(0, |l| l.addr);
    // Zero identifies composed pixels, rather than a guest framebuffer.
    out(format_args!("icom-hv: fb begin {label_ms} ms {addr:#010x} {} {} {}", stride, w, h));
    let mut line = heapless_line();
    let emit = |b: u8, line: &mut Line, out: &mut dyn FnMut(core::fmt::Arguments)| {
        let _ = write!(line, "{b:02x}");
        if line.len >= 120 {
            out(format_args!("FBX {}", line.as_str()));
            line.clear();
        }
    };
    let px = |i: usize| {
        let (y, x) = (i / w, i % w);
        let o = y * stride as usize + x * 2;
        u16::from_le_bytes([plane[o], plane[o + 1]])
    };
    let n = w * h;
    let mut i = 0;
    let mut crc = 0u32;
    for y in 0..h {
        crc = crc32::update(crc, &plane[y * stride as usize..y * stride as usize + w * 2]);
    }
    while i < n {
        let mut run = 1;
        while i + run < n && run < 129 && px(i + run) == px(i) {
            run += 1;
        }
        if run >= 2 {
            emit((run + 126) as u8, &mut line, out);
            for b in px(i).to_le_bytes() {
                emit(b, &mut line, out);
            }
            i += run;
            continue;
        }
        let mut lit = 1;
        while i + lit < n && lit < 128 && !(i + lit + 1 < n && px(i + lit) == px(i + lit + 1)) {
            lit += 1;
        }
        emit((lit - 1) as u8, &mut line, out);
        for j in i..i + lit {
            for b in px(j).to_le_bytes() {
                emit(b, &mut line, out);
            }
        }
        i += lit;
    }
    if line.len > 0 {
        out(format_args!("FBX {}", line.as_str()));
    }
    out(format_args!("icom-hv: fb end {crc:08x}"));
}

/// The QEMU final report exposes the same read-only snapshot as TCP perf.
#[cfg(feature = "qemu")]
fn perf_uart() {
    struct Lines { bytes: [u8; 512], n: usize }
    impl core::fmt::Write for Lines {
        fn write_str(&mut self, s: &str) -> core::fmt::Result {
            for b in s.bytes() {
                if b == b'\n' {
                    let line = core::str::from_utf8(&self.bytes[..self.n]).map_err(|_| core::fmt::Error)?;
                    println!("{line}"); self.n = 0;
                } else {
                    if self.n == self.bytes.len() { return Err(core::fmt::Error); }
                    self.bytes[self.n] = b; self.n += 1;
                }
            }
            Ok(())
        }
    }
    drop(PerfExit);
    let _ = hv_core::perf::report(&mut Lines { bytes: [0; 512], n: 0 }, radio::NAME);
}

fn finish(vm: &mut Vm, f: &Frame, why: &str) -> ! {
    #[cfg(feature = "fwmod-flow")]
    fwmod_flow::finish(vm);
    #[cfg(feature = "ic7300")] vm.clock.pause(now());
    #[cfg(feature = "ic7300")] timing::pause(vm);
    #[cfg(feature = "qemu")] perf_uart();
    boottimes::sample(vm,now());
    boottimes::report();
    #[cfg(feature="pidebug")] if why!="main-image budget spent" {debug::fatal(vm,f);}
    let t = now();
    #[cfg(feature = "fast-check")]
    check_cpacr(vm);
    println!("icom-hv: stopping: {why}");
    println!("icom-hv: GIC {}", vm.board.soc.gic.state());
    // The ARM's clock now, against the start's: the VideoCore lowers it
    // when the SoC runs hot or the supply sags, and every cost in the
    // report scales with it.
    println!("icom-hv: CPU {} MHz at the end; VideoCore: throttled {:#x?}, SoC {:?} mC",
             cpu_mhz(vm.freq), host::mbox::throttled(), host::mbox::temperature_mc());
    println!("icom-hv: PC {:#010x} CPSR {:#x} SCTLR {:#x} VBAR {:#x}",
             f.pc(), f.spsr, arch::sctlr_el1(), arch::vbar_el1());
    // Where the guest's own last abort or undefined instruction came from
    // (the AArch64 views of its banked registers: LR_abt X20, LR_und X22).
    let far = arch::far_el1();
    println!("icom-hv: guest DFSR {:#x} DFAR {:#010x} IFSR {:#x} IFAR {:#010x}",
             arch::esr_el1() as u32, far as u32, arch::ifsr32_el2(), far >> 32);
    println!("icom-hv: guest LR_abt {:#010x} SPSR_abt {:#x} LR_und {:#010x} SPSR_und {:#x} r0-r3 {:08x} {:08x} {:08x} {:08x}",
             f.reg(20), arch::spsr_abt(), f.reg(22), arch::spsr_und(), f.reg(0), f.reg(1), f.reg(2), f.reg(3));
    // A stop on one of the firmware's own `b .` halts is its decision, and
    // the ring's fill says how far the drain was behind (radio::KNOWN_HALTS).
    #[cfg(feature = "ic9700")]
    if let Some(what) = radio::known_halt(f.pc()) {
        let ring = radio::DEFERRED_RING;
        println!("icom-hv: known halt: {what}; ring {ring:#010x} count {:?} capacity {:?}",
                 guest_read(ring + 2, 1), guest_read(ring + 3, 1));
    }
    // A plain verdict for the run record: every `why` but the budget
    // running out (and the fwup restart path, which never calls finish)
    // is the hypervisor noticing the guest did something a working radio
    // never does. tools/fw_try's landmarks() picks this line out so a
    // test can assert "no crash" without parsing the rest of the report,
    // and tools/fw_symbols.py's names (where the radio has them) make the
    // PC and LR above and the backtrace guess below readable.
    // An injected external abort is a crash even if the guest's handler
    // recovered (reset itself) before the run ended.
    println!("icom-hv: {} external aborts injected", vm.ext_aborts);
    let crash = why != "main-image budget spent" || vm.ext_aborts != 0;
    println!("icom-hv: crash check: {}", if crash { "CRASH" } else { "none" }); #[cfg(feature = "ic705-subcpu-stress")] subcpu_stress::finish(vm, crash);
    // The crash catcher's own verdict, restated as the restart taxonomy
    // notes/fwtry.md and the firmware-testing roadmap ask for: what kind
    // of event this was, how long the guest had been up, and the RZ/A1H
    // reset-reason (WRCSR) its firmware would read right now. `finish`
    // never performs the in-place chip reset itself (fwup::restart does,
    // on a WDT overflow, with net); every other `why` here ends in a
    // host-level reset well after this (hold()'s ZRST wait or its
    // timeout, through halt()), which always looks like power-on to the
    // guest - printed here from the live model, not assumed, so a build
    // where that stopped being true would show it.
    if crash {
        let cause = match why {
            "the guest is in its own undefined-instruction handler" =>
                "hypervisor-detected fault: guest parked in its own undefined-instruction vector",
            "the guest is in its own abort handler" =>
                "hypervisor-detected fault: guest parked in its own abort vector",
            "apparent lock-up: no UI tick for 3 s" =>
                "hypervisor-detected fault: apparent guest lock-up (no liveness tick for 3 s)",
            "base.dat did not reach the jump in time" =>
                "hypervisor-detected fault: boot did not reach the main image in time",
            "the guest's watchdog asked for a chip reset" =>
                "watchdog timeout (MAIN RZ/A1H WDT; this build has no in-place restart)",
            _ => "hypervisor-detected fault",
        };
        println!("{}", hv_core::crash::ResetLine { cause, uptime_s: (t - vm.t_entry) / vm.freq, wrcsr: vm.board.soc.dev.wdt.wrcsr(t) });
    }
    if crash {
        backtrace_guess(f.x[vcpu::x_index(f.spsr, 13)] as u32);
    }
    // trap_total reads CPACR_FAST, so take the total before the replace
    // below zeroes it; the vector's CPACR answers fold into the EC 0x03
    // count printed further down.
    let total = trap_total(vm);
    let cpacr_fast = unsafe { core::ptr::replace(&raw mut (*context::current().fast.get()).cpacr, 0) };
    let cp15 = &mut vm.stats.by_class[esr::ec::CP15_32 as usize];
    *cp15 = cp15.wrapping_add(cpacr_fast as u32);
    if cpacr_fast != 0 {
        println!("icom-hv: CPACR answered in the vector: {cpacr_fast} (counted in EC 0x03)");
    }
    for (ec, &n) in vm.stats.by_class.iter().enumerate() {
        if n != 0 {
            println!("icom-hv: traps EC {ec:#04x}: {n}");
        }
    }
    println!("icom-hv: {} timer IRQs, {} unknown MMIO accesses", vm.stats.irqs, vm.stats.mmio_unknown);
    lr::report(vm);
    #[cfg(feature = "fast-check")]
    println!("icom-hv: fast-check: {} short-path GIC accesses, all checked for deadlines and drawing, {} also run the ordinary way; {} mismatches; {} vector CPACR accesses replayed, {} mismatches, {} unchecked",
             vm.check.2, vm.check.0, vm.check.1, vm.cpacr_check.0, vm.cpacr_check.1, vm.cpacr_check.2);
    if vm.phase == Phase::Main {
        #[cfg(all(feature="qemu",feature="net"))]
        {
            struct Lines;
            impl core::fmt::Write for Lines {
                fn write_str(&mut self,s:&str)->core::fmt::Result { core::fmt::Write::write_str(&mut host::uart::Writer,s) }
            }
            println!("icom-hv: RTOS report begin");
            let _=bcm2710_net::rtos::report(bcm2710_net::rtos::Selection::All,&mut Lines);
            println!("icom-hv: RTOS report end");
        }
        let dt = t - vm.t_main;
        let main_traps = total - vm.traps_base;
        println!("icom-hv: main image ran {} ms, {} traps, {} traps/s",
                 us(dt, vm.freq) / 1000, main_traps, Stats::rate(main_traps, dt, vm.freq));
        #[cfg(feature = "net")]
        netlink::report(&vm.board, vm.freq);
        #[cfg(feature = "gdb")]
        gdb::report(vm.freq);
        if vm.mmio_n != 0 {
            println!("icom-hv: {} MMIO traps, {} ns each in the handler", vm.mmio_n,
                     vm.mmio_ticks * 1_000_000_000 / vm.freq / vm.mmio_n);
        }
        println!("icom-hv: {} loads and stores emulated (no syndrome)", vm.emulated);
        #[cfg(feature = "ic9700")]
        {
            use core::sync::atomic::Ordering::Relaxed;
            let p = &hv_core::fetchcoh::PAGES;
            println!("icom-hv: fetch coherence (instruction cache off): {} pages published on fetch, {} made writable on store, {} bus-master writes published, {} stores into their own page",
                     p.exec_faults.load(Relaxed), p.write_faults.load(Relaxed), p.bus_syncs.load(Relaxed), p.self_page_stores.load(Relaxed));
        }
        if vm.fast_n > 0 {
            println!("icom-hv: {} accesses on the board's short path, {} ns each in the handler (1 in 64 timed)",
                     vm.fast_n, (vm.fast_ticks * 64 * 1_000_000_000 / vm.freq).checked_div(vm.fast_n).unwrap_or(0));
        }
        #[cfg(feature = "mmio-profile")]
        prof::report(15, vm.freq, |a| println!("icom-hv: {a}"));
        println!("icom-hv: {} sleeps in WFI/WFE, {} ms asleep ({}%)", vm.idles,
                 us(vm.idle_ticks, vm.freq) / 1000, vm.idle_ticks * 100 / dt.max(1));
        for (page, name) in [(0, "gic-dist"), (1, "gic-cpu")] {
            let (n, ticks) = vm.fast_gic[page];
            if n == 0 {
                continue;
            }
            println!("icom-hv: GIC accesses on the short path: {name}: {n}, {} ns each in the handler", ticks * 1_000_000_000 / vm.freq / n);
            // Under the same names as the ordinary path's, so the board
            // time lines (and run_summary's GIC count) cover both.
            let name: &'static str = vm.by_dev.iter().find(|e| e.0 == name).map_or(name, |e| e.0);
            if let Some(e) = vm.by_dev.iter_mut().find(|e| e.1 == 0 || core::ptr::eq(e.0, name)) {
                *e = (name, e.1 + n, e.2 + ticks);
            }
        }
        for &(name, n, ticks) in vm.by_dev.iter().filter(|e| e.1 != 0) {
            println!("icom-hv: board time: {name}: {n} accesses, {} us, {} ns each", us(ticks, vm.freq), ticks * 1_000_000_000 / vm.freq / n);
        }
        println!("icom-hv: board time: timer events: {}, {} us, longest {} us; with OpenVG busy: {}, {} us, longest {} us; longest access {} us ({})",
                 vm.timer_n, us(vm.timer_ticks, vm.freq), us(vm.timer_max, vm.freq), vm.vg_n, us(vm.vg_ticks, vm.freq),
                 us(vm.vg_max, vm.freq), us(vm.access_max.0, vm.freq), vm.access_max.1);
        println!("icom-hv: EL2 stretches over 250 us (over 1 ms): timer events with OpenVG busy {} ({}), without {} ({}); accesses {} ({}), the last in {}",
                 vm.long[0][0] + vm.long[0][1], vm.long[0][1], vm.long[1][0] + vm.long[1][1], vm.long[1][1],
                 vm.long[2][0] + vm.long[2][1], vm.long[2][1], vm.long_access_dev);
        #[cfg(not(feature = "ic7610-dual"))]
        if vm.lcd_composed != 0 || vm.lcd_row != 0 {
            println!("icom-hv: layered LCD composed {} times over, {} rows a step, longest tick's share {} us (budget {LCD_COMPOSE_US} us)",
                     vm.lcd_composed, LCD_COMPOSE_ROWS, us(vm.lcd_slice_max, vm.freq));
        }
        for &(name, n, n1, max, part) in vm.culprits.iter().filter(|e| e.1 != 0) {
            println!("icom-hv: timer events over 250 us, mostly {name}: {n} ({n1} over 1 ms), longest {} us; {name} alone at most {} us",
                     us(max, vm.freq), us(part, vm.freq));
        }
        let p = &vm.board.soc.dev.openvg.prof;
        let mut line = heapless_line();
        for (k, &(ticks, w)) in p.step_max.iter().enumerate() {
            let _ = write!(line, " {} {} us ({} px);", rza1::openvg::KIND_NAMES[k], us(ticks, vm.freq), w);
        }
        println!("icom-hv: OpenVG longest step:{} kick {} us; slice {} us (limit {VG_SLICE_US})",
                 line.as_str(), us(p.kick_max, vm.freq), us(p.slice_max, vm.freq));
        #[cfg(feature = "ic9700")]
        println!("icom-hv: uncached cost: K {} extra {} ns", UNCACHED_K, vm.uncached.extra_ns);
        let c = &vm.clock;
        if cfg!(feature = "stolen-time") {
            println!("icom-hv: stolen time: charged {} us, refused at the {MAX_DEBT_MS} ms ceiling {} us, repaid idle {} us; behind the wall at most {} us, at the end {} us",
                     us(c.charged, vm.freq), us(c.refused, vm.freq), us(c.repaid, vm.freq), us(c.peak, vm.freq), us(c.debt(), vm.freq));
        } else {
            // Everything was refused (no ceiling to charge under): what
            // stolen-time would have kept off the guest's clock.
            println!("icom-hv: stolen time off; it would have charged {} us", us(c.refused, vm.freq));
        }
        println!("icom-hv: links: {:?}", vm.board.stats);
        #[cfg(all(feature = "ohs-store-log", not(feature = "subcpu-real")))]
        vm.board.sub_link_probe.report(true);
        #[cfg(feature = "frontcpu-real")]
        {
            let fp = &vm.board.parts.fp;
            println!("icom-hv: frontcpu-real instructions={} pc={:05x} fault={:?} memory={:?} overflow={} refused_updates={} host_us={}",
                fp.machine.cpu.instructions, fp.machine.cpu.pc, fp.machine.cpu.fault,
                fp.machine.hw.bad_access, fp.machine.hw.overflow, fp.machine.refused_updates,
                us(fp.host_total, vm.freq));
        }
        #[cfg(feature = "dsp-c5517")]
        {
            let dsp = &vm.board.parts.dsp;
            let (calls, total, max) = dsp.native_timing();
            println!("icom-hv: C5517 state={:?} calls={} host_us={} max_callback_us={}",
                dsp.native_state(), calls, us(total, vm.freq), us(max, vm.freq));
        }
        #[cfg(feature = "subcpu-real")]
        {
            let sub = &vm.board.parts.sub;
            let m = &sub.machine;
            println!("icom-hv: subcpu-real ticks={} instructions={} skipped={} spi={} frames={} replies={} lo={} pf0={} pc={:08x} fault={:?} memory={:?}",
                m.hw.ticks, m.cpu.instructions, m.skipped, m.hw.spi_clocks, sub.frames, sub.replies,
                m.hw.lo_records, m.hw.pf0_high, m.cpu.r[15], m.cpu.fault, m.hw.bad_memory);
            println!("icom-hv: subcpu-real interpreter host_us={}", us(sub.host_total, vm.freq));
            for a in &m.hw.accesses[..m.hw.accesses_n] { if !a.modelled {
                println!("icom-hv: subcpu-real unknown {:08x} r={} w={} last={:08x}", a.address, a.reads, a.writes, a.last);
            } }
        }
        #[cfg(feature = "net")]
        fwup::report(vm);
        println!("icom-hv: DMA: {} runs, {} register accesses", vm.board.soc.dma_stats.0, vm.board.soc.dma_stats.1);
        #[cfg(feature = "ic7300")]
        {
        let a = &vm.board.parts.dsp.audio;
        let d = &vm.board.parts.dsp;
        println!("icom-hv: audio: SSIF0/1 words to the CPU {}/{}, from it {}/{}; DR_AF peak L {} R {}; speaker {} samples, peak {}, {} dropped (ring full); AF pot {:#x}, squelch {}; live receiver {}",
                 a.rx_words[0], a.rx_words[1], a.tx_words[0], a.tx_words[1], a.tx_peak[0], a.tx_peak[1],
                 a.speaker_samples, a.speaker_peak, speaker().dropped(), d.p(0x42) & 0xff, if d.af_open() { "open" } else { "shut" },
                 if a.rf_live() { "on" } else { "off" });
        }
        // The IC-705's own lines (its links' checkpoints, what its parts saw).
        #[cfg(feature = "ic705")]
        vm.board.report(&mut |a| println!("icom-hv: {}", a), speaker().dropped() as u64);
        #[cfg(feature = "ic9700")]
        {
        let a = &vm.board.parts.audio;
        let (n, peak) = a.speaker();
        let (under, jumps) = a.rf_glitches();
        println!("icom-hv: audio: SSIF0/1/3/4/5 words to the CPU {}/{}/{}/{}/{}, SSIF0/3 from it {}/{} (peaks {} {}); speaker {} samples, peak {}, {} dropped (ring full); MAIN AF {} gate {}, SUB AF {} gate {}; live receiver {} ({} underruns, {} jumps)",
                 a.rx_words[0], a.rx_words[1], a.rx_words[3], a.rx_words[4], a.rx_words[5], a.tx_words[0], a.tx_words[3],
                 a.tx_peak[0], a.tx_peak[1], n, peak, speaker().dropped(),
                 a.af(radio::audio::MAIN), if a.gate(radio::audio::MAIN) { "open" } else { "shut" },
                 a.af(radio::audio::SUB), if a.gate(radio::audio::SUB) { "open" } else { "shut" },
                 if a.rf_live() { "on" } else { "off" }, under, jumps);
        }
        #[cfg(feature = "ic9700")] timeline::report();
        #[cfg(feature = "test-ramfill")] ramfill::report(ram_pa(), radio::SOC.ram_size as usize);
        // cold-power: what the takeover's teardown and bring-up did to the
        // modelled rails, so a run's summary says whether PWRS really
        // dropped long enough, how many FPGA streams it took, and so on.
        #[cfg(feature = "cold-power")]
        {
            let c = &vm.board.cold;
            println!("icom-hv: cold-power: rails collapsed {} times, {} short PWRS drops, last PWRS-low dwell {} ms, DC {}; FPGA {} configurations, {} aborted streams; DSP {:?}, {} failed boots; SDRAM last refresh gap {} ms, {} times lost",
                     c.rails.epoch, c.rails.short_drops, c.rails.last_dwell_ns.map_or(-1, |n| (n / 1_000_000) as i64),
                     if c.rails.dc_good { "good" } else { "lost" }, c.fpga.configs, c.fpga.aborted, c.dsp.state, c.dsp.failures,
                     c.sdram.last_gap_ns.map_or(-1, |n| (n / 1_000_000) as i64), c.sdram.lost);
        }
        #[cfg(not(feature = "pi400"))]
        {
            use core::sync::atomic::Ordering::Relaxed;
            let h = &bcm2710::hdmi_audio::STATS;
            let bufs = h.buffers.load(Relaxed).max(1);
            let fill = h.fill_sum.load(Relaxed) / bufs;
            // Latency from the DSP model's push to the HDMI wire: what
            // waits in the ring when a buffer is filled, plus the buffers
            // the DMA has queued ahead of it (BUFFERS - 1 of 5.3 ms).
            let queued = (bcm2710::hdmi_audio::BUFFERS - 1) * bcm2710::hdmi_audio::PERIOD;
            let ms = |n: u64| n * 1000 / bcm2710::hdmi_audio::RATE as u64;
            println!("icom-hv: HDMI audio: state {}, {} buffers ({} silent waiting), peak {}, pixel clock {} Hz, MAI errors {}; ring fill mean {} max {} samples; dropped {} repeated {} skipped {}; latency mean {} ms, max {} ms",
                     h.state.load(Relaxed), h.buffers.load(Relaxed), h.waits.load(Relaxed), h.peak.load(Relaxed),
                     h.pixel_hz.load(Relaxed), h.mai_errors.load(Relaxed), fill, h.fill_max.load(Relaxed),
                     h.dropped.load(Relaxed), h.repeated.load(Relaxed), h.skipped.load(Relaxed),
                     ms(fill + queued as u64), ms(h.fill_max.load(Relaxed) as u64 + queued as u64));
        }
        let dt = vm.board.soc.dma_ticks;
        println!("icom-hv: DMA time: DMAC run {} us, requests {} us (of it in devices {} us), after {} us",
                 us(dt[0], vm.freq), us(dt[1], vm.freq), us(dt[2], vm.freq), us(dt[3], vm.freq));
        let d = &vm.board.soc.dev;
        println!("icom-hv: OpenVG: {} FIFO words, {} operations, {} tessellator kicks; VDC5 {} frames",
                 d.openvg.words, d.openvg.ops, d.openvg.kicks, d.vdc5.frames);
        let p = &d.openvg.prof;
        for (k, &(n, px, ticks)) in p.kind.iter().enumerate() {
            println!("icom-hv: OpenVG {}: {n} ops, {px} pixels, {} us, {} ns a pixel", rza1::openvg::KIND_NAMES[k],
                     us(ticks, vm.freq), ticks * 1_000_000_000 / vm.freq / px.max(1));
        }
        println!("icom-hv: OpenVG cover rows {}, edge-rows {} ({} edges a row), reference-only rows {}; image rows fast {}; tessellator {} kicks, {} edges, {} us; decode {} words, {} us; INT0 raised {} times",
                 p.cover_rows, p.cover_edge_rows, p.cover_edge_rows / p.cover_rows.max(1), p.cover_slow_rows, p.image_fast_rows,
                 p.tess.0, p.tess.1, us(p.tess.2, vm.freq), p.decode.0, us(p.decode.1, vm.freq), p.irqs);
        println!("icom-hv: OpenVG unbounded runs {}, {} us, longest {} us; queue at most {} words; kicks that left work queued {}",
                 p.drains.0, us(p.drains.1, vm.freq), us(p.drains.2, vm.freq), p.max_queue, p.kicks_undrained);
        println!("icom-hv: OpenVG mode: {}; tessellations cached {} of {}; check: {} rows drawn both ways, {} differed; {} kicks flattened again, {} differed",
                 if d.openvg.reference { "reference raster" } else if d.openvg.check { "fast, checked" } else { "fast" },
                 d.openvg.tess_cache.hits, d.openvg.tess_cache.hits + d.openvg.tess_cache.misses,
                 p.checked_rows, p.check_mismatches, p.checked_kicks, p.check_kick_mismatches);
        for l in d.vdc5.scanout().layers.iter().flatten() {
            println!("icom-hv: scanout GR{}: {:#010x} stride {} {}x{} {:?} swap {} {:?} at ({}, {})",
                     l.plane, l.addr, l.stride, l.width, l.height, l.format, l.swap, l.sel, l.h_start, l.v_start);
        }
        if let Some((t, id)) = vm.first_ack {
            println!("icom-hv: first interrupt taken: GIC {id}, {} us into the main image", us(t - vm.t_main, vm.freq));
        }
        let mut line = heapless_line();
        let n = vm.n_recent.min(64);
        for k in 0..n {
            let (id, at) = vm.recent[(vm.n_recent - n + k) % 64];
            let e = if id & EOI_MARK != 0 { "e" } else { "" };
            let _ = write!(line, " {e}{}@{}", id & !EOI_MARK, us(at - vm.t_main, vm.freq));
            if k % 6 == 5 {
                println!("icom-hv: last interrupts (eN = EOI):{}", line.as_str());
                line.clear();
            }
        }
        if line.len > 0 {
            println!("icom-hv: last interrupts (eN = EOI):{}", line.as_str());
            line.clear();
        }
        for (sec, &(ui, os)) in vm.ticks_per_s.iter().enumerate().take_while(|(i, _)| (*i as u64) < main_budget_s()) {
            let e = vm.el2_per_s[sec];
            let _ = write!(line, " {ui}/{os} {}k {}+{}ms vg{}", e.0 / 1000, us(e.1 as u64, vm.freq) / 1000, us(e.2 as u64, vm.freq) / 1000,
                           us(vm.vg_per_s[sec] as u64, vm.freq) / 1000);
            if cfg!(feature = "stolen-time") {
                let _ = write!(line, " d{}", us(vm.debt_per_s[sec] as u64, vm.freq) / 1000);
            }
            let _ = write!(line, ";");
            if sec % 4 == 3 {
                println!("icom-hv: UI/OSTM ticks a second:{}", line.as_str());
                line.clear();
            }
        }
        if line.len > 0 {
            println!("icom-hv: UI/OSTM ticks a second:{}", line.as_str());
            line.clear();
        }
        // The same in one line: the UI tick's mean and its worst full
        // second after the main screen is up (from 8 s: the firmware's
        // own start-up is slower whatever the host does). `secs` is the
        // count of seconds that actually finished, not the budget: a run
        // that ends mid-second (STOP, or the budget spent) leaves that
        // second's bucket part-filled, and counting it as a whole second
        // reported a false "lowest" (1801 against a true 4000).
        {
            let secs = (((t - vm.t_main) / vm.freq) as usize).min(SECONDS_LOGGED);
            let steady = vm.ticks_per_s.iter().take(secs).skip(8).map(|t| t.0).filter(|&n| n != 0);
            let (n, sum, min) = steady.fold((0u64, 0u64, u32::MAX), |(n, s, m), t| (n + 1, s + t as u64, m.min(t)));
            if n != 0 {
                println!("icom-hv: UI ticks a second from 8 s to {} s: mean {}, lowest {}", 8 + n, sum / n, min);
            }
        }
        for &(id, n, t0) in vm.acks.iter().filter(|a| a.1 != 0) {
            println!("icom-hv: interrupts taken: GIC {id}: {n}, first at {} us", us(t0 - vm.t_main, vm.freq));
        }
        for p in &vm.probes[..vm.n_probes] {
            if p.first == 0 {
                println!("icom-hv: probe {:#010x} {}: not reached", p.addr, p.name);
            } else {
                println!("icom-hv: probe {:#010x} {}: first at {} us, last at {} us, reached in {} timer periods",
                         p.addr, p.name, us(p.first - vm.t_main, vm.freq), us(p.last - vm.t_main, vm.freq), p.hits);
            }
        }
        for u in &vm.unknown[..vm.n_unknown] {
            println!("icom-hv:   unmodelled page {:08x}: {} reads, {} writes (first {:08x} at PC {:08x}; last {:08x} at PC {:08x}, {} us) [{:?}]",
                     u.page, u.reads, u.writes, u.first, u.first_pc, u.last, u.last_pc, us(u.last_t.saturating_sub(vm.t_main), vm.freq), rza1::map::area(u.page));
        }
    } else {
        let dt = t - vm.t_entry;
        println!("icom-hv: ran {} ms, {} traps, {} traps/s", us(dt, vm.freq) / 1000, total, Stats::rate(total, dt, vm.freq));
    }
    let mut line = heapless_line();
    for (i, pc) in vm.pcs[..vm.n_pcs].iter().enumerate() {
        let _ = write!(line, " {pc:08x}");
        if i % 8 == 7 {
            println!("icom-hv: PC samples{}", line.as_str());
            line.clear();
        }
    }
    if !line.as_str().is_empty() {
        println!("icom-hv: PC samples{}", line.as_str());
    }
    if vm.phase == Phase::Main {
        if let Some(lcd) = &vm.lcd {
            println!("icom-hv: HDMI: {} copies, {} rows redrawn, {} us copying", lcd.presents, lcd.rows_drawn, us(vm.lcd_ticks, vm.freq));
        }
        #[cfg(feature = "rendering")]
        {
            let r = gfx::render::report();
            println!("icom-hv: renderer (state {}): {} frames at {}x{}, {}.{} fps, {} with the LCD; per frame: LCD {} us, bin {} us, render {} us, display wait {} us; longest frame {} us; {} GPU errors",
                     r.state, r.frames, r.size.0, r.size.1, r.fps_x10 / 10, r.fps_x10 % 10, r.lcd_frames, r.convert_us, r.bin_us,
                     r.render_us, r.vsync_us, r.worst_us, r.gpu_errors);
            println!("icom-hv: renderer input: {} us a frame (pointer, gestures, moving parts, cursor), {} vertices relit, {} fpctl lines sent",
                     r.input_us, r.relit, r.lines);
            println!("icom-hv: renderer damage: {}.{} of {} tiles a frame; {} frames binned, {} us each; the first, whole frame: bin {} us, render {} us",
                     r.tiles_x10 / 10, r.tiles_x10 % 10, r.tiles_whole, r.bins, r.bin_each_us, r.full_bin_us, r.full_render_us);
        }
        if vm.input_lines != 0 {
            println!("icom-hv: input: {} fpctl lines from the pointer, {} refused", vm.input_lines, vm.input_errors);
            for (ms, b, n, refused) in vm.input_log.iter().take(vm.input_lines as usize) {
                println!("icom-hv: input {ms} ms into the main image: {}{}", core::str::from_utf8(&b[..*n as usize]).unwrap_or("?"),
                         if *refused { " (refused)" } else { "" });
            }
        }
        if let Some(t) = vm.lcd_changed {
            println!("icom-hv: the LCD changed {} times (a quarter of it seen at 10 Hz), last at {} ms into the main image", vm.lcd_changes, us(t - vm.t_main, vm.freq) / 1000);
        }
        dump_lcd(vm, us(t - vm.t_main, vm.freq) / 1000);
        // Guest memory the radio names as worth seeing when a run ends (the
        // IC-705's sub-CPU mirror and the version strings formatted from it).
        let mut line = heapless_line();
        #[cfg(not(feature = "ic705"))]
        let report_memory = radio::REPORT_MEMORY;
        #[cfg(feature = "ic705")]
        let report_memory = vm.probes[..vm.n_probes].first()
            .and_then(|p| ic705::firmware::Release::from_first_probe(p.addr))
            .map_or(&[][..], |r| r.report_memory());
        for &(addr, len, what) in report_memory {
            let mut b = [0u8; 64];
            let n = (len as usize).min(b.len());
            if guest_ram().read(addr, &mut b[..n]).is_ok() {
                for x in &b[..n] {
                    let _ = write!(line, " {x:02x}");
                }
                println!("icom-hv: memory {addr:#010x} ({what}):{}", line.as_str());
                line.clear();
            }
        }
    }
    // fw_try's PiLog (tools/fw_try: the build host's Pi 4, reached directly over its control port with
    // no serial follower, "ram-try" in hv_features()) holds only the last 64 KiB any core
    // printed, read back about once a second. hv prints the whole of this report - including
    // the LCD dump above, which on its own routinely runs past that - in one burst, with nothing
    // that lets the host's poll catch up partway through. By the time anything reads the ring
    // again, "stopping:"/"crash check:" (printed first, long before the dump) are already
    // overwritten, and tools/fw_assert's evaluate_result sees "no crash verdict: the guest did
    // not finish" on a run that plainly did (first seen on three post-trace-fix Pi runs, 7 Dec
    // 2026: private/fw/runs/20261207-181228-* and its two siblings - the trace-volume fix in
    // txcheck.rs cut the mid-run noise that was overrunning this same ring, but never touched
    // this end-of-run burst). Printing the verdict again here, after everything in the burst
    // that could overrun the ring, means the copy that survives truncation is always the true
    // one - tools/fw_try's landmarks() already takes the last match of each. The test host's board 1 (its
    // own serial follower, an ordinary growing file) and every QEMU boot (a plain pipe, which is
    // also how tools/fwmod_bench.py's parse_boot gets its log, and which wants exactly one of
    // each) have no such ring and must not see a duplicate; "ram-try" is this one path's own
    // feature, not board 1's or QEMU's, so it is the gate.
    #[cfg(feature = "ram-try")]
    {
        // What the guest touched that hv lacks or silicon refuses, which
        // the burst above loses as surely as the verdict.
        for u in &vm.unknown[..vm.n_unknown] {
            println!("icom-hv:   unmodelled page {:08x}: {} reads, {} writes (first {:08x} at PC {:08x}) [{:?}]",
                     u.page, u.reads, u.writes, u.first, u.first_pc, rza1::map::area(u.page));
        }
        println!("icom-hv: {} timer IRQs, {} unknown MMIO accesses", vm.stats.irqs, vm.stats.mmio_unknown);
        println!("icom-hv: {} external aborts injected", vm.ext_aborts);
        println!("icom-hv: stopping: {why}");
        println!("icom-hv: crash check: {}", if crash { "CRASH" } else { "none" });
    }
    // Was the very first thing finish() did (before the dump above, like
    // "stopping:"/"crash check:" were). tools/txcheck/evidence.py's parse()
    // requires this to be the trace's last row with nothing after it - true
    // wherever it is printed in finish(), since nothing else here calls
    // into hv/src/txcheck.rs - so moving it past everything that can
    // overrun the Pi 4's ring (the comment above this block) only helps:
    // unlike the "stopping:"/"crash check:" lines, evidence.py's parse()
    // forbids a second "event=end" outright ("evidence after end"), so this
    // one moves rather than gaining a ram-try-gated duplicate.
    #[cfg(feature = "test-txcheck")] { txcheck::context(guest_ns(vm, now())); txcheck::event("end"); }
    println!("icom-hv: done");
    // From the card, a run that stops (the guest's own watchdog reset, as
    // after a firmware update) starts the radio again through the picker,
    // as the real radio restarts; a RAM-booted test holds its last frame.
    #[cfg(feature = "card")]
    {
        card::report();
        card::restart(vm);
    }
    #[cfg(feature = "picked")]
    {
        picked::report();
    }
    hold()
}

/// A guest virtual address through the guest's own stage 1, if its MMU
/// is on.
fn guest_ipa(va: u32) -> Option<u32> {
    if arch::sctlr_el1() & 1 != 0 { arch::guest_va_to_ipa(va).map(|ipa| ipa as u32) } else { Some(va) }
}

/// `size` bytes of guest RAM or flash at virtual address `va`: an
/// instruction to decode.
fn guest_read(va: u32, size: u8) -> Option<u32> {
    let mut b = [0u8; 4];
    guest_ram().read(guest_ipa(va)?, &mut b[..size as usize]).ok()?;
    Some(u32::from_le_bytes(b))
}

/// A fixed buffer for building one log line.
struct Line {
    buf: [u8; 192],
    len: usize,
}
impl Line {
    fn as_str(&self) -> &str {
        core::str::from_utf8(&self.buf[..self.len]).unwrap_or("")
    }
    fn clear(&mut self) {
        self.len = 0;
    }
}
impl core::fmt::Write for Line {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        let b = s.as_bytes();
        let n = b.len().min(self.buf.len() - self.len);
        self.buf[self.len..self.len + n].copy_from_slice(&b[..n]);
        self.len += n;
        Ok(())
    }
}
fn heapless_line() -> Line {
    Line { buf: [0; 192], len: 0 }
}

#[panic_handler]
fn panic(info: &core::panic::PanicInfo) -> ! {
    #[cfg(all(feature="net",feature="pi400"))] bcm2710_net::progress::failed();
    println!("icom-hv: panic: {info}");
    halt("panic")
}



// Removed slot entry and run loop. Keep the gap so standalone panic
// locations, and therefore image bytes, retain their original positions.
// See notes/desk-radios.md for removal history.







// The radio's clock from the network's time (netclock.rs): down here so
// that no line above moves.
#[cfg(all(feature = "net", feature = "pi400", not(feature = "ic7610")))]
mod netclock;

#[cfg(all(feature = "rsba1", not(any(feature = "ic7300", feature = "ic7610"))))]
compile_error!("rsba1 is for the IC-7300/IC-7610; the IC-705 has its own firmware server; use ether9700 for the IC-9700");


#[cfg(all(feature="net",feature="pi400"))]
static NETWORK_STREAM:bcm2710_net::settings::NetworkSink=bcm2710_net::settings::NetworkSink;

#[cfg(feature = "ic9700-sat-test")] mod sat_test;
#[cfg(feature = "observer-hv")] mod observer_hv;
#[cfg(feature = "observer-pi")] mod observer_pi;
#[cfg(feature = "ic9700-stockdiff")] mod stockdiff;
#[cfg(any(feature = "subcpu-real", feature = "frontcpu-real"))] mod subcpu_time;
#[cfg(feature = "ic9700-modechange-trace")] mod modechange_trace;
#[cfg(feature = "ohs-store-log")] mod ohs_store_log;
#[cfg(feature = "dstargate")] mod dstargate;
#[cfg(feature = "dstargate")] mod dstargate_buffer;
#[cfg(feature = "test-ic9700-bandtrace")] mod bandtrace;
#[cfg(feature = "ic9700-graphics-test")] mod graphics_trace;
#[cfg(feature = "ic9700-modechange-trace")] mod modechange_buffer;
#[cfg(feature = "ic705-subcpu-stress")] mod subcpu_stress;
#[cfg(all(feature="ether9700", any(feature="ic705", feature="ic7300", feature="ic7610")))]
compile_error!("ether9700 needs a standalone IC-9700 Pi image");

// Keep 9700 diagnostics at the end: earlier line numbers are embedded in
// panic locations in every radio image and must remain byte-identical.
#[cfg(feature = "ic9700")] mod fpga_diag;

#[cfg(any(feature = "ic9700-regrank", feature = "ic9700-fpga-trace"))] mod regrank;

// Always-on guest egress audit. Drain one first-event per kind; totals are
// lossless even if the host or guest console is backpressured.
#[cfg(feature = "ic9700")]
fn tx_observe(vm: &mut Vm) {
    while let Some(event) = vm.board.take_tx_event() {
        println!("icom-hv: {event}");
        #[cfg(all(feature = "guest-ohs", feature = "net"))]
        {
            let mut line = heapless_line();
            let _ = writeln!(line, "hv {event}");
            let out = &bcm2710_net::links::USB_CIV.from_radio;
            if out.free() >= line.as_str().len() { out.push(line.as_str().as_bytes()); }
        }
    }
}
/// The replacement firmware's hand-over (ic9700::ohs), at the 10 Hz housekeeping
/// sample: stand the lock-up check down while the hook has the CPU, and
/// time how long it held it, on hv's own monotonic clock (the host
/// counter, not guest time: the stall is the hook's, measured as the wall
/// sees it). Each end is a sample, so each is late by up to 100 ms.
#[cfg(feature = "ic9700")]
fn ohs_check(vm: &mut Vm, f: &Frame) {
    use radio::ohs::{HANDOVER_BLOCK, HANDOVER_SPACE, MAGIC};
    let mut block = [0u8; HANDOVER_SPACE];
    // 16 bytes, and the whole block (4 KiB and a CRC) only while the magic is there.
    let n = if guest_ram().read(HANDOVER_BLOCK, &mut block[..16]).is_ok() && block.starts_with(&MAGIC)
        && guest_ram().read(HANDOVER_BLOCK, &mut block).is_ok() { HANDOVER_SPACE } else { 16 };
    let us = (now() as u128 * 1_000_000 / vm.freq as u128) as u64; if let Some(id) = vm.board.soc.gic.take_nn_spi() { println!("icom-hv: GIC: SPI {id} configured N-N (ICDICFR low bit 0, outside RZ/A1H table 7.4): delivered here; on the IC-9700 suspected not (gap 18)"); }
    let seen = vm.ohs_handover.sample(&block[..n], f.spsr as u32, f.elr as u32, us);
    #[cfg(feature = "test-periph-window")] { let a = &vm.board.parts.audio; periph_window::sample(f.elr as u32, f.spsr as u32, guest_ns(vm, now()), (a.tx_words[0], a.dr_mod_nonzero, a.dr_mod_last)); }
    #[cfg(feature = "test-dma4-rearm")] dma4_rearm::tenth(vm, guest_ns(vm, now()));
    if seen.away { vm.board.icom_handed_over(); #[cfg(feature = "ohs-store-log")] ohs_store_log::hand_over(); #[cfg(feature = "test-scif4-latched-err")] scif_latched_err::hand_over(); }
    if seen.away && vm.crash_watch.handed_away() {
        println!("icom-hv: the replacement firmware's hook has the CPU (PC {:#010x}, {} us raw CNTPCT, guest_ns={} real-silicon): no UI tick expected until Icom's returns",
                 f.elr as u32, us, guest_ns(vm, now()));
    }
    if seen.away && !vm.ohs_dma_reported {
        // What the hook will have to stop (masters.rs stop_dma): every
        // enabled channel as the hook found it, once.
        vm.ohs_dma_reported = true;
        dma_report(vm, "when the hook took the CPU");
    }
    if let Some(took) = seen.took {
        #[cfg(feature = "test-wdt-recovery")] { wdt_recovery::context(guest_ns(vm, now()), f.pc()); wdt_recovery::event("handover"); }
        #[cfg(feature = "test-txcheck")] { txcheck::context(guest_ns(vm, now())); txcheck::event("handover"); txcheck::reset_changed(); }
        let mut line = heapless_line();
        let _ = took.write(&mut line);
        println!("icom-hv: {}", line.as_str());
    }
}

/// Every enabled DMA channel, one line each (rza1 Dmac::enabled).
#[cfg(feature = "ic9700")]
fn dma_report(vm: &Vm, when: &str) {
    let soc = &vm.board.soc;
    let mut n = 0;
    for (ch, stat, cfg, code, mode) in soc.dmac.enabled(&soc.dmars) {
        println!("icom-hv: DMA {when}: ch{ch} CHSTAT {stat:#06x} CHCFG {cfg:#010x} source {code:#05x} (MID {:#04x} RID {}) paced {mode}",
                 code >> 2, code & 3);
        n += 1;
    }
    if n == 0 { println!("icom-hv: DMA {when}: no channel enabled"); }
}

/// TEST ONLY (`test-subcpu-knobs`): the soak's link counters every 30 s of
/// the SUB's own time, and, the first time a stall is counted
/// (subcpu_knobs.rs STALL_POLLS unanswered polls in a row), everything a
/// later reader needs about the SUB at that moment: the foreground PC/LR,
/// the link flags the firmware study names (0x200000ff SPI state,
/// 0x20000168 request, 0x20000169 release), SPI/DMA/TIM14 registers and
/// the pin levels. Printed to hv's UART ring, which fw_try already
/// follows on the Pi, so a stall is captured even if nobody is watching.
#[cfg(feature = "test-subcpu-knobs")]
fn subcpu_soak(vm: &mut Vm, now: u64) {
    // Reported on hv's own clock: the SUB's only advances when Main
    // touches the link, so a guest that stops polling would also stop
    // the report that shows it has stopped.
    let host_ns = us(now - vm.t_entry, vm.freq) * 1000;
    let sub = &mut vm.board.parts.sub;
    let t = sub.machine.hw.ticks;
    let ns = t / ic9700::stm32f030::HZ * 1_000_000_000 + t % ic9700::stm32f030::HZ * 1_000_000_000 / ic9700::stm32f030::HZ;
    // Every frame Main sent that was not a plain poll, as it happens:
    // the silent-sub experiment wants to see whether E1.50 ever changes
    // what it sends (notes/ic9700-silent-sub-stock.md).
    while sub.soak.frames_printed != sub.soak.frames_n {
        let n = sub.soak.frames_printed;
        if sub.soak.frames_n.wrapping_sub(n) > 8 { println!("icom-hv: subsoak frames lost {}", sub.soak.frames_n.wrapping_sub(n) - 8); sub.soak.frames_printed = sub.soak.frames_n - 8; continue; }
        let (at, len, bytes) = sub.soak.frames[(n % 8) as usize];
        let mut hex = heapless_line();
        for b in &bytes[..len as usize] { let _ = write!(hex, "{b:02x}"); }
        println!("icom-hv: subsoak frame t={}.{:03} ms n={} {}", at / 1_000_000, at / 1000 % 1000, len, hex.as_str());
        sub.soak.frames_printed = n.wrapping_add(1);
    }
    let s = sub.soak;
    let stall = s.capture;
    // The first unanswered poll gets the same dump (cmpflip-p2's "first
    // no-offer"): a stall's state may no longer show how it started.
    let first = s.capture_first;
    let edges = (s.reset_state, s.fb01_done);
    static mut REPORTED: (u8, u8) = (0, 0);
    // Only this housekeeping path touches REPORTED (single core 0 caller).
    let reported = unsafe { &mut *(&raw mut REPORTED) };
    let edge = edges != *reported;
    if edge {
        *reported = edges;
        println!("icom-hv: subsoak nrst state={} low={} ns high={} ns fb01={} at={} ns pc={:#010x}",
            s.reset_state, s.reset_low_ns, s.reset_high_ns, s.fb01_done, s.fb01_ns, sub.machine.cpu.r[15]);
    }
    if !stall && !first && !edge && host_ns < s.report_ns { return; }
    let every = sub.knobs.every_s * 1_000_000_000;
    sub.soak.report_ns = (host_ns / every + 1) * every;
    sub.soak.capture = false;
    sub.soak.capture_first = false;
    println!("icom-hv: subsoak hv={} s t={} ms req={} ack={} noack={} offers={} polls={} answered={} unanswered={} run={} maxrun={} stalls={} maxgap={} ms delay={} us delayed={} adc={},{},{}",
        host_ns / 1_000_000_000, ns / 1_000_000, s.requests, s.acks, s.no_ack, s.offers, s.polls, s.polls_answered, s.polls_unanswered,
        s.run_unanswered, s.max_run_unanswered, s.stalls, s.max_offer_gap_ns / 1_000_000, s.delay_us, s.delayed,
        s.adc[0], s.adc[1], s.adc[2]);
    let since_offer = if s.last_offer_ns == 0 { 0 } else { ns.saturating_sub(s.last_offer_ns) / 1_000_000 };
    println!("icom-hv: subsoak link after_reset req={} ack={} offers={} frames fb01={} block={} other={} last_offer={} ms ago lo={} rf={},{} pc={:#010x} pb_out={:#06x} fan_dac9={}",
        s.after_requests, s.after_acks, s.after_offers, s.fb01_frames, s.block_frames, s.other_frames, since_offer,
        sub.machine.hw.lo_records, sub.rf_hz(0).unwrap_or(0), sub.rf_hz(1).unwrap_or(0), sub.machine.cpu.r[15],
        sub.machine.hw.gpio[1][5], vm.board.parts.cpld.serial.levels[9]);
    subsoak_main_state();
    if stall || first || s.run_unanswered >= ic9700::subcpu_knobs::STALL_POLLS {
        let m = &sub.machine;
        let ram = |a: u32| m.hw.ram[(a - 0x2000_0000) as usize];
        let (spi, dma, tim) = m.hw.link_diagnostics();
        println!("icom-hv: subsoak {} pc={:#010x} fg_pc={:#010x} exc={} lr={:#010x} sp={:#010x} fault={:?} spistate={} req168={} rel169={} spi cr1={:#x} cr2={:#x} rxn={} ovr={} sr={:#x} dma isr={:#x} ccr2={:#x} cnt2={} ccr3={:#x} cnt3={} tim14 cr1={:#x} dier={:#x} sr={:#x} cnt={} psc={} arr={} pins ack(pb7)={} offer(pb4)={} in_b={:#06x} b_mode={:#010x} b_odr={:#06x} lo_records={} instr={}",
            if stall || s.run_unanswered >= ic9700::subcpu_knobs::STALL_POLLS { "STALL" } else { "FIRST no-offer" },
            m.cpu.r[15], m.foreground_pc, m.cpu.exception(), m.cpu.r[14], m.cpu.r[13], m.cpu.fault, ram(0x2000_00ff), ram(0x2000_0168), ram(0x2000_0169),
            spi[0], spi[1], spi[2], spi[3], spi[4], dma[0], dma[1], dma[2], dma[3], dma[4],
            tim[0], tim[1], tim[2], tim[3], tim[4], tim[5], m.hw.output(1, 7) as u8, m.hw.output(1, 4) as u8,
            m.hw.inputs[1], m.hw.gpio[1][0], m.hw.gpio[1][5], m.hw.lo_records, m.cpu.instructions);
        let r = &sub.soak;
        for i in r.ring_n.saturating_sub(32)..r.ring_n {
            let (at, ev, d) = r.ring[(i % 32) as usize];
            println!("icom-hv: subsoak link {}.{:03} ms {} {d}", at / 1_000_000, at / 1000 % 1000, ev as char);
        }
    }
}

/// TEST ONLY (`test-subcpu-knobs`): E1.50's own side of the SUB link,
/// read-only from its RAM (notes/ic9700-silent-sub-stock.md has the map):
/// the link structure at 0x204b8020 (state +0x4e, sent control +0x4f,
/// reply shadow +0x62, wanted control +0x96) and the decoded reply values
/// at 0x20479e60.., so a reader can see whether stock notices replies
/// stopping. Nothing is written.
#[cfg(feature = "test-subcpu-knobs")]
fn subsoak_main_state() {
    for (name, at, n) in SUBSOAK_MAIN {
        let mut hex = heapless_line();
        for i in 0..*n {
            match guest_read(at + i, 1) { Some(v) => { let _ = write!(hex, "{:02x}", v as u8); } None => { let _ = write!(hex, "??"); } }
        }
        println!("icom-hv: subsoak main {name} {at:#010x} {}", hex.as_str());
    }
}
#[cfg(feature = "test-subcpu-knobs")]
const SUBSOAK_MAIN: &[(&str, u32, u32)] = &[
    ("link", 0x204b8020, 0x4f),
    ("sent", 0x204b806f, 19),
    ("reply", 0x204b8082, 52),
    ("wanted", 0x204b80b6, 19),
    ("values", 0x20479e60, 17),
];

/// The loud boot line for the bus-master test stimuli.
#[cfg(any(feature = "test-dma-slow-stop", feature = "test-openvg-no-ack"))]
fn test_stimulus_banner() {
    #[cfg(feature = "test-dma-slow-stop")]
    {
        use rza1::test_stimulus::{DMA_STOP_CH, DMA_STOP_MS};
        let mut which = heapless_line();
        let _ = match DMA_STOP_CH { Some(ch) => write!(which, "channel {ch}"), None => write!(which, "every channel enabled at its CLREN") };
        let mut long = heapless_line();
        let _ = match DMA_STOP_MS { Some(ms) => write!(long, "for {ms} ms"), None => write!(long, "for ever") };
        println!("icom-hv: *** TEST BUILD test-dma-slow-stop: after CLREN, {} keeps CHSTAT.TACT set {} ***", which.as_str(), long.as_str());
    }
    #[cfg(feature = "test-openvg-no-ack")]
    match rza1::test_stimulus::OPENVG_ACK_MS {
        Some(ms) => println!("icom-hv: *** TEST BUILD test-openvg-no-ack: STBACK2 bit 0 (OpenVG) acknowledges {ms} ms after its request ***"),
        None => println!("icom-hv: *** TEST BUILD test-openvg-no-ack: STBACK2 bit 0 (OpenVG) never acknowledges ***"),
    }
}

/// DEBUG ONLY (`spibsc-trace`): every guest access to the boot flash's
/// controller (SPIBSC0), the CPG (module stops, clocks) and port 9's
/// function registers (the SPI pins), in order, with the guest PC and
/// time: a register-level trace of a flash driver, to compare Icom's with
/// another's. `scope-trace`: the IC-9700 FPGA's two scope units' control
/// words (CS1 +0x800..+0x80f, +0xc00..+0xc0f) and the mailbox commit and
/// acknowledge (+0x73c, +0x7e8), and the audio-gate word (+0x738) as
/// the guest writes it, before any guard. `subcpu-trace`: the sub-CPU link as
/// E1.50 drives it - SCIF3's registers (polled status only on change),
/// port 0 and 5's data and function registers (the handshake lines and
/// P5_3/P5_4 between GPIO and TxD3/RxD3) and DMA channel 15, with the
/// frames themselves from the radio's control_trace. Floods the UART;
/// QEMU and bench only.
#[cfg(any(feature = "spibsc-trace", feature = "scope-trace", feature = "subcpu-trace"))]
fn spibsc_trace(write: bool, pc: u32, ipa: u32, size: u8, v: u32, ns: u64) {
    let what = match ipa {
        #[cfg(feature = "spibsc-trace")] 0x3fef_a000..=0x3fef_a0ff => "spibsc0",
        #[cfg(feature = "spibsc-trace")] 0xfcfe_0000..=0xfcfe_0fff => "cpg",
        #[cfg(feature = "spibsc-trace")] 0xfcfe_3000..=0xfcfe_7fff if ipa & 0xff == 0x24 => "port9",
        #[cfg(feature = "scope-trace")] 0x0400_0800..=0x0400_080f | 0x0400_0c00..=0x0400_0c0f => "scope",
        #[cfg(feature = "scope-trace")] 0x0400_073c | 0x0400_07e8 => "mailbox",
        #[cfg(feature = "scope-trace")] 0x0400_0738 => "audio-gate",
        #[cfg(feature = "subcpu-trace")] 0xe800_8800..=0xe800_882f => "scif3",
        #[cfg(feature = "subcpu-trace")] 0xfcfe_3000..=0xfcfe_7fff if matches!(ipa & 0xff, 0x00 | 0x14) => "port0/5",
        #[cfg(feature = "subcpu-trace")] 0xe820_05c0..=0xe820_05ff | 0xe820_0700..=0xe820_070f | 0xfcfe_101c => "dma15",
        _ => return,
    };
    // Polled registers (SCIF3's SCFSR and SCFDR, the ports' pin reads):
    // a read only when its value changes, per register.
    #[cfg(feature = "subcpu-trace")]
    if !write && (matches!(ipa, 0xe800_8810 | 0xe800_881c) || (0xfcfe_3200..=0xfcfe_32ff).contains(&ipa)
                  || (0xe820_05c0..=0xe820_05ff).contains(&ipa)) {
        static mut LAST: [(u32, u32); 8] = [(0, u32::MAX); 8];
        let last = unsafe { &mut *core::ptr::addr_of_mut!(LAST) };
        let slot = last.iter().position(|e| e.0 == ipa).or_else(|| last.iter().position(|e| e.0 == 0));
        if let Some(i) = slot {
            if last[i] == (ipa, v) { return; }
            last[i] = (ipa, v);
        }
    }
    // The acknowledge is polled: print a read of it only when it changes.
    #[cfg(feature = "scope-trace")]
    if ipa == 0x0400_07e8 && !write {
        static mut LAST: u32 = u32::MAX;
        if unsafe { LAST } == v { return; }
        unsafe { LAST = v; }
    }
    println!("spibsc-trace {ns} pc={pc:08x} {} {ipa:08x} = {v:08x} ({size}) {what}", if write { 'W' } else { 'R' });
}

/// Independent receive codec consumers; no modulation or modem-line callback.
#[cfg(feature = "ic9700-usb-codec")]
struct UsbCodec9700;
#[cfg(feature = "ic9700-usb-codec")]
static USB_CODEC_9700: UsbCodec9700 = UsbCodec9700;
#[cfg(feature = "ic9700-usb-codec")]
impl hv_core::pcm::PcmSink for UsbCodec9700 {
    fn push(&self, pcm: &[i16]) -> usize {
        #[cfg(feature = "usb-gadget-9700")]
        { bcm2710_net::usb_gadget::BRIDGE.push(pcm); }
        #[cfg(feature = "pi400")]
        { NETWORK_STREAM.push(pcm); }
        #[cfg(not(feature = "pi400"))]
        { bcm2710_net::links::AUDIO.push(pcm); }
        pcm.len()
    }
}

#[cfg(feature = "test-wdt-recovery")] mod wdt_recovery;

#[cfg(feature = "tx-trace")] mod tx_trace;
#[cfg(feature = "tx-path")] mod tx_path;

// Dependency feature unification must not enable passthrough behind hv's gate.
#[cfg(feature = "ic9700")]
const _: () = assert!(radio::TX_TRACE == cfg!(feature = "tx-trace"),
    "ic9700/tx-trace must be selected through hv/tx-trace");

#[cfg(feature = "test-txcheck")] mod txcheck;
#[cfg(feature = "test-rxlevel")] mod rxlevel;
#[cfg(feature = "test-dspreply")] mod dspreply;
#[cfg(feature = "test-periph-window")] mod periph_window;
#[cfg(feature = "test-dma4-rearm")] mod dma4_rearm;
#[cfg(feature = "test-regcat")] mod regcat;
#[cfg(feature = "test-pirtrace")] mod pirtrace;
#[cfg(feature = "test-vgcap")] mod vgcap;
#[cfg(feature = "test-f9aleave")] mod f9aleave;
#[cfg(feature = "test-giccsnap")] mod giccsnap; #[cfg(feature = "test-handover-census")] mod handover_census;
#[cfg(feature = "test-scif4-latched-err")] mod scif_latched_err;
#[cfg(feature = "test-ramwatch")] mod ramwatch;
#[cfg(feature = "test-dsplink-trace")] mod dsplink_trace;
