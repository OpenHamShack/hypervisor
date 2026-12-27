//! Passive boot observations: host wall time, no changes to guest devices.
use super::*;
use cardstore::boots::{self, Live, Record};
use cardstore::store::Text;
use core::sync::atomic::{AtomicU64, Ordering};
static START: AtomicU64 = AtomicU64::new(0);
static LIVE: Live = Live::new();
static TEMPLATE: Global<Record> = Global::new();

pub fn early(t: u64) {
    START.store(t, Ordering::Relaxed);
    // Before the MMU is on, an exclusive/RMW can fail indefinitely. This
    // first observation has a single owner and needs only an ordinary store.
    LIVE.times[0][0].store(0, Ordering::Relaxed);
}
fn elapsed(t: u64) -> u64 {
    ((t.saturating_sub(START.load(Ordering::Relaxed)) as u128) * 1_000_000
        / arch::cntfrq_el0() as u128) as u64
}
/// Seconds since this `_start` (host wall time, not a per-guest-VM clock):
/// what `halt`'s reset-cause line reports, since it runs both before any
/// `Vm` exists (a bad boot state) and long after one may have been
/// rebuilt in place (`fwup::restart`), so it cannot read a `Vm` field.
/// Before `early` runs this is 0 - saturating, never a bogus large value
/// from wrapping against an unset START.
pub fn uptime_s(t: u64) -> u64 {
    elapsed(t) / 1_000_000
}
pub fn mark(m: usize, t: u64) {
    LIVE.mark(guest().id.0 as usize, m, elapsed(t));
}
pub fn start(pick: &[u8], #[allow(unused_variables)] saved: bool) {
    let mut name = Text::<16>::default();
    for (i, b) in radio::NAME
        .bytes()
        .filter(|b| b.is_ascii_alphanumeric())
        .enumerate()
        .take(16)
    {
        name.0[i] = b.to_ascii_lowercase();
    }
    let mut profile = heapless_line();
    use core::fmt::Write;
    let _ = write!(
        profile,
        "{}-{}{}{}{}{}{}-{}",
        if cfg!(feature = "pi400") {
            "pi400"
        } else {
            "bcm2710"
        },
        name.as_str(),
        if cfg!(feature = "ic7610-dual") {
            "-dual"
        } else {
            ""
        },
        if false { // Preserve the formatter's expression shape and image bytes.
            ""
        } else {
            ""
        },
        if cfg!(feature = "qemu") { "-qemu" } else { "" },
        if cfg!(feature = "pidebug") {
            "-debug"
        } else {
            ""
        },
        if cfg!(feature = "soft-vgic") {
            "-soft"
        } else {
            ""
        },
        env!("IHV_BOOT_PROFILE")
    );
    let r = Record {
        radio: name,
        build: Text::new(env!("IHV_BUILD_ID")).unwrap(),
        profile: Text::new(profile.as_str()).unwrap(),
        guests: if cfg!(feature = "ic7610-dual") { 2 } else { 1 },
        ..Record::EMPTY
    };
    unsafe {
        TEMPLATE.init(r);
    }
    #[cfg(feature = "net")]
    {
        #[allow(unused_mut)]
        let mut backend = None;
        #[cfg(feature = "card")]
        if saved {
            backend = Some(bcm2710_net::boots::Backend {
                load: card::boot_load,
                store: card::boot_store,
            });
        }
        #[cfg(feature = "picked")]
        if core::str::from_utf8(pick).is_ok_and(bcm2710_net::radios::valid_name) {
            backend = Some(bcm2710_net::boots::Backend {
                load: bcm2710_net::boot_load,
                store: bcm2710_net::boot_store,
            });
        }
        unsafe {
            bcm2710_net::boots::register(&LIVE, r, backend);
            bcm2710_net::boots::observer(operate);
        }
        #[cfg(feature = "picker")]
        unsafe {
            bcm2710_net::boots::register_history(bcm2710_net::boots::Backend {
                load: bcm2710_net::boot_load,
                store: bcm2710_net::boot_store,
            });
        }
        #[cfg(not(any(feature = "card", feature = "picked")))]
        bcm2710_net::links::set_idle(on_core3);
    }
    let _ = (r, pick);
}
#[cfg(all(feature = "net", not(any(feature = "card", feature = "picked"))))]
fn on_core3() {
    bcm2710_net::boots::poll();
}

/// Existing 10 Hz housekeeping. Wire times are mapped back to host ticks;
/// LCD/audio are sampled, so their precision is one housekeeping interval.
pub fn sample(vm: &Vm, t: u64) {
    #[cfg(feature = "ic7610-dual")]
    if LIVE.snapshot()[guest().id.0 as usize][boots::LCD] == boots::MISSING {
        for l in vm.board.soc.dev.vdc5.scanout().layers.iter().flatten() {
            let len = (l.stride as usize)
                .checked_mul(l.height as usize)
                .unwrap_or(0);
            if len == 0 || l.format.bits_per_pixel() == 0 {
                continue;
            }
            if let Ok(pa) = guest().memory.pa(l.addr, len, false) {
                let bytes = unsafe { core::slice::from_raw_parts(pa as *const u8, len) };
                if bytes.iter().any(|b| *b != 0) {
                    mark(boots::LCD, t);
                    break;
                }
            }
        }
    }
    if let Some(ns) = vm
        .board
        .soc
        .dev
        .scif
        .iter()
        .filter_map(|s| s.boot.first_line_ns)
        .min()
    {
        mark(boots::UART, host_ticks(vm, ns).min(t));
    }
    if let Some(ns) = vm
        .board
        .soc
        .dev
        .scif
        .iter()
        .filter_map(|s| s.boot.first_civ_reply_ns)
        .min()
    {
        mark(boots::CIV, host_ticks(vm, ns).min(t));
    }
    #[cfg(feature = "ic7300")]
    let samples = vm.board.parts.dsp.audio.speaker_samples;
    #[cfg(any(feature = "ic705", feature = "ic9700"))]
    let samples = vm.board.parts.audio.speaker().0;
    #[cfg(feature = "ic7610")]
    let samples = vm.board.parts.audio.samples;
    if samples > 0 {
        mark(boots::AUDIO, t);
    }
}

#[cfg(feature = "net")]
fn operate(g: usize) {
    LIVE.mark(g, boots::OPERATE, elapsed(arch::cntpct_el0()));
}
/// A guest watchdog restarts a single-radio profile in place. Hypervisor
/// start stays missing for that attempt: EL2 itself has not restarted.
#[cfg(feature = "net")]
pub fn restart(t: u64) { #[cfg(feature = "ic9700-regrank")] bcm2710_net::regrank::PHASE.store(0, Ordering::Release);
    LIVE.reset();
    START.store(t, Ordering::Release);
    mark(boots::GUEST, t);
}

/// A firmware-free summary for bounded QEMU captures and serial diagnostics.
pub fn report() {
    let r = Record {
        times: LIVE.snapshot(),
        ..unsafe { *TEMPLATE.shared() }
    };
    let mut line = heapless_line();
    println!(
        "boots: build={} profile={}",
        r.build.as_str(),
        r.profile.as_str()
    );
    for g in 0..r.guests as usize {
        for (m, name) in boots::MILESTONES.iter().enumerate() {
            if r.times[g][m] != boots::MISSING {
                use core::fmt::Write;
                let _ = write!(
                    line,
                    "boots: guest={g} milestone={name} us={}",
                    r.times[g][m]
                );
                println!("{}", line.as_str());
                line.clear();
            }
        }
    }
}

#[cfg(any(feature = "ic9700-regrank", feature = "ic9700-fpga-trace"))]
pub fn regrank_phase() -> u8 {
    let times = LIVE.snapshot()[0];
    if times[boots::OPERATE] != boots::MISSING { 3 }
    else if times[boots::LCD] != boots::MISSING { 2 }
    else { 1 }
}
#[cfg(any(feature = "ic9700-regrank", feature = "ic9700-fpga-trace"))]
pub fn regrank_boot() -> u64 { START.load(Ordering::Relaxed) }
