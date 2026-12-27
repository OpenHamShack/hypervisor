//! Core 3 publishes coherent NMEA snapshots; core 0 never waits for USB.
use core::{
    cell::UnsafeCell,
    fmt,
    sync::atomic::{AtomicBool, AtomicU32, Ordering},
};
pub use gps::{Parser, Snapshot};

pub struct Shared {
    busy: AtomicBool,
    revision: AtomicU32,
    value: UnsafeCell<Snapshot>,
}
// Access to value is exclusively guarded by busy, including reads.
unsafe impl Sync for Shared {}
impl Shared {
    pub const fn new() -> Self {
        Self {
            busy: AtomicBool::new(false),
            revision: AtomicU32::new(0),
            value: UnsafeCell::new(Snapshot::EMPTY),
        }
    }
    pub fn publish(&self, value: Snapshot) -> bool {
        if self
            .busy
            .compare_exchange(false, true, Ordering::Acquire, Ordering::Relaxed)
            .is_err()
        {
            return false;
        }
        unsafe {
            *self.value.get() = value;
        }
        self.revision.fetch_add(1, Ordering::Release);
        self.busy.store(false, Ordering::Release);
        true
    }
    pub fn take(&self, seen: &mut u32) -> Option<Snapshot> {
        if self.revision.load(Ordering::Acquire) == *seen
            || self
                .busy
                .compare_exchange(false, true, Ordering::Acquire, Ordering::Relaxed)
                .is_err()
        {
            return None;
        }
        let value = unsafe { *self.value.get() };
        *seen = self.revision.load(Ordering::Relaxed);
        self.busy.store(false, Ordering::Release);
        Some(value)
    }
    pub fn snapshot(&self) -> Option<Snapshot> {
        let mut seen = u32::MAX;
        self.take(&mut seen)
    }
}
impl Default for Shared {
    fn default() -> Self {
        Self::new()
    }
}
pub static LIVE: Shared = Shared::new();

pub struct Status(pub Snapshot);
impl fmt::Display for Status {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let s = &self.0;
        let grid = s.grid().unwrap_or(*b"------");
        write!(
            f,
            "gps={} sats={} grid={}",
            if !s.connected {
                "none"
            } else if s.fix {
                "fix"
            } else {
                "nofix"
            },
            s.used,
            core::str::from_utf8(&grid).unwrap_or("------")
        )
    }
}
pub fn status() -> Status {
    Status(LIVE.snapshot().unwrap_or(Snapshot::EMPTY))
}

/// Read-only control-port clock sample. Unlike the compact UI status, this
/// carries UTC and freshness, so a remote clock keeper need not trust a label
/// left over from a disconnected receiver. The parser dates UTC only from RMC.
pub struct TimeStatus(pub Snapshot, pub u64);
impl fmt::Display for TimeStatus {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let (s, now) = (&self.0, self.1);
        write!(f, "{}", Status(*s))?;
        if let Some(utc) = s.time(now) {
            write!(f, " utc_us={} time_age_us={} fix_age_us={} time_sentence=RMC",
                utc, now.saturating_sub(s.time_at_us), now.saturating_sub(s.position_at_us))
        } else {
            write!(f, " utc_us=- time_age_us=- fix_age_us=- time_sentence=-")
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Source {
    Network,
    Gps,
}
/// Keep the last network answer for twenty minutes (NTP asks every
/// fifteen). GPS provides UTC immediately before the first NTP answer,
/// or after network holdover expires. Loss of GPS leaves the RTC running.
pub struct Clock {
    network_at: Option<u64>,
    gps_at: Option<u64>,
    pub source: Option<Source>,
}
pub const NETWORK_HOLD_US: u64 = 20 * 60 * 1_000_000;
impl Clock {
    pub const fn new() -> Self {
        Self {
            network_at: None,
            gps_at: None,
            source: None,
        }
    }
    pub fn network(&mut self, now: u64) {
        self.network_at = Some(now);
        self.source = Some(Source::Network);
    }
    pub fn gps(&mut self, now: u64, s: &Snapshot) -> Option<i64> {
        if self
            .network_at
            .is_some_and(|at| now.saturating_sub(at) < NETWORK_HOLD_US)
        {
            return None;
        }
        let utc = s.time(now)?;
        if self.source != Some(Source::Gps)
            || self
                .gps_at
                .is_none_or(|at| now.saturating_sub(at) >= 60_000_000)
        {
            self.source = Some(Source::Gps);
            self.gps_at = Some(now);
            Some(utc)
        } else {
            None
        }
    }
}
impl Default for Clock {
    fn default() -> Self {
        Self::new()
    }
}
static mut CLOCK: Clock = Clock::new(); // core 3 alone, as are the NTP and USB loops
static SOURCE: AtomicU32 = AtomicU32::new(0);
pub fn source() -> &'static str {
    match SOURCE.load(Ordering::Acquire) {
        1 => "network",
        2 => "GPS",
        _ => "packing time",
    }
}
fn publish(now: u64, unix_us: i64) {
    crate::sntp::WALL_OFFSET_US.store((unix_us as u64).wrapping_sub(now), Ordering::Relaxed);
    crate::sntp::WALL_SETS.fetch_add(1, Ordering::Release);
}
pub(crate) fn network_time(now: u64, unix_us: i64) {
    unsafe {
        (&mut *(&raw mut CLOCK)).network(now);
    }
    SOURCE.store(1, Ordering::Release);
    publish(now, unix_us);
}
#[cfg(target_arch = "aarch64")]
pub(crate) fn time_step(now: u64, s: &Snapshot) {
    let c = unsafe { &mut *(&raw mut CLOCK) };
    let was = c.source;
    if let Some(utc) = c.gps(now, s) {
        SOURCE.store(2, Ordering::Release);
        publish(now, utc);
        if was != c.source {
            bcm2711::uart::print_line(format_args!(
                "gps: time {} UTC from GPS; the radio's clock follows it",
                crate::sntp::Civil::of(utc / 1_000_000)
            ));
        }
    }
}

#[cfg(target_arch = "aarch64")]
pub(crate) fn diagnostics(mut out: alloc::string::String) -> alloc::string::String {
    use core::fmt::Write;
    out.pop();
    let _ = core::write!(out, " {} clock_source={}\n", status(), source());
    out
}

/// Serial line stream for the IC-9700 DATA jack. Only core 3 produces;
/// core 0 consumes. A reconnect skips the previous device's backlog.
pub static NMEA: crate::links::Link<4096, 1> = crate::links::Link::new();
pub static RAW_DROPPED: AtomicU32 = AtomicU32::new(0);
pub fn raw(sentence: &[u8]) -> bool {
    if NMEA.to_radio.free() < sentence.len() {
        RAW_DROPPED.fetch_add(1, Ordering::Relaxed);
        return false;
    }
    NMEA.to_radio.push(sentence) == sentence.len()
}

/// Core 0 publishes the 9700's DATA Function routing after servicing SCIF5.
pub static DATA_FEED: AtomicU32 = AtomicU32::new(0);
pub fn data_feed() -> &'static str {
    match DATA_FEED.load(Ordering::Acquire) {1=>"off",2=>"no-device",3=>"enabled",_=>"not-applicable"}
}
