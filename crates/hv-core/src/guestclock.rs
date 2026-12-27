//! The guest's clock: the host's counter in guest nanoseconds, less the
//! host time the hypervisor has kept off it ("stolen" time).
//!
//! Why steal time at all. The guest's devices take their time from
//! `Ctx::now_ns`, and until now that was the host's counter since the
//! guest started. Work done at EL2 on the guest's core - an OpenVG slice,
//! a tessellator kick, the hypervisor's own LCD copy - therefore passed
//! as guest time with the guest unable to run, and any guest timeout
//! shorter than such a stretch expired unseen. The IC-9700's sub-CPU
//! handshake waits 200 us for a reply and 50 us a byte; with drawing
//! under way it never once saw a reply in time. On the radio the
//! drawing is done by a separate engine beside the CPU and the
//! hypervisor's copy does not exist, so neither should cost the guest
//! time: the hypervisor charges them here, and the guest's clock stands
//! still while they run. Only while the guest itself is running: work
//! done while it sleeps in WFI took nothing from it, and charging that
//! too would make the debt unpayable whenever the engine is never idle
//! (hv's `steal` has the run that showed it).
//!
//! What it costs, and the bound. A guest clock that stands still falls
//! behind the wall: the RTC, the 48 kHz speaker into HDMI and a live
//! receiver feed are all paced by the guest's clock and the world's. So
//! the lag (`debt`) is repaid when the guest is idle: a guest asleep in
//! WFI until a deadline sees its clock moved on to that deadline at
//! once, rather than after the wall time to it has passed. The guest
//! cannot tell (it was asleep, and wakes at the time it asked for), and
//! every deadline still fires, in order, at its own guest time; only the
//! wall time between them shrinks while debt remains. And the debt has a
//! ceiling (`max_debt`): past it, nothing more is charged and the guest's
//! clock runs with the host's again, so the guest is never more than that
//! behind the wall, however much drawing there is.
//!
//! Ordering rule for callers: `charge` only time that lies after every
//! `ns` reading already handed to a device in the same handler, and after
//! the last of them. Then the guest's clock never runs backwards (a test
//! below), because a charge is at most the time since those readings.

/// Immutable radio-time origin, sampled once before either peer enters.
/// Stage 2 must give both peers this same value and use `ns`/`host_ticks`
/// directly for mailbox time. It has no per-guest debt or idle fast-forward.
/// Coordinated pause/debt policy for paired guests belongs above this type.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct HostEpoch {
    ticks: u64,
    freq: u64,
    ns_per_tick: u64,
    #[cfg(feature = "snapshot")]
    bias_ns: u64,
}
impl HostEpoch {
    pub const fn new(ticks: u64, freq: u64) -> Self {
        assert!(freq != 0);
        Self { ticks, freq, #[cfg(feature = "snapshot")] bias_ns: 0, ns_per_tick: (1_000_000_000u128 << 32).div_ceil(freq as u128) as u64 }
    }
    #[cfg(feature = "snapshot")]
    pub fn restored(ticks: u64, freq: u64, guest_ns: u64) -> Self {
        Self { bias_ns: guest_ns, ..Self::new(ticks, freq) }
    }
    pub const fn ticks(self) -> u64 { self.ticks }
    pub const fn freq(self) -> u64 { self.freq }
    /// Same rounded 32.32 conversion as GuestClock, computed once at boot.
    pub fn ns(self, ticks: u64) -> u64 {
        let ns = ((ticks.saturating_sub(self.ticks) as u128 * self.ns_per_tick as u128) >> 32) as u64;
        #[cfg(feature = "snapshot")]
        let ns = ns.saturating_add(self.bias_ns);
        ns
    }
    pub fn host_ticks(self, ns: u64) -> u64 {
        #[cfg(feature = "snapshot")]
        let ns = ns.saturating_sub(self.bias_ns);
        // Split seconds from the fractional second so CNTFRQ's 32-bit
        // rate needs only native-width arithmetic on this hot path.
        // Keep the full-width fallback for callers with larger rates.
        let fraction = ns % 1_000_000_000;
        let ticks = if self.freq <= u64::MAX / 1_000_000_000 {
            (fraction * self.freq).div_ceil(1_000_000_000)
        } else {
            (fraction as u128 * self.freq as u128).div_ceil(1_000_000_000) as u64
        };
        self.ticks + (ns / 1_000_000_000).wrapping_mul(self.freq).wrapping_add(ticks)
    }
}

/// Single CPU emulation clock. Device work at EL2 takes no radio time;
/// running guest instructions and idle waits still advance the clock.
///
/// A stop may be dated back to when the exit began - the EL2 vector's
/// entry stamp, taken before hv_trap's own prologue and first lines - but
/// never before the last `resume` or the latest time read since it: a
/// device time already handed out must not be undercut.
///
/// `with_quantum` bounds one stretch of guest execution, as PairClock's
/// quantum does: a TCG thread the host descheduled, or whose timer the
/// host delivered late, is still "running" by the wall, but that is no
/// evidence the guest executed for that long. The excess is discarded,
/// never repaid. Idle waits (`stop_idle`) are not bounded: a guest asleep
/// until a deadline is owed the time to it.
pub struct EmulationClock {
    epoch: HostEpoch,
    excluded: u64,
    stopped: Option<u64>,
    /// When the guest last resumed, and the latest host time `resume` or
    /// a running `ns` has seen.
    resumed: u64,
    seen: core::cell::Cell<u64>,
    quantum: u64,
}
impl EmulationClock {
    pub const fn new(epoch: HostEpoch) -> Self {
        Self::with_quantum(epoch, u64::MAX)
    }
    /// `quantum` in host-counter ticks; MAX leaves execution unbounded.
    pub const fn with_quantum(epoch: HostEpoch, quantum: u64) -> Self {
        // The guest starts running at the epoch.
        Self { epoch, excluded: 0, stopped: None, resumed: epoch.ticks, seen: core::cell::Cell::new(epoch.ticks), quantum }
    }
    /// The end of a stretch of guest execution: an exit taken at `at`.
    pub fn stop(&mut self, at: u64) {
        assert!(self.stopped.is_none());
        let seen = self.seen.get();
        let at = at.max(seen);
        let limit = self.resumed.saturating_add(self.quantum).max(seen);
        if at > limit {
            self.excluded += at - limit;
        }
        self.stopped = Some(at);
    }
    /// The end of an idle wait (WFI held at EL2), unbounded.
    pub fn stop_idle(&mut self, now: u64) {
        assert!(self.stopped.is_none());
        self.stopped = Some(now.max(self.seen.get()));
    }
    pub fn resume(&mut self, now: u64) {
        if let Some(start) = self.stopped.take() {
            self.excluded += now.saturating_sub(start);
            self.resumed = self.resumed.max(now);
            self.seen.set(self.seen.get().max(now));
        }
    }
    pub fn ns(&self, now: u64) -> u64 {
        let t = match self.stopped {
            Some(t) => t,
            None => {
                self.seen.set(self.seen.get().max(now));
                now
            }
        };
        self.epoch.ns(t.saturating_sub(self.excluded))
    }
    pub fn host_ticks(&self, ns: u64) -> u64 {
        self.epoch.host_ticks(ns) + self.excluded
    }
}

/// Execution state of one CPU in a paired machine.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CpuTime { Running, Emulating, Idle }

struct PairTime {
    epoch: HostEpoch,
    last: u64,
    radio: u64,
    local: [u64; 2],
    started: bool,
    entered: [bool; 2],
    sampled: bool,
    cpus: [CpuTime; 2],
    quantum: u64,
    remaining: [u64; 2],
    deadlines: [u64; 2],
}
impl PairTime {
    fn settle(&mut self, now: u64) {
        let now = now.max(self.last);
        // Account each CPU's available execution separately, then expose
        // their minimum, never separate device clocks. Requiring simultaneous
        // Running states loses work when TCG alternates the two CPUs.
        let elapsed = now - self.last;
        if self.started {
            let ceiling = self.radio.saturating_add(self.quantum);
            for cpu in 0..2 {
                match self.cpus[cpu] {
                    CpuTime::Running if !self.sampled => {
                        let advance = elapsed.min(self.remaining[cpu])
                            .min(ceiling.saturating_sub(self.local[cpu]));
                        self.local[cpu] += advance;
                        self.remaining[cpu] -= advance;
                    }
                    CpuTime::Idle => {
                        self.local[cpu] = self.local[cpu].saturating_add(elapsed)
                            .min(self.deadlines[cpu].max(self.radio));
                    }
                    _ => {}
                }
            }
            self.radio = self.local[0].min(self.local[1]);
        }
        self.last = now;
    }
    fn state(&mut self, cpu: usize, state: CpuTime) {
        // A spurious wake withdraws only uncommitted idle time. It cannot
        // move the already published shared time backwards or borrow a
        // future idle deadline for subsequent execution.
        if self.cpus[cpu] == CpuTime::Idle && state != CpuTime::Idle {
            self.local[cpu] = self.radio;
        }
        self.cpus[cpu] = state;
        if state == CpuTime::Running {
            self.remaining[cpu] = self.quantum;
        }
        if state != CpuTime::Emulating { self.entered[cpu] = true; }
        if !self.started && self.entered.iter().all(|&v| v) {
            self.started = true;
        }
    }
}

/// One coherent clock: the minimum of two bounded execution horizons.
/// Host callbacks consume no CPU execution credit. Disjoint execution counts
/// even when the peer is emulating; neither CPU can lead by more than a quantum.
pub struct PairClock {
    locked: core::sync::atomic::AtomicBool,
    time: core::cell::UnsafeCell<PairTime>,
    epoch: HostEpoch,
    radio_ticks: core::sync::atomic::AtomicU64,
    emulating: core::sync::atomic::AtomicU8,
}
// All access to time is serialized by locked; no lock escapes a method.
unsafe impl Sync for PairClock {}
impl PairClock {
    pub const fn new(epoch: HostEpoch) -> Self {
        Self::with_quantum(epoch, u64::MAX)
    }
    /// Bound each interval between owner-core exits. A wall-clock TCG
    /// thread may be descheduled for arbitrarily long while marked Running;
    /// that is not evidence that either emulated CPU executed for that long.
    /// Excess time is discarded, never repaid as a burst of device events.
    /// `quantum` is in host-counter ticks; MAX retains the unbounded policy.
    pub const fn with_quantum(epoch: HostEpoch, quantum: u64) -> Self {
        Self::configured(epoch, quantum, false)
    }
    /// Execution credit supplied by an owner-core guest-only cycle counter.
    /// Wall time advances only genuine idle waits in this policy.
    pub const fn with_execution_samples(epoch: HostEpoch, quantum: u64) -> Self {
        Self::configured(epoch, quantum, true)
    }
    const fn configured(epoch: HostEpoch, quantum: u64, sampled: bool) -> Self {
        assert!(quantum != 0);
        Self { locked: core::sync::atomic::AtomicBool::new(false),
               epoch,
               radio_ticks: core::sync::atomic::AtomicU64::new(epoch.ticks),
               emulating: core::sync::atomic::AtomicU8::new(3),
               time: core::cell::UnsafeCell::new(PairTime {
                   epoch, last: epoch.ticks, radio: epoch.ticks,
                   local: [epoch.ticks; 2], started: false, entered: [false; 2], sampled,
                   cpus: [CpuTime::Emulating; 2],
                   quantum, remaining: [quantum; 2], deadlines: [u64::MAX; 2],
               }) }
    }
    fn with<T>(&self, f: impl FnOnce(&mut PairTime) -> T) -> T {
        use core::sync::atomic::Ordering::{Acquire, Relaxed, Release};
        while self.locked.compare_exchange_weak(false, true, Acquire, Relaxed).is_err() {
            core::hint::spin_loop();
        }
        let t = unsafe { &mut *self.time.get() };
        let answer = f(t);
        self.radio_ticks.store(t.radio, Release);
        self.emulating.store((t.cpus[0] == CpuTime::Emulating) as u8 |
            (((t.cpus[1] == CpuTime::Emulating) as u8) << 1), Release);
        self.locked.store(false, Release);
        answer
    }
    pub fn cpu(&self, cpu: usize, state: CpuTime, now: u64) {
        assert!(cpu < 2);
        self.with(|t| {
            t.settle(now);
            t.state(cpu, state);
        });
    }
    /// Report completed guest execution, then enter owner-private emulation.
    pub fn exit(&self, cpu: usize, ticks: u64, now: u64) {
        assert!(cpu < 2);
        self.with(|t| {
            assert!(t.sampled);
            t.settle(now);
            if t.started && t.cpus[cpu] == CpuTime::Running {
                let advance = ticks.min(t.remaining[cpu])
                    .min(t.radio.saturating_add(t.quantum).saturating_sub(t.local[cpu]));
                t.local[cpu] += advance;
                t.remaining[cpu] -= advance;
                t.radio = t.local[0].min(t.local[1]);
            }
            t.state(cpu, CpuTime::Emulating);
        });
    }
    /// Publish a genuine WFI/WFE wait and its earliest device deadline.
    /// Plain `cpu(Idle)` retains the previously published deadline.
    pub fn idle(&self, cpu: usize, deadline_ns: u64, now: u64) {
        assert!(cpu < 2);
        self.with(|t| {
            t.settle(now);
            t.deadlines[cpu] = if deadline_ns == u64::MAX { u64::MAX }
                else { t.epoch.host_ticks(deadline_ns) };
            t.state(cpu, CpuTime::Idle);
            t.local[cpu] = t.local[cpu].min(t.deadlines[cpu].max(t.radio));
        });
    }
    pub fn ns(&self, now: u64) -> u64 {
        // Model callbacks repeatedly read the published execution horizon.
        // Acquire loads suffice here: taking the cross-core exclusive lock
        // per device read creates needless TCG synchronization and contention.
        use core::sync::atomic::Ordering::Acquire;
        if self.emulating.load(Acquire) != 0 {
            return self.epoch.ns(self.radio_ticks.load(Acquire));
        }
        self.with(|t| { t.settle(now); t.epoch.ns(t.radio) })
    }
    pub fn host_ticks(&self, ns: u64, now: u64) -> u64 {
        use core::sync::atomic::Ordering::Acquire;
        if self.emulating.load(Acquire) != 0 {
            let radio = self.radio_ticks.load(Acquire);
            let target = self.epoch.host_ticks(ns);
            return if target >= radio { now.saturating_add(target - radio) }
                else { now.saturating_sub(radio - target) };
        }
        self.with(|t| { t.settle(now); t.epoch.host_ticks(ns) + t.last - t.radio })
    }
    pub fn peer_running(&self, cpu: usize) -> bool {
        assert!(cpu < 2);
        self.with(|t| t.cpus[1 - cpu] == CpuTime::Running)
    }
    /// Park this CPU after an emulation pass until its peer has finished
    /// too. The caller wakes the peer after each attempt, then waits for
    /// an event before retrying. Running is published atomically with the
    /// peer-state check, so a new pass either observes it or stops it.
    pub fn resume(&self, cpu: usize, now: u64) -> bool {
        assert!(cpu < 2);
        self.with(|t| {
            t.settle(now);
            t.state(cpu, CpuTime::Idle);
            if t.cpus[1 - cpu] == CpuTime::Emulating { return false; }
            t.state(cpu, CpuTime::Running);
            true
        })
    }
}

/// Fraction-preserving conversion of a filtered CPU cycle counter to the
/// common epoch's ticks. Construct once per owner, after enabling its PMU.
pub struct CycleCredit {
    last: u64,
    fraction: u64,
    scale: u64,
}

/// Host checkpoint deadline. MMIO exits must not postpone an outstanding
/// timer; after servicing it, all remaining EL2 work precedes the new interval.
#[derive(Debug)]
pub struct Checkpoint {
    at: u64,
    serviced: bool,
}
impl Default for Checkpoint { fn default() -> Self { Self::new() } }
impl Checkpoint {
    pub const fn new() -> Self { Self { at: 0, serviced: false } }
    pub fn serviced(&mut self) { self.serviced = true; }
    pub fn deadline(&mut self, now: u64, interval: u64) -> u64 {
        assert!(interval != 0);
        if self.at == 0 || self.serviced { self.at = now.saturating_add(interval); }
        self.at
    }
    pub fn resumed(&mut self) { self.serviced = false; }
}
impl CycleCredit {
    pub fn new(last: u64, ticks_hz: u64, cycles_hz: u64) -> Self {
        assert!(cycles_hz != 0);
        Self { last, fraction: 0, scale: (((ticks_hz as u128) << 32) / cycles_hz as u128) as u64 }
    }
    pub fn sample(&mut self, cycles: u64) -> u64 {
        let elapsed = cycles.wrapping_sub(self.last);
        self.last = cycles;
        let scaled = elapsed as u128 * self.scale as u128 + self.fraction as u128;
        self.fraction = scaled as u64 & 0xffff_ffff;
        (scaled >> 32) as u64
    }
}

/// Host counter ticks to guest nanoseconds, with stolen time.
#[derive(Clone, Debug)]
pub struct GuestClock {
    /// Guest time at the new host origin after loading a snapshot.
    #[cfg(feature = "snapshot")]
    bias_ns: u64,
    /// The host counter when the guest started.
    pub t_entry: u64,
    freq: u64,
    /// Guest nanoseconds per host tick, 32.32 fixed point, rounded up so
    /// that `ns(host_ticks(d)) >= d`: a deadline's host time is never
    /// read back as just short of it.
    ns_per_tick: u64,
    /// Host ticks the guest's clock is behind the host's.
    debt: u64,
    max_debt: u64,
    paused_at: Option<u64>,
    observed_host: core::cell::Cell<u64>,
    observed_ns: core::cell::Cell<u64>,
    /// Ticks charged, ticks refused at the ceiling, ticks repaid while the
    /// guest was idle, and the most debt there has been.
    pub charged: u64,
    pub refused: u64,
    pub repaid: u64,
    pub peak: u64,
}

impl GuestClock {
    /// `freq`: the host counter's rate; `max_debt`: the most host ticks the
    /// guest may fall behind (0: no stolen time; the guest's clock is the
    /// host's).
    pub const fn new(freq: u64, max_debt: u64) -> GuestClock {
        let ns_per_tick = ((1_000_000_000u128 << 32).div_ceil(freq as u128)) as u64;
        GuestClock { #[cfg(feature = "snapshot")] bias_ns: 0, t_entry: 0, freq, ns_per_tick, debt: 0, max_debt, paused_at: None, observed_host: core::cell::Cell::new(0), observed_ns: core::cell::Cell::new(0), charged: 0, refused: 0, repaid: 0, peak: 0 }
    }

    /// Single-guest compatibility clock. Paired guests use HostEpoch itself
    /// until a common stolen-time policy is implemented, never separate debts.
    pub const fn from_epoch(epoch: HostEpoch, max_debt: u64) -> Self {
        Self { t_entry: epoch.ticks, freq: epoch.freq, ns_per_tick: epoch.ns_per_tick,
            #[cfg(feature = "snapshot")] bias_ns: epoch.bias_ns,
            debt: 0, max_debt, paused_at: None, observed_host: core::cell::Cell::new(0), observed_ns: core::cell::Cell::new(0), charged: 0, refused: 0, repaid: 0, peak: 0 }
    }

    /// Guest nanoseconds at host counter `t`. A multiply keeping the high
    /// half: no division on the trap path.
    pub fn ns(&self, t: u64) -> u64 {
        let t = self.paused_at.map_or(t, |at| t.min(at));
        let ticks = t.saturating_sub(self.t_entry).saturating_sub(self.debt);
        let ns = ((ticks as u128 * self.ns_per_tick as u128) >> 32) as u64;
        #[cfg(feature = "snapshot")]
        let ns = ns.saturating_add(self.bias_ns);
        ns
    }

    /// Owner-core live reading. Older handler timestamps cannot undo a time
    /// already supplied to another device. Pure `ns` remains a conversion.
    pub fn sample(&self, t: u64) -> u64 {
        let t = self.paused_at.map_or(t, |at| t.min(at));
        self.observed_host.set(self.observed_host.get().max(t));
        let ns = self.ns(t).max(self.observed_ns.get());
        self.observed_ns.set(ns);
        ns
    }

    /// Keep only elapsed, unobserved time off the guest clock. Call after
    /// the handler's final device read. Excess is visible, never retroactive.
    pub fn charge_after(&mut self, ticks: u64, now: u64) -> u64 {
        let safe = if self.paused_at.is_some() { 0 }
            else { ticks.min(now.saturating_sub(self.observed_host.get())) };
        self.refused += ticks - safe;
        let charged = self.charge(safe);
        self.observed_host.set(self.observed_host.get().saturating_add(charged));
        charged
    }

    /// Explicit debugger/hang stop is independent of the bounded debt budget.
    pub fn pause(&mut self, now: u64) {
        if self.paused_at.is_none() {
            self.sample(now);
            self.paused_at = Some(now);
        }
    }
    pub fn resume(&mut self, now: u64) {
        if let Some(at) = self.paused_at.take() {
            self.t_entry += now.saturating_sub(at);
            self.observed_host.set(now);
        }
    }

    /// A serially interpreted companion CPU runs concurrently in hardware.
    /// Exclude its measured execution cost after the handler's final time
    /// read. This is an origin shift, never repayable stolen-time debt:
    /// charging that cost back to the companion creates positive feedback.
    pub fn exclude_coemulation(&mut self, ticks: u64) {
        self.t_entry = self.t_entry.saturating_add(ticks);
        self.observed_host.set(self.observed_host.get().saturating_add(ticks));
    }

    /// The host counter at guest time `ns` as things stand, rounded up so
    /// a deadline is never served early. Exact, with a division: once a
    /// timer event, not once a trap. A later charge moves it later; the
    /// caller re-arms after charging.
    pub fn host_ticks(&self, ns: u64) -> u64 {
        #[cfg(feature = "snapshot")]
        let ns = ns.saturating_sub(self.bias_ns);
        self.t_entry + self.debt + (ns as u128 * self.freq as u128).div_ceil(1_000_000_000) as u64
    }

    /// Rebase after restore, even when the fresh host's uptime is shorter
    /// than the saved guest's uptime. No device deadline changes domains.
    #[cfg(feature = "snapshot")]
    pub fn restore_at(&mut self, host: u64, guest_ns: u64) {
        self.t_entry = host;
        self.bias_ns = guest_ns;
        self.debt = 0;
        self.paused_at = None;
        self.observed_host.set(host);
        self.observed_ns.set(guest_ns);
    }

    /// Host ticks the guest's clock is behind.
    pub fn debt(&self) -> u64 {
        self.debt
    }

    /// Keep `ticks` of host time, just spent at EL2 on work the guest's
    /// CPU would not have done, off the guest's clock, up to the ceiling.
    /// Returns what was charged.
    pub fn charge(&mut self, ticks: u64) -> u64 {
        let c = ticks.min(self.max_debt - self.debt.min(self.max_debt));
        self.debt += c;
        self.charged += c;
        self.refused += ticks - c;
        self.peak = self.peak.max(self.debt);
        c
    }

    /// The guest is idle at host time `now` and has nothing to do before
    /// guest time `deadline_ns`: repay debt by moving its clock on towards
    /// the deadline, as far as the debt goes. True if the deadline has now
    /// been reached (the caller serves it at once).
    pub fn repay_idle(&mut self, now: u64, deadline_ns: u64) -> bool {
        self.repay_idle_capped(now, deadline_ns, u64::MAX)
    }

    /// A bounded advance per WFI opportunity, never beyond the next device
    /// deadline. No fabricated interrupt queue or replay of missed matches.
    pub fn repay_idle_capped(&mut self, now: u64, deadline_ns: u64, cap: u64) -> bool {
        if self.paused_at.is_some() { return false; }
        let at = self.host_ticks(deadline_ns);
        if at <= now {
            return true;
        }
        let r = (at - now).min(self.debt).min(cap);
        self.debt -= r;
        self.repaid += r;
        r == at - now
    }
}

/// Shift a host-wall-clock origin that bounds a run from outside the guest
/// clock (a fixed `--secs` limit, measured as `now() - origin`) forward by
/// `cost` host ticks of work already excluded from the guest clock itself
/// (`GuestClock::pause`/`resume`/`exclude_coemulation` above) or from a
/// crash/hang watchdog paused the same way.
///
/// Without this, deliberately guest-invisible work - a companion core's
/// boot burst, a drawing engine's compose step - still counts against a
/// wall-clock limit meant to bound the *guest's* own progress. icom-hv's
/// hv/src/main.rs pairs every `exclude_coemulation`/`crash_watch.pause`
/// with this call on its main-image budget's origin: a C5517 boot under
/// QEMU measured at up to 140 s of real host time, with the guest clock
/// explicitly paused for the whole thing, was otherwise consuming nearly
/// all of a 160 s budget before the guest had done anything of its own,
/// so the run stopped a few guest-seconds into boot with "main-image
/// budget spent" - read as a stall in the guest's own firmware, but a
/// charge against the wrong clock (icom-hv task c55coemu, 13 Dec 2026).
pub fn exclude_from_wall_budget(origin: u64, cost: u64) -> u64 {
    origin.saturating_add(cost)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn model_work_cannot_expire_a_radio_deadline_or_reverse_time() {
        let mut c = EmulationClock::new(HostEpoch::new(100, 1_000_000_000));
        assert_eq!(c.ns(110), 10);
        c.stop(120);
        for host in [120, 200, 10_000_000_000] {
            assert_eq!(c.ns(host), 20);
        }
        c.resume(10_000_000_000);
        assert_eq!(c.ns(10_000_000_000), 20);
        let deadline = c.host_ticks(200_020);
        assert_eq!(c.ns(deadline - 1), 200_019);
        assert_eq!(c.ns(deadline), 200_020);
        // Sleeping advances normally. No artificial repayment skips events.
        c.stop(deadline);
        c.resume(deadline + 1000);
        assert_eq!(c.ns(deadline + 1000), 200_020);
        assert_eq!(c.ns(c.host_ticks(250_020)), 250_020);
    }

    /// An MMIO exit is dated from its vector entry: the register save and
    /// prologue before hv_trap's first line are emulator work too, not
    /// guest time (notes/model-divergence.md, "Trap cost under QEMU").
    #[test]
    fn a_stop_dated_back_to_the_vector_entry_excludes_the_whole_exit() {
        let mut c = EmulationClock::new(HostEpoch::new(0, 1_000_000_000));
        // Guest runs 0..1000; the exit's vector entry is at 1000 and the
        // Rust handler starts at 1400. Devices see 1000, and the 600 ticks
        // of the whole exit (to 1600) are off the guest's clock.
        c.stop(1000);
        assert_eq!(c.ns(1400), 1000);
        c.resume(1600);
        assert_eq!(c.ns(1600), 1000);
        assert_eq!(c.ns(1700), 1100);
        // A stamp older than a time read since the resume (or older than
        // the resume itself) cannot take the clock back past that reading.
        let seen = c.ns(1700);
        c.stop(1500);
        assert_eq!(c.ns(1800), seen);
        c.resume(1800);
        assert_eq!(c.ns(1800), seen);
        c.stop(1700);
        assert_eq!(c.ns(1900), seen);
        c.resume(1900);
    }

    /// A host stall while the guest "runs" is not guest execution: past
    /// the quantum it is discarded. A sleep is not bounded, and a time
    /// read during a stretch is never undercut by the bound.
    #[test]
    fn a_stretch_of_execution_longer_than_the_quantum_is_a_host_stall() {
        // The first stretch runs from the epoch, not from counter zero.
        let mut c = EmulationClock::with_quantum(HostEpoch::new(1_000_000, 1_000_000_000), 1000);
        c.stop(1_000_400);
        assert_eq!(c.ns(1_000_400), 400);
        c.resume(1_000_400);
        assert_eq!(c.ns(1_000_500), 500);
        let mut c = EmulationClock::with_quantum(HostEpoch::new(0, 1_000_000_000), 1000);
        // 30 us "running" against a 1 us quantum: 1 us of guest time.
        c.stop(30_000);
        assert_eq!(c.ns(30_000), 1000);
        c.resume(30_000);
        assert_eq!(c.ns(30_500), 1500);
        // Inside the quantum, all of it counts.
        c.stop(30_800);
        assert_eq!(c.ns(30_800), 1800);
        // Idle: a 5 ms sleep is owed in full.
        c.resume(31_000);
        c.stop_idle(5_031_000);
        assert_eq!(c.ns(5_031_000), 5_001_800);
        c.resume(5_031_000);
        // A reading late in an overlong stretch stands.
        let late = c.ns(5_034_000);
        assert_eq!(late, 5_004_800);
        c.stop(5_040_000);
        assert_eq!(c.ns(5_040_000), late);
        c.resume(5_040_000);
        assert_eq!(c.host_ticks(c.ns(5_040_000)), 5_040_000);
    }


    #[test]
    fn a_companion_cost_is_excluded_once_and_never_repaid_as_device_time() {
        let mut c = GuestClock::from_epoch(HostEpoch::new(100, 1_000_000), 0);
        assert_eq!(c.sample(1100), 1_000_000);
        c.exclude_coemulation(10_000_000);
        assert_eq!(c.sample(10_001_100), 1_000_000);
        assert_eq!(c.sample(10_001_101), 1_001_000);
        assert_eq!(c.host_ticks(2_000_000), 10_002_100);
        assert_eq!(c.debt(), 0);
        assert!(!c.repay_idle(10_001_101, 2_000_000));
    }

    #[test]
    fn excluding_host_time_moves_a_wall_budgets_origin_forward_and_saturates() {
        assert_eq!(exclude_from_wall_budget(1_000, 500), 1_500);
        assert_eq!(exclude_from_wall_budget(u64::MAX - 1, 500), u64::MAX);
    }

    #[test]
    fn a_paused_companion_burst_no_longer_reads_as_a_guest_stall() {
        // Ticks/s, so the numbers below read as seconds.
        let freq = 1_000_000_000u64;
        let budget_ticks = 160 * freq;
        // The measured C5517 QEMU boot cost (icom-hv's DvDsp::boot_burst),
        // with the guest clock paused for the whole thing the same way
        // exclude_coemulation above pauses it for a companion core.
        let burst = 140 * freq;
        let origin = exclude_from_wall_budget(0, burst);
        // 150 s of real time has now passed in total: the 140 s burst the
        // guest never saw, plus 10 s in which it actually ran.
        let t = burst + 10 * freq;
        assert!(t - origin < budget_ticks, "10 guest seconds must not read as 150");
        assert_eq!(t - origin, 10 * freq);
    }

    #[test]
    fn compose_time_is_excluded_even_with_stolen_time_off_while_other_el2_time_stays_visible() {
        // The default IC-9700 Pi profile: max_debt 0 ("stolen-time" off),
        // so charge_after refuses everything and ordinary EL2 time (a
        // trap, housekeeping's other work) stays guest-visible wall time,
        // deliberately (notes/model-divergence.md). Composing the panel
        // for hv's own host display is different: VDC5 scans it out in
        // hardware on the radio, so hv's software stand-in must be kept
        // off the guest's clock whether or not "stolen-time" is built in.
        // `steal()` does this with `exclude_coemulation`, the same
        // mechanism already used for the real SUB/front-panel chips,
        // which is an origin shift rather than capped debt and so needs
        // no ceiling to work with.
        let mut c = GuestClock::from_epoch(HostEpoch::new(0, 1_000_000), 0);
        let mut last = c.sample(1_000);
        assert_eq!(last, 1_000_000);
        // 500 ticks of ordinary EL2 work this tick (a trap, a network
        // poll): refused in full under the "off" ceiling, so the guest
        // sees the whole 500 ticks pass, same as on real EL2 time today.
        assert_eq!(c.charge_after(500, 1_500), 0);
        let g = c.sample(1_500);
        assert!(g >= last, "ordinary EL2 time must not run the clock backwards");
        assert_eq!(g, 1_500_000, "unexcluded EL2 time is still wall time off");
        last = g;
        // The housekeeping tick's compose step then takes 300 ticks,
        // measured in `present_lcd` and excluded in `steal()` after this
        // tick's device reads (the ordering rule): the guest's clock does
        // not move across it, with nothing charged against any ceiling.
        c.exclude_coemulation(300);
        let g = c.sample(1_800);
        assert!(g >= last, "excluding compose time must not run the clock backwards");
        assert_eq!(g, 1_500_000, "the 300 excluded ticks bought the guest nothing");
        last = g;
        // Time after the exclusion resumes normally from the shifted
        // origin: the guest is not charged twice, nor frozen forever.
        let g = c.sample(1_900);
        assert!(g >= last);
        assert_eq!(g, 1_600_000);
        assert_eq!(c.debt(), 0, "an origin shift, never debt: nothing to repay or cap");
    }

    #[test]
    fn whole_mmio_exclusion_keeps_variable_decode_prefixes_monotonic() {
        let mut c = GuestClock::from_epoch(HostEpoch::new(0, 1_000_000_000), 0);
        // EL2 starts at 100, then the board sees time after 20 decode ticks.
        assert_eq!(c.sample(120), 120);
        c.exclude_coemulation(1_000); // entire handler ends at host 1100
        // The next, shorter decode prefix must not wrap a guest counter's
        // unsigned elapsed subtraction (115 - 120).
        assert_eq!(c.sample(1_115), 120);
        assert_eq!(c.sample(1_130), 130);
        assert_eq!(c.debt(), 0);
    }

    #[test]
    fn observed_reads_cannot_be_retroactively_stolen_or_reordered() {
        let mut c = GuestClock::from_epoch(HostEpoch::new(100, 1_000_000), 20_000);
        assert_eq!(c.sample(1_100), 1_000_000);
        assert_eq!(c.charge_after(900, 1_200), 100);
        assert_eq!(c.charge_after(900, 1_200), 0); // same elapsed time cannot be charged twice
        assert_eq!(c.sample(1_050), 1_000_000); // housekeeping's old entry timestamp
        assert_eq!(c.sample(1_200), 1_000_000);
        assert_eq!(c.refused, 1_700);
        assert_eq!(c.sample(1_250), 1_050_000);
    }

    #[test]
    fn full_debt_does_not_limit_debugger_or_hang_pause() {
        let mut c = GuestClock::from_epoch(HostEpoch::new(100, 1_000_000), 20_000);
        c.sample(100);
        assert_eq!(c.charge_after(20_000, 20_100), 20_000);
        c.pause(21_100);
        let frozen = c.sample(21_100);
        c.pause(22_100); // repeated halt polling is idempotent
        assert_eq!(c.sample(60_021_100), frozen);
        assert_eq!(c.ns(60_021_100), frozen);
        assert!(!c.repay_idle_capped(60_021_100, frozen+50_000, 50));
        assert_eq!(c.charge_after(1000,60_021_100),0);
        c.resume(60_021_100);
        assert_eq!(c.sample(60_021_100), frozen);
        assert_eq!(c.sample(60_022_100), frozen+1_000_000);
        assert_eq!(c.debt(),20_000);
    }

    #[test]
    fn ten_minutes_of_bursts_bound_skew_and_idle_advances() {
        let mut c = GuestClock::from_epoch(HostEpoch::new(1, 1_000_000), 20_000);
        let mut host = 1;
        let mut last = 0;
        for step in 0..2_400_000 {
            let guest = c.sample(host);
            assert!(guest >= last);
            last = guest;
            // Once a second a host-only 1 ms task interrupts the guest.
            if step % 4000 == 0 {
                host += 1000;
                c.charge_after(1000, host);
            }
            let debt = c.debt();
            let deadline = c.sample(host) + 250_000;
            c.repay_idle_capped(host, deadline, 50);
            assert!(debt - c.debt() <= 50);
            assert!(c.sample(host) < deadline);
            assert!(c.debt() <= 20_000);
            let wall = (host-1)*1000;
            assert!(wall >= c.sample(host));
            assert!(wall-c.sample(host) <= 20_000_000);
            host += 250;
        }
        assert_eq!(c.debt(),0);
        assert_eq!(c.refused,0);
        assert_eq!(c.sample(host), (host-1)*1000);
    }

    #[test]
    fn sustained_overload_exposes_ceiling_and_keeps_wall_bound() {
        let mut c = GuestClock::from_epoch(HostEpoch::new(1, 1_000_000),20_000);
        let mut host = 1;
        for _ in 0..1000 {
            let before = c.sample(host);
            host += 1000;
            c.charge_after(1000,host);
            assert!(c.sample(host) >= before);
            assert!(c.sample(host) >= (host-1-20_000.min(host-1))*1000);
        }
        assert_eq!(c.debt(),20_000);
        assert_eq!(c.refused,980_000);
    }

    #[test]
    fn cached_epoch_matches_original_conversion_at_boundaries() {
        for freq in [1, 19_200_000, 24_000_000, 54_000_000, 1_000_000_000, u32::MAX as u64, u64::MAX] {
            let epoch = HostEpoch::new(1000, freq);
            let mut original = GuestClock::new(freq, 0);
            original.t_entry = epoch.ticks();
            let mut t = 0x1234_5678_9abc_def0u64;
            for edge in [0, 999, 1000, 1001, u32::MAX as u64, u64::MAX] {
                assert_eq!(epoch.ns(edge), original.ns(edge));
            }
            for _ in 0..10_000 {
                t ^= t << 13; t ^= t >> 7; t ^= t << 17;
                assert_eq!(epoch.ns(t), original.ns(t));
                // Keep deadline -> counter arithmetic inside u64, as callers do.
                let ns = t % 1_000_000_000;
                assert_eq!(epoch.host_ticks(ns), original.host_ticks(ns));
            }
        }
    }
    #[test]
    fn peers_share_an_epoch_even_when_started_at_different_times() {
        let epoch = HostEpoch::new(1000, 54_000_000);
        let main = epoch;
        let sub = epoch;
        for t in [1000, 2000, 54_001_000] {
            assert_eq!(main.ns(t), sub.ns(t));
            assert!(main.ns(main.host_ticks(main.ns(t))) >= main.ns(t));
        }
        assert_eq!(main.ns(54_001_000), 1_000_000_000);
    }

    #[test]
    fn epoch_deadlines_keep_full_width_rounding() {
        // Exercise the native-width path, its boundary, and the wide-rate
        // fallback against the unsplit mathematical conversion. Include
        // deadlines beyond u64 tick range, whose low 64 bits are retained.
        for freq in [1, 19_200_000, 54_000_000, 62_500_000, u32::MAX as u64,
                     u64::MAX / 1_000_000_000, u64::MAX / 1_000_000_000 + 1, u64::MAX] {
            let epoch = HostEpoch::new(0, freq);
            for ns in [0, 1, 15, 16, 17, 999_999_999, 1_000_000_000, 1_000_000_001,
                       315_360_000_000_000_000, u64::MAX - 1, u64::MAX] {
                assert_eq!(epoch.host_ticks(ns),
                    (ns as u128 * freq as u128).div_ceil(1_000_000_000) as u64,
                    "rate {freq}, deadline {ns}");
            }
        }
    }

    #[test]
    fn each_cpu_excludes_emulation_and_idle_still_reaches_deadlines() {
        use CpuTime::*;
        let c = PairClock::new(HostEpoch::new(100, 1_000_000_000));
        assert_eq!(c.ns(200), 0, "boot setup is host work");
        c.cpu(0, Running, 200);
        assert_eq!(c.ns(250), 0, "the peer has not finished host setup");
        c.cpu(1, Running, 250);
        c.cpu(0, Emulating, 300);
        assert_eq!(c.ns(350), 50, "the rendezvous request stops radio time at entry");
        c.cpu(1, Emulating, 350);
        assert_eq!(c.ns(450), 50, "both unavailable: exclude the overlap once");
        c.cpu(0, Idle, 450);
        assert_eq!(c.ns(500), 50, "emulation alongside an idle peer is still host work");
        c.cpu(1, Idle, 500);
        assert_eq!(c.host_ticks(100, 500), 500, "settle the peer's earlier execution credit");
        assert_eq!(c.ns(550), 150, "both idle: next device deadline arrives normally");
        c.cpu(0, Emulating, 550);
        assert_eq!(c.ns(600), 150);
        c.cpu(0, Running, 600);
        assert_eq!(c.ns(650), 200);
        assert_eq!(c.ns(625), 200, "a late cross-core sample cannot move time backwards");
    }

    #[test]
    fn alternating_cpu_execution_counts_without_simultaneous_running() {
        use CpuTime::*;
        let c = PairClock::with_quantum(HostEpoch::new(0, 1_000_000_000), 1_000);
        c.cpu(0, Running, 0);
        c.cpu(1, Running, 0);
        c.cpu(0, Emulating, 100);
        c.cpu(1, Emulating, 200); // CPU 1 alone executed another 100 ticks
        c.cpu(0, Running, 200);
        c.cpu(0, Emulating, 300); // CPU 0 catches up during CPU 1's host work
        assert_eq!(c.ns(300), 200, "minimum execution, not intersection of host run intervals");
        assert_eq!(c.ns(10_000), 200, "neither CPU earns time during its model callback");
    }

    #[test]
    fn sampled_execution_excludes_entry_exit_and_all_el2_work() {
        use CpuTime::*;
        let c = PairClock::with_execution_samples(HostEpoch::new(0, 1_000_000_000), 1_000);
        c.cpu(0, Running, 0); c.cpu(1, Running, 0);
        assert_eq!(c.ns(10_000_000_000), 0, "raw counter time is not guest execution");
        c.exit(0, 700, 11_000_000_000);
        c.cpu(0, Running, 12_000_000_000);
        c.exit(1, 500, 13_000_000_000);
        assert_eq!(c.ns(14_000_000_000), 500);
        c.cpu(1, Running, 15_000_000_000);
        c.exit(1, 200, 16_000_000_000);
        assert_eq!(c.ns(17_000_000_000), 700);
    }

    #[test]
    fn sampled_execution_cannot_lead_a_peer_or_skip_its_idle_deadline() {
        use CpuTime::*;
        let c = PairClock::with_execution_samples(HostEpoch::new(0, 1_000_000_000), 1_000);
        c.cpu(0, Running, 0); c.cpu(1, Running, 0);
        c.exit(0, 100_000, 1_000_000);
        assert_eq!(c.ns(2_000_000), 0);
        c.idle(1, 1_500, 2_000_000);
        c.cpu(0, Running, 3_000_000);
        assert_eq!(c.ns(4_000_000), 1_000);
        c.exit(0, 100_000, 5_000_000);
        assert_eq!(c.ns(6_000_000), 1_500);
    }

    #[test]
    fn cycle_samples_preserve_sub_tick_credit_and_counter_wrap() {
        let mut c = CycleCredit::new(0, 62_500_000, 1_000_000_000);
        let mut total = 0;
        for cycles in 1..=1_000 {
            total += c.sample(cycles);
            assert_eq!(total, cycles / 16);
        }
        assert_eq!(c.sample(1_000), 0, "EL2 did not advance the filtered counter");
        let mut c = CycleCredit::new(u64::MAX - 5, 1_000_000_000, 1_000_000_000);
        assert_eq!(c.sample(9), 15);
    }

    #[test]
    fn mmio_rearming_cannot_starve_a_checkpoint_or_charge_its_el2_work() {
        let mut c = Checkpoint::new();
        assert_eq!(c.deadline(100, 10), 110);
        c.resumed();
        for now in [101, 105, 109, 120, 200] {
            assert_eq!(c.deadline(now, 10), 110, "MMIO cannot cancel an expired/pending checkpoint");
        }
        c.serviced();
        assert_eq!(c.deadline(210, 10), 220);
        assert_eq!(c.deadline(250, 10), 260, "finish model work before granting the next interval");
        c.resumed();
        assert_eq!(c.deadline(255, 10), 260);
    }

    #[test]
    fn paired_rendezvous_does_not_release_a_cpu_into_peer_emulation() {
        use CpuTime::*;
        let c = PairClock::new(HostEpoch::new(0, 1_000_000_000));
        c.cpu(0, Running, 0);
        c.cpu(1, Running, 0);
        c.cpu(0, Emulating, 100);
        assert!(c.peer_running(0));
        c.cpu(1, Idle, 120); // peer's physical doorbell acknowledged
        assert!(!c.peer_running(0));
        assert!(!c.resume(1, 200), "peer must wait for the emulation owner");
        assert_eq!(c.ns(250), 100);
        assert!(c.resume(0, 300));
        assert!(c.resume(1, 320));
        assert_eq!(c.ns(400), 200);
    }

    #[test]
    fn tcg_descheduling_cannot_spend_more_than_one_execution_quantum() {
        use CpuTime::*;
        let c = PairClock::with_quantum(HostEpoch::new(0, 1_000_000_000), 1_000);
        c.cpu(0, Running, 0);
        c.cpu(1, Running, 0);
        assert_eq!(c.ns(600), 600);
        assert_eq!(c.ns(60_000_000_000), 1_000);
        assert_eq!(c.ns(61_000_000_000), 1_000, "reads do not refill the quantum");
        c.cpu(0, Emulating, 61_000_000_000);
        c.cpu(1, Idle, 62_000_000_000);
        assert!(c.resume(0, 63_000_000_000));
        assert_eq!(c.ns(64_000_000_000), 2_000);
        // Deadline conversion includes discarded host time too.
        assert_eq!(c.host_ticks(3_000, 64_000_000_000), 64_000_001_000);
    }

    #[test]
    fn tcg_idle_wakes_at_the_first_peer_deadline_without_catch_up() {
        use CpuTime::*;
        let c = PairClock::with_quantum(HostEpoch::new(0, 1_000_000_000), 1_000);
        c.cpu(0, Running, 0);
        c.cpu(1, Running, 0);
        c.idle(0, 10_000_000, 100);
        c.idle(1, 5_000_000, 200);
        assert_eq!(c.ns(100_000_000_000), 5_000_000);
        assert_eq!(c.ns(200_000_000_000), 5_000_000, "an unserved deadline pins time");
        c.cpu(1, Emulating, 200_000_000_000);
        assert!(c.resume(1, 201_000_000_000));
        assert_eq!(c.ns(202_000_000_000), 5_001_000,
            "the woken CPU gets an execution slice before the next IRQ");
        c.idle(1, 15_000_000, 202_000_000_000);
        assert_eq!(c.ns(300_000_000_000), 10_000_000);
    }

    #[test]
    fn a_fast_peer_cannot_refill_the_other_cpus_execution_budget() {
        use CpuTime::*;
        let c = PairClock::with_quantum(HostEpoch::new(0, 1_000_000_000), 5_000);
        c.cpu(0, Running, 0);
        c.cpu(1, Running, 0);
        assert_eq!(c.ns(10_000), 5_000);
        for t in (20_000..100_000).step_by(10_000) {
            c.cpu(0, Emulating, t);
            c.cpu(0, Running, t + 1);
            assert_eq!(c.ns(t + 5_000), 5_000, "SUB has not made an owner-core exit");
        }
        c.cpu(1, Emulating, 100_000);
        c.cpu(1, Running, 110_000);
        assert_eq!(c.ns(120_000), 10_000);
    }

    #[test]
    fn a_running_peer_cannot_pass_a_sleeping_cpus_device_deadline() {
        use CpuTime::*;
        let c = PairClock::with_quantum(HostEpoch::new(0, 1_000_000_000), 100_000);
        c.cpu(0, Running, 0);
        c.cpu(1, Running, 0);
        c.idle(1, 10_000, 0);
        assert_eq!(c.ns(60_000_000_000), 10_000);
        c.cpu(0, Emulating, 61_000_000_000);
        c.cpu(0, Running, 62_000_000_000);
        assert_eq!(c.ns(63_000_000_000), 10_000, "the peer still has not serviced its wake");
        c.cpu(1, Emulating, 64_000_000_000);
        c.cpu(1, Running, 65_000_000_000);
        assert_eq!(c.ns(66_000_000_000), 110_000);
    }

    #[test]
    fn paused_reads_and_deadlines_match_the_settled_clock_without_a_read_lock() {
        use CpuTime::*;
        let c = PairClock::with_quantum(HostEpoch::new(100, 62_500_000), 313);
        c.cpu(0, Running, 100);
        c.cpu(1, Running, 100);
        c.cpu(0, Emulating, 200);
        let paused = c.ns(200);
        for now in [300, 1_000, 100_000, 3_750_000_100] {
            assert_eq!(c.ns(now), paused);
            for ns in [0, paused, paused + 1, 1_000_000, 60_000_000_000] {
                let cached = c.host_ticks(ns, now);
                let settled = c.with(|t| { t.settle(now); t.epoch.host_ticks(ns) + t.last - t.radio });
                assert_eq!(cached, settled);
            }
        }
        c.cpu(1, Emulating, 3_750_000_200);
        c.cpu(0, Running, 3_750_000_300);
        assert_eq!(c.ns(3_750_000_400), paused, "overlapping callbacks stay paused");
        c.cpu(1, Running, 3_750_000_500);
        assert!(c.ns(3_750_000_600) > paused);
    }

    #[test]
    fn host_emulation_does_not_consume_the_radio_liveness_deadline() {
        use CpuTime::*;
        use crate::{crash::{Reason, Watch}, vcpu::mode};
        let c = PairClock::new(HostEpoch::new(0, 1_000_000_000));
        c.cpu(0, Running, 0);
        c.cpu(1, Idle, 0);
        c.cpu(0, Emulating, 10);
        let mut watch = Watch::default();
        watch.activity(c.ns(10));
        assert_eq!(watch.sample(mode::SVC, c.ns(5_000_000_000), 1_000_000_000), None);
        assert!(c.resume(0, 5_000_000_000));
        assert_eq!(watch.sample(mode::SVC, c.ns(8_000_000_000), 1_000_000_000), None);
        assert_eq!(watch.sample(mode::SVC, c.ns(8_000_000_001), 1_000_000_000), Some(Reason::Silent));
    }

    #[cfg(feature = "snapshot")]
    #[test]
    fn coordinated_pause_and_restore_preserve_both_peers_deadlines() {
        let epoch = HostEpoch::new(1000, 54_000_000);
        let saved = epoch.ns(54_001_000);
        let restored = HostEpoch::restored(50, epoch.freq, saved);
        let main = GuestClock::from_epoch(restored, 0);
        let sub = GuestClock::from_epoch(restored, 0);
        assert_eq!(main.ns(50), saved);
        assert_eq!(sub.ns(50), saved);
        for dt in [0, 1, 5_000, 100_000_000] {
            let due = saved + dt;
            let host = restored.host_ticks(due);
            assert!(main.ns(host) >= due);
            assert_eq!(main.ns(host), sub.ns(host));
        }
    }

    const HZ: u64 = 19_200_000;

    #[cfg(feature="snapshot")]
    #[test]
    fn restore_to_shorter_host_uptime_keeps_all_device_deadlines() {
        let mut c=GuestClock::new(HZ,HZ/50);
        let saved_ns=123_456_789_012;
        c.restore_at(100,saved_ns);
        assert_eq!(c.ns(100),saved_ns);
        assert_eq!(c.ns(100+HZ),saved_ns+1_000_000_000);
        for dt in [0,100,250_000,100_000_000] {
            let d=saved_ns+dt;let host=c.host_ticks(d);
            assert!(c.ns(host)>=d);
            if dt>0 {assert!(c.ns(host-1)<d);}
        }
    }

    fn clock(max_debt: u64) -> GuestClock {
        let mut c = GuestClock::new(HZ, max_debt);
        c.t_entry = 1_000;
        c
    }

    #[test]
    fn without_debt_it_is_the_host_counter_in_ns() {
        let c = clock(0);
        assert_eq!(c.ns(1_000), 0);
        assert_eq!(c.ns(1_000 + HZ), 1_000_000_000);
        // Before the entry (never asked for, but never an underflow).
        assert_eq!(c.ns(0), 0);
    }

    #[test]
    fn a_deadline_read_back_is_never_short_of_itself() {
        let mut c = clock(HZ);
        for d in [0u64, 1, 51, 52, 53, 250_000, 999_999_999, 223_000_000_000, 3_600_000_000_000] {
            for debt in [0u64, 1, 7, 12_345] {
                c.debt = debt;
                let t = c.host_ticks(d);
                assert!(c.ns(t) >= d, "deadline {d} debt {debt}: {} at its host time", c.ns(t));
                // And one tick sooner is short of it: rounded up by less
                // than a tick. (Within a second of the start: the 32.32
                // rate's rounding grows with the count, by a nanosecond
                // in about four minutes, and the margin is a fraction of
                // one.)
                if d != 0 && d <= 1_000_000_000 {
                    assert!(c.ns(t - 1) < d, "deadline {d}: early by a tick");
                }
            }
        }
    }

    #[test]
    fn a_charge_stops_the_clock_for_its_length() {
        let mut c = clock(HZ);
        let t0 = 1_000 + 19_200; // 1 ms in
        let g0 = c.ns(t0);
        // 960 ticks (50 us) of work at EL2 from t0, then charged.
        assert_eq!(c.charge(960), 960);
        assert_eq!(c.ns(t0 + 960), g0);
        assert_eq!(c.ns(t0 + 960 + 19_200), g0 + 1_000_000);
        assert_eq!(c.debt(), 960);
    }

    #[test]
    fn the_clock_never_runs_backwards_across_a_charge() {
        // A handler reads the clock at its start, works, and charges at
        // most what it has spent since: any later reading is no earlier.
        let mut c = clock(HZ / 10);
        let mut t = 1_000u64;
        let mut last = 0;
        for k in 0..10_000u64 {
            let g = c.ns(t);
            assert!(g >= last, "step {k}: {g} after {last}");
            last = g;
            let spent = (k * 7919) % 3_000;
            t += spent;
            c.charge(spent * (k % 3) / 2); // none, half or all of it
            assert!(c.ns(t) >= g);
            t += (k * 104_729) % 500; // the guest runs
            if k % 5 == 0 {
                // Idle until a deadline a little ahead.
                let d = c.ns(t) + 20_000;
                if c.repay_idle(t, d) {
                    assert!(c.ns(t) >= d);
                }
            }
        }
    }

    #[test]
    fn debt_stops_at_the_ceiling_and_the_rest_is_refused() {
        let mut c = clock(1_000);
        assert_eq!(c.charge(600), 600);
        assert_eq!(c.charge(600), 400);
        assert_eq!(c.charge(50), 0);
        assert_eq!((c.debt(), c.charged, c.refused, c.peak), (1_000, 1_000, 250, 1_000));
        // Without stolen time nothing is ever charged.
        let mut off = clock(0);
        assert_eq!(off.charge(5_000), 0);
        assert_eq!(off.ns(1_000 + HZ), 1_000_000_000);
    }

    #[test]
    fn idle_repays_up_to_the_deadline_and_no_further() {
        let mut c = clock(HZ);
        c.charge(19_200); // 1 ms behind
        let now = 1_000 + 192_000; // 10 ms of host time in: 9 ms of guest
        assert_eq!(c.ns(now), 9_000_000);
        // A deadline 250 us ahead: reached at once, 250 us repaid.
        assert!(c.repay_idle(now, 9_250_000));
        assert_eq!(c.ns(now), 9_250_000);
        assert_eq!(c.debt(), 19_200 - 4_800);
        // One 2 ms ahead: only the remaining 0.75 ms can be repaid, and
        // the deadline is still ahead by 1.25 ms of host time.
        assert!(!c.repay_idle(now, 11_250_000));
        assert_eq!(c.debt(), 0);
        assert_eq!(c.ns(now), 10_000_000);
        assert_eq!(c.host_ticks(11_250_000) - now, 24_000);
        assert_eq!(c.repaid, 19_200);
        // A deadline already passed needs nothing repaid.
        assert!(c.repay_idle(now, 1));
    }
}
