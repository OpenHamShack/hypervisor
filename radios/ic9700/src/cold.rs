//! cold-power: the parts of the IC-9700's power session that a warm boot
//! never meets, so hv modelled none of them before 24 Dec 2026 (the
//! cold-boot plan, section 3,
//! gaps G2, G4, G5, G10, G13).
//!
//! Under hv a stock boot always starts with every rail "up": the FPGA
//! configures the instant its stream gate opens, the DV DSP answers the
//! instant its reset lifts, and PWRS (P2_2) changes nothing. That is good
//! enough for stock, which only ever brings the radio up once, but the V0/V1
//! takeover drops PWRS, waits, and brings everything up itself; a model in
//! which dropping PWRS does nothing passes a takeover that would leave the
//! radio dark. So, behind the opt-in `cold-power` feature (other sessions'
//! gates keep the instant behaviour):
//!
//! * `Rails`: PWRS switches the FPGA, DSP and display supplies. They take
//!   `RISE_NS` to come up and hold for `COLLAPSE_NS` after PWRS drops; only
//!   a drop longer than that loses the FPGA's configuration and the DSP's
//!   program. A shorter drop is recorded (`short_drops`) because it is
//!   exactly the mistake a too-quick teardown makes. The sub CPU runs from
//!   H3R3V, which PWRS does not switch, and is not affected.
//! * `FpgaConfig`: nSTATUS, CONF_DONE and C8[3] with Step A's timing.
//! * `DspBoot`: the C5517 loads itself from IC331 through the CPLD (Cc[7]),
//!   so it reports only after a boot time, and only if the bus stayed with it.
//!
//! Tags as the plan uses them: PR proven on the radio, RC read in code,
//! EM seen in the emulator, INF inferred. Every INF number here is a knob
//! (`pub` field or constant) because the radio has not measured it yet.

const US: u64 = 1_000;
const MS: u64 = 1_000_000;

/// INF: the switched rails' rise to power-good. Nothing measures it; the
/// regulators are ordinary switchers and the stock power session waits
/// 10 ms after PWRS before FRES (RC, P6) and about 60 ms before it first
/// touches the FPGA, so 10 ms is inside what stock already allows.
pub const RISE_NS: u64 = 10 * MS;
/// INF (plan Q3, radio): how long the FPGA and DSP rails hold up after PWRS
/// drops. The plan's teardown holds PWRS low for at least 2 s; 100 ms here
/// is deliberately shorter, so a teardown that passes in hv with this value
/// is not relying on an optimistic guess.
pub const COLLAPSE_NS: u64 = 100 * MS;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RailState { Off, Rising, On, Holding }

/// PWRS and what it switches.
#[derive(Clone, Copy, Debug)]
pub struct Rails {
    pwrs: bool,
    since: u64,
    /// When the rails reach (or reached) power-good after the last rise
    /// from collapsed; a PWRS blip that never collapsed them keeps it.
    good_from: u64,
    /// Bumped each time the rails actually collapse; the FPGA and DSP models
    /// compare it with the one they were powered under.
    pub epoch: u32,
    collapsed: bool,
    pub collapse_ns: u64,
    pub rise_ns: u64,
    /// PWRS drops that ended before the rails collapsed.
    pub short_drops: u32,
    /// The length of the last PWRS-low period that ended, in ns.
    pub last_dwell_ns: Option<u64>,
    /// The supply-good detector (S-1009N30 on the always-on side, P4_11 /
    /// IRQ3): high while DC is present. Only `dc_loss` drops it; PWRS has
    /// nothing to do with it (RC, board map).
    pub dc_good: bool,
}

impl Rails {
    /// Power-on of the whole radio: PWRS is an input after reset, low, and
    /// the rails are already collapsed.
    pub const fn new() -> Self {
        Rails { pwrs: false, since: 0, good_from: 0, epoch: 0, collapsed: true, collapse_ns: COLLAPSE_NS,
                rise_ns: RISE_NS, short_drops: 0, last_dwell_ns: None, dc_good: true }
    }

    /// The PWRS level at `now`. Call `sync` first so a collapse that came
    /// due while PWRS was low is counted before a new rise.
    pub fn pwrs(&mut self, now: u64, high: bool) {
        self.sync(now);
        if high == self.pwrs { return; }
        if high {
            let dwell = now.saturating_sub(self.since);
            self.last_dwell_ns = Some(dwell);
            if !self.collapsed { self.short_drops += 1; }
        }
        if high && self.collapsed { self.good_from = now + self.rise_ns; }
        self.pwrs = high;
        self.since = now;
        if high { self.collapsed = false; }
    }

    /// Advances the collapse; true if the rails went down at this call.
    pub fn sync(&mut self, now: u64) -> bool {
        if !self.pwrs && !self.collapsed && now.saturating_sub(self.since) >= self.collapse_ns {
            self.collapsed = true;
            self.epoch += 1;
            return true;
        }
        false
    }

    pub fn state(&self, now: u64) -> RailState {
        match (self.pwrs, self.collapsed) {
            (true, _) if now >= self.good_from => RailState::On,
            (true, _) => RailState::Rising,
            (false, false) if now.saturating_sub(self.since) < self.collapse_ns => RailState::Holding,
            _ => RailState::Off,
        }
    }

    /// When the rails reached power-good, if they are good now.
    pub fn good_since(&self, now: u64) -> Option<u64> {
        match self.state(now) {
            // Holding: still up on the capacitors, good since before the drop.
            RailState::On | RailState::Holding => Some(self.good_from),
            _ => None,
        }
    }

    /// The DC input went away (or came back): the detector follows at once.
    pub fn dc_loss(&mut self, lost: bool) { self.dc_good = !lost; }
}

impl Default for Rails { fn default() -> Self { Self::new() } }

/// INF: Cyclone V power-on reset before it answers nCONFIG. The fast POR is
/// 4-12 ms; MSEL is not in any note, so the slow end of the fast range.
pub const FPGA_POR_NS: u64 = 12 * MS;
/// PR (16 Dec Step A): nSTATUS went low 1 us after nCONFIG low...
pub const NSTATUS_LOW_NS: u64 = US;
/// ...and high 405 us after nCONFIG was released.
pub const NSTATUS_HIGH_NS: u64 = 405 * US;
/// PR (Step A): CONF_DONE 2,052,444 us after nCONFIG low, the whole pass
/// 2.083 s. The stream itself is that less nSTATUS's 405 us and stock's few
/// microseconds of set-up between nSTATUS high and the gate; 2.052 s from the
/// gate is within 0.1% of either reading.
pub const STREAM_NS: u64 = 2_052 * MS;
/// INF (hv gap 30): C8[3] follows CONF_DONE after the FPGA's own start-up
/// (the Nios reloading the AGC banks). Step A found it already set at the
/// first check, 1000 us after CONF_DONE, so it is shorter than that.
pub const FINAL_LAG_NS: u64 = 500 * US;

pub const NSTATUS: u8 = 1 << 4;
pub const CONF_DONE: u8 = 1 << 5;
pub const FINAL_READY: u8 = 1 << 3;

/// The FPGA's configuration pins as C8 shows them, timed.
#[derive(Clone, Copy, Debug)]
pub struct FpgaConfig {
    nconfig: bool,
    changed: u64,
    stream_at: Option<u64>,
    done_at: Option<u64>,
    /// C8[3] latched: Step A saw it stay set through nCONFIG low and the
    /// following unconfigured nSTATUS-high read (C8 0x3e -> 0x0e -> 0x1e ->
    /// 0x3e), so only a power loss clears it here.
    final_ready: bool,
    epoch: u32,
    pub stream_ns: u64,
    /// None: C8[3] never comes (gap 30's run-2 failure, for retry tests).
    pub final_lag_ns: Option<u64>,
    /// Gate openings that ended before CONF_DONE (an aborted stream).
    pub aborted: u32,
    pub configs: u32,
}

impl FpgaConfig {
    pub const fn new() -> Self {
        FpgaConfig { nconfig: false, changed: 0, stream_at: None, done_at: None, final_ready: false,
                     epoch: 0, stream_ns: STREAM_NS, final_lag_ns: Some(FINAL_LAG_NS), aborted: 0, configs: 0 }
    }

    fn power(&mut self, rails: &Rails) {
        if rails.epoch != self.epoch {
            self.epoch = rails.epoch;
            self.stream_at = None;
            self.done_at = None;
            self.final_ready = false;
        }
    }

    fn nstatus(&self, now: u64, rails: &Rails) -> bool {
        let Some(good) = rails.good_since(now) else { return false };
        if !self.nconfig { return now.saturating_sub(self.changed) < NSTATUS_LOW_NS; }
        let from = (good + FPGA_POR_NS).max(self.changed);
        now >= from + NSTATUS_HIGH_NS
    }

    fn advance(&mut self, now: u64) {
        if let (Some(t), None) = (self.stream_at, self.done_at)
            && now >= t + self.stream_ns {
                self.done_at = Some(t + self.stream_ns);
                self.configs += 1;
            }
        if let (Some(d), Some(lag)) = (self.done_at, self.final_lag_ns)
            && now >= d + lag { self.final_ready = true; }
    }

    /// C2[0], nCONFIG, at `now`.
    pub fn set_nconfig(&mut self, now: u64, high: bool, rails: &Rails) {
        self.power(rails);
        self.advance(now);
        if high == self.nconfig { return; }
        self.nconfig = high;
        self.changed = now;
        if !high {
            if self.stream_at.is_some() && self.done_at.is_none() { self.aborted += 1; }
            self.stream_at = None;
            self.done_at = None;
        }
    }

    /// Cc[6], the CPLD's IC331 stream gate. The stream starts only with
    /// nSTATUS high (the FPGA ready for data); closing the gate before
    /// CONF_DONE abandons it.
    pub fn set_gate(&mut self, now: u64, open: bool, rails: &Rails) {
        self.power(rails);
        self.advance(now);
        if open {
            if self.stream_at.is_none() && self.done_at.is_none() && self.nstatus(now, rails) {
                self.stream_at = Some(now);
            }
        } else if self.done_at.is_none()
            && self.stream_at.take().is_some() { self.aborted += 1; }
    }

    /// C8's three configuration bits at `now`.
    pub fn status(&mut self, now: u64, rails: &Rails) -> u8 {
        self.power(rails);
        if rails.good_since(now).is_none() {
            return 0;
        }
        self.advance(now);
        let mut v = 0;
        if self.nstatus(now, rails) { v |= NSTATUS; }
        if self.done_at.is_some() { v |= CONF_DONE; }
        if self.final_ready { v |= FINAL_READY; }
        v
    }

    pub fn configured(&mut self, now: u64, rails: &Rails) -> bool {
        self.status(now, rails) & CONF_DONE != 0
    }
}

impl Default for FpgaConfig { fn default() -> Self { Self::new() } }

/// INF (plan G5): the C5517's self-boot from IC331, 1,412 READ frames and
/// 171,624 bytes (EM, notes/c55x-flash.md), at a bootloader SPI clock no note
/// gives. Stock allows 2.0 s, a nudge and 0.4 s more (RC, P11); a boot well
/// inside that and well above the instant hv had is what this tests.
pub const DSP_BOOT_NS: u64 = 1_000 * MS;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DspState { Reset, Booting { since: u64 }, Running, Failed }

/// The DV DSP's power, reset and boot.
#[derive(Clone, Copy, Debug)]
pub struct DspBoot {
    pub state: DspState,
    epoch: u32,
    pub boot_ns: u64,
    /// Boots that failed because the CPLD took the flash bus back early.
    pub failures: u32,
}

impl DspBoot {
    pub const fn new() -> Self {
        DspBoot { state: DspState::Reset, epoch: 0, boot_ns: DSP_BOOT_NS, failures: 0 }
    }

    /// CPLD +0 bit 5 (nRESET) and +c bit 7 (the flash bus to the DSP) as now
    /// written; returns whether the DSP is running (has sent its status).
    pub fn control(&mut self, now: u64, released: bool, bus: bool, rails: &Rails) -> bool {
        if rails.epoch != self.epoch || rails.good_since(now).is_none() {
            self.epoch = rails.epoch;
            self.state = DspState::Reset;
            if rails.good_since(now).is_none() { return false; }
        }
        self.state = match (self.state, released) {
            (_, false) => DspState::Reset,
            (DspState::Reset, true) if bus => DspState::Booting { since: now },
            // Released without the bus: the loader reads nothing it can use.
            (DspState::Reset, true) => DspState::Failed,
            (DspState::Booting { since }, true) if now >= since + self.boot_ns => DspState::Running,
            (DspState::Booting { .. }, true) if !bus => { self.failures += 1; DspState::Failed }
            (s, true) => s,
        };
        self.state == DspState::Running
    }
}

impl Default for DspBoot { fn default() -> Self { Self::new() } }

/// INF (plan G11): how long SDRAM keeps its contents without refresh.
/// JEDEC promises 64 ms; real parts at room temperature keep most cells for
/// seconds, and the hand-over software's SDRAM guard survived a WDT on the radio (PR,
/// soak outcome 3), so the default keeps everything and only reports the
/// gap. A build with ICOM_HV_SDRAM_RETAIN_MS=N loses SDRAM (fills it with
/// 0xdeadbeef) whenever refresh restarts more than N ms after it stopped:
/// N=64 is the strict JEDEC reading a crumb design must survive.
pub const SDRAM_RETAIN_NS: Option<u64> = match option_env!("ICOM_HV_SDRAM_RETAIN_MS") {
    Some(v) if !v.is_empty() => Some(ms_value(v.as_bytes()) * MS),
    _ => None,
};

const fn ms_value(b: &[u8]) -> u64 {
    let (mut v, mut i) = (0u64, 0);
    while i < b.len() {
        assert!(b[i].is_ascii_digit(), "ICOM_HV_SDRAM_RETAIN_MS: milliseconds");
        v = v * 10 + (b[i] - b'0') as u64;
        i += 1;
    }
    v
}

/// SDRAM refresh across a MAIN watchdog reset. The WDT resets the BSC, so
/// refresh stops until the bootstrap programs RTCSR again (G1's sequence);
/// internal RAM has no refresh and keeps everything (RC, BH:897).
#[derive(Clone, Copy, Debug)]
pub struct SdramRetention {
    pending: bool,
    stopped_at: Option<u64>,
    pub limit_ns: Option<u64>,
    /// The last stop-to-restart gap, ns.
    pub last_gap_ns: Option<u64>,
    /// Times SDRAM was lost.
    pub lost: u32,
}

impl SdramRetention {
    pub const fn new() -> Self {
        SdramRetention { pending: false, stopped_at: None, limit_ns: SDRAM_RETAIN_NS, last_gap_ns: None, lost: 0 }
    }
    /// The BSC has just been reset: refresh stopped. The time is taken at
    /// the next device access, the first thing the restarted CPU does.
    pub fn watchdog(&mut self) { self.pending = true; }
    pub fn access(&mut self, now: u64) {
        if self.pending { self.pending = false; self.stopped_at = Some(now); }
    }
    /// Refresh programmed again; true if SDRAM's contents are lost.
    pub fn refresh_started(&mut self, now: u64) -> bool {
        self.access(now);
        let Some(t) = self.stopped_at.take() else { return false };
        let gap = now.saturating_sub(t);
        self.last_gap_ns = Some(gap);
        let lost = self.limit_ns.is_some_and(|l| gap > l);
        if lost { self.lost += 1; }
        lost
    }
}

impl Default for SdramRetention { fn default() -> Self { Self::new() } }

/// Everything above, as the board holds it.
#[derive(Clone, Copy, Debug, Default)]
pub struct ColdPower {
    pub rails: Rails,
    pub fpga: FpgaConfig,
    pub dsp: DspBoot,
    pub sdram: SdramRetention,
}

impl ColdPower {
    /// The next time something here changes by itself: the rails
    /// collapsing, or the DSP finishing its boot (stock waits for its
    /// status by polling, but an event keeps that from depending on it).
    pub fn next_event_ns(&self) -> Option<u64> {
        let r = &self.rails;
        let collapse = (!r.pwrs && !r.collapsed).then(|| r.since + r.collapse_ns);
        let dsp = match self.dsp.state { DspState::Booting { since } => Some(since + self.dsp.boot_ns), _ => None };
        [collapse, dsp].into_iter().flatten().min()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn on_at(t: u64) -> Rails { let mut r = Rails::new(); r.pwrs(t, true); r }

    #[test]
    fn sdram_survives_a_short_refresh_gap_and_is_lost_past_the_limit() {
        let mut s = SdramRetention { limit_ns: Some(64 * MS), ..SdramRetention::new() };
        assert!(!s.refresh_started(5 * MS), "first programming after power-on: no gap");
        s.watchdog();
        s.access(1_000 * MS);
        assert!(!s.refresh_started(1_040 * MS));
        assert_eq!(s.last_gap_ns, Some(40 * MS));
        s.watchdog();
        s.access(2_000 * MS);
        assert!(s.refresh_started(2_065 * MS), "65 ms unrefreshed");
        assert_eq!(s.lost, 1);
        let mut keep = SdramRetention { limit_ns: None, ..SdramRetention::new() };
        keep.watchdog();
        keep.access(0);
        assert!(!keep.refresh_started(10_000 * MS), "the default only reports");
        assert_eq!(keep.last_gap_ns, Some(10_000 * MS));
    }

    #[test]
    fn next_event_is_the_collapse_then_the_dsp() {
        let mut c = ColdPower::default();
        assert_eq!(c.next_event_ns(), None);
        c.rails.pwrs(0, true);
        c.dsp.control(RISE_NS, true, true, &c.rails);
        assert_eq!(c.next_event_ns(), Some(RISE_NS + DSP_BOOT_NS));
        c.rails.pwrs(20 * MS, false);
        assert_eq!(c.next_event_ns(), Some(20 * MS + COLLAPSE_NS));
    }

    #[test]
    fn rails_rise_hold_and_collapse() {
        let mut r = Rails::new();
        assert_eq!(r.state(0), RailState::Off, "a radio off at the wall starts collapsed");
        r.pwrs(MS, true);
        assert_eq!(r.state(MS + RISE_NS - 1), RailState::Rising);
        assert_eq!(r.good_since(MS + RISE_NS), Some(MS + RISE_NS));
        r.pwrs(50 * MS, false);
        assert_eq!(r.state(50 * MS + COLLAPSE_NS - 1), RailState::Holding);
        assert!(r.good_since(50 * MS + COLLAPSE_NS - 1).is_some(), "the capacitors still carry it");
        assert!(!r.sync(50 * MS + COLLAPSE_NS - 1));
        assert!(r.sync(50 * MS + COLLAPSE_NS));
        assert_eq!((r.state(50 * MS + COLLAPSE_NS), r.epoch), (RailState::Off, 1));
        r.pwrs(3_000 * MS, true);
        assert_eq!((r.last_dwell_ns, r.short_drops), (Some(2_950 * MS), 0));
    }

    #[test]
    fn a_pwrs_drop_shorter_than_the_collapse_changes_nothing_but_is_counted() {
        let mut r = on_at(0);
        r.pwrs(100 * MS, false);
        r.pwrs(150 * MS, true);
        assert_eq!((r.epoch, r.short_drops, r.last_dwell_ns), (0, 1, Some(50 * MS)));
        assert_eq!(r.state(150 * MS), RailState::On, "PWRS back: rails were never down");
    }

    #[test]
    fn dc_loss_drops_the_supply_good_detector_only() {
        let mut r = on_at(0);
        r.dc_loss(true);
        assert!(!r.dc_good);
        assert_eq!(r.state(RISE_NS), RailState::On, "PWRS, not the detector, switches the rails");
    }

    /// Step A's C8 sequence, 0x3e -> 0x0e -> 0x1e -> 0x3e (without the jack
    /// bits 1-2), at its measured times.
    #[test]
    fn fpga_configuration_follows_step_a() {
        let r = on_at(0);
        let mut f = FpgaConfig::new();
        let t0 = 3_000 * MS;
        f.set_nconfig(10 * MS, true, &r);
        f.set_gate(100 * MS, true, &r);
        f.set_gate(100 * MS + STREAM_NS, false, &r);
        assert_eq!(f.status(t0, &r), 0x38, "configured once, as stock leaves it");
        f.set_nconfig(t0, false, &r);
        assert_eq!(f.status(t0, &r) & NSTATUS, NSTATUS, "nSTATUS lags nCONFIG by 1 us");
        assert_eq!(f.status(t0 + NSTATUS_LOW_NS, &r), 0x08, "C8 0x0e: only C8[3] left");
        let rel = t0 + 2 * US;
        f.set_nconfig(rel, true, &r);
        assert_eq!(f.status(rel + NSTATUS_HIGH_NS - 1, &r), 0x08);
        let ready = rel + NSTATUS_HIGH_NS;
        assert_eq!(f.status(ready, &r), 0x18, "C8 0x1e");
        f.set_gate(ready, true, &r);
        assert_eq!(f.status(ready + STREAM_NS - 1, &r), 0x18);
        assert_eq!(f.status(ready + STREAM_NS, &r), 0x38, "C8 0x3e");
        let done = ready + STREAM_NS - t0;
        assert!((2_052 * MS..2_053 * MS).contains(&done), "CONF_DONE {done} ns after nCONFIG low");
        assert_eq!((f.configs, f.aborted), (2, 0));
    }

    #[test]
    fn the_stream_needs_the_gate_open_throughout_and_nstatus_first() {
        let r = on_at(0);
        let mut f = FpgaConfig::new();
        f.set_nconfig(20 * MS, true, &r);
        let ready = RISE_NS + FPGA_POR_NS + NSTATUS_HIGH_NS;
        f.set_gate(ready - 1, true, &r);
        assert_eq!(f.status(ready + STREAM_NS, &r) & CONF_DONE, 0, "a gate opened before nSTATUS streams nothing");
        f.set_gate(ready + STREAM_NS, false, &r);
        f.set_gate(3_000 * MS, true, &r);
        f.set_gate(3_000 * MS + STREAM_NS / 2, false, &r);
        assert_eq!(f.status(6_000 * MS, &r) & CONF_DONE, 0);
        assert_eq!(f.aborted, 1, "closed half-way through");
    }

    #[test]
    fn final_ready_lags_conf_done_and_can_be_withheld() {
        let r = on_at(0);
        let mut f = FpgaConfig::new();
        f.set_nconfig(20 * MS, true, &r);
        f.set_gate(100 * MS, true, &r);
        let done = 100 * MS + STREAM_NS;
        assert_eq!(f.status(done, &r), NSTATUS | CONF_DONE);
        assert_eq!(f.status(done + FINAL_LAG_NS, &r), NSTATUS | CONF_DONE | FINAL_READY);
        let mut g = FpgaConfig { final_lag_ns: None, ..FpgaConfig::new() };
        g.set_nconfig(20 * MS, true, &r);
        g.set_gate(100 * MS, true, &r);
        assert_eq!(g.status(done + 1_000 * MS, &r), NSTATUS | CONF_DONE, "gap 30's run-2 state, 0x36");
    }

    #[test]
    fn a_long_pwrs_drop_unconfigures_the_fpga_and_a_short_one_does_not() {
        let mut r = on_at(0);
        let mut f = FpgaConfig::new();
        f.set_nconfig(20 * MS, true, &r);
        f.set_gate(100 * MS, true, &r);
        let t = 100 * MS + STREAM_NS + MS;
        assert!(f.configured(t, &r));
        r.pwrs(t, false);
        r.pwrs(t + COLLAPSE_NS / 2, true);
        assert!(f.configured(t + COLLAPSE_NS / 2, &r), "short drop: still configured");
        r.pwrs(t + COLLAPSE_NS, false);
        assert_eq!(f.status(t + COLLAPSE_NS + 1, &r) & CONF_DONE, CONF_DONE);
        r.sync(t + 3 * COLLAPSE_NS);
        assert_eq!(f.status(t + 3 * COLLAPSE_NS, &r), 0, "unpowered: every bit low");
        let up = t + 4 * COLLAPSE_NS;
        r.pwrs(up, true);
        assert_eq!(f.status(up + RISE_NS + FPGA_POR_NS + NSTATUS_HIGH_NS, &r), NSTATUS,
                   "powered again: nSTATUS (nCONFIG still high), unconfigured, C8[3] clear");
    }

    #[test]
    fn dsp_boots_only_with_the_bus_and_after_its_boot_time() {
        let r = on_at(0);
        let mut d = DspBoot::new();
        let t = 100 * MS;
        assert!(!d.control(t, true, true, &r));
        assert!(!d.control(t + DSP_BOOT_NS - 1, true, true, &r));
        assert!(d.control(t + DSP_BOOT_NS, true, true, &r));
        assert!(d.control(t + DSP_BOOT_NS + 1, true, false, &r), "running: the bus may go back");
        assert!(!d.control(t + 2 * DSP_BOOT_NS, false, false, &r));
        assert!(!d.control(t + 3 * DSP_BOOT_NS, true, true, &r));
        assert!(!d.control(t + 3 * DSP_BOOT_NS + 1, true, false, &r), "bus taken back mid-boot");
        assert_eq!((d.state, d.failures), (DspState::Failed, 1));
        assert!(!d.control(t + 5 * DSP_BOOT_NS, true, true, &r), "stays failed until reset");
    }

    #[test]
    fn dsp_loses_its_program_when_the_rails_collapse() {
        let mut r = on_at(0);
        let mut d = DspBoot::new();
        d.control(RISE_NS, true, true, &r);
        assert!(d.control(RISE_NS + DSP_BOOT_NS, true, true, &r));
        r.pwrs(2_000 * MS, false);
        r.sync(2_000 * MS + COLLAPSE_NS);
        assert!(!d.control(2_000 * MS + COLLAPSE_NS, true, true, &r));
        r.pwrs(3_000 * MS, true);
        assert!(!d.control(3_000 * MS + RISE_NS, true, true, &r), "boots again from the start");
        assert!(d.control(3_000 * MS + RISE_NS + DSP_BOOT_NS, true, true, &r));
    }
}
