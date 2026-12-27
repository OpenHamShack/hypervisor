//! Extra silicon execution time hidden by HCR.DC. The input is cumulative
//! guest residency (vector boundaries), never EL2 work or WFI time.
//! With QEMU icount shift=0 each nanosecond is one executed instruction.
//!
//! This is why hv has two clocks on the boot landmark lines and why they
//! diverge while the caches are off. The raw CNTPCT counter advances one
//! tick per retired instruction and models no cache-miss stall, so uncached
//! code runs at the same per-instruction rate as cached code -- far faster
//! than real RZ/A1H silicon, where every uncached fetch and load goes to
//! external memory. `guest_ns` = raw base + `extra_ns`, where `extra_ns`
//! is the caches-off guest residency scaled by `K-1`, puts that cost back
//! so the result tracks real-silicon wall time. `guest_ns` is hv's single
//! authoritative real-time base (see hv::guest_ns); the raw counter is only
//! the uncorrected QEMU reading. The two differ by exactly `extra_ns` -- the
//! divergence is fully accounted, not drift -- and are equal with caches on.
//! A boot's aggregate ratio is `1 + f*(K-1)` for caches-off fraction `f`.

use crate::guestclock::Checkpoint;
use core::cell::Cell;
use crate::{cond, esr::Cp32, vcpu::Frame};

/// A native SCTLR write and the maintenance needed before applying it.
#[derive(Debug, PartialEq, Eq)]
pub struct SctlrWrite {
    pub value: u64,
    pub publish_code: bool,
}

/// AArch32 operations trapped by HCR.TPU while either guest cache is off.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CacheMaintenance {
    InstructionAll,
    InstructionLine,
    DataLine,
}

impl CacheMaintenance {
    pub fn decode(c: &Cp32) -> Option<Self> {
        if c.read { return None; }
        match (c.opc1, c.crn, c.crm, c.opc2) {
            (0, 7, 5, 0) | (0, 7, 1, 0) => Some(Self::InstructionAll), // ICIALLU/IS
            (0, 7, 5, 1) => Some(Self::InstructionLine), // ICIMVAU
            (0, 7, 11, 1) => Some(Self::DataLine), // DCCMVAU
            _ => None,
        }
    }
}

#[derive(Debug)]
pub struct UncachedCost {
    last: u64,
    remainder: u128,
    pub extra_ns: u64,
    guest_sctlr: u64,
    observed_ns: Cell<u64>,
    checkpoint: Checkpoint,
}

impl UncachedCost {
    pub const fn new() -> Self {
        Self {
            last: 0,
            remainder: 0,
            extra_ns: 0,
            guest_sctlr: 0,
            observed_ns: Cell::new(0),
            checkpoint: Checkpoint::new(),
        }
    }

    pub const fn caches_off(sctlr: u64) -> bool {
        const CACHES: u64 = (1 << 2) | (1 << 12);
        sctlr & CACHES != CACHES
    }

    pub fn sctlr(&self) -> u64 {
        self.guest_sctlr
    }

    /// Call after sampling the OLD policy, before resuming the guest.
    /// This is the guest's MCR value, independent of native readback and HCR.DC.
    pub fn write_sctlr(&mut self, sctlr: u64) {
        self.guest_sctlr = sctlr;
    }

    /// Bits a Cortex-A9 r3p0 (the RZ/A1H's core) always reads as 1 in
    /// SCTLR, regardless of what was last written: 3, 4 (RES1 since
    /// ARMv7 deprecated the ARMv6 W/RES1 pair), 6 (RES1, the old ARMv6 B
    /// endianness bit), 22, 23 (RES1, the old U/XP alignment-model pair),
    /// and 27 (NMFI, wired to this chip's CFGNMFI input - not software
    /// visible as a 0). Confirmed against real silicon: the guest's own
    /// SCTLR write is 0x20c5_0038 (hv's crash dump in
    /// private/fw/runs/20261209-165534-2125558-ic9700-m1first/serial.log
    /// line 324) while every M1 boot capture on real RZ/A1H hardware at
    /// the equivalent point reads SCTLR_found=0x08c5_0078 (e.g.
    /// ~/.config/ohs/m1-972-silicon-20261210.log), across many different
    /// firmware builds. hv previously echoed the guest's last write back
    /// verbatim, so a guest probing SCTLR to detect real hardware (or to
    /// decide whether a RES1 bit stuck) saw hv's own value instead.
    const SCTLR_RES1: u32 = (1 << 3) | (1 << 4) | (1 << 6) | (1 << 22) | (1 << 23) | (1 << 27);

    /// AFE (bit 29, Access Flag Enable): the guest writes it (the 0x2000_0000
    /// in 0x20c5_0038 above is AFE=1) but every matching silicon capture
    /// reads SCTLR back with bit 29 clear regardless - this chip's A9 does
    /// not keep AFE set, i.e. it behaves as RAZ/WI here rather than RW.
    /// That is the one bit this fix forces off on read rather than on;
    /// everything else above is forced on.
    const SCTLR_RAZ: u32 = 1 << 29;

    /// Emulate the register/condition/PC part of an SCTLR trap. The caller
    /// has sampled residency under the old policy. HCR.DC makes even the
    /// guest's caches-off copies dirty cacheable stores: native ICIALLU
    /// alone cannot publish them. Publish RAM before changing M/C/I,
    /// including when reset disables I and starts fetching from memory.
    /// Maintenance and the native write must finish before ERET.
    pub fn access_sctlr(&mut self, f: &mut Frame, c: &Cp32, il32: bool) -> Option<SctlrWrite> {
        let mut write = None;
        if cond::trapped_passes(c.cv, c.cond, f.spsr) {
            if c.read {
                // The guest's last MCR, as the A9's fixed and config-wired
                // bits actually make it read back - not verbatim. The
                // written value (self.sctlr(), unmasked) still drives
                // caches_off() and the native sctlr_el1 write below: only
                // the guest-visible MRC result is corrected.
                let v = (self.sctlr() as u32 | Self::SCTLR_RES1) & !Self::SCTLR_RAZ;
                // ESR reports AArch32 Rt=PC as 31, not X15.
                if c.rt == 31 {
                    f.spsr = (f.spsr & !0xf000_0000) | (v as u64 & 0xf000_0000);
                } else {
                    f.set_reg(c.rt, v);
                }
            } else {
                let value = f.reg(c.rt) as u64;
                write = Some(SctlrWrite {
                    value,
                    publish_code: (self.sctlr() ^ value) & ((1 << 0) | (1 << 2) | (1 << 12)) != 0,
                });
                self.write_sctlr(value);
            }
        }
        f.skip(il32);
        write
    }

    /// Settle the interval under its OLD SCTLR before emulating a write.
    /// K is the total slowdown; the base clock already pays one share.
    pub fn sample(&mut self, guest_ticks: u64, freq: u64, k: u32) {
        let ticks = guest_ticks.wrapping_sub(self.last);
        self.last = guest_ticks;
        if Self::caches_off(self.guest_sctlr) && k > 1 {
            let scaled = ticks as u128 * (k - 1) as u128 * 1_000_000_000 + self.remainder;
            self.extra_ns = self.extra_ns.saturating_add((scaled / freq as u128) as u64);
            self.remainder = scaled % freq as u128;
        }
    }

    /// Keep accumulated cost through either cache transition. An older
    /// handler timestamp (or a later stolen-time adjustment) cannot undo a
    /// time already supplied to a device.
    pub fn guest_ns(&self, base_ns: u64) -> u64 {
        let ns = base_ns
            .saturating_add(self.extra_ns)
            .max(self.observed_ns.get());
        self.observed_ns.set(ns);
        ns
    }

    pub fn base_ns(&self, guest_ns: u64) -> u64 {
        guest_ns.saturating_sub(self.extra_ns)
    }

    pub fn timer_serviced(&mut self) {
        self.checkpoint.serviced();
    }
    pub fn resumed(&mut self) {
        self.checkpoint.resumed();
    }

    /// `device_at` has already removed accumulated cost via base_ns().
    /// Predict only its remaining execution interval at K; housekeeping is
    /// a host deadline. While idle there is no additional execution charge.
    pub fn timer_deadline(
        &mut self,
        now: u64,
        freq: u64,
        host_at: u64,
        device_at: Option<u64>,
        k: u32,
        running: bool,
    ) -> u64 {
        let mut device_at = device_at.unwrap_or(u64::MAX);
        if running && k > 1 && Self::caches_off(self.guest_sctlr) {
            device_at = now
                .saturating_add(device_at.saturating_sub(now).div_ceil(k as u64))
                .min(now.saturating_add(freq.div_ceil(10_000)));
        }
        let at = host_at.min(device_at);
        if k <= 1 {
            return at;
        }
        // Allow the EL2 epilogue and ERET to finish, even for an overdue
        // device. Repeated MMIO must not postpone this outstanding floor.
        // Servicing the timer starts a fresh interval after EL2 work.
        at.max(self.checkpoint.deadline(now, freq.div_ceil(20_000)))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::guestclock::GuestClock;
    const ON: u64 = (1 << 2) | (1 << 12);
    const STOCK: u64 = 0x20c5_183d; // Pi 4 E1.50: M, C and I all set.

    /// An MRC of SCTLR (opc1=0, CRn=1, CRm=0, opc2=0), unconditional.
    fn sctlr_read(rt: u8) -> Cp32 {
        Cp32 { read: true, opc1: 0, crn: 1, crm: 0, opc2: 0, rt, cv: false, cond: 0 }
    }

    /// hv must not echo the guest's last SCTLR write back verbatim: real
    /// RZ/A1H silicon forces bits 3, 4, 6, 22, 23 (RES1) and 27 (NMFI, the
    /// CFGNMFI input) to 1 and bit 29 (AFE) to 0 no matter what was
    /// written, confirmed by matching hv/silicon captures of the same
    /// 0x20c5_0038 guest write reading back as 0x08c5_0078 on real
    /// hardware (see access_sctlr's doc comment for the two logs). A
    /// guest that probes SCTLR to tell hv apart from real silicon, or to
    /// check whether a RES1 bit stuck, must see the same answer here.
    #[test]
    fn guest_read_applies_the_a9s_fixed_bits_not_the_raw_write() {
        let mut c = UncachedCost::new();
        c.write_sctlr(0x20c5_0038);
        let mut f = Frame::default();
        let write = c.access_sctlr(&mut f, &sctlr_read(0), true);
        assert_eq!(write, None); // a read never asks for a native write
        assert_eq!(f.reg(0), 0x08c5_0078);
        // The write-side value (cache policy, native sctlr_el1) is kept
        // exactly as the guest wrote it - only the MRC result is masked.
        assert_eq!(c.sctlr(), 0x20c5_0038);
    }

    /// The forced bits apply however the guest last wrote, not only for
    /// the one captured value above: RES1 bits set even if the guest
    /// cleared them, NMFI set even if the guest cleared it, AFE clear
    /// even if the guest set it.
    #[test]
    fn guest_read_forces_bits_regardless_of_what_was_written() {
        let mut c = UncachedCost::new();
        c.write_sctlr(0); // guest clears everything, including RES1/NMFI
        let mut f = Frame::default();
        c.access_sctlr(&mut f, &sctlr_read(0), true);
        assert_eq!(f.reg(0), UncachedCost::SCTLR_RES1);

        let mut c = UncachedCost::new();
        c.write_sctlr(0xffff_ffff); // guest sets everything, including AFE
        let mut f = Frame::default();
        c.access_sctlr(&mut f, &sctlr_read(0), true);
        assert_eq!(f.reg(0), !UncachedCost::SCTLR_RAZ);
    }

    #[test]
    fn stock_caches_on_is_exactly_the_host_clock() {
        for freq in [19_200_000, 54_000_000, 1_000_000_000] {
            let clock = GuestClock::new(freq, 0);
            let mut c = UncachedCost::new();
            c.write_sctlr(STOCK);
            for ticks in [0, 1, freq / 1000, freq, 60 * freq] {
                c.sample(ticks, freq, 60);
                assert_eq!(c.guest_ns(clock.ns(ticks)), clock.ns(ticks));
                assert_eq!(c.extra_ns, 0);
            }
        }
    }

    #[test]
    fn either_guest_cache_off_runs_at_k_times_host_time() {
        for freq in [19_200_000, 54_000_000, 1_000_000_000] {
            let clock = GuestClock::new(freq, 0);
            for sctlr in [STOCK & !(1 << 2), STOCK & !(1 << 12), STOCK & !ON] {
                for k in [30, 60] {
                    let mut c = UncachedCost::new();
                    c.write_sctlr(sctlr);
                    for ticks in [1, freq / 1000, freq, 60 * freq] {
                        c.sample(ticks, freq, k);
                        let ns = c.guest_ns(clock.ns(ticks));
                        assert!(ns.abs_diff(clock.ns(ticks) * k as u64) <= k as u64);
                    }
                }
            }
        }
    }

    #[test]
    fn both_cache_transitions_preserve_time_and_the_inverse() {
        let freq = 19_200_000;
        let clock = GuestClock::new(freq, 0);
        let mut c = UncachedCost::new();
        c.write_sctlr(STOCK);
        c.sample(freq, freq, 60); // first MCR settles the caches-on interval
        let before_off = c.guest_ns(clock.ns(freq));
        c.write_sctlr(STOCK & !ON);
        assert_eq!(c.guest_ns(clock.ns(freq)), before_off);
        c.sample(2 * freq, freq, 60); // second MCR settles caches-off
        let before_on = c.guest_ns(clock.ns(2 * freq));
        assert_eq!(before_on, before_off + 60_000_000_000);
        c.write_sctlr(STOCK);
        assert_eq!(c.guest_ns(clock.ns(2 * freq)), before_on);
        c.sample(3 * freq, freq, 60);
        let after = c.guest_ns(clock.ns(3 * freq));
        assert_eq!(after, before_on + 1_000_000_000);
        assert_eq!(clock.host_ticks(c.base_ns(after)), 3 * freq);
        // Handlers sometimes retain a timestamp from before other work.
        assert_eq!(c.guest_ns(clock.ns(freq)), after);
        // Idle/EL2 advances base time, but adds no guest residency charge.
        let charge = c.extra_ns;
        c.sample(3 * freq, freq, 60);
        assert_eq!(c.guest_ns(clock.ns(4 * freq)), after + 1_000_000_000);
        assert_eq!(c.extra_ns, charge);
    }

    #[test]
    fn timer_at_cache_boundary_uses_retained_charge_and_new_rate() {
        let freq = 1_000_000_000;
        let clock = GuestClock::new(freq, 0);
        let mut c = UncachedCost::new();
        c.write_sctlr(STOCK);
        let now = 100_000;
        c.sample(now, freq, 60);
        let due = c.guest_ns(clock.ns(now)) + 6_000_000;
        let device_at = clock.host_ticks(c.base_ns(due));
        let host_at = now + 10_000_000;
        assert_eq!(
            c.timer_deadline(now, freq, host_at, Some(device_at), 60, true),
            device_at
        );
        c.write_sctlr(STOCK & !ON);
        let at = c.timer_deadline(now, freq, host_at, Some(device_at), 60, true);
        assert_eq!(at, now + 100_000); // 6 ms at K=60
        c.resumed();
        c.sample(at, freq, 60);
        assert_eq!(c.guest_ns(clock.ns(at)), due);
        // Exactly due and already overdue deadlines must allow ERET,
        // including immediately after switching caches back on.
        c.timer_serviced();
        c.write_sctlr(STOCK);
        let device_at = clock.host_ticks(c.base_ns(due));
        assert_eq!(device_at, at);
        let next = c.timer_deadline(at, freq, host_at, Some(device_at), 60, true);
        assert_eq!(next, at + 50_000);
        c.resumed();
        assert_eq!(
            c.timer_deadline(at + 10_000, freq, host_at, Some(device_at - 1), 60, true),
            next
        );
        c.timer_serviced();
        assert_eq!(
            c.timer_deadline(next, freq, host_at, Some(device_at), 60, true),
            next + 50_000
        );
    }

    #[test]
    fn timer_does_not_scale_housekeeping_or_idle_and_rounds_up() {
        let mut c = UncachedCost::new(); // caches off
        let now = 1_000_000;
        let freq = 1_000_000_000;
        let host_at = now + 80_000;
        assert_eq!(
            c.timer_deadline(now, freq, host_at, None, 60, true),
            host_at
        );
        // 3,000,001 ns at K=60 takes 50,001 host ticks, never 50,000.
        assert_eq!(
            c.timer_deadline(now, freq, now + 10_000_000, Some(now + 3_000_001), 60, true),
            now + 50_001
        );
        assert_eq!(
            c.timer_deadline(now, freq, now + 10_000_000, Some(now + 90_000), 60, false),
            now + 90_000
        );
        for k in [0, 1] {
            assert_eq!(
                c.timer_deadline(now, freq, host_at, Some(now + 1), k, true),
                now + 1
            );
        }
    }

    #[test]
    fn store_loop_icount_and_each_cache_bit() {
        // STR [r0],#4; SUBS r1,#1; BNE: three instructions per word.
        let n = 65_536;
        for sctlr in [0, 1 << 2, 1 << 12, ON] {
            let mut c = UncachedCost::new();
            c.write_sctlr(sctlr);
            c.sample(3 * n, 1_000_000_000, 60);
            if sctlr == ON {
                assert_eq!(c.extra_ns, 0);
            } else {
                assert!((n * 105..=n * 195).contains(&c.extra_ns));
            }
        }
    }

    #[test]
    fn transitions_idle_and_sampling_do_not_change_charge() {
        let mut c = UncachedCost::new();
        c.write_sctlr(ON);
        c.sample(100, 19_200_000, 60);
        c.write_sctlr(0);
        for t in 101..=1100 {
            c.sample(t, 19_200_000, 60);
        }
        let charged = c.extra_ns;
        c.sample(1100, 19_200_000, 60); // EL2 or WFI: no guest residency
        c.write_sctlr(ON);
        c.sample(5000, 19_200_000, 60);
        assert_eq!(c.extra_ns, charged);
        let mut once = UncachedCost::new();
        once.sample(1000, 19_200_000, 60);
        assert_eq!(once.extra_ns, charged);
    }

    /// The whole point of the two-clock landmark lines: across a boot the
    /// raw CNTPCT counter and guest_ns differ by EXACTLY the accounted
    /// uncached penalty and nothing else, so there is one consistent time
    /// base, not two that drift. Executes the real clock + cost code over a
    /// boot-shaped timeline (caches off, then on, with an EL2/idle gap) and
    /// checks the reconciliation, monotonicity and the round trip at every
    /// landmark -- the raw 62.5 MHz CNTPCT the real chip exposes.
    #[test]
    fn across_a_boot_the_two_clocks_reconcile_exactly() {
        const FREQ: u64 = 62_500_000; // raw CNTPCT, as the landmark lines read it
        let clock = GuestClock::new(FREQ, 0);
        let k = UNCACHED_K_FOR_TEST;

        // (guest_residency_delta, host_gap_ticks_with_no_guest_run, sctlr)
        // host_ctr advances by the residency plus any EL2/idle gap; only
        // caches-off *residency* is charged the penalty.
        let steps: [(u64, u64, u64); 5] = [
            (3_000, 0, 0),          // reset: caches OFF, uncached code
            (7_000, 0, 0),          // more uncached boot
            (50_000, 200, STOCK),   // caches ON (M/C/I), plus a short EL2 gap
            (0, 4_000, STOCK),      // pure idle/EL2: host moves, guest does not
            (90_000, 0, STOCK),     // main image, cached
        ];

        let mut c = UncachedCost::new();
        c.write_sctlr(steps[0].2);
        let mut guest_resid = 0u64;
        let mut host_ctr = 0u64;
        let mut prev_g = 0u64;
        let mut caches_off_resid = 0u64;

        for (d_resid, gap, sctlr) in steps {
            // The interval runs under the OLD policy, then the write lands.
            guest_resid += d_resid;
            host_ctr += d_resid + gap;
            if UncachedCost::caches_off(c.sctlr()) {
                caches_off_resid += d_resid;
            }
            c.sample(guest_resid, FREQ, k);
            c.write_sctlr(sctlr);

            let raw = clock.ns(host_ctr); // the uncorrected QEMU/CNTPCT reading
            let g = c.guest_ns(raw); // the authoritative real-silicon base

            // The entire divergence is the accounted penalty -- never drift.
            assert_eq!(g - raw, c.extra_ns);
            // guest_ns never goes backwards across the boot.
            assert!(g >= prev_g);
            prev_g = g;
            // host_ticks(base_ns(g)) recovers the raw counter we started from.
            assert_eq!(c.base_ns(g), raw);
            assert!(clock.host_ticks(raw).abs_diff(host_ctr) <= 1);
        }

        // The penalty equals the caches-off residency scaled by K-1, so the
        // boot's aggregate ratio is exactly 1 + f*(K-1) for the caches-off
        // fraction f -- the "~2.3x" is explained, not an unexplained gap.
        let expected_extra = clock.ns(caches_off_resid) * (k as u64 - 1);
        assert!(c.extra_ns.abs_diff(expected_extra) <= k as u64);
    }

    /// With the caches on for the whole boot there is no silicon penalty,
    /// so the two clocks are not merely reconcilable -- they are equal at
    /// every landmark. This is the degenerate case of the test above.
    #[test]
    fn caches_on_throughout_the_two_clocks_are_identical() {
        const FREQ: u64 = 62_500_000;
        let clock = GuestClock::new(FREQ, 0);
        let mut c = UncachedCost::new();
        c.write_sctlr(STOCK);
        for ticks in [0u64, 1, 25_000, 500_000, 90 * FREQ] {
            c.sample(ticks, FREQ, UNCACHED_K_FOR_TEST);
            let raw = clock.ns(ticks);
            assert_eq!(c.guest_ns(raw), raw);
            assert_eq!(c.extra_ns, 0);
        }
    }

    /// Reproduce the ~2.3x aggregate divergence from first principles: pick
    /// a caches-off fraction and show the end-of-boot ratio is exactly the
    /// documented 1 + f*(K-1), landing on ~2.3x. Executes the cost model.
    #[test]
    fn the_aggregate_ratio_is_a_pure_function_of_the_caches_off_fraction() {
        const FREQ: u64 = 1_000_000_000; // 1 tick = 1 ns: exact arithmetic
        let clock = GuestClock::new(FREQ, 0);
        let k: u32 = 60; // hv's default UNCACHED_K
        // f = 1.3/59 gives ratio 2.3 exactly: 130 of every 5900 ticks uncached.
        let caches_off = 130_000u64;
        let cached = 5_770_000u64; // total 5_900_000; f = 130/5900

        let mut c = UncachedCost::new();
        c.write_sctlr(0); // caches off
        c.sample(caches_off, FREQ, k);
        c.write_sctlr(STOCK); // caches on
        c.sample(caches_off + cached, FREQ, k);

        let host = caches_off + cached;
        let raw = clock.ns(host);
        let g = c.guest_ns(raw);
        // ratio g/raw == 1 + f*(K-1); here exactly 2.3x.
        assert_eq!(g * 10 / raw, 23);
        assert_eq!(g - raw, caches_off * (k as u64 - 1));
    }

    const UNCACHED_K_FOR_TEST: u32 = 60;

    #[test]
    fn disabled_and_single_speed() {
        for k in [0, 1] {
            let mut c = UncachedCost::new();
            c.sample(u32::MAX as u64, 1_000_000_000, k);
            assert_eq!(c.extra_ns, 0);
        }
    }
}
