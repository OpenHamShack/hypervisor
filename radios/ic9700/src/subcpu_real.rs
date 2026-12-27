//! Real private SX3913 firmware. The legacy parser is retained solely as
//! an independent ingress refusal observer; it supplies no replies/tuning.
#[path = "subcpu.rs"]
#[allow(dead_code)]
mod ingress;
pub use ingress::REPLY_MAX;
#[cfg(feature = "test-keyjack-closed")]
pub use ingress::KEYJACK_PATTERN;
use crate::stm32f030::{Machine, HZ};

static ROM: &[u8; 32768] = include_bytes!(env!("ICOM_SUBCPU_IMAGE"));

/// Front-panel contacts. True means held; electrical inputs are active low.
#[derive(Clone, Copy, Default, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Inputs { pub key_down: [bool; 2], pub auxiliary_down: [bool; 3] }

#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
// Version 4: silentsub's line_high (MAIN's P5_10 apart from the effective
// NRST); 5 when a test-subcpu-knobs build adds the knob's own test_low.
// silentsub added both fields at 3.
#[cfg_attr(all(feature = "snapshot", not(feature = "test-subcpu-knobs")), snapshot(version = 4))]
#[cfg_attr(all(feature = "snapshot", feature = "test-subcpu-knobs"), snapshot(version = 5))]
pub struct SubCpu {
    #[cfg_attr(feature = "snapshot", snapshot(binding))]
    host_clock: fn() -> u64,
    #[cfg_attr(feature = "snapshot", snapshot(binding))]
    pub host_cost: u64,
    #[cfg_attr(feature = "snapshot", snapshot(binding))]
    pub host_total: u64,
    #[cfg_attr(feature = "snapshot", snapshot(binding))]
    pub tx: tx_guard::GuestTxObserver,
    pub control: [u8; 19],
    pub machine: Machine,
    guard: ingress::SubCpu,
    pub frames: u32,
    pub replies: u32,
    pub log: [(u32, u8, u8); 24],
    pub n_log: usize,
    mosi_high: bool,
    request_high: bool,
    /// The SUB's effective NRST: MAIN's P5_10 (`line_high`) AND, in a
    /// test-subcpu-knobs build, the `reset` knob's own pulse.
    reset_high: bool,
    line_high: bool,
    #[cfg(feature = "test-subcpu-knobs")]
    test_low: bool,
    wire_last: u32,
    /// Bytes clocked in the current request window: a poll counts only as
    /// a whole FC 06 20 FE window (cmpflip-p2), never a matching tail of a
    /// longer or split frame.
    wire_len: u32,
    pub poll_last_ns: u64,
    pub poll_gap_ns: u64,
    pub polls: u32,
    /// TEST ONLY stimulus and its counters (subcpu_knobs.rs).
    #[cfg(feature = "test-subcpu-knobs")]
    pub soak: crate::subcpu_knobs::Soak,
    /// The build's schedule (`BUILT`); tests replace it.
    #[cfg(feature = "test-subcpu-knobs")]
    pub knobs: crate::subcpu_knobs::Knobs,
    /// Main drove PB5 low; the SUB sees it at this guest time (ns).
    #[cfg(feature = "test-subcpu-knobs")]
    send_low_due: Option<u64>,
    /// subcpu-trace: SCIF3 bytes as the SUB saw them. MOSI clocked while
    /// Main holds its request low (a send) and MISO clocked while it is
    /// high (a reply collection), emitted as "sub-tx" at the request's
    /// release and "sub-rx" at the next request, so a host can compare the
    /// exact bytes and order with what a RAM-resident logger claims. 64
    /// bytes each (a send is at most 22, a reply 52); more is truncated.
    #[cfg(feature = "subcpu-trace")]
    #[cfg_attr(feature = "snapshot", snapshot(binding))]
    wire: ([u8; 64], usize, [u8; 64], usize),
    /// link-timing: reply collections as the SUB sees them (below).
    #[cfg(feature = "link-timing")]
    #[cfg_attr(feature = "snapshot", snapshot(binding))]
    pub timing: LinkTiming,
}

/// Reply collection timing, for checking that a RAM patch in Main leaves
/// the SUB's reply budget alone. The SUB's TIM14 expires `8*N + 50 us`
/// after it starts the reply (notes/ic9700-subcpu-real.md, "Exact link
/// timer"); a conservative master-only budget measures from Main's PB5
/// low to PB5 high. `tim14` counts rises seen while the SUB is already in
/// TIM14's handler (exception 35): the real deadline missed. The last
/// sends are kept so a logger's claim about them can be checked.
#[cfg(feature = "link-timing")]
#[derive(Clone)]
pub struct LinkTiming {
    pub low_at: Option<u64>,
    pub bytes: u32,
    pub collections: u32,
    pub tim14: u32,
    /// PB5-low durations, 1 us bins; the last bin is everything longer.
    pub hist: [u32; 512],
    pub max_ns: u64,
    /// Smallest (8N + 50 us) - duration seen, ns; negative = over budget.
    pub margin_min_ns: i64,
    pub over_budget: u32,
    pub sends: [([u8; 24], u8); 16],
    pub n_sends: u32,
    tx: ([u8; 24], u8),
}
#[cfg(feature = "link-timing")]
impl Default for LinkTiming {
    fn default() -> Self {
        Self { low_at: None, bytes: 0, collections: 0, tim14: 0, hist: [0; 512], max_ns: 0,
               margin_min_ns: i64::MAX, over_budget: 0, sends: [([0; 24], 0); 16], n_sends: 0, tx: ([0; 24], 0) }
    }
}
#[cfg(feature = "link-timing")]
impl LinkTiming {
    /// The p-th percentile (0..=100) of the durations, in us.
    pub fn percentile(&self, p: u32) -> u32 {
        let total: u64 = self.hist.iter().map(|&n| n as u64).sum();
        if total == 0 { return 0; }
        let want = (total * p as u64).div_ceil(100).max(1);
        let mut seen = 0u64;
        for (us, &n) in self.hist.iter().enumerate() {
            seen += n as u64;
            if seen >= want { return us as u32; }
        }
        511
    }
    fn rise(&mut self, now_ns: u64, in_tim14: bool) {
        let Some(t) = self.low_at.take() else { return };
        let d = now_ns.saturating_sub(t);
        self.collections += 1;
        self.tim14 += in_tim14 as u32;
        self.hist[((d / 1000) as usize).min(511)] += 1;
        self.max_ns = self.max_ns.max(d);
        let margin = (8 * self.bytes as i64 + 50) * 1000 - d as i64;
        self.margin_min_ns = self.margin_min_ns.min(margin);
        self.over_budget += (margin < 0) as u32;
    }
}
impl SubCpu {
    pub fn new(region: &str, version: &str) -> Self {
        Self { host_clock: || 0, host_cost: 0, host_total: 0,
            tx: tx_guard::GuestTxObserver::new(), control: [0; 19], machine: Machine::new(ROM),
            guard: ingress::SubCpu::new(region, version), frames: 0, replies: 0,
            log: [(0, 0, 0); 24], n_log: 0, mosi_high: true, request_high: true, reset_high: true, line_high: true,
            #[cfg(feature = "test-subcpu-knobs")] test_low: false,
            wire_last: 0, wire_len: 0, poll_last_ns: 0, poll_gap_ns: 0, polls: 0,
            #[cfg(feature = "test-subcpu-knobs")] soak: Default::default(),
            #[cfg(feature = "test-subcpu-knobs")] knobs: crate::subcpu_knobs::BUILT,
            #[cfg(feature = "test-subcpu-knobs")] send_low_due: None,
            #[cfg(feature = "subcpu-trace")] wire: ([0; 64], 0, [0; 64], 0),
            #[cfg(feature = "link-timing")] timing: LinkTiming::default() }
    }
    fn note(&mut self, now: u64, event: u8, detail: u8) {
        #[cfg(feature = "test-subcpu-knobs")] self.soak.event(now, event, detail);
        if self.n_log < self.log.len() { self.log[self.n_log] = ((now / 1_000_000) as u32, event, detail); self.n_log += 1; }
    }
    pub fn ready(&self) -> bool { !self.reset_high || self.machine.hw.output(1, 7) }
    pub fn bind_host_clock(&mut self, clock: fn() -> u64) { self.host_clock = clock; }
    pub fn reply_line(&self) -> bool { !self.reset_high || self.machine.hw.output(1, 4) }
    /// Active-low SUB NRST. Start at the current absolute guest time, never
    /// execute the held interval on release. External inputs survive reset.
    pub fn reset_line(&mut self, now_ns: u64, high: bool) {
        self.step(now_ns);
        self.line_high = high;
        self.apply_nrst(now_ns);
    }
    fn apply_nrst(&mut self, now_ns: u64) {
        #[cfg(feature = "test-subcpu-knobs")]
        let high = self.line_high && !self.test_low;
        #[cfg(not(feature = "test-subcpu-knobs"))]
        let high = self.line_high;
        if high == self.reset_high { return; }
        self.reset_high = high;
        self.machine.cold_reset(self.machine.hw.ticks);
        self.guard.reset_line(now_ns, high);
        self.control = self.guard.control;
        self.wire_last = 0;
        self.wire_len = 0;
        self.note(now_ns, b'N', high as u8);
    }
    pub fn inputs(&mut self, now_ns: u64, input: Inputs) {
        self.step(now_ns);
        for i in 0..2 { self.machine.hw.pin(1, i as u32, !input.key_down[i]); }
        for i in 0..3 { self.machine.hw.pin(2, 13 + i as u32, !input.auxiliary_down[i]); }
        // A scripted PB0/PB1 flip outlives the panel's refresh of the rest.
        #[cfg(feature = "test-subcpu-knobs")]
        if let Some(high) = self.knobs.flip(now_ns / 1_000_000) { crate::subcpu_knobs::flip_contacts(&self.knobs, high, &mut self.machine); }
        self.machine.hw.pin(1, 2, false); // external TX permit is never granted
    }
    pub fn step(&mut self, now_ns: u64) {
        let ticks = ns_ticks(now_ns);
        #[cfg(feature = "test-subcpu-knobs")]
        self.knob_reset(now_ns);
        if !self.reset_high { self.machine.hw.ticks = ticks; return; }
        #[cfg(feature = "test-keyjack-closed")]
        {
            let closed = match KEYJACK_PATTERN {
                Some((c, o)) => (now_ns / 1_000_000) % (c + o) < c,
                None => true,
            };
            for bit in 0..2 { self.machine.hw.pin(1, bit, !closed); }
        }
        let before = (self.ready(), self.reply_line());
        let start = (self.host_clock)();
        core::mem::swap(&mut self.tx, &mut self.machine.hw.tx);
        #[cfg(feature = "test-subcpu-knobs")]
        {
            // The ADC script first: the next conversion samples it.
            if let Some(v) = self.knobs.channels(now_ns / 1_000_000) {
                for (c, &ch) in crate::subcpu_knobs::CHANNELS.iter().enumerate() { self.machine.hw.adc_values[ch] = v[c]; }
                self.soak.adc = v;
            }
            if let Some(high) = self.knobs.flip(now_ns / 1_000_000) {
                crate::subcpu_knobs::flip_inputs(&self.knobs, high, &mut self.machine);
            }
            // A late send-now: run to the moment the SUB sees PB5 fall.
            if let Some(due) = self.send_low_due.filter(|&d| d <= now_ns) {
                self.machine.run_until(due / 1_000_000_000 * HZ + due % 1_000_000_000 * HZ / 1_000_000_000);
                self.machine.hw.pin(1, 5, false);
                self.send_low_due = None;
            }
        }
        #[cfg(feature = "test-subcpu-knobs")]
        self.knob_fb01(now_ns);
        self.machine.run_until(ticks);
        core::mem::swap(&mut self.tx, &mut self.machine.hw.tx);
        let cost = (self.host_clock)().saturating_sub(start);
        self.host_cost = self.host_cost.saturating_add(cost);
        self.host_total = self.host_total.saturating_add(cost);
        if before.1 && !self.reply_line() {
            self.replies += 1; self.note(now_ns, b'W', 0);
            #[cfg(feature = "test-subcpu-knobs")] self.soak.offer(now_ns);
        }
        if !before.0 && self.ready() { self.note(now_ns, b'I', 0); }
        #[cfg(feature = "test-subcpu-knobs")]
        if before.0 && !self.ready() { self.soak.ack(); self.soak.event(now_ns, b'K', 0); }
    }
    pub fn request(&mut self, now_ns: u64, high: bool) {
        self.step(now_ns);
        if high != self.request_high { self.note(now_ns, if high { b'L' } else { b'R' }, 0); }
        #[cfg(feature = "link-timing")]
        if high != self.request_high {
            let t = &mut self.timing;
            if high && t.tx.1 > 0 {
                t.sends[(t.n_sends % 16) as usize] = t.tx;
                t.n_sends += 1;
            }
            t.tx.1 = 0;
        }
        #[cfg(feature = "subcpu-trace")]
        if high != self.request_high {
            let w = &mut self.wire;
            if high { crate::control_trace::emit("sub-tx", &w.0[..w.1]); w.1 = 0; }
            else { crate::control_trace::emit("sub-rx", &w.2[..w.3]); w.3 = 0; }
        }
        // The observer never advances its foreground loop: only the real
        // firmware owns ACK/offers. Feed whole request windows to the newer
        // mainline parser so its audited refusal sink still sees every frame.
        core::mem::swap(&mut self.tx, &mut self.guard.tx);
        self.guard.request(now_ns, high);
        core::mem::swap(&mut self.tx, &mut self.guard.tx);
        self.control = self.guard.control;
        self.frames = self.guard.frames;
        if high && !self.request_high && self.wire_len == 4 && self.wire_last == 0xfc0620fe {
            if self.polls != 0 { self.poll_gap_ns = now_ns - self.poll_last_ns; }
            self.poll_last_ns = now_ns;
            self.polls = self.polls.saturating_add(1);
            #[cfg(feature = "test-subcpu-knobs")] { self.soak.poll_frame(); self.soak.event(now_ns, b'P', 0); }
        }
        if !high && self.request_high { self.wire_last = 0; self.wire_len = 0; }
        self.request_high = high;
        self.machine.hw.pin(1, 6, high);
        #[cfg(feature = "test-subcpu-knobs")]
        { self.soak.request(high); if high { self.soak.frame_end(now_ns); } }
    }
    pub fn send_now(&mut self, now_ns: u64, high: bool, _out: &mut [u8]) -> usize {
        self.step(now_ns);
        self.mosi_high = high;
        #[cfg(feature = "test-subcpu-knobs")]
        {
            let delay = self.knobs.delay_us(now_ns / 1_000_000);
            self.soak.delay_us = delay;
            if high { self.send_low_due = None; }
            else if delay != 0 {
                // Main's line is low (idle filler follows mosi_high); the
                // SUB's input follows `delay` later, in step().
                self.send_low_due = Some(now_ns + delay as u64 * 1000);
                self.soak.delayed += 1;
                self.note(now_ns, b'S', high as u8);
                return 0;
            }
        }
        self.machine.hw.pin(1, 5, high);
        #[cfg(feature = "link-timing")]
        {
            if high { self.timing.rise(now_ns, self.machine.cpu.exception() == 35); }
            else if self.timing.low_at.is_none() { self.timing.low_at = Some(now_ns); self.timing.bytes = 0; }
        }
        self.note(now_ns, b'S', high as u8);
        0 // SPI bytes are returned only when SCIF3 actually clocks them.
    }
    pub fn cpu_byte(&mut self, b: u8) {
        #[cfg(feature = "test-subcpu-knobs")]
        self.soak.byte(b);
        if !self.reset_high { return; }
        self.wire_last = (self.wire_last << 8) | b as u32;
        self.wire_len = self.wire_len.saturating_add(1);
        core::mem::swap(&mut self.tx, &mut self.guard.tx);
        self.guard.cpu_byte(b);
        core::mem::swap(&mut self.tx, &mut self.guard.tx);
        self.control = self.guard.control;
        self.frames = self.guard.frames;
    }
    pub fn clock(&mut self, now_ns: u64, mosi: Option<u8>) -> u8 {
        self.step(now_ns);
        if !self.reset_high { return 0xff; }
        if let Some(b) = mosi { self.cpu_byte(b); }
        #[cfg(feature = "link-timing")]
        {
            let t = &mut self.timing;
            if t.low_at.is_some() { t.bytes += 1; }
            if let (false, Some(b)) = (self.request_high, mosi) {
                if (t.tx.1 as usize) < 24 { t.tx.0[t.tx.1 as usize] = b; t.tx.1 += 1; }
            }
        }
        let miso = self.machine.hw.spi_byte(mosi.unwrap_or(if self.mosi_high { 0xff } else { 0 }));
        #[cfg(feature = "subcpu-trace")]
        {
            let w = &mut self.wire;
            match (self.request_high, mosi) {
                (false, Some(b)) if w.1 < 64 => { w.0[w.1] = b; w.1 += 1; }
                (true, _) if w.3 < 64 => { w.2[w.3] = miso; w.3 += 1; }
                _ => {}
            }
        }
        miso
    }
    /// The `reset` knob: run the SUB to the pulse's edges exactly, so the
    /// held interval is never executed and the restart begins at the
    /// release time, whenever Main next touches the link.
    #[cfg(feature = "test-subcpu-knobs")]
    fn knob_reset(&mut self, now_ns: u64) {
        let Some((at_ms, hold_ms)) = self.knobs.reset else { return };
        let (low, high) = (at_ms * 1_000_000, (at_ms + hold_ms) * 1_000_000);
        if self.soak.reset_state == 0 && now_ns >= low {
            if self.reset_high {
                core::mem::swap(&mut self.tx, &mut self.machine.hw.tx);
                self.machine.run_until(ns_ticks(low));
                core::mem::swap(&mut self.tx, &mut self.machine.hw.tx);
            }
            self.test_low = true;
            self.apply_nrst(low);
            self.soak.reset_state = 1;
            self.soak.reset_low_ns = low;
            self.soak.event(low, b'N', 0);
        }
        if self.soak.reset_state == 1 && now_ns >= high {
            self.machine.hw.ticks = self.machine.hw.ticks.max(ns_ticks(high));
            self.test_low = false;
            self.apply_nrst(high);
            self.soak.reset_state = 2;
            self.soak.reset_high_ns = high;
            self.soak.event(high, b'N', 1);
        }
    }
    /// The `fb01` knob: one `FB 01 FE` request, as E1.50's boot sends it
    /// (fresh ACK first, 4 us bytes, request released after the last),
    /// started from the SUB's own clock when Main's lines and the offer
    /// are all idle, so it never interleaves with an E1.50 transaction.
    /// Runs inside step's observer swap: the TX audit sees every PF write.
    #[cfg(feature = "test-subcpu-knobs")]
    fn knob_fb01(&mut self, now_ns: u64) {
        let (Some(ms), 2, 0) = (self.knobs.fb01_ms, self.soak.reset_state, self.soak.fb01_done) else { return };
        let mut t = ticks_ns(self.machine.hw.ticks).max(self.soak.reset_high_ns + ms * 1_000_000);
        if t > now_ns { return; }
        // Main's lines cannot have moved since the last step (every edge
        // steps first), so only the SUB's own lines need re-checking at t.
        // The transaction (~40 us) may run the SUB a little past now_ns:
        // E1.50 polls P0_5/P5_4 every few microseconds, so waiting for a
        // step with room to spare never happened on the Pi 4. Main's next
        // edge then lands on the SUB that much late, once.
        if !(self.request_high && self.mosi_high) { return; }
        self.machine.run_until(ns_ticks(t));
        if !(self.machine.hw.output(1, 4) && self.machine.hw.output(1, 7)) { return; }
        self.soak.fb01_done = 1;
        self.soak.fb01_ns = t;
        self.soak.event(t, b'F', 0);
        core::mem::swap(&mut self.machine.hw.tx, &mut self.guard.tx);
        self.guard.request(t, false);
        core::mem::swap(&mut self.machine.hw.tx, &mut self.guard.tx);
        self.machine.hw.pin(1, 6, false);
        let mut acked = false;
        for _ in 0..200 {
            t += 1_000;
            self.machine.run_until(ns_ticks(t));
            if !self.machine.hw.output(1, 7) { acked = true; break; }
        }
        if acked {
            for b in [0xfb, 0x01, 0xfe] {
                t += 4_000;
                self.machine.run_until(ns_ticks(t));
                core::mem::swap(&mut self.machine.hw.tx, &mut self.guard.tx);
                self.guard.cpu_byte(b);
                core::mem::swap(&mut self.machine.hw.tx, &mut self.guard.tx);
                self.machine.hw.spi_byte(b);
            }
            t += 4_000;
            self.machine.run_until(ns_ticks(t));
        } else { self.soak.fb01_done = 2; }
        core::mem::swap(&mut self.machine.hw.tx, &mut self.guard.tx);
        self.guard.request(t, true);
        core::mem::swap(&mut self.machine.hw.tx, &mut self.guard.tx);
        self.machine.hw.pin(1, 6, true);
        self.control = self.guard.control;
        self.frames = self.guard.frames;
    }
    pub fn rf_hz(&self, rx: usize) -> Option<u64> { self.machine.hw.lo_hz.get(rx).copied().flatten() }
    pub fn next_event_ns(&self) -> Option<u64> {
        // STM32 deadlines belong to Machine::run_until, not Main's EL2
        // timer. Neither ACK nor the reply offer drives a Main interrupt:
        // Board::sub_sync advances to each GPIO poll, pin edge and SCIF
        // clock, and regular board service covers unsolicited changes.
        // Exporting every ADC/TIM deadline here creates an interrupt storm
        // on the serial host without exposing an earlier observable edge.
        None
    }
}

fn ns_ticks(ns: u64) -> u64 { ns / 1_000_000_000 * HZ + ns % 1_000_000_000 * HZ / 1_000_000_000 }
#[cfg(feature = "test-subcpu-knobs")]
fn ticks_ns(t: u64) -> u64 { t / HZ * 1_000_000_000 + t % HZ * 1_000_000_000 / HZ }
