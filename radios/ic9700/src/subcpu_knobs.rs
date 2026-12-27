//! TEST ONLY (`test-subcpu-knobs`): scripted stimulus for the real sub CPU,
//! for soaking the hand-over link against the silicon stall a real
//! IC-9700 shows (notes/ic9700-subcpu-real.md, "Pi 4 soak knobs").
//!
//! On silicon the SUB stops offering replies while still ACKing requests,
//! and the failures correlate with reply values 4-6 (PA temperature)
//! changing, or sitting near 124-134. 148,000 native transactions with
//! ADC changes never reproduced it, so these knobs put the same changes
//! under real ARM timing on the Pi 4 instead. Two stimuli:
//!
//! * the ADC inputs behind reply values 4-6 (channels 3-5; the firmware
//!   reports a channel's count unchanged, 7 bits a byte, so 127/128 is
//!   the point where both bytes change) follow a slow triangle or hold
//!   near a value with small pseudo-random changes;
//! * the SUB sees its send-now input (PB5) fall up to tens of microseconds
//!   after Main drives it low, so its SPI/TX-DMA reply set-up is late
//!   against Main's fixed collection wait.
//!
//! The schedule is built in from `ICOM_HV_SUBCPU_KNOBS` (option_env!): the
//! Pi's control port deliberately has no verb that could change a running
//! hypervisor, and a malformed schedule fails the build rather than
//! soaking all night on a default nobody asked for. hv refuses this
//! feature with picked/card/picker/sd-image/netboot, like the other test
//! stimuli, so it can only ever be a RAM boot.
//!
//! A third, from cmpflip-p2's companion-input sweep (notes/ic9700-subcpu-
//! unrequested.md), flips the SUB's other inputs on a fixed period: the
//! comparator inputs PA0-PA2 (ADC channels 0-2) between 464 and 466, either
//! side of the firmware's default comparator threshold of 465, and the
//! PB0/PB1 contacts. cmpflip's own grammar tied its flips to transaction
//! phases and carried its own copy of this module; only the masks and its
//! first-no-offer dump were kept, on this grammar, at integration.
//!
//! `start=S;drift=LO-HI/STEP@MS;hold=N/J@MS;offs=A/B/C;delay=D/D/..@S;flip=MASK@MS`,
//! every key optional:
//!
//! | key | meaning | default |
//! |---|---|---|
//! | `start` | guest seconds before anything changes; until then the first value holds | 30 |
//! | `drift` | values go LO..HI..LO in STEP counts, one step every MS | off |
//! | `hold` | values sit in N-J..N+J, a new pseudo-random one every MS | off |
//! | `offs` | signed offsets added to values 4, 5 and 6 | 0/0/0 |
//! | `delay` | send-now set-up delays in us (0-40), each for S guest seconds, cycling | 0 |
//! | `flip` | MASK 1/2/4 = PA0/PA1/PA2 comparator inputs, 8/16 = PB0/PB1 contacts; toggled every MS | off |
//! | `reset` | `S/MS`: at guest second S, hold the SUB's NRST low for MS ms (1-10000), once | off |
//! | `fb01` | MS after that release, inject one `FB 01 FE` request as Main would | off |
//! | `every` | seconds between hv's `subsoak` reports | 30 |
//!
//! `reset` is the state the hand-over firmware leaves the SUB in on
//! silicon: after a SUB-only reset the application sits at its startup
//! gate (0x08004682..0x080046bc) until it sees `FB 01`, ACKing every request
//! and offering nothing (notes/ic9700-silent-sub-stock.md). The pulse is
//! the SUB's own: MAIN's P5_10 is never driven, and E1.50 is not changed.
//! The line hv shows the SUB is the AND of MAIN's P5_10 and this pulse, so
//! a firmware that does drive P5_10 still resets it as before. `fb01` is
//! the cheapest recovery stock could have tried, injected between E1.50's
//! own transactions (only when its request, send-now and the SUB's offer
//! are all idle high), so its reply is offered to E1.50 like any other.
//!
//! `drift` and `hold` are exclusive. The guest clock is hv's (stolen-time
//! adjusted on the Pi), not wall time.

pub const CHANNELS: [usize; 3] = [3, 4, 5];
/// PA0-PA2's flip values: either side of the comparator's default 465.
pub const FLIP_ADC: [u16; 2] = [464, 466];
pub const MAX_DELAY_US: u16 = 40;
const MAX_DELAYS: usize = 8;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Adc {
    Off,
    Drift { lo: u16, hi: u16, step: u16, ms: u64 },
    Hold { n: u16, j: u16, ms: u64 },
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Knobs {
    pub start_ms: u64,
    pub adc: Adc,
    pub offs: [i16; 3],
    pub delays: [u16; MAX_DELAYS],
    pub n_delays: usize,
    pub delay_ms: u64,
    pub flip_mask: u8,
    pub flip_ms: u64,
    /// (guest ms at which NRST falls, ms it is held low).
    pub reset: Option<(u64, u64)>,
    /// ms after the release to inject `FB 01 FE`.
    pub fb01_ms: Option<u64>,
    pub every_s: u64,
}

pub const NONE: Knobs = Knobs { start_ms: 30_000, adc: Adc::Off, offs: [0; 3], delays: [0; MAX_DELAYS],
    n_delays: 1, delay_ms: 0, flip_mask: 0, flip_ms: 0, reset: None, fb01_ms: None, every_s: 30 };

/// The build's schedule; absent or empty means no stimulus at all.
pub const BUILT: Knobs = match option_env!("ICOM_HV_SUBCPU_KNOBS") {
    Some(s) if !s.is_empty() => parse(s.as_bytes()),
    _ => NONE,
};

const fn num(b: &[u8], mut i: usize, what: &str) -> (u64, usize) {
    let (mut v, start) = (0u64, i);
    while i < b.len() && b[i].is_ascii_digit() {
        v = v * 10 + (b[i] - b'0') as u64;
        if v > 1_000_000_000 { panic!("{}", what); }
        i += 1;
    }
    if i == start { panic!("{}", what); }
    (v, i)
}

const fn expect(b: &[u8], i: usize, c: u8, what: &str) -> usize {
    if i >= b.len() || b[i] != c { panic!("{}", what); }
    i + 1
}

const fn key(b: &[u8], i: usize, k: &[u8]) -> bool {
    if i + k.len() + 1 > b.len() { return false; }
    let mut n = 0;
    while n < k.len() { if b[i + n] != k[n] { return false; } n += 1; }
    b[i + k.len()] == b'='
}

/// The schedule string, at build time: anything malformed panics, which in
/// a `const` fails the build.
pub const fn parse(b: &[u8]) -> Knobs {
    let mut k = NONE;
    let mut i = 0;
    while i < b.len() {
        if key(b, i, b"start") {
            let (v, j) = num(b, i + 6, "ICOM_HV_SUBCPU_KNOBS: start=SECONDS");
            k.start_ms = v * 1000; i = j;
        } else if key(b, i, b"drift") {
            const W: &str = "ICOM_HV_SUBCPU_KNOBS: drift=LO-HI/STEP@MS, LO<HI<1024, STEP>0, MS>0";
            if !matches!(k.adc, Adc::Off) { panic!("ICOM_HV_SUBCPU_KNOBS: drift and hold are exclusive"); }
            let (lo, j) = num(b, i + 6, W); let j = expect(b, j, b'-', W);
            let (hi, j) = num(b, j, W); let j = expect(b, j, b'/', W);
            let (step, j) = num(b, j, W); let j = expect(b, j, b'@', W);
            let (ms, j) = num(b, j, W);
            if lo >= hi || hi > 1023 || step == 0 || step > hi - lo || ms == 0 { panic!("{}", W); }
            k.adc = Adc::Drift { lo: lo as u16, hi: hi as u16, step: step as u16, ms }; i = j;
        } else if key(b, i, b"hold") {
            const W: &str = "ICOM_HV_SUBCPU_KNOBS: hold=N/J@MS, J<=N, N+J<1024, MS>0";
            if !matches!(k.adc, Adc::Off) { panic!("ICOM_HV_SUBCPU_KNOBS: drift and hold are exclusive"); }
            let (n, j) = num(b, i + 5, W); let j = expect(b, j, b'/', W);
            let (jit, j) = num(b, j, W); let j = expect(b, j, b'@', W);
            let (ms, j) = num(b, j, W);
            if jit > n || n + jit > 1023 || ms == 0 { panic!("{}", W); }
            k.adc = Adc::Hold { n: n as u16, j: jit as u16, ms }; i = j;
        } else if key(b, i, b"offs") {
            const W: &str = "ICOM_HV_SUBCPU_KNOBS: offs=A/B/C, each -99..99";
            let mut j = i + 5; let mut c = 0;
            while c < 3 {
                if c > 0 { j = expect(b, j, b'/', W); }
                let neg = j < b.len() && b[j] == b'-';
                let (v, n) = num(b, if neg { j + 1 } else { j }, W);
                if v > 99 { panic!("{}", W); }
                k.offs[c] = if neg { -(v as i16) } else { v as i16 };
                j = n; c += 1;
            }
            i = j;
        } else if key(b, i, b"delay") {
            const W: &str = "ICOM_HV_SUBCPU_KNOBS: delay=US[/US..]@SECONDS, each 0-40 us, at most 8";
            let mut j = i + 6; let mut n = 0;
            loop {
                let (v, m) = num(b, j, W);
                if v > MAX_DELAY_US as u64 || n == MAX_DELAYS { panic!("{}", W); }
                k.delays[n] = v as u16; n += 1; j = m;
                if j < b.len() && b[j] == b'/' { j += 1; } else { break; }
            }
            k.n_delays = n;
            if j < b.len() && b[j] == b'@' {
                let (s, m) = num(b, j + 1, W);
                if s == 0 { panic!("{}", W); }
                k.delay_ms = s * 1000; j = m;
            } else if n > 1 { panic!("{}", W); }
            i = j;
        } else if key(b, i, b"flip") {
            const W: &str = "ICOM_HV_SUBCPU_KNOBS: flip=MASK@MS, MASK 1-31 (1/2/4 PA0-2, 8/16 PB0/1), MS>0";
            let (mask, j) = num(b, i + 5, W); let j = expect(b, j, b'@', W);
            let (ms, j) = num(b, j, W);
            if mask == 0 || mask > 31 || ms == 0 { panic!("{}", W); }
            k.flip_mask = mask as u8; k.flip_ms = ms; i = j;
        } else if key(b, i, b"reset") {
            const W: &str = "ICOM_HV_SUBCPU_KNOBS: reset=S/MS, MS 1-10000";
            let (at, j) = num(b, i + 6, W); let j = expect(b, j, b'/', W);
            let (ms, j) = num(b, j, W);
            if ms == 0 || ms > 10_000 { panic!("{}", W); }
            k.reset = Some((at * 1000, ms)); i = j;
        } else if key(b, i, b"fb01") {
            const W: &str = "ICOM_HV_SUBCPU_KNOBS: fb01=MS after the reset's release, 1-60000";
            let (ms, j) = num(b, i + 5, W);
            if ms == 0 || ms > 60_000 { panic!("{}", W); }
            k.fb01_ms = Some(ms); i = j;
        } else if key(b, i, b"every") {
            const W: &str = "ICOM_HV_SUBCPU_KNOBS: every=SECONDS, 1-3600";
            let (s, j) = num(b, i + 6, W);
            if s == 0 || s > 3600 { panic!("{}", W); }
            k.every_s = s; i = j;
        } else {
            panic!("ICOM_HV_SUBCPU_KNOBS: unknown key (start, drift, hold, offs, delay, flip, reset, fb01, every)");
        }
        if i < b.len() { i = expect(b, i, b';', "ICOM_HV_SUBCPU_KNOBS: keys are separated by ;"); }
    }
    if k.fb01_ms.is_some() && k.reset.is_none() { panic!("ICOM_HV_SUBCPU_KNOBS: fb01 needs reset"); }
    k
}

/// splitmix64: a fixed, reproducible sequence for `hold`, so a run that
/// stalls can be replayed with the same values.
const fn mix(mut x: u64) -> u64 {
    x = x.wrapping_add(0x9e37_79b9_7f4a_7c15);
    x = (x ^ (x >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
    x = (x ^ (x >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
    x ^ (x >> 31)
}

impl Knobs {
    pub const fn active(&self) -> bool {
        !matches!(self.adc, Adc::Off) || self.n_delays > 1 || self.delays[0] != 0 || self.flip_mask != 0 || self.reset.is_some()
    }
    /// The flipped inputs' phase at `ms` (true = PA0-2 at 466 and the
    /// contacts pressed), or None without a `flip`. Low until `start`, so
    /// the comparators begin below their threshold.
    pub const fn flip(&self, ms: u64) -> Option<bool> {
        if self.flip_mask == 0 { return None; }
        if ms < self.start_ms { return Some(false); }
        Some(((ms - self.start_ms) / self.flip_ms) % 2 == 1)
    }
    /// The base value (before offsets) at guest time `ms`, or None if the
    /// ADC is not scripted.
    pub const fn value(&self, ms: u64) -> Option<u16> {
        let t = ms.saturating_sub(self.start_ms);
        match self.adc {
            Adc::Off => None,
            Adc::Drift { lo, hi, step, ms: every } => {
                let up = ((hi - lo) / step) as u64;
                let pos = (t / every) % (2 * up);
                let off = if pos <= up { pos } else { 2 * up - pos };
                Some(lo + (off as u16) * step)
            }
            Adc::Hold { n, j, ms: every } => {
                if j == 0 || ms < self.start_ms { return Some(n); }
                let r = (mix(t / every) % (2 * j as u64 + 1)) as u16;
                Some(n - j + r)
            }
        }
    }
    /// The three channel values at `ms`, offsets applied and clamped to the
    /// 10 bits the firmware reports.
    pub const fn channels(&self, ms: u64) -> Option<[u16; 3]> {
        let Some(v) = self.value(ms) else { return None };
        let mut out = [0u16; 3];
        let mut c = 0;
        while c < 3 {
            let x = v as i32 + self.offs[c] as i32;
            out[c] = if x < 0 { 0 } else if x > 1023 { 1023 } else { x as u16 };
            c += 1;
        }
        Some(out)
    }
    /// The send-now set-up delay in microseconds at `ms`.
    pub const fn delay_us(&self, ms: u64) -> u16 {
        if self.n_delays <= 1 || self.delay_ms == 0 || ms < self.start_ms { return self.delays[0]; }
        self.delays[(((ms - self.start_ms) / self.delay_ms) % self.n_delays as u64) as usize]
    }
}

/// Drive the flipped comparator inputs (and contacts) for phase `high`.
/// Only the selected inputs move; the next conversion samples them.
#[cfg(feature = "subcpu-real")]
pub fn flip_inputs(k: &Knobs, high: bool, m: &mut crate::stm32f030::Machine) {
    for ch in 0..3 {
        if k.flip_mask & (1 << ch) != 0 { m.hw.adc_values[ch] = FLIP_ADC[high as usize]; }
    }
    flip_contacts(k, high, m);
}

/// PB0/PB1 only: re-applied after the panel refreshes the contacts.
#[cfg(feature = "subcpu-real")]
pub fn flip_contacts(k: &Knobs, high: bool, m: &mut crate::stm32f030::Machine) {
    for bit in 0..2 {
        if k.flip_mask & (8 << bit) != 0 { m.hw.pin(1, bit, !high); }
    }
}

/// Link counters the soak reports (hv prints them; see hv main.rs
/// `subcpu_soak`). An offer is PB4 falling; an unanswered poll is an
/// FC 06 20 FE whose request window closed, with no offer before Main's
/// next request. A stall is `STALL_POLLS` unanswered polls in a row while
/// the SUB still ACKs, the silicon symptom: on the scripted ADC the values
/// change every few seconds, so a healthy SUB has something to offer.
pub const STALL_POLLS: u32 = 8;

#[derive(Clone, Copy, Default, Debug)]
pub struct Soak {
    pub requests: u32,
    pub acks: u32,
    pub no_ack: u32,
    pub offers: u32,
    pub polls: u32,
    pub polls_answered: u32,
    pub polls_unanswered: u32,
    pub run_unanswered: u32,
    pub max_run_unanswered: u32,
    pub stalls: u32,
    pub last_offer_ns: u64,
    pub max_offer_gap_ns: u64,
    pub delayed: u32,
    pub delay_us: u16,
    pub adc: [u16; 3],
    /// Set once per stall; hv prints the SUB's state and clears it.
    pub capture: bool,
    /// Set by the first unanswered poll of the run (cmpflip-p2's "first
    /// no-offer"): the SUB's state then, before any stall has built up.
    /// hv prints it once, with the same fields as a stall, and clears it.
    pub capture_first: bool,
    pub report_ns: u64,
    pub(crate) req_open: bool,
    pub(crate) req_acked: bool,
    pub(crate) frame_poll: bool,
    pub(crate) poll_wait: bool,
    pub(crate) poll_offered: bool,
    /// The last 32 link events, oldest first from `ring_n % 32`: guest ns,
    /// the SubCpu log letter (L/R request edges, S send-now, W offer,
    /// I ACK release) plus K (ACK) and P (a poll frame), and its detail.
    pub ring: [(u64, u8, u8); 32],
    pub ring_n: u32,
    /// The `reset` knob: 0 not yet, 1 NRST held low, 2 released.
    pub reset_state: u8,
    pub reset_low_ns: u64,
    pub reset_high_ns: u64,
    /// The `fb01` knob: injected (1), and the guest ns it went.
    pub fb01_done: u8,
    pub fb01_ns: u64,
    /// Requests (and ACKs, and offers) since the reset's release.
    pub after_requests: u32,
    pub after_acks: u32,
    pub after_offers: u32,
    /// MAIN's frames by kind, from the bytes clocked in each request
    /// window: polls are counted in `polls`; FB 01, FC 00 blocks and
    /// anything else here.
    pub fb01_frames: u32,
    pub block_frames: u32,
    pub other_frames: u32,
    /// Every frame that is not an `FC 06 20 FE` poll, for hv to print
    /// with its time: (guest ns at release, length, bytes). hv drains it.
    pub frames: [(u64, u8, [u8; FRAME_KEEP]); 8],
    pub frames_n: u32,
    pub frames_printed: u32,
    pub(crate) cur: [u8; FRAME_KEEP],
    pub(crate) cur_n: usize,
}

pub const FRAME_KEEP: usize = 24;

impl Soak {
    pub fn event(&mut self, now_ns: u64, ev: u8, detail: u8) {
        self.ring[(self.ring_n % 32) as usize] = (now_ns, ev, detail);
        self.ring_n = self.ring_n.wrapping_add(1);
    }
    pub fn byte(&mut self, b: u8) {
        if self.req_open && self.cur_n < FRAME_KEEP { self.cur[self.cur_n] = b; self.cur_n += 1; }
    }
    /// The request window just closed at `now_ns`: classify what Main sent.
    pub fn frame_end(&mut self, now_ns: u64) {
        let f = &self.cur[..self.cur_n];
        if f.is_empty() || f == [0xfc, 6, 0x20, 0xfe] { return; }
        match f { [0xfb, 1, ..] => self.fb01_frames += 1, [0xfc, 0, ..] => self.block_frames += 1, _ => self.other_frames += 1 }
        self.frames[(self.frames_n % 8) as usize] = (now_ns, self.cur_n as u8, self.cur);
        self.frames_n = self.frames_n.wrapping_add(1);
    }
    pub fn request(&mut self, high: bool) {
        if !high {
            self.requests = self.requests.wrapping_add(1);
            if self.reset_state == 2 { self.after_requests += 1; }
            self.cur_n = 0;
            self.req_open = true; self.req_acked = false; self.frame_poll = false;
            if self.poll_wait {
                self.poll_wait = false;
                if self.poll_offered {
                    self.polls_answered += 1; self.run_unanswered = 0;
                } else {
                    self.polls_unanswered += 1; self.run_unanswered += 1;
                    if self.polls_unanswered == 1 { self.capture_first = true; }
                    self.max_run_unanswered = self.max_run_unanswered.max(self.run_unanswered);
                    if self.run_unanswered == STALL_POLLS { self.stalls += 1; self.capture = true; }
                }
            }
        } else if self.req_open {
            self.req_open = false;
            if !self.req_acked { self.no_ack += 1; }
            else if self.frame_poll { self.poll_wait = true; self.poll_offered = false; }
        }
    }
    pub fn ack(&mut self) {
        if self.req_open && !self.req_acked {
            self.req_acked = true; self.acks += 1;
            if self.reset_state == 2 { self.after_acks += 1; }
        }
    }
    pub fn poll_frame(&mut self) { self.polls += 1; self.frame_poll = true; }
    pub fn offer(&mut self, now_ns: u64) {
        self.offers += 1;
        if self.reset_state == 2 { self.after_offers += 1; }
        if self.poll_wait { self.poll_offered = true; }
        if self.last_offer_ns != 0 { self.max_offer_gap_ns = self.max_offer_gap_ns.max(now_ns - self.last_offer_ns); }
        self.last_offer_ns = now_ns;
    }
}

// Tests: tests/subcpu_knobs.rs (the crate's lib tests do not build with
// subcpu-real, which this feature needs).
