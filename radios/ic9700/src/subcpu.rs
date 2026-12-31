//! Clean-room IC311 (STM32F030) link model. See the sub-CPU link section
//! of notes/ic9700-receiver-words.md for the supplied behavioural contract.
//! P5_5 brackets one raw SPI frame; P0_5 acknowledges only an idle link.
//! P5_3 is MOSI during a request and the send-now GPIO between requests.
//! P5_4 offers queued changes, then becomes MISO until the reply ends.
//! No firmware, calibration data or transmitting device is implemented.

/// Approximate period of the sub CPU's foreground pass, not a per-frame
/// response timer. A busy-waiting offer suspends that loop.
// E1.50 gives the first full control frame 200 us to offer its identity.
// The old 10 ms approximation misses that boot window. Real SUB ACKs in
// tens of microseconds; retain a bounded foreground approximation here.
pub const LOOP_NS: u64 = 50_000;
const FRAME_MAX: usize = 22;

/// What the sub CPU does with a valid request that tunes MAIN outside the
/// configured windows. A hypothesis for a hand-over-software failure in which
/// tuning stopped after 121.500 MHz until a DC power cycle; nothing in the
/// notes shows the STM32 range-checks at all, so production is `Allow`.
/// See notes/ic9700-subcpu-scenarios.md.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub enum OutOfBand {
    /// Publish it like any other request (the model's behaviour).
    Allow,
    /// Drop the whole request; earlier tuning stays.
    Ignore,
    /// Drop it and stop answering, as the bootloader lockout does, until
    /// NRST or a new model (the DC cycle).
    Latch,
}

/// Link hypotheses the scenario harness varies. The defaults are the model;
/// no assumption reaches the TX observer, which masks the TX-only bits and
/// counts them first.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Assumptions {
    /// Foreground pass period (unmeasured; LOOP_NS is an approximation).
    pub loop_ns: u64,
    pub out_of_band: OutOfBand,
    /// Inclusive MAIN windows for `out_of_band`: synthetic test bounds,
    /// not region limits or the radio's receive coverage.
    pub main_ranges_hz: [(u64, u64); 3],
}

impl Default for Assumptions {
    fn default() -> Self {
        Self {
            loop_ns: LOOP_NS, out_of_band: OutOfBand::Allow,
            main_ranges_hz: [(144_000_000, 148_000_000), (430_000_000, 450_000_000),
                             (1_240_000_000, 1_300_000_000)],
        }
    }
}
const BLOCK: usize = 52;
const REQUESTS: u8 = 0x78;
/// Enough for 52 separately framed, escaped bytes (a generous bound).
pub const REPLY_MAX: usize = BLOCK * 5;
/// Reply byte 0x33: the key jack's two contacts the sub CPU reads for main
/// (bits 0 and 1), active low. E1.50's subcpu_tick (@0x20104e34..0x20104e50)
/// stores NOT bit 0 and NOT bit 1 at 0x20479e6f/0x20479e70, which
/// ptt_inputs_hw (@0x20053480) turns into 0x204101d1 bits 6/7, the keyer's
/// paddle inputs. Reading them as 0 is both paddles squeezed: the keyer keys
/// and from its first main-loop pass the radio shows TX (1 December, the
/// Pi 4 run and QEMU: 0x204105fa = 0x13, the TX badge, Po meter). An open
/// jack reads both high. Production starts with both released. Debounced
/// input changes can queue status, but there is no transmitting device.
const KEY_INPUTS: usize = 0x33;
const KEYS_RELEASED: u8 = 0b11;
/// What byte 0x33 carries: released, or (test builds only, Cargo.toml's
/// `test-keyjack-closed`) both contacts closed, the state that keys E1.50's
/// keyer. An input only: no transmit path reads it, and every guard stays.
///
/// A test build may also take a schedule at build time,
/// ICOM_HV_KEYJACK_PATTERN="CLOSED_MS,OPEN_MS": closed for CLOSED_MS, then
/// open for OPEN_MS, repeating from hv's guest time zero. Each key-up then
/// leaves E1.50 finishing its element and spacing with 0x204105fa clear,
/// so a hand-over gate is met at its weakest point on a known schedule.
/// Input changes queue unsolicited status on the next foreground pass.
/// Without it the jack is closed throughout.
#[cfg(feature = "test-keyjack-closed")]
pub const KEYJACK_PATTERN: Option<(u64, u64)> = match option_env!("ICOM_HV_KEYJACK_PATTERN") {
    Some(p) if !p.is_empty() => Some(pattern(p.as_bytes())),
    _ => None,
};

/// "CLOSED_MS,OPEN_MS", at build time: a malformed value fails the build.
#[cfg(feature = "test-keyjack-closed")]
const fn pattern(b: &[u8]) -> (u64, u64) {
    let (mut v, mut i, mut first, mut digits) = ([0u64; 2], 0, true, 0);
    while i < b.len() {
        match b[i] {
            b'0'..=b'9' => { let k = if first { 0 } else { 1 }; v[k] = v[k] * 10 + (b[i] - b'0') as u64; digits += 1; }
            b',' if first && digits > 0 => { first = false; digits = 0; }
            _ => panic!("ICOM_HV_KEYJACK_PATTERN: CLOSED_MS,OPEN_MS"),
        }
        i += 1;
    }
    if first || digits == 0 || v[0] == 0 || v[1] == 0 { panic!("ICOM_HV_KEYJACK_PATTERN: CLOSED_MS,OPEN_MS, both nonzero"); }
    (v[0], v[1])
}

/// Byte 0x33 at guest time `now_ns` (see `KEYS_RELEASED`).
#[cfg(not(feature = "test-keyjack-closed"))]
const fn keys_reported(_now_ns: u64) -> u8 { KEYS_RELEASED }
#[cfg(feature = "test-keyjack-closed")]
const fn keys_reported(now_ns: u64) -> u8 {
    match KEYJACK_PATTERN {
        Some((closed, open)) if (now_ns / 1_000_000) % (closed + open) >= closed => KEYS_RELEASED,
        _ => 0b00,
    }
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 3))]
enum Phase {
    Idle,
    Request,
    /// A request interrupted an offer. It can be acknowledged on the next pass.
    Yielding,
    Offered,
    Reply { left: usize },
    ReplyEnd,
    Bootloader,
    /// `OutOfBand::Latch` fired: silent like Bootloader, but not a fault.
    Latched,
}

#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
// Version 6: the sent-shadow array went (no such comparison in the binary).
// Version 7: rxfrontend's retained LO (lo_hz). rxfrontend had also claimed
// 6 for its layout; both were integrated together.
// Version 8: the identification matrix's diodes (id_matrix).
#[cfg_attr(feature = "snapshot", snapshot(version = 8))]
pub struct SubCpu {
    #[cfg_attr(feature = "snapshot", snapshot(binding))]
    pub tx: tx_guard::GuestTxObserver,
    assumptions: Assumptions,
    /// Guarded requested block; only the foreground apply publishes tuning.
    pub control: [u8; 19],
    applied: [u8; 19],
    lo_hz: [Option<u64>; 2],
    apply_pending: bool,
    phase: Phase,
    request_high: bool,
    send_high: bool,
    reset_high: bool,
    due: u64,
    rx: [u8; FRAME_MAX],
    rx_n: usize,
    overrun: bool,
    bad_request: bool,
    reply: [u8; BLOCK],
    /// The ID matrix's diodes, IMR0..2 with bit n IMSn (`set_id_matrix`).
    id_matrix: [u8; 3],
    pending: u64,
    inputs: u8,
    pub replies: u32,
    pub frames: u32,
    pub dropped: u32,
    /// Cumulative bootloader entries; NRST releases the lockout, not evidence.
    pub faults: u32,
    /// Valid requests withheld by `OutOfBand::Ignore`/`Latch`.
    pub out_of_band: u32,
    pub log: [(u32, u8, u8); 24],
    pub n_log: usize,
    #[cfg(feature = "test-sub-stall")]
    pub stall: crate::sub_stall::Stall,
    #[cfg(feature = "test-sub-stall")]
    stall_now: u64,
    /// cold-power: armed by `Board` so that an NRST release puts the model
    /// where the STM32 really goes, `startup_gate`.
    #[cfg(feature = "cold-power")]
    pub cold_gate: bool,
    /// cold-power: no ACK before this (the STM32's own start-up), then
    /// `gated` until FB01.
    #[cfg(feature = "cold-power")]
    boot_until: u64,
    #[cfg(feature = "cold-power")]
    pub gated: bool,
}

/// INF: STM32F030 NRST release to its first instruction plus the clock and
/// GPIO set-up before 08004682's wait. The part's reset temporisation is
/// tens of microseconds; the firmware's set-up is not timed anywhere. 2 ms
/// sits well inside the 60 ms stock leaves before FB01 (EM, coldref).
#[cfg(feature = "cold-power")]
pub const STARTUP_NS: u64 = 2_000_000;

impl SubCpu {
    pub fn new(region: &str, version: &str) -> Self {
        Self::with_assumptions(region, version, Assumptions::default())
    }

    pub fn with_assumptions(region: &str, version: &str, assumptions: Assumptions) -> Self {
        let mut reply = [0; BLOCK];
        reply[3..9].copy_from_slice(&squeeze(region));
        reply[9..15].copy_from_slice(&squeeze(version));
        reply[KEY_INPUTS] = keys_reported(0);
        Self {
            tx: tx_guard::GuestTxObserver::new(), assumptions, control: [0; 19],
            applied: [0; 19], lo_hz: [None; 2], apply_pending: false, phase: Phase::Idle,
            request_high: true, send_high: true, reset_high: true, due: assumptions.loop_ns,
            rx: [0; FRAME_MAX], rx_n: 0, overrun: false, bad_request: false,
            reply, id_matrix: [0; 3], pending: 0, inputs: keys_reported(0),
            replies: 0, frames: 0, dropped: 0, faults: 0, out_of_band: 0,
            log: [(0, 0, 0); 24], n_log: 0,
            #[cfg(feature = "test-sub-stall")]
            stall: crate::sub_stall::Stall::new(crate::sub_stall::built()),
            #[cfg(feature = "test-sub-stall")]
            stall_now: 0,
            #[cfg(feature = "cold-power")]
            cold_gate: false,
            #[cfg(feature = "cold-power")]
            boot_until: 0,
            #[cfg(feature = "cold-power")]
            gated: false,
        }
    }

    /// cold-power: whether the SUB is still starting (answers nothing,
    /// not even an ACK) at `now`.
    #[cfg(feature = "cold-power")]
    fn starting(&self, now_ns: u64) -> bool { now_ns < self.boot_until }

    /// TEST ONLY: inside a scheduled silent window. An offer already up
    /// when the window opens is withdrawn (its bytes stay queued), as a SUB
    /// that stopped offering would leave P5_4 high.
    #[cfg(feature = "test-sub-stall")]
    fn stall_silent(&mut self, now_ns: u64) -> bool {
        let silent = self.stall.silent(now_ns);
        if silent && self.phase == Phase::Offered { self.phase = Phase::Idle; }
        silent
    }

    /// Fit the identification matrix's diodes (IC311's PB8..15 driven,
    /// PC13..15 read back: notes/ic9700-lowbits.md), which say which
    /// version the radio is. The STM32 scans them at startup and offers
    /// them as reply bytes 00..02, one per return line; MAIN takes the
    /// radio's band plan, and a new radio's defaults (its menu language
    /// among them), from them. With none fitted (zero, this model's
    /// value until 30 Dec 2026) an E release took itself for a Japanese
    /// radio. `board::id_matrix_for` chooses them.
    pub fn set_id_matrix(&mut self, rows: [u8; 3]) {
        self.id_matrix = rows;
        self.reply[..3].copy_from_slice(&rows);
    }

    pub fn id_matrix(&self) -> [u8; 3] {
        self.id_matrix
    }

    /// P5_10 (ball B7), net SCRES: IC311's NRST, active low, pulled up by
    /// R173 10 kOhm (SM10-1/2). Undriven (input) or driven high is
    /// released; driven low is asserted. P5_6 is FRES, the front unit's
    /// reset, not this one (notes/ic9700-subreset.md's correction). Host
    /// evidence, identity and external contacts survive; protocol/tuning
    /// state does not.
    pub fn reset_line(&mut self, now_ns: u64, high: bool) {
        if high == self.reset_high { return; }
        self.reset_high = high;
        self.control = [0; 19];
        self.applied = [0; 19];
        self.lo_hz = [None; 2];
        self.apply_pending = false;
        self.phase = Phase::Idle;
        self.rx_n = 0;
        self.overrun = false;
        self.bad_request = false;
        self.pending = 0;
        // The STM32 scans its ID matrix again as it starts (S 08004dfc).
        self.reply[..3].copy_from_slice(&self.id_matrix);
        self.reply[15..].fill(0);
        self.reply[KEY_INPUTS] = self.inputs;
        self.due = now_ns + self.assumptions.loop_ns;
        // The startup gate (notes/ic9700-reference/subcpu-link.md, RC):
        // after NRST, S 08004616 sits at 08004682 until MAIN's FB 01 FE. In
        // the gate it acknowledges and takes FC frames but neither applies
        // them to the LO nor builds a reply. Without the gate an image that
        // forgot FB01 got replies anyway and passed in hv.
        #[cfg(feature = "cold-power")]
        if self.cold_gate && high {
            self.boot_until = now_ns + STARTUP_NS;
            self.due = self.boot_until;
            self.gated = true;
        }
        self.note(now_ns, b'N', high as u8);
    }

    /// P0_5 level: low only for an acknowledged request. A busy link can
    /// leave it high even while main holds P5_5 low (missing ACK).
    pub fn ready(&self) -> bool { self.phase != Phase::Request }
    /// P5_4 level while it is a handshake GPIO. During Reply it is MISO;
    /// SCIF supplies the serial bits rather than this GPIO-level model.
    pub fn reply_line(&self) -> bool {
        !matches!(self.phase, Phase::Offered | Phase::Reply { .. } | Phase::ReplyEnd)
    }
    pub fn applied_control(&self) -> &[u8; 19] { &self.applied }
    pub fn rf_hz(&self, rx: usize) -> Option<u64> { self.lo_hz.get(rx).copied().flatten() }
    pub fn assumptions(&self) -> Assumptions { self.assumptions }
    #[cfg(all(feature = "ohs-store-log", not(feature = "subcpu-real")))]
    pub fn link_sample(&self, ns: u64, wire: u64) -> crate::subcpu_probe::Sample {
        let phase = match self.phase {
            Phase::Idle => 0, Phase::Request => 1, Phase::Yielding => 2,
            Phase::Offered => 3, Phase::Reply { .. } => 4, Phase::ReplyEnd => 5,
            Phase::Bootloader => 6, Phase::Latched => 7,
        };
        crate::subcpu_probe::Sample { ns, wire, phase, due: self.due,
            pins: self.request_high as u8 | (self.send_high as u8) << 1
                | (self.ready() as u8) << 2 | (self.reply_line() as u8) << 3
                | (self.reset_high as u8) << 4 }
    }
    /// Experiment-only PA temperatures (144/430/1200 MHz), reply values
    /// 4..6. Queue a changed ADC section like the companion's ADC scan;
    /// the foreground loop offers the complete selected section.
    /// never write MAIN RAM or change the key contacts/control/TX observer.
    #[cfg(any(test, feature = "thermal-test"))]
    pub fn set_pa_temperatures(&mut self, values: [u16; 3]) -> bool {
        if values.iter().any(|v| *v > 0x3fff) { return false; }
        let before: [u8; 6] = self.reply[0x2d..0x33].try_into().unwrap();
        for (pair, value) in self.reply[0x2d..0x33].chunks_exact_mut(2).zip(values) {
            pair[0] = (value >> 7) as u8;
            pair[1] = (value & 0x7f) as u8;
        }
        // An injection, not firmware behaviour: offer the section only when
        // the values moved, so a thermal sweep repeating one step stays quiet.
        // The stock sub has no such unsolicited ADC reply; main's 520 ms
        // poll (bit 5) collects the new values either way.
        if self.reply[0x2d..0x33] != before { self.queue(0x2d, 0x33); }
        true
    }
    /// Silent until NRST/power cycle: the bootloader or an out-of-band latch.
    pub fn locked(&self) -> bool { matches!(self.phase, Phase::Bootloader | Phase::Latched) }

    fn note(&mut self, now_ns: u64, ev: u8, detail: u8) {
        if self.n_log < self.log.len() {
            self.log[self.n_log] = ((now_ns / 1_000_000) as u32, ev, detail);
            self.n_log += 1;
        }
    }

    /// P5_5 edges. Validation and guarded copying happen only at release,
    /// after the whole window (including trailing bytes) is known.
    pub fn request(&mut self, now_ns: u64, high: bool) {
        if high == self.request_high { return; }
        self.request_high = high;
        if !self.reset_high { return; }
        #[cfg(feature = "cold-power")]
        if self.starting(now_ns) { return; }
        if !high {
            // A dead SUB never ACKs: MAIN's own handshake timeout ends it.
            #[cfg(feature = "test-sub-stall")]
            if self.stall_silent(now_ns) && self.stall.dead() {
                crate::sub_stall::emit(now_ns, b'N', &[]);
                return;
            }
            self.note(now_ns, b'R', (self.phase != Phase::Idle) as u8);
            match self.phase {
                Phase::Idle => self.begin_request(),
                Phase::Offered => {
                    self.phase = Phase::Yielding;
                    self.due = now_ns + self.assumptions.loop_ns;
                }
                _ => {}
            }
        } else if self.phase == Phase::Request {
            self.note(now_ns, b'L', self.rx_n as u8);
            #[cfg(feature = "test-sub-stall")]
            { self.stall_now = now_ns; }
            self.finish_frame();
            if !self.locked() { self.phase = Phase::Idle; }
            self.rx_n = 0;
            self.overrun = false;
            self.due = now_ns + self.assumptions.loop_ns;
        }
    }

    fn begin_request(&mut self) {
        self.phase = Phase::Request;
        // Preserve stale bytes and SPI overrun from idle receive clocks.
        self.bad_request = self.overrun;
    }

    fn finish_frame(&mut self) {
        #[cfg(feature = "subcpu-trace")]
        crate::control_trace::emit("sub-raw", &self.rx[..self.rx_n]);
        if self.bad_request || self.overrun || !(3..=FRAME_MAX).contains(&self.rx_n)
            || !matches!(self.rx[0], 0xfb | 0xfc) || self.rx[self.rx_n - 1] != 0xfe
            || self.rx[..self.rx_n - 1].contains(&0xfe)
            || (self.rx[0] == 0xfc && (self.rx_n < 4 || self.rx[1] >= 14)) {
            self.dropped = self.dropped.saturating_add(1);
            #[cfg(any(feature = "fpga-trace", feature = "subcpu-trace", feature = "ohs-store-log"))]
            crate::control_trace::emit("sub-overflow", &self.rx[..self.rx_n]);
            return;
        }
        self.frames = self.frames.saturating_add(1);
        #[cfg(feature = "test-sub-stall")]
        {
            let n = (self.rx_n - 1).min(14);
            let mut d = [0u8; 14];
            d[..n].copy_from_slice(&self.rx[..n]);
            crate::sub_stall::emit(self.stall_now, b'F', &d[..n]);
            crate::sub_stall::wire(self.stall_now, b'M', &self.rx[..self.rx_n]);
            if self.rx_n >= 5 && self.rx[..4] == [0xfc, 0x05, 0x01, 0x01] { self.stall.keyed(self.stall_now); }
        }
        #[cfg(any(feature = "fpga-trace", feature = "subcpu-trace", feature = "ohs-store-log", feature = "tx-path"))]
        crate::control_trace::emit("sub", &self.rx[..self.rx_n - 1]);
        match self.rx[0] {
            0xfb => match self.rx[1] {
                1 => {
                    self.control = [0; 19];
                    self.apply_pending = true;
                    self.pending = 0;
                    #[cfg(feature = "cold-power")]
                    { self.gated = false; }
                }
                2 => {
                    self.phase = Phase::Bootloader;
                    self.faults = self.faults.saturating_add(1);
                }
                _ => {}
            },
            _ => {
                // apply_control masks the TX-only bits and counts them first,
                // whatever the out-of-band policy then decides; withholding
                // only restores the previous (already masked) block.
                let before = (self.control, self.apply_pending);
                self.apply_control();
                match main_verdict(&self.assumptions, &self.control) {
                    OutOfBand::Allow => {}
                    verdict => {
                        (self.control, self.apply_pending) = before;
                        self.out_of_band = self.out_of_band.saturating_add(1);
                        if verdict == OutOfBand::Latch { self.phase = Phase::Latched; }
                    }
                }
            }
        }
    }

    /// Stages a control block the way the real SUB firmware keeps it: byte 5
    /// whole, byte 6 bit 0 and byte 12's low nibble are TX-only bits the
    /// silicon never latches into its kept state, so they read back low. We
    /// must mask them the same way -- keeping the driven value here stalls the
    /// firmware's boot poll (confirmed by subcpu-real). This is faithful
    /// hardware behaviour, not a TX gate; the observer still counts a block
    /// that carried those bits, as a firmware test-bed signal.
    #[cfg(not(feature = "tx-trace"))]
    fn apply_control(&mut self) {
        let off = self.rx[1] as usize;
        let n = (self.rx_n - 3).min(self.control.len() - off);
        let mut tx_bits_seen = false;
        for i in 0..n {
            let at = off + i;
            let v = self.rx[i + 2];
            let keep = match at { 5 => 0x00, 6 => 0xfe, 12 => 0xf0, _ => 0xff };
            tx_bits_seen |= v & !keep != 0;
            self.apply_pending |= self.control[at] != v & keep;
            self.control[at] = v & keep;
        }
        if tx_bits_seen { self.tx.observe(tx_guard::GuestTxKind::SubCpu, 1); }
    }

    /// One byte actually clocked by main's transmitter. No resynchronising
    /// on FB/FC inside the window. FE must terminate the single frame.
    pub fn cpu_byte(&mut self, b: u8) {
        if !self.reset_high { return; }
        match self.phase {
            Phase::Request => {
                if self.rx_n < FRAME_MAX {
                    self.rx[self.rx_n] = b;
                    self.rx_n += 1;
                } else { self.overrun = true; }
            }
            Phase::Idle | Phase::Yielding | Phase::Offered if self.request_high => {
                // SPI receives even when no protocol transaction is armed.
                if self.rx_n < FRAME_MAX {
                    self.rx[self.rx_n] = b;
                    self.rx_n += 1;
                }
                self.overrun = true;
            }
            _ => {}
        }
    }

    /// SCIF's receive-only clocks also clock MOSI into the slave. During
    /// a reply they consume its bytes; in idle they poison the next frame.
    pub fn receive_clocks(&mut self, count: u32) {
        if !self.reset_high { return; }
        if count == 0 { return; }
        match self.phase {
            Phase::Reply { left } => {
                let remaining = left.saturating_sub(count as usize);
                self.phase = if remaining != 0 { Phase::Reply { left: remaining } }
                    else if self.send_high { Phase::Idle } else { Phase::ReplyEnd };
                if self.send_high && count as usize > left {
                    self.cpu_byte(0xff); // extra clocks after returning to idle
                }
            }
            Phase::ReplyEnd | Phase::Bootloader | Phase::Latched => {}
            _ => {
                // A single unarmed clock is enough to leave stale RX state.
                self.cpu_byte(if self.send_high { 0xff } else { 0 });
                self.overrun = true;
            }
        }
    }

    /// P5_3 GPIO transitions, not the serial data bits emitted by SCIF.
    pub fn send_now(&mut self, now_ns: u64, high: bool, out: &mut [u8; REPLY_MAX]) -> usize {
        self.send_high = high;
        if !self.reset_high { return 0; }
        if high {
            if self.phase == Phase::ReplyEnd { self.phase = Phase::Idle; self.due = now_ns + self.assumptions.loop_ns; }
            return 0;
        }
        if self.phase == Phase::Request {
            self.bad_request = true;
            return 0;
        }
        if self.phase != Phase::Offered { return 0; }
        #[cfg(feature = "test-sub-stall")]
        if self.stall_silent(now_ns) { return 0; }
        let n = self.encode_reply(out);
        self.phase = Phase::Reply { left: n };
        self.replies = self.replies.saturating_add(1);
        self.note(now_ns, b'S', n.min(255) as u8);
        #[cfg(feature = "test-sub-stall")]
        {
            crate::sub_stall::emit(now_ns, b'S', &[n.min(255) as u8]);
            crate::sub_stall::wire(now_ns, b'S', &out[..n]);
        }
        #[cfg(feature = "subcpu-trace")]
        {
            crate::control_trace::emit("sub-send-now", &now_ns.to_le_bytes());
            crate::control_trace::emit("sub-reply-raw", &out[..n]);
        }
        n
    }

    /// A requested section is sent whole. The model used to keep a shadow of
    /// the bytes last sent and emit only the differences, so an unchanged
    /// poll got no reply; the sub atlas (notes/atlas-sub.md, reply builder
    /// 0x08003f04) found no such comparison, and a poll is answered every time.
    fn queue(&mut self, start: usize, end: usize) {
        for at in start..end {
            self.pending |= 1u64 << at;
        }
    }

    fn encode_reply(&mut self, out: &mut [u8; REPLY_MAX]) -> usize {
        if self.pending == 0 { return 0; }
        // SUB 08003f04 emits one span, including intervening sections.
        // Requests are answered even when their contents have not changed.
        let start = self.pending.trailing_zeros() as usize;
        let end = (64 - self.pending.leading_zeros()) as usize;
        out[0] = 0xfc; out[1] = start as u8;
        let mut n = 2;
        for at in start..end {
            let b = self.reply[at];
            if b >= 0xfb { out[n] = 0xff; out[n + 1] = b - 0xf0; n += 2; }
            else { out[n] = b; n += 1; }
        }
        out[n] = 0xfe; n += 1;
        self.pending = 0;
        n
    }

    /// Debounced, active-low input levels, with no TX output consumer.
    /// The production board leaves these at the released key-jack levels.
    pub fn set_inputs(&mut self, inputs: u8) {
        if self.inputs != inputs {
            self.inputs = inputs;
            self.control[6] |= 8;
        }
    }

    /// Foreground work is suspended while receiving, offering or sending.
    pub fn step(&mut self, now_ns: u64) {
        if !self.reset_high { return; }
        #[cfg(feature = "test-keyjack-closed")]
        self.set_inputs(keys_reported(now_ns));
        if now_ns < self.due || !matches!(self.phase, Phase::Idle | Phase::Yielding) { return; }
        self.due = now_ns + self.assumptions.loop_ns;
        if self.phase == Phase::Yielding {
            self.phase = Phase::Idle;
            if !self.request_high { self.begin_request(); return; }
        }
        // In the gate the loop only dispatches requests: no LO, no reply.
        #[cfg(feature = "cold-power")]
        if self.gated { self.control[6] &= !REQUESTS; return; }
        if self.apply_pending {
            self.applied = self.control;
            for rx in 0..2 {
                if rx == 1 && self.applied[12] & 0xf0 == 0 { continue; }
                let mut hz = Some(0u64);
                for &byte in &self.applied[rx * 7..rx * 7 + 5] {
                    let (hi, lo) = (byte >> 4, byte & 15);
                    hz = hz.filter(|_| hi <= 9 && lo <= 9).map(|h| h * 100 + u64::from(hi * 10 + lo));
                }
                let next = hz.filter(|&h| h != 0);
                #[cfg(any(feature = "fpga-trace", feature = "subcpu-trace", feature = "i2c-trace", feature = "ohs-store-log"))]
                if next != self.lo_hz[rx] {
                    // A model observation, explicitly distinct from a USART
                    // record emitted by the executing STM32 backend.
                    let mut record = [0u8; 5];
                    record[0] = (rx as u8) << 6;
                    record[1..].copy_from_slice(&(next.unwrap_or(0) as u32).to_be_bytes());
                    crate::control_trace::emit("lo-model", &record);
                }
                self.lo_hz[rx] = next;
            }
            self.apply_pending = false;
        }
        // A concurrent FC update may have overwritten the notification bit;
        // the debounced input still needs reporting on this pass.
        if self.reply[KEY_INPUTS] != self.inputs { self.control[6] |= 8; }
        let requests = self.control[6] & REQUESTS;
        // Bit 4 supplies identity/initial constants, 6 then 5 the two ADC
        // sections (three 14-bit values each), and 3 debounced inputs: the
        // sub atlas's table (notes/atlas-sub.md, from 0x080026c4/0x08003f04).
        // The model had 4 and 6 swapped, so separate requests got the wrong
        // section; the stock boot asks for all of them at once and hid it.
        if requests & 0x10 != 0 { self.queue(0, 0x27); }
        if requests & 0x40 != 0 { self.queue(0x27, 0x2d); }
        if requests & 0x20 != 0 { self.queue(0x2d, 0x33); }
        if requests & 8 != 0 {
            self.reply[KEY_INPUTS] = self.inputs;
            self.queue(KEY_INPUTS, BLOCK);
        }
        self.control[6] &= !REQUESTS;
        #[cfg(feature = "test-sub-stall")]
        if self.stall_silent(now_ns) { return; }
        if self.pending != 0 && self.send_high && self.request_high {
            self.phase = Phase::Offered;
            self.note(now_ns, b'W', 0);
        }
    }

    pub fn next_event_ns(&self) -> Option<u64> {
        (self.reset_high && matches!(self.phase, Phase::Idle | Phase::Yielding)).then_some(self.due)
    }
}

/// The out-of-band policy for a staged block: `Allow` unless MAIN holds a
/// complete, nonzero decimal frequency outside every window. Malformed or
/// zero BCD is "no frequency" to the decoder, so it is never out of band.
fn main_verdict(a: &Assumptions, block: &[u8; 19]) -> OutOfBand {
    if a.out_of_band == OutOfBand::Allow { return OutOfBand::Allow; }
    let mut hz = 0u64;
    for &b in &block[..5] {
        if b >> 4 > 9 || b & 15 > 9 { return OutOfBand::Allow; }
        hz = hz * 100 + u64::from((b >> 4) * 10 + (b & 15));
    }
    if hz == 0 || a.main_ranges_hz.iter().any(|&(lo, hi)| (lo..=hi).contains(&hz)) {
        OutOfBand::Allow
    } else { a.out_of_band }
}

/// "2.10-E00" -> "210E00": the characters main formats around.
fn squeeze(s: &str) -> [u8; 6] {
    let mut out = [b'0'; 6];
    for (d, c) in out.iter_mut().zip(s.bytes().filter(|c| c.is_ascii_alphanumeric())) { *d = c; }
    out
}

#[cfg(all(test, not(feature = "subcpu-real")))]
mod tests {
    use super::*;
    struct Link { sub: SubCpu, now: u64 }
    impl Link {
        fn new() -> Self { Self { sub: SubCpu::new(crate::board::SUBCPU_REGION, crate::board::SUBCPU_VERSION), now: 0 } }
        fn frame(&mut self, bytes: &[u8]) {
            self.now += 1;
            self.sub.request(self.now, false);
            assert!(!self.sub.ready(), "idle link acknowledges");
            for &b in bytes { self.sub.cpu_byte(b); }
            self.now += 1;
            self.sub.request(self.now, true);
        }
        fn pass(&mut self) { self.now += LOOP_NS; self.sub.step(self.now); }
        fn collect(&mut self) -> Vec<u8> {
            assert!(!self.sub.reply_line());
            let mut out = [0; REPLY_MAX];
            let n = self.sub.send_now(self.now, false, &mut out);
            assert!(n > 0);
            self.sub.receive_clocks(n as u32);
            assert_eq!(self.sub.phase, Phase::ReplyEnd, "wait for P5_3 high at end");
            self.sub.send_now(self.now, true, &mut out);
            assert_eq!(self.sub.phase, Phase::Idle);
            out[..n].to_vec()
        }
        fn initial_reply(&mut self) -> Vec<u8> {
            self.frame(&[0xfc, 6, 0x78, 0xfe]); self.pass(); self.collect()
        }
    }

    #[test]
    fn boot_identity_offer_fits_stock_mains_200us_window() {
        let mut l = Link::new();
        l.frame(&[0xfb, 1, 0xfe]);
        l.now += 2_000_000_000; // Main's startup settling
        l.sub.step(l.now);
        let mut frame = vec![0xfc, 0];
        let mut block = [0u8; 19]; block[6] = 0x7c; block[12] = 0x10;
        frame.extend_from_slice(&block); frame.push(0xfe);
        l.frame(&frame);
        let released = l.now;
        l.now += 200_000;
        l.sub.step(l.now);
        assert!(!l.sub.reply_line(), "identity offer missed Main's boot deadline");
        assert!(l.sub.log[..l.sub.n_log].iter().any(|&(_, event, _)| event == b'W'));
        assert!(l.now - released <= 200_000);
        let reply = l.collect();
        assert!(reply.windows(6).any(|s| s == b"210E00"));
    }

    #[test]
    fn pa_injection_offers_changed_adc_reply_and_rejects_overflow_atomically() {
        let mut l = Link::new(); l.initial_reply();
        let before = l.sub.control;
        assert!(l.sub.set_pa_temperatures([155, 706, 0x3fff]));
        assert!(!l.sub.set_pa_temperatures([1, 0x4000, 2]));
        assert!(l.sub.reply_line(), "the setter does not drive the offer pin");
        l.frame(&[0xfc, 6, 0, 0xfe]); l.pass();
        assert_eq!(l.collect(), [0xfc, 0x2d, 1, 27, 5, 66, 127, 127, 0xfe]);
        assert_eq!(l.sub.control, before);
        assert_eq!(l.sub.reply[KEY_INPUTS], keys_reported(0));
        assert_eq!(l.sub.tx.count(tx_guard::GuestTxKind::SubCpu), 0);
        assert!(l.sub.set_pa_temperatures([155, 706, 0x3fff])); l.pass();
        assert!(l.sub.reply_line(), "unchanged values send no delta");
    }

    /// The identity reply opens with the ID matrix's three bytes, and
    /// the SUB scans the same diodes again after a reset; an escaped byte
    /// (FB..FF) goes as FF and its low nibble, as on the wire. With none
    /// fitted the bytes are zero.
    #[test]
    fn the_identity_reply_carries_the_id_matrix_across_a_reset() {
        let mut l = Link::new();
        l.frame(&[0xfc, 6, 0x10, 0xfe]); l.pass();
        assert_eq!(&l.collect()[2..5], &[0, 0, 0]);
        l.sub.set_id_matrix([0xe9, 0x5f, 0x01]);
        l.frame(&[0xfc, 6, 0x10, 0xfe]); l.pass();
        assert_eq!(&l.collect()[2..5], &[0xe9, 0x5f, 0x01]);
        let mut l = Link::new();
        l.sub.set_id_matrix([0xfd, 0x17, 0x03]);
        l.sub.reset_line(l.now, false);
        l.sub.reset_line(l.now, true);
        l.frame(&[0xfc, 6, 0x10, 0xfe]); l.pass();
        assert_eq!(&l.collect()[2..6], &[0xff, 0x0d, 0x17, 0x03]);
    }

    #[test]
    fn bit_4_alone_returns_the_identity_span() {
        let mut l = Link::new();
        l.frame(&[0xfc, 6, 0x10, 0xfe]); l.pass();
        let reply = l.collect();
        // One frame, offset 0, the 39 bytes 0x00..0x26 (none needs escaping).
        assert_eq!(reply.len(), 2 + 0x27 + 1);
        assert_eq!((reply[0], reply[1], reply[reply.len() - 1]), (0xfc, 0, 0xfe));
        assert_eq!(&reply[5..11], b"210E00");
        assert_eq!(&reply[11..17], b"100E00");
        assert_eq!(reply.iter().filter(|&&b| b == 0xfc).count(), 1, "no ADC or status section");
    }

    #[test]
    fn validates_the_whole_request_and_copies_fc_raw() {
        let mut l = Link::new();
        for invalid in [vec![], vec![0xfb, 1], vec![0xfa, 1, 0xfe],
            vec![0xfc, 0, 1], vec![0xfc, 0, 0xfe], vec![0xfc, 14, 1, 0xfe],
            [vec![0xfc, 0], vec![1; 20], vec![0xfe]].concat(),
            vec![0xfc, 0, 1, 0xfe, 0],
            vec![0xfc, 0, 1, 0xfe, 0xfc, 0, 2, 0xfe],
            vec![0xfb, 1, 0xfe, 0xfb, 1, 0xfe],
        ] {
            l.frame(&invalid);
            assert_eq!(l.sub.control, [0; 19]);
            assert_eq!(l.sub.frames, 0, "{invalid:x?}");
        }
        l.sub.request(l.now + 1, false);
        for b in [0xfc, 0, 0xff, 0x0b, 0xfc, 0xfb, 1, 0xfe] { l.sub.cpu_byte(b); }
        assert_eq!(l.sub.control, [0; 19], "FE alone does not publish");
        l.sub.request(l.now + 2, true);
        assert_eq!(&l.sub.control[..5], &[0xff, 0x0b, 0xfc, 0xfb, 1]);
        // Maximum-size block and final allowed starting offset.
        let full = [vec![0xfc, 0], vec![0; 19], vec![0xfe]].concat();
        l.frame(&full);
        l.frame(&[0xfc, 13, 0x12, 0xfe]);
        assert_eq!(l.sub.control[13], 0x12);
        assert_eq!(l.sub.frames, 3);
    }

    #[test]
    fn unarmed_receive_clocks_drop_exactly_the_next_frame() {
        let mut l = Link::new();
        l.sub.receive_clocks(3);
        assert!(l.sub.overrun && l.sub.rx_n != 0);
        l.frame(&[0xfc, 0, 0x01, 0xfe]);
        l.pass();
        assert_eq!(l.sub.control[0], 0);
        assert_eq!((l.sub.frames, l.sub.dropped), (0, 1));
        l.frame(&[0xfc, 0, 0x02, 0xfe]); l.pass();
        assert_eq!(l.sub.applied[0], 2);
        assert_eq!(l.sub.frames, 1);
    }

    #[test]
    fn ack_only_in_idle_and_interrupted_offer_retries_after_a_pass() {
        let mut l = Link::new();
        l.frame(&[0xfc, 6, 0x20, 0xfe]); l.pass();
        assert_eq!(l.sub.phase, Phase::Offered);
        assert!(l.sub.ready(), "ACK stays high until an accepted request");
        l.sub.request(l.now, false);
        assert!(l.sub.ready() && l.sub.reply_line(), "offer abandoned, no immediate ACK");
        l.sub.step(l.now + LOOP_NS - 1);
        assert!(l.sub.ready());
        l.pass();
        assert!(!l.sub.ready(), "late ACK on next pass if request is still held");
        for b in [0xfc, 0, 1, 0xfe] { l.sub.cpu_byte(b); }
        l.sub.request(l.now, true); l.pass();
        assert_eq!(l.sub.applied[0], 1);
        l.collect();
        // A pulse shorter than the pass misses the ACK altogether.
        l.frame(&[0xfc, 6, 0x10, 0xfe]); l.pass();
        l.sub.request(l.now, false); l.sub.request(l.now + 1, true);
        assert!(l.sub.ready() && l.sub.reply_line());
        l.pass();
        assert!(!l.sub.reply_line(), "queued offer is retained");
    }

    #[test]
    fn send_now_during_request_drops_it_and_busy_reply_does_not_ack() {
        let mut l = Link::new();
        l.sub.request(1, false);
        for b in [0xfc, 0, 1] { l.sub.cpu_byte(b); }
        let mut out = [0; REPLY_MAX];
        assert_eq!(l.sub.send_now(2, false, &mut out), 0);
        l.sub.cpu_byte(0xfe); l.sub.request(3, true);
        assert_eq!((l.sub.frames, l.sub.dropped), (0, 1));
        l.sub.send_now(4, true, &mut out);
        l.frame(&[0xfc, 6, 0x20, 0xfe]); l.pass();
        let n = l.sub.send_now(l.now, false, &mut out);
        l.sub.request(l.now, false);
        assert!(l.sub.ready(), "no ACK while shifting reply");
        l.sub.request(l.now, true);
        l.sub.receive_clocks(n as u32 - 1);
        assert!(matches!(l.sub.phase, Phase::Reply { left: 1 }));
        l.sub.receive_clocks(1);
        assert_eq!(l.sub.phase, Phase::ReplyEnd);
        l.pass();
        assert_eq!(l.sub.phase, Phase::ReplyEnd, "end handler waits indefinitely");
        l.sub.send_now(l.now, true, &mut out);
        assert!(l.sub.ready() && l.sub.reply_line());
    }

    #[test]
    fn replies_require_idle_high_mosi_and_contain_whole_requested_sections() {
        let mut l = Link::new();
        let mut out = [0; REPLY_MAX];
        l.sub.send_now(0, false, &mut out);
        // Pending work can be queued internally while main holds send-now low.
        l.sub.control[6] = 0x20;
        l.pass();
        assert!(l.sub.reply_line());
        l.sub.send_now(l.now, true, &mut out); l.pass();
        assert_eq!(l.collect(), [0xfc, 0x2d, 0, 0, 0, 0, 0, 0, 0xfe]);
        assert_eq!(l.sub.control[6] & REQUESTS, 0);
        l.frame(&[0xfc, 6, 0x20, 0xfe]); l.pass();
        assert_eq!(l.collect(), [0xfc, 0x2d, 0, 0, 0, 0, 0, 0, 0xfe], "an unchanged section is sent again");
        l.frame(&[0xfc, 6, 0x40, 0xfe]); l.pass();
        assert_eq!(l.collect(), [0xfc, 0x27, 0, 0, 0, 0, 0, 0, 0xfe]);
        l.sub.reply[0x2d] = 1; l.sub.reply[0x30] = 2;
        l.frame(&[0xfc, 6, 0x20, 0xfe]); l.pass();
        assert_eq!(l.collect(), [0xfc, 0x2d, 1, 0, 0, 2, 0, 0, 0xfe]);
    }

    #[test]
    fn identity_bit4_repeats_and_nonadjacent_sections_form_one_span() {
        let mut l = Link::new();
        for _ in 0..2 {
            l.frame(&[0xfc, 6, 0x10, 0xfe]); l.pass();
            let reply = l.collect();
            assert_eq!(reply.len(), 0x27 + 3);
            assert_eq!(&reply[..2], &[0xfc, 0]);
            assert_eq!(&reply[5..17], b"210E00100E00");
            assert_eq!(reply.last(), Some(&0xfe));
        }
        l.sub.reply[0x27] = 12; // gap between identity and ADC2
        l.frame(&[0xfc, 6, 0x30, 0xfe]); l.pass();
        let reply = l.collect();
        assert_eq!(reply.len(), 0x33 + 3);
        assert_eq!(reply[0x27 + 2], 12);
        assert_eq!(reply.iter().filter(|&&b| b == 0xfc).count(), 1);
        assert_eq!(reply.last(), Some(&0xfe));
    }

    #[test]
    #[cfg(not(feature = "test-keyjack-closed"))]
    fn input_changes_queue_unsolicited_active_low_status() {
        let mut l = Link::new(); l.initial_reply();
        l.sub.set_inputs(0x02);
        l.frame(&[0xfc, 6, 0, 0xfe]); // main overwrites the notification bit
        l.pass();
        assert_eq!(l.collect(), [0xfc, 0x33, 2, 0xfe]);
        l.sub.set_inputs(0x02); l.pass();
        assert!(l.sub.reply_line());
        l.sub.set_inputs(3); l.pass();
        assert_eq!(l.collect(), [0xfc, 0x33, 3, 0xfe]);
    }

    #[test]
    fn reset_clears_link_state_and_bootloader_requires_power_cycle() {
        let mut l = Link::new();
        l.frame(&[0xfc, 0, 1, 0xfe]); l.pass();
        l.frame(&[0xfb, 1, 0xfe]); l.pass();
        assert_eq!(l.sub.applied, [0; 19]);
        assert!(l.sub.reply_line());
        l.frame(&[0xfb, 2, 0xfe]);
        assert_eq!(l.sub.faults, 1);
        for b in [0xfc, 0, 2, 0xfe] { l.sub.cpu_byte(b); }
        l.sub.request(l.now, false); l.pass();
        assert!(l.sub.ready() && l.sub.reply_line());
        l.sub.request(l.now, true);
        assert_eq!(l.sub.next_event_ns(), None);
        assert_eq!(l.sub.phase, Phase::Bootloader);
        assert_eq!(Link::new().sub.phase, Phase::Idle);
    }

    #[test]
    fn correct_main_applies_tuning_and_stock_boot_and_polls_work() {
        let mut l = Link::new();
        l.frame(&[0xfb, 1, 0xfe]); l.pass();
        let mut block = [0; 19]; block[6] = 0x7c;
        block[13..].copy_from_slice(&[4, 0x40, 4, 0x40, 4, 0x40]);
        let frame = |b: &[u8]| [vec![0xfc, 0], b.to_vec(), vec![0xfe]].concat();
        l.frame(&frame(&block)); l.pass();
        let reply = l.collect();
        assert_eq!(reply.len(), 55);
        assert_eq!(&reply[5..11], b"210E00");
        assert_eq!(&reply[11..17], b"100E00");
        assert_eq!(reply[53], keys_reported(0));
        block[5] = 1; block[6] = 0;
        l.frame(&frame(&block)); l.pass();
        assert!(l.sub.reply_line());
        assert_eq!(l.sub.tx.count(tx_guard::GuestTxKind::SubCpu), 1);
        l.frame(&[0xfc, 0, 1, 0x45, 0, 0, 0, 0, 0, 4, 0x33, 0xfe]);
        assert_eq!(crate::receiver_words::rf_hz(&l.sub, 0), None);
        l.pass();
        assert_eq!(crate::receiver_words::rf_hz(&l.sub, 0), Some(145_000_000));
        l.frame(&[0xfc, 2, 0x30, 0xfe]); l.pass();
        assert_eq!(crate::receiver_words::rf_hz(&l.sub, 0), Some(145_300_000));
        for _ in 0..3 {
            l.now += 520_000_000;
            l.frame(&[0xfc, 6, 0x20, 0xfe]); l.pass();
            assert_eq!(l.collect(), [0xfc, 0x2d, 0, 0, 0, 0, 0, 0, 0xfe], "every poll is answered");
        }
        assert_eq!(l.sub.dropped, 0);
    }

    /// A key-up tag opens the scheduled window: `mute` still ACKs and takes
    /// frames but offers nothing until the window ends, when the queued poll
    /// answer goes out; `dead` does not ACK at all.
    #[cfg(feature = "test-sub-stall")]
    #[test]
    fn stall_windows_follow_the_keyup_tag() {
        use crate::sub_stall::{parse, Stall};
        for dead in [false, true] {
            let mut l = Link::new();
            let spec = if dead { "mode=dead;after=0;len=100" } else { "mode=mute;after=0;len=100" };
            l.sub.stall = Stall::new(parse(spec).unwrap());
            l.initial_reply();
            l.frame(&[0xfc, 5, 1, 1, 0xfe]); l.pass();
            l.now += 1;
            if dead {
                l.sub.request(l.now, false);
                assert!(l.sub.ready(), "a dead SUB does not ACK");
                l.now += 1; l.sub.request(l.now, true);
            } else {
                l.frame(&[0xfc, 6, 0x20, 0xfe]);
                for _ in 0..100 { l.pass(); }
                assert!(l.sub.reply_line(), "a mute SUB offers nothing in the window");
            }
            l.now += 100_000_000;
            if dead { l.frame(&[0xfc, 6, 0x20, 0xfe]); }
            l.pass();
            assert_eq!(l.collect(), [0xfc, 0x2d, 0, 0, 0, 0, 0, 0, 0xfe], "answered once the window ends");
        }
    }

    /// G4: SCRES pulse -> start-up (no ACK) -> gate (ACKs, no replies, no
    /// LO) -> FB01 -> the two FC blocks -> the identity reply.
    #[cfg(feature = "cold-power")]
    #[test]
    fn nrst_release_enters_the_startup_gate_until_fb01() {
        let mut l = Link::new();
        l.sub.cold_gate = true;
        l.sub.reset_line(l.now, false);
        l.now += 10_000_000;
        l.sub.reset_line(l.now, true);
        // Starting: a request is not acknowledged.
        l.now += STARTUP_NS / 2;
        l.sub.request(l.now, false);
        assert!(l.sub.ready(), "no ACK while the STM32 is still starting");
        l.sub.request(l.now + 1, true);
        l.now += STARTUP_NS;
        // In the gate: FC frames are acknowledged but bring no reply or LO.
        let mut block = [0u8; 19];
        block[..5].copy_from_slice(&[0x00, 0x00, 0x50, 0x45, 0x01]);
        block[6] = 0x7c;
        let mut fc = vec![0xfc, 0];
        fc.extend_from_slice(&block); fc.push(0xfe);
        l.frame(&fc);
        for _ in 0..20 { l.pass(); }
        assert!(l.sub.gated);
        assert!(l.sub.reply_line(), "nothing offered in the gate");
        assert_eq!(l.sub.rf_hz(0), None, "the gate never services the LO");
        // FB01 opens it; stock then sends the identity block.
        l.frame(&[0xfb, 1, 0xfe]);
        assert!(!l.sub.gated);
        l.pass();
        l.frame(&fc);
        l.pass();
        let reply = l.collect();
        assert!(reply.windows(6).any(|s| s == b"210E00"), "identity after FB01");
        assert!(l.sub.rf_hz(0).is_some(), "LO serviced after FB01");
    }

    /// Without `cold_gate` (every other build's default) an NRST release
    /// leaves the model as it always was: no gate.
    #[cfg(feature = "cold-power")]
    #[test]
    fn the_gate_is_opt_in() {
        let mut l = Link::new();
        l.sub.reset_line(1, false);
        l.sub.reset_line(2, true);
        assert!(!l.sub.gated);
        assert_eq!(l.initial_reply()[0], 0xfc);
    }

    #[cfg(feature = "test-keyjack-closed")]
    #[test]
    fn the_test_schedule_parses_and_alternates() {
        assert_eq!(pattern(b"1500,2500"), (1500, 2500));
        match KEYJACK_PATTERN {
            None => assert_eq!(keys_reported(123_456_789_000), 0),
            Some((c, o)) => {
                assert_eq!(keys_reported(0), 0);
                assert_eq!(keys_reported((c + o / 2) * 1_000_000), KEYS_RELEASED);
                assert_eq!(keys_reported((c + o) * 1_000_000), 0);
            }
        }
    }
}

// The tx-trace profile keeps the raw driven bytes so a trace shows exactly
// what the guest wrote, including the TX-only bits the normal model masks.
// It is an isolated tracing build (never an I/O profile) and does not boot
// the real SUB firmware, so it needs no readback mask.
#[cfg(feature = "tx-trace")]
impl SubCpu {
    fn apply_control(&mut self) {
        let off = self.rx[1] as usize;
        let n = (self.rx_n - 3).min(self.control.len() - off);
        for i in 0..n {
            let value = self.rx[i + 2];
            self.apply_pending |= self.control[off + i] != value;
            self.control[off + i] = value;
        }
    }
}
