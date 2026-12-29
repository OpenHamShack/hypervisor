//! The FPGA's register window on CS1 (IC7601, a Cyclone V E), as the
//! firmware reads it.
//!
//! The firmware writes CS1 through its FPGA job queue; it also bit-bangs
//! a serial bus on port 10 using DMA channel 10. Historical QEMU boot
//! reads, before scope/meter support (the trace in
//! private/ic9700/ref):
//!
//! - +0x7ec, once: the identity, ASCII "Icom" (0x6d6f6349). Anything else
//!   clears main's FPGA-present flag and no FPGA read is queued again
//!   (bring-up.md, gate 17).
//! - +0x7f0: the version, bytes 2, 1, 0 ASCII digits ("327" for 3.27,
//!   which E1.50's power-up check wants; the update file's header says
//!   which version a release expects). +0x7f4, +0x7f8 and +0x7fc read
//!   "108", "200" and "100" the same way on a real IC-9700 (probe 4222749,
//!   2 Dec 2026: 0x00313038, 0x00323030, 0x00313030); what
//!   they version is not known. hv answered "327" at +0x7f4 and 0 at the
//!   other two before.
//! - +0x0 up to 10,000 times, then the caller gives up; +0x7e8 about 5,000
//!   times a second: both 0.
//!
//! It also writes a block of set-up registers (+0x400..+0x73c, +0x800..,
//! +0xc00..). Gate and scope settings echo guest requests; MAIN/SUB
//! frequency readbacks follow applied RF tuning. Other setup reads remain
//! unavailable. Receive status and SRAM reads are described below.
//!
//! +0x738 holds **the receivers' audio gates**.
//! Found by running QEMU as a black box with gdb write watchpoints on the
//! window while fpctl moved the pots (main's writer is @0x200fc5e4, from
//! its FPGA job queue at 0x204b72c0):
//!
//! | bit | set when |
//! |---|---|
//! | 0 | MAIN speaker audio open (confirmed by ear, 2 Dec silicon) |
//! | 8 | SUB speaker audio open |
//! | 1 / 9 | per-receiver MAIN / SUB retune mute (E1.50's producer) |
//!
//! Bits 1/9 do not establish TX state. The emulator has no RF, so the write
//! applies and the observer counts them; they close only the corresponding
//! speaker route (the 0x101 effective-gate mask keeps them out of it).
//!
//! **Readback of the ARM's own writes** (silicon, 3-14 Dec 2026; the table
//! and its sources are in notes/ic9700-fpga-regs.md, "CS1 readback from
//! silicon (15 Dec)"; tests/cs1_readback.rs pins the vectors):
//!
//! | word | rule | evidence |
//! |---|---|---|
//! | +404 +420 +440 +444 +520 +620 | latch: last word written | silicon = stock's write |
//! | +400..+71c, +72c..+734 others | latch (same RAM) | no per-word silicon read |
//! | +720 +724 | soft CPU's frequency copies | census; Nios code |
//! | +728 | **unknown**: hv echoes; the Nios rewrites it (TX copy) | no silicon read |
//! | +738 | latch, incl. bits 1/9 | 0/1 on silicon = OHS's own writes; bit 9 unconfirmed |
//! | +73c / +7e8 | commit echo / acknowledged nibble | CommitAck, census |
//!
//! Stock E1.50 never reads +000..+73c (regcat): these readbacks matter only
//! to replacement firmware, and changing them cannot move a stock boot.
//!
//! Scope units and receive readings are described in notes/ic9700.md,
//! "Scope and meter from the SDR chain". No FPGA IRQ is invented: the
//! firmware polls sequence tags, then uses DMA channel 1's end interrupt.

pub mod access;
pub mod noise;
mod scope;
#[cfg(feature = "scope-testsig")]
pub mod scope_testsig;
pub use scope::{BINS, DMA_BYTES, Scope};

pub const SIZE: u32 = 0x1000;

const IDENT: u32 = 0x7ec;
const VERSION: u32 = 0x7f0;
const VERSION2: u32 = 0x7f4;
const AUDIO_GATE: u32 = 0x738;

/// +0x738's bits (the module comment).
pub const GATE_MAIN: u32 = 1 << 0;
pub const GATE_SUB: u32 = 1 << 8;

#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
// Snapshot schema: main 6; niosmap's readbacks 7; niosrun's fpga-real
// Real state on top of that 8; adcroute's rf_tuning_seen 9 (default) and
// 10 (fpga-real). Each branch claimed "7" for a different layout (and
// niosrun reverted the default to 6 under niosmap's fields), so they were
// renumbered at integration: a snapshot must never load into a layout it
// was not written from. fplatch's reference_input: 11 (default) and 12
// (fpga-real); fplatch itself had claimed 8. rxfrontend's receive_paths:
// 13 (default) and 14 (fpga-real); it too had claimed 8. squelch's
// noise counters (noise::Noise for u8): 15 and 16; it had claimed 8.
#[cfg_attr(all(feature = "snapshot", feature = "fpga-real"), snapshot(version = 16))]
#[cfg_attr(all(feature = "snapshot", not(feature = "fpga-real")), snapshot(version = 15))]
pub struct Fpga {
    #[cfg(feature = "fpga-real")]
    pub real: crate::fpga_real::Real,
    /// Observed system-mailbox requests, including refused controls for
    /// diagnostics only. Nothing replays these words into a device.
    /// Publication follows a changed nibble, not individual stores.
    pub parameters: Parameters,
    #[cfg_attr(feature = "snapshot", snapshot(binding))]
    pub tx: tx_guard::GuestTxObserver,
    #[cfg(feature = "guest-ohs")]
    pub guest_rx: crate::guest_rx::Registers,
    /// The version as main formats it: three ASCII digits ("327").
    version: [u8; 3],
    /// Identity reads, for the report.
    pub ident_reads: u32,
    /// Effective speaker gates from +0x738 after the unchanged guard.
    pub audio_gate: u32,
    /// Guest request readback only; never an input to a routing/TX sink.
    gate_requested: u32,
    /// DD_DIN decisions and DD_CLK go directly to main SCIF6.
    /// Independent of the DV DSP command/sample links.
    pub dd: crate::dd::Demodulator,
    pub scopes: [Scope; 2],
    meter: [u16; 2],
    pub meter_reads: u64,
    /// Sequence of the last completed configuration batch.
    config_ack: u8,
    detector: [u16; 2],
    /// Optional R+580c fabric results, separate from the FM noise latch.
    /// No source in the current level/spectrum wire supplies these counts.
    receive_detector_result: [Option<u32>; 2],
    /// Low frequency-error result/validity, and last R+581c event bit.
    /// Upper ratio/correction results remain unavailable.
    receive_frequency_error: [u16; 2],
    receive_frequency_event: [bool; 2],
    noise: [noise::Noise; 2],
    /// Model cadence, not a recovered FPGA clock. Events follow guest time,
    /// including absent RF; repeated polling at one instant is non-destructive.
    detector_ns: u64,
    /// Raw reference-counter port 002610d0. No oscillator/reference source
    /// is automatically connected to this model.
    reference_input: u32,
    overload: [bool; 2],
    pub accesses: access::Accesses<1024>,
    /// Each receiver's RF tuning as the sub CPU was last told it
    /// (receiver_words::rf_hz), or None: the scope sees signal only
    /// around a receiver the RF unit is really tuned for (receive.rs).
    #[cfg_attr(feature = "snapshot", snapshot(binding))]
    rf_tuned: [Option<u64>; 2],
    /// Once RF tuning has been observed, losing both LOs must not reopen
    /// the pre-tuning diagnostic injection path. Preserve this in snapshots.
    rf_tuning_seen: bool,
    /// Receive-only interpretation of completed port-10 requests. None is
    /// the legacy diagnostic interface before any select-1 observation.
    pub receive_paths: Option<u8>,
    /// Per scope unit: the LO when its centre (+0x804/+0xc04) was last
    /// written, and whether that write still waits for the LO to be read.
    #[cfg_attr(feature = "snapshot", snapshot(binding))]
    lo_ref: [Option<u64>; 2],
    #[cfg_attr(feature = "snapshot", snapshot(binding))]
    rebase: [bool; 2],
    /// Per receiver: when the RF source last delivered a spectrum for it
    /// (receive.rs spectrum_for), and how many it has delivered. While a
    /// source is fresh its sweeps are the scope's rows; otherwise step()'s
    /// own acquisition clock publishes them (scope_clock).
    #[cfg_attr(feature = "snapshot", snapshot(binding))]
    spectrum_ns: [Option<u64>; 2],
    #[cfg_attr(feature = "snapshot", snapshot(binding))]
    pub spectra: [u64; 2],
    /// Per scope unit: when its acquisition clock next completes a row
    /// (0: the unit is off or not yet seen on).
    #[cfg_attr(feature = "snapshot", snapshot(binding))]
    scope_row_ns: [u64; 2],
    /// TEST ONLY (`scope-testsig`): the synthetic carrier/noise floor/
    /// tones `scope_clock` injects into an idle row instead of all zero.
    /// Not reset by `configuration_reset`: a capture's chosen signal is a
    /// host setting, not guest-visible state.
    #[cfg(feature = "scope-testsig")]
    pub scope_testsig: scope_testsig::Config,
}

impl Fpga {
    /// Supply an explicit fabric reference-counter result. SYS 0100203c
    /// samples this port; 01002258..010022b4 publishes bit29-qualified,
    /// negated low16 counts and the two-bit event tag at CS1 +7e0.
    /// ARM 20101a18 / 200c5174 consume the tag non-destructively.
    /// Count-to-Hz scale and the physical REF10M counter remain unresolved.
    pub fn set_reference_input(&mut self, raw: u32) {
        self.reference_input = raw;
    }

    /// The receivers' LOs as the sub CPU was last told them (board.rs,
    /// before each RF feed and tick). A scope centre written since the
    /// last call takes this LO as its reference.
    pub fn set_rf_tuned(&mut self, lo: [Option<u64>; 2]) {
        self.rf_tuning_seen |= lo.iter().any(Option::is_some);
        self.rf_tuned = lo;
        #[cfg(feature = "fpga-real")]
        self.real.inputs(lo);
        for unit in 0..2 {
            if core::mem::take(&mut self.rebase[unit]) {
                self.lo_ref[unit] = self.scopes[unit].receiver().and_then(|rx| lo[rx as usize]);
            }
        }
    }
    pub fn rf_tuned(&self, rx: usize) -> Option<u64> {
        self.rf_tuned.get(rx).copied().flatten()
    }
    pub fn rf_tuning_seen(&self) -> bool { self.rf_tuning_seen }
    /// Where scope `unit`'s content is centred, or None (no LO: the FPGA
    /// sees nothing). On a real IC-9700 the content follows the LO: with
    /// +0x804 left alone, retuning MAIN through the sub CPU moved a beacon
    /// across the scope (real hardware, 2 Dec 2026), while E1.50, which
    /// rewrites +0x804 with every retune, keeps its window where it draws
    /// it. So hv centres the content on the display centre plus the LO's
    /// move since the centre was written. Inferred: +0x804's exact role
    /// (absolute, or an offset the FPGA applies to the LO) is unresolved.
    pub fn scope_content_centre(&self, unit: usize) -> Option<i64> {
        let s = self.scopes.get(unit)?;
        let lo = self.rf_tuned(s.receiver()? as usize)?;
        let moved = self.lo_ref[unit].map_or(0, |r| lo as i64 - r as i64);
        Some(s.display_centre_hz() + moved)
    }

    /// I: a new configuration starts with reset modelled protocol state.
    /// Keep host diagnostic counters and the configured identity/version.
    pub fn configuration_reset(&mut self) {
        #[cfg(feature = "guest-ohs")]
        { self.guest_rx = crate::guest_rx::Registers::new(); }
        #[cfg(feature = "fpga-real")]
        { self.real = crate::fpga_real::Real::new(); }
        self.audio_gate = 0;
        self.gate_requested = 0;
        self.parameters = Parameters::new();
        self.config_ack = 0;
        self.meter = [0; 2];
        self.detector = [0; 2];
        self.receive_detector_result = [None; 2];
        self.receive_frequency_error = [0x200, 0];
        self.receive_frequency_event = [false; 2];
        self.noise = [noise::Noise::new(); 2];
        self.detector_ns = 0;
        self.reference_input = 0;
        self.overload = [false; 2];
        for s in &mut self.scopes {
            s.regs = [scope::CONTROL_OFF, 0, 0, 0];
            s.off();
        }
    }

    /// `version`: "3.27" or "327".
    /// Report another version from now on (see `new`): the identity
    /// registers only, nothing the FPGA model does depends on it.
    pub fn set_version(&mut self, version: &str) {
        self.version = [b'0'; 3];
        for (d, s) in self.version.iter_mut().zip(version.bytes().filter(u8::is_ascii_digit)) {
            *d = s;
        }
    }
    pub fn new(version: &str) -> Fpga {
        let mut v = [b'0'; 3];
        for (d, s) in v.iter_mut().zip(version.bytes().filter(u8::is_ascii_digit)) {
            *d = s;
        }
        Fpga {
            #[cfg(feature = "fpga-real")]
            real: crate::fpga_real::Real::new(),            parameters: Parameters::new(),
            tx: tx_guard::GuestTxObserver::new(),
            #[cfg(feature = "guest-ohs")]
            guest_rx: crate::guest_rx::Registers::new(),
            version: v,
            ident_reads: 0,
            audio_gate: 0,
            gate_requested: 0,
            dd: crate::dd::Demodulator::new(),
            scopes: core::array::from_fn(|_| Scope::new()),
            meter: [0; 2],
            meter_reads: 0,
            config_ack: 0,
            detector: [0; 2],
            receive_detector_result: [None; 2],
            receive_frequency_error: [0x200, 0],
            receive_frequency_event: [false; 2],
            noise: [noise::Noise::new(); 2],
            detector_ns: 0,
            reference_input: 0,
            overload: [false; 2],
            rf_tuned: [None; 2],
            receive_paths: None,
            rf_tuning_seen: false,
            lo_ref: [None; 2],
            rebase: [false; 2],
            spectrum_ns: [None; 2],
            spectra: [0; 2],
            scope_row_ns: [0; 2],
            #[cfg(feature = "scope-testsig")]
            scope_testsig: scope_testsig::Config::default(),
            accesses: access::Accesses::new(),
        }
    }

    /// What a guest word read of these mailbox/control words returns, with
    /// no access audit (hv's f9aleave hook, TEST ONLY): +400..+734 as last
    /// written (committed or not), +738 the requested gate, +73c the raw
    /// sequence word. Anything else None.
    pub fn peek(&self, off: u32) -> Option<u32> {
        Some(match off & !3 {
            0x400..=0x71c | 0x728..=0x734 => self.parameters.pending[((off & !3) - 0x400) as usize / 4],
            AUDIO_GATE => self.gate_requested,
            0x73c => self.parameters.requested_sequence,
            _ => return None,
        })
    }

    pub fn read(&mut self, off: u32, size: u8) -> u32 {
        #[cfg(feature = "fpga-real")]
        if let Some(v) = self.real.read(off, size) { return v; }
        #[cfg(feature = "guest-ohs")]
        if let Some(word) = self.guest_rx.read(off & !3) {
            return (word >> ((off & 3) * 8)) & match size { 1 => 255, 2 => 65535, _ => u32::MAX };
        }
        self.accesses.record((off / 4) as usize, false, !read_implemented(off));
        #[cfg(feature = "fpga-real")]
        {
            let mut bytes = [0; 4];
            if crate::fpga_real::read_r2(&self.real.dsp.hw.r2, off, &mut bytes[..size as usize]) { return u32::from_le_bytes(bytes); }
        }
        if let Some((unit, offset)) = sweep_address(off) {
            let mut bytes = [0; 4];
            if self.scopes[unit].read_bytes(offset, &mut bytes[..size as usize], false) {
                return u32::from_le_bytes(bytes);
            }
            return 0;
        }
        let word = match off & !3 {
            // Explicit unavailable/idle inputs, rather than the unlisted
            // register fallback. These consumers do NOT establish PLL lock,
            // board temperature, fan speed or supply voltage. Keep them
            // incomplete in the census until their producers are modelled.
            // +740 bit 8: DV receive inhibit. No decoded DV stream exists.
            0x740 | 0x780 => 0,
            // Nios 0100d9ec: two scaled detector results in RTTY cases 4/5;
            // all other cases return the measured idle ffff. The optional
            // raw source is never inferred from channel power or mode.
            0x748 => self.receive_detector_pair(0),
            0x788 => self.receive_detector_pair(1),
            // +750: processing result/flags paired with +4e0/+4e4 commands.
            // No processing engine means no completion/result assertion.
            // (Silicon census 3 Dec 2026: both read 0, as here.)
            0x750 | 0x790 => 0,
            // Low signed frequency error from explicit R+581c events.
            // Before any source event retain the measured MAIN/SUB idle.
            // Bit 31 and the upper byte have no ratio-engine source here.
            0x754 => self.receive_frequency_error[0] as u32,
            0x794 => self.receive_frequency_error[1] as u32,
            // Common TX processing flags and a qualified measurement byte.
            // The receive-only model has no transmitter or TX sensor source.
            0x7c0 | 0x7c4 => 0,
            // V: SYS 01002258..010022b4. Invalid input is the signed
            // -32768 sentinel; bits17:16 remain an independent event tag.
            // A read never advances the tag or invents a counter event.
            0x7e0 => (self.reference_input & 0x0003_0000)
                | if self.reference_input & (1 << 29) == 0 {
                    0x8000
                } else {
                    (0u16.wrapping_sub(self.reference_input as u16)) as u32
                },
            // +008: the soft CPU's start/control word, which main only
            // writes. Silicon census 3 Dec 2026, OHS edece46, idle 2 m USB,
            // one pass, after Icom's one-shot set-up and the hand-over:
            // 0x00005501. Whether that is a status or a readback of main's
            // write is unknown (+004, written 0x55, reads 0); no firmware
            // seen reads it, so the constant only matches what a probe sees.
            0x008 => 0x5501,
            // Soft CPU 01001e2c..01001e60 copies the frequency input
            // words into X +320/+324. Share the applied RF-unit source;
            // staged ARM X words and processing offsets cannot retune it.
            0x720 | 0x724 => self.rf_tuned[((off & !3) - 0x720) as usize / 4]
                .and_then(|hz| u32::try_from(hz).ok()).unwrap_or(0),
            AUDIO_GATE => self.gate_requested,
            // Mailbox X +000..+334 is RAM the ARM writes and reads back:
            // the last word written, committed or not. On a real IC-9700
            // (5 Dec 2026, OHS scopefix check, MAIN on 438.8 MHz) OHS read
            // +420 as 0x00008000, the ADC-input bit Icom had written; the
            // 3 Dec census already classed +400..+734 as guest-written, not
            // comparable as values. hv answered 0, so a read-modify-write
            // (OHS's band change clearing bit 15 on 70 cm -> 2 m) saw nothing
            // to change. Reading back a refused TX request keys nothing: the
            // write path's observers and sinks are unchanged.
            0x400..=0x71c | 0x728..=0x734 => self.parameters.pending[((off & !3) - 0x400) as usize / 4],
            0x73c => self.parameters.requested_sequence,
            0x74c | 0x78c => self.detector[((off & !3) - 0x74c) as usize / 0x40] as u32,
            0x810 | 0xc10 => self.scopes[((off - 0x810) / 0x400) as usize].status(),
            // A scope unit's four settings read back as written. Silicon
            // census 3 Dec 2026, OHS edece46, idle 2 m USB, one pass: MAIN's
            // unit read 0x28, 144.48 MHz, 200 and tags 0x403, exactly the
            // control, centre, span and command the hand-over software wrote; SUB's
            // read its disable word. hv answered 0, as if write-only, which
            // hid Icom's settings from a guest inheriting them at hand-over.
            0x800..=0x80c | 0xc00..=0xc0c => {
                self.scopes[((off - 0x800) / 0x400) as usize].regs[((off & 15) / 4) as usize]
            }
            0x744 | 0x784 => {
                self.meter_reads += 1;
                let rx = ((off & !3) - 0x744) as usize / 0x40;
                // 010036ac maps X receiver bit 22 to R+00 bit 30;
                // 010022e0 gates the low ten signal bits with it. Preserve
                // the legacy source before any mailbox has been committed.
                // The separate overload flag is not gated by this enable.
                let enabled = self.parameters.commits == 0
                    || self.parameters.word(0x400 + rx as u32 * 0x100) & (1 << 22) != 0;
                let signal = if enabled { self.meter[rx] as u32 } else { 0 };
                signal | ((self.overload[rx] as u32) << 31)
            }
            0x7e8 => self.config_ack as u32,
            IDENT => {
                self.ident_reads += 1;
                u32::from_le_bytes(*b"Icom")
            }
            VERSION => {
                u32::from_le_bytes([self.version[2], self.version[1], self.version[0], 0])
            }
            // IC331 0xffff8 tag: 3.25 / public 1.07, 3.27 / 1.08.
            VERSION2 => u32::from_le_bytes(if self.version == *b"325" { *b"701\0" } else { *b"801\0" }),
            0x7f8 => u32::from_le_bytes(*b"002\0"),
            0x7fc => u32::from_le_bytes(*b"001\0"),
            _ => 0,
        };
        let shift = (off & 3) * 8;
        let mask = if size >= 4 {
            u32::MAX
        } else {
            (1 << (size as u32 * 8)) - 1
        };
        (word >> shift) & mask
    }

    /// A write from the CPU: kept where it means something, dropped
    /// elsewhere (set-up nothing reads back).
    pub fn write(&mut self, off: u32, value: u32) { self.write_sized(off, 4, value); }

    /// Normalize every byte lane before filtering. A partial/misaligned store
    /// cannot evade a bit test or span into a neighbouring protected word.
    pub fn write_sized(&mut self, off: u32, size: u8, value: u32) {
        if !matches!(size, 1 | 2 | 4) { return; }
        let mut used = 0;
        while used < u32::from(size) {
            let at = off + used;
            let n = (4 - (at & 3)).min(u32::from(size) - used);
            let mask = (u32::MAX >> (32 - n * 8)) << ((at & 3) * 8);
            let v = (value >> (used * 8)) << ((at & 3) * 8);
            self.write_word(at & !3, v & mask, mask);
            #[cfg(feature = "fpga-real")]
            self.real.write(at & !3, v & mask, mask);
            used += n;
        }
    }

    fn write_word(&mut self, off: u32, value: u32, mask: u32) {
        use tx_guard::GuestTxKind as K;
        self.accesses.record((off / 4) as usize, true, !write_implemented(off));
        self.parameters.write(off, value, mask);
        // The emulator has no RF, so there is nothing to refuse: the common/TX
        // parameter bank and the +704 power word now apply like every other
        // mailbox word (the parameter RAM above already holds them, and a
        // guest reads them back). The observer still counts them, as a
        // firmware test-bed signal rather than a gate.
        if (0x600..=0x648).contains(&off) {
            self.tx.observe(K::FpgaCommon, 1);
        }
        if off == 0x704 { self.tx.observe(K::FpgaPower, 1); }
        if off == AUDIO_GATE {
            self.gate_requested = (self.gate_requested & !mask) | (value & mask);
        }
        let requested = value;
        // The per-bit TX controls are no longer stripped out of the applied
        // word; they land like any other bit. Count them when present.
        if let Some((kind, bits)) = tx_bits(off) {
            if value & bits != 0 { self.tx.observe(kind, 1); }
        }
        #[cfg(feature = "guest-ohs")]
        if self.guest_rx.write(off, value) { return; }
        if (0x800..0x810).contains(&off) || (0xc00..0xc10).contains(&off) {
            if off & 15 == 4 { self.rebase[((off - 0x800) / 0x400) as usize] = true; }
            let scope = &mut self.scopes[((off - 0x800) / 0x400) as usize];
            let reg = ((off & 15) / 4) as usize;
            // R2 is dual-port RAM. A byte/halfword store must preserve the
            // other lanes, including the receiver selector and both tags.
            scope.write(reg, (scope.regs[reg] & !mask) | (value & mask));
        }
        if off == AUDIO_GATE {
            self.audio_gate = (self.audio_gate & !mask) | (value & mask);
            {
                // Per-receiver retune mute. Bits 1/9 (also seen around TX)
                // are counted above and kept out of the effective gate by the
                // 0x101 mask; their only model effect is speaker silence.
                self.audio_gate &= 0x101;
                if requested & 2 != 0 { self.audio_gate &= !GATE_MAIN; }
                if requested & 0x200 != 0 { self.audio_gate &= !GATE_SUB; }
            }
        }
        if off == 0x73c {
            if !self.parameters.commit(value, mask) { return; }
            #[cfg(feature = "guest-ohs")]
            self.guest_rx.commit();
            // Writes are processed synchronously here, so the batch is
            // complete at its commit strobe. Main compares only this nibble;
            // the remaining status bits have no established meaning.
            #[cfg(not(feature = "fpga-real"))]
            { self.config_ack = (value & 15) as u8; }
        }
    }

    /// CS1's sweep SRAM is also visible to bus masters. Registers remain
    /// MMIO; only these two bounded, read-only buffers enter the DMA view.
    pub fn dma_read(&mut self, off: u32, out: &mut [u8]) -> bool {
        #[cfg(feature = "fpga-real")]
        { return crate::fpga_real::read_r2(&self.real.dsp.hw.r2, off, out); }
        #[cfg(not(feature = "fpga-real"))]
        dma_read_scopes(&mut self.scopes, off, out)
    }

    /// Publish the noise detector on a 10 ms model clock. The firmware
    /// smooths the two halves of each byte and applies its own mode, SQL,
    /// hysteresis and audio gates. No gate is decided by this device.
    pub fn step(&mut self, now: u64) {
        #[cfg(feature = "fpga-real")]
        self.real.step(now);
        const PERIOD: u64 = 10_000_000;
        let ticks = now.saturating_sub(self.detector_ns) / PERIOD;
        if ticks != 0 { self.detector_ns = now - now % PERIOD; }
        for rx in 0..2 {
            let mode = crate::receiver_words::mode(self, rx);
            if matches!(mode, Some(0 | 1)) {
                // 3 Dec silicon: SSB leaves MAIN at 0x3f and the unused
                // SUB at zero. Freeze the event sequence outside FM; keep
                // the last sequence on an FM -> SSB transition.
                let idle = if rx == 0 || self.rf_tuned[rx].is_some() { 0x3f } else { 0 };
                self.detector[rx] = (self.detector[rx] & 0xff00) | idle;
                continue;
            }
            if ticks == 0 || mode.is_none() { continue; }
            let selector = noise::selector(self.parameters.word(0x440 + rx as u32 * 0x100));
            self.detector[rx] = self.noise[rx].advance(ticks, selector, self.detector[rx]);
        }
        self.scope_clock(now);
    }

    /// The FPGA's own scope acquisition. A real IC-9700's scope produces
    /// rows at the speed field's cadence whenever it is on with a normal
    /// receiver selected: there is always an ADC behind it, and the radio
    /// has no idea whether anything is listening. hv's rows used to come
    /// only from the RF source's sweeps (receive.rs spectrum_for), so with
    /// no source connected an enabled scope never published and its status
    /// tag stayed one off for good. A hand-over M1 image 643 on the f9a
    /// card loader, run with no source, timed out that way with rows=0
    /// (11 Dec 2026); a stock run with no source would have too.
    ///
    /// So while no source is fresh for the unit's receiver (the RF link's
    /// own staleness rule) this clock publishes rows with nothing in them:
    /// the same all-zero row receive.rs draws for a receiver with no RF,
    /// not an invented noise floor. A fresh source keeps sole ownership, so
    /// its sweeps are never interleaved with blank rows. It runs from
    /// step(), lazily on CS1 reads, which is when a guest can see a tag.
    fn scope_clock(&mut self, now: u64) {
        for unit in 0..2 {
            let s = &self.scopes[unit];
            let Some(rx) = s.receiver().filter(|_| s.enabled()) else {
                self.scope_row_ns[unit] = 0;
                continue;
            };
            let fed = self.spectrum_ns[rx as usize]
                .is_some_and(|t| now.saturating_sub(t) <= parts::rflink::STALE_NS);
            let period = 1_000_000_000 / u64::from(s.rows_per_second());
            // Switching on starts a row; it completes a period later.
            if self.scope_row_ns[unit] == 0 { self.scope_row_ns[unit] = now + period; }
            if fed || now < self.scope_row_ns[unit] { continue; }
            self.scope_row_ns[unit] = now + period;
            // scope-testsig off (the default): unchanged, all zero - the
            // same row a real receiver with nothing on the antenna shows.
            #[cfg(not(feature = "scope-testsig"))]
            let row = [0; BINS];
            #[cfg(feature = "scope-testsig")]
            let row = scope_testsig::row(&self.scope_testsig, self.scopes[unit].span_hz(), self.scopes[unit].rows as u32);
            self.scopes[unit].publish(&row);
        }
    }

    /// Relative receive calibration, not measured antenna power. Noise
    /// uses the level above its own floor, independently of meter counts.
    /// The meter's raw level (+0x744/+0x784, bits 9:0) for a level in
    /// tenths of dBm, chosen so E1.50 reads the IARU S-meter over CI-V
    /// 15 02 (S9 at -73 dBm, 6 dB an S-unit, S0 at -127), as the other
    /// three radios do: 575 counts at S9 and 960 at S9+60, 10.65 counts a
    /// dB below S9 and 6.42 above. Those are where E1.50's own meter scale
    /// (with the emulator's default adjustment) turns raw counts into
    /// S-units, read off the firmware itself by the emulator's meter test
    /// (receiver::firmware::meter_ic9700, METER_LEVELS) on 29 Dec 2026:
    /// 0.209 CI-V steps a count to S9, 0.316 above.
    ///
    /// Before that this was one straight line, 50 + 11.53 counts a dB
    /// from -117 dBm, fitted to a real IC-9700 (real hardware, 2 Dec 2026,
    /// 145.300 FM: raw 29-78 with no signal, 735-737 for a strong local
    /// station). That read a 1 S-unit low at S9 and saturated at S9+40;
    /// the new law keeps its quiet end (raw 50 is -122 dBm, a quiet 2 m).
    pub fn set_level(&mut self, rx: usize, dbm10: i32) {
        // A live FM source includes the receiver's idle noise pedestal,
        // even when its digital samples are ideal silence. rf_off still
        // clears the meter completely, rather than inventing a live source.
        let level = if crate::receiver_words::mode(self, rx & 1) == Some(5) { dbm10.max(-1170) } else { dbm10 } as i64;
        let raw = if level <= -730 { (level + 1270) * 575 / 540 } else { 575 + (level + 730) * 385 / 600 };
        self.meter[rx & 1] = raw.clamp(0, 1023) as u16;
        self.noise[rx & 1].level = Some(dbm10);
        // I: relative calibration puts full scale at -30 dBm. The high
        // meter flag reports overload, not SQL or synth lock.
        self.overload[rx & 1] = dbm10 >= -300;
    }

    /// The RF source delivered a spectrum for `rx` (receive.rs).
    pub(crate) fn spectrum_seen(&mut self, rx: u8, now: u64) {
        if let Some(t) = self.spectrum_ns.get_mut(rx as usize) {
            *t = Some(now);
            self.spectra[rx as usize] += 1;
        }
    }

    pub fn rf_off(&mut self) {
        for rx in 0..2 { self.rf_off_for(rx); }
    }

    pub fn rf_off_for(&mut self, rx: u8) {
        self.meter[rx as usize] = 0;
        self.noise[rx as usize].level = None;
        self.overload[rx as usize] = false;
        for s in &mut self.scopes {
            if s.receiver() == Some(rx) { s.off(); }
        }
    }

    /// Configure the relative FM noise floor in the same tenths-of-dBm
    /// coordinates as set_level. No antenna calibration or gate decision.
    /// Scope reference/display limits do not establish a receiver floor.
    pub fn set_noise_floor(&mut self, rx: usize, dbm10: i32) -> bool {
        let Some(noise) = self.noise.get_mut(rx) else { return false; };
        noise.floor = dbm10;
        true
    }

    /// Import one explicit receiver-fabric R+580c result. This is a raw
    /// processing count, with no claim of detector physics or sample timing.
    /// None removes the source; ordinary RF level updates never populate it.
    pub fn set_receive_detector_result(&mut self, rx: usize, result: Option<u32>) -> bool {
        let Some(slot) = self.receive_detector_result.get_mut(rx) else { return false; };
        *slot = result;
        true
    }

    fn receive_detector_pair(&self, rx: usize) -> u32 {
        let case = (self.parameters.word(0x444 + rx as u32 * 0x100) >> 8) & 255;
        let Some(raw) = self.receive_detector_result[rx].filter(|_| matches!(case, 4 | 5))
            else { return 0xffff; };
        let scale = |shift: u32| (((raw >> shift) & 1023) * 3 / 4).min(255);
        scale(0) | scale(10) << 8
    }

    /// Consume an explicit receiver-fabric R+581c event. The low signed
    /// 29-bit phase result is converted to processing Hz; bit 30 is valid,
    /// bit 31 toggles on a new result. No RF-level-derived AFC is invented.
    /// This updates readback only, never RF tuning or an output route.
    pub fn publish_receive_frequency_result(&mut self, rx: usize, raw: u32) -> bool {
        if rx >= 2 { return false; }
        let event = raw >> 31 != 0;
        if event == self.receive_frequency_event[rx] { return true; }
        self.receive_frequency_event[rx] = event;
        let case = (self.parameters.word(0x444 + rx as u32 * 0x100) >> 8) & 255;
        if matches!(case, 11 | 12 | 16) {
            self.receive_frequency_error[rx] &= !0x8000;
            return true;
        }
        let phase = ((raw as i32) << 3) >> 3;
        let offset = ((self.parameters.word(0x420 + rx as u32 * 0x100) as i32) << 19) >> 19;
        // Match double calculation, narrowing to float, integer truncation
        // and the halfword store before the signed range check (01002e20).
        let hz = (f64::from(phase) * 0.000114 + f64::from(offset)) as f32;
        let result = (if case == 3 { hz } else { -hz }) as i32 as i16;
        let valid = raw & (1 << 30) != 0 && (-512..=511).contains(&result);
        self.receive_frequency_error[rx] = (result.clamp(-512, 511) as u16 & 1023)
            | if valid { 0x8000 } else { 0 };
        true
    }

    /// Whether receiver `rx` (0 MAIN, 1 SUB) reaches the speaker.
    pub fn gate_open(&self, rx: usize) -> bool {
        self.audio_gate & [GATE_MAIN, GATE_SUB][rx & 1] != 0
    }
}

/// X +000..+334 is ARM CS1 +400..+734 (206 words). The soft CPU
/// compares it with a shadow only when X +33c's low nibble changes.
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 2))]
pub struct Parameters {
    pending: [u32; 206],
    active: [u32; 206],
    sequence: u8,
    /// Raw ARM-written X+33c RAM, independent of its low-nibble consumer.
    requested_sequence: u32,
    pub commits: u64,
}
impl Parameters {
    pub const fn new() -> Self {
        Self { pending: [0; 206], active: [0; 206], sequence: 0, requested_sequence: 0, commits: 0 }
    }
    fn write(&mut self, off: u32, value: u32, mask: u32) {
        if off == 0x73c {
            self.requested_sequence = (self.requested_sequence & !mask) | (value & mask);
        }
        if (0x400..0x738).contains(&off) {
            let word = &mut self.pending[((off - 0x400) / 4) as usize];
            *word = (*word & !mask) | (value & mask);
        }
    }
    fn commit(&mut self, value: u32, mask: u32) -> bool {
        let next = ((u32::from(self.sequence) & !mask) | (value & mask)) as u8 & 15;
        if next == self.sequence { return false; }
        self.active = self.pending;
        self.sequence = next;
        self.commits += 1;
        true
    }
    pub fn word(&self, off: u32) -> u32 { self.active[((off - 0x400) / 4) as usize] }
    pub fn words(&self) -> &[u32; 206] { &self.active }
    pub fn sequence(&self) -> u8 { self.sequence }
}

// A partial implementation is still reported once. In particular, meter
// upper bits and scope timing/routing have not been established completely.
fn read_implemented(off: u32) -> bool {
    matches!(off & !3, 0x400..=0x734 | AUDIO_GATE | 0x73c | 0x7e8 | IDENT | VERSION | VERSION2 | 0x800..=0x810 | 0xc00..=0xc10)
        || sweep_address(off).is_some()
}
fn write_implemented(off: u32) -> bool {
    matches!(off, AUDIO_GATE | 0x73c)
        || (0x800..0x810).contains(&off) || (0xc00..0xc10).contains(&off)
}

/// External DMA probes use only the read-only SRAM, borrowing it separately
/// from the audit so the bus can observe a faulting external MMIO write.
pub fn dma_read_scopes(scopes: &mut [Scope; 2], off: u32, out: &mut [u8]) -> bool {
    sweep_address(off).is_some_and(|(n, k)| scopes[n].read_bytes(k, out, true))
}
fn tx_bits(off: u32) -> Option<(tx_guard::GuestTxKind, u32)> {
    use tx_guard::GuestTxKind as K;
    match off {
        0x400 | 0x500 => Some((K::FpgaReceiver, 1 << 23)),
        0x404 | 0x504 => Some((K::FpgaBand, 1 << 15)),
        0x688 | 0x68c | 0x6c8 | 0x6cc => Some((K::FpgaRoute, 1 << 27)),
        0x738 => Some((K::FpgaAudio, 0x202)),
        _ => None,
    }
}
/// Count writes carried over the SoC's external-register DMA bus. This is a
/// pure counter: the DMA path performs no register write here, it only
/// records which TX-relevant words went past, as a firmware test-bed signal.
pub fn observe_dma(tx: &mut tx_guard::GuestTxObserver, off: u32, size: u8, values: &[u32]) {
    use tx_guard::GuestTxKind as K;
    if !matches!(size, 1 | 2 | 4) { return; }
    for &value in values {
        let mut used = 0;
        while used < u32::from(size) {
            let at = off.wrapping_add(used);
            let n = (4 - (at & 3)).min(u32::from(size) - used);
            let mask = (u32::MAX >> (32 - n * 8)) << ((at & 3) * 8);
            let value = ((value >> (used * 8)) << ((at & 3) * 8)) & mask;
            let word = at & !3;
            if (0x600..=0x648).contains(&word) { tx.observe(K::FpgaCommon, 1); }
            else if word == 0x704 { tx.observe(K::FpgaPower, 1); }
            else if let Some((kind, bits)) = tx_bits(word)
                && value & bits != 0 { tx.observe(kind, 1); }
            used += n;
        }
    }
}

fn sweep_address(off: u32) -> Option<(usize, usize)> {
    for (n, base) in [0x840u32, 0xc40].into_iter().enumerate() {
        let k = off.wrapping_sub(base) as usize;
        if k < DMA_BYTES {
            return Some((n, k));
        }
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A real IC-9700's scope publishes rows whenever it is on, source or
    /// not; OHS M1 643 sat on status 0x203 (request 0x202) with no RF
    /// source, 11 Dec 2026. Here the guest's own handshake must complete
    /// at the speed field's cadence, and a live source must own the rows.
    #[test]
    fn scope_publishes_rows_with_no_rf_source() {
        const S: u64 = 1_000_000_000;
        let mut f = Fpga::new("327");
        // This test is about the handshake/timing, not scope-testsig's
        // content; pin it to the feature's SILENT config so "nothing
        // received, nothing drawn" holds whether or not that feature (and
        // its own visible default) is compiled in.
        #[cfg(feature = "scope-testsig")]
        { f.scope_testsig = scope_testsig::Config::SILENT; }
        f.step(S);
        assert_eq!(f.read(0x810, 4), 0, "off: nothing pending");
        f.write(0x800, 0x28); // On, MAIN, speed 1 (8 rows a second): M1's word.
        f.write(0x80c, 0x202);
        f.step(S);
        assert_eq!(f.read(0x810, 4), 0x203, "a row is being acquired");
        f.step(S + S / 16);
        assert_eq!(f.read(0x810, 4), 0x203, "not before a row period");
        f.step(S + S / 8);
        assert_eq!(f.read(0x810, 4), 0x202, "a row completes with no source");
        assert_eq!(f.scopes[0].rows, 1);
        let mut row = [0xff; DMA_BYTES];
        assert!(f.dma_read(0x840, &mut row));
        assert!(row.iter().all(|&b| b == 0), "nothing received, nothing drawn");
        // The reader advances its tag; the next row takes the next period.
        f.write(0x80c, 0x303);
        f.step(S + S / 8 + 1);
        assert_eq!(f.read(0x810, 4), 0x302);
        f.step(S + S / 4);
        assert_eq!((f.read(0x810, 4), f.scopes[0].rows), (0x303, 2));
        // A fresh source owns the rows: the clock adds none of its own.
        f.write(0x80c, 0x404);
        f.spectrum_seen(0, S + S / 4);
        f.step(S + S);
        assert_eq!((f.read(0x810, 4), f.scopes[0].rows), (0x405, 2));
        // Once the source is stale (the RF link's rule) the clock resumes.
        f.step(S + S / 4 + parts::rflink::STALE_NS + 1);
        assert_eq!((f.read(0x810, 4), f.scopes[0].rows), (0x404, 3));
        // Off stops it.
        f.write(0x800, scope::CONTROL_OFF);
        f.write(0x80c, 0x505);
        f.step(10 * S);
        assert_eq!(f.scopes[0].rows, 3);
    }

    #[test]
    fn mailbox_publishes_only_when_the_low_sequence_nibble_changes() {
        let mut f = Fpga::new("327");
        f.write(0x420, 123);
        f.write(0x73c, 0x10); // Initial nibble is already zero.
        assert_eq!(f.parameters.commits, 0);
        assert_eq!(f.parameters.word(0x420), 0);
        f.write(0x73c, 0x21);
        assert_eq!(f.parameters.word(0x420), 123);
        f.write(0x420, 456);
        f.write(0x520, 789);
        f.write(0x73c, 0x31);
        assert_eq!(f.parameters.word(0x420), 123);
        assert_eq!(f.parameters.word(0x520), 0);
        for tag in 2..=16 {
            f.write(0x73c, tag);
            assert_eq!(f.read(0x7e8, 4), tag & 15);
        }
        assert_eq!(f.parameters.commits, 16);
        assert_eq!(f.parameters.word(0x420), 456);
        assert_eq!(f.parameters.word(0x520), 789);
        f.rf_off();
        assert_eq!(f.parameters.word(0x420), 456);
        f.configuration_reset();
        assert_eq!(f.parameters.commits, 0);
        assert_eq!(f.parameters.word(0x420), 0);
        f.write(0x73c, 1);
        assert_eq!(f.parameters.word(0x520), 0, "reset clears staged words too");
    }

    #[test]
    fn mailbox_byte_lanes_separate_gate_and_tx_observation() {
        let mut f = Fpga::new("327");
        // Misaligned word spans the two X offset words (ARM +720/+724).
        f.write_sized(0x722, 4, 0x1122_3344);
        f.write(0x734, 9); // Last of the 206 parameter words.
        f.write(0x738, 0x203); // Separately polled gate: never index 206.
        f.write(0x400, 1 << 23);
        f.write(0x600, 7);
        f.write_sized(0x73d, 1, 1); // Upper-byte stores do not commit.
        assert_eq!(f.parameters.commits, 0);
        f.write_sized(0x73c, 1, 1);
        assert_eq!(f.parameters.word(0x720), 0x3344_0000);
        assert_eq!(f.parameters.word(0x724), 0x1122);
        assert_eq!(f.parameters.word(0x734), 9);
        // Observations preserve requests; they cannot bypass the TX guards.
        assert_eq!(f.parameters.word(0x400), 1 << 23);
        assert_eq!(f.parameters.word(0x600), 7);
        assert!(!f.gate_open(0) && !f.gate_open(1));
        assert_eq!(f.read(0x420, 4), 0, "never written, reads 0");
        assert_eq!(f.read(0x400, 4), 1 << 23, "mailbox RAM reads back the request, refused or not");
    }

    /// Mailbox X is RAM: the ARM reads back what it wrote, before and after
    /// the commit (IC-9700, 5 Dec 2026: OHS read +420 = 0x8000 on 70 cm).
    #[test]
    fn mailbox_words_read_back_as_written() {
        let mut f = Fpga::new("327");
        for off in [0x420, 0x440, 0x444, 0x448, 0x520, 0x734] {
            assert_eq!(f.read(off, 4), 0);
        }
        f.write(0x420, 0x0000_8000);
        f.write(0x440, 0x8027_0000);
        f.write(0x444, 0x0c00);
        f.write(0x448, 0xff07);
        assert_eq!(f.read(0x420, 4), 0x8000, "uncommitted: still the RAM's word");
        assert_eq!(f.parameters.word(0x420), 0, "but not yet published");
        f.write(0x73c, 1);
        assert_eq!((f.read(0x420, 4), f.read(0x440, 4), f.read(0x444, 4), f.read(0x448, 4)),
                   (0x8000, 0x8027_0000, 0x0c00, 0xff07));
        // The read-modify-write OHS's band change makes, 70 cm -> 2 m.
        let v = f.read(0x420, 4);
        f.write(0x420, v & !0x8000);
        assert_eq!(f.read(0x420, 4), 0);
        assert_eq!(f.read(0x441, 1), 0x00);
        assert_eq!(f.read(0x442, 2), 0x8027, "halfword lanes");
        // The soft CPU's own words keep their own source.
        f.write(0x720, 0x1234);
        assert_eq!(f.read(0x720, 4), 0, "X +320 is the soft CPU's, not the ARM's");
        f.configuration_reset();
        assert_eq!(f.read(0x440, 4), 0, "nCONFIG clears the RAM");
    }

    /// As a real IC-9700 reads its scope units back (silicon census,
    /// 3 Dec 2026): the words written, with no status mixed in.
    #[test]
    fn scope_settings_read_back_as_written() {
        let mut f = Fpga::new("3.27");
        assert_eq!(f.read(0xc00, 4), scope::CONTROL_OFF, "power-on: off");
        for (o, v) in [(0x800, 0x28), (0x804, 144_480_000), (0x808, 200), (0x80c, 0x403), (0xc00, 2), (0xc08, 0x32)] {
            f.write(o, v);
        }
        let read: Vec<_> = (0..4).flat_map(|n| [0x800, 0xc00].map(|b| f.read(b + n * 4, 4))).collect();
        assert_eq!(read, [0x28, 2, 144_480_000, 0, 200, 0x32, 0x403, 0]);
        assert_eq!(f.read(0x806, 2), 144_480_000 >> 16);
    }

    #[test]
    fn identity_and_version_as_qemu_reads_them() {
        let mut f = Fpga::new("3.27");
        assert_eq!(f.read(0x7ec, 4), 0x6d6f_6349);
        assert_eq!(f.read(0x7f0, 4), 0x0033_3237);
        // As a real IC-9700 reads them.
        assert_eq!((f.read(0x7f4, 4), f.read(0x7f8, 4), f.read(0x7fc, 4)), (0x0031_3038, 0x0032_3030, 0x0031_3030));
        assert_eq!((f.read(0x0, 4), f.read(0x7e8, 4)), (0, 0));
        assert_eq!(f.read(0x7ed, 1), b'c' as u32);
    }

    /// The writes QEMU's firmware made: shut at power-up, MAIN opened by
    /// its squelch, then SUB's too.
    #[test]
    fn the_audio_gates() {
        let mut f = Fpga::new("3.27");
        for v in [0x2, 0x202, 0x200, 0x0] {
            f.write(0x738, v);
        }
        assert!(!f.gate_open(0) && !f.gate_open(1));
        f.write(0x738, 0x1);
        assert!(f.gate_open(0) && !f.gate_open(1));
        f.write(0x400, 0xffff_ffff);
        f.write(0x738, 0x101);
        assert!(f.gate_open(0) && f.gate_open(1));
        assert_eq!(f.read(0x738, 4), 0x101, "silicon echoes the guest request");
    }
}

#[cfg(feature = "detector-latch")]
impl Fpga {
    /// Firmware 0x200fca18..0x200fca78 compares bits 15:8 as a sequence
    /// and samples bits 7:0 only on change. Reads never pop an old sample.
    /// Test/experimental producers may explicitly publish a sample at the
    /// current model instant; the next timed event uses the receive level.
    #[cfg(feature = "detector-latch")]
    pub fn publish_detector(&mut self, rx: usize, sample: u8) {
        assert!(rx < 2);
        let sequence = ((self.detector[rx] >> 8) as u8).wrapping_add(1);
        self.detector[rx] = u16::from_le_bytes([sample, sequence]);
    }

}
