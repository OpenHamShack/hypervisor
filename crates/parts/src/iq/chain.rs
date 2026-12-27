use super::{
    DBFS_FLOOR, Demodulator, FLOOR, Mode,
    scope::{self, Scope},
};
use crate::rflink::RfSink;

/// A declared relative calibration, never a measurement of antenna power.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Calibration {
    /// Tenths of a dB added to dBFS to obtain the radio model's dBm scale.
    pub offset_db10: i32,
}
impl Calibration {
    pub const RELATIVE: Self = Self { offset_db10: -300 };
    pub fn dbm10(self, dbfs10: i32) -> i32 {
        dbfs10.saturating_add(self.offset_db10)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct ScopeConfig {
    pub centre_hz: i64,
    /// Full displayed width. FFT resolution remains source_rate / F.
    pub span_hz: u32,
    pub floor_dbfs10: i16,
    pub ceiling_dbfs10: i16,
    /// EMA in linear power: P += (new - P) / 2^average_shift; 0 disables.
    pub average_shift: u8,
    pub rows_per_second: u32,
}
impl ScopeConfig {
    pub const fn new(centre_hz: i64, span_hz: u32) -> Self {
        Self {
            centre_hz,
            span_hz,
            floor_dbfs10: DBFS_FLOOR as i16,
            ceiling_dbfs10: -100,
            average_shift: 2,
            rows_per_second: 25,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Tuning {
    pub hz: i64,
    pub mode: Mode,
    pub scope: ScopeConfig,
}

pub struct ScopeRow<'a> {
    pub start_mhz: i64,
    pub bin_mhz: i64,
    pub dbfs10: &'a [i16],
    pub magnitudes: &'a [u8],
    pub floor_dbfs10: i16,
    pub in_range: bool,
}

/// A radio supplies the existing audio/meter/spectrum sinks and declares
/// its relative calibration. Override scope_row for a byte mailbox.
pub trait Adapter: RfSink {
    fn calibration(&self) -> Calibration;
    fn scope_row(&mut self, now_ns: u64, row: &ScopeRow<'_>) {
        let mut bins = [0i16; 4096];
        assert!(row.dbfs10.len() <= bins.len());
        for (out, &v) in bins.iter_mut().zip(row.dbfs10) {
            *out = self
                .calibration()
                .dbm10(v as i32)
                .clamp(i16::MIN as i32, i16::MAX as i32) as i16;
        }
        self.reference(self.calibration().dbm10(row.floor_dbfs10 as i32));
        self.spectrum(
            now_ns,
            row.start_mhz,
            row.bin_mhz,
            &bins[..row.dbfs10.len()],
        );
    }
}

/// The one RX engine: Q15 I/Q in, audio + relative level + N scope bins out.
/// No allocator, libm, floating point per sample, or transmit functionality.
/// F is the radix-2 transform size; N is the adapter's displayed bin count.
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 3))]
pub struct Chain<const F: usize = 2048, const N: usize = F> {
    frontend: super::frontend9700::Stage,
    demod: Demodulator,
    real_if: super::real_if::RealIf,
    if_filter: Option<super::IfFilter>,
    if_pcm: [i16; 64],
    if_len: usize,
    scope: Scope<F>,
    rate: u32,
    centre: i64,
    tuning: Option<(i64, Mode)>,
    announce: bool,
    view: ScopeConfig,
    row_phase: u64,
    samples: u64,
    pcm: [i16; 64],
    pcm_len: usize,
    row_dbfs: [i16; N],
    row_magnitudes: [u8; N],
    pub audio_rate: u32,
    /// Compatibility level, dBm*10 with the original -30 dB offset.
    pub level: i32,
}
impl<const F: usize, const N: usize> Chain<F, N> {
    pub fn new(rate: u32, centre: i64) -> Self {
        assert!(rate > 0 && N > 0 && N <= 4096);
        let demod = Demodulator::new(rate, centre);
        let mut view = ScopeConfig::new(centre, rate);
        view.rows_per_second = 25.min((rate / F as u32).max(1));
        Self {
            frontend: super::frontend9700::Stage::new(),
            audio_rate: demod.audio_rate,
            demod,
            real_if: super::real_if::RealIf::new(rate, centre),
            if_filter: None,
            if_pcm: [0; 64],
            if_len: 0,
            scope: Scope::new(),
            rate,
            centre,
            tuning: None,
            announce: true,
            view,
            row_phase: 0,
            samples: 0,
            pcm: [0; 64],
            pcm_len: 0,
            row_dbfs: [DBFS_FLOOR as i16; N],
            row_magnitudes: [0; N],
            level: FLOOR,
        }
    }

    pub fn configure(&mut self, t: Tuning) {
        self.tune(t.hz, t.mode);
        self.set_scope(t.scope);
    }
    /// Relative receive front end before AF, IF, meter and scope. Supplying
    /// None removes it; invalid parameters also clear the preceding response.
    /// Call once per control change/block, before either sample API.
    pub fn set_ic9700_frontend(&mut self, table: Option<&super::frontend9700::Table>,
        path: super::frontend9700::Path, switches: super::frontend9700::Switches)
        -> Result<Option<super::frontend9700::Evaluation>, &'static str> {
        match self.frontend.configure(self.rate, self.centre, table, path, switches) {
            Ok((changed, evaluation)) => { if changed { self.reset(); } Ok(evaluation) }
            Err(e) => { self.reset(); Err(e) }
        }
    }
    pub fn tune(&mut self, hz: i64, mode: Mode) {
        if self.tuning == Some((hz, mode)) {
            return;
        }
        self.tuning = Some((hz, mode));
        self.demod.tune(hz, mode);
        if let Some(filter) = self.if_filter { self.real_if.tune(hz, mode, filter); }
        self.reset();
    }
    /// Opt-in modelled 12 kHz real IF; AF demodulation is unchanged.
    pub fn set_if_filter(&mut self, filter: Option<super::IfFilter>) {
        if self.if_filter == filter { return; }
        self.frontend.reset_if();
        self.if_filter = filter;
        self.if_len = 0;
        if let (Some(filter), Some((hz, mode))) = (filter, self.tuning) {
            self.real_if.tune(hz, mode, filter);
        }
    }
    /// Also available to single-sample callers, e.g. Pi USB playback.
    /// Call once per raw input sample; this is independent of push's AF.
    pub fn receive_if(&mut self, raw: [i32; 2], sink: &mut (impl RfSink + ?Sized)) {
        if self.if_filter.is_none() { return; }
        let raw = self.frontend.push(raw, 1);
        self.real_if.push(raw, |v| {
            self.if_pcm[self.if_len] = v;
            self.if_len += 1;
            if self.if_len == self.if_pcm.len() {
                sink.if_audio(&self.if_pcm);
                self.if_len = 0;
            }
        });
    }
    pub fn finish_if(&mut self, sink: &mut (impl RfSink + ?Sized)) {
        if self.if_len > 0 {
            sink.if_audio(&self.if_pcm[..self.if_len]);
            self.if_len = 0;
        }
    }
    /// Select fitted response parameters; rebuild only when they change.
    pub fn set_response(&mut self, response: super::Response) {
        if self.demod.response == response { return; }
        self.demod.response = response;
        self.demod.tuning = None;
        if let Some((hz, mode)) = self.tuning {
            self.tuning = None;
            self.tune(hz, mode);
        }
    }
    /// Pitch is a control setting, independent of the RF carrier frequency.
    /// Rebuild only when it changes; there is no additional per-sample work.
    pub fn set_cw_pitch_hz(&mut self, hz: u16) {
        if self.demod.cw_pitch_hz == hz { return; }
        self.demod.cw_pitch_hz = hz;
        self.demod.tuning = None;
        if let Some((hz, mode)) = self.tuning {
            self.tuning = None;
            self.tune(hz, mode);
        }
    }
    /// Install an inferred private Nios channel bank. Missing/unsupported
    /// requests remove the previous Nios filter and report a fallback reason.
    /// Call after tune, before feeding the next block. Outputs are 48 kHz.
    pub fn set_ic9700_profile(&mut self, profile: Option<super::ic9700::Profile>,
        controls: super::ic9700::Controls) -> Result<(), &'static str> {
        let mode_matches = self.tuning.is_some_and(|(_, mode)| matches!((mode, controls.case()),
            (Mode::Usb, 0) | (Mode::Lsb, 1) | (Mode::Cw, 2) | (Mode::Cwr, 3) | (Mode::Am, 10)));
        if mode_matches
            && let (Some(old), Some(p)) = (&self.demod.nios, profile)
            && old.matches(p, controls) { return Ok(()); }
        let ratio = self.rate / 48_000;
        let next = profile.ok_or("Nios RX profile absent").and_then(|p| {
            if !self.rate.is_multiple_of(48_000) || !ratio.is_power_of_two() || ratio > 16 {
                return Err("Nios RX source clock");
            }
            if !mode_matches { return Err("Nios RX mode/control generation differs"); }
            super::ic9700::State::new(p, controls)
        });
        let had = self.demod.nios.is_some();
        let result = next.as_ref().map(|_| ()).map_err(|e| *e);
        self.demod.nios = next.ok();
        if !had && self.demod.nios.is_none() { return result; }
        let mut stages = 0;
        let mut rate = self.rate;
        if self.demod.nios.is_some() {
            stages = ratio.trailing_zeros() as usize;
            rate = 48_000;
        } else {
            while rate > 25_000 && stages < super::STAGES { rate /= 2; stages += 1; }
            #[cfg(feature = "table-rx")]
            if let Some(t) = &self.demod.tables { rate = t.tables.audio_rate(); }
        }
        self.audio_rate = rate;
        self.demod.audio_rate = rate;
        self.demod.stages = stages;
        if let Some(a) = &mut self.demod.agc { a.retime(rate); }
        self.demod.tuning = None;
        if let Some((hz, mode)) = self.tuning {
            self.tuning = None;
            self.tune(hz, mode);
        }
        result
    }
    /// Relative AGC only, after channel filtering and the pre-AGC meter.
    /// Unknown target/attack/max gain must be chosen explicitly by the caller.
    /// OFF or an invalid setting clears a previously enabled controller.
    pub fn set_ic9700_agc(&mut self, controls: super::ic9700::Controls,
        config: Option<super::ic9700::AgcConfig>) -> Result<(), &'static str> {
        if let (Some(old), Some(c)) = (&self.demod.agc, config)
            && old.matches(controls, c) { return Ok(()); }
        let next = config.map(|c| super::ic9700::Agc::new(self.audio_rate, controls, c)).transpose();
        match next {
            Ok(a) => { self.demod.agc = a; Ok(()) }
            Err(e) => { self.demod.agc = None; Err(e) }
        }
    }
    /// Rate-invariant relative AM/FM scaling. This fixes sample-rate units;
    /// it is not an absolute IC-9700 antenna-to-DX_AF calibration.
    pub fn set_ic9700_demodulation(&mut self, enabled: bool) {
        if self.demod.ic9700_demod == enabled { return; }
        self.demod.ic9700_demod = enabled;
        self.demod.tuning = None;
        if let Some((hz, mode)) = self.tuning {
            self.tuning = None;
            self.tune(hz, mode);
        } else { self.reset(); }
    }
    pub fn set_scope(&mut self, view: ScopeConfig) {
        assert!(view.span_hz > 0 && view.ceiling_dbfs10 > view.floor_dbfs10);
        assert!(view.average_shift <= 8 && (1..=1000).contains(&view.rows_per_second));
        if self.view != view {
            self.view = view;
            self.scope.reset();
            self.row_phase = 0;
        }
    }
    pub fn reset(&mut self) {
        self.frontend.reset();
        self.demod.reset();
        self.real_if.reset();
        self.if_len = 0;
        self.announce = true;
        self.scope.reset();
        self.level = FLOOR;
        self.pcm_len = 0;
        self.samples = 0;
        self.row_phase = 0;
    }
    pub fn level_dbfs10(&self) -> i32 {
        self.level + 300
    }

    /// Single sample API, also used by the original Receiver callers.
    pub fn push(&mut self, raw: [i32; 2]) -> Option<i16> {
        let raw = self.frontend.push(raw, 0);
        self.scope.push(raw);
        let audio = self.demod.push(raw);
        self.level = self.demod.level;
        audio
    }

    /// Compatibility sweep at the source's centre/span, without averaging.
    pub fn sweep(&mut self, out: &mut [i16; F]) -> bool {
        if !self.scope.transform(0) {
            return false;
        }
        for (a, b) in out.iter_mut().zip(self.scope.bins) {
            *a = b - 300;
        }
        true
    }

    pub fn receive<A: Adapter + ?Sized>(&mut self, raw: [i32; 2], adapter: &mut A) {
        if self.announce {
            if let Some((hz, _)) = self.tuning { adapter.vfo(hz); }
            self.announce = false;
        }
        self.receive_if(raw, adapter);
        if let Some(a) = self.push(raw) {
            self.pcm[self.pcm_len] = a;
            self.pcm_len += 1;
            if self.pcm_len == self.pcm.len() {
                self.flush_audio(adapter);
            }
        }
        self.samples += 1;
        self.row_phase += self.view.rows_per_second as u64;
        if self.row_phase >= self.rate as u64 {
            self.row_phase -= self.rate as u64;
            let now_ns = self.samples * 1_000_000_000 / self.rate as u64;
            self.emit_scope(now_ns, adapter);
        }
    }

    fn flush_audio<A: Adapter + ?Sized>(&mut self, adapter: &mut A) {
        if self.pcm_len > 0 {
            if self.tuning.is_some_and(|(_, mode)| mode == Mode::Dv) {
                adapter.discriminator(self.audio_rate, &self.pcm[..self.pcm_len]);
            } else {
                adapter.audio(self.audio_rate, &self.pcm[..self.pcm_len]);
            }
            self.pcm_len = 0;
        }
    }
    /// Flush short audio tails; level is the last 1024-channel-sample mean.
    pub fn finish<A: Adapter + ?Sized>(&mut self, adapter: &mut A) {
        self.flush_audio(adapter);
        self.finish_if(adapter);
        adapter.level(adapter.calibration().dbm10(self.level_dbfs10()));
        if let Some((hz, _)) = self.tuning {
            adapter.vfo(hz);
        }
    }
    pub fn process<A: Adapter + ?Sized>(&mut self, iq: &[[i32; 2]], adapter: &mut A) {
        for &raw in iq {
            self.receive(raw, adapter);
        }
        self.finish(adapter);
    }

    pub fn emit_scope<A: Adapter + ?Sized>(&mut self, now_ns: u64, adapter: &mut A) -> bool {
        if !self.scope.transform(self.view.average_shift) {
            return false;
        }
        let start = self.centre * 1000 - self.rate as i64 * 500;
        let step = (self.rate as i64 * 1000 / F as i64).max(1);
        let left = self.view.centre_hz * 1000 - self.view.span_hz as i64 * 500;
        let width = (self.view.span_hz as i64 * 1000 / N as i64).max(1);
        for n in 0..N {
            let f = left + n as i64 * width;
            let v = scope::sample(&self.scope.bins, start, step, f, width);
            self.row_dbfs[n] = v;
            self.row_magnitudes[n] = ((v as i32 - self.view.floor_dbfs10 as i32) * 255
                / (self.view.ceiling_dbfs10 as i32 - self.view.floor_dbfs10 as i32))
                .clamp(0, 255) as u8;
        }
        let in_range = left >= start
            && left + self.view.span_hz as i64 * 1000 <= start + self.rate as i64 * 1000;
        adapter.scope_row(
            now_ns,
            &ScopeRow {
                start_mhz: left,
                bin_mhz: width,
                dbfs10: &self.row_dbfs,
                magnitudes: &self.row_magnitudes,
                floor_dbfs10: self.view.floor_dbfs10,
                in_range,
            },
        );
        true
    }
}

// Appended to preserve generic-image source locations.
#[cfg(feature = "table-rx")]
impl<const F: usize, const N: usize> Chain<F, N> {
    /// Install a validated private profile before tuning. Unsupported source
    /// rates leave the generic chain intact. Borrowed bytes must outlive RX.
    #[cfg(feature = "table-rx")]
    pub fn use_tables(&mut self, tables: super::tables::Tables) -> bool {
        if self.tuning.is_some() || !tables.supports_rate(self.rate) { return false; }
        self.audio_rate = tables.audio_rate();
        self.demod.audio_rate = self.audio_rate;
        if let Some(a) = &mut self.demod.agc { a.retime(self.audio_rate); }
        self.demod.tables = Some(super::tables::State::new(tables));
        self.scope.use_tables(tables);
        self.reset();
        true
    }
    /// Inspect the selected oscillator for profile qualification.
    #[cfg(feature = "table-rx")]
    pub fn oscillator(&self, phase: u32) -> [i32; 2] { self.demod.oscillator(phase) }
}
