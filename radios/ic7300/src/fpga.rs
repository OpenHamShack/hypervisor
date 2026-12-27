//! The band-scope side of the IC-7300's FPGA (IC1351), on RSPI2's SSL0.
//!
//! Ported from icom-emu machines/ic7300/hw/fake_fpga.c, whose spec is
//! icom-emu notes/fpga-link.md (static analysis of v1.42). The link, from
//! the FPGA's side, one byte in and one out per clock:
//!
//! - **Register frame:** `[start index 0..6][data...]` into a 7-byte file.
//!   reg0 flags; reg1-3 the signed 24-bit offset from the VFO in Hz; reg4-5
//!   half the span / 50 Hz; reg6 the configuration sequence << 4.
//! - **Sweep read:** MOSI `90 00 [00 x475]`, MISO `xx H [s0..s474]`, with
//!   H = the sampled reg6 high nibble | a sweep counter. The tag and
//!   counter stay with the cached samples. The CPU drops a sweep unless H's
//!   high nibble is the sequence it last sent and the low nibble has moved
//!   since the last sweep it took. Samples are 0.5 dB a count; at a
//!   reference level of 0 dB raw 40..200 fills the scope.
//!
//! The CPU asks for a sweep on every main-loop pass, so the FPGA alone
//! sets the scope's rate: the counter moves once per `sweep_ns` of guest
//! time, and an unchanged counter means "no new sweep". Chip-select going
//! active is the transfer boundary (the firmware's SPCMD0 has SSLKP, and
//! it clears SPE after each transaction).
//!
//! A sweep is synthetic (a noise floor and a few carriers relative to the
//! centre) unless a live spectrum has arrived within `RF_STALE_NS` (from
//! `rf::Rf`, the bridge to a real receiver): then wherever the receiver
//! has data it replaces the picture, mapped onto the displayed scope axis.
//! reg1-3 includes the acquisition's mode/passband bias; `rf_scope_bias`
//! removes that bias before mapping absolute RF frequencies. Frequencies
//! are in millihertz and levels in tenths
//! of a dB, as integers: the hypervisor has no libm, and the bridge's
//! protocol already carries dBm x 10.
//!
//! This models the CPU-facing transport, not the FPGA's FFT implementation.
//! `SAMPLES` is the wire/display length; `RF_BINS` is a host input limit.
//! Neither establishes the hardware transform size. The optional host I/Q
//! source's Hann window and power EMA belong to `parts::iq::Chain`; this
//! endpoint remaps its already-computed levels without further averaging.
//! The C6745 map does not identify a DSP RF-scope FFT (notes/c674x-map.md).
//!
//! What icom-emu read from environment variables (sweep rate, floor,
//! carriers) is `FpgaConfig`. Its frame logger is left to whoever wires
//! the FPGA in: `take_regs_changed` and `regs` are what it logged.

use rza1::spi::SpiTarget;

pub const REGS: usize = 7;
pub const SAMPLES: usize = 475;
pub const READ_CMD: u8 = 0x90;
/// Bins a live spectrum may have.
pub const RF_BINS: usize = 4096;
/// A live spectrum older than this is stale and the synthetic sweep
/// returns.
pub const RF_STALE_NS: u64 = 2_000_000_000;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Signal {
    /// From the scope centre.
    pub offset_hz: i32,
    /// Peak raw level.
    pub raw: u8,
}

#[derive(Clone, Copy, Debug)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct FpgaConfig {
    pub sweep_hz: u32,
    /// Noise-floor raw level: 60 is 10 dB above the scope's bottom at a
    /// reference of 0 dB.
    pub floor_raw: u8,
    #[cfg_attr(feature = "snapshot", snapshot(binding))]
    pub signals: &'static [Signal],
}

impl Default for FpgaConfig {
    fn default() -> Self {
        FpgaConfig {
            sweep_hz: 30,
            floor_raw: 60,
            signals: &[
                Signal { offset_hz: 5000, raw: 170 },
                Signal { offset_hz: -12000, raw: 130 },
                Signal { offset_hz: 1500, raw: 110 },
            ],
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
enum State {
    Idle,
    RegWrite,
    ReadHdr,
    ReadData,
}

/// A real receiver's spectrum: `n` readings, the first centred on
/// `start_mhz`, `bin_mhz` apart, absolute frequencies.
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 2))]
struct Live {
    vfo_hz: i64,
    scope_bias_hz: i32,
    start_mhz: i64,
    bin_mhz: i64,
    n: usize,
    dbm10: [i16; RF_BINS],
    at_ns: Option<u64>,
    /// The level drawn at raw 40, the scope's bottom at a 0 dB reference.
    ref_dbm10: i32,
}

#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Fpga {
    cfg: FpgaConfig,
    sweep_ns: u64,
    reg: [u8; REGS],
    state: State,
    idx: usize,
    sweep: [u8; SAMPLES],
    /// The configuration and counter belonging to the cached samples.
    sweep_header: u8,
    rng: u32,
    last_sweep_no: Option<u64>,
    regs_changed: bool,
    live: Live,
    /// Sweep reads started, sweeps made, register frames, live sweeps.
    pub reads: u64,
    pub served: u64,
    pub frames: u64,
    pub live_sweeps: u64,
}

/// Round to nearest, halves away from zero.
fn div_round(n: i64, d: i64) -> i64 {
    if n >= 0 { (n + d / 2) / d } else { -((-n + d / 2) / d) }
}

impl Fpga {
    pub fn new(cfg: FpgaConfig) -> Fpga {
        Fpga {
            sweep_ns: 1_000_000_000 / cfg.sweep_hz.max(1) as u64,
            cfg,
            reg: [0; REGS],
            state: State::Idle,
            idx: 0,
            sweep: [0; SAMPLES],
            sweep_header: 0,
            rng: 0x7300,
            last_sweep_no: None,
            regs_changed: false,
            // -120 dBm at the bottom: a KiwiSDR's floor at a few hundred Hz
            // a bin sits a little above it, as the synthetic floor does.
            live: Live { vfo_hz: 0, scope_bias_hz: 0, start_mhz: 0, bin_mhz: 1, n: 0, dbm10: [0; RF_BINS], at_ns: None, ref_dbm10: -1200 },
            reads: 0,
            served: 0,
            frames: 0,
            live_sweeps: 0,
        }
    }

    pub fn regs(&self) -> &[u8; REGS] {
        &self.reg
    }

    /// True once after each complete register frame.
    pub fn take_regs_changed(&mut self) -> bool {
        core::mem::take(&mut self.regs_changed)
    }

    /// reg1-3: signed acquisition Hz from the VFO, including mode bias.
    pub fn offset_hz(&self) -> i32 {
        let v = (self.reg[1] as i32) << 16 | (self.reg[2] as i32) << 8 | self.reg[3] as i32;
        (v << 8) >> 8
    }

    /// Offset on the CPU's visible axis, also used for source window requests
    /// and local I/Q playback. The raw register remains available unchanged.
    pub fn display_offset_hz(&self) -> i64 {
        i64::from(self.offset_hz()) - i64::from(self.live.scope_bias_hz)
    }

    pub fn rf_scope_bias(&mut self, hz: i32) {
        if self.live.scope_bias_hz != hz {
            self.live.scope_bias_hz = hz;
            // Notify the bridge even if only the interpretation changed.
            self.regs_changed = true;
        }
    }

    /// reg4-5: half the span, Hz.
    pub fn half_span_hz(&self) -> u32 {
        ((self.reg[4] as u32) << 8 | self.reg[5] as u32) * 50
    }

    /// The radio's VFO, which the real FPGA knows and this one is told.
    pub fn rf_vfo(&mut self, hz: i64) {
        self.live.vfo_hz = hz;
    }

    /// A live spectrum at guest time `now_ns` (see `Live`).
    pub fn rf_spectrum(&mut self, now_ns: u64, start_mhz: i64, bin_mhz: i64, dbm10: &[i16]) {
        let n = dbm10.len().min(RF_BINS);
        if n == 0 || bin_mhz <= 0 {
            return;
        }
        self.live.dbm10[..n].copy_from_slice(&dbm10[..n]);
        self.live.n = n;
        self.live.start_mhz = start_mhz;
        self.live.bin_mhz = bin_mhz;
        self.live.at_ns = Some(now_ns);
    }

    pub fn rf_ref(&mut self, ref_dbm10: i32) {
        self.live.ref_dbm10 = ref_dbm10;
    }

    pub fn rf_off(&mut self) {
        self.live.at_ns = None;
    }

    fn live_at(&self, now_ns: u64) -> bool {
        let l = &self.live;
        l.vfo_hz > 0 && l.n > 0 && l.at_ns.is_some_and(|t| now_ns.saturating_sub(t) < RF_STALE_NS)
    }

    /// One sample of the live spectrum at `f` (mHz), `width` wide: the
    /// strongest bin when reducing source bins, or the two nearest
    /// interpolated when enlarging. This host display approximation does
    /// not establish the FPGA's detector/window. None outside source data.
    fn live_sample(&self, f: i64, width: i64) -> Option<u8> {
        let l = &self.live;
        let (bin, n) = (l.bin_mhz, l.n as i64);
        let d = f - l.start_mhz; // = x * bin
        if 2 * d + width < -bin || 2 * d - width > (2 * n - 1) * bin {
            return None;
        }
        let dbm10 = if width > bin {
            let lo = 2 * d - width - bin;
            let k0 = (-((-lo).div_euclid(2 * bin))).max(0); // ceil
            let k1 = (2 * d + width + bin).div_euclid(2 * bin).min(n - 1);
            (k0..=k1).map(|k| l.dbm10[k as usize] as i64).max().unwrap_or(l.dbm10[k0.min(n - 1) as usize] as i64)
        } else {
            let k = d.div_euclid(bin).clamp(0, n - 1);
            let a = l.dbm10[k as usize] as i64;
            if k + 1 < n {
                let frac = (d - k * bin).clamp(0, bin);
                a + div_round((l.dbm10[k as usize + 1] as i64 - a) * frac, bin)
            } else {
                a
            }
        };
        // raw 40 is the bottom at a 0 dB reference, 0.5 dB a count.
        Some((40 + div_round(dbm10 - l.ref_dbm10 as i64, 5)).clamp(0, 255) as u8)
    }

    fn rand(&mut self) -> u32 {
        self.rng = self.rng.wrapping_mul(1_103_515_245).wrapping_add(12345);
        self.rng >> 16
    }

    /// A carrier falls 12 raw counts (6 dB) per bin or per 100 Hz,
    /// whichever is wider, so it stays visible at wide spans.
    fn make_sweep(&mut self, now_ns: u64) {
        let half = self.half_span_hz() as i64;
        let bin = if half > 0 { 2 * half * 1000 / (SAMPLES as i64 - 1) } else { 1000 };
        let step = bin.max(100_000);
        let live = self.live_at(now_ns);
        let centre = if live { (self.live.vfo_hz + self.display_offset_hz()) * 1000 } else { 0 };
        if live {
            self.live_sweeps += 1;
        }
        for i in 0..SAMPLES {
            let f = (i as i64 - (SAMPLES as i64 - 1) / 2) * bin;
            let mut v = self.cfg.floor_raw as i64 + (self.rand() % 11) as i64 - 5;
            if live {
                if let Some(s) = self.live_sample(centre + f, bin) {
                    self.sweep[i] = s;
                    continue;
                }
            } else {
                for s in self.cfg.signals {
                    let d = (f - s.offset_hz as i64 * 1000).abs();
                    v = v.max(s.raw as i64 - 12 * d / step);
                }
            }
            self.sweep[i] = v.clamp(0, 255) as u8;
        }
    }

    fn end(&mut self) {
        if self.state == State::RegWrite {
            self.frames += 1;
            self.regs_changed = true;
        }
        self.state = State::Idle;
    }

    /// A transfer starts (chip select active). Direct byte-stream callers
    /// may also use this to close the previous transfer.
    pub fn begin(&mut self) {
        self.end();
    }

    /// One byte clocked at guest time `now_ns`.
    pub fn xfer(&mut self, now_ns: u64, mosi: u8) -> u8 {
        match self.state {
            State::Idle => {
                if mosi == READ_CMD {
                    self.state = State::ReadHdr;
                    self.reads += 1;
                } else if (mosi as usize) < REGS {
                    self.state = State::RegWrite;
                    self.idx = mosi as usize;
                }
                0
            }
            State::RegWrite => {
                if self.idx < REGS {
                    self.reg[self.idx] = mosi;
                    self.idx += 1;
                }
                0
            }
            State::ReadHdr => {
                let no = now_ns / self.sweep_ns;
                if self.last_sweep_no != Some(no) {
                    self.last_sweep_no = Some(no);
                    self.make_sweep(now_ns);
                    self.sweep_header = (self.reg[6] & 0xf0) | (no & 0x0f) as u8;
                    self.served += 1;
                }
                self.state = State::ReadData;
                self.idx = 0;
                self.sweep_header
            }
            State::ReadData => {
                let v = self.sweep.get(self.idx).copied().unwrap_or(0);
                self.idx += 1;
                v
            }
        }
    }
}

impl SpiTarget for Fpga {
    fn select(&mut self, _now_ns: u64, ssl: u8) {
        if ssl == 0 {
            self.begin();
        }
    }
    fn deselect(&mut self, _now_ns: u64) {
        self.end();
    }
    fn transfer(&mut self, now_ns: u64, mosi: u8) -> u8 {
        self.xfer(now_ns, mosi)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn frame(f: &mut Fpga, now: u64, bytes: &[u8]) -> Vec<u8> {
        f.begin();
        bytes.iter().map(|&b| f.xfer(now, b)).collect()
    }

    /// The register image the firmware sends after `27 10 01` in USB:
    /// +1500 Hz, +/-25 kHz, sequence 2.
    const USB_25K: [u8; 8] = [0x00, 0x02, 0x00, 0x05, 0xdc, 0x01, 0xf4, 0x20];

    #[test]
    fn register_frame_decodes() {
        let mut f = Fpga::new(FpgaConfig::default());
        frame(&mut f, 0, &USB_25K);
        assert!(!f.take_regs_changed(), "not until the transfer ends");
        f.begin();
        assert!(f.take_regs_changed());
        assert!(!f.take_regs_changed());
        assert_eq!(f.offset_hz(), 1500);
        assert_eq!(f.half_span_hz(), 25_000);
        frame(&mut f, 0, &[1, 0xff, 0xfa, 0x24]);
        assert_eq!(f.offset_hz(), -1500, "sign-extended");
        assert_eq!(f.half_span_hz(), 25_000, "a partial frame leaves the rest");
    }

    #[test]
    fn frequency_fields_keep_their_wire_width_and_byte_order() {
        let mut f = Fpga::new(FpgaConfig::default());
        frame(&mut f, 0, &[0, 0x5a]);
        frame(&mut f, 0, &[6, 0xc0]);
        for half_units in [0u16, 1, 0x1234, u16::MAX] {
            let [hi, lo] = half_units.to_be_bytes();
            frame(&mut f, 0, &[4, hi, lo]);
            for offset in [-8_388_608i32, -65_537, -1, 0, 65_537, 8_388_607] {
                let [_, hi, mid, lo] = offset.to_be_bytes();
                frame(&mut f, 0, &[1, hi, mid, lo]);
                assert_eq!(f.offset_hz(), offset);
                assert_eq!(f.half_span_hz(), half_units as u32 * 50);
                assert_eq!(f.regs()[0], 0x5a, "partial frequency writes preserve flags");
                assert_eq!(f.regs()[6], 0xc0, "partial frequency writes preserve the tag");
            }
        }
    }

    #[test]
    fn header_echoes_seq_and_counts_sweeps() {
        let mut f = Fpga::new(FpgaConfig::default());
        frame(&mut f, 0, &USB_25K);
        let mut cmd = vec![0x90, 0x00];
        cmd.extend([0u8; SAMPLES]);
        let a = frame(&mut f, 1_000, &cmd);
        assert_eq!(a[1], 0x20, "seq 2, sweep 0");
        let b = frame(&mut f, 2_000, &cmd[..2]);
        assert_eq!(b[1], 0x20, "same sweep within 1/30 s: the CPU will drop it");
        let c = frame(&mut f, 1_000_000_000 / 30 + 1, &cmd[..2]);
        assert_eq!(c[1], 0x21);
        assert_eq!(f.served, 2);
        // The synthetic picture: floor 60 +/- 5, the 5 kHz carrier at 170.
        let s = &a[2..];
        assert_eq!(s.len(), SAMPLES);
        assert!(s[..80].iter().all(|&v| (55..=65).contains(&v)), "the floor, well away from the carriers");
        let bin = 50_000.0 / 474.0;
        let k = 237 + (5000.0 / bin) as usize;
        assert!(s[k] >= 158 && s[k..=k + 1].iter().any(|&v| v >= 165), "{:?}", &s[k - 2..k + 3]);
    }

    #[test]
    fn cached_sweep_keeps_its_configuration_until_new_samples_are_ready() {
        let mut f = Fpga::new(FpgaConfig { sweep_hz: 10, floor_raw: 60, signals: &[] });
        // Invented settings, not a captured firmware frame. Include low
        // bits in reg6 to check that only the configuration nibble echoes.
        frame(&mut f, 0, &[4, 0, 12, 0xad]);
        f.rf_vfo(1_000_000);
        f.rf_spectrum(0, 999_000_000, 1_000_000, &[-1100, -700, -1100]);
        let mut cmd = vec![READ_CMD, 0];
        cmd.extend([0; SAMPLES]);
        let old = frame(&mut f, 1, &cmd);
        assert_eq!(old[1], 0xa0);

        // Change the offset, span and tag before another sweep is due.
        frame(&mut f, 2, &[1, 0, 1, 44, 0, 6, 0xb7]);
        let stale = frame(&mut f, 3, &cmd);
        assert_eq!(stale, old, "the new tag must not label the old samples");
        assert_eq!(f.served, 1);

        let fresh = frame(&mut f, 100_000_001, &cmd);
        assert_eq!(fresh[1], 0xb1);
        assert_ne!(fresh[2..], old[2..], "new samples use the new frequency window");
        assert_eq!(f.served, 2);

        // Configuration and sweep counters wrap independently.
        frame(&mut f, 100_000_002, &[6, 0x03]);
        assert_eq!(frame(&mut f, 100_000_003, &cmd)[1], 0xb1);
        assert_eq!(frame(&mut f, 1_600_000_001, &cmd)[1], 0x00);
    }

    #[test]
    fn live_spectrum_replaces_the_picture_until_stale() {
        let mut f = Fpga::new(FpgaConfig::default());
        frame(&mut f, 0, &USB_25K);
        f.rf_vfo(14_100_000);
        // -100 dBm across 14.05-14.15 MHz in 100 Hz bins, a -60 dBm spike
        // at 14.110 MHz.
        let mut bins = vec![-1000i16; 1001];
        bins[600] = -600;
        f.rf_spectrum(0, 14_050_000_000, 100_000, &bins);
        let mut cmd = vec![0x90, 0x00];
        cmd.extend([0u8; SAMPLES]);
        let s = frame(&mut f, 1, &cmd)[2..].to_vec();
        // ref -120 dBm at raw 40, 0.5 dB a count: -100 dBm is raw 80.
        assert_eq!(s[0], 80);
        // Centre 14.1015 MHz; 14.110 MHz is 8500 Hz above, sample 237 + 80.6.
        let peak = s.iter().enumerate().max_by_key(|&(_, v)| *v).unwrap();
        assert_eq!(*peak.1, 160, "-60 dBm");
        assert!((316..=318).contains(&peak.0), "at {}", peak.0);
        assert_eq!(f.live_sweeps, 1);
        // Two seconds on, nothing new: the synthetic floor is back.
        let s = frame(&mut f, RF_STALE_NS + 1, &cmd)[2..].to_vec();
        assert!((55..=65).contains(&s[0]));
    }

    #[test]
    fn transactions_as_the_firmware_frames_them() {
        // The chip-select pattern of icom-emu notes/fpga-link.md: SSL0
        // held (SSLKP) for a whole transaction, released when the driver
        // clears SPE; register frames and sweep reads alternate.
        let mut f = Fpga::new(FpgaConfig::default());
        let t: &mut dyn SpiTarget = &mut f;
        t.select(0, 0);
        for b in USB_25K {
            assert_eq!(t.transfer(0, b), 0);
        }
        t.deselect(1_000);
        assert!(f.take_regs_changed(), "reported when SSL0 is released");
        assert_eq!(f.frames, 1);
        let t: &mut dyn SpiTarget = &mut f;
        t.select(2_000, 0);
        t.transfer(2_000, 0x90);
        let h = t.transfer(6_000, 0x00);
        assert_eq!(h, 0x20, "seq 2 from the frame before, sweep 0");
        let s: Vec<u8> = (0..SAMPLES).map(|_| t.transfer(10_000, 0)).collect();
        assert!(s.iter().all(|&v| v >= 55));
        t.deselect(2_000_000);
        assert!(!f.take_regs_changed(), "a sweep does not report the register frame twice");
        assert_eq!(f.frames, 1);
        // Another part on SSL1 of the same channel is not this one.
        let t: &mut dyn SpiTarget = &mut f;
        t.select(3_000_000, 0);
        t.transfer(3_000_000, 6);
        t.transfer(3_000_000, 0x30);
        t.select(3_000_001, 1);
        assert!(!f.take_regs_changed(), "a select on SSL1 does not end SSL0's frame");
    }
}
