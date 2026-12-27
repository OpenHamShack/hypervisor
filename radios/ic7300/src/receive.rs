//! Shared RX outputs into the existing RSPI2 FPGA and DSP/SSIF paths.
use crate::{fpga::Fpga, rf::RfDsp};
use parts::{
    iq::{Adapter, Calibration},
    rflink::RfSink,
};

pub const CALIBRATION: Calibration = Calibration::RELATIVE;

/// 1.42/1.43's active scope-driver state, produced by 0x200b71d4 /
/// 0x200b71f0 respectively (runtime RAM layout unchanged). The RF
/// acquisition offset includes the mode/passband correction; the CPU's
/// displayed frequency axis does not. Read the producer's result rather
/// than guessing a mode from a +/-1500 register value (also valid in FIX).
pub fn scope_bias(mem: &mut dyn hv_core::mmio::GuestMem, fpga: &Fpga) -> Option<i32> {
    let mut state = [0; 0x20];
    mem.read(0x2041_59e0, &mut state).ok()?;
    let word = |n| i64::from(u32::from_le_bytes(state[n..n + 4].try_into().unwrap()));
    let vfo = word(0x0c);
    let half = word(0x10);
    let raw = word(0x14) as i32;
    // No initialized RX window, a different register generation, or the
    // alternate acquisition source: leave the transport's current view.
    if vfo == 0
        || half == 0
        || state[4] > 1
        || fpga.regs()[0] & 0x80 != 0
        || raw != fpga.offset_hz()
    {
        return None;
    }
    let display_offset = if state[4] == 1 { word(8) - vfo } else { 0 };
    i32::try_from(i64::from(raw) - display_offset).ok()
}
pub struct Receive<'a> {
    pub fpga: &'a mut Fpga,
    pub dsp: &'a mut dyn RfDsp,
}
pub fn meter_raw(dbm10: i32) -> i32 {
    let x = 8 * (dbm10 as i64 + 1400);
    if x >= 0 {
        ((x + 5) / 10) as i32
    } else {
        -(((-x + 5) / 10) as i32)
    }
}
impl RfSink for Receive<'_> {
    fn audio(&mut self, rate: u32, pcm: &[i16]) {
        self.dsp.rf_audio(rate, pcm);
    }
    fn level(&mut self, dbm10: i32) {
        self.dsp.rf_level(meter_raw(dbm10));
    }
    fn vfo(&mut self, hz: i64) {
        self.fpga.rf_vfo(hz);
    }
    fn spectrum(&mut self, now: u64, start: i64, bin: i64, levels: &[i16]) {
        self.fpga.rf_spectrum(now, start, bin, levels);
    }
    fn reference(&mut self, dbm10: i32) {
        self.fpga.rf_ref(dbm10);
    }
    fn off(&mut self) {
        self.dsp.rf_off();
        self.fpga.rf_off();
    }
}
impl Adapter for Receive<'_> {
    fn calibration(&self) -> Calibration {
        CALIBRATION
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        fpga::{FpgaConfig, SAMPLES},
        rf::Rf,
    };
    use hv_core::mmio::testkit::Ram;
    use parts::iq::{Chain, ScopeConfig, ScopeRow};
    #[derive(Default, PartialEq, Debug)]
    struct Dsp {
        pcm: Vec<i16>,
        rate: u32,
        level: i32,
        off: bool,
    }
    impl RfDsp for Dsp {
        fn rf_audio(&mut self, rate: u32, pcm: &[i16]) {
            self.rate = rate;
            self.pcm.extend(pcm);
        }
        fn rf_level(&mut self, raw: i32) {
            self.level = raw;
        }
        fn rf_off(&mut self) {
            self.off = true;
        }
    }
    fn frame(kind: u8, payload: &[u8]) -> Vec<u8> {
        let mut b = vec![b'R', b'F', kind, 0];
        b.extend((payload.len() as u32).to_le_bytes());
        b.extend(payload);
        b
    }
    fn fpga() -> Fpga {
        let mut f = Fpga::new(FpgaConfig::default());
        f.begin();
        for b in [0, 2, 0, 5, 0xdc, 1, 0xf4, 0x20] {
            f.xfer(0, b);
        }
        f.begin();
        f.rf_scope_bias(1500); // USB acquisition bias, absent from the display axis
        f
    }
    fn sweep(f: &mut Fpga) -> Vec<u8> {
        sweep_at(f, 1)
    }
    fn sweep_at(f: &mut Fpga, now: u64) -> Vec<u8> {
        f.begin();
        f.xfer(now, 0x90);
        (0..=SAMPLES).map(|_| f.xfer(now, 0)).collect()
    }
    // These are host-source parameters, not recovered FPGA FFT parameters.
    const SOURCE_RATE: u32 = 128_000;
    const SOURCE_CENTRE: i64 = 14_100_000;
    const SOURCE_FFT: usize = 512;

    fn carrier_row(
        chain: &mut Chain<SOURCE_FFT>,
        adapter: &mut Receive<'_>,
        now: u64,
        hz: f64,
        amplitude: f64,
    ) {
        for n in 0..SOURCE_FFT {
            let phase = core::f64::consts::TAU * hz * n as f64 / SOURCE_RATE as f64;
            chain.push([
                (amplitude * phase.cos()).round() as i32,
                (amplitude * phase.sin()).round() as i32,
            ]);
        }
        assert!(chain.emit_scope(now, adapter));
    }

    #[test]
    fn synthetic_iq_carrier_reaches_rspi2_with_offset_bins_and_half_db_scaling() {
        for hz in [-5000.0, 8000.0] {
            let mut peaks = Vec::new();
            for amplitude in [16384.0, 8192.0] {
                let mut f = fpga();
                let mut dsp = Dsp::default();
                let mut chain = Chain::<SOURCE_FFT>::new(SOURCE_RATE, SOURCE_CENTRE);
                let mut view = ScopeConfig::new(SOURCE_CENTRE, SOURCE_RATE);
                view.floor_dbfs10 = -900;
                view.average_shift = 0;
                chain.set_scope(view);
                let mut adapter = Receive {
                    fpga: &mut f,
                    dsp: &mut dsp,
                };
                adapter.vfo(SOURCE_CENTRE);
                carrier_row(&mut chain, &mut adapter, 0, hz, amplitude);

                let packet = sweep_at(&mut f, 1);
                assert_eq!(packet.len(), 1 + SAMPLES, "header then display samples");
                assert_eq!(packet[0], 0x20, "FPGA configuration echo and sweep counter");
                let row = &packet[1..];
                let (k, &peak) = row.iter().enumerate().max_by_key(|(_, v)| *v).unwrap();
                let expected_bin = 237.0 + hz * 474.0 / 50_000.0;
                assert!((k as f64 - expected_bin).abs() <= 1.0, "{hz} Hz: bin {k}");
                // The adapter declares -30 dBm at complex full scale; -90
                // dBFS is the raw-40 reference. Allow log approximation and
                // interpolation between source FFT bins at the sweep peak.
                let dbfs10 = 200.0 * (amplitude / 32768.0).log10();
                let expected_raw = 40.0 + (dbfs10 + 900.0) / 5.0;
                assert!(
                    (peak as f64 - expected_raw).abs() <= 3.0,
                    "{peak} vs {expected_raw}"
                );
                peaks.push(peak);
            }
            assert!(
                (11..=13).contains(&(peaks[0] - peaks[1])),
                "half amplitude is 6 dB / 12 raw counts"
            );
        }
    }

    #[test]
    fn source_power_average_is_not_averaged_again_by_fpga_transport() {
        let mut f = fpga();
        let mut dsp = Dsp::default();
        let mut chain = Chain::<SOURCE_FFT>::new(SOURCE_RATE, SOURCE_CENTRE);
        let mut view = ScopeConfig::new(SOURCE_CENTRE, SOURCE_RATE);
        view.floor_dbfs10 = -900;
        view.average_shift = 2;
        chain.set_scope(view);
        {
            let mut adapter = Receive {
                fpga: &mut f,
                dsp: &mut dsp,
            };
            adapter.vfo(SOURCE_CENTRE);
            // On a source bin and on the display centre: no interpolation loss.
            carrier_row(&mut chain, &mut adapter, 0, 0.0, 16384.0);
        }
        let loud = sweep_at(&mut f, 1);
        let next = 40_000_000;
        carrier_row(
            &mut chain,
            &mut Receive {
                fpga: &mut f,
                dsp: &mut dsp,
            },
            next,
            0.0,
            0.0,
        );
        let decay = sweep_at(&mut f, next);
        // P <- 3P/4: -1.249 dB, or two to three half-dB counts.
        assert!((2..=3).contains(&(loud[1 + 237] - decay[1 + 237])));
        let repeated = sweep_at(&mut f, 80_000_000);
        assert_ne!(decay[0], repeated[0], "a new transport sweep");
        assert_eq!(
            &decay[1..],
            &repeated[1..],
            "no new source row, no second averaging stage"
        );
        chain.reset();
        carrier_row(
            &mut chain,
            &mut Receive {
                fpga: &mut f,
                dsp: &mut dsp,
            },
            120_000_000,
            0.0,
            0.0,
        );
        let silent = sweep_at(&mut f, 120_000_000);
        assert!(
            silent[1..].iter().all(|&v| v == 0),
            "source reset clears carrier history"
        );
    }
    #[test]
    fn old_rf_fixture_and_chain_adapter_have_identical_firmware_outputs() {
        let (mut old, mut new) = (fpga(), fpga());
        let (mut a, mut b) = (Dsp::default(), Dsp::default());
        let pcm: Vec<i16> = (0..200).map(|n| n * 20 - 2000).collect();
        let mut audio = 12_000u32.to_le_bytes().to_vec();
        for v in &pcm {
            audio.extend(v.to_le_bytes());
        }
        let mut spectrum = 14_050_000f64.to_le_bytes().to_vec();
        spectrum.extend(100f64.to_le_bytes());
        spectrum.extend(1001u32.to_le_bytes());
        let mut levels = vec![-1000i16; 1001];
        levels[600] = -600;
        for v in &levels {
            spectrum.extend(v.to_le_bytes());
        }
        let mut rf = Rf::new(None);
        let mut mem = Ram::new(0, 1);
        for (k, payload) in [
            (b'A', audio),
            (b'L', (-730i32).to_le_bytes().to_vec()),
            (b'V', 14_100_000f64.to_le_bytes().to_vec()),
            (b'R', (-120f64).to_le_bytes().to_vec()),
            (b'S', spectrum),
        ] {
            for chunk in frame(k, &payload).chunks(7) {
                rf.feed(0, chunk, &mut old, &mut a, &mut mem);
            }
        }
        let dbfs: Vec<_> = levels.iter().map(|v| v + 300).collect();
        let mut adapter = Receive {
            fpga: &mut new,
            dsp: &mut b,
        };
        adapter.audio(12_000, &pcm);
        adapter.level(CALIBRATION.dbm10(-430));
        adapter.vfo(14_100_000);
        adapter.scope_row(
            0,
            &ScopeRow {
                start_mhz: 14_050_000_000,
                bin_mhz: 100_000,
                dbfs10: &dbfs,
                magnitudes: &[],
                floor_dbfs10: -900,
                in_range: true,
            },
        );
        assert_eq!(a, b);
        assert_eq!(a.level, 536);
        assert_eq!(sweep(&mut old), sweep(&mut new));
        rf.disconnect(&mut old, &mut a);
        Receive {
            fpga: &mut new,
            dsp: &mut b,
        }
        .off();
        assert_eq!(a, b);
    }
}
