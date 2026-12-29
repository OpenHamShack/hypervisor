//! Live receiver input: real HF into the emulated radio.
//!
//! Ported from icom-emu machines/ic7300/hw/rf.c. The radio has no RF
//! front end and no demodulator, so a real receiver stands in: a source
//! process (icom-emu machines/ic7300/tools/rf_bridge.py) follows the
//! radio's tuning over CI-V, tunes a KiwiSDR or a local SDR to match, and
//! streams what it hears. This model splits the stream between the models
//! that own each part: audio and signal level to the DSP (`RfDsp`, which
//! the DSP model implements), spectrum and VFO to the FPGA's band scope.
//! When the source stops, or is quiet for `STALE_NS`, both fall back to
//! their synthetic behaviour.
//!
//! In QEMU the stream was a chardev; here it is whatever byte stream the
//! board gives it (`connect`, `feed`, `disconnect`, and `out_take` for
//! the way back), so the bus is the board's choice: a TCP socket on the
//! network stack, most likely.
//!
//! **Protocol, source to radio:** frames of an 8-byte header, "RF", a type
//! byte, a zero byte, a u32 payload length, then the payload, all little-
//! endian.
//! - `A`: u32 rate, then s16 samples: demodulated audio, mono;
//! - `L`: i32 signal level in the passband, dBm x 10;
//! - `V`: f64 the radio's VFO in Hz (on every retune, so the scope follows);
//! - `S`: f64 start Hz, f64 bin Hz, u32 n, then n x i16 dBm x 10;
//! - `R`: f64 the dBm drawn at the scope's bottom at ref 0 dB (default -120);
//! - `O`: the source has stopped.
//!
//! A header that is not "RF" or claims more than `MAX_PAYLOAD` is out of
//! step (a source bug): the parser slides on a byte until it finds one.
//! Audio is passed on as it arrives, in chunks, rather than buffered per
//! frame, so a second of 12 kHz audio needs no 24 KB buffer.
//!
//! **Radio to source, text lines:**
//! - `scope r0=XX offset=N half=N` on each FPGA register frame and on
//!   connect, with the displayed centre offset (acquisition bias removed),
//!   so the source requests the same absolute-frequency window we display;
//! - `status listening=0|1 scope=N` once a second: whether anyone hears
//!   the speaker, and sweeps the CPU took in the last second;
//! - `dsp ...` whenever the DSP's receive settings change (the DSP model's
//!   description, passed to `tick`), and on connect.
//!
//! **S-meter calibration.** The firmware maps the DSP's reading through
//! S0/S9/S9+60 points in RAM, loaded from the EEPROM and all zero in an
//! emulator, which pins the bar at S9. While a source is live this model
//! writes those points for its own scale, raw = 8 (dBm + 140), so S0 =
//! -127 dBm, S9 = -73 dBm and S9+60 = -13 dBm, but only while they are
//! still zero, so a real radio's calibration wins; again every tick,
//! because an EEPROM reload (the service menu) can zero them. Where they
//! are is firmware-release data (0x203dee04 on v1.42; icom-emu's
//! fw_profile.c has all ten), so the constructor takes the address.
//!
//! Time is guest time throughout; icom-emu used host time for staleness,
//! and the hypervisor's guest clock is real time.

use crate::fpga::{Fpga, RF_BINS};
use crate::receive::Receive;
use parts::rflink::RfSink;
use core::fmt::Write;
use hv_core::mmio::GuestMem;
use rza1::fifo::Fifo;

/// The DSP model's side of the live receiver.
pub trait RfDsp {
    /// `pcm` samples at `rate` Hz, mono, for the speaker and the audio
    /// scope and decoders.
    fn rf_audio(&mut self, rate: u32, pcm: &[i16]);
    /// The S-meter's DSP reading, 8 x (dBm + 140) (0..1023 in range).
    fn rf_level(&mut self, raw: i32);
    /// Back to the synthetic sources.
    fn rf_off(&mut self);
}

pub const STALE_NS: u64 = 1_500_000_000;
pub const MAX_PAYLOAD: u32 = 64 * 1024 - 8;
const STATUS_NS: u64 = 1_000_000_000;
const SMETER_PER_DB: i64 = 8;
const SMETER_ZERO_DBM: i64 = -140;
const OUT_BYTES: usize = 2048;
const AUDIO_CHUNK: usize = 64;
const DSP_LINE: usize = 512;

/// A line being formatted, cut off rather than failing when too long.
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
struct Line {
    buf: [u8; DSP_LINE],
    len: usize,
}

impl Line {
    fn new() -> Line {
        Line { buf: [0; DSP_LINE], len: 0 }
    }
    fn bytes(&self) -> &[u8] {
        &self.buf[..self.len]
    }
}

impl Write for Line {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        let n = s.len().min(DSP_LINE - self.len);
        self.buf[self.len..self.len + n].copy_from_slice(&s.as_bytes()[..n]);
        self.len += n;
        Ok(())
    }
}

#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Rf {
    smeter_cal: Option<u32>,
    connected: bool,
    live: bool,
    last_ns: u64,
    status_ns: u64,
    last_sweeps: u64,

    // Parser.
    hdr: [u8; 8],
    hlen: usize,
    typ: u8,
    len: u32,
    pos: u32,
    small: [u8; 20],
    lo: Option<u8>,
    rate: u32,
    audio: [i16; AUDIO_CHUNK],
    alen: usize,
    bins: [i16; RF_BINS],
    nbins: usize,
    want_bins: usize,

    out: Fifo<OUT_BYTES>,
    dsp_line: Line,

    pub frames: u64,
    pub bad: u64,
    pub vfo_hz: i64,
    pub level_dbm10: i32,
}

fn f64_le(b: &[u8]) -> f64 {
    let mut a = [0; 8];
    a.copy_from_slice(&b[..8]);
    f64::from_le_bytes(a)
}

fn u32_le(b: &[u8]) -> u32 {
    u32::from_le_bytes([b[0], b[1], b[2], b[3]])
}

impl Rf {
    /// `smeter_cal`: where this firmware release keeps its S0/S9/S9+60
    /// points (three u16), or None to leave the S-meter alone.
    pub fn new(smeter_cal: Option<u32>) -> Rf {
        Rf {
            smeter_cal,
            connected: false,
            live: false,
            last_ns: 0,
            status_ns: 0,
            last_sweeps: 0,
            hdr: [0; 8],
            hlen: 0,
            typ: 0,
            len: 0,
            pos: 0,
            small: [0; 20],
            lo: None,
            rate: 0,
            audio: [0; AUDIO_CHUNK],
            alen: 0,
            bins: [0; RF_BINS],
            nbins: 0,
            want_bins: 0,
            out: Fifo::new(),
            dsp_line: Line::new(),
            frames: 0,
            bad: 0,
            vfo_hz: 0,
            level_dbm10: 0,
        }
    }

    pub fn is_live(&self) -> bool {
        self.live
    }

    /// The next byte for the source. Lines it does not read are lost when
    /// the buffer fills, as in icom-emu.
    pub fn out_take(&mut self) -> Option<u8> {
        self.out.pop()
    }

    fn send(&mut self, line: &[u8]) {
        if self.connected && OUT_BYTES - self.out.len() >= line.len() {
            for &b in line {
                self.out.push(b);
            }
        }
    }

    fn send_scope(&mut self, fpga: &Fpga) {
        let mut l = Line::new();
        let _ = writeln!(l, "scope r0={:02x} offset={} half={}", fpga.regs()[0], fpga.display_offset_hz(), fpga.half_span_hz());
        self.send(l.bytes());
    }

    /// A source connected: say what the radio is set to.
    pub fn connect(&mut self, fpga: &Fpga) {
        self.connected = true;
        self.hlen = 0;
        self.pos = 0;
        self.len = 0;
        self.dsp_line.len = 0;
        self.send_scope(fpga);
    }

    pub fn disconnect(&mut self, fpga: &mut Fpga, dsp: &mut dyn RfDsp) {
        self.connected = false;
        self.off(fpga, dsp);
    }

    fn off(&mut self, fpga: &mut Fpga, dsp: &mut dyn RfDsp) {
        self.live = false;
        Receive { fpga, dsp }.off();
    }

    fn go_live(&mut self, now: u64, mem: &mut dyn GuestMem) {
        self.last_ns = now;
        if !self.live {
            self.live = true;
            self.seed_smeter_cal(mem);
        }
    }

    /// The firmware's S0/S9/S9+60 points as it holds them now: its own
    /// from the EEPROM, or ours where it had none. The level goes through
    /// these on the IARU scale, so the meter reads the same S for the same
    /// dBm as the other radios; through the fixed 8 x (dBm + 140) alone it
    /// read 30 dB high on 1.42, whose own points are not the seeded ones.
    fn smeter_points(&self, mem: &mut dyn GuestMem) -> Option<[u16; 3]> {
        let mut b = [0u8; 6];
        mem.read(self.smeter_cal?, &mut b).ok()?;
        let p: [u16; 3] = core::array::from_fn(|i| u16::from_le_bytes([b[2 * i], b[2 * i + 1]]));
        (p[0] < p[1] && p[1] < p[2] && p[2] <= 1023).then_some(p)
    }

    fn seed_smeter_cal(&mut self, mem: &mut dyn GuestMem) {
        let Some(addr) = self.smeter_cal else { return };
        let mut cur = [0u8; 6];
        if mem.read(addr, &mut cur).is_err() || cur.iter().any(|&b| b != 0) {
            return;
        }
        let mut want = [0u8; 6];
        for (i, dbm) in [-127i64, -73, -13].into_iter().enumerate() {
            let raw = (SMETER_PER_DB * (dbm - SMETER_ZERO_DBM)) as u16;
            want[2 * i..2 * i + 2].copy_from_slice(&raw.to_le_bytes());
        }
        let _ = mem.write(addr, &want);
    }

    /// Bytes from the source, at guest time `now_ns`.
    pub fn feed(&mut self, now_ns: u64, data: &[u8], fpga: &mut Fpga, dsp: &mut dyn RfDsp, mem: &mut dyn GuestMem) {
        for &b in data {
            if self.hlen < 8 {
                self.hdr[self.hlen] = b;
                self.hlen += 1;
                if self.hlen == 8 {
                    self.start_frame();
                    if self.hlen == 8 && self.len == 0 {
                        self.end_frame(now_ns, fpga, dsp, mem);
                    }
                }
                continue;
            }
            self.payload_byte(b, fpga, dsp);
            self.pos += 1;
            if self.pos == self.len {
                self.end_frame(now_ns, fpga, dsp, mem);
            }
        }
    }

    fn start_frame(&mut self) {
        let n = u32_le(&self.hdr[4..]);
        if &self.hdr[..2] != b"RF" || n > MAX_PAYLOAD {
            // Out of step: slide on a byte.
            self.bad += 1;
            self.hdr.copy_within(1.., 0);
            self.hlen = 7;
            return;
        }
        self.typ = self.hdr[2];
        self.len = n;
        self.pos = 0;
        self.lo = None;
        self.alen = 0;
        self.nbins = 0;
        self.want_bins = 0;
    }

    fn payload_byte(&mut self, b: u8, fpga: &mut Fpga, dsp: &mut dyn RfDsp) {
        let p = self.pos as usize;
        match self.typ {
            b'A' if p >= 4 => {
                if p == 4 {
                    self.rate = u32_le(&self.small);
                }
                if let Some(lo) = self.lo.take() {
                    self.audio[self.alen] = i16::from_le_bytes([lo, b]);
                    self.alen += 1;
                    if self.alen == AUDIO_CHUNK {
                        Receive { fpga, dsp }.audio(self.rate, &self.audio);
                        self.alen = 0;
                    }
                } else {
                    self.lo = Some(b);
                }
            }
            b'S' if p >= 20 => {
                if p == 20 {
                    let n = u32_le(&self.small[16..]) as usize;
                    self.want_bins = n.min((self.len as usize - 20) / 2).min(RF_BINS);
                }
                if let Some(lo) = self.lo.take() {
                    if self.nbins < self.want_bins {
                        self.bins[self.nbins] = i16::from_le_bytes([lo, b]);
                        self.nbins += 1;
                    }
                } else {
                    self.lo = Some(b);
                }
            }
            _ if p < self.small.len() => self.small[p] = b,
            _ => {}
        }
    }

    fn end_frame(&mut self, now: u64, fpga: &mut Fpga, dsp: &mut dyn RfDsp, mem: &mut dyn GuestMem) {
        let n = self.len;
        self.frames += 1;
        self.hlen = 0;
        match self.typ {
            b'A' if n >= 4 => {
                if n == 4 {
                    self.rate = u32_le(&self.small);
                }
                if self.alen > 0 {
                    Receive { fpga, dsp }.audio(self.rate, &self.audio[..self.alen]);
                    self.alen = 0;
                }
                self.go_live(now, mem);
            }
            b'L' if n >= 4 => {
                self.level_dbm10 = u32_le(&self.small) as i32;
                self.go_live(now, mem);
                match self.smeter_points(mem) {
                    Some(points) => dsp.rf_level(parts::iq::s_meter_raw(self.level_dbm10, points).into()),
                    None => Receive { fpga, dsp }.level(self.level_dbm10),
                }
            }
            b'V' if n >= 8 => {
                let Some(hz) = parts::rflink::frequency_hz(f64_le(&self.small))
                    else { self.bad += 1; return; };
                self.vfo_hz = hz;
                Receive { fpga, dsp }.vfo(self.vfo_hz);
            }
            b'S' if n >= 20 => {
                let Some((start, bin)) = parts::rflink::spectrum_coordinates(f64_le(&self.small), f64_le(&self.small[8..]))
                    else { self.bad += 1; return; };
                Receive { fpga, dsp }.spectrum(now, start, bin, &self.bins[..self.nbins]);
                self.go_live(now, mem);
            }
            b'R' if n >= 8 => Receive { fpga, dsp }.reference((f64_le(&self.small) * 10.0) as i32),
            b'O' => {
                if self.live {
                    self.off(fpga, dsp);
                }
            }
            // A short frame of a known type is ignored, as in icom-emu.
            b'A' | b'L' | b'V' | b'S' | b'R' => {}
            _ => self.bad += 1,
        }
    }

    /// Housekeeping, every 100 ms or so (icom-emu's tick): staleness, the
    /// S-meter calibration, and the lines to the source. `listening`: is
    /// anyone hearing the speaker; `dsp_desc`: the DSP's receive settings
    /// as `key=value ...` (icom-emu's fake_dsp_describe).
    pub fn tick(&mut self, now_ns: u64, fpga: &mut Fpga, dsp: &mut dyn RfDsp, mem: &mut dyn GuestMem, listening: bool, dsp_desc: &str) {
        if self.live && now_ns.saturating_sub(self.last_ns) > STALE_NS {
            self.off(fpga, dsp);
        }
        if self.live {
            self.seed_smeter_cal(mem);
        }
        if fpga.take_regs_changed() {
            self.send_scope(fpga);
        }
        // An empty description says nothing: the bridge treats any "dsp"
        // line as the radio's settings and stops applying its own defaults
        // per mode, so a blank one would leave it with neither.
        if self.connected && !dsp_desc.is_empty() {
            let mut l = Line::new();
            let _ = write!(l, "dsp {dsp_desc}");
            if l.bytes() != self.dsp_line.bytes() {
                self.dsp_line.buf[..l.len].copy_from_slice(l.bytes());
                self.dsp_line.len = l.len;
                let _ = l.write_str("\n");
                self.send(l.bytes());
            }
        }
        if now_ns.saturating_sub(self.status_ns) >= STATUS_NS {
            let mut l = Line::new();
            let _ = writeln!(l, "status listening={} scope={}", listening as u8, fpga.served - self.last_sweeps);
            self.last_sweeps = fpga.served;
            self.status_ns = now_ns;
            self.send(l.bytes());
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::fpga::FpgaConfig;
    use hv_core::mmio::testkit::Ram;

    #[derive(Default)]
    struct Dsp {
        audio: Vec<i16>,
        rate: u32,
        level: Option<i32>,
        offs: u32,
    }
    impl RfDsp for Dsp {
        fn rf_audio(&mut self, rate: u32, pcm: &[i16]) {
            self.rate = rate;
            self.audio.extend_from_slice(pcm);
        }
        fn rf_level(&mut self, raw: i32) {
            self.level = Some(raw);
        }
        fn rf_off(&mut self) {
            self.offs += 1;
        }
    }

    fn frame(t: u8, payload: &[u8]) -> Vec<u8> {
        let mut v = vec![b'R', b'F', t, 0];
        v.extend((payload.len() as u32).to_le_bytes());
        v.extend(payload);
        v
    }

    const CAL: u32 = 0x203d_ee04;

    struct Rig {
        rf: Rf,
        fpga: Fpga,
        dsp: Dsp,
        ram: Ram,
    }
    impl Rig {
        fn new() -> Rig {
            Rig { rf: Rf::new(Some(CAL)), fpga: Fpga::new(FpgaConfig::default()), dsp: Dsp::default(), ram: Ram::new(0x203d_0000, 0x10000) }
        }
        fn feed(&mut self, now: u64, bytes: &[u8]) {
            self.rf.feed(now, bytes, &mut self.fpga, &mut self.dsp, &mut self.ram);
        }
        fn tick(&mut self, now: u64, desc: &str) {
            self.rf.tick(now, &mut self.fpga, &mut self.dsp, &mut self.ram, true, desc);
        }
        fn out(&mut self) -> String {
            String::from_utf8(core::iter::from_fn(|| self.rf.out_take()).collect()).unwrap()
        }
    }

    #[test]
    fn audio_level_and_smeter_seed() {
        let mut g = Rig::new();
        let mut a = 12_000u32.to_le_bytes().to_vec();
        for s in 0..200i16 {
            a.extend((s - 100).to_le_bytes());
        }
        let bytes = frame(b'A', &a);
        // In awkward pieces, as a socket delivers them.
        for chunk in bytes.chunks(7) {
            g.feed(0, chunk);
        }
        assert_eq!(g.dsp.rate, 12_000);
        assert_eq!(g.dsp.audio, (0..200).map(|s| s - 100).collect::<Vec<i16>>());
        assert!(g.rf.is_live());
        let cal = &g.ram.bytes[0xee04..0xee0a];
        assert_eq!(cal, [104, 0, 0x18, 2, 0xf8, 3], "S0 104, S9 536, S9+60 1016");
        g.feed(0, &frame(b'L', &(-730i32).to_le_bytes()));
        assert_eq!(g.dsp.level, Some(536), "S9");
    }

    #[test]
    fn a_real_calibration_is_left_alone() {
        let mut g = Rig::new();
        g.ram.bytes[0xee04] = 0x55;
        g.feed(0, &frame(b'L', &(-1000i32).to_le_bytes()));
        assert_eq!(&g.ram.bytes[0xee04..0xee0a], [0x55, 0, 0, 0, 0, 0]);
    }

    /// A release's own points (S0 60, S9 222, S9+60 780) are where the
    /// level lands: S9 at -73 dBm and S9+60 at -13, whatever the points.
    #[test]
    fn the_level_goes_through_the_firmwares_own_points() {
        let mut g = Rig::new();
        g.ram.bytes[0xee04..0xee0a].copy_from_slice(&[60, 0, 222, 0, 0x0c, 3]);
        g.feed(0, &frame(b'L', &(-730i32).to_le_bytes()));
        assert_eq!(g.dsp.level, Some(222));
        g.feed(0, &frame(b'L', &(-130i32).to_le_bytes()));
        assert_eq!(g.dsp.level, Some(780));
        g.feed(0, &frame(b'L', &(-1270i32).to_le_bytes()));
        assert_eq!(g.dsp.level, Some(60));
    }

    #[test]
    fn spectrum_and_vfo_reach_the_scope_and_go_stale() {
        let mut g = Rig::new();
        g.fpga.begin();
        for b in [0u8, 0x02, 0x00, 0x05, 0xdc, 0x01, 0xf4, 0x20] {
            g.fpga.xfer(0, b);
        }
        g.fpga.begin();
        g.feed(0, &frame(b'V', &14_100_000f64.to_le_bytes()));
        let mut s = 14_050_000f64.to_le_bytes().to_vec();
        s.extend(100f64.to_le_bytes());
        s.extend(1001u32.to_le_bytes());
        for _ in 0..1001 {
            s.extend((-1000i16).to_le_bytes());
        }
        // A stray byte first: the parser must find its feet.
        let mut bytes = vec![0x00];
        bytes.extend(frame(b'S', &s));
        g.feed(10, &bytes);
        assert_eq!(g.rf.bad, 1);
        let read = |f: &mut Fpga, now| {
            f.begin();
            f.xfer(now, 0x90);
            f.xfer(now, 0);
            f.xfer(now, 0)
        };
        assert_eq!(read(&mut g.fpga, 20), 80, "-100 dBm over a -120 dBm floor");
        g.tick(STALE_NS + 11, "");
        assert!(!g.rf.is_live());
        assert_eq!(g.dsp.offs, 1);
        assert!((55..=65).contains(&read(&mut g.fpga, 1_000_000_000)), "synthetic again");
    }

    #[test]
    fn lines_back_to_the_source() {
        let mut g = Rig::new();
        g.rf.connect(&g.fpga);
        assert_eq!(g.out(), "scope r0=00 offset=0 half=0\n");
        g.tick(1_000_000_000, "mode=USB lo=300 hi=2700");
        assert_eq!(g.out(), "dsp mode=USB lo=300 hi=2700\nstatus listening=1 scope=0\n");
        g.tick(1_100_000_000, "mode=USB lo=300 hi=2700");
        assert_eq!(g.out(), "", "nothing changed");
        g.fpga.begin();
        for b in [4u8, 0x00, 0x64] {
            g.fpga.xfer(0, b);
        }
        g.fpga.begin();
        g.tick(1_200_000_000, "mode=CW lo=300 hi=800");
        assert_eq!(g.out(), "scope r0=00 offset=0 half=5000\ndsp mode=CW lo=300 hi=800\n");
        g.feed(0, &frame(b'O', &[]));
        assert_eq!(g.rf.frames, 1);
    }

    #[test]
    fn no_description_no_dsp_line() {
        let mut g = Rig::new();
        g.rf.connect(&g.fpga);
        g.out();
        g.tick(1_000_000_000, "");
        assert_eq!(g.out(), "status listening=1 scope=0\n");
    }
}
