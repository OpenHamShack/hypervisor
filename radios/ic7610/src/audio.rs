//! Receive audio at the modeled RF/DSP boundary. The firmware's five RX
//! SSIF links advance independently; a duplicated link never consumes another
//! link's samples. 96 kHz wire frames, upper PCM16, two slots; inferred M4
//! routing: MAIN left, SUB right. TX is counted and discarded.
use hv_core::pcm::PcmSink;
use rza1::ssif::SsifPeer;
const N: usize = 8192;
/// How far behind the newest sample an SSIF link reads once it has had
/// to step (see `rx_word`): about 43 ms at 48 kHz, half the ring.
const LAG: u64 = N as u64 / 2;

/// Last complete 256-sample RMS window in signed PCM16/Q15 units.
/// Counts are cumulative; bounded windows cannot overflow on a long Pi run.
#[derive(Clone, Copy, Debug, Default)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Signal {
    pub samples: u64,
    pub rms: u32,
    sum: u64,
    count: u16,
}
impl Signal {
    pub const fn new() -> Self { Self { samples: 0, rms: 0, sum: 0, count: 0 } }
    pub fn power(&mut self, power: u64) {
        self.samples += 1;
        self.sum += power;
        self.count += 1;
        if self.count == 256 {
            self.rms = sqrt(self.sum / 256);
            self.sum = 0;
            self.count = 0;
        }
    }
    fn pcm(&mut self, v: i16) { self.power((i64::from(v) * i64::from(v)) as u64); }
}
fn sqrt(n: u64) -> u32 {
    if n == 0 { return 0; }
    let mut x = 1u64 << (64 - n.leading_zeros()).div_ceil(2);
    loop {
        let y = (x + n / x) / 2;
        if y >= x { return x as u32; }
        x = y;
    }
}


#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 2))]
pub struct Audio {
    data: [[i16; N]; 2],
    head: [u64; 2],
    phase: [u64; 2],
    wire: [u64; 6],
    hold: [[i16; 2]; 6],
    #[cfg_attr(feature = "snapshot", snapshot(binding))]
    sink: Option<&'static dyn PcmSink>,
    #[cfg(feature = "pchost")]
    #[cfg_attr(feature = "snapshot", snapshot(binding))]
    owned_sink: Option<std::sync::Arc<dyn hv_core::pcm::PcmSink + Send>>,
    #[cfg_attr(feature = "snapshot", snapshot(binding))]
    usb_sink: Option<&'static dyn PcmSink>,
    usb: crate::settings::UsbAf,
    usb_mixed: u64,
    pub usb_samples: u64,
    pub usb_dropped: u64,
    envelope: [u64; 2],
    pub demod: [Signal; 2],
    pub agc: [Signal; 2],
    pub speaker_signal: Signal,
    pub selected: usize,
    gains: [u8; 2],
    available: [bool; 2],
    mixed: u64,
    pub samples: u64,
    pub dropped: u64,
    pub underruns: u64,
    pub tx_words: u64,
    pub rx_words: [u64; 6],
}
impl Audio {
    pub const fn new() -> Self {
        Self {
            data: [[0; N]; 2],
            head: [0; 2],
            phase: [0; 2],
            wire: [0; 6],
            hold: [[0; 2]; 6],
            sink: None,
            #[cfg(feature = "pchost")]
            owned_sink: None,
            usb_sink: None,
            usb: crate::settings::UsbAf { level: 0, split: false, open: [false; 2] },
            usb_mixed: 0,
            usb_samples: 0,
            usb_dropped: 0,
            envelope: [0; 2],
            demod: [Signal::new(); 2],
            agc: [Signal::new(); 2],
            speaker_signal: Signal::new(),
            selected: 0,
            gains: [0; 2],
            available: [true; 2],
            mixed: 0,
            samples: 0,
            dropped: 0,
            underruns: 0,
            tx_words: 0,
            rx_words: [0; 6],
        }
    }
    #[cfg(feature = "pchost")]
    pub fn set_host_speaker(&mut self, sink: std::sync::Arc<dyn hv_core::pcm::PcmSink + Send>) {
        self.owned_sink = Some(sink);
    }
    fn has_speaker(&self) -> bool {
        #[cfg(feature = "pchost")]
        if self.owned_sink.is_some() { return true; }
        self.sink.is_some()
    }
    pub fn set_speaker(&mut self, sink: &'static dyn PcmSink) {
        self.sink = Some(sink);
    }
    pub fn listening(&self) -> bool {
        self.usb_sink.is_some() || (self.has_speaker() && self.gains.iter().any(|&gain| gain != 0))
    }
    pub fn set_usb_af(&mut self, sink: &'static dyn PcmSink) { self.usb_sink = Some(sink); }
    pub fn usb_controls(&mut self, controls: crate::settings::UsbAf) {
        if self.usb != controls {
            self.usb_mixed = self.head[0].max(self.head[1]);
            self.usb = controls;
        }
    }
    /// Receive-only behavioral DSP gain, before the firmware's AF control.
    /// Peak attack and 250 ms release; target 12000 peak, at most 500x gain.
    /// The shared demodulator emits source-relative PCM without AGC. A weak
    /// Kiwi signal otherwise quantizes to silence at low accepted AF values.
    /// This is not a claim to reproduce the external Icom DSP's gain law.
    pub fn feed_demod(&mut self, rx: usize, rate: u32, pcm: &[i16]) {
        if !(8_000..=200_000).contains(&rate) { return; }
        for block in pcm.chunks(64) {
            let mut out = [0; 64];
            for (&v, dst) in block.iter().zip(out.iter_mut()) {
                self.demod[rx].pcm(v);
                let peak = u64::from(i32::from(v).unsigned_abs()) << 16;
                let envelope = &mut self.envelope[rx];
                *envelope = peak.max(*envelope - *envelope / u64::from(rate / 4));
                let denominator = (*envelope >> 16).max(24) as i64;
                *dst = (i64::from(v) * 12000 / denominator).clamp(-32768, 32767) as i16;
                self.agc[rx].pcm(*dst);
            }
            self.feed(rx, rate, &out[..block.len()]);
        }
    }
    pub fn feed(&mut self, rx: usize, rate: u32, pcm: &[i16]) {
        if !(8_000..=200_000).contains(&rate) {
            return;
        }
        for &v in pcm {
            self.phase[rx] += 48_000;
            while self.phase[rx] >= rate as u64 {
                self.phase[rx] -= rate as u64;
                self.data[rx][self.head[rx] as usize & (N - 1)] = v;
                self.head[rx] += 1;
            }
        }
        self.mix();
        self.mix_usb();
    }
    /// Independent firmware AF controls; use linear relative gain here.
    /// The physical codec's knob taper is not modeled.
    pub fn controls(&mut self, selected: usize, dual: bool, af: [u8; 2]) {
        self.selected = selected.min(1);
        let gains = core::array::from_fn(|rx| {
            if dual || rx == self.selected {
                af[rx]
            } else {
                0
            }
        });
        if self.gains != gains {
            // A control change must not replay queued samples.
            self.mixed = self.head[0].max(self.head[1]);
            self.gains = gains;
        }
    }
    pub fn off_rx(&mut self, rx: usize) {
        self.envelope[rx] = 0;
        self.data[rx] = [0; N];
        self.phase[rx] = 0;
        self.head[rx] = self.mixed.max(self.usb_mixed);
        self.available[rx] = false;
        for hold in &mut self.hold {
            hold[rx] = 0;
        }
    }
    pub fn start_rx(&mut self, rx: usize) {
        if !self.available[rx] {
            self.head[rx] = self.mixed.max(self.usb_mixed);
            self.available[rx] = true;
        }
    }
    fn mix(&mut self) {
        let mut end = u64::MAX;
        for rx in 0..2 {
            if self.available[rx] && self.gains[rx] != 0 {
                end = end.min(self.head[rx]);
            }
        }
        if end == u64::MAX {
            end = self.head[0].max(self.head[1]);
        }
        let oldest = self.head[0].max(self.head[1]).saturating_sub(N as u64);
        if self.mixed < oldest {
            self.dropped += oldest - self.mixed;
            self.mixed = oldest;
        }
        let mut out = [0i16; 64];
        while self.mixed < end {
            let n = (end - self.mixed).min(out.len() as u64) as usize;
            for v in &mut out[..n] {
                let mut sum = 0i32;
                for rx in 0..2 {
                    if self.available[rx] {
                        sum += self.data[rx][self.mixed as usize & (N - 1)] as i32
                            * self.gains[rx] as i32
                            / 255;
                    }
                }
                *v = sum.clamp(i16::MIN as i32, i16::MAX as i32) as i16;
                self.mixed += 1;
            }
            self.speaker(&out[..n]);
        }
    }
    fn speaker(&mut self, pcm: &[i16]) {
        if self.has_speaker() {
            for &v in pcm { self.speaker_signal.pcm(v); }
            self.samples += pcm.len() as u64;
        }
        #[cfg(feature = "pchost")]
        if let Some(sink) = &self.owned_sink { sink.push(pcm); }
        if let Some(sink) = self.sink {
            self.dropped += (pcm.len() - sink.push(pcm).min(pcm.len())) as u64;
        }
    }
    fn mix_usb(&mut self) {
        let Some(sink) = self.usb_sink else { return; };
        let mut end = u64::MAX;
        for rx in 0..if self.usb.split { 2 } else { 1 } {
            if self.available[rx] { end = end.min(self.head[rx]); }
        }
        if end == u64::MAX { return; }
        let oldest = self.head[0].max(self.head[1]).saturating_sub(N as u64);
        if self.usb_mixed < oldest {
            self.usb_dropped += (oldest - self.usb_mixed) * 2;
            self.usb_mixed = oldest;
        }
        let mut out = [0; 128];
        while self.usb_mixed < end {
            let n = (end - self.usb_mixed).min(64) as usize;
            for pair in out[..2*n].chunks_exact_mut(2) {
                for (ch, v) in pair.iter_mut().enumerate() {
                    let rx = if self.usb.split { ch } else { 0 };
                    *v = if self.available[rx] && self.usb.open[rx] {
                        (i32::from(self.data[rx][self.usb_mixed as usize & (N-1)])
                            * i32::from(self.usb.level) / 255) as i16
                    } else { 0 };
                }
                self.usb_mixed += 1;
            }
            self.usb_samples += (2*n) as u64;
            self.usb_dropped += (2*n - sink.push(&out[..2*n]).min(2*n)) as u64;
        }
    }
    pub fn off(&mut self) {
        self.data = [[0; N]; 2];
        self.head = [0; 2];
        self.phase = [0; 2];
        self.wire = [0; 6];
        self.hold = [[0; 2]; 6];
        self.envelope = [0; 2];
        self.mixed = 0;
        self.usb_mixed = 0;
        self.available = [true; 2];
    }
}
impl Default for Audio {
    fn default() -> Self {
        Self::new()
    }
}
impl SsifPeer for Audio {
    fn rx_word(&mut self, ch: usize, slot: u32) -> u32 {
        if ![0, 1, 3, 4, 5].contains(&ch) {
            return 0;
        }
        self.rx_words[ch] += 1;
        if slot == 0 {
            let mut frame = self.wire[ch] / 2; // 96 kHz -> 48 kHz
            let newest = self.head[0].max(self.head[1]);
            // The wire is clocked from power-on and the receiver feeds
            // only once one is connected, so a link starts far ahead of
            // the first sample. Ahead, it once stayed ahead for good: every
            // word an underrun, so everything the firmware takes from
            // SSIF (the LAN's receive audio, the recorder) was silence
            // while the speaker, mixed here directly, played. A link that
            // catches up with the newest sample, or falls a whole ring
            // behind, steps to LAG behind it instead; LAG covers the
            // bursts the receiver delivers in, so it then stays there.
            if (newest > 0 && frame >= newest) || newest.saturating_sub(frame) > N as u64 {
                frame = newest.saturating_sub(LAG);
                self.wire[ch] = frame * 2;
            }
            for rx in 0..2 {
                self.hold[ch][rx] = if frame < self.head[rx] && self.head[rx] - frame <= N as u64 {
                    self.data[rx][frame as usize & (N - 1)]
                } else {
                    self.underruns += 1;
                    0
                };
            }
        }
        let v = self.hold[ch][slot.min(1) as usize];
        if slot == 1 {
            self.wire[ch] += 1;
        }
        (v as i32 as u32) << 16
    }
    fn tx_word(&mut self, _: usize, _: u32, _: u32) {
        self.tx_words += 1;
    }
}
