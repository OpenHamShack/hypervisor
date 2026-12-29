//! 48 kHz DSP-side SSIF audio and the receive-only speaker mix.
//! See notes/ic705.md, "Receive from the SDR chain" for bus evidence and
//! the explicitly estimated AF gain law. No firmware or DSP code here.
use crate::{ifdsp::IfDsp, receive::Scope};
use hv_core::pcm::PcmSink;
use parts::audio::{Ramp, Reader, RfIn, Speaker, af_gain_q16};
use rza1::ssif::SsifPeer;

pub const RATE: u32 = 48_000;
// Host-output batching only, using the existing 36-frame CPU audio quantum.
// This does not model a SHARC SPORT interrupt or its DMA transfer count.
const OUTPUT_FRAMES: usize = 36;
const OUTPUT_NS: u64 = OUTPUT_FRAMES as u64 * 1_000_000_000 / RATE as u64;

#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Audio {
    rf: RfIn,
    readers: [Reader; 3],
    codec_reader: Reader,
    next_output_ns: Option<u64>,
    speaker: Speaker,
    envelope: Ramp,
    gain: i32,
    open: bool,
    pub scope: Scope,
    pub rx_words: [u64; 6],
    pub tx_words: [u64; 6],
}
impl Default for Audio {
    fn default() -> Self {
        Self::new()
    }
}
impl Audio {
    pub fn new() -> Self {
        Self {
            rf: RfIn::new(RATE),
            readers: [Reader::default(); 3],
            codec_reader: Reader::default(),
            next_output_ns: None,
            speaker: Speaker::new(),
            envelope: Ramp::default(),
            gain: 0,
            open: false,
            scope: Scope::new(),
            rx_words: [0; 6],
            tx_words: [0; 6],
        }
    }
    pub fn controls(&mut self, dsp: &IfDsp) {
        // AF's low byte is an index, not a measured multiplier. This is
        // the same declared squared estimate used by the other radios.
        self.gain = af_gain_q16(dsp.af_word as u8);
        self.open = dsp.rx_word & (1 << 11) != 0 && dsp.state_word & (1 << 23) == 0;
        self.scope.configure(dsp);
    }
    pub fn set_speaker(&mut self, sink: &'static dyn PcmSink) {
        self.speaker.set_sink(sink);
    }
    #[cfg(feature = "pchost")]
    pub fn set_host_speaker(&mut self, sink: std::sync::Arc<dyn PcmSink + Send>) {
        self.speaker.set_owned_sink(sink);
    }
    pub fn set_stream(&mut self, sink: &'static dyn PcmSink) {
        self.speaker.set_stream(sink, 1);
    }
    pub fn listening(&self) -> bool {
        self.speaker.listening()
    }
    pub fn speaker(&self) -> (u64, i32) {
        (self.speaker.samples, self.speaker.peak)
    }
    pub fn next_event_ns(&self) -> Option<u64> {
        self.next_output_ns
    }
    /// Advance the codec-side receive output on guest time, independently
    /// of CPU SSIF reads. The board supplies the DSP's boot/reset state.
    /// SPORT-to-codec pin routing and the DSP's internal block size remain
    /// unresolved; this is the existing 48 kHz host PCM boundary.
    pub fn step(&mut self, now_ns: u64, running: bool) {
        if !running || !self.speaker.listening() {
            self.next_output_ns = None;
            self.codec_reader = Reader::default();
            self.envelope = Ramp::default();
            return;
        }
        let mut next = self.next_output_ns.unwrap_or(now_ns + OUTPUT_NS);
        while next <= now_ns {
            self.rf.steer(&mut self.codec_reader, OUTPUT_FRAMES as u64);
            for _ in 0..OUTPUT_FRAMES {
                let x = if self.rf.live() {
                    self.rf.sample(&mut self.codec_reader)
                } else {
                    0
                };
                let env = self.envelope.step(self.open, RATE);
                let y = ((((x as i64 * self.gain as i64) >> 16) * env as i64) >> 16) as i32;
                // Speaker's shared interface consumes 96 kHz pairs.
                self.speaker.frame(y);
                self.speaker.frame(y);
            }
            self.speaker.flush();
            next += OUTPUT_NS;
        }
        self.next_output_ns = Some(next);
    }
    pub fn live(&self) -> bool {
        self.rf.live()
    }
    pub fn feed(&mut self, rate: u32, pcm: &[i16]) {
        if self.rf.push(rate, pcm) {
            self.readers = [Reader::default(); 3];
            self.codec_reader = Reader::default();
        }
    }
    pub fn off(&mut self) {
        self.rf.off();
        self.scope.off();
    }
}
impl SsifPeer for Audio {
    fn rx_word(&mut self, ch: usize, slot: u32) -> u32 {
        let mut out = [0];
        self.rx_block(ch, slot, 2, &mut out);
        out[0]
    }
    fn tx_word(&mut self, ch: usize, _: u32, _: u32) {
        if ch < 6 {
            self.tx_words[ch] += 1;
        }
    }
    fn rx_block(&mut self, ch: usize, slot: u32, slots: u32, out: &mut [u32]) {
        let Some(gi) = (match ch {
            0 => Some(0),
            3 => Some(1),
            5 => Some(2),
            _ => None,
        }) else {
            out.fill(0);
            return;
        };
        self.rx_words[ch] += out.len() as u64;
        self.rf.steer(
            &mut self.readers[gi],
            (out.len() as u64).div_ceil(slots.max(1) as u64) + 1,
        );
        let mut k = slot;
        for word in out {
            *word = if ch == 3 && k == 1 {
                self.scope.word()
            } else if k == 0 {
                let x = if self.rf.live() {
                    self.rf.sample(&mut self.readers[gi])
                } else {
                    0
                };
                (x as u32) << 8 // signed 24-bit audio left justified in a 32-bit slot
            } else {
                0
            };
            k = if k + 1 >= slots { 0 } else { k + 1 };
        }
    }
}
