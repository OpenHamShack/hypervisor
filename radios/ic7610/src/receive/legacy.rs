//! CS2 spectrum producer for the future SUB guest, from the supplied
//! ref/display-seeding-fixture.md contract. No firmware or graphics bytes.
use parts::{
    iq::{Adapter, Calibration, ScopeRow},
    rflink::RfSink,
};
pub const CALIBRATION: Calibration = Calibration::RELATIVE;
pub const BINS: usize = 689;
pub const MAILBOX_BYTES: usize = 0x10000;

/// The board's speaker destination, shared by native 48 kHz speaker PCM and
/// the SDR chain's 24 kHz output. No RF source or firmware AF/gate is invented.
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Speaker {
    #[cfg_attr(feature = "snapshot", snapshot(binding))]
    sink: Option<&'static dyn hv_core::pcm::PcmSink>,
    #[cfg(feature = "pchost")]
    #[cfg_attr(feature = "snapshot", snapshot(binding))]
    owned_sink: Option<std::sync::Arc<dyn hv_core::pcm::PcmSink + Send>>,
    previous: i16,
    rate: u32,
}
impl Speaker {
    pub const fn new() -> Self {
        Self {
            sink: None,
            #[cfg(feature = "pchost")]
            owned_sink: None,
            previous: 0,
            rate: 0,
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
    pub fn set_sink(&mut self, sink: &'static dyn hv_core::pcm::PcmSink) {
        self.sink = Some(sink);
    }
    pub fn listening(&self) -> bool {
        self.has_speaker()
    }
    /// Already mixed, gated and gained by the caller; mono signed 48 kHz.
    pub fn pcm(&mut self, pcm: &[i16]) {
        #[cfg(feature = "pchost")]
        if let Some(sink) = &self.owned_sink { sink.push(pcm); }
        if let Some(sink) = self.sink {
            sink.push(pcm);
        }
    }
}
impl Default for Speaker {
    fn default() -> Self {
        Self::new()
    }
}
impl RfSink for Speaker {
    fn audio(&mut self, rate: u32, pcm: &[i16]) {
        if rate != self.rate {
            self.previous = 0;
            self.rate = rate;
        }
        match rate {
            48_000 => self.pcm(pcm),
            24_000 => {
                // Streaming 2x linear interpolation, continuous across chunks.
                let mut out = [0; 128];
                for chunk in pcm.chunks(64) {
                    for (n, &sample) in chunk.iter().enumerate() {
                        out[2 * n] = ((self.previous as i32 + sample as i32) / 2) as i16;
                        out[2 * n + 1] = sample;
                        self.previous = sample;
                    }
                    self.pcm(&out[..chunk.len() * 2]);
                }
            }
            _ => {} // Only the chain's rate and negotiated native rate exist.
        }
    }
    fn off(&mut self) {
        self.previous = 0;
        self.rate = 0;
    }
}

/// Metadata contains only established fields. Other bytes are caller-owned
/// protocol values, not guesses at span/FIX presets.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Metadata {
    pub rx1: [u8; 8],
    pub rx2: [u8; 8],
    /// Only the byte at +0x37b is established here; preserve later bytes.
    pub global: u8,
}
impl Default for Metadata {
    fn default() -> Self {
        Self {
            rx1: [1, 0, 1, 0, 0, 0, 0, 0],
            rx2: [0; 8],
            global: 0,
        }
    }
}

/// Call on the owning core with exclusive mailbox access. For shared
/// guest memory, the future stage-2 owner must provide coherent mappings
/// and consumer acknowledgment before handing this slice to the producer.
pub struct Receive<'a> {
    pub mailbox: &'a mut [u8; MAILBOX_BYTES],
    pub metadata: Metadata,
    /// Future SSIF path, or a host capture now; never silently lose audio.
    pub audio: &'a mut dyn RfSink,
}
impl Receive<'_> {
    pub fn write_row(&mut self, bins: &[u8; BINS]) {
        self.mailbox[0xb8] = 0;
        self.mailbox[0xb9] = 0;
        self.mailbox[0xba..0xba + BINS].copy_from_slice(bins);
        self.mailbox[0x36b..0x373].copy_from_slice(&self.metadata.rx1);
        self.mailbox[0x373..0x37b].copy_from_slice(&self.metadata.rx2);
        self.mailbox[0x37b] = self.metadata.global;
        self.mailbox[0x1882] = 0;
        core::sync::atomic::fence(core::sync::atomic::Ordering::Release);
        self.mailbox[0xb9] = 1;
        self.mailbox[0xb8] = 1;
    }
}
impl RfSink for Receive<'_> {
    fn audio(&mut self, rate: u32, pcm: &[i16]) {
        self.audio.audio(rate, pcm);
    }
    fn level(&mut self, dbm10: i32) {
        self.audio.level(dbm10);
    }
    fn off(&mut self) {
        self.audio.off();
    }
}
impl Adapter for Receive<'_> {
    fn calibration(&self) -> Calibration {
        CALIBRATION
    }
    fn scope_row(&mut self, _: u64, row: &ScopeRow<'_>) {
        assert_eq!(row.magnitudes.len(), BINS, "use Chain<F, 689>");
        self.metadata.rx1[2] = u8::from(row.in_range);
        self.write_row(row.magnitudes.try_into().unwrap());
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use parts::iq::{Chain, Mode, ScopeConfig, Tuning};
    #[derive(Default)]
    struct Audio {
        count: usize,
    }
    impl RfSink for Audio {
        fn audio(&mut self, _: u32, pcm: &[i16]) {
            self.count += pcm.len();
        }
        fn off(&mut self) {}
    }
    #[test]
    fn speaker_interpolation_keeps_chunk_boundaries_and_resets_on_off() {
        let ring = std::boxed::Box::leak(std::boxed::Box::new(hv_core::pcm::Ring::<32>::new()));
        let mut speaker = Speaker::new();
        speaker.set_sink(ring);
        speaker.audio(24_000, &[100, 300]);
        speaker.audio(24_000, &[-100]);
        speaker.off();
        speaker.audio(24_000, &[200]);
        speaker.audio(48_000, &[12, -34]);
        let mut actual = [0; 10];
        assert_eq!(ring.pop(&mut actual), 10);
        assert_eq!(actual, [50, 100, 200, 300, 100, -100, 100, 200, 12, -34]);
    }
    #[test]
    fn exact_cs2_bytes_and_only_those_bytes_change() {
        let mut mailbox = [0xa5; MAILBOX_BYTES];
        let row = core::array::from_fn(|n| (n * 17) as u8);
        let metadata = Metadata {
            rx1: [1, 2, 1, 4, 5, 6, 7, 8],
            rx2: [9, 10, 11, 12, 13, 14, 15, 16],
            global: 17,
        };
        Receive {
            mailbox: &mut mailbox,
            metadata,
            audio: &mut Audio::default(),
        }
        .write_row(&row);
        let mut expected = [0xa5; MAILBOX_BYTES];
        expected[0xba..0x36b].copy_from_slice(&row);
        expected[0x36b..0x373].copy_from_slice(&metadata.rx1);
        expected[0x373..0x37b].copy_from_slice(&metadata.rx2);
        expected[0x37b] = metadata.global;
        expected[0x1882] = 0;
        expected[0xb8] = 1;
        expected[0xb9] = 1;
        assert_eq!(mailbox, expected);
    }
    #[test]
    fn shared_chain_feeds_689_bins_and_audio_without_a_stage2_guest() {
        let mut mailbox = [0; MAILBOX_BYTES];
        let mut audio = Audio::default();
        let mut c = Chain::<2048, BINS>::new(192_000, 14_100_000);
        c.configure(Tuning {
            hz: 14_100_000,
            mode: Mode::Usb,
            scope: ScopeConfig::new(14_100_000, 5000),
        });
        let mut a = Receive {
            mailbox: &mut mailbox,
            metadata: Metadata::default(),
            audio: &mut audio,
        };
        for n in 0..7680 {
            let phase = 2.0 * std::f64::consts::PI * 1500.0 * n as f64 / 192_000.0;
            c.receive(
                [(phase.cos() * 8000.0) as i32, (phase.sin() * 8000.0) as i32],
                &mut a,
            );
        }
        c.finish(&mut a);
        assert_eq!(&mailbox[0xb8..0xba], &[1, 1]);
        assert_eq!(&mailbox[0x36b..0x373], &[1, 0, 1, 0, 0, 0, 0, 0]);
        assert_eq!(mailbox[0x1882], 0);
        assert!(mailbox[0xba..0x36b].iter().any(|&v| v > 128));
        assert_eq!(audio.count, 960);
    }
}
