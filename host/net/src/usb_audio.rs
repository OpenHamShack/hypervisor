//! Independent 48 kHz USB output: mono speaker PCM, or IC-7610 stereo USB AF.
//! The producer never waits for USB. HDMI and USB have independent rings.
use core::sync::atomic::{AtomicBool, AtomicU32, Ordering::Relaxed};
use hv_core::pcm::{PcmSink, Ring};

pub static SPEAKER: Ring<4096> = Ring::new();
pub static CODEC: Ring<8192> = Ring::new();
/// Set on core 0 before attaching the IC-7610 producer; retained over replug.
pub static STEREO: AtomicBool = AtomicBool::new(false);

/// Interleaved stereo, with the same host output enable/volume as Fanout.
/// Every push/pop is even sized, so full-ring rejection preserves L/R phase.
pub struct CodecSink;
impl PcmSink for CodecSink {
    fn push(&self, samples: &[i16]) -> usize {
        assert!(samples.len().is_multiple_of(2));
        let (enabled, _) = crate::settings::audio(1);
        let (_, volume) = crate::settings::audio(0);
        if !enabled { return samples.len(); }
        let mut accepted = 0;
        for chunk in samples.chunks(256) {
            let mut scaled = [0; 256];
            crate::settings::scale_pcm(chunk, &mut scaled, volume);
            accepted += CODEC.push(&scaled[..chunk.len()]);
        }
        accepted
    }
}

/// Consumer-owned startup reserve. Keep USB frame pacing running with
/// silence until half the ring is available, then consume every sample in
/// order. In particular, never trim a live ring down to 20 ms: the initial
/// USB queue alone can request 24 ms, and bursty DSP input needs the spare
/// samples between producer calls. Release/acquire ownership stays in Ring.
pub(crate) struct Source {
    primed: bool,
}
impl Source {
    pub const fn new() -> Self {
        Self { primed: false }
    }

    /// Only the USB consumer discards, while detached/probing/restarting.
    /// Take one snapshot so samples published during skip remain queued.
    pub fn discard<const N: usize>(&mut self, ring: &Ring<N>) -> usize {
        self.primed = false;
        ring.skip(ring.len())
    }

    pub fn sample(&mut self, ring: &Ring<4096>) -> Option<i16> {
        if !self.primed {
            if ring.len() < ring.capacity() / 2 {
                return None;
            }
            self.primed = true;
        }
        let mut sample = [0];
        (ring.pop(&mut sample) == 1).then_some(sample[0])
    }
    pub fn frame<const N: usize>(&mut self, ring: &Ring<N>) -> Option<[i16; 2]> {
        if !self.primed {
            if ring.len() < ring.capacity() / 2 { return None; }
            self.primed = true;
        }
        if ring.len() < 2 { return None; }
        let mut frame = [0; 2];
        (ring.pop(&mut frame) == 2).then_some(frame)
    }
}

pub struct Fanout {
    pub hdmi: &'static dyn PcmSink,
}
impl PcmSink for Fanout {
    fn push(&self, samples: &[i16]) -> usize {
        #[cfg(any(test, feature = "pi400"))]
        {
            let (hdmi, volume) = crate::settings::audio(0);
            let (usb, _) = crate::settings::audio(1);
            let mut accepted = 0;
            for chunk in samples.chunks(256) {
                let mut scaled = [0i16; 256];
                crate::settings::scale_pcm(chunk, &mut scaled, volume);
                if hdmi {
                    self.hdmi.push(&scaled[..chunk.len()]);
                }
                if usb {
                    accepted += SPEAKER.push(&scaled[..chunk.len()]);
                }
            }
            accepted
        }
        #[cfg(not(any(test, feature = "pi400")))]
        {
            self.hdmi.push(samples);
            SPEAKER.push(samples)
        }
    }
}
pub static STATE: AtomicU32 = AtomicU32::new(0);
pub static DEVICE: AtomicU32 = AtomicU32::new(0);
pub static RATE: AtomicU32 = AtomicU32::new(0);
pub static CHANNELS: AtomicU32 = AtomicU32::new(0);
pub static PACKETS: AtomicU32 = AtomicU32::new(0);
pub static SILENCE: AtomicU32 = AtomicU32::new(0);
pub static UNDER: AtomicU32 = AtomicU32::new(0);
pub static MISSED: AtomicU32 = AtomicU32::new(0);
/// Samples discarded by the consumer, separate from full-ring rejections.
pub static TRIMMED: AtomicU32 = AtomicU32::new(0);
pub static CPS: AtomicU32 = AtomicU32::new(0);
pub static QUEUED: AtomicU32 = AtomicU32::new(0);
pub static UNDERRUNS: AtomicU32 = AtomicU32::new(0);
pub static FEEDBACK: AtomicU32 = AtomicU32::new(0);
pub static SYNC: AtomicU32 = AtomicU32::new(0);
pub(crate) fn reset_pacing() {
    features::clear();
    CPS.store(0, Relaxed);
    QUEUED.store(0, Relaxed);
    FEEDBACK.store(0, Relaxed);
    SYNC.store(0, Relaxed);
}
pub use vl805::audio::Options;
pub static OPTIONS: AtomicU32 = AtomicU32::new(Options::DEFAULT.bits());
pub static ACTIVE_GENERATION: AtomicU32 = AtomicU32::new(0);
pub static RESTART: AtomicU32 = AtomicU32::new(0);
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Command {
    Status,
    Volume(u8),
    Mute(bool),
    Tone(u32),
    Tap(u8),
    TapRead(u8),
    Restart,
    Mode(bool),
    LinkPrewrite(bool),
    Depth(u8),
    ConfigOrder(bool),
    Recovery(bool),
    TtGuard(bool),
    CacheGuard(bool),
}
pub fn parse<'a>(words: &mut impl Iterator<Item = &'a str>) -> Result<Command, &'static str> {
    fn on(word: Option<&str>) -> Result<bool, &'static str> {
        match word {
            Some("on") => Ok(true),
            Some("off") => Ok(false),
            _ => Err("use on|off"),
        }
    }
    let c = match words.next() {
        None | Some("status" | "info") => Command::Status,
        Some("volume") => Command::Volume(words.next().and_then(|s| s.parse().ok())
            .filter(|n| *n <= 100).ok_or("use volume 0..100")?),
        Some("mute") => Command::Mute(on(words.next())?),
        Some("tone") => Command::Tone(match words.next() {
            Some("off") => 0,
            Some(hz) => hz.parse().ok().filter(|hz| (20..=20_000).contains(hz))
                .ok_or("use tone 20..20000|off")?,
            None => return Err("use tone 20..20000|off"),
        }),
        Some("tap") => match words.next() {
            Some("read") => Command::TapRead(words.next().and_then(|s| s.parse().ok())
                .filter(|n| *n < 8).ok_or("use tap read 0..7")?),
            Some(n) => Command::Tap(n.parse().ok().filter(|n| (1..=8).contains(n))
                .ok_or("use tap 1..8")?),
            None => return Err("use tap 1..8 | tap read 0..7"),
        },
        Some("restart") => Command::Restart,
        Some("mode") => Command::Mode(match words.next() {
            Some("asap") => true,
            Some("frame") => false,
            _ => return Err("use mode frame|asap"),
        }),
        Some("linkprewrite") => Command::LinkPrewrite(on(words.next())?),
        Some("depth") => Command::Depth(
            words
                .next()
                .and_then(|s| s.parse().ok())
                .filter(|n| (1..=24).contains(n))
                .ok_or("use depth 1..24")?,
        ),
        Some("cfgorder") => Command::ConfigOrder(match words.next() {
            Some("before") => true,
            Some("after") => false,
            _ => return Err("use cfgorder before|after"),
        }),
        Some("recover") => Command::Recovery(on(words.next())?),
        Some("ttguard") => Command::TtGuard(on(words.next())?),
        Some("cacheguard") => Command::CacheGuard(on(words.next())?),
        _ => return Err("unknown usbaudio command"),
    };
    if words.next().is_some() {
        return Err("extra usbaudio argument");
    }
    Ok(c)
}
pub fn request(c: Command) -> Result<(), &'static str> {
    let mut o = Options::from_bits(OPTIONS.load(Relaxed));
    match c {
        Command::Status | Command::TapRead(_) => return Ok(()),
        Command::Tap(n) => return TAP.arm(n),
        Command::Volume(percent) => {
            if percent > 100 { return Err("use volume 0..100"); }
            if STATE.load(Relaxed) != 2 { return Err("USB audio is not playing"); }
            if !features::supports(true) { return Err("no advertised playback volume"); }
            VOLUME.store(percent as u32, Relaxed);
            CONTROL_SERIAL.fetch_add(1, Relaxed);
            return Ok(());
        }
        Command::Mute(mute) => {
            if STATE.load(Relaxed) != 2 { return Err("USB audio is not playing"); }
            if !features::supports(false) { return Err("no advertised playback mute"); }
            MUTE.store(mute as u32, Relaxed);
            CONTROL_SERIAL.fetch_add(1, Relaxed);
            return Ok(());
        }
        Command::Tone(hz) => {
            if hz != 0 && !(20..=20_000).contains(&hz) { return Err("use tone 20..20000|off"); }
            TONE_HZ.store(hz, Relaxed);
            return Ok(());
        }
        Command::Restart => {}
        Command::Mode(true) => return Err("ASAP disabled: use mode frame for paced playback"),
        Command::Mode(false) => o.asap = false,
        Command::LinkPrewrite(v) => o.link_prewrite = v,
        Command::Depth(v) => o.depth = v,
        Command::ConfigOrder(v) => o.configure_first = v,
        Command::Recovery(v) => o.recover_port = v,
        Command::TtGuard(v) => o.tt_guard = v,
        Command::CacheGuard(v) => o.cache_guard = v,
    }
    if !o.valid() {
        return Err("depth must be 1..24 (1..20 with cacheguard on)");
    }
    OPTIONS.store(o.bits(), Relaxed);
    RESTART.fetch_add(1, Relaxed);
    Ok(())
}
// 256 denotes no runtime override; startup uses unmuted/nearest 0 dB.
pub static VOLUME: AtomicU32 = AtomicU32::new(256);
pub static MUTE: AtomicU32 = AtomicU32::new(256);
pub static CONTROL_SERIAL: AtomicU32 = AtomicU32::new(0);
pub static TONE_HZ: AtomicU32 = AtomicU32::new(0);
pub static TAP: vl805::audio_tap::PacketTap = vl805::audio_tap::PacketTap::new();

pub struct Settings;
impl core::fmt::Display for Settings {
    fn fmt(&self, f: &mut core::fmt::Formatter) -> core::fmt::Result {
        let o = Options::from_bits(OPTIONS.load(Relaxed));
        write!(
            f,
            "usb_audio_mode={} linkprewrite={} depth={} cfgorder={} recover={} ttguard={} cacheguard={} generation={} active_generation={}",
            if o.asap { "asap" } else { "frame" },
            o.link_prewrite as u8,
            o.depth,
            if o.configure_first { "before" } else { "after" },
            o.recover_port as u8,
            o.tt_guard as u8,
            o.cache_guard as u8,
            RESTART.load(Relaxed),
            ACTIVE_GENERATION.load(Relaxed)
        )
    }
}

#[cfg(feature = "usb-audio-diag")]
pub mod diag {
    use super::*;
    pub static PORT: AtomicU32 = AtomicU32::new(0);
    pub static PORT_WORDS: AtomicU32 = AtomicU32::new(0);
    pub static PORT_CHANGES: AtomicU32 = AtomicU32::new(0);
    pub static EP: AtomicU32 = AtomicU32::new(0);
    pub static EP_CONFIGURED: AtomicU32 = AtomicU32::new(0);
    pub static ASAP: AtomicU32 = AtomicU32::new(0);
    pub static MUTE: AtomicU32 = AtomicU32::new(256);
    pub static MUTE_OK: AtomicU32 = AtomicU32::new(0);
    pub static MUTE_TIMEOUT: AtomicU32 = AtomicU32::new(0);
    pub static MUTE_ERROR: AtomicU32 = AtomicU32::new(0);
    pub static FRAMES: [AtomicU32; 7] = [const { AtomicU32::new(0) }; 7];
    pub fn ep(state: u32) -> &'static str {
        match state {
            0 => "disabled",
            1 => "running",
            2 => "halted",
            3 => "stopped",
            4 => "error",
            _ => "reserved",
        }
    }
    pub struct Info;
    impl core::fmt::Display for Info {
        fn fmt(&self, f: &mut core::fmt::Formatter) -> core::fmt::Result {
            let port = PORT.load(Relaxed);
            let words = PORT_WORDS.load(Relaxed);
            let mute = MUTE.load(Relaxed);
            write!(
                f,
                " usb_audio_port={}:{}:{:04x}:{:04x} usb_audio_port_changes={} usb_audio_ep={}:{} usb_audio_mute=",
                port >> 8,
                port & 255,
                words & 65535,
                words >> 16,
                PORT_CHANGES.load(Relaxed),
                ep(EP_CONFIGURED.load(Relaxed)),
                ep(EP.load(Relaxed))
            )?;
            match mute {
                256 => f.write_str("pending")?,
                257 => f.write_str("absent")?,
                258 => f.write_str("timeout")?,
                259 => f.write_str("error")?,
                _ => write!(f, "{mute}")?,
            }
            write!(
                f,
                ":{}/{}/{} usb_audio_delta=",
                MUTE_OK.load(Relaxed),
                MUTE_TIMEOUT.load(Relaxed),
                MUTE_ERROR.load(Relaxed)
            )?;
            for (i, bucket) in FRAMES.iter().enumerate() {
                if i != 0 {
                    f.write_str(",")?;
                }
                write!(f, "{}", bucket.load(Relaxed))?;
            }
            write!(f, " usb_audio_asap={}", ASAP.load(Relaxed))
        }
    }
}
pub struct Info;
pub struct Pacing;
pub struct RingInfo;
fn source_dropped() -> u32 {
    if STEREO.load(Relaxed) { CODEC.dropped() } else { SPEAKER.dropped() }
}
impl core::fmt::Display for RingInfo {
    fn fmt(&self, f: &mut core::fmt::Formatter) -> core::fmt::Result {
        let stereo = STEREO.load(Relaxed);
        let (s, capacity) = if stereo { (CODEC.snapshot(), CODEC.capacity()) }
            else { (SPEAKER.snapshot(), SPEAKER.capacity()) };
        write!(
            f,
            "usb_audio_head={} usb_audio_tail={} usb_audio_fill={} usb_audio_capacity={} usb_audio_discard={} usb_audio_source_channels={}",
            s.head, s.tail, s.len, capacity, TRIMMED.load(Relaxed), if stereo { 2 } else { 1 }
        )
    }
}
impl core::fmt::Display for Pacing {
    fn fmt(&self, f: &mut core::fmt::Formatter) -> core::fmt::Result {
        write!(
            f,
            "usb_audio_cps={} usb_audio_queued={} usb_audio_underruns={} usb_audio_overruns={} usb_audio_feedback_q16={} usb_audio_sync={} {}",
            CPS.load(Relaxed),
            QUEUED.load(Relaxed),
            UNDERRUNS.load(Relaxed),
            source_dropped(),
            FEEDBACK.load(Relaxed),
            match SYNC.load(Relaxed) {
                1 => "async",
                2 => "adaptive",
                3 => "sync",
                _ => "none",
            },
            RingInfo
        )
    }
}
/// Audio's counters plus the ordinary info fields can exceed the
/// original control port's 256-byte short reply buffer.
pub struct Reply {
    bytes: [u8; 4096],
    len: usize,
}
impl Default for Reply {
    fn default() -> Self {
        Self::new()
    }
}
impl Reply {
    pub fn new() -> Self {
        Self {
            bytes: [0; 4096],
            len: 0,
        }
    }
    /// Retain the unsent suffix across control-port socket backpressure.
    pub fn drain(&self, offset: &mut usize, send: impl FnOnce(&[u8]) -> usize) -> bool {
        if *offset >= self.len { return true; }
        let remaining = &self.bytes[*offset..self.len];
        *offset += send(remaining).min(remaining.len());
        *offset == self.len
    }
    pub fn as_bytes(&self) -> &[u8] {
        &self.bytes[..self.len]
    }
}
impl core::fmt::Write for Reply {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        if s.len() > self.bytes.len() - self.len {
            return Err(core::fmt::Error);
        }
        self.bytes[self.len..self.len + s.len()].copy_from_slice(s.as_bytes());
        self.len += s.len();
        Ok(())
    }
}
impl core::fmt::Display for Info {
    fn fmt(&self, f: &mut core::fmt::Formatter) -> core::fmt::Result {
        let d = DEVICE.load(Relaxed);
        write!(
            f,
            "usb_audio={}",
            match STATE.load(Relaxed) {
                1 => "probing",
                2 => "playing",
                3 => "error",
                4 => "pending",
                _ => "none",
            }
        )?;
        if STATE.load(Relaxed) == 2 {
            write!(
                f,
                ":{:04x}:{:04x}:{}:s16:{}",
                d >> 16,
                d & 65535,
                RATE.load(Relaxed),
                CHANNELS.load(Relaxed)
            )?;
        }
        write!(
            f,
            " usb_audio_packets={} usb_audio_under={} usb_audio_silence={} usb_audio_missed={} usb_audio_drop={}",
            PACKETS.load(Relaxed),
            UNDER.load(Relaxed),
            SILENCE.load(Relaxed),
            MISSED.load(Relaxed),
            source_dropped().wrapping_add(TRIMMED.load(Relaxed))
        )?;
        write!(f, " {} {} {}", Pacing, Settings, crate::usb_speakers::Info)?;
        let (captured, requested) = TAP.status();
        write!(f, " usb_audio_tap={captured}/{requested} usb_audio_tone_hz={} usb_audio_volume_request={} usb_audio_mute_request={} usb_audio_control_request={}",
            TONE_HZ.load(Relaxed), VOLUME.load(Relaxed), MUTE.load(Relaxed), CONTROL_SERIAL.load(Relaxed))?;
        write!(f, " {}", features::Info)?;
        #[cfg(feature = "usb-audio-diag")]
        write!(f, "{}", diag::Info)?;
        Ok(())
    }
}

#[cfg(test)]
#[path = "usb_audio_stress.rs"]
mod stress_tests;

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn a_full_second_consumer_cannot_stall_hdmi_or_change_samples() {
        // Other settings tests publish their own volume. This fixture checks
        // fanout at unity gain, independently of the preceding settings test.
        // Run shared-settings tests with RUST_TEST_THREADS=1.
        struct Restore(u32);
        impl Drop for Restore {
            fn drop(&mut self) {
                crate::settings::AUDIO_FLAGS.store(self.0, Relaxed);
            }
        }
        let _restore = Restore(crate::settings::AUDIO_FLAGS.swap(7 | (100 << 8), Relaxed));
        // This test owns the USB ring; the producer follows the same
        // contract as the DSP's flush, including a full USB consumer.
        static HDMI: Ring<8192> = Ring::new();
        static SINK: Fanout = Fanout { hdmi: &HDMI };
        let sink = &SINK;
        let samples = [1234; 4096];
        assert_eq!(sink.push(&samples), 4096);
        assert_eq!(sink.push(&[-1234; 32]), 0);
        assert_eq!(SPEAKER.dropped(), 32);
        let mut out = [0; 4096];
        assert_eq!(SPEAKER.pop(&mut out), 4096);
        assert_eq!(out, samples);
        assert_eq!(HDMI.pop(&mut out), 4096);
        assert_eq!(out, samples);
        assert_eq!(HDMI.pop(&mut out), 32);
        assert_eq!(&out[..32], &[-1234; 32]);

        // The real common speaker producer feeds the same PCM to USB's
        // independent ring and the 7308 packet ring. Neither consumer
        // takes samples away from the other.
        static STREAM: crate::audio::AudioRing<4> = crate::audio::AudioRing::new();
        STREAM.configure(1);
        STREAM.session(true);
        let mut speaker = parts::audio::Speaker::new();
        speaker.set_sink(&SINK);
        speaker.set_stream(&STREAM, 1);
        for _ in 0..speaker_wire::SAMPLES * 2 {
            speaker.frame(1234 << 8);
        }
        speaker.flush();
        let packet = STREAM.pop().unwrap();
        assert_eq!(SPEAKER.pop(&mut out), speaker_wire::SAMPLES);
        assert_eq!(
            &out[..speaker_wire::SAMPLES],
            &packet.pcm[..speaker_wire::SAMPLES]
        );
        assert_eq!(HDMI.pop(&mut out), speaker_wire::SAMPLES);
        assert_eq!(
            &out[..speaker_wire::SAMPLES],
            &packet.pcm[..speaker_wire::SAMPLES]
        );
    }
}

#[cfg(test)]
mod control_tests {
    use super::*;
    use core::fmt::Write;
    #[test]
    fn runtime_switches_validate_and_share_the_control_ports_access_rules() {
        for (text, command) in [
            ("usbaudio", Command::Status),
            ("usbaudio status", Command::Status),
            ("usb audio", Command::Status),
            ("usb audio info", Command::Status),
            ("usb audio status", Command::Status),
            ("usbaudio restart", Command::Restart),
            ("usbaudio mode asap", Command::Mode(true)),
            ("usbaudio mode frame", Command::Mode(false)),
            ("usbaudio linkprewrite on", Command::LinkPrewrite(true)),
            ("usbaudio depth 8", Command::Depth(8)),
            ("usbaudio cfgorder before", Command::ConfigOrder(true)),
            ("usbaudio cfgorder after", Command::ConfigOrder(false)),
            ("usbaudio recover on", Command::Recovery(true)),
            ("usbaudio ttguard off", Command::TtGuard(false)),
            ("usbaudio cacheguard on", Command::CacheGuard(true)),
        ] {
            let c = crate::ctl::parse(text.as_bytes()).unwrap();
            assert!(c == crate::ctl::Cmd::UsbAudio(command));
            assert_eq!(crate::ctl::writes(&c), command != Command::Status);
        }
        for bad in [
            "usbaudio depth 0",
            "usbaudio depth 25",
            "usbaudio depth -1",
            "usbaudio mode bad",
            "usbaudio cfgorder",
            "usbaudio cfgorder first",
            "usbaudio recover maybe",
            "usbaudio status extra",
            "usbaudio linkprewrite on junk",
            "usbaudio ttguard",
            "usbaudio cacheguard on off",
            "usb audio info extra",
            "usb bogus",
        ] {
            assert!(crate::ctl::parse(bad.as_bytes()).is_err(), "{bad}");
        }
        let old = OPTIONS.load(Relaxed);
        let generation = RESTART.load(Relaxed);
        request(Command::Status).unwrap();
        assert_eq!(RESTART.load(Relaxed), generation);
        assert!(
            request(Command::CacheGuard(true)).is_err(),
            "depth 24 leaves too little guard slack"
        );
        assert_eq!(RESTART.load(Relaxed), generation);
        request(Command::Depth(8)).unwrap();
        request(Command::CacheGuard(true)).unwrap();
        request(Command::ConfigOrder(true)).unwrap();
        assert!(request(Command::Mode(true)).is_err());
        request(Command::Mode(false)).unwrap();
        let o = Options::from_bits(OPTIONS.load(Relaxed));
        assert!(!o.asap && o.configure_first && o.cache_guard);
        assert_eq!(o.depth, 8);
        assert_eq!(Options::from_bits(o.bits()), o);
        assert!(request(Command::Depth(21)).is_err());
        let mut reply = Reply::new();
        write!(reply, "ok {}\n", Info).unwrap();
        let text = core::str::from_utf8(reply.as_bytes()).unwrap();
        assert!(text.contains("usb_audio_mode=frame"));
        for field in [
            "usb_audio_head=",
            "usb_audio_tail=",
            "usb_audio_fill=",
            "usb_audio_capacity=4096",
            "usb_audio_discard=",
            "usb_audio_cps=",
            "usb_audio_queued=",
            "usb_audio_underruns=",
            "usb_audio_overruns=",
            "usb_audio_feedback_q16=",
            "usb_audio_sync=",
        ] {
            assert!(text.contains(field), "{field}");
        }
        #[cfg(feature = "usb-audio-diag")]
        assert!(text.contains("usb_audio_asap="));
        OPTIONS.store(old, Relaxed);
        RESTART.store(generation, Relaxed);
    }
}

/// Default without a matched local confirmation. Physical playback uses
/// usb_speakers' per-device check through the same central TX guard.
pub fn playback_allowed() -> bool { tx_guard::usb_playback() }
#[cfg(test)]
mod tap_tests {
    use super::*;
    #[test]
    fn tap_commands_are_bounded_and_reads_do_not_need_write_access() {
        for (s, expected) in [("tap 8", Command::Tap(8)), ("tap read 7", Command::TapRead(7))] {
            assert_eq!(parse(&mut s.split_whitespace()), Ok(expected));
        }
        for s in ["tap", "tap 0", "tap 9", "tap -1", "tap read 8", "tap read", "tap 2 extra"] {
            assert!(parse(&mut s.split_whitespace()).is_err());
        }
        assert!(!crate::ctl::writes(&crate::ctl::Cmd::UsbAudio(Command::TapRead(0))));
        assert!(crate::ctl::writes(&crate::ctl::Cmd::UsbAudio(Command::Tap(1))));
    }
}

#[cfg(test)]
mod tone_tests {
    use super::*;
    #[test]
    fn tone_parser_accepts_off_and_safe_audio_frequencies() {
        for (s, hz) in [("tone 1000", 1000), ("tone off", 0), ("tone 20", 20), ("tone 20000", 20000)] {
            assert_eq!(parse(&mut s.split_whitespace()), Ok(Command::Tone(hz)));
            assert!(crate::ctl::writes(&crate::ctl::Cmd::UsbAudio(Command::Tone(hz))));
        }
        for s in ["tone", "tone 0", "tone 19", "tone 20001", "tone off extra"] {
            assert!(parse(&mut s.split_whitespace()).is_err());
        }
    }
}

/// Atomic snapshots for status readers; USB and control mutations run on core 3.
pub mod features {
    use super::*;
    use vl805::audio_controls::{FeatureControls, MAX_CONTROLS};
    const ABSENT: u32 = 65536;
    struct Entry { id: AtomicU32, values: [AtomicU32; 6] }
    static ENTRIES: [Entry; MAX_CONTROLS] = [const { Entry {
        id: AtomicU32::new(0), values: [const { AtomicU32::new(ABSENT) }; 6] } }; MAX_CONTROLS];
    static COUNT: AtomicU32 = AtomicU32::new(0);
    static STATUS: AtomicU32 = AtomicU32::new(0);
    static APPLIED: AtomicU32 = AtomicU32::new(0);
    pub fn clear() { COUNT.store(0, Relaxed); STATUS.store(0, Relaxed); APPLIED.store(0, Relaxed); }
    pub fn publish(c: &FeatureControls, serial: u32) {
        for (to, from) in ENTRIES.iter().zip(&c.controls[..c.len]) {
            to.id.store((from.request.index as u32) << 16 | from.request.value as u32, Relaxed);
            for (a, b) in to.values.iter().zip([from.initial, from.current, from.min, from.max, from.resolution]) {
                a.store(b.map_or(ABSENT, |v| v as u16 as u32), Relaxed);
            }
            to.values[5].store(from.errors, Relaxed);
        }
        COUNT.store(c.len as u32, Relaxed);
        STATUS.store(if c.failed { 3 } else if c.busy() { 1 } else if c.ready { 2 } else { 0 }, Relaxed);
        if c.ready && !c.busy() && !c.failed { APPLIED.store(serial, Relaxed); }
    }
    pub fn supports(volume: bool) -> bool {
        ENTRIES[..COUNT.load(Relaxed) as usize].iter()
            .any(|c| (c.id.load(Relaxed) >> 8 & 255 == 2) == volume)
    }
    pub struct Info;
    impl core::fmt::Display for Info {
        fn fmt(&self, f: &mut core::fmt::Formatter) -> core::fmt::Result {
            write!(f, "usb_audio_controls={} usb_audio_control_done={} usb_audio_fu=",
                match STATUS.load(Relaxed) { 1 => "pending", 2 => "ready", 3 => "error", _ => "none" },
                APPLIED.load(Relaxed))?;
            let count = COUNT.load(Relaxed) as usize;
            if count == 0 { return f.write_str("none"); }
            for (i, c) in ENTRIES[..count].iter().enumerate() {
                if i != 0 { f.write_str(";")?; }
                let id = c.id.load(Relaxed);
                let volume = id >> 8 & 255 == 2;
                write!(f, "{}/{}/{}/{}:", id >> 24, id >> 16 & 255, id & 255, if volume { "v" } else { "m" })?;
                for j in 0..if volume { 5 } else { 2 } {
                    if j != 0 { f.write_str("/")?; }
                    let v = c.values[j].load(Relaxed);
                    if v == ABSENT { f.write_str("?")?; } else { write!(f, "{}", v as u16 as i16)?; }
                }
                write!(f, "/e{}", c.values[5].load(Relaxed))?;
            }
            Ok(())
        }
    }
}

#[cfg(test)]
mod feature_tests {
    use super::*;
    #[test]
    fn feature_commands_validate_percent_and_boolean_and_require_write_access() {
        for (s, c) in [("volume 0", Command::Volume(0)), ("volume 75", Command::Volume(75)),
            ("volume 100", Command::Volume(100)), ("mute on", Command::Mute(true)), ("mute off", Command::Mute(false))] {
            assert_eq!(parse(&mut s.split_whitespace()), Ok(c));
            assert!(crate::ctl::writes(&crate::ctl::Cmd::UsbAudio(c)));
        }
        for s in ["volume", "volume 101", "volume -1", "mute", "mute 1", "mute off extra"] {
            assert!(parse(&mut s.split_whitespace()).is_err());
        }
    }
}


pub fn response(c: Command) -> Reply {
    use core::fmt::Write;
    let mut reply = Reply::new();
    let result = match c {
        Command::Status => writeln!(reply, "ok {Info}"),
        Command::TapRead(index) => if let Some(packet) = TAP.packet(index) {
            writeln!(reply, "ok packet={index} {packet}")
        } else {
            let (captured, requested) = TAP.status();
            writeln!(reply, "err tap packet unavailable captured={captured}/{requested}")
        },
        _ => match request(c) {
            Ok(()) => writeln!(reply, "ok {Settings} usb_audio_control_request={} usb_audio_tone_hz={}",
                CONTROL_SERIAL.load(Relaxed), TONE_HZ.load(Relaxed)),
            Err(e) => writeln!(reply, "err {e}"),
        },
    };
    if result.is_err() {
        reply = Reply::new();
        let _ = writeln!(reply, "err audio reply exceeds buffer");
    }
    reply
}

#[cfg(test)]
mod reply_tests {
    use super::*;
    use core::fmt::Write;
    #[test]
    fn complete_maximum_packet_reply_survives_short_and_zero_socket_writes() {
        let p = vl805::audio_tap::Snapshot { bytes: [0xa5; 1024], len: 1024,
            frame: 2047, address: 0x12340000, endpoint: 0x202 };
        let mut reply = Reply::new();
        writeln!(reply, "ok packet=0 {p}").unwrap();
        let original = reply.as_bytes().to_vec();
        let mut sent = std::vec::Vec::new();
        let mut offset = 0;
        assert!(!reply.drain(&mut offset, |_| 0));
        assert_eq!(offset, 0);
        while !reply.drain(&mut offset, |bytes| {
            let n = bytes.len().min(17); sent.extend_from_slice(&bytes[..n]); n
        }) {}
        assert_eq!(sent, original);
        assert!(sent.ends_with(b"a5a5\n"));
        assert_eq!(std::str::from_utf8(&sent).unwrap().split("hex=").nth(1).unwrap().trim().len(), 2048);
    }
    #[test]
    fn info_command_returns_counters_and_tap_errors_are_explicit() {
        let info = response(Command::Status);
        let text = std::str::from_utf8(info.as_bytes()).unwrap();
        assert!(text.contains("usb_audio_packets=") && text.contains("usb_audio_fu="));
        assert!(text.ends_with('\n'));
    }
}

#[cfg(test)]
mod stereo_source_tests {
    use super::*;
    #[test]
    fn stereo_reserve_backpressure_and_reprime_preserve_frame_boundaries() {
        let ring = Ring::<8192>::new();
        let mut source = Source::new();
        assert_eq!(ring.push(&[1234, -5678].repeat(2047)), 4094);
        assert_eq!(source.frame(&ring), None);
        assert_eq!(ring.push(&[2222, -3333]), 2);
        assert_eq!(source.frame(&ring), Some([1234, -5678]));
        assert_eq!(ring.push(&[4444, -5555].repeat(4096)), 4098);
        assert_eq!(ring.dropped(), 4094);
        for _ in 0..2046 { assert_eq!(source.frame(&ring), Some([1234, -5678])); }
        assert_eq!(source.frame(&ring), Some([2222, -3333]));
        for _ in 0..2049 { assert_eq!(source.frame(&ring), Some([4444, -5555])); }
        assert_eq!(source.frame(&ring), None);
        assert_eq!(ring.push(&[1111, -2222]), 2);
        assert_eq!(source.discard(&ring), 2);
        ring.push(&[7777, -8888].repeat(2048));
        assert_eq!(source.frame(&ring), Some([7777, -8888]));
    }
}
