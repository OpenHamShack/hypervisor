//! Output channels and their canonical, comparable capture forms.
//!
//! Each channel is captured in the one shape its comparator understands.
//! The shape is chosen so that two radios' captures are directly
//! comparable regardless of backend: a CI-V reply is just its bytes; a
//! display is decoded pixels (the on-disk PNG form belongs to the capture
//! tooling, not here); audio and I/Q are reduced to the windowed metrics
//! the `faithful-rx` suite already trusts, so we diff numbers that mean the
//! same thing on silicon and on the bench. See `notes/diff-harness/DESIGN.md`.

/// The six output channels of a radio under test.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum Channel {
    /// CI-V request/response frames. EXACT.
    Civ,
    /// Icom LAN (RS-BA1) protocol frames. Payload exact; transport
    /// sequence/timestamps normalised away.
    Lan,
    /// The LCD framebuffer, judged as a picture.
    Display,
    /// Audio (USB codec + speaker), reduced to windowed metrics.
    Audio,
    /// I/Q where the LAN exposes it (7610/9700), reduced to spectral metrics.
    Iq,
    /// The companion-chip / FPGA register-write trace. EXACT.
    Register,
}

impl Channel {
    pub fn as_str(self) -> &'static str {
        match self {
            Channel::Civ => "civ",
            Channel::Lan => "lan",
            Channel::Display => "display",
            Channel::Audio => "audio",
            Channel::Iq => "iq",
            Channel::Register => "register",
        }
    }

    /// Every channel, in report order.
    pub const ALL: [Channel; 6] = [
        Channel::Civ,
        Channel::Lan,
        Channel::Display,
        Channel::Audio,
        Channel::Iq,
        Channel::Register,
    ];
}

/// A CI-V reply frame (`FE FE … FD`), exactly as it came off the wire.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CivFrame {
    pub bytes: Vec<u8>,
}

/// One Icom LAN control/audio frame, split into the parts that are
/// meaningful to compare (`kind` + `payload`) and the parts that are not
/// (the transport's own length prefix and per-frame sequence/timestamp,
/// which differ run to run and are dropped before comparison).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct LanFrame {
    /// The RS-BA1 frame kind (LE u16 at byte offset 4 of a control frame).
    pub kind: u16,
    /// The payload with transport sequence/timestamp fields zeroed.
    pub payload: Vec<u8>,
}

/// A decoded display capture: 8-bit RGB pixels, row-major, `w*h*3` bytes.
/// The on-disk form is PNG (produced by `tools/fb_dump.py::write_png` for
/// the emulator and by the frame grabber for a real radio); the comparator
/// works on decoded pixels so it is independent of the file format.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DisplayImage {
    pub width: u32,
    pub height: u32,
    /// `width * height * 3` bytes, R,G,B per pixel.
    pub rgb: Vec<u8>,
}

/// Windowed audio metrics, the same ones `faithful.rs` trusts. Analog path:
/// everything here is compared with a window, except `meter_code`, which is
/// a deterministic 10-bit code and is compared exactly.
#[derive(Debug, Clone, PartialEq)]
pub struct AudioWindow {
    /// RMS of the settled tail (second half) of the PCM capture.
    pub rms: f64,
    /// Normalised 1 kHz quadrature correlation of the tail, 0..1.
    pub corr_1khz: f64,
    /// The S-meter / signal code (FPGA `0x744 & 0x3FF`). Deterministic.
    pub meter_code: u32,
    /// The scope row's peak bin (0..BINS). Deterministic to within 1 bin.
    pub scope_peak_bin: u32,
    /// Median scope noise floor, dBFS×10.
    pub noise_floor_dbfs10: i32,
}

/// A spectral capture of a LAN I/Q stream: per-bin power in dBFS×10, plus
/// the peak bin. Reduced form so two streams diff bin-by-bin.
#[derive(Debug, Clone, PartialEq)]
pub struct IqSpectrum {
    /// Power per FFT bin, dBFS×10.
    pub bins_dbfs10: Vec<i32>,
    pub peak_bin: u32,
}

/// An exact register snapshot: the FPGA mailbox's committed words plus a
/// documented list of directly-read registers. This is what the
/// deterministic IC-9700 model exposes without firmware (`Fpga::parameters`
/// + probe reads); a firmware backend or real radio produces the same shape
/// from `regcat`'s address/value/width records folded to a final state.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct RegTrace {
    /// The 206 committed mailbox words (`Fpga::parameters().words()`).
    pub mailbox: Vec<u32>,
    /// Mailbox commit count and sequence, for a quick scalar diff.
    pub commits: u64,
    pub sequence: u8,
    /// Directly-read registers: (offset, value). Documented, stable order.
    pub probes: Vec<(u32, u32)>,
}

/// A captured output, tagged with its channel and a label (the `shot` name
/// or the step line) so a divergence can be attributed precisely.
#[derive(Debug, Clone)]
pub struct Capture {
    pub channel: Channel,
    pub label: String,
    pub data: CaptureData,
}

/// The per-channel capture payloads.
#[derive(Debug, Clone)]
pub enum CaptureData {
    Civ(CivFrame),
    Lan(LanFrame),
    Display(DisplayImage),
    Audio(AudioWindow),
    Iq(IqSpectrum),
    Register(RegTrace),
}

impl Capture {
    pub fn civ(label: impl Into<String>, bytes: Vec<u8>) -> Capture {
        Capture {
            channel: Channel::Civ,
            label: label.into(),
            data: CaptureData::Civ(CivFrame { bytes }),
        }
    }
    pub fn register(label: impl Into<String>, trace: RegTrace) -> Capture {
        Capture {
            channel: Channel::Register,
            label: label.into(),
            data: CaptureData::Register(trace),
        }
    }
    pub fn display(label: impl Into<String>, img: DisplayImage) -> Capture {
        Capture {
            channel: Channel::Display,
            label: label.into(),
            data: CaptureData::Display(img),
        }
    }
    pub fn audio(label: impl Into<String>, w: AudioWindow) -> Capture {
        Capture {
            channel: Channel::Audio,
            label: label.into(),
            data: CaptureData::Audio(w),
        }
    }
    pub fn iq(label: impl Into<String>, s: IqSpectrum) -> Capture {
        Capture {
            channel: Channel::Iq,
            label: label.into(),
            data: CaptureData::Iq(s),
        }
    }
    pub fn lan(label: impl Into<String>, f: LanFrame) -> Capture {
        Capture {
            channel: Channel::Lan,
            label: label.into(),
            data: CaptureData::Lan(f),
        }
    }
}
