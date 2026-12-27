//! Receive-only DX_USB substitute. Provenance and model limits:
//! notes/ic9700-usb-codec.md. No modulation input exists.
use hv_core::{mmio::GuestMem, pcm::PcmSink};

pub const OUTPUT: u32 = 0x2048_1230;
pub const LEVEL: u32 = OUTPUT + 1;
pub const SQL: u32 = OUTPUT + 2;
pub const SQL_CLOSED: u32 = 0x2041_0607;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Controls {
    pub level: u8,
    pub open: [bool; 2],
}
impl Controls {
    /// E1.50 accepted settings, never writes guest state. Invalid/unreadable
    /// settings, IF selection and guest TX state silence this AF-only tap.
    pub fn read(mem: &mut dyn GuestMem) -> Self {
        let mut settings = [0; 3];
        let mut closed = [0; 2];
        let mut tx = [0];
        if mem.read(OUTPUT, &mut settings).is_err()
            || mem.read(SQL_CLOSED, &mut closed).is_err()
            || mem.read(0x2041_05fa, &mut tx).is_err()
            || settings[0] != 0
            || settings[2] > 1
            || closed.iter().any(|&c| c > 1)
            || tx[0] & 0x93 != 0
        {
            return Self::default();
        }
        Self {
            level: settings[1],
            open: closed.map(|c| settings[2] == 0 || c == 0),
        }
    }
}

#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 2))]
pub struct Capture {
    #[cfg_attr(feature = "snapshot", snapshot(binding))]
    sink: Option<&'static dyn PcmSink>,
    controls: Controls,
    analog: super::usb_analog::Analog,
    second: bool,
    pub samples: u64,
    pub dropped: u64,
}
impl Capture {
    pub fn new() -> Self {
        Self {
            sink: None,
            controls: Controls::default(),
            analog: super::usb_analog::Analog::default(),
            second: false,
            samples: 0,
            dropped: 0,
        }
    }
    pub fn listening(&self) -> bool {
        self.sink.is_some()
    }
    pub(super) fn source_changed(&mut self) {
        self.analog.reset();
        self.second = false;
    }
    pub fn skip(&mut self, frames: u64) {
        if frames != 0 {
            self.source_changed();
            self.dropped += frames;
        }
    }
    pub fn set_sink(&mut self, sink: &'static dyn PcmSink) {
        self.sink = Some(sink);
    }
    pub fn controls(&mut self, controls: Controls) {
        if self.controls != controls {
            self.source_changed();
            self.controls = controls;
        }
    }
    /// One nominal 96 kHz Q23 DATA2 frame, before speaker gain. Apply the
    /// IC2061/PCM2901 analogue model and sample at 48 kHz. The upstream
    /// level/255 law remains an approximation of the FPGA's digital gain.
    pub fn frame(&mut self, pcm: [i32; 2]) {
        let Some(sink) = self.sink else {
            return;
        };
        let pcm = core::array::from_fn(|rx| {
            if self.controls.open[rx] {
                (i64::from(pcm[rx].clamp(-0x80_0000, 0x7f_ffff)) * i64::from(self.controls.level)
                    / 255) as i32
            } else {
                0
            }
        });
        let adc = self.analog.frame(pcm);
        self.second = !self.second;
        if self.second {
            return;
        }
        let out = core::array::from_fn::<_, 2, _>(|rx| {
            if self.controls.open[rx] {
                (adc[rx] / 256).clamp(i16::MIN as i64, i16::MAX as i64) as i16
            } else {
                0
            }
        });
        self.samples += 2;
        self.dropped += (2 - sink.push(&out).min(2)) as u64;
    }
}
