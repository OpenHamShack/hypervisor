//! Standards-based CDC ACM + UAC1 descriptors, authored here. An INF's
//! friendly name is not evidence for a USB string or a composite topology.
//! No default VID/PID: see notes/usb-gadget.md for the radio identity gap.

pub const EP_CIV_IN: u8 = 0x81;
pub const EP_CIV_OUT: u8 = 0x01;
pub const EP_NOTIFY: u8 = 0x82;
pub const EP_AUDIO_IN: u8 = 0x83;
pub const EP_AUDIO_OUT: u8 = 0x03;
pub const AUDIO_BYTES: usize = 96; // mono s16le, 48 samples per 1 ms

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Profile {
    #[default]
    Ic7610,
    /// Standards-based transport adaptation, not CP210x/PCM2901 identity.
    Ic9700,
    /// One CI-V ACM port plus capture+playback UAC1, both stereo: the
    /// 7300's internal TUSB2046B hub exposes a CP2102 UART and a PCM2901E
    /// codec (notes/ic7300-reference/interfaces.md 822-U-USB), and the
    /// PCM2901E's VINL/VINR are both wired to the DETAF network
    /// (interfaces-audio.md 822-AUD-02/15) rather than one mono source.
    Ic7300,
}
impl Profile {
    pub const fn channels(self) -> usize {
        match self {
            Self::Ic9700 | Self::Ic7300 => 2,
            Self::Ic7610 => 1,
        }
    }
    pub const fn interfaces(self) -> u16 {
        if matches!(self, Self::Ic9700) { 6 } else { 5 }
    }
    pub const fn endpoints(self) -> u8 {
        if matches!(self, Self::Ic9700) { 6 } else { 4 }
    }
    pub const fn audio_bytes(self) -> usize {
        match self {
            Self::Ic9700 => 196,
            // Fixed 48 stereo frames/ms: nothing in the schematic suggests
            // the 9700's free-running, merged-receiver async clock.
            Self::Ic7300 => 192,
            Self::Ic7610 => 96,
        }
    }
}

#[derive(Clone, Copy)]
pub struct Identity {
    pub vid: u16,
    pub pid: u16,
    pub manufacturer: &'static str,
    pub product: &'static str,
    pub serial: &'static str,
}

impl Identity {
    pub fn valid(self) -> bool {
        self.vid != 0
            && self.pid != 0
            && [self.manufacturer, self.product, self.serial]
                .iter()
                .all(|s| !s.is_empty() && s.len() <= 63 && s.is_ascii())
    }
    pub fn device(self) -> [u8; 18] {
        let [vl, vh] = self.vid.to_le_bytes();
        let [pl, ph] = self.pid.to_le_bytes();
        // IAD composite device; full speed only, EP0 64 bytes.
        [
            18, 1, 0x00, 0x02, 0xef, 2, 1, 64, vl, vh, pl, ph, 0, 1, 1, 2, 3, 1,
        ]
    }
    pub fn string(self, index: u8, out: &mut [u8; 128]) -> Option<usize> {
        if index == 0 {
            out[..4].copy_from_slice(&[4, 3, 9, 4]);
            return Some(4);
        }
        let s = match index {
            1 => self.manufacturer,
            2 => self.product,
            3 => self.serial,
            _ => return None,
        };
        if !self.valid() {
            return None;
        }
        let n = 2 + 2 * s.len();
        out[0] = n as u8;
        out[1] = 3;
        for (i, b) in s.bytes().enumerate() {
            out[2 + 2 * i] = b;
            out[3 + 2 * i] = 0;
        }
        Some(n)
    }
}

// Interfaces 0/1: ACM. Interfaces 2/3/4: UAC1 control, capture, playback.
// Playback really enumerates, but has no route to guest audio or keying.
// Both streams use synchronous endpoints, fixed 48 kHz, no feature units
// or rate controls advertised. Self powered, no remote wakeup.
pub const CONFIG: &[u8] = &[
    9,
    2,
    0x00,
    0x00,
    5,
    1,
    0,
    0xc0,
    1, // total patched by configuration()
    8,
    11,
    0,
    2,
    2,
    2,
    1,
    0,
    9,
    4,
    0,
    0,
    1,
    2,
    2,
    1,
    0,
    5,
    0x24,
    0,
    0x10,
    0x01, // CDC 1.10 header
    5,
    0x24,
    1,
    0,
    1, // call management, no call control
    4,
    0x24,
    2,
    2, // ACM: line coding and line state
    5,
    0x24,
    6,
    0,
    1, // union
    7,
    5,
    EP_NOTIFY,
    3,
    16,
    0,
    16,
    9,
    4,
    1,
    0,
    2,
    0x0a,
    0,
    0,
    0,
    7,
    5,
    EP_CIV_OUT,
    2,
    64,
    0,
    0,
    7,
    5,
    EP_CIV_IN,
    2,
    64,
    0,
    0,
    8,
    11,
    2,
    3,
    1,
    0,
    0,
    0,
    9,
    4,
    2,
    0,
    0,
    1,
    1,
    0,
    0,
    10,
    0x24,
    1,
    0x00,
    0x01,
    52,
    0,
    2,
    3,
    4, // AC total: 10+12+9+12+9
    12,
    0x24,
    2,
    1,
    0x01,
    0x02,
    0,
    1,
    0,
    0,
    0,
    0, // microphone terminal 1
    9,
    0x24,
    3,
    2,
    0x01,
    0x01,
    0,
    1,
    0, // USB capture terminal 2 <- 1
    12,
    0x24,
    2,
    3,
    0x01,
    0x01,
    0,
    1,
    0,
    0,
    0,
    0, // USB playback terminal 3
    9,
    0x24,
    3,
    4,
    0x01,
    0x03,
    0,
    3,
    0, // speaker terminal 4 <- 3 (discard)
    9,
    4,
    3,
    0,
    0,
    1,
    2,
    0,
    0,
    9,
    4,
    3,
    1,
    1,
    1,
    2,
    0,
    0,
    7,
    0x24,
    1,
    2,
    1,
    1,
    0, // AS general, PCM terminal 2
    11,
    0x24,
    2,
    1,
    1,
    2,
    16,
    1,
    0x80,
    0xbb,
    0, // type I mono 16-bit 48000
    9,
    5,
    EP_AUDIO_IN,
    0x0d,
    96,
    0,
    1,
    0,
    0,
    7,
    0x25,
    1,
    0,
    0,
    0,
    0,
    9,
    4,
    4,
    0,
    0,
    1,
    2,
    0,
    0,
    9,
    4,
    4,
    1,
    1,
    1,
    2,
    0,
    0,
    7,
    0x24,
    1,
    3,
    1,
    1,
    0,
    11,
    0x24,
    2,
    1,
    1,
    2,
    16,
    1,
    0x80,
    0xbb,
    0,
    9,
    5,
    EP_AUDIO_OUT,
    0x0d,
    96,
    0,
    1,
    0,
    0,
    7,
    0x25,
    1,
    0,
    0,
    0,
    0,
];
pub fn configuration(out: &mut [u8; 512]) -> usize {
    let n = CONFIG.len();
    out[..n].copy_from_slice(CONFIG);
    out[2..4].copy_from_slice(&(n as u16).to_le_bytes());
    n
}

/// Two ACM serial ports, stereo capture only. B has no guest ingress route.
/// USB Audio 1.0 §§4.3/4.5, Type-I PCM; CDC PSTN 1.2 §5.2.3.
pub fn configuration_9700(out: &mut [u8; 512]) -> usize {
    let mut n = 0;
    let mut put = |b: &[u8]| {
        out[n..n + b.len()].copy_from_slice(b);
        n += b.len();
    };
    put(&[9, 2, 0, 0, 6, 1, 0, 0xc0, 1]);
    for (control, data, input, output, notify) in [(0, 1, 0x81, 1, 0x82), (4, 5, 0x84, 4, 0x85)] {
        put(&[8, 11, control, 2, 2, 2, 1, 0]);
        put(&[9, 4, control, 0, 1, 2, 2, 1, 0]);
        put(&[5, 0x24, 0, 0x10, 1]);
        put(&[5, 0x24, 1, 0, data]);
        put(&[4, 0x24, 2, 2]);
        put(&[5, 0x24, 6, control, data]);
        put(&[7, 5, notify, 3, 16, 0, 16]);
        put(&[9, 4, data, 0, 2, 0x0a, 0, 0, 0]);
        put(&[7, 5, output, 2, 64, 0, 0]);
        put(&[7, 5, input, 2, 64, 0, 0]);
    }
    put(&[8, 11, 2, 2, 1, 0, 0, 0]);
    put(&[9, 4, 2, 0, 0, 1, 1, 0, 0]);
    put(&[9, 0x24, 1, 0, 1, 30, 0, 1, 3]);
    put(&[12, 0x24, 2, 1, 1, 2, 0, 2, 3, 0, 0, 0]);
    put(&[9, 0x24, 3, 2, 1, 1, 0, 1, 0]);
    put(&[9, 4, 3, 0, 0, 1, 2, 0, 0]);
    put(&[9, 4, 3, 1, 1, 1, 2, 0, 0]);
    put(&[7, 0x24, 1, 2, 1, 1, 0]);
    put(&[11, 0x24, 2, 1, 2, 2, 16, 1, 0x80, 0xbb, 0]);
    // Free-running receive clock: asynchronous capture, up to 49 frames/ms.
    put(&[9, 5, EP_AUDIO_IN, 0x05, 196, 0, 1, 0, 0]);
    put(&[7, 0x25, 1, 0, 0, 0, 0]);
    out[2..4].copy_from_slice(&(n as u16).to_le_bytes());
    n
}

/// One ACM serial port (CI-V), plus capture+playback mirroring the real
/// PCM2901E codec's two channels: interfaces-audio.md 822-AUD-02 has
/// VINL12/VINR13 both fed from the DETAF network, and 822-AUD-15 confirms
/// "48-kHz stereo PCM16 USB capture" with the 7300 evidence tooling's own
/// `-c 2`. Playback enumerates (the schematic also lets USB modulation
/// reach IC1003's selector) but, exactly as on the 7610, has no route to
/// guest audio or keying; device.rs discards it. Synchronous, fixed
/// 48 frames/ms, same as the 7610: nothing in the schematic suggests the
/// 9700's free-running, merged-dual-receiver async clock.
/// USB Audio 1.0 §§4.3/4.5, Type-I PCM; CDC PSTN 1.2 §5.2.3.
pub fn configuration_7300(out: &mut [u8; 512]) -> usize {
    let mut n = 0;
    let mut put = |b: &[u8]| {
        out[n..n + b.len()].copy_from_slice(b);
        n += b.len();
    };
    put(&[9, 2, 0, 0, 5, 1, 0, 0xc0, 1]);
    put(&[8, 11, 0, 2, 2, 2, 1, 0]);
    put(&[9, 4, 0, 0, 1, 2, 2, 1, 0]);
    put(&[5, 0x24, 0, 0x10, 1]);
    put(&[5, 0x24, 1, 0, 1]);
    put(&[4, 0x24, 2, 2]);
    put(&[5, 0x24, 6, 0, 1]);
    put(&[7, 5, EP_NOTIFY, 3, 16, 0, 16]);
    put(&[9, 4, 1, 0, 2, 0x0a, 0, 0, 0]);
    put(&[7, 5, EP_CIV_OUT, 2, 64, 0, 0]);
    put(&[7, 5, EP_CIV_IN, 2, 64, 0, 0]);
    put(&[8, 11, 2, 3, 1, 0, 0, 0]);
    put(&[9, 4, 2, 0, 0, 1, 1, 0, 0]);
    put(&[10, 0x24, 1, 0x00, 0x01, 52, 0, 2, 3, 4]); // AC total: 10+12+9+12+9
    put(&[12, 0x24, 2, 1, 0x01, 0x02, 0, 2, 0x03, 0, 0, 0]); // mic IT 1, stereo
    put(&[9, 0x24, 3, 2, 0x01, 0x01, 0, 1, 0]); // USB capture terminal 2 <- 1
    put(&[12, 0x24, 2, 3, 0x01, 0x01, 0, 2, 0x03, 0, 0, 0]); // USB playback IT 3, stereo
    put(&[9, 0x24, 3, 4, 0x01, 0x03, 0, 3, 0]); // speaker terminal 4 <- 3 (discard)
    put(&[9, 4, 3, 0, 0, 1, 2, 0, 0]);
    put(&[9, 4, 3, 1, 1, 1, 2, 0, 0]);
    put(&[7, 0x24, 1, 2, 1, 1, 0]); // AS general, PCM terminal 2
    put(&[11, 0x24, 2, 1, 2, 2, 16, 1, 0x80, 0xbb, 0]); // type I stereo 16-bit 48000
    put(&[9, 5, EP_AUDIO_IN, 0x0d, 192, 0, 1, 0, 0]);
    put(&[7, 0x25, 1, 0, 0, 0, 0]);
    put(&[9, 4, 4, 0, 0, 1, 2, 0, 0]);
    put(&[9, 4, 4, 1, 1, 1, 2, 0, 0]);
    put(&[7, 0x24, 1, 3, 1, 1, 0]);
    put(&[11, 0x24, 2, 1, 2, 2, 16, 1, 0x80, 0xbb, 0]);
    put(&[9, 5, EP_AUDIO_OUT, 0x0d, 192, 0, 1, 0, 0]);
    put(&[7, 0x25, 1, 0, 0, 0, 0]);
    out[2..4].copy_from_slice(&(n as u16).to_le_bytes());
    n
}
