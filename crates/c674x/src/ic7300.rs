//! IC-7300 digital McASP0 peer, from our DSP protocol/signal-chain notes.
//! Configuration stays opaque. Identity and samples are supplied by the caller;
//! no release-specific constants, RF generator or transmitter is implemented.
use crate::machine::ReceiveSlot;

pub const FRAME_HZ: u32 = 96_000;
pub const RECEIVE_LANES: u16 = (1 << 3) | (1 << 5) | (1 << 7);
pub const TRANSMIT_LANES: u16 = (1 << 0) | (1 << 2) | (1 << 4) | (1 << 6);

/// Left/right words, 24-bit left-justified. The FPGA lane's exact analog
/// sources remain unresolved. CPU audio and reserved lanes are separate wires.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct SampleFrame {
    pub fpga: [u32; 2],
    pub cpu_audio: [u32; 2],
    pub cpu_reserved: [u32; 2],
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum StreamError {
    Identity,
    Status,
}

/// Recurring in-band status, on AXR0[3]'s first slot low byte. The upper
/// nibble selects an entry; the lower nibble supplies its value. Round-robin
/// order is a model choice: the guest addresses entries independently.
pub struct FpgaStream {
    status: [u8; 16],
    next: u8,
}
impl FpgaStream {
    /// Declare the configured application's identity. This does not inspect
    /// its bitstream or write the DSP's runtime identity area.
    pub fn new(identity: [u8; 8]) -> Result<Self, StreamError> {
        if !identity.iter().all(u8::is_ascii_digit) {
            return Err(StreamError::Identity);
        }
        let mut status = [0; 16];
        // Each reply half uses seven nibbles: the fourth decimal digit goes
        // into its class-byte nibble, then three ASCII bytes, high nibble first.
        // These are ASCII nibbles, not seven decimal digits.
        for half in 0..2 {
            let tag = &identity[half * 4..half * 4 + 4];
            let s = &mut status[half * 7..half * 7 + 7];
            s[0] = tag[3] - b'0';
            for n in 0..3 {
                s[1 + n * 2] = tag[n] >> 4;
                s[2 + n * 2] = tag[n] & 15;
            }
        }
        Ok(Self { status, next: 0 })
    }
    /// Entries 14 and 15 are auxiliary status. Entry 15 bit 0 feeds the
    /// DSP's class-1 reply bit 31. Other meanings are intentionally unnamed.
    pub fn set_auxiliary(&mut self, values: [u8; 2]) -> Result<(), StreamError> {
        if values.iter().any(|v| *v > 15) {
            return Err(StreamError::Status);
        }
        self.status[14..].copy_from_slice(&values);
        Ok(())
    }
    /// Produce one two-slot frame at the digital boundary. Callers clock each
    /// slot on Machine separately, with frame_start=true only for slot zero.
    /// No CPU cycles or EDMA completions are manufactured here.
    pub fn frame(&mut self, samples: SampleFrame) -> [ReceiveSlot; 2] {
        let mut slots = [ReceiveSlot {
            active: RECEIVE_LANES,
            words: [0; 16],
        }; 2];
        for (n, slot) in slots.iter_mut().enumerate() {
            slot.words[3] = samples.fpga[n] & !255;
            slot.words[5] = samples.cpu_audio[n] & !255;
            slot.words[7] = samples.cpu_reserved[n] & !255;
        }
        slots[0].words[3] |= ((self.next << 4) | self.status[self.next as usize]) as u32;
        self.next = (self.next + 1) & 15;
        slots
    }
}

/// Rational external two-slot frame clock. `tick` consumes one DSP cycle;
/// phase accumulation prevents long-run drift when the ratio is not integral.
/// The caller supplies the DSP frequency; this is not a PLL/oscillator model.
pub struct SampleClock {
    core_hz: u32,
    phase: u64,
}
impl SampleClock {
    pub fn new(core_hz: u32) -> Option<Self> {
        (core_hz >= FRAME_HZ * 2).then_some(Self { core_hz, phase: 0 })
    }
    pub fn tick(&mut self) -> bool {
        self.phase += (FRAME_HZ * 2) as u64;
        if self.phase >= self.core_hz as u64 {
            self.phase -= self.core_hz as u64;
            true
        } else {
            false
        }
    }
}
