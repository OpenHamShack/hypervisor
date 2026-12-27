//! Receive-only D-STAR DV framing, from JARL shogen.pdf appendices 1–3
//! and STD6_0_E.pdf chapter 6. No AMBE interpretation or audio synthesis.
//! Input is an un-deemphasized FM discriminator at >= 9600 samples/s.

pub const SYNC: [u8; 3] = [0x55, 0x2d, 0x16];
const MASK: [u8; 3] = [0x70, 0x4f, 0x93];
const FRAME_SYNC: u32 = 0b111011001010000;
const END: u64 = 0xaaaa_aaaa_135e; // 32 alternating bits + 0001001101011110

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Event {
    Header([u8; 41]),
    Frame {
        ambe: [u8; 9],
        slow: [u8; 3],
        sequence: u8,
    },
    End,
}

pub fn fcs(bytes: &[u8]) -> u16 {
    let mut crc = 0xffffu16;
    for &b in bytes {
        crc ^= b as u16;
        for _ in 0..8 {
            crc = (crc >> 1) ^ if crc & 1 != 0 { 0x8408 } else { 0 };
        }
    }
    !crc
}

/// Bit-clock recovery uses transitions to pull the sample point toward
/// the symbol centre. State persists across arbitrary input chunk sizes.
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Receiver {
    rate: u32,
    phase: u64,
    previous: bool,
    shift: u64,
    inverted: bool,
    header: [u8; 660],
    header_n: Option<usize>,
    frame: [u8; 12],
    frame_n: usize,
    sequence: u8,
    active: bool,
    quiet: u32,
    pub headers: u64,
    pub bad_headers: u64,
    pub frames: u64,
}
impl Default for Receiver {
    fn default() -> Self {
        Self::new()
    }
}
impl Receiver {
    pub const fn new() -> Self {
        Self {
            rate: 0,
            phase: 0,
            previous: false,
            shift: 0,
            inverted: false,
            header: [0; 660],
            header_n: None,
            frame: [0; 12],
            frame_n: 0,
            sequence: 0,
            active: false,
            quiet: 0,
            headers: 0,
            bad_headers: 0,
            frames: 0,
        }
    }
    pub fn reset(&mut self) {
        self.header_n = None;
        self.active = false;
        self.shift = 0;
        self.phase = 0;
        self.quiet = 0;
        self.frame_n = 0;
    }
    pub fn active(&self) -> bool {
        self.active
    }
    pub fn sample(&mut self, rate: u32, value: i16) -> Option<Event> {
        if !(9600..=384000).contains(&rate) {
            let active = self.active;
            self.reset();
            return active.then_some(Event::End);
        }
        if rate != self.rate {
            let active = self.active;
            self.reset();
            self.rate = rate;
            if active {
                return Some(Event::End);
            }
        }
        if value.unsigned_abs() < 64 {
            self.quiet = self.quiet.saturating_add(1);
            if self.quiet >= rate / 5 && (self.active || self.header_n.is_some()) {
                let active = self.active;
                self.reset();
                return active.then_some(Event::End);
            }
        } else {
            self.quiet = 0;
        }
        let positive = value >= 0;
        // phase 0 is the centre sample; a transition belongs half a bit away.
        if positive != self.previous {
            let target = rate as i64 / 2;
            let error = self.phase as i64 - target;
            self.phase = (self.phase as i64 - error / 4) as u64;
            self.previous = positive;
        }
        self.phase += 4800;
        if self.phase < rate as u64 {
            return None;
        }
        self.phase -= rate as u64;
        self.bit(positive as u8)
    }
    /// Sliced bits in arrival order, for demodulator-independent testing.
    pub fn bit(&mut self, raw: u8) -> Option<Event> {
        let raw = raw & 1;
        self.shift = (self.shift << 1) | raw as u64;
        if let Some(n) = self.header_n {
            self.header[n] = raw ^ self.inverted as u8;
            if n + 1 < 660 {
                self.header_n = Some(n + 1);
                return None;
            }
            self.header_n = None;
            if let Some(h) = decode_header(&self.header)
                && h[0] & 0x80 == 0 {
                self.headers += 1;
                self.active = true;
                self.frame_n = 0;
                self.sequence = 0;
                return Some(Event::Header(h));
            }
            self.bad_headers += 1;
            self.active = false;
            return None;
        }
        if !self.active {
            let sync = self.shift as u32 & 0x7fff;
            if sync == FRAME_SYNC || sync == (FRAME_SYNC ^ 0x7fff) {
                self.inverted = sync != FRAME_SYNC;
                self.header_n = Some(0);
            }
            return None;
        }
        let normalized = if self.inverted {
            !self.shift
        } else {
            self.shift
        };
        if normalized & 0xffff_ffff_ffff == END {
            self.active = false;
            self.frame_n = 0;
            return Some(Event::End);
        }
        let n = self.frame_n;
        if n.is_multiple_of(8) {
            self.frame[n / 8] = 0;
        }
        self.frame[n / 8] |= (raw ^ self.inverted as u8) << (n % 8);
        self.frame_n += 1;
        if self.frame_n < 96 {
            return None;
        }
        self.frame_n = 0;
        let slow: [u8; 3] = self.frame[9..].try_into().unwrap();
        if slow == SYNC {
            self.sequence = 0;
        }
        // Losing the periodic sync must not turn arbitrary bits into slow data.
        if self.sequence == 0 && slow != SYNC {
            self.active = false;
            return Some(Event::End);
        }
        let event = Event::Frame {
            ambe: self.frame[..9].try_into().unwrap(),
            slow,
            sequence: self.sequence,
        };
        self.sequence = (self.sequence + 1) % 21;
        self.frames += 1;
        Some(event)
    }
}

/// De-scramble, undo the ragged 24-row interleave, then hard-decision
/// K=3 Viterbi with a zero start and terminated zero final state.
fn decode_header(wire: &[u8; 660]) -> Option<[u8; 41]> {
    let mut coded = [0u8; 660];
    let mut pn = 127u8;
    let mut n = 0;
    for row in 0..24 {
        for col in 0..28 {
            let k = col * 24 + row;
            if k >= 660 {
                continue;
            }
            let scramble = (pn ^ (pn >> 3)) & 1;
            pn = (pn >> 1) | (scramble << 6);
            coded[k] = wire[n] ^ scramble;
            n += 1;
        }
    }
    let mut metric = [0u16, 10000, 10000, 10000];
    let mut back = [[0u8; 4]; 330];
    for t in 0..330 {
        let mut next = [10000u16; 4];
        for (state, &cost) in metric.iter().enumerate() {
            for bit in 0..2 {
                let reg = (state << 1) | bit;
                let out = [
                    ((reg & 5).count_ones() & 1) as u8,
                    ((reg & 7).count_ones() & 1) as u8,
                ];
                let distance = (out[0] ^ coded[t * 2]) as u16 + (out[1] ^ coded[t * 2 + 1]) as u16;
                let dst = reg & 3;
                if cost + distance < next[dst] {
                    next[dst] = cost + distance;
                    back[t][dst] = state as u8;
                }
            }
        }
        metric = next;
    }
    let mut h = [0u8; 41];
    let mut state = 0;
    for t in (0..330).rev() {
        if t < 328 {
            h[t / 8] |= (state as u8 & 1) << (t % 8);
        }
        state = back[t][state] as usize;
    }
    (fcs(&h[..39]) == u16::from_le_bytes([h[39], h[40]])).then_some(h)
}

/// Unmask one non-sync slow-data slot; the two slots of a mini-header
/// are paired by the DSP peer, never passed through an AMBE decoder.
pub fn slow_data(wire: [u8; 3]) -> [u8; 3] {
    core::array::from_fn(|n| wire[n] ^ MASK[n])
}

#[cfg(test)]
mod tests;
